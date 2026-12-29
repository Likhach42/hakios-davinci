#!/usr/bin/env python3
"""Make RWCTAB02 sensor tables from Qualcomm CamX "Parameter Parser V1.3.1" modules (Mi 9T / davinci ROM).

Separate from camsensor.py (V3.0.1) and umi-camsensor-v2.py (V2.0.0). Generated files are derived
from Xiaomi's ROM: keep them out of git (put them in /root/work/camera-tables/, and fw/ of the small
image on the phone for camera.c).

usage: camsensor_v1.py MODULE.bin OUT.tab [--sensor-version N]
       camsensor_v1.py MODULE.bin -                   (list only, write nothing)

V1.3.1 layout (verified on davinci's ofilm/luxvisions OV8856, S5K3L6, S5K3T2, IMX582, IMX586):
  header:   u32 directory at 0x98 (= 0xa0), u32 count at 0x9c (= 3); three <QQQ> (type, offset, size)
            entries with types [0, 1, 2]: section 0 symbol table, section 1 data pool.
  symbol:   72 bytes <Q40sQQQ>: id, name[40], kind (0 container, 0xffffffff instance), ref, size.
            A size of 0 is an absent optional symbol: never read pool+ref for it.
  values:   struct/array scalars in 8-byte u64 slots; symbol references in arrays as (count, sid)
            pairs of u64s (16 bytes).
  driver:   "sensorDriverData" qwords; sensorName's sid found dynamically at name_index, first =
            name_index + 1: [first..first+5] = slave (8-bit, 0x6c -> 7-bit 0x36), address_bytes,
            data_bytes, id_address, chip_id, id_mask; power at (first+7)/(first+9) as (count, sid)
            of "powerSetting" (24-byte <3Q> steps kind, setting, delay_ms).
  power:    V1.3.1 numbering has 0=MCLK, 1=VANA, 2=VDIG, 3=VIO, 4=VAF, 5=VAF_PWDM, 6=CUSTOM1,
            7=CUSTOM2, 8=RESET, 9=STANDBY (no CUSTOM3 before RESET). Verified in every davinci
            module: kind 6 is cam_v_custom1 (LDO pm6150l_l9), kind 7 is cam_v_custom2 (IMX582/586),
            and kind 8 is always last of power-up (value 1, 2 ms, after MCLK) and first of power-down
            (value 0), with no CUSTOM3 rail in the sensor's DTS regulator-names. RWCTAB02 uses the
            same numbers (camera.c power_step() handles 0,1,2,3,6,8 on SM7150; MCLK value in kHz,
            delay in us).
  regSetting: 80-byte <10Q> records (V2's field layout): has_slave, slave_sid, address (literal u16),
            count, data_sid ("registerData", count u64 slots), address_bytes, data_bytes, operation
            (0 = write), has_delay, delay_sid ("delayUs", value in us, NOT scaled). Selected sensor
            tables must have has_slave == 0 and operation == 0; records with address == 0 (two meta
            records at the start of Samsung init tables carrying chip id, never real register 0)
            are skipped and reported, never emitted as writes to 0x0000.
  modes:    resolutionInfo <4Q> (has_version, version_id, count, resolution_id); sensorVersion value
            selects the variant (0 when has_version == 0; default the lowest version). resolutionData
            stride is 0x110 (272 bytes = 34 qwords), words indices as V2, fps double at byte offset 80.
"""
import argparse
import struct
import sys
from pathlib import Path

HEADER = b"QTI Chromatix Header"
PARSER_TAG = b"Parameter Parser V1.3.1"
SYMBOL_SIZE = 72
SYMBOL_NAME_SIZE = 40
RESOLUTION_SIZE = 0x110
REGSETTING_SIZE = 80
TAB_ENTRY = struct.Struct('<HHBBBBI')
TAB_HEADER = struct.Struct('<8I')
TAB_MODE = struct.Struct('<12I')

# V1.3.1 power kind -> RWCTAB02 power kind (they coincide: 8 is RESET, 9 STANDBY; 6 CUSTOM1, 7 CUSTOM2).
POWER_KIND_TO_TAB = {0: 0, 1: 1, 2: 2, 3: 3, 4: 4, 6: 6, 7: 7, 8: 8, 9: 9}
POWER_KIND_NAMES = {0: 'MCLK', 1: 'VANA', 2: 'VDIG', 3: 'VIO', 4: 'VAF', 5: 'VAF_PWDM', 6: 'CUSTOM1',
                    7: 'CUSTOM2', 8: 'RESET', 9: 'STANDBY'}
CFA = {0: 'BGGR', 1: 'GBRG', 2: 'GRBG', 3: 'RGGB', 4: 'mono'}


def load_module(path):
    data = Path(path).read_bytes()
    if not data.startswith(HEADER) or PARSER_TAG not in data[:0x60]:
        raise ValueError('not a Qualcomm CamX Parameter Parser V1.3.1 module')
    if len(data) < 0xa0:
        raise ValueError('file shorter than its section directory')
    directory, count = struct.unpack_from('<II', data, 0x98)
    if directory != 0xA0 or count != 3 or directory + 24 * count > len(data):
        raise ValueError('unsupported V1.3.1 section directory')
    sections = [struct.unpack_from('<QQQ', data, directory + i * 24) for i in range(count)]
    if [section[0] for section in sections] != [0, 1, 2]:
        raise ValueError('unexpected V1.3.1 section types')
    symbols_offset, symbols_size = sections[0][1:]
    pool_offset, pool_size = sections[1][1:]
    if (symbols_size % SYMBOL_SIZE or symbols_offset + symbols_size > len(data)
            or pool_offset + pool_size > len(data)):
        raise ValueError('invalid V1.3.1 section bounds')

    symbols = {}
    order = []
    for i in range(symbols_size // SYMBOL_SIZE):
        offset = symbols_offset + i * SYMBOL_SIZE
        sid = struct.unpack_from('<Q', data, offset)[0]
        name = data[offset + 8:offset + 8 + SYMBOL_NAME_SIZE].split(b'\0', 1)[0].decode('latin1')
        kind, ref, size = struct.unpack_from('<3Q', data, offset + 48)
        if sid in symbols:
            raise ValueError(f'duplicate symbol id {sid}')
        if size > pool_size or ref > pool_size - size:
            raise ValueError(f'symbol {sid} ({name}) lies outside the data section')
        symbols[sid] = {'name': name, 'kind': kind, 'ref': ref, 'size': size}
        order.append(sid)
    return data, pool_offset, pool_size, symbols, order


def parse_module(path, version=None):
    data, pool, pool_size, symbols, order = load_module(path)
    warnings = []

    def value(sid):
        sym = symbols.get(sid)
        if sym is None:
            raise ValueError(f'unknown symbol id {sid}')
        if sym['size'] == 0:
            return b''                      # absent optional symbol: pool+ref belongs to another symbol
        return data[pool + sym['ref']:pool + sym['ref'] + sym['size']]

    def words(sid):
        blob = value(sid)
        if len(blob) % 8:
            raise ValueError(f'symbol {sid} ({symbols[sid]["name"]}) is not a 64-bit word array')
        return struct.unpack(f'<{len(blob) // 8}Q', blob)

    def named(name):
        return [sid for sid in order if symbols[sid]['name'] == name]

    drivers = named('sensorDriverData')
    if len(drivers) != 1:
        raise ValueError(f'expected one sensorDriverData symbol, found {len(drivers)}')
    driver = words(drivers[0])
    name_sids = set(named('sensorName'))
    name_index = next((i for i, word in enumerate(driver) if word in name_sids), None)
    if name_index is None or name_index + 12 >= len(driver):
        raise ValueError('sensorName reference not found in sensorDriverData')
    sensor_name = value(driver[name_index]).split(b'\0', 1)[0].decode('latin1')
    first = name_index + 1
    slave, address_bytes, data_bytes, id_address, chip_id, id_mask = driver[first:first + 6]
    if not (0 < slave <= 0xff and slave % 2 == 0 and address_bytes in (1, 2) and data_bytes in (1, 2, 3, 4)
            and id_address <= 0xffff and chip_id <= 0xffffffff and id_mask <= 0xffffffff):
        raise ValueError(f'unrecognized probe fields in sensorDriverData: {driver[first:first + 6]}')

    def array(name, record_words):
        refs = [i for i, word in enumerate(driver) if word in symbols and symbols[word]['name'] == name]
        if len(refs) != 1 or refs[0] == 0:
            raise ValueError(f'ambiguous {name} reference in sensorDriverData: {refs}')
        index, sid = refs[0], driver[refs[0]]
        count = driver[index - 1]
        blob = value(sid)
        if len(blob) != count * record_words * 8:
            raise ValueError(f'{name}: {count} records but array is {len(blob)} bytes')
        return [struct.unpack_from(f'<{record_words}Q', blob, off) for off in range(0, len(blob), record_words * 8)]

    variants = {}
    for has_version, version_id, mode_count, resolution_id in array('resolutionInfo', 4):
        key = 0
        if has_version:
            vsym = symbols.get(version_id)
            if not vsym or vsym['name'] != 'sensorVersion' or vsym['size'] < 8:
                raise ValueError('resolutionInfo has a bad sensorVersion reference')
            key = words(version_id)[0]
        resolution = symbols.get(resolution_id)
        if not resolution or resolution['name'] != 'resolutionData':
            raise ValueError('invalid resolutionData reference')
        blob = value(resolution_id)
        if len(blob) % RESOLUTION_SIZE:
            raise ValueError(f'resolutionData size {len(blob)} is not a multiple of {RESOLUTION_SIZE}')
        modes = []
        for off in range(0, len(blob), RESOLUTION_SIZE):
            w = struct.unpack_from('<34Q', blob, off)
            stream_count, stream_id = w[1:3]
            lanes, cphy = w[11], w[15]
            if not (1 <= stream_count <= 8 and 1 <= lanes <= 4 and cphy in (0, 1)):
                raise ValueError(f'mode at {off:#x}: unsupported stream count {stream_count} or lanes {lanes}')
            ssym = symbols.get(stream_id)
            if not ssym or ssym['name'] != 'streamConfiguration' or ssym['size'] != stream_count * 64:
                raise ValueError(f'mode at {off:#x}: invalid streamConfiguration reference')
            tsym = symbols.get(w[19])
            if not tsym or tsym['name'] != 'regSetting' or tsym['size'] != w[18] * REGSETTING_SIZE:
                raise ValueError(f'mode at {off:#x}: invalid regSetting reference')
            raw_streams = value(stream_id)
            streams = [struct.unpack_from('<8Q', raw_streams, 64 * j) for j in range(stream_count)]
            primary = next((s for s in streams if s[1] != 0), streams[0])
            modes.append({
                'width': primary[4], 'height': primary[5], 'x': primary[2], 'y': primary[3],
                'data_type': primary[1], 'bit_width': primary[6], 'vc': primary[0],
                'lanes': lanes, 'cphy': cphy, 'settle': w[14], 'pixel_clock': w[7],
                'line_length': w[3], 'frame_length': w[4],
                'fps': struct.unpack_from('<d', blob, off + 80)[0], 'cfa': w[0],
                'table_id': w[19], 'table_count': w[18],
            })
        if len(modes) != mode_count:
            raise ValueError(f'resolutionInfo mode count {mode_count} != {len(modes)}')
        if key in variants:
            raise ValueError(f'sensor version {key} listed twice')
        variants[key] = modes
    if not variants:
        raise ValueError('module has no resolutionInfo variants')
    chosen_version = min(variants) if version is None else version
    if chosen_version not in variants:
        raise ValueError(f'sensor version {chosen_version} absent; available: {sorted(variants)}')
    modes = variants[chosen_version]

    inits = [(count, sid) for selected, count, sid in array('initSettings', 3) if selected == chosen_version]
    if len(inits) != 1:
        raise ValueError(f'version {chosen_version} selects {len(inits)} initSettings arrays, expected 1')

    def settings(sid, expected_records=None):
        sym = symbols.get(sid)
        if not sym or sym['name'] != 'regSetting' or sym['size'] % REGSETTING_SIZE:
            raise ValueError(f'invalid register table symbol {sid}')
        if expected_records is not None and sym['size'] != expected_records * REGSETTING_SIZE:
            raise ValueError(f'register table {sid}: {sym["size"] // REGSETTING_SIZE} records, expected {expected_records}')
        entries = []
        skipped_zero = 0
        blob = value(sid)
        for offset in range(0, len(blob), REGSETTING_SIZE):
            has_slave, slave_sid, address, count, data_sid, ab, db, op, has_delay, delay_sid = \
                struct.unpack_from('<10Q', blob, offset)
            if has_slave or op != 0:
                raise ValueError(f'regSetting {sid} entry {offset // REGSETTING_SIZE}: slave override '
                                 f'(has_slave={has_slave}) or operation {op} not understood')
            if count < 1 or ab not in (1, 2) or db not in (1, 2):
                raise ValueError(f'regSetting {sid} entry {offset // REGSETTING_SIZE}: bad count/bytes '
                                 f'{count}, {ab}/{db}')
            dsym = symbols.get(data_sid)
            if not dsym or dsym['name'] != 'registerData' or dsym['size'] < count * 8:
                raise ValueError(f'regSetting {sid} entry {offset // REGSETTING_SIZE}: bad registerData symbol')
            vals = struct.unpack(f'<{count}Q', value(data_sid)[:count * 8])
            delay = 0
            if has_delay:
                dsym = symbols.get(delay_sid)
                if not dsym or dsym['name'] != 'delayUs' or dsym['size'] < 8:
                    raise ValueError(f'regSetting {sid} entry {offset // REGSETTING_SIZE}: bad delayUs symbol')
                delay = struct.unpack('<Q', value(delay_sid)[:8])[0]
                if delay > 0xffffffff:
                    raise ValueError(f'regSetting {sid}: delay {delay} exceeds u32')
            if address == 0:
                skipped_zero += 1
                continue
            if address > 0xffff:
                raise ValueError(f'regSetting {sid}: register address {address:#x} does not fit u16')
            limit = (1 << (8 * db)) - 1
            for v in vals:
                if v > limit or v > 0xffff:
                    raise ValueError(f'regSetting {sid}: data value {v:#x} does not fit {db}-byte/u16 field')
                entries.append((address, v, ab, db, op, delay))
        return entries, skipped_zero

    tables = []
    table_counts = {}
    for i, mode in enumerate(modes):
        entries, skipped = settings(mode['table_id'], mode['table_count'])
        tables.append((f'res{i}', entries))
        table_counts[f'res{i}'] = (len(entries), skipped)
    init_entries, init_skipped = settings(inits[0][1], inits[0][0])
    tables.append(('init', init_entries))
    table_counts['init'] = (len(init_entries), init_skipped)

    gain_refs = [i for i, word in enumerate(driver) if word in symbols and symbols[word]['name'] == 'regToRealGain']
    if len(gain_refs) != 1 or gain_refs[0] + 8 >= len(driver):
        raise ValueError('unrecognized stream/group-hold settings after regToRealGain')
    gain_idx = gain_refs[0]
    for k, name in enumerate(('on', 'off', 'holdon', 'holdoff')):
        count, sid = driver[gain_idx + 1 + 2 * k:gain_idx + 3 + 2 * k]
        entries, skipped = settings(sid, count) if count else ([], 0)
        tables.append((name, entries))
        table_counts[name] = (len(entries), skipped)

    tpg_refs = [i for i, word in enumerate(driver) if word in symbols and symbols[word]['name'] == 'testPatternData']
    if len(tpg_refs) == 1:
        blob = value(driver[tpg_refs[0]])
        for off in range(0, len(blob) - len(blob) % 24, 24):
            _kind, count, sid = struct.unpack_from('<3Q', blob, off)
            if count and sid in symbols and symbols[sid]['name'] == 'regSetting':
                try:
                    entries, skipped = settings(sid, count)
                except ValueError as error:
                    warnings.append(f'tpgon skipped: {error}')
                else:
                    tables.append(('tpgon', entries))
                    table_counts['tpgon'] = (len(entries), skipped)
                break

    power = {}
    raw_power = {}
    for name, index in (('pwrup', first + 7), ('pwrdn', first + 9)):
        count, sid = driver[index:index + 2]
        psym = symbols.get(sid)
        if not psym or psym['name'] != 'powerSetting' or psym['size'] != count * 24:
            raise ValueError(f'invalid {name} powerSetting sequence')
        blob = value(sid)
        steps, raw_steps = [], []
        for off in range(0, len(blob), 24):
            kind, setting, delay_ms = struct.unpack_from('<3Q', blob, off)
            if kind not in POWER_KIND_TO_TAB:
                raise ValueError(f'{name}: power kind {kind} cannot be represented in RWCTAB02')
            tab_kind = POWER_KIND_TO_TAB[kind]
            if kind == 0:
                if setting % 1000:
                    raise ValueError(f'{name}: MCLK {setting} Hz is not a whole kHz')
                value_out = setting // 1000
            else:
                value_out = setting
            delay_us = delay_ms * 1000
            if value_out > 0xffff or delay_us > 0xffffffff:
                raise ValueError(f'{name}: power value/delay out of range: {setting}, {delay_ms}')
            steps.append((tab_kind, value_out, delay_us))
            raw_steps.append((kind, setting, delay_ms))
        power[name] = steps
        raw_power[name] = raw_steps

    lane_sids = named('laneAssign')
    lane_assign = 0
    if len(lane_sids) == 1:
        lsize = symbols[lane_sids[0]]['size']
        if lsize >= 8:
            lane_assign = words(lane_sids[0])[0]
        elif lsize >= 2:
            lane_assign = struct.unpack('<H', value(lane_sids[0])[:2])[0]

    for name, entries in tables:
        for address, v, ab, db, op, delay in entries:
            if not (0 <= address <= 0xffff and 0 <= v <= 0xffff and op == 0 and delay <= 0xffffffff):
                raise ValueError(f'table {name}: entry out of RWCTAB02 field range')

    return {
        'source': Path(path).name, 'sensor_name': sensor_name,
        'slave': slave, 'address_bytes': address_bytes, 'data_bytes': data_bytes,
        'id_address': id_address, 'chip_id': chip_id, 'id_mask': id_mask,
        'lane_assign': lane_assign, 'version': chosen_version, 'versions': sorted(variants),
        'modes': modes, 'tables': tables, 'table_counts': table_counts,
        'power': power, 'raw_power': raw_power, 'warnings': warnings,
        'skipped_zero': sum(v[1] for v in table_counts.values()),
    }


def build_tab(info):
    out = bytearray(b'RWCTAB02')
    out += TAB_HEADER.pack(info['slave'], info['address_bytes'], info['data_bytes'], info['id_address'],
                           info['chip_id'], info['id_mask'], info['lane_assign'], len(info['modes']))
    for m in info['modes']:
        out += TAB_MODE.pack(m['width'], m['height'], m['x'], m['y'], m['lanes'], m['cphy'], m['settle'],
                             m['pixel_clock'], m['line_length'], m['frame_length'], int(round(m['fps'] * 1000)),
                             m['data_type'])
    for name in ('pwrup', 'pwrdn'):
        steps = info['power'][name]
        out += name.encode('ascii').ljust(8, b'\0') + struct.pack('<I', len(steps))
        for kind, value, delay_us in steps:
            out += TAB_ENTRY.pack(kind, value, 0, 0, 0, 0, delay_us)
    tables = info['tables']
    out += struct.pack('<I', len(tables))
    for name, entries in tables:
        raw_name = name.encode('ascii')
        if len(raw_name) > 8:
            raise ValueError(f'table name {name} longer than 8 bytes')
        out += raw_name.ljust(8, b'\0') + struct.pack('<I', len(entries))
        for address, v, ab, db, op, delay in entries:
            out += TAB_ENTRY.pack(address, v, ab, db, op, 0, delay)
    validate_tab(bytes(out))
    return bytes(out)


def validate_tab(blob):
    """Walk RWCTAB02 exactly as camera.c's ctab_load()/ctab_block() do; require exact end at EOF."""
    if len(blob) < 40 or blob[:8] != b'RWCTAB02':
        raise ValueError('RWCTAB02 magic or header size missing')
    head = TAB_HEADER.unpack_from(blob, 8)
    slave, ab, db, id_addr, chip_id, mask, lane_assign, mode_count = head
    if not (1 <= mode_count <= 16):
        raise ValueError(f'mode count {mode_count} outside camera.c range 1..16')
    at = 40 + mode_count * TAB_MODE.size
    modes = [TAB_MODE.unpack_from(blob, 40 + i * TAB_MODE.size) for i in range(mode_count)]
    for m in modes:
        if m[0] == 0 or m[1] == 0 or m[4] == 0 or m[11] == 0:
            raise ValueError(f'mode with zero width/height/lanes/data_type: {m}')
    power = {}
    for expected_name in (b'pwrup', b'pwrdn'):
        if at + 12 > len(blob):
            raise ValueError('truncated power block header')
        if bytes(blob[at:at + 8]).rstrip(b'\0') != expected_name:
            raise ValueError(f'expected power block {expected_name}, found {bytes(blob[at:at + 8])!r}')
        n = struct.unpack_from('<I', blob, at + 8)[0]
        end = at + 12 + n * TAB_ENTRY.size
        if end > len(blob):
            raise ValueError('power block overruns file')
        power[expected_name.decode()] = [TAB_ENTRY.unpack_from(blob, at + 12 + i * TAB_ENTRY.size) for i in range(n)]
        at = end
    if at + 4 > len(blob):
        raise ValueError('missing table count')
    ntables = struct.unpack_from('<I', blob, at)[0]
    at += 4
    tables = {}
    order = []
    for _ in range(ntables):
        if at + 12 > len(blob):
            raise ValueError('truncated table header')
        name = bytes(blob[at:at + 8]).split(b'\0', 1)[0].decode('ascii')
        n = struct.unpack_from('<I', blob, at + 8)[0]
        end = at + 12 + n * TAB_ENTRY.size
        if end > len(blob):
            raise ValueError(f'table {name} overruns file')
        tables[name] = [TAB_ENTRY.unpack_from(blob, at + 12 + i * TAB_ENTRY.size) for i in range(n)]
        order.append(name)
        at = end
    if at != len(blob):
        raise ValueError(f'{len(blob) - at} trailing bytes after last table')
    for required in ('init', 'on', 'off'):
        if required not in tables:
            raise ValueError(f'missing table {required}')
    for i in range(mode_count):
        if f'res{i}' not in tables:
            raise ValueError(f'missing mode table res{i}')
    return {'slave': slave, 'ab': ab, 'db': db, 'id_address': id_addr, 'chip_id': chip_id, 'mask': mask,
            'lane_assign': lane_assign, 'modes': modes, 'power': power, 'tables': tables, 'order': order}


def listing(info, blob):
    v = validate_tab(blob)
    lines = [
        f'{info["source"]}: sensor "{info["sensor_name"]}"; version {info["version"]} of {info["versions"]}; '
        f'pool/table decode ok',
        f'  probe: slave {info["slave"]:#x} (7-bit {info["slave"] >> 1:#x}), {info["address_bytes"]}/{info["data_bytes"]} '
        f'addr/data bytes, ID {info["chip_id"]:#x} at {info["id_address"]:#x}, mask {info["id_mask"]:#x}; '
        f'laneAssign {info["lane_assign"]:#x}',
    ]
    for name in ('pwrup', 'pwrdn'):
        steps = info['power'][name]
        desc = ' '.join(f'{POWER_KIND_NAMES.get(k, k)}({k})={val}{"kHz" if k == 0 else ""}+{us}us'
                        for k, val, us in steps)
        lines.append(f'  {name} ({len(steps)} steps): {desc}')
    for i, m in enumerate(info['modes']):
        lines.append(f'  mode {i} (res{i}): {m["width"]}x{m["height"]} at {m["x"]},{m["y"]} dt {m["data_type"]:#x}, '
                     f'{m["lanes"]} {"trio(s) C-PHY" if m["cphy"] else "lane(s) D-PHY"}, settle {m["settle"]}, '
                     f'pixel_clock {m["pixel_clock"]} Hz, line_length {m["line_length"]}, '
                     f'frame_length {m["frame_length"]}, {m["fps"]:.3f} fps, CFA {CFA.get(m["cfa"], m["cfa"])}')
    for name in v['order']:
        entries = v['tables'][name]
        skipped = info['table_counts'].get(name, (0, 0))[1]
        first = ' '.join(f'{e[0]:#x}={e[1]:#x}/{e[3]}B' + (f'+{e[6]}us' if e[6] else '') for e in entries[:10])
        lines.append(f'  table {name}: {len(entries)} writes' + (f' (skipped {skipped} address=0 meta records)' if skipped else '')
                     + (': ' + first if entries else ''))
    for w in info['warnings']:
        lines.append(f'  WARNING: {w}')
    lines.append(f'  RWCTAB02 self-check: exact EOF at {len(blob)} bytes, {v["order"]}')
    return '\n'.join(lines)


def export(path, output, version=None):
    info = parse_module(path, version)
    blob = build_tab(info)
    print(listing(info, blob))
    if output != '-':
        dest = Path(output)
        if dest.resolve() == Path(path).resolve():
            raise ValueError('output must differ from the source module')
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(blob)
        if dest.read_bytes() != blob:
            raise ValueError(f'{dest}: wrote file does not read back identically')
        print(f'  wrote {dest}: {len(blob)} bytes')
    return info, blob


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('module')
    parser.add_argument('output', help='OUT.tab, or - to only list')
    parser.add_argument('--sensor-version', type=lambda v: int(v, 0), default=None)
    args = parser.parse_args()
    try:
        export(args.module, args.output, args.sensor_version)
    except (OSError, ValueError, struct.error) as error:
        sys.exit(f'camsensor_v1.py: {Path(args.module).name}: {error}')


if __name__ == '__main__':
    main()
