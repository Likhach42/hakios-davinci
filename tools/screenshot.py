#!/usr/bin/env python3
"""One-command screen capture from xnuloader over stock fastboot, as .bmp or .png.

    python3 tools/screenshot.py shot.bmp
    python3 tools/screenshot.py -s xnuloader shot.png
    python3 tools/screenshot.py --raw shot.bmp     (stage raw BGRx pixels and convert here)

On a loader that stages a BMP itself ("oem screenshot", "getvar screenshot" -> "bmp") an
".bmp" target is a direct `get_staged` with no conversion. On an older loader (or --raw)
the raw frame is fetched with `getvar screen` geometry and converted with the stdlib only.
"""
import argparse
import os
import struct
import subprocess
import sys
import tempfile
import zlib


def run_fastboot(serial, args, timeout=60):
    cmd = ['fastboot'] + (['-s', serial] if serial else []) + args
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    out = (p.stdout or '') + (p.stderr or '')
    if p.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd)} failed ({p.returncode}):\n{out.strip()}")
    return out


def pick_serial(wanted):
    if wanted:
        return wanted
    out = run_fastboot(None, ['devices'], timeout=10)
    serials = []
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[1] == 'fastboot':
            serials.append(parts[0])
    if 'xnuloader' in serials:
        return 'xnuloader'
    if len(serials) == 1:
        return serials[0]
    if not serials:
        raise RuntimeError('no device in fastboot mode (check `fastboot devices`)')
    raise RuntimeError(f'more than one fastboot device {serials}: pass -s SERIAL')


def getvar(serial, name):
    out = run_fastboot(serial, ['getvar', name], timeout=20)
    for line in out.splitlines():
        tag = name + ':'
        if tag in line:
            return line.split(tag, 1)[1].strip()
    return ''


def png_chunk(tag, data):
    return (struct.pack('>I', len(data)) + tag + data +
            struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff))


def encode_png(width, height, rgb_rows):
    raw = b''.join(b'\x00' + row for row in rgb_rows)
    ihdr = struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0)
    return b'\x89PNG\r\n\x1a\n' + png_chunk(b'IHDR', ihdr) + png_chunk(b'IDAT', zlib.compress(raw, 6)) + png_chunk(b'IEND', b'')


def bmp_header(width, height, row_bytes):
    bmp_len = 54 + row_bytes * height
    return struct.pack('<2sIHHIIiiHHIIiiII', b'BM', bmp_len, 0, 0, 54, 40, width, height, 1, 24, 0, row_bytes * height, 2835, 2835, 0, 0)


def convert_bmp_to_png(data):
    if len(data) < 54 or data[:2] != b'BM':
        raise RuntimeError('staged screenshot is not a BMP file')
    off = struct.unpack_from('<I', data, 10)[0]
    width, height = struct.unpack_from('<ii', data, 18)
    bpp = struct.unpack_from('<H', data, 28)[0]
    comp = struct.unpack_from('<I', data, 30)[0]
    if bpp != 24 or comp != 0 or width <= 0 or height == 0:
        raise RuntimeError(f'unsupported BMP layout: {width}x{height} bpp={bpp} comp={comp}')
    top_down = height < 0
    h = abs(height)
    row_bytes = ((width * 3 + 3) // 4) * 4
    if off + row_bytes * h > len(data):
        raise RuntimeError('BMP file is truncated')
    rows = []
    for y in range(h):
        sy = y if top_down else h - 1 - y
        row = data[off + sy * row_bytes: off + sy * row_bytes + width * 3]
        rgb = bytearray(width * 3)
        rgb[0::3] = row[2::3]
        rgb[1::3] = row[1::3]
        rgb[2::3] = row[0::3]
        rows.append(bytes(rgb))
    return encode_png(width, height, rows), (width, h)


def convert_raw(data, width, height, stride, to_png):
    if width <= 0 or height <= 0 or stride < width * 4 or len(data) < stride * height:
        raise RuntimeError(f'raw screenshot size mismatch: {len(data)} bytes for {width}x{height}x{stride}')
    rows_rgb = []
    for y in range(height):
        row = data[y * stride: y * stride + width * 4]
        rgb = bytearray(width * 3)
        rgb[0::3] = row[2::4]
        rgb[1::3] = row[1::4]
        rgb[2::3] = row[0::4]
        rows_rgb.append(bytes(rgb))
    if to_png:
        return encode_png(width, height, rows_rgb)
    row_bytes = ((width * 3 + 3) // 4) * 4
    out = bytearray(bmp_header(width, height, row_bytes))
    pad = b'\x00' * (row_bytes - width * 3)
    for row in reversed(rows_rgb):
        bgr = bytearray(width * 3)
        bgr[0::3] = row[2::3]
        bgr[1::3] = row[1::3]
        bgr[2::3] = row[0::3]
        out += bgr + pad
    return bytes(out)


def main():
    ap = argparse.ArgumentParser(description='Screenshot xnuloader screen to .bmp or .png over stock fastboot')
    ap.add_argument('output', help='output file name (.bmp or .png)')
    ap.add_argument('-s', '--serial', help='fastboot device serial (default: xnuloader, or the only device)')
    ap.add_argument('--raw', action='store_true', help='stage raw BGRx pixels instead of loader-made BMP')
    args = ap.parse_args()

    ext = os.path.splitext(args.output)[1].lower()
    if ext not in ('.bmp', '.png'):
        raise SystemExit('output file must end in .bmp or .png')

    serial = pick_serial(args.serial)
    run_fastboot(serial, ['oem', 'screenshot', 'raw'] if args.raw else ['oem', 'screenshot'], timeout=30)
    gv = getvar(serial, 'screenshot')
    kind = gv.split()[0] if gv else ''

    if kind == 'bmp' and not args.raw and ext == '.bmp':
        run_fastboot(serial, ['get_staged', args.output], timeout=90)
        with open(args.output, 'rb') as f:
            head = f.read(2)
        if head != b'BM':
            raise RuntimeError(f'{args.output} did not come out as a BMP file')
        size = os.path.getsize(args.output)
        with open(args.output, 'rb') as f:
            hdr = f.read(26)
        w, h = struct.unpack_from('<ii', hdr, 18)
        print(f'screenshot: {serial}: {w}x{h} BMP -> {args.output} ({size} bytes)', file=sys.stderr)
        return

    with tempfile.NamedTemporaryFile(prefix='xnuloader-shot-', delete=False) as tmp:
        tmp_path = tmp.name
    try:
        run_fastboot(serial, ['get_staged', tmp_path], timeout=90)
        with open(tmp_path, 'rb') as f:
            data = f.read()
    finally:
        os.unlink(tmp_path)

    if kind == 'bmp' and not args.raw:
        out_bytes, (w, h) = convert_bmp_to_png(data)
    else:
        parts = getvar(serial, 'screen').split()
        if len(parts) < 3:
            raise RuntimeError('getvar screen gave no geometry: ' + ' '.join(parts))
        w, h, stride = int(parts[0]), int(parts[1]), int(parts[2])
        out_bytes = convert_raw(data, w, h, stride, ext == '.png')

    with open(args.output, 'wb') as f:
        f.write(out_bytes)
    print(f'screenshot: {serial}: {w}x{h} {ext[1:].upper()} -> {args.output} ({len(out_bytes)} bytes)', file=sys.stderr)


if __name__ == '__main__':
    main()
