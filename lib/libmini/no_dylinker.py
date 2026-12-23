#!/usr/bin/env python3
"""Remove LC_LOAD_DYLINKER from a static Mach-O: the kernel then starts it directly, without dyld/libSystem."""
import struct, sys
for path in sys.argv[1:]:
    d = bytearray(open(path, 'rb').read())
    magic, cpu, sub, ft, ncmds, sizeofcmds, flags = struct.unpack_from('<IiiIIII', d, 0)
    if magic != 0xfeedfacf:
        raise SystemExit(f'{path}: not a 64-bit Mach-O')
    off = 32
    cmds = []
    for i in range(ncmds):
        cmd, sz = struct.unpack_from('<II', d, off)
        cmds.append((off, cmd, sz))
        off += sz
    hit = [(o, s) for o, c, s in cmds if c == 0xe]     # LC_LOAD_DYLINKER
    if not hit:
        print(f'{path}: no LC_LOAD_DYLINKER')
        continue
    if len(hit) != 1:
        raise SystemExit(f'{path}: more than one LC_LOAD_DYLINKER')
    o, s = hit[0]
    end = 32 + sizeofcmds
    d[o:end - s] = d[o + s:end]
    d[end - s:end] = b'\0' * s
    struct.pack_into('<II', d, 16, ncmds - 1, sizeofcmds - s)
    open(path, 'wb').write(d)
    print(f'{path}: LC_LOAD_DYLINKER removed ({s} bytes)')
