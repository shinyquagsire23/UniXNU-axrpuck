#!/usr/bin/env python3
"""Copy a GPU add-on and add the files of DIR below PREFIX, in place of any entries already there.

  add-addon-dir.py IN.bin OUT.bin PREFIX DIR [--keep]

--keep replaces only entries of the same names and keeps the rest below PREFIX.

UniXNU's addon-add-dir.py inflates every entry, which the raw native4k/ ones of add-native4k-pack.py are not made for; here all other
entries are kept byte for byte and in order. Executables get mode 0755, other files 0644."""
import os
import struct
import sys
import zlib
from pathlib import Path

LIMIT = 64 << 20


def pad(b):
    return b + bytes(-len(b) % 8)


def main():
    keep = sys.argv[5:] == ['--keep']
    if len(sys.argv) != 5 and not keep:
        sys.exit(__doc__)
    addon, prefix, directory = Path(sys.argv[1]).read_bytes(), sys.argv[3].strip('/') + '/', Path(sys.argv[4])
    if addon[:8] != b'NGPUADD2':
        sys.exit('not an addon')
    count, flags, total = struct.unpack_from('<IIQ', addon, 8)
    if total != len(addon):
        sys.exit(f'header size {total} is not the file size {len(addon)}')
    files = sorted(p for p in directory.rglob('*') if p.is_file())
    if not files:
        sys.exit(f'no files in {directory}')
    names = {(prefix + path.relative_to(directory).as_posix()).encode() for path in files}
    out, at, kept = bytearray(addon[:24]), 24, 0
    for _ in range(count):
        name_bytes, _, _, packed = struct.unpack_from('<IIQQ', addon, at)
        end = at + 24 + ((name_bytes + 7) & ~7) + ((packed + 7) & ~7)
        name = addon[at + 24:at + 24 + name_bytes - 1]
        if name not in names if keep else not name.startswith(prefix.encode()):
            out += addon[at:end]
            kept += 1
        at = end
    if at != len(addon):
        sys.exit('entries do not end at the end of the file')
    for path in files:
        raw = (prefix + path.relative_to(directory).as_posix()).encode() + b'\0'
        if len(raw) > 160:
            sys.exit(f'{raw[:-1].decode()}: the name is too long')
        data = path.read_bytes()
        packed = zlib.compress(data, 9)
        out += struct.pack('<IIQQ', len(raw), 0o755 if os.access(path, os.X_OK) else 0o644, len(data), len(packed)) + pad(raw) + pad(packed)
    struct.pack_into('<IIQ', out, 8, kept + len(files), flags, len(out))
    if len(out) > LIMIT:
        sys.exit(f'{len(out)} bytes: above the loader limit of 64 MiB')
    Path(sys.argv[2]).write_bytes(out)
    print(f'{sys.argv[2]}: kept {kept} entries, added {len(files)}, {len(out)} bytes')


if __name__ == '__main__':
    main()
