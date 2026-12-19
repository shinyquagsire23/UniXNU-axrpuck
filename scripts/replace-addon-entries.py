#!/usr/bin/env python3
"""Copy a GPU add-on, replacing every entry below PREFIX with the file of the same relative path below DIR.

  replace-addon-entries.py IN.bin OUT.bin PREFIX DIR

For a Turnip or plugin rebuild without redoing the whole add-on chain (publish, native4k pack, ADSP firmware): for instance
PREFIX addons/NativeAdrenoMetal.bundle/ and DIR build/adreno-metal-plugin27-xros-ls/NativeAdrenoMetal.bundle. Every entry under
PREFIX must exist in DIR and no file in DIR may be left out, so a stale or missing file stops the copy. Other entries are kept
byte for byte and in order; replaced ones are zlib-compressed again, with the mode of the entry they replace."""
import struct
import sys
import zlib
from pathlib import Path

LIMIT = 64 << 20


def pad(b):
    return b + bytes(-len(b) % 8)


def main():
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    source, target, prefix, directory = sys.argv[1], sys.argv[2], sys.argv[3], Path(sys.argv[4])
    addon = Path(source).read_bytes()
    if addon[:8] != b'NGPUADD2':
        sys.exit('not an addon')
    count, flags, total = struct.unpack_from('<IIQ', addon, 8)
    if total != len(addon):
        sys.exit(f'header size {total} is not the file size {len(addon)}')
    out, at, replaced = bytearray(addon[:24]), 24, []
    for _ in range(count):
        name_bytes, mode, size, packed = struct.unpack_from('<IIQQ', addon, at)
        name = addon[at + 24:at + 24 + name_bytes - 1].decode()
        end = at + 24 + ((name_bytes + 7) & ~7) + ((packed + 7) & ~7)
        if name.startswith(prefix):
            path = directory / name[len(prefix):]
            if not path.is_file():
                sys.exit(f'{path} is missing for {name}')
            data = path.read_bytes()
            raw = name.encode() + b'\0'
            compressed = zlib.compress(data, 9)
            out += struct.pack('<IIQQ', len(raw), mode, len(data), len(compressed)) + pad(raw) + pad(compressed)
            replaced.append(name[len(prefix):])
        else:
            out += addon[at:end]
        at = end
    if at != len(addon):
        sys.exit('entries do not end at the end of the file')
    extra = sorted(str(p.relative_to(directory)) for p in directory.rglob('*') if p.is_file())
    left_out = [p for p in extra if p not in replaced]
    if left_out:
        sys.exit(f'files in {directory} with no entry: {", ".join(left_out)}')
    struct.pack_into('<IIQ', out, 8, count, flags, len(out))
    if len(out) > LIMIT:
        sys.exit(f'{len(out)} bytes: above the loader limit of 64 MiB')
    Path(target).write_bytes(out)
    print(f'{target}: {count} entries, {len(out)} bytes; replaced {", ".join(replaced)}')


if __name__ == '__main__':
    main()
