#!/usr/bin/env python3
"""Copy a GPU add-on and add the audio DSP images as fw/adsp.mbn and fw/adsp_dtb.mbn (the kernel unpacks them to
/private/var/ngpu/fw, where AxrpuckAdspFirmware.c reads them with adsp=2).

  add-adsp-firmware.py IN.bin OUT.bin

The images come from the directory of scripts/data/niobe-adsp-firmware.json (below the workspace; AXRPUCK_ADSP_FIRMWARE overrides)
and are added only when their length and SHA-256 match the pins. They never enter a repository. The existing entries are kept byte
for byte (native4k tables are stored, not compressed, so the addon is not re-encoded); the new ones are zlib-compressed and
appended, and the count and total size in the header are updated. The loader takes at most 64 MiB of addon."""
import hashlib
import json
import os
import struct
import sys
import zlib
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
WORKSPACE = DEVICE.parents[1]


LIMIT = 64 << 20


def pad(b):
    return b + bytes(-len(b) % 8)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    pins = json.loads((DEVICE / 'scripts/data/niobe-adsp-firmware.json').read_text())['firmware']
    source = Path(os.environ.get('AXRPUCK_ADSP_FIRMWARE', WORKSPACE / pins['directory']))
    addon = Path(sys.argv[1]).read_bytes()
    if addon[:8] != b'NGPUADD2':
        sys.exit('not an addon')
    count, flags, total = struct.unpack_from('<IIQ', addon, 8)
    if total != len(addon):
        sys.exit(f'header size {total} is not the file size {len(addon)}')
    names, at = [], 24
    for _ in range(count):
        name_bytes, mode, size, packed = struct.unpack_from('<IIQQ', addon, at)
        names.append(addon[at + 24:at + 24 + name_bytes - 1].decode())
        at += 24 + ((name_bytes + 7) & ~7) + ((packed + 7) & ~7)
    if at != len(addon):
        sys.exit('entries do not end at the end of the file')
    out = bytearray(addon)
    for name, entry in pins['files'].items():
        data = (source / name).read_bytes() if (source / name).is_file() else b''
        if len(data) != entry['bytes'] or hashlib.sha256(data).hexdigest() != entry['sha256']:
            sys.exit(f'{source / name} is missing or does not match its pin ({entry["bytes"]} bytes, sha256 {entry["sha256"]})')
        raw = ('fw/' + name).encode() + b'\0'
        if raw[:-1].decode() in names:
            sys.exit(f'{raw[:-1].decode()} is already in the addon')
        packed = zlib.compress(data, 9)
        out += struct.pack('<IIQQ', len(raw), 0o644, len(data), len(packed)) + pad(raw) + pad(packed)
        count += 1
    struct.pack_into('<IIQ', out, 8, count, flags, len(out))
    if len(out) > LIMIT:
        sys.exit(f'{len(out)} bytes: above the loader limit of 64 MiB')
    Path(sys.argv[2]).write_bytes(out)
    print(f'{sys.argv[2]}: {count} entries, {len(out)} bytes ({", ".join(pins["files"])} added below fw/)')


if __name__ == '__main__':
    main()
