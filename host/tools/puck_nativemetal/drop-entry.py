#!/usr/bin/env python3
"""drop-entry.py IN.bin OUT.bin NAME: copy a GPU add-on without one entry.

The kernel copies the add-on's files to the Data volume and leaves files there that the add-on does not name. So a file that an earlier boot
installed and that has not changed can be left out, to make room below the 64 MiB limit."""
import struct
import sys

source, target, name = sys.argv[1:]
data = open(source, 'rb').read()
assert data[:8] == b'NGPUADD2'
count, flags, total = struct.unpack_from('<IIQ', data, 8)
assert total == len(data)
out, at, kept = bytearray(data[:24]), 24, 0
for _ in range(count):
    length, _, _, packed = struct.unpack_from('<IIQQ', data, at)
    end = at + 24 + ((length + 7) & ~7) + ((packed + 7) & ~7)
    if data[at + 24:at + 24 + length - 1] != name.encode():
        out += data[at:end]
        kept += 1
    at = end
assert at == len(data) and kept == count - 1, f'{name}: {count - kept} entries'
struct.pack_into('<IIQ', out, 8, kept, flags, len(out))
open(target, 'wb').write(out)
print(f'{target}: {kept} entries without {name}, {len(out)} bytes')
