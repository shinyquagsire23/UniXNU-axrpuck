# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Our drivers' code, constants and data in segments of their own (imported by build-axrpuck-gpu.py).

The kernel's own segments end at fixed neighbours in the kernel collection; on 2026-12-31 there were 2.5 KB left for code, 6 KB for
constants and 12 KB for data. The kexts that are left out leave megabytes between the others, and XnuPrelink puts these three segments
there (fileset_layout.py, DRIVER_SEGMENTS). The sections are renamed in the archive's objects: only those nobody looks up by name.
"""
import struct

SEGMENTS = {('__TEXT', '__text'): '__DRV_EXEC', ('__DATA_CONST', '__const'): '__DRV_CONST', ('__DATA', '__const'): '__DRV_CONST',
            ('__DATA', '__data'): '__DRV_DATA', ('__DATA', '__bss'): '__DRV_DATA'}
# configs/axrpuck_defconfig tells the linker that __DRV_EXEC is code (-segprot). The constants hold pointers, so they have to be linked
# writable; XnuPrelink makes them read-only.


def members(data):
    """(offset, size) of every member's contents in a BSD archive."""
    if data[:8] != b'!<arch>\n':
        raise ValueError('not an archive')
    at = 8
    while at < len(data):
        header = data[at:at + 60]
        if len(header) != 60 or header[58:] != b'`\n':
            raise ValueError(f'broken archive member at {at:#x}')
        size, name = int(header[48:58]), header[:16].strip()
        skip = int(name[3:]) if name.startswith(b'#1/') else 0
        yield at + 60 + skip, size - skip
        at += 60 + size + (size & 1)


def rename(data):
    """Renames the segments of the sections above in place; returns the bytes moved per segment."""
    moved = {}
    for base, size in members(data):
        if data[base:base + 4] != b'\xcf\xfa\xed\xfe':
            continue                                   # the symbol table
        if struct.unpack_from('<I', data, base + 12)[0] != 1:
            raise ValueError('an archive member is not an object file')
        commands, = struct.unpack_from('<I', data, base + 16)
        at = base + 32
        for _ in range(commands):
            command, length = struct.unpack_from('<II', data, at)
            if length < 8 or at + length > base + size:
                raise ValueError('a load command leaves its object')
            if command == 0x19:
                count, = struct.unpack_from('<I', data, at + 64)
                for section in range(at + 72, at + 72 + 80 * count, 80):
                    name, segment = (data[section + k:section + k + 16].rstrip(b'\0').decode() for k in (0, 16))
                    new = SEGMENTS.get((segment, name))
                    if new:
                        data[section + 16:section + 32] = new.encode().ljust(16, b'\0')
                        moved[new] = moved.get(new, 0) + struct.unpack_from('<Q', data, section + 40)[0]
            at += length
    return moved


def move(archive):
    data = bytearray(archive.read_bytes())
    moved = rename(data)
    if set(moved) != set(SEGMENTS.values()):
        raise ValueError(f'{archive}: expected sections for {sorted(set(SEGMENTS.values()))}, found {moved}')
    archive.write_bytes(data)
    return moved
