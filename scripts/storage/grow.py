#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Makes a copy of visionOS's Data larger, on a Mac, and says which blocks that changed (SHRINK.md).

  grow.py make BACKUP IMAGE     IMAGE: a larger disk with the backup's partition table and Data in it. What is new holds a pattern, because behind the old Data on the
                                puck anything may lie
  (then: hdiutil attach -nomount, diskutil apfs resizeContainer DISKs2 68715282432B, which must not be 0, fsck_apfs -n, hdiutil detach)
  grow.py diff BACKUP IMAGE CHANGE   the blocks that differ, for `area grow CHANGE` on the puck

BACKUP: the area as it lies on the puck, from its first block to the end of what is behind Data (4195077 blocks). Only read. The numbers are package/NiobeUfs.h's.
"""
import struct
import sys
import uuid
import zlib

BLOCK, AREA, DATA = 4096, 104996859, 104996864
SMALL, LARGE = 4194304, 16776192
DATA_SECTOR, EDGE = 34850816, 2048                      # of the disk; an edge is a MiB
MiB = 1 << 20
FILL = b'\xa5' * MiB


def sectors(blocks):
    return DATA_SECTOR + blocks * 8 + EDGE


def places(blocks):                                     # record, head, tail: blocks of the puck's disk
    return DATA + blocks, DATA + blocks + 256, DATA + blocks + 512


def read_at(f, offset, length):
    f.seek(offset)
    body = f.read(length)
    if len(body) != length:
        raise SystemExit('too short')
    return body


def header(edge, at, entries, blocks):
    """The GPT header at `at` in an edge, checked: its sectors are those of a disk with this Data."""
    h = bytearray(edge[at:at + 512])
    size, = struct.unpack_from('<I', h, 12)
    crc, = struct.unpack_from('<I', h, 16)
    check = bytearray(h[:size])
    check[16:20] = bytes(4)
    table = edge[entries:entries + 128 * 128]
    if h[:8] != b'EFI PART' or zlib.crc32(check) != crc or zlib.crc32(table) != struct.unpack_from('<I', h, 88)[0] or struct.unpack_from('<II', h, 80) != (128, 128):
        raise SystemExit('not the partition table expected')
    if struct.unpack_from('<QQ', table, 128 + 32) != (DATA_SECTOR, DATA_SECTOR + blocks * 8 - 1):
        raise SystemExit('Data is not where it is expected')
    return h, bytearray(table)


def edges(head, tail):
    """The first and the last MiB of the larger disk. Data's partition is as before: macOS makes it larger together with what is in it."""
    end, new = sectors(SMALL), sectors(LARGE)
    first, table = header(head, 512, 1024, SMALL)
    second, table2 = header(tail, MiB - 512, MiB - 512 - 128 * 128, SMALL)
    if table != table2 or struct.unpack_from('<QQ', first, 24) != (1, end - 1) or struct.unpack_from('<QQ', second, 24) != (end - 1, 1):
        raise SystemExit('the two partition tables differ')
    usable = struct.unpack_from('<Q', first, 48)[0] + new - end
    out = []
    for h, here, other, at in ((first, 1, new - 1, 2), (second, new - 1, 1, new - 33)):
        struct.pack_into('<QQ', h, 24, here, other)
        struct.pack_into('<Q', h, 48, usable)
        struct.pack_into('<Q', h, 72, at)
        struct.pack_into('<I', h, 88, zlib.crc32(table))
        struct.pack_into('<I', h, 16, 0)
        struct.pack_into('<I', h, 16, zlib.crc32(h[:struct.unpack_from('<I', h, 12)[0]]))
        out.append(bytes(h))
    head, tail = bytearray(head), bytearray(tail)
    size, = struct.unpack_from('<I', head, 446 + 12)    # the protective MBR
    if head[510:512] == b'\x55\xaa' and size == end - 1:
        struct.pack_into('<I', head, 446 + 12, new - 1)
    head[512:1024], head[1024:1024 + len(table)] = out[0], table
    tail[MiB - 512:], tail[MiB - 512 - len(table):MiB - 512] = out[1], table
    return bytes(head), bytes(tail)


def mix(h, body):                                       # NiobeUfs.h's checksum
    for w, in struct.iter_unpack('<Q', body):
        h = (h ^ w) * 0x9e3779b97f4a7c15 & (1 << 64) - 1
        h ^= h >> 29
    return h


def backup(f):
    """(partition GUID, head, tail, the record's checksum of the system), all checked."""
    marker = read_at(f, 0, BLOCK)
    if struct.unpack_from('<8sIIIII', marker) != (b'AXRPDATA', 1, AREA, 16777216, DATA, SMALL) or zlib.crc32(marker[:64]) != struct.unpack_from('<I', marker, 64)[0]:
        raise SystemExit('no marker of Data in the backup')
    record, head, tail = (read_at(f, (at - AREA) * BLOCK, n) for at, n in zip(places(SMALL), (BLOCK, MiB, MiB)))
    magic, one, at, size, sum1, sum2, system, crc = struct.unpack_from('<8sIIQQQQI', record)
    if (magic, one, at, size) != (b'AXRPDISK', 1, places(SMALL)[1], sectors(SMALL)) or crc != zlib.crc32(record[:48]) or (sum1, sum2) != (mix(1, head), mix(1, tail)):
        raise SystemExit('no record of the disk in the backup')
    return marker[32:48], head, tail, system


def make(source, image):
    with open(source, 'rb') as f, open(image, 'xb') as out:
        guid, head, tail, _ = backup(f)
        head, tail = edges(head, tail)
        if head[1024 + 128 + 16:1024 + 128 + 32] != guid:
            raise SystemExit('the marker belongs to another disk')
        out.truncate(sectors(LARGE) * 512)
        out.write(head)
        out.seek(DATA_SECTOR * 512)
        f.seek((DATA - AREA) * BLOCK)
        for i in range(LARGE * BLOCK // MiB):
            out.write(read_at(f, (DATA - AREA) * BLOCK + i * MiB, MiB) if i < SMALL * BLOCK // MiB else FILL)
        out.write(tail)
    print('Data', uuid.UUID(bytes_le=bytes(guid)), 'in a disk of', sectors(LARGE), 'sectors')


def diff(source, image, change):
    entries = []

    def compare(at, was, comes, known):
        for i in range(0, len(comes), BLOCK):
            if was[i:i + BLOCK] != comes[i:i + BLOCK]:
                entries.append((at + i // BLOCK, zlib.crc32(was[i:i + BLOCK]), comes[i:i + BLOCK], known))

    with open(source, 'rb') as f, open(image, 'rb') as g:
        guid, head, tail, system = backup(f)
        for i in range(LARGE * BLOCK // MiB):
            known = i < SMALL * BLOCK // MiB
            compare(DATA + i * 256, read_at(f, (DATA - AREA) * BLOCK + i * MiB, MiB) if known else FILL, read_at(g, DATA_SECTOR * 512 + i * MiB, MiB), known)
            if len(entries) > 200000:
                raise SystemExit('far more has changed than a larger size explains')
        head, tail = read_at(g, 0, MiB), read_at(g, (sectors(LARGE) - EDGE) * 512, MiB)
        header(head, 512, 1024, LARGE), header(tail, MiB - 512, MiB - 512 - 128 * 128, LARGE)
    at = places(LARGE)
    record = struct.pack('<8sIIQQQQ', b'AXRPDISK', 1, at[1], sectors(LARGE), mix(1, head), mix(1, tail), system)
    record = (record + struct.pack('<I', zlib.crc32(record))).ljust(BLOCK, b'\0')
    behind = [(at[0], record)] + [(first + i, body[i * BLOCK:(i + 1) * BLOCK]) for first, body in ((at[1], head), (at[2], tail)) for i in range(256)]
    entries += [(where, 0, body, 0) for where, body in behind]
    with open(change, 'xb') as out:
        out.write(struct.pack('<8sIIII', b'AXRPGROW', 1, len(entries), SMALL, LARGE) + guid)
        for where, was, body, known in entries:
            out.write(struct.pack('<IIII', where, was, zlib.crc32(body), known) + body)
    print(len(entries), 'blocks,', sum(e[3] for e in entries), 'of them in the old Data,', len(behind), 'behind the new one')


if __name__ == '__main__':
    if len(sys.argv) == 4 and sys.argv[1] == 'make':
        make(*sys.argv[2:])
    elif len(sys.argv) == 5 and sys.argv[1] == 'diff':
        diff(*sys.argv[2:])
    else:
        raise SystemExit(__doc__)
