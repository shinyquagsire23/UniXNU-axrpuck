#!/usr/bin/env python3
"""Copy a thin 64-bit Mach-O and make it load one more library.

  inject-dylib.py IN OUT /path/of/library.dylib

Adds a weak load command in the padding after the last one and writes the new hash of the pages it touched into every CodeDirectory, so
identifier, entitlements and flags stay the originals'. Prints the CDHash OUT has now; it must go into the trust cache (make-ram-trust.py
--cdhash). OUT is made from Apple's file: never commit it."""
import hashlib
import struct
import sys
from pathlib import Path

LC_LOAD_WEAK_DYLIB, LC_CODE_SIGNATURE, LC_SEGMENT_64 = 0x80000018, 0x1d, 0x19
HASHES = {1: ('sha1', 20), 2: ('sha256', 32), 3: ('sha256', 20), 4: ('sha384', 48)}


def commands(data):
    count, = struct.unpack_from('<I', data, 16)
    at = 32
    for _ in range(count):
        cmd, size = struct.unpack_from('<II', data, at)
        yield cmd, at, size
        at += size


def code_directories(data):
    at, size = next(struct.unpack_from('<II', data, o + 8) for c, o, _ in commands(data) if c == LC_CODE_SIGNATURE)
    magic, _, count = struct.unpack_from('>III', data, at)
    if magic != 0xfade0cc0:
        sys.exit('no embedded signature')
    for i in range(count):
        kind, offset = struct.unpack_from('>II', data, at + 12 + 8 * i)
        if struct.unpack_from('>I', data, at + offset)[0] == 0xfade0c02:
            yield kind, at + offset


def pages(data, directory):
    """(file offset of the hash, page start, page end) of every code page, and the hash function"""
    hash_offset, _, _, slots, limit = struct.unpack_from('>IIIII', data, directory + 16)
    hash_size, hash_type, _, shift = struct.unpack_from('BBBB', data, directory + 36)
    name, size = HASHES[hash_type]
    assert size == hash_size
    step = 1 << shift
    digest = lambda start, end: hashlib.new(name, data[start:end]).digest()[:size]
    return [(directory + hash_offset + n * size, n * step, min((n + 1) * step, limit)) for n in range(slots)], digest, size


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    data, library = bytearray(Path(sys.argv[1]).read_bytes()), sys.argv[3].encode()
    if struct.unpack_from('<I', data)[0] != 0xfeedfacf:
        sys.exit('not a thin 64-bit Mach-O')
    if library in data:
        sys.exit('that library is loaded already')
    for _, directory in code_directories(data):
        slots, digest, size = pages(data, directory)
        bad = [start for at, start, end in slots if data[at:at + size] != digest(start, end)]
        if bad:
            sys.exit(f'the signature does not match the file before the change (page {bad[0]:#x})')
    count, used = struct.unpack_from('<II', data, 16)
    end = 32 + used
    first = min(struct.unpack_from('<I', data, o + 72 + 80 * n + 48)[0] for c, o, _ in commands(data) if c == LC_SEGMENT_64
                for n in range(struct.unpack_from('<I', data, o + 64)[0]) if struct.unpack_from('<I', data, o + 72 + 80 * n + 48)[0])
    command = struct.pack('<IIIIII', LC_LOAD_WEAK_DYLIB, 0, 24, 2, 0x10000, 0x10000) + library + b'\0'
    command += bytes(-len(command) % 8)
    command = command[:4] + struct.pack('<I', len(command)) + command[8:]
    if end + len(command) > first or any(data[end:end + len(command)]):
        sys.exit(f'no room: load commands end at {end:#x}, the first section starts at {first:#x}')
    data[end:end + len(command)] = command
    struct.pack_into('<II', data, 16, count + 1, used + len(command))
    result = {}
    for kind, directory in code_directories(data):
        slots, digest, size = pages(data, directory)
        for at, start, stop in slots:
            if start < end + len(command):
                data[at:at + size] = digest(start, stop)
        length, = struct.unpack_from('>I', data, directory + 4)
        name = HASHES[data[directory + 37]][0]
        result[kind] = hashlib.new(name, data[directory:directory + length]).hexdigest()[:40]
    Path(sys.argv[2]).write_bytes(data)
    Path(sys.argv[2]).chmod(0o755)
    print(result[max(result)] if len(result) > 1 else next(iter(result.values())))


if __name__ == '__main__':
    main()
