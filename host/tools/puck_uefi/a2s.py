#!/usr/bin/env python3
"""Names for addresses in visionOS's shared cache, from ipsw's index alone, so without the cache at hand: a2s.py INDEX ADDRESS ...
The index (tmp/dev/dsc.a2s): "A2S\\2", number of symbols, bytes of names, then address and place of the name of each, by address."""
import mmap
import re
import struct
import sys


class Index:
    def __init__(self, path):
        with open(path, 'rb') as file:
            self.map = mmap.mmap(file.fileno(), 0, access=mmap.ACCESS_READ)
        magic, self.count, self.bytes = struct.unpack_from('<4sII', self.map)
        self.names = 12 + 12 * self.count
        if magic != b'A2S\2' or self.names + self.bytes != len(self.map):
            sys.exit(f'{path}: not the index this knows')

    def record(self, i):
        return struct.unpack_from('<QI', self.map, 12 + 12 * i)

    def name(self, address):
        low, high = 0, self.count
        while low < high:
            middle = (low + high) // 2
            low, high = (middle + 1, high) if self.record(middle)[0] <= address else (low, middle)
        if not low:
            return hex(address)
        start, at = self.record(low - 1)
        end = self.record(low)[1] if low < self.count else self.bytes
        text = self.map[self.names + at:self.names + end].split(b'\0')[0].decode('latin1')
        return f'{text} + {address - start}' if address - start < 1 << 20 else hex(address)


if __name__ == '__main__':
    index = Index(sys.argv[1])
    for a in sys.argv[2:]:
        print(a, index.name(int(a, 16)))
