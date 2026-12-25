#!/usr/bin/env python3
"""net-ether-24A446.json: the class layouts of IONetworkingFamily that the puck's Wi-Fi controller is built on (axrpuck_net.py).

  gen-net-ether-fixture.py --unixnu <UniXNU checkout> --kernelcache <decompressed iPadOS 27 (24A446) kernelcache> [--check]

The collection carries no symbol names. Each class is found from its OSMetaClass constructor call (name string and instance size), its
vtable by the entry that returns that metaclass, its constructor by the reference to the vtable. Only addresses and pointer-authentication
diversities are written, no Apple code. The table's form follows UniXNU-sheng's gen-board-abi.py (BSD-2-Clause-Patent)."""
import argparse
import bisect
import hashlib
import json
import struct
import sys
from pathlib import Path

ENTRY = 'com.apple.iokit.IONetworkingFamily'
CLASSES = ('IOEthernetController', 'IOEthernetInterface', 'IONetworkMedium')
# IONetworkInterface: _backingIfnet, _reserved and, in the latter, subType, as the published headers lay them out.
FIELDS = {'backing_ifnet': 0x90, 'reserved': 0x108, 'sub_type': 0x118}
ATTACH_SLOT = 210   # attachToDataLinkLayer, which reads subType for the new ifnet
NATIVE_LINK_ADDRESS = 0xfffffff007004000
MASK = (1 << 64) - 1
OUTPUT = Path(__file__).resolve().parent / 'net-ether-24A446.json'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--unixnu', type=Path, required=True)
    parser.add_argument('--kernelcache', type=Path, required=True)
    parser.add_argument('--check', action='store_true', help='compare with the committed table instead of writing it')
    args = parser.parse_args()
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(args.unixnu.resolve() / 'kits/XnuPrelink'))
    from kc_image import Image
    raw = args.kernelcache.read_bytes()
    cache = Image(raw)
    fixups = cache.fixups()
    family = Image(raw, cache.entries[ENTRY][1])
    section = {(s['segment'], s['name']): s for s in family.sections}
    text = section['__TEXT_EXEC', '__text']
    words = struct.unpack(f'<{text["size"] // 4}I', family.read(text['va'], text['size'] & ~3))
    starts = sorted(a for a in family.function_starts() if text['va'] <= a < text['va'] + text['size'])

    def word(address):
        return words[(address - text['va']) // 4]

    def page(address, x):
        value = (x >> 5 & 0x7ffff) << 2 | x >> 29 & 3
        return (address & ~0xfff) + ((value - ((value >> 20) << 21)) << 12)

    references, sizes, registers = [], [], {}
    for i, x in enumerate(words):
        pc = text['va'] + 4 * i
        if x & 0x9f000000 == 0x90000000:
            registers[x & 31] = (page(pc, x), i)
        elif x & 0xffc00000 == 0x91000000 and (x >> 5 & 31) in registers:
            base, at = registers[x >> 5 & 31]
            if i - at < 16:
                references.append((pc, x & 31, base + (x >> 10 & 0xfff)))
        elif x & 0xffe0001f == 0x52800003:   # movz w3: the instance size
            sizes.append((pc, x >> 5 & 0xffff))

    def one(values, why):
        values = list(values)
        if len(values) != 1:
            raise SystemExit(f'{why}: {len(values)} found, expected one')
        return values[0]

    def returned(function):
        """The address a function of the form adrp x0; add x0; ret returns."""
        if not text['va'] <= function < text['va'] + text['size'] - 16:
            return None
        at = function + (4 if word(function) == 0xd503245f else 0)
        a, b, c = (word(at + 4 * i) for i in range(3))
        return page(at, a) + (b >> 10 & 0xfff) if a & 0x9f00001f == 0x90000000 and b & 0xffc003ff == 0x91000000 and c == 0xd65f03c0 else None

    const = section['__DATA_CONST', '__const']
    tables, at = {}, const['va']
    while at < const['va'] + const['size']:
        entries = []
        while at in fixups and fixups[at][1]:
            entries.append((fixups[at][0] & MASK, fixups[at][3]))
            at += 8
        if len(entries) > 7:
            tables.setdefault(returned(entries[7][0]), []).append((at - 8 * len(entries), entries))
        at += 8
    result = {'kernelcache_sha256': hashlib.sha256(raw).hexdigest(), 'collection_slide': hex(NATIVE_LINK_ADDRESS - cache.base), 'classes': {}}
    for name in CLASSES:
        cstrings = section['__TEXT', '__cstring']
        strings = b'\0' + family.read(cstrings['va'], cstrings['size'])
        string = cstrings['va'] + strings.index(b'\0' + name.encode() + b'\0')
        # The registration itself is the one call that names the metaclass object; the metaclass's own constructors get it as an argument.
        site, metaclass = one({(pc, v) for pc, register, value in references if value == string and register == 1
                               for at, r, v in references if r in (0, 19) and pc - 24 <= at < pc and
                               section['__DATA', '__common']['va'] <= v < section['__DATA', '__bss']['va']}, f'{name}: registration')
        size = next(value for pc, value in sizes if pc > site)
        start, entries = one(tables[metaclass], f'{name}: vtable')
        symbol = start - 16
        n = f'{len(name)}{name}'
        bindings = {f'__ZN{n}10gMetaClassE': hex(metaclass), f'__ZTV{n}': hex(symbol)}
        if name != 'IONetworkMedium':
            # The first function that stores the vtable is the constructor taking the metaclass; the destructor, which only passes control
            # to the superclass's, is the first function after it of that form.
            functions = [starts[bisect.bisect_right(starts, pc) - 1] for pc, _, value in references if value == symbol]
            constructor = min(functions)
            index = starts.index(constructor)
            if starts[index + 1] - constructor != 56 or word(constructor + 16) >> 26 != 0x25:
                raise SystemExit(f'{name}: not the constructor expected at {constructor:#x}')
            destructor = next(a for a in starts[index + 1:index + 4] if word(a) == 0xd503245f and word(a + 4) >> 26 == 5)
            bindings |= {f'__ZN{n}C2EPK11OSMetaClass': hex(constructor), f'__ZN{n}D2Ev': hex(destructor)}
        result['classes'][name] = {'vtable': hex(start), 'instance_size': hex(size), 'bindings': bindings,
                                   'slots': [[hex(t), hex(d)] for t, d in entries]}
    # IONetworkInterface's own table is the one the derived interface's metaclass does not return.
    parent = one((v for v in tables.values() if len(v[0][1]) == len(result['classes']['IOEthernetInterface']['slots']) and
                  v[0][0] != int(result['classes']['IOEthernetInterface']['vtable'], 16)), 'IONetworkInterface: vtable')[0][1]
    attach = parent[ATTACH_SLOT][0]
    body = words[(attach - text['va']) // 4:(starts[starts.index(attach) + 1] - text['va']) // 4]
    loads = {(x >> 22, (x >> 10 & 0xfff) * (8 if x >> 30 == 3 else 4)) for x in body if x >> 22 in (0b1111100101, 0b1011100101)}
    for wide, name in ((0b1111100101, 'backing_ifnet'), (0b1111100101, 'reserved'), (0b1011100101, 'sub_type')):
        if (wide, FIELDS[name]) not in loads:
            raise SystemExit(f'attachToDataLinkLayer does not load {name} at {FIELDS[name]:#x}')
    result['interface_fields'] = FIELDS
    body = json.dumps(result, indent=1) + '\n'
    if args.check:
        if OUTPUT.read_text() != body:
            raise SystemExit(f'{OUTPUT.name} differs')
        print(f'PASS: {OUTPUT.name} matches the collection')
        return
    OUTPUT.write_text(body)
    print({k: (len(v['slots']), v['instance_size'], v['bindings']) for k, v in result['classes'].items()})


if __name__ == '__main__':
    main()
