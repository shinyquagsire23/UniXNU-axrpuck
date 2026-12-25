"""The puck's Wi-Fi interface classes (package/AxrpuckWlan.cpp), compiled against Apple's published IONetworkingFamily headers and bound to
the collection's IOEthernetController and IOEthernetInterface (net-ether-24A446.json, from gen-net-ether-fixture.py). Used by
axrpuck_wireless.py when the Wi-Fi driver is linked. The method is axrpuck_hid.py's and UniXNU-sheng's (build-gop-legacy-display-27.py):
every entry of an owned vtable must carry the pointer-authentication diversity of the original slot, and an original method is bound to the
original entry of its slot.

  AXRPUCK_IONETWORKING   https://github.com/apple-oss-distributions/IONetworkingFamily at tag IONetworkingFamily-188; nothing is fetched"""
import json
import re
import shutil
import struct
import subprocess
from pathlib import Path

import axrpuck_hid

HERE = Path(__file__).resolve().parent
REVISION = 'bb910e2b458939f6b1f53c0fa6907f258b431ea4'
OWNED = {'AxrpuckWlanController': 'IOEthernetController', 'AxrpuckWlanInterface': 'IOEthernetInterface'}
FAMILY = tuple(f'{len(c)}{c}' for c in ('IONetworkController', 'IOEthernetController', 'IONetworkInterface', 'IOEthernetInterface', 'IONetworkMedium',
                                       'IOOutputQueue'))
# Virtual calls on an IONetworkMedium, whose vtable no owned class repeats: the diversity the call signs with must be the original's.
MEDIUM_CALLS = {'_ZN15IONetworkMedium4initEjyjjPKc': None, '_ZNK15IONetworkMedium7getNameEv': None}


def require(value, why):
    if not value:
        raise SystemExit('axrpuck_net: ' + why)


def build(compile_board, record, source, out, triple, headers):
    out.mkdir(parents=True, exist_ok=True)
    abi = json.loads((HERE / 'net-ether-24A446.json').read_text())
    reference = json.loads((HERE / 'hid-device-24A446.json').read_text())
    require(abi['kernelcache_sha256'] == reference['kernelcache_sha256'], 'table of the same collection')
    display = json.loads((HERE / 'legacy-display-24A446.json').read_text())
    pure = int(display['pure_target'] if 'pure_target' in display else display['slots'][214][0], 16)
    slide = int(abi['collection_slide'], 16)
    classes = {name: {'slots': [(int(t, 16), int(d, 16)) for t, d in c['slots']], 'size': c['instance_size'],
                      'bindings': {n: int(v, 16) + slide for n, v in c['bindings'].items()}} for name, c in abi['classes'].items()}
    include = out / 'include/IOKit/network'
    shutil.rmtree(out / 'include', ignore_errors=True)
    include.mkdir(parents=True)
    for header in sorted(headers.glob('*.h')):
        shutil.copyfile(header, include / header.name)
    obj = out / (source.stem + '.o')
    compile_board(record, source, obj, ['-I', str(out / 'include'), '-D__PRIVATE_SPI__',
                                        f'-DAXRPUCK_ETHERNET_CONTROLLER_SIZE={classes["IOEthernetController"]["size"]}',
                                        f'-DAXRPUCK_ETHERNET_INTERFACE_SIZE={classes["IOEthernetInterface"]["size"]}'])
    raw = obj.read_bytes()
    symbols, sections = axrpuck_hid.load(raw)
    defined = {n for n, _, k in symbols if k != 1}
    needed = {n for n, _, k in symbols if k == 1 and any(c in n for c in FAMILY)}
    bindings = {}
    for owned, base in OWNED.items():
        slots = classes[base]['slots']
        bindings.update(classes[base]['bindings'])
        table = f'__ZTV{len(owned)}{owned}'
        entries = axrpuck_hid.vtable(raw, symbols, sections, table, len(slots) + 1)
        require(all(entries[:-1]) and not entries[-1], f'{table}: exactly the {len(slots)} {base} entries')
        overridden = {}
        for i, (name, word) in enumerate(entries[:-1]):
            require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == slots[i][1],
                    f'{table} slot {i} ({name}) signed with the original diversity {slots[i][1]:#x}')
            own = re.match(rf'__ZNK?{len(owned)}{owned}(.*)', name)
            if own:
                overridden[own[1]] = i
            elif any(c in name for c in FAMILY):
                require(slots[i][0] != pure, f'{table} slot {i} ({name}): the abstract original slot is implemented')
                require(bindings.setdefault(name, slots[i][0] + slide) == slots[i][0] + slide, f'{table} slot {i} ({name}) is one original entry')
                needed.add(name)
        # A qualified call of the base class's method that this class overrides.
        for name in needed - set(bindings):
            call = re.match(rf'__ZNK?{len(base)}{base}(.*)', name)
            if call and call[1] in overridden:
                bindings[name] = slots[overridden[call[1]]][0] + slide
    needed -= defined
    require(not needed - set(bindings), 'no original for ' + ', '.join(sorted(needed - set(bindings))))
    discriminator = axrpuck_hid.discriminator_function()
    diversities = [d for _, d in classes['IONetworkMedium']['slots']]
    for name in MEDIUM_CALLS:
        require(diversities.count(discriminator(name)) == 1, f'{name}: one slot of the original IONetworkMedium')
    # setInterfaceSubType, compiled from the published source: ldr ifnet, ldr reserved, str subType at the collection's offsets.
    fields = abi['interface_fields']
    at = next(v for n, v, _ in symbols if n == '__ZN18IONetworkInterface19setInterfaceSubTypeEj')
    offset = next(f + at - va for va, size, f, _, _ in sections if va <= at < va + size)
    code = struct.unpack_from('<8I', raw, offset)
    for opcode, field in ((0xf9400000 | fields['backing_ifnet'] // 8 << 10, 'backing_ifnet'), (0xf9400000 | fields['reserved'] // 8 << 10, 'reserved'),
                          (0xb9000001 | fields['sub_type'] // 4 << 10, 'sub_type')):
        mask = 0xffffffe0 if field != 'sub_type' else 0xfffffc1f
        require(any(w & mask == opcode & mask for w in code), f'setInterfaceSubType uses {field} at {fields[field]:#x}')
    text, addresses = '.text\n.p2align 2\n', ''
    for name in sorted(needed):
        if name.endswith('10gMetaClassE') or name.startswith('__ZTV'):
            addresses += f'.globl {name}\n.set {name}, {bindings[name]:#x}\n'
        else:
            addresses += f'.globl {name}.original\n.set {name}.original, {bindings[name]:#x}\n'
            text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    llvm = Path(subprocess.run(['brew', '--prefix', 'llvm'], check=True, capture_output=True, text=True).stdout.strip()) / 'bin'
    late = out / (source.stem + '.late.o')
    subprocess.run([str(llvm / 'llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
                    f'--globalize-symbol=__GLOBAL__sub_I_{source.name}', str(obj), str(late)], check=True)
    objects = [late]
    phone = subprocess.run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], check=True, capture_output=True, text=True).stdout.strip()
    for stem, body in (('net-bindings', text), ('net-addresses', addresses)):
        (out / (stem + '.S')).write_text(body)
        subprocess.run(['xcrun', 'clang', '-target', triple, '-isysroot', phone, '-c', str(out / (stem + '.S')), '-o',
                        str(out / (stem + '.o'))], check=True)
        objects.append(out / (stem + '.o'))
    print(f'axrpuck_net: {len(needed)} original IONetworkingFamily bindings; ' +
          ', '.join(f'{o} matches the {len(classes[b]["slots"])} entries of {b}' for o, b in OWNED.items()))
    return objects
