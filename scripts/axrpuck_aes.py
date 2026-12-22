"""UniXNU's software AES-CBC provider (drivers/SoftwareAES, NativeAES) for build-axrpuck-gpu.py, bound to the original IOAESAccelerator
of the iPadOS 27 (24A446) collection. The binding method is UniXNU-sheng's (scripts/build-gop-legacy-display-27.py, macOS): every entry
of the owned vtable must carry the pointer-authentication diversity of the original slot, and an original method is bound to the
original entry of its slot. software-aes-24A446.json holds that vtable, read from the collection."""
import json
import subprocess
from pathlib import Path

import axrpuck_hid

HERE = Path(__file__).resolve().parent
BASE_SLOTS = 168                                  # IOService's vtable in this kernel
KERNEL_TEXT = 0xfffffe000b000000                  # slot targets below are in the collection's kexts: the original's own overrides
FAMILY = ('19IOCryptoAccelerator', '16IOAESAccelerator')


def require(value, why):
    if not value:
        raise SystemExit('axrpuck_aes: ' + why)


def build(compile_board, record, source, out, triple):
    """Compiles the driver; returns the objects to link. Its static initializer becomes the global __GLOBAL__sub_I_NativeAES.cpp and
    does not run at boot: the superclass exists only once IOCryptoAcceleratorFamily is loaded (package/AxrpuckAes.cpp)."""
    out.mkdir(parents=True, exist_ok=True)
    abi = json.loads((HERE / 'software-aes-24A446.json').read_text())
    usb = json.loads((HERE / 'usb-xhci-24A446.json').read_text())
    require(abi['kernelcache_sha256'] == usb['kernelcache_sha256'], 'table of the same collection')
    require(int(abi['instance_size'], 16) == 0x120, 'IOAESAccelerator instance size of OriginalAESABI.h')
    slide = int(abi['collection_slide'], 16)
    slots = [(int(t, 16), int(d, 16)) for t, d in abi['slots']]
    obj = out / 'NativeAES.o'
    compile_board(record, source, obj, ['-DNATIVE_AES_DARWIN26=1'])
    raw = obj.read_bytes()
    symbols, sections = axrpuck_hid.load(raw)
    bindings = {n: int(v, 16) + slide for n, v in abi['bindings'].items()}
    table = '__ZTV9NativeAES'
    entries = axrpuck_hid.vtable(raw, symbols, sections, table, len(slots) + 1)
    require(all(entries[:-1]) and not entries[-1], f'{table}: exactly the {len(slots)} IOAESAccelerator entries')
    for i, (name, word) in enumerate(entries[:-1]):
        require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == slots[i][1],
                f'{table} slot {i} ({name}) signed with the original diversity {slots[i][1]:#x}')
        if any(c in name for c in FAMILY):
            require(slots[i][0] < KERNEL_TEXT, f'{table} slot {i} ({name}) is the family\'s')
            require(bindings.setdefault(name, slots[i][0] + slide) == slots[i][0] + slide, f'{name}: one original address')
        elif not name.startswith(('__ZN9NativeAES', '__ZNK9NativeAES')):
            require(i < BASE_SLOTS and slots[i][0] >= KERNEL_TEXT, f'{table} slot {i} ({name}) is inherited from IOService')
    used = {n for n, _, k in symbols if k == 1 and any(c in n for c in FAMILY)}
    require(used <= set(bindings), f'every import bound: {sorted(used - set(bindings))}')
    llvm = Path(subprocess.run(['brew', '--prefix', 'llvm'], check=True, capture_output=True, text=True).stdout.strip()) / 'bin'
    late = out / 'NativeAES.late.o'
    subprocess.run([str(llvm / 'llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
                    '--globalize-symbol=__GLOBAL__sub_I_NativeAES.cpp', str(obj), str(late)], check=True)
    objects = [late]
    text, addresses = '.text\n.p2align 2\n', ''
    for name in sorted(used):
        if name.endswith('10gMetaClassE') or name.startswith('__ZTV'):
            addresses += f'.globl {name}\n.set {name}, {bindings[name]:#x}\n'
        else:
            addresses += f'.globl {name}.original\n.set {name}.original, {bindings[name]:#x}\n'
            text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    phone = subprocess.run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], check=True, capture_output=True, text=True).stdout.strip()
    for stem, body in (('aes-bindings', text), ('aes-addresses', addresses)):
        (out / (stem + '.S')).write_text(body)
        subprocess.run(['xcrun', 'clang', '-target', triple, '-isysroot', phone, '-c', str(out / (stem + '.S')), '-o',
                        str(out / (stem + '.o'))], check=True)
        objects.append(out / (stem + '.o'))
    print(f'axrpuck_aes: {len(used)} original bindings; {table} matches the original {len(slots)} diversities')
    return objects
