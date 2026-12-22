"""The board's AppleUSBXHCI subclass (package/AxrpuckUsbHost.cpp), for build-axrpuck-gpu.py: compiled against a header generated from
usb-xhci-24A446.json and bound to the original AppleUSBXHCI of the iPadOS 27 (24A446) collection. Method and ABI table from
UniXNU-sheng's scripts/build-gop-legacy-display-27.py: every entry of the owned vtable must carry the pointer-authentication diversity
of the original slot, an original method is bound to the original entry of its slot, and a slot the original overrides must not fall
back to IOService's."""
import json
import subprocess
from pathlib import Path

import axrpuck_hid

HERE = Path(__file__).resolve().parent
BASE_SLOTS = 168                                  # IOService's vtable in this kernel
KERNEL_TEXT = 0xfffffe000b000000                  # slot targets below are in the collection's kexts: the original's own overrides
MACROS = {188: 'XHCI_DESIRED_POWER', 315: 'XHCI_READ64', 317: 'XHCI_WRITE64'}
# The IOService methods the original overrides, declared so that the owned vtable reaches them.
OVERRIDES = '''
 void free() override;
 bool init(OSDictionary *properties=nullptr) override;
 IOReturn setProperties(OSObject *) override;
 bool didTerminate(IOService *,IOOptionBits,bool *) override;
 void systemWillShutdown(IOOptionBits) override;
 void registerService(IOOptionBits options=0) override;
 bool start(IOService *) override;
 void stop(IOService *) override;
 bool open(IOService *,IOOptionBits options=0,void *arg=nullptr) override;
 void close(IOService *,IOOptionBits options=0) override;
 bool handleOpen(IOService *,IOOptionBits,void *) override;
 void handleClose(IOService *,IOOptionBits) override;
 bool handleIsOpen(const IOService *) const override;
 bool terminate(IOOptionBits options=0) override;
 bool matchPropertyTable(OSDictionary *,SInt32 *) override;
 bool attach(IOService *) override;
 IOWorkLoop *getWorkLoop() const override;
 IOReturn message(UInt32,IOService *,void *arg=nullptr) override;
 void PMstop() override;
 IOReturn setPowerState(unsigned long,IOService *) override;
 unsigned long maxCapabilityForDomainState(IOPMPowerFlags) override;
 unsigned long initialPowerStateForDomainState(IOPMPowerFlags) override;
 IOReturn powerStateWillChangeTo(IOPMPowerFlags,unsigned long,IOService *) override;
 IOReturn powerStateDidChangeTo(IOPMPowerFlags,unsigned long,IOService *) override;
'''


def require(value, why):
    if not value:
        raise SystemExit('axrpuck_xhci: ' + why)


def header(abi, slots, methods):
    size = int(abi['instance_size'], 16)
    text = '// Generated from usb-xhci-24A446.json; opaque private storage only.\n#pragma once\n#include <IOKit/IOService.h>\n'
    text += ''.join(f'#define {macro} {methods[slot]["name"]}\n' for slot, macro in MACROS.items())
    text += 'class AppleUSBXHCI : public IOService {\n OSDeclareAbstractStructors(AppleUSBXHCI)\n'
    text += f' unsigned char originalPrivate[{size:#x}-sizeof(IOService)];\npublic:{OVERRIDES}'
    for i in range(BASE_SLOTS, len(slots)):
        text += f' virtual {methods[i]["returns"]} {methods[i]["name"]}({methods[i]["parameters"]});\n'
    return text + f'}};\nstatic_assert(sizeof(AppleUSBXHCI)=={size:#x},"Original controller instance size");\n'


def build(compile_board, record, source, out, triple):
    """Compiles the source; returns the objects to link. The static initializer becomes the global __GLOBAL__sub_I_<file> and does not
    run at boot: the superclass exists only once the AppleUSBXHCI kext is loaded."""
    out.mkdir(parents=True, exist_ok=True)
    abi = json.loads((HERE / 'usb-xhci-24A446.json').read_text())
    slide = int(abi['collection_slide'], 16)
    slots = [(int(t, 16), int(d, 16)) for t, d in abi['slots']]
    methods = {int(k): v for k, v in abi['methods'].items()}
    diversities = {}
    for i, (_, d) in enumerate(slots):
        diversities.setdefault(d, []).append(i)
    (out / 'OriginalUsbXhciABI.h').write_text(header(abi, slots, methods))
    obj = out / (source.stem + '.o')
    compile_board(record, source, obj, ['-I', str(out)])
    raw = obj.read_bytes()
    symbols, sections = axrpuck_hid.load(raw)
    bindings = {n: int(v, 16) + slide for n, v in abi['bindings'].items()}
    table = '__ZTV11AxrpuckXhci'
    entries = axrpuck_hid.vtable(raw, symbols, sections, table, len(slots))
    require(all(entries), f'{table}: at least the {len(slots)} AppleUSBXHCI entries')
    for i, (name, word) in enumerate(entries):
        require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == slots[i][1],
                f'{table} slot {i} ({name}) signed with the original diversity {slots[i][1]:#x}')
        if '12AppleUSBXHCI' in name:
            require(bindings.setdefault(name, slots[i][0] + slide) == slots[i][0] + slide, f'{name}: one original address')
        elif not name.startswith(('__ZN11AxrpuckXhci', '__ZNK11AxrpuckXhci')):
            require(i < BASE_SLOTS, f'{table} slot {i} ({name}) is inherited from IOService')
            require(slots[i][0] >= KERNEL_TEXT, f'{table} slot {i} ({name}) reaches the original override')
    discriminator = axrpuck_hid.discriminator_function()
    for name in sorted({n for n, _, k in symbols if k == 1 and '12AppleUSBXHCI' in n} - set(bindings)):
        matches = diversities.get(discriminator(name[1:]), [])
        require(len(matches) == 1, f'{name}: one original slot with its discriminator')
        bindings[name] = slots[matches[0]][0] + slide
    llvm = Path(subprocess.run(['brew', '--prefix', 'llvm'], check=True, capture_output=True, text=True).stdout.strip()) / 'bin'
    late = out / (source.stem + '.late.o')
    subprocess.run([str(llvm / 'llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
                    f'--globalize-symbol=__GLOBAL__sub_I_{source.name}', str(obj), str(late)], check=True)
    objects = [late]
    data = {'__ZN12AppleUSBXHCI10gMetaClassE', '__ZTV12AppleUSBXHCI'}
    text, addresses = '.text\n.p2align 2\n', ''
    for name, va in sorted(bindings.items()):
        if name in data:
            addresses += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            addresses += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    phone = subprocess.run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], check=True, capture_output=True, text=True).stdout.strip()
    for stem, body in (('xhci-bindings', text), ('xhci-addresses', addresses)):
        (out / (stem + '.S')).write_text(body)
        subprocess.run(['xcrun', 'clang', '-target', triple, '-isysroot', phone, '-c', str(out / (stem + '.S')), '-o',
                        str(out / (stem + '.o'))], check=True)
        objects.append(out / (stem + '.o'))
    print(f'axrpuck_xhci: {len(bindings)} original AppleUSBXHCI bindings; {table} matches the original diversities')
    return objects
