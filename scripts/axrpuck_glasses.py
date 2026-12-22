"""The glasses' USB client (package/AxrpuckGlassesUsb.cpp), for build-axrpuck-gpu.py: compiled against the public IOUSBHostFamily headers
of Xcode's Kernel.framework, whose virtual methods it calls. The headers must describe the classes of the iPadOS 27 (24A446) collection:
a probe subclass is compiled with the same flags, and every entry of its two vtables must carry the pointer-authentication diversity the
collection has in that slot (usb-host-24A446.json: the diversities only, found by their sequence in the collection)."""
import json
import subprocess
from pathlib import Path

import axrpuck_hid

HERE = Path(__file__).resolve().parent
PROBE = '''#pragma clang diagnostic ignored "-Weverything"
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/usb/IOUSBHostPipe.h>
class PipeProbe : public IOUSBHostPipe {OSDeclareDefaultStructors(PipeProbe)};
class InterfaceProbe : public IOUSBHostInterface {OSDeclareDefaultStructors(InterfaceProbe)};
OSDefineMetaClassAndStructors(PipeProbe, IOUSBHostPipe)
OSDefineMetaClassAndStructors(InterfaceProbe, IOUSBHostInterface)
'''
TABLES = {'IOUSBHostPipe': '__ZTV9PipeProbe', 'IOUSBHostInterface': '__ZTV14InterfaceProbe'}


def build(compile_board, record, source, out):
    out.mkdir(parents=True, exist_ok=True)
    sdk = subprocess.run(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], check=True, capture_output=True, text=True).stdout.strip()
    # After the kernel's own headers: only IOKit/usb comes from here.
    headers = ['-idirafter', sdk + '/System/Library/Frameworks/Kernel.framework/Headers']
    probe = out / 'usb-probe.cpp'
    probe.write_text(PROBE)
    compile_board(record, probe, out / 'usb-probe.o', headers)
    raw = (out / 'usb-probe.o').read_bytes()
    symbols, sections = axrpuck_hid.load(raw)
    for name, expected in json.loads((HERE / 'usb-host-24A446.json').read_text())['diversities'].items():
        entries = axrpuck_hid.vtable(raw, symbols, sections, TABLES[name], len(expected) + 1)
        axrpuck_hid.require(all(entries[:-1]) and entries[-1] is None, f'{name}: {len(expected)} virtual methods')
        for i, ((method, word), diversity) in enumerate(zip(entries, expected)):
            axrpuck_hid.require((word >> 32) & 0xffff == diversity, f'{name} slot {i} ({method}): the collection has {diversity:#x}')
    obj = out / (source.stem + '.o')
    compile_board(record, source, obj, headers)
    print('axrpuck_glasses: the USB headers match the collection\'s IOUSBHostInterface and IOUSBHostPipe')
    return [obj]
