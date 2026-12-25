"""The board's IOHIDDevice subclasses, for build-axrpuck-gpu.py: compiled against the public IOHIDFamily headers and bound to the
original IOHIDDevice of the iPadOS 27 (24A446) collection. Method and ABI table (hid-device-24A446.json) from UniXNU-sheng's
scripts/build-gop-legacy-display-27.py: every entry of an owned vtable must carry the pointer-authentication diversity of the original
slot, and an original method is bound to the original entry of its slot."""
import json
import re
import shutil
import struct
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent


def require(value, why):
    if not value:
        raise SystemExit('axrpuck_hid: ' + why)


def discriminator_function():
    """The one of build-axrpuck-legacy-display.py (clang ptrauth_string_discriminator)."""
    text = (HERE / 'build-axrpuck-legacy-display.py').read_text()
    source = text[text.index('def discriminator(name):'):]
    source = source[:source.index('\n\n\n')]
    scope = {'struct': struct}
    exec(source, scope)
    return scope['discriminator']


def load(raw):
    """Symbols [(name, value, type)] and sections of an arm64e relocatable object."""
    magic, cpu, _, _, count = struct.unpack_from('<5I', raw)
    require(magic == 0xfeedfacf and cpu == 0x100000c, 'arm64 Mach-O object')
    sections, symbols, offset = [], [], 32
    for _ in range(count):
        command, size = struct.unpack_from('<2I', raw, offset)
        if command == 0x19:
            for i in range(struct.unpack_from('<I', raw, offset + 64)[0]):
                at = offset + 72 + 80 * i
                sections.append((*struct.unpack_from('<QQI', raw, at + 32), *struct.unpack_from('<2I', raw, at + 56)))
        elif command == 2:
            table, number, strings, _ = struct.unpack_from('<4I', raw, offset + 8)
            for i in range(number):
                name, kind, _, _, value = struct.unpack_from('<IBBHQ', raw, table + i * 16)
                symbols.append((raw[strings + name:raw.index(b'\0', strings + name)].decode(), value, kind))
        offset += size
    return symbols, sections


def vtable(raw, symbols, sections, name, count):
    """[(symbol, signed word)] of the first count entries (authenticated pointer relocations)."""
    at = next(v for n, v, _ in symbols if n == name)
    entries = {}
    for va, size, fileoff, relocations, number in sections:
        if va <= at < va + size:
            for i in range(number):
                offset, bits = struct.unpack_from('<2I', raw, relocations + i * 8)
                if bits >> 27 & 1 and bits >> 25 & 3 == 3 and bits >> 28 == 11:
                    entries[va + offset] = (symbols[bits & 0xffffff][0], struct.unpack_from('<Q', raw, fileoff + offset)[0])
    return [entries.get(at + 16 + i * 8) for i in range(count)]


def build(compile_board, record, tree, sources, out, triple):
    """Compiles the sources; returns the objects to link. Each class's static initializer becomes the global
    __GLOBAL__sub_I_<file> and does not run at boot: its superclass is registered only once IOHIDFamily is loaded."""
    out.mkdir(parents=True, exist_ok=True)
    abi = json.loads((HERE / 'hid-device-24A446.json').read_text())
    slide = int(abi['collection_slide'], 16)
    slots = [(int(t, 16), int(d, 16)) for t, d in abi['slots']]
    diversities = {}
    for i, (_, d) in enumerate(slots):
        diversities.setdefault(d, []).append(i)
    display = json.loads((HERE / 'legacy-display-24A446.json').read_text())   # the collection's __cxa_pure_virtual
    pure_target = int(display['pure_target'] if 'pure_target' in display else display['slots'][214][0], 16)
    discriminator = discriminator_function()
    include = out / 'include'
    shutil.rmtree(include, ignore_errors=True)
    family = tree / 'refer/IOHIDFamily'
    for directory, relative in ((family / 'IOHIDFamily', 'IOKit/hid'), (family / 'IOHIDSystem/IOKit/hidsystem', 'IOKit/hidsystem')):
        (include / relative).mkdir(parents=True)
        for header in sorted(directory.glob('*.h')):
            shutil.copyfile(header, include / relative / header.name)
    # HIDDriverKit's generated declarations are missing from the source checkout: the macOS SDK's, after XNU's own headers.
    sdk = Path(subprocess.run(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], check=True, capture_output=True, text=True).stdout.strip())
    flags = ['-idirafter', str(sdk / 'System/Library/Frameworks/Kernel.framework/Versions/A/Headers')]
    llvm = Path(subprocess.run(['brew', '--prefix', 'llvm'], check=True, capture_output=True, text=True).stdout.strip()) / 'bin'
    bindings = {n: int(v, 16) + slide for n, v in abi['bindings'].items()}
    objects, slot_of, owned = [], {}, []
    for source in sources:
        obj = out / (source.stem + '.o')
        compile_board(record, source, obj, ['-I', str(include), *flags])
        raw = obj.read_bytes()
        symbols, sections = load(raw)
        tables = [n for n, _, k in symbols if n.startswith('__ZTV') and k != 1 and '9MetaClassE' not in n]
        require(tables, f'{source.name}: an owned vtable')
        compiled = {t: vtable(raw, symbols, sections, t, len(slots)) for t in tables}
        for table, entries in compiled.items():
            require(all(entries), f'{table}: at least the {len(slots)} IOHIDDevice entries')
            for i, (name, _) in enumerate(entries):
                if '11IOHIDDevice' in name:
                    require(slot_of.setdefault(name, i) == i, f'{name}: one slot in every owned vtable')
        for name in sorted({n for n, _, k in symbols if k == 1 and '11IOHIDDevice' in n} - set(bindings)):
            slot = slot_of.get(name)
            if slot is None:
                matches = diversities.get(discriminator(name[1:]), [])
                require(len(matches) == 1, f'{name}: one original slot with its discriminator')
                slot = matches[0]
            require(slots[slot][0] != pure_target, f'{name}: not an abstract original slot')
            bindings[name] = slots[slot][0] + slide
        for table, entries in compiled.items():
            for i, (name, word) in enumerate(entries):
                require(word >> 63 and word >> 48 & 1 and word >> 49 & 3 == 0 and (word >> 32) & 0xffff == slots[i][1],
                        f'{table} slot {i} ({name}) signed with the original diversity {slots[i][1]:#x}')
                if '11IOHIDDevice' in name:
                    require(bindings.get(name) == slots[i][0] + slide, f'{table} slot {i} ({name}) is the original entry')
        owned += tables
        if 'class IOHIDEventService' in source.read_text():
            # IOHIDEventService::dispatchScrollWheelEventWithFixed: slot 212, diversity 0xe23b in all 74 classes of the 24A446
            # collection that have it. The virtual call must load that slot and authenticate with that diversity.
            code = subprocess.run([str(llvm / 'llvm-objdump'), '-d', '--no-show-raw-insn', str(obj)], check=True, capture_output=True,
                                  text=True).stdout
            name = '_ZN17IOHIDEventService33dispatchScrollWheelEventWithFixedEyiiij'
            call = code[code.index('scrollAction'):]
            require(discriminator(name) == 0xe23b and '#0xe23b' in call, 'scroll call: diversity 0xe23b')
            slots_used = [int(v, 16) // 8 for v in re.findall(r'#(0x[0-9a-f]+)', call[:call.index('#0xe23b')])]
            require(212 in slots_used, f'scroll call: slot 212, not one of {slots_used}')
        late = out / (source.stem + '.late.o')
        subprocess.run([str(llvm / 'llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
                        f'--globalize-symbol=__GLOBAL__sub_I_{source.name}', str(obj), str(late)], check=True)
        objects.append(late)
    data = {'__ZN11IOHIDDevice10gMetaClassE', '__ZTV11IOHIDDevice'}
    text, addresses = '.text\n.p2align 2\n', ''
    for name, va in sorted(bindings.items()):
        if name in data:
            addresses += f'.globl {name}\n.set {name}, {va:#x}\n'
        else:
            addresses += f'.globl {name}.original\n.set {name}.original, {va:#x}\n'
            text += f'.globl {name}\n{name}:\n bti c\n b {name}.original\n'
    phone = subprocess.run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], check=True, capture_output=True, text=True).stdout.strip()
    for stem, body in (('hid-bindings', text), ('hid-addresses', addresses)):
        (out / (stem + '.S')).write_text(body)
        subprocess.run(['xcrun', 'clang', '-target', triple, '-isysroot', phone, '-c', str(out / (stem + '.S')), '-o',
                        str(out / (stem + '.o'))], check=True)
        objects.append(out / (stem + '.o'))
    print(f'axrpuck_hid: {len(bindings)} original IOHIDDevice bindings; {", ".join(owned)} match the original diversities')
    return objects
