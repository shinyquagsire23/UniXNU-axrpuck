#!/usr/bin/env python3
"""Build drivers/QcomXnuUsbDebug (the DWC3 CDC-ACM kernel log on the puck's port1) into build/qcom-usb-debug/.

Runs as a [kernel] archives entry, from the build tree, with UNIXNU_DEVICE naming this device repository. The module is
not in UniXNU's component catalog, so it is not linked into the tree; it is read from this repository directly.

Outputs, all under the tree's build/qcom-usb-debug/:
  libQcomXnuUsbDebug.a   the module's five units, built by its own builder with the soc/Niobe.h profile and the
                         kernel's pe_kprintf compile record (linked by CONFIG_XNU_EXTRA_LD_ARCHIVES)
  include/               the module's public headers, for the six XNU units its darwin26 patches edit
                         (-I in CONFIG_XNU_EXTRA_CFLAGS). Copied before the kernel compiles: UniXNU runs the archive
                         builders before the kernel pass.
  build-report.json      the builder's import/export audit

With --usb-block (board.toml archives entry "build-axrpuck-usb-debug.py --usb-block") the module is built with
QUD_USB_BLOCK=1 (the vendor bulk interface and the qcom_usb_block_* transport) and, in addition:
  libQcomUsbBlock.a      iokit/QcomUsbBlock.cpp (the UXBK IOBlockStorageDevice) and the public IOStorageFamily
                         IOBlockStorageDevice.cpp (refer/IOStorageFamily, pinned 7edb88fb) whose metaclass registers
                         late below the original class, the way build-sheng-source-storage.py does it. Both
                         objects lose __mod_init_func; qcom_usb_block_runtime_start() runs their initializers.
                         Linked by a second -force_load in CONFIG_XNU_EXTRA_LD_ARCHIVES.
  block-report.json      object hashes and the import audit of those two objects
"""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

TREE = Path.cwd()
DEVICE = Path(os.environ.get('UNIXNU_DEVICE', Path(__file__).resolve().parents[1]))
MODULE = DEVICE / 'drivers/QcomXnuUsbDebug'
RECORD = TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/pexpert/DEVELOPMENT/pe_kprintf.o.json'
WORK = TREE / '.cache/qcom-usb-debug'
OUT = TREE / 'build/qcom-usb-debug'


def tool(name):
    found = shutil.which(name)
    if not found:
        raise SystemExit(f'build-axrpuck-usb-debug: {name} not on PATH (Homebrew llvm)')
    return found


STORAGE = TREE / 'refer/IOStorageFamily'
CPP_RECORD = TREE / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
REGISTRATION = 'OSDefineMetaClassAndAbstractStructors(IOBlockStorageDevice,IOService)'
# Names the two block objects may import from the original IOStorageFamily: none. Everything IOStorage* the
# adapter uses is defined by the source-built IOBlockStorageDevice object itself.
FOREIGN_STORAGE = ('IOStorage', 'IOBlockStorageDriver', 'IOMedia', 'IOPartitionScheme', 'IOFilterScheme')


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def symbols(nm, path, *flags):
    return set(subprocess.check_output([nm, *flags, '-j', str(path)], text=True).split())


def build_block(nm):
    """libQcomUsbBlock.a: the IOKit adapter and the late-registered source IOBlockStorageDevice."""
    build = helper('source_compile', TREE / 'scripts/build-sheng-source-drivers.py')
    target = helper('source_target', TREE / 'scripts/kernel_target.py')
    out = WORK / 'block'
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    original = (STORAGE / 'IOBlockStorageDevice.cpp').read_text()
    if original.count(REGISTRATION) != 1:
        raise SystemExit('build-axrpuck-usb-debug: pinned IOBlockStorageDevice registration macro changed')
    base = out / 'IOBlockStorageDevice.cpp'
    base.write_text(original.replace(REGISTRATION, '''
extern "C" const OSMetaClass *qcom_usb_block_storage_parent(void);
OSDefineMetaClassWithInit(IOBlockStorageDevice, IOService, )
IOBlockStorageDevice::MetaClass::MetaClass()
    : OSMetaClass("UniXNUBlockStorageDevice", qcom_usb_block_storage_parent(), sizeof(IOBlockStorageDevice)) {}
OSDefineAbstractStructors(IOBlockStorageDevice, IOService)
OSDefineOperatorMethods(IOBlockStorageDevice)
'''))
    if not CPP_RECORD.is_file():
        raise SystemExit(f'build-axrpuck-usb-debug: {CPP_RECORD} missing; the kernel bootstrap pass writes it')
    record = json.loads(CPP_RECORD.read_text().strip().rstrip(','))
    includes = ['-I', str(TREE / 'build/storage-abi/include'), '-I', str(MODULE / 'include'),
                '-I', str(TREE / '.cache/xnu-work/osfmk')]
    objcopy = tool('llvm-objcopy')
    objects, report = [], {'sources': {}, 'objects': {}}
    for source in (base, MODULE / 'iokit/QcomUsbBlock.cpp'):
        output = out / (source.stem + '.o')
        command = build.compile_command(record, source, output, includes, [])
        if source == base:
            command.append('-Wno-error')  # Apple's source, unchanged apart from the registration
        result = subprocess.run(command, cwd=record['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (out / (source.stem + '.command.json')).write_text(json.dumps(command, indent=2) + '\n')
        (out / (source.stem + '.log')).write_text(result.stdout)
        if result.returncode:
            raise SystemExit(result.stdout[-6000:])
        target.check_object(output.read_bytes(), source.name)
        late = output.with_suffix('.late.o')
        subprocess.run([objcopy, '--remove-section=__DATA,__mod_init_func',
                        f'--globalize-symbol=__GLOBAL__sub_I_{source.name}', output, late], check=True)
        objects.append(late)
        report['sources'][str(source)] = sha(source)
        report['objects'][late.name] = sha(late)
    defined = set().union(*(symbols(nm, o, '--defined-only') for o in objects))
    undefined = set().union(*(symbols(nm, o, '-u') for o in objects)) - defined
    foreign = sorted(name for name in undefined if any(word in name for word in FOREIGN_STORAGE))
    if foreign:
        raise SystemExit('build-axrpuck-usb-debug: block objects import IOStorageFamily symbols: ' + ', '.join(foreign))
    for needed in ('__GLOBAL__sub_I_IOBlockStorageDevice.cpp', '__GLOBAL__sub_I_QcomUsbBlock.cpp',
                   '_qcom_usb_block_runtime_start', '_qcom_usb_block_storage_parent'):
        if needed not in defined:
            raise SystemExit(f'build-axrpuck-usb-debug: {needed} not defined by the block objects')
    if any('__mod_init_func' in subprocess.check_output([tool('llvm-objdump'), '-h', str(o)], text=True)
           for o in objects):
        raise SystemExit('build-axrpuck-usb-debug: __mod_init_func survived objcopy')
    archive = OUT / 'libQcomUsbBlock.a'
    archive.unlink(missing_ok=True)
    subprocess.run([tool('llvm-ar'), 'rcs', str(archive), *map(str, objects)], check=True)
    report.update(archive=str(archive), archive_sha256=sha(archive), imports=sorted(undefined),
                  target=target.TRIPLE)
    (OUT / 'block-report.json').write_text(json.dumps(report, indent=2) + '\n')
    print('axrpuck usb block: ' + str(archive))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--usb-block', action='store_true', help='add the UXBK block bridge')
    args = parser.parse_args()
    if not (MODULE / 'scripts/build.py').is_file():
        raise SystemExit(f'build-axrpuck-usb-debug: {MODULE} missing')
    OUT.mkdir(parents=True, exist_ok=True)
    include = OUT / 'include'
    if include.exists():
        shutil.rmtree(include)
    shutil.copytree(MODULE / 'include', include)
    if not RECORD.is_file():
        raise SystemExit(f'build-axrpuck-usb-debug: {RECORD} missing; the kernel bootstrap pass writes it')
    subprocess.run([sys.executable, str(MODULE / 'scripts/build.py'), '--compile-record', str(RECORD),
                    '--soc', 'soc/Niobe.h', '--xnu-profile', 'darwin26', '--output', str(WORK), '--replace',
                    '--ar', tool('llvm-ar'), '--nm', tool('llvm-nm'), *(['--usb-block'] if args.usb_block else [])],
                   check=True, env=os.environ)
    for name in ('libQcomXnuUsbDebug.a', 'build-report.json'):
        shutil.copy2(WORK / name, OUT / name)
    print('axrpuck usb debug: ' + str(OUT / 'libQcomXnuUsbDebug.a'))
    if args.usb_block:
        build_block(tool('llvm-nm'))
    else:
        for stale in ('libQcomUsbBlock.a', 'block-report.json'):
            (OUT / stale).unlink(missing_ok=True)


if __name__ == '__main__':
    main()
