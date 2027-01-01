#!/usr/bin/env python3
"""axrpuck: build build/adreno830/libAdreno830.a (the Adreno830 driver, niobe branch) and append the board glue and the puck's
pinned gen80000 firmware.

Runs as a [kernel] archives entry from the build tree (cwd = the tree), with UNIXNU_DEVICE naming this device repository. The
kernel links the archive with -force_load through CONFIG_XNU_EXTRA_LD_ARCHIVES (configs/axrpuck_defconfig).

Adreno830 is not a registered UniXNU component, so this script stands in for its component recipe: it gives the driver's own
scripts/build-adreno830.py a tree view (build/adreno830-tree: the tree's records, scripts and prelink kits, plus the
ArmSmmu4K, AdrenoPM4 and AdrenoMetal checkouts at the revisions Adreno830 was qualified with, see
scripts/data/niobe-gpu-firmware.json) and writes the archive into this tree. Then, as UniXNU-Pagani_SM8750's
build-pagani-gpu.py: package/AxrpuckGpuBoard.cpp (the strong axrpuck_gpu_start over AxrpuckDisplayProbe's weak default) is
compiled with the kernel's own compile record, and the four images are embedded as strong definitions over the driver's weak
zero-length defaults, each page aligned and only after its length and SHA-256 match the pins. --no-firmware links the glue
alone; the driver then refuses to start in S0.

Inputs (environment, defaults beside this workspace):
  AXRPUCK_ADRENO830   the Adreno830 checkout (ports/UniXNU-niobe-common/drivers/Adreno830)
  AXRPUCK_GPU_DEPS    the directory holding ArmSmmu4K, AdrenoPM4 and AdrenoMetal checkouts (.cache/community)
  AXRPUCK_GPU_FIRMWARE  the gen80000 images (captures/firmware/gpu)
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path.cwd()
DEVICE = Path(os.environ.get('UNIXNU_DEVICE', Path(__file__).resolve().parents[1])).resolve()
sys.path.insert(0, str(DEVICE / 'scripts'))
import axrpuck_aes  # noqa: E402
import axrpuck_hid  # noqa: E402
import axrpuck_glasses  # noqa: E402
import axrpuck_segments  # noqa: E402
import axrpuck_video  # noqa: E402
import axrpuck_wireless  # noqa: E402
import axrpuck_xhci  # noqa: E402
WORKSPACE = DEVICE.parents[1]
DRIVER = Path(os.environ.get('AXRPUCK_ADRENO830', WORKSPACE / 'ports/UniXNU-niobe-common/drivers/Adreno830'))
DEPS = Path(os.environ.get('AXRPUCK_GPU_DEPS', WORKSPACE / '.cache/community'))
PINS = DEVICE / 'scripts/data/niobe-gpu-firmware.json'
C_RECORD = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/osfmk/DEVELOPMENT/startup.o.json'
BSD_RECORD = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/kern_exec.o.json'
# The audio DSP bring-up (package/AxrpuckAdsp.cpp), its C protocol cores (from UniXNU-sheng) and those of the DisplayPort sound.
ADSP_C_SOURCES = ('QcomGlink', 'QcomSmem', 'QcomSmp2p', 'QcomMdt', 'QcomQrtr', 'AxrpuckQrtr', 'AxrpuckAltmode',
                  'AxrpuckGpr', 'AxrpuckAudioReach', 'AxrpuckDpAudioRegs')
RECORD = ROOT / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
OUT = ROOT / 'build/axrpuck-gpu'
# The kernel's code has to end below the collection's data, and since v534 it does so without a page to spare: what does not run for every
# picture or sample is compiled for size.
FAST = ('AxrpuckDp', 'AxrpuckGlassesUsb', 'AxrpuckMove', 'QcomGlink', 'AxrpuckAudio', 'AxrpuckDpAudio', 'AxrpuckAes', 'NativeAES')
ARCHIVE = ROOT / 'build/adreno830/libAdreno830.a'
VIEW = ROOT / 'build/adreno830-tree'
WARNINGS = ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-c99-designator', '-Wno-reorder-init-list',
            '-Wno-deprecated-enum-enum-conversion', '-Wno-unnecessary-virtual-specifier', '-Wno-sign-conversion',
            '-Wno-shorten-64-to-32', '-Wno-format']
HEADER_NAMES = {'native_adreno_firmware_image': 'GMU', 'native_adreno_sqe_firmware_image': 'SQE',
                'native_adreno_aqe_firmware_image': 'AQE', 'native_adreno_zap_image': 'ZAP'}


def fail(message):
    raise SystemExit('build-axrpuck-gpu: ' + message)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def revision(path):
    return subprocess.run(['git', '-C', str(path), 'rev-parse', 'HEAD'], check=True, capture_output=True, text=True).stdout.strip()


def link(path, target):
    if path.is_symlink() or path.exists():
        path.unlink()
    path.symlink_to(target)


def tree_view(pins):
    """The tree as build-adreno830.py expects it, with the driver's dependency kits at their qualified revisions."""
    deps = pins['dependencies']
    for name in ('ArmSmmu4K', 'AdrenoPM4', 'AdrenoMetal'):
        if not revision(DEPS / name).startswith(deps[name]):
            fail(f'{DEPS / name} is at {revision(DEPS / name)[:12]}, Adreno830 needs {deps[name]}')
    shutil.rmtree(VIEW, ignore_errors=True)
    (VIEW / 'kits').mkdir(parents=True)
    (VIEW / 'drivers').mkdir()
    for name in ('components.toml', 'build', '.cache', 'scripts'):
        link(VIEW / name, ROOT / name)
    for name in ('NativePrelink', 'XnuPrelink'):
        if (ROOT / 'kits' / name).exists():
            link(VIEW / 'kits' / name, (ROOT / 'kits' / name).resolve())
    link(VIEW / 'kits/ArmSmmu4K', DEPS / 'ArmSmmu4K')
    link(VIEW / 'kits/AdrenoPM4', DEPS / 'AdrenoPM4')
    (VIEW / 'kits/Sm8750Platform').mkdir()   # on the include path only; no header of it is used
    link(VIEW / 'drivers/AdrenoMetal', DEPS / 'AdrenoMetal')


def pins_header(pins):
    lines = ['// Generated by scripts/build-axrpuck-gpu.py from scripts/data/niobe-gpu-firmware.json.', '#pragma once',
             '#include <stdint.h>']
    for name, entry in pins['firmware']['files'].items():
        digest = bytes.fromhex(entry['sha256'])
        lines.append(f'inline constexpr uint8_t AXRPUCK_GPU_FW_{HEADER_NAMES[entry["symbol"]]}_SHA256[32]={{'
                     + ','.join(f'{b:#04x}' for b in digest) + f'}};  // {name}, {entry["bytes"]} bytes')
    return '\n'.join(lines) + '\n'


def firmware_assembly(pins, directory):
    assembly, embedded = ['// Generated by scripts/build-axrpuck-gpu.py: the pinned gen80000 images, page aligned.',
                          '.section __DATA_CONST,__const'], {}
    for name, entry in pins['firmware']['files'].items():
        path = directory / name
        data = path.read_bytes() if path.is_file() else b''
        if len(data) != entry['bytes'] or sha(data) != entry['sha256']:
            fail(f'{path} is missing or does not match its pin ({entry["bytes"]} bytes, sha256 {entry["sha256"]})')
        label = '_' + entry['symbol']
        assembly += ['.p2align 12', f'.globl {label}', f'{label}:', f'.incbin {json.dumps(str(path.resolve()))}',
                     f'{label}_end:', '.p2align 3', f'.globl {label}_size', f'{label}_size:', f'.quad {label}_end-{label}']
        embedded[name] = {'bytes': len(data), 'sha256': entry['sha256'], 'symbol': entry['symbol']}
    return '\n'.join(assembly) + '\n', embedded


def compile_board(record, source, obj, extra=()):
    arguments, command, i = record['arguments'], [], 0
    while i < len(arguments):
        value = arguments[i]
        if value == record['file']:
            command.append(str(source))
        elif value == '-o':
            command += ['-o', str(obj)]
            i += 1
        elif value in ('-MF', '-MJ', '-MT', '-MQ'):
            i += 1
        elif value == '-Xclang' and i + 1 < len(arguments) and arguments[i + 1].startswith('-W'):
            i += 1
        elif not value.startswith('-W') and value not in ('-MD', '-MP', '-MMD'):
            command.append(value)
        i += 1
    command += ['-I', str(DEVICE / 'package'), '-I', str(DRIVER), '-I', str(DRIVER / 'platform/sm8750'), '-I', str(OUT),
                '-I', str(ROOT / '.cache/xnu-work/osfmk'), *(() if source.stem in FAST else ('-Oz',)), *extra, *WARNINGS]
    obj.unlink(missing_ok=True)
    result = subprocess.run(command, cwd=record['directory'], capture_output=True, text=True)
    output = (result.stdout + result.stderr).strip()
    if result.returncode or 'warning:' in output:
        fail(f'{source}:\n{output[-4000:]}')


def compile_c(source, obj, recipe=C_RECORD, extra=()):
    """A C board core with the flags of one kernel C file (osfmk startup.c; bsd kern_exec.c for the VFS reader), as sheng builds
    its ADSP cores."""
    record = json.loads(recipe.read_text().strip().rstrip(','))
    arguments, command, i = record['arguments'], [], 0
    while i < len(arguments):
        value = arguments[i]
        if value == record['file']:
            command.append(str(source))
        elif value == '-o':
            command += ['-o', str(obj)]
            i += 1
        elif value in ('-MF', '-MJ', '-MT', '-MQ'):
            i += 1
        elif value == '-Xclang' and i + 1 < len(arguments) and arguments[i + 1].startswith('-W'):
            i += 1
        elif not value.startswith('-W') and value not in ('-MD', '-MP', '-MMD'):
            command.append(value)
        i += 1
    command += ['-Wall', '-Wextra', '-Werror', '-mgeneral-regs-only', '-I', str(DEVICE / 'package'),
                '-I', str(ROOT / '.cache/xnu-work/osfmk'), *(() if source.stem in FAST else ('-Oz',)), *extra]
    obj.unlink(missing_ok=True)
    result = subprocess.run(command, cwd=record['directory'], capture_output=True, text=True)
    output = (result.stdout + result.stderr).strip()
    if result.returncode or 'warning:' in output:
        fail(f'{source}:\n{output[-4000:]}')


def symbols(path):
    output = subprocess.run(['xcrun', 'nm', '-m', str(path)], check=True, capture_output=True, text=True).stdout
    defined = {}
    for line in output.splitlines():
        match = re.search(r'\((?:__\w+,[^)]+|absolute)\) (weak )?(?:private )?external (?:\[[^\]]*\] )*(\S+)', line)
        if match:
            name, kind = match.group(2), 'weak' if match.group(1) else 'strong'
            defined[name] = 'strong' if defined.get(name) == 'strong' else kind
    return defined


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--no-firmware', action='store_true', help='link the board glue without the vendor firmware')
    args = parser.parse_args()
    if not RECORD.is_file():
        fail(f'{RECORD} missing; run the XNU bootstrap pass first')
    pins = json.loads(PINS.read_text())
    tree_view(pins)
    subprocess.run(['python3', str(DRIVER / 'scripts/build-adreno830.py'), '--tree', str(VIEW), '--source', str(DRIVER),
                    '--out', str(ROOT / 'build/adreno830')], check=True)
    if not ARCHIVE.is_file():
        fail(f'{ARCHIVE} was not built')
    record = json.loads(RECORD.read_text().strip().rstrip(','))
    target = next((v.split('=', 1)[1] for v in record['arguments'] if v.startswith('--target=')), 'arm64e-apple-ios27.0.0')
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'AxrpuckGpuFirmwarePins.h').write_text(pins_header(pins))

    objects, embedded = [], {}
    board = OUT / 'AxrpuckGpuBoard.o'
    compile_board(record, DEVICE / 'package/AxrpuckGpuBoard.cpp', board)
    objects.append(board)
    # The PolarisSystemTransition stand-in visionOS's compositor opens (package/AxrpuckPst.cpp; bsd_init starts it).
    pst = OUT / 'AxrpuckPst.o'
    compile_board(record, DEVICE / 'package/AxrpuckPst.cpp', pst)
    # The display-firmware endpoints (AFKEndpointInterface, dispfwbics) it needs next (package/AxrpuckDispfw.cpp).
    dispfw = OUT / 'AxrpuckDispfw.o'
    compile_board(record, DEVICE / 'package/AxrpuckDispfw.cpp', dispfw)
    # The MSG sync-pulse services (AppleMSGKext, AppleMSGKextEPIC, MSGManager) of wakeboardd, makod and polarisd (package/AxrpuckMsg.cpp).
    msg = OUT / 'AxrpuckMsg.o'
    compile_board(record, DEVICE / 'package/AxrpuckMsg.cpp', msg)
    # The streaming codec's AppleDashboard register page (package/AxrpuckDashboard.cpp).
    dashboard = OUT / 'AxrpuckDashboard.o'
    compile_board(record, DEVICE / 'package/AxrpuckDashboard.cpp', dashboard)
    # The streaming codec services SCodecHost and SCodecRemote (package/AxrpuckScodec.cpp).
    scodec = OUT / 'AxrpuckScodec.o'
    compile_board(record, DEVICE / 'package/AxrpuckScodec.cpp', scodec)
    # CoreComposite's CCDRMService, which wakeboardd's +[CCContext setProtectedProcess] opens (package/AxrpuckCcdrm.cpp).
    ccdrm = OUT / 'AxrpuckCcdrm.o'
    compile_board(record, DEVICE / 'package/AxrpuckCcdrm.cpp', ccdrm)
    objects += [pst, dispfw, msg, dashboard, scodec, ccdrm]
    # The audio DSP (USB-C port manager, DisplayPort alternate mode): package/AxrpuckAdsp.cpp and its C cores.
    adsp = OUT / 'AxrpuckAdsp.o'
    compile_board(record, DEVICE / 'package/AxrpuckAdsp.cpp', adsp)
    objects.append(adsp)
    # The data port's eUSB2 repeater: the USB debug gadget's link-recovery hook (strong over the driver's weak default).
    repeater = OUT / 'AxrpuckUsbRepeater.o'
    compile_board(record, DEVICE / 'package/AxrpuckUsbRepeater.cpp', repeater)
    objects.append(repeater)
    # The DisplayPort output on USB-C port 0 (package/AxrpuckDp.cpp, boot-arg dp).
    dp = OUT / 'AxrpuckDp.o'
    compile_board(record, DEVICE / 'package/AxrpuckDp.cpp', dp)
    objects.append(dp)
    # The DisplayPort input on USB-C port 1 (package/AxrpuckDpIn.cpp).
    compile_board(record, DEVICE / 'package/AxrpuckDpIn.cpp', OUT / 'AxrpuckDpIn.o')
    objects.append(OUT / 'AxrpuckDpIn.o')
    compile_board(record, DEVICE / 'package/AxrpuckDpInCamera.cpp', OUT / 'AxrpuckDpInCamera.o')
    objects.append(OUT / 'AxrpuckDpInCamera.o')
    compile_board(record, DEVICE / 'package/AxrpuckDpInSound.cpp', OUT / 'AxrpuckDpInSound.o')
    objects.append(OUT / 'AxrpuckDpInSound.o')
    # dpaud=<n>: sound over that output through the DSP (package/AxrpuckDpAudio.cpp).
    compile_board(record, DEVICE / 'package/AxrpuckDpAudio.cpp', OUT / 'AxrpuckDpAudio.o')
    objects.append(OUT / 'AxrpuckDpAudio.o')
    # The shared I2C bus (redriver, fan controller) and the temperatures and fan (package/AxrpuckI2c.cpp, AxrpuckThermal.cpp).
    # aks=1: the AppleKeyStore service of the AppleKeyStoreState component (package/AxrpuckKeyStore.cpp).
    compile_board(record, DEVICE / 'package/AxrpuckKeyStore.cpp', OUT / 'AxrpuckKeyStore.o')
    objects.append(OUT / 'AxrpuckKeyStore.o')
    # aud=1: the service of the audio server plug-in hal/AxrpuckAudio (package/AxrpuckAudio.cpp).
    compile_board(record, DEVICE / 'package/AxrpuckAudio.cpp', OUT / 'AxrpuckAudio.o')
    objects.append(OUT / 'AxrpuckAudio.o')
    # The component's object (board.toml builds it first), its classes registered by axrpuck_keystore_start rather than at boot:
    # its module initializer goes and the initializer function is made global, as UniXNU-sheng's display builder does.
    keyevents = ROOT / 'build/apple-key-store-state/NativeKeyStoreEvents.o'
    if not keyevents.is_file():
        fail(f'{keyevents} is missing: board.toml must build component:AppleKeyStoreState before this script')
    llvm = Path(subprocess.run(['brew', '--prefix', 'llvm'], check=True, capture_output=True, text=True).stdout.strip()) / 'bin'
    subprocess.run([str(llvm / 'llvm-objcopy'), '--remove-section=__DATA,__mod_init_func',
                    '--globalize-symbol=__GLOBAL__sub_I_NativeKeyStoreEvents.cpp', str(keyevents), str(OUT / 'NativeKeyStoreEvents.late.o')],
                   check=True)
    objects.append(OUT / 'NativeKeyStoreEvents.late.o')
    # cf=<n>: the CPU frequency domains (package/AxrpuckCpuFreq.cpp).
    # llcc=<n>: the system cache (package/AxrpuckLlcc.cpp).
    # touch=<n>: the trackpad (package/AxrpuckTouch.cpp). buttons=<n>: the Digital Crown's stand-in (package/AxrpuckButtons.cpp).
    # apps=1: apps sent over the debug link (package/AxrpuckApps.cpp). The battery (package/AxrpuckBattery.cpp).
    for stem in ('AxrpuckI2c', 'AxrpuckThermal', 'AxrpuckCpuFreq', 'AxrpuckLlcc', 'AxrpuckTouch',
                 'AxrpuckButtons', 'AxrpuckApps', 'AxrpuckBattery'):
        compile_board(record, DEVICE / 'package' / (stem + '.cpp'), OUT / (stem + '.o'))
        objects.append(OUT / (stem + '.o'))
    # The HID devices of the trackpad and the buttons (package/AxrpuckTouchHid.cpp), bound to the collection's IOHIDDevice.
    objects += axrpuck_hid.build(compile_board, record, ROOT, [DEVICE / 'package/AxrpuckTouchHid.cpp'], OUT / 'hid', target)
    # The apps SMMU domains of the board's DMA masters (package/AxrpuckSmmu.cpp). usbh=1: USB host on port 0
    # (package/AxrpuckUsbHost.cpp), bound to the collection's AppleUSBXHCI.
    compile_board(record, DEVICE / 'package/AxrpuckSmmu.cpp', OUT / 'AxrpuckSmmu.o')
    objects.append(OUT / 'AxrpuckSmmu.o')
    # ufs=<n>: the internal storage (package/AxrpuckUfs.cpp), off by default.
    # ufs=4 answers reads of the USB disk (QcomUsbBlockLocal.h).
    compile_board(record, DEVICE / 'package/AxrpuckUfs.cpp', OUT / 'AxrpuckUfs.o', ['-I', str(DEVICE / 'drivers/QcomXnuUsbDebug/include')])
    objects.append(OUT / 'AxrpuckUfs.o')
    objects += axrpuck_xhci.build(compile_board, record, DEVICE / 'package/AxrpuckUsbHost.cpp', OUT / 'usb-host', target)
    # The glasses' time sync and IMU over that port.
    objects += axrpuck_glasses.build(compile_board, record, DEVICE / 'package/AxrpuckGlassesUsb.cpp', OUT / 'glasses')
    # wifi=<n>, bt=<n>: the WCN7850 on PCIe 0 and its UART (package/AxrpuckWcn*.cpp, AxrpuckPcie.cpp, AxrpuckWifi.cpp, AxrpuckBluetooth.cpp).
    objects += axrpuck_wireless.build(compile_board, lambda s, o, f: compile_c(s, o, BSD_RECORD, f), record, OUT / 'wireless', target)
    # vpu=<n>: the video processor (package/AxrpuckVideo.cpp); its driver only with AXRPUCK_IRIS.
    objects += axrpuck_video.build(compile_board, lambda s, o, f: compile_c(s, o, C_RECORD, f), record, OUT / 'video')
    # The software AES provider AppleImage4 needs (component SoftwareAES, started by package/AxrpuckAes.cpp), bound to the collection's
    # IOAESAccelerator.
    compile_board(record, DEVICE / 'package/AxrpuckAes.cpp', OUT / 'AxrpuckAes.o')
    objects.append(OUT / 'AxrpuckAes.o')
    objects += axrpuck_aes.build(compile_board, record, ROOT / 'drivers/SoftwareAES/NativeAES.cpp', OUT / 'aes', target)
    for stem in ADSP_C_SOURCES:
        compile_c(DEVICE / 'package' / (stem + '.c'), OUT / (stem + '.o'))
        objects.append(OUT / (stem + '.o'))
    # The images are files of the GPU add-on (add-adsp-firmware.py), read through the VFS: too large for the kernel's segments.
    compile_c(DEVICE / 'package/AxrpuckAdspFirmware.c', OUT / 'AxrpuckAdspFirmware.o', BSD_RECORD)
    objects.append(OUT / 'AxrpuckAdspFirmware.o')
    if not args.no_firmware:
        directory = Path(os.environ.get('AXRPUCK_GPU_FIRMWARE', WORKSPACE / pins['firmware']['directory']))
        assembly, embedded = firmware_assembly(pins, directory)
        (OUT / 'firmware.S').write_text(assembly)
        sdk = subprocess.run(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], check=True, capture_output=True,
                             text=True).stdout.strip()
        subprocess.run(['xcrun', 'clang', '-target', target, '-isysroot', sdk, '-c', str(OUT / 'firmware.S'),
                        '-o', str(OUT / 'firmware.o')], check=True)
        objects.append(OUT / 'firmware.o')
    subprocess.run(['xcrun', 'ar', 'rcs', str(ARCHIVE), *map(str, objects)], check=True, capture_output=True)

    defined = symbols(ARCHIVE)
    problems = [] if defined.get('_axrpuck_gpu_start') == 'strong' else ['_axrpuck_gpu_start must be a strong definition']
    if defined.get('_qcom_usb_debug_board_link_recover') != 'strong':
        problems.append('_qcom_usb_debug_board_link_recover must be a strong definition')
    if defined.get('_axrpuck_pst_start') != 'strong':
        problems.append('_axrpuck_pst_start must be a strong definition')
    if defined.get('_axrpuck_dispfw_start') != 'strong':
        problems.append('_axrpuck_dispfw_start must be a strong definition')
    if defined.get('_axrpuck_msg_start') != 'strong':
        problems.append('_axrpuck_msg_start must be a strong definition')
    for name in ('_axrpuck_dashboard_start', '_axrpuck_dashboard_stream', '_axrpuck_scodec_start'):
        if defined.get(name) != 'strong':
            problems.append(f'{name} must be a strong definition')
    for name in ('_boot_progress_trace', '_boot_progress_trace_enabled', '_boot_progress_gpu_rows',
                 '_boot_progress_display_status'):
        if defined.get(name) != 'strong':
            problems.append(f'{name} is {defined.get(name, "undefined")}, expected the board\'s strong console sink')
    if defined.get('_axrpuck_cpufreq_start') != 'strong':
        problems.append('_axrpuck_cpufreq_start must be a strong definition')
    if defined.get('_axrpuck_audio_start') != 'strong':
        problems.append('_axrpuck_audio_start must be a strong definition')
    if defined.get('_axrpuck_adsp_start') != 'strong':
        problems.append('_axrpuck_adsp_start must be a strong definition')
    for entry in pins['firmware']['files'].values():
        for name in ('_' + entry['symbol'], '_' + entry['symbol'] + '_size'):
            wanted = 'weak' if args.no_firmware else 'strong'
            if defined.get(name) != wanted:
                problems.append(f'{name} is {defined.get(name, "undefined")}, expected {wanted}')
    if problems:
        fail('archive check failed:\n  ' + '\n  '.join(problems))
    moved = axrpuck_segments.move(ARCHIVE)
    report = {'archive': str(ARCHIVE.relative_to(ROOT)), 'archive_sha256': sha(ARCHIVE.read_bytes()),
              'driver': str(DRIVER), 'driver_revision': revision(DRIVER),
              'driver_dirty': bool(subprocess.run(['git', '-C', str(DRIVER), 'status', '--porcelain'], capture_output=True,
                                                  text=True).stdout.strip()),
              'board_source_sha256': sha((DEVICE / 'package/AxrpuckGpuBoard.cpp').read_bytes()),
              'inputs_header_sha256': sha((DEVICE / 'package/AxrpuckGpuInputs.h').read_bytes()),
              'firmware': embedded, 'no_firmware': args.no_firmware, 'driver_segments': moved}
    (OUT / 'build-report.json').write_text(json.dumps(report, indent=2) + '\n')
    what = 'no firmware (S0 refuses to start)' if args.no_firmware else f'{len(embedded)} pinned firmware images'
    print(f'PASS: AxrpuckGpuBoard (strong axrpuck_gpu_start) and {what} appended to {ARCHIVE.relative_to(ROOT)}')


if __name__ == '__main__':
    main()
