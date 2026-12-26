#!/usr/bin/env python3
"""Host checks of the video processor's platform code, on the Mac and without the device:

  check-video-host.py [--dts live.dts]
1. package/tests/video_host.c: clocks and power domains (package/NiobeVideo.h) against a register model.
2. package/tests/smmu_host.cpp: the translation bank for its two streams (package/AxrpuckSmmu.cpp) over plain memory.
3. scripts/stage-video-firmware.py on a made-up signed image, whole and in pieces.
4. With the puck's own live device tree (not in Git): addresses, interrupt, streams, power domains and the firmware's region.
axrpuck_video.py --tree ... --out ... compiles the kernel side; the driver's own tests are QcomIris's tools/check.sh."""
import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
PACKAGE = DEVICE / 'package'
SANITIZE = ['-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined']
STUBS = {
    'IOKit/IOLib.h': '''#pragma once
#include <cstdint>
#include <cstdio>
inline void IOSleep(unsigned) {}
inline void IODelay(unsigned) {}
''',
    'IOKit/IODeviceMemory.h': '''#pragma once
#include <cstdint>
extern uint8_t gFakeRegisters[];
enum {kIOMapAnywhere = 1, kIOMapInhibitCache = 2};
struct IOMemoryMap {uint64_t getVirtualAddress() {return reinterpret_cast<uint64_t>(gFakeRegisters);}};
struct IODeviceMemory {
    static IODeviceMemory *withRange(uint64_t, uint64_t) {static IODeviceMemory m; return &m;}
    IOMemoryMap *map(int) {static IOMemoryMap m; return &m;}
    void release() {}
};
''',
}


def node(text, name):
    """The body of the node called name; its own properties come before its children's."""
    at = re.search(r'\n\t*(?:\w+: )?' + re.escape(name) + r' \{\n', text)
    if not at:
        raise SystemExit(f'{name}: not in the device tree')
    depth, end = 1, at.end()
    while depth:
        depth += {'{': 1, '}': -1}.get(text[end], 0)
        end += 1
    return text[at.end():end - 1]


def cells(body, prop):
    found = re.search(r'\n?\t*' + re.escape(prop) + r' = <([^>]*)>', body)
    if not found:
        raise SystemExit(f'{prop}: not in its node')
    return [int(v, 0) for v in found[1].split()]


def device_tree(path):
    text, header = path.read_text(errors='replace'), (PACKAGE / 'NiobeVideo.h').read_text()

    def constant(name):
        return int(re.search(r'\b' + name + r'(?: =)? (0x[0-9a-f]+|\d+)', header)[1], 0)
    vidc, cc, region = node(text, 'qcom,vidc@aa00000'), node(text, 'clock-controller@aaf0000'), node(text, 'video_region@9bb00000')
    base = constant('NIOBE_VIDEOCC_BASE')
    domains = {name: node(text, 'qcom,gdsc@' + format(base + constant(name), 'x')) for name in ('NV_MVS0C_GDSC', 'NV_MVS0_GDSC')}
    expected = [
        ('VPU registers', cells(vidc, 'reg') == [constant('NIOBE_VPU_BASE'), constant('NIOBE_VPU_BYTES')]),
        ('clock controller', cells(cc, 'reg') == [base, constant('NIOBE_VIDEOCC_BYTES')]),
        ('interrupt', cells(vidc, 'interrupts') == [0, constant('NIOBE_VPU_SPI'), 4]),
        ('stream', cells(node(vidc, 'non_secure_cb'), 'iommus')[1:] == [constant('NIOBE_VPU_SID'), 0]),
        ('pixel stream', cells(node(vidc, 'non_secure_pixel_cb'), 'iommus')[1:] == [constant('NIOBE_VPU_SID_PIXEL'), 0]),
        ('firmware region', cells(region, 'reg') == [0, constant('NIOBE_VPU_REGION'), 0, constant('NIOBE_VPU_REGION_BYTES')]),
        ('region used by the VPU', cells(vidc, 'memory-region') == cells(region, 'phandle')),
        ('no reset to pulse', 'resets' not in vidc.split('{')[0]),
        ('compatible', 'compatible = "qcom,niobe-vidc"' in vidc and '"qcom,niobe-videocc"' in cc),
        ('controller domain', cells(vidc, 'iris-ctl-supply') == cells(domains['NV_MVS0C_GDSC'], 'phandle') and 'status = "ok"' in domains['NV_MVS0C_GDSC']),
        ('core domain', cells(vidc, 'vcodec-supply') == cells(domains['NV_MVS0_GDSC'], 'phandle') and 'status = "ok"' in domains['NV_MVS0_GDSC']),
        ('core under controller', cells(domains['NV_MVS0_GDSC'], 'parent-supply') == cells(domains['NV_MVS0C_GDSC'], 'phandle')),
        ('status register after the domain', all('qcom,support-cfg-gdscr' in d and 'qcom,retain-regs' in d for d in domains.values())),
    ]
    wrong = [name for name, good in expected if not good]
    if wrong:
        raise SystemExit('the device tree disagrees about: ' + ', '.join(wrong))
    print(f'PASS: {len(expected)} facts agree with {path.name}')


def staging(directory):
    """An ELF32 image with its headers, a hash segment and two loaded segments, as Qualcomm signs them."""
    segments = [(0, 0, 0x7000000, b''), (0x1000, 0, 0x2000000, b'signature'), (0x2000, 0x8000000, 5, b'code' * 100), (0x3000, 0x8010000, 6, b'data')]
    table = b''.join(struct.pack('<8I', int(i > 1), offset, address, address, len(body) or 52 + 32 * 4, max(len(body), 0x2000 if i == 3 else 0), flags, 0)
                     for i, (offset, address, flags, body) in enumerate(segments))
    head = b'\x7fELF\1\1\1' + bytes(9) + struct.pack('<HHIIIIIHHHHHH', 2, 164, 1, 0, 52, 0, 0, 52, 32, 4, 0, 0, 0) + table
    pieces = [head] + [body for *_, body in segments[1:]]
    whole = bytearray(0x3004)
    for (offset, *_), body in zip(segments, pieces):
        whole[offset:offset + len(body)] = body
    split = directory / 'split'
    split.mkdir()
    (split / 'vpu33_4v.mdt').write_bytes(head + pieces[1])
    for i, body in enumerate(pieces):
        (split / f'vpu33_4v.b{i:02}').write_bytes(body)
    (directory / 'whole.mbn').write_bytes(whole)
    large = bytearray(whole)
    struct.pack_into('<I', large, 52 + 32 * 3 + 20, 0x800000)          # the last segment's size in memory
    (directory / 'large.mbn').write_bytes(large)

    def run(out, source):
        return subprocess.run([sys.executable, '-B', str(DEVICE / 'scripts/stage-video-firmware.py'), str(directory / out), '--firmware', str(directory / source)],
                              capture_output=True, text=True)
    for out, source in (('a', 'split'), ('b', 'whole.mbn')):
        result = run(out, source)
        if result.returncode or '0x12000 in memory' not in result.stdout or (directory / out / 'vpu33_4v.mbn').read_bytes() != whole:
            raise SystemExit(f'staging {source}: {result.stdout}{result.stderr}')
    if not run('c', 'large.mbn').returncode or (directory / 'c').exists() or not run('a', 'split').returncode:
        raise SystemExit('staging took an image that does not fit, or an output that exists')
    print('PASS: firmware staging, whole and in pieces')


parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--dts', type=Path)
args = parser.parse_args()
with tempfile.TemporaryDirectory() as directory:
    for name, body in STUBS.items():
        path = Path(directory) / name
        path.parent.mkdir(exist_ok=True)
        path.write_text(body)
    for command, source in ((['clang', '-std=c11'], 'video_host.c'), (['clang++', '-std=c++20', '-I', directory], 'smmu_host.cpp')):
        binary = Path(directory) / source.split('.')[0]
        subprocess.run(['xcrun', *command, *SANITIZE, str(PACKAGE / 'tests' / source), '-o', str(binary)], check=True)
        output = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout
        print(output.strip().splitlines()[-1])
    staging(Path(directory))
if args.dts:
    device_tree(args.dts)
