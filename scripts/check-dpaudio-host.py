#!/usr/bin/env python3
"""Host checks of the DisplayPort sound (package/AxrpuckDpAudio.cpp and its cores).

1. package/tests/dpaudio_host.c, compiled for the Mac with the production files: packets, controller registers against Android's live
   values, the sound ring under clock drift.
2. The channel, intents, stream ids and address pool against the puck's live device tree (--dts, skipped with a notice when absent).
3. --tree TREE --out DIR: the changed board files compiled with the kernel's own compile records from a built UniXNU tree (read only),
   through build-axrpuck-gpu.py's helpers and their warnings-as-errors, into DIR.
"""
import argparse
import importlib.util
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
PACKAGE = DEVICE / 'package'
C_SOURCES = ('AxrpuckGpr', 'AxrpuckAudioReach', 'AxrpuckDpAudioRegs')
CXX_SOURCES = ('AxrpuckDpAudio', 'AxrpuckDp', 'AxrpuckAdsp', 'AxrpuckAudio', 'AxrpuckDpIn', 'AxrpuckDpInSound')


def fail(message):
    raise SystemExit('check-dpaudio-host: ' + message)


def check_host(directory):
    binary = Path(directory) / 'dpaudio_host'
    subprocess.run(['xcrun', 'clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                    str(PACKAGE / 'tests/dpaudio_host.c'), *(str(PACKAGE / (s + '.c')) for s in C_SOURCES), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


def check_dts(path):
    text, source = path.read_text(), (PACKAGE / 'AxrpuckDpAudio.cpp').read_text()

    def constant(pattern):
        return [int(v, 0) for v in re.search(pattern, source).groups()]
    gpr = text[text.rindex('{', 0, text.index('qcom,glink-channels = "adsp_apps"')):][:600]
    intents = [int(v, 16) for v in re.search(r'qcom,intents = <([^>]*)>', gpr).group(1).split()]
    if intents != constant(r'kIntentSize = (\w+), kIntentCount = (\w+);'):
        fail('intents differ from qcom,gpr')
    ion = text.rindex('{', 0, text.index('compatible = "qcom,msm-audio-ion"'))
    body = text[ion:][:1500]
    sids = [int(v, 16) for v in re.findall(r'0x10[0-9a-f]{2}\b', re.search(r'iommus = <([^>]*)>', body).group(1))]
    if sids != constant(r'kStreams\[2\] = \{(\w+), (\w+)\}'):
        fail(f'stream ids differ from msm-audio-ion: {sids}')
    pool = [int(v, 16) for v in re.search(r'qcom,iommu-dma-addr-pool = <([^>]*)>', body).group(1).split()]
    if pool[0] != constant(r'kIova = (\w+)')[0]:
        fail('the buffer is not at the start of the DSP address pool')
    print('PASS: intents, stream ids and address pool match the live device tree')


def check_objects(tree, out):
    out.mkdir(parents=True, exist_ok=True)
    sys.dont_write_bytecode = True
    os.environ['UNIXNU_DEVICE'] = str(DEVICE)
    os.chdir(tree)
    spec = importlib.util.spec_from_file_location('build_axrpuck_gpu', DEVICE / 'scripts/build-axrpuck-gpu.py')
    build = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(build)
    build.OUT = out
    record = build.json.loads(build.RECORD.read_text().strip().rstrip(','))
    for stem in CXX_SOURCES:
        build.compile_board(record, PACKAGE / (stem + '.cpp'), out / (stem + '.o'))
    for stem in C_SOURCES:
        build.compile_c(PACKAGE / (stem + '.c'), out / (stem + '.o'))
    for stem, names in (('AxrpuckDpAudio', ('axrpuck_dp_audio_start', 'axrpuck_dp_audio_ring')),
                        ('AxrpuckDp', ('axrpuck_dp_stream_up', 'axrpuck_dp_audio_on', 'axrpuck_dp_audio_report'))):
        defined = build.symbols(out / (stem + '.o'))
        for name in names:
            if defined.get('_' + name) != 'strong':
                fail(f'_{name} is not a strong definition in {stem}')
    print(f'PASS: {len(CXX_SOURCES) + len(C_SOURCES)} objects compiled without warnings into {out}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dts', type=Path, default=DEVICE.parents[1] / 'captures/dt/android-live.dts')
    parser.add_argument('--tree', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    if bool(args.tree) != bool(args.out):
        parser.error('--tree and --out go together')
    with tempfile.TemporaryDirectory() as directory:
        check_host(directory)
    if args.dts.is_file():
        check_dts(args.dts)
    else:
        print(f'SKIP: {args.dts} is absent, constants not compared', file=sys.stderr)
    if args.tree:
        check_objects(args.tree.resolve(), args.out.resolve())


if __name__ == '__main__':
    main()
