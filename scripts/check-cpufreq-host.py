#!/usr/bin/env python3
"""Host checks of the CPU frequency driver (package/NiobeCpuFreq.h, AxrpuckCpuFreq.cpp).

1. The header's addresses, L3 map and sensor range against the puck's live device tree (--dts, skipped with a notice when the
   file is absent), and the frequency table Android reported.
2. package/tests/cpufreq_host.cpp, compiled for the Mac with the production header: table decoding, level choice, L3, heat.
3. --tree TREE: AxrpuckCpuFreq.cpp and AxrpuckDisplayProbe.cpp compiled with the kernel's own compile record from a built
   UniXNU tree (read only), through build-axrpuck-gpu.py's compile_board and its warnings-as-errors, into --out.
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
HEADER = DEVICE / 'package/NiobeCpuFreq.h'


def fail(message):
    raise SystemExit('check-cpufreq-host: ' + message)


def cells(text, node, prop):
    body = text[text.index(node):]
    match = re.search(re.escape(prop) + r' = <([^>]*)>', body)
    if not match:
        fail(f'{prop} not found after {node!r}')
    return [int(v, 16) for v in match.group(1).split()]


def check_dts(path):
    text, header = path.read_text(), HEADER.read_text()
    numbers = lambda pattern: [int(v, 0) for v in re.findall(r'0x[0-9a-f]+|\d+', re.search(pattern, header, re.S).group(1))]
    epss = 'qcom,cpufreq-hw {'
    if 'compatible = "qcom,cpufreq-epss"' not in text[text.index(epss):][:300]:
        fail('the live tree is not qcom,cpufreq-epss')
    reg = cells(text, epss, 'reg')
    if [reg[0], reg[2]] != numbers(r'kDomainBase\[kDomains\] = \{([^}]*)\}'):
        fail('domain windows differ from the live tree')
    domains = [int(v, 16) for v in re.findall(r'qcom,freq-domain = <0x07 (0x[0-9a-f]+)>', text)]
    if domains != [0, 0, 1, 1, 1, 1] or [domains.count(0), domains.count(1)] != numbers(r'kDomainCpus\[kDomains\] = \{([^}]*)\}'):
        fail(f'CPU domains differ from the live tree: {domains}')
    l3 = cells(text, 'qcom_l3_dcvs_hw: l3 {', 'reg')
    if [l3[0]] != numbers(r'kL3Base = (0x[0-9a-f]+)') or l3[2] - l3[0] != 0x100 or l3[3] != 160 or \
            cells(text, 'l3_dcvs_sp: sp {', 'qcom,shared-offset') != numbers(r'kRegL3Vote = (0x[0-9a-f]+)'):
        fail('the L3 differs from the live tree')
    memlat = text[text.index('qcom_memlat: qcom,memlat {'):]
    memlat = memlat[memlat.index('\t\t\tl3 {'):]
    wanted = numbers(r'kL3Map\[\] = (\{\{.*?\}\});')
    for monitor in ('gold {', 'prime {'):
        if cells(memlat, monitor, 'qcom,cpufreq-memfreq-tbl') != wanted:
            fail(f'kL3Map differs from memlat l3 {monitor[:-2]}')
    zones = text[text.index('thermal_zones: thermal-zones {'):]
    phandle = cells(text, 'tsens0: thermal-sensor@c228000 {', 'phandle')[0]
    found = sorted(int(s, 16) for name, s in re.findall(r'\n\t\t((?:cpu-|cpuss-)[\d-]+) \{.*?thermal-sensors = <%#x (0x[0-9a-f]+)>' % phandle,
                                                        zones, re.S))
    if found != list(range(1, 15)):
        fail(f'CPU sensors on tsens0 are {found}')
    print('PASS: domains, L3 and CPU sensors match the live device tree')


def check_host(directory):
    binary = Path(directory) / 'cpufreq_host'
    subprocess.run(['xcrun', 'clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-I',
                    str(DEVICE / 'package'), str(DEVICE / 'package/tests/cpufreq_host.cpp'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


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
    for stem in ('AxrpuckCpuFreq', 'AxrpuckDisplayProbe'):
        build.compile_board(record, DEVICE / 'package' / (stem + '.cpp'), out / (stem + '.o'))
    if build.symbols(out / 'AxrpuckCpuFreq.o').get('_axrpuck_cpufreq_start') != 'strong':
        fail('_axrpuck_cpufreq_start is not a strong definition')
    if build.symbols(out / 'AxrpuckDisplayProbe.o').get('_axrpuck_cpufreq_start') != 'weak':
        fail('AxrpuckDisplayProbe has no weak _axrpuck_cpufreq_start')
    print(f'PASS: both objects compiled without warnings into {out}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dts', type=Path, default=DEVICE.parents[1] / 'captures/platform/niobe_live.dts')
    parser.add_argument('--tree', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    if bool(args.tree) != bool(args.out):
        parser.error('--tree and --out go together')
    if args.dts.is_file():
        check_dts(args.dts)
    else:
        print(f'SKIP: {args.dts} is absent, constants not compared', file=sys.stderr)
    with tempfile.TemporaryDirectory() as directory:
        check_host(directory)
    if args.tree:
        check_objects(args.tree.resolve(), args.out.resolve())


if __name__ == '__main__':
    main()
