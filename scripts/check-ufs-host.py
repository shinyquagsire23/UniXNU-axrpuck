#!/usr/bin/env python3
"""Host checks of the storage driver.

1. The register addresses against the puck's live device tree and the vendor's gcc-niobe.c (skipped with a notice when a file is absent).
2. When the controller may be read.
3. The sources hold no register write and no kernel interface that could write to the storage.
"""
import argparse
import re
import subprocess
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
WORKSPACE = DEVICE.parents[1]
TEST = r'''
#include <stdio.h>
#include "NiobeUfs.h"
using namespace niobe_ufs;
static_assert(readable(0x80000000, 1, 0), "on");
static_assert(!readable(0x7fffffff, 1, 0) && !readable(0x80000000, 0x80000000, 0) && !readable(0x80000000, 1, 1), "off");
int main() {
    printf("host %llx %x\nphy %llx\ngdsc %llx\nstream %x\n", (unsigned long long)kHost, kHostBytes, (unsigned long long)kPhyGdsc,
           (unsigned long long)kGccUfs + kHostGdsc, kStream);
    printf("bcr %llx\n", (unsigned long long)kGccUfs + kReset - 0x100000);
    for (const Branch &b : kBranches) printf("clock %s %llx\n", b.name, (unsigned long long)kGccUfs + b.at - 0x100000);
    uint32_t last = 0;
    for (const Branch &r : kHostRegisters) {if (r.at + 4 > 0x100 || r.at % 4 || (r.at && r.at <= last)) return 1; last = r.at;}
}
'''
CLOCKS = {'axi': 'gcc_ufs_phy_axi_clk', 'ahb': 'gcc_ufs_phy_ahb_clk', 'tx0': 'gcc_ufs_phy_tx_symbol_0_clk', 'rx0': 'gcc_ufs_phy_rx_symbol_0_clk',
          'unipro': 'gcc_ufs_phy_unipro_core_clk', 'ice': 'gcc_ufs_phy_ice_core_clk', 'aux': 'gcc_ufs_phy_phy_aux_clk',
          'rx1': 'gcc_ufs_phy_rx_symbol_1_clk', 'aggre': 'gcc_aggre_ufs_phy_axi_clk'}


def fail(message):
    raise SystemExit('check-ufs-host: ' + message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dts', type=Path, default=WORKSPACE / 'captures/dt/android-live.dts')
    parser.add_argument('--gcc', type=Path, default=WORKSPACE / 'tmp/iris/ref/niobe-kernel/drivers/clk/qcom/gcc-niobe.c')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as work:
        source, program = Path(work) / 'test.cpp', Path(work) / 'test'
        source.write_text(TEST)
        subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(DEVICE / 'package'), str(source), '-o', str(program)], check=True)
        lines = [line.split() for line in subprocess.run([str(program)], check=True, capture_output=True, text=True).stdout.splitlines()]
    values = {line[0]: line[1:] for line in lines if line[0] != 'clock'}
    clocks = {line[1]: line[2] for line in lines if line[0] == 'clock'}
    if args.dts.is_file():
        text = args.dts.read_text(errors='replace')
        node = text[text.index('ufshc@1d84000 {'):]
        node = node[:node.index('qos0')]
        if f'reg = <0x{values["host"][0]} 0x{values["host"][1]} ' not in node or f'iommus = <0x72 0x{values["stream"][0]} 0x00>' not in node:
            fail('the controller or its stream differs from the device tree')
        for key, label in (('gdsc', 'gcc_ufs_phy_gdsc'), ('phy', 'gcc_ufs_mem_phy_gdsc')):
            if f'{label}: qcom,gdsc@{values[key][0]} ' not in text:
                fail(f'{label} is not at {values[key][0]}')
    else:
        print('check-ufs-host: no device tree, addresses not compared')
    if args.gcc.is_file():
        text = args.gcc.read_text()
        for name, vendor in CLOCKS.items():
            body = re.search(r'struct clk_branch ' + vendor + r' = \{(.*?)\n\};', text, re.S).group(1)
            if int(re.search(r'\.enable_reg = (0x[0-9a-f]+)', body).group(1), 16) != int(clocks[name], 16) or 'enable_mask = BIT(0)' not in body:
                fail(f'{vendor} is not at {clocks[name]}')
        if set(CLOCKS) != set(clocks) or f'[GCC_UFS_PHY_BCR] = {{ 0x{values["bcr"][0]} }}' not in text:
            fail('the clock list or the reset differs from gcc-niobe.c')
    else:
        print('check-ufs-host: no gcc-niobe.c, clocks not compared')
    code = re.sub(r'//[^\n]*|/\*.*?\*/', '', (DEVICE / 'package/AxrpuckUfs.cpp').read_text() + (DEVICE / 'package/NiobeUfs.h').read_text(), flags=re.S)
    code = code.replace('reinterpret_cast<const volatile uint32_t *>', '')
    for bad in (r'\bwr\w*\s*\(', r'\bstr\b', r'IOBlockStorage', r'IOMedia', r'axrpuck_smmu_(attach|share)', r'IOBufferMemoryDescriptor', r'reinterpret_cast<volatile'):
        if re.search(bad, code):
            fail(f'the look must not write: {bad}')
    if 'kIOMapReadOnly' not in code:
        fail('the windows must be mapped read-only')
    print('check-ufs-host: ok')


if __name__ == '__main__':
    main()
