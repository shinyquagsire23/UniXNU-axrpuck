#!/usr/bin/env python3
"""Host checks of the Wi-Fi and Bluetooth glue: compiles and runs package/tests/wireless_host.c on the Mac.

  check-wireless-host.py [--dts live.dts]
With the puck's own live device tree (not in Git) it also compares the generated PCIe tables, addresses, pins and stream IDs with it.
axrpuck_wireless.py --tree ... --out ... compiles the kernel side."""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
PACKAGE = DEVICE / 'package'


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
    text = path.read_text(errors='replace')
    source = {p: (PACKAGE / p).read_text() for p in ('AxrpuckWcn.h', 'AxrpuckPcie.cpp', 'AxrpuckBluetooth.cpp')}
    subprocess.run([sys.executable, str(DEVICE / 'scripts/make-axrpuck-pcie-tables.py'), str(path), '--check'], check=True)
    pcie, uart, wrapper = node(text, 'qcom,pcie@1c00000'), node(text, 'qcom,qup_uart@c88000'), node(text, 'qcom,qupv3_3_geni_se@cc0000')
    bases = cells(pcie, 'reg')[::2]

    def constant(name, file):
        return int(re.search(r'\b' + name + r' = (0x[0-9a-f]+|\d+)', source[file])[1], 0)

    def pin(name):
        return int(re.search(r'\bAXRPUCK_PIN_' + name + r' = (\d+)', source['AxrpuckWcn.h'])[1])
    expected = [
        ('PARF', constant('kParf', 'AxrpuckPcie.cpp') in bases), ('PHY', constant('kPhy', 'AxrpuckPcie.cpp') in bases),
        ('DBI', constant('kDbi', 'AxrpuckPcie.cpp') in bases), ('iATU', constant('kAtu', 'AxrpuckPcie.cpp') in bases),
        ('configuration space', constant('kConf', 'AxrpuckPcie.cpp') in bases), ('state manager', constant('kSm', 'AxrpuckPcie.cpp') in bases),
        ('stream base', constant('kStreamBase', 'AxrpuckPcie.cpp') in cells(pcie, 'iommu-map')),
        ('PERST', cells(pcie, 'perst-gpio')[1] == pin('PERST')), ('WAKE', cells(pcie, 'wake-gpio')[1] == pin('WAKE')),
        ('WLAN_EN', cells(text, 'wlan-en-gpio')[1] == pin('WLAN_EN')), ('BT_EN', cells(text, 'qcom,bt-reset-gpio')[1] == pin('BT_EN')),
        ('UART', constant('kUart', 'AxrpuckBluetooth.cpp') == cells(uart, 'reg')[0]),
        ('UART interrupt', cells(uart, 'interrupts-extended')[1:4] == [0, 73, 4]),
        ('UART stream', constant('kStream', 'AxrpuckBluetooth.cpp') == cells(wrapper, 'iommus')[1]),
        ('UART DMA window', constant('kDmaBase', 'AxrpuckBluetooth.cpp') == cells(wrapper, 'qcom,iommu-dma-addr-pool')[0]),
    ]
    wrong = [name for name, good in expected if not good]
    if wrong:
        raise SystemExit('the device tree disagrees about: ' + ', '.join(wrong))
    print(f'PASS: {len(expected)} addresses, pins and streams agree with {path.name}')


parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--dts', type=Path)
args = parser.parse_args()
with tempfile.TemporaryDirectory() as directory:
    binary = Path(directory) / 'wireless_host'
    subprocess.run(['xcrun', 'clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                    str(PACKAGE / 'tests/wireless_host.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
if args.dts:
    device_tree(args.dts)
