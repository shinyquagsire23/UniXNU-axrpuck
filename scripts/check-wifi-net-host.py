#!/usr/bin/env python3
"""UniXNU-sheng's host tests of its WifiNet.cpp, run on package/AxrpuckWifiNet.cpp and the WifiScan headers.

The tests stay in the sheng checkout; what differs here is changed in a copy: the interface comes from AxrpuckWlan.cpp (whose link events the
stand-in below makes), the pinned Ath12kWifi has neither checksum results nor nw_wifi_teardown_pending, and no stage is timed.

usage: check-wifi-net-host.py --sheng UNIXNU_SHENG --ath12k ATH12KWIFI --xnu XNU --out DIR
"""
import argparse
import re
import shutil
import subprocess
import sys
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
WLAN = '''
using ifnet_t = int;
static ifnet_t axrpuck_wlan_ifnet() { return gIf; }
'''
LINK = '''[[maybe_unused]] static void *gHeldScan;
[[maybe_unused]] static void held_results_ready(void *, void *) {}
static const char *ifnet_name(int) { return "en"; }
static unsigned ifnet_unit(int) { return 0; }
static void axrpuck_wifi_wake() {}
[[maybe_unused]] static void axrpuck_wlan_speed(uint64_t) {}
static void axrpuck_wlan_link(bool up) {
    if_flags = up ? if_flags | IFF_RUNNING : if_flags & ~IFF_RUNNING;
    sent.push_back({KEV_NETWORK_CLASS, up ? KEV_DL_LINK_ON : KEV_DL_LINK_OFF, {}});
}
'''


def edit(text, *pairs):
    for old, new in pairs:
        if old not in text:
            sys.exit(f'check-wifi-net-host: the test no longer has {old[:80]!r}')
        text = text.replace(old, new)
    return text


def cut(text, start, end):
    if start not in text or end not in text.split(start, 1)[1]:
        sys.exit(f'check-wifi-net-host: the test no longer has {start[:80]!r}')
    head, tail = text.split(start, 1)
    return head + end + tail.split(end, 1)[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ('sheng', 'ath12k', 'xnu', 'out'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    root = args.out.resolve()
    for folder in ('scripts', 'package/tests', 'build', 'drivers', 'patches/xnu-12377'):
        (root / folder).mkdir(parents=True, exist_ok=True)
    module = root / 'drivers/Ath12kWifi/include'
    module.mkdir(parents=True, exist_ok=True)
    for header in (args.ath12k / 'include').glob('*.h'):
        shutil.copy(header, module)
    shutil.copy(DEVICE / 'package/AxrpuckWifiNet.cpp', root / 'package/WifiNet.cpp')
    for header in DEVICE.glob('package/WifiScan*.h'):
        shutil.copy(header, root / 'package')
    for test in args.sheng.glob('package/tests/wifi_scan*'):
        shutil.copy(test, root / 'package/tests')
    patch = 'patches/xnu-12377/sheng-wifi-association-event.patch'
    shutil.copy(DEVICE / patch, root / patch)
    scripts = {name: (args.sheng / f'scripts/check-wifi-{name}.py').read_text()
               for name in ('association', 'event', 'rx', 'scan-host', 'scan-policy-host', 'scan-result-host')}
    s = edit(scripts['association'], ("'// What the address configuration exchanges'", "'// What crosses the interface'"),
             ('static int gIf = 1;\n', 'static int gIf = 1;\n' + WLAN),
             ('static uint8_t seen_ssid[32], seen_bssid[6];\n', LINK + 'static uint8_t seen_ssid[32], seen_bssid[6];\n'),
             ('calls == 1 && gUserJoin && gKeyed', 'calls == 1 && gKeyed'))
    scripts['association'] = cut(s, '    // Preceding kDisassociate that synchronously cleared', '    // Connection ID, protocol cleanup complete')
    s = edit(scripts['rx'], ('static int sheng_ethernet_ifnet() { return gIf; }', 'static int axrpuck_wlan_ifnet() { return gIf; }'),
             ('for eth_mode in (1, 0):', 'for eth_mode in (1,):'))
    s = cut(s, '  // Hardware RX checksum offload classification', '  const auto calls = input_calls;')
    s = cut(s, '  // Without log-wifi=1 no clock is read', '  puts("PASS: production RX batching')
    scripts['rx'] = re.sub(r'  assert\([^\n]*(?:gRxTime|ordered)[^\n]*\n', '', s).replace('HW RX checksum offload, ', '').replace(
        'stage timing only on request and ', '')
    scripts['event'] = re.sub(r"source=root/'[^']*'", lambda _: f'source=Path({str((args.xnu / "bsd/kern/kern_event.c").resolve())!r})', scripts['event'])
    for name in ('association', 'rx'):   # the stand-ins of what is cut out above are unused
        scripts[name] = re.sub(r'''(['"])-Wextra\1''', r'\1-Wextra\1, \1-Wno-unused\1', scripts[name])
    failed = []
    for name, text in scripts.items():
        script = root / f'scripts/check-wifi-{name}.py'
        script.write_text(text)
        result = subprocess.run([sys.executable, str(script)], capture_output=True, text=True)
        lines = (result.stdout + ('' if not result.returncode else result.stderr)).strip().splitlines()
        print('\n'.join(lines[-1:] if not result.returncode else lines[-25:]))
        if result.returncode:
            failed.append(name)
    if failed:
        sys.exit('FAIL: ' + ', '.join(failed))
    print(f'PASS: {len(scripts)} host tests of the Wi-Fi network side')


if __name__ == '__main__':
    main()
