#!/usr/bin/env python3
"""Collect the puck's own Wi-Fi and Bluetooth firmware under the names the kernel glue asks for.

  stage-wireless-firmware.py OUT --wlan DIR --bdwlan FILE [--bluetooth DIR]

DIR and FILE are copies of the user's own puck's vendor files, made under Android; WIFI_BLUETOOTH.md says which. OUT must not exist.
It gets wlan/{amss,m3,board,regdb}.bin and bt/hmt*; add them to a copy of the add-on with
  add-addon-dir.py IN.bin OUT.bin fw/wlan OUT/wlan   and   add-addon-dir.py IN.bin OUT.bin fw/bt OUT/bt
Lengths and SHA-256 are printed for notes. The files are proprietary: keep OUT and the add-on out of Git. Never put board data of
another device here: it holds the radio's calibration and transmit limits."""
import argparse
import hashlib
import re
import shutil
import sys
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
LIMIT = 16 << 20


def pick(directory, *names):
    for name in names:
        for path in (directory / name, directory / 'kiwi' / name):
            if path.is_file():
                return path
    sys.exit(f'{directory}: none of {", ".join(names)}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('out', type=Path)
    parser.add_argument('--wlan', type=Path, required=True)
    parser.add_argument('--bdwlan', type=Path, required=True, help='the board data file Android loads on this puck')
    parser.add_argument('--bluetooth', type=Path)
    args = parser.parse_args()
    out = args.out.resolve()
    if out.exists():
        sys.exit(f'{out} exists')
    if out == DEVICE or DEVICE in out.parents:
        sys.exit('OUT must lie outside the repository')
    if not args.bdwlan.is_file() or not args.bdwlan.name.startswith('bdwlan'):
        sys.exit(f'{args.bdwlan}: not a bdwlan file')
    files = {'wlan/amss.bin': pick(args.wlan, 'amss20.bin', 'amss.bin'), 'wlan/m3.bin': pick(args.wlan, 'm3.bin'),
             'wlan/board.bin': args.bdwlan, 'wlan/regdb.bin': pick(args.wlan, 'regdb.bin')}
    if args.bluetooth:
        found = [p for p in sorted(args.bluetooth.iterdir()) if p.is_file() and re.fullmatch(r'hmt(btfw|nv)20\.[a-z0-9]+', p.name)]
        if not any(p.name == 'hmtbtfw20.tlv' for p in found) or not any(p.name.startswith('hmtnv20.') for p in found):
            sys.exit(f'{args.bluetooth}: needs hmtbtfw20.tlv and an hmtnv20 file')
        files.update({f'bt/{p.name}': p for p in found})
    for name, path in files.items():
        if not 0 < path.stat().st_size <= LIMIT:
            sys.exit(f'{path}: {path.stat().st_size} bytes')
    for name, path in files.items():
        target = out / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)
        data = target.read_bytes()
        print(f'{name} | {path.name} | {len(data)} | {hashlib.sha256(data).hexdigest()}')


if __name__ == '__main__':
    main()
