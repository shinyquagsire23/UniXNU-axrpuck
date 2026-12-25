#!/usr/bin/env python3
"""Host checks of the system cache driver's table (package/NiobeLlcc.h).

1. The window and version against the puck's live device tree (--dts, skipped with a notice when the file is absent).
2. The slices against niobe_data of the puck's own llcc-qcom.ko (--module, skipped when not given; the file stays out of Git).
3. The attribute values against numbers worked out by hand from the vendor's formula.
"""
import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
TEST = r'''
#include <stdio.h>
#include "NiobeLlcc.h"
using namespace niobe_llcc;
static_assert(attr1Value(kSlices[0]) == 0x40000010, "cpu: 4 MiB over 4 banks in 64-byte lines, priority 1");
static_assert(attr1Value(kSlices[5]) == 0x0c000018, "smmu-walks: 768 KiB, priority 1, fixed");
static_assert(attr0(1) == 0x21008 && attr1(1) == 0x2100c && attr2(31) == 0x2117c && status(31) == 0x1f004, "registers");
static_assert(withBit(0xf, 1, false) == 0xd && withBit(0, 31, true) == 0x80000000, "bits");
int main() {
    printf("window %llx %x\n", (unsigned long long)kBroadcast, kWindow);
    for (const Slice &s : kSlices)
        printf("%u %u %u %d %d %d %d %d\n", s.id, s.maxKiB, s.priority, s.fixedSize, s.onAtStart, s.writeScid, s.writeCacheable, s.oneway);
}
'''


def fail(message):
    raise SystemExit('check-llcc-host: ' + message)


def module_slices(path):
    """niobe_data: 52-byte rows of nine words and thirteen flags."""
    data = path.read_bytes()
    table = struct.unpack_from('<Q', data, 0x28)[0]
    count = struct.unpack_from('<H', data, 0x3c)[0]
    sections = [struct.unpack_from('<IIQQQQIIQQ', data, table + 64 * i) for i in range(count)]
    for section in sections:
        if section[1] != 2:
            continue
        names = sections[section[6]][4]
        for at in range(section[4], section[4] + section[5], 24):
            name, _, _, index, value, size = struct.unpack_from('<IBBHQQ', data, at)
            if data[names + name:data.index(b'\0', names + name)] == b'niobe_data':
                rows = [data[sections[index][4] + value + at:][:52] for at in range(0, size, 52)]
                break
    found = []
    for row in rows:
        _, slice_id, size, priority, fixed, bonus, reserved, mode, probe = struct.unpack_from('<9I', row)
        flags = row[36:49]
        if bonus != 0xffffffff or reserved or mode or probe or any(flags[i] for i in (0, 1, 5, 6, 7, 8, 10, 11, 12)):
            fail(f'slice {slice_id} has settings NiobeLlcc.h does not know')
        found.append([slice_id, size, priority, fixed & 1, flags[2], flags[3], flags[4], flags[9]])
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dts', type=Path, default=DEVICE.parents[1] / 'captures/platform/niobe_live.dts')
    parser.add_argument('--module', type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        source, binary = Path(directory) / 'llcc.cpp', Path(directory) / 'llcc'
        source.write_text(TEST)
        subprocess.run(['xcrun', 'clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(DEVICE / 'package'), str(source),
                        '-o', str(binary)], check=True)
        window, *rows = subprocess.run([str(binary)], check=True, capture_output=True, text=True).stdout.splitlines()
    print('PASS: attribute values and registers')
    if args.dts.is_file():
        text = args.dts.read_text()
        node = text[text.index('cache-controller@25004000 {'):][:500]
        reg = [int(v, 16) for v in re.search(r'reg = <([^>]*)>', node).group(1).split()]
        if '"qcom,llcc-v50"' not in node or 'cap-based-alloc-and-pwr-collapse' not in node or window != f'window {reg[2]:x} {reg[3]:x}':
            fail('the window or version differs from the live tree')
        print('PASS: window and version match the live device tree')
    else:
        print(f'SKIP: {args.dts} is absent', file=sys.stderr)
    if args.module:
        if sorted(module_slices(args.module)) != sorted([int(v) for v in row.split()] for row in rows):
            fail('the slices differ from the module')
        print(f'PASS: {len(rows)} slices match the vendor module')
    else:
        print('SKIP: no --module, slices not compared', file=sys.stderr)


if __name__ == '__main__':
    main()
