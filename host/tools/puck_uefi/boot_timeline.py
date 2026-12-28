#!/usr/bin/env python3
"""Stamp boot milestones as they arrive in a QcomXnuUsbDebug capture log (the collector writes no times).

  boot_timeline.py LOG [--seconds N] [--output FILE.json]

Follows LOG (waiting for it to appear), records the wall time each milestone's first line arrives, relative to the
log's first line, and prints them as they land. Ends when every milestone was seen or after --seconds. The
milestones are the debug disk's milestones as well: everything after the kernel comes from the bridge.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

MILESTONES = [
    ('kernel', re.compile(r'Darwin Kernel Version|UniXNU')),
    ('bridge online', re.compile(r'QCOM USB BLOCK: .*(online|serving|host image)')),
    ('launchd', re.compile(r'PROC initial|launchd\[1\]')),
    ('early boot complete', re.compile(r'Early boot complete')),
    ('backboardd', re.compile(r'PROC \+ backboardd|backboardd\[\d+\]')),
    ('SurfBoard', re.compile(r'PROC \+ SurfBoard|SurfBoard\[\d+\]')),
    ('render loop', re.compile(r'Starting render loop')),
    ('makod up', re.compile(r'makod\[\d+\] .*RayMapManager')),
]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('log', type=Path)
    p.add_argument('--seconds', type=float, default=1200)
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    end = time.monotonic() + a.seconds
    while not a.log.exists():
        if time.monotonic() > end:
            sys.exit('no log')
        time.sleep(0.5)
    seen: dict[str, float] = {}
    start = None
    with a.log.open('rb') as f:
        pending = b''
        while time.monotonic() < end and len(seen) < len(MILESTONES):
            chunk = f.read(1 << 16)
            if not chunk:
                time.sleep(0.2)
                continue
            now = time.monotonic()
            if start is None:
                start = now
            pending += chunk
            *lines, pending = pending.split(b'\n')
            for raw in lines:
                line = raw.decode('utf-8', 'replace')
                for name, pattern in MILESTONES:
                    if name not in seen and pattern.search(line):
                        seen[name] = round(now - start, 1)
                        print(f'{seen[name]:8.1f} s  {name}', flush=True)
    if a.output:
        a.output.write_text(json.dumps(seen, indent=1) + '\n')


if __name__ == '__main__':
    main()
