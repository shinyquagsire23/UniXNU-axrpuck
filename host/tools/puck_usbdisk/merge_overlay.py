#!/usr/bin/env python3
"""merge_overlay.py IMAGE OVERLAY PART OUT: a new raw image of partition PART: IMAGE (cloned, not changed) with the sectors that a
composite disk's --overlay holds for it. The daemon must not be running. Then `--part PART=OUT` with a new overlay file continues from
the merged state, and OUT can be attached on the Mac (hdiutil attach -imagekey diskimage-class=CRawDiskImage)."""
import os, re, subprocess, sys
from pathlib import Path

if len(sys.argv) != 5:
    sys.exit(__doc__)
image, overlay, part, out = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3], Path(sys.argv[4])
if out.exists():
    sys.exit(f'{out} exists')
layout = Path(str(overlay) + '.layout').read_text()
match = re.search(rf'^{re.escape(part)} first (\d+) sectors (\d+) size (\d+)', layout, re.M)
if not match:
    sys.exit(f'no partition {part} in:\n{layout}')
first, sectors, size = map(int, match.groups())
if image.stat().st_size != size:
    sys.exit(f'{image}: {image.stat().st_size} bytes, the overlay expects {size}')
bitmap = Path(str(overlay) + '.bitmap').read_bytes()
subprocess.run(['cp', '-c', str(image), str(out)], check=True)
src, dst = os.open(overlay, os.O_RDONLY), os.open(out, os.O_RDWR)
sector, end, copied = first, first + sectors, 0
while sector < end:
    if not sector & 7 and not bitmap[sector >> 3]:
        sector += 8
        continue
    if not bitmap[sector >> 3] >> (sector & 7) & 1:
        sector += 1
        continue
    start = sector
    while sector < end and sector - start < 2048 and bitmap[sector >> 3] >> (sector & 7) & 1:
        sector += 1
    data = os.pread(src, (sector - start) * 512, start * 512)
    if len(data) != (sector - start) * 512 or os.pwrite(dst, data, (start - first) * 512) != len(data):
        sys.exit(f'short copy at sector {start}')
    copied += sector - start
os.fsync(dst)
print(f'{out}: {copied} sectors ({copied >> 11} MiB) of {overlay.name} on {image.name}')
