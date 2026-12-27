#!/usr/bin/env python3
"""campicture.py LOG ROUND OUT.png: the small camera picture that cam-check=1 wrote to the log (see camcheck.c). Missing lines stay red."""
import re
import sys

from PIL import Image

log, number, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
picture = Image.new('RGB', (80, 128), (255, 0, 0))
found = set()
for m in re.finditer(rb'cam%d row (\d{3}) ([0-9a-f]{160})' % number, open(log, 'rb').read()):
    y = int(m[1])
    if y < 128:
        found.add(y)
        for x, v in enumerate(bytes.fromhex(m[2].decode())):
            picture.putpixel((x, y), (v, v, v))
print(f'{len(found)} of 128 lines')
picture.resize((640, 1024), Image.NEAREST).save(out)
