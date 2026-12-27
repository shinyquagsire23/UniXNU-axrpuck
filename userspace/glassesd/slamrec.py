#!/usr/bin/env python3
"""Takes a slam-rec=1 recording (slamrec.h) out of a puck log: slamrec.py LOG OUT.bin. Says what is missing."""
import base64, re, struct, sys

SIZES = {ord('I'): struct.calcsize('<BQ6f'), ord('P'): struct.calcsize('<BQQ4f'), ord('R'): struct.calcsize('<BQQb17d'), ord('H'): struct.calcsize('<BQ7f')}

def main():
    found, total = {}, 0
    for m in re.finditer(rb'slamrec (\d+)/(\d+) ([A-Za-z0-9+/=]+)', open(sys.argv[1], 'rb').read()):
        number, total = int(m[1]), int(m[2])
        whole = len(m[3]) == 320 or (number == total - 1 and len(m[3]) % 4 == 0)
        if whole: found.setdefault(number, base64.b64decode(m[3]))      # each line comes twice; one with other text in it does not count
    missing = [i for i in range(total) if i not in found]
    if not total or missing:
        sys.exit(f'{len(found)} of {total} lines; missing {missing[:10]}')
    data, at, count = b''.join(found[i] for i in range(total)), 0, {}
    while at < len(data):
        size = SIZES[data[at]]
        count[chr(data[at])] = count.get(chr(data[at]), 0) + 1
        at += size
    if at != len(data): sys.exit('the last record is cut short')
    open(sys.argv[2], 'wb').write(data)
    print(f'{len(data)} bytes: {count}')

if __name__ == '__main__': main()
