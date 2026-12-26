#!/usr/bin/env python3
"""Collect the puck's own video firmware under the name the kernel glue asks for.

  stage-video-firmware.py OUT --firmware FILE_OR_DIR

The source is a copy of the user's own puck's vpu33_4v.mbn, or the folder with vpu33_4v.mdt and its vpu33_4v.bNN pieces, made under Android;
VIDEO_CODEC.md says where it is. OUT must not exist; it gets vpu33_4v.mbn. Add it to a copy of the add-on as fw/vpu33_4v.mbn.
The headers are checked: signed (a hash segment inside the file) and small enough for its region. Its length and SHA-256 are printed for
notes. The file is proprietary: keep OUT and the add-on out of Git."""
import argparse
import hashlib
import struct
import sys
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
NAME = 'vpu33_4v'
REGION, LIMIT = 0x800000, 16 << 20


def headers(data):
    """(offset, bytes in the file, address, bytes in memory, flags, type) of each program header."""
    if len(data) < 52 or data[:4] != b'\x7fELF' or data[4] not in (1, 2):
        sys.exit('not an ELF image')
    if data[4] == 1:
        at, size, count = struct.unpack_from('<I', data, 28)[0], *struct.unpack_from('<HH', data, 42)
        layout, order = '<8I', (1, 4, 3, 5, 6, 0)
    else:
        at, size, count = struct.unpack_from('<Q', data, 32)[0], *struct.unpack_from('<HH', data, 54)
        layout, order = '<IIQQQQQQ', (2, 5, 4, 6, 1, 0)
    if size != struct.calcsize(layout) or not 0 < count <= 64 or at + size * count > len(data):
        sys.exit('bad program headers')
    rows = [struct.unpack_from(layout, data, at + size * i) for i in range(count)]
    return [tuple(row[i] for i in order) for row in rows]


def join(folder):
    table = (folder / f'{NAME}.mdt').read_bytes()
    rows = headers(table)
    size = max(offset + length for offset, length, *_ in rows)
    if size > LIMIT:
        sys.exit(f'{folder}: {size} bytes')
    image = bytearray(size)
    for i, (offset, length, *_) in enumerate(rows):
        if not length:
            continue
        piece = (folder / f'{NAME}.b{i:02}').read_bytes()
        if len(piece) != length:
            sys.exit(f'{NAME}.b{i:02}: {len(piece)} bytes, its header says {length}')
        image[offset:offset + length] = piece
    return bytes(image)


def check(data):
    rows = headers(data)
    hashed = [r for r in rows if r[4] >> 24 & 7 == 2]
    if len(hashed) != 1 or not hashed[0][1] or hashed[0][0] + hashed[0][1] > len(data):
        sys.exit('no signature segment in the file')
    loaded = [r for r in rows if r[5] == 1 and r[4] >> 24 & 7 != 2 and r[3]]
    if not loaded or any(r[1] > r[3] or r[0] + r[1] > len(data) for r in loaded):
        sys.exit('segments outside the file')
    span = max(r[2] + r[3] for r in loaded) - min(r[2] for r in loaded)
    if span > REGION:
        sys.exit(f'needs {span:#x} bytes, the region has {REGION:#x}')
    return span


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('out', type=Path)
    parser.add_argument('--firmware', type=Path, required=True)
    args = parser.parse_args()
    out, source = args.out.resolve(), args.firmware
    if out.exists():
        sys.exit(f'{out} exists')
    if out == DEVICE or DEVICE in out.parents:
        sys.exit('OUT must lie outside the repository')
    if source.is_dir():
        data = (source / f'{NAME}.mbn').read_bytes() if (source / f'{NAME}.mbn').is_file() else join(source)
    else:
        data = source.read_bytes()
    if len(data) > LIMIT:
        sys.exit(f'{source}: {len(data)} bytes')
    span = check(data)
    out.mkdir(parents=True)
    (out / f'{NAME}.mbn').write_bytes(data)
    print(f'{NAME}.mbn | {len(data)} bytes, {span:#x} in memory | {hashlib.sha256(data).hexdigest()}')


if __name__ == '__main__':
    main()
