#!/usr/bin/env python3
"""Make the add-on's royad directory for visionOS 27.2.1 (24N124): the screenshot and recording service waits longer for its first picture.

  build-axrpuck-royad.py OS_ROOT OUTDIR

OS_ROOT is the mounted system volume of the IPSW. royad puts a black picture into a screenshot when none has come within a second, and gives
up a request after as long. The room behind a screenshot (xr/AxrpuckRoom.h) needs more: the glasses' colour camera has to start and find its
exposure. Here both take 4.2 seconds; nothing else changes. OUTDIR gets
  royad/royad.delta                 the kernel makes royad/bin/royad from the OS volume's own and this
  royad/bin/AxrpuckRoyad.runtime    the marker that shows the mount
  trust.json                        the CDHash for make-ram-trust.py --cdhash
Then, for an image: add-addon-dir.py IN.bin OUT.bin royad OUTDIR/royad. OUTDIR is made from Apple's program: never commit it."""
import hashlib
import importlib.util
import json
import shutil
import struct
import sys
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
ROYAD = 'System/Library/PrivateFrameworks/Roya.framework/royad/royad'
BASE = 0x100000000
# Where the second is loaded into w1 for dispatch_time() and dispatch_walltime(): issueBlankFrame of the depth input, issueBlankFrames of what
# the three share (black 90 times a second from then on), issueBlankFrame of colour and alpha, and getScreenshotWithReply:.
PLACES = 0x10003d440, 0x10007e73c, 0x100135d68, 0x1001a9318, 0x1001da7d0
BEFORE, AFTER = 1_000_000_000, 4_200_000_000   # 32 bits hold no more than 4.29 s


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace('-', '_'), DEVICE / 'scripts' / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def constant(value):
    """mov w1, #low; movk w1, #high, lsl #16"""
    return struct.pack('<II', 0x52800001 | (value & 0xffff) << 5, 0x72a00001 | (value >> 16) << 5)


def change(source, macho):
    data = bytearray(source)
    for place in PLACES:
        at = place - BASE
        if data[at:at + 8] != constant(BEFORE):
            sys.exit(f'{place:#x}: not the instructions of build 24N124')
        data[at:at + 8] = constant(AFTER)
    touched = {p - BASE for p in PLACES}
    result = {}
    for kind, directory in macho.code_directories(data):
        slots, digest, size = macho.pages(source, directory)
        for at, start, stop in slots:
            if source[at:at + size] != digest(start, stop):
                sys.exit(f'the signature does not match the file before the change (page {start:#x})')
        slots, digest, size = macho.pages(data, directory)
        for at, start, stop in slots:
            if any(t < stop and t + 8 > start for t in touched):
                data[at:at + size] = digest(start, stop)
        length, = struct.unpack_from('>I', data, directory + 4)
        name = macho.HASHES[data[directory + 37]][0]
        result[kind] = hashlib.new(name, data[directory:directory + length]).hexdigest()[:40]
    return bytes(data), result[max(result)]


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    os_root, out = (Path(a).resolve() for a in sys.argv[1:])
    if out == DEVICE or DEVICE in out.parents:
        sys.exit('OUTDIR must lie outside the repository')
    sys.dont_write_bytecode = True
    audio = load('build-axrpuck-audio')     # the delta format the kernel reads
    source = (os_root / ROYAD).read_bytes()
    target, cdhash = change(source, load('inject-dylib'))
    blob = audio.delta(source, target)
    if audio.apply(source, blob) != target:
        sys.exit('delta: does not reproduce the changed program')
    stage = out / 'royad'
    shutil.rmtree(stage, ignore_errors=True)
    (stage / 'bin').mkdir(parents=True)
    (stage / 'royad.delta').write_bytes(blob)
    (stage / 'bin/AxrpuckRoyad.runtime').write_text(hashlib.sha256(target).hexdigest() + '\n')
    (out / 'royad.changed').write_bytes(target)
    (out / 'trust.json').write_text(json.dumps({'royad': cdhash}) + '\n')
    print(f'royad.delta {len(blob)} bytes, cdhash {cdhash}')


if __name__ == '__main__':
    main()
