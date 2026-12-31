#!/usr/bin/env python3
"""Build the audio files of the GPU add-on (boot argument aud=1): the HAL plug-in and what VirtualAudio needs to route to it.

  build-axrpuck-audio.py OS_ROOT OUTDIR

OS_ROOT is the mounted visionOS 24N124 system volume. Writes OUTDIR/audio, the tree the kernel mounts from /private/var/ngpu/audio
(patches/xnu-12377/niobe-audio-addon.patch):
  hal/AxrpuckAudio.driver         over /System/Library/Audio/Plug-Ins/HAL
  plugins/VirtualAudio.plugin     over the bundle of that name in /Library/Audio/Plug-Ins/HAL, without its executable
  VirtualAudio.delta              the kernel makes that executable from the OS volume's own and this
  vad                             over /Library/Audio/Tunings/AID10001/VAD
and OUTDIR/trust.json with the two CDHashes for make-ram-trust.py --cdhash. Runs the host tests of the plug-in's C parts first.

Then, for a test image: add-addon-dir.py IN.bin OUT.bin audio OUTDIR/audio, and both CDHashes in the trust cache.

The delta exists because the whole executable (2.9 MB compressed) does not fit below the add-on's 64 MiB limit. The VirtualAudio edits
are those of vphone-cli's "cfw patch-virtualaudio" (-speaker-raw, -mute, -sp-gate and -volume-gate) for this exact build: branches past
the throws of the speaker route on hardware without Vision Pro's speaker pods. OUTDIR holds Apple data: never commit it."""
import hashlib
import json
import plistlib
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
HAL = DEVICE / 'hal/AxrpuckAudio'
TARGET = 'arm64e-apple-xros27.0'
WARNINGS = ['-Wall', '-Wextra', '-Werror']
VIRTUAL_AUDIO = 'Library/Audio/Plug-Ins/HAL/VirtualAudio.plugin'
VAD = 'Library/Audio/Tunings/AID10001/VAD'
SOURCE_SHA256 = '8d1b8dc52c53d30e0e660586d329ca8e94ca66ee1912b46ead262bcda2cdb6fd'
PATCHED_SHA256 = 'ba662df70d9ff492a7c0dc5a4c28fe090a7b9c978cb0832392f65f54940296fc'
# file offset, old word, new word
VIRTUAL_AUDIO_WORDS = (
    (0x25ad64, 0x52800280, 0x17ffff46),   # speaker protection gate, playback route
    (0x25bf8c, 0x528001c0, 0x17fffbc7),   # volume mode precondition
    (0x25e460, 0x52800280, 0x17ffff5e),   # speaker protection gate, play and record route
    (0x33f73c, 0x52800200, 0x140000e8),   # speaker route walker: four throws and a terminate
    (0x33fccc, 0x52800200, 0x17ffff84),
    (0x33fd08, 0x52800200, 0x17ffff75),
    (0x33fe14, 0x52800200, 0x17ffff32),
    (0x33ff84, 0x9407ba52, 0x17fffed6),
    (0x49f274, 0x52800400, 0x17ffff38),   # the route's unmute
)
APPLE_EFFECT = int.from_bytes(b'appl', 'big')


def run(*command):
    subprocess.run([str(c) for c in command], check=True)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def sign(path, identifier):
    """Ad hoc, 4 KiB pages; returns the CDHash."""
    run('codesign', '--force', '--sign', '-', '--pagesize', '4096', '--identifier', identifier, path)
    run('codesign', '--verify', '--strict', path)
    detail = subprocess.run(['codesign', '--display', '--verbose=4', str(path)], capture_output=True, text=True, check=True).stderr
    if not re.search(r'^Page size=4096$', detail, re.M):
        sys.exit(f'{path} is not signed with 4 KiB pages')
    return re.search(r'^CDHash=([0-9a-f]{40})$', detail, re.M)[1]


def host_tests(tmp):
    for name, sources in (('mix', ('tests/AxrpuckAudioMixTests.c', 'AxrpuckAudioMix.c')),
                          ('clock', ('tests/VirtIOSoundClockTests.c', 'VPVirtIOSoundClock.c')),
                          ('mic', ('tests/AxrpuckMicReaderTests.c', 'AxrpuckMicReader.c'))):
        program = tmp / name
        run('xcrun', 'clang', *WARNINGS, '-O2', '-I', HAL, '-I', DEVICE / 'package', *(HAL / s for s in sources), '-o', program)
        run(program)


def plugin(bundle):
    sdk = subprocess.check_output(['xcrun', '--sdk', 'xros', '--show-sdk-path'], text=True).strip()
    bundle.mkdir(parents=True)
    run('xcrun', '--sdk', 'xros', 'clang', '-target', TARGET, '-isysroot', sdk, '-Os', '-g0', '-fobjc-arc', '-fvisibility=hidden',
        *WARNINGS, '-I', HAL, '-I', DEVICE / 'package', '-bundle', HAL / 'AxrpuckAudioPlugin.m', HAL / 'AxrpuckAudioMix.c',
        HAL / 'AxrpuckMicReader.c', HAL / 'VPVirtIOSoundClock.c', HAL / 'AudioServerDriver.tbd', '-framework', 'Foundation', '-framework', 'IOKit',
        '-Wl,-not_for_dyld_shared_cache', '-o', bundle / 'AxrpuckAudio')
    shutil.copyfile(HAL / 'Info.plist', bundle / 'Info.plist')
    return sign(bundle, 'org.unixnu.axrpuck.audio')


def delta(source, target):
    """Header: magic, source and target sizes, record count, SHA-256 of both. Records: offset, length, the target's bytes padded to 8.
    The target is the source cut or zero-extended to its size, with the records written over it."""
    base = source[:len(target)] + bytes(max(0, len(target) - len(source)))
    records, at = [], 0
    while at < len(target):
        if base[at:at + 4096] == target[at:at + 4096]:
            at += 4096
            continue
        while base[at] == target[at]:
            at += 1
        end = last = at
        # One record until 16 equal bytes in a row.
        while end < len(target) and end - last <= 16:
            if base[end] != target[end]:
                last = end
            end += 1
        records.append((at, target[at:last + 1]))
        at = last + 1
    out = b'AXAUDLT1' + struct.pack('<QQII', len(source), len(target), len(records), 0)
    out += hashlib.sha256(source).digest() + hashlib.sha256(target).digest()
    for offset, data in records:
        out += struct.pack('<QQ', offset, len(data)) + data + bytes(-len(data) % 8)
    return out


def apply(source, blob):
    source_size, size, count, _ = struct.unpack_from('<QQII', blob, 8)
    if source_size != len(source) or hashlib.sha256(source).digest() != blob[32:64]:
        sys.exit('delta: wrong source')
    out, at = bytearray(source[:size] + bytes(max(0, size - len(source)))), 96
    for _ in range(count):
        offset, length = struct.unpack_from('<QQ', blob, at)
        out[offset:offset + length] = blob[at + 16:at + 16 + length]
        at += 16 + ((length + 7) & ~7)
    if at != len(blob) or hashlib.sha256(out).digest() != blob[64:96]:
        sys.exit('delta: wrong result')
    return bytes(out)


def virtual_audio(os_root, out, tmp):
    source = (os_root / VIRTUAL_AUDIO / 'VirtualAudio').read_bytes()
    if sha(source) != SOURCE_SHA256:
        sys.exit(f'{os_root / VIRTUAL_AUDIO} is not the 24N124 plug-in')
    data = bytearray(source)
    for offset, old, new in VIRTUAL_AUDIO_WORDS:
        if struct.unpack_from('<I', data, offset)[0] != old:
            sys.exit(f'VirtualAudio: unexpected word at {offset:#x}')
        struct.pack_into('<I', data, offset, new)
    if sha(data) != PATCHED_SHA256:
        sys.exit('VirtualAudio: the patched file differs from the one that was checked')
    bundle = tmp / 'VirtualAudio.plugin'
    shutil.copytree(os_root / VIRTUAL_AUDIO, bundle, copy_function=shutil.copyfile)
    executable = bundle / 'VirtualAudio'
    executable.write_bytes(data)
    executable.chmod(0o755)
    cdhash = sign(bundle, 'com.apple.audio.CoreAudio.VirtualAudio')
    target = executable.read_bytes()
    blob = delta(source, target)
    if apply(source, blob) != target:
        sys.exit('delta: does not reproduce the signed file')
    (out / 'VirtualAudio.delta').write_bytes(blob)
    shutil.copytree(bundle, out / 'plugins/VirtualAudio.plugin', ignore=shutil.ignore_patterns('VirtualAudio'))
    return cdhash, len(blob)


def tuning(os_root, out):
    """Every effect of speaker_general.austrip made by Apple's processing units off: they are tuned for the headset's speaker pods.
    The crossover's own boxes stay, so the device gets L, L, R, R."""
    shutil.copytree(os_root / VAD, out, copy_function=shutil.copyfile)
    path = out / 'speaker_general.austrip'
    strip = plistlib.loads(path.read_bytes())
    changed = []
    for effect in strip['strips'][0]['effects']:
        if effect['unit']['manufacturer'] == APPLE_EFFECT and not effect['bypass']:
            effect['bypass'] = 1
            changed.append(effect['displayname'])
    if 'systemEQ' not in changed:
        sys.exit(f'{path}: no systemEQ to bypass')
    path.write_bytes(plistlib.dumps(strip, fmt=plistlib.FMT_BINARY))
    return changed


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    os_root, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    audio = out / 'audio'
    shutil.rmtree(audio, ignore_errors=True)
    audio.mkdir(parents=True)
    with tempfile.TemporaryDirectory() as tmp:
        host_tests(Path(tmp))
        plugin_hash = plugin(audio / 'hal/AxrpuckAudio.driver')
        virtual_hash, delta_bytes = virtual_audio(os_root, audio, Path(tmp))
    changed = tuning(os_root, audio / 'vad')
    (out / 'trust.json').write_text(json.dumps({'AxrpuckAudio': plugin_hash, 'VirtualAudio': virtual_hash}, indent=2) + '\n')
    print(f'speaker_general.austrip: bypassed {", ".join(changed)}')
    print(f'VirtualAudio.delta: {delta_bytes} bytes')
    print(f'PASS: {audio}\ntrust: --cdhash {plugin_hash} --cdhash {virtual_hash}')


if __name__ == '__main__':
    main()
