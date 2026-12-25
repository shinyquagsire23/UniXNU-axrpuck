#!/usr/bin/env python3
"""Give the payload kernel visionOS 24N124's sandbox profiles in place of iPadOS 24A446's.

The kernel links iPadOS 24A446's Sandbox kext (the OS profile stands in for visionOS), and with it iPadOS's two profile
collections: "builtin collection" (the per-daemon profiles) and "autobox collection" (Protobox, which confines hardened
processes). visionOS daemons then run under iPadOS rules: Protobox denied polarisd `iokit-open-service AppleMSGKext` and
`syscall-mig 133` (polarisd has no Protobox profile of its own on iPadOS) and it crash-looped, which left wakeboardd waiting
in -[PSSGClient registerClient]. backboardd's profile has no `com.apple.wakeboard.hmdproperties`.

Both kexts are Sandbox-3051 (iPadOS 3051.0.52, visionOS 3051.40.81). Their operation tables (209 names, same order), their
__cstring sections (every filter and modifier name) and the collections' header (0x8000, 0xcc operations, which the loader
checks) are identical, so the iPadOS code reads the visionOS collections as it reads its own. Each visionOS collection is
smaller than the iPadOS one: it is written over it, the rest is zeroed, and the size the kext passes to its collection loader
(a mov/movk pair into w3 next to the collection's name) becomes the visionOS size. The platform profile stays iPadOS's: the
kext's code carries metadata for it (a 32-byte constant and a 0x30 count) that differs on visionOS.

One literal is changed in the visionOS autobox collection: the service class AppleParavirtDisplay (the virtual machines'
framebuffer) becomes NativeLegacyDisplay. A literal is a byte 0x40 + length - 1 and its characters, and consecutive literals
match one after the other, so the 20 characters' 21 bytes become "Native" and "LegacyDisplay" (1 + 6 + 1 + 13 bytes). The
board's framebuffer is UniXNU's NativeLegacyDisplay, a subclass of iPadOS's IOMobileFramebufferLegacy: with the virtual product
identity, wakeboardd presents through the framebuffer, and Protobox refused it `iokit-open-service NativeLegacyDisplay` (its
IOMobileFramebuffer rule does not match the class either). The board has no paravirtual display.

Two profiles lose their names: Protobox confines a program by the name of its file, and the service that talks to the board's glasses
(tools/puck_glassesd in the bring-up repository) runs under the name of mtmergeprops, which only serves Apple's touch hardware and
whose profile allows neither the network nor a timed wait. wifiFirmwareLoader loses its name for the same reason: the Wi-Fi supplicant
(scripts/build-wifi-supplicant.sh) runs under it.

Every input is pinned by SHA-256. The visionOS collections are found in the visionOS kernelcache by their pinned hashes.
Everything written lies in com.apple.security.sandbox's own ranges, outside the kernel's __text (the source corecrypto POST
HMAC covers that one).

usage: patch-sandbox-collections.py KERNEL --vision-kernelcache KERNELCACHE
       (board.toml [payload] kernel_patch_tools runs it on the payload's copy of kernel.macho)
"""
import argparse
import hashlib
import struct
import sys
from pathlib import Path

# name: (iPadOS size, iPadOS sha256, visionOS size, visionOS sha256)
COLLECTIONS = {
    'builtin': (0xb633e, '349a47c257ff5386685338a642992e0e3441a8b59e4f756851b2f4fb588ba581',
                0xa330e, 'f45706aab4e1eed6362effecbad0450cdfb39c9bfd07957271463b94675fdecb'),
    'autobox': (0x113651, 'c67f7bf40e4f5d1e9c1df2ca4cc88378e560f607908f8a196467a173576b6e51',
                0xdcc29, 'a34184684c25c6ade3aa656120ce457b42b13cc1e4b657509abd138e3ff6b302'),
}
VISION_KERNELCACHE_SHA256 = 'ef1fcd593074c9222106fb5b89ded316b71d1bde0768d67b4a064e41fa57c30d'
LC_SEGMENT_64, LC_FILESET_ENTRY = 0x19, 0x80000035
# name: [(offset in the visionOS collection, literal there, literal written)]
LITERALS = {
    'autobox': [(0xa0a5a, b'SAppleParavirtDisplay\x0f', b'ENativeLLegacyDisplay\x0f'),
                (0xc9669, b'\0mtmergeprops\0', b'\0mtmergepropz\0'),
                (0xdc499, b'\0wifiFirmwareLoader\0', b'\0wifiFirmwareLoadez\0')],
}


def fail(why):
    sys.exit(f'patch-sandbox-collections: {why}')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def commands(data, base):
    ncmds = struct.unpack_from('<I', data, base + 16)[0]
    off = base + 32
    for _ in range(ncmds):
        cmd, size = struct.unpack_from('<II', data, off)
        yield cmd, off, size
        off += size


def entry(data, name):
    for cmd, off, size in commands(data, 0):
        if cmd == LC_FILESET_ENTRY:
            _, fileoff, name_off = struct.unpack_from('<QQI', data, off + 8)
            if data[off + name_off:off + size].split(b'\0')[0].decode() == name:
                return fileoff
    fail(f'no fileset entry {name}')


def segments(data, base):
    """(name, file offset, file size) of an entry's segments, and its __TEXT_EXEC/__text section range."""
    segs, text = [], None
    for cmd, off, _ in commands(data, base):
        if cmd != LC_SEGMENT_64:
            continue
        seg = data[off + 8:off + 24].rstrip(b'\0').decode()
        _, _, fileoff, filesize = struct.unpack_from('<QQQQ', data, off + 24)
        segs.append((seg, fileoff, filesize))
        for s in range(struct.unpack_from('<I', data, off + 64)[0]):
            so = off + 72 + s * 80
            if data[so:so + 16].rstrip(b'\0') == b'__text' and text is None:
                _, size, sect_off = struct.unpack_from('<QQI', data, so + 32)
                text = (sect_off, sect_off + size)
    return segs, text


def within(segs, start, length, kind):
    return any(seg.startswith(kind) and off <= start and start + length <= off + size for seg, off, size in segs)


def size_pair(size):
    """mov w3, #lo ; movk w3, #hi, lsl #16"""
    return struct.pack('<II', 0x52800003 | (size & 0xffff) << 5, 0x72a00003 | (size >> 16) << 5)


def vision_collections(path):
    data = path.read_bytes()
    if sha(data) != VISION_KERNELCACHE_SHA256:
        fail(f'{path} is not the pinned visionOS 24N124 kernelcache')
    found = {}
    at = data.find(b'\x00\x80')
    while at >= 0:
        if data[at + 4] == 0xcc:
            for name, (_, _, size, digest) in COLLECTIONS.items():
                if name not in found and sha(data[at:at + size]) == digest:
                    found[name] = data[at:at + size]
        at = data.find(b'\x00\x80', at + 1)
    missing = set(COLLECTIONS) - set(found)
    if missing:
        fail(f'{path}: no collection with the pinned hash for {", ".join(sorted(missing))}')
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('kernel', type=Path)
    parser.add_argument('--vision-kernelcache', type=Path, required=True)
    args = parser.parse_args()
    vision = vision_collections(args.vision_kernelcache)
    data = bytearray(args.kernel.read_bytes())
    sandbox, _ = segments(data, entry(data, 'com.apple.security.sandbox'))
    _, kernel_text = segments(data, entry(data, 'com.apple.kernel'))
    if not kernel_text:
        fail('no __text in com.apple.kernel')
    for name, (old_size, old_digest, new_size, _) in COLLECTIONS.items():
        new = bytearray(vision[name])
        for offset, before, after in LITERALS.get(name, []):
            if len(before) != len(after) or bytes(new[offset:offset + len(before)]) != before or new.count(before) != 1:
                fail(f'{name}: literal {before!r} is not once at {offset:#x}')
            new[offset:offset + len(after)] = after
            print(f'sandbox {name} collection: literal {before[1:-1].decode()} -> {after[:-1]!r} at {offset:#x}')
        new = bytes(new)
        if data.find(new) >= 0:
            fail(f'{name}: the kernel already holds the visionOS collection (patched twice?)')
        at, hits = -1, []
        while True:
            at = data.find(b'\x00\x80', at + 1)
            if at < 0:
                break
            if data[at + 4] == 0xcc and sha(data[at:at + old_size]) == old_digest:
                hits.append(at)
        if len(hits) != 1:
            fail(f'{name}: {len(hits)} copies of the pinned iPadOS collection in {args.kernel}')
        at = hits[0]
        if not within(sandbox, at, old_size, '__TEXT') or (kernel_text[0] < at + old_size and at < kernel_text[1]):
            fail(f'{name}: the collection at {at:#x} is not in the Sandbox kext\'s __TEXT')
        pair = size_pair(old_size)
        if data.count(pair) != 1:
            fail(f'{name}: {data.count(pair)} loader size pairs for {old_size:#x}')
        code = data.find(pair)
        if not within(sandbox, code, 8, '__TEXT_EXEC') or (kernel_text[0] <= code < kernel_text[1]):
            fail(f'{name}: the size pair at {code:#x} is not in the Sandbox kext\'s code')
        data[at:at + old_size] = new + bytes(old_size - new_size)
        data[code:code + 8] = size_pair(new_size)
        print(f'sandbox {name} collection: visionOS 24N124 ({new_size:#x} bytes) at {at:#x} in place of iPadOS 24A446 '
              f'({old_size:#x}); loader size at {code:#x}')
    args.kernel.write_bytes(data)


if __name__ == '__main__':
    main()
