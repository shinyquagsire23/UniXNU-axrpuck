#!/usr/bin/env python3
"""Add precomputed 4 KiB code-signature digests to a GPU addon, so the kernel skips reading whole files at signature-add time.

  add-native4k-pack.py ADDON_IN ADDON_OUT FILE_OR_DIR [...]

Why: this kernel runs 4 KiB pages and Apple signs with 16 KiB page hashes. UniXNU's native-4k-signature-hash-cache.patch reads the
whole file when its signature is added, checks every 16 KiB hash, then derives one digest per 4 KiB page for fault-time checks. For
the visionOS shared cache that is 5.6 GiB over the USB block bridge, about 4 minutes of every boot. This tool does the same work on
the Mac: for every signed file given (dyld shared cache files and thin Mach-O files; directories are searched, not recursively),
it checks each 16 KiB hash against the file's code directory and computes the 4 KiB digests exactly as cs_native4k_prepare does,
the last page cut at codeLimit. A file with a hash that does not match is refused, so a table never describes content other
than the signed content.

The tables go into the addon (scripts/make-gpu-addon.py format) as entries "native4k/<CDHash hex>", mode 0644, stored rather than
zlib-compressed (compressed size == size; digests do not compress). niobe-native4k-pack.patch looks them up in the loader's copy of
the addon by the CDHash of the blob being added and checks the size; niobe skips these entries when it installs the addon into Data.
The payload that carries this addon also carries the trust cache that admits the CDHash, so a table is trusted as far as the
CDHash is, and every page is still hashed against it when it is faulted in.

The loader takes at most 64 MiB of addon (DarwinBoot ReadFile SIZE_64MB, AxrpuckGpuBoard.cpp's check); the output is refused above.
"""
import hashlib
import struct
import sys
from pathlib import Path

LIMIT = 64 << 20
CSMAGIC_EMBEDDED_SIGNATURE, CSMAGIC_CODEDIRECTORY = 0xfade0cc0, 0xfade0c02
CSSLOT_CODEDIRECTORY, CSSLOT_ALTERNATE = 0, 0x1000
# hash type: (hashlib name, per-page digest bytes); XNU's rank, weakest first, picks csb_cd.
HASHES = {1: ('sha1', 20), 3: ('sha256', 20), 2: ('sha256', 32), 4: ('sha384', 48)}
RANK = [1, 3, 2, 4]
LC_CODE_SIGNATURE = 0x1d


def signature_of(path: Path, data: memoryview):
    """(offset, size) of the embedded signature, or None for an unsigned or unsupported file."""
    if bytes(data[:7]) == b'dyld_v1':
        offset, size = struct.unpack_from('<QQ', data, 0x28)
    elif struct.unpack_from('<I', data, 0)[0] == 0xfeedfacf:
        ncmds, sizeofcmds = struct.unpack_from('<II', data, 16)
        at, found = 32, None
        for _ in range(ncmds):
            cmd, cmdsize = struct.unpack_from('<II', data, at)
            if cmd == LC_CODE_SIGNATURE:
                found = struct.unpack_from('<II', data, at + 8)
            at += cmdsize
        if not found:
            return None
        offset, size = found
    else:
        return None
    if not size or offset + size > len(data):
        raise SystemExit(f'{path}: signature outside the file')
    return offset, size


def best_directory(path: Path, sig: memoryview):
    magic, length, count = struct.unpack_from('>III', sig, 0)
    if magic != CSMAGIC_EMBEDDED_SIGNATURE or length > len(sig):
        raise SystemExit(f'{path}: not an embedded signature')
    best = None
    for i in range(count):
        slot, offset = struct.unpack_from('>II', sig, 12 + 8 * i)
        if slot != CSSLOT_CODEDIRECTORY and not CSSLOT_ALTERNATE <= slot < CSSLOT_ALTERNATE + 5:
            continue
        if struct.unpack_from('>I', sig, offset)[0] != CSMAGIC_CODEDIRECTORY:
            continue
        cd_length = struct.unpack_from('>I', sig, offset + 4)[0]
        cd = sig[offset:offset + cd_length]
        hash_type = cd[37]
        if hash_type in HASHES and (best is None or RANK.index(hash_type) > RANK.index(best[37])):
            best = cd
    if best is None:
        raise SystemExit(f'{path}: no code directory with a supported hash')
    return best


def table_for(path: Path):
    """(cdhash, table) for a file signed with 16 KiB pages, None when the kernel would not derive a table for it."""
    with path.open('rb') as f:
        data = memoryview(f.read())
    found = signature_of(path, data)
    if not found:
        return None
    cd = best_directory(path, data[found[0]:found[0] + found[1]])
    (version, flags, hash_offset, ident_offset, n_special, n_code, code_limit, hash_size, hash_type, platform,
     page_shift) = struct.unpack_from('>IIIIIIIBBBB', cd, 8)
    if page_shift != 14:
        return None
    if version >= 0x20100 and struct.unpack_from('>I', cd, 44)[0]:
        raise SystemExit(f'{path}: scatter code directory (the kernel refuses these)')
    if version >= 0x20300:
        limit64 = struct.unpack_from('>Q', cd, 56)[0]
        if limit64 and limit64 != code_limit:
            raise SystemExit(f'{path}: codeLimit64 differs from codeLimit (the kernel refuses these)')
    name, digest_bytes = HASHES[hash_type]
    if hash_size != digest_bytes or n_code != (code_limit + 16383) >> 14 or code_limit > len(data):
        raise SystemExit(f'{path}: code directory does not describe this file')
    cdhash = hashlib.new(name, bytes(cd)).digest()[:20]
    table = bytearray()
    for block in range(n_code):
        start = block << 14
        chunk = data[start:min(start + 16384, code_limit)]
        expected = bytes(cd[hash_offset + block * hash_size:hash_offset + (block + 1) * hash_size])
        if hashlib.new(name, chunk).digest()[:hash_size] != expected:
            raise SystemExit(f'{path}: 16 KiB block {block} does not match its signed hash')
        for sub in range(0, len(chunk), 4096):
            table += hashlib.new(name, chunk[sub:sub + 4096]).digest()[:hash_size]
    if len(table) != ((code_limit + 4095) >> 12) * hash_size:
        raise SystemExit(f'{path}: table size mismatch')
    return cdhash, bytes(table)


def pad(data):
    return data + bytes(-len(data) % 8)


def entries_of(addon: bytes):
    if addon[:8] != b'NGPUADD2' or struct.unpack_from('<Q', addon, 16)[0] != len(addon):
        raise SystemExit('ADDON_IN is not a make-gpu-addon.py addon')
    count = struct.unpack_from('<I', addon, 8)[0]
    at, out = 24, []
    for _ in range(count):
        name_bytes, mode, size, packed = struct.unpack_from('<IIQQ', addon, at)
        end = at + 24 + ((name_bytes + 7) & ~7) + ((packed + 7) & ~7)
        name = addon[at + 24:at + 24 + name_bytes - 1].decode()
        if not name.startswith('native4k/'):  # a previous pack is replaced
            out.append(addon[at:end])
        at = end
    if at != len(addon):
        raise SystemExit('ADDON_IN has trailing bytes')
    return out


def main():
    if len(sys.argv) < 4:
        raise SystemExit(__doc__)
    source, target = Path(sys.argv[1]), Path(sys.argv[2])
    entries = entries_of(source.read_bytes())
    files = []
    for arg in map(Path, sys.argv[3:]):
        files += sorted(p for p in arg.iterdir() if p.is_file()) if arg.is_dir() else [arg]
    seen, added, table_bytes = set(), 0, 0
    for path in files:
        result = table_for(path)
        if not result:
            continue
        cdhash, table = result
        if cdhash in seen:
            continue
        seen.add(cdhash)
        name = f'native4k/{cdhash.hex()}'.encode() + b'\0'
        entries.append(struct.pack('<IIQQ', len(name), 0o644, len(table), len(table)) + pad(name) + pad(table))
        added += 1
        table_bytes += len(table)
    body = b''.join(entries)
    out = b'NGPUADD2' + struct.pack('<IIQ', len(entries), 0, 24 + len(body)) + body
    if len(out) > LIMIT:
        raise SystemExit(f'addon would be {len(out) >> 20} MiB; the loader takes at most {LIMIT >> 20} MiB')
    target.write_bytes(out)
    print(f'{target}: {added} tables ({table_bytes / 2**20:.1f} MiB) added to {len(entries) - added} addon files, '
          f'{len(out) / 2**20:.1f} MiB')


if __name__ == '__main__':
    main()
