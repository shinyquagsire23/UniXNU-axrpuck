#!/usr/bin/env python3
"""Self-test for the UXBK host side, no USB and no puck needed.

  python3 tools/puck_usbdisk/test_uxbk.py [--cc clang] [--skip-c] [--macos]

1. A fake transport plays the puck: it sends requests the way the kernel does (one IN transfer each, abandoned
   transfers, retries with the same tag) and checks every answer with the same rules as the kernel.
2. Composite disks (--part): the synthesized GPT and every sector against an independently built reference,
   write routing with and without --overlay, a 40 GiB sparse overlay, and gpt(8) reading the result.
3. The kernel's own codec (include/UxbkProtocol.h) is compiled for the host and cross-checked against uxbk.py.
4. --macos (opt-in): make_data_container.sh, then hdiutil attach + diskutil on a composite with that container.
"""
from __future__ import annotations

import argparse
import os
import random
import shutil
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import uxbk  # noqa: E402

MODULE = HERE.parents[1] / 'ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug'


class FakePuck:
    """What QcomUsbBlock.cpp does, over an in-memory 'link' straight into uxbk.Server."""

    def __init__(self, server: uxbk.Server):
        self.server = server
        self.tag = 0
        self.cookie = None
        self.pending_garbage = b''

    def transfer(self, op, flags=0, lba=0, count=0, data=b'', tag=None):
        if tag is None:
            self.tag = (self.tag + 1) & 0xFFFFFFFF
            tag = self.tag
        request = uxbk.encode_request(op, tag, flags, lba, count, data)
        assert len(request) % 512 and len(request) % 64, 'requests never end on a packet boundary'
        received = self.pending_garbage + request
        self.pending_garbage = b''
        response = self.server.handle(received)
        assert response is not None
        assert len(response) % 512 and len(response) <= uxbk.READ_BYTES
        magic, version, rop, rtag, status, rcount, payload, cookie = uxbk.RESPONSE.unpack_from(response)
        assert (magic, version, rop, rtag) == (uxbk.MAGIC, 1, op, tag)
        assert len(response) == 32 + payload
        if op == uxbk.OP_INFO:
            self.cookie = cookie
        else:
            assert cookie == self.cookie, 'cookie must match the INFO the puck accepted'
        if status == 0:
            assert rcount == count
            assert payload == (count * 512 if op == uxbk.OP_READ else uxbk.INFO_BYTES if op == uxbk.OP_INFO else 0)
        else:
            assert payload == 0 and rcount == 0
        return status, response[32:]

    def info(self):
        status, body = self.transfer(uxbk.OP_INFO)
        assert status == 0
        size, sector, flags, max_transfer, version, image_id, label = uxbk.INFO.unpack(body)
        assert sector == 512 and version == 1 and max_transfer == uxbk.MAX_TRANSFER and size % 512 == 0
        assert struct.unpack('<Q', image_id[:8])[0] == self.cookie
        return size, flags, label.rstrip(b'\0').decode()


def make_image(path: Path, sectors: int, seed=1):
    rng = random.Random(seed)
    data = bytes(rng.getrandbits(8) for _ in range(sectors * 512))
    path.write_bytes(data)
    return bytearray(data)


def fake_transport_tests(tmp: Path):
    image = tmp / 'disk.img'
    shadow = make_image(image, 4096)
    disk = uxbk.Disk(image)
    server = uxbk.Server(disk)
    puck = FakePuck(server)
    size, flags, label = puck.info()
    assert size == 4096 * 512 and flags == 0 and label == 'disk.img'
    assert disk.first_mib_crc32() == zlib.crc32(bytes(shadow[:1 << 20])) & 0xFFFFFFFF
    # Reads of every size up to one exchange, at the edges.
    for lba, count in ((0, 1), (7, 256), (4096 - 256, 256), (4095, 1), (1000, 13)):
        status, data = puck.transfer(uxbk.OP_READ, lba=lba, count=count)
        assert status == 0 and data == shadow[lba * 512:(lba + count) * 512]
    # Writes, FUA, read-back.
    rng = random.Random(2)
    for lba, count, flag in ((3, 1, 0), (100, 256, uxbk.FLAG_FUA), (4095, 1, 0)):
        payload = bytes(rng.getrandbits(8) for _ in range(count * 512))
        status, _ = puck.transfer(uxbk.OP_WRITE, flag, lba, count, payload)
        assert status == 0
        shadow[lba * 512:(lba + count) * 512] = payload
        assert puck.transfer(uxbk.OP_READ, lba=lba, count=count) == (0, payload)
    assert puck.transfer(uxbk.OP_FLUSH)[0] == 0
    # Bounds and arguments.
    assert puck.transfer(uxbk.OP_READ, lba=4096, count=1)[0] == uxbk.EINVAL
    assert puck.transfer(uxbk.OP_READ, lba=4095, count=2)[0] == uxbk.EINVAL
    assert puck.transfer(uxbk.OP_WRITE, lba=2 ** 63, count=1, data=b'\0' * 512)[0] == uxbk.EINVAL
    # A retry reuses its tag and is idempotent.
    payload = b'\xa5' * 1024
    for _ in range(2):
        assert puck.transfer(uxbk.OP_WRITE, lba=50, count=2, data=payload, tag=777)[0] == 0
    shadow[50 * 512:52 * 512] = payload
    # Resync: the puck abandoned a WRITE after the host had read 3 packets of it; the next request follows them.
    abandoned = uxbk.encode_request(uxbk.OP_WRITE, 999, 0, 10, 8, b'\x11' * 4096)[:1536]
    puck.pending_garbage = abandoned
    status, data = puck.transfer(uxbk.OP_READ, lba=10, count=8)
    assert status == 0 and data == shadow[10 * 512:18 * 512] and server.stats.resyncs == 1
    # Noise with no request in it is dropped without an answer.
    assert server.handle(b'\0' * 512) is None and server.stats.malformed == 1
    assert server.handle(uxbk.encode_request(uxbk.OP_READ, 5, 0, 0, 1)[:31]) is None
    # A WRITE whose length disagrees with count is not a request.
    assert server.handle(uxbk.encode_request(uxbk.OP_WRITE, 5, 0, 0, 2, b'\0' * 512)) is None
    disk.close()
    assert image.read_bytes() == shadow, 'read-write mode writes the image itself'
    print('PASS: fake puck: INFO, READ/WRITE/FUA/FLUSH, bounds, same-tag retry, resync, noise')

    # Read-only: every WRITE is EROFS, nothing changes.
    before = image.read_bytes()
    disk = uxbk.Disk(image, read_only=True)
    puck = FakePuck(uxbk.Server(disk))
    assert puck.info()[1] == uxbk.INFO_READ_ONLY
    assert puck.transfer(uxbk.OP_WRITE, lba=0, count=1, data=b'\0' * 512)[0] == uxbk.EROFS
    assert puck.transfer(uxbk.OP_FLUSH)[0] == 0
    assert puck.transfer(uxbk.OP_READ, lba=0, count=4)[1] == before[:2048]
    disk.close()
    assert image.read_bytes() == before
    print('PASS: --read-only: EROFS on WRITE, image untouched')

    # Overlay: writes land in the overlay, the image stays pristine, reopening keeps the changes.
    overlay = tmp / 'disk.overlay'
    disk = uxbk.Disk(image, overlay=overlay)
    puck = FakePuck(uxbk.Server(disk))
    assert puck.info()[1] == uxbk.INFO_OVERLAY
    cookie = puck.cookie
    view = bytearray(before)
    for lba, count in ((0, 1), (9, 3), (4000, 96)):
        payload = os.urandom(count * 512)
        assert puck.transfer(uxbk.OP_WRITE, lba=lba, count=count, data=payload)[0] == 0
        view[lba * 512:(lba + count) * 512] = payload
    assert puck.transfer(uxbk.OP_FLUSH)[0] == 0
    # A read spanning overlay and base sectors is stitched correctly.
    assert puck.transfer(uxbk.OP_READ, lba=0, count=256)[1] == view[:256 * 512]
    assert puck.transfer(uxbk.OP_READ, lba=3900, count=196)[1] == view[3900 * 512:4096 * 512]
    disk.close()
    assert image.read_bytes() == before, 'overlay mode never writes the image'
    disk = uxbk.Disk(image, overlay=overlay)
    puck = FakePuck(uxbk.Server(disk))
    puck.info()
    assert puck.cookie == cookie, 'same image + same overlay: same identity across daemon restarts'
    assert puck.transfer(uxbk.OP_READ, lba=4000, count=96)[1] == view[4000 * 512:4096 * 512]
    disk.close()
    # A different image file: different cookie, so the puck refuses it after a daemon restart.
    other = tmp / 'other.img'
    make_image(other, 4096, seed=3)
    disk = uxbk.Disk(other)
    assert disk.cookie != cookie and disk.cookie != uxbk.Disk(image).cookie
    disk.close()
    print('PASS: --overlay: copy-on-write, stitched reads, persistent across restarts, image pristine; image identity')


# ---------------------------------------------------------------------------------------------------------------
# Composite disk (--part). The reference below is written from the UEFI spec, not from uxbk's helpers.

APFS_TYPE = '7C3457EF-0000-11AA-AA11-00306543ECAC'


def ref_disk(parts, disk_guid):
    """Bytes of the whole virtual disk. parts: [(name, data, guid)] in order. Returns (bytes, [first LBAs])."""
    import uuid
    firsts, lba = [], 2048
    for _, data, _ in parts:
        firsts.append(lba)
        lba += -(-len(data) // 512)
        lba = -(-lba // 2048) * 2048
    total = lba + 2048
    disk = bytearray(total * 512)
    for first, (_, data, _) in zip(firsts, parts):
        disk[first * 512:first * 512 + len(data)] = data
    table = bytearray(128 * 128)
    for i, ((name, data, guid), first) in enumerate(zip(parts, firsts)):
        e = i * 128
        table[e:e + 16] = uuid.UUID(APFS_TYPE).bytes_le
        table[e + 16:e + 32] = uuid.UUID(str(guid)).bytes_le
        table[e + 32:e + 40] = first.to_bytes(8, 'little')
        table[e + 40:e + 48] = (first + -(-len(data) // 512) - 1).to_bytes(8, 'little')
        encoded = name.encode('utf-16-le')
        table[e + 56:e + 56 + len(encoded)] = encoded
    table_crc = zlib.crc32(table)

    def header(me, other, entries):
        h = bytearray(92)
        h[0:8] = b'EFI PART'
        h[8:12] = bytes([0, 0, 1, 0])
        h[12:16] = (92).to_bytes(4, 'little')
        h[24:32] = me.to_bytes(8, 'little')
        h[32:40] = other.to_bytes(8, 'little')
        h[40:48] = (34).to_bytes(8, 'little')
        h[48:56] = (total - 34).to_bytes(8, 'little')
        h[56:72] = uuid.UUID(str(disk_guid)).bytes_le
        h[72:80] = entries.to_bytes(8, 'little')
        h[80:84] = (128).to_bytes(4, 'little')
        h[84:88] = (128).to_bytes(4, 'little')
        h[88:92] = table_crc.to_bytes(4, 'little')
        h[16:20] = zlib.crc32(h).to_bytes(4, 'little')
        return h

    disk[446:462] = bytes([0, 0, 2, 0, 0xEE, 0xFF, 0xFF, 0xFF]) + (1).to_bytes(4, 'little') + \
        min(total - 1, 0xFFFFFFFF).to_bytes(4, 'little')
    disk[510:512] = b'\x55\xaa'
    disk[512:512 + 92] = header(1, total - 1, 2)
    disk[1024:1024 + len(table)] = table
    disk[(total - 33) * 512:(total - 1) * 512] = table
    disk[(total - 1) * 512:(total - 1) * 512 + 92] = header(total - 1, 1, total - 33)
    return disk, firsts


def read_all(puck, sectors, step=256):
    out = bytearray()
    for lba in range(0, sectors, step):
        status, data = puck.transfer(uxbk.OP_READ, lba=lba, count=min(step, sectors - lba))
        assert status == 0
        out += data
    return out


def export_sparse(disk, path: Path):
    """The virtual disk as a sparse raw file (only non-zero 128 KiB chunks are written)."""
    with open(path, 'wb') as f:
        f.truncate(disk.size)
        for lba in range(0, disk.sectors, 256):
            data = disk.read(lba, min(256, disk.sectors - lba))
            if any(data):
                f.seek(lba * 512)
                f.write(data)


def composite_tests(tmp: Path):
    rng = random.Random(7)
    a, b, c = tmp / 'os.img', tmp / 'data.img', tmp / 'sys.img'
    a_data = rng.randbytes(3000 * 512)               # 3000 sectors
    b_data = rng.randbytes(4096 * 512)               # exactly 2 MiB
    c_data = rng.randbytes(700 * 512 + 100)          # not a sector multiple: the last sector is zero-padded
    a.write_bytes(a_data)
    b.write_bytes(b_data)
    c.write_bytes(c_data)
    specs = [uxbk.parse_part(f'OS={a}:ro'), uxbk.parse_part(f'DATA={b}'), uxbk.parse_part(f'SYSOS={c}:ro')]
    assert [(s.name, s.read_only) for s in specs] == [('OS', True), ('DATA', False), ('SYSOS', True)]
    assert uxbk.parse_part('X=/a:b/c:rw') == uxbk.PartSpec('X', Path('/a:b/c'), False)
    assert uxbk.parse_part('X=/a:b/c') == uxbk.PartSpec('X', Path('/a:b/c'), False)
    for bad in ('X', '=f', 'X=', 'X' * 37 + '=f'):
        try:
            uxbk.parse_part(bad)
            raise AssertionError(bad)
        except ValueError:
            pass

    # Pinned derivations: if these change, every existing overlay and every puck-side identity changes too.
    assert str(uxbk.part_guid('OS', 1536000)) == '8c139782-b8d9-5c60-a64c-f5ccc2e18b9d'
    assert str(uxbk.part_guid('DATA', 2097152)) == 'e79e2408-840e-5831-9a0e-aa8261b46427'
    assert uxbk.part_guid('DATA', 2097152) != uxbk.part_guid('DATA', 2097664) != uxbk.part_guid('DATA2', 2097152)
    assert str(uxbk.default_disk_guid([('A', 1), ('B', 2)])) == '05bcaac4-cea9-5c92-9dbd-e07f81ea2137'

    disk = uxbk.CompositeDisk(specs)
    guids = [p.guid for p in disk.parts]
    assert guids == [uxbk.part_guid('OS', len(a_data)), uxbk.part_guid('DATA', len(b_data)),
                     uxbk.part_guid('SYSOS', len(c_data))]
    reference, firsts = ref_disk([('OS', a_data, guids[0]), ('DATA', b_data, guids[1]), ('SYSOS', c_data, guids[2])],
                                 disk.disk_guid)
    # 3000 sectors at 2048 end at 5048 -> next MiB 6144; 4096 sectors end at 10240; 701 sectors end at 10941 ->
    # 12288; plus the 1 MiB tail.
    assert firsts == [2048, 6144, 10240] and [p.first for p in disk.parts] == firsts
    assert disk.sectors == 14336 == len(reference) // 512
    puck = FakePuck(uxbk.Server(disk))
    size, flags, label = puck.info()
    assert size == len(reference) and flags == 0 and label == 'GPT OS+DATA+SYSOS'
    assert read_all(puck, disk.sectors) == reference
    # Unaligned reads that straddle the GPT, partition edges, gaps, the zero-padded tail of SYSOS and the backup GPT.
    for lba, count in ((0, 34), (33, 2), (2040, 16), (5040, 256), (6100, 100), (10200, 256), (10930, 20),
                       (14336 - 40, 40), (14335, 1)):
        assert puck.transfer(uxbk.OP_READ, lba=lba, count=count) == (0, reference[lba * 512:(lba + count) * 512])
    assert puck.transfer(uxbk.OP_READ, lba=14336, count=1)[0] == uxbk.EINVAL
    assert disk.first_mib_crc32() == zlib.crc32(reference[:1 << 20])
    # A consumer's view of the synthesized GPT.
    hdr = reference[512:1024]
    assert hdr[:8] == b'EFI PART' and zlib.crc32(hdr[:16] + b'\0' * 4 + hdr[20:92]) == int.from_bytes(hdr[16:20], 'little')
    cookie = disk.cookie
    disk.close()
    # Stable identity across restarts; a different composition is a different disk.
    again = uxbk.CompositeDisk(specs)
    assert again.cookie == cookie and [p.guid for p in again.parts] == guids and again.disk_guid == disk.disk_guid
    again.close()
    renamed = uxbk.CompositeDisk([uxbk.PartSpec('OS2', a, True)] + specs[1:])
    assert renamed.cookie != cookie
    renamed.close()
    custom = uxbk.CompositeDisk(specs, disk_guid='00112233-4455-6677-8899-aabbccddeeff')
    # GPT stores GUIDs mixed-endian: the first three fields little-endian.
    assert custom.cookie != cookie and custom.read(1, 1)[56:72] == bytes.fromhex('33221100554477668899aabbccddeeff')
    custom.close()
    print('PASS: composite: GPT layout and bytes match an independent reference, 1 MiB alignment, zero gaps, '
          'padded tail, deterministic GUIDs and identity')

    # No overlay: rw parts are written in place; :ro parts and the GPT area refuse; a mixed write changes nothing.
    disk = uxbk.CompositeDisk(specs)
    puck = FakePuck(uxbk.Server(disk))
    puck.info()
    one = b'\x5a' * 512
    for lba in (1, 100, 2048, 4000, 5048, 10240, 10940, 14335):
        assert puck.transfer(uxbk.OP_WRITE, lba=lba, count=1, data=one)[0] == uxbk.EROFS, lba
    assert puck.transfer(uxbk.OP_WRITE, lba=10239, count=2, data=one * 2)[0] == uxbk.EROFS
    payload = rng.randbytes(256 * 512)
    assert puck.transfer(uxbk.OP_WRITE, uxbk.FLAG_FUA, 6144 + 100, 256, payload)[0] == 0
    assert puck.transfer(uxbk.OP_WRITE, lba=10239, count=1, data=one)[0] == 0
    assert puck.transfer(uxbk.OP_FLUSH)[0] == 0
    disk.close()
    b_view = bytearray(b_data)
    b_view[100 * 512:356 * 512] = payload
    b_view[4095 * 512:] = one
    assert a.read_bytes() == a_data and c.read_bytes() == c_data and b.read_bytes() == b_view
    b.write_bytes(b_data)
    only_ro = uxbk.CompositeDisk([specs[0], specs[2]])
    assert FakePuck(uxbk.Server(only_ro)).info()[1] == uxbk.INFO_READ_ONLY
    only_ro.close()
    ro = uxbk.CompositeDisk(specs, read_only=True)
    puck = FakePuck(uxbk.Server(ro))
    assert puck.info()[1] == uxbk.INFO_READ_ONLY
    assert puck.transfer(uxbk.OP_WRITE, lba=6144, count=1, data=one)[0] == uxbk.EROFS
    ro.close()
    assert b.read_bytes() == b_data
    print('PASS: composite without overlay: rw part written in place, EROFS for :ro parts/GPT/gaps, '
          'all-or-nothing writes, --read-only')

    # Overlay: every write lands in the overlay; base files stay pristine; persistent across restarts.
    overlay = tmp / 'composite.overlay'
    disk = uxbk.CompositeDisk(specs, overlay=overlay)
    puck = FakePuck(uxbk.Server(disk))
    assert puck.info()[1] == uxbk.INFO_OVERLAY
    cookie = puck.cookie
    view = bytearray(reference)
    writes = [(1, 1), (0, 34), (2047, 2), (3000, 200), (5040, 20), (6143, 3), (10230, 20), (10940, 2),
              (14336 - 33, 33), (8000, 256)]
    for lba, count in writes:
        payload = rng.randbytes(count * 512)
        assert puck.transfer(uxbk.OP_WRITE, lba=lba, count=count, data=payload)[0] == 0
        view[lba * 512:(lba + count) * 512] = payload
    assert puck.transfer(uxbk.OP_FLUSH)[0] == 0
    assert read_all(puck, disk.sectors) == view
    disk.close()
    assert (a.read_bytes(), b.read_bytes(), c.read_bytes()) == (a_data, b_data, c_data), 'base files pristine'
    assert (tmp / 'composite.overlay.layout').read_text().startswith('uxbk composite v1 disk ')
    disk = uxbk.CompositeDisk(specs, overlay=overlay)
    puck = FakePuck(uxbk.Server(disk))
    puck.info()
    assert puck.cookie == cookie and read_all(puck, disk.sectors) == view
    disk.close()
    # An overlay made for another layout is refused (here: DATA grew by one sector).
    b.write_bytes(b_data + bytes(512))
    try:
        uxbk.CompositeDisk(specs, overlay=overlay)
        raise AssertionError('overlay for another layout accepted')
    except ValueError as error:
        assert 'another disk layout' in str(error)
    b.write_bytes(b_data)
    # --rw-direct: rw parts in place (except sectors the overlay already holds), :ro parts and GPT to the overlay.
    disk = uxbk.CompositeDisk(specs, overlay=overlay, rw_direct=True)
    puck = FakePuck(uxbk.Server(disk))
    puck.info()
    assert puck.cookie == cookie
    b_view = bytearray(b_data)
    for lba, count in ((2100, 4), (6144 + 1000, 8), (6144 + 1000 + 8, 248), (8000 + 10, 4), (7990, 20), (2, 1)):
        payload = rng.randbytes(count * 512)
        assert puck.transfer(uxbk.OP_WRITE, lba=lba, count=count, data=payload)[0] == 0
        view[lba * 512:(lba + count) * 512] = payload
        if 6144 <= lba < 10240 and not (lba + count > 8000 and lba < 8256):
            b_view[(lba - 6144) * 512:(lba - 6144 + count) * 512] = payload
    assert puck.transfer(uxbk.OP_FLUSH)[0] == 0
    assert read_all(puck, disk.sectors) == view
    disk.close()
    assert a.read_bytes() == a_data and c.read_bytes() == c_data and b.read_bytes() == b_view
    # The bitmap pages updated in place by that session are on disk: a fresh daemon sees the same disk.
    disk = uxbk.CompositeDisk(specs, overlay=overlay)
    puck = FakePuck(uxbk.Server(disk))
    puck.info()
    assert read_all(puck, disk.sectors) == view
    disk.close()
    b.write_bytes(b_data)
    print('PASS: composite overlay: all writes copy-on-write, base files pristine, persistent, layout-checked; '
          '--rw-direct split')

    # A ~40 GB virtual disk: sparse overlay, 10 MB bitmap, a flush rewrites only the dirty bitmap pages.
    big = tmp / 'big-data.img'
    with open(big, 'wb') as f:
        f.truncate(40 << 30)
    overlay = tmp / 'big.overlay'
    disk = uxbk.CompositeDisk([specs[0], uxbk.PartSpec('DATA', big)], overlay=overlay)
    assert disk.sectors > 80_000_000
    puck = FakePuck(uxbk.Server(disk))
    puck.info()
    spots = (2048, 6144 + 12345, disk.sectors // 2, disk.sectors - 2048 - 300, disk.sectors - 1)
    for lba in spots:
        assert puck.transfer(uxbk.OP_WRITE, lba=lba, count=1, data=lba.to_bytes(8, 'little') * 64)[0] == 0
    assert puck.transfer(uxbk.OP_FLUSH)[0] == 0
    bitmap = tmp / 'big.overlay.bitmap'
    assert bitmap.stat().st_size == (disk.sectors + 7) // 8
    before = bitmap.stat().st_ino
    import time
    started = time.monotonic()
    for i in range(20):
        assert puck.transfer(uxbk.OP_WRITE, uxbk.FLAG_FUA, disk.sectors // 3 + i * 9999, 1, b'\1' * 512)[0] == 0
    per_flush = (time.monotonic() - started) / 20
    assert bitmap.stat().st_ino == before, 'dirty pages are rewritten in place, not the whole bitmap'
    for lba in spots:
        assert puck.transfer(uxbk.OP_READ, lba=lba, count=1)[1] == lba.to_bytes(8, 'little') * 64
    assert puck.transfer(uxbk.OP_READ, lba=disk.sectors // 2 + 1, count=256)[1] == bytes(256 * 512)
    disk.close()
    allocated = os.stat(overlay).st_blocks * 512
    assert allocated < 64 << 20, allocated   # APFS allocates sparse writes in small extents, not 40 GiB
    assert os.stat(big).st_blocks * 512 < 1 << 20, 'base file untouched'
    print(f'PASS: composite 40 GiB: overlay {allocated >> 10} KiB allocated, bitmap {bitmap.stat().st_size >> 20} MiB, '
          f'FUA write + flush {per_flush * 1000:.1f} ms')

    # macOS's own GPT parser (gpt(8) reads a plain file; no attach, no root).
    if shutil.which('gpt'):
        disk = uxbk.CompositeDisk(specs)
        image = tmp / 'composite.raw'
        export_sparse(disk, image)
        disk.close()
        show = subprocess.run(['gpt', '-r', 'show', str(image)], capture_output=True, text=True, check=True).stdout
        rows = [line.split() for line in show.splitlines()]
        parts = [(int(r[0]), int(r[1]), int(r[2]), r[-1]) for r in rows if 'GPT' in r and 'part' in r]
        assert parts == [(2048, 3000, 1, APFS_TYPE), (6144, 4096, 2, APFS_TYPE), (10240, 701, 3, APFS_TYPE)], show
        assert any(r[:2] == ['14303', '32'] and 'Sec' in r for r in rows), show
        assert any(r[:2] == ['14335', '1'] and 'Sec' in r for r in rows), show
        labels = subprocess.run(['gpt', '-r', 'show', '-l', str(image)], capture_output=True, text=True,
                                check=True).stdout
        assert all(f'"{name}"' in labels for name in ('OS', 'DATA', 'SYSOS')), labels
        print('PASS: composite: gpt -r show accepts the synthesized disk (3 named APFS partitions, backup GPT at the end)')


def macos_tests(tmp: Path):
    """Opt-in (--macos): a real APFS Data container as a part; hdiutil + diskutil must see GPT, names and APFS."""
    import plistlib
    container = tmp / 'data-container.img'
    made = subprocess.run([str(HERE / 'make_data_container.sh'), '64m', str(container)], capture_output=True,
                          text=True, check=True).stdout
    container_uuid = made.split('container_uuid ')[1].split()[0]
    os_img = tmp / 'mac-os.img'
    os_img.write_bytes(random.Random(9).randbytes(5000 * 512))
    specs = [uxbk.PartSpec('OS', os_img, True), uxbk.PartSpec('DATA', container, False)]
    disk = uxbk.CompositeDisk(specs, overlay=tmp / 'mac.overlay')
    assert disk.parts[1].apfs == __import__('uuid').UUID(container_uuid)
    image = tmp / 'mac.raw'
    export_sparse(disk, image)
    first_data = disk.parts[1].first
    disk.close()
    attach = subprocess.run(['hdiutil', 'attach', '-readonly', '-nomount', '-imagekey',
                             'diskimage-class=CRawDiskImage', str(image)], capture_output=True, text=True, check=True)
    whole = next(line.split()[0] for line in attach.stdout.splitlines() if line.startswith('/dev/disk'))
    try:
        listing = plistlib.loads(subprocess.run(['diskutil', 'list', '-plist', whole], capture_output=True,
                                                check=True).stdout)
        entry = next(d for d in listing['AllDisksAndPartitions'] if d['DeviceIdentifier'] == whole.split('/')[-1])
        assert entry['Content'] == 'GUID_partition_scheme', entry
        parts = entry['Partitions']
        assert [p['Content'] for p in parts] == ['Apple_APFS', 'Apple_APFS'], parts
        info = plistlib.loads(subprocess.run(['diskutil', 'info', '-plist', parts[1]['DeviceIdentifier']],
                                             capture_output=True, check=True).stdout)
        assert info['DiskUUID'].lower() == str(uxbk.part_guid('DATA', container.stat().st_size)), info['DiskUUID']
        assert info['PartitionMapPartitionOffset'] == first_data * 512
        apfs = subprocess.run(['diskutil', 'apfs', 'list'], capture_output=True, text=True, check=True).stdout
        assert container_uuid in apfs and f'Physical Store {parts[1]["DeviceIdentifier"]}' in apfs, apfs
    finally:
        subprocess.run(['hdiutil', 'detach', whole], capture_output=True)
    print(f'PASS: macOS: hdiutil/diskutil see the GPT, both APFS partitions, the DATA GUID and APFS container '
          f'{container_uuid} on {parts[1]["DeviceIdentifier"]}')


def conformance_tests(tmp: Path, cc: str):
    exe = tmp / 'conformance'
    subprocess.run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(MODULE / 'include'),
                    str(HERE / 'conformance.c'), '-o', str(exe)], check=True)

    def run(*args, stdin=''):
        return subprocess.run([str(exe), *map(str, args)], input=stdin, capture_output=True, text=True,
                              check=True).stdout.split()

    for op, tag, flags, lba, count in ((2, 1, 0, 0, 1), (3, 0xFFFFFFFF, 1, 2 ** 40, 256), (1, 9, 0, 0, 0),
                                       (4, 10, 0, 0, 0)):
        length, header = run('encode', op, tag, flags, lba, count)
        python = uxbk.encode_request(op, tag, flags, lba, count, b'\0' * uxbk.payload_bytes(op, count))
        assert int(length) == len(python) and bytes.fromhex(header) == python[:32]
        req, skipped = uxbk.parse_request(python)
        assert skipped == 0 and (req.op, req.tag, req.flags, req.lba, req.count) == (op, tag, flags, lba, count)
    assert run('encode', 2, 1, 0, 0, 257)[0] == '0' and run('encode', 4, 1, 0, 1, 0)[0] == '0'
    image = tmp / 'conf.img'
    make_image(image, 64)
    disk = uxbk.Disk(image, overlay=tmp / 'conf.overlay')
    server = uxbk.Server(disk)
    cookie = f'{disk.cookie:016x}'
    response = server.handle(uxbk.encode_request(uxbk.OP_INFO, 1))
    assert run('check', 1, 1, 0, cookie, 0, stdin=response.hex()) == ['0', '0']
    ok, size, flags, max_transfer, info_cookie, label = run('info', stdin=response[32:].hex())
    assert (ok, int(size), int(flags), int(max_transfer), info_cookie, label) == \
        ('1', 64 * 512, uxbk.INFO_OVERLAY, uxbk.MAX_TRANSFER, cookie, 'conf.img')
    response = server.handle(uxbk.encode_request(uxbk.OP_READ, 7, 0, 3, 5))
    assert run('check', 2, 7, 5, cookie, 1, stdin=response.hex()) == ['0', '0']
    assert run('check', 2, 8, 5, cookie, 1, stdin=response.hex())[0] == '1'              # stale
    assert run('check', 2, 7, 4, cookie, 1, stdin=response.hex())[0] == '2'              # wrong count
    assert run('check', 2, 7, 5, '1' + cookie[1:], 1, stdin=response.hex())[0] == '3'   # other image
    response = server.handle(uxbk.encode_request(uxbk.OP_READ, 8, 0, 64, 1))
    assert run('check', 2, 8, 1, cookie, 1, stdin=response.hex()) == ['0', str(uxbk.EINVAL)]
    response = server.handle(uxbk.encode_request(uxbk.OP_WRITE, 9, uxbk.FLAG_FUA, 0, 2, b'\1' * 1024))
    assert run('check', 3, 9, 2, cookie, 1, stdin=response.hex()) == ['0', '0']
    response = server.handle(uxbk.encode_request(uxbk.OP_FLUSH, 10))
    assert run('check', 4, 10, 0, cookie, 1, stdin=response.hex()) == ['0', '0']
    # Frames: refused without a store; with one INFO says so, pieces may repeat, and only whole pictures appear.
    lba = 5 << 32 | 70 << 48   # 5x70 RGB888: 1050 bytes, 3 sectors
    piece = uxbk.encode_request(uxbk.OP_FRAME, 11, 0xFEDCBA98, lba, 2, b'\2' * 1024)
    length, header = run('encode', 5, 11, 0xFEDCBA98, lba, 2)
    assert int(length) == len(piece) and bytes.fromhex(header) == piece[:32]
    assert run('check', 5, 11, 2, cookie, 1, stdin=server.handle(piece).hex()) == ['0', str(uxbk.EINVAL)]
    server = uxbk.Server(disk, frames=uxbk.FrameStore(tmp / 'frames'))
    info = run('info', stdin=server.handle(uxbk.encode_request(uxbk.OP_INFO, 12))[32:].hex())
    assert info[0] == '1' and int(info[2]) == uxbk.INFO_OVERLAY | uxbk.INFO_FRAMES
    for _ in range(2):
        assert run('check', 5, 11, 2, cookie, 1, stdin=server.handle(piece).hex()) == ['0', '0']
    picture = tmp / 'frames/frame-fedcba98.ppm'
    assert not picture.exists()
    last = uxbk.encode_request(uxbk.OP_FRAME, 13, 0xFEDCBA98, lba | 2, 1, b'\3' * 26 + bytes(486))
    assert run('check', 5, 13, 1, cookie, 1, stdin=server.handle(last).hex()) == ['0', '0']
    assert picture.read_bytes() == b'P6\n5 70\n255\n' + b'\2' * 1024 + b'\3' * 26
    beyond = server.handle(uxbk.encode_request(uxbk.OP_FRAME, 14, 1, lba | 2, 2, bytes(1024)))
    assert run('check', 5, 14, 2, cookie, 1, stdin=beyond.hex()) == ['0', str(uxbk.EINVAL)]
    # A waiting file: nothing, then one of 2.5 sectors, read in pieces, reported on, replaced while it is read.
    ask = uxbk.encode_request(uxbk.OP_PACKAGE, 20, 0, 0, 1)
    assert run('check', 6, 20, 1, cookie, 1, stdin=server.handle(ask).hex()) == ['0', str(uxbk.EINVAL)]   # no --apps
    server = uxbk.Server(disk, packages=uxbk.PackageBox(tmp / 'apps'))
    assert server.handle(ask)[32:] == bytes(512)

    def wait(number, body):
        head = uxbk.PACKAGE_HEAD.pack(uxbk.PACKAGE_MAGIC, number, 0, len(body), b'\7' * 32, b'a.ipa')
        (tmp / 'new.pkg').write_bytes(head.ljust(512, b'\0') + body)
        os.replace(tmp / 'new.pkg', tmp / 'apps/waiting.pkg')

    body = bytes(range(256)) * 5
    wait(0x89ABCDEF, body)
    piece = uxbk.encode_request(uxbk.OP_PACKAGE, 21, 0x89ABCDEF, 1, 2)
    length, header = run('encode', 6, 21, 0x89ABCDEF, 1, 2)
    assert int(length) == len(piece) == 32 and bytes.fromhex(header) == piece
    assert run('check', 6, 21, 2, cookie, 1, stdin=server.handle(piece).hex()) == ['0', str(uxbk.EINVAL)]  # nobody asked what waits
    response = server.handle(ask)
    assert run('check', 6, 20, 1, cookie, 1, stdin=response.hex()) == ['0', '0']
    assert uxbk.PACKAGE_HEAD.unpack_from(response, 32)[:4] == (uxbk.PACKAGE_MAGIC, 0x89ABCDEF, 0, 1280)
    response = server.handle(piece)
    assert run('check', 6, 21, 2, cookie, 1, stdin=response.hex()) == ['0', '0'] and response[32:] == body[512:] + bytes(256)
    beyond = server.handle(uxbk.encode_request(uxbk.OP_PACKAGE, 22, 0x89ABCDEF, 2, 2))
    assert run('check', 6, 22, 2, cookie, 1, stdin=beyond.hex()) == ['0', str(uxbk.EINVAL)]
    wait(5, b'x')
    assert server.handle(piece)[32:] == body[512:] + bytes(256)      # the file it was told about, until it asks again
    assert uxbk.PACKAGE_HEAD.unpack_from(server.handle(ask), 32)[1] == 5
    assert run('check', 6, 21, 2, cookie, 1, stdin=server.handle(piece).hex()) == ['0', str(uxbk.EINVAL)]
    report = uxbk.encode_request(uxbk.OP_REPORT, 23, 5, 2, 1, b'no\nroom'.ljust(512, b'\0'))
    length, header = run('encode', 7, 23, 5, 2, 1)
    assert int(length) == len(report) and bytes.fromhex(header) == report[:32]
    assert run('check', 7, 23, 1, cookie, 1, stdin=server.handle(report).hex()) == ['0', '0']
    assert (tmp / 'apps/report-00000005.txt').read_text() == '2 no room\n'
    # A file from the puck, its last piece twice (a lost answer) and one that is too long.
    for lba, length, fill, status in ((3, 508, b'a', 0), (4, 100, b'b', 0), (4, 100, b'b', 0), (5, 509, b'c', uxbk.EINVAL), (5, 0, b'c', uxbk.EINVAL)):
        sector = (length.to_bytes(2, 'little') + fill * length).ljust(512, b'\0')[:512]
        answer = server.handle(uxbk.encode_request(uxbk.OP_REPORT, 24, 5, lba, 1, sector))
        assert run('check', 7, 24, 1, cookie, 1, stdin=answer.hex())[1] == str(status)
    assert (tmp / 'apps/file-00000005.bin').read_bytes() == b'a' * 508 + b'b' * 100
    # Many pieces in one request; what is shorter than its length says, and more than the server takes.
    for lba, length, sectors, status in ((3 + 2, 64 * 508, 64, 0), (3 + 66, 700, 2, 0), (3, 1023, 2, uxbk.EINVAL), (3, 508, 66, uxbk.EINVAL), (1, 5, 2, uxbk.EINVAL)):
        data = (length.to_bytes(2, 'little') + b'd' * length).ljust(sectors * 512, b'\0')[:sectors * 512]
        answer = server.handle(uxbk.encode_request(uxbk.OP_REPORT, 25, 5, lba, sectors, data))
        assert run('check', 7, 25, sectors, cookie, 1, stdin=answer.hex())[1] == str(status)
    assert (tmp / 'apps/file-00000005.bin').read_bytes()[1016:] == b'd' * (64 * 508 + 700)
    (tmp / 'apps/waiting.pkg').unlink()
    assert server.handle(ask)[32:] == bytes(512)
    disk.close()
    print('PASS: kernel UxbkProtocol.h and uxbk.py agree on requests, responses, status, cookie, INFO, frames and packages')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--cc', default=shutil.which('clang') or 'cc')
    p.add_argument('--skip-c', action='store_true')
    p.add_argument('--macos', action='store_true',
                   help='also attach a composite disk with hdiutil and check it with diskutil (macOS, a few seconds)')
    a = p.parse_args()
    with tempfile.TemporaryDirectory(prefix='uxbk-test-') as tmp:
        fake_transport_tests(Path(tmp))
        composite_tests(Path(tmp))
        if a.macos:
            macos_tests(Path(tmp))
        if not a.skip_c:
            conformance_tests(Path(tmp), a.cc)
    print('UXBK host self-test passed')


if __name__ == '__main__':
    main()
