"""UXBK protocol (host side) and the disk the puck sees: one raw image (Disk) or several files as the APFS
partitions of a GPT disk synthesized in memory (CompositeDisk), either optionally behind a copy-on-write Overlay.

Mirror of ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/include/UxbkProtocol.h. The puck sends requests on bulk IN
0x83 and reads answers on bulk OUT 0x03 of the debug link's vendor interface (interface 2, class ff/55/42).

  request : u32 magic 'UXBK', u16 version 1, u16 op, u32 tag, u32 flags, u64 lba, u32 count, u32 0   [+ WRITE data]
  response: u32 magic, u16 version, u16 op, u32 tag, u32 status, u32 count, u32 payload, u64 cookie [+ READ data|INFO]
  FRAME   : flags = frame id, lba = sector offset | width << 32 | height << 48 [+ RGB888 data]; only with --frames
  PACKAGE : flags = file id, lba/count in its sectors; id 0, lba 0, count 1: what is waiting (PACKAGE_HEAD) [answer + data]; needs --apps
  REPORT  : flags = file id, lba = 0 progress, 1 done, 2 failed [+ one sector of text], 3 + n: a file from its nth 508 bytes on, up to 64 times as
            many at once
            [u16 length, up to 508 bytes]
  INFO    : u64 bytes, u32 512, u32 flags, u32 max_transfer, u32 version, u8 image_id[16], char label[24]

Sectors are 512 bytes. One exchange carries at most 128 KiB. Status is 0 or an errno (5 EIO, 22 EINVAL, 30 EROFS).
cookie = image_id[0:8]; the puck refuses any data response whose cookie is not the image it was told about.
"""
from __future__ import annotations

import errno
import hashlib
import os
import struct
import time
import uuid
import zlib
from dataclasses import dataclass, field
from pathlib import Path

MAGIC = 0x4B425855
VERSION = 1
HEADER = 32
SECTOR = 512
MAX_TRANSFER = 128 * 1024
MAX_SECTORS = MAX_TRANSFER // SECTOR
INFO_BYTES = 64
OP_INFO, OP_READ, OP_WRITE, OP_FLUSH, OP_FRAME, OP_PACKAGE, OP_REPORT = range(1, 8)
OP_NAMES = {OP_INFO: 'INFO', OP_READ: 'READ', OP_WRITE: 'WRITE', OP_FLUSH: 'FLUSH', OP_FRAME: 'FRAME', OP_PACKAGE: 'PACKAGE',
            OP_REPORT: 'REPORT'}
FLAG_FUA = 1
OK, EIO, EINVAL, EROFS = 0, errno.EIO, errno.EINVAL, errno.EROFS
INFO_READ_ONLY, INFO_OVERLAY, INFO_FRAMES = 1, 2, 4
REQUEST = struct.Struct('<IHHIIQII')
RESPONSE = struct.Struct('<IHHIIIIQ')
INFO = struct.Struct('<QIIII16s24s')
assert REQUEST.size == RESPONSE.size == HEADER and INFO.size == INFO_BYTES
PACKAGE_HEAD = struct.Struct('<8sIIQ32s128s')     # magic, id, 0, bytes, sha256, name
PACKAGE_MAGIC = b'UXPACK01'
# The device arms its OUT endpoint for this many bytes; reads on IN use the same whole-packet size.
MESSAGE_BYTES = HEADER + MAX_TRANSFER
READ_BYTES = (MESSAGE_BYTES + 1023) & ~1023


@dataclass
class Request:
    op: int
    tag: int
    flags: int
    lba: int
    count: int
    data: bytes = b''


def encode_request(op, tag, flags=0, lba=0, count=0, data=b''):
    """What the puck sends (used by the self-test's fake device)."""
    return REQUEST.pack(MAGIC, VERSION, op, tag, flags, lba, count, 0) + data


def payload_bytes(op, count):
    return count * SECTOR if op in (OP_WRITE, OP_FRAME, OP_REPORT) else 0


def parse_request(buf: bytes):
    """Find the request in one received IN transfer.

    Normally it starts at offset 0. If the puck abandoned a transfer after the host had already read some whole
    packets of it, those packets precede the new request in the same read; the new request then starts on a
    512-byte boundary and ends exactly at the end of the read. Returns (Request, skipped_bytes) or (None, len).
    """
    for offset in range(0, max(len(buf) - HEADER + 1, 0), 512):
        magic, version, op, tag, flags, lba, count, reserved = REQUEST.unpack_from(buf, offset)
        if magic != MAGIC or version != VERSION or reserved or op not in OP_NAMES:
            continue
        if len(buf) - offset != HEADER + payload_bytes(op, count):
            continue
        return Request(op, tag, flags, lba, count, bytes(buf[offset + HEADER:])), offset
    return None, len(buf)


def encode_response(req: Request, status, cookie, data=b''):
    count = req.count if status == OK else 0
    return RESPONSE.pack(MAGIC, VERSION, req.op, req.tag, status, count, len(data), cookie) + data


def _pread_full(fd, length, offset):
    """pread that tolerates short reads (network filesystems return them); stops early only at end of file."""
    parts = []
    while length > 0:
        chunk = os.pread(fd, length, offset)
        if not chunk:
            break
        parts.append(chunk)
        length -= len(chunk)
        offset += len(chunk)
    return b''.join(parts)


class Overlay:
    """Copy-on-write store for a disk of `sectors` sectors.

    FILE is sparse and laid out like the disk. FILE.bitmap holds one bit per 512-byte sector: bit (s & 7) of byte
    (s >> 3) is set when sector s lives in FILE. Bits only ever go from 0 to 1, and FILE is fsynced before the bitmap,
    so every bitmap state that reaches the disk is consistent. A flush therefore rewrites only the 4 KiB bitmap pages
    that changed (a 40 GB disk has a 10 MB bitmap). A new bitmap is written whole, through a temporary file.

    `layout` (composite disks) is a text record of what the overlay sits on top of; it is kept in FILE.layout and an
    overlay made for a different layout is refused instead of being applied to the wrong sectors.
    """
    PAGE = 4096

    def __init__(self, path: Path, sectors: int, layout: str | None = None):
        self.path = Path(path)
        self.sectors = sectors
        self.bitmap_path = self.path.with_name(self.path.name + '.bitmap')
        self.layout_path = self.path.with_name(self.path.name + '.layout')
        want = (sectors + 7) // 8
        self.bitmap = bytearray(self.bitmap_path.read_bytes()) if self.bitmap_path.exists() else bytearray()
        fresh = not self.bitmap
        if layout is not None and not fresh:
            have = self.layout_path.read_text() if self.layout_path.exists() else '(no layout record)\n'
            if have != layout:
                raise ValueError(f'{self.path} was made for another disk layout; delete {self.path.name}, '
                                 f'{self.bitmap_path.name} and {self.layout_path.name} to start over.\n'
                                 f'overlay:\n{have}this disk:\n{layout}')
        if fresh:
            self.bitmap = bytearray(want)
            if layout is not None:
                _replace_file(self.layout_path, layout.encode())
        elif len(self.bitmap) != want:
            raise ValueError(f'{self.bitmap_path}: {len(self.bitmap)} bytes, a disk of {sectors} sectors needs {want}')
        self.fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o644)
        if os.fstat(self.fd).st_size < sectors * SECTOR:
            os.ftruncate(self.fd, sectors * SECTOR)  # sparse
        self.rewrite = fresh      # the bitmap file does not exist yet: write it whole at the next flush
        self.dirty = set()        # bitmap pages changed since the last flush

    def bit(self, sector):
        return (self.bitmap[sector >> 3] >> (sector & 7)) & 1

    def _maybe_any(self, lba, count):
        return any(self.bitmap[lba >> 3:((lba + count - 1) >> 3) + 1])

    def any_in(self, lba, count):
        return self._maybe_any(lba, count) and any(self.bit(s) for s in range(lba, lba + count))

    def runs(self, lba, count):
        """(start, length, in_overlay) runs over the range."""
        if not self._maybe_any(lba, count):
            yield lba, count, False
            return
        start = lba
        current = self.bit(lba)
        for s in range(lba + 1, lba + count):
            bit = self.bit(s)
            if bit != current:
                yield start, s - start, bool(current)
                start, current = s, bit
        yield start, lba + count - start, bool(current)

    def read(self, lba, count):
        data = _pread_full(self.fd, count * SECTOR, lba * SECTOR)
        if len(data) != count * SECTOR:
            raise OSError(errno.EIO, 'short read from the overlay')
        return data

    def write(self, lba, data):
        if os.pwrite(self.fd, data, lba * SECTOR) != len(data):
            raise OSError(errno.EIO, 'short write to the overlay')
        last = lba + len(data) // SECTOR - 1
        for s in range(lba, last + 1):
            self.bitmap[s >> 3] |= 1 << (s & 7)
        self.dirty.update(range((lba >> 3) // self.PAGE, (last >> 3) // self.PAGE + 1))

    def flush(self):
        os.fsync(self.fd)
        if self.rewrite:
            _replace_file(self.bitmap_path, self.bitmap)
            self.rewrite = False
        elif self.dirty:
            fd = os.open(self.bitmap_path, os.O_WRONLY)
            try:
                for page in sorted(self.dirty):
                    offset = page * self.PAGE
                    os.pwrite(fd, self.bitmap[offset:offset + self.PAGE], offset)
                os.fsync(fd)
            finally:
                os.close(fd)
        self.dirty.clear()

    def close(self):
        os.close(self.fd)


def _replace_file(path: Path, data):
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_bytes(data)
    fd = os.open(tmp, os.O_RDONLY)
    os.fsync(fd)
    os.close(fd)
    os.replace(tmp, path)


class _DiskInfo:
    """INFO body and the self-test checksum, shared by Disk and CompositeDisk."""

    @property
    def flags(self):
        return (INFO_READ_ONLY if self.read_only else 0) | (INFO_OVERLAY if self.overlay is not None else 0)

    def info(self):
        return INFO.pack(self.size, SECTOR, self.flags, MAX_TRANSFER, VERSION, self.image_id, self.label)

    def first_mib_crc32(self):
        """The value the kernel self-test (qcom-usb-block-selftest=1) prints for the same range."""
        return zlib.crc32(self.read(0, min(self.sectors, 2048))) & 0xFFFFFFFF


class Disk(_DiskInfo):
    """One raw image, optionally behind a copy-on-write overlay (512-byte granularity, bitmap beside it)."""

    def __init__(self, image: Path, read_only=False, overlay: Path | None = None):
        self.image = Path(image)
        self.read_only = read_only
        st = os.stat(self.image)
        self.size = st.st_size
        if self.size <= 0 or self.size % SECTOR:
            raise ValueError(f'{image}: size {self.size} is not a positive multiple of {SECTOR}')
        self.sectors = self.size // SECTOR
        # Writes never reach the base file in overlay mode, so it is opened read-only.
        self.base = os.open(self.image, os.O_RDONLY if (read_only or overlay) else os.O_RDWR)
        self.overlay = Overlay(overlay, self.sectors) if overlay else None
        identity = [b'uxbk-image', str(st.st_dev).encode(), str(st.st_ino).encode(), str(self.size).encode()]
        if self.overlay is not None:
            ost = os.fstat(self.overlay.fd)
            identity += [b'overlay', str(ost.st_dev).encode(), str(ost.st_ino).encode()]
        self.image_id = hashlib.sha256(b'\0'.join(identity)).digest()[:16]
        self.cookie = struct.unpack('<Q', self.image_id[:8])[0]
        self.label = self.image.name.encode()[:24]

    def read(self, lba, count):
        if self.overlay is None:
            runs = ((lba, count, False),)
        else:
            runs = self.overlay.runs(lba, count)
        out = bytearray()
        for start, length, from_overlay in runs:
            if from_overlay:
                out += self.overlay.read(start, length)
                continue
            chunk = _pread_full(self.base, length * SECTOR, start * SECTOR)
            if len(chunk) != length * SECTOR:
                raise OSError(errno.EIO, 'short read')
            out += chunk
        return bytes(out)

    def write(self, lba, data):
        if self.overlay is not None:
            self.overlay.write(lba, data)
        elif os.pwrite(self.base, data, lba * SECTOR) != len(data):
            raise OSError(errno.EIO, 'short write')

    def flush(self):
        if self.overlay is not None:
            self.overlay.flush()
        elif not self.read_only:
            os.fsync(self.base)

    def close(self):
        if not self.read_only:
            try:
                self.flush()
            except OSError:
                pass
        os.close(self.base)
        if self.overlay is not None:
            self.overlay.close()


# ---------------------------------------------------------------------------------------------------------------
# Composite disk: several files as the APFS partitions of one virtual GPT disk.
#
# LBA layout (512-byte sectors, N = number of sectors of the virtual disk):
#   0                 protective MBR (one 0xEE partition from LBA 1, size min(N - 1, 2^32 - 1))
#   1                 primary GPT header
#   2 .. 33           primary partition entry array (128 entries x 128 bytes = 32 sectors)
#   34 .. 2047        zeros (first usable LBA is 34)
#   2048              partition 1, ceil(size1 / 512) sectors, 1:1 onto file 1
#   align(end, 2048)  partition 2, ... each partition starts on the next 1 MiB boundary; the gaps read as zeros
#   ...
#   E = align(end of the last partition, 2048);  N = E + 2048 (a 1 MiB tail)
#   N-33 .. N-2       backup partition entry array;  N-1  backup GPT header;  last usable LBA is N-34
# ---------------------------------------------------------------------------------------------------------------

APFS_PARTITION_TYPE = uuid.UUID('7C3457EF-0000-11AA-AA11-00306543ECAC')
ALIGN_SECTORS = 2048
GPT_ENTRY_COUNT = 128
GPT_ENTRY_SIZE = 128
GPT_ENTRY_SECTORS = GPT_ENTRY_COUNT * GPT_ENTRY_SIZE // SECTOR   # 32
GPT_FIRST_USABLE = 2 + GPT_ENTRY_SECTORS                         # 34
GPT_HEADER = struct.Struct('<8sIIIIQQQQ16sQIII')
GPT_ENTRY = struct.Struct('<16s16sQQQ72s')
assert GPT_HEADER.size == 92 and GPT_ENTRY.size == GPT_ENTRY_SIZE
# Namespace of the derived GUIDs. Never change it: every partition's and disk's identity hangs off it.
GUID_NAMESPACE = uuid.UUID('6c1e8a3a-5f0b-5d3e-9a57-75786b636f6d')


def part_guid(name: str, size: int) -> uuid.UUID:
    """Unique partition GUID: a function of the partition name and the file size only."""
    return uuid.uuid5(GUID_NAMESPACE, f'partition\0{name}\0{size}')


def default_disk_guid(parts) -> uuid.UUID:
    """Disk GUID when --disk-guid is not given: a function of the ordered (name, size) list."""
    return uuid.uuid5(GUID_NAMESPACE, 'disk\0' + '\0'.join(f'{name}\0{size}' for name, size in parts))


def _align(value, to):
    return (value + to - 1) // to * to


def plan_layout(sizes):
    """First LBA of each partition (files of `sizes` bytes, in order) and the sector count of the disk."""
    lba = ALIGN_SECTORS
    firsts = []
    for size in sizes:
        firsts.append(lba)
        lba = _align(lba + (size + SECTOR - 1) // SECTOR, ALIGN_SECTORS)
    return firsts, lba + ALIGN_SECTORS


def _gpt_header(disk_guid, current, backup, entries_lba, sectors, entries_crc):
    fields = [b'EFI PART', 0x00010000, GPT_HEADER.size, 0, 0, current, backup, GPT_FIRST_USABLE,
              sectors - GPT_FIRST_USABLE, disk_guid.bytes_le, entries_lba, GPT_ENTRY_COUNT, GPT_ENTRY_SIZE,
              entries_crc]
    fields[3] = zlib.crc32(GPT_HEADER.pack(*fields)) & 0xFFFFFFFF
    return GPT_HEADER.pack(*fields).ljust(SECTOR, b'\0')


def build_gpt(disk_guid: uuid.UUID, partitions, sectors: int):
    """(head, tail): LBA 0..33 and LBA N-33..N-1 of the disk.

    partitions: (type_guid, unique_guid, first_lba, last_lba_inclusive, name) in table order.
    """
    entries = bytearray(GPT_ENTRY_COUNT * GPT_ENTRY_SIZE)
    for index, (type_guid, unique, first, last, name) in enumerate(partitions):
        GPT_ENTRY.pack_into(entries, index * GPT_ENTRY_SIZE, type_guid.bytes_le, unique.bytes_le, first, last, 0,
                            name.encode('utf-16-le'))
    entries_crc = zlib.crc32(entries) & 0xFFFFFFFF
    mbr = bytearray(SECTOR)
    # status 0, CHS 0/0/2, type 0xEE, CHS end 0xFFFFFF, LBA 1, length.
    struct.pack_into('<B3sB3sII', mbr, 446, 0, b'\x00\x02\x00', 0xEE, b'\xff\xff\xff', 1,
                     min(sectors - 1, 0xFFFFFFFF))
    mbr[510:512] = b'\x55\xaa'
    head = bytes(mbr) + _gpt_header(disk_guid, 1, sectors - 1, 2, sectors, entries_crc) + bytes(entries)
    tail = bytes(entries) + _gpt_header(disk_guid, sectors - 1, 1, sectors - 1 - GPT_ENTRY_SECTORS, sectors,
                                        entries_crc)
    return head, tail


@dataclass
class PartSpec:
    name: str
    path: Path
    read_only: bool = False


def parse_part(spec: str) -> PartSpec:
    """NAME=FILE[:ro|:rw]."""
    name, sep, path = spec.partition('=')
    if not sep or not name or not path:
        raise ValueError(f'--part {spec!r}: expected NAME=FILE[:ro]')
    read_only = False
    for suffix, flag in ((':ro', True), (':rw', False)):
        if path.endswith(suffix):
            path, read_only = path[:-len(suffix)], flag
            break
    if len(name.encode('utf-16-le')) > 72 or not name.isprintable():
        raise ValueError(f'--part {spec!r}: the name must be printable and at most 36 UTF-16 units')
    return PartSpec(name, Path(path), read_only)


def apfs_container_uuid(fd):
    """nx_uuid when the file starts with an APFS container superblock, else None."""
    block = os.pread(fd, 4096, 0)
    if len(block) >= 88 and block[32:36] == b'NXSB':
        return uuid.UUID(bytes=block[72:88])
    return None


@dataclass
class Part:
    name: str
    path: Path
    read_only: bool
    size: int           # bytes of the file
    first: int          # first LBA on the virtual disk
    sectors: int        # ceil(size / 512)
    guid: uuid.UUID
    fd: int
    direct: bool        # writes go into the file itself
    apfs: uuid.UUID | None

    @property
    def end(self):
        return self.first + self.sectors


class CompositeDisk(_DiskInfo):
    """Several raw files as the APFS partitions of one virtual GPT disk (layout above), optionally behind one
    copy-on-write overlay that covers the whole virtual disk.

    Where writes go:
      no overlay      rw part -> its file; :ro part, GPT area and gaps -> EROFS (nothing of a refused write lands)
      overlay         everything -> the overlay; every base file stays pristine (the default)
      overlay+direct  rw part -> its file, unless some of those sectors are already in the overlay (then the
                      overlay, so reads stay consistent); :ro part, GPT area and gaps -> the overlay
      read_only       every WRITE is EROFS
    """

    def __init__(self, specs, overlay: Path | None = None, read_only=False, rw_direct=False, disk_guid=None):
        if not specs:
            raise ValueError('a composite disk needs at least one --part')
        names = [spec.name for spec in specs]
        if len(set(names)) != len(names):
            raise ValueError(f'partition names must be unique: {names}')
        if len(specs) > GPT_ENTRY_COUNT:
            raise ValueError(f'at most {GPT_ENTRY_COUNT} partitions')
        self.read_only = read_only
        self.parts = []
        sizes = []
        for spec in specs:
            size = os.stat(spec.path).st_size
            if size <= 0:
                raise ValueError(f'{spec.path}: empty')
            direct = not (spec.read_only or read_only) and (overlay is None or rw_direct)
            if direct and size % SECTOR:
                raise ValueError(f'{spec.path}: size {size} is not a multiple of {SECTOR}, so it can only be '
                                 f'served :ro or behind --overlay')
            sizes.append(size)
            # Kept open for the life of the daemon (cheap on SMB); read-only unless this daemon writes the file.
            fd = os.open(spec.path, os.O_RDWR if direct else os.O_RDONLY)
            self.parts.append(Part(spec.name, Path(spec.path), spec.read_only, size, 0,
                                   (size + SECTOR - 1) // SECTOR, part_guid(spec.name, size), fd, direct,
                                   apfs_container_uuid(fd)))
        firsts, self.sectors = plan_layout(sizes)
        for part, first in zip(self.parts, firsts):
            part.first = first
        self.size = self.sectors * SECTOR
        self.disk_guid = uuid.UUID(str(disk_guid)) if disk_guid else \
            default_disk_guid([(p.name, p.size) for p in self.parts])
        self.head, self.tail = build_gpt(self.disk_guid, [(APFS_PARTITION_TYPE, p.guid, p.first, p.end - 1, p.name)
                                                          for p in self.parts], self.sectors)
        self.tail_lba = self.sectors - len(self.tail) // SECTOR
        if not self.read_only and overlay is None and not any(p.direct for p in self.parts):
            self.read_only = True   # nothing could ever be written: say so in INFO
        identity = [b'uxbk-composite', self.disk_guid.bytes]
        for p in self.parts:
            identity += [p.name.encode(), str(p.size).encode(), p.guid.bytes, p.apfs.bytes if p.apfs else b'-']
        self.overlay = Overlay(overlay, self.sectors, self.layout_text()) if overlay else None
        if self.overlay is not None:
            ost = os.fstat(self.overlay.fd)
            identity += [b'overlay', str(ost.st_dev).encode(), str(ost.st_ino).encode()]
        self.image_id = hashlib.sha256(b'\0'.join(identity)).digest()[:16]
        self.cookie = struct.unpack('<Q', self.image_id[:8])[0]
        self.label = ('GPT ' + '+'.join(names)).encode()[:24]
        self._dirty_parts = set()

    def layout_text(self):
        lines = [f'uxbk composite v1 disk {self.disk_guid} sectors {self.sectors}']
        for p in self.parts:
            lines.append(f'{p.name} first {p.first} sectors {p.sectors} size {p.size} guid {p.guid} '
                         f'apfs {p.apfs or "-"}')
        return '\n'.join(lines) + '\n'

    def describe(self):
        """Human-readable layout, one line per region."""
        rows = [(0, GPT_FIRST_USABLE, 'protective MBR + primary GPT')]
        for p in self.parts:
            mode = 'ro' if p.read_only else 'rw'
            rows.append((p.first, p.sectors, f'{p.name} ({mode}) {p.path} guid {p.guid} ' +
                         (f'apfs {p.apfs}' if p.apfs else
                          'WARNING: no APFS superblock at offset 0 (not a raw APFS container: UDIF/AEA?)')))
        rows.append((self.tail_lba, len(self.tail) // SECTOR, 'backup GPT'))
        return [f'  LBA {start:>12} +{length:<12} {text}' for start, length, text in rows]

    def _pieces(self, lba, count):
        """(start, length, part or None) covering [lba, lba + count) in order. None: synthesized sectors."""
        end = lba + count
        pos = lba
        for part in self.parts:
            if pos >= end:
                return
            if part.end <= pos:
                continue
            if part.first >= end:
                break
            if part.first > pos:
                yield pos, part.first - pos, None
                pos = part.first
            stop = min(end, part.end)
            yield pos, stop - pos, part
            pos = stop
        if pos < end:
            yield pos, end - pos, None

    def _synthetic(self, start, length):
        out = bytearray(length * SECTOR)
        for region, blob in ((0, self.head), (self.tail_lba, self.tail)):
            lo, hi = max(start, region), min(start + length, region + len(blob) // SECTOR)
            if lo < hi:
                out[(lo - start) * SECTOR:(hi - start) * SECTOR] = blob[(lo - region) * SECTOR:(hi - region) * SECTOR]
        return bytes(out)

    def _base(self, start, length, part):
        if part is None:
            return self._synthetic(start, length)
        offset = (start - part.first) * SECTOR
        want = length * SECTOR
        data = _pread_full(part.fd, want, offset)
        if len(data) != want:
            # Only the last sector of a file whose size is not a multiple of 512 may end early: it reads as zeros.
            if offset + len(data) != part.size:
                raise OSError(errno.EIO, f'short read from {part.path}')
            data += bytes(want - len(data))
        return data

    def read(self, lba, count):
        out = bytearray()
        for start, length, part in self._pieces(lba, count):
            if self.overlay is None:
                out += self._base(start, length, part)
                continue
            for run, run_length, from_overlay in self.overlay.runs(start, length):
                out += self.overlay.read(run, run_length) if from_overlay else self._base(run, run_length, part)
        return bytes(out)

    def write(self, lba, data):
        if self.read_only:
            raise OSError(errno.EROFS, 'read-only disk')
        plan = []
        for start, length, part in self._pieces(lba, len(data) // SECTOR):
            if part is not None and part.direct and not (self.overlay is not None and
                                                         self.overlay.any_in(start, length)):
                plan.append((start, length, part))
            elif self.overlay is not None:
                plan.append((start, length, None))
            else:
                where = f'partition {part.name}' if part is not None else 'the GPT/gap area'
                raise OSError(errno.EROFS, f'{where} is read-only (no --overlay)')
        for start, length, part in plan:
            chunk = data[(start - lba) * SECTOR:(start - lba + length) * SECTOR]
            if part is None:
                self.overlay.write(start, chunk)
            else:
                if os.pwrite(part.fd, chunk, (start - part.first) * SECTOR) != len(chunk):
                    raise OSError(errno.EIO, f'short write to {part.path}')
                self._dirty_parts.add(part.name)

    def flush(self):
        if self.overlay is not None:
            self.overlay.flush()
        for part in self.parts:
            if part.name in self._dirty_parts:
                os.fsync(part.fd)
        self._dirty_parts.clear()

    def close(self):
        if not self.read_only:
            try:
                self.flush()
            except OSError:
                pass
        for part in self.parts:
            os.close(part.fd)
        if self.overlay is not None:
            self.overlay.close()


@dataclass
class Stats:
    started: float = field(default_factory=time.monotonic)
    ops: dict = field(default_factory=lambda: {name: 0 for name in OP_NAMES.values()})
    read_bytes: int = 0
    written_bytes: int = 0
    errors: int = 0
    resyncs: int = 0
    malformed: int = 0
    last: str = ''

    def line(self):
        elapsed = max(time.monotonic() - self.started, 1e-6)
        return (f'ops {self.ops} read {self.read_bytes / 1048576:.1f} MiB written {self.written_bytes / 1048576:.1f} MiB '
                f'avg {(self.read_bytes + self.written_bytes) / 1048576 / elapsed:.2f} MiB/s errors {self.errors} '
                f'resyncs {self.resyncs} malformed {self.malformed} last {self.last}')


class FrameStore:
    """Puts the pieces of FRAME requests together and writes each whole picture to DIR/frame-<id, 8 hex digits>.ppm.

    The file appears under its name only when it is complete. The newest KEEP files written by this process stay; older ones are deleted.
    """
    KEEP = 300

    def __init__(self, directory: Path):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.key = None
        self.data = bytearray()
        self.have = set()       # sector offsets of the pieces received (a retry sends a piece twice)
        self.got = 0
        self.written = []

    def piece(self, req: Request):
        """Returns the response status."""
        offset, width, height = req.lba & 0xFFFFFFFF, req.lba >> 32 & 0xFFFF, req.lba >> 48
        size = width * height * 3
        sectors = (size + SECTOR - 1) // SECTOR
        if not size or not 0 < req.count <= MAX_SECTORS or offset + req.count > sectors:
            return EINVAL
        key = req.flags, width, height
        if key != self.key:
            self.key, self.data, self.have, self.got = key, bytearray(sectors * SECTOR), set(), 0
        self.data[offset * SECTOR:(offset + req.count) * SECTOR] = req.data
        if offset not in self.have:
            self.have.add(offset)
            self.got += req.count
        if self.got == sectors:
            path = self.directory / f'frame-{req.flags:08x}.ppm'
            partial = path.with_suffix('.tmp')
            partial.write_bytes(b'P6\n%d %d\n255\n' % (width, height) + self.data[:size])
            os.replace(partial, path)  # no fsync: the disk waits for this answer
            if path not in self.written:
                self.written.append(path)
            while len(self.written) > self.KEEP:
                self.written.pop(0).unlink(missing_ok=True)
        return OK


class PackageBox:
    """The file waiting for the puck, DIR/waiting.pkg: its description (PACKAGE_HEAD, padded to a sector) and then its bytes. userspace/apps
    writes it, whole, under another name first. What the puck says about it goes to DIR/report-<id>.txt, a line each: "0|1|2 text"; a
    file it sends goes to DIR/file-<id>.bin."""
    PIECE, SECTORS, MOST = 508, 65, 4 << 30

    def __init__(self, directory: Path):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.path = self.directory / 'waiting.pkg'
        self.file, self.stamp, self.id, self.size = None, None, 0, 0

    def _open(self):
        """Looks at the file again; it can be replaced or taken away at any time."""
        try:
            st = os.stat(self.path)
            stamp = st.st_ino, st.st_mtime_ns, st.st_size
        except FileNotFoundError:
            stamp = None
        if stamp == self.stamp:
            return
        if self.file is not None:
            self.file.close()
        self.file, self.stamp, self.id, self.size = None, stamp, 0, 0
        if stamp is None:
            return
        self.file = open(self.path, 'rb')
        head = self.file.read(SECTOR)
        if len(head) == SECTOR:
            magic, number, _, size, _, _ = PACKAGE_HEAD.unpack_from(head)
            if magic == PACKAGE_MAGIC and number and SECTOR + size == stamp[2]:
                self.id, self.size = number, size

    def read(self, req: Request):
        if not req.flags:
            if req.lba or req.count != 1:
                return EINVAL, b''
            self._open()
            return OK, _pread_full(self.file.fileno(), SECTOR, 0) if self.id else bytes(SECTOR)
        sectors = (self.size + SECTOR - 1) // SECTOR
        if req.flags != self.id or not 0 < req.count <= MAX_SECTORS or req.lba + req.count > sectors:
            return EINVAL, b''
        return OK, _pread_full(self.file.fileno(), req.count * SECTOR, (req.lba + 1) * SECTOR).ljust(req.count * SECTOR, b'\0')

    def report(self, req: Request):
        if not req.flags or not (req.count == 1 or (req.lba > 2 and req.count <= self.SECTORS)):
            return EINVAL
        if req.lba > 2:
            length, at = int.from_bytes(req.data[:2], 'little'), (req.lba - 3) * self.PIECE
            if not 0 < length <= req.count * self.PIECE or at + length > self.MOST:
                return EINVAL
            handle = os.open(self.directory / f'file-{req.flags:08x}.bin', os.O_WRONLY | os.O_CREAT, 0o600)
            try:
                os.pwrite(handle, req.data[2:2 + length], at)
            finally:
                os.close(handle)
            return OK
        text = ' '.join(req.data.rstrip(b'\0').decode(errors='replace').split())
        with open(self.directory / f'report-{req.flags:08x}.txt', 'a') as out:
            out.write(f'{req.lba} {text}\n')
        return OK


class Server:
    """Turns one received IN transfer into the bytes to send on OUT (or None: nothing to answer)."""

    def __init__(self, disk: Disk, stats: Stats | None = None, log=None, frames: FrameStore | None = None,
                 packages: PackageBox | None = None):
        self.disk = disk
        self.packages = packages
        self.frames = frames
        self.stats = stats or Stats()
        self.log = log or (lambda text: None)

    def handle(self, received: bytes):
        req, skipped = parse_request(received)
        if req is None:
            self.stats.malformed += 1
            self.log(f'dropped {len(received)} bytes that hold no complete request')
            return None
        if skipped:
            self.stats.resyncs += 1
            self.log(f'resynchronized past {skipped} bytes of an abandoned request')
        name = OP_NAMES[req.op]
        self.stats.ops[name] += 1
        status, data = self._serve(req)
        if status:
            self.stats.errors += 1
        self.stats.last = f'{name} tag={req.tag} lba={req.lba} count={req.count} status={status}'
        return encode_response(req, status, self.disk.cookie, data)

    def _serve(self, req: Request):
        d = self.disk
        try:
            if req.op == OP_INFO:
                info = bytearray(d.info())
                if self.frames is not None:
                    info[12] |= INFO_FRAMES
                return OK, bytes(info)
            if req.op == OP_FRAME:
                return (EINVAL if self.frames is None else self.frames.piece(req)), b''
            if req.op in (OP_PACKAGE, OP_REPORT) and self.packages is None:
                return EINVAL, b''
            if req.op == OP_PACKAGE:
                return self.packages.read(req)
            if req.op == OP_REPORT:
                return self.packages.report(req), b''
            if req.op == OP_FLUSH:
                if req.count or req.lba:
                    return EINVAL, b''
                if not d.read_only:
                    d.flush()
                return OK, b''
            if not 0 < req.count <= MAX_SECTORS or req.lba + req.count > d.sectors:
                return EINVAL, b''
            if req.op == OP_READ:
                data = d.read(req.lba, req.count)
                self.stats.read_bytes += len(data)
                return OK, data
            if d.read_only:
                return EROFS, b''
            d.write(req.lba, req.data)
            if req.flags & FLAG_FUA:
                d.flush()
            self.stats.written_bytes += len(req.data)
            return OK, b''
        except OSError as error:
            self.log(f'{OP_NAMES[req.op]} lba={req.lba} count={req.count}: {error}')
            return (EROFS if error.errno == errno.EROFS else EIO), b''
