#!/usr/bin/env python3
"""make-ram-trust.py [--cdhash HEX ...] IM4P [IM4P ...] OUT: DarwinBoot trust cache bundle from IPSW trust caches
(RestoreTrustCache, or the OS and Cryptex1,SystemTrustCache modules for a full OS root), one module per input in order.
--cdhash adds one more version-2 module with the given CDHashes of the board's own tools (hash type 2 SHA-256, flags 0,
category 0), sorted, its UUID derived from them.

The 24A446 RestoreTrustCache is version 1 (22-byte entries: cdhash[20], hash_type, flags). DarwinBoot's
ValidTrustCaches and bundle-ipsw-trust.py accept only version 2 (24-byte entries: the same fields, then
constraint_category and a reserved byte). A version-2 module is written with the same UUID, the same cdhashes,
hash types, flags and order, and category 0 (no launch constraint), so it trusts exactly the same binaries.
Bundle layout (as bundle-ipsw-trust.py): u32 count, u32 offsets[count], modules."""
import hashlib, json, struct, sys
from pathlib import Path


def der(data, at):
    tag, size = data[at:at + 2]; at += 2
    if size & 128:
        n = size & 127; size = int.from_bytes(data[at:at + n], 'big'); at += n
    if at + size > len(data):
        raise SystemExit('DER exceeds input')
    return tag, data[at:at + size], at + size


argv, extra = sys.argv[1:], []
while argv and argv[0] == '--cdhash':
    extra.append(bytes.fromhex(argv[1]))
    argv = argv[2:]
if any(len(h) != 20 for h in extra):
    raise SystemExit('--cdhash takes a 40-digit CDHash')
*sources, out = argv
if not sources:
    raise SystemExit('usage: make-ram-trust.py IM4P [IM4P ...] OUT')
modules, records = [], []
for src in sources:
    data = Path(src).read_bytes()
    _, seq, _ = der(data, 0)
    fields, at = [], 0
    while at < len(seq):
        kind, value, at = der(seq, at); fields.append((kind, value))
    if fields[0][1] != b'IM4P' or fields[1][1] not in (b'rtsc', b'trst', b'ltrs', b'trcs', b'trca'):
        raise SystemExit(f'{src}: not a trust cache IM4P ({fields[1][1]!r})')
    module = fields[3][1]
    version, = struct.unpack_from('<I', module)
    count, = struct.unpack_from('<I', module, 20)
    entry = {1: 22, 2: 24}.get(version)
    if entry is None or len(module) != 24 + count * entry:
        raise SystemExit(f'{src}: not an exact version-1/2 trust module (version {version}, {len(module)} bytes)')
    if version == 1:
        entries = [module[24 + i * 22:24 + (i + 1) * 22] for i in range(count)]
        hashes = [e[:20] for e in entries]
        if hashes != sorted(hashes) or len(set(hashes)) != count or not all(1 <= e[20] <= 4 for e in entries):
            raise SystemExit(f'{src}: entries are not sorted unique cdhashes with known hash types')
        module = struct.pack('<I', 2) + module[4:24] + b''.join(e + b'\0\0' for e in entries)
    modules.append(module)
    records.append({'input': str(Path(src).resolve()), 'type': fields[1][1].decode(), 'entries': count,
                    'source_version': version, 'converted_to_version': 2, 'modified': version != 2,
                    'module_sha256': hashlib.sha256(module).hexdigest()})
if extra:
    import uuid
    hashes = sorted(set(extra))
    module_uuid = uuid.uuid5(uuid.NAMESPACE_OID, 'puck-extra-trust:' + ','.join(h.hex() for h in hashes)).bytes
    module = struct.pack('<I', 2) + module_uuid + struct.pack('<I', len(hashes)) + b''.join(h + bytes([2, 0, 0, 0]) for h in hashes)
    modules.append(module)
    records.append({'input': '--cdhash', 'type': 'extra', 'entries': len(hashes), 'cdhashes': [h.hex() for h in hashes],
                    'source_version': 2, 'converted_to_version': 2, 'modified': False,
                    'module_sha256': hashlib.sha256(module).hexdigest()})
header = 4 + 4 * len(modules)
offsets, at = [], header
for module in modules:
    offsets.append(at); at += len(module)
bundle = struct.pack('<I', len(modules)) + b''.join(struct.pack('<I', o) for o in offsets) + b''.join(modules)
Path(out).write_bytes(bundle)
Path(out + '.json').write_text(json.dumps({'modules': records, 'bundle_sha256': hashlib.sha256(bundle).hexdigest()},
    indent=2) + '\n')
print(out, len(bundle), 'bytes,', ', '.join(f"{r['type']} v{r['source_version']} {r['entries']}" for r in records))
