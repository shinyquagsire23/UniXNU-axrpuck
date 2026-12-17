#!/bin/sh
# make-ram-root.sh RESTORE_RAMDISK_IM4P OUT.img
# The axrpuck RAM root: the 24A446 restore ramdisk (IPSW RestoreRamDisk, 043-69915-784.dmg; fetch it with the UniXNU ipsw
# module, it lands in ports/UniXNU/out/ipsw/24A446/) unwrapped from its IM4P, with usr/standalone/firmware removed
# (70 MiB of updater firmware for Apple peripherals the puck does not have) and the free space zero-filled so the
# UNXNFAT1 payload compresses it. The volume stays an unsealed case-sensitive APFS container; the file owners are not
# changed (the image is mounted with owners ignored, which does not rewrite them).
# Then: ./unixnu build payload -D ../UniXNU-axrpuck --data-ramdisk OUT.img; it becomes md0 (rd=md0 in board.toml).
set -eu
in=$1 out=$2
python3 - "$in" "$out" <<'PY'
import sys
data = open(sys.argv[1], 'rb').read()
def der(d, at):
    tag, size = d[at], d[at + 1]; at += 2
    if size & 0x80:
        n = size & 0x7f; size = int.from_bytes(d[at:at + n], 'big'); at += n
    return tag, at, at + size
_, body, end = der(data, 0)
fields, at = [], body
while at < end:
    tag, start, stop = der(data, at); fields.append((tag, data[start:stop])); at = stop
assert fields[0][1] == b'IM4P' and fields[1][1] == b'rdsk', 'not an rdsk IM4P'
payload = fields[3][1]
assert payload[32:36] == b'NXSB', 'payload is not a raw APFS container'
open(sys.argv[2], 'wb').write(payload)
PY
mnt=$(mktemp -d /tmp/axrpuck-ramroot.XXXXXX)
dev=$(hdiutil attach -imagekey diskimage-class=CRawDiskImage -nobrowse -mountpoint "$mnt" "$out" | awk 'NR==1{print $1}')
trap 'diskutil eject "$dev" >/dev/null 2>&1 || true; rmdir "$mnt" 2>/dev/null || true' EXIT
rm -rf "$mnt"/usr/standalone/firmware/*
dd if=/dev/zero of="$mnt/.zerofill" bs=1m 2>/dev/null || true
rm -f "$mnt/.zerofill"
sync
diskutil eject "$dev" >/dev/null
trap - EXIT
rmdir "$mnt"
check=$(hdiutil attach -readonly -nomount -imagekey diskimage-class=CRawDiskImage "$out" | awk 'NR==1{print $1}')
/sbin/fsck_apfs -n "$check"
diskutil eject "$check" >/dev/null
shasum -a 256 "$out"
