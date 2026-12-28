#!/bin/bash
# Make a raw APFS container (no partition map) holding one empty volume with the Data role, for use as a
# puck_usbdisk.py --part DATA=OUT.img partition.
#
#   make_data_container.sh [-i | -s] SIZE OUT.img [VOLNAME]
#
#   SIZE     e.g. 1g, 512m, 32G (sparse: only what APFS writes takes space)
#   VOLNAME  default "Data"
#   -s       case-sensitive volume (default; like the volumes in the iPadOS IPSW, e.g. the SystemOS cryptex)
#   -i       case-insensitive volume
#
# Runs as the calling user (no sudo): the image is attached with hdiutil -nomount, the container is made with
# newfs_apfs -C on the attached device (whole device, no GPT: puck_usbdisk synthesizes the GPT), the volume is
# added with diskutil apfs addVolume -role D (-n: no role; iOS APFS panics on an unencrypted Data-role volume,
# "unencrypted data volume is not allowed", so a bridge Data volume for iOS/visionOS needs -n), and the image is detached. Prints the container and volume UUIDs.
set -euo pipefail

personality=APFSX
role=(-role D)
while getopts "isn" opt; do
    case $opt in
        i) personality=APFS ;;
        s) personality=APFSX ;;
        n) role=() ;;
        *) sed -n '2,14p' "$0" >&2; exit 2 ;;
    esac
done
shift $((OPTIND - 1))
if [ $# -lt 2 ] || [ $# -gt 3 ]; then
    sed -n '2,14p' "$0" >&2
    exit 2
fi
size=$(printf '%s' "$1" | tr 'A-Z' 'a-z')
out=$2
volname=${3:-Data}

case $size in
    *[0-9]b|*[0-9]k|*[0-9]m|*[0-9]g) ;;
    *[0-9]) size=${size}b ;;
    *) echo "SIZE must be a number with an optional b/k/m/g suffix: $1" >&2; exit 2 ;;
esac
if [ -e "$out" ]; then
    echo "$out exists; refusing to overwrite it" >&2
    exit 1
fi

mkfile -n "$size" "$out"
if [ $(( $(stat -f %z "$out") % 4096 )) -ne 0 ]; then
    echo "$out: size is not a multiple of 4096" >&2
    rm -f "$out"
    exit 1
fi

dev=$(hdiutil attach -imagekey diskimage-class=CRawDiskImage -nomount "$out" 2>/dev/null | awk '$1 ~ /^\/dev\/disk/ {print $1; exit}')
if [ -z "$dev" ]; then
    echo "hdiutil attach of $out failed" >&2
    exit 1
fi
cleanup() { hdiutil detach "$dev" >/dev/null 2>&1 || hdiutil detach -force "$dev" >/dev/null 2>&1 || true; }
trap cleanup EXIT

newfs_apfs -C "$dev" >/dev/null

# The synthesized container disk whose physical store is $dev.
container=$(diskutil apfs list -plist | python3 -I -c '
import plistlib, sys
store = sys.argv[1].rsplit("/", 1)[-1]
for c in plistlib.loads(sys.stdin.buffer.read())["Containers"]:
    if any(s.get("DeviceIdentifier") == store for s in c.get("PhysicalStores", [])):
        print(c["ContainerReference"]); break
' "$dev")
if [ -z "$container" ]; then
    echo "no APFS container appeared on $dev" >&2
    exit 1
fi

diskutil apfs addVolume "$container" "$personality" "$volname" ${role[@]+"${role[@]}"} -nomount >/dev/null

diskutil apfs list -plist "$container" | python3 -I -c '
import plistlib, subprocess, sys
c = plistlib.loads(sys.stdin.buffer.read())["Containers"][0]
print("container_uuid", c["APFSContainerUUID"])
for v in c["Volumes"]:
    info = plistlib.loads(subprocess.run(["diskutil", "info", "-plist", v["DeviceIdentifier"]],
                                         capture_output=True, check=True).stdout)
    print("volume_uuid", v["APFSVolumeUUID"], "name", repr(v["Name"]), "roles", ",".join(v.get("Roles", [])) or "-",
          "personality", repr(info.get("FilesystemUserVisibleName", "?")))
'
trap - EXIT
cleanup
echo "image $out ($(stat -f %z "$out") bytes, $(du -k "$out" | cut -f1) KiB allocated)"
