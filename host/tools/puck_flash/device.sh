#!/system/bin/sh
# Runs ON the puck as root. Writes /data/local/tmp/puck_flash.img into ONE allowlisted partition.
# Refuses anything else. Checks the GPT of the parent LUN is byte-identical before and after.
set -u
P="$1"; WANT_SHA="$2"; MODE="${3:-check}"; IMG=/data/local/tmp/puck_flash.img
die() { echo "REFUSED: $*"; exit 1; }
SLOT=$(getprop ro.boot.slot_suffix)
case "$P" in
  testparti) ;;
  rawdump) # only XBL's opt-in crash dump writes rawdump; refuse if that path is armed
    [ "$(getprop persist.vendor.sys.rawdump_copy)" != 1 ] || die "persist.vendor.sys.rawdump_copy=1 (XBL may dump into rawdump)"
    [ "$(cat /sys/kernel/dload/emmc_dload 2>/dev/null)" = 0 ] || die "emmc_dload is armed";;
  recovery_a|recovery_b) [ "$P" = "recovery$SLOT" ] || die "$P is not the active slot's recovery (active $SLOT)";;
  *) die "partition '$P' is not on the allowlist (recovery$SLOT, testparti, rawdump)";;
esac
LINK=/dev/block/by-name/$P; [ -L "$LINK" ] || die "no $LINK"
DEV=$(readlink -f "$LINK"); N=${DEV##*/}; SYS=/sys/class/block/$N
grep -qx DEVTYPE=partition $SYS/uevent || die "$DEV is not a partition node"
grep -qx "PARTNAME=$P" $SYS/uevent || die "$DEV PARTNAME mismatch"
DISK=$(basename "$(dirname "$(readlink -f $SYS)")"); [ -b /dev/block/$DISK ] || die "no parent disk"
case "$N" in "$DISK"[0-9]*) ;; *) die "$N not a child of $DISK";; esac
PSIZE=$(blockdev --getsize64 "$DEV"); ISIZE=$(stat -c %s $IMG)
# mksh arithmetic is 32-bit: do size math in awk (doubles, exact to 2^53)
awk -v i="$ISIZE" -v p="$PSIZE" 'BEGIN{exit !(i>0 && i<=p)}' || die "image $ISIZE B does not fit partition $PSIZE B"
GOT=$(sha256sum $IMG | cut -d' ' -f1); [ "$GOT" = "$WANT_SHA" ] || die "pushed image sha mismatch"
BS=$(cat /sys/block/$DISK/queue/logical_block_size); DSZ=$(blockdev --getsize64 /dev/block/$DISK)
gpt() { { dd if=/dev/block/$DISK bs=$BS count=6 2>/dev/null; dd if=/dev/block/$DISK bs=$BS skip=$(awk -v d="$DSZ" -v b="$BS" 'BEGIN{printf "%d", d/b-5}') count=5 2>/dev/null; } | sha256sum | cut -d' ' -f1; }
G0=$(gpt)
echo "target $P -> $DEV (disk $DISK, part $PSIZE B), image $ISIZE B, GPT $G0"
[ "$MODE" = write ] || { echo "dry run OK (pass 'write' to flash)"; exit 0; }
dd if=$IMG of="$DEV" bs=4096 conv=fsync 2>/dev/null || die "dd failed"
sync; echo 3 > /proc/sys/vm/drop_caches
V=$(head -c "$ISIZE" "$DEV" | sha256sum | cut -d' ' -f1)
G1=$(gpt)
[ "$V" = "$WANT_SHA" ] && echo "verify OK" || echo "VERIFY FAILED: $V"
[ "$G0" = "$G1" ] && echo "GPT unchanged" || echo "GPT CHANGED: $G1 (STOP, do not reboot)"
rm -f $IMG
