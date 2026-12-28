#!/bin/sh
# Boot a packed UniXNU image on the puck in RAM and capture the USB console with the control socket.
#   xnu_run.sh IMAGE NAME [SECONDS]   -> tmp/qud-NAME/xnu-usb.log, socket tmp/qud-NAME/usb-control.sock
#   xnu_run.sh --reset NAME           -> REBOOT over the control channel (PSCI reset; ABL boots Android)
# The puck may start in Android (adb) or fastboot. Nothing is flashed.
set -eu
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
QUD=$ROOT/ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/scripts
SERIAL=${PUCK_SERIAL:-$(cat "$(dirname "$0")/../../.puck-serial")}; : "${SERIAL:?no serial number: PUCK_SERIAL or .puck-serial}"
if [ "${1:-}" = --reset ]; then
  python3 -B "$QUD/xnu_usb_control.py" --socket "$ROOT/tmp/qud-$2/usb-control.sock" reboot
  exit
fi
IMAGE=$1 NAME=$2 SECONDS_=${3:-900}
OUT=$ROOT/tmp/qud-$NAME
rm -rf "$OUT"
python3 -B "$QUD/collect-xnu-usb.py" --serial QcomXnuUsbDebug --output "$OUT" --wait 300 --seconds "$SECONDS_" \
  --no-marker --control-socket > "$OUT.collector.txt" 2>&1 &
if ! fastboot devices | grep -q "$SERIAL"; then
  adb -s "$SERIAL" reboot bootloader
  i=0; until fastboot devices | grep -q "$SERIAL"; do i=$((i+1)); [ $i -gt 30 ] && { echo "no fastboot" >&2; exit 1; }; sleep 1; done
fi
fastboot -s "$SERIAL" boot "$IMAGE"
echo "booted $IMAGE at $(date +%T); log $OUT/xnu-usb.log; reset: $0 --reset $NAME"
