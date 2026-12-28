#!/bin/bash
# Guarded writer: the ONLY sanctioned way to write puck storage.
# usage: puck_flash.sh <recovery_b|testparti|rawdump> <image> [write]   (default is a dry run)
set -euo pipefail
P=$1; IMG=$2; MODE=${3:-check}; SER=${PUCK_SERIAL:-$(cat "$(dirname "$0")/../../.puck-serial")}; : "${SER:?no serial number: PUCK_SERIAL or .puck-serial}"
here=$(cd "$(dirname "$0")" && pwd)
SHA=$(shasum -a 256 "$IMG" | cut -d' ' -f1)
adb -s "$SER" push "$here/device.sh" /data/local/tmp/puck_flash_dev.sh >/dev/null
adb -s "$SER" push "$IMG" /data/local/tmp/puck_flash.img >/dev/null
adb -s "$SER" shell "su -c 'sh /data/local/tmp/puck_flash_dev.sh $P $SHA $MODE'"
