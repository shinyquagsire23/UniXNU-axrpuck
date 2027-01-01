#!/bin/zsh
# kernel.sh: builds the puck's kernel, with the radio and video drivers. From a minute to well over ten, by what changed: run it in the background. Log: tmp/dev/kernel.log
# The result contains GPL-2.0 code (Wi-Fi, Bluetooth, video): it stays on this Mac. Never at the same time as image.sh.
W=${0:A:h:h:h}; mkdir -p $W/tmp/dev; L=$W/tmp/dev/kernel.log; cd $W/ports/UniXNU || exit 1
# The build reads a saved copy of configs/axrpuck_defconfig: without this a change there does nothing (the first v682).
./unixnu defconfig axrpuck_defconfig -D ../UniXNU-axrpuck > $L 2>&1 || { tail -5 $L; exit 1; }
PYTHONPATH=$W/tools/puck_dev/github-cache AXRPUCK_ATH12K=$W/tmp/wifi-bt/src/Ath12kWifi AXRPUCK_QCABT=$W/tmp/wifi-bt/src/QcaBluetooth \
  AXRPUCK_IONETWORKING=$W/tmp/wifi-bt/ref/IONetworkingFamily-188 AXRPUCK_IRIS=$W/ports/QcomIris AXRPUCK_IRIS_ENCODER=1 \
  nice ./unixnu build kernel -D ../UniXNU-axrpuck >> $L 2>&1; r=$?
LC_ALL=C /usr/bin/grep -an 'warning:\|error:' $L | head; echo "kernel exit $r"
[ $r = 0 ] && python3 -I $W/tools/puck_dev/checkkernel.py || exit 1
python3 $W/ports/UniXNU-axrpuck/scripts/check-loader.py $W/ports/UniXNU/out/axrpuck/visionos-27.2.1-24N124/axrpuck/kernel/kernel.macho
