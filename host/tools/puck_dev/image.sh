#!/bin/zsh
# image.sh NAME [--kernel-arg A=B ...]: packs the kernel as it is, the GPU library and our programs into tmp/NAME.img. Does not touch the
# default image (tools/puck_uefi/out/axrpuck-xnu74.img) and boots nothing. Logs: tmp/dev/{plugin,tests,image}.log
# The kernel's command line is full (1000 bytes): for one more argument leave out others with DROP="bt wifi wcn-allow".
# Builds NativeMetal, but neither the kernel nor glassesd, the installer or arkitd: build those first when they changed.
# Without visionOS's system volume the clock's table comes from the last image.
# The image holds the puck's own firmware and GPL-2.0 code: it stays on this Mac.
cd ${0:A:h:h:h} || exit 1; N=$1; [[ $N = <->* || $N = [a-z]* ]] || { sed -n 2,4p $0; exit 1; }; shift
O=tools/puck_uefi/out/axrpuck-xnu74.img; G=$PWD/ports/UniXNU/out/axrpuck/gpu-userspace; mkdir -p tmp/dev
[ -d /Volumes/EclipseB24N124.N301OS ] || [ -f tmp/dev/addon-clock.bin ] || { echo "the visionOS system volume is not mounted (see GETTING_STARTED.md)"; exit 1; }
pgrep -f 'unixnu build kernel' >/dev/null && { echo "a kernel build is running"; exit 1; }
cp $O tmp/dev/default.img && cmp $O tmp/dev/default.img || exit 1      # the packer writes to the default's place
trap 'cp tmp/dev/default.img '$O EXIT; trap 'exit 1' INT TERM
NM_JOBS=6 NM_PLUGIN_CLASS=NMV2PluginDevice zsh ports/NativeMetal/tools/build_visionos_draft.sh $G/.cache/mesa-work \
  $G/build/mesa-tu-ios27 /opt/homebrew/opt/llvm@23 $PWD/tmp/nativemetal/obj/visionos > tmp/dev/plugin.log 2>&1 || { echo "GPU library failed: tmp/dev/plugin.log"; exit 1; }
NM_LIST=visionos.txt tools/puck_nativemetal/build.sh > tmp/dev/tests.log 2>&1 || { echo "GPU list failed: tmp/dev/tests.log"; exit 1; }
[ -z "$BBENV" ] || sed -i '' "s/^backboardd.*/& $BBENV/" tools/puck_nativemetal/out/bundle/nativemetal.txt     # settings for backboardd's driver
for x in ${=NMENV}; do sed -i '' "s/^${x%%:*}.*/& ${x#*:}/" tools/puck_nativemetal/out/bundle/nativemetal.txt; done       # the same for others: NMENV="royad:A=1 replayd:A=1"
a=(aks=1 aks-sls=3 niobe-top=8 slam=1 cf=2 niobe-memlimit-extra=128 aud=1 dpaud=1 usbh=1 bt=5 wifi=6 wcn-allow=3 apps=1 vpu=77)
k=(); for x in $a; do [[ " $DROP " = *" ${x%%=*} "* ]] || k+=(--kernel-arg $x); done     # DROP="wifi bt": without these, to make room
NM=1 AUDIO=1 ARKIT=1 APPS=1 WIFI=1 VIDEOFW=$PWD/tmp/iris/fw-stage BTDIR=$PWD/tmp/wifi-bt/build-bt/stage RADIOFW=$PWD/tmp/wifi-bt/fw-stage/out \
  NMDROP="libvulkan_freedreno.dylib NativeAdrenoMetal" zsh tools/puck_dev/package.sh $N $k "$@" > tmp/dev/image.log 2>&1 \
  || { echo "packing failed: tmp/dev/image.log, /tmp/xnu-build-xnu74.log"; tail -3 tmp/dev/image.log | cut -c1-200; exit 1; }
cp $O tmp/$N.img && echo "tmp/$N.img"
