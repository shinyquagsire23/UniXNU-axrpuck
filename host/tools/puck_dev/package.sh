#!/bin/zsh
# package.sh VERSION [extra kernel args...]: trust cache vVERSION + GPU addon from the built xros plugin, then the xnu74 image. Called by image.sh.
set -e -o pipefail
V=$1; shift
W=${0:A:h:h:h}; U=$W/ports/UniXNU; S=$W/ports/UniXNU-axrpuck/scripts
B=$U/out/axrpuck/gpu-userspace/build/adreno-metal-plugin27-xros/NativeAdrenoMetal.bundle
TC=$(codesign -dvvv $B 2>&1 | sed -n 's/^CDHash=//p'); BC=$(codesign -dvvv $B/libvulkan_freedreno.dylib 2>&1 | sed -n 's/^CDHash=//p')
AUDIO_TRUST=
# The tools' overlay: the glasses' service and log program, and the stereo library with the two programs that load it (NOXR=1: without).
TOOLS=$W/tmp/tools-overlay; rm -rf $TOOLS; mkdir -p $TOOLS/tools
SETS=($W/ports/UniXNU-axrpuck/userspace/glassesd/out); [ -n "$NOXR" ] || SETS+=($U/out/axrpuck/xr)
[ -z "$APPS" ] || SETS+=($W/ports/UniXNU-axrpuck/userspace/apps/out)   # APPS=1: the app installer (userspace/apps; boot argument apps=1)
[ -z "$ARKIT" ] || SETS+=($W/ports/UniXNU-axrpuck/userspace/arkit/out)   # ARKIT=1: hand skeletons for apps (userspace/arkit)
[ -z "$NMTEST" ] || SETS+=($W/tools/puck_nativemetal/out)   # NMTEST=1: the NativeMetal tests (boot-arg nm-test=1)
[ -z "$WIFI" ] || SETS+=($W/tmp/wifi-bt/build-settings/supplicant)   # WIFI=1: the Wi-Fi supplicant (build-wifi-supplicant.sh; wifi=6, with RADIOFW)
# NM=1: NativeMetal and its list (NM_LIST, tools/puck_nativemetal/build.sh) without the tests, so the glasses' service stays.
for d in $SETS; do cp -p $d/tools/* $TOOLS/tools/; cat $d/cdhashes.txt >> $TOOLS/cdhashes.txt; done
[ -z "$NM" ] || tail -1 $W/tools/puck_nativemetal/out/cdhashes.txt >> $TOOLS/cdhashes.txt
TOOLS_TRUST=$(sed 's/^/--cdhash /' $TOOLS/cdhashes.txt | tr '\n' ' ')
[ -n "$AUDIO" ] && AUDIO_TRUST=$(python3 -I -c "import json;print(' '.join('--cdhash '+v for v in json.load(open('$U/out/axrpuck/audio/trust.json')).values()))")
# BTDIR=DIR: build-axrpuck-bluetooth.py's OUTDIR, for the kernel argument bt=5 (needs RADIOFW too). Apple data: stays on this Mac.
BT_TRUST=
[ -z "$BTDIR" ] || BT_TRUST=$(python3 -I -c "import json,sys;print(' '.join('--cdhash '+v for v in json.load(open(sys.argv[1])).values()))" $BTDIR/trust.json)
# royad with more patience for a screenshot's first picture (build-axrpuck-royad.py).
ROYAD=$U/out/axrpuck/royad
ROYAD_TRUST="--cdhash $(python3 -I -c "import json,sys;print(json.load(open(sys.argv[1]))['royad'])" $ROYAD/trust.json)"
cd $U/out/ipsw/24N124
python3 $S/make-ram-trust.py --cdhash 0acff0f63453dc3007560bf356e4bd5478bf8f50 --cdhash 0b04bf6a563de8dd0cc12baf2ccd90596519a56d \
  --cdhash $TC --cdhash $BC ${=AUDIO_TRUST} ${=TOOLS_TRUST} ${=BT_TRUST} ${=ROYAD_TRUST} 141-17569-169.dmg.aea.trustcache os-tools-gpu-trust-v$V.bundle | tail -1
cd $U; T2=out/axrpuck/gpu-userspace/build
python3 $S/replace-addon-entries.py $T2/gpuaddon-xros-publish-n4k-adsp.bin $T2/gpuaddon-xros-publish-n4k-adsp-mtl.bin \
  addons/NativeAdrenoMetal.bundle/ $T2/adreno-metal-plugin27-xros/NativeAdrenoMetal.bundle | tail -1 | cut -c1-80
ADDON=gpuaddon-xros-publish-n4k-adsp-mtl.bin
if [ -n "$AUDIO" ]; then
  python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-publish-n4k-adsp-mtl-aud.bin audio out/axrpuck/audio/audio | tail -1
  ADDON=gpuaddon-xros-publish-n4k-adsp-mtl-aud.bin
fi
if [ -n "$NMTEST$NM" ]; then   # room: files that the Data volume has already, from an earlier boot (NMDROP, names in the bundle)
  for f in ${=NMDROP:-libvulkan_freedreno.dylib}; do
    python3 -I $W/tools/puck_nativemetal/drop-entry.py $T2/$ADDON $T2/gpuaddon-xros-nmdrop-$f.bin addons/NativeAdrenoMetal.bundle/$f; ADDON=gpuaddon-xros-nmdrop-$f.bin
  done
  python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-nmtest.bin addons/NativeAdrenoMetal.bundle $W/tools/puck_nativemetal/out/bundle --keep | tail -1
  ADDON=gpuaddon-xros-nmtest.bin
fi
python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-tools.bin tools $TOOLS/tools | tail -1
ADDON=gpuaddon-xros-tools.bin
# Apple's libraries take the clock to run at 24 MHz; the puck's runs at 19.2 MHz.
CACHE=/Volumes/EclipseB24N124.N301OS/System/Library/Caches/com.apple.dyld; [ -d $CACHE ] || CACHE="--earlier $W/tmp/dev/addon-clock.bin"
python3 $S/add-clock-fixups.py $T2/$ADDON $T2/gpuaddon-xros-clock.bin ${=CACHE} | tail -1 || exit 1
[ $pipestatus[1] = 0 ] || exit 1; ADDON=gpuaddon-xros-clock.bin; cp $T2/$ADDON $W/tmp/dev/addon-clock.bin
python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-royad.bin royad $ROYAD/royad | tail -1; ADDON=gpuaddon-xros-royad.bin
if [ -z "$NOXR" ]; then
  python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-xr.bin addons/NativeAdrenoMetal.bundle out/axrpuck/xr/bundle --keep | tail -1
  ADDON=gpuaddon-xros-xr.bin
fi
if [ -n "$APPS" ]; then
  python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-apps.bin addons/NativeAdrenoMetal.bundle $W/ports/UniXNU-axrpuck/userspace/apps/out/bundle --keep | tail -1
  ADDON=gpuaddon-xros-apps.bin
fi
if [ -n "$RADIOFW" ]; then   # the puck's own radio firmware (stage-wireless-firmware.py's OUT); such an image stays on this Mac
  for d in wlan bt; do python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-radio-$d.bin fw/$d $RADIOFW/$d | tail -1; ADDON=gpuaddon-xros-radio-$d.bin; done
fi
if [ -n "$VIDEOFW" ]; then   # the puck's own video firmware (stage-video-firmware.py's OUT); such an image stays on this Mac
  python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-video.bin fw $VIDEOFW --keep | tail -1; ADDON=gpuaddon-xros-video.bin
fi
if [ -n "$BTDIR" ]; then
  python3 $S/add-addon-dir.py $T2/$ADDON $T2/gpuaddon-xros-bluetooth.bin bluetooth $BTDIR/bluetooth | tail -1; ADDON=gpuaddon-xros-bluetooth.bin
fi
cd $W
SKIP_KERNEL=1 tools/puck_uefi/build_xnu.sh xnu74 --trust-cache out/ipsw/24N124/os-tools-gpu-trust-v$V.bundle \
  --gpu-addon out/axrpuck/gpu-userspace/build/$ADDON ${=$(cat tmp/xnu74-dp4m-args.txt)} "$@" | tail -1
