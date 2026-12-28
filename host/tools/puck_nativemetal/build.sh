#!/bin/sh
# build.sh: the GPU driver tests for the puck, from ports/NativeMetal (build its plugin first:
# tools/build_visionos_draft.sh there). Makes out/tools and out/cdhashes.txt. tmp/scripts/package.sh takes them with NMTEST=1: the tests then
# run at every start, in place of the glasses' service. Everything is arm64e like the plugin, built for iOS and marked as visionOS.
set -eu
cd "$(dirname "$0")"
NM=../../tmp/nativemetal; BUILT=${NM_BUILT:-$NM/obj/visionos}
rm -rf out/tools out/bundle; mkdir -p out/mac out/tools out/bundle
clang++ -std=c++17 -fobjc-arc -O1 -Wall -Wextra -Werror mkmetallib.mm -framework Foundation -o out/mac/mkmetallib
MAC="-std=c++20 -fobjc-arc -fobjc-arc-exceptions -O2 -Wall -Wextra -Werror"
clang++ $MAC steps.mm -framework Foundation -framework Metal -framework IOKit -o out/mac/nm-steps
out/mac/mkmetallib steps.metal out/mac/steps.metallib
out/mac/nm-steps > out/mac/steps.log || { cat out/mac/steps.log; exit 1; }   # the Mac's own GPU must pass
tail -1 out/mac/steps.log
sed -n '/kShaderSource = R"MSL(/,/)MSL"/p' ../../ports/NativeMetal/tools/nm-gpubench/nm_gpubench.mm | sed '1d;$d' > out/mac/gpubench.metal
out/mac/mkmetallib out/mac/gpubench.metal out/mac/gpubench.metallib
SDK=$(xcrun --sdk iphoneos --show-sdk-path); N=../../ports/NativeMetal
IOS="xcrun clang++ -target arm64e-apple-ios27.0 -isysroot $SDK"
rm -rf out/ios; mkdir -p out/ios
$IOS $MAC -Dmain=steps_main -c steps.mm -o out/ios/steps.o &
$IOS $MAC -Dmain=gpubench_main -c $N/tools/nm-gpubench/nm_gpubench.mm -o out/ios/gpubench.o &
$IOS $MAC -DNM_PM4_GEN8=1 -Dmain=first_submit_main -I$N/schema/include -I$N/cpp/pm4-a740/include -I$N/objc/NativeAdrenoMetalV2 \
  -c -x objective-c++ $N/tools/nm-first-submit/first_submit.cpp -o out/ios/first.o &
$IOS $MAC -c lab.mm -o out/ios/lab.o &
wait
# mtmergeprops: launchd's name for the glasses' service, whose place the tests take.
$IOS out/ios/*.o $BUILT/obj/ffi.o $BUILT/obj/pm4_*.o -Wl,-dead_strip -framework Foundation -framework Metal -framework IOKit -o out/tools/mtmergeprops
cp $BUILT/NativeAdrenoMetalV2 out/bundle/   # beside the present driver, which hands it the processes of nativemetal.txt
cp "${NM_LIST:-nativemetal.txt}" out/bundle/nativemetal.txt   # NM_LIST: another list, in this directory
cp out/tools/mtmergeprops out/ios/nm-lab.full; cp out/bundle/NativeAdrenoMetalV2 out/ios/NativeAdrenoMetalV2.full   # with symbols, for crash places
xcrun strip -S -x out/tools/mtmergeprops out/bundle/NativeAdrenoMetalV2 2>/dev/null
cp out/mac/steps.metallib out/mac/gpubench.metallib out/tools/
cat > out/entitlements.plist <<'PL'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>com.apple.private.security.no-container</key><true/>
<key>com.apple.security.iokit-user-client-class</key><array><string>AGXDeviceUserClient</string><string>IOSurfaceRootUserClient</string></array>
</dict></plist>
PL
: > out/cdhashes.txt
for f in tools/mtmergeprops bundle/NativeAdrenoMetalV2; do
  xcrun vtool -set-build-version visionos 27.0 27.2 -replace -output out/$f out/$f 2>/dev/null
  E="--entitlements out/entitlements.plist"; [ $f != bundle/NativeAdrenoMetalV2 ] || E=
  codesign --force --sign - --pagesize 4096 --identifier org.nativemetal.$(basename $f) $E out/$f 2>/dev/null
  codesign --verify --strict out/$f
  codesign --display --verbose=4 out/$f 2>&1 | sed -n 's/^CDHash=//p' >> out/cdhashes.txt
done
ls -l out/tools out/bundle | awk 'NR>1{print $5, $9}'
