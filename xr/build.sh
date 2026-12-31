#!/bin/sh
# Test the stereo library on the Mac, build it for visionOS, and make wakeboardd and backboardd load it. OUT/tools (the two programs) is for
# the add-on's "tools", which niobe-tools-addon.patch puts over /usr/libexec; OUT/bundle (the library) goes into the Metal driver's bundle,
# because backboardd's sandbox maps no library from /usr/libexec, and the weak load then fails without a word. OUT/cdhashes.txt has all three.
# The two programs are made from Apple's: never commit OUT.
#   build.sh OS_ROOT OUT      OS_ROOT "-": keeps OUT's two programs (they change only with visionOS) and builds the library
set -eu
OS=$1; [ "$OS" = - ] || rm -rf "$2/tools"; rm -rf "$2/bundle"; mkdir -p "$2/tools" "$2/bundle"; OUT=$(cd "$2" && pwd)
cd "$(dirname "$0")"
xcrun --sdk macosx clang -arch arm64 -O1 -Wall -Wextra -Werror -Wno-unused-parameter -lobjc -o "$OUT/tests" tests/VisionOSXRTests.c
"$OUT/tests"
xcrun --sdk macosx clang -arch arm64 -O2 -Wall -Wextra -Werror -fobjc-arc -framework Foundation -framework Metal -o "$OUT/seat" tests/SeatPicture.m
"$OUT/seat" AxrpuckMove.metal
xcrun --sdk macosx clang -arch arm64 -O2 -Wall -Wextra -Werror -fobjc-arc -framework Foundation -framework Metal -o "$OUT/hands" tests/HandsPicture.m
"$OUT/hands" AxrpuckMove.metal
LIB=libaxrpuckxr.dylib
HOME_DIR=/System/Library/Extensions/NativeAdrenoMetal.bundle
xcrun --sdk xros clang -target arm64e-apple-xros27.0 -Os -Wall -Wextra -Werror -Wno-unused-parameter -dynamiclib \
  -install_name $HOME_DIR/$LIB -lobjc -Wl,-not_for_dyld_shared_cache -o "$OUT/bundle/$LIB" AxrpuckXr.c
codesign --force --sign - --pagesize 4096 --identifier com.unixnu.puck.xr "$OUT/bundle/$LIB"
if otool -L "$OUT/bundle/$LIB" | tail -n +3 | grep -v '/usr/lib/libobjc.A.dylib\|/usr/lib/libSystem.B.dylib'; then
  echo "wakeboardd's link guard allows only libobjc and libSystem" >&2; exit 1
fi
codesign -dvvv "$OUT/bundle/$LIB" 2>&1 | sed -n 's/^CDHash=//p' > "$OUT/cdhashes.txt"
for p in wakeboardd backboardd; do
  if [ "$OS" = - ]; then codesign -dvvv "$OUT/tools/$p" 2>&1 | sed -n 's/^CDHash=//p' >> "$OUT/cdhashes.txt"
  else python3 ../scripts/inject-dylib.py "$OS/usr/libexec/$p" "$OUT/tools/$p" $HOME_DIR/$LIB >> "$OUT/cdhashes.txt"; fi
done
[ "$(wc -l < "$OUT/cdhashes.txt")" -eq 3 ]
for f in "$OUT"/tools/* "$OUT"/bundle/*; do codesign --verify "$f"; done
echo "built $(ls "$OUT/tools" | tr '\n' ' ')cdhashes $(tr '\n' ' ' < "$OUT/cdhashes.txt")"
