#!/bin/sh
# Test the package format, then build OUT/tools (the installer, and installd with the hook) and OUT/bundle (the hook) for visionOS, and
# OUT/cdhashes.txt. The add-on carries both (the bring-up repository's package.sh). installd is made from Apple's: never commit OUT.
#   build.sh [OS_ROOT] [OUT]      OS_ROOT "-": keeps OUT's installd (it changes only with visionOS)
set -eu
cd "$(dirname "$0")"
OS=${1:-/Volumes/EclipseB24N124.N301OS}; OUT=${2:-out}
[ "$OS" = - ] || rm -rf "$OUT/tools"; rm -rf "$OUT/bundle"; mkdir -p "$OUT/tools" "$OUT/bundle"
clang -std=gnu11 -O1 -fsanitize=address,undefined -Wall -Wextra -Werror tests/package_test.c -o "$OUT/package_test"
python3 -B tests/install_test.py "$OUT/package_test"
python3 -B tests/keys_test.py
HOME_DIR=/System/Library/Extensions/NativeAdrenoMetal.bundle; LIB=libpuckapps.dylib
xcrun --sdk xros clang -target arm64e-apple-xros27.0 -Os -Wall -Wextra -Werror -dynamiclib -install_name $HOME_DIR/$LIB -lobjc \
  -Wl,-not_for_dyld_shared_cache -o "$OUT/bundle/$LIB" installhook.c
codesign --force --sign - --pagesize 4096 --identifier com.unixnu.puck.appshook "$OUT/bundle/$LIB"
xcrun --sdk xros clang -target arm64-apple-xros27.0 -O2 -fobjc-arc -Wall -Wextra -Werror installer.m -framework Foundation -o "$OUT/tools/puck_apps"
codesign --force --sign - --pagesize 4096 --identifier com.unixnu.puck.apps --entitlements installer.entitlements "$OUT/tools/puck_apps"
: > "$OUT/cdhashes.txt"
for f in "$OUT/bundle/$LIB" "$OUT/tools/puck_apps"; do codesign -dvvv "$f" 2>&1 | sed -n 's/^CDHash=//p' >> "$OUT/cdhashes.txt"; done
if [ "$OS" = - ]; then codesign -dvvv "$OUT/tools/installd" 2>&1 | sed -n 's/^CDHash=//p' >> "$OUT/cdhashes.txt"
else python3 -B ../../scripts/inject-dylib.py "$OS/usr/libexec/installd" "$OUT/tools/installd" $HOME_DIR/$LIB >> "$OUT/cdhashes.txt"; fi
[ "$(wc -l < "$OUT/cdhashes.txt")" -eq 3 ]
for f in "$OUT"/tools/* "$OUT"/bundle/*; do codesign --verify "$f"; done
echo "built $(ls "$OUT/tools" | tr '\n' ' ')cdhashes $(tr '\n' ' ' < "$OUT/cdhashes.txt")"
