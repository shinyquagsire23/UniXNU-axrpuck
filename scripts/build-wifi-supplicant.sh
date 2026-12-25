#!/bin/sh
# Build the Wi-Fi supplicant for visionOS: OUT/tools/{wifiFirmwareLoader,unixnu-wifi.conf} and OUT/cdhashes.txt, the form in which the add-on
# takes programs (its tools directory lies over /usr/libexec, niobe-tools-addon.patch; launchd job: userspace/wifi_supplicant_main.c).
# The module checkout (Ath12kWifi, with its fetched sources) is copied to OUT/module first and stays as it is.
# usage: build-wifi-supplicant.sh ATH12KWIFI OUT
set -eu
HERE=$(cd "$(dirname "$0")/.." && pwd)
MODULE=$(cd "$1" && pwd); mkdir -p "$2"; OUT=$(cd "$2" && pwd)
SDK=$(xcrun --sdk xros --show-sdk-path); CC=$(xcrun --sdk xros --find clang)
TARGET="-target arm64-apple-xros27.0 -isysroot $SDK"
rm -rf "$OUT/module" "$OUT/tools" "$OUT/obj"; mkdir -p "$OUT/tools" "$OUT/obj"
cp -Rc "$MODULE" "$OUT/module"
# 64 channels in a scan request instead of 32, as the kernel side (axrpuck_wireless.py scan_limit).
sed -i '' 's|bytes / 4 <= 32 |bytes / 4 <= 64 |' "$OUT/module/userspace/nw_supplicant_frontend.c"
grep -q 'bytes / 4 <= 64 ' "$OUT/module/userspace/nw_supplicant_frontend.c"
rm -rf "$OUT/module/out/wpa-src"; mkdir -p "$OUT/module/out"
python3 "$OUT/module/tools/prepare-supplicant.py"
SRC=$OUT/module/out/wpa-src/wpa_supplicant
# The supplicant's own main gets another name; the first process is ours.
sed -i '' 's/^int main(int argc, char \*argv\[\])$/int wpa_supplicant_main(int argc, char *argv[])/' "$SRC/main.c"
grep -q '^int wpa_supplicant_main(' "$SRC/main.c"
$CC $TARGET -O2 -Wall -Wextra -Werror -std=gnu11 -c "$HERE/userspace/wifi_supplicant_main.c" -o "$OUT/obj/first.o"
if ! make -C "$SRC" -j4 wpa_supplicant V=1 CC="$CC" BUILDDIR="$OUT/obj" \
    EXTRA_CFLAGS="-O2 -Wall -Werror=implicit-function-declaration -I$OUT/module/include -I$OUT/module/userspace -I$SRC $TARGET" \
    LDFLAGS="$TARGET $OUT/obj/first.o -Wl,-dead_strip" > "$OUT/build.log" 2>&1; then
  grep -E 'error|Error' "$OUT/build.log" | head -20; exit 1
fi
install -m 755 "$SRC/wpa_supplicant" "$OUT/tools/wifiFirmwareLoader"
printf '# Networks arrive from the native Wi-Fi control channel.\nap_scan=1\n' > "$OUT/tools/unixnu-wifi.conf"
cat > "$OUT/entitlements.plist" <<'PL'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict><key>com.apple.private.security.no-container</key><true/></dict></plist>
PL
strip -x "$OUT/tools/wifiFirmwareLoader"
codesign --force --sign - --pagesize 4096 --identifier org.unixnu.wifi.supplicant --entitlements "$OUT/entitlements.plist" "$OUT/tools/wifiFirmwareLoader"
codesign --verify --strict "$OUT/tools/wifiFirmwareLoader"
INFO=$(codesign --display --verbose=4 "$OUT/tools/wifiFirmwareLoader" 2>&1)
echo "$INFO" | grep -q '^Page size=4096$' || { echo "signature does not use 4 KiB pages" >&2; exit 1; }
echo "$INFO" | sed -n 's/^CDHash=//p' > "$OUT/cdhashes.txt"
echo "built $OUT/tools/wifiFirmwareLoader, CDHash $(cat "$OUT/cdhashes.txt")"
