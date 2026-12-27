#!/bin/sh
# Build PuckLogConsole for visionOS as out/DumpPanic (ad hoc, 4 KiB code pages for the puck's 4K-page kernel) and out/cdhash.txt
# (for scripts/make-ram-trust.py --cdhash). seed.sh puts it on the Data volume.
set -eu
cd "$(dirname "$0")"
mkdir -p out
SDK=$(xcrun --sdk xros --show-sdk-path)
xcrun clang++ -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=c++17 -x objective-c++ -fobjc-arc \
  PuckLogConsole.mm -framework Foundation -o out/DumpPanic
cat > out/entitlements.plist <<'PL'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>com.apple.private.security.no-container</key><true/>
<key>com.apple.private.logging.admin</key><true/>
<key>com.apple.private.logging.diagnostic</key><true/>
<key>com.apple.private.logging.stream</key><true/>
<key>com.apple.logging.local-store</key><true/>
</dict></plist>
PL
codesign --force --sign - --pagesize 4096 --identifier com.unixnu.puck.logconsole --entitlements out/entitlements.plist out/DumpPanic
codesign --verify --strict out/DumpPanic
INFO=$(codesign --display --verbose=4 out/DumpPanic 2>&1)
echo "$INFO" | grep -q '^Page size=4096$' || { echo "signature does not use 4 KiB pages" >&2; exit 1; }
echo "$INFO" | sed -n 's/^CDHash=//p' > out/cdhash.txt
echo "built out/DumpPanic cdhash $(cat out/cdhash.txt)"
