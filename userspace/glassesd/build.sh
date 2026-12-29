#!/bin/sh
# Test the wire format on the Mac, then build out/tools (glassesd as mtmergeprops and the log forwarder as DumpPanic: launchd's names) and
# out/cdhashes.txt. The add-on carries out/tools as "tools" and niobe-tools-addon.patch puts it over /usr/libexec.
set -eu
cd "$(dirname "$0")"
rm -rf out/tools; mkdir -p out/tools
clang++ -std=c++17 -O1 -g -fsanitize=address,undefined -Wall -Wextra -Werror tests/wire_test.cpp -o out/wire_test
out/wire_test
clang -std=gnu11 -O1 -fsanitize=address,undefined -Wall -Wextra -Werror tests/align_test.c -o out/align_test
out/align_test
clang -std=gnu11 -O1 -fsanitize=address,undefined -Wall -Wextra -Werror tests/still_test.c -o out/still_test
out/still_test
clang -std=gnu11 -O1 -fsanitize=address,undefined -Wall -Wextra -Werror tests/slamrec_test.c -o out/slamrec_test
out/slamrec_test > out/slamrec.log
python3 slamrec.py out/slamrec.log out/slamrec.bin
clang -std=gnu11 -O1 -fsanitize=address,undefined -Wall -Wextra -Werror tests/handworld_test.c -o out/handworld_test
out/handworld_test
clang++ -std=c++17 -O1 -g -fsanitize=address,undefined -Wall -Wextra -Werror tests/annexb_test.cpp -o out/annexb_test
out/annexb_test
clang++ -std=c++17 -O1 -g -fsanitize=address,undefined -Wall -Wextra -Werror tests/calibration_test.cpp calibration.cpp -o out/calibration_test
out/calibration_test ${CALIBRATION:-}       # a whole file from a pair of glasses, if there is one
SDK=$(xcrun --sdk xros --show-sdk-path)
xcrun clang -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=gnu11 ${AWAY:+-DAWAY} -c headfeed.c -o out/headfeed.o
xcrun clang -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=gnu11 -c camcheck.c -o out/camcheck.o
xcrun clang -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=gnu11 ${BOARD:+-DHANDS_BOARD} -c handfeed.c -o out/handfeed.o
xcrun clang -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=gnu11 -c roompage.c -o out/roompage.o
# The head's place needs the camera tracker (userspace/slam/build.sh xros); without it the head only turns.
SLAM=
if [ -f ../../out/slam/out/xros/libslam.a ]; then
  xcrun clang -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=gnu11 -c slamfeed.c -o out/slamfeed.o
  SLAM="out/slamfeed.o ../../out/slam/out/xros/libslam.a -Wl,-dead_strip"
else echo "no camera tracker: built without 6DoF" >&2; fi
xcrun clang++ -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=c++17 ${SLAM:+-DWITH_SLAM} ${LATE:+-DLATE_SHADERS=1} -x objective-c++ -fobjc-arc glassesd.mm roomfeed.mm \
  -x c++ -fno-objc-arc calibration.cpp -x none out/headfeed.o out/camcheck.o out/handfeed.o out/roompage.o $SLAM \
  -framework Foundation -framework Network -framework Security -framework VideoToolbox -framework CoreMedia -framework CoreVideo -framework IOSurface -o out/tools/mtmergeprops
cat > out/entitlements.plist <<'PL'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>com.apple.private.security.no-container</key><true/>
<key>com.apple.security.network.client</key><true/>
<key>com.apple.private.security.storage.MobileGestaltCache</key><true/>
<key>com.apple.private.system-keychain</key><true/>
<key>com.apple.security.iokit-user-client-class</key><array><string>IOSurfaceRootUserClient</string></array>
<key>keychain-access-groups</key><array><string>org.unixnu.glasses</string></array>
<key>com.apple.security.system-groups</key><array><string>systemgroup.com.apple.mobilegestaltcache</string></array>
</dict></plist>
PL
codesign --force --sign - --pagesize 4096 --identifier com.unixnu.puck.glassesd --entitlements out/entitlements.plist out/tools/mtmergeprops
../logconsole/build.sh
install -m 755 ../logconsole/out/DumpPanic out/tools/DumpPanic
: > out/cdhashes.txt
for f in out/tools/*; do
  codesign --verify --strict "$f"
  INFO=$(codesign --display --verbose=4 "$f" 2>&1)
  echo "$INFO" | grep -q '^Page size=4096$' || { echo "$f: signature does not use 4 KiB pages" >&2; exit 1; }
  echo "$INFO" | sed -n 's/^CDHash=//p' >> out/cdhashes.txt
done
echo "built $(ls out/tools | tr '\n' ' ')cdhashes $(tr '\n' ' ' < out/cdhashes.txt)"
