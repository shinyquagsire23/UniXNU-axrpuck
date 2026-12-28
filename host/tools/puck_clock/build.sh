#!/bin/sh
# Builds out/Clock.app, which checks the puck's timers and sound clock: ./puck.sh install tools/puck_clock/out/Clock.app, then
# ./puck.sh open org.unixnu.puck.clock. The results are in its window and, as "puck_clock:" lines, in the USB log.
set -eu
cd "$(dirname "$0")"
A=out/Clock.app
rm -rf $A; mkdir -p $A; cp app/Info.plist $A/
xcrun --sdk xros swiftc -target arm64-apple-xros26.0 -O -parse-as-library -warnings-as-errors -module-name Clock app/main.swift -o $A/puck_clock
echo "built $A"
