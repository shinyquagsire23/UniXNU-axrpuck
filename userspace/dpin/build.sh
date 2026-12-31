#!/bin/sh
# Builds out/Display.app: ./puck.sh install …/userspace/dpin/out/Display.app, then ./puck.sh open org.unixnu.puck.dpin.
# MKMETALLIB: a program that compiles IN.metal to OUT.metallib, as for xr/make-move-lib.sh.
set -eu
cd "$(dirname "$0")"
MK=${MKMETALLIB:-../../../../tools/puck_nativemetal/out/mac/mkmetallib}
A=out/Display.app; F=
[ "${1:-}" != cycle ] || { A=out/cycle/Display.app; F="-D CYCLE"; }       # for looking at every shape without a hand
[ "${1:-}" != listen ] || { A=out/listen/Display.app; F="-D LISTEN"; }    # the microphone is on from the start, for measuring its delay
rm -rf $A; mkdir -p $A; cp app/Info.plist $A/
"$MK" app/unpack.metal $A/unpack.metallib
xcrun --sdk xros swiftc -target arm64-apple-xros26.0 -O -parse-as-library -warnings-as-errors $F -module-name Display \
  -import-objc-header app/bridge.h app/main.swift app/remote.swift app/console.swift app/shape.swift app/picture.swift app/sound.swift app/mic.swift -o $A/puck_dpin
codesign -f -s - --entitlements app/dpin.entitlements $A 2>/dev/null
echo "built $A"
