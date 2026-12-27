#!/bin/sh
# build.sh [mac|xros|check]...   default: all three. See README.md.
#   mac    library and tests for this Mac             out/slam/build-mac
#   xros   library for visionOS and a program with it  out/slam/out/xros: libslam.a, slam_core.h, slam_link_test
#   check  run the tests (renders 1.2 GB into out/slam/seq the first time)
# BASALT_SRC  Basalt fork with its uncommitted changes (only read)
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
WORK=$HERE/../../out/slam
BASALT_SRC=${BASALT_SRC:-$HOME/workspace/basalt-monado}
JOBS=${JOBS:-6}
mkdir -p "$WORK/dl" "$WORK/out/xros" "$WORK/seq"
WORK=$(cd "$WORK" && pwd -P)

fetch() {  # name url sha256 directory tar|zip
  [ -d "$WORK/dl/$4" ] && return
  [ -f "$WORK/dl/$1" ] || curl -fsSL -o "$WORK/dl/$1" "$2"
  echo "$3  $WORK/dl/$1" | shasum -a 256 -c - >/dev/null || { echo "$1: wrong checksum" >&2; exit 1; }
  mkdir "$WORK/dl/$4"
  if [ "$5" = tar ]; then tar -xzf "$WORK/dl/$1" -C "$WORK/dl/$4" --strip-components 1; else unzip -q "$WORK/dl/$1" -d "$WORK/dl/$4"; fi
}
fetch onetbb-2023.0.0.tar.gz https://github.com/uxlfoundation/oneTBB/archive/refs/tags/v2023.0.0.tar.gz \
  f8767b971ec6aea25dde58ae0f593e94e7aa75a739a86f67967012f69e2199b1 tbb tar
fetch fmt-12.2.1.zip https://github.com/fmtlib/fmt/releases/download/12.2.1/fmt-12.2.1.zip \
  870a49acec5bcdab236aeea834ebd7f0b8548a7d8cea33c996b6873a37f2d50c fmt zip

# A patched copy of the parts of Basalt that are used; unchanged files keep their time, so only the changed ones are rebuilt
rm -rf "$WORK/basalt.new"; mkdir "$WORK/basalt.new"
(cd "$BASALT_SRC" && rsync -a --relative LICENSE src include thirdparty/basalt-headers/LICENSE thirdparty/basalt-headers/include \
  thirdparty/basalt-headers/thirdparty/eigen thirdparty/basalt-headers/thirdparty/Sophus \
  thirdparty/basalt-headers/thirdparty/cereal thirdparty/vit thirdparty/magic_enum/include thirdparty/magic_enum/LICENSE \
  thirdparty/json --exclude .git "$WORK/basalt.new/")
patch -d "$WORK/basalt.new" -p1 -s -N < "$HERE/basalt.patch"
rsync -rlc --delete "$WORK/basalt.new/" "$WORK/basalt/"
rm -rf "$WORK/basalt.new"

configure() {  # directory, more options
  DIR=$1; shift
  cmake -G Ninja -S "$HERE" -B "$WORK/$DIR" -DCMAKE_BUILD_TYPE=Release -DBASALT="$WORK/basalt" -DTBB="$WORK/dl/tbb" \
    -DFMT="$WORK/dl/fmt/fmt-12.2.1" "$@" > "$WORK/$DIR.log" 2>&1 || { tail -20 "$WORK/$DIR.log" >&2; exit 1; }
}

[ $# -gt 0 ] || set -- mac xros check
for WHAT in "$@"; do case $WHAT in
mac)
  configure build-mac -DSLAM_TESTS=ON
  ninja -C "$WORK/build-mac" -j "$JOBS" slam_test
  xcrun clang++ -std=c++17 -O2 -I"$WORK/basalt/thirdparty/vit" "$HERE/tests/reference_test.cpp" "$HERE/tests/scene.cpp" \
    "$HERE/slam_defaults.cpp" -o "$WORK/build-mac/reference_test"
  OPENCV=/opt/homebrew/opt/opencv  # only to compare with; the library has no OpenCV
  if [ -d $OPENCV ]; then
    xcrun clang++ -std=c++17 -O2 -isystem $OPENCV/include/opencv4 "$HERE/tests/fast_test.cpp" "$HERE/fast_corners.cpp" \
      -L$OPENCV/lib -lopencv_core -lopencv_features2d -o "$WORK/build-mac/fast_test"
  fi
  ;;
xros)
  SDK=$(xcrun --sdk xros --show-sdk-path)
  configure build-xros -DCMAKE_SYSTEM_NAME=visionOS -DCMAKE_OSX_SYSROOT="$SDK" -DCMAKE_OSX_ARCHITECTURES=arm64 \
    -DCMAKE_OSX_DEPLOYMENT_TARGET=27.0
  ninja -C "$WORK/build-xros" -j "$JOBS" slam_objects tbb
  OUT=$WORK/out/xros
  rm -f "$OUT/libslam.a"
  xcrun libtool -static -no_warning_for_no_symbols -o "$OUT/libslam.a" "$WORK/build-xros/libslam_objects.a" \
    "$(find "$WORK/build-xros" -name 'libtbb*.a' | head -1)"
  cp "$HERE/slam_core.h" "$OUT/"
  xcrun clang -target arm64-apple-xros27.0 -isysroot "$SDK" -O2 -Wall -Wextra -Werror -std=gnu11 -I"$OUT" -c "$HERE/tests/link_test.c" \
    -o "$OUT/link_test.o"
  xcrun clang++ -target arm64-apple-xros27.0 -isysroot "$SDK" "$OUT/link_test.o" "$OUT/libslam.a" -Wl,-dead_strip \
    -o "$OUT/slam_link_test"
  codesign --force --sign - --pagesize 4096 --identifier com.unixnu.puck.slamtest "$OUT/slam_link_test"
  codesign --verify --strict "$OUT/slam_link_test"
  # visionOS, and nothing but the system's own libraries
  vtool -show-build "$OUT/slam_link_test" | grep -q 'platform VISIONOS$' || { echo "not a visionOS program" >&2; exit 1; }
  if otool -L "$OUT/slam_link_test" | tail -n +2 | grep -v '^	/usr/lib/\(libSystem\.B\|libc++\.1\)\.dylib '; then
    echo "links to more than the system" >&2; exit 1
  fi
  if strings - "$OUT/slam_link_test" | grep "$HOME"; then echo "paths of this Mac in the program" >&2; exit 1; fi
  ls -l "$OUT/libslam.a" "$OUT/slam_link_test" | awk '{print $5, $NF}'
  ;;
check)
  if [ -x "$WORK/build-mac/fast_test" ]; then "$WORK/build-mac/fast_test" "$WORK/seq/room-30s.raw"; fi
  "$WORK/build-mac/slam_test" "$WORK/seq" check
  "$WORK/build-mac/slam_test" "$WORK/seq" shake=1 bench
  "$WORK/build-mac/slam_test" "$WORK/seq" robust
  ;;
*) echo "usage: build.sh [mac|xros|check]..." >&2; exit 2 ;;
esac; done
