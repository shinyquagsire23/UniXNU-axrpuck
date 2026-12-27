#!/bin/sh
# ONNX Runtime for visionOS from Microsoft's source, into ../../out/onnxruntime (about ten minutes, once). Not their ready-made one: that has
# telemetry in it, on by default, which sends model names, hashes and more to Microsoft. Built like this there is none.
set -eu
cd "$(dirname "$0")"
V=1.32.0; mkdir -p ../../out/onnxruntime; cd ../../out/onnxruntime
[ -d src ] || git clone -q --depth 1 --branch v$V https://github.com/microsoft/onnxruntime.git src
[ "$(git -C src rev-parse HEAD)" = "$(git -C src rev-parse "v$V^{commit}")" ]
configure() {
  cmake -S src/cmake -B build-xros -G Ninja -DCMAKE_TOOLCHAIN_FILE="$PWD/src/cmake/onnxruntime_visionos.toolchain.cmake" -DCMAKE_SYSTEM_NAME=visionOS \
    -DCMAKE_OSX_SYSROOT=xros -DCMAKE_OSX_ARCHITECTURES=arm64 -DCMAKE_OSX_DEPLOYMENT_TARGET=26.0 -DCMAKE_BUILD_TYPE=Release \
    -Donnxruntime_USE_TELEMETRY=OFF -Donnxruntime_BUILD_SHARED_LIB=ON -Donnxruntime_BUILD_UNIT_TESTS=OFF > configure.log 2>&1 || { tail -20 configure.log >&2; exit 1; }
}
configure
# cpuinfo's list of Apple's systems leaves visionOS out, and its files for them would be missing.
if ! grep -q 'watchOS|visionOS' build-xros/_deps/pytorch_cpuinfo-src/CMakeLists.txt; then
  sed -i '' 's/(Darwin|iOS|tvOS|watchOS)/(Darwin|iOS|tvOS|watchOS|visionOS)/' build-xros/_deps/pytorch_cpuinfo-src/CMakeLists.txt
  configure
fi
nice ninja -C build-xros -j 8 onnxruntime > build.log 2>&1 || { grep -m3 -A8 'error:' build.log >&2; exit 1; }
