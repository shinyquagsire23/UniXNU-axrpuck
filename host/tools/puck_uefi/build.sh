#!/bin/bash
# Build the Android XR Puck UEFI FD (ports/uefi-axrpuck, axrpuckPkg) on macOS without stuart:
# BaseTools from Mu_Basecore, a private edk2 Conf, CLANGPDB with Homebrew LLVM (Apple clang has no lld-link/llvm-lib),
# the four Mu_Basecore patches upstream's build_uefi.py applies (reverted afterwards), then edk2 `build`.
#
# usage: tools/puck_uefi/build.sh [DEBUG|RELEASE]      -> Build/axrpuckPkg/<T>_CLANGPDB/FV/SILICIUM_UEFI.fd
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
UEFI=${UEFI:-$(cd "$here/../../ports/uefi-axrpuck" && pwd)}
TARGET=${1:-DEBUG}
JOBS=${JOBS:-$(sysctl -n hw.ncpu)}
FD_BASE=0xA7100000 FD_SIZE=0x300000
edk2=$UEFI/Mu_Basecore
work=$UEFI/.puck-build
LLVM=${LLVM:-/opt/homebrew/opt/llvm/bin}
mkdir -p "$work/conf" "$work/clang"

# Python: the edk2 pip requirements in a venv beside the tree.
if [ ! -x "$UEFI/.venv/bin/python3" ]; then
  python3 -m venv "$UEFI/.venv"
  "$UEFI/.venv/bin/pip" install -q -r "$UEFI/pip-requirements.txt"
fi
export PATH="$UEFI/.venv/bin:$PATH"

# BaseTools (C tools once).
if [ ! -x "$edk2/BaseTools/Source/C/bin/GenFw" ]; then
  echo "building BaseTools"
  make -C "$edk2/BaseTools/Source/C" -j"$JOBS" > "$work/basetools.log" 2>&1 || { tail -30 "$work/basetools.log"; exit 1; }
fi
for n in target tools_def build_rule; do
  [ -f "$work/conf/$n.txt" ] || cp "$edk2/BaseTools/Conf/$n.template" "$work/conf/$n.txt"
done

# CLANGPDB tool directory.
for t in clang llvm-lib llvm-rc; do ln -sf "$LLVM/$t" "$work/clang/$t"; done
ln -sf "$(command -v lld-link || echo "$LLVM/lld-link")" "$work/clang/lld-link"

export WORKSPACE="$UEFI" EDK_TOOLS_PATH="$edk2/BaseTools" CONF_PATH="$work/conf" PYTHON_COMMAND=python3 \
       CLANG_BIN="$work/clang/" SOURCE_DATE_EPOCH=$(git -C "$UEFI" log -1 --format=%ct)
UNIXNU=${UNIXNU:-$(cd "$UEFI/../UniXNU" && pwd)}
export PACKAGES_PATH="$UEFI/Platforms/XREAL:$UNIXNU/package:$UNIXNU/drivers/DarwinBoot:$UEFI/Common/Mu:$UEFI/Common/Mu_OEM_Sample:$edk2:$UEFI/Silicon/Qualcomm:$UEFI/Silicon/Silicium:$UEFI/Silicium-ACPI:$UEFI/Silicium-ACPI/Silicon/Qualcomm"
export PATH="$edk2/BaseTools/BinWrappers/PosixLike:$edk2/BaseTools/Source/C/bin:$PATH"

# Upstream's Mu_Basecore patches, applied for the build and always reverted.
patches=(Auth-Service Boot-Manager Timer Usb-Bus)
applied=()
revert() { for p in "${applied[@]-}"; do [ -n "$p" ] && git -C "$edk2" apply --reverse "$UEFI/Resources/MuPatches/$p.patch"; done; }
trap revert EXIT
for p in "${patches[@]}"; do
  git -C "$edk2" apply --check "$UEFI/Resources/MuPatches/$p.patch"
  git -C "$edk2" apply "$UEFI/Resources/MuPatches/$p.patch"
  applied+=("$p")
done

cd "$UEFI"
build -p axrpuckPkg/axrpuck.dsc -a AARCH64 -b "$TARGET" -t CLANGPDB -n "$JOBS" \
  -D FD_BASE=$FD_BASE -D FD_SIZE=$FD_SIZE -D FD_BLOCKS=$((FD_SIZE / 0x1000)) \
  -D DEVICE_MODEL=0 -D ENABLE_SECUREBOOT=0 -D MEMORY_PROTECTION=TRUE -D SHIP_MODE=FALSE \
  -D BUILDID_STRING=axrpuck-m1 > "$work/build-$TARGET.log" 2>&1 || { grep -E ": error:|error [A-Z0-9]+:" "$work/build-$TARGET.log" | head -40 || true; tail -15 "$work/build-$TARGET.log"; exit 1; }

fd="$UEFI/Build/axrpuckPkg/${TARGET}_CLANGPDB/FV/SILICIUM_UEFI.fd"
[ "$(stat -f %z "$fd")" -eq $((FD_SIZE)) ] || { echo "$fd is not $FD_SIZE bytes"; exit 1; }
echo "$fd"
