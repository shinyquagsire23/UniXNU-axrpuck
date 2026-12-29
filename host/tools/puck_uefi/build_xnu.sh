#!/bin/sh
# build_xnu.sh NAME [payload args...]: kernel + payload for axrpuck, encode, pack tools/puck_uefi/out/axrpuck-NAME.img.
# Stops at the first failure (nothing is packed from a stale payload). Log: /tmp/xnu-build-NAME.log
set -eu
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
NAME=$1; shift
LOG=/tmp/xnu-build-$NAME.log
OS=$(sed -n 's/^os_profile = "\(.*\)"$/\1/p' "$ROOT/ports/UniXNU-axrpuck/board.toml")
P=out/axrpuck/${OS:?no os_profile in board.toml}/axrpuck/payload
cd "$ROOT/ports/UniXNU"
rm -f "$P/payload.img" "$P/payload.unxnfat1"
if ! { { [ "${SKIP_KERNEL:-0}" = 1 ] || ./unixnu build kernel -D ../UniXNU-axrpuck; } && ./unixnu build payload -D ../UniXNU-axrpuck "$@"; } > "$LOG" 2>&1; then
  grep -E "error:" "$LOG" | head -5; echo "build failed; see $LOG" >&2; exit 1
fi
python3 -c "
import sys; sys.path.insert(0,'scripts')
from pathlib import Path
from unixnu import ramdisk
ramdisk.encode(Path('$P/payload.img'), Path('$P/payload.unxnfat1'), Path('../uefi-axrpuck/Mu_Basecore').resolve())"
cd "$ROOT"
python3 -I tools/puck_uefi/pack.py --fd ports/uefi-axrpuck/Build/axrpuckPkg/DEBUG_CLANGPDB/FV/SILICIUM_UEFI.fd \
  --linux puck_fs/bootchain/boot_b.kernel --ref puck_fs/bootchain/boot_b.img --cmdline "unixnu.uefi=$NAME" \
  --payload "ports/UniXNU/$P/payload.unxnfat1" -o "tools/puck_uefi/out/axrpuck-$NAME.img" | cut -c1-100
