#!/bin/sh
# AxrpuckMove.metal to AxrpuckMoveLib.inc, which AxrpuckXr.c carries. MKMETALLIB: a program that compiles IN.metal to OUT.metallib.
#   make-move-lib.sh MKMETALLIB
set -eu
MK=$(cd "$(dirname "$1")" && pwd)/$(basename "$1"); cd "$(dirname "$0")"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
"$MK" AxrpuckMove.metal "$T/move.metallib"
{ echo "// Made from AxrpuckMove.metal (sha256 $(shasum -a 256 AxrpuckMove.metal | cut -c1-64)) by make-move-lib.sh."; xxd -i < "$T/move.metallib"; } > AxrpuckMoveLib.inc
