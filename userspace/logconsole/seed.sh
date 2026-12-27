#!/bin/sh
# seed.sh DATA_IMG: install out/DumpPanic and the logging preferences into a bridge Data container (raw APFS image) as
#   puck/overlay/usr/libexec/DumpPanic                                        (-> /usr/libexec/DumpPanic, niobe-bridge-overlays=1)
#   puck/overlay/Library/Preferences/Logging/com.apple.system.logging.plist   (Enable-Private-Data)
#   puck/logconsole.txt                                                        (rewritten each time; see PuckLogConsole.mm)
# The puck_usbdisk overlay built on the old image is invalid afterwards: stop the daemon first and delete its overlay files.
set -eu
IMG=$(cd "$(dirname "$1")" && pwd)/$(basename "$1")
cd "$(dirname "$0")"
[ -f out/DumpPanic ] || { echo "run build.sh first" >&2; exit 1; }
if pgrep -f "puck_usbdisk.py.*$(basename "$IMG")" >/dev/null; then echo "puck_usbdisk is serving $IMG; stop it first" >&2; exit 1; fi
M=$(mktemp -d /tmp/puck-data.XXXX)
OUT=$(hdiutil attach -imagekey diskimage-class=CRawDiskImage -nobrowse -owners off -mountpoint "$M" "$IMG" 2>&1) || true
DEV=$(printf '%s\n' "$OUT" | awk '/^\/dev\/disk[0-9]+[ \t]/{print $1; exit}')
trap '[ -n "$DEV" ] && hdiutil detach "$DEV" >/dev/null 2>&1; rmdir "$M" 2>/dev/null; true' EXIT
if ! mount | grep -q " on $M \| on /private$M "; then
  printf 'the Data volume did not mount at %s:\n%s\n' "$M" "$OUT" >&2; exit 1
fi
mkdir -p "$M/puck/overlay/usr/libexec" "$M/puck/overlay/Library/Preferences/Logging"
install -m 755 out/DumpPanic "$M/puck/overlay/usr/libexec/DumpPanic"
plutil -create xml1 "$M/puck/overlay/Library/Preferences/Logging/com.apple.system.logging.plist"
plutil -insert Enable-Private-Data -bool YES "$M/puck/overlay/Library/Preferences/Logging/com.apple.system.logging.plist"
cat > "$M/puck/logconsole.txt" <<'CFG'
# PuckLogConsole rules (see userspace/logconsole/PuckLogConsole.mm): <process|prefix*|*> <d|i|n|e|f>, rate <n>, proc off, crash off
* e
cfprefsd f
rate 80
backboardd d
SurfBoard i
launchd n
driverkitd n
runningboardd i
realitycoprocessorloaderd n
RealityShell* n
displaycompensationd n
wakeboardd i
CFG
echo "seeded $IMG: $(shasum -a 256 out/DumpPanic | cut -c1-16) DumpPanic, logging prefs, $(wc -l < "$M/puck/logconsole.txt") rule lines"
