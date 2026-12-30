#!/bin/sh
# puck.sh: boot UniXNU on the puck by hand, with the USB disk server and the log.
#
#   ./puck.sh boot [IMAGE]   disk server, log, then "fastboot boot IMAGE" (default: the image that was packaged last)
#                            NODISK=1 in front: without the disk server (from v573 on; "stop" first when one runs)
#   ./puck.sh log            follow the log (Ctrl-C stops following, not the puck)
#   ./puck.sh reset          UniXNU back to Android
#   ./puck.sh status         what is running, and where the puck is
#   ./puck.sh disk           only the disk server
#   ./puck.sh attach         collect the log again, after the cable was out while visionOS ran
#   ./puck.sh install APP    install an .ipa or .app on the running puck, over the USB cable (ports/UniXNU-axrpuck/userspace/apps/install.py --help)
#   ./puck.sh push FILE...   copy files into visionOS's Downloads folder; behind them "--to FOLDER" (in Downloads, or a full path), "--replace",
#                            "--app ID" for an app's own Documents folder in place of Downloads (for pull and files, too)
#   ./puck.sh pull NAME...   fetch files from there into the current folder ("--into DIR", "--replace")
#   ./puck.sh files [FOLDER] list Downloads, or a folder in it, or a full path
#   ./puck.sh open ID        open an installed app by its bundle id; ./puck.sh close ID ends it
#   ./puck.sh key tab space  press keys, over the USB cable (ports/UniXNU-axrpuck/userspace/apps/keys.py --help)
#   ./puck.sh shot           take a screenshot (Crown and top button; on the glasses: home and X); it goes to Photos on the puck
#                            and to tmp/shots here; "shot last" only fetches the newest picture or recording of the puck's Photos, "shot last 1" the one before
#   ./puck.sh web ADDRESS    open an https page in Safari
#   ./puck.sh room on|off    whether screenshots and recordings show the room behind, from the glasses' colour camera (at first: on)
#   ./puck.sh record         start a screen recording; "record stop" ends it and fetches it into tmp/shots
#   ./puck.sh stop           stop the log and disk server this script started (not while UniXNU runs)
#
# The image runs from RAM; nothing is ever flashed, and a reset brings Android back. When somebody else (a Claude session) already
# collects the log, boot, reset and stop refuse. A disk server that already runs is used as it is: two of them on one disk would ruin it.
set -u
CALLER=$PWD
cd "$(dirname "$0")" || exit 1
ROOT=$PWD
SERIAL=${PUCK_SERIAL:-$(cat .puck-serial 2>/dev/null)}     # as `adb devices` prints it
IMAGE=tools/puck_uefi/out/axrpuck-xnu74.img
QUD=ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/scripts
OS=${PUCK_OS_IMAGE:-/Volumes/ssd_ext/visionOS_24N124/141-17569-169.dmg}
DATA=tools/puck_usbdisk/images/visionos-24N124-data-gaze.img
OVERLAY=tmp/visionos-24N124-gaze.overlay
MINE=tmp/puck-helper            # process numbers of what this script started
mkdir -p "$MINE" tmp/puck-logs

die() { echo "puck: $*" >&2; exit 1; }
# Process numbers of a script that runs under Python or sh (not of shells that only mention its name).
running() { ps -Axo pid=,command= | awk -v p="$1" '$2 ~ /([Pp]ython[0-9.]*|(^|\/)sh)$/ && index($0, p) {print $1}'; }
collectors() { running collect-xnu-usb.py; running earlycollect.sh; running bootkernel.sh; running recollect.sh; }
mine() { [ -f "$MINE/$1" ] && ps -p "$(cat "$MINE/$1")" -o command= 2>/dev/null | grep -q "$2" && cat "$MINE/$1"; }
where() {
  if adb devices 2>/dev/null | grep -q "^$SERIAL	device"; then echo android
  elif fastboot devices 2>/dev/null | grep -q "^$SERIAL"; then echo fastboot
  elif ioreg -p IOUSB -l -w0 2>/dev/null | grep -q '"USB Serial Number" = "QcomXnuUsbDebug"'; then echo unixnu
  else echo "not connected"; fi
}
newest() { ls -t tmp/qud-xnu74*/xnu-usb.log 2>/dev/null | head -1; }
# Is the log collected by somebody other than this script?
others() { [ -n "$(collectors)" ] && [ -z "$(mine log 'puck.sh _collect')" ]; }
refuse() { others && die "somebody else is watching the puck (process $(collectors | tr '\n' ' ')): not touching it"; }

disk() {
  if [ -n "$(running puck_usbdisk.py)" ]; then echo "disk server: already running"; return; fi
  # Since v573 the disk is on the puck itself; the server is then for the installer, screenshots and pictures. Older images do not start without it.
  for f in "$OS" "$DATA"; do [ -f "$f" ] || { echo "disk server: not started, $f is missing (images up to v572 need it; is ssd_ext connected?)"; return; }; done
  nohup python3 tools/puck_usbdisk/puck_usbdisk.py --part "OS=$OS:ro" --part "DATA=$DATA" --overlay "$OVERLAY" \
    --frames tmp/usbframes --apps tmp/apps --log tmp/puck_usbdisk-vos.log > tmp/puck_usbdisk-vos.out 2>&1 < /dev/null &
  echo $! > "$MINE/disk"
  sleep 2
  [ -n "$(mine disk puck_usbdisk.py)" ] || { tail -5 tmp/puck_usbdisk-vos.out; die "the disk server did not stay up"; }
  echo "disk server: started (tmp/puck_usbdisk-vos.out)"
}
stopLog() {
  p=$(mine log 'puck.sh _collect') && kill "$p" 2>/dev/null
  for i in 1 2 3 4 5 6; do [ -z "$(collectors)" ] && break; sleep 0.5; done
  rm -f "$MINE/log"
}
# Saves the log so far and makes room for a new one.
keepLog() {
  old=$(ls -tr tmp/qud-xnu74*/xnu-usb.log 2>/dev/null)
  if [ -n "$old" ]; then
    keep=tmp/puck-logs/$(date -r "$(newest)" +%Y%m%d-%H%M%S).log
    cat $old > "$keep" || die "could not save the last log"
    echo "last log: $keep"
  fi
  rm -rf tmp/qud-xnu74 tmp/qud-xnu74-r[0-9] tmp/qud-xnu74-r[0-9][0-9] tmp/qud-xnu74-r[0-9][0-9][0-9]
}
startLog() {
  nohup sh "$ROOT/puck.sh" _collect > /dev/null 2>&1 < /dev/null &
  echo $! > "$MINE/log"
}
# After the cable was out for over three minutes nobody collects any more, and visionOS runs on.
attach() {
  refuse
  [ "$(where)" = unixnu ] || die "UniXNU is not running (puck: $(where))"
  [ -z "$(collectors)" ] || { echo "the log is being collected already"; return; }
  disk; keepLog; startLog
  echo "attached; ./puck.sh log follows it"
}
# Collects until the puck has been away for three minutes. It leaves the bus for a moment during every boot, and twice for each use of the
# DisplayPort input; every time begins a new folder.
collect() {
  child=
  trap '[ -n "$child" ] && kill "$child" 2>/dev/null; exit 0' TERM INT
  out=tmp/qud-xnu74 n=0
  while [ $n -lt 999 ]; do
    began=$(date +%s)
    python3 -B "$QUD/collect-xnu-usb.py" --serial QcomXnuUsbDebug --output "$ROOT/$out" --wait 180 --seconds 0 \
      --no-marker --control-socket > "$out.collector.txt" 2>&1 &
    child=$!
    wait $child
    grep -q '"usb-disconnected"\|"capture-failed"' "$out/capture.json" 2>/dev/null || break
    n=$((n+1)) out=tmp/qud-xnu74-r$n
    rm -rf "$out"
    [ $(($(date +%s) - began)) -ge 3 ] || sleep 2
  done
}
boot() {
  image=${1:-$IMAGE}
  [ -f "$image" ] || die "no image $image"
  [ "$(head -c 8 "$image")" = 'ANDROID!' ] || die "$image is not a boot image"
  refuse
  at=$(where)
  case $at in
    android) level=$(adb -s "$SERIAL" shell dumpsys battery 2>/dev/null | sed -n 's/^ *level: //p' | tr -d '\r')
             echo "battery: ${level:-?} %"; [ "${level:-100}" -ge 15 ] || die "charge it first: UniXNU can drain it even on wall power" ;;
    fastboot) ;;
    unixnu) die "UniXNU is running; first: ./puck.sh reset" ;;
    *) die "the puck is neither in Android nor in fastboot (if Android just started: tools/puck_port_reset/puck_port_reset 0)" ;;
  esac
  if [ -n "${NODISK:-}" ]; then echo "disk server: not wanted (NODISK)"; else disk; fi
  stopLog
  keepLog
  if [ "$at" = android ]; then
    adb -s "$SERIAL" reboot bootloader || die "adb did not restart it"
    i=0; until fastboot devices | grep -q "^$SERIAL"; do i=$((i+1)); [ $i -gt 45 ] && die "no fastboot after 45 s"; sleep 1; done
  fi
  startLog
  echo "booting $image ($(date -r "$image" '+%d %b %H:%M'))"
  fastboot -s "$SERIAL" boot "$image" || { stopLog; die "fastboot refused the image"; }
  echo "booted; ./puck.sh log follows it, ./puck.sh reset ends it"
}
reset() {
  refuse
  [ "$(where)" = unixnu ] || die "UniXNU is not running (puck: $(where))"
  socket=
  for s in $(ls -td tmp/qud-xnu74*/usb-control.sock 2>/dev/null); do [ -S "$s" ] && socket=$s && break; done
  if [ -z "$(collectors)" ]; then     # nobody listens: only for the reset
    rm -rf tmp/qud-xnu74-r9; socket=tmp/qud-xnu74-r9/usb-control.sock
    python3 -B "$QUD/collect-xnu-usb.py" --serial QcomXnuUsbDebug --output "$ROOT/tmp/qud-xnu74-r9" --wait 30 --seconds 60 \
      --no-marker --control-socket > tmp/qud-xnu74-r9.collector.txt 2>&1 &
    i=0; until [ -S $socket ]; do i=$((i+1)); [ $i -gt 30 ] && die "no connection to UniXNU"; sleep 1; done
    sleep 2
  fi
  [ -n "$socket" ] || die "the log has no control connection"
  python3 -B "$QUD/xnu_usb_control.py" --socket "$socket" reboot | tail -1 | cut -c1-80
  echo "waiting for Android"
  for i in $(seq 1 50); do
    [ "$(where)" = android ] && { stopLog; echo "back in Android"; return; }
    case $i in 16|28) tools/puck_port_reset/puck_port_reset 0 ;; esac      # Android's USB often comes up wedged after a reset
    sleep 3
  done
  die "no Android: it may have powered off (hold the power button)"
}
status() {
  echo "puck:        $(where)"
  d=$(running puck_usbdisk.py | tr '\n' ' '); echo "disk server: ${d:-not running}"
  if others; then echo "log:         collected by somebody else"; elif [ -n "$(collectors)" ]; then echo "log:         collected by this script"
  else echo "log:         not collected"; fi
  echo "newest log:  $(newest)"
  [ -f "$IMAGE" ] && echo "image:       $IMAGE ($(date -r "$IMAGE" '+%d %b %H:%M'))"
}
follow() {
  shown= t=
  trap '[ -n "$t" ] && kill "$t" 2>/dev/null; exit 0' INT TERM
  while :; do
    n=$(newest)
    if [ -n "$n" ] && [ "$n" != "$shown" ]; then
      [ -n "$t" ] && kill "$t" 2>/dev/null
      echo "--- $n"
      tail -n 50 -f "$n" & t=$! shown=$n
    fi
    sleep 1
  done
}
case ${1:-} in
  boot) shift; boot "$@" ;;
  log) follow ;;
  reset) reset ;;
  status) status ;;
  attach) attach ;;
  disk) disk ;;
  open|close|tool|stacks|logs) exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py "--$1" "${2:?bundle id}" ;;
  shot) if [ "${2:-}" = last ]; then exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py --latest --before "${3:-0}"; fi; exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py --shot ;;
  web) exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py --web "${2:?https address}" ;;
  room) case ${2:-} in on|off) ;; *) die "room on, or room off" ;; esac; exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py --room "$2" ;;
  record) if [ "${2:-}" = stop ]; then exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py --record-stop; fi; exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py --record ;;
  push|pull)
    what=$1; shift; [ $# -gt 0 ] || die "$what what?"
    cd "$CALLER" && PUCK_WORK=$ROOT exec python3 "$ROOT/ports/UniXNU-axrpuck/userspace/apps/install.py" "--$what" "$@" ;;
  files) shift; case ${1:-} in ''|--*) set -- "" "$@" ;; esac; exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py --files "$@" ;;
  key) shift; exec python3 ports/UniXNU-axrpuck/userspace/apps/keys.py "$@" ;;
  install) shift; exec python3 ports/UniXNU-axrpuck/userspace/apps/install.py "$@" ;;
  stop)
    [ "$(where)" = unixnu ] && die "UniXNU is running from the disk server; first: ./puck.sh reset"
    refuse
    stopLog
    p=$(mine disk puck_usbdisk.py) && kill "$p" && echo "disk server: stopped"
    rm -f "$MINE/disk" ;;
  _collect) collect ;;
  *) sed -n '2,/^set -u/{/^#/p;}' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
