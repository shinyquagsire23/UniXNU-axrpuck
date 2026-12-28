#!/bin/zsh
# Frames from the puck's display port, through the USB capture card (MacroSilicon MS2109, "USB Video", 534d:2109) on the Mac.
#   grab.sh [OUT.png]               one frame (default tmp/capture/frame-HHMMSS.png) and its verdict
#   grab.sh --watch SECONDS [FPS]   a frame every 1/FPS s (default 1) into tmp/capture/watch-HHMMSS/, a verdict per frame
#   grab.sh --burst SECONDS         640x480 at 60 fps (the card manages 5 fps at 1080p) into tmp/capture/burst-HHMMSS.mkv, then burst.py's flicker and tear counts
# PUCK_CAPTURE=usb takes the pictures over the debug USB link instead (usbgrab.py; not for --burst), PUCK_CAPTURE=card from the card. Without
# it: usb when the disk daemon runs with --frames, else the card.
# Verdicts: "no signal" is the card's own color bars (8 vertical bars; nothing on the port), "black" a live signal at video
# black (Android XR without glasses shows this once booted), "content" any bright pixels. The card wants uyvy422 at 1920x1080.
set -eu
ROOT=${0:A:h:h:h}
DEVICE=${PUCK_CAPTURE_DEVICE:-USB Video}
SOURCE=${PUCK_CAPTURE:-}
if [ -z "$SOURCE" ]; then
  SOURCE=card
  if pgrep -f 'puck_usbdisk.py .*--frames' > /dev/null; then SOURCE=usb; fi
fi
grab() {
  if [ "$SOURCE" = usb ]; then python3 "$ROOT/tools/puck_capture/usbgrab.py" "$1" > /dev/null; return; fi
  ffmpeg -hide_banner -loglevel error -f avfoundation -pixel_format uyvy422 -framerate 30 -video_size 1920x1080 -i "$DEVICE" \
    -frames:v 1 -update 1 -y "$1"
}
verdict() {
  python3 -I - "$1" <<'EOF'
import struct, subprocess, sys, zlib
# Raw RGB of the PNG through ffmpeg (no Python imaging dependency), sampled on one row and over the frame.
raw = subprocess.run(['ffmpeg', '-v', 'error', '-i', sys.argv[1], '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'],
                     capture_output=True, check=True).stdout
w, h = struct.unpack('>II', open(sys.argv[1], 'rb').read(24)[16:])  # 1920x1080, or the glasses' 3840x1200
if len(raw) != w * h * 3:
    print('unknown size'); sys.exit()
def px(x, y):
    o = (y * w + x) * 3
    return raw[o:o + 3]
bars = [(255, 255, 255), (255, 255, 0), (0, 255, 255), (0, 255, 0), (255, 0, 255), (255, 0, 0), (0, 0, 255), (0, 0, 0)]
row = h // 2
near = lambda a, b: all(abs(p - q) < 40 for p, q in zip(a, b))
if all(near(px(int((i + 0.5) * w / 8), row), c) for i, c in enumerate(bars)):
    print('no signal (card color bars)'); sys.exit()
# Content: any bright pixels (a small logo on black barely moves the mean). Sampled every 3rd pixel; halves reported apart,
# since Android XR drives a glasses-style sink side by side (one eye per 960-pixel half).
step = 3
bright = [0, 0]
for y in range(0, h, step):
    for x in range(0, w, step):
        if max(px(x, y)) > 64:
            bright[x >= w // 2] += 1
if sum(bright) < 20:
    print('black (live signal)')
else:
    print(f'content (bright samples left {bright[0]} right {bright[1]})')
EOF
}
mkdir -p "$ROOT/tmp/capture"
if [ "${1:-}" = --burst ]; then
  out=$ROOT/tmp/capture/burst-$(date +%H%M%S).mkv
  ffmpeg -hide_banner -loglevel error -f avfoundation -pixel_format uyvy422 -framerate 60.00024 -video_size 640x480 -i "$DEVICE" \
    -t "${2:?seconds}" -fps_mode passthrough -c:v ffv1 "$out"
  echo "$out"
  exec python3 -I "$ROOT/tools/puck_capture/burst.py" "$out"
fi
if [ "${1:-}" = --watch ]; then
  seconds=${2:?seconds}; fps=${3:-1}
  dir=$ROOT/tmp/capture/watch-$(date +%H%M%S); mkdir -p "$dir"
  if [ "$SOURCE" = usb ]; then
    for i in $(seq 1 $((seconds * fps))); do grab "$dir/$(printf %04d $i).png"; sleep $((1.0 / fps)); done
  else ffmpeg -hide_banner -loglevel error -f avfoundation -pixel_format uyvy422 -framerate 30 -video_size 1920x1080 -i "$DEVICE" \
    -t "$seconds" -vf "fps=$fps" "$dir/%04d.png"
  fi
  for f in "$dir"/*.png; do echo "${f:t} $(verdict "$f")"; done | uniq -f1 -c
  echo "$dir"
  exit
fi
out=${1:-$ROOT/tmp/capture/frame-$(date +%H%M%S).png}
grab "$out"
echo "$out: $(verdict "$out")"
