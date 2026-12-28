#!/bin/zsh
# nav.sh [STEP ...]: moves the pointer and clicks, then takes a picture of the right eye: tmp/dev/nav.png. Without steps: only the picture.
#   dx,dy,n  n moves by dx,dy   gdx,dy,n the same with the button held (a drag)   b1 click   b16 home (Crown)   b128 system log on/off   hN:S hold button N for S seconds   sN  wait N s
# After a pause the first movement only wakes the pointer, at the place looked at: move and click in one call. Look at the picture before every click.
cd ${0:A:h:h:h} || exit 1; mkdir -p tmp/dev; S=$(ls -t tmp/qud-xnu74*/usb-control.sock 2>/dev/null | head -1); [ -S "$S" ] || { echo "UniXNU is not running"; exit 1; }
M=(python3 -B ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/scripts/xnu_usb_control.py --socket $S pointer)
for a in "$@"; do case $a in
  b*) $M --buttons ${a#b} >/dev/null; sleep 0.12; $M --buttons 0 >/dev/null ;;
  h*) IFS=: read n t <<< "${a#h}"; $M --buttons $n >/dev/null; sleep $t; $M --buttons 0 >/dev/null ;;
  g*,*,*) IFS=, read x y n <<< "${a#g}"; $M --buttons 1 >/dev/null; $M --dx=$x --dy=$y --count $n --buttons 1 >/dev/null; sleep $((0.25 + n * 0.012)); $M --buttons 0 >/dev/null ;;
  s*) sleep ${a#s} ;;
  *,*,*) IFS=, read x y n <<< "$a"; $M --dx=$x --dy=$y --count $n >/dev/null; sleep $((0.25 + n * 0.012)) ;;
  *) echo "unknown step $a"; exit 1 ;;
esac; done
rm -rf tmp/dev/nav0 tmp/dev/nav.png; python3 tools/puck_capture/usbgrab.py --count 2 --reduction 2 tmp/dev/nav0 >/dev/null 2>&1
python3 -I -c "
from PIL import Image
a=Image.open('tmp/dev/nav0/0002.png').convert('RGB'); w,h=a.size
a.crop((w//2,0,w,h)).resize((1200,int(1200*h/(w/2)))).save('tmp/dev/nav.png')" 2>/dev/null && echo tmp/dev/nav.png || { echo "no picture (display asleep, or the puck is gone)"; exit 1; }
