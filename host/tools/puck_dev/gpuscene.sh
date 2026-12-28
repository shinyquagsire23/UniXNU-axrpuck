#!/bin/zsh
# gpuscene.sh [SECONDS]: a film in full screen with an environment around it, the scene in which the compositor waits longest for the GPU.
# Nudges the pointer meanwhile (at rest the puck lowers its rates), then prints the compositor's pictures a second and how long its GPU jobs
# waited behind others' (`axrpuck gpu wait`, from v588). Opens a public film in Safari; needs about a minute before it measures.
cd ${0:A:h:h:h} || exit 1; export LC_ALL=C; T=${1:-60}
python3 -I tools/puck_dev/worn.py || exit 1
LOG=$(ls -t tmp/qud-xnu74*/xnu-usb.log | head -1)
P=(python3 -B ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/scripts/xnu_usb_control.py --socket $(ls -t tmp/qud-xnu74*/usb-control.sock | head -1) pointer)
if [[ $2 != same ]]; then
  ./puck.sh web 'https://www.youtube.com/watch?v=aqz-KE-bpKQ' | tail -1; sleep 25
  ./puck.sh key k | tail -1; sleep 4; ./puck.sh key f | tail -1; sleep 6
  $P --buttons 32 >/dev/null; sleep 2.2; $P --buttons 0 >/dev/null; sleep 4      # the crown, held: the environment
fi
zsh tools/puck_dev/nav.sh | tail -1; magick tmp/dev/nav.png -resize 700x tmp/dev/gpuscene.png
from=$(stat -f %z $LOG)
for ((i = 0; i < T; i += 10)) { zsh tools/puck_dev/nav.sh 1,0,1 >/dev/null 2>&1; sleep 4.5; zsh tools/puck_dev/nav.sh -1,0,1 >/dev/null 2>&1; sleep 4.5 }
tail -c +$((from + 1)) $LOG | tr -cd '\12\40-\176' | /usr/bin/grep -E 'axrpuck gpu wait|axrpuck dp rate|gpu switch|GPU RUN|niobe exit' | awk '/GPU RUN/ { g = $0; next } { print } END { print g }' | cut -c1-260
