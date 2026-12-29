#!/bin/zsh
# try.sh IMAGE: restarts the puck into IMAGE (from RAM) and waits until visionOS has drawn its first picture. The last log goes to
# tmp/puck-logs, the default image stays as it is. Refuses while somebody wears the glasses (FORCE=1: whatever hands were seen; 2: even if it is worn, when the user said so).
cd ${0:A:h:h:h} || exit 1; export LC_ALL=C; [ -f "$1" ] || { sed -n 2,3p $0; exit 1; }
if ./puck.sh status | /usr/bin/grep -q '^puck: *unixnu'; then
  now=$(python3 -I tools/puck_dev/worn.py) || [[ -n "$FORCE" && ( "$now" != "glasses: worn"* || $FORCE = 2 ) ]] || { echo "in use: ask first ($now)"; exit 1; }
  ./puck.sh reset | tail -1
fi
./puck.sh boot $1 2>&1 | tail -3 | cut -c1-120; [ $pipestatus[1] = 0 ] || exit 1; date +%T; sleep 60
for i in {1..60}; do
  L=$(ls -t tmp/qud-xnu74*/xnu-usb.log 2>/dev/null | head -1)
  [ -n "$L" ] && /usr/bin/grep -aq 'capture: [0-9]* pictures\|move: [0-9]* pictures' $L && { sleep 15; echo "ready $(date +%T)"; exit 0; }; sleep 2
done; echo "no picture after three minutes"; exit 1
