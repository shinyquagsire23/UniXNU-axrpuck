#!/bin/zsh
# abscene.sh NAME: the same scene for comparing two images: an environment, a game that draws all the time (Dusklight) and the Clock app. Run it right after
# try.sh. Nudges the pointer (at rest the puck lowers its rates). Prints, for the opening and for the steady minute after it, how often the windows were
# redrawn, how old their pictures got, new pictures on the display and the GPU's jobs. The log lines go to tmp/dev/ab-NAME.txt.
cd ${0:A:h:h:h} || exit 1; export LC_ALL=C; [ -n "$1" ] || { sed -n 2,4p $0; exit 1; }
python3 -I tools/puck_dev/worn.py || exit 1
LOG=$(ls -t tmp/qud-xnu74*/xnu-usb.log | head -1); OUT=tmp/dev/ab-$1.txt; : > $OUT
P=(python3 -B ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/scripts/xnu_usb_control.py --socket $(ls -t tmp/qud-xnu74*/usb-control.sock | head -1) pointer)
phase() {       # NAME SECONDS: waits with the pointer alive, then keeps the log's part
  local from=$(stat -f %z $LOG) t=$SECONDS d=1
  while (( SECONDS - t < $2 )); do $P --dx=$d >/dev/null 2>&1; d=$((-d)); sleep 4; done
  { echo "== $1"; tail -c +$((from + 1)) $LOG | tr -cd '\12\40-\176' | /usr/bin/grep -aE 'still: |axrpuck dp rate|gpu switch|GPU RUN|niobe top|niobe exit|pace of|no head pose'; } >> $OUT
}
$P --dx=1 >/dev/null; sleep ${WAIT:-75}
$P --buttons 32 >/dev/null; sleep 2.2; $P --buttons 0 >/dev/null
phase environment 30
./puck.sh open org.unixnu.puck.clock | tail -1; ./puck.sh open dev.twilitrealm.dusk.vision | tail -1
phase opening 40
phase steady 62
zsh tools/puck_dev/nav.sh >/dev/null; cp tmp/dev/nav.png tmp/dev/ab-$1.png
python3 -I - $OUT <<'P'
import re, sys
part, all = None, {}
for l in open(sys.argv[1]):
    if l.startswith('== '): part = all.setdefault(l[3:].strip(), {}); continue
    m = re.search(r'still: layer (\d) in (\d+) of (\d+), (\d+) new; .* (-?\d+) ms old, at most (\d+), (\d+) over', l)
    if m and m[1] == '4': part.setdefault('w', []).append([int(m[k]) for k in (3, 4, 5, 6, 7)])
    m = re.search(r'dp rate: ([\d ]+)', l)
    if m: part.setdefault('r', []).extend(map(int, m[1].split()))
    m = re.search(r'others (\d+) jobs of (\d+) us', l)
    if m: part.setdefault('g', []).append(int(m[1]) * int(m[2]) / 1e5)
for n, p in all.items():
    w = p.get('w', []); r = p.get('r', []); g = p.get('g', [])
    print(n, '| windows redrawn %.1f/s' % (72 * sum(x[1] for x in w) / max(1, sum(x[0] for x in w))), '| mean age %.0f ms, worst %d, over 0.1 s: %d' % (
        sum(x[2] for x in w) / max(1, len(w)), max([x[3] for x in w] or [0]), sum(x[4] for x in w)), '| display %.1f/s, lowest %d' % (sum(r) / max(1, len(r)), min(r or [0])),
        '| GPU %.0f %%' % (sum(g) / max(1, len(g))), '| reports', len(w))
P
