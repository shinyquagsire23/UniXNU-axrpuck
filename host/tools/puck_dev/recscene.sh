#!/bin/zsh
# recscene.sh NAME [SECONDS]: what a screen recording costs, in whatever scene is up: 25 s before it, SECONDS (45) of it, and whether visionOS saved the file.
# Nudges the pointer (at rest the puck lowers its rates). The log's lines go to tmp/dev/rec-NAME.txt, the film to tmp/shots.
cd ${0:A:h:h:h} || exit 1; export LC_ALL=C; [ -n "$1" ] || { sed -n 2,3p $0; exit 1; }
python3 -I tools/puck_dev/worn.py || exit 1
LOG=$(ls -t tmp/qud-xnu74*/xnu-usb.log | head -1); OUT=tmp/dev/rec-$1.txt; : > $OUT
P=(python3 -B ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/scripts/xnu_usb_control.py --socket $(ls -t tmp/qud-xnu74*/usb-control.sock | head -1) pointer)
phase() {       # NAME SECONDS
  local from=$(stat -f %z $LOG) t=$SECONDS d=1
  while (( SECONDS - t < $2 )); do $P --dx=$d >/dev/null 2>&1; d=$((-d)); sleep 4; done
  { echo; echo "== $1"; tail -c +$((from + 1)) $LOG | tr -cd '\12\40-\176'; } >> $OUT
}
$P --dx=1 >/dev/null; sleep 3
phase before 25
./puck.sh record 2>&1 | tail -1 | cut -c1-120; sleep 4
phase recording ${2:-45}
from=$(stat -f %z $LOG)
perl -e 'alarm 75; exec @ARGV' ./puck.sh record stop 2>&1 | tail -2 | cut -c1-160
{ echo; echo "== stop"; tail -c +$((from + 1)) $LOG | tr -cd '\12\40-\176'; } >> $OUT
python3 -I - $OUT <<'P'
import re, sys
part, all = None, {}
for l in open(sys.argv[1]):
    if l.startswith('== '): part = all.setdefault(l[3:].strip(), {}); top = 0; continue
    if part is None: continue
    def add(k, v): part.setdefault(k, []).append(v)
    m = re.search(r'still: layer 0 in (\d+) of \d+, (\d+) new; .* (-?\d+) ms old', l)
    if m: add('w', 72 * int(m[2]) / max(1, int(m[1]))); add('o', int(m[3]))
    m = re.search(r'gpu switch: high (\d+) jobs in (\d+) us', l)
    if m: add('c', int(m[1]) * int(m[2]) / 1e5)
    m = re.search(r'others (\d+) jobs of (\d+) us', l)
    if m: add('g', int(m[1]) * int(m[2]) / 1e5)
    m = re.search(r'GPU RUN (\d+)M b(\d+)', l)
    if m: add('m', int(m[1])); add('b', int(m[2]))
    m = re.search(r'dp rate: ([\d ]+)', l)
    if m: part.setdefault('r', []).extend(map(int, m[1].split()))
    m = re.search(r'niobe top: .*busy \d+ ms \((\d+)%', l)
    if m: add('p', int(m[1]))
    m = re.search(r'niobe top: (\S+?)\[\d+\] t\d+ (\d+) ms', l)
    if m: d = part.setdefault('t', {}); d[m[1]] = d.get(m[1], 0) + int(m[2])
    if re.search(r'system error|stage 89|VaSpaceExhausted|^vt \d+ let go', l): print('  !', l.strip()[:150])
a = lambda x: sum(x) / len(x) if x else 0
for n, p in all.items():
    g = lambda k: a(p.get(k, []))
    if n == 'stop': continue
    print(f"{n:10}| windows {g('w'):4.1f}/s, {g('o'):4.0f} ms old | compositor {g('c'):3.0f} % of the GPU, others {g('g'):3.0f} %, busy {g('b'):3.0f} % at {g('m'):3.0f} MHz | display {a(p.get('r', [])):4.1f}/s, lowest {min(p.get('r', [0]))} | CPU {g('p'):3.0f} %")
    print('            ', ', '.join(f'{k} {v // max(1, len(p["p"]))} ms' for k, v in sorted(p.get('t', {}).items(), key=lambda x: -x[1])[:9]))
P
