"""worn.py [LOG]: exit 0 when the glasses' own sensor says nobody wears them and no hand was in view lately; otherwise leave the puck alone"""
import pathlib, re, sys
W = pathlib.Path(__file__).resolve().parents[2]
logs = sorted(W.glob('tmp/qud-xnu74*/xnu-usb.log'), key=lambda p: p.stat().st_mtime)
if len(sys.argv) < 2 and not logs: sys.exit('no log')
t = open(sys.argv[1] if len(sys.argv) > 1 else logs[-1], 'rb').read()
# The sensor's word comes only when it changes; the tracker's line every 10 s ends with ", not worn" or, on a head, with nothing.
w = [b'not worn' if b'not worn' in m else b'worn' for m in re.findall(rb'GLS (?:not worn|worn|tracking: resting, not worn|tracking: \d+ pictures[^\n]*smoothed\)[^\n]*)', t)]
# While the trackers rest nobody has worn them for a minute; hands from before that are old news. After a re-attach only that line tells.
t = t[max(0, t.rfind(b'GLS tracking: resting, not worn')):][-6000000:]; n = sum(int(a) + int(b) for a, b in re.findall(rb'left in (\d+) .*?right in (\d+) ', t)[-6:])
print('glasses: %s; hands seen lately: %d' % (w[-1].decode() if w else 'sensor silent', n))
sys.exit(0 if w and w[-1] == b'not worn' and not n else 1)
