"""stacks.py 'PROGRAM[PID]' tTHREAD [LOG]: names the newest logged stack of a thread ("niobe stacks"), for code in visionOS's shared cache"""
import pathlib, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
W = pathlib.Path(__file__).resolve().parents[2]
log = sys.argv[3] if len(sys.argv) > 3 else max(W.glob('tmp/qud-xnu74*/xnu-usb.log'), key=lambda p: p.stat().st_mtime)
lines = [l for l in open(log, 'rb').read().decode('latin1').splitlines() if 'niobe stacks: ' + sys.argv[1] in l]
slides = [l for l in lines if 'slide 0x' in l]; mine = [l for l in lines if ' %s ' % sys.argv[2] in l and ' pc ' in l]
if not slides or not mine: sys.exit('no such stack in the log')
s = int(re.search(r'slide (0x[0-9a-f]+)', slides[-1])[1], 16)
cache = '/Volumes/EclipseB24N124.N301OS/System/Library/Caches/com.apple.dyld/dyld_shared_cache_arm64e'
def name(a):
    o = subprocess.run(['ipsw', 'dyld', 'a2s', cache, hex(a - s), '--cache', W / 'tmp/dev/dsc.a2s', '--no-color'], capture_output=True, text=True).stdout.strip()
    return hex(a - s) + ' ' + o[:230].split('\n')[0]
with ThreadPoolExecutor(8) as e: print('\n'.join(e.map(name, [int(x, 16) for x in re.findall(r'0x[0-9a-f]{9,}', mine[-1].split(' pc ')[1])])))
