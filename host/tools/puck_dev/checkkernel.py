"""checkkernel.py: the built kernel's start-up code tells the cores apart, and how much room its segments have left"""
import json, pathlib, re, struct, subprocess, sys
W = pathlib.Path(__file__).resolve().parents[2]
osp = re.search(r'^os_profile = "(.*)"', (W / 'ports/UniXNU-axrpuck/board.toml').read_text(), re.M)[1]
K = W / 'ports/UniXNU/out/axrpuck' / osp / 'axrpuck'
kernel = K / 'kernel/kernel.macho'
nm = subprocess.run(['nm', kernel], capture_output=True, text=True).stdout
va = int(next(l.split()[0] for l in nm.splitlines() if l.endswith(' _reset_vector')), 16)
d = kernel.read_bytes(); n, = struct.unpack_from('<I', d, 16); o = 32; mask = 'not found'
for _ in range(n):
    c, l = struct.unpack_from('<II', d, o)
    if c == 0x19:
        v, vs, fo, fs = struct.unpack_from('<QQQQ', d, o + 24)
        if v <= va < v + vs:
            w = struct.unpack('<32I', d[fo + va - v:fo + va - v + 0x80])
            mask = '0xFF BAD: all cores would start as cpu0' if 0x92401de0 in w else '0xFFFF good' if 0x92403de0 in w else mask
    o += l
print('core mask', mask)

# Where XnuPrelink puts each segment, and how far it can grow: up to the next kept part of a kext, or the end of its collection segment.
sys.path.insert(0, str(W / 'ports/UniXNU/kits/XnuPrelink'))
from fileset_emit import rebase_collection  # noqa: E402
from fileset_layout import DRIVER_SEGMENTS, Layout  # noqa: E402
from kc_image import Image  # noqa: E402
report = json.loads((K / 'kernel/kernel.json').read_text())
base = report['collection_base']
cache = rebase_collection(Image(pathlib.Path(report['kernelcache']).read_bytes()), base if isinstance(base, int) else int(base, 0))[0]
native = Image(pathlib.Path(report['native']).read_bytes())
layout = Layout(cache, native, set(report['closure']))
ends = [b for b, e in layout.occupied] + [layout.placements[s['name']] for s in native.segments if s['size']]
ends += [s['va'] + s['size'] for s in cache.segments]
room = {}
for name in ('__TEXT', '__TEXT_EXEC', '__DATA_CONST', '__DATA', *DRIVER_SEGMENTS):
    if any(s['name'] == name and s['size'] for s in native.segments):
        behind = layout.placements[name] + layout.used(name)
        # These are followed by segments that move along with them and need whole pages.
        after = {'__TEXT_EXEC': '__KLD', '__DATA_CONST': '__LASTDATA_CONST'}.get(name)
        end = layout.end(after or name)
        free = min(x for x in ends if x >= end) - end
        room[name] = layout.end(name) - behind + free // 16384 * 16384
print('room left, KB:', ', '.join(f'{n} {v / 1024:.1f}' for n, v in room.items()))
if min(room.values()) < 4096: print('LITTLE ROOM: see GETTING_STARTED.md, section 5')
# For kplaces.py: from the unstripped kernel's addresses to those of the running one.
places = [[s['va'], s['va'] + s['size'], layout.placements[s['name']] - s['va']] for s in native.segments if s['size']]
(pathlib.Path(report['native']).with_name('mach.development.bcm2837.unstripped.segments.json')).write_text(json.dumps(places))
sys.exit(0 if 'good' in mask else 1)
