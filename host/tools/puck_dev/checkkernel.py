"""checkkernel.py: the built kernel's start-up code tells the cores apart, and how much room its code has left before the collection's data"""
import pathlib, re, struct, subprocess, sys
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
o = subprocess.run(['size', '-m', '-l', K / 'tree/build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped'], capture_output=True, text=True).stdout
print('room left for code', 747 * 16384 - int(re.search(r'Segment __TEXT_EXEC.*?total (\d+)', o, re.S)[1]), 'bytes')
sys.exit(0 if 'good' in mask else 1)
