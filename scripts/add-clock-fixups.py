#!/usr/bin/env python3
"""Make Apple's libraries convert clock ticks at this board's rate: a table of changed words for the dyld shared cache, in the GPU addon.

  add-clock-fixups.py ADDON_IN ADDON_OUT DYLD_CACHE_DIR [--hz 19200000] [--list]
  add-clock-fixups.py ADDON_IN ADDON_OUT --earlier ADDON      the table that ADDON has, for a Mac without visionOS's files at hand

Why: every Apple device ticks at 24 MHz, so Apple's compiler folds the conversion into the libraries: nanoseconds = ticks * 125 / 3. This
board's timer runs at 19.2 MHz (625 / 12). mach_timebase_info says so, and what asks it is right (libdispatch even compares it with
125/3 at its start), but the code with the constant is 25 percent off:
  - libswift_Concurrency turns the deadline of Task.sleep into ticks. The deadline is a time since the start, so one second's sleep
    takes a second plus a quarter of the time the board has been on: a quarter of an hour after an hour.
  - AudioSession, CoreAudio, AudioToolbox, AVFAudio: the sound clock and the host clock drift apart, so a film that follows its
    sound runs at 80 percent and jumps ahead every 1.5 seconds.
  - CoreMIDI, CoreHaptics, PHASE, GameControllerServer: their times.

What it looks for (visionOS 27.2.1; another build gives another table, and the counts are printed):
  1. value * 125 / 3 and value * 3 / 125 as a 128-bit product and a call of __udivti3, anywhere: the two constants are changed.
  2. value * 3 / 125 by a reciprocal, in the libraries of RECIPROCAL: the reciprocal, and the shift where it has to grow.
  3. The numbers 24000000.0, 1/24000000.0 and 125/3 (up to rounding), in the libraries of NUMBERS, whose uses were read one by one.
Every changed piece of code is run before and after in the small emulator below, over sample values; anything that does not come out as
exactly the old and the new conversion stops the script. Pieces another branch jumps into, or whose constant has another use, stop it too.

The table goes into the addon (scripts/make-gpu-addon.py format) as "native4k/<CDHash hex>.fix", one per cache file: records of 16 bytes
(file offset, old word, new word), by offset. niobe-clock-fixups.patch applies them to a page after the page passed its signature
check, and only where the old word is found. The addon travels with the trust cache in the payload, so it is trusted as far as that is.
"""
import argparse
import bisect
import hashlib
import importlib.util
import random
import struct
from collections import Counter
from fractions import Fraction
from pathlib import Path

import numpy as np

spec = importlib.util.spec_from_file_location('pack', Path(__file__).with_name('add-native4k-pack.py'))
pack = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pack)

RECIPROCAL = {'libswift_Concurrency.dylib', 'CoreMIDI'}
NUMBERS = {'AVFAudio', 'AudioToolbox', 'AudioToolboxCore', 'CoreAudio', 'AudioDSPGraph', 'caulk', 'PHASE', 'libAudioDSP.dylib',
           'libAudioDSPCore.dylib', 'libEmbeddedSystemAUs.dylib', 'libSessionUtility.dylib', 'CoreHaptics', 'CoreMIDI',
           'GameControllerServer'}
LEFT = {'AudioPasscode', 'AudioPasscodeDSP'}      # data sent as sound; the 3 is folded together with a million there
# Not the clock, but the same way in: single words of code that no program can replace from outside (address, old, new, why). For visionOS 27.2.1; with
# another build the old word is not there, and the script stops.
OTHERS = [
    # -[RSPlacementServer _requestTravelModeRecentering:completionQueue:]'s block. Holding the Crown fades the windows out, asks ARKit's tracking service
    # (ARCSLAMRequestTravelModeRecentering) and goes on in its answer. Without that service there is none: the windows stayed away. `cbz x0` becomes
    # `b`, to the same block's way for an object that has gone: to go on at once.
    (0x25f19e2c8, 0xb40006c0, 0x14000036, 'recentring without ARKit\'s tracking service'),
    # FigPartialSampleTableBuildFromFigSampleCursorAndWriteToBlockBuffer. For a step backwards the table of samples starts 15 before the one asked for.
    # If that one does not fit in, the function starts over with room for a single group of evenly spaced samples, but still 15 too early: with
    # times like 16, 17, 17, 16 it never gets there and never returns. A seek in such a film (every recording of ours: 36 pictures a second in 600ths)
    # ended after 10 s with the death of mediaplaybackd. `str xzr, [sp, #0x50]` (how many before) becomes `stp xzr, xzr, [sp, #0x50]`, which
    # clears the direction in [sp, #0x5c] too: the second try starts at the sample itself. Nothing uses the word between them.
    (0x198b05a28, 0xf9002bff, 0xa9057fff, 'films with uneven times: a step backwards'),
    # ar_hand_tracking_provider_query_anchors_at_timestamp (HandTrackingProvider.handAnchors(at:)) works out the hands inside the app, from a filter's state
    # that the service sends: 35 angles of Apple's own model of a hand, its size and their speeds. Ours knows joints in the room, no angles. After the
    # check that the provider runs, it now does what latestAnchors does (_get_latest_hand_anchors_implementation(provider, left, right, 1)), which reads
    # the joints that arkitd.m sends 90 times a second, and answers "success". The time asked for is not looked at: the joints are those of now.
    (0x2b65e6c10, 0xf9400ab6, 0xaa1503e0, 'the hands at a time'),
    (0x2b65e6c14, 0xf9404aa0, 0xaa1403e1, 'the hands at a time'),
    (0x2b65e6c18, 0x946a6616, 0xaa1303e2, 'the hands at a time'),
    (0x2b65e6c1c, 0xaa0003f7, 0x52800023, 'the hands at a time'),
    (0x2b65e6c20, 0xb5000060, 0x97fffeaa, 'the hands at a time'),
    (0x2b65e6c24, 0x94027ab3, 0x14000064, 'the hands at a time'),
]
M64 = (1 << 64) - 1
WINDOW = 16      # instructions of a conversion before its division, at most


class Cache:
    """The files of a dyld shared cache: their code, by address, and the library an address is in."""

    def __init__(self, folder: Path):
        self.files, self.images = [], []
        for path in sorted(folder.glob('dyld_shared_cache_arm64e*')):
            if path.suffix in ('.map', '.symbols', '.atlas') or path.name.endswith('.development'):
                continue
            head = path.open('rb').read(0x4000)
            if head[:7] != b'dyld_v1':
                continue
            at, count = struct.unpack_from('<II', head, 16)
            data = np.memmap(path, np.uint8, 'r')
            for i in range(count):
                va, size, offset, _, prot = struct.unpack_from('<QQQII', data[at + 32 * i:at + 32 * i + 32].tobytes())
                if prot & 4:
                    self.files.append((va, size, offset, path, data[offset:offset + (size & ~3)].view(np.uint32)))
            if path.name == 'dyld_shared_cache_arm64e':
                at, count = struct.unpack_from('<II', head, 0x1c0)
                table = data[at:at + 32 * count].tobytes()
                for i in range(count):
                    va, _, _, name, _ = struct.unpack_from('<QQQII', table, 32 * i)
                    text = data[name:name + 512].tobytes()
                    self.images.append((va, text[:text.index(b'\0')].decode().split('/')[-1]))
        if not self.files or not self.images:
            raise SystemExit(f'{folder}: no arm64e dyld shared cache')
        self.files.sort(key=lambda f: f[0])
        self.images.sort()

    def image(self, va):
        return self.images[bisect.bisect_right(self.images, (va, '\x7f')) - 1][1]

    def region(self, va):
        i = bisect.bisect_right([f[0] for f in self.files], va) - 1
        if i < 0 or va >= self.files[i][0] + self.files[i][1]:
            raise SystemExit(f'{va:#x} is outside the cache code')
        return self.files[i]

    def words(self, va, count):
        start, _, _, _, code = self.region(va)
        i = (va - start) >> 2
        return [int(w) for w in code[i:i + count]]


def sign(value, bits):
    return value - (1 << bits) if value >> (bits - 1) else value


def branch_target(va, w):
    """Where a direct branch at va goes, or None."""
    if w & 0x7c000000 == 0x14000000:
        return va + 4 * sign(w & 0x3ffffff, 26)
    if w & 0xff000000 == 0x54000000 or w & 0x7e000000 == 0x34000000:
        return va + 4 * sign(w >> 5 & 0x7ffff, 19)
    if w & 0x7e000000 == 0x36000000:
        return va + 4 * sign(w >> 5 & 0x3fff, 14)
    return None


def stub_target(cache, va):
    """The function a call lands in: through a stub (adrp or adr, then add), else the address itself."""
    a, b, c = cache.words(va, 3)
    page = sign((a >> 5 & 0x7ffff) << 2 | a >> 29 & 3, 21)
    if a & 0x9f00001f == 0x90000010 and b & 0xffc003ff == 0x91000210:
        return (va & ~0xfff) + (page << 12) + (b >> 10 & 0xfff)
    if a & 0x9f00001f == 0x10000010 and b & 0xffe0001f == 0xd2800011 and c & 0xffe0ffff == 0x8b110210 & 0xffe0ffff | c & 0xfc00:
        return va + page + ((b >> 5 & 0xffff) << (c >> 10 & 63))
    return va


def bitmask(w):
    """The value of ORR Xd, XZR, #imm (64 bits)."""
    n, immr, imms = w >> 22 & 1, w >> 16 & 63, w >> 10 & 63
    length = (n << 6 | ~imms & 63).bit_length() - 1
    size = 1 << length
    ones, turn = (imms & size - 1) + 1, immr & size - 1
    e = (1 << ones) - 1
    e = (e >> turn | e << (size - turn)) & (1 << size) - 1
    return sum(e << i for i in range(0, 64, size))


def step(w, x):
    """One instruction on the registers x. False: not one this emulator knows, None: a call."""
    d, n, m = w & 31, w >> 5 & 31, w >> 16 & 31
    get = lambda r: 0 if r == 31 else x[r]
    wide = w >> 31
    if w & 0xfc000000 == 0x94000000:
        return None
    if w & 0x7f800000 in (0x52800000, 0x72800000):                       # movz, movk
        shift = 16 * (w >> 21 & 3)
        x[d] = ((0 if w & 0x7f800000 == 0x52800000 else x[d] & ~(0xffff << shift)) | (w >> 5 & 0xffff) << shift) & M64
    elif w & 0xff8003e0 == 0xb20003e0:                                   # mov x, #bitmask
        x[d] = bitmask(w)
    elif w & 0x7fe0ffe0 == 0x2a0003e0:                                   # mov
        x[d] = get(m) if wide else get(m) & 0xffffffff
    elif w & 0xffe0fc00 == 0x9b007c00:                                   # mul
        x[d] = get(n) * get(m) & M64
    elif w & 0xffe0fc00 == 0x9bc07c00:                                   # umulh
        x[d] = get(n) * get(m) >> 64
    elif w & 0xff200000 in (0x8b000000, 0xcb000000):                     # add, sub (shifted register)
        kind, amount = w >> 22 & 3, w >> 10 & 63
        if kind > 1:
            return False
        v = get(m) << amount & M64 if kind == 0 else get(m) >> amount
        x[d] = (get(n) + v if w >> 30 & 1 == 0 else get(n) - v) & M64
    elif w & 0xffc0fc00 == 0xd340fc00:                                   # lsr
        x[d] = get(n) >> (w >> 16 & 63)
    else:
        return False
    return True


def touches(w, r):
    """Whether an instruction may write register r (loads, stores and data processing alike: the target fields)."""
    return w & 31 == r or w >> 10 & 31 == r and w & 0x3a000000 == 0x28000000


def movz(w, value):
    return w & 0x7fffffe0 == 0x52800000 | value << 5


def with_imm16(w, value):
    return w & ~(0xffff << 5) | value << 5


SAMPLES = [0, 1, 3, 12, 125, 625, 24_000_000, 19_200_000, 10**9, 10**12 + 7, 3 * 10**15 + 1]
_random = random.Random(1)
SAMPLES += [_random.getrandbits(n) for n in range(8, 58) for _ in range(4)]


class Finder:
    def __init__(self, cache, hz):
        self.cache = cache
        ratio = Fraction(10**9, hz)
        self.new, self.hz = (ratio.numerator, ratio.denominator), hz     # ticks * new[0] / new[1]
        self.fix = {}                                                   # address: (old, new)
        self.kinds, self.divisions = Counter(), set()

    def stop(self, va, why):
        raise SystemExit(f'{va:#x} {self.cache.image(va)}: {why}')

    def put(self, va, old, new):
        if self.fix.setdefault(va, (old, new)) != (old, new):
            self.stop(va, 'two different changes of one word')

    def jumped_into(self, code, start, first, last):
        """A branch from the surroundings to an instruction after the first and up to the last."""
        for i in range(max(0, first - 1024), min(len(code), last + 1024)):
            target = branch_target(start + 4 * i, int(code[i]))
            if target is not None and start + 4 * first < target <= start + 4 * last and not first <= i <= last:
                return start + 4 * i
        return None

    def through_division(self, words, first, product, call, registers, constants):
        """N and D as __udivti3 gets them, when these registers are set where the multiplication begins."""
        x = [0xbad0000000000000 + 0x1111 * r for r in range(32)]
        for i in range(first, call):
            if i == product:
                for r, value in registers.items():
                    x[r] = value
            if step(constants.get(i, words[i]), x) is not True:           # something else: what it may write is unknown now
                for r in range(31):
                    if touches(words[i], r):
                        x[r] = 0xbad1111111111111 + i
        return x[0] | x[1] << 64, x[2] | x[3] << 64

    def divisions_in(self, start, code):
        for up, down in ((125, 3), (3, 125)):
            new_up, new_down = self.new if up == 125 else self.new[::-1]
            for at in range(0, len(code), 1 << 25):
                hits = ((code[at:at + (1 << 25)] & 0x7fffffff) == (0x52800002 | down << 5)).nonzero()[0]
                for i in hits:
                    self.division(start, code, at + int(i), up, down, new_up, new_down)

    def division(self, start, code, i, up, down, new_up, new_down):
        is_call = lambda w: w & 0xfc000000 == 0x94000000
        first = max(0, i - 4 * WINDOW)
        words = [int(w) for w in code[first:i + WINDOW]]
        d = i - first
        call = next((k for k in range(d + 1, len(words)) if is_call(words[k])), None)
        if call is None:
            return
        begin = max([k + 1 for k in range(d) if is_call(words[k])] + [d - WINDOW, 0])       # after the call before
        products = [w for w in words[begin:call] if w & 0xffe0fc00 == 0x9bc07c00]
        if not products or stub_target(self.cache, branch_target(start + 4 * (first + call), words[call])) not in self.divisions:
            return
        # The register that holds the other constant, and where it is loaded: here, or before a call in one that is kept over calls.
        for r, source in ((products[-1] >> 5 & 31, products[-1] >> 16 & 31), (products[-1] >> 16 & 31, products[-1] >> 5 & 31)):
            m = next((k for k in range(call - 1, -1, -1) if words[k] & 0x7f80001f == 0x52800000 | r), None)
            if m is not None and movz(words[m], up) and (m >= begin or 19 <= r <= 28):
                break
        else:
            return                                                      # some other fraction
        va = start + 4 * (first + m)
        if self.cache.image(va) in LEFT:
            self.left[f'a conversion in {self.cache.image(va)}'] += 1
            return
        change = {m: with_imm16(words[m], new_up), d: with_imm16(words[d], new_down)}
        # The low half of value * 3 may be value + value * 2: a multiplication by the register with the constant, then.
        for k in range(max(m, begin), call):
            if up == 3 and words[k] & 0xffffffe0 == 0x8b000400 | source << 16 | source << 5:
                change[k] = 0x9b007c00 | r << 16 | source << 5 | words[k] & 31
        if m >= begin:
            begin = min(m, d)
        multiply = next(k for k in range(max(m + 1, begin), call) if words[k] & 0xffe0fc00 in (0x9bc07c00, 0x9b007c00) and
                        {words[k] >> 5 & 31, words[k] >> 16 & 31} == {r, source} or
                        words[k] & 0xffffffe0 == 0x8b000400 | source << 16 | source << 5)
        for value in SAMPLES + [v << 6 | 5 for v in SAMPLES]:
            old = self.through_division(words, begin, multiply, call, {r: up, source: value}, {})
            new = self.through_division(words, begin, multiply, call, {r: new_up, source: value}, change)
            if old != (value * up, down) or new != (value * new_up, new_down):
                self.stop(va, f'{value} * {up} / {down} comes out as {old}, then {new}')
        other = self.jumped_into(code, start, first + (min(d, multiply) if 19 <= r <= 28 else begin), first + call)
        if other:
            self.stop(va, f'{other:#x} jumps into it')
        # A constant kept over the call may be used again: each use has to be another of these conversions.
        if 19 <= r <= 28:
            self.kept.append((start, code, first + m, r))
        for k, w in change.items():
            self.put(start + 4 * (first + k), words[k], w)
        self.kinds[f'* {up} / {down}, {self.cache.image(va)}'] += 1

    def kept_constants(self):
        for start, code, i, r in self.kept:
            uses = 0
            for k in range(i + 1, min(i + 2048, len(code))):
                w = int(code[k])
                if w & 0xfffffbff == 0xd65f0bff or w == 0xd65f03c0:       # retab, ret
                    break
                if w & 0xffe0fc00 in (0x9bc07c00, 0x9b007c00) and r in (w >> 5 & 31, w >> 16 & 31):
                    uses += 1
                    if w & 0xffe0fc00 == 0x9bc07c00:
                        after = next((j for j in range(k, k + WINDOW) if int(code[j]) & 0xfc000000 == 0x94000000), None)
                        if after is None or not any(start + 4 * j in self.fix for j in range(k - 4, after)):
                            self.stop(start + 4 * k, 'the constant is used for another division')
                elif touches(w, r) and w & 0x3a000000 != 0x28000000:
                    break
            if uses % 2:
                self.stop(start + 4 * i, f'{uses} uses of the constant')

    def reciprocals_in(self, start, code):
        """x * 3 / 125: add x, x, x, lsl #1, then either of the two reciprocals of 125 the compiler makes."""
        up, down = self.new[::-1]
        forms = {
            # (n - h) / 2 + h, then >> 6, h = n * M / 2^64: a factor of (2^64 + M) / 2^71 on n = 3 * x
            (0xbe77, 0x1a9f, 0xdd2f, 0x0624): (True, 6),
            # n * M / 2^64 >> 4
            (0xf7cf, 0xe353, 0x9ba5, 0x20c4): (False, 4),
        }
        factor = Fraction(up, down) / 3
        for low, (long, shift) in ((k, v) for k, v in forms.items()):
            hits = ((code & 0xffffffe0) == (0xd2800000 | low[0] << 5)).nonzero()[0]
            for i in map(int, hits):
                va = start + 4 * i
                if self.cache.image(va) not in RECIPROCAL:
                    continue
                words = [int(w) for w in code[i - 1:i + 10]]
                r = words[1] & 31
                if [w & 0xffffffff for w in words[2:5]] != [0xf2a00000 | low[1] << 5 | r, 0xf2c00000 | low[2] << 5 | r, 0xf2e00000 | low[3] << 5 | r]:
                    self.stop(va, 'the reciprocal is loaded in an unknown way')
                triple = words[0]
                if triple & 0xffe0fc00 != 0x8b000400 or triple >> 5 & 31 != triple >> 16 & 31:
                    if self.cache.image(va) != 'CoreMIDI':
                        self.others.append(va)                          # x / 125 * 3, for values past 2^64 / 3 only
                    continue
                # The last step is a shift of its own or the shifted operand of an add.
                last = next(k for k in range(5, 11) if words[k] & 0xffc0fc00 == 0xd340fc00 and words[k] >> 16 & 63 == shift
                            or words[k] & 0xffe00000 == 0x8b400000 and words[k] >> 10 & 63 == shift)
                own = words[last] & 0xffc0fc00 == 0xd340fc00
                if long:
                    grown = next(s for s in range(shift, 20) if factor * 2**(65 + s) >= 2**64)
                    magic = round(factor * 2**(65 + grown)) - 2**64
                else:
                    grown, magic = shift, -(-(factor * 2**(64 + shift)).numerator // (factor * 2**(64 + shift)).denominator)
                assert 0 < magic < 2**64
                change = {k + 1: with_imm16(words[k + 1], magic >> 16 * k & 0xffff) for k in range(4)}
                if grown != shift:
                    change[last] = words[last] + ((grown - shift) << (16 if own else 10))
                source, base = triple >> 5 & 31, 7
                for value in SAMPLES + ([v << 4 | 5 for v in SAMPLES] if long else []):
                    for constants, want in (({}, value * 3 // 125), (change, value * up // down)):
                        x = [0xbad0000000000000 + 0x1111 * k for k in range(32)]
                        x[source] = value
                        if not own:
                            x[words[last] >> 5 & 31] = base if words[last] >> 5 & 31 != source else value
                        plus = 0 if own else x[words[last] >> 5 & 31]
                        for k in range(last + 1):
                            if step(constants.get(k, words[k]), x) is not True:
                                self.stop(va, f'unknown instruction {words[k]:#x}')
                        if x[words[last] & 31] != want + plus:
                            self.stop(va, f'{value}: {x[words[last] & 31]} instead of {want + plus}')
                other = self.jumped_into(code, start, i, i - 1 + last)
                if other:
                    self.stop(va, f'{other:#x} jumps into it')
                for k, w in change.items():
                    self.put(va + 4 * (k - 1), words[k], w)
                self.kinds[f'* 3 / 125 by a reciprocal, {self.cache.image(va)}'] += 1

    def numbers_in(self, start, code):
        pairs = {'24000000.0': (24e6, float(self.hz)), '1/24000000.0': (1 / 24e6, 1 / self.hz), '125/3': (125 / 3, 1e9 / self.hz)}
        doubles = code[:len(code) & ~1].view(np.uint64)
        bits = lambda v: struct.unpack('<Q', struct.pack('<d', v))[0]
        for text, (old, new) in pairs.items():
            for i in ((doubles >= bits(old) - 2) & (doubles <= bits(old) + 2)).nonzero()[0]:
                va = start + 8 * int(i)
                name = self.cache.image(va)
                if name not in NUMBERS:
                    self.left[f'{text} in {name}'] += 1
                    continue
                for k in (0, 32):
                    a, b = int(doubles[i]) >> k & 0xffffffff, bits(new) >> k & 0xffffffff
                    if a != b:
                        self.put(va + k // 8, a, b)
                self.kinds[f'{text}, {name}'] += 1

    def run(self):
        self.kept, self.others, self.left = [], [], Counter()
        # __udivti3: the one function that calls with a divisor of (3, 0) reach from CoreAudio.
        reached = Counter()
        for start, _, _, _, code in self.cache.files:
            for i in ((code & 0x7fffffff) == (0x52800002 | 3 << 5)).nonzero()[0]:
                i = int(i)
                if self.cache.image(start + 4 * i) != 'AudioSession':
                    continue
                words = [int(w) for w in code[i:i + 4]]
                if words[1] in (0xd2800003, 0x52800003) and words[2] & 0xfc000000 == 0x94000000:
                    reached[stub_target(self.cache, branch_target(start + 4 * (i + 2), words[2]))] += 1
        if len(reached) != 1 or self.cache.image(next(iter(reached))) != 'libcompiler_rt.dylib':
            raise SystemExit(f'__udivti3 not found: {reached}')
        self.divisions = set(reached)
        for start, _, _, _, code in self.cache.files:
            self.divisions_in(start, code)
            self.reciprocals_in(start, code)
            self.numbers_in(start, code)
        self.kept_constants()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('source', type=Path)
    p.add_argument('target', type=Path)
    p.add_argument('cache', type=Path, nargs='?')
    p.add_argument('--earlier', type=Path)
    p.add_argument('--hz', type=int, default=19_200_000)
    p.add_argument('--list', action='store_true')
    a = p.parse_args()
    if bool(a.cache) == bool(a.earlier):
        p.error('either DYLD_CACHE_DIR or --earlier')
    if a.earlier:
        tables = pack_entries(a.earlier.read_bytes(), tables=True)
        if not tables:
            raise SystemExit(f'{a.earlier} has no table')
        write(a.target, pack_entries(a.source.read_bytes()) + tables)
        print(f'{a.target}: the table of {a.earlier}, {len(tables)} cache files')
        return
    cache = Cache(a.cache)
    finder = Finder(cache, a.hz)
    finder.run()
    for va, old, new, why in OTHERS:
        found = int(cache.words(va, 1)[0])
        if found != old:
            raise SystemExit(f'{va:#x} ({why}): {found:#x} instead of {old:#x}, another build of visionOS?')
        finder.put(va, old, new)
        finder.kinds[why] += 1
    if a.list:
        for kind, n in sorted(finder.kinds.items()):
            print(f'{n:4} {kind}')
        print('left alone:', ', '.join(f'{k} ({n})' for k, n in sorted(finder.left.items())))
        print('left alone, reciprocals for values past 2^64 / 3:', ' '.join(map(hex, finder.others)))
    by_file = {}
    for va, (old, new) in finder.fix.items():
        start, _, offset, path, _ = cache.region(va)
        by_file.setdefault(path, []).append((offset + va - start, old, new))
    entries, added = [], 0
    for e in pack_entries(a.source.read_bytes()):
        entries.append(e)
    for path, words in sorted(by_file.items()):
        data = memoryview(np.memmap(path, np.uint8, 'r'))
        offset, size = pack.signature_of(path, data)
        cd = pack.best_directory(path, memoryview(bytes(data[offset:offset + size])))
        cdhash = hashlib.new(pack.HASHES[cd[37]][0], bytes(cd)).digest()[:20]
        table = b''.join(struct.pack('<QII', *w) for w in sorted(words))
        name = f'native4k/{cdhash.hex()}.fix'.encode() + b'\0'
        entries.append(struct.pack('<IIQQ', len(name), 0o644, len(table), len(table)) + pack.pad(name) + pack.pad(table))
        added += 1
    write(a.target, entries)
    print(f'{a.target}: clock at {a.hz} Hz, {len(finder.fix)} words in {added} cache files, {sum(finder.kinds.values())} places')


def write(target, entries):
    body = b''.join(entries)
    out = b'NGPUADD2' + struct.pack('<IIQ', len(entries), 0, 24 + len(body)) + body
    if len(out) > pack.LIMIT:
        raise SystemExit(f'addon would be {len(out) >> 20} MiB; the loader takes at most {pack.LIMIT >> 20} MiB')
    target.write_bytes(out)


def pack_entries(addon, tables=False):
    """The addon's entries without an earlier table of this script, or only that."""
    if addon[:8] != b'NGPUADD2' or struct.unpack_from('<Q', addon, 16)[0] != len(addon):
        raise SystemExit('ADDON_IN is not a make-gpu-addon.py addon')
    at, out = 24, []
    for _ in range(struct.unpack_from('<I', addon, 8)[0]):
        name_bytes, _, _, packed = struct.unpack_from('<IIQQ', addon, at)
        end = at + 24 + ((name_bytes + 7) & ~7) + ((packed + 7) & ~7)
        name = addon[at + 24:at + 24 + name_bytes - 1]
        if (name.startswith(b'native4k/') and name.endswith(b'.fix')) == tables:
            out.append(addon[at:end])
        at = end
    return out


if __name__ == '__main__':
    main()
