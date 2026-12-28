#!/usr/bin/env python3
"""Flicker and tearing in a 60 fps capture (grab.sh --burst): mean brightness of 27 horizontal bands per frame.

Prints, per second: the lowest and highest frame level, how many frames reverse direction by more than STEP in some
band (a fade never reverses, a flicker does nearly every frame; the bands count apart because a tear in mid-screen leaves the
frame's mean unchanged), and how many frames look torn. A tear is judged against the neighbouring frames:
the bands above some line match one neighbour and the bands below it match the other, while the neighbours differ.
"""
import subprocess
import sys

BANDS, COLS, STEP, FPS = 27, 16, 8, 60


def frames(path):
    raw = subprocess.run(['ffmpeg', '-v', 'error', '-i', path, '-vf', f'scale={COLS}:{BANDS}:flags=area', '-fps_mode', 'passthrough', '-f', 'rawvideo',
                          '-pix_fmt', 'rgb24', '-'], capture_output=True, check=True).stdout
    size = COLS * BANDS * 3
    for at in range(0, len(raw) - size + 1, size):
        # The red channel is what the debug clear drives; the logo and UI are grey or white, so red covers them too.
        yield [sum(raw[at + y * COLS * 3:at + (y + 1) * COLS * 3:3]) / COLS for y in range(BANDS)]


def close(a, b):
    return all(abs(x - y) <= STEP for x, y in zip(a, b))


def torn(before, now, after):
    if close(before, after):
        return False
    return any(close(now[:cut], a[:cut]) and close(now[cut:], b[cut:]) and not close(now, a) and not close(now, b)
               for cut in range(1, BANDS) for a, b in ((before, after), (after, before)))


def main():
    seen = list(frames(sys.argv[1]))
    level = [sum(f) / BANDS for f in seen]
    reversals = tears = 0
    for start in range(0, len(seen), FPS):
        end = min(start + FPS, len(seen))
        inner = range(max(start, 1), min(end, len(seen) - 1))
        r = sum(1 for i in inner if any((b - a) * (c - b) < 0 and min(abs(b - a), abs(c - b)) > STEP
                                        for a, b, c in zip(seen[i - 1], seen[i], seen[i + 1])))
        t = sum(1 for i in inner if torn(seen[i - 1], seen[i], seen[i + 1]))
        reversals, tears = reversals + r, tears + t
        print(f'{start // FPS:4d}s level {min(level[start:end]):5.1f}..{max(level[start:end]):5.1f} reversals {r:2d} torn {t:2d}')
    print(f'{len(seen)} frames: {reversals} reversals, {tears} torn: {"FLICKER" if reversals > 5 else "steady or fading"}')


main()
