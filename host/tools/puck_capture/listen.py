#!/usr/bin/env python3
"""Record the sound on the puck's display port from the capture card (MS2109, "USB Digital Audio") and say what is in it.

  listen.py [SECONDS] [OUT.wav]     default 3 s, tmp/capture/audio-HHMMSS.wav

Prints, per channel, the level and the strongest tone of each second. Only that device is opened, never a microphone.
The card describes its 48 kHz stereo as 96 kHz mono: such a stream is split back into two channels.
"""
import subprocess
import sys
import time
import wave
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DEVICE = 'USB Digital Audio'


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 3
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / time.strftime('tmp/capture/audio-%H%M%S.wav')
    binary, source = ROOT / 'tmp/puck_record', Path(__file__).with_name('record.swift')
    if not binary.exists() or binary.stat().st_mtime < source.stat().st_mtime:
        subprocess.run(['swiftc', '-O', '-o', str(binary), str(source)], check=True)
    raw = out.with_suffix('.f32')
    run = subprocess.run([str(binary), DEVICE, str(seconds), str(raw)], capture_output=True, text=True, timeout=seconds + 30)
    if run.returncode:
        sys.exit(run.stderr.strip())
    rate, channels = map(int, run.stdout.split())
    said = f'{rate} Hz, {channels} channels'
    data = np.fromfile(raw, '<f4')
    raw.unlink()
    if channels == 1 and rate == 96000:
        rate, channels = 48000, 2
        data = data[:len(data) // 2 * 2]
    data = data[:len(data) // channels * channels].reshape(-1, channels).astype(float)
    with wave.open(str(out), 'wb') as w:
        w.setparams((channels, 2, rate, 0, 'NONE', ''))
        w.writeframes((data.clip(-1, 1) * 32767).astype('<i2').tobytes())
    print(f'{out}: device says {said}; {len(data) / rate:.2f} s at {rate} Hz, {channels} channels')
    for second in range(max(1, len(data) // rate)):
        part = data[second * rate:(second + 1) * rate]
        words = []
        for c in range(channels):
            x = part[:, c] - part[:, c].mean()
            rms = np.sqrt((x ** 2).mean())
            if rms < 1e-5:
                words.append('silent')
                continue
            spectrum = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
            peak = int(spectrum.argmax())
            share = spectrum[max(0, peak - 3):peak + 4].sum() / spectrum.sum()
            words.append(f'{20 * np.log10(rms):.1f} dBFS, {peak * rate / len(x):.0f} Hz holds {share:.0%}')
        print(f'  {second} s: ' + ' | '.join(words))


if __name__ == '__main__':
    main()
