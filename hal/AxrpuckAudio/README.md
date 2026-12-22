# AxrpuckAudio.driver

The CoreAudio HAL device of the puck on visionOS (boot argument `aud=1`): one speaker, UID `PuffinOutput`, 48 kHz, four Float32
channels, which VirtualAudio builds its speaker route on. It takes the mix in real time, folds it to stereo, measures it and, with
the boot argument `dpaud=1` or `2`, writes it to the ring (`package/AxrpuckAudioRing.h`) that `package/AxrpuckDpAudio.cpp` plays over
DisplayPort through the audio DSP; without it, the device is a clocked null sink. `package/AxrpuckAudio.cpp` is the kernel service it
opens (host clock constant, console lines, the ring). The ring adds about 80 ms that the device does not report as latency yet.

Ported from vphone-cli's VirtIOSound plug-in (https://github.com/Lakr233/vphone-cli, MIT, `LICENSE.vphone-cli`):

- `VPVirtIOSoundClock.[ch]`, `VPVirtIOSoundAudioServerDriver.h` and `tests/VirtIOSoundClockTests.c` are unchanged copies.
- `AudioServerDriver.tbd` is the same stub for the visionOS target.
- `AxrpuckAudioMix.[ch]` and `AxrpuckAudioPlugin.m` are derived: the virtio transport, resampler, microphone, host latency and the
  other guests' branches are gone, the sink and the kernel service are new.

Build with `scripts/build-axrpuck-audio.py`, which also makes the VirtualAudio delta and the tuning file from the mounted OS volume.
Nothing made from Apple's files belongs in Git.
