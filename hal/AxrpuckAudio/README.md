# AxrpuckAudio.driver

The CoreAudio HAL device of the puck on visionOS (boot argument `aud=1`): one speaker, UID `PuffinOutput`, 48 kHz, four Float32
channels, which VirtualAudio builds its speaker route on. It takes the mix in real time, folds it to stereo, measures it and, with
the boot argument `dpaud=1` or `2`, writes it to the ring (`package/AxrpuckAudioRing.h`) that `package/AxrpuckDpAudio.cpp` plays over
DisplayPort through the audio DSP; without it, the device is a clocked null sink. `package/AxrpuckAudio.cpp` is the kernel service it
opens (host clock constant, console lines, the ring). The ring adds about 80 ms that the device does not report as latency yet.

The second device is the glasses' microphones, UID `Digital Mic`, the one name under which VirtualAudio makes a built-in microphone of a device it does not know. The
glasses send four channels at 16 kHz over USB: two microphones on each side, as they are (channels 1 and 2 are alike, 3 and 4 are, the two pairs hardly; no
reference of the speakers). `package/AxrpuckGlassesUsb.cpp` puts them into a second ring (`package/AxrpuckMicRing.h`) and has them on only while that ring is wanted.
visionOS's one route plays and records at once, so the input runs whenever there is sound; the plug-in therefore asks MediaExperience four times a second who records,
and wants the ring only then. The first half second of a recording is silent. The driver's log says `microphones on` and `off`. `AxrpuckMicReader.c` makes 48 kHz of the four channels' mean, 12 ms behind, more after a gap. An image with `mic-test=1` keeps them on and prints their levels and
products every 5 s, never sound.

Ported from vphone-cli's VirtIOSound plug-in (https://github.com/Lakr233/vphone-cli, MIT, `LICENSE.vphone-cli`):

- `VPVirtIOSoundClock.[ch]`, `VPVirtIOSoundAudioServerDriver.h` and `tests/VirtIOSoundClockTests.c` are unchanged copies.
- `AudioServerDriver.tbd` is the same stub for the visionOS target.
- `AxrpuckAudioMix.[ch]` and `AxrpuckAudioPlugin.m` are derived: the virtio transport, resampler, its microphone, host latency and the
  other guests' branches are gone, the sink and the kernel service are new.

Build with `scripts/build-axrpuck-audio.py`, which also makes the VirtualAudio delta and the tuning file from the mounted OS volume.
Nothing made from Apple's files belongs in Git.
