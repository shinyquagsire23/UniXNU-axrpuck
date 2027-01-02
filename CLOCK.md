# The clock: 19.2 MHz, not 24

Every Apple device's timer (CNTVCT, `mach_absolute_time`) runs at 24 MHz. This board's runs at 19.2 MHz, like that of every Qualcomm board. `mach_timebase_info`
tells it correctly (625/12 ns per tick instead of 125/3), and what asks it is right: CoreFoundation, WebKit, and libdispatch, which compares the answer with
125/3 at its start and switches to general code. Other libraries of visionOS 27.2.1 have the conversion of a 24 MHz clock compiled in:

| Library | What was wrong |
| --- | --- |
| `libswift_Concurrency` | `Task.sleep`: the deadline is a time since the start, converted with 3/125. One second's sleep took one second **plus a quarter of the uptime**. |
| `AudioSession`, `libSessionUtility`, `AudioSessionServer` | The sound clock's times against the host clock: 0.8 s per second. A film follows its sound, so films ran at 80 percent and jumped ahead every 1.5 s. |
| `CoreAudio`, `AudioToolbox`, `AudioToolboxCore`, `AVFAudio`, `AudioDSPGraph`, `caulk`, `PHASE`, `libAudioDSP`, `libEmbeddedSystemAUs` | `AudioConvertHostTimeToNanos`, `AVAudioTime`, I/O cycles, time stamps of recordings. |
| `CoreMIDI`, `CoreHaptics`, `GameControllerServer` | Their event times. |

## The fix

`scripts/add-clock-fixups.py ADDON_IN ADDON_OUT DYLD_CACHE_DIR` finds the conversions in the user's own copy of the system, works out the changed words and writes
them into the GPU addon, a table per cache file, named by its CDHash. For 27.2.1 these are 337 words at 166 places in 9 files. The script runs each piece of code
before and after in a small emulator and stops at anything it does not understand; libraries left alone on purpose are listed with `--list`.

`niobe-clock-fixups.patch` finds a file's table when its signature is added and changes the words of a page right after the page passed its signature check, the way
UniXNU's `native-text-fixup.patch` does for its boot arguments. A page that is dropped and read again is checked and changed again, so every process has the right code at
any time. For that a changed page must not get its bit in the file's validation bitmap: XNU takes a page with that bit as checked and skips the step that
changes it. Until 2026-12-27 it got the bit, and the fault came back for all programs once the pages had been dropped (`vfs_purge`; low memory can do it too). The log says `clock fixups: N words for HASH` per file.

The same table takes single words that have nothing to do with the clock (`OTHERS` in the script), for code of Apple's that no program can replace from outside. So far:
holding the Crown without ARKit's tracking service, and a step backwards in a film with uneven picture times, which never returned (`VIDEO_CODEC.md`),
and an app's question for the hands at a time to come (`userspace/arkit/README.md`).

`setHostClock` in `package/AxrpuckAudio.cpp`, which changed one of these numbers at run time, finds it changed already. It stays for images without the table.

The bring-up workspace's `tools/puck_clock` is a check app: timers, `Task.sleep` on both clocks, `AVAudioTime`, and the sound clock against the host clock.

## Measured

On the puck, before and after: one second of `Task.sleep` had not come back after 30 s at 17 minutes of uptime, now 1.03 s. The sound clock against the host clock:
4.190 s in 3.352 s, now 4.201 s in 4.201 s. A 60 Hz film in Safari: about 48 pictures a second with a gap of 0.3 s every 1.5 s, now 60 with none over 0.11 s.

The first boot with the table went off without a word 169 s after its start. Two more boots of the same image did not, one of
them with the same steps. The cause is not known.

## Not covered

- Programs outside the shared cache: a scan found `AppleMIDINetworkDriver`, `AppleMIDIBluetoothDriver` and `logd`.
- `AudioPasscode` (data sent as sound), and instruments that were not read: `AppleMSG`, `MSGExternalSync`, `RealityCamera`, `SampleAnalysis`.
- Installed apps that have 24 MHz compiled in themselves.

Other boards with a 19.2 MHz timer have the same fault; script and patch hold nothing of this board but the default of `--hz`.
