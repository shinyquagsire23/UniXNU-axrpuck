# Hardware video codec: preliminary port

State of 2026-12-26: written and tested on the Mac, **never run on the puck**. Nothing happens without the boot argument `vpu`.

The puck's video processor (VPU) decodes and encodes H.264 and HEVC and decodes VP9 and AV1. Upstream's driver
[QcomIris](https://github.com/UniXNU/QcomIris) (3944d59) runs the same generation on the SM8550 tablet UniXNU-sheng and offers it to VideoToolbox.
This adds niobe's clocks, power and memory for it, behind steps that can be booted one at a time.

Marks: **read** = taken from the source named; **inferred** = follows from it, not stated there; **unknown** = only a device boot can tell.
"DT" is the puck's live Android device tree, `captures/platform/niobe_live.dts` in the workspace (not in Git), with its line. "ko" is the puck's own
`msm_video.ko` or `videocc-niobe.ko`. C files without a path are Qualcomm's public sources: `videocc-niobe.c`, `gcc-niobe.c`, `niobe.c` (interconnect),
`clk-alpha-pll.c`, `clk-rcg2.c`, `gdsc-regulator.c`, `msm_vidc_niobe.c`, `msm_vidc_iris3.c`. They are GPL and were read for behaviour, not copied.

## 1. The hardware

| What | Value | Source | Mark |
| --- | --- | --- | --- |
| Generation | VPU 3, Qualcomm's `iris3` variant, as SM8550; not `iris33` (SM8650) | ko: only `*_iris3` functions; `qcom,niobe-vidc` leads to `msm_vidc_init_iris3` | read |
| Pipes | 4 | `msm_vidc_niobe.c` 310; ko | read |
| Host interface | HFI generation 2 | ko | read |
| Codecs | encode H.264, HEVC, HEIC; decode those, VP9, AV1 | `msm_vidc_niobe.c` 287-288; ko | read |
| Limit | 7,833,600 macroblocks a second (8K at 60), 16 sessions | `msm_vidc_niobe.c` 297; ko | read |
| Firmware | `vpu33_4v.mbn`, PAS 9 | `msm_vidc_niobe.c` 3006-3007; ko | read |
| Firmware version | video-firmware.3.4.1-e46f8c8f, production, 2026-03-16 | `puck_dmesg_2026-12-12.txt` 2703-2706 | read |
| Firmware's memory | 0x9bb00000 + 0x800000, no-map; inside our UEFI map's `PIL_Reserved` (0x9b080000 + 0x7200000) | DT 282; `MemoryMapLib.c` 33 | read |
| Registers | 0x0aa00000 + 0xf0000 | DT 20964 | read |
| Interrupt | SPI 174, level high | DT 20963 | read |
| Streams | 0x1980 (queues, bitstreams, firmware buffers), 0x1987 (pictures), mask 0, coherent; protected content 0x1981, 0x1983, 0x1984 | DT 20973-21036 | read |
| Clock controller | 0x0aaf0000 + 0x10000 | DT 10009 | read |
| Power domains | MVS0C (controller) 0x804c, MVS0 (core) 0x80a4, whose supply is MVS0C | DT 12067, 12103 | read |
| Rails | MMCX and MXC | DT 10013-10014, 12112, 1613 | read |
| System cache | slices 2 (512 KiB) and 28 (256 KiB); not used here | ko; `package/NiobeLlcc.h` | read |
| Reset at power-on | none named | DT 20951-20970 | read |

### Differences from SM8550

| Difference | SM8550 (UniXNU-sheng) | niobe | Covered by |
| --- | --- | --- | --- |
| Streams | 0x1940, 0x1947 | 0x1980, 0x1987 | `NiobeVideo.h` |
| Sleep clock in videocc | 0x8140 | **0x8150**. 0x8140 is not a listed register here, and a read of an unlisted one resets this SoC, so upstream's `Sm8550VideoCc.c` must not run on the puck | `NiobeVideo.h`: a list of the only offsets that are ever touched |
| Lowest rate | 720 MHz | 504 MHz | table |
| Firmware region | 0x700000 | 0x800000 | constant |
| Firmware | `vpu30` | `vpu33` 3.4.1, for the same `iris3` code | **unknown** whether it accepts everything QcomIris sends |
| Reset of the bus bridge | pulsed at every power-on | the vendor's driver has none to pulse | left out |
| Second PLL and MVS1 (camera vision, "EVA") | set up as well | left alone | |
| Register presets | 0xb0088 | also 0x13030-0x13038, 0x13430-0x13438, 0xa013c (`msm_vidc_niobe.c` 2854) | not written, section 7 |
| Device windows for the firmware | none | power controller and timer, given in 0xa0024 and 0xa0028 (`msm_vidc_niobe.c` 2866, `msm_vidc_iris3.c` 296-300) | not given, section 7 |

The same on both: the VPU's registers and interrupt, the PAS id, the power domains' and core clocks' offsets, the compression layout (eight channels, 16 banks,
swizzle 0/1/1), the split of bus addresses at 0x25800000. A `static_assert` in `AxrpuckVideoIris.cpp` holds the driver's constants against niobe's.

Linux's iris driver covers everything but the last two rows and has no niobe entry; `msm_vidc` covers all of it.

## 2. Every register that is touched for power

`package/NiobeVideo.h`, `kNiobeVideoKnown`. GCC is at 0x100000.

| Register | Use | Source |
| --- | --- | --- |
| GCC 0x32004, 0x32030 bit 0 | bus and crystal clock of the block; on for good, as in Android | `gcc-niobe.c` 4504-4516 |
| GCC 0x32018 bit 0 | the VPU's memory bus clock | `gcc-niobe.c` 4152 |
| videocc 0x0000-0x0038 | PLL0: 1014 MHz (L 0x34, fraction 0xd000) and Qualcomm's settings | `videocc-niobe.c` 45-86; ko; order of `clk-alpha-pll.c` 3455, 3550 |
| 0x8000, 0x8004 | the root clock's source: PLL0, or the crystal when off | `videocc-niobe.c` 200-227; `clk-rcg2.c` 786-870 |
| 0x804c, 0x8050; 0x80a4, 0x80a8 | the two power domains and their state | DT 12067, 12103; `gdsc-regulator.c` |
| 0x8064, 0x80b8 | controller and core clock | `videocc-niobe.c` 361-417 |
| 0x8070, 0x80c4 | dividers, read only | `videocc-niobe.c` 301-329 |
| 0x80f4, 0x8124, 0x8150 bit 0 | the block's bus, crystal and sleep clock; on for good, as in Android | `videocc-niobe.c` 600-602 |

The core runs at a third of the root (`clock_source_scaling_ratio`): 338 MHz. That is the highest rate for which both rails stay at SVS. The puck's
own screen at 90 pictures a second is about 0.8 million macroblocks a second, a tenth of the limit; 4K at 60 needs about 328 MHz for the encoder
at Qualcomm's 675 cycles a macroblock over four pipes (**inferred**).

## 3. For review before the boots

Nothing here writes flash, fuses, NV or PMIC registers. "Reset" = gone after any SoC reset.

| Action | Gate | Android source | Who else uses it | Lasts |
| --- | --- | --- | --- | --- |
| RPMh vote `mxc.lvl` at NOM (256) | `vpu=1x` | `videocc-niobe.c` 78-83, 219-225 | camera, compute DSP, EVA; none of them runs under UniXNU | until reset |
| RPMh vote `mmcx.lvl` at NOM (256); SVS (128) would do for 1014 MHz | `vpu=1x` | as above; DT 1562 | camera and EVA; our display uses `dcx.lvl` instead | until reset |
| Bus vote `MM1` on | `vpu=1x` | `niobe.c` 2053 | camera, EVA | until reset |
| Memory votes `MC0`, `SH0`: at least 4 GB/s for the VPU; the largest of display, CPUs and VPU is sent, so nobody's falls | `vpu=1x` | `msm_vidc_niobe.c` 2816 | display, CPUs, GPU | until reset |
| Clocks and power domains of section 2 | `vpu=2x` | section 2 | nobody: EVA's half is not touched | domains, PLL and bus clock off after use; the five always-on clocks until reset |
| SMMU: one free context bank and two free stream entries on the apps SMMU | step 4 | DT 20973-20996 | the rest of the unit serves the display and USB; only free entries are written | until reset |
| SCM: `PAS_INIT_IMAGE`, `PAS_MEM_SETUP`, `PAS_AUTH_AND_RESET` for PAS 9 | `vpu=4x` | Linux `qcom_scm.c`, `iris_firmware.c`; the same calls start our audio DSP | - | until `PAS_SHUTDOWN` or reset |
| SCM: `MEM_PROTECT_VIDEO_VAR` (service 0x0c, command 8) with 0, 0x25800000, 0x01000000, 0x24800000: which of the VPU's bus addresses are protected content | `vpu=4x` | Linux `qcom_scm_mem_protect_video_var`; ko | - | until reset (**inferred**) |
| SCM: `SET_REMOTE_STATE` (service 1, command 0x0a) 0 or 1: the VPU's processor suspended or resumed | step 6, `vpu=4x` | Linux `qcom_scm_set_remote_state`; ko | - | until the opposite call, shutdown or reset |

A vote replaces what the same voter (the CPUs) voted before. The boot firmware may have voted `mmcx.lvl` or `mxc.lvl` higher than SVS, and that value
cannot be read back. Nothing of ours is known to depend on it, but both votes are at nominal to be on the safe side, at the price of some power.

## 4. How visionOS reaches it

All of this was read in visionOS 27.2.1 (24N124) by disassembly of its shared cache, except where marked.

- `VideoToolboxParavirtualizationSupport` is in visionOS, and VideoToolbox links it. Its guest half looks for an IOKit service
  `AppleVideoToolboxParavirtualizationDriver` and opens it. **That the service exists and opens is the only condition**: no check of model, product type
  or `kern.hv_vmm_present`, no feature flag. The answer is kept for the life of each process, so the service must be there before a program first uses VideoToolbox.
- The kernel must offer `AppleVideoToolboxParavirtualizationDriver` and `AppleVideoToolboxParavirtualizationUserClient`. QcomIris's `VtParavirt.cpp`
  has both. Selectors (0 buffers, 1 and 2 register and deregister, 3 message, 4 queue drained), notification port and queue are the same.
- The messages have the layout of `VtWire.h`: a 48-byte `vtpv` header and the `para` atoms with the same type codes. The IOSurface calls `VtHost.cpp`
  makes (lookup, lookup from a port, creating a port) have the same numbers and result layout as visionOS's.
- With the service there, VideoToolbox leaves out hardware codecs that are not paravirtualized. The software ones stay as the fallback.
- The codecs run in `videocodecd`, and in the processes with an in-process entitlement (`mediaplaybackd`, `cameracaptured`). Apple's entitlements of these
  name the user client class already, so no sandbox change is expected (**inferred**). `replayd` and WebKit's GPU process go through `videocodecd`.

## 5. What the two main uses get

**Playback.** H.264 (Baseline, Main, High at 8 bits), HEVC Main and Main 10, VP9 and AV1 up to 8192x4352. Protected (FairPlay) films of the TV app are
not covered: that needs the protected streams and a key path. Whether Safari offers VP9 and AV1 with it is **unknown**.

**Screen recording.** `replayd` writes H.264 High or HEVC Main at up to 15 or 25 Mbit/s, on visionOS with 60 pictures a second unless told otherwise.
The parts missing or weak in QcomIris's encoder path:

| Gap | Effect | Suggestion |
| --- | --- | --- |
| Takes 420v and 420f only | VideoToolbox converts BGRA first (**inferred**); its cost here is **unknown** | measure; let the compositor's capture deliver 420v |
| Each picture is copied by the CPU: 3.5 MB at 1920x1200, 0.3 GB/s at 90 | measured on 2026-12-30: 0.5 ms a picture, 17 ms of each second of a recording; mapping its surface cost more, so those stay mapped now | nothing |
| 8 bits only; `xf20` is converted, HDR lost | visionOS's "high quality" capture preference asks for 10 bits | leave that preference off |
| No rate limits, quality, look-ahead or colour description | files are valid; players must guess the colours | later |
| No multiview HEVC, no HEVC with alpha, no HEIC | spatial recordings and such stay in software | later |

## 6. What is here

| File | Does |
| --- | --- |
| `package/NiobeVideo.h` | addresses, rates, levels, and the clock and power sequences, without hardware access; host-tested |
| `package/AxrpuckVideo.cpp`, `.h` | the boot argument, the survey, the votes, steps 1 to 3 |
| `package/AxrpuckVideoIris.cpp` | the driver's board side: address space, queues, interrupt, firmware, memory; steps 4 to 7 |
| `package/AxrpuckSmmu.cpp` | new: one bank for two streams, over tables that change while it runs |
| `package/AxrpuckAdsp.cpp` | new: the firmware loader for other images, the two video SCM calls, one SCM call at a time, a third user of the memory votes |
| `scripts/axrpuck_video.py` | builds it; with `AXRPUCK_IRIS` the driver too, with `AXRPUCK_IRIS_ENCODER=1` its encoder |
| `scripts/stage-video-firmware.py` | checks the firmware copied from the puck and joins its pieces |

Tested on the Mac:

- `scripts/check-video-host.py --dts niobe_live.dts`: the sequences against a register model that rejects a wrong order, unlisted registers and SM8550's
  offset, with five injected failures; the SMMU bank; the staging script; 13 facts against the DT.
- The old and the new `AxrpuckSmmu.cpp` gave the same registers and results for 4000 random states of the unit, three streams each (a one-time comparison;
  the display and USB depend on that file).
- `scripts/axrpuck_video.py --tree ... --out ...`: everything compiles with the kernel's flags, with and without the encoder; about 135 KiB of code; the
  built kernel has every outside name. **Not tried:** linking a whole kernel. The collection has little room, and the Wi-Fi driver uses some of it.
- QcomIris's own `tools/check.sh`: everything passes up to `vthost_host`, which stops at line 1170. That test still expects a property for AV1 that the
  newest commit stopped sending on purpose; what comes after that line has not run. It needs the ArmSmmu4K kit at 83969cd. The GPU driver's
  3ba9245 is too old, so the VPU's driver gets a copy of its own under other names.

`AxrpuckVideoIris.cpp` itself was compiled but not run anywhere.

## 7. The boots

One new thing for each. The argument is one number: the last digit is the step, the digits before it what is allowed (1 rails, 2 clocks, 4 firmware).
All need `adsp=2`. The command line has 3 bytes left of 1000, and ` vpu=1` needs 6: another argument has to go first.

Before: copy the firmware from the puck under Android, read only. It is in `/vendor/firmware_mnt/image` or `/vendor/firmware` (**unknown** which),
as `vpu33_4v.mbn` or `.mdt` with `.bNN` pieces. Then `scripts/stage-video-firmware.py`, and into the add-on as `fw/vpu33_4v.mbn`.

| Boot | Does | Good | Stop when |
| --- | --- | --- | --- |
| 1. `vpu=1` | reads three GCC registers; videocc's only if its bus clock is on already; looks up `MM1`; reads the SMMU's stream entries; parses the firmware file. **Writes nothing** | `the clock controller is ...`, both streams free, file 0 | a reset; a stream that has an entry; the file does not fit |
| 2. `vpu=12` | the four votes | rc 0 for each; display, Wi-Fi and sound as before | any rc; picture disturbed |
| 3. `vpu=33` | clocks and domains on, three VPU registers read, off | `controller on`, `core on`, `off again: 0` | a named step fails: do not try another rate, compare its value with section 2 first |
| 4. `vpu=34` | the VPU's address space, queues, interrupt; the VPU stays off | `vpu: 2 streams ... live`, then 0 | display or USB disturbed; an interrupt storm |
| 5. `vpu=75` | firmware loaded, started, version, shut down | `firmware runs`, version 3.4.1, test 0 | `x0`/`x1` of a refused call: no second try with other values; a translation fault |
| 6. `vpu=76` | the same with suspend and resume | `suspended 1`, then `resumed` | resume fails |
| 7. `vpu=77`, decoder only | VideoToolbox gets the codecs | a H.264 file plays; `videocodecd` stays up | `videocodecd` crash-loops: without `vpu` everything is as before |
| 8. `vpu=77`, encoder built in | | a screen recording, first H.264 at 60 | |

The firmware is tried once for each boot in steps 5 and 6. In step 7 the driver starts it again after a system error, at most five times.

`vpu-wait=S` changes the 20 seconds before the first step, `vpu-log=1` shows the firmware's messages.

Suspects, in this order, if the firmware does not start in boot 5: the device windows that niobe's own driver gives it (power controller at 0x0aae0000, timer at
0x17421000; each a page, at 0xffae0000 and 0xffade000 of its bus), then the presets. Qualcomm's code calls the windows optional "for backward
compatibility". Mapping the timer and the power controller for the VPU is a new thing to review, so it is not prepared as a switch.

Done so far: step 1 on 2026-12-26 (image 468). GCC AHB `0x80000000`, XO `0x80000000`, AXI0 `0x80200000`: the clock controller is not clocked; `MM1` is in
the command database (unit 2350000, width 64); streams `0x1980` and `0x1987` are free; the file is 2405064 bytes, 22 segments, `0x800000` in memory.
Step 2 on 2026-12-26 (image 470): all four votes 0, display and USB as before. Step 3 on 2026-12-26 (image 471): `controller on at 1014 MHz`, `core on`,
core power `0x2`, interrupts 0 with mask `0x7f`, `off again: 0`.
Step 4 on 2026-12-26 (image 472): both streams live in bank 7, 0. Step 5 on 2026-12-26 (image 473): `firmware runs`, the initialization answered, `shut down`,
firmware test 0. The version came too late to be shown. The fault it printed (`0x400`) was none: the register names the table format even without a fault.
Step 6 on 2026-12-26 (image 474): `video-firmware.3.4.1`, suspended after the pause, resumed, shut down, 0.
Step 7 on 2026-12-26 (images 475 to 491, `vpu=77`), with changes of ours to QcomIris (key frame interval and other properties set together, HEVC level list,
encoder found by its name, answers held back while the queue is full): films of 60 pictures at 1920x1080 in H.264, HEVC, HEVC with 10 bits, VP9 and
AV1 decode to the same bytes as in software; H.264 and HEVC encode 90 of 90 pictures, at least 47.7 and 51.5 dB against the original. The Photos app plays a
recording in the right colours, and the screen recorder writes HEVC with 36 pictures a second and sound. Known: at the end of most sessions the firmware is
waited for about a second (`dfin`), without visible harm.

A player that is paused or scrubbed through decodes one frame at a time, with a `dfin` after each. Until v655 each of these closed the device session, and the next frame
opened another and decoded everything since the sync sample again (`vt N again at K (K-1 replayed)`); after 16 frames the next was dropped, and Photos crossed out its
play button. Since then the session stays open for a second (`QcomIris/tests/vthost_host.cpp`, `testVtScrub`). Each `dfin` still stopped and started the
firmware's decoder, though, and a few seeks in a row could end in three `system error 0x5000003` and no hardware video until the next start. Since v665 a picture in decode order
gets 250 ms to come out by itself, which it does, and the decoder is only drained after that.

**Screen recordings on 2026-12-30** (images 645 to 654). Three faults, none of them in the VPU:

- *Recordings without their beginning*, about every second one of half a minute. The encoder refused a picture (-12902); at any such error the recorder deletes
  its film and begins a new one. `VtParavirt.cpp` kept the surfaces of a message in a log that all programs share, so the room camera's decoder and the
  encoder overwrote each other's. Fixed in QcomIris ("a message's surfaces come from the call").
- *A picture that runs ahead of the sound* (82 s of picture to 103 s of sound at worst). `royad` makes each picture of the film with a GPU job, one after the
  other. Behind `backboardd`'s jobs of up to 22 ms it managed 29 to 34 of 36 a second, and the messages it had not read yet named buffers in which newer
  pictures were by then. The compositor now tells it of a picture only while it owes at most one (`xr/AxrpuckPace.h`; the kernel counts its jobs,
  `kern.axrpuck_recorder`). Letting its jobs interrupt others, as the compositor's do, cured it too, but cost a tenth of the GPU in switches (image 653).
- *A slow system while recording*. The compositor drew a second view for each of the 72 pictures a second, though 36 are taken (`xr/AxrpuckCapture.h`), and the
  finer depth it needs for that took a tenth of the GPU (`depth_tiles` in `xr/AxrpuckMove.metal`, 2.7 ms, now 0.03).

The kernel says every 10 s of a recording: `vt N encoding: in 351 out 351 in 10007 ms, of the film 10000 ms, …`. A film time well below the real one means
that pictures come late; `capture: told of 360 pictures, left out 12 so far` how often the recorder was behind; `vt N encoder stands` that none has come out for a second. `stage 97 failed: -1` is a picture that came without a surface or a time.

## 8. Open

- Whether firmware 3.4.1 for `vpu33` takes QcomIris's messages. The structure sizes come from Linux's SM8550 rules; the vendor uses `iris3` rules for niobe.
- Whether the firmware waits for the fence service of the SoC's control processor (`qcom,vidc,soccp-controller`, DT 20953), which does not run here. Android's log has
  `Synx Already Initialized`.
- What the boot firmware voted for MMCX and MXC, and whether it left the VPU's clocks on.
- IOSurface: visionOS's framework releases surfaces through traps, QcomIris on this kernel through selector 1. A leak would show as memory that grows
  with each played film.
- Power: the rails stay voted after the first use.

## 9. Licences

- `NiobeVideo.h`, `AxrpuckVideo*` and the scripts are BSD-2-Clause-Patent like the rest of `package/`. The register values are facts of the chip; no code of
  Linux, `msm_vidc` or UniXNU-sheng's GPL file `Sm8550VideoCc.c` is in them. `AxrpuckVideoIris.cpp` follows sheng's `VideoProbe.cpp` (BSD-2-Clause-Patent).
- QcomIris's core is GPL-2.0-only and is linked only when `AXRPUCK_IRIS` names a checkout. Such a kernel holds GPL code next to Apple's: build it for
  yourself, do not pass it on.
- The firmware is Qualcomm's and signed for this device. It stays out of Git, and out of anything that is passed on.

## Seeking in films with uneven picture times

visionOS's recorder writes times in 600ths of a second: at 36 pictures a second they are 16, 17 and 17 apart, over and over. To seek, `mediaplaybackd` looks for the next key
frame picture by picture, and asks `mediaparserd` for a table of the pictures around each. For a step backwards that table begins 15 pictures before the one asked for.
If that one does not fit in, MediaToolbox starts over with room for one group of evenly spaced pictures, but still 15 too early. With even times one group
covers them; with ours it never got there, and never returned. After ten seconds `mediaplaybackd` ended itself, and Photos showed a crossed-out play sign. Films from
elsewhere were not affected, unless their times are as uneven. One word in `scripts/add-clock-fixups.py` (`OTHERS`) makes the second try begin at the picture itself.

Measured with `tools/puck_seek` of the bring-up workspace: one step backwards in such a film did not return within 9 s, now 100 take 66 ms; a seek in a recording of the puck's own
takes 70 to 150 ms.
