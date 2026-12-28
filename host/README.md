# The Mac's side

What turns the kernel of this repository into an image, starts it on the puck, and talks to it over the USB cable. A copy, made with
`tools/puck_dev/publish.sh`, from the private workspace these scripts are used in; it is exactly what is used there, so it expects the same folders.

**The puck cannot be unbricked.** There is no EDL loader for it. Everything here starts images with `fastboot boot`, from RAM, and leaves Android
the default. Read `../AGENTS.md` first. `tools/puck_flash` is the only thing that writes to Android's side of the storage, and only to
`recovery_b`, `testparti` and `rawdump`.

## Folders

```sh
mkdir puck && cd puck
git clone --recurse-submodules=no -b axrpuck-gpu https://github.com/shinyquagsire23/UniXNU ports/UniXNU
git clone https://github.com/shinyquagsire23/UniXNU-axrpuck ports/UniXNU-axrpuck
git clone https://github.com/shinyquagsire23/UniXNU-niobe-common ports/UniXNU-niobe-common
git clone -b a830-merge https://github.com/shinyquagsire23/NativeMetal ports/NativeMetal
cp -R ports/UniXNU-axrpuck/host/{puck.sh,tools} .          # copies, not links: the scripts find the workspace by where they are
adb devices                                                # your puck's serial number goes into .puck-serial
```

The parts that are only patches: `../sources/README.md`.

## Scripts

| Here | Does |
|---|---|
| `puck.sh` | start, stop, log, apps, files, screenshots |
| `tools/puck_uefi` | `build.sh` the boot firmware, `build_xnu.sh` payload and packing, `pack.py` the Android boot image, `shim.S` its first instructions |
| `tools/puck_dev` | `kernel.sh`, `image.sh` (the whole image), `try.sh`, pointer, pictures, tests; its README lists them |
| `tools/puck_nativemetal` | the list of programs that use NativeMetal, its tests, a small `metallib` compiler |
| `tools/puck_usbdisk` | the disk and files over the cable |
| `tools/puck_capture`, `puck_port_reset`, `puck_clock` | exact pictures of the display; a stuck USB port; is the clock right? |

## What `image.sh` takes that cannot be here

| Path in the workspace | From |
|---|---|
| `/Volumes/EclipseB24N124.N301OS` | visionOS 27.2.1 (24N124), the system volume of the restore image, mounted read-only |
| `ports/UniXNU/out/ipsw/24N124` | `./unixnu`'s own download and unpacking |
| `puck_fs/bootchain/boot_b.img`, `boot_b.kernel` | the boot image of your own puck (its version field is copied) and the raw kernel inside it, which goes into the image whole |
| `tmp/iris/fw-stage`, `tmp/wifi-bt/fw-stage/out` | your puck's firmware: `../scripts/stage-video-firmware.py`, `../scripts/stage-wireless-firmware.py` |
| `tmp/wifi-bt/build-bt/stage`, `tmp/wifi-bt/build-settings/supplicant` | `../scripts/build-axrpuck-bluetooth.py`, `../scripts/build-wifi-supplicant.sh` |
| `tmp/wifi-bt/src/{Ath12kWifi,QcaBluetooth}`, `ports/QcomIris` | `../sources/fetch.py` |
| `ports/UniXNU/out/axrpuck/{gpu-userspace,royad,audio,xr}` | `../scripts/build-axrpuck-*.py`, `../xr/build.sh` |

Finished images hold Apple's files, your puck's firmware and GPL-2.0 code: they cannot be passed on either.

Nobody but us has built an image from this yet. Where a step is missing or wrong, that is a mistake worth an issue.
