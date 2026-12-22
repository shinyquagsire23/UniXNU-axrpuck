# UniXNU-axrpuck

UniXNU device repository for the XREAL Android XR Puck (Aura), Qualcomm SXR2330P (`niobe`).

## Status

visionOS 27.2.1 (24N124) boots to the Home View over DisplayPort, with trackpad, buttons, GPU rendering and USB
Ethernet. It is tethered: the image is RAM-booted, and a host serves root and Data over USB. There is no audible
sound, Wi-Fi, Bluetooth or on-device storage yet, and the glasses are not driven. `porting.toml` has the state of
each area.

## Boot model

- Android stays the default boot; UniXNU is RAM-booted with `fastboot boot`.
- The stock ABL rejects a ramdisk in `boot.img` and `vendor_boot` must stay stock, so the
  payload is appended to the kernel blob, and the firmware's `PuckPlatformPeiLib` hands it to
  `UniXNURamDiskDxe` through an FDT copy.
- No UART: firmware output goes to the RAM mailbox at `0xc1500000`.

## Inputs

| Input | Value |
|---|---|
| SoC | `UniXNU-niobe-common` (local feed during bring-up) |
| OS profile | `visionos-27.2.1-24N124` (UniXNU `profiles/os`; kernel collection from iPadOS 27.0.1, 24A446) |
| Firmware | `uefi-axrpuck` (Mu-Silicium + NiobePkg + axrpuckPkg) |
| Firmware blobs | none |

## Build

```sh
cd ../UniXNU
./unixnu defconfig axrpuck_defconfig -D ../UniXNU-axrpuck
./unixnu status --json -D ../UniXNU-axrpuck
```
