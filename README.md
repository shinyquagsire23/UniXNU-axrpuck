# UniXNU-axrpuck

UniXNU device repository for the XREAL Android XR Puck (Aura), Qualcomm SXR2330P (`niobe`).

## Status

visionOS 27.2.1 (24N124) runs with the glasses as its display, in stereo at 72 Hz, or on a 1080p monitor: head tracking in six degrees of
freedom, hand tracking, GPU rendering, environments, sound, hardware video, Wi-Fi, Bluetooth, trackpad and buttons. System and Data are on the
puck's own storage, in space that Android has given up (`SHRINK.md`); the image is RAM-booted from a host each time, and Android stays the default.
`porting.toml` has the state of each area.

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

The GPU driver, hardware video and the boot firmware are not in public repositories of their own yet: `sources/README.md` has them as
patches, a script that fetches them, and what the kernel build takes from the environment.

```sh
cd ../UniXNU
./unixnu defconfig axrpuck_defconfig -D ../UniXNU-axrpuck
./unixnu status --json -D ../UniXNU-axrpuck
```
