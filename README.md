# UniXNU-axrpuck

UniXNU device repository for the XREAL Android XR Puck (Aura), Qualcomm SXR2330P (`niobe`).

## Status

Bring-up. The Mu-Silicium firmware (`uefi-axrpuck`) runs on the device from `fastboot boot`,
logs to a RAM mailbox, finds a FAT payload appended to the boot image, and chainloads
Android afterwards. XNU has not been entered yet. See `reports/` and `porting.toml`.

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
| OS profile | `ipados-27.0.1-24A446` (stand-in for visionOS 24N124) |
| Firmware | `uefi-axrpuck` (Mu-Silicium + NiobePkg + axrpuckPkg) |
| Firmware blobs | none |

## Build

```sh
cd ../UniXNU
./unixnu defconfig axrpuck_defconfig -D ../UniXNU-axrpuck
./unixnu status --json -D ../UniXNU-axrpuck
```
