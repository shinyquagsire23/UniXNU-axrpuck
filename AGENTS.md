# Agent instructions

This repository owns the XREAL Android XR Puck (`axrpuck`) board: memory reservations, CPU
selection, component selection, storage policy and packaging. Shared niobe resources belong
in `UniXNU-niobe-common`.

Hard rules (the puck has no EDL recovery; fastboot is the only way back):

1. Android stays the default boot. Test images go through `fastboot boot` only. Never flash
   `boot`, `vendor_boot`, `init_boot`, `dtbo`, `vbmeta` or any firmware partition, and never
   change the GPT.
2. The internal storage (UFS) is used by default since 2026-12-27 (`ufs=5`; `ufs=0` leaves it alone), but
   nothing is written there unless `kArea` already holds Data; only `ufs=3` and `6` begin to write, and `6` only after
   `scripts/storage/area.cpp` has released the area from Android (`SHRINK.md`): on a puck that was not shrunk it is Android's live data. Only the `rawdump` and `testparti` extents
   and `kArea` may be used. Reading was allowed on 2026-12-27, and writing to 64 MiB in the middle of
   `testparti` (`kWritten`, `ufs=3`), and the last 64 GiB of `userdata`, behind the end of Android's shrunken
   filesystem (`kArea`, `ufs=5` and `6`: visionOS's Data); another area needs a new decision. No other extent, no GPT, no RPMB, no flags,
   attributes or descriptors of the storage chip are ever written. (Besides reads and writes,
   one request wakes the chip from power-down and one empties its write cache.) The driver
   (`package/AxrpuckUfs.cpp`) holds no code for a command it may not send.
3. No writes to PMIC, SPMI or QFPROM without a reviewed reason. SCM calls are allowed when their effect is known:
   name the Linux/KGSL caller and say what the call changes and whether it lasts past a reset (user, 2026-12-16). That
   covers firmware loads on a remote processor (PAS init/mem-setup/auth-and-reset/shutdown, e.g. SoCCP, ADSP or the GPU
   zap shader) and per-boot configuration such as the GPU's GPU_INIT_REGS and CP SMMU aperture calls. Calls that blow
   fuses or change persistent secure configuration (PIL debug policy, anti-rollback, secure boot state) still need a
   reviewed reason.

Read these UniXNU pages before editing:

1. [Port a device](https://unixnu.com/porting/steps)
2. [Device repositories](https://unixnu.com/porting/device-repository)
3. [UEFI firmware](https://unixnu.com/porting/uefi-firmware)
4. [Device trees](https://unixnu.com/porting/device-tree)

Run from the UniXNU checkout:

```sh
./unixnu defconfig axrpuck_defconfig -D ../UniXNU-axrpuck
./unixnu status --json -D ../UniXNU-axrpuck
python3 scripts/porting-record.py check --device ../UniXNU-axrpuck
```
