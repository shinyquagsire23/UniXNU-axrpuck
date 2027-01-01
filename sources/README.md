# Sources that are in no other public repository

Most of what the puck runs is public at the revisions `unixnu.lock` and the build scripts name. These parts are changes of ours on top of
public repositories, kept here as patches until they have a home of their own:

| Name | What | Licence |
|---|---|---|
| `XnuPrelink.patch` | the prelink tool: our drivers' code, constants and data go where left-out kexts were | BSD-2-Clause-Patent |
| `Adreno830.patch` | the kernel's GPU driver: Adreno 831, 64 GiB of addresses, two rings with preemption | MIT |
| `AdrenoMetal.patch` | the older Metal driver, which still serves most apps | MIT; `bridge/` as its own licence files say |
| `QcomIris.patch` | hardware video, the VideoToolbox side | GPL-2.0 |
| `QcaBluetooth-visionos.patch` | builds the adapted `bluetoothd` for visionOS 27.2.1 | as QcaBluetooth |
| `Ath12kWifi.diff` | Wi-Fi: log lines only; the public revision works as well | GPL-2.0-only |
| `uefi-axrpuck.diff` | the boot firmware's board and SoC packages for Mu-Silicium | BSD-2-Clause-Patent |

```sh
python3 sources/fetch.py --list
python3 sources/fetch.py            # all, beside this repository; or --into DIR NAME
```

`fetch.py` clones each at its public base and applies the patch. For those that are commits it compares the result with the tree recorded in
`sources.toml`: the same tree is the same source, byte for byte. The firmware brings some large submodules, which take a while. NativeMetal needs no patch: branch `a830-merge` of <https://github.com/shinyquagsire23/NativeMetal>.
UniXNU itself: branch `axrpuck-gpu` of <https://github.com/shinyquagsire23/UniXNU>; its submodule `drivers/AdrenoMetal` names a commit that only
`AdrenoMetal.patch` makes, so clone without submodules, fetch that one and `XnuPrelink` with the script, then initialise the others. With the
public `XnuPrelink` the kernel build stops at "Unclassified native segment __DRV_EXEC".

## What the kernel build takes from the environment

| Variable | Value |
|---|---|
| `AXRPUCK_ADRENO830` | the `Adreno830` checkout (default: in `../UniXNU-niobe-common/drivers`) |
| `AXRPUCK_GPU_DEPS` | a folder with UniXNU's `ArmSmmu4K`, `AdrenoPM4` and `AdrenoMetal` at the revisions in `scripts/data/niobe-gpu-firmware.json` |
| `AXRPUCK_GPU_FIRMWARE` | the GPU's firmware from your own puck; checked against the same file |
| `AXRPUCK_IRIS`, `AXRPUCK_IRIS_ENCODER=1` | the `QcomIris` checkout (`VIDEO_CODEC.md`) |
| `AXRPUCK_ATH12K`, `AXRPUCK_QCABT`, `AXRPUCK_IONETWORKING` | the radios (`WIFI_BLUETOOTH.md`); the revisions are in `scripts/axrpuck_wireless.py` and `axrpuck_net.py` |

A kernel linked with the video or radio drivers contains GPL-2.0 code. Without those variables it builds without them.

## Not here, and why

Apple's files (from the restore image 24N124), the puck's firmware (`proprietary-files.txt`: from your own device) and the weights of the hand
tracker (`userspace/hands`) cannot be passed on.

## After a change to one of them

`git format-patch --stdout --full-index --binary BASE..HEAD > sources/NAME.patch`, the new `git rev-parse HEAD^{tree}` into `sources.toml`,
then `python3 sources/fetch.py --into $(mktemp -d) NAME`.
