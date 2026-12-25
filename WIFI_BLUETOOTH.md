# Wi-Fi and Bluetooth: preliminary port

State of 2026-12-25: both radios work from visionOS's Settings on the puck (`wifi=6`, section 8; `bt=5`, section 9). Settings lists the
Wi-Fi networks around and joins one with its password (WPA2; pages load in Safari). Its Bluetooth switch goes off and on again and scans;
headphones pair and play sound, an iPhone does not pair. After a boot the known network is found but not joined by itself. Without the boot arguments below the drivers do nothing.

Marks: **read** = taken from the source named; **inferred** = follows from it, not stated there; **unknown** = only a device boot (or the
user) can tell. "DT" is the puck's live Android device tree, `captures/platform/niobe_live.dts` in the workspace (not in Git), with its
line. C files without a path are Qualcomm's public kernel sources for niobe: `pci-msm.c`, `crm.c`, `cnss_pci.c`, `btpower.c`,
`gcc-niobe.c`, `pinctrl-niobe.c`, `niobe.c` (interconnect), `msm-arm-smmu-niobe.dtsi`. They are GPL and were read for behaviour, not copied.

## 1. The chip and its wiring

One chip carries both radios: Qualcomm WCN7850 hw2.0 ("kiwi_v2", "Hamilton"), PCI ID 17cb:1107.

| What | Value | Source | Mark |
| --- | --- | --- | --- |
| Chip | `qcom,cnss-kiwi`, supported ID 0x1107; Android's log says `kiwi_v2` | DT 27535-27573; `puck_dmesg_2026-12-12.txt`:105 | read |
| hw2.0 | the only revision cnss2 accepts for this name | `cnss_pci.c` 3927 | read |
| PCIe | root complex 0: PARF 0x1c00000, PHY 0x1c06000, DBI 0x60000000, iATU 0x60001000, configuration 0x60100000, memory 0x60300000 + 0x1d00000 | DT 18586-18660 | read |
| Cold at start | `qcom,boot-option` 1: the WLAN driver starts the link; our UEFI has no PCIe driver | DT 18586-18660 | inferred |
| PERST, WAKE, CLKREQ | GPIO 0, 1, 126 (function 1) | DT 18599-18600; `pinctrl-niobe.c` 2415 | read |
| WLAN_EN | GPIO 31, high, pull-up, 16 mA; off: low, pull-down, 2 mA | DT 9672-9704, 27566 | read |
| BT_EN | GPIO 33; off: low, pull-down, 2 mA | DT 9656-9670, 27430 | read |
| SW_CTRL | GPIO 32 (input), WLAN SW_CTRL GPIO 34 | DT 27428, 27565-27568 | read |
| Reference clock | no clock or enable pin in the DT for either radio | DT 27411-27435, 27535-27573 | read; its source is unknown |
| Interrupts | legacy SPI 140, 149-152; MSI: SPI 768-799 through the doorbell 0x17210040, **not** SM8550's SPI 141 | DT 18586-18670 | read |
| Stream IDs | BDF 0:0.0 = 0x1480, 1:0.0 = 0x1481; `dma-coherent` | DT 18586-18660 | read |
| Bluetooth UART | `hsuart0` = QUP 3 engine 2, 0xc88000, SPI 73; wrapper 0xcc0000, stream 0x123, bus addresses 0x40000000 + 0x10000000 | DT 408, 12807, 12903 | read |
| that Bluetooth is on it | only four-wire UART, wake-up byte 0xfd (the controller's protocol) | DT 12903-12920 | inferred |
| UART pins | CTS 44, RTS 45, TX 46, RX 47, function 1 | DT 6302-6420 | read |

Rails (RPMh, `package/AxrpuckWcn.h`; the larger minimum of the two radios). All are shared with other parts of the board, so the code never
votes them off:

| Rail | mV | Wi-Fi / Bluetooth use (DT 27540-27551 / 27413-27426) | Regulator, DT line |
| --- | --- | --- | --- |
| `ldob3` | 1200, HPM | io12 / 12-io | 1786 |
| `smpd5` | 852 | vdd-wlan / - | 2176 |
| `smpd6` | 976 | aon / aon, dig, rfaOp8 | 2190 |
| `ldob7` | 1800, HPM | dig / 18-aon | 1858 |
| `smpb1` | 1864 | rfa1 / rfa2 | 1736 |
| `smpb2` | 1350 | rfa2 / rfa1 | 1750 |

Order: Wi-Fi: rails, WLAN_EN high, 1 ms, PCIe. Bluetooth (`btpower.c` 646-770): rails, BT_EN low 50 ms, 100 ms more when WLAN_EN is low,
BT_EN high, 50 ms. Two things of the DT are unused because public cnss2 does not use them either: `wcal-pbs-supply` and `xo_calib_reg`.

**PCIe differs from SM8550.** The PCIe resource manager ("CESTA": CRM 0x1d01000, state manager 0x1d07000) owns the controller's clocks,
core power domain and votes. Software loads the state manager's program (DT `qcom,pcie-sm-seq`), asks the CRM for a level and waits
(`pci-msm.c` 3791, 3977, 6271; `crm.c` 473-541, 728). Software keeps the PHY's power domain (vote 0x15214c bit 3) and one bus clock.

## 2. What was there, what this adds

There before: RPMh and command-database access (`AxrpuckAdsp.cpp`), private SMMU domains (`AxrpuckSmmu`), SPI interrupts, file loading from the
add-on. Missing: everything of PCIe, the UART, and the radio drivers.

| File | Does |
| --- | --- |
| `package/AxrpuckWcn.h` | all computations, without hardware access; host-tested |
| `package/AxrpuckWcnPower.cpp` | rails, pins, clock votes, DMA domains |
| `package/AxrpuckPcie.cpp` | CRM, state manager, PHY, link, stream table, configuration space, BAR 0 |
| `package/AxrpuckPcieTables.h` | PHY and state-manager tables, generated from the DT by `scripts/make-axrpuck-pcie-tables.py` |
| `package/AxrpuckWifi.cpp`, `package/AxrpuckBluetooth.cpp` | the steps below, and the glue to the two drivers |
| `scripts/axrpuck_wireless.py` | builds these; links the drivers only if `AXRPUCK_ATH12K` / `AXRPUCK_QCABT` name their checkouts |
| `scripts/stage-wireless-firmware.py` | collects the user's firmware files under the right names |

## 3. Do the upstream drivers fit?

- **[Ath12kWifi](https://github.com/UniXNU/Ath12kWifi)** (61c3fac): Linux 7.0.14's ath12k, mac80211 and cfg80211. Supports WCN7850 hw2.0. It has no
  LICENSE file; ath12k itself is BSD-3-Clause-Clear, mac80211 GPL-2.0-only,
  wpa_supplicant BSD. Settle the licence before publishing a binary.
- **[QcaBluetooth](https://github.com/UniXNU/QcaBluetooth)** (a474093): Linux's btqca (GPL-2.0-only) with a GENI UART. Supports WCN7850.
- A kernel with either linked in contains GPL-2.0 code next to Apple's: build it for yourself, do not pass it on.
- Both are kernel libraries behind a small interface, so the kext profile hardly matters to them. The **userspace** side does: upstream's
  Wi-Fi interface (UniXNU-sheng `WifiNet.cpp`) and its `bluetoothd` adapter are made for iPadOS 24A446, and the adapter is bound to the hash of
  that build's `bluetoothd`. visionOS 27.2.1 has another one, so its patch sites must be found again. For `wifid` see section 8. `bluetoothd` crash-looped here in early boots, without a controller.
- Firmware: upstream runs linux-firmware's amss (c7-00108) and saw c2-00259 hang. Whether ath12k accepts the puck's own (Android) amss is
  unknown.

## 4. Files the user has to supply

None is in the captures or in this repository. They come from **the user's own puck under Android** (root shell); they are proprietary and
stay out of Git.

| Name for us | On the puck | |
| --- | --- | --- |
| `wlan/amss.bin`, `wlan/m3.bin`, `wlan/regdb.bin` | `kiwi/amss20.bin`, `kiwi/phy_ucode20.elf` (this chip's m3 file, `cnss_pci_load_m3`; name the copy `m3.bin`), `kiwi/regdb.bin` | found on the puck |
| `wlan/board.bin` | the `bdwlan*` file Android loads (its log names it) | the chip reports board ID 0xff (chip_id 0x2), so `bdwlan.elf` by the rule of cnss2's `qmi.c`; Android's log names the same file |
| `bt/hmtbtfw20.tlv`, `bt/hmtnv20.*` | the Bluetooth firmware partition's `image` folder | names from btqca, folder inferred |

`board-2.bin` from linux-firmware is refused by the code on purpose: it holds other makers' boards, and this puck's transmit limits must be
its own. Without all four Wi-Fi files the radio firmware is not started.

    find /vendor/firmware_mnt /vendor/firmware /vendor/bt_firmware -name 'amss20*' -o -name 'm3.bin' -o -name 'regdb*' -o -name 'bdwlan*' -o -name 'hmt*'
    dmesg | grep -i bdwlan

Then `scripts/stage-wireless-firmware.py`, and `scripts/add-addon-dir.py` for `fw/wlan` and `fw/bt`. The add-on's limit is 64 MiB.

## 5. Boot arguments and state of each step

All need `adsp=2` (its thread owns the RPMh window). Default for all: off.

| Argument | Step | State |
| --- | --- | --- |
| `wifi=1` | prints clock, power and pin state; reads always-on registers, writes nothing | works |
| `wifi=2` | (a) power, link, endpoint ID; needs `wcn-allow=3` | works: endpoint 0x110717cb |
| `wifi=3` | BAR 0, DMA domain, MHI registers | works |
| `wifi=4` | (b), (c) driver: MHI boot, firmware, QMI, until "registered" (stage 4) | works: WLAN.HMT.2.0.c4-00594, about 50 MB of DMA memory |
| `wifi=5` | three ordinary scans; prints only the number of networks | works: 13, 17, 19 networks, 12.3 s each (Android saw 17) |
| `wifi=6` | instead of the scans: network interface for `wifid`, kernel control for the supplicant (section 8) | works on the puck up to the list of networks; joining not tried |
| `wifi-log` | ath12k's debug mask (decimal saves bytes of the 1000-byte command line) | printed nothing so far, not looked into |
| `bt=1` | prints pins and clocks, writes nothing | works |
| `bt=2` | (a') power, UART at 115200, version, off again; needs `wcn-allow=1` | works: SoC 0x40170200, ROM 0x200 |
| `bt=3` | (b') patch and NVM, 3.2 Mbaud, ten seconds of service, off | works: BTFW.HAMILTON.2.0.0-00827, no timeouts |
| `bt=4` | listens for LE advertisements in those ten seconds (passive, sends nothing); prints how many | works: 30 heard |
| `bt=5` | (c') the service for visionOS's own bluetoothd (section 9); needs `wcn-allow=1`, the firmware and the `bluetooth` add-on directory | works on the puck: switch off, on, scan; pairing not tried |
| `wcn-wait` | seconds the radio threads wait before anything, 5 by default; more shows the first steps in the log over USB, which starts late | |
| `wcn-allow` | 1 = rail votes, 2 = PCIe resource manager; without them the step prints the votes it would make and stops | |

Device results of 2026-12-24. The Wi-Fi driver leaves scanning and joining to a client outside it (wpa_supplicant on UniXNU-sheng); without
one it refuses to start (-16), and a scan request ends in its own 12 s timeout with 0 networks. The glue has a minimal client that only scans.
Joining a network needs the real one: section 8.

Left out, because the next step would be a guess: MSI interrupts (the driver
polls every millisecond), the link's low-power states, suspend.

Tested on the Mac: `scripts/check-wireless-host.py --dts niobe_live.dts` (computations under ASan and UBSan; tables, addresses, pins and
streams against the DT) and `scripts/axrpuck_wireless.py --tree ... --out ...` (all files compile with the kernel's flags, and the built kernel
has every outside name). A kernel with both
drivers links since the driver is built with `-Oz`: the collection has about 1 MiB between the kernel's code and its data.

## 6. For review before the first boot

Nothing here writes flash, fuses, NV, PMIC registers (SPMI) or calibration, and there are no SCM calls. "Reset" = gone after any SoC reset.

| Action | Gate | Android source | Lasts |
| --- | --- | --- | --- |
| RPMh votes: the six rails of section 1 on, at those voltages; HPM for `ldob3` and `ldob7`. RPMh takes the highest vote of all users, so nobody's voltage falls; S1B, S2B, S5D and S6D may rise to the values shown | `wcn-allow=1` | `cnss_power.c`, `btpower.c`; DT as in section 1 | until reset |
| CRM votes for PCIe 0: performance level 4 and bandwidth for MC0, SH0, SH1, SN4, ACV; on failure level 0 | `wcn-allow=2` | `pci-msm.c` 3977, `crm.c` 728, `niobe.c` 2222 | until reset or taken back |
| State manager program and start bit | `wcn-allow=2` | `pci-msm.c` 3791; DT; kernel argument `pcie_sm_regs`, DT 28 | until reset |
| PHY power domain: collapse vote off (0x15214c bit 3) | `wcn-allow=2` | DT 11787-11831 | taken back on failure |
| Clock votes in GCC 0x152008, 0x152010, 0x152018 (shared registers, changed with preemption off and read back) | `wifi=2`, `bt=2` | `gcc-niobe.c` | until reset |
| Block resets of PCIe 0 and its PHY | `wcn-allow=2` | `pci-msm.c` 6271 | - |

Not voted: the UART's "qup-core" bandwidth. If the engine reads as zero or stays silent, that is the first suspect. Not done either: an explicit RPMh
mode for S1B, S5D and S6D. UniXNU-sheng needed one on SM8550, and here the DT gives none. It is the next experiment if the link does
not train, after a review.

## 7. The first device boots

One new step per boot, with the log collected. Check the battery first. Reset by the usual way after an abort; there is no EDL.

1. **`wifi=1 bt=1`** (writes nothing). Look for `axrpuck pcie: found:` and `axrpuck bt: clock votes`. Expect the core and PHY power domains off
   (bit 31 clear). If they are on, something started the port: stop and compare with the sequence.
2. **`wifi=2 bt=2`** without `wcn-allow`: prints the plan. Expect `step 1 failed` and six `would vote` lines; compare them with section 1.
3. **`bt=2 wcn-allow=1`**. First sign: `engine firmware` with 02 in bits 15:8. Success: `controller product ... SoC 0x4017....`.
   `engine firmware` anything else (-> ENXIO): the boot firmware gave this engine no UART program; loading one needs its own review.
   `sent 0`: CTS holds, so the chip is not awake (rails, BT_EN). `sent 1, 0 bytes`: wrong UART, or no reference clock.
4. **`wifi=2 wcn-allow=3`**. Success: `endpoint 0x110717cb`. It stops at the first failed step: 3 CRM off or unknown (then our boot
   chain has to enable it; do not force it), 4 PHY power, 5-6 votes or clocks, 8 PHY not ready (reference clock), 9 no link
   (print has the LTSSM state), 10 wrong ID.
5. **`wifi=3 wcn-allow=3`**. Expect a sane MHI length and version, and an execution environment number.
6. With the drivers linked and the firmware in the add-on: **`bt=3 wcn-allow=1`**, then **`wifi=4 wcn-allow=3`**, then `wifi=5`.

Abort and do not repeat unchanged: any reset or hang right after an `axrpuck pcie:` or `axrpuck bt:` line; the picture, USB or the disk
connection failing after the rail votes; `NOT switched`; an SMMU fault (`smmu` not 0) or fault address outside the domain; `clock vote ... does
not stay`. The last line before a hang names the step. Fall back to the same kernel without the arguments.

Risks, largest first: a register read behind a stopped clock resets the SoC (each block is checked in GCC first, but the CRM's own state
can only be judged by reading it after its bus clock runs); the shared rails; GCC's vote registers being changed by another driver at the
same moment; the 1 ms polling costing CPU time.

## 8. Settings: Wi-Fi (`wifi=6`)

Read from visionOS 27.2.1's binaries (`wifid`, IO80211.framework, CoreWiFi, launchd's plists), 2026-12-25:

- Settings shows "Off" because `wifid` never starts: its job is limited to device trees with a node `wlan` (or an Apple radio's). Our device
  tree has one now, so `wifid` runs in every boot, with or without `wifi=6`.
- `wifid` has no fixed interface name. It takes the interface whose IOKit service has `IO80211InterfaceRole` = `Infrastructure`. configd names
  built-in and USB Ethernet interfaces from one list, so Wi-Fi gets the next free one: `en1` beside a USB adapter that has `en0`. We leave the
  name to configd, which keeps it by hardware address: with no adapter ever seen Wi-Fi may be `en0`, and a later adapter `en1`.
- The framework first opens the interface's user client; refused, it uses ioctls on a socket. We refuse it. Request numbers and the layouts of
  scan, association (656 bytes), scan result (0x8e8) and join event (548 bytes) are iPadOS 27's.
- The join event is longer than XNU's `kev_post_msg` takes: `patches/xnu-12377/sheng-wifi-association-event.patch`.

| File | Does |
| --- | --- |
| `package/AxrpuckWlan.cpp`, `scripts/axrpuck_net.py`, `scripts/net-ether-24A446.json` | an IOEthernetController and its interface on the original IONetworkingFamily. The collection has no symbols: every inherited entry is bound by address and checked by its pointer-authentication diversity |
| `package/AxrpuckWifiNet.cpp`, `package/WifiScan*.h` | frames and Apple80211 requests, from UniXNU-sheng |
| `package/AxrpuckWifi.cpp` | the kernel control `org.unixnu.wifi.control` |
| `scripts/build-wifi-supplicant.sh`, `userspace/wifi_supplicant_main.c` | wpa_supplicant 2.12 with Ath12kWifi's backend: open, WPA, WPA2, WPA3-SAE |

The supplicant needs no change of launchd's cache: it runs as Apple's job `com.apple.wifiFirmwareLoader`, which waits for an IOKit service named
`AppleBCMWLANCoreFirmwareLoader`. The kernel publishes one when the driver is ready. `patch-sandbox-collections.py` renames that program's
sandbox profile, as for the glasses' service.

Kernel build: `AXRPUCK_IONETWORKING` names a checkout of apple-oss-distributions/IONetworkingFamily (tag 188, revision in `axrpuck_net.py`).
A scan request may name 64 channels instead of the pinned module's 32 (`scan_limit`): Settings names about 40, and a scan of all bands takes
longer than `wifid` waits.

The log has counts and states only: no network names, no hardware or IP addresses. The supplicant writes errors only (`-qq`).

Tests on the Mac: `scripts/check-wifi-net-host.py` (UniXNU-sheng's six host tests on our files), `scripts/gen-net-ether-fixture.py --check`,
`scripts/axrpuck_wireless.py`, and the module's own `tools/test-supplicant.py`.

Device steps, all in one boot with `adsp=2 wcn-allow=3 wifi=6`, firmware and supplicant in the add-on:

| # | Expect in the log | If not |
| --- | --- | --- |
| 1 | `axrpuck wifi: stage 4` | as `wifi=4`, section 7 |
| 2 | `axrpuck wlan: controller and interface registered` | `not started:` names the class or call that failed; the driver goes on without an interface |
| 3 | `axrpuck wlan: configd named the interface en1` | configd did not take it: look for the service in the IORegistry; nothing below can work |
| 4 | `supplicant asked for: yes`, then `supplicant connects: 0` | launchd did not start the job (trust cache, sandbox line, event); start the program from the glasses' service instead |
| 5 | `axrpuck wifi-net: <6> request 1: type ...` | `wifid` is not running or does not take the interface: device tree node, `IO80211InterfaceRole` |
| 6 | Settings shows Wi-Fi on; `power set 1` | requests answered with an error just before |
| 7 | `scan request:`, then `scan result n:` lines and the list in Settings | no result within 12 s: the request named no channels, or the supplicant left |
| 8 | after a tap and the password `join: layout 656`, `join finished: module result 0` | result 4 wrong password, 1 not found, 2 timeout, 3 refused |
| 9 | `joined for n s: an IPv4 address`; `dhcp discover/offer/request/ack` in the counters | discover without offer: sending or group keys; offer without ack: receiving |
| 10 | a page loads with the USB adapter unplugged; `frames to the stack` grows, `refused 0` | routing prefers Ethernet while it is plugged in |

Results on the device (2026-12-25): steps 1 to 7 passed, Settings lists the networks around. Steps 8 to 10 passed
after two fixes: `wifid` aborted once joined because MobileGestalt had no Wi-Fi address, now published as `/chosen` `mac-address-wifi0`; and
it waited for ever on a scan of type 3 (held results only) without an end event. `wifi: eapol` lines show each handshake frame; message 1 again
after message 2 was acknowledged means a wrong password.

Start with an open or WPA2 network, then WPA3. A crash inside the family's code at step 2 or 3 means a wrong binding: boot without `wifi=6`.

## 9. Settings: visionOS's bluetoothd on this controller (`bt=5`)

Settings shows "Unavailable" when `BluetoothManager` reports no controller, that is when bluetoothd found none. bluetoothd looks for an
IOService named `marconi-bt`, then `bluetooth`, and reads `transport-encoding`, `transport-speed` and `local-mac-address` from it. `bt=5`
publishes that service in place of the listener of `bt=3` and `bt=4`.

Settings also asks MobileGestalt for `bluetooth`, which is the device tree's node `/arm-io/bluetooth`: without it the switch stays grey.
bluetoothd then takes that node and refuses it without `local-mac-address`, so the driver writes the address there too (and hides the node
below `bt=5`). MobileGestalt keeps old answers in a file until the system's version changes. On a data volume from before the node that file
has to go once; the glasses' service does it when the two contradict each other.

| Part | What it does | Made by |
| --- | --- | --- |
| Kernel: `AxrpuckBluetooth.cpp`, QcaBluetooth's `qbt_transport.c` | service `bluetooth`, kernel control `com.apple.uart.sk.bluetooth` with its channel, `kern.qbt_power_on`; powers the chip and loads its firmware on request | `AXRPUCK_QCABT` |
| `bluetoothd`, adapted | the OS volume's own with QcaBluetooth's changes for visionOS 27.2.1 (24N124); the kernel makes it from a delta at boot | `scripts/build-axrpuck-bluetooth.py` |
| `QcaBTType0.dylib`, `BlueTool` | the controller's capabilities; replaces Apple's chip loader by the sysctl | the same |

    scripts/build-axrpuck-bluetooth.py OS_ROOT QCABLUETOOTH OUTDIR
    scripts/add-addon-dir.py IN.bin OUT.bin bluetooth OUTDIR/bluetooth     # and fw/bt as in section 4
    # OUTDIR/trust.json: three --cdhash for make-ram-trust.py

QCABLUETOOTH needs `tools/native_visionos27.py` (addresses and checks for this one binary, refused by hash otherwise). The output contains
Apple data and stays out of Git. `niobe-bluetooth-addon.patch` mounts `bluetooth/lib` over `/usr/lib` and `bluetooth/bin` over `/usr/sbin`,
read-only unions, only with `bt=5` and only if the daemon could be made; otherwise the system's own stays.

The visionOS sandbox collections (which the payload kernel uses) allow what this needs, as far as reading them shows: `BTServer` has
control sockets and the channel calls 510 to 512, `/usr/lib` may be mapped, and Protobox leaves BlueTool the sysctl. A `Sandbox:` line in the log for
either program would disprove that.

Test, one boot each, with the log collected:

1. `bt=5 wcn-allow=1` without `wifi`. In this order: `niobe bridge: bluetoothd ready (0)`; `bluetooth mount /usr/lib stage 5 status 0` and the
   same for `/usr/sbin`; `axrpuck bt: service: transport 0, registry entry published`; `[bluetooth sk] connect`; `service: controller ready (0)`;
   `service: bluetoothd's channel is open`; `service: running: sent ...` with counts that grow.
2. Settings, Bluetooth: a switch instead of "Unavailable". Off and on again: `service: off`, then `controller ready (0)`.
3. Devices in pairing mode appear in the list; `running:` counts classic and LE scans. Then pair one.
4. With `wifi=5 wcn-allow=3`: Bluetooth waits for the Wi-Fi thread's `wcn-wait`, and `kern.qbt_power_on` gives up after 30 s; keep that short (5 by default).

| Sign | Meaning |
| --- | --- |
| `bluetoothd ... not made (N)` | the image lacks the directory, or the delta is for another bluetoothd; the stock daemon runs |
| `/usr/lib` mount fails | dyld or the union; boot without `bt=5` |
| bluetoothd crashes at start, "code signature" | a CDHash is missing in the trust cache |
| `controller ready` missing or `failed (N)` | power, UART or firmware: go back to `bt=3` |
| connect, but no channel; bluetoothd restarts | HCI setup; the last `service:` counts tell how far it came |

Results on the device (2026-12-25): steps 1, 2 and 4 passed, with Wi-Fi and sound in the same boot: the switch works, off and on again. In
step 3 the LE scans hear advertisements; no device in pairing mode was near, so the list stayed empty and nothing has been paired.

Fallback for all: the same image without `bt=5`; nothing is mounted and nothing is published. Not done: the chip's in-band sleep (its clock stays
on), audio over Bluetooth, link keys across boots (not looked into).
