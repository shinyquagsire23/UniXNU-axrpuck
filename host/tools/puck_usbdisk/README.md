# puck_usbdisk: a Mac-served disk for the puck's XNU (UXBK)

The puck's debug USB link (port1, `1209:316d`, serial `QcomXnuUsbDebug`) carries a second function when the kernel boots
with `qcom-usb-block=1`: a vendor bulk interface that lets XNU use a disk image **on the Mac** as a read-write block
device. Only the Mac's file is the backing store. UniXNU never touches the puck's UFS for this.

```
 XNU (puck)                                                   Mac
 IOMedia/APFS ─ IOBlockStorageDriver ─ QcomUsbBlock           puck_usbdisk.py ─ image (+ overlay)
                                         │ qcom_usb_block_*        │ pyusb/libusb, interface 2 only
                                         └ DWC3 EP3 IN/OUT ═══ USB ═╝
                                   CDC-ACM console on interfaces 0-1 continues unchanged (/dev/cu.usbmodem*)
```

With `--frames DIR` the same link carries pictures of the puck's display to the Mac: the control command `FRAME` (console socket) asks,
the kernel copies the scanout and sends it in pieces between two disk requests, and the daemon writes `DIR/frame-<id>.ppm`.
`tools/puck_capture/usbgrab.py` does all of it, and `tools/puck_capture/grab.sh` uses it by itself while such a daemon runs.
Kernels from before v220 refuse a daemon with `--frames`.

With `--apps DIR` the puck can fetch one waiting file, `DIR/waiting.pkg`, and report on it (`DIR/report-<id>.txt`): apps to install, see
`userspace/apps` in UniXNU-axrpuck. The puck asks; older kernels never do, and a daemon without the option refuses.

## Files

| file | what |
|---|---|
| `puck_usbdisk.py` | the daemon: finds the puck, claims interface 2 only, serves requests, reattaches after resets |
| `uxbk.py` | protocol codec, `Disk` (raw image), `CompositeDisk` (several files as APFS partitions of a synthesized GPT disk), `Overlay` (copy-on-write), `Server`, statistics |
| `test_uxbk.py` | self-test with no USB: a fake puck over an in-memory transport, composite GPT/overlay checks plus `gpt -r show`, a cross-check of `uxbk.py` against the kernel's `UxbkProtocol.h`; `--macos` adds an hdiutil/diskutil check |
| `make_data_container.sh` | makes a sparse raw APFS container with one Data-role volume, for `--part DATA=...` |
| `conformance.c` | the small C driver of that cross-check (compiled by the test) |
| `images/uxbk-test.img` | 64 MiB raw GPT + APFS volume `UXBKTEST` holding `hello.txt` and `random-1MiB.bin` (hashes in `images/uxbk-test.files.sha256`) |

## Run

1. Self-test (no device needed). It also runs from the module's `tests/check.py`. `--macos` additionally runs
   `make_data_container.sh` and attaches a composite disk with hdiutil (`-nomount`, read-only) to check it with diskutil.

       python3 tools/puck_usbdisk/test_uxbk.py [--macos]

2. Start the daemon before or after the puck boots. It waits and attaches whenever the puck shows up:

       # Safest: the image stays pristine and writes go to the overlay. Delete the overlay and the .bitmap file to drop them.
       python3 tools/puck_usbdisk/puck_usbdisk.py tools/puck_usbdisk/images/uxbk-test.img \
           --overlay /tmp/uxbk-test.overlay --log tmp/puck_usbdisk.log
       # or --read-only, or neither (then the image itself is written)

   At startup it prints `first MiB crc32 72538232` for the test image. The kernel self-test (`qcom-usb-block-selftest=1`)
   prints the same number when the data path is correct.

3. Boot the image from fastboot. It runs from RAM only and writes nothing:

       fastboot boot tools/puck_uefi/out/axrpuck-xnu11.img

4. Watch the console in a second terminal, the same way as before (`collect-xnu-usb.py` finds the tty through ioreg).
   Expected lines:

       QCOM XNU USB UXBK interface 2 (EP 0x03/0x83) state=1 composite fifo3=...
       QCOM USB BLOCK: window 66 pages pa=0x...  iova=0x90010000 attach=0
       QCOM USB BLOCK: waiting for the host (tools/puck_usbdisk) on interface 2
       QCOM USB BLOCK: host image "uxbk-test.img" 67108864 bytes (131072 sectors of 512) read-write (overlay), max transfer 131072
       QCOM USB BLOCK selftest: read 2048 sectors crc32=72538232 in N ms
       QCOM USB BLOCK selftest: identical rewrite of LBA 0 + flush + read-back passed (status 0)
       QCOM USB BLOCK: device registered
       QCOM USB BLOCK registry: depth 0 IOBlockStorageDriver size=0
       QCOM USB BLOCK registry: depth 1 IOMedia bsd=diskN size=67108864
       ...  IOGUIDPartitionScheme / IOMedia bsd=diskNs1 / AppleAPFSContainer / ... AppleAPFSVolume bsd=diskMs1

   On the puck the BSD names are `diskN` for the whole disk, `diskNs1` for the GPT partition, and `diskMs1` for the
   synthesized APFS volume. N is the next free unit after `md0`, usually disk1 for the disk and disk2s1 for the volume.

## Composite disk: full iPadOS over the bridge

One virtual GPT disk built from several files, each one an Apple APFS partition (type
`7C3457EF-0000-11AA-AA11-00306543ECAC`) mapped 1:1 onto a raw APFS container: IPSW `.dmg` files that are raw APFS
(`NXSB` at offset 32; not UDIF, not `.aea`) and a Data container from `make_data_container.sh`.

    puck_usbdisk.py --part NAME=FILE[:ro] [--part ...] [--overlay FILE [--rw-direct] | --read-only] [--disk-guid GUID]

```
# 1. A Data container (sparse; no sudo). Default case-sensitive like the IPSW's volumes, -i for case-insensitive.
tools/puck_usbdisk/make_data_container.sh 16g tools/puck_usbdisk/images/ipados-24A446-data.img
#    -> container_uuid ...  volume_uuid ... name 'Data' roles Data personality 'APFS (Case-sensitive)'

# 2. Serve OS + SystemOS read-only and Data, everything copy-on-write into a local overlay.
python3 tools/puck_usbdisk/puck_usbdisk.py \
    --part OS=/Volumes/ssd_ext/ipados_24A446/043-68950-668.dmg:ro \
    --part SYSOS=ports/UniXNU/out/ipsw/24A446/systemos/dec/043-69086-713.dmg:ro \
    --part DATA=tools/puck_usbdisk/images/ipados-24A446-data.img \
    --overlay tmp/ipados-24A446.overlay --log tmp/puck_usbdisk.log
```

zsh: `$VAR:ro` is the history modifier `:r` plus `o` (it strips the extension). Write `${VAR}:ro` or a literal path.

Startup prints the layout (LBA, length, name, GUID and the APFS container UUID of each part, or a warning when a part
has no APFS superblock), the image id/cookie and the first-MiB CRC.

**Layout** (512-byte sectors; N = disk sectors):

| LBA | contents |
|---|---|
| 0 | protective MBR, one 0xEE entry from LBA 1, length min(N-1, 2^32-1) |
| 1 | primary GPT header (first usable 34, last usable N-34) |
| 2..33 | primary entry array, 128 entries x 128 bytes |
| 2048 | partition 1: ceil(size1/512) sectors, 1:1 onto file 1 |
| align(previous end, 2048) | partition 2, 3, ... in `--part` order; every start is 1 MiB-aligned |
| E = align(last end, 2048), N = E + 2048 | everything not a partition reads as zeros |
| N-33..N-2, N-1 | backup entry array, backup GPT header |

All of it is synthesized in memory. A file whose size is not a multiple of 512 gets a zero-padded last sector, and
can only be served `:ro` or behind `--overlay`.

**Identity.** Partition GUID = `uuid5(NS, "partition\0NAME\0SIZE")`, disk GUID = `uuid5(NS, "disk\0" + NAME\0SIZE...)`
unless `--disk-guid` is given (NS = `6c1e8a3a-5f0b-5d3e-9a57-75786b636f6d`). The same names and sizes therefore give
the same GUIDs on every run. The image id/cookie hashes the disk GUID, and for each part its name, size, GUID and the
APFS container UUID read from its superblock (so two different Data containers of the same size differ), plus the
overlay file when one is used. Restarting the daemon on the same files keeps the cookie; changing the composition
makes the puck refuse the host until it reboots. The label is `GPT OS+SYSOS+DATA` (truncated to 24 bytes).

**Writes.**

| mode | rw part | `:ro` part, GPT area, gaps |
|---|---|---|
| no `--overlay` | written in place | EROFS; a WRITE that touches any of them writes nothing |
| `--overlay FILE` (recommended) | overlay | overlay; every base file stays pristine |
| `--overlay FILE --rw-direct` | in place (sectors already in the overlay stay there) | overlay |
| `--read-only` | EROFS | EROFS |

The overlay is a sparse file the size of the whole virtual disk (about 40 GB is fine) plus `FILE.bitmap` (one bit
per sector: 10 MB for 40 GB) and `FILE.layout` (the composition it belongs to). An overlay made for a different
layout is refused at startup. FLUSH and FUA fsync the overlay, then rewrite only the dirty 4 KiB bitmap pages.
Keep the overlay on a local disk, not on the SMB share. Delete the three files to drop the changes.

Base files may live on the SMB share (`/Volumes/ssd_ext`). Each one is opened once, read-only unless the daemon
writes it in place, and read with whole requests (up to 128 KiB) per `pread`.

## Boot-args (kernel)

| boot-arg | effect |
|---|---|
| `qcom-usb-block=1` | offer the vendor interface (composite device) and start the bridge. Without it the device is byte-identical to the CDC-only gadget and the bridge never starts |
| `qcom-usb-block-selftest=1` | before registering the device: CRC32 of the first MiB, then an identical rewrite of LBA 0 with FUA, FLUSH and read-back (the rewrite is skipped when the image is read-only) |
| `qcom-usb-block-wait=N` | hold `bsd_autoconf` up to N seconds until the device is registered. For a later root-on-bridge experiment. Not set by default |

Build flag: `CONFIG_XNU_QCOM_USB_BLOCK=y` in `configs/axrpuck_defconfig` (`-DXNU_QCOM_USB_BLOCK=1` plus the
`libQcomUsbBlock.a` force_load), together with `"build-axrpuck-usb-debug.py --usb-block"` in `board.toml` `archives`.
To build without the bridge, remove both of them and `niobe-usb-block-start.patch` from the series.

## Protocol (UXBK v1)

The full definition is in `ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/include/UxbkProtocol.h`. All fields are
little-endian and sectors are 512 bytes.

* The puck initiates every exchange. It first arms OUT `0x03` with 131584 bytes for the response, then sends the
  request on IN `0x83`. The Mac reads IN and writes one response to OUT.
* Request header (32 bytes): `magic "UXBK" u32, version u16=1, op u16, tag u32, flags u32, lba u64, count u32, 0 u32`.
  A WRITE request is followed by `count*512` bytes of data.
* Response header (32 bytes): `magic, version, op, tag, status u32, count u32, payload u32, cookie u64`.
  A READ response is followed by its data. An INFO response is followed by a 64-byte body.
* INFO body: `bytes u64, 512 u32, flags u32 (1 read-only, 2 overlay), max_transfer u32, version u32, image_id[16],
  label[24]`.
* Operations: INFO=1, READ=2, WRITE=3 (flag FUA=1 means fsync before answering), FLUSH=4. At most 256 sectors
  (128 KiB) per exchange.
* Status is 0 or an errno: 5 EIO (host I/O error), 22 EINVAL (out of range or malformed), 30 EROFS.
* Every message is `32 + n*512` or 96 bytes. That is never a whole number of packets, so each transfer ends with a
  short packet and no ZLP is needed.
* The cookie is `image_id[0:8]`. The puck checks it on every data response and refuses a host that serves a
  different image until reboot.
* `image_id` is derived from the image's device, inode and size, plus the overlay file when one is used. Restarting
  the daemon on the same files keeps the same id. Composite disks hash their composition instead (see above).
* Composite disks answer EROFS for a WRITE into a `:ro` part or the GPT area when no overlay is given.
* Retries: 5 s per attempt and 3 attempts per request. A retry uses the same tag. All operations are idempotent.
* A response with the wrong tag, or a malformed one, is dropped and OUT is re-armed.
* When the puck abandons an IN transfer, any packets the Mac already read are followed by the next request. The Mac
  resynchronizes on 512-byte boundaries.
* Host gone: the request fails with EIO, never a hang or panic.
  * Later requests send one INFO probe (500 ms) each, and fail fast until the same image answers again.
  * If cancelling the controller transfers fails within 2 s, the bridge is poisoned and every later request gets
    EIO, so a DMA that may still be in flight never sees reused buffers.

## Risks / notes

* **Composite enumeration.** With `qcom-usb-block=1` the descriptors change:
  * The device class becomes EF/02/01 with an IAD over the CDC pair, and `bcdDevice` becomes 0x0101.
  * macOS re-enumerates the console as an IAD function, so the `/dev/cu.usbmodem*` name may differ from before.
    Tools that look it up through ioreg are not affected.
  * If the controller lacks the endpoints or TX FIFO 3, the kernel logs `refused, CDC only` and the device stays the
    old CDC-only gadget.
* **macOS claiming interface 2.** Class 0xFF has no in-box driver, so only libusb claims it. The daemon never calls
  `set_configuration`, which would reset the console.
* **Throughput.** Exchanges run one at a time: polled DWC3 completions, a 1 ms sleep between polls, `cpus=1`. Expect
  roughly 5–30 MB/s. The kernel self-test prints the time for 1 MiB.
* **Disconnect.** Unplugging, killing the daemon or a bus reset ends any transfer in flight (the generation counter
  changes). The request then gets EIO and the filesystem sees I/O errors.
  * Use `--overlay` while experimenting, so a half-written APFS never damages the base image.
