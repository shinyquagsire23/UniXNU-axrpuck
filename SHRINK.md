# Room for visionOS on the puck: a smaller Android filesystem

By default visionOS's disk comes from the Mac over USB, and nothing here is needed for that. This page is for keeping the disk on the puck. It makes Android's data filesystem
64 GiB smaller and uses what is left behind it. **The partition table is never changed**: this board has no EDL loader, so a broken table could not be repaired.

Done once, on one puck, on 2026-12-27. The numbers are that puck's (512 GB class storage, 121774080 blocks of 4096 bytes); the tools and the driver compare them and stop on any other.

| Blocks of `userdata` | What |
| --- | --- |
| 0 to 95403474 | Android's f2fs, before: 112180691 blocks |
| 95403475 to 112180690 | the area, 64 GiB: visionOS's Data (16 GiB, or nearly all of the area once grown) from the next MiB boundary on, behind it the disk's partition table, a marker at each end |

f2fs takes its size from its own superblock, so a filesystem smaller than its partition is valid, and Android does not write behind its end.

## What can go wrong

- **The kernel's shrink has a fault.** With data in the part that is cut off, entries of the removed segments stay in the checkpoint. All looks well until the next start, then the filesystem does not mount:
  `Wrong journal entry on segno N`, error 117. Android's check at each start (`fsck.f2fs -a`) repairs this only if the filesystem asks for a check. `shrink.c` makes it ask.
- **Growing back is hard.** The kernel can only shrink. It takes `resize.f2fs` on the unmounted device or a factory reset. Neither was tried.
- **A factory reset formats the whole partition**, visionOS's Data included. Run `area clear` before one, so that UniXNU cannot take what is left of its markers for Data.
- **Never copy Data there on a puck whose filesystem still has its full size.** The place is then in the middle of Android's files, and UniXNU cannot see that, because Android encrypts the partition, superblock included.
  Therefore the copy (`ufs=6`) needs a release that only `area release` writes, in Android, after it has compared the sizes.
- visionOS's Data lies there unencrypted.

**Make a backup first**, one that you have read back. A copy of the encrypted partition alone is not enough: the keys are in `metadata` and in the chip.

## Steps

Android runs normally and is rooted, the charger is connected, no update is half installed. Everything runs as root on the puck.

1. **Build** with the Android NDK, and copy the programs and `rehearse.sh` to `/data/local/tmp`:

   ```sh
   CC=$NDK/toolchains/llvm/prebuilt/darwin-x86_64/bin/aarch64-linux-android33-clang
   mkdir -p out/storage
   $CC -O2 -Wall -Wextra -Werror scripts/storage/shrink.c -o out/storage/shrink
   ${CC}++ -std=c++17 -static-libstdc++ -O2 -Wall -Wextra -Werror scripts/storage/area.cpp -o out/storage/area
   adb push out/storage/shrink out/storage/area scripts/storage/rehearse.sh /data/local/tmp/
   adb shell "su -c 'chmod 755 /data/local/tmp/shrink /data/local/tmp/area'"
   ```

2. **Rehearse** on throwaway filesystems on the puck, with data in the part that goes away. Each round must end with `mounts, files 601, wrong 0`:

   ```sh
   sh /data/local/tmp/rehearse.sh 3
   ```

3. **Look.** `area look` must say `ANDROID'S OWN DATA`: the filesystem still has its full size. Find the device behind `/data`, then let `shrink` look without changing anything:

   ```sh
   /data/local/tmp/area look
   grep ' /data ' /proc/mounts                                                  # here /dev/block/dm-56
   /data/local/tmp/shrink /data /dev/block/dm-56 112180691 16777216
   ```

4. **Shrink,** and restart Android at once when it says `smaller, and marked for a check: restart now`. With any other last line do not restart, look first.

   ```sh
   /data/local/tmp/shrink /data /dev/block/dm-56 112180691 16777216 write
   reboot
   ```

5. **Check** after the restart: `/data` is there and 64 GiB smaller, the apps and files are complete, `logcat -d -b all | grep libfs_mgr` shows the check and the mount. Restart once more: now it mounts without a repair.
   Only after a restart is the area really free: until then the kernel may still send the storage chip discards for it.

6. **Release** the area. It refuses while the filesystem reaches into it, while the check of step 4 is outstanding, and when Data is there already:

   ```sh
   /data/local/tmp/area release
   ```

7. **Copy Data:** start an image once with the kernel argument `ufs=6`, with the Mac's disk server running. It writes and reads back a test pattern, copies the 16 GiB, reads them back, and writes the markers last. It took 107 s,
   before visionOS starts. If it is interrupted, the Mac's Data is used as before; begin again with step 6.

8. From then on every image uses it without an argument (`ufs=5`).

## A larger Data

What is copied from the Mac is 16 GiB. `scripts/storage/grow.py` gives Data the rest of the area, 64 GiB less 2 MiB. The filesystem is made larger in a copy on the Mac, and only the blocks that changed
are written to the puck: 932 of them on 2026-12-28. **Images before v587 do not know the larger size** and take the Mac's Data then; v587 and later know both.

1. **Back up** the area from Android, and read the copy back. visionOS must not run again until step 5 is done.

   ```sh
   adb exec-out "su -c 'dd if=/dev/block/sda12 bs=4096 skip=95403475 count=4195077 2>/dev/null'" > area.img
   adb shell "su -c 'dd if=/dev/block/sda12 bs=4096 skip=95403475 count=4195077 2>/dev/null | sha256sum'"; shasum -a 256 area.img      # the same
   ```

2. **Make it larger** on a Mac with 90 GB free. Nothing gets mounted. The size must be this one: with `0` macOS takes one MiB more than there is room for.

   ```sh
   scripts/storage/grow.py make area.img disk.img
   hdiutil attach -nomount -imagekey diskimage-class=CRawDiskImage disk.img         # says which disk it is
   fsck_apfs -n /dev/diskNs2
   diskutil apfs resizeContainer diskNs2 68715282432B
   fsck_apfs -n /dev/diskNs2 && hdiutil detach diskN
   ```

3. **Compare:** `scripts/storage/grow.py diff area.img disk.img change.bin`
4. **Write,** in Android: `area grow change.bin`. It looks at every block first and writes nothing if Data has changed since the backup. The markers go first and come back last. If it is interrupted, do the same again.
5. **Start** an image that knows the size. The log says `the whole disk is here, Data of 64 GiB`.

## visionOS's system

It is separate from this and needs no shrinking: the partition `rawdump` holds it as a packed image (`UNXSPRS1`, described in `package/NiobeUfs.h`). Without it the system comes from the Mac and Data from the puck.
With both, the driver keeps the disk's partition table on the puck at the next start with the Mac, and after that the disk needs no Mac.

## When something is missing

| On the puck | Where visionOS's disk comes from |
| --- | --- |
| nothing, the filesystem as Android made it | all from the Mac; the driver reads a few blocks and writes nothing |
| another storage size or partition table | all from the Mac; the driver stops after comparing them |
| the system only | the system from the puck, the rest from the Mac |
| system and Data | the puck; no Mac needed after the first start |
| Data there, but an error while it is used | an error in visionOS. The Mac's Data is older and is never mixed in |

`ufs=0` leaves the storage alone, all comes from the Mac. **The Mac's Data and the puck's are two separate states** from the copy on.

`ufs=7` rehearses the first row on a puck that has everything: it looks for the record, the packed system, the markers and the release in a place that holds a pattern, and asks for the copy.

## Undoing it

`area clear` takes the markers away, and the Mac's Data is used again. The filesystem stays small, which harms nothing.

## Measured on 2026-12-27

- Shrink: 7 rehearsals of 7 mounted with no wrong file, 5 of them had over 500 complaints before the repair. On the real filesystem none of the 32768 segments in the cut was in use; the check took 2.5 s. Apps, shared storage and
  packages were the same afterwards, the partition table and the blocks beside the area too, also after all later starts of visionOS.
- Copy: 16 GiB in 89 s, read back in 17 s with the same checksum. That run was before the release existed; the refusal without one is tested on the puck (`ufs=7`), the release itself on made-up files (`scripts/check-ufs-host.py`).
- Start as an unshrunk puck (`ufs=7`) and with the driver off (`ufs=0`): Home View with the disk from the Mac. After `ufs=7` the area's first 64 MiB, the record with the kept partition table, and
  the area's end had the same checksums as before.
