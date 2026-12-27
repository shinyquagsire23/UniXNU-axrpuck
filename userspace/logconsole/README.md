# PuckLogConsole

The visionOS unified log, process starts/exits and crash-report summaries on the puck's USB console (`/dev/console` ->
QcomXnuUsbDebug -> `tmp/qud-<name>/xnu-usb.log` on the Mac). Line prefixes: `LOG`, `PROC`, `CRASH`, `PLC` (its own state).

How it runs: launchd starts the cached `com.apple.DumpPanic` job at boot; the kernel (`niobe-bridge-overlays=1`,
`niobe-bridge-root.patch`) bindfs-unions `/private/var/puck/overlay/usr/libexec` from the Data volume over `/usr/libexec`, so
the job executes this binary. Its CDHash is an extra trust-cache module, and the kernel waives the launch-constraint check for
executables on those overlays only (printed as `niobe bridge: launch constraint waived ...`). The same overlay adds
`/Library/Preferences/Logging/com.apple.system.logging.plist` with `Enable-Private-Data`.

Update cycle (the Data image changes, so the bridge overlay built on the old image must go):

```sh
userspace/logconsole/build.sh                       # out/DumpPanic, out/cdhash.txt
(cd ports/UniXNU/out/ipsw/24N124 && python3 -I ../../../../UniXNU-axrpuck/scripts/make-ram-trust.py \
  --cdhash $(cat ../../../../UniXNU-axrpuck/userspace/logconsole/out/cdhash.txt) 141-17569-169.dmg.aea.trustcache os-tools-trust-v2.bundle)
# stop puck_usbdisk, then:
userspace/logconsole/seed.sh tools/puck_usbdisk/images/visionos-24N124-data.img
rm -f tmp/visionos-24N124.overlay tmp/visionos-24N124.overlay.bitmap tmp/visionos-24N124.overlay.layout
SKIP_KERNEL=1 tools/puck_uefi/build_xnu.sh xnuN --trust-cache out/ipsw/24N124/os-tools-trust-v2.bundle
```

Filter rules live in `/private/var/puck/logconsole.txt` on Data (seeded once; see the header of `PuckLogConsole.mm`).
Notes: plain `sleep()` returns at once with EINVAL here (xnu25), so the loop waits with dispatch timeouts; the binary is signed
with its own identifier because DumpPanic's identity carries a Protobox syscall filter.
