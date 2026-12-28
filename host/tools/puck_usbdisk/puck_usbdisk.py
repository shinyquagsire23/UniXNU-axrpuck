#!/usr/bin/env python3
"""Serve one disk image to the puck's XNU over the debug link's UXBK vendor interface.

The puck enumerates as 1209:316d "Qualcomm XNU Debug" (serial QcomXnuUsbDebug). With qcom-usb-block=1 it is a
composite device: the CDC-ACM console (interfaces 0-1, /dev/cu.usbmodem*, used by collect-xnu-usb.py) plus
interface 2 (class ff/55/42, bulk 0x83 IN / 0x03 OUT). This tool claims only interface 2, never sets a
configuration and never touches the console, so both run at the same time.

  puck_usbdisk.py IMAGE [--read-only | --overlay FILE] [--stats SECONDS] [--log FILE]
  puck_usbdisk.py --part NAME=FILE[:ro] [--part ...] [--overlay FILE [--rw-direct] | --read-only]
                  [--disk-guid GUID] [--stats SECONDS] [--log FILE]

Single image: a raw file (hdiutil UDTO/.cdr, dd output, ...), a multiple of 512 bytes, served as the whole disk.
--overlay keeps the image pristine: writes go to FILE (sparse, same size) with FILE.bitmap recording which sectors
it holds; run again with the same overlay to keep the changes, delete both files to drop them. Without --overlay
and without --read-only the image itself is written.

Composite (--part, repeatable): one virtual GPT disk, synthesized in memory, with one Apple APFS partition per
file, in command-line order, named NAME, mapped 1:1 onto FILE (typically a raw APFS container: an IPSW .dmg or
make_data_container.sh output). Partitions start at LBA 2048 and on 1 MiB boundaries; partition GUIDs derive from
NAME and the file size, so they are stable across runs. Writes:
  no --overlay            rw parts are written in place; :ro parts and the GPT area answer EROFS
  --overlay FILE          every write goes to FILE (+ FILE.bitmap, FILE.layout); all base files stay pristine
  --overlay --rw-direct   rw parts are written in place, :ro parts and the GPT area go to FILE

--frames DIR also takes pictures of the puck's display over the same link (tools/puck_capture/usbgrab.py asks for them). A kernel from
before the FRAME request refuses a host that offers it: leave the option out for those.

Runs until Ctrl-C; reattaches whenever the puck resets, reboots or re-enumerates.
"""
from __future__ import annotations

import argparse
import errno
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import uxbk  # noqa: E402

VID, PID = 0x1209, 0x316D
IFACE_CLASS, IFACE_SUBCLASS, IFACE_PROTOCOL = 0xFF, 0x55, 0x42
EP_IN, EP_OUT = 0x83, 0x03


def log_to(path):
    handle = open(path, 'a', buffering=1) if path else None

    def log(text):
        line = time.strftime('%H:%M:%S ') + text
        print(line, flush=True)
        if handle:
            handle.write(line + '\n')
    return log


class Link:
    """pyusb access to interface 2 of the puck."""

    def __init__(self, serial, log):
        import usb.core
        import usb.util
        self.usb, self.util = usb, usb.util
        self.serial, self._log, self._last = serial, log, None
        self.dev = None
        self.iface = None

    def log(self, text):
        # The attach loop retries every 0.5 s; say each distinct thing once.
        if text != self._last:
            self._log(text)
        self._last = text

    def _match(self, dev):
        try:
            return self.serial is None or dev.serial_number == self.serial
        except (ValueError, self.usb.core.USBError):
            return False

    def attach(self):
        dev = self.usb.core.find(idVendor=VID, idProduct=PID, custom_match=self._match)
        if dev is None:
            return False
        # Read the configuration the host already selected; setting one would reset the console's interfaces.
        try:
            config = dev.get_active_configuration()
        except self.usb.core.USBError as error:
            self.log(f'device present but its configuration is not readable yet ({error})')
            return False
        iface = None
        for candidate in config:
            if (candidate.bInterfaceClass, candidate.bInterfaceSubClass, candidate.bInterfaceProtocol) == \
                    (IFACE_CLASS, IFACE_SUBCLASS, IFACE_PROTOCOL):
                iface = candidate
        if iface is None:
            self.log('puck present but without the UXBK interface (boot-arg qcom-usb-block=1 missing, or the '
                     'controller refused it: see "QCOM XNU USB UXBK" in the console)')
            return False
        try:
            self.util.claim_interface(dev, iface.bInterfaceNumber)
        except self.usb.core.USBError as error:
            self.log(f'cannot claim interface {iface.bInterfaceNumber}: {error}')
            return False
        self.dev, self.iface = dev, iface.bInterfaceNumber
        self.log(f'attached: bus {dev.bus} address {dev.address}, interface {self.iface}, '
                 f'{ {2: "full", 3: "high", 4: "super (5 Gbit/s)", 5: "super plus (10 Gbit/s)"}.get(dev.speed, str(dev.speed))} speed')
        return True

    def detach(self):
        if self.dev is not None:
            try:
                self.util.release_interface(self.dev, self.iface)
                self.util.dispose_resources(self.dev)
            except Exception:  # the device may already be gone
                pass
        self.dev = None

    def receive(self, timeout_ms):
        """One IN transfer, or None on timeout."""
        try:
            return bytes(self.dev.read(EP_IN, uxbk.READ_BYTES, timeout=timeout_ms))
        except self.usb.core.USBTimeoutError:
            return None

    def send(self, data, timeout_ms):
        written = self.dev.write(EP_OUT, data, timeout=timeout_ms)
        if written != len(data):
            raise self.usb.core.USBError(f'short write {written}/{len(data)}')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('image', type=Path, nargs='?', help='raw image served as the whole disk (or use --part)')
    p.add_argument('--part', action='append', default=[], metavar='NAME=FILE[:ro]',
                   help='composite mode: add FILE as APFS partition NAME (repeatable, in disk order)')
    p.add_argument('--disk-guid', help='composite mode: GPT disk GUID (default: derived from the parts)')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--read-only', action='store_true', help='refuse every WRITE with EROFS')
    mode.add_argument('--overlay', type=Path, help='copy-on-write file; the base files are never written')
    p.add_argument('--rw-direct', action='store_true',
                   help='composite mode with --overlay: write rw parts in place, only :ro parts and the GPT area '
                        'go to the overlay')
    p.add_argument('--serial', default='QcomXnuUsbDebug', help='USB serial to match ("" for any 1209:316d)')
    p.add_argument('--stats', type=float, default=10.0, help='seconds between statistics lines (0: off)')
    p.add_argument('--log', type=Path, help='also append the log to this file')
    p.add_argument('--frames', type=Path, metavar='DIR', help='take display pictures from the puck into DIR (PPM files)')
    p.add_argument('--apps', type=Path, metavar='DIR', help='offer DIR/waiting.pkg to the puck (userspace/apps puts apps there)')
    p.add_argument('--verbose', action='store_true', help='log every request')
    a = p.parse_args()
    if bool(a.image) == bool(a.part):
        p.error('give either IMAGE or one or more --part')
    if a.image and (a.disk_guid or a.rw_direct):
        p.error('--disk-guid and --rw-direct apply to --part only')
    if a.rw_direct and not a.overlay:
        p.error('--rw-direct needs --overlay (without an overlay rw parts are always written in place)')
    log = log_to(a.log)
    try:
        if a.image:
            disk = uxbk.Disk(a.image, read_only=a.read_only, overlay=a.overlay)
        else:
            disk = uxbk.CompositeDisk([uxbk.parse_part(spec) for spec in a.part], overlay=a.overlay,
                                      read_only=a.read_only, rw_direct=a.rw_direct, disk_guid=a.disk_guid)
    except (OSError, ValueError) as error:
        log(f'cannot open the disk: {error}')
        return 2
    stats = uxbk.Stats()
    server = uxbk.Server(disk, stats, log, uxbk.FrameStore(a.frames) if a.frames else None,
                         uxbk.PackageBox(a.apps) if a.apps else None)
    if a.image:
        mode_text = 'read-only' if a.read_only else f'overlay {a.overlay}' if a.overlay else \
            'read-write (image is modified)'
        log(f'image {disk.image} {disk.size} bytes ({disk.sectors} sectors), {mode_text}')
    else:
        mode_text = 'read-only' if disk.read_only else \
            f'overlay {a.overlay} (rw parts written in place)' if a.rw_direct else \
            f'overlay {a.overlay} (all base files pristine)' if a.overlay else \
            'rw parts written in place, :ro parts refuse writes'
        log(f'composite GPT disk {disk.size} bytes ({disk.sectors} sectors), disk guid {disk.disk_guid}, {mode_text}')
        for line in disk.describe():
            log(line)
    log(f'image id {disk.image_id.hex()} cookie {disk.cookie:016x}')
    log(f'first MiB crc32 {disk.first_mib_crc32():08x} (compare with "QCOM USB BLOCK selftest: ... crc32=")')
    try:
        link = Link(a.serial or None, log)
    except ImportError:
        log('pyusb is not installed: python3 -m pip install pyusb (and brew install libusb)')
        return 2
    next_stats = time.monotonic() + a.stats if a.stats else None
    waiting_logged = False
    try:
        while True:
            if link.dev is None:
                if not link.attach():
                    if not waiting_logged:
                        log('waiting for the puck (1209:316d with interface 2)...')
                        waiting_logged = True
                    time.sleep(0.5)
                    continue
                waiting_logged = False
            step = 'reading'
            try:
                received = link.receive(500)
                if received is not None:
                    response = server.handle(received)
                    if a.verbose:
                        log(stats.last)
                    if response is not None:
                        step = 'writing'
                        link.send(response, 5000)
            except link.usb.core.USBError as error:
                gone = getattr(error, 'errno', None) in (errno.ENODEV, errno.EIO, errno.ENOENT, errno.EPIPE, None)
                log(f'link error while {step}: {error} (libusb {getattr(error, "backend_error_code", None)}); {"reattaching" if gone else "retrying"}')
                if gone:
                    link.detach()
                    time.sleep(0.5)
            if next_stats and time.monotonic() >= next_stats:
                log(stats.line())
                next_stats = time.monotonic() + a.stats
    except KeyboardInterrupt:
        log('stopping')
    finally:
        link.detach()
        disk.close()
        log(stats.line())
    return 0


if __name__ == '__main__':
    sys.exit(main())
