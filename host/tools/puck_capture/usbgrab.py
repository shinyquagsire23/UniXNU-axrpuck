#!/usr/bin/env python3
"""Pictures of the puck's display over the debug USB link: no capture card. XNU must run with the block bridge online and
tools/puck_usbdisk/puck_usbdisk.py must run with --frames DIR; the request itself goes through the console collector's control socket.

  usbgrab.py [OUT.png]                      one 1920x1080 picture (default tmp/capture/usb-HHMMSS.png)
  usbgrab.py --count N [--reduction R] DIR  N pictures one after the other (at most 255) into DIR/0001.png ..., every Rth pixel (1..8)

The picture is the framebuffer the display controller scans out, read by the CPU, so it is exact, but a present during the copy can tear it.
"""
import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'ports/UniXNU-axrpuck/drivers/QcomXnuUsbDebug/scripts'))
sys.dont_write_bytecode = True
import xnu_usb_control as control  # noqa: E402


def ppm_to_png(source, target):
    from PIL import Image
    with Image.open(source) as image:
        size = image.size
        image.save(target, compress_level=1)
    return size


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out', type=Path, nargs='?')
    p.add_argument('--count', type=int, default=1)
    p.add_argument('--reduction', type=int, default=1)
    p.add_argument('--frames', type=Path, default=ROOT / 'tmp/usbframes', help="the disk daemon's --frames directory")
    p.add_argument('--socket', type=Path, help='control socket (default: the newest under tmp/)')
    p.add_argument('--timeout', type=float, default=10, help='seconds without a new picture before giving up')
    a = p.parse_args()
    sockets = [a.socket] if a.socket else sorted(ROOT.glob('tmp/qud-xnu*/usb-control.sock'), key=lambda s: s.stat().st_mtime)
    if not sockets:
        sys.exit('no control socket under tmp/: is the console collector running?')
    if a.count > 1 and not a.out:
        p.error('--count needs DIR')
    out = a.out or ROOT / time.strftime('tmp/capture/usb-%H%M%S.png')
    (out if a.count > 1 else out.parent).mkdir(parents=True, exist_ok=True)
    # Ids from the clock (1/64 s, and the link is slower than 64 pictures a second): an old file never passes for a new one.
    first = int(time.time() * 64) & 0xffffffff
    began = time.monotonic()
    for attempt in range(3):
        try:
            reply = control.execute_cli_request(sockets[-1], 'FRAME', 5.0, control.frame_argument(first, a.count, a.reduction))
        except (control.ControlError, OSError) as error:
            # A lost reply does not mean a lost request: the ids tell.
            print(f'control: {error}', file=sys.stderr)
            if (a.frames / f'frame-{first:08x}.ppm').exists():
                break
            time.sleep(.5)
            continue
        if reply.status == 'OK':
            break
        if reply.fields.get('state') != 'busy':
            sys.exit(f'the puck refused: {reply.fields}')
        time.sleep(1)
    last = time.monotonic()
    size = None
    for index in range(a.count):
        source = a.frames / f'frame-{(first + index) & 0xffffffff:08x}.ppm'
        while not source.exists():
            if time.monotonic() - last > a.timeout:
                sys.exit(f'picture {index + 1} of {a.count} did not arrive in {a.timeout:.0f} s')
            time.sleep(.01)
        last = time.monotonic()
        size = ppm_to_png(source, out / f'{index + 1:04d}.png' if a.count > 1 else out)
        source.unlink()  # 6 MB each
    seconds = time.monotonic() - began
    print(f'{out}: {a.count} of {size[0]}x{size[1]} in {seconds:.2f} s')


if __name__ == '__main__':
    main()
