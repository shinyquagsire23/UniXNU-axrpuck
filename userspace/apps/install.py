#!/usr/bin/env python3
"""Install an app on the running puck over the USB cable.

  install.py APP.ipa|APP.app       sign it for the puck, send it, wait until visionOS has installed it
  install.py --remove BUNDLE_ID    take it off again
  install.py --open BUNDLE_ID      open it (--close: end it)
  install.py --tool FILE           for development: one of our own programs in the image, until the next start
  install.py --shot [DIR]          take a screenshot (the Crown and the top button together); it goes to Photos on the puck and to DIR
  install.py --record              start a screen recording; --record-stop [DIR] ends it and fetches it into DIR
  install.py --web ADDRESS         open an https page in Safari
  install.py --room on|off         whether screenshots and recordings show the room behind (the glasses' colour camera); it stays so
  install.py --latest [DIR]        fetch the newest picture or recording of the puck's Photos into DIR (--before N: the one N before it)
  install.py --push FILE... [--to FOLDER] [--replace]   copy files into visionOS's Downloads (Files: On My Apple Vision Pro), or a full path
  install.py --pull NAME... [--into DIR]   fetch files from there; --files [FOLDER] lists it
                                   With --app BUNDLE_ID all three mean the app's own Documents folder in place of Downloads
  install.py --stacks PROGRAM      for development: abort a program of the system, its threads' stacks go to the log
  install.py --logs PROGRAM        for development: with the log on, pass on all lines of a program, not only its errors; PROGRAM.debug: its debug lines too, PROGRAM.off: no more

The app has to be built for a visionOS device (Xcode: destination "Any visionOS Device"; signing may be off). It gets an ad-hoc
signature with the entitlements it has, or with --entitlements FILE; the puck's kernel then trusts exactly these code hashes. Apps from the App
Store are encrypted for the account that bought them and cannot work. --keep-signature leaves the signature alone (for Apple's own
apps from a restore image).

The kernel must run with the boot argument apps=1, and the disk server with --apps (puck.sh does both). Nothing goes over a network."""
import argparse
import base64
import hashlib
import os
import plistlib
import re
import secrets
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

WORK = Path(os.environ.get('PUCK_WORK') or Path.cwd())     # where the disk server and the log collector run: their folders are tmp/ there
SECTOR = 512
WAITING = struct.Struct('<8sIIQ32s128s')      # PACKAGE_HEAD in tools/puck_usbdisk/uxbk.py
HEAD = struct.Struct('<8sIIQQ128s')           # struct PackageHead in package.h
INSTALL, REMOVE, OPEN, CLOSE, TOOL, ABORT, SHOT, LATEST, RECORD, RECORDED, LOGS, ROOM, WEB, PUT, GET, LIST = range(1, 17)
PATH_BYTES, PIECE = 1024, 1 << 20             # kPackagePath in package.h
MAGICS = {b'\xcf\xfa\xed\xfe', b'\xca\xfe\xba\xbe', b'\xca\xfe\xba\xbf'}
LC_ENCRYPTION_INFO_64, LC_BUILD_VERSION = 0x2c, 0x32
PLATFORMS = {2: 'iOS', 7: 'the iOS simulator', 11: 'visionOS', 12: 'the visionOS simulator', 1: 'macOS', 6: 'Mac Catalyst'}


def fail(why):
    raise SystemExit(f'install: {why}')


def run(*command, **options):
    done = subprocess.run([str(c) for c in command], capture_output=True, **options)
    if done.returncode:
        fail(f'{Path(command[0]).name} failed: {(done.stderr or done.stdout).decode(errors="replace").strip()[-600:]}')
    return done


def slices(data):
    """(offset, size) of each 64-bit Mach-O in a file."""
    if data[:4] == b'\xcf\xfa\xed\xfe':
        return [(0, len(data))]
    wide = data[:4] == b'\xca\xfe\xba\xbf'
    count, = struct.unpack_from('>I', data, 4)
    if count > 8:                             # a Java class file has the same first four bytes
        return []
    each = struct.Struct('>IIQQII' if wide else '>IIIII')
    return [each.unpack_from(data, 8 + i * each.size)[2:4] for i in range(count)]


def inspect(path):
    """(encrypted, platforms) of a Mach-O file."""
    data = path.read_bytes()
    encrypted, platforms = False, set()
    for start, _ in slices(data):
        if data[start:start + 4] != b'\xcf\xfa\xed\xfe':
            continue
        count, = struct.unpack_from('<I', data, start + 16)
        at = start + 32
        for _ in range(count):
            command, size = struct.unpack_from('<II', data, at)
            if command == LC_ENCRYPTION_INFO_64 and struct.unpack_from('<I', data, at + 16)[0]:
                encrypted = True
            elif command == LC_BUILD_VERSION:
                platforms.add(struct.unpack_from('<I', data, at + 8)[0])
            at += max(size, 8)
    return encrypted, platforms


def machos(app):
    found = []
    for path in sorted(app.rglob('*')):
        if path.is_symlink():
            if not path.resolve().is_relative_to(app.resolve()):
                fail(f'{path.relative_to(app)} points out of the app')
        elif path.is_file():
            with open(path, 'rb') as f:
                if f.read(4) in MAGICS and slices(path.read_bytes()):
                    found.append(path)
    return found


def info_of(bundle):
    try:
        return plistlib.loads((bundle / 'Info.plist').read_bytes())
    except (OSError, plistlib.InvalidFileException, ValueError) as error:
        fail(f'{bundle.name}: no usable Info.plist ({error})')


def entitlements_of(code):
    done = subprocess.run(['codesign', '-d', '--entitlements', '-', '--xml', str(code)], capture_output=True)
    try:
        return plistlib.loads(done.stdout) if done.returncode == 0 and done.stdout.strip() else {}
    except (plistlib.InvalidFileException, ValueError):
        return {}


def wanted(given, identifier):
    """The entitlements an app or extension is signed with. installd wants an application-identifier; the team is made up."""
    result = dict(given)
    result.setdefault('application-identifier', f'UNIXNUPUCK.{identifier}')
    result.setdefault('keychain-access-groups', [result['application-identifier']])
    result['get-task-allow'] = True
    return result


def sign(app, entitlements, scratch):
    """Everything from the inside out, as codesign needs it."""
    bundles = {app} | {p for p in app.rglob('*') if p.is_dir() and p.suffix in ('.framework', '.appex', '.app', '.bundle', '.xpc')
                       and (p / 'Info.plist').is_file() and info_of(p).get('CFBundleExecutable')}
    mains = {b: b / info_of(b)['CFBundleExecutable'] for b in bundles}
    loose = {p for p in machos(app) if p not in mains.values()}
    for code in sorted(bundles | loose, key=lambda p: (-len(p.parts), str(p))):
        command = ['codesign', '--force', '--sign', '-', '--pagesize', '4096']
        if code in bundles:
            identifier = info_of(code)['CFBundleIdentifier']
            given = entitlements if code == app and entitlements is not None else entitlements_of(mains[code])
            plist = scratch / 'entitlements.plist'
            plist.write_bytes(plistlib.dumps(wanted(given, identifier)))
            command += ['--entitlements', plist]
        run(*command, code)


def code_hashes(app):
    hashes = set()
    for code in machos(app) if app.is_dir() else [app]:
        archs = run('lipo', '-archs', code).stdout.decode().split()
        for arch in archs:
            text = run('codesign', '-dvvv', '--arch', arch, code).stderr.decode()
            found = re.search(r'^CDHash=([0-9a-f]{40})$', text, re.M)
            if not found:
                fail(f'{code.relative_to(app)} has no signature')
            hashes.add(bytes.fromhex(found[1]))
    return sorted(hashes)


def package(action, identifier, hashes=(), ipa=b''):
    name = identifier.encode()
    if len(name) > 127 or not re.fullmatch(rb'[A-Za-z0-9_-]+(\.[A-Za-z0-9_-]+)*', name):
        fail(f'cannot use the bundle identifier {identifier!r}')
    start = (HEAD.size + 20 * len(hashes) + 4095) & ~4095 if ipa else 0
    head = HEAD.pack(b'UXAPP001', action, len(hashes), start, len(ipa), name) + b''.join(hashes)
    return head.ljust(start, b'\0') + ipa


def file_package(action, path, size=0, replace=False):
    """What goes before the file's bytes (PUT), or the whole request (GET, LIST). `path`: in visionOS's Downloads, or a full one."""
    text = path.encode()
    if len(text) >= PATH_BYTES or b'\0' in text or '..' in path.split('/'):
        fail(f'cannot use the path {path!r}')
    if action == PUT and not size:
        fail(f'{path} is empty')
    start = 4096 if action == PUT else 0
    head = HEAD.pack(b'UXAPP001', action, 0, start, size, b'replace' if replace else b'new') + text.ljust(PATH_BYTES, b'\0')
    return head.ljust(start, b'\0')


def prepare(source, scratch, keep_signature=False, entitlements=None):
    """(identifier, package bytes) of an .ipa or .app."""
    payload = scratch / 'Payload'
    payload.mkdir()
    if source.is_dir():
        run('ditto', '--norsrc', '--noextattr', source, payload / source.name)
    else:
        unpacked = scratch / 'unpacked'
        run('ditto', '-x', '-k', source, unpacked)
        apps = list((unpacked / 'Payload').glob('*.app'))
        if len(apps) != 1:
            fail(f'{source.name} is not an .ipa (it holds {len(apps)} apps)')
        apps[0].rename(payload / apps[0].name)
    app, = payload.iterdir()
    info = info_of(app)
    identifier, executable = info.get('CFBundleIdentifier'), info.get('CFBundleExecutable')
    if not identifier or not executable or not (app / executable).is_file():
        fail(f'{app.name} is not a whole app')
    encrypted, platforms = inspect(app / executable)
    if encrypted or any(inspect(p)[0] for p in machos(app)):
        fail(f'{app.name} comes from the App Store and is encrypted for its buyer: it cannot run here')
    if platforms and not platforms & {11, 2}:
        fail(f'{app.name} is built for {", ".join(PLATFORMS.get(p, str(p)) for p in sorted(platforms))}; build it for a visionOS device')
    if not keep_signature:
        shutil.rmtree(app / '_CodeSignature', ignore_errors=True)
        (app / 'embedded.mobileprovision').unlink(missing_ok=True)
        sign(app, entitlements, scratch)
    hashes = code_hashes(app)
    ipa = scratch / 'app.ipa'
    run('zip', '-q', '-r', '-y', '-X', '-1', ipa, 'Payload', cwd=scratch)
    return identifier, package(INSTALL, identifier, hashes, ipa.read_bytes())


def offer(directory, body, name, source=None):
    """Puts the bytes, and after them the file `source`, where the disk server offers them; returns their id."""
    directory.mkdir(parents=True, exist_ok=True)
    number = secrets.randbelow(0xFFFFFFFE) + 1
    partial = directory / f'new-{number:08x}.tmp'
    try:
        with open(partial, 'wb') as out:
            out.write(bytes(SECTOR) + body)
            digest, size = hashlib.sha256(body), len(body)
            if source:
                with open(source, 'rb') as f:
                    while piece := f.read(PIECE):
                        out.write(piece)
                        digest.update(piece)
                        size += len(piece)
            out.seek(0)
            # Cut between characters: the puck shows it.
            out.write(WAITING.pack(b'UXPACK01', number, 0, size, digest.digest(), name.encode()[:127].decode(errors='ignore').encode()))
        os.link(partial, directory / 'waiting.pkg')            # refuses when another one waits
    except FileExistsError:
        fail(f'another app is on its way; if not, delete {directory / "waiting.pkg"}')
    finally:
        partial.unlink()
    return number


def digest_of(path):
    with open(path, 'rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def receive(directory, number, text, into, target=None):
    """The file the puck sent, checked: as `target`, or in the folder `into` under its name and the time; its path."""
    found = re.fullmatch(r'file ([A-Za-z0-9_.-]{1,80}) (\d+) ([0-9a-f]{64})', text)
    source = directory / f'file-{number:08x}.bin'
    if not found or found[1].startswith('.') or not source.exists():
        fail(f'no file came with: {text}')
    if source.stat().st_size != int(found[2]) or digest_of(source) != found[3]:
        fail('the file did not arrive whole')
    into.mkdir(parents=True, exist_ok=True)
    target = target or into / (time.strftime('%Y%m%d-%H%M%S-') + found[1])
    shutil.move(source, target)
    return target


def follow(directory, number, seconds, into=None, target=None):
    """Prints what the puck says; True when it is done. The time starts again with every line, and while a file grows."""
    path = directory / f'report-{number:08x}.txt'
    shown, last, coming, size = 0, time.monotonic(), directory / f'file-{number:08x}.bin', 0
    try:
        while time.monotonic() - last < seconds:
            lines = path.read_text().splitlines() if path.exists() else []
            for line in lines[shown:]:
                state, _, text = line.partition(' ')
                if state == '1' and into and text.startswith('file '):
                    text = f'saved as {receive(directory, number, text, into, target)}'
                print(f'puck: {text}', flush=True)
                last = time.monotonic()
                if state != '0':
                    return state == '1'
            shown = len(lines)
            now = coming.stat().st_size if coming.exists() else 0
            if now != size:             # a long film
                size, last = now, time.monotonic()
            time.sleep(0.3)
        fail(f'no {"answer" if not shown else "end"} within {seconds:.0f} s. Is UniXNU running, with apps=1?')
    finally:
        (directory / 'waiting.pkg').unlink(missing_ok=True)
        path.unlink(missing_ok=True)
        (directory / f'file-{number:08x}.bin').unlink(missing_ok=True)


def server_offers():
    lines = subprocess.run(['ps', '-Axo', 'command='], capture_output=True, text=True).stdout.splitlines()
    servers = [line for line in lines if 'puck_usbdisk.py' in line and 'ython' in line.split()[0]]
    if not servers:
        fail('the disk server is not running (puck.sh boot starts it)')
    if not any('--apps' in line for line in servers):
        fail('the disk server was started without --apps: restart the puck with ./puck.sh reset, stop, boot')


def on_puck(a, path):
    """The path as the puck reads it: in Downloads, or with --app in the app's Documents."""
    if not a.of or path.startswith('/'):
        return path
    if not re.fullmatch(r'[A-Za-z0-9_.-]+', a.of):
        fail(f'cannot use the bundle identifier {a.of!r}')
    return f'app:{a.of}/Documents/{path}'.rstrip('/')


def push(a):
    for source in a.push:
        if not source.is_file():
            fail(f'{source} is not a file' + (' (zip a folder first)' if source.is_dir() else ''))
    for source in a.push:
        size, room = source.stat().st_size, shutil.disk_usage(a.directory).free
        if size + (1 << 30) > room:
            fail(f'{source.name}: a copy of its {size / 1e9:.1f} GB waits on this Mac\'s disk for the puck, which has only {room / 1e9:.1f} GB left')
        path = f'{a.to.rstrip("/")}/{source.name}' if a.to else source.name
        started = time.monotonic()
        number = offer(a.directory, file_package(PUT, on_puck(a, path), size, a.replace), source.name, source)
        print(f'{source.name}: {size / 1e6:.1f} MB offered to the puck', flush=True)
        if not follow(a.directory, number, a.wait):
            return False
        print(f'{size / 1e6 / (time.monotonic() - started):.0f} MB/s', flush=True)
    return True


def pull(a):
    for path in a.pull:
        target = a.into / path.rstrip('/').split('/')[-1]
        if target.exists() and not a.replace:
            fail(f'{target} exists already (--replace)')
        if not follow(a.directory, offer(a.directory, file_package(GET, on_puck(a, path)), f'fetch {path}'), a.wait, a.into, target):
            return False
    return True


def web_address(text):
    """An https address the way package.h wants it: URL-safe base64 without padding, at most 127 characters."""
    encoded = base64.urlsafe_b64encode(text.encode()).decode().rstrip('=')
    if not text.startswith('https://') or len(encoded) > 127:
        raise argparse.ArgumentTypeError('an https:// address of at most 95 characters')
    return encoded


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('app', type=Path, nargs='?')
    p.add_argument('--remove', metavar='BUNDLE_ID')
    p.add_argument('--open', metavar='BUNDLE_ID')
    p.add_argument('--close', metavar='BUNDLE_ID')
    p.add_argument('--stacks', metavar='PROGRAM')
    p.add_argument('--logs', metavar='PROGRAM')
    shots = WORK / 'tmp/shots'
    p.add_argument('--shot', type=Path, nargs='?', const=shots, metavar='DIR')
    p.add_argument('--latest', type=Path, nargs='?', const=shots, metavar='DIR')
    p.add_argument('--before', type=int, default=0, metavar='N', help='with --latest: the one N before the newest')
    p.add_argument('--record', action='store_true')
    p.add_argument('--record-stop', type=Path, nargs='?', const=shots, metavar='DIR')
    p.add_argument('--room', choices=('on', 'off'))
    p.add_argument('--web', type=web_address, metavar='ADDRESS')
    p.add_argument('--push', type=Path, nargs='+', metavar='FILE')
    p.add_argument('--to', metavar='FOLDER', help='with --push: a folder in Downloads, or a full path')
    p.add_argument('--pull', nargs='+', metavar='NAME')
    p.add_argument('--app', dest='of', metavar='BUNDLE_ID', help="with --push, --pull and --files: the app's Documents folder")
    p.add_argument('--into', type=Path, default=Path.cwd(), metavar='DIR', help='with --pull (at first: the current folder)')
    p.add_argument('--files', nargs='?', const='', metavar='FOLDER')
    p.add_argument('--replace', action='store_true', help='with --push and --pull: write over a file that is there')
    p.add_argument('--tool', type=Path, metavar='FILE')
    p.add_argument('--entitlements', type=Path, help='plist for the app itself, in place of the ones it has')
    p.add_argument('--keep-signature', action='store_true')
    p.add_argument('--directory', type=Path, default=WORK / 'tmp/apps', help="the disk server's --apps")
    p.add_argument('--wait', type=float, default=180, help='seconds without news before giving up')
    p.add_argument('--package-only', type=Path, metavar='FILE', help='write the package and stop')
    a = p.parse_args()
    asked = [(action, what, name) for action, what, name in ((REMOVE, 'remove', a.remove), (OPEN, 'open', a.open), (CLOSE, 'close', a.close), (ABORT, 'abort', a.stacks), (LOGS, 'log', a.logs), (ROOM, 'room', a.room), (WEB, 'open the page', a.web),
                                                       (SHOT, 'take', a.shot and 'screenshot'), (LATEST, 'fetch', a.latest and (f'newest.{a.before}' if a.before > 0 else 'newest')),
                                                       (RECORD, 'start', a.record and 'recording'), (RECORDED, 'end', a.record_stop and 'recording')) if name]
    if len(asked) + bool(a.app) + bool(a.tool) + bool(a.push) + bool(a.pull) + (a.files is not None) != 1:
        p.error('give an app, or one of --push, --pull, --files, --remove, --open and --close with a BUNDLE_ID, --stacks PROGRAM, --logs PROGRAM, --room on|off, --web ADDRESS, --shot, --latest, --record, --record-stop or --tool FILE')
    if a.push or a.pull or a.files is not None:
        server_offers()
        a.directory.mkdir(parents=True, exist_ok=True)
        done = push(a) if a.push else pull(a) if a.pull else follow(a.directory, offer(a.directory, file_package(LIST, on_puck(a, a.files)), 'list files'), a.wait)
        sys.exit(0 if done else 1)
    if a.tool:
        what, identifier, body = 'replace', a.tool.name, package(TOOL, a.tool.name, code_hashes(a.tool), a.tool.read_bytes())
    elif asked:
        action, what, identifier = asked[0]
        body = package(action, identifier)
    else:
        if not a.app.exists():
            fail(f'{a.app} does not exist')
        with tempfile.TemporaryDirectory(prefix='puck-app-') as scratch:
            entitlements = plistlib.loads(a.entitlements.read_bytes()) if a.entitlements else None
            identifier, body = prepare(a.app.resolve(), Path(scratch), a.keep_signature, entitlements)
    if a.package_only:
        a.package_only.write_bytes(body)
        return
    server_offers()
    number = offer(a.directory, body, a.app.name if a.app else f'{what} {identifier}')
    print(f'{identifier}: ' + (f'{len(body) / 1048576:.1f} MB offered to the puck' if a.app else what), flush=True)
    sys.exit(0 if follow(a.directory, number, a.wait, a.shot or a.latest or a.record_stop) else 1)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))       # so that the waiting package goes, too
    main()
