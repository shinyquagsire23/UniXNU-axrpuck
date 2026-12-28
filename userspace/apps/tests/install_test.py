#!/usr/bin/env python3
"""Builds a small visionOS app with a framework and an extension, packs it, and checks signature, hashes and package. install_test.py PACKAGE_TEST"""
import hashlib
import io
import os
import plistlib
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
# The disk server of the bring-up repository, beside which this one is checked out (ports/); PUCK_USBDISK: elsewhere.
sys.path.insert(0, os.environ.get('PUCK_USBDISK') or str(HERE.parents[4] / 'tools/puck_usbdisk'))
import install  # noqa: E402
try:
    import uxbk  # noqa: E402
except ModuleNotFoundError:
    uxbk = None


def build(folder, target='arm64-apple-xros27.0', sdk='xros'):
    app = folder / 'Small.app'
    for bundle, name, identifier, kind in ((app, 'Small', 'org.example.small', []), (app / 'Frameworks/Part.framework', 'Part', 'org.example.part', []),
                                           (app / 'PlugIns/More.appex', 'More', 'org.example.small.more', [])):
        bundle.mkdir(parents=True)
        package_type = 'APPL' if bundle == app else 'FMWK' if bundle.suffix == '.framework' else 'APPC'
        (bundle / 'Info.plist').write_bytes(plistlib.dumps({'CFBundleIdentifier': identifier, 'CFBundleExecutable': name,
                                                           'CFBundlePackageType': package_type}))
        source = folder / 'x.c'
        source.write_text('int part(void) {return 1;}\n' if kind else 'int main(void) {return 0;}\n')
        subprocess.run(['xcrun', '--sdk', sdk, 'clang', '-target', target, *kind, str(source), '-o', str(bundle / name)], check=True)
    return app


def refused(call):
    try:
        call()
    except SystemExit as stop:
        return str(stop)
    raise AssertionError('not refused')


def main():
    reader = sys.argv[1]

    def read(path):
        return subprocess.run([reader, str(path)], check=True, capture_output=True, text=True).stdout.split()

    with tempfile.TemporaryDirectory() as name:
        tmp = Path(name)
        # A file from the puck: only whole, only with a plain name.
        good = hashlib.sha256(b'picture').hexdigest()
        for text, content in ((f'file ../x 7 {good}', b'picture'), (f'file .x 7 {good}', b'picture'), (f'file x.png 7 {good}', b'pictura'), (f'file x.png 8 {good}', b'picture')):
            (tmp / 'file-00000009.bin').write_bytes(content)
            assert refused(lambda: install.receive(tmp, 9, text, tmp / 'shots'))
        (tmp / 'file-00000009.bin').write_bytes(b'picture')
        saved = install.receive(tmp, 9, f'file x.png 7 {good}', tmp / 'shots')
        assert saved.read_bytes() == b'picture' and saved.name.endswith('-x.png') and not (tmp / 'file-00000009.bin').exists()
        app = build(tmp)
        part_entitlements = tmp / 'part-entitlements.plist'
        part_entitlements.write_bytes(plistlib.dumps({'com.apple.security.cs.allow-jit': True}, fmt=plistlib.FMT_XML))
        subprocess.run(['codesign', '--force', '--sign', '-', '--pagesize', '4096', '--identifier', 'org.example.part',
                        '--entitlements', str(part_entitlements), str(app / 'Frameworks/Part.framework')], check=True)
        assert install.entitlements_of(app / 'Frameworks/Part.framework')['com.apple.security.cs.allow-jit'] is True
        (tmp / 'a').mkdir()
        identifier, body = install.prepare(app, tmp / 'a', entitlements={'com.example': True})
        (tmp / 'p').write_bytes(body)
        action, count, start, size, named = read(tmp / 'p')
        assert (action, count, named, identifier) == ('1', '3', 'org.example.small', named) and int(start) + int(size) == len(body)
        with zipfile.ZipFile(io.BytesIO(body[int(start):])) as ipa:
            ipa.extractall(tmp / 'b')
        out = tmp / 'b/Payload/Small.app'
        subprocess.run(['codesign', '--verify', '--deep', '--strict', str(out)], check=True)
        assert install.entitlements_of(out) == {'com.example': True, 'application-identifier': 'UNIXNUPUCK.org.example.small',
                                                'keychain-access-groups': ['UNIXNUPUCK.org.example.small'], 'get-task-allow': True}
        assert install.entitlements_of(out / 'PlugIns/More.appex')['application-identifier'] == 'UNIXNUPUCK.org.example.small.more'
        part = install.entitlements_of(out / 'Frameworks/Part.framework/Part')
        assert part['com.apple.security.cs.allow-jit'] is True
        assert part['application-identifier'] == 'UNIXNUPUCK.org.example.part'
        hashes = b''.join(install.code_hashes(out))
        assert len(hashes) == 60 and body[install.HEAD.size:install.HEAD.size + 60] == hashes
        # An .ipa with its own signature kept, and what must be refused.
        (tmp / 'c').mkdir()
        (tmp / 'x.ipa').write_bytes(body[int(start):])
        assert install.prepare(tmp / 'x.ipa', tmp / 'c', keep_signature=True)[1][:install.HEAD.size + 60][24 + 8:] == body[:install.HEAD.size + 60][24 + 8:]
        binary = bytearray((app / 'Small').read_bytes())
        at = 32
        while struct.unpack_from('<I', binary, at)[0] != install.LC_ENCRYPTION_INFO_64:
            at += struct.unpack_from('<I', binary, at + 4)[0]
        struct.pack_into('<I', binary, at + 16, 1)
        (app / 'Small').write_bytes(binary)
        (tmp / 'd').mkdir()
        assert 'App Store' in refused(lambda: install.prepare(app, tmp / 'd'))
        (tmp / 'e').mkdir()
        (tmp / 'f').mkdir()
        assert 'simulator' in refused(lambda: install.prepare(build(tmp / 'e', 'arm64-apple-xros27.0-simulator', 'xrsimulator'), tmp / 'f'))
        for wrong in ('../x', 'a..b', '.a', '', 'a/b', 'a' * 128):
            refused(lambda: install.package(install.REMOVE, wrong))
        for action in (install.OPEN, install.CLOSE, install.SHOT, install.LATEST, install.RECORD, install.RECORDED, install.LOGS, install.ROOM):
            (tmp / 'o').write_bytes(install.package(action, 'org.example.small'))
            assert read(tmp / 'o')[:2] == [str(action), '0']
        # Files: the path follows the head, the file starts at 4096.
        (tmp / 'f1').write_bytes(install.file_package(install.PUT, 'a film.mov', 5) + b'12345')
        assert read(tmp / 'f1') == ['14', '0', '4096', '5', 'new']
        (tmp / 'f1').write_bytes(install.file_package(install.PUT, 'a film.mov', 5, True) + b'1234')
        assert read(tmp / 'f1') == ['invalid']
        for action, path in ((install.GET, '/private/var/tmp/\u00fc'), (install.LIST, '')):
            (tmp / 'f1').write_bytes(install.file_package(action, path))
            assert read(tmp / 'f1')[:4] == [str(action), '0', '0', '0']
        for wrong in ('../x', 'a/../b', 'x' * 1024, 'a\0b'):
            refused(lambda: install.file_package(install.GET, wrong))
        own = install.argparse.Namespace(of='org.example.small')
        assert install.on_puck(own, 'x y') == 'app:org.example.small/Documents/x y' and install.on_puck(own, '') == 'app:org.example.small/Documents'
        assert install.on_puck(own, '/private/var/x') == '/private/var/x' and install.on_puck(install.argparse.Namespace(of=None), 'x') == 'x'
        assert 'empty' in refused(lambda: install.file_package(install.PUT, 'x', 0))
        (tmp / 'file-00000009.bin').write_bytes(b'picture')
        assert install.receive(tmp, 9, f'file pulled 7 {good}', tmp / 'shots', tmp / 'shots/a b') == tmp / 'shots/a b'
        tool = next(p for p in next((tmp / 'a/Payload').iterdir()).iterdir() if p.is_file() and install.inspect(p)[1])
        (tmp / 't').write_bytes(install.package(install.TOOL, 'arkitd', install.code_hashes(tool), tool.read_bytes()))
        assert read(tmp / 't')[:2] == ['5', '1']
        (tmp / 'k').write_bytes(install.package(install.ABORT, 'backboardd'))
        assert read(tmp / 'k')[:2] == ['6', '0']
        (tmp / 'r').write_bytes(install.package(install.REMOVE, 'org.example.small'))
        assert read(tmp / 'r') == ['2', '0', '0', '0', 'org.example.small']
        for change in (lambda b: b[:-1], lambda b: b'X' + b[1:], lambda b: b[:12] + b'\xff\xff\0\0' + b[16:], lambda b: b[:32] + b'../x' + b[36:]):
            (tmp / 'w').write_bytes(change(body))
            assert read(tmp / 'w') == ['invalid']
        # Through the disk server's side, with a made-up puck.
        if uxbk is None:
            print("SKIPPED: the way through the disk server (no uxbk.py; set PUCK_USBDISK)")
            return
        box, apps = uxbk.PackageBox(tmp / 'apps'), tmp / 'apps'
        number = install.offer(apps, body, 'Small.app')
        assert 'another app' in refused(lambda: install.offer(apps, body, 'Small.app'))

        # A file goes behind the head without being read whole; the server gives out both as one.
        (tmp / 'long').write_bytes(bytes(range(256)) * 9000)
        front = install.file_package(install.PUT, 'long', 2304000)
        number = install.offer(apps, front, 'long \u00fc', tmp / 'long') if not (apps / 'waiting.pkg').unlink() else 0
        _, given, _, size, sha, _ = uxbk.PACKAGE_HEAD.unpack_from(box.read(uxbk.Request(uxbk.OP_PACKAGE, 1, 0, 0, 1))[1])
        got = b''.join(box.read(uxbk.Request(uxbk.OP_PACKAGE, 1, given, at, 1))[1] for at in range((size + 511) // 512))[:size]
        assert given == number and got == front + (tmp / 'long').read_bytes() and hashlib.sha256(got).digest() == sha
        (apps / 'waiting.pkg').unlink()
        number = install.offer(apps, body, 'Small.app')

        def puck():
            _, head = box.read(uxbk.Request(uxbk.OP_PACKAGE, 1, 0, 0, 1))
            _, given, _, size, sha, label = uxbk.PACKAGE_HEAD.unpack_from(head)
            got = b''.join(box.read(uxbk.Request(uxbk.OP_PACKAGE, 1, given, at, 1))[1] for at in range((size + 511) // 512))[:size]
            good = got == body and install.hashlib.sha256(got).digest() == sha and label.rstrip(b'\0') == b'Small.app'
            box.report(uxbk.Request(uxbk.OP_REPORT, 1, given, 0, 1, b'half'.ljust(512, b'\0')))
            time.sleep(0.5)
            box.report(uxbk.Request(uxbk.OP_REPORT, 1, given, 1 if good else 2, 1, b'whole'.ljust(512, b'\0')))
        thread = threading.Thread(target=puck)
        thread.start()
        assert install.follow(apps, number, 5)
        thread.join()
        assert not list(apps.iterdir())
        assert 'no answer' in refused(lambda: install.follow(apps, install.offer(apps, body, 'Small.app'), 0.5)) and not list(apps.iterdir())
    print('PASS: signing, code hashes, package format, refusals and the way to the puck')


if __name__ == '__main__':
    main()
