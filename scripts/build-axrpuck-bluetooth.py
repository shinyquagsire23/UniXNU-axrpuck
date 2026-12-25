#!/usr/bin/env python3
"""Make the add-on's Bluetooth directory for visionOS 27.2.1 (24N124): bluetoothd adapted to the puck's controller, its library, BlueTool.

  build-axrpuck-bluetooth.py OS_ROOT QCABLUETOOTH OUTDIR

OS_ROOT is the mounted system volume of the IPSW, QCABLUETOOTH a checkout of QcaBluetooth with tools/native_visionos27.py (the branch
visionos27; upstream has iPadOS and macOS only). That tool refuses any bluetoothd but this build's. OUTDIR gets
  bluetooth/bluetoothd.delta        the kernel makes bluetooth/bin/bluetoothd from the OS volume's own and this (bt=5)
  bluetooth/bin/BlueTool            over /usr/sbin, with the marker QcaBluetooth.runtime that shows the mount
  bluetooth/lib/QcaBTType0.dylib    over /usr/lib, the only place the daemon's sandbox maps libraries from
  trust.json                        three CDHashes for make-ram-trust.py --cdhash
Then, for a test image: add-addon-dir.py IN.bin OUT.bin bluetooth OUTDIR/bluetooth. OUTDIR holds Apple data: never commit it.
The launchd jobs stay Apple's: BlueTool runs as mobile there, which is enough to read the kernel's sysctl."""
import hashlib
import importlib.util
import json
import shutil
import subprocess
import sys
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem.replace('-', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    os_root, component, out = (Path(a).resolve() for a in sys.argv[1:])
    if out == DEVICE or DEVICE in out.parents:
        sys.exit('OUTDIR must lie outside the repository')
    if not (component / 'tools/native_visionos27.py').is_file():
        sys.exit(f'{component}: no tools/native_visionos27.py')
    sys.dont_write_bytecode = True
    audio = load(DEVICE / 'scripts/build-axrpuck-audio.py')   # the delta format the kernel reads
    daemon = os_root / 'usr/sbin/bluetoothd'
    userland, stage = out / 'userland', out / 'bluetooth'
    for path in (userland, stage):
        shutil.rmtree(path, ignore_errors=True)
    out.mkdir(parents=True, exist_ok=True)
    subprocess.run([sys.executable, component / 'tools/build-userland.py', userland, '--bluetoothd', daemon, '--os', 'visionos27'], check=True)
    report = json.loads((userland / 'report.json').read_text())
    source, target = daemon.read_bytes(), (userland / 'bin/bluetoothd').read_bytes()
    blob = audio.delta(source, target)
    if audio.apply(source, blob) != target:
        sys.exit('delta: does not reproduce the signed daemon')
    (stage / 'bin').mkdir(parents=True)
    (stage / 'bluetoothd.delta').write_bytes(blob)
    shutil.copy2(userland / 'bin/BlueTool', stage / 'bin/BlueTool')
    shutil.copytree(userland / 'lib', stage / 'lib')
    marker = {name: item['sha256'] for name, item in report['files'].items()}
    (stage / 'bin/QcaBluetooth.runtime').write_text(json.dumps(marker, sort_keys=True) + '\n')
    trust = {Path(name).name: item['cdhash'] for name, item in report['files'].items()}
    (out / 'trust.json').write_text(json.dumps(trust, indent=2) + '\n')
    for path in sorted(p for p in stage.rglob('*') if p.is_file()):
        print(f'{path.relative_to(stage)}: {path.stat().st_size} bytes, sha256 {hashlib.sha256(path.read_bytes()).hexdigest()[:16]}')
    print(f'PASS: {stage}\ntrust: ' + ' '.join('--cdhash ' + h for h in trust.values()))


if __name__ == '__main__':
    main()
