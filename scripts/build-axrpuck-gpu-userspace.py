#!/usr/bin/env python3
"""Build the axrpuck GPU userspace (Turnip, the metal2vulkan bridge and the NativeAdrenoMetal plugin, arm64e iOS 27 ABI)
in a tree of its own: UniXNU/out/axrpuck/gpu-userspace.

The kernel tree (out/axrpuck/<os>/axrpuck/tree) has no Adreno740 or AdrenoMetal module: the kernel GPU driver is
Adreno830 (niobe branch), linked through CONFIG_XNU_EXTRA_LD_ARCHIVES, and selecting the Adreno740 component would
also build its kernel driver and its SM8550 platform. The userspace scripts need only Adreno740's NativeAdrenoABI.h
(a superset of Adreno830's: methods 1..16 and their records are identical; the newer methods are refused by the
Adreno830 user client with kIOReturnUnsupported and Turnip gates them on the Query flags), the AdrenoMetal and
AdrenoPM4 sources, and UniXNU's scripts. This tree links those from the UniXNU checkout and copies the scripts,
UniXNU's first and then this repository's, as unixnu's tree assembly does.

Mesa: UniXNU's recorded patch list with the board's patches (scripts/data/mesa) spliced in:
  after offline-adreno-compiler-probe.patch   turnip-a8xx-backports, turnip-a830-upstream, turnip-a830-fixes
  after turnip-host-import-images.patch       turnip-a830-memory
  at the end                                  freedreno-a831-gpu-id, turnip-darwin-submit-dsb, turnip-darwin-shared-wc,
                                              turnip-early-large-constants (this board's)
The four turnip-a8xx/a830 patches are the OnePlus 13T port's (Shad0w23333/UniXNU-OnePlus13T 8c182958,
UniXNU/patches/mesa), on the same Mesa pin, in that port's order relative to the darwin backend.

Steps: --step tree (assemble only), turnip, plugin (builds the bridge too), xros, all (default: turnip, plugin, xros).

xros: the userspace is visionOS's (24N124), whose processes are VISIONOS platform binaries; the Rust bridge has no arm64e
visionOS target and the scripts build for arm64e-apple-ios27.0. This step copies build/adreno-metal-plugin27 to
build/adreno-metal-plugin27-xros, retags the plugin executable, Turnip and adrenoprobed as visionOS 27.0 (SDK 27.2) with
vtool, signs them again the way build-adreno-metal-plugin.py does (4 KiB pages, same identifiers and entitlements) and
writes the new CDHashes to its trust.json. make-gpu-addon.py takes it through ADRENO_PLUGIN_DIR.
"""
import plistlib
import re
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

DEVICE = Path(__file__).resolve().parents[1]
if not (DEVICE / 'board.toml').is_file():
    sys.exit('Run this from the axrpuck device repository (ports/UniXNU-axrpuck/scripts), not from a tree copy')
parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--unixnu', type=Path, default=DEVICE.parent / 'UniXNU')
parser.add_argument('--step', choices=('tree', 'turnip', 'plugin', 'xros', 'all'), default='all')
parser.add_argument('--target', default='ios27', choices=('ios27',))
parser.add_argument('--reuse-bridge', action='store_true', help='relink the plugin against the matching Rust archive')
parser.add_argument('--os-root', type=Path,
                    help='the mounted visionOS 24N124 OS volume: --step xros puts default-vxtc.bin (its two nominal VXTC records) in the bundle')
args = parser.parse_args()
UNIXNU = args.unixnu.resolve()
TREE = UNIXNU / 'out/axrpuck/gpu-userspace'
BOARD_PATCHES = 'scripts/data/mesa/'
SPLICE = {
    'patches/mesa/offline-adreno-compiler-probe.patch': ['turnip-a8xx-backports.patch', 'turnip-a830-upstream.patch',
                                                         'turnip-a830-fixes.patch'],
    'patches/mesa/turnip-host-import-images.patch': ['turnip-a830-memory.patch'],
}
TAIL = ['freedreno-a831-gpu-id.patch', 'turnip-darwin-submit-dsb.patch', 'turnip-darwin-shared-wc.patch',
        'turnip-early-large-constants.patch', 'turnip-a831-cche-after-ucche.patch', 'turnip-a831-linear-storage.patch',
        'turnip-a831-no-generic-clear.patch', 'turnip-darwin-oom-log.patch', 'turnip-a831-quad-control.patch',
        'turnip-darwin-cs-chunk-refused.patch', 'turnip-fragment-barycentric.patch', 'ir3-mad-mixed-size-delay.patch',
        'nir-vote-whole-ballot.patch']


def run(*command, **kwargs):
    print('+', ' '.join(str(c) for c in command), flush=True)
    subprocess.run([str(c) for c in command], check=True, **kwargs)


def link(target, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_symlink():
        path.unlink()
    elif path.exists():
        sys.exit(f'{path} exists and is not a link; inspect it')
    path.symlink_to(target)


def copy_scripts(source, destination):
    for path in sorted(source.rglob('*')):
        if path.is_dir() or '__pycache__' in path.parts:
            continue
        target = destination / path.relative_to(source)
        if target.is_symlink():
            target.unlink()
        if target.exists() and target.read_bytes() == path.read_bytes():
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(path, target)


def assemble():
    for name in ('drivers/Adreno740', 'drivers/AdrenoMetal', 'kits/AdrenoPM4', 'patches', 'components.toml'):
        if not (UNIXNU / name).exists():
            sys.exit(f'{UNIXNU / name} is missing (git submodule update --init {name})')
        link(UNIXNU / name, TREE / name)
    for name in ('build', '.cache'):
        (TREE / name).mkdir(parents=True, exist_ok=True)
    copy_scripts(UNIXNU / 'scripts', TREE / 'scripts')
    copy_scripts(DEVICE / 'scripts', TREE / 'scripts')
    pins = json.loads((UNIXNU / 'scripts/data/adreno-compiler-inputs.json').read_text())
    patches = []
    for patch in pins['patches']:
        patches.append(patch)
        patches += [BOARD_PATCHES + name for name in SPLICE.get(patch, [])]
    missing = [anchor for anchor in SPLICE if anchor not in pins['patches']]
    if missing:
        sys.exit('UniXNU no longer records ' + ', '.join(missing) + '; review where the board patches go')
    patches += [BOARD_PATCHES + name for name in TAIL]
    for patch in patches:
        if not (TREE / patch).is_file():
            sys.exit(f'missing Mesa patch {patch}')
    pins['patches'] = patches
    (TREE / 'scripts/data/adreno-compiler-inputs.json').write_text(json.dumps(pins, indent=2) + '\n')
    return pins


def mesa(pins):
    source = TREE / '.cache/mesa-work'
    if not source.exists():
        run('git', 'init', '-q', source)
        run('git', '-C', source, 'fetch', '-q', '--depth=1', pins['mesa'].get('mirror', pins['mesa']['repository']),
            pins['mesa']['commit'])
        run('git', '-C', source, 'checkout', '-q', '--detach', 'FETCH_HEAD')
        for patch in pins['patches']:
            run('git', '-C', source, 'apply', TREE / patch)
    sys.path.insert(0, str(TREE / 'scripts'))
    from mesa_patch_identity import validate_recorded_patches
    validate_recorded_patches(TREE, source, pins)
    venv = TREE / '.cache/mesa-venv'
    if not (venv / 'bin/python').is_file():
        run(sys.executable, '-m', 'venv', venv)
        run(venv / 'bin/python', '-m', 'pip', 'install', '-q', '-r', TREE / 'scripts/requirements-adreno-compiler.txt')


def translator():
    pin = json.loads((TREE / 'scripts/data/gpu-metal-vulkan-inputs.json').read_text())['translator']
    path = TREE / '.cache/gpu-reference/metal2vulkan'
    if not path.exists():
        path.mkdir(parents=True)
        run('git', 'init', '-q', path)
        run('git', '-C', path, 'fetch', '-q', '--depth=1', '--filter=blob:none', pin['repository'], pin['commit'])
        run('git', '-C', path, 'checkout', '-q', '--detach', 'FETCH_HEAD')
    elif subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip() != pin['commit']:
        sys.exit(f'{path}: translator revision differs from its pin')


def signed(path, identifier, *extra):
    run('codesign', '--force', '--sign', '-', '--pagesize', '4096', '--identifier', identifier, *extra, path)
    run('codesign', '--verify', '--strict', path)
    detail = subprocess.run(['codesign', '--display', '--verbose=4', str(path)], capture_output=True, text=True, check=True).stderr
    assert re.search(r'^Page size=4096$', detail, re.M), path
    return re.search(r'^CDHash=([a-f0-9]{40})$', detail, re.M)[1]


def retag(path):
    temporary = path.with_name(path.name + '.xros')
    run('vtool', '-set-build-version', 'visionos', '27.0', '27.2', '-replace', '-output', temporary, path)
    os.replace(temporary, path)
    shown = subprocess.check_output(['vtool', '-show-build', str(path)], text=True)
    assert 'platform VISIONOS' in shown, shown


# wakeboardd with hmd.services.cvcalibration = NO (wb-no-hw=1) loads n301-vdlc-left.bin, n301-vdlc-right.bin and default-vxtc.bin from
# /usr/share/wakeboardd.bundle, which the release image does not ship. The plugin points the two VDLCs at CVCalibration's nominal ones
# (NominalBlob/VDLCL.bin, VDLCR.bin) and default-vxtc.bin at this file: wakeboardd reads two VXTC records from it, one per eye, so it
# is NominalBlob/VXTCL.bin followed by VXTCR.bin. Apple data: made from the OS volume at build time, never committed.
NOMINAL_VXTC = (('VXTCL.bin', '58634bf78063f18237b60ac99f36ef7c4ec69d6479b983b41772de2a262ea03f'),
                ('VXTCR.bin', 'd764600cf17ca38e763235f114cca94beb7002546667aa04ebdc83f58bc57f52'))


def wakeboard_vxtc(os_root, bundle):
    import hashlib
    nominal = os_root / 'System/Library/PrivateFrameworks/CVCalibration.framework/NominalBlob'
    data = b''
    for name, digest in NOMINAL_VXTC:
        record = (nominal / name).read_bytes()
        if hashlib.sha256(record).hexdigest() != digest:
            sys.exit(f'{nominal / name} is not the pinned 24N124 record')
        data += record
    (bundle / 'default-vxtc.bin').write_bytes(data)


def xros():
    source = TREE / 'build/adreno-metal-plugin27'
    out = TREE / 'build/adreno-metal-plugin27-xros'
    if not (source / 'trust.json').is_file():
        sys.exit(f'{source} has no finished build; run --step plugin first')
    shutil.rmtree(out, ignore_errors=True)
    shutil.copytree(source, out, symlinks=True)
    bundle = out / 'NativeAdrenoMetal.bundle'
    turnip, exe, daemon = bundle / 'libvulkan_freedreno.dylib', bundle / 'NativeAdrenoMetal', out / 'adrenoprobed'
    for path in (turnip, exe, daemon):
        retag(path)
    if args.os_root:
        wakeboard_vxtc(args.os_root, bundle)
    else:
        print('note: no --os-root, so no default-vxtc.bin in the bundle (wakeboardd with wb-no-hw=1 needs it)')
    trust = json.loads((out / 'trust.json').read_text())
    trust['turnip_cdhash'] = signed(turnip, 'org.blu-sharky.turnip')
    trust['cdhash'] = signed(bundle, 'org.blu-sharky.NativeAdrenoMetal')
    trust['daemon_cdhash'] = signed(daemon, 'org.blu-sharky.adrenoprobed', '--entitlements', out / 'adrenoprobed-entitlements.plist')
    actual = plistlib.loads(subprocess.check_output(['codesign', '-d', '--entitlements', ':-', str(daemon)], stderr=subprocess.DEVNULL))
    assert actual == plistlib.loads((out / 'adrenoprobed-entitlements.plist').read_bytes()), 'the signed entitlement set differs'
    trust['executable_bytes'] = exe.stat().st_size
    trust['platform'] = 'visionOS 27.0 (retagged from arm64e-apple-ios27.0)'
    (out / 'trust.json').write_text(json.dumps(trust, indent=2) + '\n')
    print('PASS: visionOS-tagged plugin, Turnip and adrenoprobed, CDHashes', trust['cdhash'], trust['daemon_cdhash'], trust['turnip_cdhash'])


pins = assemble()
print(f'tree {TREE}: {len(pins["patches"])} Mesa patches', flush=True)
if args.step == 'tree':
    sys.exit(0)
if args.step == 'xros':
    xros()
    sys.exit(0)
mesa(pins)
if args.step in ('turnip', 'all'):
    # Mesa's meson asks glslangValidator for --no-link, which the Vulkan SDK 1.3.250 one on this host's PATH lacks: put a newer
    # one (Homebrew glslang) first when the first one on PATH refuses the option.
    env = dict(os.environ)
    first = shutil.which('glslangValidator')
    if first and b'--no-link' not in subprocess.run([first, '-h'], capture_output=True).stdout:
        for directory in ('/opt/homebrew/bin', '/usr/local/bin'):
            candidate = Path(directory) / 'glslangValidator'
            if candidate.is_file() and b'--no-link' in subprocess.run([candidate, '-h'], capture_output=True).stdout:
                env['PATH'] = directory + ':' + env['PATH']
                break
        else:
            sys.exit(f'{first} has no --no-link and no newer glslangValidator was found (brew install glslang)')
    run(sys.executable, TREE / 'scripts/build-turnip-darwin.py', '--target', args.target, env=env)
if args.step in ('plugin', 'all'):
    translator()
    run(sys.executable, TREE / 'scripts/build-adreno-metal-plugin.py', '--target', args.target, '--no-replay',
        *(['--reuse-bridge'] if args.reuse_bridge else []))
if args.step == 'all':
    xros()
