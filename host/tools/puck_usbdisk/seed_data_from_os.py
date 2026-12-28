#!/usr/bin/env python3
"""seed_data_from_os.py OS_MOUNT DATA_IMG: first-install seed of a raw APFS Data container for a bridge boot.

Copies the OS volume's /private/var skeleton into the Data volume (as UniXNU's make-data-seed.py does: attached with
owners off, so ownership is the copying user's; uid 501 is also 'mobile'), and creates the directories launchd and the
container manager expect. Apple's staged apps (Files, Maps, ...) are left out, so their icons show a cloud: userspace/apps installs
them from the OS volume's /private/var/staged_system_apps. DATA_IMG comes from make_data_container.sh; it is a raw container image, attached read-write.
"""
import os, plistlib, shutil, stat, subprocess, sys, tempfile
from pathlib import Path

os_mount, image = Path(sys.argv[1]), Path(sys.argv[2])
source = os_mount / 'private/var'
if not (os_mount / 'sbin/launchd').is_file() or not source.is_dir():
    raise SystemExit(f'{os_mount}: not an IPSW OS volume')
mount = Path(tempfile.mkdtemp(prefix='puck-data-'))
attached = plistlib.loads(subprocess.check_output(['hdiutil', 'attach', '-imagekey', 'diskimage-class=CRawDiskImage',
    '-nobrowse', '-owners', 'off', '-mountpoint', str(mount), '-plist', str(image)]))
device = attached['system-entities'][0]['dev-entry']
try:
    if any(p for p in mount.iterdir() if p.name not in ('.fseventsd', '.Trashes', '.TemporaryItems')):
        raise SystemExit(f'{image}: Data volume is not empty; refusing to reseed')
    copied = 0
    for current, dirs, files in os.walk(source, followlinks=False):
        dirs[:] = [name for name in dirs if name != 'staged_system_apps']
        dest = mount / Path(current).relative_to(source)
        dest.mkdir(exist_ok=True)
        dest.chmod(stat.S_IMODE(Path(current).stat().st_mode))
        for name in list(dirs) + files:
            src, dst = Path(current) / name, dest / name
            if src.is_symlink():
                dst.symlink_to(os.readlink(src))
                if name in dirs:
                    dirs.remove(name)
            elif src.is_file():
                shutil.copy2(src, dst); copied += 1
    for name in ('keybags', 'mobile/tmp', 'tmp', 'run', 'containers/Bundle', 'containers/Data/System',
                 'containers/Shared/SystemGroup', 'containers/Temp'):
        (mount / name).mkdir(parents=True, exist_ok=True)
    (mount / 'tmp').chmod(0o1777)
    print(f'seeded {image} from {source}: {copied} files')
finally:
    subprocess.run(['hdiutil', 'detach', device], check=True, stdout=subprocess.DEVNULL)
    mount.rmdir()
