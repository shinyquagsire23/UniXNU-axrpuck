#!/usr/bin/env python3
"""The puck's Wi-Fi and Bluetooth objects for the kernel archive (imported by build-axrpuck-gpu.py).

The board's own files (package/AxrpuckWcnPower, AxrpuckPcie, AxrpuckWifi, AxrpuckBluetooth) are always built; they do nothing without
the boot arguments wifi and bt. The two radio drivers are linked only when their checkouts are named, at the revisions below:
  AXRPUCK_ATH12K   https://github.com/UniXNU/Ath12kWifi     Linux ath12k, mac80211, cfg80211, MHI. Run its tools/fetch-sources.sh and
                   tools/prepare.sh first; this script fetches nothing.
                   It also needs AXRPUCK_IONETWORKING, Apple's published IONetworkingFamily (axrpuck_net.py).
  AXRPUCK_QCABT    https://github.com/UniXNU/QcaBluetooth   GPL-2.0-only parts (btqca, GENI, H4). Run its tools/prepare-linux.py first.

Alone, as a check that writes nothing into the tree:
  axrpuck_wireless.py --tree <built UniXNU tree> --out <directory> [--jobs 4]
compiles all of it with the tree's own compile records and lists what the objects need from the kernel.

The way Ath12kWifi is compiled (flags, include order, the prefix for its internal names) follows UniXNU-sheng's build-ath12k-wifi.py
(BSD-2-Clause-Patent, the UniXNU contributors).
"""
import argparse
import importlib.util
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DEVICE / 'scripts'))
import axrpuck_net  # noqa: E402
SOURCES = ('AxrpuckWcnPower', 'AxrpuckPcie', 'AxrpuckWifi', 'AxrpuckBluetooth')
ATH12K_REVISION = '61c3fac122ccfdc54c4adc70eae93c545918928c'
QCABT_REVISION = 'a47409377c4f150fa8a92e5c6199a1c9bb376e2b'
# What AxrpuckWifi.cpp and AxrpuckWifiNet.cpp call; every other global name of the module (many are common in a kernel) gets the prefix nwk_.
KEEP = {'_nw_wifi_stats', '_nw_wifi_set_platform', '_nw_wifi_set_events', '_nw_wifi_start', '_nw_wifi_step', '_nw_wifi_scan',
        '_nw_wifi_bss_count', '_nw_wifi_irq_mode', '_nw_wifi_poll', '_nw_wifi_control_transport_set', '_nw_wifi_control_attach',
        '_nw_wifi_control_receive', '_nw_control_begin', '_nw_control_put', '_nw_wifi_control_detach', '_nw_wifi_control_writable',
        '_nw_wifi_status_get', '_nw_wifi_scan_frequencies', '_nw_wifi_bss_get', '_nw_wifi_connect', '_nw_wifi_disconnect', '_nw_wifi_power',
        '_nw_wifi_tx_packet', '_nw_wifi_buffer_pool_trim'}


def fail(message):
    raise SystemExit('axrpuck_wireless: ' + message)


def output(*command):
    return subprocess.run([str(c) for c in command], check=True, capture_output=True, text=True).stdout.strip()


def llvm(tool):
    return Path(output('brew', '--prefix', 'llvm')) / 'bin' / tool


def checkout(variable, revision):
    value = os.environ.get(variable)
    if not value:
        return None
    path = Path(value).resolve()
    if output('git', '-C', path, 'rev-parse', 'HEAD') != revision:
        fail(f'{path} is not at {revision[:12]}')
    return path


def scan_limit(module, out):
    """nw_abi.h with room for 64 channels in a scan request, as in later revisions of the module (the pinned one: 32). Settings names every
    2.4 and 5 GHz channel, about 40; past the limit a scan covers 6 GHz too and takes 16 s, longer than wifid waits."""
    text = (module / 'include/nw_abi.h').read_text()
    old = '#define NW_WIFI_SCAN_FREQUENCIES_MAX 32\n'
    if text.count(old) != 1:
        fail('nw_abi.h: the scan limit is not the pinned revision\'s')
    folder = out / 'limits'
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'nw_abi.h').write_text(text.replace(old, old.replace('32', '64')))
    return folder


def build_ath12k(module, triple, out, jobs):
    if not (module / 'out/cfg80211-native-protocol.c').is_file():
        fail(f'{module}: run tools/fetch-sources.sh and tools/prepare.sh first')
    out.mkdir(parents=True, exist_ok=True)
    limits = scan_limit(module, out)
    clang = output('xcrun', '-f', 'clang')
    # -Oz: the collection has about 1 MiB between the kernel's code and its data; at -O2 the driver alone is larger than that.
    flags = ['-target', triple, '-mkernel', '-Oz', '-g0', '-ffreestanding', '-fno-builtin', '-fno-common', '-fno-strict-aliasing',
             '-fwrapv', '-fno-stack-protector', '-fno-delete-null-pointer-checks', '-mgeneral-regs-only', '-momit-leaf-frame-pointer',
             '-std=gnu11', '-w', '-Wno-error', '-Wno-incompatible-pointer-types', f'-fmacro-prefix-map={module}=Ath12kWifi',
             '-DCONFIG_ATH12K_DEBUG', '-DCONFIG_CFG80211=1', '-DCONFIG_MAC80211=1', '-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0',
             '-DCONFIG_MAC80211_RC_DEFAULT=""', '-nostdinc', '-isystem', module / 'shim/libc', '-isystem',
             output(clang, '-print-resource-dir') + '/include', '-include', 'lx_pci.h', '-I', module / 'shim/include',
             '-I', limits, '-I', module / 'include', '-I', module / 'out/pinned', '-I', module / 'src', '-I', module / 'out']
    generated = module / 'out'
    folders = {'ath12k': 'ath12k-src', 'mhi': 'mhi-src', 'qmi': 'os-src', 'mac80211': 'mac80211', 'cfg80211': 'cfg80211', 'crypto': 'crypto'}
    include = {name: ['-I', generated / folder] for name, folder in folders.items()}
    include['ath12k'] += ['-I', generated / 'ath12k-src/wifi7']
    include['crypto'] = ['-I', module / 'shim/crypto'] + include['crypto']
    work = []
    for line in (module / 'tools/sources.txt').read_text().splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        tree, _, name = line.rpartition(':')
        source = generated / name if tree == 'generated' else generated / folders[tree] / name if tree else module / name
        extra = include['cfg80211'] if tree == 'generated' else include.get(tree, include['ath12k'] if name.startswith('src/') else [])
        if name.startswith('src/nw_cfg80211_') or name == 'src/nw_awdl_bridge.c':
            extra = include['cfg80211']
        elif name == 'src/nw_fils.c':
            extra = include['mac80211']
        elif name == 'src/nw_crypto_mac80211.c':
            extra = include['crypto'] + include['mac80211']
        if tree == 'crypto' and name == 'aes-siv.c':
            extra = extra + ['-Daes_siv_encrypt=nw_aes_siv_encrypt', '-Daes_siv_decrypt=nw_aes_siv_decrypt']
        prefix = 'w7_' if '/wifi7/' in str(source) else tree + '_' if tree else ''
        work.append((source, out / f'ath12k-{prefix}{source.stem}.o', extra))

    def compile_one(item):
        source, obj, extra = item
        result = subprocess.run([str(v) for v in (clang, '-c', *extra, *flags, source, '-o', obj)], capture_output=True, text=True)
        return '' if not result.returncode else f'{source}:\n{result.stderr[-2000:]}'
    with ThreadPoolExecutor(jobs) as pool:
        errors = [e for e in pool.map(compile_one, work) if e]
    if errors:
        fail(f'{len(errors)} Ath12kWifi files do not compile; the first: {errors[0]}')
    objects = [obj for _, obj, _ in work]
    names = {line.split()[-1] for line in output(llvm('llvm-nm'), '-g', '--defined-only', '--no-sort', *objects).splitlines()
             if len(line.split()) == 3}
    missing = KEEP - names
    if missing:
        fail('Ath12kWifi does not define ' + ', '.join(sorted(missing)))
    table = out / 'ath12k-names.txt'
    table.write_text(''.join(f'{n} _nwk{n}\n' for n in sorted(names - KEEP)))
    for obj in objects:
        subprocess.run([str(llvm('llvm-objcopy')), f'--redefine-syms={table}', str(obj)], check=True)
    return objects


def build(compile_board, compile_c, record, out, triple, jobs=4):
    """compile_board and compile_c are build-axrpuck-gpu.py's; compile_c takes extra flags. Returns the objects for the archive."""
    out.mkdir(parents=True, exist_ok=True)
    ath12k, qcabt = checkout('AXRPUCK_ATH12K', ATH12K_REVISION), checkout('AXRPUCK_QCABT', QCABT_REVISION)
    extra = [f'-DAXRPUCK_HAVE_ATH12K={int(bool(ath12k))}', f'-DAXRPUCK_HAVE_QCABT={int(bool(qcabt))}']
    objects = []
    for module in (ath12k, qcabt):
        if module:
            if module == ath12k:
                extra += ['-I', str(scan_limit(module, out))]
            extra += ['-I', str(module / 'include')]
    for stem in SOURCES:
        compile_board(record, DEVICE / 'package' / (stem + '.cpp'), out / (stem + '.o'), extra)
        objects.append(out / (stem + '.o'))
    if ath12k:
        headers = checkout('AXRPUCK_IONETWORKING', axrpuck_net.REVISION)
        if not headers:
            fail('AXRPUCK_ATH12K needs AXRPUCK_IONETWORKING for the network interface')
        compile_board(record, DEVICE / 'package/AxrpuckWifiNet.cpp', out / 'AxrpuckWifiNet.o', extra)
        objects.append(out / 'AxrpuckWifiNet.o')
        objects += axrpuck_net.build(compile_board, record, DEVICE / 'package/AxrpuckWlan.cpp', out / 'net', triple, headers)
        objects += build_ath12k(ath12k, triple, out, jobs)
    if qcabt:
        if not (qcabt / 'out/linux/btqca.c').is_file():
            fail(f'{qcabt}: run tools/prepare-linux.py first')
        flags = [f'-I{qcabt / d}' for d in ('include', 'src', 'shim', 'out/linux')]
        flags += ['-Wno-' + w for w in ('sign-compare', 'sign-conversion', 'implicit-int-conversion', 'shorten-64-to-32', 'shadow',
                                        'unused-parameter')]
        for name in ('src/qbt_core.c', 'src/qbt_linux.c', 'src/qbt_geni.c', 'src/qbt_transport.c', 'out/linux/btqca.c'):
            obj = out / (Path(name).stem + '.o')
            compile_c(qcabt / name, obj, flags)
            objects.append(obj)
    return objects


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tree', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--jobs', type=int, default=4)
    args = parser.parse_args()
    tree, out = args.tree.resolve(), args.out.resolve()
    if out == tree or tree in out.parents:
        fail('--out must lie outside the tree')
    spec = importlib.util.spec_from_file_location('gpu', DEVICE / 'scripts/build-axrpuck-gpu.py')
    gpu = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    os.chdir(tree)          # the board script's paths are relative to the tree
    spec.loader.exec_module(gpu)
    record = json.loads(gpu.RECORD.read_text().strip().rstrip(','))
    triple = next(v.split('=', 1)[1] for v in record['arguments'] if v.startswith('--target='))
    adsp = out / 'AxrpuckAdsp.o'
    out.mkdir(parents=True, exist_ok=True)
    objects = build(gpu.compile_board, lambda s, o, f: gpu.compile_c(s, o, gpu.BSD_RECORD, f), record, out, triple, args.jobs)
    gpu.compile_board(record, DEVICE / 'package/AxrpuckAdsp.cpp', adsp)   # holds this port's two RPMh helpers
    nm = [line.split() for line in output(llvm('llvm-nm'), '-g', '--no-sort', *objects, adsp).splitlines()]
    defined = {w[-1] for w in nm if len(w) == 3}
    needed = {w[-1] for w in nm if len(w) == 2 and w[0] == 'U' and not w[1].endswith('.ptrauth')} - defined   # signed pointers' local labels
    kernel = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped.noctf'
    if kernel.is_file():
        have = {line.split()[-1] for line in output(llvm('llvm-nm'), '--no-sort', kernel).splitlines() if len(line.split()) == 3}
        absent = sorted(needed - have)
        if absent:
            fail('not in the built kernel: ' + ', '.join(absent))
        print(f'{len(needed)} outside names, all in the built kernel')
    else:
        print(f'{len(needed)} outside names; no built kernel in the tree to look them up in')
    print(f'PASS: {len(objects)} wireless objects, {sum(o.stat().st_size for o in objects) >> 10} KiB, in {out}')


if __name__ == '__main__':
    main()
