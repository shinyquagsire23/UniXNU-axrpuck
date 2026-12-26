#!/usr/bin/env python3
"""The puck's video processor objects for the kernel archive (imported by build-axrpuck-gpu.py).

The board's own file (package/AxrpuckVideo.cpp) is always built; it does nothing without the boot argument vpu. The driver is linked only
when its checkout is named, at the revision below or with changes of one's own on top:
  AXRPUCK_IRIS          https://github.com/UniXNU/QcomIris   GPL-2.0-only parts. Run its tools/fetch-sources.py first; this script fetches
                        nothing. A kernel with it is for the puck's owner and is not passed on.
  AXRPUCK_IRIS_ENCODER  1: with the encoder (the driver's QCOM_IRIS_ENABLE_ENCODER), otherwise the decoder alone
  AXRPUCK_IRIS_SMMU     the ArmSmmu4K headers the driver was written for (default: kits/ArmSmmu4K of the UniXNU checkout beside the tree)

The kernel already has an ArmSmmu4K, the GPU driver's, at an older revision than QcomIris needs. Both cannot have the same names in one
kernel, so the driver gets its own copy, its names prefixed with nwi_.

Alone, as a check that writes nothing into the tree:
  axrpuck_video.py --tree <built UniXNU tree> --out <directory> [--jobs 4]
compiles all of it with the tree's own compile records and lists what the objects need from the kernel.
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
from axrpuck_wireless import llvm, output  # noqa: E402
IRIS_REVISION = '3944d594347d39c4723e6fb41ac37018483e13e5'
SMMU_REVISION = '83969cd'
LINUX = 'deps/linux/drivers/media/platform/qcom/iris'


def fail(message):
    raise SystemExit('axrpuck_video: ' + message)


def checkout(path, revision):
    path = Path(path).resolve()
    if subprocess.run(['git', '-C', path, 'merge-base', '--is-ancestor', revision, 'HEAD'], stderr=subprocess.DEVNULL).returncode:
        fail(f'{path} is not at {revision[:12]} or a change of it')
    if changes := int(output('git', '-C', path, 'rev-list', '--count', revision + '..HEAD')):
        print(f'axrpuck_video: {path.name} with {changes} own change(s)')
    return path


def build(compile_board, compile_c, record, out, smmu=None, jobs=4):
    """compile_board and compile_c are build-axrpuck-gpu.py's; compile_c takes extra flags. Returns the objects for the archive."""
    out.mkdir(parents=True, exist_ok=True)
    board = out / 'AxrpuckVideo.o'
    compile_board(record, DEVICE / 'package/AxrpuckVideo.cpp', board, ['-Oz'])
    if not os.environ.get('AXRPUCK_IRIS'):
        return [board]
    iris = checkout(os.environ['AXRPUCK_IRIS'], IRIS_REVISION)
    kit = checkout(os.environ.get('AXRPUCK_IRIS_SMMU') or smmu or DEVICE.parent / 'UniXNU/kits/ArmSmmu4K', SMMU_REVISION)
    if not (iris / LINUX / 'iris_vpu_buffer.c').is_file():
        fail(f'{iris}: run tools/fetch-sources.py first')
    include = [f'-I{d}' for d in (iris / 'include', iris / 'src', iris / 'shim', iris / LINUX, kit)]
    define = ['-DQCOM_IRIS_HEAP_TABLES=1'] + (['-DQCOM_IRIS_ENABLE_ENCODER=1'] if os.environ.get('AXRPUCK_IRIS_ENCODER') == '1' else [])
    # The kernel's text has little room left below the collection's data.
    small = ['-Oz', *('-Wno-' + w for w in ('unused-parameter', 'shadow', 'sign-compare', 'sign-conversion', 'implicit-int-conversion',
                                            'shorten-64-to-32', 'cast-qual', 'cast-align'))]
    objects, work = [board], []
    for source in [*sorted((iris / 'src').glob('*.c')), iris / LINUX / 'iris_vpu_buffer.c', *sorted(kit.glob('ArmSmmu4K*.c'))]:
        work.append((compile_c, (source, out / (source.stem + '.o'), [*small, *include, *define])))
    for source in (DEVICE / 'package/AxrpuckVideoIris.cpp', *(iris / f'kernel/{n}.cpp' for n in ('IrisMedia', 'VtHost', 'VtParavirt'))):
        # IOKit's own headers and the driver's C headers are not written for the board's warning set.
        extra = [*include, *define, '-Oz', '-I', str(iris / 'kernel')]
        work.append((compile_board, (record, source, out / (source.stem + '.o'), extra)))
    with ThreadPoolExecutor(jobs) as pool:
        for job in [pool.submit(call, *arguments) for call, arguments in work]:
            job.result()
    made = [a[1] if call is compile_c else a[2] for call, a in work]
    # VtParavirt.cpp registers its IOKit classes itself, late: its initializer becomes a function it calls.
    subprocess.run([str(llvm('llvm-objcopy')), '--remove-section=__DATA,__mod_init_func', '--globalize-symbol=__GLOBAL__sub_I_VtParavirt.cpp',
                    str(out / 'VtParavirt.o')], check=True)
    names = {line.split()[-1] for line in output(llvm('llvm-nm'), '-g', '--defined-only', '--no-sort', *(out / (s.stem + '.o') for s in
             sorted(kit.glob('ArmSmmu4K*.c')))).splitlines() if len(line.split()) == 3}
    table = out / 'smmu-names.txt'
    table.write_text(''.join(f'{n} _nwi{n}\n' for n in sorted(names)))
    for obj in made:
        subprocess.run([str(llvm('llvm-objcopy')), f'--redefine-syms={table}', str(obj)], check=True)
    return objects + made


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
    objects = build(gpu.compile_board, lambda s, o, f: gpu.compile_c(s, o, gpu.C_RECORD, f), record, out, jobs=args.jobs)
    ours = [out / f'{stem}.o' for stem in ('AxrpuckAdsp', 'AxrpuckSmmu')]   # changed for the video processor
    for obj in ours:
        gpu.compile_board(record, DEVICE / f'package/{obj.stem}.cpp', obj)
    nm = [line.split() for line in output(llvm('llvm-nm'), '-g', '--no-sort', *objects, *ours).splitlines()]
    defined = {w[-1] for w in nm if len(w) == 3}
    needed = {w[-1] for w in nm if len(w) == 2 and w[0] == 'U' and not w[1].endswith('.ptrauth')} - defined   # signed pointers' local labels
    kernel = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped.noctf'
    if not kernel.is_file():
        fail(f'{kernel} is missing: --tree must be a built tree')
    have = {line.split()[-1]: line.split()[1] for line in output(llvm('llvm-nm'), '--no-sort', kernel).splitlines() if len(line.split()) == 3}
    absent = sorted(needed - set(have))
    if absent:
        fail('not in the built kernel: ' + ', '.join(absent))
    new = {line.split()[-1] for line in output(llvm('llvm-nm'), '-g', '--defined-only', '--no-sort', *objects).splitlines() if len(line.split()) == 3}
    twice = sorted(n for n in new & set(have) if have[n].isupper())
    if twice:
        fail('already in the kernel: ' + ', '.join(twice))
    text = sum(int(line.split()[-1]) for line in output(llvm('llvm-size'), '-m', *objects).splitlines()
               if line.strip().startswith('Section (__TEXT, __text)'))
    print(f'PASS: {len(objects)} video objects, {text >> 10} KiB of code, {len(needed)} outside names, all in the built kernel')


if __name__ == '__main__':
    main()
