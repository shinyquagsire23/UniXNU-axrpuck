#!/usr/bin/env python3
"""Fetch the sources of the puck that are in no other public repository: clone each at its public base, apply our patches, check the result.

  sources/fetch.py                  all of them, beside this repository (../QcomIris, ../UniXNU-niobe-common/drivers/Adreno830 ...)
  sources/fetch.py --into DIR NAME  only these, below DIR
  sources/fetch.py --list           what there is

It leaves a folder that exists already alone. NAME.patch is a series of commits (git am), NAME.diff one change (git apply). Where
sources.toml names a tree, the result is compared with it: the same tree is the same source, byte for byte."""
import argparse
import subprocess
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
QUIET = ['-c', 'user.name=puck', '-c', 'user.email=puck@localhost', '-c', 'commit.gpgsign=false', '-c', 'core.autocrlf=false', '-c', 'advice.detachedHead=false']


def git(folder, *arguments):
    return subprocess.run(['git', *QUIET, '-C', str(folder), *arguments], check=True, stdout=subprocess.PIPE, text=True).stdout.strip()


def fetch(name, one, into):
    to = into / one['into']
    if to.exists() and any(to.iterdir()):
        return f'{to} is there already, left alone'
    to.mkdir(parents=True, exist_ok=True)
    git(to, 'init', '-q', '-b', one['branch'])
    git(to, 'remote', 'add', 'origin', one['url'])
    git(to, 'fetch', '-q', '--depth', '1', 'origin', one['base'])
    git(to, 'reset', '-q', '--hard', one['base'])
    patch = HERE / one['patch']
    if patch.suffix == '.patch':
        git(to, 'am', '-q', '--keep-cr', '--whitespace=nowarn', str(patch))
        tree = git(to, 'rev-parse', 'HEAD^{tree}')
        if tree != one['tree']:
            raise SystemExit(f'{name}: the tree is {tree}, not {one["tree"]}')
    else:
        git(to, 'apply', '--whitespace=nowarn', str(patch))
    if one.get('submodules'):
        git(to, 'submodule', 'update', '-q', '--init', '--depth', '1')
    return f'{to} ready' + (', tree as expected' if 'tree' in one else '')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('names', nargs='*', metavar='NAME')
    p.add_argument('--into', type=Path, default=HERE.parents[1])
    p.add_argument('--list', action='store_true')
    a = p.parse_args()
    known = tomllib.loads((HERE / 'sources.toml').read_text())
    if wrong := [n for n in a.names if n not in known]:
        raise SystemExit(f'unknown: {", ".join(wrong)}. There are {", ".join(known)}')
    for name in a.names or known:
        if a.list:
            print(f'{name}: {known[name]["what"]}; {known[name]["licence"]}; {known[name]["url"]} at {known[name]["base"][:12]}')
        else:
            print(f'{name}: {fetch(name, known[name], a.into)}', flush=True)


if __name__ == '__main__':
    sys.exit(main())
