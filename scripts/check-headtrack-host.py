#!/usr/bin/env python3
"""Compiles the head tracking's host tests for this Mac and runs them: the orientation filter and the place between the camera tracker's
results against motion with a known answer, the cameras' pictures out of their USB stream, and the fan's curve."""
import subprocess
import sys
import tempfile
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1] / 'package'
code = 0
with tempfile.TemporaryDirectory() as directory:
    for name in ('headtrack', 'headplace', 'camera', 'fan'):
        binary = Path(directory) / name
        subprocess.run(['xcrun', 'clang', '-std=gnu17', '-O2', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-I', str(PACKAGE),
                        str(PACKAGE / f'tests/{name}_host.c'), '-o', str(binary)], check=True)
        failed = subprocess.run([str(binary)]).returncode
        print(f'{"FAIL" if failed else "PASS"}: {name}')
        code |= failed
sys.exit(1 if code else 0)
