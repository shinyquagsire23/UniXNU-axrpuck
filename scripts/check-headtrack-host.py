#!/usr/bin/env python3
"""Compiles package/tests/headtrack_host.c for this Mac and runs it: the head tracking filter against motion with a known answer."""
import subprocess
import sys
import tempfile
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1] / 'package'
with tempfile.TemporaryDirectory() as directory:
    binary = Path(directory) / 'headtrack'
    subprocess.run(['xcrun', 'clang', '-std=gnu17', '-O2', '-Wall', '-Wextra', '-Werror', '-I', str(PACKAGE),
                    str(PACKAGE / 'tests/headtrack_host.c'), '-o', str(binary)], check=True)
    code = subprocess.run([str(binary)]).returncode
print('PASS: head tracking' if not code else 'FAIL: head tracking')
sys.exit(code)
