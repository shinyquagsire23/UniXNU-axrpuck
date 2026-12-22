#!/usr/bin/env python3
"""Host checks of the DisplayPort modes (package/AxrpuckDpMode.h): compiles and runs package/tests/dpmode_host.c on the Mac."""
import subprocess
import tempfile
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1] / 'package'
with tempfile.TemporaryDirectory() as directory:
    binary = Path(directory) / 'dpmode_host'
    subprocess.run(['xcrun', 'clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                    str(PACKAGE / 'tests/dpmode_host.c'), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
