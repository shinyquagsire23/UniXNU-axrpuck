#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""The compositor's frame clock (xr/AxrpuckFrames.h) when the refresh rate changes: at rest, unplugged, plugged in again."""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as folder:
    program = Path(folder) / 'frames'
    subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-O1', '-fsanitize=undefined', '-fno-sanitize-recover', '-o', program,
                    ROOT / 'xr/tests/frames_test.c'], check=True)
    subprocess.run([program], check=True)
