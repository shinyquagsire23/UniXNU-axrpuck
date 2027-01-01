#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""check-loader.py KERNEL.macho: would DarwinBoot load this kernel collection?

Builds the loader's own checks (ParseKernel in drivers/DarwinBoot) for this computer and runs them on the file. On the device a refusal is only
"Load Error" in the firmware's log and Android 45 s later; here the line of the check that refused is named."""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

PRELUDE = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t UINT8; typedef uint32_t UINT32; typedef uint64_t UINT64; typedef size_t UINTN; typedef int BOOLEAN; typedef int EFI_STATUS;
#define STATIC static
#define CONST const
#define TRUE 1
#define FALSE 0
#define MAX_UINT64 UINT64_MAX
#define SIZE_2MB 0x200000
#define SIZE_256MB 0x10000000
#define EFI_PAGE_MASK 0xfff
#define MIN(a,b) ((a)<(b)?(a):(b))
#define MAX(a,b) ((a)>(b)?(a):(b))
#define ZeroMem(p,n) memset(p,0,n)
#define CompareMem memcmp
#define EFI_ERROR(s) ((s)!=0)
#define EFI_SUCCESS 0
static int Refused;
#define REFUSE (Refused = Refused ? Refused : __LINE__, 1)
#define EFI_LOAD_ERROR REFUSE
#define EFI_UNSUPPORTED REFUSE
static UINT32 U32(const void *p){UINT32 v;memcpy(&v,p,4);return v;}
static UINT64 U64(const void *p){UINT64 v;memcpy(&v,p,8);return v;}
'''
MAIN = r'''
int main(int c, char **v) {
  FILE *f = c == 2 ? fopen(v[1], "rb") : NULL; if (!f) return 2;
  fseek(f, 0, SEEK_END); long n = ftell(f); rewind(f);
  UINT8 *d = malloc(n); if (!d || fread(d, 1, n, f) != (size_t)n) return 2;
  static KERNEL k; int s = ParseKernel(d, n, &k);
  if (s) { printf("%d\n", Refused); return 1; }
  printf("%zu segments, %#llx bytes\n", k.Count, (unsigned long long)(k.End - k.Base)); return 0;
}
'''


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('kernel', type=Path)
    p.add_argument('--loader', type=Path, default=Path(__file__).resolve().parents[2] / 'UniXNU/drivers/DarwinBoot/DarwinBootPkg/Driver/DarwinBoot.c')
    a = p.parse_args()
    source = a.loader.read_text()
    defines = '\n'.join(re.findall(r'^#define (?:WINDOW_SIZE|KERNEL_LIMIT|MAX_SEGMENTS)\b.*$', source, re.M))
    types = source[source.index('typedef struct {\n  UINT64  Address;'):source.index('} KERNEL;') + len('} KERNEL;')]
    begin = source.index('STATIC\nEFI_STATUS\nParseKernelHeader (')
    end = source.index('\n}\n', source.index('\nParseKernel (', begin)) + 3
    line = source.count('\n', 0, begin) + 1
    with tempfile.TemporaryDirectory() as folder:
        code, program = Path(folder) / 'loader.c', Path(folder) / 'loader'
        code.write_text(f'{PRELUDE}{defines}\n{types}\n#line {line} "DarwinBoot.c"\n{source[begin:end]}{MAIN}')
        subprocess.run(['cc', '-O1', '-o', program, code], check=True)
        r = subprocess.run([program, a.kernel], stdout=subprocess.PIPE, text=True)
    if r.returncode == 1:
        at = int(r.stdout)
        sys.exit(f'the loader refuses {a.kernel.name}: {a.loader.name}:{at}: {source.splitlines()[at - 1].strip()}')
    if r.returncode:
        sys.exit(f'cannot read {a.kernel}')
    print('loader: takes it,', r.stdout.strip())


if __name__ == '__main__':
    main()
