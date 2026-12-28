#!/usr/bin/env python3
"""Read and decode the puck UEFI RAM mailbox (axrpuckPkg/Include/PuckMailbox.h) from running Android.

  read_mailbox.py            pull 0xC1500000 (1 MiB) with physdump.ko over adb (root), then decode
  read_mailbox.py FILE       decode a dump already on disk

Read-only: physdump copies physical memory into debugfs; nothing on the device is written except /data/local/tmp.
"""
import os, pathlib, struct, subprocess, sys

SERIAL = os.environ.get('PUCK_SERIAL') or (pathlib.Path(__file__).resolve().parents[2] / '.puck-serial').read_text().strip()
BASE, SIZE, LOG_OFF = 0xC1500000, 0x100000, 0x100
MAGIC = 0x3158424D4B435550
STAGES = {0: 'none', 1: 'SHIM', 2: 'SEC', 3: 'BDS', 4: 'EXIT_BS', 5: 'JUMP', 6: 'FALLBACK', 7: 'XNU (RAM log attached)', 8: 'XNU ESCAPE'}
FIELDS = ('Magic AblX0 ImageBase LinuxOffset LinuxSize ShimCntvct Stage LogLength ChainCntvct ChainStatus '
          'CntFrq SpinMs SpinDoneMs TestFlags PayloadOffset PayloadSize Fallback FallbackEsr FallbackElr FallbackFar '
          'PacStep PacIsar1 PacSctlr PacSigned PacAuthed PacPoisoned PacGa EscapeTarget EscapeStatus EscapeMpidr').split()


def pull(out):
    sh = ('mount -t debugfs none /sys/kernel/debug 2>/dev/null; '
          f'insmod /data/local/tmp/physdump.ko addr={BASE:#x} size={SIZE:#x} && '
          'cat /sys/kernel/debug/physdump > /data/local/tmp/mb.bin; rmmod physdump')
    subprocess.run(['adb', '-s', SERIAL, 'shell', f"su -c '{sh}'"], check=True)
    subprocess.run(['adb', '-s', SERIAL, 'pull', '/data/local/tmp/mb.bin', out], check=True,
                   stdout=subprocess.DEVNULL)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out',
                                                                'mailbox.bin')
    if len(sys.argv) == 1:
        pull(path)
    d = open(path, 'rb').read()
    h = dict(zip(FIELDS, struct.unpack_from(f'<{len(FIELDS)}Q', d, 0)))
    if h['Magic'] != MAGIC:
        print(f'no mailbox (magic {h["Magic"]:#x}): the shim never ran, or this boot did not come through it')
        return 1
    freq = h['CntFrq'] or 19200000
    print(f'stage       {STAGES.get(h["Stage"], h["Stage"])}')
    print(f'ABL x0/FDT  {h["AblX0"]:#x}   image base {h["ImageBase"]:#x}   '
          f'Linux +{h["LinuxOffset"]:#x} ({h["LinuxSize"]} B)')
    print(f'cntfrq      {h["CntFrq"]} Hz   shim at {h["ShimCntvct"] / freq:.3f} s since counter start')
    if h['PayloadSize']:
        print(f'payload     +{h["PayloadOffset"]:#x} ({h["PayloadSize"]} B)')
    if h['Fallback']:
        why = {1: 'deadman timer', 2: 'synchronous exception', 3: 'SError'}.get(h['Fallback'], h['Fallback'])
        print(f'FALLBACK    {why}   ESR {h["FallbackEsr"]:#x}  ELR {h["FallbackElr"]:#x}  FAR {h["FallbackFar"]:#x}')
    if h['Stage'] in (7, 8):
        psci = {0: 'SUCCESS', 0xffffffffffffffff: 'NOT_SUPPORTED', 0xfffffffffffffffe: 'INVALID_PARAMETERS',
                0xfffffffffffffffd: 'DENIED', 0xfffffffffffffffc: 'ALREADY_ON', 0xfffffffffffffffb: 'ON_PENDING',
                0xfffffffffffffffa: 'INTERNAL_FAILURE'}
        print(f'XNU escape  from MPIDR {h["EscapeMpidr"]:#x} to {h["EscapeTarget"]:#x}: '
              f'{psci.get(h["EscapeStatus"], hex(h["EscapeStatus"])) if h["Stage"] == 8 else "(not attempted)"}')
    if h['PacStep']:
        print(f'PAC probe   step {h["PacStep"]}/11  ISAR1 {h["PacIsar1"]:#x}  signed {h["PacSigned"]:#x}  '
              f'authed {h["PacAuthed"]:#x}  wrong-mod {h["PacPoisoned"]:#x}  pacga {h["PacGa"]:#x}')
    if h['TestFlags']:
        print(f'test flags  {h["TestFlags"]:#x}')
    if h['SpinMs']:
        print(f'spin        {h["SpinDoneMs"]} of {h["SpinMs"]} ms done')
    if h['ChainCntvct']:
        print(f'chain       {(h["ChainCntvct"] - h["ShimCntvct"]) * 1000 / freq:.1f} ms after the shim')
    if h['ChainStatus']:
        st = h['ChainStatus']
        print(f'chain error {st:#x}' + (f' (EFI error {st & 0xff})' if st >> 63 else ''))
    n = min(h['LogLength'], SIZE - LOG_OFF)
    print(f'--- log ({n} B) ---')
    sys.stdout.write(d[LOG_OFF:LOG_OFF + n].decode('ascii', 'replace'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
