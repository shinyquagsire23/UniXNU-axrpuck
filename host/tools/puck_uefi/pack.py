#!/usr/bin/env python3
"""Pack the Android XR Puck UEFI boot image: puck shim + Silicium FD + stock Linux Image, in a header v4 boot.img.

  kernel field = shim (padded to 4 KiB) | SILICIUM_UEFI.fd | pad to 2 MiB | Linux arm64 Image
  no ramdisk (ABL then uses init_boot's, which the chainloaded Linux needs anyway), optional header cmdline.

Builds the shim from shim.S with Homebrew LLVM, checks the layout, and writes OUT (the boot.img) plus OUT.kernel.

usage: pack.py --fd FD --linux IMAGE --ref REF_BOOT_IMG -o OUT [--cmdline STR]
"""
import argparse, hashlib, os, struct, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
LLVM = os.environ.get('LLVM', '/opt/homebrew/opt/llvm/bin')
PAGE, SHIM_PAD, LINUX_ALIGN = 4096, 0x1000, 0x200000
FD_BASE, FD_SIZE = 0xA7100000, 0x300000


def build_shim():
    with tempfile.TemporaryDirectory() as t:
        o, elf, binf = (os.path.join(t, n) for n in ('shim.o', 'shim.elf', 'shim.bin'))
        subprocess.run([f'{LLVM}/clang', '-target', 'aarch64-none-elf', '-c', os.path.join(HERE, 'shim.S'), '-o', o],
                       check=True)
        subprocess.run([os.environ.get('LD_LLD', 'ld.lld'), '--image-base=0', '-Ttext=0', '-e', '_start', o, '-o', elf], check=True)
        subprocess.run([f'{LLVM}/llvm-objcopy', '-O', 'binary', elf, binf], check=True)
        return open(binf, 'rb').read()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--fd', required=True); ap.add_argument('--linux', required=True)
    ap.add_argument('--ref', required=True, help='reference boot.img to copy os_version from (e.g. boot_b.img)')
    ap.add_argument('--cmdline', default=''); ap.add_argument('-o', required=True)
    ap.add_argument('--spin-ms', type=int, default=0, help='spin this long after ExitBootServices (watchdog test)')
    ap.add_argument('--test-flags', type=lambda v: int(v, 0), default=0,
                    help='PUCK_TEST_* bits: 0x1 GCC USB snapshot, 0x2 also read DWC3 (followed by a USB wedge)')
    ap.add_argument('--payload', help='UniXNU FAT payload (raw FAT or UNXNFAT1), appended after Linux')
    a = ap.parse_args()

    shim = bytearray(build_shim())
    assert shim[0x38:0x3c] == b'ARM\x64' and shim[0x40:0x48] == b'PUCKSHM1', 'shim header'
    assert struct.unpack_from('<Q', shim, 0x68)[0] == FD_BASE, 'shim FD_BASE'
    assert struct.unpack_from('<I', shim, 0)[0] == 0x14000000 | (0x90 // 4), 'shim must branch over the record to 0x90'
    assert len(shim) <= SHIM_PAD, f'shim is {len(shim)} bytes'

    fd = open(a.fd, 'rb').read()
    assert len(fd) == FD_SIZE and len(fd) % 16 == 0, f'FD must be {FD_SIZE:#x} bytes'
    assert struct.unpack_from('<I', fd, 0)[0] >> 26 == 0b000101, 'FD does not start with a branch to SEC'

    linux = open(a.linux, 'rb').read()
    l_text, l_isize, l_flags = struct.unpack_from('<QQQ', linux, 8)
    assert linux[0x38:0x3c] == b'ARM\x64' and l_text == 0, 'Linux must be a raw arm64 Image with text_offset 0'

    fd_off = SHIM_PAD
    linux_off = (fd_off + len(fd) + LINUX_ALIGN - 1) // LINUX_ALIGN * LINUX_ALIGN
    linux_end = linux_off + max(l_isize, len(linux))
    payload = open(a.payload, 'rb').read() if a.payload else b''
    if payload:
        assert payload[:8] == b'UNXNFAT1' or payload[510:512] == b'\x55\xaa', 'payload is neither UNXNFAT1 nor FAT'
    payload_off = (linux_end + LINUX_ALIGN - 1) // LINUX_ALIGN * LINUX_ALIGN if payload else 0
    image_size = payload_off + len(payload) if payload else linux_end
    # ABL put its FDT at 0xb7438000 and the initrd just below 0xb8000000 for small kernels; keep clear of both
    # until a larger blob has been measured.
    assert image_size <= 0xF000000, f'kernel blob {image_size:#x} would reach ABL FDT/initrd placement'
    struct.pack_into('<Q', shim, 0x10, image_size)
    struct.pack_into('<QQQQ', shim, 0x48, fd_off, len(fd), linux_off, len(linux))
    struct.pack_into('<QQQQ', shim, 0x70, a.spin_ms, a.test_flags, payload_off, len(payload))

    kernel = bytes(shim).ljust(fd_off, b'\0') + fd
    kernel = kernel.ljust(linux_off, b'\0') + linux
    if payload:
        kernel = kernel.ljust(payload_off, b'\0') + payload
    open(a.o + '.kernel', 'wb').write(kernel)

    ref = open(a.ref, 'rb').read(PAGE)
    assert ref[:8] == b'ANDROID!'
    os_version = struct.unpack_from('<I', ref, 16)[0]
    cmd = a.cmdline.encode(); assert len(cmd) < 1536
    hdr = b'ANDROID!' + struct.pack('<IIII', len(kernel), 0, os_version, 1584) + b'\0' * 16 \
          + struct.pack('<I', 4) + cmd.ljust(1536, b'\0') + struct.pack('<I', 0)
    pad = lambda b: b + b'\0' * (-len(b) % PAGE)
    img = pad(hdr) + pad(kernel)
    open(a.o, 'wb').write(img)
    print(f'{a.o}: {len(img)} B  kernel {len(kernel)} B  (shim {len(shim)} B, FD @{fd_off:#x}, Linux @{linux_off:#x} '
          f'{len(linux)} B, image_size {image_size:#x}, spin {a.spin_ms} ms, test flags {a.test_flags:#x}, payload {len(payload)} B @{payload_off:#x})  os_version {os_version:#x}  sha256 {hashlib.sha256(img).hexdigest()[:16]}')


if __name__ == '__main__':
    main()
