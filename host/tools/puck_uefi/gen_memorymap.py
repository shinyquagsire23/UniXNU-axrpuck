#!/usr/bin/env python3
"""Generate axrpuckPkg's MemoryMapLib.c from the stock `qcom,uefimem` table in xbl_config.

The stock table is copied as is, with the attribute codes translated to Mu-Silicium's macro names (the same translation
giulia's SM8650 map shows), and with two deliberate splits:
  UEFI_FD (0xA7000000, 4 MiB)          -> FD_Reserved (1 MiB, stock XBL/UEFI left intact) + UEFI_FD (our FD, 3 MiB)
                                          + UEFI_FD_Reserved (the stock table already has it)
  Display_Reserved (0xB8000000)        -> Display_Reserved (first 16 MiB: the GOP framebuffer) + Splash_Reserved (the rest
                                          but the last MiB) + UEFI_Mailbox (0xC1500000, 1 MiB, uncached). Debug builds zero
                                          "Display_Reserved" in SEC, so it stays small and the mailbox is its own region.
NOMAP (hob 0x09) is left out, as giulia does.

With ABL_FDT (the FDT ABL hands over, e.g. captures/platform/abl_handoff.dtb), the DRAM that ABL gives Linux and the stock
table leaves out is added as HLOS_RAM_n conventional memory: /memory minus every fixed /reserved-memory region (no-map
or not) minus every region of the stock table (NOMAP included). The stock UEFI adds that DRAM at run time from the RAM
partition table (RamManagerDxe, which this firmware does not run); without it UEFI has ~570 MB and no memory above 4 GiB,
too little for DarwinBoot's XNU window (lab log 24). PuckPlatformPeiLib re-checks these regions against the live FDT.

usage: gen_memorymap.py XBL_CONFIG.dts OUT.c [ABL_FDT.dtb]
"""
import re, subprocess, sys

MAILBOX, MAILBOX_SIZE = 0xC1500000, 0x100000
FB_SIZE = 0x01000000  # GOP framebuffer at the start of Display_Reserved: 1920x1080x4 (axrpuck.dsc PCDs) fits
FD_RESERVED_SIZE = 0x100000

HOB = {'00': 'AddMem', '05': 'AddDev', '04': 'NoHob', '0a': 'AddMem'}
RTYPE = {'00': 'SYS_MEM', '01': 'MMAP_IO', '05': 'MEM_RES'}
RATTR = {'0x703c07': 'SYS_MEM_CAP', '0x400': 'UNCACHEABLE', '0x02': 'INITIALIZED'}
MTYPE = {'00': 'Reserv', '04': 'BsData', '06': 'RtData', '07': 'Conv', '0b': 'MmIO'}
CACHE = {'02': 'WRITE_BACK', '09': 'NS_DEVICE', '20': 'WRITE_THROUGH_XN', '22': 'WRITE_BACK_XN',
         '25': 'UNCACHED_UNBUFFERED_XN'}


def parse(path):
    t = open(path).read()
    rows = []
    for m in re.finditer(r'memory@[0-9a-fA-F]+ \{(.*?)\};', t, re.S):
        b = m.group(1)
        if 'mem-label' not in b:
            continue
        reg = [int(x, 16) for x in re.search(r'reg = <([^>]*)>', b).group(1).split()]
        g = lambda k: re.search(k + r' = ([^;]*);', b).group(1).strip().strip('[]<>').strip('"')
        rows.append(dict(addr=(reg[0] << 32) | reg[1], size=(reg[2] << 32) | reg[3], name=g('mem-label'),
                         hob=g('build-hob'), rtype=g('resource-type'), rattr=g('resource-attribute'),
                         mtype=g('memory-type'), cache=g('cache-attributes')))
    return rows


def fdt_ranges(dtb):
    """(memory, reserved) from ABL's FDT: /memory reg pairs and the fixed /reserved-memory regions."""
    t = subprocess.run(['dtc', '-I', 'dtb', '-O', 'dts', '-q', dtb], capture_output=True, text=True, check=True).stdout
    cells = lambda text: [int(x, 16) for x in text.split()]
    pairs = lambda c: [((c[i] << 32) | c[i + 1], (c[i + 2] << 32) | c[i + 3]) for i in range(0, len(c), 4)]
    memory = pairs(cells(re.search(r'\n\tmemory \{.*?\breg = <([^>]*)>', t, re.S).group(1)))
    i = t.index('reserved-memory {')
    depth = 0
    for j in range(i, len(t)):
        depth += t[j] == '{'
        depth -= t[j] == '}'
        if t[j] == '}' and depth == 0:
            break
    reserved = []
    for body in re.findall(r'\n\t\t[^\n{]*\{(.*?)\n\t\t\};', t[i:j], re.S):
        m = re.search(r'\breg = <([^>]*)>', body)
        if m:
            reserved += pairs(cells(m.group(1)))
    return [(a, a + s) for a, s in memory if s], [(a, a + s) for a, s in reserved if s]


def subtract(spans, holes):
    out = []
    for a, b in spans:
        pieces = [(a, b)]
        for ha, hb in holes:
            pieces = [p for x, y in pieces for p in ((x, min(y, ha)), (max(x, hb), y)) if p[0] < p[1]]
        out += pieces
    return sorted(out)


MIN_HLOS = 0x200000


def entry(name, addr, size, hob, rtype, rattr, mtype, cache):
    return f'  {{{chr(34) + name + chr(34) + ",":24}0x{addr:08X}, 0x{size:08X}, {hob + ",":8}{rtype + ",":9}{rattr + ",":13}{mtype + ",":8}{cache}}},'


def main(src, out, abl_fdt=None):
    ddr, other, regs = [], [], []
    rows = sorted(parse(src), key=lambda r: r['addr'])
    hlos = []
    if abl_fdt:
        memory, reserved = fdt_ranges(abl_fdt)
        table = [(r['addr'], r['addr'] + r['size']) for r in rows]
        for a, b in subtract(memory, reserved + table):
            a2, b2 = (a + 0xFFF) & ~0xFFF, b & ~0xFFF
            if b2 - a2 >= MIN_HLOS:
                hlos.append((a2, b2 - a2))
    for n, (a, s) in enumerate(hlos):
        rows.append(dict(addr=a, size=s, name=f'HLOS_RAM_{n}', hob='00', rtype='00', rattr='0x703c07', mtype='07',
                         cache='22'))
    rows.sort(key=lambda r: r['addr'])
    for r in rows:
        if r['hob'] == '09':
            continue
        f = [HOB[r['hob']], RTYPE[r['rtype']], RATTR[r['rattr']], MTYPE[r['mtype']], CACHE[r['cache']]]
        a, s, n = r['addr'], r['size'], r['name']
        if n == 'UEFI_FD':
            ddr.append(entry('FD_Reserved', a, FD_RESERVED_SIZE, *f))
            ddr.append(entry('UEFI_FD', a + FD_RESERVED_SIZE, s - FD_RESERVED_SIZE, *f))
        elif n == 'Display_Reserved':
            assert a < MAILBOX and MAILBOX + MAILBOX_SIZE == a + s, 'mailbox must be the tail of Display_Reserved'
            # Only the first FB_SIZE keeps the name: SimpleFbDxe takes "Display_Reserved" as its GOP framebuffer (a RAM
            # framebuffer; nothing scans it out, XNU's console and the USB screenshot read it), and DEBUG SEC's
            # ClearFrameBuffer() zeroes the region by name with the MMU and caches off: all 149 MiB took 3.5 s (lab log
            # 16), 16 MiB is ~0.4 s. The rest is renamed Splash_Reserved and left alone.
            ddr.append(entry('Display_Reserved', a, FB_SIZE, *f))
            ddr.append(entry('Splash_Reserved', a + FB_SIZE, MAILBOX - a - FB_SIZE, *f))
            ddr.append(entry('UEFI_Mailbox', MAILBOX, MAILBOX_SIZE, 'AddMem', 'MEM_RES', 'UNCACHEABLE', 'Reserv',
                             'UNCACHED_UNBUFFERED_XN'))
        elif a >= 0x80000000:
            ddr.append(entry(n, a, s, *f))
        elif r['rtype'] == '01' and r['mtype'] == '0b':
            regs.append(entry(n, a, s, *f))
        else:
            other.append(entry(n, a, s, *f))
    # Not in xbl_config's table: GCC (clock-controller@100000, 0x1f4200 B in the live DT), mapped read-mostly for
    # PuckBootManagerLib's USB clock/GDSC snapshot. 2 MiB; the next region starts at 0x400000.
    regs.insert(0, entry('GCC_CLK_CTL_REG', 0x00100000, 0x00200000, 'AddDev', 'MMAP_IO', 'UNCACHEABLE', 'MmIO',
                         'NS_DEVICE'))
    body = '\n'.join(['  // DDR Regions', *ddr, '', '  // Other Memory Regions', *other, '',
                      '  // Register Regions', *regs])
    open(out, 'w').write(f'''/**
  Android XR Puck (niobe) memory map.

  GENERATED by tools/puck_uefi/gen_memorymap.py from the stock xbl_config `qcom,uefimem` table
  (puck_fs/bootchain/xbl_config_dtbs/dtb_006c9c.dts). Do not edit by hand; edit the generator.

  Deviations from the stock table:
    - UEFI_FD is split: FD_Reserved (stock, left intact) + UEFI_FD (this firmware, FD_BASE 0xA7100000).
    - Display_Reserved keeps only its first 16 MiB (SimpleFbDxe's RAM GOP framebuffer, zeroed by DEBUG SEC); the rest
      is Splash_Reserved (zeroing all 149 MiB took 3.5 s) and its last MiB is UEFI_Mailbox (0xC1500000, uncached).
    - GCC_CLK_CTL_REG (0x00100000) is added: the stock table does not map GCC.
    - Kernel (0xA8000000, 256 MiB) stays Reserved: it holds this image, the appended Linux Image, ABL's FDT and initrd.
    - HLOS_RAM_n: DRAM ABL gives Linux that the stock table leaves out, from ABL's FDT ({abl_fdt or "not given"}):
      /memory minus fixed /reserved-memory minus the stock table. PuckPlatformPeiLib re-checks them at boot.
**/

#include <Library/MemoryMapLib.h>

STATIC
EFI_MEMORY_REGION_DESCRIPTOR
gMemoryDescriptor[] = {{
  // Name, Address, Length, HobOption, ResourceType, ResourceAttribute, MemoryType, ArmAttribute
{body}
}};

VOID
GetMemoryMap (
  OUT EFI_MEMORY_REGION_DESCRIPTOR **MemoryDescriptor,
  OUT UINT8                         *MemoryDescriptorCount)
{{
  // Pass Data
  *MemoryDescriptor      = gMemoryDescriptor;
  *MemoryDescriptorCount = ARRAY_SIZE (gMemoryDescriptor);
}}
''')
    print(f'{out}: {len(ddr)} DDR ({len(hlos)} HLOS_RAM, {sum(s for _, s in hlos) / 2**20:.0f} MiB), {len(other)} other, '
          f'{len(regs)} register regions')
    for a, s in hlos:
        print(f'  HLOS_RAM {a:#011x} + {s:#011x} ({s / 2**20:.1f} MiB)')


if __name__ == '__main__':
    main(*sys.argv[1:4])
