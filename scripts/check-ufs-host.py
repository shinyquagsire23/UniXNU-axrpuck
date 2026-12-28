#!/usr/bin/env python3
"""Host checks of the storage driver.

1. The register addresses against the puck's live device tree and the vendor's gcc-niobe.c (skipped with a notice when a file is absent).
2. When the controller may be read.
3. The requests: the seven that exist pass, the write only in its own mode and area the last check before the doorbell, everything else does not: each other opcode, data going out, encryption,
   another unit, every single changed bit, blocks outside the partition table, rawdump and testparti.
   Without that mode all of this is refused for every write, too.
4. The partition table check, on a made-up table and on the puck's own (--table, skipped when absent).
5. The driver writes to the controller in one place only, and nothing in it could offer the storage to visionOS.
"""
import argparse
import re
import subprocess
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
WORKSPACE = DEVICE.parents[1]
TEST = r'''
#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include "NiobeUfs.h"
using namespace niobe_ufs;
static_assert(readable(0x80000000, 1, 0), "on");
static_assert(!readable(0x7fffffff, 1, 0) && !readable(0x80000000, 0x80000000, 0) && !readable(0x80000000, 1, 1), "off");
static_assert(adoptable(1, 0x10f, 0x400, 0, 0), "as found on 2026-12-27");
static_assert(!adoptable(0, 0x10f, 0, 0, 0) && !adoptable(1, 0x10d, 0, 0, 0) && !adoptable(1, 0x10f, 0x10000, 0, 0) && !adoptable(1, 0x10f, 0, 1, 0) &&
              !adoptable(1, 0x10f, 0, 0, 1), "not idle");
static_assert(asleep(0x17, 0) && !asleep(0x17, 1) && !asleep(0x18, 0) && !asleep(0x16, 0) && !asleep(0, 0) && !asleep(1, 0), "wakes only what sleeps");
static_assert(wokeWell(0x10f) && !wokeWell(0x40f) && !wokeWell(0x00f) && !wokeWell(0x10e), "woken");
static_assert(!writable(kLinkCommand) && !writable(kHce), "not through put()");
static_assert(mayRead(0, 6) && !mayRead(0, 7) && !mayRead(6, 1) && !mayRead(5, 2) && !mayRead(0, 0), "table");
static_assert(!mayRead(4219431, 1) && !mayRead(4219431, 2) && mayRead(4219432, 256) && !mayRead(4219432, 257) && mayRead(8544552, 256) && !mayRead(8544553, 256),
              "rawdump; a read across its end into testparti is refused");
static_assert(mayWrite(9069096, 256) && mayWrite(9085479, 1) && !mayWrite(9069095, 1) && !mayWrite(9069095, 2) && !mayWrite(9085479, 2) && !mayWrite(9085480, 1) &&
              !mayWrite(9069096, 257) && !mayWrite(9069096, 0) && !mayWrite(0, 1) && !mayWrite(4219432, 1) && !mayWrite(9593384, 1), "64 MiB, nothing else");
static_assert(mayRead(9593128, 256) && !mayRead(9593129, 256) && !mayRead(9593384, 1) && !mayRead(kUnitBlocks - 1, 1) && !mayRead(~0u, 1) && !mayRead(~0u, 256), "testparti");
static unsigned failed;
#define CHECK(x) do {if (!(x)) {printf("failed line %d: %s\n", __LINE__, #x); ++failed;}} while (0)

static uint8_t list[1024], command[2048];
static uint32_t make(Ask a, uint32_t lba = 0, uint32_t blocks = 0) {memset(list, 0, sizeof list); memset(command, 0, sizeof command); return build(list, command, a, lba, blocks);}
static void requests() {
    CHECK(make(Ask::Ping) == 0 && harmless(list, command));
    CHECK(make(Ask::PowerMode) == 0 && harmless(list, command));
    CHECK(make(Ask::Ready) == 0 && harmless(list, command));
    CHECK(make(Ask::Capacity) == 8 && harmless(list, command) && le32(command + kPointersAt + 12) == 7);
    CHECK(make(Ask::Read, 4219432, 256) == 1u << 20 && harmless(list, command) && le32(list + 28) == (8u | 256u << 16));
    CHECK(command[16] == 0x28 && be32(command + 18) == 4219432 && command[23] == 1 && command[24] == 0);
    CHECK(make(Ask::Read, 0, 6) == 24576 && harmless(list, command));
    CHECK(make(Ask::Read, 9593384, 1) == ~0u && make(Ask::Read, 0, 257) == ~0u && make(Ask(9)) == ~0u);
    CHECK(make(Ask::Wake) == 0 && harmless(list, command) && command[2] == 0xd0 && command[16] == 0x1b && command[20] == 0x10);
    for (unsigned v = 0; v < 256; ++v) {                                                     // active only: not sleep, power-down, start or stop
        make(Ask::Wake); command[20] = uint8_t(v); CHECK(harmless(list, command) == (v == 0x10));
        make(Ask::Wake); command[2] = uint8_t(v); CHECK(harmless(list, command) == (v == 0xd0));
        make(Ask::Wake); command[16] = uint8_t(v); CHECK(harmless(list, command) == (v == 0x1b));
        make(Ask::Read, 4219432, 1); command[2] = uint8_t(v); CHECK(harmless(list, command) == (v == 0));
    }
    // Any other opcode, with or without data, and any other direction.
    for (unsigned op = 0; op < 256; ++op) {
        make(Ask::Ready); command[16] = uint8_t(op); CHECK(harmless(list, command) == (op == 0));
        make(Ask::Capacity); command[16] = uint8_t(op); CHECK(harmless(list, command) == (op == 0x25));
        make(Ask::Read, 4219432, 1); command[16] = uint8_t(op); CHECK(harmless(list, command) == (op == 0x28));
        make(Ask::PowerMode); command[12] = uint8_t(op); CHECK(harmless(list, command) == (op == 3));
        make(Ask::PowerMode); command[5] = uint8_t(op); CHECK(harmless(list, command) == (op == 1));
        make(Ask::Ping); command[0] = uint8_t(op); CHECK(harmless(list, command) == (op == 0 || op == 1));   // 1: TEST UNIT READY
    }
    for (uint32_t lba : {0u, 1u, 2u, 4219432u, 8544808u, 9069095u, 9085480u, 9593384u, kUnitBlocks - 1, ~0u}) CHECK(make(Ask::Write, lba, 1) == ~0u);
    CHECK(make(Ask::Write, 9069096, 256) == 1u << 20 && harmless(list, command, true) && !harmless(list, command));
    CHECK(command[1] == 0x20 && command[17] == 8 && le32(list) == 0x12000000);
    for (unsigned op = 0; op < 256; ++op) {make(Ask::Write, 9069096, 1); command[16] = uint8_t(op); CHECK(harmless(list, command, true) == (op == 0x2a) && !harmless(list, command));}
    for (Ask a : {Ask::Ping, Ask::PowerMode, Ask::Ready, Ask::Capacity, Ask::Wake}) {make(a); CHECK(harmless(list, command, true)); le32(list, 0x12000000); CHECK(!harmless(list, command, true));}
    make(Ask::Read, 9069096, 1); command[16] = 0x2a; CHECK(!harmless(list, command, true)); le32(list, 0x12000000); CHECK(!harmless(list, command, true));
    for (unsigned bit = 0; bit < 8 * (32 + kPointersAt + 16); ++bit) {                         // a write with one bit changed: refused, or still inside the area
        if (bit / 8 >= 8 && bit / 8 < 12) continue;
        make(Ask::Write, 9069104, 8);
        if (bit < 256) list[bit / 8] ^= uint8_t(1u << bit % 8); else command[(bit - 256) / 8] ^= uint8_t(1u << bit % 8);
        CHECK(!harmless(list, command));
        if (harmless(list, command, true)) CHECK(command[16] == 0x2a && mayWrite(be32(command + 18), uint32_t(command[23]) << 8 | command[24]) && be32(command + 12) == 8 * kBlock);
    }
    // Every single changed bit of every request: refused, or still one of the five with blocks that may be read.
    struct {Ask a; uint32_t lba, blocks; unsigned passes;} all[] = {{Ask::Ping, 0, 0, 0}, {Ask::PowerMode, 0, 0, 0}, {Ask::Ready, 0, 0, 0}, {Ask::Capacity, 0, 0, 0}, {Ask::Wake, 0, 0, 0}, {Ask::Read, 8544808, 8, 0}};
    for (auto &r : all) for (unsigned bit = 0; bit < 8 * (32 + 2048); ++bit) {
        if (bit / 8 >= 8 && bit / 8 < 12) continue;                                          // the result field, overwritten by the controller
        make(r.a, r.lba, r.blocks);
        if (bit < 256) list[bit / 8] ^= uint8_t(1u << bit % 8); else command[(bit - 256) / 8] ^= uint8_t(1u << bit % 8);
        if ((bit - 256) / 8 >= kPointersAt + 16 * (le32(list + 28) & 0xffff) && bit >= 256) continue;   // behind the last data pointer: not looked at by anyone
        if (!harmless(list, command)) continue;
        ++r.passes;
        const uint32_t lba = be32(command + 18), blocks = uint32_t(command[23]) << 8 | command[24];
        if (command[0] == 1 && command[16] == 0x28) CHECK(mayRead(lba, blocks) && be32(command + 12) == blocks * kBlock);
        else CHECK(command[0] == 0 || (command[0] == 1 && !command[16] && le32(list) == 1u << 28));
    }
    CHECK(!all[1].passes && !all[3].passes && !all[4].passes);
}
static void answers() {
    make(Ask::Read, 0, 6);
    uint8_t *a = command + kResponseAt;
    CHECK(judge(list, command) == 1);
    list[8] = 0; CHECK(judge(list, command) == 2);
    a[0] = 0x21; CHECK(judge(list, command) == 0);
    a[7] = 2; CHECK(judge(list, command) == 0x102); a[7] = 0;
    be32(a + 12, 512); CHECK(judge(list, command) == 5); be32(a + 12, 0);
    a[3] = 1; CHECK(judge(list, command) == 3);
}
static uint8_t table[6 * 4096];
static void seal() {le32(table + 4096 + 88, crc32(table + 8192, 32 * 128)); le32(table + 4096 + 16, crc32(table + 4096, 92, true));}
static void entry(unsigned i, const char *name, uint64_t first, uint64_t last) {
    uint8_t *e = table + 8192 + 128 * i;
    memset(e, 0, 128); e[0] = 1; le32(e + 32, uint32_t(first)); le32(e + 40, uint32_t(last));
    for (unsigned n = 0; name[n]; ++n) e[56 + 2 * n] = uint8_t(name[n]);
}
static void made() {
    uint8_t *h = table + 4096;
    memcpy(h, "EFI PART", 8); le32(h + 12, 92); h[24] = 1; le32(h + 32, kUnitBlocks - 1); h[72] = 2; h[80] = 32; h[84] = 128;
    entry(0, "metadata", 4203048, 4219431); entry(1, "rawdump", 4219432, 8544807); entry(2, "testparti", 8544808, 9593383); entry(3, "userdata", 9593384, 121774074);
    seal(); CHECK(checkTable(table) == 0);
    CHECK(crc32(reinterpret_cast<const uint8_t *>("123456789"), 9) == 0xcbf43926);
    table[8192 + 200] ^= 1; CHECK(checkTable(table) == 4); table[8192 + 200] ^= 1;
    h[40] ^= 1; CHECK(checkTable(table) == 2); h[40] ^= 1;
    entry(2, "testparti", 8544808, 9593382); seal(); CHECK(checkTable(table) == 5);
    entry(2, "testpart", 8544808, 9593383); seal(); CHECK(checkTable(table) == 6);
    entry(2, "testparti2", 9593384, 9593384); seal(); CHECK(checkTable(table) == 7);
    entry(2, "testparti", 8544808, 9593383); entry(3, "userdata", 9593383, 121774074); seal(); CHECK(checkTable(table) == 6);
}
int main(int argc, char **argv) {
    if (argc > 2) {                                                                          // the pattern, to compare with what Android reads
        FILE *f = fopen(argv[2], "wb");
        for (uint32_t b = 0; f && b < kWritten.blocks; ++b) for (uint32_t w = 0; w < 512; ++w) {const uint64_t v = patternWord(kWritten.first + b, w); fwrite(&v, 8, 1, f);}
        return !f || fclose(f);
    }
    requests(); answers(); made();
    if (argc > 1) {
        FILE *f = fopen(argv[1], "rb");
        CHECK(f && fread(table, 1, sizeof table, f) == sizeof table && checkTable(table) == 0);
        printf("crc %x\n", crc32(table, sizeof table));
        if (f) fclose(f);
    }
    if (failed) return 1;
    printf("host %llx %x\nphy %llx\ngdsc %llx\nstream %x\n", (unsigned long long)kHost, kHostBytes, (unsigned long long)kPhyGdsc,
           (unsigned long long)kGccUfs + kHostGdsc, kStream);
    printf("bcr %llx\n", (unsigned long long)kGccUfs + kReset - 0x100000);
    for (const Branch &b : kBranches) printf("clock %s %llx\n", b.name, (unsigned long long)kGccUfs + b.at - 0x100000);
    uint32_t last = 0;
    for (const Branch &r : kHostRegisters) {if (r.at + 4 > 0x304 || r.at % 4 || (r.at && r.at <= last)) return 1; last = r.at;}
    uint32_t open = 0;
    for (uint32_t at = 0; at < kHostBytes; at += 4) open += writable(at);
    printf("writable %u\n", open);
}
'''
CLOCKS = {'axi': 'gcc_ufs_phy_axi_clk', 'ahb': 'gcc_ufs_phy_ahb_clk', 'tx0': 'gcc_ufs_phy_tx_symbol_0_clk', 'rx0': 'gcc_ufs_phy_rx_symbol_0_clk',
          'unipro': 'gcc_ufs_phy_unipro_core_clk', 'ice': 'gcc_ufs_phy_ice_core_clk', 'aux': 'gcc_ufs_phy_phy_aux_clk',
          'rx1': 'gcc_ufs_phy_rx_symbol_1_clk', 'aggre': 'gcc_aggre_ufs_phy_axi_clk'}


def fail(message):
    raise SystemExit('check-ufs-host: ' + message)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dts', type=Path, default=WORKSPACE / 'captures/dt/android-live.dts')
    parser.add_argument('--gcc', type=Path, default=WORKSPACE / 'tmp/iris/ref/niobe-kernel/drivers/clk/qcom/gcc-niobe.c')
    parser.add_argument('--table', type=Path, help="the first six blocks of the puck's sda; its serial numbers stay out of Git")
    parser.add_argument('--pattern', type=Path, help='only write the 64 MiB of the write test into this file')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as work:
        source, program = Path(work) / 'test.cpp', Path(work) / 'test'
        source.write_text(TEST)
        subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-g', '-I', str(DEVICE / 'package'), str(source), '-o', str(program)], check=True)
        if args.pattern:
            subprocess.run([str(program), '-', str(args.pattern)], check=True)
            return
        ran = subprocess.run([str(program)] + ([str(args.table)] if args.table else []), capture_output=True, text=True)
        if ran.returncode:
            fail(ran.stdout + ran.stderr)
        lines = [line.split() for line in ran.stdout.splitlines()]
    values = {line[0]: line[1:] for line in lines if line[0] != 'clock'}
    clocks = {line[1]: line[2] for line in lines if line[0] == 'clock'}
    if args.dts.is_file():
        text = args.dts.read_text(errors='replace')
        node = text[text.index('ufshc@1d84000 {'):]
        node = node[:node.index('qos0')]
        if f'reg = <0x{values["host"][0]} 0x{values["host"][1]} ' not in node or f'iommus = <0x72 0x{values["stream"][0]} 0x00>' not in node:
            fail('the controller or its stream differs from the device tree')
        for key, label in (('gdsc', 'gcc_ufs_phy_gdsc'), ('phy', 'gcc_ufs_mem_phy_gdsc')):
            if f'{label}: qcom,gdsc@{values[key][0]} ' not in text:
                fail(f'{label} is not at {values[key][0]}')
    else:
        print('check-ufs-host: no device tree, addresses not compared')
    if args.gcc.is_file():
        text = args.gcc.read_text()
        for name, vendor in CLOCKS.items():
            body = re.search(r'struct clk_branch ' + vendor + r' = \{(.*?)\n\};', text, re.S).group(1)
            if int(re.search(r'\.enable_reg = (0x[0-9a-f]+)', body).group(1), 16) != int(clocks[name], 16) or 'enable_mask = BIT(0)' not in body:
                fail(f'{vendor} is not at {clocks[name]}')
        if set(CLOCKS) != set(clocks) or f'[GCC_UFS_PHY_BCR] = {{ 0x{values["bcr"][0]} }}' not in text:
            fail('the clock list or the reset differs from gcc-niobe.c')
    else:
        print('check-ufs-host: no gcc-niobe.c, clocks not compared')
    if values['writable'] != ['6']:
        fail('six registers may be written')
    if 'crc' in values:
        print('check-ufs-host: the table is the known one, crc 0x' + values['crc'][0])
    code = re.sub(r'//[^\n]*|/\*.*?\*/', '', (DEVICE / 'package/AxrpuckUfs.cpp').read_text(), flags=re.S)
    for bad in (r'IOBlockStorage', r'IOMedia', r'registerService', r'kIOMapAnywhere \| kIOMapInhibitCache\)', r'reinterpret_cast<volatile', r'axrpuck_gcc_vote', r'axrpuck_rpmh'):
        if re.search(bad, code):
            fail(f'not in this driver: {bad}')
    wake = code[code.index('bool wakeLink()'):code.index('bool takeOver()')]
    if len(re.findall(r'\.wr\(', code)) != 5 or 'if (writable(at)) gHost.wr(at, value);' not in code or \
            re.findall(r'\.wr\(([^;]*)\);', wake) != ['kLinkArg2 - 4, 0', 'kLinkArg2, 0', 'kLinkArg2 + 4, 0', 'kLinkCommand, kLinkWake'] or \
            wake.index('!asleep(') > wake.index('.wr('):
        fail('registers are written in put() and, behind asleep(), in wakeLink() only')
    if code.count('put(kDoorbell') != 1 or code.index('!harmless(list, command, gWrites)') > code.index('put(kDoorbell'):
        fail('one doorbell, behind harmless()')
    test = code[code.index('void writeTest()'):]
    if code.count('gWrites = true') != 1 or code.count('Ask::Write,') != 1 or 'gWrites = true' not in test or test.index('if (wrong)') > test.index('gWrites = true'):
        fail('writes are let through in writeTest() only, after a look at the area')
    print('check-ufs-host: ok')


if __name__ == '__main__':
    main()
