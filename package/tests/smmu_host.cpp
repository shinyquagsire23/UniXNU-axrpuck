// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host checks of the apps SMMU's domains (AxrpuckSmmu.cpp) over a page of ordinary memory instead of its registers; run by
// scripts/check-video-host.py, which writes the few IOKit names the file uses.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../AxrpuckSmmu.cpp"

alignas(4096) uint8_t gFakeRegisters[0x100000];
static int checks;
#define CHECK(x) do {++checks; if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);}} while (0)

static uint32_t &reg(uint32_t at) {return *reinterpret_cast<uint32_t *>(gFakeRegisters + at);}
static uint64_t &reg64(uint32_t at) {return *reinterpret_cast<uint64_t *>(gFakeRegisters + at);}
static constexpr uint32_t bankAt(unsigned n) {return (128 + n) * 4096;}
// As the puck's: 128 pages before the banks (bank 5 at 0x85000), 36-bit addresses.
static void fresh() {
    memset(gFakeRegisters, 0, sizeof gFakeRegisters);
    reg(0x20) = 96;
    reg(0x24) = 6u << 28 | 2u << 16 | 64;
    reg(0x28) = 1u << 4 | 1;
    for (unsigned i = 0; i < 2; ++i) {   // the boot firmware's: stream 0x800 and a range that covers 0x1900 to 0x190f
        reg(0x800 + 4 * i) = i ? 0x800f1900 : 0x80000800;
        reg(0xc00 + 4 * i) = 2 + i;
        reg(bankAt(2 + i)) = 1;
    }
    reg(bankAt(4) + 0x58) = 2;           // an idle bank with an old fault
}
struct Order {bool fail; unsigned calls; AxrpuckSmmuShared seen;};
static int program(void *context, const AxrpuckSmmuShared *s) {
    auto *o = static_cast<Order *>(context);
    ++o->calls;
    o->seen = *s;
    for (unsigned i = 0; i < s->count; ++i) CHECK(!(reg(0x800 + 4 * s->slots[i]) >> 31));   // no stream leads here yet
    if (o->fail) return -7;
    reg(s->base) = 1;
    reg64(s->base + 0x20) = static_cast<uint64_t>(s->asid) << 48;
    reg(0x1000 + 4 * s->bank) = 0x1f300;
    return 0;
}

int main() {
    const uint16_t sids[2] = {0x1980, 0x1987};
    fresh();
    Order o = {};
    AxrpuckSmmuShared s = {};
    CHECK(!axrpuck_smmu_matched("t", 0x1980) && axrpuck_smmu_matched("t", 0x1905) && axrpuck_smmu_matched("t", 0x800));
    CHECK(axrpuck_smmu_share("t", sids, 2, program, &o, &s) == 0 && o.calls == 1);
    CHECK(s.bank == 5 && s.base == 0x85000 && s.output_bits == 36 && s.count == 2 && s.asid == 0xfcff && s.va == gFakeRegisters);
    CHECK(s.slots[0] == 2 && s.slots[1] == 3);
    for (unsigned i = 0; i < 2; ++i) CHECK(reg(0x800 + 4 * s.slots[i]) == (0x80000000u | sids[i]) && reg(0xc00 + 4 * s.slots[i]) == 5);
    CHECK(axrpuck_smmu_share("t", sids, 2, program, &o, &s) == -16 && o.calls == 1);        // once only

    // The next master gets another bank and another ASID, and the shared ones stay as they are.
    AxrpuckSmmuDomain d = {};
    CHECK(axrpuck_smmu_attach("t", 0x123, 0, 0x8d89ff000ull, 32, false, &d) && d.cb == 6 && d.slot == 4 && d.asid == 0xfcfe);
    CHECK(reg(bankAt(6)) == 0x27 && reg64(bankAt(6) + 0x20) == (0xfcfeull << 48 | 0x8d89ff000ull) && reg(0xc00 + 16) == 6);
    CHECK(reg(0x800 + 16) == 0x80000123 && reg(0x800 + 8) == 0x80001980 && reg(0xc00 + 12) == 5 && reg(bankAt(5)) == 1);
    AxrpuckSmmuDomain e = {};
    CHECK(!axrpuck_smmu_attach("t", 0x1987, 0, 0x8d89ff000ull, 32, false, &e) && !e.live);

    // A bank that could not be programmed: nothing leads to it.
    fresh();
    o = {true, 0, {}};
    s = {};
    CHECK(axrpuck_smmu_share("t", sids, 2, program, &o, &s) == -7 && !s.count && !reg(0x808) && !reg(0x80c));
    // A stream the boot firmware routes, no slots, no banks, bad counts: refused before anything is written.
    const uint16_t covered[2] = {0x1980, 0x1908};
    o = {};
    CHECK(axrpuck_smmu_share("t", covered, 2, program, &o, &s) == -16);
    CHECK(axrpuck_smmu_share("t", sids, 0, program, &o, &s) == -22 && axrpuck_smmu_share("t", sids, 5, program, &o, &s) == -22);
    reg(0x20) = 3;
    CHECK(axrpuck_smmu_share("t", sids, 2, program, &o, &s) == -28);
    fresh();
    reg(0x24) = 6u << 28 | 2u << 16 | 5;
    CHECK(axrpuck_smmu_share("t", sids, 2, program, &o, &s) == -28 && !o.calls && !reg(0x808));
    printf("PASS: %d checks of the shared translation bank\n", checks);
}
