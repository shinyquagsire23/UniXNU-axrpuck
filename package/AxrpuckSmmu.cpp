// SPDX-License-Identifier: BSD-2-Clause-Patent
// Private stage 1 domains on the apps SMMU (see AxrpuckSmmu.h), shaped like QcomXnuUsbDebug's QcomUsbDmaDomain: a free context bank
// (unreferenced, translation off, FSR idle) and SMR slot (nothing else covers the stream, or only the boot firmware's entry for a master
// the caller has reset), the same CBA2R/CBAR/TCR2/TCR/MAIR/SCTLR values, and the same write order (bank, TLBIASID + sync, SCTLR, S2CR,
// SMR, verify, SMR valid).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include "AxrpuckSmmu.h"

namespace {
constexpr uint64_t kSmmu = 0x15000000, kSmmuBytes = 0x100000;
volatile uint8_t *gVa;
uint32_t gBusy;   // one attach at a time: slots and banks are found by reading what is in use

uint32_t rd(uint32_t offset) {return *reinterpret_cast<volatile uint32_t *>(gVa + offset);}
void wr(uint32_t offset, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(gVa + offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
uint64_t rd64(uint32_t offset) {return *reinterpret_cast<volatile uint64_t *>(gVa + offset);}
void wr64(uint32_t offset, uint64_t value) {
    *reinterpret_cast<volatile uint64_t *>(gVa + offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

bool attach(const char *name, uint16_t sid, uint16_t mask, uint64_t ttbr, uint32_t t0sz, bool reset, AxrpuckSmmuDomain *domain) {
    if (!gVa) {
        IODeviceMemory *memory = IODeviceMemory::withRange(kSmmu, kSmmuBytes);
        IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (memory) memory->release();
        if (!map) {printf("axrpuck smmu %s: map failed\n", name); return false;}
        gVa = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());   // kept
    }
    const uint32_t cr0 = rd(0), id0 = rd(0x20), id1 = rd(0x24), id2 = rd(0x28);
    if ((cr0 >> 3) & 1) {printf("axrpuck smmu %s: extended stream ids, not handled\n", name); return false;}
    const unsigned nsmr = id0 & 0xff, ncb = id1 & 0xff, ns2 = (id1 >> 16) & 0xff;
    const uint32_t shift = (id1 >> 31) ? 16 : 12, pages = 2u << ((id1 >> 28) & 7), gr1 = 1u << shift;
    if (nsmr > 128 || ncb > 128 || (((uint64_t)pages + ncb) << shift) > kSmmuBytes) return false;
    bool used[128] = {};
    const uint32_t match = (uint32_t)mask << 16 | sid;
    unsigned slot = ~0u, left = ~0u;  // left: the boot firmware's entry for this very stream
    for (unsigned n = 0; n < nsmr; ++n) {
        const uint32_t smr = rd(0x800 + 4 * n), s2cr = rd(0xc00 + 4 * n);
        if (!(smr >> 31)) {if (slot == ~0u) slot = n; continue;}
        if ((s2cr & 0xff) < ncb) used[s2cr & 0xff] = true;
        const uint32_t other = (smr >> 16) & 0x7fff;
        if ((sid ^ smr) & ~(other | mask) & 0x7fff) continue;
        const uint32_t bank = (pages + (s2cr & 0xff)) << shift;
        const bool known = (s2cr & 0xff) < ncb;
        printf("axrpuck smmu %s: smr[%u] %#x already covers stream %#x (s2cr %#x sctlr %#x ttbr0 %#llx)\n", name, n, smr, sid, s2cr,
               known ? rd(bank) : 0, known ? rd64(bank + 0x20) : 0);
        if (!reset || left != ~0u || smr != (0x80000000u | match)) return false;
        left = n;
    }
    bool asidUsed[0x100] = {};  // ASIDs 0xfc00..0xfcff
    for (unsigned i = 0; i < ncb; ++i) {
        const uint32_t cbar = rd(gr1 + 4 * i);
        if (((cbar >> 16) & 3) == 3 && ((cbar >> 8) & 0xff) < ncb) used[(cbar >> 8) & 0xff] = true;
        if (((cbar >> 16) & 3) == 0) continue;
        const uint32_t base = (pages + i) << shift;
        for (uint32_t off = 0x20; off <= 0x28; off += 8) {
            const uint16_t a = (uint16_t)(rd64(base + off) >> 48);
            if ((a & 0xff00) == 0xfc00) asidUsed[a & 0xff] = true;
        }
    }
    if (left != ~0u) slot = left;
    unsigned cb = ~0u;
    for (unsigned i = ns2; i < ncb; ++i) {
        if (used[i]) continue;
        const uint32_t base = (pages + i) << shift;
        if (rd(base) & 1) continue;
        if (rd(base + 0x58) & 0xc00001feu) continue;
        cb = i;
        break;
    }
    uint16_t asid = 0;
    for (unsigned a = 0xff; a > 0; --a) if (!asidUsed[a]) {asid = (uint16_t)(0xfc00 | a); break;}
    if (slot == ~0u || cb == ~0u || !asid) {printf("axrpuck smmu %s: no free slot/bank/asid (%u %u %#x)\n", name, slot, cb, asid); return false;}
    const uint32_t base = (pages + cb) << shift;
    wr(gr1 + 0x800 + 4 * cb, 1);                                       // CBA2R: VA64
    wr(gr1 + 4 * cb, 0x1f300);                                         // CBAR: S1 translate, S2 bypass, WB, NSH
    wr(base + 0x10, (rd(base + 0x10) & ~0x38017u) | 0x38010u | (id2 & 15));  // TCR2: SEP, AS (16-bit ASID), PASize
    wr(base + 0x30, 0x803500 | t0sz);                                  // TCR: EPD1, IS, WBWA walks
    wr64(base + 0x20, ttbr | ((uint64_t)asid << 48));                  // TTBR0
    wr64(base + 0x28, (uint64_t)asid << 48);                           // TTBR1
    wr(base + 0x38, 0x44ff);                                           // MAIR0: 0 normal WBWA, 1 normal NC
    wr(base + 0x3c, 0);
    wr(base + 0x34, 0);
    wr(base + 0x610, asid);                                            // TLBIASID
    wr(base + 0x7f0, 0xffffffffu);                                     // TLBSYNC
    unsigned spins = 0;
    while ((rd(base + 0x7f4) & 1) && spins++ < 1000) IODelay(1);
    if (spins >= 1000) {printf("axrpuck smmu %s: TLB sync timeout\n", name); return false;}
    wr(base, 0x27);                                                    // SCTLR: CFRE AFE TRE M
    if (left != ~0u) wr(0x800 + 4 * slot, match);                      // the old entry off before its target changes
    wr(0xc00 + 4 * slot, cb);                                          // S2CR: translate via cb
    wr(0x800 + 4 * slot, match);                                       // SMR, not yet valid
    if (rd(0xc00 + 4 * slot) != cb || rd(0x800 + 4 * slot) != match || rd(base) != 0x27 || (rd(base + 0x58) & 0xc00001feu)) {
        printf("axrpuck smmu %s: readback mismatch (s2cr %#x smr %#x sctlr %#x fsr %#x)\n", name, rd(0xc00 + 4 * slot),
               rd(0x800 + 4 * slot), rd(base), rd(base + 0x58));
        return false;
    }
    wr(0x800 + 4 * slot, 0x80000000u | match);                         // SMR valid
    *domain = {true, slot, cb, asid, base};
    printf("axrpuck smmu %s: stream %#x live: smr slot %u %#x, bank %u (%#x), asid %#x, ttbr0 %#llx\n", name, sid, slot,
           rd(0x800 + 4 * slot), cb, base, asid, rd64(base + 0x20));
    return true;
}
}  // namespace

bool axrpuck_smmu_attach(const char *name, uint16_t sid, uint16_t mask, uint64_t ttbr, uint32_t t0sz, bool master_reset,
                         AxrpuckSmmuDomain *domain) {
    while (__atomic_exchange_n(&gBusy, 1u, __ATOMIC_ACQUIRE)) IOSleep(1);
    const bool ok = domain->live || attach(name, sid, mask, ttbr, t0sz, master_reset, domain);
    __atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);
    return ok;
}

AxrpuckSmmuFault axrpuck_smmu_fault(const AxrpuckSmmuDomain *domain) {
    if (!domain->live) return {};
    return {rd(domain->base + 0x58), rd(domain->base + 0x68), rd64(domain->base + 0x60)};
}
