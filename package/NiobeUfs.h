/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The puck's internal storage controller: addresses and what may be asked of it. scripts/check-ufs-host.py tests this file as the kernel builds it.
 *
 * Sources: the live device tree (ufshc@1d84000, ufsphy_mem@1d80000, gdsc@177004, gdsc@19e000, iommus 0x60), the vendor's gcc-niobe.c for the clock
 * branches (the bus clock is at 0x770e8 here, not at the SM8550's 0x770e4), JEDEC UFSHCI for the controller's registers. */
#ifndef NIOBE_UFS_H
#define NIOBE_UFS_H
#include <stdint.h>
namespace niobe_ufs {
constexpr uint64_t kHost = 0x1d84000, kGccUfs = 0x177000, kPhyGdsc = 0x19e000;
constexpr uint32_t kHostBytes = 0x3000, kGccUfsBytes = 0x1000, kPhyGdscBytes = 0x1000;
constexpr uint16_t kStream = 0x60;

// Offsets in kGccUfs.
constexpr uint32_t kReset = 0x000, kHostGdsc = 0x004;
struct Branch {const char *name; uint32_t at;};
constexpr Branch kBranches[] = {
    {"axi", 0x018}, {"ahb", 0x024}, {"tx0", 0x028}, {"rx0", 0x02c}, {"unipro", 0x068}, {"ice", 0x074}, {"aux", 0x0b0}, {"rx1", 0x0cc}, {"aggre", 0x0e8},
};
constexpr uint32_t kAhb = 0x024, kEnable = 1, kPowerOn = 1u << 31;

// The controller may be read only when it has power, is out of reset and its register clock is on: a read without them ends in a bus error.
constexpr bool readable(uint32_t hostGdsc, uint32_t ahb, uint32_t reset) {return (hostGdsc & kPowerOn) && (ahb & kEnable) && !(reset & 1);}

// UFSHCI registers that are read. None of them changes anything by being read.
constexpr Branch kHostRegisters[] = {
    {"cap", 0x00}, {"mcqcap", 0x04}, {"version", 0x08}, {"ahit", 0x18}, {"is", 0x20}, {"ie", 0x24}, {"hcs", 0x30}, {"hce", 0x34}, {"list", 0x50}, {"list-hi", 0x54},
    {"doorbell", 0x58}, {"run", 0x60}, {"tm-list", 0x70}, {"tm-list-hi", 0x74}, {"tm-doorbell", 0x78}, {"tm-run", 0x80},
};
}  // namespace niobe_ufs
#endif
