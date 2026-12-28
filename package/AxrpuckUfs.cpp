// SPDX-License-Identifier: BSD-2-Clause-Patent
// The internal storage (boot-arg ufs, off by default). It holds Android and there is no EDL recovery: see AGENTS.md, rule 2.
//
//   ufs=0   (default) nothing is mapped or read
//   ufs=1   a look: the power, clock, controller and IOMMU state the boot firmware left. No write to any register, no command
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "AxrpuckSmmu.h"
#include "NiobeUfs.h"

namespace {
using namespace niobe_ufs;

const volatile uint8_t *mapReadOnly(uint64_t base, uint32_t bytes) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, bytes);
    IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) : nullptr;
    if (memory) memory->release();
    return map ? reinterpret_cast<const volatile uint8_t *>(map->getVirtualAddress()) : nullptr;   // kept
}
uint32_t rd(const volatile uint8_t *window, uint32_t at) {return *reinterpret_cast<const volatile uint32_t *>(window + at);}

void look() {
    const volatile uint8_t *gcc = mapReadOnly(kGccUfs, kGccUfsBytes), *phy = mapReadOnly(kPhyGdsc, kPhyGdscBytes);
    if (!gcc || !phy) {printf("axrpuck ufs: no window\n"); return;}
    const uint32_t reset = rd(gcc, kReset), power = rd(gcc, kHostGdsc), ahb = rd(gcc, kAhb);
    printf("axrpuck ufs: reset %#x, host power %#x, phy power %#x\n", reset, power, rd(phy, 0));
    char line[256];
    size_t used = 0;
    line[0] = 0;
    for (const Branch &b : kBranches) used += size_t(snprintf(line + used, sizeof line - used, " %s %#x", b.name, rd(gcc, b.at)));
    printf("axrpuck ufs: clocks%s\n", line);
    printf("axrpuck ufs: stream %#x %s\n", kStream, axrpuck_smmu_matched("ufs", kStream) ? "has an entry" : "has no entry");
    if (!readable(power, ahb, reset)) {printf("axrpuck ufs: the controller is off, not read\n"); return;}
    const volatile uint8_t *host = mapReadOnly(kHost, kHostBytes);
    if (!host) {printf("axrpuck ufs: no host window\n"); return;}
    for (const Branch &r : kHostRegisters) printf("axrpuck ufs: %s %#x\n", r.name, rd(host, r.at));
    printf("axrpuck ufs: look done\n");
}

void ufsThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "ufs");
    IOSleep(60000);   // the log leaves the device by then: the last line names a read that never returned
    printf("axrpuck ufs: looking\n");
    IOSleep(1000);
    look();
}
}  // namespace

extern "C" void axrpuck_ufs_start(void) {
    unsigned mode = 0;
    PE_parse_boot_argn("ufs", &mode, sizeof mode);
    if (mode != 1) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(ufsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
