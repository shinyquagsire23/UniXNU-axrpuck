// SPDX-License-Identifier: BSD-2-Clause-Patent
// The system cache between the CPUs' L3 and memory (boot-arg llcc).
//
//   llcc=0        off: nothing is mapped or read
//   llcc=1        read only: the state the firmware left, each slice
//   llcc=2        sets up and activates the slices the vendor's driver activates at its start (CPUs, SMMU walks, write cache)
//   llcc=3        (default) also the GPU's two, as Android has them, when the GPU starts (Adreno830 calls axrpuck_llcc_gpu); no pass got faster by it (2026-12-25)
//   llcc-ab=<s>   switches the GPU's slices off and on every so many seconds, to compare; off in odd periods of the uptime (llcc=3)
//   llcc-tell=1   after 75 s, nanoseconds a dependent load takes for growing amounts of memory
//
// A slice is a user's share of the cache; memory traffic of an inactive slice passes the cache by. The firmware leaves all of them
// inactive. The registers and values are in NiobeLlcc.h with their sources. The vendor's kernel writes the same registers; nothing here
// outlasts a reset.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"
#include "NiobeCpuFreq.h"
#include "NiobeLlcc.h"

namespace {
using namespace niobe_llcc;

volatile uint8_t *gBase;
IOLock *gLock;
unsigned gMode = 3, gSwitch, gTell;
struct State {uint32_t status, attr0, attr1, attr2;} gStart[sizeof kSlices / sizeof kSlices[0]];
bool gGpuOn;

uint32_t rd(uint32_t at) {return *reinterpret_cast<volatile uint32_t *>(gBase + at);}
void wr(uint32_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(gBase + at) = value; __asm__ volatile("dsb sy" ::: "memory");}

// The caches the processor that runs this describes. Sizes in KiB; the format of the size register depends on FEAT_CCIDX.
void tellCaches() {
    uint64_t clidr, features;
    __asm__ volatile("mrs %0, clidr_el1" : "=r"(clidr));
    __asm__ volatile("mrs %0, id_aa64mmfr2_el1" : "=r"(features));
    const bool wide = features >> 20 & 15;
    char line[160];
    size_t used = 0;
    line[0] = 0;
    for (unsigned level = 0; level < 7; ++level) {
        const unsigned type = unsigned(clidr >> 3 * level) & 7;
        if (!type) break;
        uint64_t size;
        __asm__ volatile("msr csselr_el1, %1\n\tisb\n\tmrs %0, ccsidr_el1" : "=r"(size) : "r"(uint64_t(level) << 1));
        const uint64_t bytes = 16ull << (size & 7), ways = (size >> 3 & (wide ? 0x1fffff : 0x3ff)) + 1,
                       sets = (wide ? size >> 32 & 0xffffff : size >> 13 & 0x7fff) + 1;
        used += size_t(snprintf(line + used, sizeof line - used, " L%u %llu KiB %llu ways", level + 1, bytes * ways * sets / 1024, ways));
    }
    printf("axrpuck llcc: processor caches:%s\n", line);
}

State stateOf(const Slice &s) {return {rd(status(s.id)), rd(attr0(s.id)), rd(attr1(s.id)), rd(attr2(s.id))};}

void tellSlices() {
    unsigned i = 0;
    for (const Slice &s : kSlices) {
        const State &was = gStart[i++], now = stateOf(s);
        printf("axrpuck llcc: %s (%u) %s, status %#x attr %#x %#x %#x; at start %s, status %#x attr %#x %#x %#x\n", s.name, s.id,
               now.status & kStatusActive ? "ACTIVE" : "inactive", now.status, now.attr0, now.attr1, now.attr2,
               was.status & kStatusActive ? "ACTIVE" : "inactive", was.status, was.attr0, was.attr1, was.attr2);
    }
    printf("axrpuck llcc: no cap alloc %#x write scid %#x cacheable %#x oneway %#x\n", rd(kDisCapAlloc), rd(kWriteScidEn),
           rd(kWriteCacheableEn), rd(kAlgo[kAllocOneway]));
}

// llcc_update_act_ctrl
bool turn(const Slice &s, bool on) {
    const uint32_t opcode = on ? kOpcodeActivate : kOpcodeDeactivate, wrong = on ? kStatusInactive : kStatusActive;
    wr(actCtrl(s.id), opcode | kActTrigger);
    wr(actCtrl(s.id), opcode);
    for (unsigned us = 0; us < 100 && !(rd(status(s.id)) & kStatusComplete); ++us) IODelay(1);
    for (unsigned us = 0; us < 100 && (rd(status(s.id)) & wrong); ++us) IODelay(1);
    const uint32_t state = rd(status(s.id));
    wr(actClear(s.id), kClear);
    return (state & kStatusComplete) && !(state & wrong);
}

// qcom_llcc_cfg_program, then activation.
bool activate(const Slice &s) {
    wr(attr1(s.id), attr1Value(s));
    wr(attr0(s.id), 0);
    wr(attr2(s.id), kBonusWays);
    wr(kWriteScidEn, withBit(rd(kWriteScidEn), s.id, s.writeScid));
    wr(kWriteCacheableEn, withBit(rd(kWriteCacheableEn), s.id, s.writeCacheable));
    wr(kDisCapAlloc, withBit(rd(kDisCapAlloc), s.id, false));
    for (unsigned i = 0; i < 8; ++i) wr(kAlgo[i], withBit(rd(kAlgo[i]), s.id, i == kAllocOneway && s.oneway));
    if (rd(attr1(s.id)) != attr1Value(s) || rd(attr2(s.id)) != kBonusWays) {
        printf("axrpuck llcc: %s does not keep its attributes (%#x %#x), left alone\n", s.name, rd(attr1(s.id)), rd(attr2(s.id)));
        return false;
    }
    const bool good = turn(s, true);
    if (!good) printf("axrpuck llcc: %s did not become active, status %#x\n", s.name, rd(status(s.id)));
    return good;
}

// The best of five rounds for each size, in tenths of nanoseconds, in an order no prefetcher follows.
void ladder() {
    constexpr unsigned kFirst = 9, kLast = 20, kLoads = 100000;   // 32 KiB to 64 MiB of 64-byte lines
    constexpr size_t kLine = 64, kBytes = kLine << kLast;
    uint8_t *buffer = static_cast<uint8_t *>(IOMallocData(kBytes));
    if (!buffer) {printf("axrpuck llcc: no buffer to measure with\n"); return;}
    char line[256];
    size_t used = 0;
    uint64_t at = 0;
    for (unsigned bits = kFirst; bits <= kLast; ++bits) {
        for (uint32_t i = 0; i < 1u << bits; ++i)
            *reinterpret_cast<uint64_t *>(buffer + i * kLine) = niobe_cpufreq::nextInWalk(i, bits);
        uint64_t best = UINT64_MAX;
        for (unsigned round = 0; round < 5; ++round) {
            at = 0;
            const unsigned loads = kLoads > 1u << bits ? kLoads : 1u << bits;
            const uint64_t began = mach_absolute_time();
            for (unsigned n = 0; n < loads; ++n) at = *reinterpret_cast<volatile uint64_t *>(buffer + at * kLine);
            uint64_t ns;
            absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
            if (ns * 10 / loads < best) best = ns * 10 / loads;
        }
        used += size_t(snprintf(line + used, sizeof line - used, " %uK %llu.%llu", 1u << (bits - 4), best / 10, best % 10));
    }
    IOFreeData(buffer, kBytes);
    printf("axrpuck llcc ladder, ns a load:%s (%llu)\n", line, at);
}

void llccThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "llcc");
    IOSleep(75000);   // the log leaves the device by then, and the memory vote is made (AxrpuckCpuFreq.cpp)
    tellCaches();
    tellSlices();
    if (gTell) ladder();
    for (bool on = true; gSwitch && gGpuOn;) {
        uint64_t ns;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        const bool want = !(ns / 1000000000 / gSwitch % 2);
        if (want != on) {
            IOLockLock(gLock);
            bool good = true;
            for (const Slice &s : kSlices)
                if (s.gpu) good = turn(s, want) && good;
            IOLockUnlock(gLock);
            printf("axrpuck llcc: the GPU's slices %s%s at %llu s\n", want ? "on" : "off", good ? "" : " FAILED", ns / 1000000000);
            on = want;
        }
        IOSleep(500);
    }
}

}  // namespace

// The GPU's slice id for its bus interface, 0 to leave the cache alone. At every start of the GPU driver's command processor.
extern "C" uint32_t axrpuck_llcc_gpu(void) {
    if (gMode < 3 || !gBase) return 0;
    uint32_t id = 0;
    IOLockLock(gLock);
    for (const Slice &s : kSlices)
        if (s.gpu && activate(s) && s.writeScid) id = s.id;
    gGpuOn = id != 0;
    IOLockUnlock(gLock);
    return id;
}

extern "C" void axrpuck_llcc_start(void) {
    static bool started;
    PE_parse_boot_argn("llcc", &gMode, sizeof gMode);
    PE_parse_boot_argn("llcc-ab", &gSwitch, sizeof gSwitch);
    PE_parse_boot_argn("llcc-tell", &gTell, sizeof gTell);
    if (!gMode || __atomic_exchange_n(&started, true, __ATOMIC_ACQ_REL)) return;
    gLock = IOLockAlloc();
    IODeviceMemory *memory = IODeviceMemory::withRange(kBroadcast, kWindow);
    IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;   // kept until reset
    if (memory) memory->release();
    if (!gLock || !map) {printf("axrpuck llcc: mapping failed\n"); return;}
    gBase = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
    unsigned i = 0;
    for (const Slice &s : kSlices) gStart[i++] = stateOf(s);
    if (gMode >= 2) {
        IOLockLock(gLock);
        for (const Slice &s : kSlices)
            if (s.onAtStart) activate(s);
        IOLockUnlock(gLock);
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(llccThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck llcc: thread start failed\n");
}
