// SPDX-License-Identifier: BSD-2-Clause-Patent
// CPU frequency (boot-arg cf) and memory speed (ddr). On at full speed by default (user, 2026-12-22).
//
//   cf=0            off: nothing is mapped or read, the cores keep the frequency the firmware left
//   cf=1            read only: the tables, the current requests and the running frequencies
//   cf=2            (default) requests the highest row of each domain's table, and the matching L3 row
//   cf=<MHz>        (300 and up) the same with the highest row at or below that frequency
//   cfl=0           leaves the L3 request alone
//   ddr=<MHz>       (needs cf) also asks for this DDR frequency and Android's LLCC frequency for it (rows in NiobeCpuFreq.h), through
//                   the same two RPMh bandwidth votes the display makes; 4224 by default, 0 off, dropped while the CPU sensors are hot
//   ddr-ab=<s>      switches that request on and off every so many seconds, to compare, and measures the memory each time
//
// The hardware is Qualcomm's EPSS, two domains (NiobeCpuFreq.h has the registers, their niobe sources and the policy). A request is a
// row index of the table the firmware wrote; only indices of a table that decoded are ever written, and the firmware sets the voltage.
// Android's driver writes the same registers. Nothing here outlasts a reset: a boot of Android starts from its own firmware state.
// The voted level is fixed (no load governor): the cores' clocks stop in WFI. Every 500 ms the thread reads the CPU temperature
// sensors (tsens0) and lowers the request while they are hot; without a valid reading it does not raise it. The firmware's own limits stay
// active under this. With ddr=0 DDR and LLCC votes are not touched.
//
// Reports ("axrpuck cpufreq: ..."): at start, 5 s and 30 s later, then every minute, and each change the heat makes. In
// "d0 run 1363 vote 6@1363 act 640/1290": run is the domain's running frequency now (it can drop while the whole cluster idles), vote
// the requested row, act each CPU's active cycles over the last 500 ms in MHz (a busy CPU's is its real frequency).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "NiobeCpuFreq.h"
#include "AxrpuckAdsp.h"

// ArmCpu.cpp's per-core start and interrupt counters.
extern volatile uint32_t armcpu_smp_step[8], armcpu_smp_fail[8], armcpu_core_timer[8], armcpu_core_sgi[8], armcpu_smp_running;
extern volatile uint64_t armcpu_ipi_sent;
extern "C" volatile uint32_t native_sigp_recovered;       // niobe-smp-start.patch: cores that had lost their start-up IPI
extern "C" volatile uint64_t niobe_smp_marks[8][8];   // niobe-smp-marks.patch

namespace {
using namespace niobe_cpufreq;

constexpr uint64_t kTsens0 = 0xc228000;                          // AxrpuckThermal.cpp has the sources
constexpr uint32_t kTmStatus = 0xa0, kTmValid = 1u << 21;
constexpr unsigned kCpuSensorFirst = 1, kCpuSensorLast = 14;
constexpr unsigned kStepMs = 500;                                // the cycle counters wrap after 1.5 s at 2.8 GHz
constexpr unsigned kRestMHz = 1200, kLongRestMHz = 700;          // black; black for five minutes, or no display at all

struct Domain {
    volatile uint8_t *va;
    bool ready, perCpu, voting;
    Table table;
    unsigned target, boot, level, allowed;                       // allowed: by the temperature
    Heat heat;
    uint32_t cycles[4], act[4];
};
Domain gDomain[kDomains];
volatile uint8_t *gL3, *gTsens;
Table gL3Table;
unsigned gL3Boot;
int gL3Level = -1;   // the last request, -1 none
bool gL3Voting;
unsigned gMode = 2, gL3Allowed = 1;

volatile uint8_t *mapWindow(uint64_t base) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, kWindow);
    IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;   // kept until reset
    if (memory) memory->release();
    return map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress()) : nullptr;
}
uint32_t rd(volatile uint8_t *at) {return *reinterpret_cast<volatile uint32_t *>(at);}
void wr(volatile uint8_t *at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(at) = value; __asm__ volatile("dsb sy" ::: "memory");}

uint32_t capMHz() {return gMode >= 300 ? gMode : 0;}
bool raising() {return gMode == 2 || gMode >= 300;}
unsigned mhz(const Table &t, unsigned row) {return row < t.count ? t.khz[row] / 1000 : 0;}

// The hottest CPU sensor in deci-degrees C.
int32_t cpuTemperature() {
    int32_t hottest = kNoTemperature;
    if (!gTsens) return hottest;
    for (unsigned n = kCpuSensorFirst; n <= kCpuSensorLast; ++n) {
        const uint32_t v = rd(gTsens + kTmStatus + 4 * n);
        if (!(v & kTmValid)) continue;
        const int32_t t = int32_t(v << 20) >> 20;
        if (hottest == kNoTemperature || t > hottest) hottest = t;
    }
    return hottest;
}
void deci(char (&out)[16], int32_t t) {
    if (t == kNoTemperature) {snprintf(out, sizeof out, "-"); return;}
    const int32_t a = t < 0 ? -t : t;
    snprintf(out, sizeof out, "%s%d.%d", t < 0 ? "-" : "", a / 10, a % 10);
}

// "name raw: xxxxxxxx ..." up to the end of the table and "name MHz[@mV]: ...".
bool readTable(const char *name, volatile uint8_t *va, bool volts, Table &out) {
    uint32_t rows[kLutRows];
    for (unsigned i = 0; i < kLutRows; ++i) rows[i] = rd(va + kRegFreqLut + 4 * i);
    const bool good = decode(rows, out);
    const unsigned shown = good ? out.count + 1 : kLutRows;
    char line[256];
    for (unsigned i = 0; i < shown;) {
        const unsigned first = i;
        size_t used = 0;
        for (; i < shown && i < first + 20; ++i) used += size_t(snprintf(line + used, sizeof line - used, " %08x", rows[i]));
        printf("axrpuck cpufreq: %s raw %u:%s\n", name, first, line);
    }
    if (!good) {printf("axrpuck cpufreq: %s table not understood, no request will be made\n", name); return false;}
    for (unsigned i = 0; i < out.count;) {
        const unsigned first = i;
        size_t used = 0;
        for (; i < out.count && i < first + 20; ++i) {
            used += size_t(snprintf(line + used, sizeof line - used, " %u", out.khz[i] / 1000));
            if (volts) used += size_t(snprintf(line + used, sizeof line - used, "@%u", rd(va + kRegVoltLut + 4 * i) & 0xfffu));
        }
        printf("axrpuck cpufreq: %s %s %u:%s\n", name, volts ? "MHz@mV" : "MHz", first, line);
    }
    return true;
}

void request(unsigned d, unsigned level) {
    Domain &c = gDomain[d];
    if (level >= c.table.count) return;
    for (unsigned n = 0; n < (c.perCpu ? kDomainCpus[d] : 1u); ++n) wr(c.va + kRegPerfState + 4 * n, level);
    c.level = level;
}

// The L3 follows the higher domain's request; the boot request is the least, except at a long rest.
void requestL3(bool low) {
    if (!gL3Voting) return;
    uint32_t cpu = 0;
    for (const Domain &c : gDomain)
        if (c.ready && c.level < c.table.count && c.table.khz[c.level] > cpu) cpu = c.table.khz[c.level];
    int level = l3LevelFor(gL3Table, l3KHzFor(cpu));
    if (!low && level < int(gL3Boot)) level = int(gL3Boot);
    if (level < 0 || level == gL3Level) return;
    if (gL3Level < 0) {   // the first request, announced as prepare() does
        printf("axrpuck cpufreq: l3 requesting row %d (%u MHz)\n", level, mhz(gL3Table, unsigned(level)));
        IOSleep(100);
    }
    wr(gL3 + kRegL3Vote, uint32_t(level));
    if (gL3Level < 0) printf("axrpuck cpufreq: l3 reads row %u\n", rd(gL3 + kRegL3Vote));
    gL3Level = level;
}

// A domain whose cores are all off may read not enabled, so this is retried every step until it has been seen enabled.
void prepare(unsigned d) {
    Domain &c = gDomain[d];
    if (!c.va || c.ready || !(rd(c.va + kRegEnable) & 1u)) return;
    c.ready = true;
    const uint32_t vote = rd(c.va + kRegPerfState), control = rd(c.va + kRegDcvsCtrl);
    c.perCpu = control & 1u;
    char name[4];
    snprintf(name, sizeof name, "d%u", d);
    const bool good = readTable(name, c.va, true, c.table);
    c.boot = vote < c.table.count ? vote : 0;
    c.level = vote;
    printf("axrpuck cpufreq: d%u boot request row %u (%u MHz) running %u MHz control %#x\n", d, vote, mhz(c.table, vote),
           (rd(c.va + kRegDomainState) & 0xffu) * kXoKHz / 1000, control);
    if (!good || !raising()) return;
    const int target = levelFor(c.table, capMHz());
    if (target < 0) {printf("axrpuck cpufreq: d%u has no row at or below %u MHz\n", d, capMHz()); return;}
    const int32_t t = cpuTemperature();
    if (t == kNoTemperature || t > kStepUp) {
        char text[16];
        deci(text, t);
        printf("axrpuck cpufreq: d%u not raised, CPU sensors %s C\n", d, text);
        return;
    }
    c.target = c.allowed = unsigned(target);
    // Logged first and given time to leave the device: should the request hang the puck, this line says which one it was.
    printf("axrpuck cpufreq: d%u requesting row %u (%u MHz)\n", d, c.target, mhz(c.table, c.target));
    IOSleep(100);
    request(d, c.target);
    c.voting = true;
    IODelay(500);
    printf("axrpuck cpufreq: d%u reads row %u, running %u MHz\n", d, rd(c.va + kRegPerfState),
           (rd(c.va + kRegDomainState) & 0xffu) * kXoKHz / 1000);
}

void prepareL3() {
    if (!gL3) return;
    const uint32_t vote = rd(gL3 + kRegL3Vote);
    const bool good = readTable("l3", gL3, false, gL3Table);
    gL3Boot = vote < gL3Table.count ? vote : 0;
    printf("axrpuck cpufreq: l3 boot request row %u (%u MHz)\n", vote, mhz(gL3Table, vote));
    gL3Voting = good && raising() && gL3Allowed;
}

// Without an elapsed time this only takes the starting counts.
void sampleCycles(uint64_t elapsedUs) {
    for (unsigned d = 0; d < kDomains; ++d) {
        Domain &c = gDomain[d];
        if (!c.ready) continue;
        for (unsigned n = 0; n < kDomainCpus[d]; ++n) {
            const uint32_t now = rd(c.va + kRegCycles + 4 * n);
            c.act[n] = elapsedUs && elapsedUs < 1500000 ? uint32_t(uint32_t(now - c.cycles[n]) / elapsedUs) : 0;
            c.cycles[n] = now;
        }
    }
}

void report(int32_t t) {
    char line[256], text[16];
    size_t used = 0;
    line[0] = 0;
    for (unsigned d = 0; d < kDomains; ++d) {
        const Domain &c = gDomain[d];
        if (!c.ready) {used += size_t(snprintf(line + used, sizeof line - used, " d%u off |", d)); continue;}
        const uint32_t vote = rd(c.va + kRegPerfState);
        used += size_t(snprintf(line + used, sizeof line - used, " d%u run %u vote %u@%u act", d,
                                (rd(c.va + kRegDomainState) & 0xffu) * kXoKHz / 1000, vote, mhz(c.table, vote)));
        for (unsigned n = 0; n < kDomainCpus[d]; ++n)
            used += size_t(snprintf(line + used, sizeof line - used, "%c%u", n ? '/' : ' ', c.act[n]));
        used += size_t(snprintf(line + used, sizeof line - used, " |"));
    }
    if (gL3) {
        const uint32_t vote = rd(gL3 + kRegL3Vote);
        snprintf(line + used, sizeof line - used, " l3 vote %u@%u |", vote, mhz(gL3Table, vote));
    }
    deci(text, t);
    printf("axrpuck cpufreq:%s cpu max %s C\n", line, text);
    // Each core's start (ArmCpu: step 7 is running, fail 0) and the timer and cross-core interrupts it took: a started core whose
    // counts stand still does no work.
    used = 0;
    for (unsigned n = 0; n < 6 && used < sizeof line; ++n)
        used += size_t(snprintf(line + used, sizeof line - used, " c%u s%u f%u t%u i%u", n, armcpu_smp_step[n], armcpu_smp_fail[n],
                                armcpu_core_timer[n], armcpu_core_sgi[n]));
    printf("axrpuck cores: running %u ipi %llu recovered %u%s\n", armcpu_smp_running, armcpu_ipi_sent, native_sigp_recovered, line);
    // Where the early start of a core that is not running stopped.
    for (unsigned n = 1; n < 6; ++n) {
        if (armcpu_smp_step[n] == 7) continue;
        const volatile uint64_t *m = niobe_smp_marks[n];
        __asm__ volatile("dc civac, %0\n\tdsb sy" :: "r"(m) : "memory");
        printf("axrpuck core %u: mark %llu esr %#llx elr %#llx far %#llx ttep %#llx refused %llu handler %#llx\n", n, m[0], m[1], m[2],
               m[3], m[4], m[6], m[5]);
    }
}

uint64_t nowUs() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000;}

uint32_t gDdrMHz = 4224, gDdrSwap;

// Nanoseconds a load takes that has to wait for the one before it, over 32 MiB in an order no prefetcher follows, in tenths; and MB/s of
// a copy between two halves of it.
void measureMemory(const char *when) {
    constexpr unsigned kBits = 19, kLoads = 300000;
    constexpr size_t kLine = 64, kBytes = kLine << kBits;
    uint8_t *buffer = static_cast<uint8_t *>(IOMallocData(kBytes));
    if (!buffer) {printf("axrpuck memory: no buffer to measure with\n"); return;}
    for (uint32_t i = 0; i < 1u << kBits; ++i) *reinterpret_cast<uint64_t *>(buffer + i * kLine) = nextInWalk(i, kBits);
    uint64_t at = 0, ns = 0, copy = 0;
    uint64_t began = mach_absolute_time();
    for (unsigned n = 0; n < kLoads; ++n) at = *reinterpret_cast<volatile uint64_t *>(buffer + at * kLine);
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    began = mach_absolute_time();
    memcpy(buffer + kBytes / 2, buffer, kBytes / 2);
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &copy);
    IOFreeData(buffer, kBytes);
    printf("axrpuck memory %s: %llu.%llu ns a load, copy %llu MB/s (%llu)\n", when, ns / kLoads, ns * 10 / kLoads % 10,
           copy ? kBytes / 2 * 1000ull / copy : 0, at);
}

// Every step. The display's own votes come about 20 s after the start, so this begins after them.
void memoryStep(unsigned step, int32_t t, bool resting) {
    constexpr unsigned kFirst = 60000 / kStepMs;
    static bool hot, on;
    const MemoryRow *row = memoryFor(gDdrMHz);
    if (!row || step < kFirst) return;
    if (t == kNoTemperature || t >= kStepDown) hot = true;
    else if (t <= kStepUp) hot = false;
    const unsigned swap = gDdrSwap * 1000 / kStepMs;
    const bool want = !hot && !resting && !(swap && (step - kFirst) / swap % 2);
    if (step != kFirst && want == on) return;
    if (step == kFirst) measureMemory("as it was");
    on = want;
    printf("axrpuck memory: %s DDR %u MHz, LLCC %u MHz\n", on ? "requesting" : "releasing", row->ddr / 1000, row->llcc / 1000);
    IOSleep(100);   // the line leaves the device first
    const int rc = axrpuck_memory_vote(1, on ? row->ddr * 4 : 0, on ? row->llcc * 16 : 0);
    IOSleep(20);
    if (rc) printf("axrpuck memory: vote failed (%d)\n", rc);
    if (!resting && (hot || step == kFirst)) measureMemory(on ? "raised" : "released");
}

void cpufreqThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "cpufreq");
    gTsens = mapWindow(kTsens0);
    gL3 = mapWindow(kL3Base);
    for (unsigned d = 0; d < kDomains; ++d) gDomain[d].va = mapWindow(kDomainBase[d]);
    if (!gTsens || !gL3 || !gDomain[0].va || !gDomain[1].va) {printf("axrpuck cpufreq: mapping failed\n"); return;}
    prepareL3();
    for (unsigned step = 0;; ++step) {
        const int32_t t = cpuTemperature();
        const int idle = axrpuck_dp_idle();
        const bool resting = idle && step > 120000 / kStepMs, low = resting && idle == 2;
        for (unsigned d = 0; d < kDomains; ++d) {
            prepare(d);
            Domain &c = gDomain[d];
            if (!c.voting) continue;
            c.allowed = heatLevel(c.heat, c.allowed, c.target, c.boot, t);
            // Black for a minute, so nobody looks: 1.2 GHz are enough until the head moves again, and after five minutes less still.
            const int calm = resting ? levelFor(c.table, low ? kLongRestMHz : kRestMHz) : -1;
            const unsigned level = calm >= 0 && unsigned(calm) < c.allowed ? unsigned(calm) : c.allowed;
            if (level == c.level) continue;
            const unsigned before = c.level;
            request(d, level);
            char text[16];
            deci(text, t);
            printf("axrpuck cpufreq: d%u row %u to %u (%u MHz) at %s C\n", d, before, level, mhz(c.table, level), text);
        }
        if (gDomain[0].voting || gDomain[1].voting) requestL3(low);
        memoryStep(step, t, resting);
        sampleCycles(0);
        const uint64_t began = nowUs();
        // At rest the first use ends the step early: the clocks are back a tenth of a second later.
        for (unsigned ms = 0; ms < kStepMs && !(resting && !axrpuck_dp_idle()); ms += 100) IOSleep(100);
        sampleCycles(nowUs() - began);
        if (step == 0 || step == 10 || step == 60 || (step && step % 120 == 0)) report(cpuTemperature());
    }
}

}  // namespace

extern "C" void axrpuck_cpufreq_start(void) {
    static bool started;
    PE_parse_boot_argn("cf", &gMode, sizeof gMode);
    if (!gMode) return;
    if (__atomic_exchange_n(&started, true, __ATOMIC_ACQ_REL)) return;
    PE_parse_boot_argn("cfl", &gL3Allowed, sizeof gL3Allowed);
    PE_parse_boot_argn("ddr", &gDdrMHz, sizeof gDdrMHz);
    PE_parse_boot_argn("ddr-ab", &gDdrSwap, sizeof gDdrSwap);
    if (gMode != 1 && !raising()) {printf("axrpuck cpufreq: cf=%u is neither 1, 2 nor a frequency in MHz, read only\n", gMode); gMode = 1;}
    printf("axrpuck cpufreq: cf=%u l3 %u\n", gMode, gL3Allowed);
    thread_t thread = nullptr;
    if (kernel_thread_start(cpufreqThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck cpufreq: thread start failed\n");
}
