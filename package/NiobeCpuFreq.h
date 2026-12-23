// SPDX-License-Identifier: BSD-2-Clause-Patent
// The niobe (SXR2330P) CPU frequency hardware: registers, look-up table decoding and the level and heat policy of
// AxrpuckCpuFreq.cpp. No I/O and no kernel API here, so scripts/check-cpufreq-host.py tests this file as the kernel builds it.
//
// niobe sources (reference only):
//   live device tree, qcom,cpufreq-hw: compatible "qcom,cpufreq-epss", freq-domain0 0x17d91000, freq-domain1 0x17d92000 (0x1000
//     each); cpus' qcom,freq-domain: cpu0-1 domain 0, cpu2-5 domain 1. The frequency is requested by a table index; the EPSS
//     firmware owns the voltage. SCMI (the cpucp nodes) carries only statistics and the memory latency monitors.
//   live device tree, qcom,dcvs l3: l3-base 0x17d90000, l3tbl-base 0x17d90100 (0xa0 = 40 rows), qcom,shared-offset 0x90.
//   the puck's vendor kernel, qcom-cpufreq-hw.c epss_soc_data and qcom-cpufreq-hw-debug.c (whose offsets the shipped
//     qcom-cpufreq-hw-debug.ko holds too): the offsets below; dcvs/dcvs_epss.c: the L3 table and vote.
//   live device tree, thermal zones cpuss-0/1 and cpu-0-0-0 to cpu-1-3-1: tsens0 (0xc228000) sensors 1 to 14.
#ifndef NIOBE_CPU_FREQ_H
#define NIOBE_CPU_FREQ_H
#include <stdint.h>

namespace niobe_cpufreq {

constexpr unsigned kDomains = 2;
constexpr uint64_t kDomainBase[kDomains] = {0x17d91000, 0x17d92000};
constexpr unsigned kDomainCpus[kDomains] = {2, 4};
constexpr uint64_t kL3Base = 0x17d90000;
constexpr uint64_t kWindow = 0x1000;

constexpr uint32_t kRegEnable = 0x0;        // bit 0
constexpr uint32_t kRegDomainState = 0x20;  // bits 7:0: the L value the domain runs at
constexpr uint32_t kRegDcvsCtrl = 0xb0;     // bit 0: one request register per CPU
constexpr uint32_t kRegFreqLut = 0x100;     // 40 rows of 4 bytes
constexpr uint32_t kRegVoltLut = 0x200;     // 40 rows of 4 bytes, bits 11:0 millivolts
constexpr uint32_t kRegPerfState = 0x320;   // the requested row (+ 4 * n for the domain's CPU n)
constexpr uint32_t kRegCycles = 0x3c8;      // + 4 * n: the active cycles of the domain's CPU n, 32 bits
constexpr uint32_t kRegL3Vote = 0x90;

constexpr unsigned kLutRows = 40;
constexpr uint32_t kXoKHz = 19200;          // clocks "xo"
constexpr uint32_t kAlternateKHz = 300000;  // clocks "alternate" (GPLL0, 600 MHz) / 2

struct Table {
    unsigned count;            // 0: not usable, never vote
    uint32_t khz[kLutRows];
};

inline uint32_t rowKHz(uint32_t row) {return (row >> 30) ? kXoKHz * (row & 0xffu) : kAlternateKHz;}

// The vendor driver's end of table: two rows in a row with one frequency. Unlike it, a table that has no such end, does not rise
// or leaves 200 MHz to 4 GHz is refused whole, so that no index is ever requested from a table that was not understood.
inline bool decode(const uint32_t (&rows)[kLutRows], Table &out) {
    out = {};
    unsigned n = 0;
    for (; n < kLutRows; ++n) {
        const uint32_t khz = rowKHz(rows[n]);
        if (n && khz == out.khz[n - 1]) break;
        if (khz < 200000 || khz > 4000000 || (n && khz < out.khz[n - 1])) return false;
        out.khz[n] = khz;
    }
    if (n < 2 || n == kLutRows) return false;
    out.count = n;
    return true;
}

// The highest row at or below the cap (0: none); -1 when there is none.
inline int levelFor(const Table &t, uint32_t capMHz) {
    int level = -1;
    for (unsigned i = 0; i < t.count; ++i)
        if (!capMHz || t.khz[i] / 1000 <= capMHz) level = int(i);
    return level;
}

// The L3 frequency the vendor's memory latency monitor asks for at a CPU frequency under cache misses: the live device tree's
// memlat l3 table ("gold" and "prime" are the same), looked up as memlat.c does (first row at or above the CPU frequency, in MHz).
struct L3Row {uint32_t cpuKHz, l3KHz;};
constexpr L3Row kL3Map[] = {{499200, 384000},   {652800, 556800},   {960000, 806400},   {1516800, 1209600}, {1900800, 1516800},
                            {2092800, 1612800}, {2419200, 1708800}, {2803200, 1804800}, {2880000, 2016000}};
inline uint32_t l3KHzFor(uint32_t cpuKHz) {
    constexpr unsigned n = sizeof kL3Map / sizeof kL3Map[0];
    unsigned i = 0;
    while (i + 1 < n && kL3Map[i].cpuKHz / 1000 < cpuKHz / 1000) ++i;
    return kL3Map[i].l3KHz;
}
// dcvs_epss.c commit_epss_l3: the first row at or above the frequency (the last row when there is none); -1 without a table.
inline int l3LevelFor(const Table &t, uint32_t khz) {
    for (unsigned i = 0; i < t.count; ++i)
        if (khz <= t.khz[i]) return int(i);
    return int(t.count) - 1;
}

// Heat. Every zone of the CPUs has vendor trips at 115 C or above, cluster 1's also one at 110 C; the hottest CPU sensor was about
// 40 C over the runs at the boot clocks. This backs off well below them: from 85.0 C two rows per step but not below the boot
// request, from 100.0 C the lowest row; back up one row per four steps in a row at 75.0 C or less. Without a valid reading: no
// more than the boot request.
constexpr int32_t kNoTemperature = INT32_MIN;
// The DDR frequencies (niobe.dts ddr-freq-table) with the LLCC frequency Android's memlat tables pair with the same CPU speed, in kHz.
struct MemoryRow {uint32_t ddr, llcc;};
constexpr MemoryRow kMemory[] = {{547200, 300000}, {768000, 466500}, {2092800, 600000}, {2736000, 806000}, {3187200, 806000},
                                 {3686400, 933000}, {4224000, 1066000}};
// The highest row at or below `mhz`, or null.
inline const MemoryRow *memoryFor(uint32_t mhz) {
    const MemoryRow *best = nullptr;
    for (const MemoryRow &row : kMemory)
        if (row.ddr / 1000 <= mhz) best = &row;
    return best;
}
// The next element of a walk that visits all 2^bits elements before it repeats (multiplier 1 mod 4, odd step).
inline uint32_t nextInWalk(uint32_t i, unsigned bits) {return (i * 1664525u + 1013904223u) & ((1u << bits) - 1);}

constexpr int32_t kStepDown = 850, kPanic = 1000, kStepUp = 750;   // deci-degrees C
constexpr unsigned kCoolSteps = 4;
struct Heat {unsigned cool;};
inline unsigned heatLevel(Heat &h, unsigned level, unsigned target, unsigned boot, int32_t deciC) {
    const unsigned floor = boot < target ? boot : target;
    if (deciC == kNoTemperature) {h.cool = 0; return level < floor ? level : floor;}
    if (deciC >= kPanic) {h.cool = 0; return 0;}
    if (deciC >= kStepDown) {
        h.cool = 0;
        if (level <= floor) return level;
        return level - floor > 2 ? level - 2 : floor;
    }
    if (deciC > kStepUp || level >= target) {h.cool = 0; return level;}
    if (++h.cool < kCoolSteps) return level;
    h.cool = 0;
    return level + 1;
}

}  // namespace niobe_cpufreq
#endif
