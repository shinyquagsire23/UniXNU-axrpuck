// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of NiobeCpuFreq.h; run by scripts/check-cpufreq-host.py.
#include <stdio.h>
#include <stdlib.h>
#include <initializer_list>
#include "NiobeCpuFreq.h"
using namespace niobe_cpufreq;

#define CHECK(x) do {if (!(x)) {printf("FAIL: %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);}} while (0)

// scaling_available_frequencies of both policies, and bus_dcvs/L3/available_frequencies, on the puck under Android (2026-12-21).
static const uint32_t kCpu[] = {499200, 652800, 806400, 960000, 1094400, 1228800, 1363200, 1516800, 1651200, 1785600, 1900800,
                                2092800, 2150400, 2284800, 2419200, 2553600, 2707200};
static const uint32_t kL3[] = {384000, 480000, 556800, 691200, 806400, 883200, 940800, 1075200, 1209600, 1305600, 1401600, 1516800,
                               1612800, 1708800, 1804800, 2016000};
constexpr unsigned kCpuRows = sizeof kCpu / sizeof kCpu[0], kL3Rows = sizeof kL3 / sizeof kL3[0];

static void fill(uint32_t (&rows)[kLutRows], const uint32_t *khz, unsigned n) {
    for (unsigned i = 0; i < kLutRows; ++i) {
        const uint32_t f = khz[i < n ? i : n - 1];   // the last frequency repeats to the end
        CHECK(f % kXoKHz == 0 && f / kXoKHz < 256);
        rows[i] = 1u << 30 | 4u << 16 | f / kXoKHz;
    }
}

int main() {
    uint32_t rows[kLutRows];
    Table t, l3;
    fill(rows, kCpu, kCpuRows);
    CHECK(!memoryFor(0) && !memoryFor(546) && memoryFor(547)->ddr == 547200 && memoryFor(2700)->ddr == 2092800);
    CHECK(memoryFor(4224)->ddr == 4224000 && memoryFor(99999)->llcc == 1066000);
    for (const MemoryRow &row : kMemory) {   // the votes (unit 4200000, MC0 width 16 on 4 B, SH0 width 64 on 16 B) fit their 14 bits
        CHECK(uint64_t(row.ddr) * 4 * 16 / 4 * 1000 / 4200000 <= 0x3fff && uint64_t(row.llcc) * 16 * 64 / 16 * 1000 / 4200000 <= 0x3fff);
    }
    {
        uint32_t at = 0, steps = 0;
        do {at = nextInWalk(at, 19); ++steps;} while (at);
        CHECK(steps == 1u << 19);
    }
    CHECK(decode(rows, t) && t.count == kCpuRows);
    for (unsigned i = 0; i < kCpuRows; ++i) CHECK(t.khz[i] == kCpu[i]);
    CHECK(levelFor(t, 0) == 16 && levelFor(t, 2707) == 16 && levelFor(t, 2706) == 15);
    CHECK(levelFor(t, 1900) == 10 && levelFor(t, 1800) == 9 && levelFor(t, 499) == 0 && levelFor(t, 498) == -1);
    fill(rows, kL3, kL3Rows);
    CHECK(decode(rows, l3) && l3.count == kL3Rows);

    // L3: the memory latency map, then the row at or above.
    CHECK(l3KHzFor(2707200) == 1804800 && l3LevelFor(l3, 1804800) == 14);
    CHECK(l3KHzFor(1900800) == 1516800 && l3LevelFor(l3, 1516800) == 11);
    CHECK(l3KHzFor(499200) == 384000 && l3KHzFor(0) == 384000 && l3KHzFor(5000000) == 2016000);
    CHECK(l3LevelFor(l3, 1) == 0 && l3LevelFor(l3, 1000000) == 7 && l3LevelFor(l3, 3000000) == 15);
    CHECK(l3LevelFor(Table{}, 1000000) == -1 && levelFor(Table{}, 0) == -1);

    // The alternate source is 300 MHz whatever its L value says.
    CHECK(rowKHz(0x00040000) == 300000 && rowKHz(0x000400ff) == 300000 && rowKHz(0x4004001a) == 499200);
    fill(rows, kCpu, kCpuRows);
    rows[0] = 0x00040010;
    CHECK(decode(rows, t) && t.khz[0] == 300000 && t.count == kCpuRows);

    // Refused whole: zeros, all ones, no end, a fall, one row only, a frequency out of range.
    for (uint32_t &r : rows) r = 0;
    CHECK(!decode(rows, t) && t.count == 0);
    for (uint32_t &r : rows) r = 0xffffffffu;
    CHECK(!decode(rows, t) && t.count == 0);
    for (unsigned i = 0; i < kLutRows; ++i) rows[i] = 1u << 30 | (26 + i);
    CHECK(!decode(rows, t) && t.count == 0);
    fill(rows, kCpu, kCpuRows);
    rows[5] = 1u << 30 | 30;
    CHECK(!decode(rows, t) && t.count == 0);
    fill(rows, kCpu, 1);
    CHECK(!decode(rows, t));
    fill(rows, kCpu, kCpuRows);
    rows[0] = 1u << 30 | 1;
    CHECK(!decode(rows, t));

    // Heat: target row 16, boot row 6.
    Heat h = {};
    CHECK(heatLevel(h, 16, 16, 6, 400) == 16 && heatLevel(h, 16, 16, 6, 849) == 16);
    unsigned level = 16;
    for (unsigned expected : {14u, 12u, 10u, 8u, 6u, 6u}) {level = heatLevel(h, level, 16, 6, 850); CHECK(level == expected);}
    CHECK(heatLevel(h, 7, 16, 6, 900) == 6);
    CHECK(heatLevel(h, 6, 16, 6, 800) == 6);                       // between the thresholds: held
    CHECK(heatLevel(h, 16, 16, 6, 1000) == 0 && heatLevel(h, 0, 16, 6, 900) == 0);
    level = 0;
    for (unsigned i = 0; i < 16 * kCoolSteps; ++i) {
        const unsigned next = heatLevel(h, level, 16, 6, 700);
        CHECK(next == level + (i % kCoolSteps == kCoolSteps - 1));
        level = next;
    }
    CHECK(level == 16 && heatLevel(h, 16, 16, 6, 700) == 16);
    heatLevel(h, 10, 16, 6, 700); heatLevel(h, 10, 16, 6, 700); heatLevel(h, 10, 16, 6, 700);
    CHECK(heatLevel(h, 10, 16, 6, 760) == 10 && heatLevel(h, 10, 16, 6, 700) == 10);   // the cool count starts again
    CHECK(heatLevel(h, 16, 16, 6, kNoTemperature) == 6 && heatLevel(h, 3, 16, 6, kNoTemperature) == 3);
    CHECK(heatLevel(h, 4, 4, 6, 900) == 4);                        // a target below the boot request
    for (int32_t c = -400; c < 1300; ++c)
        for (unsigned l = 0; l <= 16; ++l) CHECK(heatLevel(h, l, 16, 6, c) <= 16);
    printf("PASS: table decoding, level choice, L3 map and heat policy\n");
    return 0;
}
