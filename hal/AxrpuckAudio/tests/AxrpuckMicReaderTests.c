/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* A tone through the ring: its pitch, level and evenness at 48 kHz, with clocks that differ, reads of several sizes, gaps and a second start. */
#include "AxrpuckMicReader.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do {if (!(x)) {printf("FAILED line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
static AxMicRing *ring;
static uint64_t made;
static void make(uint32_t frames, double hz) {
    for (; frames; frames--) {
        const int16_t v = (int16_t)lrint(8000 * sin(2 * M_PI * hz * (double)made / 16000));
        const int16_t in[4] = {v, v, 0, 0};
        made = axMicWrite(ring, made, in, 1);
    }
}
/* Seconds of sound with the USB clock `ppm` off; the tone's power against everything else, in dB, over the last tenth of a second. */
static double run(AxMicReader *r, uint32_t read, double ppm, double hz, double seconds, double *level) {
    static float out[8192 * 2], keep[4800];
    double due = 0;
    uint32_t kept = 0, reads = (uint32_t)(seconds * 48000 / read);
    for (uint32_t i = 0; i < reads; i++) {
        due += read / 3.0 * (1 + ppm / 1e6);
        while (due >= 160) {make(160, hz); due -= 160;}
        axMicRead(r, ring, out, read, 2);
        for (uint32_t k = 0; k < read; k++) {
            CHECK(out[2 * k] == out[2 * k + 1]);
            if (i >= reads - 4800 / read - 1 && kept < 4800) keep[kept++] = out[2 * k];
        }
    }
    /* The best sine near the wanted pitch: the clocks' difference shifts it a little. */
    double best = 0, total = 0;
    for (uint32_t k = 0; k < kept; k++) total += (double)keep[k] * keep[k];
    for (double f = hz * 0.998; f <= hz * 1.002; f += 0.02) {
        double a = 0, b = 0;
        for (uint32_t k = 0; k < kept; k++) {a += keep[k] * cos(2 * M_PI * f * k / 48000); b += keep[k] * sin(2 * M_PI * f * k / 48000);}
        const double p = 2 * (a * a + b * b) / kept;
        if (p > best) best = p;
    }
    *level = sqrt(2 * total / kept);
    return 10 * log10(best / fmax(total - best, 1e-12));
}
int main(void) {
    static AxMicReader r;
    const float weight[4] = {0.5f, 0.5f, 0, 0};
    ring = calloc(1, AX_MIC_BYTES);
    axMicReaderInit(&r, weight);
    const struct {uint32_t read; double ppm, hz;} cases[] = {{480, 0, 1000}, {480, 200, 1000}, {512, -200, 440}, {1024, 100, 3000}, {4096, -100, 1000}, {128, 0, 6000}};
    for (unsigned i = 0; i < sizeof cases / sizeof *cases; i++) {
        double level;
        const uint64_t before = made;
        axMicReaderStart(&r);
        const double clean = run(&r, cases[i].read, cases[i].ppm, cases[i].hz, 12, &level);
        printf("%4u frames, %4.0f ppm, %4.0f Hz: %.1f dB clean, level %.4f, silent %llu, starts %u, dry %u\n", cases[i].read, cases[i].ppm, cases[i].hz, clean, level,
               (unsigned long long)r.silent, r.starts, r.dry);
        CHECK(clean > 40 && fabs(level - 8000 / 32768.0) < 0.004);
        CHECK(r.starts == 1 && r.dry == 0 && r.silent < 48000 / 4);
        CHECK(before != made);
    }
    /* The microphones stop: silence, no old sound; they come back: sound again. */
    static float out[960];
    for (int i = 0; i < 200; i++) axMicRead(&r, ring, out, 480, 2);
    CHECK(r.dry == 1 && !r.playing && out[0] == 0 && out[959] == 0);
    double level;
    CHECK(run(&r, 480, 0, 1000, 3, &level) > 40 && r.starts == 2);
    /* A new stream does not begin with what is left in the ring. */
    axMicReaderStart(&r);
    axMicRead(&r, ring, out, 480, 2);
    CHECK(!r.playing);
    /* Other people's numbers in the ring. */
    __atomic_store_n(&ring->written, ~0ull, __ATOMIC_RELEASE);
    axMicRead(&r, ring, out, 480, 2);
    __atomic_store_n(&ring->written, 5, __ATOMIC_RELEASE);
    axMicRead(&r, ring, out, 480, 2);
    /* When the driver measures, one channel that is another's opposite shows as such. */
    AxMicLevels l = {0};
    const int16_t in[8] = {100, -100, 0, -32768, 50, -50, 0, -32768};
    axMicMeasure(&l, in, 2);
    CHECK(l.frames == 2 && l.product[0][0] == 12500 && l.product[0][1] == -12500 && l.peak[3] == 32768 && l.product[3][3] == 2ll << 30);
    CHECK(axMicWanted(1000, 1000) && axMicWanted(1000, 500000999) && !axMicWanted(1000, 500001000) && !axMicWanted(0, 5) && !axMicWanted(9000000000ull, 5));
    puts("PASS");
    return 0;
}
