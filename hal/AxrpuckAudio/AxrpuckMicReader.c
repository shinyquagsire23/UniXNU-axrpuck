/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "AxrpuckMicReader.h"
#include <math.h>
#include <string.h>

void axMicReaderInit(AxMicReader *r, const float weight[AX_MIC_CHANNELS]) {
    memset(r, 0, sizeof *r);
    memcpy(r->weight, weight, sizeof r->weight);
    atomic_init(&r->gain, 1.0f);
    /* A windowed sinc, open to 7 kHz; each phase passes a constant unchanged. */
    for (int p = 0; p <= AX_MIC_PHASES; p++) {
        double sum = 0, row[AX_MIC_TAPS];
        for (int t = 0; t < AX_MIC_TAPS; t++) {
            const double x = t - (AX_MIC_TAPS / 2 - 1) - (double)p / AX_MIC_PHASES, w = x / (AX_MIC_TAPS / 2), c = 0.88;
            const double window = fabs(w) >= 1 ? 0 : 0.42 + 0.5 * cos(M_PI * w) + 0.08 * cos(2 * M_PI * w);
            row[t] = window * (fabs(x) < 1e-9 ? c : sin(M_PI * c * x) / (M_PI * x));
            sum += row[t];
        }
        for (int t = 0; t < AX_MIC_TAPS; t++) r->table[p][t] = (float)(row[t] / sum);
    }
}

void axMicReaderStart(AxMicReader *r) {
    r->playing = r->waiting = 0;
    r->room = 0;
    r->slack = AX_MIC_SLACK;
    r->dryAt = 0;
    r->frames = r->silent = 0;
    r->starts = r->dry = 0;
    r->peak = 0;
}

void axMicRead(AxMicReader *r, AxMicRing *ring, float *out, uint32_t frames, uint32_t channels) {
    const int16_t *const data = axMicSamples(ring);
    const uint64_t written = __atomic_load_n(&ring->written, __ATOMIC_ACQUIRE) & ((1ull << 52) - 1);      /* whole in a double */
    const double need = frames / 3.0 + AX_MIC_TAPS;
    const float gain = atomic_load_explicit(&r->gain, memory_order_relaxed);
    if (!r->playing && r->slack > AX_MIC_SLACK && r->frames - r->dryAt > 14400) {      /* the recording was over */
        r->slack = AX_MIC_SLACK;
        r->room = 0;
    }
    if (need + r->slack > r->room) r->room = need + r->slack;              /* the largest read so far sets the distance */
    double distance = (double)written - r->at;
    if (r->playing && (distance < 0 || distance > AX_MIC_FRAMES - 512)) r->playing = 0;      /* overrun, or another start of the driver */
    if (!r->playing) {                     /* `at` is then where new sound begins: what is left of an earlier recording is not played */
        if (!r->waiting || distance < 0) {
            r->at = (double)written;
            r->waiting = 1;
        } else if (distance >= r->room && r->room < AX_MIC_FRAMES - 512) {
            r->at = (double)written - r->room;
            r->average = distance = r->room;
            r->playing = 1;
            r->waiting = 0;
            r->starts++;
        }
    }
    r->frames += frames;
    if (r->playing && distance < need) {
        r->playing = 0;
        r->dry++;
        r->dryAt = r->frames;
        if (r->slack < AX_MIC_SLACK_MOST) r->slack += AX_MIC_SLACK_MORE;
    }
    if (!r->playing) {
        r->silent += frames;
        memset(out, 0, sizeof *out * frames * channels);
        return;
    }
    r->average += (distance - r->average) / 128;
    const double off = (r->average - r->room) / r->slack;
    const double step = (1 + 0.001 * (off > 1 ? 1 : off < -1 ? -1 : off)) / 3;      /* at most 0.1 percent: 1000 ppm, more than two clocks differ */
    for (uint32_t i = 0; i < frames; i++, r->at += step) {
        const uint64_t whole = (uint64_t)r->at;
        const double phase = (r->at - (double)whole) * AX_MIC_PHASES;
        const int p = (int)phase;
        const float part = (float)(phase - p);
        float sum = 0;
        for (int t = 0; t < AX_MIC_TAPS; t++) {
            const int16_t *const s = data + ((whole + (uint64_t)t) & (AX_MIC_FRAMES - 1)) * AX_MIC_CHANNELS;
            float mix = 0;
            for (int c = 0; c < (int)AX_MIC_CHANNELS; c++) mix += r->weight[c] * s[c];
            sum += mix * (r->table[p][t] + part * (r->table[p + 1][t] - r->table[p][t]));
        }
        sum *= gain / 32768.0f;
        if (fabsf(sum) > r->peak) r->peak = fabsf(sum);
        sum = sum > 1 ? 1 : sum < -1 ? -1 : sum;
        for (uint32_t c = 0; c < channels; c++) *out++ = sum;
    }
}
