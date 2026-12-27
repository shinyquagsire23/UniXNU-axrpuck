// Whether thumb and index finger pinch: for glassesd, which tells visionOS, and for the app's window. Tested in ../glassesd/tests/handworld_test.c.
#pragma once
#include <math.h>
#include <stdint.h>
#include "hands_shared.h"

// Thumb and index finger touch when their last bones come within 18 mm of each other: not the tips, which pass each other when pad meets pad.
// The model often leaves more room than there is, so fingers that came 15 mm closer within a quarter of a second and then stopped, less than
// 32 mm apart, have met too. They let go 14 mm further apart than they have been: in between nothing changes, or a held pinch would come and go
// with the model's noise. A flick lets go while the hand still moves, so a release seen late would end it standing still.
#define HAND_PINCH_ON 0.018f
#define HAND_PINCH_STOPS 0.032f
#define HAND_PINCH_CLOSES 0.015f
#define HAND_PINCH_SPEED 0.09f          // m/s: slower than that has stopped, or opens again
#define HAND_PINCH_OPENS 0.014f
enum {HAND_PINCH_WITHIN = 250000000, HAND_GAPS = 12};
struct HandPinch {
    float closest;                      // the fingers, since they pinched
    struct {uint64_t ns; float gap;} past[HAND_GAPS];       // since they let go
    uint32_t gaps;
};
// The last bones of thumb and index finger: how far apart where they are closest.
static inline float hand_touch(const struct Hand *h) {
    const float *const a = h->joint[HANDS_THUMB_TIP - 1].p, *const b = h->joint[HANDS_INDEX_TIP - 1].p;
    float u[3], v[3], w[3], uu = 0, vv = 0, uv = 0, uw = 0, vw = 0, sum = 0;
    for (int i = 0; i < 3; ++i) {
        u[i] = h->joint[HANDS_THUMB_TIP].p[i] - a[i];
        v[i] = h->joint[HANDS_INDEX_TIP].p[i] - b[i];
        w[i] = a[i] - b[i];
        uu += u[i] * u[i]; vv += v[i] * v[i]; uv += u[i] * v[i]; uw += u[i] * w[i]; vw += v[i] * w[i];
    }
    const float flat = uu * vv - uv * uv;
    float s = flat > 1e-6f * uu * vv ? fminf(1, fmaxf(0, (uv * vw - vv * uw) / flat)) : 0;
    const float t = vv > 1e-10f ? fminf(1, fmaxf(0, (uv * s + vw) / vv)) : 0;
    s = uu > 1e-10f ? fminf(1, fmaxf(0, (uv * t - uw) / uu)) : 0;
    for (int i = 0; i < 3; ++i) sum += (w[i] + s * u[i] - t * v[i]) * (w[i] + s * u[i] - t * v[i]);
    return sqrtf(sum);
}
// Whether the fingers pinch, now that they were `gap` apart at ns.
static inline int hand_pinch(struct HandPinch *m, int pinched, uint64_t ns, float gap) {
    if (pinched) {
        m->closest = fminf(m->closest, gap);
        if (gap < fmaxf(HAND_PINCH_ON + 0.004f, m->closest + HAND_PINCH_OPENS)) return 1;
        m->gaps = 0;                    // to pinch again they first have to open
    }
    const uint32_t last = (m->gaps - 1) % HAND_GAPS;
    const float before = m->gaps ? m->past[last].gap : gap, least = fminf(before, gap);
    const float went = m->gaps && ns > m->past[last].ns ? (before - gap) / ((float)(ns - m->past[last].ns) * 1e-9f) : 1;
    float most = 0;
    for (uint32_t i = 0; i < m->gaps && i < HAND_GAPS; ++i) if (ns - m->past[i].ns < HAND_PINCH_WITHIN) most = fmaxf(most, m->past[i].gap);
    m->past[m->gaps % HAND_GAPS].ns = ns;
    m->past[m->gaps++ % HAND_GAPS].gap = gap;
    if (pinched || (gap >= HAND_PINCH_ON && !(least < HAND_PINCH_STOPS && most - least > HAND_PINCH_CLOSES && went < HAND_PINCH_SPEED))) return 0;
    m->closest = least;
    return 1;
}
