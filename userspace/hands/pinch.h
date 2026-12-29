// Whether thumb and index finger pinch: for glassesd, which tells visionOS, and for the app's window. Tested in ../glassesd/tests/handworld_test.c.
#pragma once
#include <math.h>
#include <stdint.h>
#include "hands_shared.h"

// Thumb and index finger touch when their last bones come within 18 mm of each other: not the tips, which pass each other when pad meets pad.
// The model often leaves more room than there is, so fingers that quickly came closer within a quarter of a second and then stopped have met too:
// by 15 mm if they are 22 mm apart, and by 2 mm more for each further one. A hand at rest has them 38 to 50 mm apart and now and then curls to
// 30, which is no pinch; from 60 mm it is one. Or they quickly came 14 mm closer and then stay, up to 28 mm apart, for four pictures.
// They let go 14 mm further apart than they have been: in between nothing changes, or a held pinch would come and go with the model's noise;
// 10 mm if they never came within 22. A flick lets go while the hand still moves, so a release seen late would end it standing still.
#define HAND_PINCH_ON 0.018f
#define HAND_PINCH_STOPS 0.032f
#define HAND_PINCH_CLOSES 0.015f
#define HAND_PINCH_SURE 0.022f          // further apart than this they must have moved more
#define HAND_PINCH_SPEED 0.09f          // m/s: slower than that has stopped, or opens again
#define HAND_PINCH_STAYS 0.0285f
#define HAND_PINCH_STILL 0.0035f
#define HAND_PINCH_OPENS 0.014f
#define HAND_PINCH_OPENS_FAR 0.010f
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
static inline float hand_opens(float closest) {return closest + (closest < HAND_PINCH_SURE ? HAND_PINCH_OPENS : HAND_PINCH_OPENS_FAR);}
// Whether the fingers pinch, now that they were `gap` apart at ns.
static inline int hand_pinch(struct HandPinch *m, int pinched, uint64_t ns, float gap) {
    if (pinched) {
        m->closest = fminf(m->closest, gap);
        if (gap < fmaxf(HAND_PINCH_ON + 0.004f, hand_opens(m->closest))) return 1;
        m->gaps = 0;                    // to pinch again they first have to open
    }
    const uint32_t last = (m->gaps - 1) % HAND_GAPS;
    const float before = m->gaps ? m->past[last].gap : gap, least = fminf(before, gap);
    const float went = m->gaps && ns > m->past[last].ns ? (before - gap) / ((float)(ns - m->past[last].ns) * 1e-9f) : 1;
    float most = 0;
    for (uint32_t i = 0; i < m->gaps && i < HAND_GAPS; ++i) if (ns - m->past[i].ns < HAND_PINCH_WITHIN) most = fmaxf(most, m->past[i].gap);
    float low = gap, high = gap, far = 0;
    for (uint32_t i = 1; i <= m->gaps && i <= HAND_GAPS; ++i) {
        const float g = m->past[(m->gaps - i) % HAND_GAPS].gap;
        if (i <= 3) {low = fminf(low, g); high = fmaxf(high, g);}
        if (ns - m->past[(m->gaps - i) % HAND_GAPS].ns < HAND_PINCH_WITHIN + 80000000) far = fmaxf(far, g);
    }
    const int stays = m->gaps >= 3 && high < HAND_PINCH_STAYS && high - low < HAND_PINCH_STILL && far - low > HAND_PINCH_CLOSES - 0.001f;
    m->past[m->gaps % HAND_GAPS].ns = ns;
    m->past[m->gaps++ % HAND_GAPS].gap = gap;
    const float enough = HAND_PINCH_CLOSES + 2 * fmaxf(0, least - HAND_PINCH_SURE);
    const int met = least < HAND_PINCH_STOPS && most - least > enough && went < HAND_PINCH_SPEED && gap < hand_opens(least);
    if (pinched || (gap >= HAND_PINCH_ON && !met && !stays)) return 0;
    m->closest = least;
    return 1;
}
