// The head in the room, from glassesd (headfeed.c, up to 500 times a second) to the service that answers apps (arkitd.m), which are told where
// the head is at any moment they ask for: a small file in memory that both map. Apart from the hands' (handspace.h), which only exist once
// the hand tracker runs. Metres, x y z w, +Y up and -Z ahead, in the space of visionOS's head pose, like the hands' joints.
#pragma once
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "../../xr/AxrpuckOrigins.h"

#define HEADSPACE_PATH "/var/mobile/Library/Caches/puck-head.shm"
enum {HEADSPACE_MAGIC = 0x31444548, HEADSPACE_PAST = 512};      // 'HED1'; entries: a second
enum {HEADSPACE_LATE = 200000000,       // ns without news: the glasses are gone, nobody knows where the head is
      HEADSPACE_AHEAD = 100000000,      // so far a movement is carried on, as the compositor does (AxrpuckPlaces.h: axrpuck_places_at)
      HEADSPACE_TURN = 12000000,        // how fast it turns is taken from its last so many ns
      HEADSPACE_GAP = 50000000};        // samples further apart are not one movement
struct HeadSample {uint64_t ns; float q[4], p[3], speed[3];};   // ns: of mach time, when it was so; m/s
struct HeadSpace {
    uint32_t magic, size;
    _Atomic uint64_t count;             // of past[], ever written; one writer
    struct {_Atomic uint64_t seq; struct HeadSample s;} past[HEADSPACE_PAST];     // seq: 2 * number + 2, odd while written
    axrpuck_origins_t origins;          // where visionOS put the apps' spaces; serial, magic and seq are this copy's own
};

static inline void headspace_write(struct HeadSpace *s, const struct HeadSample *head) {
    const uint64_t n = atomic_load_explicit(&s->count, memory_order_relaxed);
    _Atomic uint64_t *const seq = &s->past[n % HEADSPACE_PAST].seq;
    atomic_store_explicit(seq, 2 * n + 1, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    s->past[n % HEADSPACE_PAST].s = *head;
    atomic_store_explicit(seq, 2 * n + 2, memory_order_release);
    atomic_store_explicit(&s->count, n + 1, memory_order_release);
}
// The nth sample ever written, if it is still there.
static inline bool headspace_read(const struct HeadSpace *s, uint64_t n, struct HeadSample *out) {
    const _Atomic uint64_t *const seq = &s->past[n % HEADSPACE_PAST].seq;
    if (atomic_load_explicit(seq, memory_order_acquire) != 2 * n + 2) return false;
    *out = s->past[n % HEADSPACE_PAST].s;
    atomic_thread_fence(memory_order_acquire);
    return atomic_load_explicit(seq, memory_order_relaxed) == 2 * n + 2;
}
static inline void headspace_origins(struct HeadSpace *s, const axrpuck_origin_t from[AXRPUCK_ORIGINS]) {
    if (s->origins.magic == AXRPUCK_ORIGINS_MAGIC && !memcmp(s->origins.origin, from, sizeof s->origins.origin)) return;
    const uint64_t seq = atomic_load_explicit(&s->origins.seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->origins.seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    s->origins.magic = AXRPUCK_ORIGINS_MAGIC;
    memcpy(s->origins.origin, from, sizeof s->origins.origin);
    atomic_store_explicit(&s->origins.seq, seq + 1, memory_order_release);
}

static inline void head_mix(const float a[4], const float b[4], float share, float out[4]) {     // between two turns that are close
    const float side = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] < 0 ? -1.f : 1.f;
    float length = 0;
    for (int i = 0; i < 4; ++i) {out[i] = a[i] + (side * b[i] - a[i]) * share; length += out[i] * out[i];}
    length = sqrtf(length);
    for (int i = 0; i < 4; ++i) out[i] /= length;
}
// q turned on for `times` as long as the turn from `before` to q took: (q * before^-1)^times * q.
static inline void head_turn_on(const float before[4], const float q[4], float times, float out[4]) {
    const float *const b = before;
    float d[4] = {-q[3] * b[0] + q[0] * b[3] - q[1] * b[2] + q[2] * b[1], -q[3] * b[1] + q[1] * b[3] - q[2] * b[0] + q[0] * b[2],
                  -q[3] * b[2] + q[2] * b[3] - q[0] * b[1] + q[1] * b[0], q[3] * b[3] + q[0] * b[0] + q[1] * b[1] + q[2] * b[2]};
    if (d[3] < 0) for (int i = 0; i < 4; ++i) d[i] = -d[i];
    const float length = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    memcpy(out, q, 4 * sizeof *q);
    if (length < 1e-6f) return;
    const float half = atan2f(length, d[3]) * times, s = sinf(half) / length, t[4] = {d[0] * s, d[1] * s, d[2] * s, cosf(half)};
    out[0] = t[3] * q[0] + t[0] * q[3] + t[1] * q[2] - t[2] * q[1];
    out[1] = t[3] * q[1] + t[1] * q[3] + t[2] * q[0] - t[0] * q[2];
    out[2] = t[3] * q[2] + t[2] * q[3] + t[0] * q[1] - t[1] * q[0];
    out[3] = t[3] * q[3] - t[0] * q[0] - t[1] * q[1] - t[2] * q[2];
}
// Where the head was or will be at `ns`; false when nobody knows: no glasses, or longer ago than is kept.
static inline bool headspace_at(const struct HeadSpace *s, uint64_t ns, uint64_t now, struct HeadSample *out) {
    const uint64_t count = atomic_load_explicit(&s->count, memory_order_acquire);
    struct HeadSample last, before;
    if (!count || !headspace_read(s, count - 1, &last) || (int64_t)(now - last.ns) > HEADSPACE_LATE) return false;
    *out = last;
    out->ns = ns;
    if (ns >= last.ns) {
        const uint64_t gone = ns - last.ns, on = gone < HEADSPACE_AHEAD ? gone : HEADSPACE_AHEAD;
        for (int i = 0; i < 3; ++i) out->p[i] += last.speed[i] * (float)on * 1e-9f;
        for (uint64_t back = 2; back <= count && back < HEADSPACE_PAST / 2 && headspace_read(s, count - back, &before); ++back) {
            if (last.ns <= before.ns || last.ns - before.ns > HEADSPACE_GAP) break;
            if (last.ns - before.ns < HEADSPACE_TURN) continue;
            head_turn_on(before.q, last.q, (float)on / (float)(last.ns - before.ns), out->q);
            break;
        }
        return true;
    }
    struct HeadSample after = last;
    for (uint64_t back = 2; back <= count && headspace_read(s, count - back, &before); ++back) {
        if (before.ns > ns) {after = before; continue;}
        if (after.ns - before.ns > HEADSPACE_GAP) return false;
        const float share = after.ns > before.ns ? (float)(ns - before.ns) / (float)(after.ns - before.ns) : 0;
        head_mix(before.q, after.q, share, out->q);
        for (int i = 0; i < 3; ++i) {
            out->p[i] = before.p[i] + (after.p[i] - before.p[i]) * share;
            out->speed[i] = before.speed[i] + (after.speed[i] - before.speed[i]) * share;
        }
        return true;
    }
    return false;
}

// What ARKitCore's ARCPredictorGetPoseWithOutputs asks over its channel and expects back (visionOS 27.2.1): the time, in seconds of mach
// time, and one of these for the same time, to the bit, or the app stops with an assertion.
enum {HEAD_ASKED = 0x403, HEAD_ANSWERED = 0x404};
enum {HEAD_TRACKED = 0, HEAD_ONLY_TURNS = 1, HEAD_UNKNOWN = 2};
struct HeadAnswer {
    _Alignas(16) float worldFromDevice[16];     // columns
    double seconds;
    int32_t state; uint32_t unused0;
    uint64_t session; uint32_t restarts, unused1;       // both the same as long as the room's axes are
    uint64_t status, unused2;
    float deviceFromNeck[16];
};
_Static_assert(offsetof(struct HeadAnswer, seconds) == 0x40 && offsetof(struct HeadAnswer, session) == 0x50 && offsetof(struct HeadAnswer, restarts) == 0x58 &&
               offsetof(struct HeadAnswer, status) == 0x60 && offsetof(struct HeadAnswer, deviceFromNeck) == 0x70 && sizeof(struct HeadAnswer) == 0xb0, "ARKitCore's");
// s may be NULL. An app that is not allowed to know yet is asked to wait with allowed = false: it gets an answer, but no pose.
static inline void head_answer(const struct HeadSpace *s, double seconds, uint64_t now, bool allowed, struct HeadAnswer *out) {
    memset(out, 0, sizeof *out);
    out->seconds = seconds;
    out->status = HEAD_UNKNOWN;
    for (int i = 0; i < 4; ++i) out->worldFromDevice[5 * i] = out->deviceFromNeck[5 * i] = 1;
    struct HeadSample h;
    if (!s || !allowed || !(seconds > 0 && seconds < 1e9) || !headspace_at(s, (uint64_t)(seconds * 1e9), now, &h)) return;
    const float x = h.q[0], y = h.q[1], z = h.q[2], w = h.q[3];
    const float m[16] = {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w), 0, 2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w), 0,
                         2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y), 0, h.p[0], h.p[1], h.p[2], 1};
    for (int i = 0; i < 16; ++i) if (!isfinite(m[i])) return;
    memcpy(out->worldFromDevice, m, sizeof m);
    out->session = 1;
    out->status = HEAD_TRACKED;
}
