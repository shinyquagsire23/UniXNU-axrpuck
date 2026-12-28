// SPDX-License-Identifier: BSD-2-Clause-Patent
// Where the head was told to be for every pose, and where it is going: written by the program that feeds the poses
// (userspace/glassesd/headfeed.c) behind the pose in the same page, read by wakeboardd's half of the library (AxrpuckMove.h). A picture
// carries the time of the pose it was drawn for; past[] gives the place that went with it.
#ifndef AXRPUCK_PLACES_H
#define AXRPUCK_PLACES_H
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define AXRPUCK_PLACES_MAGIC 0x43414c50u    // 'PLAC'
enum {AXRPUCK_PLACES_AT = 512, AXRPUCK_PLACES_PAST = 64, AXRPUCK_PLACES_FAR = 64, AXRPUCK_PLACES_STEP = 32000000};   // offset in the page; entries; ns
typedef struct {uint64_t ns; float told[3]; uint32_t unused;} axrpuck_place_past_t;
typedef struct {
    uint32_t magic;
    uint32_t mode;                  // boot-arg view-move: 0 no moving, 1 every layer is moved, 3 without depth, 4 distances shown (5.1 m: white); 2: 0, 1, 4, 3 in turns, 40 s each
    float near;                     // metres from the eyes to a window without depth (view-near, in mm)
    uint32_t fars;                  // of far[], ever written (the writer's)
    _Atomic uint64_t seq;           // odd while place, speed and ns are written
    uint64_t ns;                    // the newest sample: where the eyes are, m, and how fast they go, m/s
    double place[3], speed[3];
    _Atomic uint64_t count;         // of past[], ever written
    axrpuck_place_past_t past[AXRPUCK_PLACES_PAST];     // every pose of the last eighth of a second
    axrpuck_place_past_t far[AXRPUCK_PLACES_FAR];       // one every 32 ms, for two seconds: seven apps starting at once made windows that late
} axrpuck_places_t;
_Static_assert(AXRPUCK_PLACES_AT + sizeof(axrpuck_places_t) <= 4096, "the page of the poses");

static inline void axrpuck_place_keep(axrpuck_place_past_t *p, uint64_t ns, const float told[3]) {
    p->ns = 0;
    atomic_thread_fence(memory_order_seq_cst);
    memcpy(p->told, told, sizeof p->told);
    atomic_thread_fence(memory_order_seq_cst);
    p->ns = ns;
}
static inline bool axrpuck_place_read(const axrpuck_place_past_t *from, axrpuck_place_past_t *out) {
    const volatile axrpuck_place_past_t *const p = from;
    out->ns = p->ns;
    atomic_thread_fence(memory_order_acquire);
    for (int k = 0; k < 3; ++k) out->told[k] = p->told[k];
    atomic_thread_fence(memory_order_acquire);
    return out->ns && p->ns == out->ns;
}
static inline void axrpuck_places_write(axrpuck_places_t *s, uint64_t ns, const float told[3], const double place[3], const double speed[3]) {
    const uint64_t count = atomic_load_explicit(&s->count, memory_order_relaxed);
    axrpuck_place_keep(&s->past[count % AXRPUCK_PLACES_PAST], ns, told);
    if (!s->fars || ns - s->far[(s->fars - 1) % AXRPUCK_PLACES_FAR].ns >= AXRPUCK_PLACES_STEP) axrpuck_place_keep(&s->far[s->fars++ % AXRPUCK_PLACES_FAR], ns, told);
    atomic_store_explicit(&s->count, count + 1, memory_order_release);
    const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    s->ns = ns;
    memcpy(s->place, place, sizeof s->place);
    memcpy(s->speed, speed, sizeof s->speed);
    atomic_store_explicit(&s->seq, seq + 1, memory_order_release);
}
// The place told with the pose of ns, for older ones from the two kept around it; false when it is not there (any more).
static inline bool axrpuck_places_told(const axrpuck_places_t *s, uint64_t ns, float told[3]) {
    if (!ns || s->magic != AXRPUCK_PLACES_MAGIC) return false;
    for (int i = 0; i < AXRPUCK_PLACES_PAST; ++i) {
        axrpuck_place_past_t p;
        if (s->past[i].ns != ns || !axrpuck_place_read(&s->past[i], &p) || p.ns != ns) continue;
        memcpy(told, p.told, sizeof p.told);
        return true;
    }
    axrpuck_place_past_t before = {0}, after = {0};
    for (int i = 0; i < AXRPUCK_PLACES_FAR; ++i) {
        axrpuck_place_past_t p;
        if (!axrpuck_place_read(&s->far[i], &p)) continue;
        if (p.ns <= ns && p.ns > before.ns) before = p;
        if (p.ns >= ns && (!after.ns || p.ns < after.ns)) after = p;
    }
    if (!before.ns || !after.ns || after.ns - before.ns > 100000000) return false;
    const float share = after.ns > before.ns ? (float)(ns - before.ns) / (float)(after.ns - before.ns) : 0;
    for (int k = 0; k < 3; ++k) told[k] = before.told[k] + (after.told[k] - before.told[k]) * share;
    return true;
}
// Where the eyes will be at ns.
static inline bool axrpuck_places_at(const axrpuck_places_t *s, uint64_t ns, float out[3]) {
    if (s->magic != AXRPUCK_PLACES_MAGIC) return false;
    for (int tries = 0; tries < 64; ++tries) {
        const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_acquire);
        if (!seq) return false;
        if (seq & 1) continue;
        double place[3], speed[3];
        const uint64_t at = s->ns;
        memcpy(place, s->place, sizeof place);
        memcpy(speed, s->speed, sizeof speed);
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&s->seq, memory_order_relaxed) != seq) continue;
        double ahead = (double)(int64_t)(ns - at) * 1e-9;
        if (fabs(ahead) > 1) return false;      // no poses come
        // Late ones: where the head was last is nearer than where a picture was drawn, and without a place windows stick to the head.
        if (ahead > 0.1) ahead = 0.1;
        if (ahead < -0.1) ahead = -0.1;
        for (int k = 0; k < 3; ++k) out[k] = (float)(place[k] + speed[k] * ahead);
        return true;
    }
    return false;
}
#endif
