// SPDX-License-Identifier: BSD-2-Clause-Patent
// Where the head was told to be for every pose, and where it is going: written by the program that feeds the poses
// (tools/puck_glassesd/headfeed.c) behind the pose in the same page, read by wakeboardd's half of the library (AxrpuckMove.h). A picture
// carries the time of the pose it was drawn for; past[] gives the place that went with it.
#ifndef AXRPUCK_PLACES_H
#define AXRPUCK_PLACES_H
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define AXRPUCK_PLACES_MAGIC 0x43414c50u    // 'PLAC'
enum {AXRPUCK_PLACES_AT = 512, AXRPUCK_PLACES_PAST = 128};     // offset in the page; about a quarter of a second
typedef struct {uint64_t ns; float told[3]; uint32_t unused;} axrpuck_place_past_t;
typedef struct {
    uint32_t magic;
    uint32_t mode;                  // boot-arg view-move: 0 no moving, 1 every layer is moved, 3 without depth, 4 distances shown (5.1 m: white); 2: 0, 1, 4, 3 in turns, 40 s each
    float near;                     // metres from the eyes to a window without depth (view-near, in mm)
    uint32_t unused;
    _Atomic uint64_t seq;           // odd while place, speed and ns are written
    uint64_t ns;                    // the newest sample: where the eyes are, m, and how fast they go, m/s
    double place[3], speed[3];
    _Atomic uint64_t count;         // of past[], ever written
    axrpuck_place_past_t past[AXRPUCK_PLACES_PAST];
} axrpuck_places_t;
_Static_assert(AXRPUCK_PLACES_AT + sizeof(axrpuck_places_t) <= 4096, "the page of the poses");

static inline void axrpuck_places_write(axrpuck_places_t *s, uint64_t ns, const float told[3], const double place[3], const double speed[3]) {
    const uint64_t count = atomic_load_explicit(&s->count, memory_order_relaxed);
    axrpuck_place_past_t *const p = &s->past[count % AXRPUCK_PLACES_PAST];
    p->ns = 0;
    atomic_thread_fence(memory_order_seq_cst);
    memcpy(p->told, told, sizeof p->told);
    atomic_thread_fence(memory_order_seq_cst);
    p->ns = ns;
    atomic_store_explicit(&s->count, count + 1, memory_order_release);
    const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    s->ns = ns;
    memcpy(s->place, place, sizeof s->place);
    memcpy(s->speed, speed, sizeof s->speed);
    atomic_store_explicit(&s->seq, seq + 1, memory_order_release);
}
// The place told with the pose of ns; false when it is not there (any more).
static inline bool axrpuck_places_told(const axrpuck_places_t *s, uint64_t ns, float told[3]) {
    if (!ns || s->magic != AXRPUCK_PLACES_MAGIC) return false;
    for (int i = 0; i < AXRPUCK_PLACES_PAST; ++i) {
        const volatile axrpuck_place_past_t *const p = &s->past[i];
        if (p->ns != ns) continue;
        atomic_thread_fence(memory_order_acquire);
        for (int k = 0; k < 3; ++k) told[k] = p->told[k];
        atomic_thread_fence(memory_order_acquire);
        return p->ns == ns;
    }
    return false;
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
        const double ahead = (double)(int64_t)(ns - at) * 1e-9;
        if (fabs(ahead) > 0.1) return false;    // no poses come
        for (int k = 0; k < 3; ++k) out[k] = (float)(place[k] + speed[k] * ahead);
        return true;
    }
    return false;
}
#endif
