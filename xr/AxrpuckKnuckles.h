// SPDX-License-Identifier: BSD-2-Clause-Patent
// The joints that visionOS hangs its hand menu on (AxrpuckHandMenu.h): written by the program that feeds the poses, behind the places in the
// same page. Metres, in the space of the head's place.
#ifndef AXRPUCK_KNUCKLES_H
#define AXRPUCK_KNUCKLES_H
#include "AxrpuckPlaces.h"
#define AXRPUCK_KNUCKLES_MAGIC 0x4c4b4e4bu  // 'KNKL'
enum {AXRPUCK_KNUCKLES_AT = 3712};
typedef struct {float wrist[3], index[3], little[3]; float finger;} axrpuck_knuckles_hand_t;    // finger: the index finger's length, 0: no hand
typedef struct {uint32_t magic; _Atomic uint32_t seq; axrpuck_knuckles_hand_t hand[2];} axrpuck_knuckles_t;
_Static_assert(AXRPUCK_PLACES_AT + sizeof(axrpuck_places_t) <= AXRPUCK_KNUCKLES_AT && AXRPUCK_KNUCKLES_AT + sizeof(axrpuck_knuckles_t) <= 4096, "the page of the poses");
static inline void axrpuck_knuckles_write(axrpuck_knuckles_t *s, const axrpuck_knuckles_hand_t hand[2]) {
    const uint32_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    s->magic = AXRPUCK_KNUCKLES_MAGIC;
    memcpy(s->hand, hand, sizeof s->hand);
    atomic_store_explicit(&s->seq, seq + 1, memory_order_release);
}
static inline bool axrpuck_knuckles_read(const axrpuck_knuckles_t *s, axrpuck_knuckles_hand_t hand[2]) {
    for (int tries = 0; tries < 16; ++tries) {
        const uint32_t seq = atomic_load_explicit(&s->seq, memory_order_acquire);
        if (!seq || s->magic != AXRPUCK_KNUCKLES_MAGIC) return false;
        if (seq & 1) continue;
        memcpy(hand, s->hand, sizeof s->hand);
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&s->seq, memory_order_relaxed) == seq) return true;
    }
    return false;
}
#endif
