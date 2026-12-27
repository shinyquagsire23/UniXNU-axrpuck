// The hands in the room, from glassesd (which knows the head at every moment) to the service that answers apps (arkitd.m): a small file in
// memory that both map. Joints in OpenXR's order and axes (../hands/hands_shared.h), metres, in the space of visionOS's head pose.
#pragma once
#include <stdatomic.h>
#include <string.h>
#include "../hands/hands_shared.h"
#include "../../xr/AxrpuckOrigins.h"

#define HANDSPACE_PATH "/var/mobile/Library/Caches/puck-hands.shm"
enum {HANDSPACE_MAGIC = 0x32535548};
struct HandSpaceData {
    uint64_t ns;                        // when the hands are where it says (mach time): moved on between the model's results
    uint64_t picture;                   // the picture they were found in
    struct Hand hand[2];                // left, right
    axrpuck_origin_t origin[AXRPUCK_ORIGINS];   // where visionOS put the apps' spaces, in the same space as the joints
};
struct HandSpace {
    uint32_t magic, size;
    _Atomic uint64_t seq;               // odd while written
    struct HandSpaceData data;
};
static inline void handspace_write(struct HandSpace *s, const struct HandSpaceData *d) {
    const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    memcpy(&s->data, d, sizeof *d);
    atomic_store_explicit(&s->seq, seq + 1, memory_order_release);
}
static inline int handspace_read(struct HandSpace *s, struct HandSpaceData *d) {
    for (int tries = 0; tries < 4; ++tries) {
        const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_acquire);
        if (!seq) return 0;
        if (seq & 1) continue;
        memcpy(d, &s->data, sizeof *d);
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&s->seq, memory_order_relaxed) == seq) return 1;
    }
    return 0;
}
