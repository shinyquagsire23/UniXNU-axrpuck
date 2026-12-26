// SPDX-License-Identifier: BSD-2-Clause-Patent
// Where visionOS put the space of each app: at the wearer's feet when it opens, and anew when they recenter. backboardd's half of the library
// writes it (AxrpuckOrigin.h) for the service that gives apps their hands (tools/puck_arkit), by way of glassesd. In the tracker's space.
#ifndef AXRPUCK_ORIGINS_H
#define AXRPUCK_ORIGINS_H
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define AXRPUCK_ORIGINS_PATH "/var/mobile/Library/Caches/com.apple.backboardd/axrpuck-origins.shm"
#define AXRPUCK_ORIGINS_MAGIC 0x4749524fu   // 'ORIG'
enum {AXRPUCK_ORIGINS = 8};
typedef struct {int32_t pid; uint32_t serial; float place[16];} axrpuck_origin_t;       // columns, as in simd_float4x4; serial: 0 is empty
typedef struct {
    uint32_t magic, serial;
    _Atomic uint64_t seq;           // odd while written; one writer
    axrpuck_origin_t origin[AXRPUCK_ORIGINS];
} axrpuck_origins_t;

static inline void axrpuck_origins_write(axrpuck_origins_t *s, int32_t pid, const float place[16]) {
    int at = 0;                     // its own entry, or the oldest
    for (int i = 0; i < AXRPUCK_ORIGINS; ++i) {
        if (s->origin[i].serial && s->origin[i].pid == pid) {at = i; break;}
        if (s->origin[i].serial < s->origin[at].serial) at = i;
    }
    const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    s->magic = AXRPUCK_ORIGINS_MAGIC;
    s->origin[at].pid = pid;
    s->origin[at].serial = ++s->serial;
    memcpy(s->origin[at].place, place, sizeof s->origin[at].place);
    atomic_store_explicit(&s->seq, seq + 1, memory_order_release);
}
static inline bool axrpuck_origins_read(const axrpuck_origins_t *s, axrpuck_origin_t out[AXRPUCK_ORIGINS]) {
    for (int tries = 0; tries < 16; ++tries) {
        const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_acquire);
        if (!seq || s->magic != AXRPUCK_ORIGINS_MAGIC) return false;
        if (seq & 1) continue;
        memcpy(out, s->origin, sizeof s->origin);
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&s->seq, memory_order_relaxed) == seq) return true;
    }
    return false;
}
#endif
