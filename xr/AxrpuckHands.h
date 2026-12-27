// SPDX-License-Identifier: BSD-2-Clause-Patent
// The wearer's hands as models before what visionOS draws, or a window or the keyboard would shine through a hand that is nearer. Apple's
// compositor does so in the dark; its pass is not used here (AxrpuckMove.h takes its place), and it wants a mesh from ARKit. The program that
// feeds the poses writes the joints (tools/puck_glassesd/handfeed.c) into the page behind the poses' own; AxrpuckMove.metal draws them as
// round bones. Metres, in the space of the head's place, joints in OpenXR's order.
#ifndef AXRPUCK_HANDS_H
#define AXRPUCK_HANDS_H
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "AxrpuckMoveMath.h"
#include "VPhoneVisionOSXRPacket.h"
#define AXRPUCK_HANDS_MAGIC 0x444e4148u     // 'HAND'
enum {AXRPUCK_HANDS_AT = 4096, AXRPUCK_HANDS_JOINTS = 26, AXRPUCK_HANDS_BONES = 28, AXRPUCK_HANDS_ACROSS = 12, AXRPUCK_HANDS_DOWN = 8};
typedef struct {uint32_t tracked; float joint[AXRPUCK_HANDS_JOINTS][4];} axrpuck_hand_model_t;      // x, y, z, radius
typedef struct {uint32_t magic; _Atomic uint32_t seq; uint64_t ns; axrpuck_hand_model_t hand[2];} axrpuck_hands_t;
_Static_assert(AXRPUCK_HANDS_AT + sizeof(axrpuck_hands_t) <= VPHONE_OPENXR_SHM_TOTAL_SIZE, "the memory of the poses");
static inline void axrpuck_hands_write(axrpuck_hands_t *s, uint64_t ns, const axrpuck_hand_model_t hand[2]) {
    const uint32_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    s->magic = AXRPUCK_HANDS_MAGIC;
    s->ns = ns;
    memcpy(s->hand, hand, sizeof s->hand);
    atomic_store_explicit(&s->seq, seq + 1, memory_order_release);
}
static inline bool axrpuck_hands_read(const axrpuck_hands_t *s, uint64_t *ns, axrpuck_hand_model_t hand[2]) {
    for (int tries = 0; tries < 16; ++tries) {
        const uint32_t seq = atomic_load_explicit(&s->seq, memory_order_acquire);
        if (!seq || s->magic != AXRPUCK_HANDS_MAGIC) return false;
        if (seq & 1) continue;
        *ns = s->ns;
        memcpy(hand, s->hand, sizeof s->hand);
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&s->seq, memory_order_relaxed) == seq) return true;
    }
    return false;
}

// What hands_vertex and hands_fragment take: one hand from one eye.
typedef struct __attribute__((aligned(16))) {
    float rect[4];      // the part of the picture it can be in: left, top, right, bottom
    float view[4];      // tangents: a ray is (view.x + u * view.z, view.y - v * view.w, -1)
    float how[4];       // x: opacity, y: a pixel's width at 1 m, zw: nothing
    float bone[AXRPUCK_HANDS_BONES][2][4];      // both ends in the eye's axes, and their radii
    uint32_t cell[AXRPUCK_HANDS_ACROSS * AXRPUCK_HANDS_DOWN][2];        // parts of rect: the bones that may be in it, and which part it is
} axrpuck_hand_seen;
_Static_assert(sizeof(axrpuck_hand_seen) == 1712 && AXRPUCK_HANDS_BONES <= 32, "the shader's structure");

// shown, side, tangents: as in axrpuck_layer_look. Returns how many cells there are to draw; 0: nothing of the hand is in view.
static inline uint32_t axrpuck_hand_look(const axrpuck_hand_model_t *hand, const axrpuck_view *shown, float side, const float tangents[4], float width,
                                     float opacity, axrpuck_hand_seen *out) {
    static const uint8_t bones[AXRPUCK_HANDS_BONES][2] = {
        {1, 2}, {2, 3}, {3, 4}, {4, 5}, {1, 6}, {6, 7}, {7, 8}, {8, 9}, {9, 10}, {1, 11}, {11, 12}, {12, 13}, {13, 14}, {14, 15},
        {1, 16}, {16, 17}, {17, 18}, {18, 19}, {19, 20}, {1, 21}, {21, 22}, {22, 23}, {23, 24}, {24, 25},
        {7, 12}, {12, 17}, {17, 22}, {2, 7},    // across the knuckles, and the skin between thumb and index finger
    };
    const float l = tangents[0], r = tangents[1], t = tangents[2], b = tangents[3];
    float m[3][3], at[AXRPUCK_HANDS_JOINTS][4], flat[AXRPUCK_HANDS_JOINTS][3], low[2] = {1, 1}, high[2] = {0, 0};
    axrpuck_view_matrix(shown->q, m);
    for (int j = 0; j < AXRPUCK_HANDS_JOINTS; j++) {
        for (int i = 0; i < 3; i++) {
            at[j][i] = i ? 0 : -side;
            for (int k = 0; k < 3; k++) at[j][i] += m[k][i] * (hand->joint[j][k] - shown->p[k]);
        }
        const float size = fminf(0.03f, fmaxf(0.005f, hand->joint[j][3])), ahead = -at[j][2];
        at[j][3] = size;
        if (!(ahead > 0.06f)) return 0;         // at the eyes themselves (or not a number)
        const float round = 1.2f * size / (ahead - size) + 2 * (l + r) / width;     // more than its outline, which is no circle
        flat[j][0] = at[j][0] / ahead; flat[j][1] = at[j][1] / ahead; flat[j][2] = round;
        const float u[2] = {(at[j][0] / ahead + l) / (l + r), (t - at[j][1] / ahead) / (t + b)}, more[2] = {round / (l + r), round / (t + b)};
        for (int i = 0; i < 2; i++) {
            low[i] = fminf(low[i], u[i] - more[i]);
            high[i] = fmaxf(high[i], u[i] + more[i]);
        }
    }
    memset(out, 0, sizeof *out);
    for (int i = 0; i < 2; i++) {
        out->rect[i] = fmaxf(0, low[i]);
        out->rect[2 + i] = fminf(1, high[i]);
        if (out->rect[i] >= out->rect[2 + i]) return 0;
    }
    out->view[0] = -l; out->view[1] = t; out->view[2] = l + r; out->view[3] = t + b;
    out->how[0] = opacity; out->how[1] = (l + r) / width;
    for (int i = 0; i < AXRPUCK_HANDS_BONES; i++) for (int k = 0; k < 2; k++) memcpy(out->bone[i][k], at[bones[i][k]], sizeof at[0]);
    // Most pixels have two or three bones near them, or none: a pixel that tries all of them takes ten times as long.
    const float wide = (out->rect[2] - out->rect[0]) * (l + r) / AXRPUCK_HANDS_ACROSS, high_ = (out->rect[3] - out->rect[1]) * (t + b) / AXRPUCK_HANDS_DOWN;
    const float corner = 0.5f * sqrtf(wide * wide + high_ * high_);
    uint32_t cells = 0;
    for (uint32_t c = 0; c < AXRPUCK_HANDS_ACROSS * AXRPUCK_HANDS_DOWN; c++) {
        const float x = out->rect[0] * (l + r) - l + ((float)(c % AXRPUCK_HANDS_ACROSS) + 0.5f) * wide;
        const float y = t - out->rect[1] * (t + b) - ((float)(c / AXRPUCK_HANDS_ACROSS) + 0.5f) * high_;
        uint32_t near = 0;
        for (int i = 0; i < AXRPUCK_HANDS_BONES; i++) {
            const float *const p = flat[bones[i][0]], *const q = flat[bones[i][1]], way[2] = {q[0] - p[0], q[1] - p[1]};
            const float long_ = way[0] * way[0] + way[1] * way[1];
            const float u = long_ > 1e-12f ? fminf(1, fmaxf(0, ((x - p[0]) * way[0] + (y - p[1]) * way[1]) / long_)) : 0;
            const float dx = p[0] + u * way[0] - x, dy = p[1] + u * way[1] - y, most = fmaxf(p[2], q[2]) + corner;
            if (dx * dx + dy * dy < most * most) near |= 1u << i;
        }
        if (!near) continue;
        out->cell[cells][0] = near;
        out->cell[cells++][1] = c;
    }
    return cells;
}
#endif
