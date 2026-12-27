// SPDX-License-Identifier: BSD-2-Clause-Patent
// The wearer's hands as models before what visionOS draws, or a window or the keyboard would shine through a hand that is nearer. Apple's
// compositor does so in the dark; its pass is not used here (AxrpuckMove.h takes its place), and it wants a mesh from ARKit. The program that
// feeds the poses writes the joints (tools/puck_glassesd/handfeed.c) into the page behind the poses' own; AxrpuckMove.metal draws them as
// capsule hands, white sticks between blue (left) or red joints. Under them the hand's own shape is black, and black is clear on the glasses:
// there the wearer sees the real hand and not the keyboard. Metres, in the space of the head's place, joints in OpenXR's order.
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
enum {AXRPUCK_HANDS_AT = 4096, AXRPUCK_HANDS_JOINTS = 26, AXRPUCK_HANDS_BONES = 28, AXRPUCK_HANDS_STICKS = 21, AXRPUCK_HANDS_ACROSS = 12, AXRPUCK_HANDS_DOWN = 8};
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
typedef struct {uint32_t bones, sticks, balls, part;} axrpuck_hand_cell;    // a bit for each that may be in it, and which part of rect it is
typedef struct __attribute__((aligned(16))) {
    float rect[4];      // the part of the picture it can be in: left, top, right, bottom
    float view[4];      // tangents: a ray is (view.x + u * view.z, view.y - v * view.w, -1)
    float how[4];       // x: opacity, y: a pixel's width at 1 m, z: a stick's radius, w: nothing
    float ball[4];      // colour of the joints, as light
    float joint[AXRPUCK_HANDS_JOINTS][4];       // in the eye's axes, and the hand's radius there
    float size[AXRPUCK_HANDS_JOINTS + 2];       // the balls' radii
    uint32_t pair[AXRPUCK_HANDS_BONES + AXRPUCK_HANDS_STICKS + 3];      // both joints of each bone, then of each stick: first | second << 8
    axrpuck_hand_cell cell[AXRPUCK_HANDS_ACROSS * AXRPUCK_HANDS_DOWN];
} axrpuck_hand_seen;
_Static_assert(sizeof(axrpuck_hand_seen) == 2336 && AXRPUCK_HANDS_BONES <= 32, "the shader's structure");

// Marks the cells that something round from p to q (tangents and radius there) may be in.
static inline void axrpuck_hand_mark(const float p[3], const float q[3], const float from[2], const float cell[2], uint32_t bit,
                                     uint32_t mark[][3], int which) {
    const float corner = 0.5f * sqrtf(cell[0] * cell[0] + cell[1] * cell[1]), most = fmaxf(p[2], q[2]), way[2] = {q[0] - p[0], q[1] - p[1]};
    const float long_ = way[0] * way[0] + way[1] * way[1];
    const int size[2] = {AXRPUCK_HANDS_ACROSS, AXRPUCK_HANDS_DOWN};
    int first[2], last[2];
    for (int i = 0; i < 2; i++) {       // from: the upper left corner; the second axis goes down
        const float a = i ? from[1] - p[1] : p[0] - from[0], b = i ? from[1] - q[1] : q[0] - from[0];
        first[i] = (int)fmaxf(0, floorf((fminf(a, b) - most) / cell[i]));
        last[i] = (int)fminf((float)(size[i] - 1), floorf((fmaxf(a, b) + most) / cell[i]));
    }
    for (int y = first[1]; y <= last[1]; y++) for (int x = first[0]; x <= last[0]; x++) {
        const float at[2] = {from[0] + ((float)x + 0.5f) * cell[0] - p[0], from[1] - ((float)y + 0.5f) * cell[1] - p[1]};
        const float u = long_ > 1e-12f ? fminf(1, fmaxf(0, (at[0] * way[0] + at[1] * way[1]) / long_)) : 0;
        const float dx = u * way[0] - at[0], dy = u * way[1] - at[1];
        if (dx * dx + dy * dy < (most + corner) * (most + corner)) mark[y * AXRPUCK_HANDS_ACROSS + x][which] |= bit;
    }
}
// shown, side, tangents: as in axrpuck_layer_look. Returns how many cells there are to draw; 0: nothing of the hand is in view.
static inline uint32_t axrpuck_hand_look(const axrpuck_hand_model_t *hand, bool left, const axrpuck_view *shown, float side, const float tangents[4],
                                         float width, float opacity, axrpuck_hand_seen *out) {
    static const uint8_t bones[AXRPUCK_HANDS_BONES + AXRPUCK_HANDS_STICKS][2] = {
        {1, 2}, {2, 3}, {3, 4}, {4, 5}, {1, 6}, {6, 7}, {7, 8}, {8, 9}, {9, 10}, {1, 11}, {11, 12}, {12, 13}, {13, 14}, {14, 15},
        {1, 16}, {16, 17}, {17, 18}, {18, 19}, {19, 20}, {1, 21}, {21, 22}, {22, 23}, {23, 24}, {24, 25},
        {7, 12}, {12, 17}, {17, 22}, {2, 7},    // across the knuckles, and the skin between thumb and index finger
        // The sticks: the fingers from the knuckles on, the knuckles, and the palm's sides and lower edge.
        {2, 3}, {3, 4}, {4, 5}, {7, 8}, {8, 9}, {9, 10}, {12, 13}, {13, 14}, {14, 15}, {17, 18}, {18, 19}, {19, 20}, {22, 23}, {23, 24}, {24, 25},
        {7, 12}, {12, 17}, {17, 22}, {2, 7}, {2, 21}, {21, 22},
    };
    enum {NOT = 1 << 1 | 1 << 6 | 1 << 11 | 1 << 16};       // no balls: the wrist, and three bones' ends inside of the palm
    const float stick = 0.0045f, ball = 0.0065f, palm = 0.012f, blue[3] = {0.02f, 0.05f, 0.55f}, red[3] = {0.50f, 0.03f, 0.03f};
    const float l = tangents[0], r = tangents[1], t = tangents[2], b = tangents[3];
    float m[3][3], flat[AXRPUCK_HANDS_JOINTS][3], thin[AXRPUCK_HANDS_JOINTS][3], low[2] = {1, 1}, high[2] = {0, 0};
    memset(out, 0, sizeof *out);
    axrpuck_view_matrix(shown->q, m);
    for (int j = 0; j < AXRPUCK_HANDS_JOINTS; j++) {
        float *const at = out->joint[j];
        for (int i = 0; i < 3; i++) {
            at[i] = i ? 0 : -side;
            for (int k = 0; k < 3; k++) at[i] += m[k][i] * (hand->joint[j][k] - shown->p[k]);
        }
        const float ahead = -at[2];
        if (!(ahead > 0.06f)) return 0;         // at the eyes themselves (or not a number)
        at[3] = fminf(0.03f, fmaxf(0.005f, hand->joint[j][3]));
        out->size[j] = NOT >> j & 1 ? 0 : j ? ball : palm;
        // More than the outline, which is no circle.
        const float edge = 2 * (l + r) / width, most = fmaxf(at[3], out->size[j]), round = 1.2f * most / (ahead - most) + edge;
        for (int i = 0; i < 2; i++) flat[j][i] = thin[j][i] = at[i] / ahead;
        flat[j][2] = 1.2f * at[3] / (ahead - at[3]) + edge;
        thin[j][2] = 1.2f * fmaxf(stick, out->size[j]) / (ahead - palm) + edge;
        const float u[2] = {(flat[j][0] + l) / (l + r), (t - flat[j][1]) / (t + b)}, more[2] = {round / (l + r), round / (t + b)};
        for (int i = 0; i < 2; i++) {
            low[i] = fminf(low[i], u[i] - more[i]);
            high[i] = fmaxf(high[i], u[i] + more[i]);
        }
    }
    for (int i = 0; i < 2; i++) {
        out->rect[i] = fmaxf(0, low[i]);
        out->rect[2 + i] = fminf(1, high[i]);
        if (out->rect[i] >= out->rect[2 + i]) return 0;
    }
    out->view[0] = -l; out->view[1] = t; out->view[2] = l + r; out->view[3] = t + b;
    out->how[0] = opacity; out->how[1] = (l + r) / width; out->how[2] = stick;
    memcpy(out->ball, left ? blue : red, sizeof blue);
    // Most pixels have a few parts near them, or none: a pixel that tries all of them takes ten times as long.
    const float cell[2] = {(out->rect[2] - out->rect[0]) * (l + r) / AXRPUCK_HANDS_ACROSS, (out->rect[3] - out->rect[1]) * (t + b) / AXRPUCK_HANDS_DOWN};
    const float from[2] = {out->rect[0] * (l + r) - l, t - out->rect[1] * (t + b)};
    uint32_t mark[AXRPUCK_HANDS_ACROSS * AXRPUCK_HANDS_DOWN][3], cells = 0;
    memset(mark, 0, sizeof mark);
    for (int i = 0; i < AXRPUCK_HANDS_BONES + AXRPUCK_HANDS_STICKS; i++) {
        const bool is = i >= AXRPUCK_HANDS_BONES;
        const float (*const all)[3] = is ? thin : flat;
        out->pair[i] = bones[i][0] | (uint32_t)bones[i][1] << 8;
        axrpuck_hand_mark(all[bones[i][0]], all[bones[i][1]], from, cell, 1u << (is ? i - AXRPUCK_HANDS_BONES : i), mark, is);
    }
    for (int j = 0; j < AXRPUCK_HANDS_JOINTS; j++) if (out->size[j] > 0) axrpuck_hand_mark(thin[j], thin[j], from, cell, 1u << j, mark, 2);
    for (uint32_t c = 0; c < AXRPUCK_HANDS_ACROSS * AXRPUCK_HANDS_DOWN; c++)
        if (mark[c][0] | mark[c][1] | mark[c][2]) out->cell[cells++] = (axrpuck_hand_cell){mark[c][0], mark[c][1], mark[c][2], c};
    return cells;
}
#endif
