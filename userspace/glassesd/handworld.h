// From the hand program's result (joints seen from the head as it was when the picture was taken) to visionOS's simulated hands.
#pragma once
#include <math.h>
#include "../../xr/VPhoneVisionOSXRPacket.h"
#include "../hands/hands_shared.h"
#include "../hands/pinch.h"
#include "../arkit/handspace.h"
#include "../../xr/AxrpuckKnuckles.h"
#include "../../xr/AxrpuckHands.h"

// visionOS follows the tip of the index finger, which goes its own way when fingers close and open: a tap became a scroll before it could let
// go. So a pinching hand stands still for visionOS until the middle between both tips is this far from where it pinched, and follows that then. One
// finger alone that comes g closer to the other, or goes, moves the middle by g / 2: so much does not count. Nor does anything while the fingers
// still close, or already open.
#define HAND_PINCH_HOLD 0.005f
enum {HAND_HEADS = 256};                // half a second at 500 a second
struct HandHead {uint64_t ns; float q[4], p[3];};
// The model answers 15 to 30 times a second and visionOS looks 72 times: a hand that stands still for four looks and then jumps has no
// speed when it lets go, and nothing glides on. So the hand moves on between results at its last speed, and what the next result corrects
// is spread over the following moments. HAND_LATE behind the present, or it would shoot too far at every stop.
enum {HAND_LATE = 40000000, HAND_AHEAD = 70000000, HAND_FORGET = 200000000, HAND_LETS_GO = 40000000,
      HAND_KEEPS = 150000000};      // a hand that the model misses for a moment stays, and so does its pinch
struct HandHold {
    int on;                             // 1: stands still, 2: follows
    float pinched[3], gap;              // the tips' middle and how far apart they were in the result that pinched
    float from[3], shift[3][3];         // the middle that visionOS knows of; what it is told less what is so
    float told[3][3];
    float first[3], begun, began[3];    // for the log: the middle and the gap when it began, and the index tip that visionOS was told of then
    float went, moved;                  // the most that the middle went from there (less half the gap's change), and that visionOS was told of
};
struct HandMotion {
    uint64_t ns, shown;
    int known, fresh;                   // known: 1 with one result, 2 with a shown place
    float v[3], at[3][3], off[3][3], out[3][3];     // index tip, thumb tip, palm
    struct HandPinch pinch;
    struct HandHold hold;
};
struct HandWorld {
    struct HandMotion motion[2];
    struct HandHead head[HAND_HEADS];
    uint32_t heads;
    int pinched[2];
};
static inline void hand_head(struct HandWorld *w, uint64_t ns, const double q[4], const double p[3]) {
    struct HandHead *const h = &w->head[w->heads++ % HAND_HEADS];
    h->ns = ns;
    for (int i = 0; i < 4; ++i) h->q[i] = (float)q[i];
    for (int i = 0; i < 3; ++i) h->p[i] = (float)p[i];
}
static inline const struct HandHead *hand_head_at(const struct HandWorld *w, uint64_t ns) {
    const struct HandHead *best = NULL;
    uint64_t apart = 50000000;          // further off is not the same moment
    for (uint32_t i = 0; i < HAND_HEADS && i < w->heads; ++i) {
        const uint64_t t = w->head[i].ns, d = t > ns ? t - ns : ns - t;
        if (d < apart) {apart = d; best = &w->head[i];}
    }
    return best;
}
static inline void hand_place(const struct HandHead *head, const struct HandsJoint *joint, float p[4], float q[4]) {
    const float *const h = head->q, *const v = joint->p;
    const float t[3] = {2 * (h[1] * v[2] - h[2] * v[1]), 2 * (h[2] * v[0] - h[0] * v[2]), 2 * (h[0] * v[1] - h[1] * v[0])};
    p[0] = head->p[0] + v[0] + h[3] * t[0] + h[1] * t[2] - h[2] * t[1];
    p[1] = head->p[1] + v[1] + h[3] * t[1] + h[2] * t[0] - h[0] * t[2];
    p[2] = head->p[2] + v[2] + h[3] * t[2] + h[0] * t[1] - h[1] * t[0];
    p[3] = 0;
    vphone_openxr_quat_mul(h, joint->q, q);
}
static inline float hand_gap(const struct Hand *h) {
    const float *const a = h->joint[HANDS_THUMB_TIP].p, *const b = h->joint[HANDS_INDEX_TIP].p;
    return sqrtf((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}
static inline void hand_result(struct HandMotion *m, uint64_t ns, const vphone_openxr_hand_t *hand) {
    const float *const from[3] = {hand->index_tip_pos, hand->thumb_tip_pos, hand->palm_pos};
    const uint64_t since = ns - m->ns;
    for (int i = 0; i < 3; ++i) {
        const float v = m->known && since > 10000000 && since < HAND_FORGET ? (from[2][i] - m->at[2][i]) / ((float)since * 1e-9f) : 0;
        m->v[i] += (since < HAND_FORGET ? 0.7f : 1) * (v - m->v[i]);
    }
    for (int k = 0; k < 3; ++k) for (int i = 0; i < 3; ++i) m->at[k][i] = from[k][i];
    m->ns = ns;
    m->fresh = 1;
    if (!m->known) m->known = 1;
}
// What visionOS is told of a hand whose tips and palm were `at` in the last result and are at `out` now, `gone` ns after the last time (first: there was none).
static inline void hand_hold(struct HandHold *h, float at[3][3], float out[3][3], int pinched, int first, uint64_t gone, float *const to[3]) {
    float middle[3], found[3], gap = 0, way = 0;
    for (int i = 0; i < 3; ++i) {
        middle[i] = 0.5f * (out[0][i] + out[1][i]);
        found[i] = 0.5f * (at[0][i] + at[1][i]);
        gap += (at[0][i] - at[1][i]) * (at[0][i] - at[1][i]);
    }
    gap = sqrtf(gap);
    if (!pinched) h->on = 0;
    else if (!h->on) {
        h->on = 1;
        if (first) memcpy(h->told, out, sizeof h->told);
        memcpy(h->pinched, found, sizeof found);
        memcpy(h->first, found, sizeof found);
        memcpy(h->began, h->told[0], sizeof h->began);
        h->gap = h->begun = gap;
        h->went = h->moved = 0;
    }
    if (h->on == 1 && gap < h->gap - 0.0005f) {
        memcpy(h->pinched, found, sizeof found);
        h->gap = gap;
    }
    for (int i = 0; i < 3; ++i) way += (found[i] - h->pinched[i]) * (found[i] - h->pinched[i]);
    if (h->on == 1 && gap < h->gap + 0.008f && sqrtf(way) - 0.5f * fabsf(gap - h->gap) > HAND_PINCH_HOLD) {
        h->on = 2;                      // from here on, not to jump
        memcpy(h->from, middle, sizeof middle);
    }
    const float left = expf(-(float)gone / HAND_LETS_GO);
    for (int k = 0; k < 3; ++k) for (int i = 0; i < 3; ++i) {
        if (h->on == 2) h->told[k][i] += middle[i] - h->from[i];
        if (h->on) h->shift[k][i] = h->told[k][i] - out[k][i];
        else h->told[k][i] = out[k][i] + (h->shift[k][i] *= left);
        to[k][i] = h->told[k][i];
    }
    if (h->on == 2) memcpy(h->from, middle, sizeof middle);
    if (!h->on) return;
    float went = 0, moved = 0;
    for (int i = 0; i < 3; ++i) {
        went += (found[i] - h->first[i]) * (found[i] - h->first[i]);
        moved += (h->told[0][i] - h->began[i]) * (h->told[0][i] - h->began[i]);
    }
    h->went = fmaxf(h->went, sqrtf(went) - 0.5f * fabsf(gap - h->begun));
    h->moved = fmaxf(h->moved, sqrtf(moved));
}
// Between the results: where the hands in the packet are now.
static inline void hand_move(struct HandWorld *w, uint64_t now, vphone_openxr_pose_packet_t *packet) {
    for (int h = 0; h < 2; ++h) {
        struct HandMotion *const m = &w->motion[h];
        vphone_openxr_hand_t *const hand = &packet->hands[h];
        if (!(hand->flags & VPHONE_OPENXR_HAND_FLAG_TRACKED) || !m->known) continue;
        float *const to[3] = {hand->index_tip_pos, hand->thumb_tip_pos, hand->palm_pos};
        const int64_t gone = (int64_t)(now - m->ns) - HAND_LATE;
        const float speed = sqrtf(m->v[0] * m->v[0] + m->v[1] * m->v[1] + m->v[2] * m->v[2]);
        // The model's noise is a speed, too: nothing below 4 cm a second, all from 12.
        const float t = (gone < 0 ? 0 : gone > HAND_AHEAD ? HAND_AHEAD : (float)gone) * 1e-9f * fminf(1, fmaxf(0, (speed - 0.04f) / 0.08f));
        const float left = m->known > 1 ? expf(-(float)(now - m->shown) / 25e6f) : 0;
        for (int k = 0; k < 3; ++k) for (int i = 0; i < 3; ++i) {
            const float line = m->at[k][i] + m->v[i] * t;
            if (m->fresh) m->off[k][i] = m->known > 1 ? m->out[k][i] - line : 0;
            m->off[k][i] *= left;
            m->out[k][i] = line + m->off[k][i];
        }
        hand_hold(&m->hold, m->at, m->out, !!(hand->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED), m->known < 2, m->known < 2 ? 0 : now - m->shown, to);
        m->fresh = 0;
        m->known = 2;
        m->shown = now;
    }
}
// Puts a new result into the packet; r NULL: no hands (any more).
static inline void hand_world(struct HandWorld *w, const struct HandsResult *r, vphone_openxr_pose_packet_t *packet) {
    const struct HandHead *const head = r ? hand_head_at(w, r->ns) : NULL;
    packet->flags &= ~VPHONE_OPENXR_FLAG_HANDS_VALID;
    for (int i = 0; i < 2; ++i) {
        vphone_openxr_hand_t *const out = &packet->hands[i];
        if (r && !r->hand[i].tracked && w->motion[i].known && r->ns - w->motion[i].ns < HAND_KEEPS) {
            packet->flags |= VPHONE_OPENXR_FLAG_HANDS_VALID;
            continue;
        }
        memset(out, 0, sizeof *out);
        if (!head || !r->hand[i].tracked) {
            w->pinched[i] = 0;
            w->motion[i] = (struct HandMotion){0};
            continue;
        }
        const struct Hand *const hand = &r->hand[i];
        const float gap = hand_touch(hand);
        w->pinched[i] = hand_pinch(&w->motion[i].pinch, w->pinched[i], r->ns, gap);
        out->flags = VPHONE_OPENXR_HAND_FLAG_TRACKED | (w->pinched[i] ? VPHONE_OPENXR_HAND_FLAG_PINCHED : 0);
        out->pinch_distance_m = gap;
        hand_place(head, &hand->joint[HANDS_INDEX_TIP], out->index_tip_pos, out->index_tip_quat);
        hand_place(head, &hand->joint[HANDS_THUMB_TIP], out->thumb_tip_pos, out->thumb_tip_quat);
        hand_place(head, &hand->joint[HANDS_PALM], out->palm_pos, out->palm_quat);
        hand_result(&w->motion[i], r->ns, out);
        packet->flags |= VPHONE_OPENXR_FLAG_HANDS_VALID;
    }
}
// What visionOS's hand menu hangs on (AxrpuckHandMenu.h).
static inline void hand_knuckles(const struct HandSpaceData *room, axrpuck_knuckles_hand_t out[2]) {
    enum {INDEX = 7, LITTLE = 22};      // OpenXR's proximal joints
    memset(out, 0, 2 * sizeof *out);
    for (int h = 0; h < 2; ++h) {
        const struct HandsJoint *const j = room->hand[h].joint;
        if (!room->hand[h].tracked) continue;
        memcpy(out[h].wrist, j[HANDS_WRIST].p, sizeof out[h].wrist);
        memcpy(out[h].index, j[INDEX].p, sizeof out[h].index);
        memcpy(out[h].little, j[LITTLE].p, sizeof out[h].little);
        for (int i = INDEX; i < HANDS_INDEX_TIP; ++i)
            out[h].finger += sqrtf((j[i].p[0] - j[i + 1].p[0]) * (j[i].p[0] - j[i + 1].p[0]) + (j[i].p[1] - j[i + 1].p[1]) * (j[i].p[1] - j[i + 1].p[1]) +
                                   (j[i].p[2] - j[i + 1].p[2]) * (j[i].p[2] - j[i + 1].p[2]));
    }
}
// What the compositor draws over the windows (AxrpuckHands.h).
static inline void hand_models(const struct HandSpaceData *room, axrpuck_hand_model_t out[2]) {
    _Static_assert((int)HANDS_JOINTS == (int)AXRPUCK_HANDS_JOINTS, "the same joints");
    for (int h = 0; h < 2; ++h) {
        out[h].tracked = room->hand[h].tracked;
        for (int j = 0; j < HANDS_JOINTS; ++j) {
            memcpy(out[h].joint[j], room->hand[h].joint[j].p, 3 * sizeof(float));
            out[h].joint[j][3] = room->hand[h].joint[j].radius;
        }
    }
}
// All joints in the room, for apps (../arkit): r's, put where the head was, and moved on with the palm.
static inline void hand_space(const struct HandWorld *w, const struct HandsResult *r, uint64_t now, struct HandSpaceData *out) {
    const struct HandHead *const head = hand_head_at(w, r->ns);
    out->ns = now;
    out->picture = r->ns;
    for (int h = 0; h < 2; ++h) {
        const struct HandMotion *const m = &w->motion[h];
        if (!r->hand[h].tracked && m->known > 1 && out->hand[h].tracked) continue;      // kept: where it was
        out->hand[h].tracked = head && r->hand[h].tracked && m->known > 1;
        if (!out->hand[h].tracked) continue;
        out->hand[h].confidence = r->hand[h].confidence;
        for (int j = 0; j < HANDS_JOINTS; ++j) {
            const struct HandsJoint *const from = &r->hand[h].joint[j];
            struct HandsJoint *const to = &out->hand[h].joint[j];
            float p[4];
            hand_place(head, from, p, to->q);
            for (int i = 0; i < 3; ++i) to->p[i] = p[i] + m->out[2][i] - m->at[2][i];
            to->radius = from->radius;
        }
    }
}
