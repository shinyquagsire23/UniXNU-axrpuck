// One hand from OpenXR's joints and axes to ARKit's: 27 joints, each relative to its parent, and axes that are mirrored between the hands
// (left: +X to the fingertip, -Y out of the back of the hand; right: -X and +Y).
#pragma once
#include <simd/simd.h>
#include "../hands/hands_shared.h"

struct ArHand {
    simd_float4x4 wrist;                // in the room
    simd_float4x4 finger[5][5];         // thumb (4 joints), index, middle, ring, little; the first relative to the wrist
    simd_float4x4 forearm[2];           // at the wrist; towards the elbow
    simd_float3 palm;                   // in the room
};
static inline simd_float4x4 ar_joint(const struct HandsJoint *j, int right) {
    static const float h = 0.70710678f;
    simd_quatf q = simd_quaternion(j->q[0], j->q[1], j->q[2], j->q[3]);
    q = simd_length(q) > 0.5f ? simd_normalize(q) : simd_quaternion(0.f, 0.f, 0.f, 1.f);
    simd_float4x4 m = simd_matrix4x4(simd_mul(q, right ? simd_quaternion(0.f, -h, 0.f, h) : simd_quaternion(-h, 0.f, h, 0.f)));
    m.columns[3] = simd_make_float4(j->p[0], j->p[1], j->p[2], 1);
    return m;
}
static inline simd_float4x4 ar_undo(simd_float4x4 m) {      // the inverse of a turn and a shift
    const simd_float3x3 r = simd_transpose(simd_matrix(m.columns[0].xyz, m.columns[1].xyz, m.columns[2].xyz));
    const simd_float3 p = -simd_mul(r, m.columns[3].xyz);
    return simd_matrix(simd_make_float4(r.columns[0], 0), simd_make_float4(r.columns[1], 0), simd_make_float4(r.columns[2], 0), simd_make_float4(p, 1));
}
static inline void ar_hand(const struct Hand *hand, int right, struct ArHand *out) {
    out->wrist = ar_joint(&hand->joint[HANDS_WRIST], right);
    for (int f = 0, j = HANDS_WRIST + 1; f < 5; ++f) {
        simd_float4x4 parent = out->wrist;
        out->finger[f][4] = matrix_identity_float4x4;       // the thumb has only four
        for (int k = 0; k < (f ? 5 : 4); ++k, ++j) {
            const simd_float4x4 joint = ar_joint(&hand->joint[j], right);
            out->finger[f][k] = simd_mul(ar_undo(parent), joint);
            parent = joint;
        }
    }
    // The model ends at the wrist: a straight arm behind it.
    out->forearm[0] = out->forearm[1] = matrix_identity_float4x4;
    out->forearm[1].columns[3].x = right ? 0.24f : -0.24f;
    const float *const p = hand->joint[HANDS_PALM].p;
    out->palm = simd_make_float3(p[0], p[1], p[2]);
}
