// The skeleton put together again from ARKit's parts must be the one that went in, with ARKit's axes.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../arhand.h"
#include "../handspace.h"

static float unit(void) {return (float)rand() / (float)RAND_MAX * 2 - 1;}
static void near(simd_float3 a, simd_float3 b) {assert(simd_distance(a, b) < 1e-4f);}
int main(void) {
    for (int round = 0; round < 1000; ++round) {
        struct Hand in = {.tracked = 1, .confidence = 1};
        for (int j = 0; j < HANDS_JOINTS; ++j) {
            const simd_quatf q = simd_normalize(simd_quaternion(unit(), unit(), unit(), unit() + 0.01f));
            for (int i = 0; i < 4; ++i) in.joint[j].q[i] = q.vector[i];
            for (int i = 0; i < 3; ++i) in.joint[j].p[i] = unit();
        }
        for (int right = 0; right < 2; ++right) {
            struct ArHand out;
            ar_hand(&in, right, &out);
            const float tip = right ? -1 : 1, back = right ? 1 : -1;
            for (int f = 0, j = 2; f < 5; ++f) {
                simd_float4x4 at = out.wrist;
                for (int k = 0; k < (f ? 5 : 4); ++k, ++j) {
                    at = simd_mul(at, out.finger[f][k]);
                    const struct HandsJoint *const want = &in.joint[j];
                    const simd_quatf q = simd_quaternion(want->q[0], want->q[1], want->q[2], want->q[3]);
                    near(at.columns[3].xyz, simd_make_float3(want->p[0], want->p[1], want->p[2]));
                    near(at.columns[0].xyz * tip, simd_act(q, simd_make_float3(0, 0, -1)));
                    near(at.columns[1].xyz * back, simd_act(q, simd_make_float3(0, 1, 0)));
                    assert(fabsf(simd_determinant(at) - 1) < 1e-3f);
                }
            }
            // The elbow is behind the wrist, away from the fingers.
            const simd_quatf q = simd_quaternion(in.joint[1].q[0], in.joint[1].q[1], in.joint[1].q[2], in.joint[1].q[3]);
            const simd_float4x4 arm = simd_mul(simd_mul(out.wrist, out.forearm[0]), out.forearm[1]);
            near(arm.columns[3].xyz - out.wrist.columns[3].xyz, simd_act(q, simd_make_float3(0, 0, 0.24f)));
        }
    }
    static struct HandSpace s;
    struct HandSpaceData d = {.ns = 5, .picture = 4}, r = {0};
    assert(!handspace_read(&s, &r));
    handspace_write(&s, &d);
    assert(handspace_read(&s, &r) && r.ns == 5 && r.picture == 4 && !(s.seq & 1));
    atomic_fetch_add(&s.seq, 1);
    assert(!handspace_read(&s, &r));
    puts("arhand: ok");
}
