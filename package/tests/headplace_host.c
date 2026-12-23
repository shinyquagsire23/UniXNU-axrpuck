// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of AxrpuckHeadPlace.h, run by scripts/check-headtrack-host.py: a head that walks and turns, a tracker 30 times a second, 40 ms late
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "AxrpuckHeadPlace.h"
#define CHECK(x) do {if (!(x)) {printf("FAIL: line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
static void truth(double t, double p[3], double v[3], double *yaw) {      // the IMU's; starts at rest at the origin
    const double w[3] = {1.9, 1.3, 2.3}, a[3] = {0.4, 0.1, 0.3};
    for (int i = 0; i < 3; ++i) {p[i] = a[i] * (1 - cos(w[i] * t)); v[i] = a[i] * w[i] * sin(w[i] * t);}
    *yaw = 0.6 * sin(1.1 * t);
}
int main(void) {
    static const double mount[4] = {-0.0742642, 0.0417183, -0.0093446, 0.9963218}, arm[3] = {0.05969035, -0.01804555, 0.03354879};
    static struct AxrpuckPlaceMoment ring[AXRPUCK_PLACE_MOMENTS];
    struct AxrpuckPlace s; double head[3], q[4] = {0, 0, 0, 1}, p[3], v[3], last[3] = {0}; uint32_t count = 0;
    axrpuck_quat_rotate(mount, arm, head); memset(&s, 0, sizeof s);
    const uint64_t start = 5000000000ull; double worst = 0, jump = 0, drift = 0.05, lastYaw = 0, lost[3] = {0};
    axrpuck_place_step(&s, start, q, p, v); CHECK(p[0] == 0 && p[1] == 0 && p[2] == 0 && s.known == 0);
    struct AxrpuckPlaceResult none = {start, {1, 1, 1}, {1, 1, 1}, 1, 0}; axrpuck_place_result(&s, &none); CHECK(!s.known);
    for (int n = 1; n < 40000; ++n) {                                       // 80 s at 500 Hz
        const double t = n * 0.002; const uint64_t ns = start + (uint64_t)n * 2000000; double tp[3], tv[3], yaw;
        if (n % 17 == 0 && t < 60) {
            struct AxrpuckPlaceResult r; double ry; truth(t > 0.04 ? t - 0.04 : 0, r.p, r.v, &ry);
            for (int i = 0; i < 3; ++i) r.p[i] += 0.002 * sin(n * (i + 1.7));   // 2 mm of noise
            r.ns = ns - 40000000; r.valid = 1; r.yaw = drift; axrpuck_place_result(&s, &r);
        }
        truth(t, tp, tv, &yaw);
        // The gyro's heading: the truth less what it has drifted; the step turns some of that back.
        const double d[3] = {0, yaw - lastYaw, 0}; double delta[4]; axrpuck_quat_small(d, delta); axrpuck_quat_multiply(delta, q, q); lastYaw = yaw;
        const double before = 2 * atan2(q[1], q[3]); axrpuck_place_step(&s, ns, q, p, v); drift -= 2 * atan2(q[1], q[3]) - before;
        ring[count % AXRPUCK_PLACE_MOMENTS].ns = ns; for (int i = 0; i < 3; ++i) ring[count % AXRPUCK_PLACE_MOMENTS].p[i] = (float)p[i];
        ++count;
        double out[3]; axrpuck_quat_rotate(q, head, out);
        if (t > 1 && t < 60) for (int i = 0; i < 3; ++i) {
            const double e = fabs(p[i] - tp[i] - out[i]), j = fabs(p[i] - last[i]) - (fabs(tv[i]) + 0.06) * 0.002;
            if (e > worst) worst = e;
            if (j > jump) jump = j;
        }
        memcpy(last, p, sizeof p);
        if (n == 30100) memcpy(lost, p, sizeof p);
    }
    printf("worst %.1f mm, largest step beyond the head's own %.2f mm, heading left %.5f rad\n", worst * 1000, jump * 1000, drift);
    // On by speed alone for up to 72 ms at 1.6 m/s^2: 4 mm, once more while the last correction fades, and 2 mm of noise.
    CHECK(worst < 0.012 && jump < 0.0007 && fabs(drift) < 0.002);
    for (int i = 0; i < 3; ++i) CHECK(fabs(p[i] - lost[i]) < 0.12 && v[i] == 0);      // the tracker stopped at 60 s: it stands (the head still turns)
    struct AxrpuckPlaceResult gone = {s.lastNs, {9, 9, 9}, {9, 9, 9}, 1, 0}; axrpuck_place_result(&s, &gone);
    axrpuck_place_step(&s, s.lastNs + 2000000, q, p, v); for (int i = 0; i < 3; ++i) CHECK(fabs(p[i] - last[i]) < 0.001);
    struct AxrpuckPlaceResult back = {s.lastNs, {1, 0, 0}, {0, 0, 0}, 0, 1}; axrpuck_place_result(&s, &back);          // found again a metre away: glides
    double was = p[0]; for (int n = 0; n < 500; ++n) {axrpuck_place_step(&s, s.lastNs + 2000000, q, p, v); CHECK(fabs(p[0] - was) < 0.05); was = p[0];}
    double out[3]; axrpuck_quat_rotate(q, head, out); CHECK(fabs(p[0] - out[0] - 1) < 0.001);
    const struct AxrpuckPlaceMoment *m = axrpuck_place_find(ring, count, start + 39900ull * 2000000 + 600000); CHECK(m && m->ns == start + 39900ull * 2000000);
    CHECK(!axrpuck_place_find(ring, count, start)); CHECK(!axrpuck_place_find(ring, 0, start)); CHECK(!axrpuck_place_find(ring, count, start + 90000000000ull));
    printf("PASS: place between results, corrections without jumps, heading, losing and finding the way, history\n");
    return 0;
}
