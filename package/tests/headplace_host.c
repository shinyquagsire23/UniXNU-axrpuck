// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of AxrpuckHeadPlace.h, run by scripts/check-headtrack-host.py: a head that walks and turns quickly about its neck, its accelerometer,
// and a tracker 30 times a second whose results are 80 ms old, some of them 200
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "AxrpuckHeadPlace.h"
#define CHECK(x) do {if (!(x)) {printf("FAIL: line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
static const struct AxrpuckCalibration kGlasses = AXRPUCK_CALIBRATION_DEFAULT;
static const double kMount[4] = {-0.0742642, 0.0417183, -0.0093446, 0.9963218}, kArm[3] = {0.05969035, -0.01804555, 0.03354879};
static const double kNeck[3] = {0.07, 0.12, -0.08};                              // from the neck to the IMU, in the head's axes
static const double kExtra[3] = {0.05, -0.08, 0.04};                             // what the accelerometer reads too much
static void heading(double t, double q[4]) {const double y = 0.6 * sin(1.1 * t) + 0.25 * sin(6 * t); q[0] = q[2] = 0; q[1] = sin(y / 2); q[3] = cos(y / 2);}
static void truth(double t, double p[3]) {                                       // the IMU's
    const double w[3] = {1.9, 1.3, 2.3}, a[3] = {0.4, 0.1, 0.3}; double q[4], r[3]; heading(t, q); axrpuck_quat_rotate(q, kNeck, r);
    for (int i = 0; i < 3; ++i) p[i] = a[i] * (1 - cos(w[i] * t)) + r[i];
}
static void moving(double t, double v[3], double a[3]) {
    const double h = 1e-4; double x[3], y[3], z[3]; truth(t - h, x); truth(t, y); truth(t + h, z);
    for (int i = 0; i < 3; ++i) {v[i] = (z[i] - x[i]) / (2 * h); a[i] = (z[i] - 2 * y[i] + x[i]) / (h * h);}
}
static void feel(double t, float raw[3]) {
    static const double scale[3] = {1.00063677, 0.99944761, 0.99676238}, bias[3] = {0.02507319, -0.00643474, -0.04205474};
    double v[3], a[3], q[4]; moving(t, v, a); heading(t, q); a[1] += 9.80665;
    const double back[4] = {-q[0], -q[1], -q[2], q[3]}, unmount[4] = {-kMount[0], -kMount[1], -kMount[2], kMount[3]};
    axrpuck_quat_rotate(back, a, a); axrpuck_quat_rotate(unmount, a, a); for (int i = 0; i < 3; ++i) raw[i] = (float)((a[i] + kExtra[i]) / scale[i] + bias[i]);
}
// 80 s at 1000 Hz; the tracker stops at 60 s. The largest errors of place and speed, and step beyond the head's own.
static void run(int felt, double *worst, double *speed, double *jump) {
    static struct AxrpuckPlaceMoment ring[AXRPUCK_PLACE_MOMENTS]; static struct AxrpuckPlaceFelt past[AXRPUCK_PLACE_FELT];
    struct AxrpuckPlace s; double head[3], q[4], p[3], v[3], last[3] = {0}, lastTrue[3] = {0}, lastOut[3] = {0}, lost[3] = {0}, drift = 0.05; uint32_t count = 0;
    axrpuck_quat_rotate(kMount, kArm, head); memset(&s, 0xa5, sizeof s); s.past = past; axrpuck_place_reset(&s); CHECK(s.past == past && !s.known && !s.count && !s.lastNs); heading(0, q); *worst = *speed = *jump = 0;
    const uint64_t start = 5000000000ull; axrpuck_place_step(&s, &kGlasses, start, 0, q, p, v); CHECK(p[0] == 0 && p[1] == 0 && p[2] == 0 && s.known == 0);
    struct AxrpuckPlaceResult none = {start, {1, 1, 1}, {1, 1, 1}, 1, 0, {0}, {0}}; axrpuck_place_result(&s, &none); CHECK(!s.known);
    axrpuck_place_step(&s, &kGlasses, start, 0, q, p, v); CHECK(p[0] == 0 && v[0] == 0);
    for (int n = 1; n < 80000; ++n) {
        const double t = n * 0.001; const uint64_t ns = start + (uint64_t)n * 1000000; double tp[3], tv[3], ta[3]; float raw[3];
        if (n % 33 == 0 && t > 0.3 && t < 60) {
            const int late = n / 33 % 40 == 7 ? 200 : 80; struct AxrpuckPlaceResult r; truth(t - late * 0.001, r.p); moving(t - late * 0.001, r.v, ta);
            for (int i = 0; i < 3; ++i) {r.p[i] += 0.001 * sin(n * (i + 1.7)); r.accel[i] = kExtra[i];}      // 1 mm of noise
            r.ns = ns - (uint64_t)late * 1000000; r.valid = 1; r.yaw = drift; axrpuck_place_result(&s, &r);
        }
        truth(t, tp); moving(t, tv, ta); feel(t, raw);
        // The gyro's heading is right but for 0.05 at first, which the step turns back; the test takes that turn out of its own heading.
        double before, after; heading(t, q); before = 2 * atan2(q[1], q[3]); axrpuck_place_step(&s, &kGlasses, ns, felt ? raw : 0, q, p, v);
        after = 2 * atan2(q[1], q[3]); drift -= after - before; heading(t, q);
        ring[count % AXRPUCK_PLACE_MOMENTS].ns = ns; for (int i = 0; i < 3; ++i) ring[count % AXRPUCK_PLACE_MOMENTS].p[i] = (float)p[i];
        ++count; double out[3]; axrpuck_quat_rotate(q, head, out);
        if (t > 1 && t < 60) for (int i = 0; i < 3; ++i) {
            const double e = fabs(p[i] - tp[i] - out[i]), j = fabs(p[i] - last[i] - (tp[i] + out[i] - lastTrue[i] - lastOut[i]));
            const double sv = fabs(v[i] - tv[i] - (out[i] - lastOut[i]) / 0.001);
            if (e > *worst) *worst = e;
            if (j > *jump) *jump = j;
            if (sv > *speed) *speed = sv;
        }
        memcpy(last, p, sizeof p); memcpy(lastTrue, tp, sizeof tp); memcpy(lastOut, out, sizeof out); if (n == 60400) memcpy(lost, p, sizeof p);
    }
    CHECK(fabs(drift) < 0.002);
    for (int i = 0; i < 3; ++i) CHECK(fabs(p[i] - lost[i]) < 0.12 && v[i] == 0);      // the tracker stopped: it stands (the head still turns)
    struct AxrpuckPlaceResult gone = {s.lastNs, {9, 9, 9}, {9, 9, 9}, 1, 0, {0}, {0}}; axrpuck_place_result(&s, &gone);
    axrpuck_place_step(&s, &kGlasses, s.lastNs + 1000000, 0, q, p, v); for (int i = 0; i < 3; ++i) CHECK(fabs(p[i] - last[i]) < 0.001);
    struct AxrpuckPlaceResult back = {s.lastNs, {1, 0, 0}, {0, 0, 0}, 0, 1, {0}, {0}}; axrpuck_place_result(&s, &back);     // found again a metre away: glides
    double was = p[0]; for (int n = 0; n < 1000; ++n) {
        if (n % 33 == 0) {back.ns = s.lastNs; axrpuck_place_result(&s, &back);}
        axrpuck_place_step(&s, &kGlasses, s.lastNs + 1000000, 0, q, p, v); CHECK(fabs(p[0] - was) < 0.03); was = p[0];
    }
    double out[3]; axrpuck_quat_rotate(q, head, out); CHECK(fabs(p[0] - out[0] - 1) < 0.001);
    axrpuck_place_step(&s, &kGlasses, s.lastNs + 400000000, 0, q, p, v); CHECK(fabs(p[0] - out[0] - 1) < 0.001 && v[0] == 0);      // a gap in the samples
    back.ns = s.lastNs - 900000000; back.p[0] = 1.01; axrpuck_place_result(&s, &back);                                  // older than all that is kept
    axrpuck_place_step(&s, &kGlasses, s.lastNs + 1000000, 0, q, p, v); CHECK(fabs(p[0] - out[0] - 1) < 0.011 && v[0] == 0);
    const struct AxrpuckPlaceMoment *m = axrpuck_place_find(ring, count, start + 79900ull * 1000000 + 300000); CHECK(m && m->ns == start + 79900ull * 1000000);
    CHECK(!axrpuck_place_find(ring, count, start)); CHECK(!axrpuck_place_find(ring, 0, start)); CHECK(!axrpuck_place_find(ring, count, start + 90000000000ull));
}
int main(void) {
    double worst, speed, jump, by, bySpeed, byJump; run(0, &by, &bySpeed, &byJump); run(1, &worst, &speed, &jump);
    printf("by speed alone: %.1f mm, %.2f m/s, steps %.2f mm; with the accelerometer: %.1f mm, %.2f m/s, steps %.2f mm\n",
           by * 1000, bySpeed, byJump * 1000, worst * 1000, speed, jump * 1000);
    // Given for when it is on the panel, 50 ms on: against where the head is then.
    double behind = 0, ahead = 0, p[3], v[3], acc[3], then[3], out[3];
    for (int n = 0; n < 6000; ++n) {
        truth(n * 0.01, p); moving(n * 0.01, v, acc); truth(n * 0.01 + 0.05, then); axrpuck_place_ahead(p, v, 0.05, out);
        for (int i = 0; i < 3; ++i) {if (fabs(then[i] - p[i]) > behind) behind = fabs(then[i] - p[i]); if (fabs(then[i] - out[i]) > ahead) ahead = fabs(then[i] - out[i]);}
    }
    printf("50 ms later the head is up to %.1f mm further, with the place given ahead %.1f mm\n", behind * 1000, ahead * 1000);
    CHECK(ahead < behind / 3);
    axrpuck_place_ahead(p, v, -1, out); CHECK(out[0] == p[0]); axrpuck_place_ahead(p, v, NAN, out); CHECK(out[0] == p[0]); axrpuck_place_ahead(p, v, 9, out); CHECK(out[1] == p[1] + v[1] * 0.1);
    // The neck's place: a head that turns about its neck stands, one that leans moves as much as it leans.
    for (int n = 0; n < 200; ++n) {
        const double eyes[3] = {0, 0.09, -0.09}, lean[3] = {0.2, -0.1, 0.3}, half = 0.004 * n; double at[3], turn[4] = {0, 0, 0, cos(half)};
        turn[n & 1] = sin(half); axrpuck_quat_rotate(turn, eyes, at); for (int i = 0; i < 3; ++i) at[i] += lean[i] - eyes[i];
        axrpuck_place_neck(at, turn, out); for (int i = 0; i < 3; ++i) CHECK(fabs(out[i] - lean[i]) < 1e-9);
    }
    CHECK(worst < 0.005 && jump < 0.0002 && speed < 0.05 && by > 3 * worst);
    printf("PASS: place between results, corrections without jumps, heading, losing and finding the way, history\n");
    return 0;
}
