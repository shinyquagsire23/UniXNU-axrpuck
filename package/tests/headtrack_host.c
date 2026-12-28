// SPDX-License-Identifier: BSD-2-Clause-Patent
// AxrpuckHeadTrack.h against made-up motion with a known answer. Run by scripts/check-headtrack-host.py.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "AxrpuckHeadTrack.h"
static const struct AxrpuckCalibration kGlasses = AXRPUCK_CALIBRATION_DEFAULT;
static const double kMount[4] = {-0.0742642, 0.0417183, -0.0093446, 0.9963218};
static double q[4];
static uint64_t ns = 1000000000;
static double noise(double s) {return s * (2.0 * rand() / RAND_MAX - 1);}
// Turns the true head by body rate w for some seconds and feeds the filter what the IMU would say.
static void run(struct AxrpuckHeadTrack *t, const double w[3], double seconds, double bias, double jitter) {
    double back[4] = {-kMount[0], -kMount[1], -kMount[2], kMount[3]};
    for (int i = 0; i < (int)(seconds * 2000 + 0.5); ++i) {
        const double half[3] = {w[0] * 0.0005, w[1] * 0.0005, w[2] * 0.0005};
        double d[4], inverse[4], up[3], g[3], a[3];
        axrpuck_quat_small(half, d);
        axrpuck_quat_multiply(q, d, q);
        axrpuck_quat_normalize(q);
        for (int k = 0; k < 4; ++k) inverse[k] = k < 3 ? -q[k] : q[k];
        const double world[3] = {0, 9.80665, 0};
        axrpuck_quat_rotate(inverse, world, up);
        axrpuck_quat_rotate(back, w, g);
        axrpuck_quat_rotate(back, up, a);
        float gf[3], af[3];                 // as these glasses would say it, with what the factory measured to be wrong
        for (int k = 0; k < 3; ++k) {
            gf[k] = (float)((g[k] + (k == 0 ? bias : k == 1 ? -bias : 0) + noise(jitter)) / kGlasses.gyroScale[k] + kGlasses.gyroBias[k]);
            af[k] = (float)(a[k] / kGlasses.accelScale[k] + kGlasses.accelBias[k]);
        }
        ns += 500000;
        axrpuck_head_sample(t, &kGlasses, gf, af, ns);
    }
}
static double apart(const double a[4], const double b[4]) {   // degrees
    double dot = fabs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
    return 2 * acos(dot > 1 ? 1 : dot) * 180 / M_PI;
}
static int failures;
static void expect(const char *what, double value, double limit) {
    const int ok = value <= limit;
    if (!ok) ++failures;
    printf("%s %s: %.4f degrees (limit %.2f)\n", ok ? "ok  " : "FAIL", what, value, limit);
}
int main(void) {
    struct AxrpuckHeadTrack t;
    const double none[3] = {0, 0, 0}, yaw[3] = {0, 1.5, 0}, pitch[3] = {0.8, 0, 0}, mixed[3] = {0.7, -2.0, 0.4}, back[3] = {-0.7, 2.0, -0.4};
    axrpuck_head_reset(&t);
    q[3] = 1;
    run(&t, none, 1, 0, 0);
    expect("level at rest", apart(t.q, q), 0.01);
    run(&t, yaw, 1, 0, 0.002);
    expect("86 degrees of yaw in a second", apart(t.q, q), 0.05);
    run(&t, pitch, 0.5, 0, 0.002);
    run(&t, mixed, 1, 0, 0.002);
    run(&t, back, 1, 0, 0.002);
    expect("pitch and a mixed turn there and back", apart(t.q, q), 0.1);
    // Started tilted: pitch and roll come from gravity.
    axrpuck_head_reset(&t);
    q[0] = sin(0.2); q[1] = 0; q[2] = 0; q[3] = cos(0.2);
    run(&t, none, 0.1, 0, 0);
    expect("seeded with the head tilted 23 degrees", apart(t.q, q), 0.05);
    // A bias of 0.46 degrees a second on two axes: learned while still, then a minute of stillness must not drift.
    run(&t, none, 12, 0.008, 0.001);
    double before[4] = {t.q[0], t.q[1], t.q[2], t.q[3]};
    run(&t, none, 60, 0.008, 0.001);
    expect("a minute at rest with a biased gyro", apart(t.q, before), 0.2);
    // A wrong level is taken out again.
    axrpuck_head_reset(&t);
    q[0] = q[1] = q[2] = 0; q[3] = 1;
    run(&t, none, 0.1, 0, 0);
    t.q[0] = sin(0.1); t.q[3] = cos(0.1);
    run(&t, none, 6, 0, 0.001);
    expect("11 degrees of wrong pitch after 6 s", apart(t.q, q), 0.05);
    // Later the same is taken out without a visible swing, and not at all while the tracker says what is upright.
    run(&t, none, 10, 0, 0.001);
    const double half = 0.05, wrong[4] = {sin(half) * cos(0) , 0, 0, cos(half)};
    memcpy(t.q, wrong, sizeof wrong);
    memcpy(before, wrong, sizeof wrong);
    run(&t, none, 1, 0, 0.001);
    expect("one second of taking out 6 degrees later on", apart(t.q, before), 1.8);
    if (apart(t.q, before) < 1) {puts("FAIL it takes nothing out"); ++failures;}
    t.held = 1;
    memcpy(before, t.q, sizeof before);
    run(&t, none, 5, 0, 0.0001);
    expect("held by the tracker", apart(t.q, before), 0.02);
    return failures != 0;
}
