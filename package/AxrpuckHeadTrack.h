// SPDX-License-Identifier: BSD-2-Clause-Patent
// The head's orientation from the glasses' IMU: gyro integration, levelled by gravity and with the gyro's bias learned while the head is
// still. Written after the 3DoF filter of the user's own Monado driver for these glasses (xreal_aura/aura_shared.c). Frames: +X right,
// +Y up, -Z forward; the result turns head vectors into world ones, its yaw starting at zero. No C library: this runs in the kernel, and
// in tests/headtrack_host.c.
#pragma once
#include <stdint.h>
#include "AxrpuckCalibration.h"

struct AxrpuckHeadTrack {
    double q[4];            // x, y, z, w
    double bias[3], last[3];
    uint64_t lastNs;
    double still, level;    // seconds the head has been still, and quiet enough to trust gravity
    double age;             // seconds since the start
    int seeded;
    int held;               // set by the caller: the camera tracker says what is upright (AxrpuckHeadPlace.h)
};

static inline double axrpuck_sqrt(double v) {
#if defined(__aarch64__)
    double r;
    __asm__("fsqrt %d0, %d1" : "=w"(r) : "w"(v));
    return r;
#else
    return __builtin_sqrt(v);
#endif
}
static inline double axrpuck_length(const double v[3]) {return axrpuck_sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);}
static inline double axrpuck_fabs(double v) {return v < 0 ? -v : v;}
static inline void axrpuck_quat_multiply(const double a[4], const double b[4], double out[4]) {
    const double x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    const double y = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    const double z = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    const double w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    out[0] = x; out[1] = y; out[2] = z; out[3] = w;
}
static inline void axrpuck_quat_normalize(double q[4]) {
    const double n = axrpuck_sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n < 1e-9) {q[0] = q[1] = q[2] = 0; q[3] = 1; return;}
    for (int i = 0; i < 4; ++i) q[i] /= n;
}
static inline void axrpuck_quat_rotate(const double q[4], const double v[3], double out[3]) {
    const double t[3] = {2 * (q[1] * v[2] - q[2] * v[1]), 2 * (q[2] * v[0] - q[0] * v[2]), 2 * (q[0] * v[1] - q[1] * v[0])};
    const double r[3] = {v[0] + q[3] * t[0] + q[1] * t[2] - q[2] * t[1], v[1] + q[3] * t[1] + q[2] * t[0] - q[0] * t[2],
                         v[2] + q[3] * t[2] + q[0] * t[1] - q[1] * t[0]};
    for (int i = 0; i < 3; ++i) out[i] = r[i];
}
// The rotation by a small vector (radians): sine and cosine by their series, good to 1e-10 below a tenth of a radian.
static inline void axrpuck_quat_small(const double r[3], double out[4]) {
    const double h2 = (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]) / 4;
    const double s = 0.5 * (1 - h2 / 6 * (1 - h2 / 20 * (1 - h2 / 42)));
    for (int i = 0; i < 3; ++i) out[i] = r[i] * s;
    out[3] = 1 - h2 / 2 * (1 - h2 / 12 * (1 - h2 / 30));
    axrpuck_quat_normalize(out);
}

static inline void axrpuck_head_reset(struct AxrpuckHeadTrack *t) {
    __builtin_memset(t, 0, sizeof *t);
    t->q[3] = 1;
}

// One sample as the glasses send it: rad/s, m/s^2, their clock in ns.
static inline void axrpuck_head_sample(struct AxrpuckHeadTrack *t, const struct AxrpuckCalibration *glasses, const float gyroRaw[3], const float accelRaw[3], uint64_t ns) {
    // The IMU sits in the temple, tilted against the displays by the frame's design.
    double g[3], a[3], gyro[3], accel[3];
    for (int i = 0; i < 3; ++i) {
        g[i] = (gyroRaw[i] - glasses->gyroBias[i]) * glasses->gyroScale[i];
        a[i] = (accelRaw[i] - glasses->accelBias[i]) * glasses->accelScale[i];
    }
    axrpuck_quat_rotate(glasses->mount, g, gyro);
    axrpuck_quat_rotate(glasses->mount, a, accel);
    const double gravity = axrpuck_length(accel);
    if (!t->seeded) {
        if (gravity < 7.5 || gravity > 12 || accel[1] < -0.99 * gravity) return;
        t->q[0] = -accel[2] / gravity;      // the shortest turn that brings the measured up to +Y
        t->q[1] = 0;
        t->q[2] = accel[0] / gravity;
        t->q[3] = 1 + accel[1] / gravity;
        axrpuck_quat_normalize(t->q);
        for (int i = 0; i < 3; ++i) t->last[i] = gyro[i];
        t->lastNs = ns;
        t->seeded = 1;
        return;
    }
    if (ns <= t->lastNs) return;            // twice, or out of order
    double dt = (double)(ns - t->lastNs) * 1e-9;
    t->lastNs = ns;
    if (dt > 0.1) {                         // a gap: go on from here
        dt = 0.0005;
        for (int i = 0; i < 3; ++i) t->last[i] = gyro[i];
        t->still = t->level = 0;
    }
    t->age += dt;
    // The bias, after 0.6 s without motion: at most 0.7 degrees a second.
    const double step[3] = {gyro[0] - t->last[0], gyro[1] - t->last[1], gyro[2] - t->last[2]};
    t->still = axrpuck_length(gyro) < 0.025 && axrpuck_length(step) < 0.012 && axrpuck_fabs(gravity - 9.80665) < 0.25 ? t->still + dt : 0;
    if (t->still >= 0.6) {
        for (int i = 0; i < 3; ++i) {
            t->bias[i] += (gyro[i] - t->bias[i]) * dt / (2 + dt);
            if (t->bias[i] > 0.012) t->bias[i] = 0.012;
            if (t->bias[i] < -0.012) t->bias[i] = -0.012;
        }
    }
    double turn[3], delta[4], rate[3];
    for (int i = 0; i < 3; ++i) {
        rate[i] = gyro[i] - t->bias[i];
        turn[i] = (0.5 * (gyro[i] + t->last[i]) - t->bias[i]) * dt;
        t->last[i] = gyro[i];
    }
    axrpuck_quat_small(turn, delta);
    axrpuck_quat_multiply(t->q, delta, t->q);
    axrpuck_quat_normalize(t->q);
    // Gravity levels pitch and roll, never yaw, and only while the head is quiet: a turning head feels more than gravity.
    t->level = axrpuck_length(rate) < 0.08 && axrpuck_fabs(gravity - 9.80665) < 0.35 ? t->level + dt : 0;
    if (t->level >= 0.25 && !t->held) {
        double up[3];
        axrpuck_quat_rotate(t->q, accel, up);
        // The error's sine, 1.8 of it a second and at most 0.35 rad/s as it starts. Later nobody is to see the world swing: a third of that, 1.7 degrees a second.
        const double gain = t->age < 10 ? 1.8 : 0.6, most = t->age < 10 ? 0.35 : 0.03;
        const double error = axrpuck_sqrt(up[0] * up[0] + up[2] * up[2]) / gravity;
        const double k = (error * gain > most ? most / error : gain) * dt / gravity;
        const double fix[3] = {-up[2] * k, 0, up[0] * k};
        axrpuck_quat_small(fix, delta);
        axrpuck_quat_multiply(delta, t->q, t->q);
        axrpuck_quat_normalize(t->q);
    }
}
