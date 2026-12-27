// SPDX-License-Identifier: BSD-2-Clause-Patent
// What the factory measured of one pair of glasses. The glasses give it away on request (Calibration.GetCalibration of their gRPC service);
// userspace/glassesd asks at every start and hands it to the kernel (kern.axrpuck_calibration), the head tracker, the hand tracker and the
// compositor's library. Until then, and when the answer is missing or cannot be, the values below count: those of the pair this port was
// written with. Quaternions here are x y z w and Hamilton's (v' = q v q*); the factory's file has JPL's, which turn the other way.
// No C library: the kernel uses this, too.
//
// One value below is not the factory's: how the right tracking camera is turned. In 36 pairs of pictures of a room (4277 points, 2026-12-26)
// the points were 0.62 pixels beside where the factory's angles have them, 0.42 with the ones Android had found while running, 0.18 with
// these (0.21 for pictures that were not used to find them). It is 0.34 degrees: frames bend. calibration.cpp keeps it when these glasses
// answer; others get the factory's until something here measures them, as Android does.
#pragma once
#include <stdint.h>

struct AxrpuckLens {
    double fx, fy, cx, cy;      // pixels; the file's distortion_offset is already in cx and cy
    double k[4];                // Kannala-Brandt: angle * (1 + k1 angle^2 + ... + k4 angle^8)
    double q[4], p[3];          // the camera's axes (right, down, ahead) in the main IMU's, metres
};
struct AxrpuckCalibration {
    uint32_t magic, bytes;
    struct AxrpuckLens tracking[2], color;                              // left, right; the one in the bridge
    double gyroScale[3], gyroBias[3], accelScale[3], accelBias[3];      // (raw - bias) * scale, in the IMU's own axes
    double mount[4], arm[3];    // the IMU's axes in the head's; from the IMU to the middle between the eyes, in the IMU's axes
    float fov[2][4];            // left eye, right eye: radians to the left, right, top, bottom; all positive
    float ipd;                  // metres
    uint32_t unused;
};
enum {AXRPUCK_CALIBRATION_MAGIC = 0x4c414341};

#define AXRPUCK_CALIBRATION_DEFAULT { \
    AXRPUCK_CALIBRATION_MAGIC, sizeof(struct AxrpuckCalibration), \
    {{238.72111511230469, 238.69480895996094, 326.76925659179688 + 238.72111511230469 * 0.0013584927655756474, 253.16748046875 + 238.69480895996094 * 0.0029332190752029419, \
      {-0.00014866, 0.00193587, 0.00164526, -0.00210082}, {-0.99989544, -0.01273086, 0.00228055, 0.00646761}, {-0.00786451, 0.00292922, -0.00235690}}, \
     {237.59829711914062, 237.77188110351562, 311.32843017578125 + 237.59829711914062 * -0.00090400263434275985, 261.78457641601562 + 237.77188110351562 * 0.0014266053913161159, \
      {0.00513868, -0.00438240, 0.00516363, -0.00274666}, {-0.99608243, -0.00631279, -0.08775817, 0.00885667}, {0.12819241, 0.00543593, 0.00866463}}}, \
    {951.06912746378987, 951.49981453972225, 1000.0591596171544 + 951.06912746378987 * -0.005095754152765513, 758.7952018914533 + 951.49981453972225 * -0.0016964111665918418, \
     {0.35959876548341657, -0.32440686320174511, 1.1676390557187764, -0.824275052471784}, \
     {-0.996072266418048, -0.027562981070714011, -0.039563677492753579, 0.074263298947449652}, {0.060515658533609844, 0.0015369676221335508, 0.0039644558177741969}}, \
    {0.99589324, 0.99552890, 0.99995848}, {0.00014029, -0.00254271, -0.00082846}, {1.00063677, 0.99944761, 0.99676238}, {0.02507319, -0.00643474, -0.04205474}, \
    {-0.0742642, 0.0417183, -0.0093446, 0.9963218}, {0.05969035, -0.01804555, 0.03354879}, \
    {{0.5139167f, 0.508681f, 0.31378278f, 0.31202582f}, {0.5161742f, 0.50187993f, 0.31486228f, 0.31430134f}}, 0.06298495f, 0}

// Could these be glasses of this kind? Every comparison fails for a value that is not a number.
static inline int axrpuck_calibration_within(double v, double least, double most) {return v >= least && v <= most;}
static inline int axrpuck_calibration_unit(const double q[4]) {return axrpuck_calibration_within(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 0.999, 1.001);}
static inline int axrpuck_calibration_lens(const struct AxrpuckLens *l, double focal, double wide, double high) {
    int good = axrpuck_calibration_within(l->fx, focal * 0.85, focal * 1.15) && axrpuck_calibration_within(l->fy, focal * 0.85, focal * 1.15) &&
        axrpuck_calibration_within(l->cx, wide * 0.4, wide * 0.6) && axrpuck_calibration_within(l->cy, high * 0.4, high * 0.6) && axrpuck_calibration_unit(l->q);
    for (int i = 0; i < 4; ++i) good = good && axrpuck_calibration_within(l->k[i], -5, 5);
    for (int i = 0; i < 3; ++i) good = good && axrpuck_calibration_within(l->p[i], -0.2, 0.2);
    return good;
}
static inline int axrpuck_calibration_good(const struct AxrpuckCalibration *c) {
    int good = c->magic == AXRPUCK_CALIBRATION_MAGIC && c->bytes == sizeof *c && axrpuck_calibration_lens(&c->tracking[0], 238, 640, 512) &&
        axrpuck_calibration_lens(&c->tracking[1], 238, 640, 512) && axrpuck_calibration_lens(&c->color, 951, 2016, 1512) && axrpuck_calibration_unit(c->mount) &&
        axrpuck_calibration_within(c->tracking[1].p[0] - c->tracking[0].p[0], 0.12, 0.15) && axrpuck_calibration_within(c->ipd, 0.055, 0.072);
    for (int i = 0; i < 3; ++i)
        good = good && axrpuck_calibration_within(c->gyroScale[i], 0.95, 1.05) && axrpuck_calibration_within(c->gyroBias[i], -0.1, 0.1) &&
            axrpuck_calibration_within(c->accelScale[i], 0.95, 1.05) && axrpuck_calibration_within(c->accelBias[i], -1, 1) && axrpuck_calibration_within(c->arm[i], -0.1, 0.1);
    for (int e = 0; e < 2; ++e) for (int i = 0; i < 4; ++i) good = good && axrpuck_calibration_within(c->fov[e][i], i < 2 ? 0.4 : 0.25, i < 2 ? 0.6 : 0.4);
    return good;
}
