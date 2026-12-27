// The tracker can lose its way while every result still looks sound: after a bad start it glides off at a steady speed, for minutes.
// The motion sensors tell: a head that travels never leaves them steady for a second, one at rest does.
#pragma once
#include <math.h>
#include <stdbool.h>
#include <string.h>

struct SlamStill {
    double sum[6], from[6];     // gyro rad/s and accel m/s^2: of this picture's samples, and as the steady time began
    unsigned samples, steady;   // samples since the last picture, pictures steady in a row
};
static inline void slam_still_sample(struct SlamStill *s, const double gyro[3], const double accel[3]) {
    for (int i = 0; i < 3; ++i) s->sum[i] += gyro[i], s->sum[3 + i] += accel[i];
    ++s->samples;
}
// With each result. True: the sensors were steady for a second and the tracker claims a speed all the same.
static inline bool slam_still_runaway(struct SlamStill *s, const double velocity[3]) {
    enum {kPictures = 30};
    const double kGyro = 0.05, kAccel = 0.25, kSpeed = 0.3;
    if (!s->samples) return false;
    bool same = s->steady != 0;
    double mean[6];
    for (int i = 0; i < 6; ++i) {
        mean[i] = s->sum[i] / s->samples;
        if (!(fabs(mean[i] - s->from[i]) < (i < 3 ? kGyro : kAccel))) same = false;
    }
    memset(s->sum, 0, sizeof s->sum);
    s->samples = 0;
    if (!same) {
        memcpy(s->from, mean, sizeof mean);
        s->steady = 1;
        return false;
    }
    if (s->steady < kPictures) ++s->steady;
    return s->steady >= kPictures && sqrt(velocity[0] * velocity[0] + velocity[1] * velocity[1] + velocity[2] * velocity[2]) > kSpeed;
}
