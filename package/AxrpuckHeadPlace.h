// SPDX-License-Identifier: BSD-2-Clause-Patent
// Where the head is, from the camera tracker's results (tools/puck_slam, about 30 a second and some time old), for every IMU sample: on
// from the last result by its speed, without a jump when the next one comes. And the heading: the tracker sees the room, so the gyro's
// slow drift about the vertical is turned back by it. World and head axes as in AxrpuckHeadTrack.h, metres. No C library: this runs in
// the kernel, and in tests/headplace_host.c.
#pragma once
#include "AxrpuckHeadTrack.h"

// One result, as the tracking program writes it to kern.axrpuck_place: the IMU's place and speed in our world at ns, and by how much our
// heading at that time was behind the tracker's (radians about +Y). valid 0: it lost its way; the head stays where it was.
struct AxrpuckPlaceResult {uint64_t ns; double p[3], v[3], yaw; uint64_t valid;};
struct AxrpuckPlace {
    struct AxrpuckPlaceResult at;
    double error[3];        // what is still shown of the last correction
    uint64_t lastNs;
    int known;
};
struct AxrpuckPlaceMoment {uint64_t ns; float q[4], p[3];};
enum {AXRPUCK_PLACE_MOMENTS = 1024};

static inline double axrpuck_place_age(const struct AxrpuckPlace *s, uint64_t ns) {
    const double age = (double)(int64_t)(ns - s->at.ns) * 1e-9;
    return age < -0.1 ? -0.1 : age > 0.12 ? 0.12 : age;     // no result for longer: it stands
}
static inline void axrpuck_place_result(struct AxrpuckPlace *s, const struct AxrpuckPlaceResult *r) {
    double shown[3] = {0, 0, 0};
    const double before = axrpuck_place_age(s, s->lastNs);
    if (s->known) for (int i = 0; i < 3; ++i) shown[i] = s->at.p[i] + s->at.v[i] * before + s->error[i];
    if (!r->valid) {
        if (!s->known) return;
        for (int i = 0; i < 3; ++i) {s->at.p[i] = shown[i]; s->at.v[i] = s->error[i] = 0;}
        s->at.yaw = 0;
        s->at.ns = r->ns;
        return;
    }
    s->at = *r;
    const double now = axrpuck_place_age(s, s->lastNs);
    for (int i = 0; i < 3; ++i) s->error[i] = s->known ? shown[i] - r->p[i] - r->v[i] * now : 0;
    s->known = 1;
}
// For one IMU sample: turns the heading q by a little (half of what is missing a second, at most 0.6 degrees a second) and gives the place
// and speed of the head's middle. All zero before the first result.
static inline void axrpuck_place_step(struct AxrpuckPlace *s, uint64_t ns, double q[4], double p[3], double v[3]) {
    // From the IMU in the temple to between the eyes, in the head's axes (the factory's 5.97, -1.80, 3.35 cm in the IMU's own).
    static const double mount[4] = {-0.0742642, 0.0417183, -0.0093446, 0.9963218}, arm[3] = {0.05969035, -0.01804555, 0.03354879};
    double dt = s->lastNs && ns > s->lastNs ? (double)(ns - s->lastNs) * 1e-9 : 0, head[3], out[3];
    s->lastNs = ns;
    for (int i = 0; i < 3; ++i) p[i] = v[i] = 0;
    if (!s->known) return;
    if (dt > 0.05) dt = 0.05;
    const double raw = (double)(int64_t)(ns - s->at.ns) * 1e-9, age = axrpuck_place_age(s, ns);
    if (raw < 0.12) {
        double rate = 0.5 * s->at.yaw;
        if (rate > 0.0105) rate = 0.0105;
        if (rate < -0.0105) rate = -0.0105;
        const double turn[3] = {0, rate * dt, 0};
        double delta[4];
        axrpuck_quat_small(turn, delta);
        axrpuck_quat_multiply(delta, q, q);
        axrpuck_quat_normalize(q);
    }
    axrpuck_quat_rotate(mount, arm, head);
    axrpuck_quat_rotate(q, head, out);
    const double keep = dt < 0.06 ? 1 - dt / 0.06 : 0;
    for (int i = 0; i < 3; ++i) {
        s->error[i] *= keep;
        p[i] = s->at.p[i] + s->at.v[i] * age + s->error[i] + out[i];
        v[i] = raw < 0.12 ? s->at.v[i] : 0;
    }
}
// The moment closest to ns among the last ones; count: how many were written. Null when none is within 20 ms.
static inline const struct AxrpuckPlaceMoment *axrpuck_place_find(const struct AxrpuckPlaceMoment *ring, uint32_t count, uint64_t ns) {
    const struct AxrpuckPlaceMoment *best = 0;
    uint64_t least = 20000000;
    for (uint32_t n = 1; n <= count && n <= AXRPUCK_PLACE_MOMENTS - 8; ++n) {   // the oldest few are being written over
        const struct AxrpuckPlaceMoment *m = &ring[(count - n) % AXRPUCK_PLACE_MOMENTS];
        const uint64_t off = m->ns > ns ? m->ns - ns : ns - m->ns;
        if (off <= least) {least = off; best = m;}
        else if (m->ns < ns) break;
    }
    return best;
}
