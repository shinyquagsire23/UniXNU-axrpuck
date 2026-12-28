// SPDX-License-Identifier: BSD-2-Clause-Patent
// Where the head is, from the camera tracker's results (userspace/slam, about 30 a second and 80 ms old, at times 400), for every IMU
// sample: on from the last result with what the accelerometer felt since, without a jump when the next one comes. (By the result's speed
// alone, windows slid into place after each turn of the head: the IMU in the temple goes round the neck.) And the heading: the tracker sees
// the room, so the gyro's slow drift about the vertical is turned back by it. World and head axes as in AxrpuckHeadTrack.h, metres. No C
// library: this runs in the kernel, and in tests/headplace_host.c.
#pragma once
#include "AxrpuckHeadTrack.h"

// One result, as the tracking program writes it to kern.axrpuck_place: the IMU's place and speed in our world at ns, by how much our
// heading at that time was behind the tracker's (radians about +Y), and what the accelerometer reads too much (its own axes, after the
// factory's correction). valid 0: it lost its way; the head stays where it was. 2: lean counts as well, by how much our upright was off
// the tracker's (radians about +X and +Z). It weighs the accelerometer against what the cameras see for as long as it runs; ours alone took
// a second of a quiet head for that, and swung the world back within another one after a turn.
struct AxrpuckPlaceResult {uint64_t ns; double p[3], v[3], yaw; uint64_t valid; double accel[3], lean[2];};
// Speed and way from the accelerometer alone, added up since the start. Only differences over a fraction of a second mean anything.
struct AxrpuckPlaceFelt {uint64_t ns; double v[3], x[3];};
struct AxrpuckPlace {
    struct AxrpuckPlaceResult at;
    struct AxrpuckPlaceFelt now, from;      // felt so far, and when the last result was taken
    struct AxrpuckPlaceFelt *past;          // the last AXRPUCK_PLACE_FELT samples' (count: how many were written), the caller's memory; or null
    uint32_t count;
    double a[3];            // the last sample's acceleration in the world, without gravity
    double error[3];        // what is still shown of the last correction
    double place[3];        // the IMU's, without that
    double middle[3];       // from there to the head's middle, at the last sample
    uint64_t lastNs;
    int known, moving;      // moving 0: no result for too long, or it lost its way: the place stands
};
struct AxrpuckPlaceMoment {uint64_t ns; float q[4], p[3];};    // p: the place given to visionOS then (axrpuck_place_ahead)
enum {AXRPUCK_PLACE_MOMENTS = 1024, AXRPUCK_PLACE_FELT = 512};      // about a second, and half of one
#define AXRPUCK_PLACE_LONGEST 0.3       // seconds the accelerometer carries on without a result

// The factory's correction of the accelerometer: (raw - bias) * scale, still in its own axes.
static inline void axrpuck_place_accel(const struct AxrpuckCalibration *glasses, const float raw[3], double out[3]) {
    for (int i = 0; i < 3; ++i) out[i] = (raw[i] - glasses->accelBias[i]) * glasses->accelScale[i];
}

// Does the tracker keep the head upright? Then gravity by itself does not (AxrpuckHeadTrack.held).
static inline int axrpuck_place_upright(const struct AxrpuckPlace *s) {return s->moving && s->at.valid == 2;}
// Everything from the start, but with the memory for what was felt: v275 to v278 lost it here and went on by speed alone.
static inline void axrpuck_place_reset(struct AxrpuckPlace *s) {
    struct AxrpuckPlaceFelt *const past = s->past;
    __builtin_memset(s, 0, sizeof *s);
    s->past = past;
}
// What was felt up to ns: the closest sample, null when none is within 20 ms.
static inline const struct AxrpuckPlaceFelt *axrpuck_place_felt(const struct AxrpuckPlace *s, uint64_t ns) {
    const struct AxrpuckPlaceFelt *best = 0;
    uint64_t least = 20000000;
    for (uint32_t n = 1; s->past && n <= s->count && n <= AXRPUCK_PLACE_FELT; ++n) {
        const struct AxrpuckPlaceFelt *f = &s->past[(s->count - n) % AXRPUCK_PLACE_FELT];
        const uint64_t off = f->ns > ns ? f->ns - ns : ns - f->ns;
        if (off <= least) {least = off; best = f;}
        else if (f->ns < ns) break;
    }
    return best;
}
// The IMU's place and speed at the last sample.
static inline void axrpuck_place_on(struct AxrpuckPlace *s, double v[3]) {
    const double late = (double)(int64_t)(s->now.ns - s->at.ns) * 1e-9, t = (double)(int64_t)(s->now.ns - s->from.ns) * 1e-9;
    if (late > AXRPUCK_PLACE_LONGEST) s->moving = 0;
    for (int i = 0; i < 3; ++i) {
        v[i] = s->moving ? s->at.v[i] + s->now.v[i] - s->from.v[i] : 0;
        if (s->moving) s->place[i] = s->at.p[i] + s->at.v[i] * t + (s->now.x[i] - s->from.x[i] - s->from.v[i] * t);
    }
}
static inline void axrpuck_place_result(struct AxrpuckPlace *s, const struct AxrpuckPlaceResult *r) {
    double shown[3], v[3];
    for (int i = 0; i < 3; ++i) shown[i] = s->place[i] + s->error[i];
    if (!r->valid) {
        for (int i = 0; i < 3; ++i) {s->place[i] = shown[i]; s->error[i] = 0;}
        s->at.yaw = 0;
        s->at.valid = 0;
        s->moving = 0;
        return;
    }
    s->at = *r;
    const struct AxrpuckPlaceFelt *const then = axrpuck_place_felt(s, r->ns);
    double off = then ? (double)(int64_t)(then->ns - r->ns) * 1e-9 : (double)(int64_t)(s->lastNs - r->ns) * 1e-9;
    if (off < -0.1) off = -0.1;
    if (off > 0.12) off = 0.12;             // older than what is kept: on by its speed, a little
    s->from = then ? *then : s->now;
    for (int i = 0; i < 3; ++i) s->at.p[i] += r->v[i] * off;
    s->moving = 1;
    axrpuck_place_on(s, v);
    if (!s->moving) for (int i = 0; i < 3; ++i) s->place[i] = s->at.p[i];       // too old to go on from, but where it was
    for (int i = 0; i < 3; ++i) s->error[i] = s->known ? shown[i] - s->place[i] : 0;
    s->known = 1;
}
// For one IMU sample (accel as the glasses send it; null: not felt, on by speed alone): turns the heading q by a little (half of what is
// missing a second, at most 0.6 degrees a second) and gives the place and speed of the head's middle. All zero before the first result.
static inline void axrpuck_place_step(struct AxrpuckPlace *s, const struct AxrpuckCalibration *glasses, uint64_t ns, const float accel[3], double q[4], double p[3], double v[3]) {
    // From the IMU in the temple to between the eyes, in the head's axes (about 6, -2 and 3 cm in the IMU's own).
    const double *const mount = glasses->mount, *const arm = glasses->arm;
    const double full = s->lastNs && ns > s->lastNs ? (double)(ns - s->lastNs) * 1e-9 : 0;
    const int gap = full > 0.05;
    double dt = gap ? 0.05 : full, head[3], out[3], a[3] = {0, 0, 0};
    if (accel) {
        axrpuck_place_accel(glasses, accel, a);
        for (int i = 0; i < 3; ++i) a[i] -= s->at.accel[i];
        axrpuck_quat_rotate(mount, a, a);
        axrpuck_quat_rotate(q, a, a);
        a[1] -= 9.80665;
    }
    for (int i = 0; i < 3; ++i) {
        const double mean = gap || !s->lastNs ? 0 : 0.5 * (a[i] + s->a[i]);     // nothing is known about a gap
        s->now.x[i] += s->now.v[i] * full + 0.5 * mean * full * full;
        s->now.v[i] += mean * full;
        s->a[i] = a[i];
    }
    s->now.ns = s->lastNs = ns;
    if (s->past) s->past[s->count++ % AXRPUCK_PLACE_FELT] = s->now;
    for (int i = 0; i < 3; ++i) p[i] = v[i] = 0;
    if (!s->known) return;
    axrpuck_place_on(s, v);
    if (s->moving) {
        double rate = 0.5 * s->at.yaw;
        if (rate > 0.0105) rate = 0.0105;
        if (rate < -0.0105) rate = -0.0105;
        double turn[3] = {0, rate * dt, 0};
        // The upright the same way, all of what is missing a second and at most 1.5 degrees.
        const double lean = s->at.valid == 2 ? axrpuck_sqrt(s->at.lean[0] * s->at.lean[0] + s->at.lean[1] * s->at.lean[1]) : 0;
        if (lean > 0) for (int i = 0; i < 2; ++i) turn[2 * i] = s->at.lean[i] * (lean > 0.026 ? 0.026 / lean : 1) * dt;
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
        p[i] = s->place[i] + s->error[i] + out[i];
        if (s->moving && full > 0 && !gap) v[i] += (out[i] - s->middle[i]) / full;     // the eyes go round the temple as well
        s->middle[i] = out[i];
    }
}
// The place to draw a picture for: where the head will be when it is on the panel, `ahead` seconds on. The glasses turn a picture for what
// the head did since, but cannot move it. On a wearer's recorded quick turns (slam-rec=1), 60 ms ahead: 0.7 cm wrong, 2.2 without this.
static inline void axrpuck_place_ahead(const double p[3], const double v[3], double ahead, double out[3]) {
    if (!(ahead > 0)) ahead = 0;
    if (ahead > 0.1) ahead = 0.1;
    for (int i = 0; i < 3; ++i) out[i] = p[i] + v[i] * ahead;
}
// The same without the way the eyes go round the neck when the head turns: only the neck's own way, from where the head looked ahead. For
// comparing (place-way=0): turns look as without any place. q: the head's; the eyes are about 9 cm above and before the joint.
static inline void axrpuck_place_neck(const double p[3], const double q[4], double out[3]) {
    static const double eyes[3] = {0, 0.09, -0.09};
    double swing[3];
    axrpuck_quat_rotate(q, eyes, swing);
    for (int i = 0; i < 3; ++i) out[i] = p[i] - swing[i] + eyes[i];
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
