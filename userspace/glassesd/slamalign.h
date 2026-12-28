// The camera tracker's world against ours. The tracker (userspace/slam) gives the IMU's pose in its own world: Z up, its heading and origin
// wherever it started. Ours is the kernel's (package/AxrpuckHeadTrack.h, AxrpuckHeadPlace.h): Y up, -Z ahead, the head's
// middle at the origin when the tracking starts. Both know which way is down, so a turn about the vertical and a shift join them. They are
// chosen once, from the first good result, and again after the tracker had to start over, so that the head stays where it is.
#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "../../package/AxrpuckCalibration.h"

struct SlamAlign {
    int joined;
    double turn[4], shift[3];   // tracker's world (already Y up) to ours
    double head[3];             // the last place of the head's middle, for joining again
    unsigned count;             // good results since it was joined
    unsigned odd;               // results in a row that cannot be
};
struct SlamPlace {double p[3], v[3], yaw, lean[2]; int upright;};      // lean: AxrpuckPlaceResult's; upright: it can be trusted

// Which way is up for the tracker, by the accelerometer over the last seconds, where the head's own movements cancel out. The kernel follows the
// tracker's upright, so comparing the two would not show a tracker that tips over.
struct SlamUp {double sum[3], up[3], seconds; unsigned samples; uint64_t ns;};
static inline void slam_up_sample(struct SlamUp *u, const double accel[3]) {for (int i = 0; i < 3; ++i) u->sum[i] += accel[i]; ++u->samples;}


static inline void slam_quat_mul(const double a[4], const double b[4], double o[4]) {
    const double r[4] = {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                         a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
    memcpy(o, r, sizeof r);
}
static inline void slam_quat_turn(const double q[4], const double v[3], double o[3]) {
    const double t[3] = {2 * (q[1] * v[2] - q[2] * v[1]), 2 * (q[2] * v[0] - q[0] * v[2]), 2 * (q[0] * v[1] - q[1] * v[0])};
    const double r[3] = {v[0] + q[3] * t[0] + q[1] * t[2] - q[2] * t[1], v[1] + q[3] * t[1] + q[2] * t[0] - q[0] * t[2],
                         v[2] + q[3] * t[2] + q[0] * t[1] - q[1] * t[0]};
    memcpy(o, r, sizeof r);
}
// The part of a turn that is about the vertical, -pi to pi, and what is left of it.
static inline double slam_heading(const double q[4], double *tilt) {
    double yaw = 2 * atan2(q[1], q[3]);
    if (yaw > M_PI) yaw -= 2 * M_PI;
    if (yaw < -M_PI) yaw += 2 * M_PI;
    if (tilt) *tilt = 2 * asin(fmin(1, sqrt(q[0] * q[0] + q[2] * q[2])));
    return yaw;
}
// With each result: radians between the tracker's up (+Z) and gravity; 0 for the first two seconds.
static inline double slam_up_off(struct SlamUp *u, const double q[4], uint64_t ns) {
    double felt[3];
    if (!u->samples) return 0;
    for (int i = 0; i < 3; ++i) {felt[i] = u->sum[i] / u->samples; u->sum[i] = 0;}
    u->samples = 0;
    slam_quat_turn(q, felt, felt);
    const double dt = u->ns && ns > u->ns ? fmin(0.2, (double)(ns - u->ns) * 1e-9) : 0;
    u->ns = ns;
    u->seconds += dt;
    const double share = dt / fmin(3, fmax(dt, u->seconds) + 1e-9);
    for (int i = 0; i < 3; ++i) u->up[i] += (felt[i] - u->up[i]) * fmin(1, share);
    return u->seconds < 2 ? 0 : atan2(hypot(u->up[0], u->up[1]), u->up[2]);
}
// position, orientation (x y z w) and velocity from the tracker; ours: the kernel's orientation of the head at the same moment. 1: out is
// good. 0: not joined yet, or this result cannot be. -1: it has been wrong for half a second; start the tracker over (slam_align_restart).
static inline int slam_align(struct SlamAlign *a, const struct AxrpuckCalibration *glasses, const double position[3], const double orientation[4], const double velocity[3], const double ours[4],
                             double off, struct SlamPlace *out) {
    static const double upright[4] = {-M_SQRT1_2, 0, 0, M_SQRT1_2};                             // Z up to Y up
    const double *const m = glasses->mount, unmount[4] = {-m[0], -m[1], -m[2], m[3]};           // head axes to IMU axes
    const double *const arm = glasses->arm;                                                     // IMU to the head's middle, IMU axes
    double p[3], v[3], q[4], head[4], reach[3], apart[4], tilt, speed = 0;
    for (int i = 0; i < 3; ++i) if (!isfinite(position[i]) || !isfinite(velocity[i])) return ++a->odd >= 15 ? -1 : 0;
    for (int i = 0; i < 4; ++i) if (!isfinite(orientation[i])) return ++a->odd >= 15 ? -1 : 0;
    slam_quat_turn(upright, position, p);
    slam_quat_turn(upright, velocity, v);
    slam_quat_mul(upright, orientation, q);
    if (a->joined) {
        slam_quat_turn(a->turn, p, p);
        slam_quat_turn(a->turn, v, v);
        slam_quat_mul(a->turn, q, q);
        for (int i = 0; i < 3; ++i) p[i] += a->shift[i];
    }
    slam_quat_mul(q, unmount, head);
    const double back[4] = {-ours[0], -ours[1], -ours[2], ours[3]}, forth[4] = {-head[0], -head[1], -head[2], head[3]};
    slam_quat_mul(head, back, apart);
    slam_heading(apart, &tilt);
    for (int i = 0; i < 3; ++i) speed += v[i] * v[i];
    // Both feel the same gravity: more than 8 degrees between their verticals, or from what the accelerometer says (off: slam_up_off), or a head at 6 m/s,
    // is a tracker that lost its way.
    if (tilt > 0.14 || !(off < 0.14) || speed > 36) return ++a->odd >= 15 ? -1 : 0;
    a->odd = 0;
    if (!a->joined) {
        slam_quat_mul(ours, forth, apart);
        const double half = slam_heading(apart, NULL) / 2;
        const double turn[4] = {0, sin(half), 0, cos(half)};
        memcpy(a->turn, turn, sizeof turn);
        slam_quat_turn(turn, p, p);
        slam_quat_turn(turn, v, v);
        slam_quat_mul(turn, q, q);
        slam_quat_mul(q, unmount, head);
        slam_quat_turn(q, arm, reach);
        for (int i = 0; i < 3; ++i) {a->shift[i] = a->head[i] - p[i] - reach[i]; p[i] += a->shift[i];}
        a->joined = 1;
        a->count = 0;
    }
    slam_quat_turn(q, arm, reach);
    for (int i = 0; i < 3; ++i) {out->p[i] = p[i]; out->v[i] = v[i]; a->head[i] = p[i] + reach[i];}
    slam_quat_mul(head, back, apart);
    out->yaw = slam_heading(apart, NULL);
    // What is left without the heading, as a small turn about the world's axes. Its first two seconds the tracker is still finding out.
    const double c = cos(out->yaw / 2), s = sin(out->yaw / 2), level[4] = {0, -s, 0, c};
    double lean[4];
    slam_quat_mul(apart, level, lean);
    const double sign = lean[3] < 0 ? -2 : 2;
    out->lean[0] = sign * lean[0];
    out->lean[1] = sign * lean[2];
    out->upright = ++a->count > 60;
    return 1;
}
static inline void slam_align_restart(struct SlamAlign *a) {a->joined = 0; a->odd = 0;}

// While nobody wears the glasses the tracker drifts, by metres in half an hour on a table (2026-12-25), and the windows were out of sight
// when they were put on again. So the way goes on from where they were taken off.
struct SlamRest {
    double place[2][3], rest[3];    // the head's middle one and two seconds ago; where the glasses were taken off
    uint64_t looked, off;           // off: since when nobody wears them, 0: somebody does
    double held[3];                 // where the picture is kept meanwhile (the place of a result)
    int holds;
};
#define SLAM_REST_NS 10000000000ull  // off for a moment only: nothing changes
#define SLAM_SLEEP_NS 30000000000ull // off for so long: the tracker stops (slamfeed.c)
static inline void slam_rest_place(struct SlamRest *r, const double head[3], uint64_t ns) {
    if (r->off || ns - r->looked < 1000000000) return;
    r->looked = ns;
    memcpy(r->place[1], r->place[0], sizeof r->place[1]);
    memcpy(r->place[0], head, sizeof r->place[0]);
}
static inline void slam_rest_off(struct SlamRest *r, uint64_t ns) {
    if (r->off) return;
    r->off = ns;
    r->holds = 0;
    memcpy(r->rest, r->place[1], sizeof r->rest);   // before the hands took them away
}
// With each good result: while nobody wears them the glasses stay at one place, and the windows with them. 1: held.
static inline int slam_rest_hold(struct SlamRest *r, struct SlamPlace *at, uint64_t ns) {
    if (!r->off || ns - r->off <= SLAM_REST_NS) return 0;
    if (!r->holds) memcpy(r->held, at->p, sizeof r->held);
    r->holds = 1;
    memcpy(at->p, r->held, sizeof at->p);
    memset(at->v, 0, sizeof at->v);
    return 1;
}
// 1: start the tracker over from there. A moment without the glasses changes nothing.
static inline int slam_rest_on(struct SlamRest *r, struct SlamAlign *a, uint64_t ns) {
    const int away = r->off && ns - r->off > SLAM_REST_NS;
    r->off = 0;
    r->holds = 0;
    if (!away) return 0;
    memcpy(a->head, r->rest, sizeof a->head);
    memcpy(r->place[0], r->rest, sizeof r->rest);
    memcpy(r->place[1], r->rest, sizeof r->rest);
    r->looked = ns;
    slam_align_restart(a);
    return 1;
}
