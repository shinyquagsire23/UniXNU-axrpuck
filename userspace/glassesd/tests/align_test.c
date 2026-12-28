// Host test of slamalign.h with the kernel's own AxrpuckHeadPlace.h after it: a head moving in our world, the tracker's view of it made from the truth.
#include <stdio.h>
#include <stdlib.h>
#include "../slamalign.h"
#include "../../../package/AxrpuckHeadPlace.h"
#define CHECK(x) do {if (!(x)) {printf("FAIL: line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
static const struct AxrpuckCalibration kGlasses = AXRPUCK_CALIBRATION_DEFAULT;
static const double kMount[4] = {-0.0742642, 0.0417183, -0.0093446, 0.9963218}, kArm[3] = {0.05969035, -0.01804555, 0.03354879};
static void axis(int i, double angle, double q[4]) {q[0] = q[1] = q[2] = 0; q[i] = sin(angle / 2); q[3] = cos(angle / 2);}
static void truth(double t, double p[3], double q[4]) {                 // the head's middle, in our world
    double a[4], b[4]; const double m[3] = {0.5 * sin(0.7 * t), 0.1 * sin(1.3 * t), 0.4 * (cos(0.9 * t) - 1)}; memcpy(p, m, sizeof m);
    axis(1, 0.8 * sin(0.5 * t), a); axis(0, 0.3 * sin(0.8 * t), b); slam_quat_mul(a, b, q);
}
static void imu(double t, double p[3], double q[4]) {                   // the IMU there: the head's axes times the mount, back along the arm
    double h[4], r[3]; truth(t, p, h); slam_quat_mul(h, kMount, q); slam_quat_turn(q, kArm, r); for (int i = 0; i < 3; ++i) p[i] -= r[i];
}
// What the tracker says: its world is ours turned by `yaw`, moved, and Z up.
static void tracker(double t, double yaw, const double at[3], double p[3], double q[4], double v[3]) {
    double p1[3], q1[4], w[4], up[4], h = 1e-5; axis(1, yaw, w); axis(0, M_PI / 2, up);
    imu(t + h, p1, q1); imu(t, p, q); for (int i = 0; i < 3; ++i) v[i] = (p1[i] - p[i]) / h;
    slam_quat_turn(w, p, p); for (int i = 0; i < 3; ++i) p[i] += at[i];
    slam_quat_turn(up, p, p); slam_quat_turn(w, v, v); slam_quat_turn(up, v, v); slam_quat_mul(w, q, q); slam_quat_mul(up, q, q);
}
int main(void) {
    static const double places[2][3] = {{3, -1, 7}, {-20, 2, 0.5}};
    for (int k = 0; k < 24; ++k) {
        struct SlamAlign a; struct SlamPlace o; double p[3], q[4], v[3], tp[3], tq[4], ip[3], iq[4]; memset(&a, 0, sizeof a);
        const double yaw = k * 2 * M_PI / 24 - 3.1;
        struct AxrpuckPlace place; memset(&place, 0, sizeof place);
        for (int n = 0; n < 900; ++n) {
            const double t = n / 30.0; const uint64_t ns = 1000000000ull + (uint64_t)n * 33333333;
            if (n == 450) slam_align_restart(&a);                            // the tracker starts over with another heading and origin
            tracker(t, n < 450 ? yaw : 1 - yaw, places[n >= 450], p, q, v); truth(t, tp, tq); imu(t, ip, iq);
            double late[4], ours[4]; axis(1, -0.03, late); slam_quat_mul(late, tq, ours);   // our heading is 0.03 behind from the 10th second
            const double *mine = n < 300 ? tq : ours;
            CHECK(slam_align(&a, &kGlasses, p, q, v, mine, 0, &o) == 1);
            CHECK(fabs(o.yaw - (n >= 300 && n < 450 ? 0.03 : 0)) < 1e-6);
            if (n < 450) for (int i = 0; i < 3; ++i) CHECK(fabs(o.p[i] - ip[i]) < 1e-6 && fabs(a.head[i] - tp[i]) < 1e-6);
            struct AxrpuckPlaceResult r = {ns, {0}, {0}, 0, 1, {0}, {0}}; memcpy(r.p, o.p, sizeof r.p); memcpy(r.v, o.v, sizeof r.v);
            double at[3], speed[3], copy[4]; memcpy(copy, tq, sizeof copy); axrpuck_place_result(&place, &r); axrpuck_place_step(&place, &kGlasses, ns, 0, copy, at, speed);
            if (n > 5 && n < 450) for (int i = 0; i < 3; ++i) CHECK(fabs(at[i] - tp[i]) < 0.004);   // through the kernel's half: the head again
        }
        // Joined again where the head was: from there on the same path, turned with our heading (0.03 behind).
        double w[4], base[3], bq[4], d[3]; axis(1, -0.03, w); truth(449 / 30.0, base, bq); truth(450 / 30.0, tp, tq);
        double end[3]; truth(899 / 30.0, end, bq); for (int i = 0; i < 3; ++i) d[i] = end[i] - tp[i];
        slam_quat_turn(w, d, d); for (int i = 0; i < 3; ++i) CHECK(fabs(a.head[i] - base[i] - d[i]) < 1e-5);
        // Wrong for 15 results: start over. Not before, and a single good one forgives.
        double bad[4], lean[4]; axis(0, 0.3, lean); slam_quat_mul(q, lean, bad);
        for (int n = 0; n < 14; ++n) CHECK(slam_align(&a, &kGlasses, p, bad, v, tq, 0, &o) == 0);
        CHECK(a.odd == 14); const double fast[3] = {9, 0, 0}, none[3] = {NAN, 0, 0}; CHECK(slam_align(&a, &kGlasses, p, q, fast, tq, 0, &o) == -1); CHECK(slam_align(&a, &kGlasses, none, q, v, tq, 0, &o) == -1);
    }
    // A head whose own upright is off by 3 degrees about any level axis, whatever the heading is behind: the lean says so, and the kernel takes it back.
    for (int k = 0; k < 16; ++k) {
        const double about = k * M_PI / 8, by = 0.0524, half = by / 2;
        struct SlamAlign a; struct SlamPlace o; double p[3], q[4], v[3], tp[3], tq[4], ours[4], late[4]; memset(&a, 0, sizeof a);
        const double off[4] = {sin(half) * cos(about), 0, sin(half) * sin(about), cos(half)};
        struct AxrpuckPlace place; memset(&place, 0, sizeof place);
        axis(1, k & 1 ? 0.2 : 0, late);
        for (int n = 0; n < 200; ++n) {
            const double t = n / 30.0; tracker(t, 0.5, places[0], p, q, v); truth(t, tp, tq);
            if (n < 1) memcpy(ours, tq, sizeof ours); else {slam_quat_mul(off, tq, ours); slam_quat_mul(late, ours, ours);}
            CHECK(slam_align(&a, &kGlasses, p, q, v, ours, 0, &o) == 1); CHECK(o.upright == (n >= 60));
        }
        CHECK(fabs(hypot(o.lean[0], o.lean[1]) - by) < 1e-3 && fabs(o.yaw + (k & 1 ? 0.2 : 0)) < 2e-3);
        struct AxrpuckPlaceResult r = {.ns = 1000000000, .valid = 2}; memcpy(r.lean, o.lean, sizeof r.lean);
        axrpuck_place_result(&place, &r); CHECK(axrpuck_place_upright(&place));
        double head[4], at[3], speed[3], apart[4], tilt; memcpy(head, ours, sizeof head);
        const double back[4] = {-tq[0], -tq[1], -tq[2], tq[3]};
        for (int n = 1; n <= 100; ++n) axrpuck_place_step(&place, &kGlasses, 1000000000ull + (uint64_t)n * 1000000, 0, head, at, speed);
        slam_quat_mul(head, back, apart); slam_heading(apart, &tilt);
        CHECK(tilt < by - 0.0024 && tilt > by - 0.0028);                // 0.1 s at the most it may: 0.026 a second
        r.valid = 1; axrpuck_place_result(&place, &r); CHECK(!axrpuck_place_upright(&place));
        r.valid = 0; axrpuck_place_result(&place, &r); CHECK(!axrpuck_place_upright(&place));
    }
    // Gravity by the accelerometer against the tracker's up: a head that is shaken stays near it, a tracker that tips over does not.
    for (int k = 0; k < 2; ++k) {
        struct SlamUp up = {0}; double most = 0, last = 0;
        for (int n = 0; n < 900; ++n) {
            const double t = n / 30.0; double q[4], tip[4], world[3] = {5 * sin(9 * t), 4 * sin(7 * t), 9.80665 + 3 * sin(11 * t)}, accel[3], given[4];
            axis(1, 0.6 * sin(t), q); const double back[4] = {-q[0], -q[1], -q[2], q[3]}; slam_quat_turn(back, world, accel);
            axis(0, k ? 0.03 * t : 0, tip); slam_quat_mul(tip, q, given);
            for (int i = 0; i < 26; ++i) slam_up_sample(&up, accel);
            last = slam_up_off(&up, given, 1000000000ull + (uint64_t)n * 33333333); if (last > most) most = last;
        }
        CHECK(k ? last > 0.5 : most < 0.1);
    }
    // Taken off, a drift of metres, put on again: on from where they were two seconds before.
    struct SlamRest rest = {0}; struct SlamAlign a; memset(&a, 0, sizeof a); const uint64_t second = 1000000000ull; uint64_t ns = 5 * second;
    for (int n = 0; n < 10; ++n, ns += second) {a.head[0] = n; a.joined = 1; slam_rest_place(&rest, a.head, ns);}
    slam_rest_off(&rest, ns); CHECK(rest.rest[0] == 8);
    for (int n = 0; n < 9; ++n, ns += second) {a.head[0] = 100 + n; slam_rest_place(&rest, a.head, ns);}
    slam_rest_off(&rest, ns); CHECK(rest.rest[0] == 8);
    CHECK(!slam_rest_on(&rest, &a, ns) && a.head[0] == 108 && a.joined);          // away for a moment only
    ns += second; slam_rest_place(&rest, a.head, ns); ns += second; slam_rest_place(&rest, a.head, ns); slam_rest_off(&rest, ns);
    ns += 1800 * second; a.head[0] = 4000; slam_rest_place(&rest, a.head, ns);
    CHECK(slam_rest_on(&rest, &a, ns) && a.head[0] == 108 && !a.joined && !slam_rest_on(&rest, &a, ns));
    // Meanwhile the picture stays: from ten seconds after they were taken off until they are put on.
    struct SlamPlace at = {{1, 2, 3}, {1, 1, 1}, 0.1, {0, 0}, 0}; CHECK(!slam_rest_hold(&rest, &at, ns) && at.v[0] == 1);
    slam_rest_off(&rest, ns); CHECK(!slam_rest_hold(&rest, &at, ns + 10 * second) && !rest.holds);
    CHECK(slam_rest_hold(&rest, &at, ns + 11 * second) && at.p[1] == 2 && at.v[0] == 0 && at.yaw == 0.1);
    at.p[1] = 50; at.v[2] = 4; CHECK(slam_rest_hold(&rest, &at, ns + 60 * second) && at.p[1] == 2 && at.v[2] == 0);
    CHECK(slam_rest_on(&rest, &a, ns + 61 * second)); at.p[1] = 50; CHECK(!slam_rest_hold(&rest, &at, ns + 62 * second) && at.p[1] == 50);
    printf("PASS: joining, heading, the kernel's half, starting over, results that cannot be\n");
    return 0;
}
