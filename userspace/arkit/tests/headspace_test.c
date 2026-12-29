// The head at any moment an app asks for: from a head that nods, turns and walks as heads do, sampled as glassesd does.
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include "../headspace.h"

enum : uint64_t {MS = 1000000, START = 5000000000000};
static struct HeadSample truth(uint64_t ns) {
    const double t = (double)(ns - START) * 1e-9, yaw = 0.6 * sin(t * 2.5), nod = 0.3 * sin(t * 4), a = yaw / 2, b = nod / 2;
    return (struct HeadSample){.ns = ns, .q = {(float)(cos(a) * sin(b)), (float)(sin(a) * cos(b)), (float)(-sin(a) * sin(b)), (float)(cos(a) * cos(b))},
        .p = {(float)(0.2 * sin(t * 2)), (float)(0.03 * sin(t * 6)), (float)(-0.1 * t)}, .speed = {(float)(0.4 * cos(t * 2)), (float)(0.18 * cos(t * 6)), -0.1f}};
}
static double apart(const float a[4], const float b[4]) {       // degrees
    double dot = 0, la = 0, lb = 0;
    for (int i = 0; i < 4; ++i) {dot += (double)a[i] * b[i]; la += (double)a[i] * a[i]; lb += (double)b[i] * b[i];}
    dot = fabs(dot) / sqrt(la * lb);
    return dot >= 1 ? 0 : 2 * acos(dot) * 57.29578;
}
static double away(const float a[3], const float b[3]) {return sqrt(pow(a[0] - b[0], 2) + pow(a[1] - b[1], 2) + pow(a[2] - b[2], 2));}

static struct HeadSpace space;
static _Atomic bool done;
static void *writer(void *unused) {     // every sample's parts agree with each other, so that a torn one shows
    (void)unused;
    for (uint64_t n = 1; n <= 3000000; ++n) {
        const float v = (float)(n % 1000);
        headspace_write(&space, &(struct HeadSample){.ns = n, .q = {v, v, v, v}, .p = {v, v, v}, .speed = {v, v, v}});
    }
    done = true;
    return NULL;
}
int main(void) {
    struct HeadSample h;
    struct HeadAnswer a;
    assert(!headspace_at(&space, START, START, &h));
    head_answer(&space, 1, START, true, &a);
    assert(a.status == HEAD_UNKNOWN && a.seconds == 1);
    head_answer(NULL, 1, START, true, &a);
    assert(a.status == HEAD_UNKNOWN);

    uint64_t now = START;
    double turned[2] = {0, 0}, moved[2] = {0, 0};
    for (int i = 0; i < 5000; ++i) {
        now += 1800000 + (uint64_t)(rand() % 500000);
        const struct HeadSample s = truth(now);
        headspace_write(&space, &s);
        if (i < 600) continue;
        for (int later = 0; later < 2; ++later) {
            const uint64_t ask = later ? now + (uint64_t)(rand() % 35) * MS : now - (uint64_t)(rand() % 900) * MS;
            const struct HeadSample want = truth(ask);
            assert(headspace_at(&space, ask, now + MS, &h) && h.ns == ask);
            turned[later] = fmax(turned[later], apart(h.q, want.q));
            moved[later] = fmax(moved[later], away(h.p, want.p));
        }
    }
    printf("headspace: past off by %.3f degrees, %.2f mm; up to 35 ms ahead by %.2f degrees, %.1f mm\n", turned[0], moved[0] * 1e3, turned[1], moved[1] * 1e3);
    assert(turned[0] < 0.06 && moved[0] < 1e-4 && turned[1] < 0.6 && moved[1] < 2e-3);

    // Far ahead: as far as a tenth of a second goes. Too long ago, and without news from the glasses: nobody knows.
    struct HeadSample far, near;
    assert(headspace_at(&space, now + 5000 * MS, now, &far) && headspace_at(&space, now + 100 * MS, now, &near));
    assert(apart(far.q, near.q) < 0.03 && away(far.p, near.p) < 1e-6);
    assert(!headspace_at(&space, now - 2000 * MS, now, &h) && !headspace_at(&space, now, now + 300 * MS, &h));

    // The matrix: its columns are where the head's axes point, and the time comes back to the bit.
    const double seconds = (double)now * 1e-9 + 0.0123456789;
    head_answer(&space, seconds, now, true, &a);
    assert(a.status == HEAD_TRACKED && a.session && !memcmp(&a.seconds, &seconds, 8));
    assert(headspace_at(&space, (uint64_t)(seconds * 1e9), now, &h));
    const float x = h.q[0], y = h.q[1], z = h.q[2], w = h.q[3], ahead[3] = {-2 * (x * z + w * y), -2 * (y * z - w * x), -(1 - 2 * (x * x + y * y))};
    for (int i = 0; i < 3; ++i) assert(fabsf(-a.worldFromDevice[8 + i] - ahead[i]) < 1e-5f && a.worldFromDevice[12 + i] == h.p[i]);
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
        float dot = 0;
        for (int k = 0; k < 3; ++k) dot += a.worldFromDevice[4 * i + k] * a.worldFromDevice[4 * j + k];
        assert(fabsf(dot - (i == j)) < 1e-4f);
    }
    assert(a.worldFromDevice[15] == 1 && a.deviceFromNeck[0] == 1 && a.deviceFromNeck[15] == 1);
    head_answer(&space, seconds, now, false, &a);
    assert(a.status == HEAD_UNKNOWN && a.seconds == seconds && a.worldFromDevice[12] == 0);
    const double odd[] = {0, -1, NAN, INFINITY, 1e300};
    for (int i = 0; i < 5; ++i) {head_answer(&space, odd[i], now, true, &a); assert(a.status == HEAD_UNKNOWN);}

    // A quarter turn to the left, ARKit's way: ahead is -X then.
    memset(&space, 0, sizeof space);
    headspace_write(&space, &(struct HeadSample){.ns = START, .q = {0, 0.70710678f, 0, 0.70710678f}});
    head_answer(&space, START * 1e-9, START, true, &a);
    assert(a.status == HEAD_TRACKED && fabsf(a.worldFromDevice[8] - 1) < 1e-5f && fabsf(a.worldFromDevice[0]) < 1e-5f);

    // The apps' spaces: written once for each change.
    axrpuck_origin_t from[AXRPUCK_ORIGINS] = {{.pid = 7, .serial = 3, .place = {1}}}, to[AXRPUCK_ORIGINS];
    assert(!axrpuck_origins_read(&space.origins, to));
    headspace_origins(&space, from);
    headspace_origins(&space, from);
    assert(space.origins.seq == 2 && axrpuck_origins_read(&space.origins, to) && !memcmp(from, to, sizeof from));

    memset(&space, 0, sizeof space);
    pthread_t thread;
    assert(!pthread_create(&thread, NULL, writer, NULL));
    uint64_t good = 0;
    while (!done) {
        const uint64_t n = atomic_load(&space.count), pick = n > 400 ? n - 1 - (uint64_t)(rand() % 400) : 0;
        if (!n || !headspace_read(&space, pick, &h)) continue;
        const float v = (float)((pick + 1) % 1000);
        assert(h.ns == pick + 1 && h.q[0] == v && h.q[3] == v && h.p[2] == v && h.speed[2] == v);
        ++good;
    }
    pthread_join(thread, NULL);
    assert(good > 1000);
    puts("headspace: ok");
}
