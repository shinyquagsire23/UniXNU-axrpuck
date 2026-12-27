// Host test of slamstill.h: a tracker gliding off with the head at rest is caught within about a second, a real head never is.
// With a file: "S gx gy gz ax ay az" and "R vx vy vz" lines of a recording; prints how often the guard would have fired.
#include <stdio.h>
#include <stdlib.h>
#include "../slamstill.h"
#define CHECK(x) do {if (!(x)) {printf("FAIL: line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
static double noise(double size) {return size * (2.0 * rand() / RAND_MAX - 1);}
static int run(int pictures, double turn, double sway, double speed) {      // the picture the guard fires at, or -1
    struct SlamStill s = {0};
    for (int p = 0; p < pictures; ++p) {
        for (int i = 0; i < 33; ++i) {
            const double t = p / 30.0 + i / 990.0;
            const double g[3] = {0.02 + noise(0.02), turn * sin(2 * t) + noise(0.02), noise(0.02)};
            const double a[3] = {noise(0.1), 9.81 + sway * sin(9 * t) + noise(0.1), noise(0.1)};
            slam_still_sample(&s, g, a);
        }
        const double v[3] = {speed, 0, 0};
        if (slam_still_runaway(&s, v)) return p;
    }
    return -1;
}
int main(int argc, char **argv) {
    if (argc > 1) {
        FILE *f = fopen(argv[1], "r"); CHECK(f);
        struct SlamStill s = {0}; char k; double x[6]; unsigned results = 0, fired = 0, steady = 0; double fastest = 0;
        while (fscanf(f, " %c", &k) == 1) {
            const int n = k == 'S' ? 6 : 3;
            for (int i = 0; i < n; ++i) CHECK(fscanf(f, "%lf", &x[i]) == 1);
            if (k == 'S') {slam_still_sample(&s, x, x + 3); continue;}
            ++results; fired += slam_still_runaway(&s, x);
            if (s.steady >= 30) {++steady; const double v = sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]); if (v > fastest) fastest = v;}
        }
        printf("%u results, %u with a steady second behind them (fastest %.3f m/s), fired %u\n", results, steady, fastest, fired);
        return fired != 0;
    }
    const int at = run(300, 0, 0, 1.2);
    CHECK(at >= 28 && at <= 33);
    CHECK(run(3000, 0, 0, 0.05) < 0);       // at rest, and the tracker knows
    CHECK(run(3000, 0.5, 0, 1.2) < 0);      // turning while it moves
    CHECK(run(3000, 0, 2.0, 1.2) < 0);      // walking
    struct SlamStill none = {0}; const double v[3] = {9, 9, 9};
    for (int i = 0; i < 100; ++i) CHECK(!slam_still_runaway(&none, v));     // no samples: no opinion
    puts("still test: ok");
}
