// The tracking cameras' lens as the factory's file has it, and as our trackers want it.
// distortion_fisheye_spline3: radius = angle * (1 + s(angle)), s a cubic between 0, 30, 60 and 90 degrees with s and its slope (a 30 degree
// step as the unit) given at each: k0, k1 at 30, k2, k3 at 60, k4, k5 at 90; both are 0 at 0. (Read from what the puck's Android does with
// it, 2026-12-27. The file's max_valid_undistorted_radius and max_valid_distorted_radius are a point of this curve, within 0.005 pixels.)
#pragma once
#include <cmath>

inline double lens_spline(const double k[6], double angle) {
    const double step = M_PI / 6;
    const int part = angle < step ? 0 : angle < 2 * step ? 1 : 2;
    const double u = angle / step - part, a = part ? k[2 * part - 2] : 0, m = part ? k[2 * part - 1] : 0, b = k[2 * part], n = k[2 * part + 1];
    return angle * (1 + a + u * (m + u * (3 * (b - a) - 2 * m - n + u * (2 * (a - b) + m + n))));
}
// Kannala-Brandt.
inline double lens_radius(const double k[4], double angle) {
    const double s = angle * angle;
    return angle * (1 + s * (k[0] + s * (k[1] + s * (k[2] + s * k[3]))));
}
// The four terms closest to the spline up to 83 degrees off the middle, where these cameras' pictures end: 0.12 pixels at most, 0.03 within 60.
inline void lens_fit(const double spline[6], double k[4]) {
    enum {kPoints = 400};
    const double most = 1.45;
    double a[4][5] = {};
    for (int i = 1; i <= kPoints; ++i) {        // in angle / most, or the powers would lie far apart
        const double x = double(i) / kPoints, angle = x * most, y = lens_spline(spline, angle) - angle;
        double row[4];
        for (int c = 0; c < 4; ++c) row[c] = std::pow(x, 3 + 2 * c);
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) a[r][c] += row[r] * row[c];
            a[r][4] += row[r] * y;
        }
    }
    for (int i = 0; i < 4; ++i) {               // positive definite: no pivots needed
        for (int r = i + 1; r < 4; ++r) {
            const double f = a[r][i] / a[i][i];
            for (int c = i; c < 5; ++c) a[r][c] -= f * a[i][c];
        }
    }
    for (int i = 3; i >= 0; --i) {
        for (int c = i + 1; c < 4; ++c) a[i][4] -= a[i][c] * a[c][4];
        a[i][4] /= a[i][i];
    }
    for (int i = 0; i < 4; ++i) k[i] = a[i][4] / std::pow(most, 3 + 2 * i);
}
