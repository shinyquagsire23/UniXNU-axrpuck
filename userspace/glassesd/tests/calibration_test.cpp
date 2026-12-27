// calibration_test [FILE]: a made-up pair of glasses, and broken files; FILE: a whole one from a real pair, whose values are printed
// beside the built-in ones.
#include "../calibration.h"
#include "../lens.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <thread>
#define CHECK(x) do {if (!(x)) {printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); exit(1);}} while (0)

static std::string vec(const char *name, double x, double y, double z) {
    char s[200];
    snprintf(s, sizeof s, "%s { x: %.17g y: %.17g z: %.17g }\n", name, x, y, z);
    return s;
}
static std::string camera(const char *name, double f, double cx, double cy, const char *lens) {
    char s[900];
    snprintf(s, sizeof s, "cameras {\n  camera_id: \"%s\"\n  camera_direction: REAR_FACING\n  calibrated_focal_length {\n    x: %g\n    y: %g\n  }\n  calibrated_principal_point { x: %g y: %g }\n"
             "  stream_groups { streams { format: PRIVATE } }\n  %s\n  distortion_offset { x: 0.001 y: -0.002 }\n}\n", name, f, f + 1, cx, cy, lens);
    return s;
}
static std::string place(const char *name, double x) {
    return "camera_extrinsics {\n frame_id: IMU_0\n camera_id: \"" + std::string(name) + "\"\n frame_t_camera {" + vec("p", x, 0.003, -0.002) + " q { w: 0 x: 1 y: 0 z: 0 } }\n}\n";
}
static std::string file(const char *scale = "gyro_scale") {
    const std::string spline = "distortion_fisheye_spline3 { k0: 0.001 k1: 0.0005 k2: 1.5e-3 k3: -0.001 k4: -0.036 k5: -0.11 }";
    std::string s = camera("trackingC", 240, 322, 255, spline.c_str()) + camera("trackingD", 236, 318, 258, spline.c_str()) +
        camera("rgb-left", 955, 1005, 760, "distortion_kannala_brandt_fisheye { k1: 0.35 k2: -0.32 k3: 1.1 k4: -0.8 }");
    s += "imus { key: 1 value { gyro_scale { x: 9 y: 9 z: 9 } } }\nimus {\n key: 100\n value {\n" + vec(scale, 1.001, 0.999, 1.002) + vec("default_gyro_bias", 0.001, -0.002, 0) +
        vec("accel_scale", 0.998, 1, 1.003) + vec("default_accel_bias", 0.02, -0.03, 0.04) + "}\n}\n" + place("trackingC", -0.008) + place("trackingD", 0.128) + place("rgb-left", 0.06);
    s += "sensor_extrinsics { sensor_a_id { frame_id: IMU_0 } sensor_b_id { sensor_id: \"1\" } a_t_b { p { x: 9 } } }\n";
    s += "sensor_extrinsics { sensor_a_id { frame_id: IMU_0 } sensor_b_id { sensor_id: \"THIRD_EYE\" } a_t_b { " + vec("p", 0.06, -0.018, 0.033) + " q { w: 0.8 x: -0.6 y: 0 z: 0 } } }\n";
    const std::string luts = "luts { green_fov { left_radians: 9 } cells { u: -960 name: \"a } b\" } }\n";
    s += "display_profile_v2 {\n left_display_profile { " + luts + " verified_fov { left_radians: 0.51 right_radians: 0.52 top_radians: 0.31 bottom_radians: 0.32 } }\n"
         " right_display_profile { " + luts + " verified_fov { left_radians: 0.53 right_radians: 0.5 top_radians: 0.33 bottom_radians: 0.3 } }\n ipd_adjustment { ipd_mm: 63.5 }\n}\n";
    return s;
}
static void lens() {
    const double k[6] = {0.002, 0.001, 0.003, -0.002, -0.03, -0.1};
    const double step = M_PI / 6;
    CHECK(lens_spline(k, 0) == 0 && std::fabs(lens_spline(k, step) - step * 1.002) < 1e-14 && std::fabs(lens_spline(k, 2 * step) - 2 * step * 1.003) < 1e-14);
    CHECK(std::fabs(lens_spline(k, 3 * step) - 3 * step * 0.97) < 1e-14);
    for (int i = 1; i <= 2; ++i) {      // smooth where the parts meet, with the slope the file gives
        const double at = i * step, d = 1e-6, before = (lens_spline(k, at) - lens_spline(k, at - d)) / d, after = (lens_spline(k, at + d) - lens_spline(k, at)) / d;
        CHECK(std::fabs(before - after) < 1e-5 && std::fabs(after - (1 + k[2 * i - 2] + at * k[2 * i - 1] / step)) < 1e-5);
    }
    double four[4], again[4], six[6];
    lens_fit(k, four);
    for (double a = 0; a < 1.45; a += 0.01) CHECK(std::fabs(lens_radius(four, a) - lens_spline(k, a)) * 238 < (a < M_PI / 3 ? 0.05 : 0.2));
    // A lens the four terms can be exactly comes back: none at all.
    memset(six, 0, sizeof six);
    lens_fit(six, again);
    for (double v : again) CHECK(std::fabs(v) < 1e-12);
}
int main(int argc, char **argv) {
    static const AxrpuckCalibration builtIn = AXRPUCK_CALIBRATION_DEFAULT;
    CHECK(axrpuck_calibration_good(&builtIn));
    lens();
    const std::string good = file();
    AxrpuckCalibration c;
    std::string why;
    if (!calibrationFrom(good.data(), good.size(), c, why)) {printf("refused: %s\n", why.c_str()); return 1;}
    CHECK(c.tracking[0].fx == 240 && c.tracking[0].fy == 241 && std::fabs(c.tracking[0].cx - 322.24) < 1e-9 && std::fabs(c.tracking[1].cy - (258 - 0.474)) < 1e-9);
    CHECK(c.tracking[0].q[0] == -1 && c.tracking[0].q[3] == 0 && c.tracking[1].p[0] == 0.128 && c.color.k[2] == 1.1 && std::fabs(c.color.cx - 1005.955) < 1e-9);
    CHECK(c.gyroScale[0] == 1.001 && c.gyroBias[1] == -0.002 && c.accelScale[2] == 1.003 && c.accelBias[2] == 0.04 && c.arm[0] == 0.06 && c.mount[0] == -0.6 && c.mount[3] == 0.8);
    CHECK(c.fov[0][0] == 0.51f && c.fov[1][3] == 0.3f && std::fabs(c.ipd - 0.0635f) < 1e-7f);
    AxrpuckCalibration none = builtIn;
    // Cut off anywhere it is refused, and the last values stay. (The end of the last line may go.)
    for (size_t n = 0; n + 2 < good.size(); n += 7) CHECK(!calibrationFrom(good.data(), n, none, why) && !memcmp(&none, &builtIn, sizeof none));
    const std::string other = file("gyro_scales");
    CHECK(!calibrationFrom(other.data(), other.size(), none, why) && why.find("gyro_scale") != why.npos);
    for (const char *swap : {"x: 240", "k4: -0.036", "ipd_mm: 63.5", "w: 0.8", "x: 0.128"}) for (const char *to : {"nan", "1e9", "\"\"", "{"}) {
        std::string bad = good;
        const size_t at = bad.find(swap), value = bad.find(' ', at) + 1;
        bad.replace(value, strlen(swap) - (value - at), to);
        CHECK(!calibrationFrom(bad.data(), bad.size(), none, why));
    }
    std::string deep(100000, 'a');
    for (size_t i = 1; i < deep.size(); i += 2) deep[i] = '{';
    CHECK(!calibrationFrom(deep.data(), deep.size(), none, why));
    // Who waits gets the built-in values when nothing comes, and the glasses' own once they are there.
    AxrpuckCalibration got;
    CHECK(!calibrationGet(&got, 0) && !memcmp(&got, &builtIn, sizeof got));
    std::thread late([&] {std::this_thread::sleep_for(std::chrono::milliseconds(100)); calibrationIs(&c);});
    CHECK(calibrationGet(&got, 10) == 1 && !memcmp(&got, &c, sizeof got));
    late.join();
    calibrationIs(nullptr);
    CHECK(calibrationGet(&got, 0) == 1);
    printf("PASS: the factory's file, its lens, broken files, waiting\n");
    if (argc < 2) return 0;
    std::ifstream in(argv[1], std::ios::binary);
    const std::string whole((std::istreambuf_iterator<char>(in)), {});
    if (!calibrationFrom(whole.data(), whole.size(), c, why)) {printf("%s: refused: %s\n", argv[1], why.c_str()); return 1;}
    const double *const a = reinterpret_cast<const double *>(&c) + 1, *const b = reinterpret_cast<const double *>(&builtIn) + 1;
    const size_t doubles = (offsetof(AxrpuckCalibration, fov) - 8) / 8;
    double most = 0;
    for (size_t i = 0; i < doubles; ++i) if (std::fabs(a[i] - b[i]) > 1e-5) {printf("  value %zu: %.8f, built in %.8f\n", i, a[i], b[i]); most = fmax(most, std::fabs(a[i] - b[i]));}
    for (int e = 0; e < 2; ++e) for (int i = 0; i < 4; ++i) if (c.fov[e][i] != builtIn.fov[e][i]) printf("  fov %d %d: %.7f, built in %.7f\n", e, i, double(c.fov[e][i]), double(builtIn.fov[e][i]));
    printf("%s: read, %zu bytes, ipd %.6f; largest difference to the built-in values %.6f\n", argv[1], whole.size(), double(c.ipd), most);
    return 0;
}
