// The factory's file about these glasses (an OpenPX DeviceProfile as protobuf text), and where its values wait for the trackers.
#include "calibration.h"
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <vector>
#include "lens.h"

namespace {
const AxrpuckCalibration kBuiltIn = AXRPUCK_CALIBRATION_DEFAULT;
std::mutex gLock;
std::condition_variable gKnown;
AxrpuckCalibration gIs;
int gState;     // 0: not known yet, 1: the glasses' own, 2: built in

// Protobuf's text: `name: value` and `name { ... }`. The displays' tables (luts) are most of the file and are stepped over.
struct Node {
    std::string name, value;
    std::vector<Node> in;
    const Node *find(const char *path) const {      // the first one, "a.b.c"
        const char *const dot = strchr(path, '.');
        const std::string first(path, dot ? size_t(dot - path) : strlen(path));
        for (const Node &n : in) if (n.name == first) return dot ? n.find(dot + 1) : &n;
        return nullptr;
    }
    bool is(const char *path, const char *wanted) const {const Node *n = find(path); return n && n->value == wanted;}
};
struct Text {
    const char *p, *const end;
    unsigned nodes = 0;
    void space() {
        while (p < end && (isspace((unsigned char)*p) || *p == ',' || *p == ';' || *p == '#')) {
            if (*p == '#') while (p < end && *p != '\n') ++p;
            else ++p;
        }
    }
    static bool word(char c) {return isalnum((unsigned char)c) || c == '_' || c == '.' || c == '-' || c == '+';}
    bool skip() {       // to the brace that ends this message
        for (int depth = 1; p < end; ++p) {
            if (*p == '"') {for (++p; p < end && *p != '"'; ++p) if (*p == '\\') ++p;}
            else if (*p == '{') ++depth;
            else if (*p == '}' && !--depth) {++p; return true;}
        }
        return false;
    }
    bool message(Node &into, int depth) {
        for (;;) {
            space();
            if (p >= end) return depth == 0;
            if (*p == '}') {++p; return depth > 0;}
            Node n;
            while (p < end && word(*p)) n.name += *p++;
            if (n.name.empty() || ++nodes > 20000) return false;
            space();
            const bool scalar = p < end && *p == ':';
            if (scalar) {++p; space();}
            if (p >= end) return false;
            if (*p == '{') {
                ++p;
                if (n.name == "luts") {if (!skip()) return false; continue;}
                if (depth >= 16 || !message(n, depth + 1)) return false;
            } else if (!scalar) return false;
            else if (*p == '"') {
                for (++p; p < end && *p != '"'; ++p) {if (*p == '\\' && p + 1 < end) ++p; n.value += *p;}
                if (p++ >= end) return false;
            } else {
                while (p < end && word(*p)) n.value += *p++;
                if (n.value.empty()) return false;
            }
            into.in.push_back(std::move(n));
        }
    }
};
// Reads numbers and remembers the first one that is not there. Zero is written out in these files.
struct Numbers {
    std::string &why;
    bool good = true;
    double at(const Node *n, const char *path) {
        const Node *const v = n ? n->find(path) : nullptr;
        char *rest = nullptr;
        const double d = v && !v->value.empty() ? strtod(v->value.c_str(), &rest) : 0;
        if (rest && !*rest && std::isfinite(d)) return d;
        if (good) why = std::string("no ") + path;
        good = false;
        return 0;
    }
    void three(const Node *n, const char *path, double out[3]) {
        const Node *const v = n ? n->find(path) : nullptr;
        const char *const names[] = {"x", "y", "z"};
        for (int i = 0; i < 3; ++i) out[i] = at(v, names[i]);
        if (!v) why = std::string("no ") + path;
    }
    void turn(const Node *n, const char *path, double out[4], double sign) {        // sign -1: JPL's to Hamilton's
        three(n, path, out);
        for (int i = 0; i < 3; ++i) out[i] *= sign;
        out[3] = at(n ? n->find(path) : nullptr, "w");
    }
};
const Node *named(const Node &all, const char *list, const char *path, const char *wanted) {
    for (const Node &n : all.in) if (n.name == list && n.is(path, wanted)) return &n;
    return nullptr;
}
bool lensOf(const Node &all, const char *name, AxrpuckLens &out, Numbers &numbers) {
    const Node *const camera = named(all, "cameras", "camera_id", name), *place = nullptr;
    for (const Node &n : all.in) if (n.name == "camera_extrinsics" && n.is("frame_id", "IMU_0") && n.is("camera_id", name)) place = n.find("frame_t_camera");
    if (!camera || !place) {numbers.why = std::string("no camera ") + name; return numbers.good = false;}
    out.fx = numbers.at(camera, "calibrated_focal_length.x");
    out.fy = numbers.at(camera, "calibrated_focal_length.y");
    out.cx = numbers.at(camera, "calibrated_principal_point.x") + out.fx * numbers.at(camera, "distortion_offset.x");
    out.cy = numbers.at(camera, "calibrated_principal_point.y") + out.fy * numbers.at(camera, "distortion_offset.y");
    if (const Node *const kb = camera->find("distortion_kannala_brandt_fisheye")) {
        const char *const names[] = {"k1", "k2", "k3", "k4"};
        for (int i = 0; i < 4; ++i) out.k[i] = numbers.at(kb, names[i]);
    } else {
        const Node *const spline = camera->find("distortion_fisheye_spline3");
        const char *const names[] = {"k0", "k1", "k2", "k3", "k4", "k5"};
        double k[6];
        for (int i = 0; i < 6; ++i) k[i] = numbers.at(spline, names[i]);
        if (!numbers.good) {numbers.why = std::string("no lens I know for ") + name; return false;}
        lens_fit(k, out.k);
    }
    numbers.three(place, "p", out.p);
    numbers.turn(place, "q", out.q, -1);
    return numbers.good;
}
}  // namespace

bool calibrationFrom(const char *text, size_t size, AxrpuckCalibration &out, std::string &why) {
    Node all;
    Text reader{text, text + size};
    if (!reader.message(all, 0)) {why = "not protobuf text"; return false;}
    Numbers numbers{why};
    AxrpuckCalibration c = {};
    c.magic = AXRPUCK_CALIBRATION_MAGIC;
    c.bytes = sizeof c;
    if (!lensOf(all, "trackingC", c.tracking[0], numbers) || !lensOf(all, "trackingD", c.tracking[1], numbers) || !lensOf(all, "rgb-left", c.color, numbers)) return false;
    // The main motion sensor. Its misalignment is left out, as before: a tenth of a degree, which the head tracker's biases take up.
    const Node *const entry = named(all, "imus", "key", "100"), *const imu = entry ? entry->find("value") : nullptr;
    numbers.three(imu, "gyro_scale", c.gyroScale);
    numbers.three(imu, "default_gyro_bias", c.gyroBias);
    numbers.three(imu, "accel_scale", c.accelScale);
    numbers.three(imu, "default_accel_bias", c.accelBias);
    const Node *middle = nullptr;
    for (const Node &n : all.in) if (n.name == "sensor_extrinsics" && n.is("sensor_a_id.frame_id", "IMU_0") && n.is("sensor_b_id.sensor_id", "THIRD_EYE")) middle = n.find("a_t_b");
    numbers.three(middle, "p", c.arm);
    numbers.turn(middle, "q", c.mount, 1);          // JPL's is the inverse of Hamilton's, and that is wanted here
    const Node *const display = all.find("display_profile_v2");
    const char *const eyes[] = {"left_display_profile", "right_display_profile"}, *const sides[] = {"left_radians", "right_radians", "top_radians", "bottom_radians"};
    for (int e = 0; e < 2; ++e) {
        const Node *const eye = display ? display->find(eyes[e]) : nullptr, *const fov = eye ? eye->find("verified_fov") : nullptr;
        for (int i = 0; i < 4; ++i) c.fov[e][i] = float(numbers.at(fov, sides[i]));
    }
    c.ipd = float(numbers.at(display, "ipd_adjustment.ipd_mm") * 1e-3);
    if (!numbers.good) return false;
    // The pair with the built-in values: the right camera as measured, not as built (AxrpuckCalibration.h).
    static const double asBuilt[4] = {-0.99630192, -0.00649759, -0.08538699, 0.00702266};
    bool known = std::fabs(c.tracking[1].fx - kBuiltIn.tracking[1].fx) < 1e-3;
    for (int i = 0; i < 4; ++i) known = known && std::fabs(c.tracking[1].q[i] - asBuilt[i]) < 1e-6;
    if (known) memcpy(c.tracking[1].q, kBuiltIn.tracking[1].q, sizeof c.tracking[1].q);
    if (!axrpuck_calibration_good(&c)) {why = "values out of range"; return false;}
    out = c;
    return true;
}

void calibrationIs(const AxrpuckCalibration *c) {
    std::lock_guard<std::mutex> hold(gLock);
    if (gState) return;
    gIs = c ? *c : kBuiltIn;
    gState = c ? 1 : 2;
    gKnown.notify_all();
}
int calibrationGet(AxrpuckCalibration *out, int seconds) {
    std::unique_lock<std::mutex> hold(gLock);
    const bool known = gKnown.wait_for(hold, std::chrono::seconds(seconds), [] {return gState != 0;});
    *out = known ? gIs : kBuiltIn;
    return gState == 1;
}
