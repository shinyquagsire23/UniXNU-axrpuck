// hands_core.h with UmeFrame's tracker (MIT, as carried by monado-aura) and the Quest 3 models.
#include <cmath>
#include <exception>
#include <memory>
#include "backends/backend.h"
#include "../slam/slam_internal.h"
#include "../../package/AxrpuckCalibration.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "hands_core.h"
#include "survey.h"

namespace fht {std::unique_ptr<Backend> make_umetrack_backend();}
struct HandFinder {
    std::unique_ptr<fht::Backend> backend;
    std::unique_ptr<Survey> survey;
};
static_assert(int(fht::kJointCount) == HANDS_JOINTS && int(fht::Joint::ThumbTip) == HANDS_THUMB_TIP && int(fht::Joint::IndexTip) == HANDS_INDEX_TIP);

// What these glasses say about themselves, as glassesd hands it down (handfeed.c); the built-in values when it does not.
static AxrpuckCalibration calibration() {
    AxrpuckCalibration c = AXRPUCK_CALIBRATION_DEFAULT, told;
    const char *const hex = getenv("HANDS_CALIBRATION");
    if (!hex || strlen(hex) != 2 * sizeof told) return c;
    for (size_t i = 0; i < sizeof told; ++i) {
        unsigned byte = 0;
        if (sscanf(hex + 2 * i, "%2x", &byte) != 1) return c;
        reinterpret_cast<uint8_t *>(&told)[i] = uint8_t(byte);
    }
    if (!axrpuck_calibration_good(&told)) return c;
    fprintf(stderr, "hands: with the glasses' own calibration\n");
    return told;
}
// The cameras (camera to IMU), seen from the head (IMU to head: slamalign.h's unmount and arm).
static fht::CameraRig rig() {
    const AxrpuckCalibration glasses = calibration();
    const double *const arm = glasses.arm, *const mount = glasses.mount;
    const fht::Pose imuFromHead{{float(arm[0]), float(arm[1]), float(arm[2])}, {float(mount[3]), float(-mount[0]), float(-mount[1]), float(-mount[2])}};
    const SlamOptions options = slam_default_options(&glasses);
    fht::CameraRig out;
    for (int i = 0; i < 2; ++i) {
        const auto &from = options.cameras[i];
        fht::CameraCalibration c;
        c.name = i ? "aura_right" : "aura_left";
        c.width = HANDS_WIDTH;
        c.height = HANDS_HEIGHT;
        c.calibrated = true;
        c.kb4.fx = float(from.fx);
        c.kb4.fy = float(from.fy);
        c.kb4.cx = float(from.cx);
        c.kb4.cy = float(from.cy);
        for (int k = 0; k < 4; ++k) c.kb4.k[k] = float(from.kb4[k]);
        const double *const q = from.q_imu_cam, *const p = from.p_imu_cam;
        const float n = 1 / float(std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]));
        const fht::Pose imuFromCamera{{float(p[0]), float(p[1]), float(p[2])}, {float(q[3]) * n, float(q[0]) * n, float(q[1]) * n, float(q[2]) * n}};
        c.head_from_camera = fht::inverse(imuFromHead) * imuFromCamera;
        out.cameras.push_back(c);
    }
    return out;
}
HandFinder *hands_open(const std::string &models, int threads, std::string &error) try {
    fht::Config c;
    c.load(models + "/hands.conf");     // optional; what it does not set follows
    const auto set = [&](const char *key, const std::string &value) {if (!c.has(key)) c.set(key, value);};
    for (const char *key : {"models_dir", "umetrack_models", "mediapipe_models"}) set(key, models);
    set("mediapipe_meta_detector_model", models + "/det_v81_int8.onnx");
    set("umetrack_model", "meta_int8");
    set("umetrack_backbone", "onnx");
    set("umetrack_threads", std::to_string(threads));
    set("umetrack_microgestures", "0");
    set("microgesture_thumb_mm", "40");     // a thumb this near the index finger may pinch: no picture is left out then (patches/near-thumb.patch)
    set("umetrack_emm", "0");
    set("mediapipe_engine", "onnx");
    set("mediapipe_hand_finder", "auto");
    set("mediapipe_cameras", "all");
    set("mediapipe_search_cameras", "aura_left,aura_right");
    // One camera a search, in turns. With both in one pass the detector saw 13 of 69 left hands in the left camera and 28 of 125 right ones in
    // the right; alone 62 of 69 and 97 of 125 (survey.h, 2026-12-25).
    set("mediapipe_meta_detector_batch", "false");
    set("umetrack_rest_s", "0.6");      // after a find that was no hand, before looking there again: hands come up at the same spot
    auto finder = std::make_unique<HandFinder>();
    finder->backend = fht::make_umetrack_backend();
    if (c.get_int("puck_survey", 0)) finder->survey = std::make_unique<Survey>(models + "/det_v81_int8.onnx", rig());
    if (!finder->backend) error = "no tracker";
    else if (finder->backend->init(rig(), c, error)) return finder.release();
    if (error.empty()) error = "the tracker does not start";
    return nullptr;
} catch (const std::exception &e) {
    error = e.what();
    return nullptr;
}
void hands_find(HandFinder *finder, uint64_t ns, const uint8_t *left, const uint8_t *right, HandsResult &out) {
    out.ns = ns;
    out.hand[0].tracked = out.hand[1].tracked = 0;
    fht::BackendInput in;
    for (int i = 0; i < 2; ++i) in.frames.push_back({i, int64_t(ns), HANDS_WIDTH, HANDS_HEIGHT, HANDS_WIDTH, i ? right : left});
    try {
        const fht::BackendOutput found = finder->backend->process(in);
        for (int h = 0; h < 2; ++h) {
            const fht::HandState &from = found.hands[h];
            Hand &to = out.hand[h];
            to.confidence = from.confidence;
            bool good = from.tracked;
            for (int j = 0; j < HANDS_JOINTS; ++j) {
                const auto &[p, q] = from.joints[j].pose;
                to.joint[j] = {{p.x, p.y, p.z}, {q.x, q.y, q.z, q.w}, from.joints[j].radius};
                good = good && std::isfinite(p.x + p.y + p.z + q.x + q.y + q.z + q.w) && fht::length(p) < 3;
            }
            to.tracked = good;
        }
        const uint8_t *const pictures[2] = {left, right};
        if (finder->survey) finder->survey->add(out, pictures);
    } catch (const std::exception &e) {
        fprintf(stderr, "hands: %s\n", e.what());
    }
}
