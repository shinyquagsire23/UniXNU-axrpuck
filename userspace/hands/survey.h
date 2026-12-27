// Does the detector see hands the way the tracker feeds it? With `puck_survey = 1` in models/hands.conf (`build.sh survey`) this runs it four
// times a second on pictures whose hands the tracker is following, so that their places are known: each camera's feeds (meta_det.cpp feeds_for)
// alone and both cameras in one pass (which loses most hands: the tracker takes one a search). It prints how often a hand was found, how often the side of the head it is on is its
// own, and which way hands point. Counts only: no picture leaves the program. The first survey (2026-12-25) tried every place and turn; its
// result is in patches/puck-cameras.patch.
#pragma once
#include <atomic>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>
#include "backends/mediapipe/meta_det.h"
#include "common/camera_model.h"
#include "hands_shared.h"

class Survey {
    using Detector = fht::mediapipe::MetaDetector;
    struct Count {unsigned found[2], seen[2];};
    Detector detector;
    fht::CameraRig rig;
    std::vector<Detector::Feed> feeds[2];
    std::vector<uint8_t> picture[2];
    Count alone[2][2] = {}, together[2][2] = {};    // camera, feed
    unsigned points[2][8] = {}, place[2][2] = {};   // hand: in eighths of a turn, first is up; on its own side or not
    float at[2][2][2] = {};             // camera, hand: pixels
    bool there[2][2] = {};
    int way = 0, rounds = 0;
    uint64_t last = 0;
    std::atomic<bool> busy{false};
    fht::mediapipe::Image image(int camera) const {return {picture[camera].data(), HANDS_WIDTH, HANDS_HEIGHT, HANDS_WIDTH};}
    void add(Count &c, int camera, const std::vector<Detector::Found> &found) {
        for (int h = 0; h < 2; ++h) {
            if (!there[camera][h]) continue;
            bool hit = false;           // within 90 pixels: the hand's middle and the detector's are not the same point
            for (const auto &f : found) hit = hit || std::hypot(f.cx - at[camera][h][0], f.cy - at[camera][h][1]) < 90;
            c.found[h] += hit;
            ++c.seen[h];
        }
    }
    void look() {
        const auto images = std::vector{image(0), image(1)};
        const auto feed = [&](int camera) -> const auto & {return feeds[camera][size_t(way) % feeds[camera].size()];};
        for (int c = 0; c < 2; ++c) add(alone[c][size_t(way) % feeds[c].size()], c, detector.find(images[size_t(c)], feed(c), 0.6f));
        const auto found = detector.find_multi({{&images[0], feed(0)}, {&images[1], feed(1)}}, 0.6f);
        for (int c = 0; c < 2; ++c) add(together[c][size_t(way) % feeds[c].size()], c, found[size_t(c)]);
    }
    void print() const {
        for (int c = 0; c < 2; ++c) for (size_t f = 0; f < feeds[c].size(); ++f) {
            const Count &a = alone[c][f], &b = together[c][f];
            fprintf(stderr, "survey: %s camera place %d %s: alone left hand %u of %u, right %u of %u; together left %u of %u, right %u of %u\n", c ? "right" : "left",
                    feeds[c][f].slot, feeds[c][f].orient.c_str(), a.found[0], a.seen[0], a.found[1], a.seen[1], b.found[0], b.seen[0], b.found[1], b.seen[1]);
        }
        for (int h = 0; h < 2; ++h) {
            const unsigned *const p = points[h];
            fprintf(stderr, "survey: %s hand on its own side %u, not %u; points up %u, up right %u, right %u, down right %u, down %u, down left %u, left %u, up left %u\n",
                    h ? "right" : "left", place[h][0], place[h][1], p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]);
        }
    }
public:
    Survey(const std::string &model, const fht::CameraRig &cameras) : rig(cameras) {
        std::string how, error;
        const bool good = detector.load(model, 1, "onnx", 0, how, error);
        for (int c = 0; c < 2; ++c) {
            feeds[c] = Detector::feeds_for(rig.cameras[size_t(c)].name);
            if (feeds[c].size() > 2) feeds[c].resize(2);
            picture[c].resize(HANDS_WIDTH * HANDS_HEIGHT);
        }
        fprintf(stderr, "survey: %s\n", good ? "running" : error.c_str());
        if (!good) busy = true;
    }
    void add(const HandsResult &r, const uint8_t *const pictures[2]) {
        if (busy || r.ns - last < 250000000 || !(r.hand[0].tracked || r.hand[1].tracked)) return;
        for (int h = 0; h < 2; ++h) {
            const auto joint = [&](int j) {const float *const p = r.hand[h].joint[j].p; return fht::Vec3{p[0], p[1], p[2]};};
            fht::Vec3 middle{};
            for (int j : {0, 1, 7, 12, 17, 22}) middle = middle + joint(j) * (1 / 6.0f);
            for (int c = 0; c < 2; ++c) {
                const auto &camera = rig.cameras[size_t(c)];
                double u = 0, v = 0;
                there[c][h] = r.hand[h].tracked && camera.kb4.project(fht::transform(fht::inverse(camera.head_from_camera), middle), u, v) && u > 40 && v > 40 &&
                              u < HANDS_WIDTH - 40 && v < HANDS_HEIGHT - 40;
                at[c][h][0] = float(u);
                at[c][h][1] = float(v);
            }
            if (!r.hand[h].tracked) continue;
            const fht::Vec3 way = joint(12) - joint(HANDS_WRIST);       // to the middle finger's knuckle
            ++points[h][int(std::lround(std::atan2(way.x, way.y) * 4 / 3.14159265f) + 8) % 8];
            ++place[h][(middle.x > 0) != (h == 1)];
        }
        last = r.ns;
        for (int c = 0; c < 2; ++c) memcpy(picture[c].data(), pictures[c], picture[c].size());
        busy = true;
        std::thread([this] {
            look();
            ++way;
            if (++rounds % 80 == 0) print();
            busy = false;
        }).detach();
    }
};
