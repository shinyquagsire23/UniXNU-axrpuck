// hands_core.h without a model, to test everything behind it with nobody there: a right hand in the lap that pinches for a fifth of a
// second in every five. It comes 45 seconds after the start: time to open a window first. With MENU the hand is held up before the face instead,
// open for eight seconds and turned over for eight, and pinches once in each: that is how visionOS's hand menu is used.
#include "../hands_core.h"
#include <cmath>
#ifdef KEYS                             // KEYS=1, with the head of head-sway=3: one pinch in each of its steps
                                        // KEYS=2: no pinch, the index finger goes out along the line of sight instead, through the keyboard and back
#include "../../glassesd/headsway.h"
#endif
struct HandFinder {};
HandFinder *hands_open(const std::string &, int, std::string &) {return new HandFinder;}
void hands_find(HandFinder *, uint64_t ns, const uint8_t *, const uint8_t *, HandsResult &out) {
    static const uint64_t first = ns;
    out.ns = ns;
    out.hand[0].tracked = 0;
    Hand &h = out.hand[1];
    h.tracked = ns - first > 45000000000;
    h.confidence = 1;
#ifdef MENU
    const uint64_t ms = (ns - first) / 1000000 % 16000;
    const uint64_t at = ms % 8000;                                  // MENU=2: the fingers bounce, and close a second time for 100 ms
#if MENU == 3                                                          // 3: a short one and a usual one for each side
    const bool pinch = ns - first > 48000000000 && ((at > 4000 && at < 4130) || (at > 6500 && at < 6800));     // not before the menu is there:
                                                                                                                // that one opens an app
#else
    const bool pinch = (at > 6000 && at < 6250) || (MENU == 2 && at > 6400 && at < 6500);
#endif
#ifndef TILT
#define TILT 0                          // TILT=45: turned over only that far, the thumb nearer to the face, as people do
#endif
#ifdef GAZED                            // GAZED=1: Home and Control Center are exactly where the head looks, as for one who looks at them
    const float right = ms < 8000 ? -0.109f : TILT ? 0.075f : 0.039f, above = 0.005f;
#else
    const float right = 0, above = 0;
#endif
    // A quarter turn about x: the palm (-Y) towards the head, or away from it. Then TILT.
    const float turn = ms < 8000 ? 0 : TILT * 0.01745329f, half = 0.70710678f * std::cos(turn / 2), other = 0.70710678f * std::sin(turn / 2);
    const auto put = [&](int j, float x, float up) {
        const float over = ms < 8000 ? -x : x;                      // about the fingers' axis, through the palm
        h.joint[j] = {{0.02f + over * std::cos(turn) + right, -0.14f + up + above, -0.42f - over * std::sin(turn)},
                      {ms < 8000 ? -half : half, other, -other, half}, 0.008f};
    };
#elif defined DRAW                      // DRAW=300: pinches for three seconds in every six, waits 300 ms and goes 12 cm to the right and back meanwhile
    const uint64_t ms = ns / 1000000 % 6000;
    const bool pinch = ms < 3000;
    const float along = pinch && ms > DRAW_AFTER ? 0.12f * std::sin(float(ms - DRAW_AFTER) / float(3000 - DRAW_AFTER) * 3.14159265f) : 0;
    const auto put = [&](int j, float x, float up) {h.joint[j] = {{0.05f + along + x, -0.20f + up, -0.40f - up / 2}, {0, 0, 0, 1}, 0.008f};};
#else
#ifdef KEYS
    const bool pinch = KEYS == 1 && keys_pinch(ns);
#else
    const bool pinch = ns / 1000000 % 5000 < 200;
#endif
    const auto put = [&](int j, float x, float up) {h.joint[j] = {{0.10f + x, -0.20f + up, -0.40f - up / 2}, {0, 0, 0, 1}, 0.008f};};
#endif
    put(HANDS_PALM, 0, 0.05f);
    put(HANDS_WRIST, 0, 0);
    for (int k = 0; k < 4; ++k) put(2 + k, -0.03f - 0.012f * float(k), 0.02f + 0.022f * float(k));
    for (int f = 0; f < 4; ++f) for (int k = 0; k < 5; ++k) put(6 + 5 * f + k, (-0.03f + 0.02f * float(f)) * (0.5f + 0.2f * float(k)), 0.03f + 0.035f * float(k));
#if defined KEYS && KEYS == 2
    int ms;
    if (keys_step(ns, &ms) >= 0) {      // out for 600 ms, back for 600, from 25 cm to a metre
        const float t = ms < KEYS_THERE + 200 || ms > KEYS_THERE + 1400 ? 0 : 1 - std::fabs(float(ms - KEYS_THERE - 800)) / 600, out = 0.25f + 0.75f * t;
        const auto from = h.joint[HANDS_INDEX_TIP].p;
        const float by[3] = {-from[0], -from[1], -out - from[2]};
        for (auto &j : h.joint) for (int i = 0; i < 3; ++i) j.p[i] += by[i];
    }
#endif
#ifdef CURL                             // CURL=1: the index finger opens and closes as a real one does, by 5 cm, and the fingers meet 11 cm nearer to
                                        // the face than the hand's back is. Otherwise the thumb comes to a finger that never moves
    if (!pinch) for (int i = 0; i < 2; ++i) h.joint[HANDS_INDEX_TIP].p[i] += 0.035f;
    h.joint[HANDS_INDEX_TIP].p[2] += 0.11f;
    h.joint[HANDS_THUMB_TIP].p[2] += 0.11f;
#endif
#ifdef BEHIND                           // BEHIND=1, with TILT=45: turned over, the fingertips are behind Control Center's button, as measured on a wearer:
                                        // 25 mm to the side, 20 below and 35 behind it, and 14, 56 and 40 when they touch
    if (ms >= 8000) {
        const float *const from = h.joint[HANDS_INDEX_TIP - 3].p;
        float *const tip = h.joint[HANDS_INDEX_TIP].p, *const thumb = h.joint[HANDS_THUMB_TIP].p;
        const float by[3] = {pinch ? -0.043f : -0.048f, pinch ? -0.088f : -0.035f, pinch ? -0.076f : -0.071f}, thumbs[3] = {-0.040f, 0.001f, -0.081f};
        float way = 0;
        for (int i = 0; i < 3; ++i) tip[i] += by[i], thumb[i] += thumbs[i], way += (tip[i] - from[i]) * (tip[i] - from[i]);
        const float bent = std::sqrt(std::fmax(0.f, 0.0525f * 0.0525f - way / 4));      // a finger keeps its length
        for (int i = 0; i < 3; ++i) h.joint[HANDS_INDEX_TIP - 2].p[i] = (from[i] + tip[i]) / 2 + (i == 0 ? bent : 0);
        for (int i = 0; i < 3; ++i) h.joint[HANDS_INDEX_TIP - 1].p[i] = (h.joint[HANDS_INDEX_TIP - 2].p[i] + tip[i]) / 2;
    }
#endif
#ifndef STILL
    if (pinch) h.joint[HANDS_THUMB_TIP].p[0] = h.joint[HANDS_INDEX_TIP].p[0] + 0.01f, h.joint[HANDS_THUMB_TIP].p[1] = h.joint[HANDS_INDEX_TIP].p[1], h.joint[HANDS_THUMB_TIP].p[2] = h.joint[HANDS_INDEX_TIP].p[2];
#else
    (void)pinch;                        // STILL: never pinches, which taps whatever the head looks at
#endif
}
