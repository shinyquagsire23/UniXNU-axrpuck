#include <stdio.h>
#include <stdlib.h>
#include "../handworld.h"
#define CHECK(x) do if (!(x)) {fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1);} while (0)
static int near(const float *a, float x, float y, float z) {return fabsf(a[0] - x) < 1e-4f && fabsf(a[1] - y) < 1e-4f && fabsf(a[2] - z) < 1e-4f;}
int main(void) {
    static struct HandWorld w;
    vphone_openxr_pose_packet_t packet = {.flags = 1};
    static struct HandsResult r;
    const double ahead[4] = {0, 0, 0, 1}, left[4] = {0, M_SQRT1_2, 0, M_SQRT1_2};      // left: a quarter turn about the vertical
    for (int i = 0; i < 700; ++i) hand_head(&w, 1000000000ull + i * 2000000ull, i < 600 ? ahead : left, (double[3]){1, 0, i < 600 ? 0 : 0.5});
    r.hand[1].tracked = 1;
    for (int j = 0; j < HANDS_JOINTS; ++j) r.hand[1].joint[j] = (struct HandsJoint){.p = {0.1f, -0.2f, -0.4f}, .q = {0, 0, 0, 1}};
    r.hand[1].joint[HANDS_THUMB_TIP].p[0] = r.hand[1].joint[HANDS_THUMB_TIP - 1].p[0] = 0.15f;
    r.ns = 1000000000ull + 595 * 2000000ull;            // before the head turned
    hand_world(&w, &r, &packet);
    CHECK(packet.flags == (1 | VPHONE_OPENXR_FLAG_HANDS_VALID) && !packet.hands[0].flags && packet.hands[1].flags == VPHONE_OPENXR_HAND_FLAG_TRACKED);
    CHECK(near(packet.hands[1].palm_pos, 1.1f, -0.2f, -0.4f) && fabsf(packet.hands[1].pinch_distance_m - 0.05f) < 1e-5f);
    r.ns = 1000000000ull + 690 * 2000000ull;            // after: what is ahead of the head is to the left in the world
    hand_world(&w, &r, &packet);
    CHECK(near(packet.hands[1].index_tip_pos, 1 - 0.4f, -0.2f, 0.5f - 0.1f) && fabsf(packet.hands[1].index_tip_quat[1] - (float)M_SQRT1_2) < 1e-4f);
    const float gaps[] = {0.025f, 0.017f, 0.025f, 0.030f, 0.033f, 0.025f, 0.004f, 0.021f, 0.024f};
    const int pinched[] = {0, 1, 1, 1, 0, 0, 1, 1, 0};
    for (int i = 0; i < 9; ++i) {
        r.hand[1].joint[HANDS_THUMB_TIP].p[0] = r.hand[1].joint[HANDS_THUMB_TIP - 1].p[0] = 0.1f + gaps[i];
        hand_world(&w, &r, &packet);
        CHECK(!!(packet.hands[1].flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) == pinched[i]);
    }
    r.hand[1].joint[HANDS_THUMB_TIP].p[0] = r.hand[1].joint[HANDS_THUMB_TIP - 1].p[0] = 0.11f;
    r.ns += 5000000000ull;                              // no head known for that moment
    hand_world(&w, &r, &packet);
    CHECK(packet.flags == 1 && !packet.hands[1].flags && !w.pinched[1]);
    r.ns -= 5000000000ull;
    hand_world(&w, &r, &packet);
    CHECK(packet.hands[1].flags & VPHONE_OPENXR_HAND_FLAG_PINCHED);
    hand_world(&w, NULL, &packet);
    CHECK(packet.flags == 1 && !packet.hands[1].flags);
    // Pinches of a model that leaves room between fingers that touch, 33 ms apart, in mm. Not one: fingers that stop too far apart, or that come
    // closer slowly; nor a second one while they stay where they let go.
    {
        const struct {const char *what; int count, on, off; float gap[14];} tries[] = {
            {"held at 27 mm", 12, 5, 9, {62, 60, 50, 38, 28, 27, 28, 26, 27, 42, 55, 60}},
            {"short tap at 25 mm", 9, 4, 5, {60, 58, 41, 25, 33, 52, 60, 61, 60}},
            {"quick, seen once", 7, 3, 4, {60, 52, 29, 36, 55, 60, 60}},
            {"stopped at 38 mm", 9, -1, -1, {62, 60, 52, 44, 39, 38, 38, 39, 38}},
            {"slowly to 24 mm", 14, -1, -1, {50, 48, 46, 44, 42, 40, 38, 36, 34, 32, 30, 28, 26, 24}},
            {"stays open at 43 mm", 12, 3, 5, {60, 45, 28, 28, 30, 43, 43, 42, 43, 42, 43, 43}},
            {"touches", 6, 3, 5, {60, 50, 30, 12, 14, 40}},
            // from a real session (2026-12-28): a relaxed hand that curls, and one that is taken away; then a pinch held for seconds
            {"curls to 29 mm", 14, -1, -1, {49, 47, 41, 35, 33, 30, 29, 30, 38, 52, 60, 60, 60, 60}},
            {"curls and stays curled", 14, -1, -1, {46, 42, 41, 39, 37, 36, 33, 31, 29, 29, 29, 30, 32, 33}},
            {"seen while it opens", 10, -1, -1, {42, 41, 39, 38, 36, 28, 38, 38, 38, 47}},
            {"held at 26 mm", 14, 9, 13, {40, 40, 40, 38, 35, 30, 25, 26, 27, 27, 28, 26, 25, 40}},
        };
        for (size_t n = 0; n < sizeof tries / sizeof *tries; ++n) {
            struct HandPinch m = {0};
            int is = 0, on = -1, off = -1, times = 0;
            for (int i = 0; i < tries[n].count; ++i) {
                const int now = hand_pinch(&m, is, 1000000000ull + (uint64_t)i * 33000000, tries[n].gap[i] * 1e-3f);
                if (now && !is) {++times; if (on < 0) on = i;}
                if (!now && is && off < 0) off = i;
                is = now;
            }
            if (on != tries[n].on || off != tries[n].off || times != (on >= 0)) {fprintf(stderr, "%s: on %d, off %d, %d times\n", tries[n].what, on, off, times); exit(1);}
        }
        // Pad to pad: the tips are 25 mm apart, the bones cross 9 mm from each other.
        struct Hand h = {0};
        const float thumb[2][3] = {{0, 0, 0}, {0.03f, 0, 0}}, index[2][3] = {{0.03f, 0.015f, 0.009f}, {0.012f, -0.015f, 0.009f}};
        memcpy(h.joint[4].p, thumb[0], 12); memcpy(h.joint[5].p, thumb[1], 12); memcpy(h.joint[9].p, index[0], 12); memcpy(h.joint[10].p, index[1], 12);
        CHECK(fabsf(hand_touch(&h) - 0.009f) < 1e-5f && hand_gap(&h) > 0.024f);
        for (int turn = 0; turn < 2000; ++turn) {       // against trying many places
            for (int j = 0; j < 4; ++j) for (int i = 0; i < 3; ++i) h.joint[(int[]){4, 5, 9, 10}[j]].p[i] = (float)(rand() % 1000) * 1e-4f;
            float best = 1;
            for (int s = 0; s <= 100; ++s) for (int t = 0; t <= 100; ++t) {
                float d = 0;
                for (int i = 0; i < 3; ++i) {
                    const float a = h.joint[4].p[i] + (h.joint[5].p[i] - h.joint[4].p[i]) * (float)s * 0.01f, b = h.joint[9].p[i] + (h.joint[10].p[i] - h.joint[9].p[i]) * (float)t * 0.01f;
                    d += (a - b) * (a - b);
                }
                best = fminf(best, sqrtf(d));
            }
            CHECK(hand_touch(&h) < best + 1e-5f && hand_touch(&h) > best - 0.0015f);
        }
    }
    // A flick: 0.8 m/s to the right with results every 33 or 66 ms that come 45 ms late. Each look must see it move, and by about as much.
    for (int step = 33; step <= 66; step += 33) {
        static struct HandWorld f;
        memset(&f, 0, sizeof f);
        double x = 0;
        float before = 0, last = 0, most = 0;
        for (int ms = 0, taken = -1; ms < 1200; ms += 2) {
            const uint64_t now = 5000000000ull + (uint64_t)ms * 1000000;
            hand_head(&f, now, ahead, (double[3]){0, 0, 0});
            if (ms >= 45 && (ms - 45) / step != taken) {
                taken = (ms - 45) / step;
                const int at = taken * step;            // still, then moving from 400 to 800 ms, then still
                x = 0.0008 * (at < 400 ? 0 : at < 800 ? at - 400 : 400) + (taken % 2 ? 0.0007 : -0.0007);
                r.ns = 5000000000ull + (uint64_t)at * 1000000;
                for (int j = 0; j < HANDS_JOINTS; ++j) r.hand[1].joint[j].p[0] = (float)x + (j == HANDS_THUMB_TIP || j == HANDS_THUMB_TIP - 1 ? 0.05f : 0);
                hand_world(&f, &r, &packet);
            }
            hand_move(&f, now, &packet);
            if (ms % 14 || ms < 200) continue;
            before = last;
            last = packet.hands[1].index_tip_pos[0];
            if (ms > 600 && ms < 800) CHECK(last - before > 0.4f * 0.0112f && last - before < 1.7f * 0.0112f);
            if (ms > 220 && ms < 400) CHECK(fabsf(last - before) < 0.001f);
            most = fmaxf(most, last - 0.32f);
            if (ms > 1100) CHECK(fabsf(last - 0.32f) < 0.002f);
        }
        printf("results every %d ms: %.0f mm past a sudden stop\n", step, (double)most * 1e3);
        CHECK(most < (step == 33 ? 0.030f : 0.055f));
    }
    // A tap: the index finger comes 12 mm down to the thumb and goes up again, the hand trembles by 1 mm. visionOS sees no movement while pinched.
    // Then a drag: 5 mm do nothing, the rest arrives without a jump, and after letting go the hand is told where it is again.
    for (int drag = 0; drag < 2; ++drag) {
        static struct HandWorld f;
        memset(&f, 0, sizeof f);
        r.hand[0].tracked = 0;
        r.hand[1].tracked = 1;
        float start = 0, last = 0, moved = 0, most = 0, jump = 0;
        int held = 0;
        for (int ms = 0, taken = -1; ms < 1600; ms += 2) {
            const uint64_t now = 20000000000ull + (uint64_t)ms * 1000000;
            hand_head(&f, now, ahead, (double[3]){0, 0, 0});
            if (ms >= 45 && (ms - 45) / 33 != taken) {
                taken = (ms - 45) / 33;
                const int at = taken * 33;
                const float open = at < 300 ? 1 : at < 400 ? (float)(400 - at) / 100 : at < 900 ? 0 : at < 1000 ? (float)(at - 900) / 100 : 1;
                const float x = (drag ? 0.0002f * (float)(at < 500 ? 0 : at < 800 ? at - 500 : 300) : 0) + (taken % 2 ? 0.0005f : -0.0005f);
                r.ns = 20000000000ull + (uint64_t)at * 1000000;
                for (int j = 0; j < HANDS_JOINTS; ++j) for (int i = 0; i < 3; ++i) r.hand[1].joint[j].p[i] = i == 2 ? -0.4f : i ? 0 : x;
                r.hand[1].joint[HANDS_INDEX_TIP].p[1] = r.hand[1].joint[HANDS_INDEX_TIP - 1].p[1] = 0.012f + 0.040f * open;
                r.hand[1].joint[HANDS_THUMB_TIP].p[1] = r.hand[1].joint[HANDS_THUMB_TIP - 1].p[1] = -0.010f * open;
                hand_world(&f, &r, &packet);
            }
            hand_move(&f, now, &packet);
            const vphone_openxr_hand_t *const h = &packet.hands[1];
            const float *const tip = h->index_tip_pos;
            if (ms > 100) jump = fmaxf(jump, hypotf(tip[0] - last, 0));
            last = tip[0];
            if (h->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) {
                if (!held++) {start = tip[0]; moved = tip[1];}
                if (!drag) CHECK(fabsf(tip[0] - start) < 1e-5f);
                CHECK(drag || fabsf(tip[1] - moved) < 1e-5f);
                most = fmaxf(most, tip[0] - start);
            }
        }
        printf("%s: pinched for %d ms, told of %.1f mm, at most %.2f mm in 2 ms\n", drag ? "drag of 60 mm" : "tap", held * 2, (double)most * 1e3, (double)jump * 1e3);
        CHECK(held > 200 && held < 400 && jump < 0.0035f);
        if (drag) CHECK(most > 0.050f && most < 0.060f);
        CHECK(near(packet.hands[1].index_tip_pos, f.motion[1].out[0][0], f.motion[1].out[0][1], f.motion[1].out[0][2]) && fabsf(packet.hands[1].index_tip_pos[1] - 0.052f) < 0.002f);
    }
    // Real pinches close within two results and the fingers swing on an arc: their middle goes 14 mm on the way. Still a tap.
    {
        static struct HandWorld f;
        memset(&f, 0, sizeof f);
        const float gaps[] = {48, 48, 48, 48, 47, 38, 16, 5, 4, 4, 5, 6, 13, 17, 32, 44, 48, 48, 48, 48};
        float start[3] = {0}, most = 0;
        int held = 0;
        for (int ms = 0, taken = -1; ms < 700; ms += 2) {
            const uint64_t now = 40000000000ull + (uint64_t)ms * 1000000;
            hand_head(&f, now, ahead, (double[3]){0, 0, 0});
            if (ms >= 45 && (ms - 45) / 33 != taken && (ms - 45) / 33 < 20) {
                taken = (ms - 45) / 33;
                const float g = gaps[taken] * 1e-3f;
                r.ns = 40000000000ull + (uint64_t)taken * 33000000;
                for (int j = 0; j < HANDS_JOINTS; ++j) for (int i = 0; i < 3; ++i) r.hand[1].joint[j].p[i] = i == 2 ? -0.4f + 1.2f * g : 0;
                r.hand[1].joint[HANDS_INDEX_TIP].p[1] = r.hand[1].joint[HANDS_INDEX_TIP - 1].p[1] = g;
                hand_world(&f, &r, &packet);
            }
            hand_move(&f, now, &packet);
            const vphone_openxr_hand_t *const h = &packet.hands[1];
            if (!(h->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED)) continue;
            if (!held++) memcpy(start, h->index_tip_pos, sizeof start);
            most = fmaxf(most, hypotf(h->index_tip_pos[1] - start[1], h->index_tip_pos[2] - start[2]));
        }
        printf("tap on an arc: pinched for %d ms, went %.1f mm, told of %.1f mm\n", held * 2, (double)f.motion[1].hold.went * 1e3, (double)most * 1e3);
        CHECK(held > 75 && held < 175 && most < 1e-5f);     // looks, 2 ms apart
    }
    // The model misses a pinching hand for some results: up to 150 ms nothing changes, after that it is gone. The other hand never appears.
    for (int misses = 1; misses < 8; ++misses) {
        static struct HandWorld f;
        static struct HandSpaceData room;
        memset(&f, 0, sizeof f);
        memset(&packet, 0, sizeof packet);
        memset(&room, 0, sizeof room);
        int gone = 0;
        for (int n = 0; n < 24; ++n) {
            const uint64_t now = 50000000000ull + (uint64_t)n * 33000000;
            const int missed = n >= 10 && n < 10 + misses;
            hand_head(&f, now, ahead, (double[3]){0, 0, 0});
            r.ns = now;
            r.hand[0].tracked = 0;
            r.hand[1].tracked = !missed;
            for (int j = 0; j < HANDS_JOINTS; ++j) for (int i = 0; i < 3; ++i) r.hand[1].joint[j].p[i] = missed ? 9 : i == 2 ? -0.4f : 0;
            hand_world(&f, &r, &packet);
            hand_move(&f, now + 1000000, &packet);
            hand_space(&f, &r, now + 1000000, &room);
            CHECK(!packet.hands[0].flags && !room.hand[0].tracked);
            const int there = !!(packet.hands[1].flags & VPHONE_OPENXR_HAND_FLAG_TRACKED);
            CHECK(there == (int)room.hand[1].tracked && there == !!(packet.flags & VPHONE_OPENXR_FLAG_HANDS_VALID));
            if (there) CHECK(near(packet.hands[1].palm_pos, 0, 0, -0.4f) && near(room.hand[1].joint[3].p, 0, 0, -0.4f));
            if (there && n > 3 && (n < 10 + misses || misses < 5)) CHECK(packet.hands[1].flags & VPHONE_OPENXR_HAND_FLAG_PINCHED);
            gone += !there;
        }
        CHECK(gone == (misses < 5 ? 0 : misses - 4));
    }
    // The head turns after the picture: the hand, all of it, stays where it was in the room.
    {
        static struct HandWorld t;
        memset(&t, 0, sizeof t);
        const uint64_t start = 9000000000ull;
        hand_head(&t, start, ahead, (double[3]){0.1, 0, 0});
        r.ns = start;
        for (int j = 0; j < HANDS_JOINTS; ++j) for (int i = 0; i < 3; ++i) r.hand[1].joint[j].p[i] = (i == 2 ? -0.4f : 0) + 0.01f * (float)j;
        r.hand[1].tracked = 1;
        r.hand[0].tracked = 0;
        struct HandSpaceData room;
        hand_world(&t, &r, &packet);
        hand_space(&t, &r, start, &room);
        CHECK(!room.hand[1].tracked);                   // not shown yet
        for (int ms = 2; ms < 100; ms += 2) {
            const double half = ms * 0.005;
            hand_head(&t, start + (uint64_t)ms * 1000000, (double[4]){0, sin(half), 0, cos(half)}, (double[3]){0.1, 0, 0});
            hand_move(&t, start + (uint64_t)ms * 1000000, &packet);
            hand_space(&t, &r, start + (uint64_t)ms * 1000000, &room);
            CHECK(room.hand[1].tracked && !room.hand[0].tracked);
            for (int j = 0; j < HANDS_JOINTS; ++j) for (int i = 0; i < 3; ++i)
                CHECK(fabsf(room.hand[1].joint[j].p[i] - r.hand[1].joint[j].p[i] - (i ? 0 : 0.1f)) < 1e-4f);
            CHECK(fabsf(room.hand[1].joint[HANDS_PALM].p[2] - packet.hands[1].palm_pos[2]) < 1e-5f);
        }
        // For the hand menu: the same joints, the finger's length, and nothing for a hand that is not there.
        axrpuck_knuckles_hand_t in[2], out[2];
        static union {char bytes[4096]; uint64_t aligned;} page;
        hand_knuckles(&room, in);
        axrpuck_knuckles_write((axrpuck_knuckles_t *)(page.bytes + AXRPUCK_KNUCKLES_AT), in);
        CHECK(axrpuck_knuckles_read((axrpuck_knuckles_t *)(page.bytes + AXRPUCK_KNUCKLES_AT), out) && out[0].finger == 0);
        float length = 0;
        for (int j = 7; j < 10; ++j) length += hypotf(hypotf(r.hand[1].joint[j].p[0] - r.hand[1].joint[j + 1].p[0], r.hand[1].joint[j].p[1] - r.hand[1].joint[j + 1].p[1]), r.hand[1].joint[j].p[2] - r.hand[1].joint[j + 1].p[2]);
        CHECK(fabsf(out[1].finger - length) < 1e-5f && !memcmp(out[1].little, room.hand[1].joint[22].p, sizeof out[1].little));
        // For the compositor: every joint where the room has it.
        static union {char bytes[VPHONE_OPENXR_SHM_TOTAL_SIZE]; uint64_t aligned;} memory;
        axrpuck_hand_model_t given[2], got[2];
        uint64_t when = 0;
        axrpuck_hands_t *const hands = (axrpuck_hands_t *)(memory.bytes + AXRPUCK_HANDS_AT);
        CHECK(!axrpuck_hands_read(hands, &when, got));
        hand_models(&room, given);
        axrpuck_hands_write(hands, 7, given);
        CHECK(axrpuck_hands_read(hands, &when, got) && when == 7 && got[1].tracked && !got[0].tracked && !memcmp(got[1].joint[20], room.hand[1].joint[20].p, 12));
        hand_world(&t, NULL, &packet);
        hand_space(&t, &r, start + 100000000, &room);
        CHECK(!room.hand[1].tracked);
    }
    puts("PASS: hands in the world, pinches");
}
