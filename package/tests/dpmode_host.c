/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host checks of AxrpuckDpMode.h (scripts/check-dpmode-host.py). */
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "../AxrpuckCalibration.h"
#include "../AxrpuckDpMode.h"
#include "../../xr/VPhoneVisionOSXRPacket.h"

/* The base EDID blocks of the capture card and of the glasses in full mode, read under Android on this puck. */
static const uint8_t kCard[128] = {
    0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x0c, 0x30, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x08, 0x1c, 0x01, 0x03, 0x80, 0x2f, 0x1a, 0x78, 0x22, 0x23, 0xad, 0xa4, 0x54, 0x4d, 0x99, 0x26,
    0x0f, 0x47, 0x4a, 0x21, 0x08, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x04, 0x74, 0x00, 0x30, 0xf2, 0x70, 0x5a, 0x80, 0xb0, 0x58,
    0x8a, 0x00, 0x50, 0x1d, 0x74, 0x00, 0x00, 0x1e, 0x02, 0x3a, 0x80, 0x18, 0x71, 0x38, 0x2d, 0x40,
    0x58, 0x2c, 0x45, 0x00, 0x50, 0x1d, 0x74, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x3b,
    0x3d, 0x1e, 0x70, 0x1e, 0x01, 0x00, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xfc,
    0x00, 0x43, 0x61, 0x70, 0x74, 0x75, 0x72, 0x65, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x01, 0x50};
static const uint8_t kGlasses[128] = {
    0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x36, 0x47, 0x10, 0x41, 0x00, 0x00, 0x00, 0x00,
    0x29, 0x23, 0x01, 0x04, 0xa5, 0x20, 0x0a, 0x78, 0x16, 0xe2, 0xf5, 0xa7, 0x54, 0x49, 0x99, 0x23,
    0x10, 0x50, 0x54, 0x00, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x50, 0x91, 0x00, 0x40, 0xf1, 0xb0, 0x2a, 0x40, 0x60, 0x40,
    0x36, 0x00, 0x00, 0xb0, 0xf4, 0x00, 0x00, 0x1e, 0x18, 0x79, 0x00, 0x40, 0xf1, 0xb0, 0x2a, 0x40,
    0x60, 0x40, 0x36, 0x00, 0x00, 0xb0, 0xf4, 0x00, 0x00, 0x1e, 0xa4, 0xb5, 0x00, 0x40, 0xf1, 0xb0,
    0x2a, 0x40, 0x60, 0x40, 0x36, 0x00, 0x00, 0xb0, 0xf4, 0x00, 0x00, 0x18, 0x00, 0x00, 0x00, 0xfc,
    0x00, 0x58, 0x52, 0x45, 0x41, 0x4c, 0x20, 0x31, 0x20, 0x55, 0x6c, 0x74, 0x72, 0x61, 0x01, 0x8f};

static void picks(void) {
    uint8_t e[128];
    assert(axrpuck_dp_pick(kCard, 128, 90) == &kAxrpuckDpMonitor);
    assert(axrpuck_dp_pick(kGlasses, 128, 60) == &kAxrpuckDpGlasses);
    assert(axrpuck_dp_pick(NULL, 0, 60) == &kAxrpuckDpMonitor && axrpuck_dp_pick(kGlasses, 127, 72) == &kAxrpuckDpMonitor);
    /* A damaged EDID is a monitor, wherever the damage is. */
    for (unsigned i = 0; i < 128; ++i) {
        memcpy(e, kGlasses, 128);
        e[i] ^= 0x10;
        for (unsigned hz = 60; hz <= 90; hz += 6) assert(axrpuck_dp_pick(e, 128, hz) == &kAxrpuckDpMonitor);
    }
    assert(axrpuck_dp_pick(kGlasses, 128, 72) == &kAxrpuckDpGlasses72 && axrpuck_dp_pick(kGlasses, 128, 90) == &kAxrpuckDpGlasses90);
    assert(axrpuck_dp_pick(kGlasses, 128, 0) == &kAxrpuckDpGlasses && axrpuck_dp_pick(kGlasses, 128, 120) == &kAxrpuckDpGlasses);
    /* Same size, another refresh rate only (the 60 Hz timing's clock replaced by the 72 Hz one): not the mode we drive. */
    memcpy(e, kGlasses, 128);
    for (unsigned at = 54; at < 126; at += 18) if (e[at] == 0x18 && e[at + 1] == 0x79) {e[at] = 0x50; e[at + 1] = 0x91;}
    e[127] = 0;
    for (unsigned i = 0; i < 127; ++i) e[127] = (uint8_t)(e[127] - e[i]);
    assert(axrpuck_dp_pick(e, 128, 60) == &kAxrpuckDpMonitor && axrpuck_dp_pick(e, 128, 72) == &kAxrpuckDpMonitor);
    /* The 90 Hz timing's clock replaced by the 72 Hz one: still the glasses, at a rate they do offer. */
    memcpy(e, kGlasses, 128);
    for (unsigned at = 54; at < 126; at += 18) if (e[at] == 0xa4 && e[at + 1] == 0xb5) {e[at] = 0x50; e[at + 1] = 0x91;}
    e[127] = 0;
    for (unsigned i = 0; i < 127; ++i) e[127] = (uint8_t)(e[127] - e[i]);
    assert(axrpuck_dp_pick(e, 128, 90) == &kAxrpuckDpGlasses && axrpuck_dp_pick(e, 128, 72) == &kAxrpuckDpGlasses72);
}

static void monitorAsBefore(void) {  /* the constants AxrpuckDp.cpp used through v223 */
    const struct AxrpuckDpTiming t = axrpuck_dp_timing(&kAxrpuckDpMonitor, 1, kAxrpuckDpMonitor.foldPorches);
    assert(t.hsyncCtl == 0x0898002c && t.vsyncPeriod == 0x0025c3f8 && t.vsyncWidth == 0x00002af8 && t.hctl == 0x083f00c0);
    assert(t.vStart == 0x00016118 && t.vEnd == 0x0025a13f && t.activeVEnd == 0x0025a257);
    struct AxrpuckDpStream s;
    assert(axrpuck_dp_stream(&kAxrpuckDpMonitor, 0x0a, &s));
    assert(s.total == 0x04650898 && s.start == 0x002900c0 && s.sync == 0x0005002c && s.active == 0x04380780);
    assert(s.mvid == 0x4666 && s.boundary == 0xf0021 && s.tu == 0x27 && s.boundary2 == 0);
    assert(axrpuck_dp_stream(&kAxrpuckDpMonitor, 0x14, &s));
    assert(s.mvid == 0x2333 && s.boundary == 0x26000e && s.tu == 0x1f && s.boundary2 == 0x41001b);
}

static void glassesAsAndroid(void) {  /* live with the glasses attached: INTF_0 (72 and 90 Hz alike), the link at 72 Hz */
    const struct AxrpuckDpTiming t = axrpuck_dp_timing(&kAxrpuckDpGlasses72, 2, 1);
    assert(t.hsyncCtl == 0x08200020 && t.vsyncPeriod == 0x00276b40 && t.vsyncWidth == 0x000030c0 && t.hctl == 0x081f00a0);
    assert(t.vStart == 0x000155e0 && t.vEnd == 0x00276b3f && t.activeVEnd == 0x00276bdf);
    struct AxrpuckDpStream s;
    assert(!axrpuck_dp_stream(&kAxrpuckDpGlasses, 0x0a, &s) && axrpuck_dp_stream(&kAxrpuckDpGlasses, 0x14, &s));
    assert(s.total == (1242u << 16 | 4160) && s.active == (1200u << 16 | 3840) && s.mvid == 18811);
    /* 310 MHz * 3 bytes over 2 lanes * 540 MHz is 31/36: a transfer unit of 36 symbols with exactly 31 valid. */
    assert(s.tu + 1 == 36 && (s.boundary & 0xffff) == 31 && s.boundary2 == 0 && s.misc == 0x21);
    assert(!axrpuck_dp_stream(&kAxrpuckDpGlasses72, 0x0a, &s) && axrpuck_dp_stream(&kAxrpuckDpGlasses72, 0x14, &s));
    assert(s.total == 0x04da1040 && s.start == 0x002700e0 && s.sync == 0x00060040 && s.active == 0x04b00f00);
    assert(s.mvid == 0x582d && s.boundary == 0x14001f && s.boundary2 == 0 && s.tu == 0x2c && s.misc == 0x403b);
    /* 90 Hz: 465 MHz * 2 bytes is what 310 MHz * 3 bytes was. */
    assert(axrpuck_dp_stream(&kAxrpuckDpGlasses90, 0x14, &s) && s.mvid == 28216 && s.boundary == 0xa001f && s.tu == 0x23 && s.misc == 0x403b);
    assert(s.sync == 0x80068040);  /* its EDID timing, alone of the three, has both syncs active low */
}

static void clocks(void) {
    const struct AxrpuckDpMode *modes[] = {&kAxrpuckDpMonitor, &kAxrpuckDpGlasses, &kAxrpuckDpGlasses72, &kAxrpuckDpGlasses90};
    static const double rates[] = {60, 60, 72, 90};
    for (unsigned i = 0; i < 4; ++i) {
        const struct AxrpuckDpMode *m = modes[i];
        assert((uint64_t)1350000 * m->pixelM * (m->yuv422 ? 2 : 1) == (uint64_t)m->khz * m->pixelN && 2 * m->pixelM < m->pixelN);
        const double hz = m->khz * 1000.0 / ((m->width + m->hfp + m->hsw + m->hbp) * (m->height + m->vfp + m->vsw + m->vbp));
        assert(fabs(hz - rates[i]) < 0.01 && fabs(axrpuck_dp_period(m) - 1e9 / hz) < 2);
    }
}

static uint32_t tableCrc(const uint8_t *bytes, size_t count) {
    uint32_t table[256], crc = 0;
    for (uint32_t i = 0; i < 256; ++i) {
        table[i] = i;
        for (unsigned b = 0; b < 8; ++b) table[i] = table[i] & 1 ? table[i] >> 1 ^ 0x82f63b78u : table[i] >> 1;
    }
    while (count--) crc = crc >> 8 ^ table[(crc ^ *bytes++) & 0xff];
    return crc;
}
static float f32(uint32_t bits) {float v; memcpy(&v, &bits, 4); return v;}
static void pose(void) {
    assert(sizeof(struct AxrpuckPose) == 160 && offsetof(struct AxrpuckPose, timeNs) == 0x20 && offsetof(struct AxrpuckPose, base) == 0x28);
    assert(offsetof(struct AxrpuckPose, baseAt) == 0x48 && offsetof(struct AxrpuckPose, rightFov) == 0x78);
    assert(offsetof(struct AxrpuckPose, leftFov) == 0x88 && offsetof(struct AxrpuckPose, crc) == 0x9c);
    struct AxrpuckPose p;
    static const struct AxrpuckCalibration glasses = AXRPUCK_CALIBRATION_DEFAULT;
    uint32_t fov[8];
    memcpy(fov, glasses.fov, sizeof fov);
    axrpuck_pose_forward(&p, 123456789012ull, 123465000000ull, fov);
    axrpuck_pose_seal(&p);
    double w;
    memcpy(&w, &p.base[3], 8);
    assert(w == 1 && f32(p.render[3]) == 1 && p.illuminationUs == 123465000u && p.crc == tableCrc((const uint8_t *)&p, 156));
    /* monado-aura aura_hmd.c, distortion.fov: left, right, up, down */
    static const float right[4] = {-0.51617420f, 0.50187993f, 0.31486228f, -0.31430134f}, left[4] = {-0.51391670f, 0.50868100f, 0.31378278f, -0.31202582f};
    for (unsigned i = 0; i < 4; ++i) assert(f32(p.rightFov[i]) == right[i] && f32(p.leftFov[i]) == left[i]);
    uint8_t back[160] = {0};
    for (unsigned x = 0; x < AXRPUCK_POSE_PIXELS; ++x) {
        const uint32_t pixel = axrpuck_pose_pixel(&p, x);
        assert(pixel == 0xffffffffu || pixel == 0xff000000u);
        if (pixel & 1) back[x / 8] |= (uint8_t)(1u << x % 8);
    }
    assert(!memcmp(back, &p, 160));
}

/* The compositor's stamp comes back out of its pixels bit for bit, and a damaged one not at all. */
static void stamps(void) {
    const float q[4] = {0.1f, -0.2f, 0.3f, 0.9273618f};
    vphone_openxr_frame_stamp_t stamp;
    uint32_t pixels[AXRPUCK_STAMP_PIXELS], got[4] = {0};
    vphone_openxr_frame_stamp_encode(&stamp, 1234567890123ull, 7, q);
    vphone_openxr_frame_stamp_encode_barcode_bgra(&stamp, pixels);
    uint64_t when = 0;
    assert(axrpuck_stamp_read(pixels, got, &when) && !memcmp(got, stamp.head_quat, 16) && when == stamp.host_timestamp_ns && when);
    for (unsigned i = 0; i < AXRPUCK_STAMP_PIXELS; ++i) {
        pixels[i] ^= 0x00ffffffu;
        assert(!axrpuck_stamp_read(pixels, got, &when));
        pixels[i] ^= 0x00ffffffu;
    }
    memset(pixels, 0, sizeof pixels);
    assert(!axrpuck_stamp_read(pixels, got, &when));
}

/* Every order of drawing, finishing and refreshing: never drawn over while on screen or on its way there, and the newest one arrives. */
static uint32_t gSeen[1u << 24 >> 5];
static unsigned gStates;
static uint32_t arrive(uint32_t at) {return axrpuck_flip_taken(axrpuck_flip_send(axrpuck_flip_taken(at)));}
static void flipWalk(uint32_t at, unsigned drawing, unsigned last, unsigned depth) {
    const unsigned shown = axrpuck_flip_shown(at), next = axrpuck_flip_next(at), ready = axrpuck_flip_ready(at);
    assert(shown < AXRPUCK_PICTURES && shown != next && (next == AXRPUCK_NO_PICTURE || next != ready));
    assert(!drawing || (drawing != shown && drawing != next && drawing != ready));
    const uint32_t key = shown | (next & 7) << 3 | (ready & 7) << 6 | drawing << 9 | last << 12;
    if (gSeen[key >> 5] >> (key & 31) & 1) return;
    gSeen[key >> 5] |= 1u << (key & 31);
    ++gStates;
    assert(depth < 4000);
    if (drawing) {
        const uint32_t done = axrpuck_flip_drawn(at, drawing);
        assert(axrpuck_flip_next(axrpuck_flip_send(axrpuck_flip_taken(done))) == drawing && axrpuck_flip_shown(arrive(done)) == drawing);
        const uint32_t surface = axrpuck_flip_drawn(at, AXRPUCK_PICTURES + 7);  /* a compositor's own */
        assert(axrpuck_flip_shown(arrive(surface)) == AXRPUCK_PICTURES + 7 && axrpuck_flip_ready(arrive(surface)) == AXRPUCK_NO_PICTURE);
        flipWalk(done, 0, drawing, depth + 1);
    } else {
        const unsigned n = axrpuck_flip_free(at, last);
        assert(n >= 1 && n < AXRPUCK_PICTURES);
        flipWalk(at, n, last, depth + 1);
    }
    /* Taken and sent are two steps: drawing can finish in between. */
    flipWalk(axrpuck_flip_taken(at), drawing, last, depth + 1);
    if (next == AXRPUCK_NO_PICTURE) flipWalk(axrpuck_flip_send(at), drawing, last, depth + 1);
}
static void flips(void) {
    flipWalk(AXRPUCK_FLIP_START, 0, 0, 0);
    assert(gStates > 50);
}

int main(void) {
    stamps();
    flips();
    picks();
    monitorAsBefore();
    glassesAsAndroid();
    clocks();
    pose();
    puts("PASS: mode choice, monitor and glasses timing, clocks, pose header, flips");
    return 0;
}
