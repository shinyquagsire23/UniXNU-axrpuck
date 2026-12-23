/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The pictures the DisplayPort output knows, and which one the sink gets (AxrpuckDp.cpp). No registers are touched here, so
 * package/tests/dpmode_host.c checks all of it on the Mac: against the values the monitor path has always used, Android's live
 * registers with the glasses attached, and the EDIDs of both sinks.
 *
 *   monitor  1920x1080@60 (CEA VIC 16): one layer mixer
 *   glasses  3840x1200 side by side, 1920x1200 per eye: one layer mixer per eye joined by the 3D merge. RGB fits two HBR2 lanes at
 *            60 Hz; 72 and 90 Hz are YCbCr 4:2:2, made by the DPU's chroma-down block (CDM), with two pixels per clock (the wide
 *            bus) as Android runs them.
 */
#ifndef AXRPUCK_DP_MODE_H
#define AXRPUCK_DP_MODE_H
#include <stdint.h>

struct AxrpuckDpMode {
    const char *name;
    uint32_t width, hfp, hsw, hbp, height, vfp, vsw, vbp, khz;
    uint32_t pixelM, pixelN;  /* pixel clock = 1350 MHz (the PHY's vco_div output at HBR and HBR2) * M / N; half of khz on the wide bus */
    uint8_t minRate;          /* the lowest DPCD link rate two lanes need */
    uint8_t eyes;             /* layer mixers side by side */
    uint8_t foldPorches;      /* the DPU interface gets the front porches added to the back porches, as Android programs it */
    uint8_t yuv422;           /* YCbCr 4:2:2 on the link, and the wide bus */
    uint8_t syncLow;          /* both syncs active low, as the EDID says */
};

static const struct AxrpuckDpMode kAxrpuckDpMonitor = {"monitor 1920x1080@60", 1920, 88, 44, 148, 1080, 4, 5, 36, 148500, 11, 100, 0x0a, 1, 0, 0, 0};
static const struct AxrpuckDpMode kAxrpuckDpGlasses = {"glasses 3840x1200@60", 3840, 96, 64, 160, 1200, 3, 6, 33, 310000, 31, 135, 0x14, 2, 1, 0, 0};
static const struct AxrpuckDpMode kAxrpuckDpGlasses72 = {"glasses 3840x1200@72", 3840, 96, 64, 160, 1200, 3, 6, 33, 372000, 31, 225, 0x14, 2, 1, 1, 0};
static const struct AxrpuckDpMode kAxrpuckDpGlasses90 = {"glasses 3840x1200@90", 3840, 96, 64, 160, 1200, 3, 6, 33, 465000, 31, 180, 0x14, 2, 1, 1, 1};

/* Nanoseconds from one refresh to the next. */
static inline uint32_t axrpuck_dp_period(const struct AxrpuckDpMode *m) {
    return (uint32_t)((uint64_t)(m->width + m->hfp + m->hsw + m->hbp) * (m->height + m->vfp + m->vsw + m->vbp) * 1000000 / m->khz);
}

/* One 18-byte detailed timing against a mode: pixel clock, active and blanking sizes, sync offsets and widths. */
static inline int axrpuck_dp_timing_is(const uint8_t *d, const struct AxrpuckDpMode *m) {
    const uint32_t khz = (d[0] | (uint32_t)d[1] << 8) * 10;
    return khz == m->khz && (d[2] | (uint32_t)(d[4] & 0xf0) << 4) == m->width && (d[3] | (uint32_t)(d[4] & 0x0f) << 8) == m->hfp + m->hsw + m->hbp &&
           (d[5] | (uint32_t)(d[7] & 0xf0) << 4) == m->height && (d[6] | (uint32_t)(d[7] & 0x0f) << 8) == m->vfp + m->vsw + m->vbp &&
           (d[8] | (uint32_t)(d[11] & 0xc0) << 2) == m->hfp && (d[9] | (uint32_t)(d[11] & 0x30) << 4) == m->hsw &&
           ((uint32_t)d[10] >> 4 | (uint32_t)(d[11] & 0x0c) << 2) == m->vfp && ((d[10] & 0x0fu) | (uint32_t)(d[11] & 0x03) << 4) == m->vsw &&
           (d[17] & 0x1e) == (m->syncLow ? 0x18 : 0x1e);
}

/* The glasses are the sink that offers exactly their 60 Hz timing in a valid base EDID block. Anything else, also an EDID that could
 * not be read, is a monitor: 1080p60 is what every one of them takes. hz asks for 72 or 90, which the EDID must offer too. */
static inline const struct AxrpuckDpMode *axrpuck_dp_pick(const uint8_t *edid, unsigned length, unsigned hz) {
    const struct AxrpuckDpMode *const fast = hz == 72 ? &kAxrpuckDpGlasses72 : hz == 90 ? &kAxrpuckDpGlasses90 : &kAxrpuckDpGlasses;
    int glasses = 0, faster = 0;
    static const uint8_t magic[8] = {0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0};
    uint8_t sum = 0;
    if (!edid || length < 128) return &kAxrpuckDpMonitor;
    for (unsigned i = 0; i < 8; ++i) if (edid[i] != magic[i]) return &kAxrpuckDpMonitor;
    for (unsigned i = 0; i < 128; ++i) sum = (uint8_t)(sum + edid[i]);
    if (sum) return &kAxrpuckDpMonitor;
    for (unsigned at = 54; at < 126; at += 18) {
        glasses |= axrpuck_dp_timing_is(edid + at, &kAxrpuckDpGlasses);
        faster |= axrpuck_dp_timing_is(edid + at, fast);
    }
    return !glasses ? &kAxrpuckDpMonitor : faster ? fast : &kAxrpuckDpGlasses;
}

/* The timing engine of the DPU interface and of the controller's test pattern generator (dpu_hw_intf_setup_timing_engine with the
 * DP adjustment). divide is 2 on the wide bus, where a clock carries two pixels. */
struct AxrpuckDpTiming {uint32_t hsyncCtl, vsyncPeriod, vsyncWidth, hctl, vStart, vEnd, activeVEnd;};
static inline struct AxrpuckDpTiming axrpuck_dp_timing(const struct AxrpuckDpMode *m, uint32_t divide, int fold) {
    const uint32_t hfp = fold ? 0 : m->hfp / divide, hbp = (m->hbp + (fold ? m->hfp : 0)) / divide, hsw = m->hsw / divide, w = m->width / divide;
    const uint32_t vfp = fold ? 0 : m->vfp, vbp = m->vbp + (fold ? m->vfp : 0);
    const uint32_t h = hsw + hbp + w + hfp, v = m->vsw + vbp + m->height + vfp, start = hsw + hbp;
    struct AxrpuckDpTiming t;
    t.hsyncCtl = h << 16 | hsw;
    t.vsyncPeriod = v * h;
    t.vsyncWidth = m->vsw * h;
    t.hctl = (start + w - 1) << 16 | start;
    t.vStart = (m->vsw + vbp) * h + start;
    t.vEnd = (v - vfp) * h - 1 - hfp;
    t.activeVEnd = t.vStart + m->height * h - 1;
    return t;
}

/* The controller's MSA registers, software M (N is 0x8000) and transfer unit (upstream _dp_ctrl_calc_tu, two lanes;
 * tmp/dp-recipe/upstream/tu_host.c; for 72 Hz it gives what Android has live). misc is MISC0/1: 8 bits, clock locked to the link's; for
 * 4:2:2 also BT.709 and "see the VSC packet". Returns 0 when the link rate cannot carry the mode. */
struct AxrpuckDpStream {uint32_t total, start, sync, active, mvid, boundary, tu, boundary2, misc;};
static inline int axrpuck_dp_stream(const struct AxrpuckDpMode *m, uint8_t rate, struct AxrpuckDpStream *s) {
    const int hbr2 = rate == 0x14;
    if (rate != 0x0a && rate != 0x14) return 0;
    if (rate < m->minRate) return 0;
    s->total = (m->height + m->vfp + m->vsw + m->vbp) << 16 | (m->width + m->hfp + m->hsw + m->hbp);
    s->start = (m->vsw + m->vbp) << 16 | (m->hsw + m->hbp);
    s->sync = m->vsw << 16 | m->hsw | (m->syncLow ? 0x80008000u : 0);
    s->active = m->height << 16 | m->width;
    s->mvid = (uint32_t)((uint64_t)m->khz * 0x8000 / (hbr2 ? 540000 : 270000));
    s->misc = m->yuv422 ? 0x403b : 0x21;
    if (m->khz == 310000) {s->boundary = 0xc001f; s->tu = 0x23; s->boundary2 = 0;}
    else if (m->khz == 372000) {s->boundary = 0x14001f; s->tu = 0x2c; s->boundary2 = 0;}
    else if (m->khz == 465000) {s->boundary = 0xa001f; s->tu = 0x23; s->boundary2 = 0;}
    else {s->boundary = hbr2 ? 0x26000e : 0xf0021; s->tu = hbr2 ? 0x1f : 0x27; s->boundary2 = hbr2 ? 0x41001b : 0;}
    return 1;
}

/* ---- the glasses' pose header ----
 * In full mode the glasses warp each frame from the pose it was rendered with, which they read from the first pixel row: 160 bytes,
 * one black or white pixel per bit, lowest bit first. Without a valid one they show black. Fields as in monado-aura's
 * aura_shared_encode_lsr_pixels; the eyes are stored right first. Floating-point fields are bit patterns: no FP in the kernel. */
enum {AXRPUCK_POSE_BYTES = 160, AXRPUCK_POSE_PIXELS = 1280};
struct __attribute__((packed)) AxrpuckPose {
    uint32_t render[4];        /* float x y z w */
    uint32_t renderAt[3];      /* float, metres */
    uint32_t illuminationUs;   /* middle of the frame's light, same clock as timeNs */
    uint64_t timeNs;           /* when base was measured */
    uint64_t base[4];          /* double x y z w */
    uint32_t baseAt[3], velocity[3], accelBias[3], gyroBias[3];
    uint32_t rightFov[4], leftFov[4];  /* float radians: left, right, up, down */
    uint32_t flags, crc;
};

static inline uint32_t axrpuck_pose_crc(const uint8_t *bytes, unsigned count) {
    uint32_t crc = 0;  /* CRC-32C without the usual inversions */
    for (unsigned i = 0; i < count; ++i) {
        crc ^= bytes[i];
        for (unsigned b = 0; b < 8; ++b) crc = crc & 1 ? crc >> 1 ^ 0x82f63b78u : crc >> 1;
    }
    return crc;
}

/* Looking straight ahead from the origin, with the field of view of the glasses' factory calibration (verified_fov, as in monado-aura's
 * aura_hmd.c), in radians: right -0.516174 0.501880 0.314862 -0.314301, left -0.513917 0.508681 0.313783 -0.312026. */
static inline void axrpuck_pose_forward(struct AxrpuckPose *p, uint64_t timeNs, uint64_t lightNs) {
    static const uint32_t right[4] = {0xbf0423feu, 0x3f007b34u, 0x3ea135a1u, 0xbea0ec1bu}, left[4] = {0xbf03900bu, 0x3f0238ebu, 0x3ea0a823u, 0xbe9fc1d9u};
    __builtin_memset(p, 0, sizeof *p);
    p->render[3] = 0x3f800000u;
    p->base[3] = 0x3ff0000000000000ull;
    p->timeNs = timeNs;
    p->illuminationUs = (uint32_t)(lightNs / 1000);
    for (unsigned i = 0; i < 4; ++i) {p->rightFov[i] = right[i]; p->leftFov[i] = left[i];}
}
// The same for a head turned by q (x, y, z, w), measured at timeNs.
static inline void axrpuck_pose_turn(struct AxrpuckPose *p, const double q[4], uint64_t timeNs) {
    for (unsigned i = 0; i < 4; ++i) {
        const float single = (float)q[i];
        __builtin_memcpy(&p->render[i], &single, 4);
        __builtin_memcpy(&p->base[i], &q[i], 8);
    }
    p->timeNs = timeNs;
}
// And for one that is somewhere, moving: metres and metres a second.
static inline void axrpuck_pose_move(struct AxrpuckPose *p, const double at[3], const double speed[3]) {
    for (unsigned i = 0; i < 3; ++i) {
        const float place = (float)at[i], velocity = (float)speed[i];
        __builtin_memcpy(&p->renderAt[i], &place, 4);
        __builtin_memcpy(&p->baseAt[i], &place, 4);
        __builtin_memcpy(&p->velocity[i], &velocity, 4);
    }
}
static inline void axrpuck_pose_seal(struct AxrpuckPose *p) {p->crc = axrpuck_pose_crc((const uint8_t *)p, AXRPUCK_POSE_BYTES - 4);}
static inline uint32_t axrpuck_pose_pixel(const struct AxrpuckPose *p, unsigned x) {
    return ((const uint8_t *)p)[x / 8] >> (x % 8) & 1 ? 0xffffffffu : 0xff000000u;
}

/* The pose a stereo picture was drawn for, as the compositor leaves it in the picture's first pixels: vphone-cli's 40-byte frame stamp
 * (xr/VPhoneVisionOSXRPacket.h), one pixel per bit, highest bit first. Copies the quaternion's floats (x y z w) and the pose's time when it is intact. */
enum {AXRPUCK_STAMP_BYTES = 40, AXRPUCK_STAMP_PIXELS = 320, AXRPUCK_STAMP_MAGIC = 0x56505053, AXRPUCK_STAMP_VERSION = 1, AXRPUCK_STAMP_QUAT = 16};
static inline int axrpuck_stamp_read(const uint32_t pixels[AXRPUCK_STAMP_PIXELS], uint32_t render[4], uint64_t *ns) {
    uint8_t raw[AXRPUCK_STAMP_BYTES];
    uint32_t head[2], sum, crc = 0xffffffffu;
    for (unsigned i = 0; i < AXRPUCK_STAMP_BYTES; ++i) {
        raw[i] = 0;
        for (unsigned b = 0; b < 8; ++b) raw[i] = (uint8_t)(raw[i] << 1 | (pixels[i * 8 + b] >> 15 & 1));  /* green, at least half */
    }
    __builtin_memcpy(head, raw, 8);
    if (head[0] != AXRPUCK_STAMP_MAGIC || head[1] != AXRPUCK_STAMP_VERSION) return 0;
    for (unsigned i = 0; i < AXRPUCK_STAMP_BYTES - 4; ++i) {
        crc ^= raw[i];
        for (unsigned b = 0; b < 8; ++b) crc = crc & 1 ? crc >> 1 ^ 0xedb88320u : crc >> 1;
    }
    __builtin_memcpy(&sum, raw + AXRPUCK_STAMP_BYTES - 4, 4);
    if (sum != ~crc) return 0;
    __builtin_memcpy(render, raw + AXRPUCK_STAMP_QUAT, 16);
    __builtin_memcpy(ns, raw + 8, 8);
    return 1;
}

/* Which picture buffer is where, in one word: on screen, flushed for the next refresh, drawn and waiting (0xff: none). Buffer 0 is the
 * boot framebuffer, which is only shown before the first flip. The display driver draws into a buffer that is in none of the three
 * places, and the pose thread moves it on together with the header of its pose. */
enum {AXRPUCK_PICTURES = 5, AXRPUCK_NO_PICTURE = 0xff, AXRPUCK_FLIP_START = 0xffff00};
static inline unsigned axrpuck_flip_shown(uint32_t at) {return at & 0xff;}
static inline unsigned axrpuck_flip_next(uint32_t at) {return at >> 8 & 0xff;}
static inline unsigned axrpuck_flip_ready(uint32_t at) {return at >> 16 & 0xff;}
/* The buffer to draw into, the one that was drawn longest ago first. */
static inline unsigned axrpuck_flip_free(uint32_t at, unsigned last) {
    unsigned n = last;
    do n = n % (AXRPUCK_PICTURES - 1) + 1; while (n == axrpuck_flip_shown(at) || n == axrpuck_flip_next(at) || n == axrpuck_flip_ready(at));
    return n;
}
/* Drawn. One that was still waiting is dropped: the newer picture replaces it. */
static inline uint32_t axrpuck_flip_drawn(uint32_t at, unsigned n) {return (at & 0xffff) | n << 16;}
/* The last flush was taken: what it brought is on screen. */
static inline uint32_t axrpuck_flip_taken(uint32_t at) {
    if (axrpuck_flip_next(at) == AXRPUCK_NO_PICTURE) return at;
    return axrpuck_flip_next(at) | (uint32_t)AXRPUCK_NO_PICTURE << 8 | (at & 0xff0000);
}
/* After that, for the next flush: what waits goes with it. */
static inline uint32_t axrpuck_flip_send(uint32_t at) {
    return axrpuck_flip_shown(at) | axrpuck_flip_ready(at) << 8 | (uint32_t)AXRPUCK_NO_PICTURE << 16;
}
#endif
