// SPDX-License-Identifier: BSD-2-Clause-Patent
// The glasses' tracking cameras (USB interfaces 3 and 4, UVC 1.00 over bulk): puts pictures together from the stream and reads the line of
// times under them. Protocol from the user's own Monado driver for these glasses (xreal_aura/uvc/aura_uvc_stream.h, aura_shared.c).
// One picture is 640 x 1026 bytes, 8 bits a pixel: the left camera's 512 lines, the right one's 512, and two lines of which the first
// starts (at 0 or 4) with 0xdeadbeaf, u32 count, and at +20 u64 start of the exposure and +28 u64 its length, ns of the glasses' clock.
// No C library: this runs in the kernel, and in tests/camera_host.c.
#pragma once
#include <stdint.h>

enum {AXRPUCK_CAMERA_WIDTH = 640, AXRPUCK_CAMERA_HEIGHT = 512, AXRPUCK_CAMERA_PIXELS = 640 * 1024, AXRPUCK_CAMERA_BYTES = 640 * 1026};

struct AxrpuckCameraStream {
    uint32_t payload;       // the negotiated longest payload
    uint32_t inPayload;     // bytes of the current payload already seen, its header included
    uint32_t length;        // bytes of the current picture
    uint8_t toggle, started, bad;
    uint32_t good, broken;  // pictures
};
struct AxrpuckCameraTimes {uint64_t ns, exposure; uint32_t count;};   // ns: the middle of the exposure, their clock

static inline void axrpuck_camera_reset(struct AxrpuckCameraStream *s, uint32_t payload) {
    __builtin_memset(s, 0, sizeof *s);
    s->payload = payload;
}
// 1 when the picture is whole; the next one starts empty either way.
static inline int axrpuck_camera_end(struct AxrpuckCameraStream *s) {
    const int whole = !s->bad && s->length == AXRPUCK_CAMERA_BYTES;
    if (whole) ++s->good;
    else if (s->length || s->bad) ++s->broken;
    s->length = 0;
    s->bad = 0;
    return whole;
}
// One finished transfer of `count` bytes out of `asked`. Calls whole(context) each time the picture at *picture is complete; it may
// point *picture at another buffer for the next one. A payload is a header of 2-12 bytes and data, and ends with a short
// transfer or at the negotiated length, so it may span transfers.
static inline void axrpuck_camera_transfer(struct AxrpuckCameraStream *s, uint8_t **picture, const uint8_t *bytes, uint32_t count,
                                           uint32_t asked, void (*whole)(void *), void *context) {
    uint32_t at = 0;
    while (at < count) {
        uint32_t left = s->payload - s->inPayload;
        if (left > count - at) left = count - at;
        uint32_t skip = 0;
        if (!s->inPayload) {
            const uint32_t header = bytes[at];
            if (left < 2 || header < 2 || header > 12 || header > left || !(bytes[at + 1] & 0x80)) {
                s->bad = 1;                       // out of step: wait for the next payload
            } else {
                const uint8_t info = bytes[at + 1];
                if (s->started && (info & 1) != s->toggle && axrpuck_camera_end(s)) whole(context);
                s->toggle = info & 1;
                s->started = 1;
                if (info & 0x40) s->bad = 1;
                skip = header;
            }
        }
        const uint32_t data = left - skip;
        if (s->length + data > AXRPUCK_CAMERA_BYTES) s->bad = 1;
        if (!s->bad) {
            __builtin_memcpy(*picture + s->length, bytes + at + skip, data);
            s->length += data;
        }
        at += left;
        s->inPayload += left;
        if (s->inPayload == s->payload) s->inPayload = 0;
        if (!s->bad && s->length == AXRPUCK_CAMERA_BYTES && axrpuck_camera_end(s)) whole(context);
    }
    if (count < asked) s->inPayload = 0;          // the short transfer ended the payload
}
static inline int axrpuck_camera_times(const uint8_t *picture, struct AxrpuckCameraTimes *out) {
    const uint8_t *line = picture + AXRPUCK_CAMERA_PIXELS;
    uint32_t mark;
    __builtin_memcpy(&mark, line, 4);
    if (mark != 0xdeadbeafu) {
        line += 4;
        __builtin_memcpy(&mark, line, 4);
        if (mark != 0xdeadbeafu) return 0;
    }
    __builtin_memcpy(&out->count, line + 4, 4);
    __builtin_memcpy(&out->ns, line + 20, 8);
    __builtin_memcpy(&out->exposure, line + 28, 8);
    if (!out->ns) return 0;
    out->ns += out->exposure && out->exposure <= 33333333u ? out->exposure / 2 : 1900000u;   // the factory's own value
    return 1;
}

// What kern.axrpuck_camera gives the tracking program, followed by the two cameras' AXRPUCK_CAMERA_PIXELS: a picture and the IMU's samples
// since the last one. Times in ns of mach_absolute_time; the samples as the glasses send them (rad/s, m/s^2, the IMU's own axes).
enum {AXRPUCK_CAMERA_MAGIC = 0x31435841, AXRPUCK_CAMERA_SAMPLES = 512};
struct AxrpuckCameraSample {uint64_t ns; float gyro[3], accel[3];};
struct AxrpuckCameraHead {
    uint32_t magic, samples, lostSamples, count;    // count: the camera's own number of the picture
    uint64_t ns, exposure;
    float head[4];                                  // our head tracker's orientation then (all 0: none), as in kern.axrpuck_head
    struct AxrpuckCameraSample sample[AXRPUCK_CAMERA_SAMPLES];
};
