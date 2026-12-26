// SPDX-License-Identifier: BSD-2-Clause-Patent
// The glasses' tracking cameras (USB interfaces 3 and 4, UVC 1.00 over bulk): puts pictures together from the stream and reads the line of
// times under them. Protocol from the user's own Monado driver for these glasses (xreal_aura/uvc/aura_uvc_stream.h, aura_shared.c).
// One picture is 640 x 1026 bytes, 8 bits a pixel: the left camera's 512 lines, the right one's 512, and two lines of which the first
// starts (at 0 or 4) with 0xdeadbeaf, u32 count, and at +20 u64 start of the exposure and +28 u64 its length, ns of the glasses' clock.
// The colour camera (interfaces 1 and 2) has the same stream of compressed pictures, each as long as it is.
// No C library: this runs in the kernel, and in tests/camera_host.c.
#pragma once
#include <stdint.h>

enum {AXRPUCK_CAMERA_WIDTH = 640, AXRPUCK_CAMERA_HEIGHT = 512, AXRPUCK_CAMERA_PIXELS = 640 * 1024, AXRPUCK_CAMERA_BYTES = 640 * 1026};

struct AxrpuckCameraStream {
    uint32_t payload;       // the negotiated longest payload
    uint32_t inPayload;     // bytes of the current payload already seen, its header included
    uint32_t length;        // bytes of the current picture
    uint32_t exact, room;   // bytes of every picture, 0 when they are compressed; the most there may be
    uint32_t done;          // bytes of the last whole picture
    uint8_t toggle, started, bad, last;     // last: this payload ends the picture
    uint32_t good, broken;  // pictures
};
struct AxrpuckCameraTimes {uint64_t ns, exposure; uint32_t count;};   // ns: the middle of the exposure, their clock

static inline void axrpuck_camera_reset(struct AxrpuckCameraStream *s, uint32_t payload) {
    __builtin_memset(s, 0, sizeof *s);
    s->payload = payload;
    s->exact = s->room = AXRPUCK_CAMERA_BYTES;
}
static inline void axrpuck_color_reset(struct AxrpuckCameraStream *s, uint32_t payload, uint32_t room) {
    axrpuck_camera_reset(s, payload);
    s->exact = 0;
    s->room = room;
}
// 1 when the picture is whole; the next one starts empty either way.
static inline int axrpuck_camera_end(struct AxrpuckCameraStream *s) {
    const int whole = !s->bad && (s->exact ? s->length == s->exact : s->length != 0);
    s->done = s->length;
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
                s->last = (info & 2) != 0;
                skip = header;
            }
        }
        const uint32_t data = left - skip;
        if (s->length + data > s->room) s->bad = 1;
        if (!s->bad) {
            __builtin_memcpy(*picture + s->length, bytes + at + skip, data);
            s->length += data;
        }
        at += left;
        s->inPayload += left;
        const int ended = s->inPayload == s->payload || (at == count && count < asked);     // a short transfer ends the payload
        if (ended) s->inPayload = 0;
        if (s->exact ? !s->bad && s->length == s->exact : ended && s->last) {
            s->last = 0;
            if (axrpuck_camera_end(s)) whole(context);
        }
    }
    if (count < asked) {
        s->inPayload = 0;                         // an empty transfer too, when the payload filled the ones before
        if (!s->exact && s->last) {
            s->last = 0;
            if (axrpuck_camera_end(s)) whole(context);
        }
    }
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

// What kern.axrpuck_color gives: a picture as the colour camera compressed it, followed by its bytes. A number left out in `count` was
// lost, and HEVC pictures after it may need it. Writing an AxrpuckColorAsk in the same call chooses what the camera sends.
enum {AXRPUCK_COLOR_MAGIC = 0x31544341, AXRPUCK_COLOR_ROOM = 1536 * 1024};
struct AxrpuckColorAsk {uint8_t format, frame; uint16_t rate;};     // numbers of the USB descriptors: 1, 1 is HEVC with 2016 x 1512; 2, 1 MJPEG with 1920 x 1080
struct AxrpuckColorHead {
    uint32_t magic, bytes, count;
    struct AxrpuckColorAsk is;
    uint64_t arrived, ns;   // mach_absolute_time in ns; ns: the middle of the exposure of the middle row, 0 when the camera did not say
    uint32_t exposure, gain;    // us, and in hundredths
    float head[4];          // our head tracker's orientation at ns (all 0: none), as in kern.axrpuck_head
};
// Behind each HEVC picture the camera puts 128 bytes: 0xdeadbeaf, u32 count, width, height, width, u64 start of the exposure (their clock)
// and its length, ns, u32 gain in hundredths, ..., 0xcafebeaf. The first pictures after it was switched on are 128 zeroes.
enum {AXRPUCK_COLOR_RECORD = 128, AXRPUCK_COLOR_ROWS_NS = 14683032, AXRPUCK_COLOR_LATE_NS = 2400000};    // factory calibration: the shutter's way down the rows
struct AxrpuckColorTimes {uint64_t ns; uint32_t exposure, gain;};
static inline int axrpuck_color_times(const uint8_t *picture, uint32_t bytes, struct AxrpuckColorTimes *out) {
    uint32_t mark, end;
    uint64_t exposure;
    if (bytes <= AXRPUCK_COLOR_RECORD) return 0;
    const uint8_t *const record = picture + bytes - AXRPUCK_COLOR_RECORD;
    __builtin_memcpy(&mark, record, 4);
    __builtin_memcpy(&end, record + 124, 4);
    __builtin_memcpy(&out->ns, record + 20, 8);
    __builtin_memcpy(&exposure, record + 28, 8);
    __builtin_memcpy(&out->gain, record + 36, 4);
    if (mark != 0xdeadbeafu || end != 0xcafebeafu || !out->ns || exposure > 1000000000u) return 0;
    out->ns += AXRPUCK_COLOR_LATE_NS + exposure / 2 + AXRPUCK_COLOR_ROWS_NS / 2;
    out->exposure = (uint32_t)(exposure / 1000);
    return 1;
}

// kern.axrpuck_room: the colour camera's decoded picture on its way to the compositor (xr/AxrpuckRoom.h), which puts it behind recorded
// pictures. Only the part an eye sees: BGRA, AXRPUCK_ROOM_HIGH rows from (AXRPUCK_ROOM_LEFT, AXRPUCK_ROOM_TOP) of 2016 x 1512, behind one
// row that begins with the head.
enum {AXRPUCK_ROOM_PICTURE = 0x43495052, AXRPUCK_ROOM_LEFT = 328, AXRPUCK_ROOM_TOP = 311, AXRPUCK_ROOM_WIDE = 1344, AXRPUCK_ROOM_HIGH = 896,
      AXRPUCK_ROOM_ROW = AXRPUCK_ROOM_WIDE * 4, AXRPUCK_ROOM_BYTES = AXRPUCK_ROOM_ROW * (AXRPUCK_ROOM_HIGH + 1)};
struct AxrpuckRoomHead {
    uint32_t magic, count;  // count: of those the camera took since it went on, not all at its first start: 12 and more have the right exposure
    uint64_t ns;            // as in AxrpuckColorHead, and the head's orientation then
    float head[4];
};
