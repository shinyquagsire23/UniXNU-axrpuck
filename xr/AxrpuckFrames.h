/*
 * When wakeboardd's frames begin. For a display that is not a headset's own (V201) wakeboardd counts frames on a timer of its own
 * (rt_v201_vsync_queue_dequeue): 60 Hz, or hmd.compositor.fps, from whenever it was switched on. Next to a panel at 90 Hz a frame then
 * begins anywhere in a refresh, and with little time left wakeboardd skips it: 90 pictures a second while the two are well apart, 45 a
 * minute later. These frames begin with the panel's refreshes (kern.axrpuck_refresh).
 */
#ifndef AXRPUCK_FRAMES_H
#define AXRPUCK_FRAMES_H
#include <stdbool.h>
#include <stdint.h>

/* kern.axrpuck_refresh: a refresh's start, the length of one in 1/65536, and how long before a refresh its frame begins. */
typedef struct { uint64_t start, length, early; } axr_refresh_t;

/* What wakeboardd's dequeue fills in, twice: the frame that starts next and the one after it. */
typedef struct { uint64_t frame, frame_again, absolute, continuous, length; } axr_vsync_t;

typedef struct {
    axr_refresh_t at;       /* the last one heard of */
    uint64_t number;        /* its frame's number; 0: none yet */
    uint64_t last;          /* the last frame handed out */
} axr_frames_t;

/* A newer refresh: its number is as many up as whole refreshes of the old length have gone by, because that is how the frames since then were
 * counted. (By the new length, ten seconds at 72 a second became 40 frames of 4 a second, and wakeboardd waited three minutes for the next.) */
static inline void axr_frames_heard(axr_frames_t *f, const axr_refresh_t *now) {
    if (now->start <= now->early || now->length < 65536) return;
    if (f->number != 0) {
        if (now->start <= f->at.start) return;
        const unsigned __int128 gone = (unsigned __int128)(now->start - f->at.start) << 16;
        f->number += (uint64_t)((gone + f->at.length / 2) / f->at.length);
    }
    f->at = *now;
}

/* When the frame n after the last refresh heard of begins, rounded up: a wait until then ends within that frame. */
static inline uint64_t axr_frames_begin(const axr_frames_t *f, uint64_t n) {
    return f->at.start - f->at.early + (uint64_t)(((unsigned __int128)n * f->at.length + 65535) >> 16);
}

/* At `now`: fills in the next frame and the one after it and returns 0, or returns the time to wait for when the next one has been handed
 * out already (then ask again). `last` is the last frame wakeboardd had from its own timer: the count goes on from there.
 * `continuous`: mach_continuous_time less mach_absolute_time. */
static inline uint64_t axr_frames_next(axr_frames_t *f, uint64_t now, uint64_t last, uint64_t continuous, axr_vsync_t *next, axr_vsync_t *after) {
    const uint64_t from = f->at.start - f->at.early;
    const uint64_t gone = now > from ? (uint64_t)(((unsigned __int128)(now - from) << 16) / f->at.length) : 0;
    if (f->number == 0) {
        f->number = last > gone ? last - gone : 1;
        f->last = last;
    }
    if (f->last > f->number + gone + 2) f->number = f->last - gone;      /* never a wait for more than the next one */
    if (f->number + gone + 1 <= f->last) return axr_frames_begin(f, f->last - f->number);
    axr_vsync_t *const out[2] = { next, after };
    for (uint64_t i = 0; i < 2; i++) {
        out[i]->frame = out[i]->frame_again = f->number + gone + 1 + i;
        out[i]->absolute = axr_frames_begin(f, gone + 1 + i);
        out[i]->continuous = out[i]->absolute + continuous;
        out[i]->length = (f->at.length + 32768) >> 16;
    }
    f->last = next->frame;
    return 0;
}

/* When a picture begun at `now` is lit, halfway down the panel: it is done about 4 ms later, on screen from the next refresh if that is
 * before the kernel sends the buffers for it (AxrpuckDp.cpp: 1.7 ms before the refresh), else from the one after. milli: a millisecond's
 * 1/1000 (ns for a million ticks). Without a refresh: 20 ms on. */
static inline uint64_t axr_frames_light(const axr_refresh_t *at, uint64_t now, uint64_t ns_per_million) {
    const uint64_t ms = (1000000ull * 1000000 + ns_per_million / 2) / ns_per_million;
    const uint64_t done = now + 4 * ms;
    if (!at->start || done < at->start) return now + 20 * ms;
    const uint64_t length = at->length >> 16, cut = 17 * ms / 10;
    const uint64_t gone = (uint64_t)(((unsigned __int128)(done - at->start) << 16) / at->length);
    uint64_t start = at->start + (uint64_t)(((unsigned __int128)gone * at->length) >> 16);
    if (done - start > length - cut) start += length;
    return start + length + length / 2;
}
#endif
