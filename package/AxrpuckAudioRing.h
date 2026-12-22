/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The sound ring between visionOS's audio server plug-in (hal/AxrpuckAudio, the writer) and the DisplayPort audio driver
 * (AxrpuckDpAudio.cpp, the reader): 48 kHz, 16-bit, stereo. The writer runs on the host's clock and the reader on the DisplayPort
 * link's, so the reader holds a distance to the writer and corrects its drift by taking 479 or 481 frames for a period of 480. One
 * writer thread, one reader thread; neither waits. The mapping is writable by the plug-in, so the reader trusts nothing in it: its own
 * position is private and every index is masked. */
#ifndef AXRPUCK_AUDIO_RING_H
#define AXRPUCK_AUDIO_RING_H
#include <stdint.h>

#define AX_RING_MAGIC 0x41585252u          /* 'AXRR' */
#define AX_RING_FRAMES 16384u              /* a power of two; 341 ms */
#define AX_RING_CHANNELS 2u
#define AX_RING_PERIOD 480u                /* 10 ms */
#define AX_RING_TARGET 1920u               /* the reader's distance behind the writer; the I/O thread is up to 15 ms late */
#define AX_RING_DATA_OFFSET 4096u
#define AX_RING_BYTES (AX_RING_DATA_OFFSET + AX_RING_FRAMES * AX_RING_CHANNELS * 2u)

typedef struct {
    uint32_t magic, frames, channels, rate;
    uint64_t written;                      /* frames written so far, by the plug-in; never goes back */
} AxRing;

static inline int16_t *axRingSamples(AxRing *ring) {return (int16_t *)(void *)((uint8_t *)ring + AX_RING_DATA_OFFSET);}

#ifndef KERNEL
/* The plug-in's side: interleaved stereo Float32. */
static inline void axRingWrite(AxRing *ring, const float *samples, uint32_t frames) {
    int16_t *data = axRingSamples(ring);
    const uint64_t at = __atomic_load_n(&ring->written, __ATOMIC_RELAXED);
    for (uint32_t i = 0; i < frames; i++) {
        for (uint32_t c = 0; c < AX_RING_CHANNELS; c++) {
            const float v = samples[i * AX_RING_CHANNELS + c];
            data[((at + i) & (AX_RING_FRAMES - 1)) * AX_RING_CHANNELS + c] =
                (int16_t)(v >= 1.0f ? 32767.0f : v > -1.0f ? v * 32767.0f : v <= -1.0f ? -32767.0f : 0.0f);   /* 0 for a NaN */
        }
    }
    __atomic_store_n(&ring->written, at + frames, __ATOMIC_RELEASE);
}
#endif

/* The driver's side. */
typedef struct {
    uint64_t at;                           /* the next frame to take */
    int32_t average;                       /* the smoothed distance to the writer, frames * 256 */
    int32_t slew;                          /* -1, 0 or 1 frame a period */
    uint32_t playing;
    uint32_t starts, dry, jumps, slewed;   /* counters: sound began, ran out, position reset, periods stretched or squeezed */
} AxRingReader;

/* Fills out with one period and returns 1 when it holds sound, 0 for silence. */
static inline int axRingTake(AxRingReader *r, const AxRing *ring, const int16_t *data, int16_t *out) {
    const uint64_t written = __atomic_load_n(&ring->written, __ATOMIC_ACQUIRE);
    uint64_t fill = written - r->at;
    for (uint32_t i = 0; i < AX_RING_PERIOD * AX_RING_CHANNELS; i++) out[i] = 0;
    if (written < r->at || fill > AX_RING_FRAMES - 2 * AX_RING_PERIOD) {   /* overrun, or the writer started over */
        if (r->playing) r->jumps++;
        r->playing = 0;
        r->at = written;
        return 0;
    }
    if (!r->playing) {
        if (fill < AX_RING_TARGET) return 0;
        r->at = written - AX_RING_TARGET;
        fill = AX_RING_TARGET;
        r->average = (int32_t)(AX_RING_TARGET * 256);
        r->slew = 0;
        r->playing = 1;
        r->starts++;
    }
    r->average += ((int32_t)fill * 256 - r->average) / 64;
    const int32_t off = r->average / 256 - (int32_t)AX_RING_TARGET;
    if (off > 240) r->slew = 1;
    else if (off < -240) r->slew = -1;
    else if ((r->slew > 0 && off < 60) || (r->slew < 0 && off > -60)) r->slew = 0;
    const uint32_t take = (uint32_t)((int32_t)AX_RING_PERIOD + r->slew);
    if (fill < take + 1) {                 /* the writer stopped or is late: what is left, then silence until it has caught up */
        for (uint32_t i = 0; i < fill && i < AX_RING_PERIOD; i++)
            for (uint32_t c = 0; c < AX_RING_CHANNELS; c++)
                out[i * AX_RING_CHANNELS + c] = data[((r->at + i) & (AX_RING_FRAMES - 1)) * AX_RING_CHANNELS + c];
        r->at = written;
        r->playing = 0;
        r->dry++;
        return fill != 0;
    }
    for (uint32_t i = 0; i < AX_RING_PERIOD; i++) {
        const uint32_t position = i * take, whole = position / AX_RING_PERIOD;
        const int32_t part = (int32_t)(position % AX_RING_PERIOD);
        for (uint32_t c = 0; c < AX_RING_CHANNELS; c++) {
            const int32_t a = data[((r->at + whole) & (AX_RING_FRAMES - 1)) * AX_RING_CHANNELS + c];
            const int32_t b = data[((r->at + whole + 1) & (AX_RING_FRAMES - 1)) * AX_RING_CHANNELS + c];
            out[i * AX_RING_CHANNELS + c] = (int16_t)((a * ((int32_t)AX_RING_PERIOD - part) + b * part) / (int32_t)AX_RING_PERIOD);
        }
    }
    r->at += take;
    if (r->slew) r->slewed++;
    return 1;
}
#endif
