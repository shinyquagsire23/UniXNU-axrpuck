/* SPDX-License-Identifier: MIT
 * Sound for the USB microphone (Dwc3.h): 48 kHz, 16 bit, one channel. One writer, on its own clock and in pieces of any size, and one reader, on
 * the bus's. The reader keeps a distance and corrects the clocks' drift with 191 or 193 samples for a piece of 192. Neither waits. */
#ifndef DWC3_MIC_RING_H
#define DWC3_MIC_RING_H
#include <stdint.h>
#define MIC_RING_SAMPLES 8192u             /* a power of two; 170 ms */
#define MIC_RING_PIECE 192u                /* 4 ms */
/* The distance is 20 ms at first. A gap that is over within 0.3 s was a late writer: 10 ms more for the rest of this recording. */
#define MIC_RING_DISTANCE 960u
#define MIC_RING_MORE 480u
#define MIC_RING_MOST 2400u
#define MIC_RING_SOON 75u                  /* pieces */
struct mic_ring {
    int16_t data[MIC_RING_SAMPLES];
    uint32_t written;                      /* the writer's */
    uint32_t at, playing, starts, dry;     /* the reader's */
    uint32_t distance, quiet;              /* pieces of silence since it ran dry */
    int32_t average, slew;
};
/* A ring that nobody reads is written over. */
static inline void mic_ring_put(struct mic_ring *r, const int16_t *in, uint32_t n)
{
    const uint32_t at = r->written;
    uint32_t i;
    for (i = 0; i < n; i++) r->data[(at + i) % MIC_RING_SAMPLES] = in[i];
    __atomic_store_n(&r->written, at + n, __ATOMIC_RELEASE);
}
/* One piece; silence while nobody writes. */
static inline void mic_ring_take(struct mic_ring *r, int16_t out[MIC_RING_PIECE])
{
    const uint32_t written = __atomic_load_n(&r->written, __ATOMIC_ACQUIRE);
    uint32_t fill = written - r->at, take, i;
    int32_t off;
    if (fill > MIC_RING_SAMPLES - 2048u) { r->at = written; r->playing = 0; fill = 0; }
    if (r->distance < MIC_RING_DISTANCE || r->distance > MIC_RING_MOST || (!r->playing && r->quiet == MIC_RING_SOON)) r->distance = MIC_RING_DISTANCE;
    if (!r->playing && fill >= r->distance) {
        r->playing = 1; r->starts++; r->slew = 0;
        r->at = written - r->distance; fill = r->distance;
        r->average = (int32_t)(fill * 256u);
    }
    if (r->playing && fill < MIC_RING_PIECE + 2u) {
        r->playing = 0; r->dry++; r->quiet = 0; r->at = written;
        if (r->distance < MIC_RING_MOST) r->distance += MIC_RING_MORE;
    }
    if (!r->playing) {
        r->quiet++;
        for (i = 0; i < MIC_RING_PIECE; i++) out[i] = 0;
        return;
    }
    /* Sums in unsigned: a kernel's checked arithmetic calls for handlers that are not there. */
    r->average = (int32_t)((uint32_t)r->average + (uint32_t)((int32_t)(fill * 256u - (uint32_t)r->average) / 128));
    off = (int32_t)((uint32_t)(r->average / 256) - r->distance);
    if (off > 384) r->slew = 1;
    else if (off < -384) r->slew = -1;
    else if ((r->slew > 0 && off < 96) || (r->slew < 0 && off > -96)) r->slew = 0;
    take = MIC_RING_PIECE + (uint32_t)r->slew;
    for (i = 0; i < MIC_RING_PIECE; i++) {
        const uint32_t place = i * take, whole = r->at + place / MIC_RING_PIECE;
        const int32_t part = (int32_t)(place % MIC_RING_PIECE), a = r->data[whole % MIC_RING_SAMPLES], b = r->data[(whole + 1u) % MIC_RING_SAMPLES];
        out[i] = (int16_t)((a * ((int32_t)MIC_RING_PIECE - part) + b * part) / (int32_t)MIC_RING_PIECE);
    }
    r->at += take;
}
#endif
