/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The microphones' ring between the glasses' USB driver (AxrpuckGlassesUsb.cpp, the writer) and visionOS's audio server plug-in
 * (hal/AxrpuckAudio, the reader): 16 kHz, 16-bit, the four channels as they come. The microphones are on only while somebody reads: the reader
 * writes the time into `wanted` again and again, and the driver closes the interface AX_MIC_LINGER_NS after the last time. The mapping is
 * writable by the plug-in, so the driver keeps its own count and reads nothing else from it. */
#ifndef AXRPUCK_MIC_RING_H
#define AXRPUCK_MIC_RING_H
#include <stdint.h>

#define AX_MIC_MAGIC 0x4158524du           /* 'AXRM' */
#define AX_MIC_FRAMES 8192u                /* a power of two; half a second */
#define AX_MIC_CHANNELS 4u
#define AX_MIC_RATE 16000u
#define AX_MIC_DATA_OFFSET 4096u
#define AX_MIC_BYTES (AX_MIC_DATA_OFFSET + AX_MIC_FRAMES * AX_MIC_CHANNELS * 2u)
#define AX_MIC_LINGER_NS 500000000ull

typedef struct {
    uint32_t magic, frames, channels, rate;
    uint64_t written;                      /* frames written so far, by the driver; never goes back */
    uint64_t wanted;                       /* mach_absolute_time in ns, by the reader */
} AxMicRing;

static inline int16_t *axMicSamples(AxMicRing *ring) {return (int16_t *)(void *)((uint8_t *)ring + AX_MIC_DATA_OFFSET);}
static inline int axMicWanted(uint64_t wanted, uint64_t now) {return wanted && now < wanted + AX_MIC_LINGER_NS && wanted < now + AX_MIC_LINGER_NS;}
/* The driver's side: one USB packet, whole frames only. Returns the new count. */
static inline uint64_t axMicWrite(AxMicRing *ring, uint64_t at, const int16_t *in, uint32_t frames) {
    int16_t *const data = axMicSamples(ring);
    for (uint32_t i = 0; i < frames; i++)
        for (uint32_t c = 0; c < AX_MIC_CHANNELS; c++) data[((at + i) & (AX_MIC_FRAMES - 1)) * AX_MIC_CHANNELS + c] = in[i * AX_MIC_CHANNELS + c];
    __atomic_store_n(&ring->written, at + frames, __ATOMIC_RELEASE);
    return at + frames;
}

/* What the channels are, without keeping any sound (mic-test=1): energies, products of two channels and peaks over a stretch. */
typedef struct {uint64_t frames; int64_t sum[AX_MIC_CHANNELS], product[AX_MIC_CHANNELS][AX_MIC_CHANNELS]; uint32_t peak[AX_MIC_CHANNELS];} AxMicLevels;
static inline void axMicMeasure(AxMicLevels *l, const int16_t *in, uint32_t frames) {
    for (uint32_t i = 0; i < frames; i++, in += AX_MIC_CHANNELS)
        for (uint32_t c = 0; c < AX_MIC_CHANNELS; c++) {
            const uint32_t size = (uint32_t)(in[c] < 0 ? -(int32_t)in[c] : in[c]);
            if (size > l->peak[c]) l->peak[c] = size;
            l->sum[c] += in[c];
            for (uint32_t d = c; d < AX_MIC_CHANNELS; d++) l->product[c][d] += (int32_t)in[c] * in[d];
        }
    l->frames += frames;
}
#endif
