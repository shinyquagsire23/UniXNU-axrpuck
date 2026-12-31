/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The plug-in's side of the microphones' ring (package/AxrpuckMicRing.h): four channels at 16 kHz on the USB clock become one at 48 kHz on
 * the host's. One reader thread, which never waits. */
#ifndef AXRPUCK_MIC_READER_H
#define AXRPUCK_MIC_READER_H
#include <stdatomic.h>
#include "AxrpuckMicRing.h"

#define AX_MIC_TAPS 32
#define AX_MIC_PHASES 96
/* Frames of 16 kHz kept beyond what one read takes, for a USB period and a late I/O thread: 12 ms at first. A gap that is over within 0.3 s was a late
 * one of them: 6 ms more for the rest of this recording. */
#define AX_MIC_SLACK 192.0
#define AX_MIC_SLACK_MORE 96.0
#define AX_MIC_SLACK_MOST 480.0

typedef struct {
    float table[AX_MIC_PHASES + 1][AX_MIC_TAPS];
    float weight[AX_MIC_CHANNELS];
    _Atomic float gain;
    double at;                             /* the frame of the ring the next output frame lies at */
    double average, room, slack;           /* the smoothed distance to the writer, and the wanted one with its reserve */
    uint64_t dryAt;                        /* `frames` when it last ran dry */
    int playing, waiting;
    uint64_t frames;                       /* 48 kHz frames read, and the ones of them that were silence for want of data */
    uint64_t silent;
    uint32_t starts, dry;
    float peak;
} AxMicReader;

void axMicReaderInit(AxMicReader *r, const float weight[AX_MIC_CHANNELS]);
/* Before each start of the stream: takes the counters back and waits for new sound. */
void axMicReaderStart(AxMicReader *r);
/* Fills `out` with `frames` frames of `channels` equal channels; what is missing is silence. */
void axMicRead(AxMicReader *r, AxMicRing *ring, float *out, uint32_t frames, uint32_t channels);
#endif
