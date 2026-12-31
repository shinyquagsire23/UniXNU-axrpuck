/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Between the kernel's AxrpuckAudio service (AxrpuckAudio.cpp) and visionOS's audio server plug-in (hal/AxrpuckAudio). */
#ifndef AXRPUCK_AUDIO_ABI_H
#define AXRPUCK_AUDIO_ABI_H

#define AXRPUCK_AUDIO_CLASS "AxrpuckAudio"

enum {
    /* Scalar input: the address in the caller of CoreAudio's host clock frequency constant (24000000.0, the timer of Apple's chips).
     * The service sets it to this board's timer frequency. */
    kAxrpuckAudioSetHostClock = 0,
    /* Structure input: up to AXRPUCK_AUDIO_LOG_BYTES of text, printed as one kernel console line. */
    kAxrpuckAudioLog = 1,
};

#define AXRPUCK_AUDIO_LOG_BYTES 240u

/* Memory type: the sound ring of AxrpuckAudioRing.h, which goes out over DisplayPort. Not there without the boot argument dpaud: the
 * plug-in is a null sink then. */
#define AXRPUCK_AUDIO_MEMORY_RING 1u
/* The microphones' ring of AxrpuckMicRing.h. Not there before the glasses' USB driver has started. */
#define AXRPUCK_AUDIO_MEMORY_MIC 2u

#endif
