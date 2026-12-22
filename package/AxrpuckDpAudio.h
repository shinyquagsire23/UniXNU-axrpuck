/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef AXRPUCK_DP_AUDIO_H
#define AXRPUCK_DP_AUDIO_H
class IOBufferMemoryDescriptor;
/* The sound ring (AxrpuckAudioRing.h) for the plug-in's service, or null without dpaud=1 or 2. Not retained. */
extern "C" IOBufferMemoryDescriptor *axrpuck_dp_audio_ring(void);
#endif
