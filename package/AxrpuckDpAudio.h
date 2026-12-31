/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef AXRPUCK_DP_AUDIO_H
#define AXRPUCK_DP_AUDIO_H
#include <stdint.h>
class IOBufferMemoryDescriptor;
/* The sound ring (AxrpuckAudioRing.h) for the plug-in's service, or null without dpaud=1 or 2. Not retained. */
extern "C" IOBufferMemoryDescriptor *axrpuck_dp_audio_ring(void);
/* The glasses' microphones (AxrpuckMicRing.h), or null before their USB driver has started. Not retained. */
extern "C" IOBufferMemoryDescriptor *axrpuck_mic_ring(void);
/* The DSP's audio channel and memory for the DisplayPort input's sound (AxrpuckDpInSound.cpp), which shares both with the sound output. Its answers
 * come back to this port of our side. */
constexpr uint32_t kDpInSoundPort = 0x2002;
constexpr uint32_t kDpInSoundBytes = 16384;
/* True once the DSP's audio framework is ready and the memory is mapped: the buffer here and its address there. Waits for neither. */
bool axrpuck_dsp_sound(uint8_t **buffer, uint64_t *address);
bool axrpuck_dsp_sound_send(const uint8_t *packet, uint32_t length);
/* Called on the DSP's thread for each packet to kDpInSoundPort: copy and wake. */
void axrpuck_dpin_sound_answer(const uint8_t *packet, uint32_t length);
void axrpuck_dsp_clean(const void *p, size_t bytes);
#endif
