/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The sound of the DisplayPort input (AxrpuckDpInSound.cpp). */
#ifndef AXRPUCK_DPIN_SOUND_H
#define AXRPUCK_DPIN_SOUND_H
class IOBufferMemoryDescriptor;
void axrpuck_dpin_sound_start(void);
/* Whether the source sends sound that this driver takes: 48 kHz, stereo. */
void axrpuck_dpin_sound(bool on);
/* The ring for the app, or null. Not retained. */
IOBufferMemoryDescriptor *axrpuck_dpin_sound_ring(void);
#endif
