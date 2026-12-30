/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef AXRPUCK_DPIN_CAMERA_H
#define AXRPUCK_DPIN_CAMERA_H
#include "NiobeCamera.h"
#ifdef __cplusplus
#include <stdint.h>
#endif
/* 0 or an errno below 0. Thread context, one caller; the bridge must have power for the last two. */
int axrpuck_dpin_camera_on(void);
int axrpuck_dpin_look(struct lt7911_picture *picture);
int axrpuck_dpin_mipi(bool on);
/* The bridge's DPCD 0x100, 0x101, 0x202, 0x203 and 0x204: link rate, lanes, their status, alignment. */
enum {AXRPUCK_DPIN_LINK = 5};
int axrpuck_dpin_link(uint8_t state[AXRPUCK_DPIN_LINK]);
/* The receiver into its ring of pictures, 1920x1080 in U Y V Y bytes. start: with the bridge's pixel clock, from which the lanes' rate follows. */
enum {AXRPUCK_DPIN_WIDTH = 1920, AXRPUCK_DPIN_HEIGHT = 1080, AXRPUCK_DPIN_BYTES = 1920 * 1080 * 2, AXRPUCK_DPIN_SLOT = 4 << 20, AXRPUCK_DPIN_SLOTS = 4};
int axrpuck_dpin_capture_start(uint32_t clock_khz);
void axrpuck_dpin_capture_stop(void);
uint32_t axrpuck_dpin_latest(void);                     /* AxrpuckDpInView.latest */
#ifdef __cplusplus
class IOMemoryMap;
IOMemoryMap *axrpuck_dpin_map(struct task *task);       /* the ring, for reading; null before the first picture was asked for */
#endif
#endif
