/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The video processor's platform (AxrpuckVideo.cpp) and its driver's glue (AxrpuckVideoIris.cpp, only in kernels built with
 * AXRPUCK_IRIS). VIDEO_CODEC.md has the steps, the sources and what is up for review. */
#ifndef AXRPUCK_VIDEO_H
#define AXRPUCK_VIDEO_H
#include <stdint.h>
#include "NiobeVideo.h"

/* The boot argument vpu is ten times what is allowed plus the step. Without its permission a step prints what it would ask for and stops. */
enum {AXRPUCK_VPU_ALLOW_RAILS = 1, AXRPUCK_VPU_ALLOW_CLOCKS = 2, AXRPUCK_VPU_ALLOW_FIRMWARE = 4};
/* Each step includes the ones before it, except that 7 starts nothing until a program asks for a codec. */
enum {AXRPUCK_VPU_SURVEY = 1, AXRPUCK_VPU_RAILS, AXRPUCK_VPU_CLOCKS, AXRPUCK_VPU_MEMORY, AXRPUCK_VPU_FIRMWARE, AXRPUCK_VPU_SLEEP, AXRPUCK_VPU_SERVE};

extern "C" {
bool axrpuck_video_allowed(unsigned bit);
extern niobe_video_cc gAxrpuckVideoCc;
/* The bus clocks, rails and bandwidth of the one operating point; asked for once, never taken back. 0 or an errno below 0. */
int axrpuck_video_votes(void);
int axrpuck_video_controller(bool on);     /* the VPU's registers need it */
int axrpuck_video_core(bool on);
int axrpuck_video_handover(void);          /* the core's power domain to the firmware */
volatile uint8_t *axrpuck_video_registers(void);
extern const char kAxrpuckVideoFirmware[];
/* AxrpuckVideoIris.cpp; the weak ones in AxrpuckVideo.cpp say that the driver is not in this kernel. */
void axrpuck_video_iris(unsigned step);
}
#endif
