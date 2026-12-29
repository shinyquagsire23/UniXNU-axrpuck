/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef AXRPUCK_DPIN_CAMERA_H
#define AXRPUCK_DPIN_CAMERA_H
#include "NiobeCamera.h"
/* 0 or an errno below 0. Thread context, one caller; the bridge must have power for the last two. */
int axrpuck_dpin_camera_on(void);
int axrpuck_dpin_look(struct lt7911_picture *picture);
int axrpuck_dpin_mipi(bool on);
#endif
