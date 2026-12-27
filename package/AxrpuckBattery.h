/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The battery's part of the power firmware's channel (AxrpuckBattery.cpp), called by AxrpuckAltmode.c. All but start on the DSP thread. */
#ifndef AXRPUCK_BATTERY_H
#define AXRPUCK_BATTERY_H
#include <stdint.h>
#include "AxrpuckAdsp.h"
#ifdef __cplusplus
extern "C" {
#endif
#define AXRPUCK_BATTERY_OWNER 32778u
void axrpuck_battery_start(void);
void axrpuck_battery_link(AxrpuckAdspChannel *channel, int up);
void axrpuck_battery_tick(void);
void axrpuck_battery_receive(const uint8_t *data, uint32_t length);
#ifdef __cplusplus
}
#endif
#endif
