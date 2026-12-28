// SPDX-License-Identifier: BSD-2-Clause-Patent
// The fan's duty from the hottest temperature sensor, called every two seconds. No C library: kernel, and tests/fan_host.c.
#pragma once
#include <stdint.h>

// Deci-degrees C and percent. The fan always turns a little: it was never seen to start again by itself from a standstill.
// Worn and busy the hottest sensor is at 60 to 66 C and the board at 57: with 48 to 78 C the fan stood at 63 % then and the metal got very warm.
enum {AXRPUCK_FAN_COOL = 420, AXRPUCK_FAN_HOT = 660, AXRPUCK_FAN_LEAST = 25};
struct AxrpuckFan {int32_t smooth; int duty; int known;};

static inline int axrpuck_fan_for(int32_t deci) {
    if (deci <= AXRPUCK_FAN_COOL) return AXRPUCK_FAN_LEAST;
    if (deci >= AXRPUCK_FAN_HOT) return 100;
    return AXRPUCK_FAN_LEAST + (deci - AXRPUCK_FAN_COOL) * (100 - AXRPUCK_FAN_LEAST) / (AXRPUCK_FAN_HOT - AXRPUCK_FAN_COOL);
}
// hottest: INT32_MIN when no sensor answers, which gives full speed. A core's short peaks are smoothed away (about 16 s), except when it
// really is hot. Faster at once; slower by one percent a step, and only when it is three too fast, so that one does not hear it hunting.
static inline int axrpuck_fan_step(struct AxrpuckFan *f, int32_t hottest) {
    if (hottest == INT32_MIN) {f->known = 0; return f->duty = 100;}
    if (!f->known) {f->smooth = hottest * 8; f->duty = axrpuck_fan_for(hottest); f->known = 1; return f->duty;}
    f->smooth += hottest - f->smooth / 8;
    const int32_t use = hottest >= AXRPUCK_FAN_HOT ? hottest : f->smooth / 8;
    const int want = axrpuck_fan_for(use);
    if (want > f->duty) f->duty = want;
    else if (want + 3 <= f->duty) --f->duty;
    return f->duty;
}
