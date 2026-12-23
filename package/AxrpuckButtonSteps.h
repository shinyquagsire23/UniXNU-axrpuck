/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Debounce of the puck's buttons and the Crown steps of the volume pair, free of kernel calls (tests/AxrpuckButtonStepsTests.c). */
#ifndef AXRPUCK_BUTTON_STEPS_H
#define AXRPUCK_BUTTON_STEPS_H
#include <stdint.h>

/* The bits are also the keys report's (AxrpuckTouchHid.cpp). */
enum {BUTTON_HOME = 1, BUTTON_UP = 2, BUTTON_DOWN = 4, BUTTON_TOP = 8};
/* visionOS's defaults for one Crown step: 0.375 % of the immersion range (RealityDialStep 0.00375), 0.5 % of the volume. With no
 * environment shown, SurfBoard ignores turns as accidental until one report has 12 steps or ten small ones came in a row, and forgets
 * them after 0.4 s without any (_shouldGuardAgainstAccidentalScroll:). So a press is one report, and holding continues within 0.4 s. */
enum {
    BUTTON_POLL_MS = 8,
    BUTTON_STABLE = 2,          /* equal polls before a change counts: 16 ms, as Android's debounce-interval of 15 */
    BUTTON_PRESS_STEPS = 16,    /* a press: 6 % immersion, 8 % volume; SurfBoard animates it */
    BUTTON_REPEAT_FIRST = 44,   /* polls held before the Crown keeps turning: 350 ms; then one step a poll, 47 % immersion a second */
};
typedef struct {uint32_t candidate, held; unsigned same, polls;} button_state;

/* One poll: returns the debounced buttons; *step is the Crown's turn (up positive, 0 none, also with both held). */
static inline uint32_t button_step(button_state *s, uint32_t raw, int *step) {
    const uint32_t before = s->held & (BUTTON_UP | BUTTON_DOWN);
    if (raw != s->candidate) {s->candidate = raw; s->same = 0;}
    if (s->same < BUTTON_STABLE && ++s->same == BUTTON_STABLE) s->held = raw;
    const uint32_t turn = s->held & (BUTTON_UP | BUTTON_DOWN);
    const int sign = turn == BUTTON_UP ? 1 : turn == BUTTON_DOWN ? -1 : 0;
    if (!sign || turn != before) s->polls = 0;
    else if (s->polls < BUTTON_REPEAT_FIRST) ++s->polls;
    *step = turn != before ? sign * BUTTON_PRESS_STEPS : s->polls == BUTTON_REPEAT_FIRST ? sign : 0;
    return s->held;
}
#endif
