/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Debounce of the puck's buttons and the Crown steps of the volume pair, free of kernel calls (tests/AxrpuckButtonStepsTests.c). */
#ifndef AXRPUCK_BUTTON_STEPS_H
#define AXRPUCK_BUTTON_STEPS_H
#include <stdint.h>

/* The bits are also the keys report's (AxrpuckTouchHid.cpp). */
enum {BUTTON_HOME = 1, BUTTON_UP = 2, BUTTON_DOWN = 4, BUTTON_TOP = 8};
/* visionOS's defaults for one Crown step: 0.375 % of the immersion range (RealityDialStep 0.00375), 0.5 % of the volume. Its dial display
 * (RealityNotifications, DialController in SurfBoardUI) applies them, and only once it is open, about 0.4 s after the step that opened it;
 * it closes about a second after the last one. It also ignores a turn of under 70 steps that lasts under a second, against a brushed Crown
 * (DialInitialRotationThreshold); tools/puck_glassesd sets that to 1, as no press is accidental. So a press with the display closed opens
 * it, waits, and glides a tenth of the range, also when the button is let go before. */
enum {
    BUTTON_POLL_MS = 8,
    BUTTON_STABLE = 2,          /* equal polls before a change counts: 16 ms, as Android's debounce-interval of 15 */
    BUTTON_PRESS_STEPS = 27,    /* a press: 10 % immersion, 13.5 % volume */
    BUTTON_GLIDE_POLLS = 2,     /* polls for each of them: 430 ms */
    BUTTON_OPEN_POLLS = 56,     /* from the one step that opens the display until it takes steps: 450 ms */
    BUTTON_WARM_POLLS = 100,    /* it is open still this long after a step */
    BUTTON_REPEAT_FIRST = 44,   /* polls held before the Crown keeps turning: 350 ms; then one step a poll, 47 % immersion a second */
};
typedef struct {
    uint32_t candidate, held;
    unsigned same, polls;
    int glide;                  /* steps of presses still to turn, negative downwards */
    unsigned open, warm, phase; /* polls until the display takes steps, polls it stays open, polls since the last step of a glide */
} button_state;

/* One poll: returns the debounced buttons; *step is the Crown's turn (up positive, 0 none, also with both held). */
static inline uint32_t button_step(button_state *s, uint32_t raw, int *step) {
    const uint32_t before = s->held & (BUTTON_UP | BUTTON_DOWN);
    if (raw != s->candidate) {s->candidate = raw; s->same = 0;}
    if (s->same < BUTTON_STABLE && ++s->same == BUTTON_STABLE) s->held = raw;
    const uint32_t turn = s->held & (BUTTON_UP | BUTTON_DOWN);
    const int sign = turn == BUTTON_UP ? 1 : turn == BUTTON_DOWN ? -1 : 0;
    if (!sign || turn != before) s->polls = 0;
    else if (s->polls < BUTTON_REPEAT_FIRST) ++s->polls;
    *step = 0;
    if (turn && !sign) s->glide = 0;                /* both held */
    if (sign && turn != before) {
        if (s->glide * sign < 0) s->glide = 0;      /* the other way; presses the same way add up */
        s->glide += sign * BUTTON_PRESS_STEPS;
        s->phase = 0;
        if (!s->open && !s->warm) {
            s->open = BUTTON_OPEN_POLLS;
            *step = sign;
        }
    } else if (s->open) {
        --s->open;
    } else if (s->polls == BUTTON_REPEAT_FIRST) {
        *step = sign;
        s->glide -= s->glide ? sign : 0;            /* what is left of the press counts towards the hold */
    } else if (s->glide && ++s->phase >= BUTTON_GLIDE_POLLS) {
        s->phase = 0;
        *step = s->glide > 0 ? 1 : -1;
        s->glide -= *step;
    }
    s->warm = *step || s->open ? BUTTON_WARM_POLLS : s->warm ? s->warm - 1 : 0;
    return s->held;
}
#endif
