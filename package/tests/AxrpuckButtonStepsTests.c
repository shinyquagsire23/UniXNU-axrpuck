/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Ipackage package/tests/AxrpuckButtonStepsTests.c */
#include "AxrpuckButtonSteps.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1);}} while (0)
static button_state s;
static int turned, taken;       /* all steps, and those the display takes: from BUTTON_OPEN_POLLS after the one that opened it */
static uint32_t hold(uint32_t raw, unsigned polls) {
    uint32_t held = s.held;
    while (polls--) {
        int step;
        const unsigned opening = s.open;
        held = button_step(&s, raw, &step);
        turned += step;
        if (!opening && !s.open) taken += step;
    }
    return held;
}
static void fresh(void) {CHECK(hold(0, 200) == 0 && !s.glide && !s.open && !s.warm); turned = taken = 0;}
int main(void) {
    enum {PRESS = BUTTON_PRESS_STEPS, OPEN = BUTTON_OPEN_POLLS, DONE = OPEN + 2 * PRESS + 10};
    fresh();
    CHECK(hold(BUTTON_UP, 1) == 0 && hold(0, 50) == 0 && turned == 0);          /* one bounce is no press */
    hold(BUTTON_UP, BUTTON_STABLE);
    CHECK(turned == 1);                                        /* the display is asked for at once */
    hold(0, DONE);
    CHECK(taken == PRESS && turned == PRESS + 1 && !s.glide);          /* and gets the whole press when it takes steps */
    fresh();
    CHECK(hold(BUTTON_DOWN, 20) == BUTTON_DOWN && hold(0, DONE) == 0 && taken == -PRESS);
    CHECK(hold(BUTTON_DOWN, 20) && hold(0, 60) == 0 && taken == -2 * PRESS);    /* another with the display open starts at once */
    fresh();
    hold(BUTTON_UP, 5); hold(0, 5); hold(BUTTON_UP, 5); hold(0, 5); hold(BUTTON_UP, 5); hold(0, DONE + 2 * 2 * PRESS);
    CHECK(taken == 3 * PRESS && turned == taken + 1);  /* quick presses add up, one opening */
    fresh();
    hold(BUTTON_UP, 5); hold(0, OPEN + 11);
    CHECK(taken > 0 && taken < PRESS);
    const int part = taken;
    hold(BUTTON_DOWN, 5); hold(0, 2 * PRESS + 10);
    CHECK(taken <= part + 1 - PRESS && taken >= part - PRESS);                  /* the other way ends the first glide */
    fresh();
    hold(BUTTON_UP, BUTTON_STABLE + OPEN + 100);
    CHECK(taken == 100);                                                        /* held: a step a poll once the display is open */
    hold(0, 100);
    CHECK(taken <= 102);                                                        /* and it ends with the button */
    fresh();
    hold(BUTTON_UP, OPEN - 5); hold(0, DONE);
    CHECK(taken == PRESS);                                                      /* let go before the display is open: a press */
    fresh();
    CHECK(hold(BUTTON_HOME, 500) == BUTTON_HOME && turned == 0);
    fresh();
    CHECK(hold(BUTTON_UP | BUTTON_DOWN, 200) == (BUTTON_UP | BUTTON_DOWN) && turned == 0);
    fresh();
    hold(BUTTON_UP, 10); hold(BUTTON_UP | BUTTON_DOWN, 300);
    CHECK(taken == 0);                                                          /* both held ends a press */
    fresh();
    CHECK(hold(BUTTON_HOME | BUTTON_UP, 10) == (BUTTON_HOME | BUTTON_UP) && hold(BUTTON_HOME, DONE) && taken == PRESS);
    puts("AxrpuckButtonStepsTests: passed");
}
