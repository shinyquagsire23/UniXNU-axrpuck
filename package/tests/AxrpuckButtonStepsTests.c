/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Ipackage package/tests/AxrpuckButtonStepsTests.c */
#include "AxrpuckButtonSteps.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1);}} while (0)
static button_state s;
static int turned;
static uint32_t hold(uint32_t raw, unsigned polls) {
    uint32_t held = s.held;
    while (polls--) {int step; held = button_step(&s, raw, &step); turned += step;}
    return held;
}
int main(void) {
    CHECK(hold(0, 50) == 0 && turned == 0);
    CHECK(hold(BUTTON_UP, 1) == 0 && hold(0, 5) == 0 && turned == 0);           /* one bounce is no press */
    CHECK(hold(BUTTON_UP, 40) == BUTTON_UP && hold(0, 10) == 0 && turned == 27);  /* a press is a tenth */
    CHECK(hold(BUTTON_DOWN, 40) == BUTTON_DOWN && hold(0, 10) == 0 && turned == 0);
    CHECK(hold(BUTTON_HOME, 500) == BUTTON_HOME && hold(0, 10) == 0 && turned == 0);
    hold(BUTTON_UP, BUTTON_STABLE);                                              /* 12 at once, then one every 16 ms */
    CHECK(turned == 12 && hold(BUTTON_UP, 1) && turned == 12 && hold(BUTTON_UP, 1) && turned == 13 && hold(BUTTON_UP, 28) && turned == 27);
    CHECK(hold(BUTTON_UP, BUTTON_REPEAT_FIRST - 31) && turned == 27 && hold(BUTTON_UP, 1) && turned == 28);
    hold(0, 10);
    turned = 0;
    hold(BUTTON_UP, BUTTON_STABLE + 125);                                        /* a second: 27 + (125 - 44 + 1) */
    CHECK(turned == 109);
    hold(0, 10);
    turned = 0;
    hold(BUTTON_UP, 3);                                                          /* the shortest tap glides on after it */
    CHECK(turned == 12 && hold(0, 40) == 0 && turned == 27);
    turned = 0;
    CHECK(hold(BUTTON_UP | BUTTON_DOWN, 200) == (BUTTON_UP | BUTTON_DOWN) && turned == 0);
    CHECK(hold(BUTTON_DOWN, 40) == BUTTON_DOWN && turned == -27);                /* the other one released: a press down */
    hold(0, 10);
    turned = 0;
    CHECK(hold(BUTTON_HOME | BUTTON_UP, 40) == (BUTTON_HOME | BUTTON_UP) && turned == 27);
    hold(0, 10);
    turned = 0;
    hold(BUTTON_UP, 12);                                                         /* a press the other way takes over the glide */
    CHECK(turned == 17 && hold(BUTTON_DOWN, 40) && turned == 17 - 27);
    turned = 0;
    hold(0, 10);
    hold(BUTTON_UP, 5);                                                          /* two presses are two tenths */
    hold(0, 40);
    hold(BUTTON_UP, 5);
    hold(0, 40);
    CHECK(turned == 54);
    turned = 0;
    hold(BUTTON_UP, 5);                                                          /* also when the second comes during the first's glide */
    hold(0, 5);
    hold(BUTTON_UP, 5);
    hold(0, 80);
    CHECK(turned == 54);
    puts("AxrpuckButtonStepsTests: passed");
}
