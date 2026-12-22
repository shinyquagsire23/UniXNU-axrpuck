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
    CHECK(hold(BUTTON_UP, 20) == BUTTON_UP && hold(0, 10) == 0 && turned == 16);  /* a press is 16 steps */
    CHECK(hold(BUTTON_DOWN, 20) == BUTTON_DOWN && hold(0, 10) == 0 && turned == 0);
    CHECK(hold(BUTTON_HOME, 500) == BUTTON_HOME && hold(0, 10) == 0 && turned == 0);
    hold(BUTTON_UP, BUTTON_STABLE);                                              /* one report, then nothing until it repeats */
    CHECK(turned == 16 && hold(BUTTON_UP, BUTTON_REPEAT_FIRST - 1) && turned == 16 && hold(BUTTON_UP, 1) && turned == 17);
    hold(0, 10);
    turned = 0;
    hold(BUTTON_UP, BUTTON_STABLE + 125);                                        /* a second: 16 + (125 - 44 + 1) */
    CHECK(turned == 98);
    hold(0, 10);
    turned = 0;
    hold(BUTTON_UP, 3);                                                          /* the shortest tap */
    CHECK(hold(0, 10) == 0 && turned == 16);
    turned = 0;
    turned = 0;
    hold(0, 10);
    CHECK(hold(BUTTON_UP | BUTTON_DOWN, 200) == (BUTTON_UP | BUTTON_DOWN) && turned == 0);
    CHECK(hold(BUTTON_DOWN, 10) == BUTTON_DOWN && turned == -16);                /* the other one released: a press down */
    hold(0, 10);
    turned = 0;
    CHECK(hold(BUTTON_HOME | BUTTON_UP, 10) == (BUTTON_HOME | BUTTON_UP) && turned == 16);
    puts("AxrpuckButtonStepsTests: passed");
}
