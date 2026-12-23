// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of AxrpuckFanCurve.h, run by scripts/check-headtrack-host.py
#include <stdio.h>
#include <stdlib.h>
#include "AxrpuckFanCurve.h"
#define CHECK(x) do {if (!(x)) {printf("FAIL: line %d: %s\n", __LINE__, #x); exit(1);}} while (0)
int main(void) {
    CHECK(axrpuck_fan_for(-400) == 25 && axrpuck_fan_for(480) == 25 && axrpuck_fan_for(630) == 62 && axrpuck_fan_for(780) == 100 && axrpuck_fan_for(1250) == 100);
    for (int t = -400; t < 1250; ++t) CHECK(axrpuck_fan_for(t + 1) >= axrpuck_fan_for(t));
    struct AxrpuckFan f = {0};
    CHECK(axrpuck_fan_step(&f, 400) == 25);
    for (int n = 0; n < 50; ++n) CHECK(axrpuck_fan_step(&f, 400) == 25);
    CHECK(axrpuck_fan_step(&f, 700) <= 26);                                // one short peak: not heard
    CHECK(axrpuck_fan_step(&f, 790) == 100);                               // hot: at once
    int last = 100, steps = 0;
    while (f.duty > 28) {const int d = axrpuck_fan_step(&f, 450); CHECK(d <= last && last - d <= 1); last = d; CHECK(++steps < 200);}
    for (int n = 0; n < 200; ++n) axrpuck_fan_step(&f, 600);
    const int held = f.duty;
    CHECK(held >= 54 && held <= 57);
    for (int n = 0; n < 200; ++n) CHECK(axrpuck_fan_step(&f, 600 + (n & 1 ? 8 : -8)) - held <= 1 && held - f.duty <= 0);   // no hunting
    CHECK(axrpuck_fan_step(&f, INT32_MIN) == 100);
    CHECK(axrpuck_fan_step(&f, 400) == 25);
    printf("PASS: curve, peaks, heat, slowing down, no hunting, no sensor\n");
    return 0;
}
