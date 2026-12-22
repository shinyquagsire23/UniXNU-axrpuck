// SPDX-License-Identifier: BSD-2-Clause-Patent
// cc -Wall -Wextra -Werror -fsanitize=address,undefined -o t AxrpuckTouchGestureTests.c && ./t
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../AxrpuckTouchGesture.h"

static struct touch_state s;
static struct touch_report r;
static int32_t sumX, sumY, sumWheel, sumPan;
static unsigned downs, ups, sends;
static uint8_t buttons;
static void step(uint32_t now, const struct touch_finger *f) {
    if (!touch_step(&s, now, f, &r)) return;
    ++sends; sumX += r.dx; sumY += r.dy; sumWheel += r.wheel; sumPan += r.pan;
    if (r.buttons && !buttons) ++downs;
    if (!r.buttons && buttons) ++ups;
    buttons = r.buttons;
}
static void frame(uint32_t now, unsigned n, int x, int y) {
    struct touch_finger f[TOUCH_FINGERS] = {{0}};
    for (unsigned i = 0; i < n; ++i) f[i] = (struct touch_finger){true, (uint16_t)(x + 200 * (int)i), (uint16_t)y};
    step(now, f);
}
static void reset(void) {memset(&s, 0, sizeof s); sumX = sumY = sumWheel = sumPan = 0; downs = ups = sends = 0; buttons = 0;}

int main(void) {
    // Movement: the pointer follows, no click.
    reset();
    for (int i = 0; i <= 50; ++i) frame(1000 + (uint32_t)i * 10, 1, 300 + i * 10, 500 + i * 4);
    frame(1510, 0, 0, 0); step(1600, NULL);
    assert(sumX > 280 && sumX <= 360 && sumY > 108 && sumY <= 144 && !downs);
    // Slow movement adds up (one count a frame), and a fast swipe goes at most twice as far as a slow one of the same length.
    reset();
    for (int i = 0; i <= 400; ++i) frame(1000 + (uint32_t)i * 10, 1, 300 + i, 500);
    assert(sumX >= 176 && sumX <= 204 && !sumY);
    reset();
    for (int i = 0; i <= 8; ++i) frame(1000 + (uint32_t)i * 10, 1, 300 + i * 100, 500 - i * 50);
    assert(sumX > 680 && sumX <= 800 && sumY < -340 && sumY >= -400);
    // A tap: one press, one release, no movement, also when time passes without frames.
    reset();
    frame(100, 1, 700, 700); frame(110, 1, 703, 699); frame(160, 0, 0, 0);
    assert(downs == 1 && buttons == 1 && !ups);
    step(180, NULL); assert(buttons == 1);
    step(201, NULL); assert(buttons == 0 && ups == 1 && !sumX && !sumY);
    // Two fingers tapping: the secondary button, even when they do not land or lift together.
    reset();
    frame(100, 1, 700, 700); frame(110, 2, 700, 700); frame(150, 1, 700, 700); frame(160, 0, 0, 0);
    assert(downs == 1 && buttons == 2);
    step(300, NULL); assert(!buttons);
    // A long touch is not a tap.
    reset();
    frame(100, 1, 700, 700); frame(500, 1, 700, 700); frame(510, 0, 0, 0); step(600, NULL);
    assert(!downs);
    // Tap, then touch and move: a drag, held until the finger lifts.
    reset();
    frame(100, 1, 700, 700); frame(150, 0, 0, 0); step(195, NULL);
    frame(250, 1, 700, 700); assert(buttons == 1);
    for (int i = 1; i <= 20; ++i) {frame(250 + (uint32_t)i * 10, 1, 700 + i * 10, 700); assert(buttons == 1);}
    frame(460, 0, 0, 0); step(520, NULL);
    assert(!buttons && sumX > 20);
    // Two fingers scroll and do not move the pointer; the remainder is kept across frames.
    reset();
    for (int i = 0; i <= 60; ++i) frame(100 + (uint32_t)i * 10, 2, 300, 400 + i * 10);
    frame(720, 1, 300, 1000); for (int i = 1; i < 10; ++i) frame(720 + (uint32_t)i * 10, 1, 300 + i * 20, 1000);
    frame(900, 0, 0, 0); step(1000, NULL);
    assert(sumWheel <= -8 && sumWheel >= -10 && !sumPan && !sumX && !sumY && !downs);
    // A finger index that changes hands does not throw the pointer.
    reset();
    frame(100, 1, 100, 100); frame(400, 1, 110, 100); const int32_t before = sumX; frame(410, 1, 1300, 2000); assert(sumX == before);
    // The clock wraps.
    reset();
    frame(0xffffffd0u, 1, 700, 700); frame(0xfffffff8u, 0, 0, 0); step(0x10u, NULL); assert(buttons == 1); step(0x21u, NULL); assert(!buttons);
    // At rest nothing is sent.
    reset();
    for (uint32_t t = 0; t < 1000; t += 4) step(t, NULL);
    assert(!sends);
    puts("AxrpuckTouchGestureTests: passed");
}
