// SPDX-License-Identifier: BSD-2-Clause-Patent
// The trackpad as a pointer: one finger moves, two scroll, a tap clicks (two fingers: the secondary button), and a touch that starts
// right after a tap drags. Plain integer C, no allocation: tests/AxrpuckTouchGestureTests.c runs it on the host.
#ifndef AXRPUCK_TOUCH_GESTURE_H
#define AXRPUCK_TOUCH_GESTURE_H
#include <stdbool.h>
#include <stdint.h>

#define TOUCH_FINGERS 7u
#define TOUCH_TAP_MS 220u        // longest tap
#define TOUCH_CLICK_MS 40u       // how long a tap holds the button
#define TOUCH_DRAG_MS 260u       // a touch this soon after a tap drags
#define TOUCH_SLOP 40            // counts a tap may travel (about 1.6 mm at 25 counts/mm)
#define TOUCH_REST_MS 24u        // fingers this long without movement rest: lifting them then throws nothing
// The phases of a scroll (IOHIDFamily's kIOHIDEventPhase*). After a fast end the system waits for the driver's momentum: without it a page
// of the Home View stopped half way (v383).
#define TOUCH_PHASE_BEGAN 0x01u
#define TOUCH_PHASE_CHANGED 0x02u
#define TOUCH_PHASE_ENDED 0x04u
#define TOUCH_PHASE_CANCELLED 0x08u
#define TOUCH_PHASE_MAY_BEGIN 0x80u  // two fingers rest on the pad: stops what is still moving
#define TOUCH_MOMENTUM_START 0x100u
#define TOUCH_MOMENTUM_CONTINUE 0x200u
#define TOUCH_MOMENTUM_END 0x400u
#define TOUCH_THROW_MS 60u       // the speed at the end is that of this last stretch
#define TOUCH_THROW_MIN 1024     // slowest throw, counts a millisecond in Q12: 1 cm/s
#define TOUCH_THROW_MAX (16 << 12)
#define TOUCH_THROW_STOP 160     // the glide ends at 1.5 mm/s
#define TOUCH_GLIDE_MS 8u        // between two reports of the glide
#define TOUCH_TRAIL 16u
// Pad counts per pointer count. visionOS moves its pointer 0.34 pixels of a 1920-pixel eye image per count (steps of 5; a little more
// for larger steps), and the pad is 1500 counts wide: a slow swipe across it goes 255 pixels, a fast one (counts a frame) twice that,
// about the width of the Home View.
#define TOUCH_MOVE_DIVISOR 2
#define TOUCH_FAST 40
#define TOUCH_JUMP 400           // a larger step between two frames is another finger, not movement

struct touch_finger {bool down; uint16_t x, y;};
struct touch_report {uint8_t buttons; int16_t dx, dy; int8_t wheel, pan; uint16_t phase; int32_t scrollX, scrollY;};   // scroll: the fingers' way, counts in Q8
struct touch_state {
    struct touch_finger last[TOUCH_FINGERS];
    unsigned down, most;         // fingers now, and the most in this touch
    uint32_t began, released, clickUntil, scrolled;
    int32_t travel, moveX, moveY;
    uint8_t click, sent;         // the tap's button while it is held; the buttons last reported
    uint8_t phase;               // the scroll's last phase, 0 without one
    struct {uint32_t at; int16_t x, y;} trail[TOUCH_TRAIL];   // the scroll's last steps
    unsigned steps;
    int32_t glideX, glideY;      // speed of the glide, counts a millisecond in Q12
    uint32_t glided;
    bool gliding, glideBegan;
    bool dragging, tapped, moving, resting;
};

static inline int32_t touch_abs(int32_t v) {return v < 0 ? -v : v;}
static inline int32_t touch_clamp(int32_t v, int32_t limit) {return v > limit ? limit : v < -limit ? -limit : v;}

// The fingers left: the speed of the last stretch goes on as a glide.
static inline void touch_throw(struct touch_state *s, uint32_t now) {
    if (s->steps < 2 || s->resting) return;
    const unsigned newest = (s->steps - 1) % TOUCH_TRAIL;
    int32_t x = 0, y = 0;
    uint32_t span = 0;   // from the oldest step, whose own way came before it, to the newest
    for (unsigned i = 1; i < TOUCH_TRAIL && i < s->steps; ++i) {
        const unsigned at = (s->steps - 1 - i) % TOUCH_TRAIL, next = (at + 1) % TOUCH_TRAIL;
        if (now - s->trail[at].at > TOUCH_THROW_MS) break;
        x += s->trail[next].x; y += s->trail[next].y;
        span = s->trail[newest].at - s->trail[at].at;
    }
    if (span < 8) return;
    s->glideX = touch_clamp(x * 4096 / (int32_t)span, TOUCH_THROW_MAX);
    s->glideY = touch_clamp(y * 4096 / (int32_t)span, TOUCH_THROW_MAX);
    s->gliding = touch_abs(s->glideX) + touch_abs(s->glideY) >= TOUCH_THROW_MIN;
    s->glideBegan = false;
    s->glided = now;
}

// One frame (fingers non-null) or just the passing of time (null). True when *out must be sent.
static inline bool touch_step(struct touch_state *s, uint32_t now, const struct touch_finger *fingers, struct touch_report *out) {
    struct touch_report r = {0, 0, 0, 0, 0, 0, 0, 0};
    if (fingers) {
        unsigned down = 0, moved = 0;
        int32_t dx = 0, dy = 0;
        for (unsigned f = 0; f < TOUCH_FINGERS; ++f) {
            if (!fingers[f].down) continue;
            ++down;
            if (!s->last[f].down) continue;
            const int32_t x = (int32_t)fingers[f].x - s->last[f].x, y = (int32_t)fingers[f].y - s->last[f].y;
            if (touch_abs(x) > TOUCH_JUMP || touch_abs(y) > TOUCH_JUMP) continue;
            dx += x; dy += y; ++moved;
        }
        if (down && !s->down) {
            s->began = now; s->most = 0; s->travel = 0; s->moving = false; s->moveX = s->moveY = 0; s->steps = 0;
            s->dragging = s->tapped && now - s->released < TOUCH_DRAG_MS;
            s->tapped = false;
        }
        if (down > s->most) s->most = down;
        // The frame in which a finger comes or goes only sets the new starting points.
        if (down && down == s->down && moved == down) {
            dx /= (int32_t)down; dy /= (int32_t)down;
            s->travel += touch_abs(dx) + touch_abs(dy);
            if (s->travel > TOUCH_SLOP || now - s->began > TOUCH_TAP_MS) s->moving = true;
            if (s->moving && s->most == 1) {
                // Weight 16 (slow) to 32 (TOUCH_FAST and up), over 16 * the divisor; the remainder waits for the next frame.
                const int32_t weight = 16 + 16 * touch_clamp(touch_abs(dx) + touch_abs(dy), TOUCH_FAST) / TOUCH_FAST;
                s->moveX += dx * weight; s->moveY += dy * weight;
                r.dx = (int16_t)(s->moveX / (16 * TOUCH_MOVE_DIVISOR)); r.dy = (int16_t)(s->moveY / (16 * TOUCH_MOVE_DIVISOR));
                s->moveX -= r.dx * 16 * TOUCH_MOVE_DIVISOR; s->moveY -= r.dy * 16 * TOUCH_MOVE_DIVISOR;
            } else if (s->moving && down >= 2) {
                if (dx || dy) {
                    r.phase = s->phase == TOUCH_PHASE_BEGAN || s->phase == TOUCH_PHASE_CHANGED ? TOUCH_PHASE_CHANGED : TOUCH_PHASE_BEGAN;
                    r.scrollX = dx * 256; r.scrollY = dy * 256;
                    s->trail[s->steps % TOUCH_TRAIL].at = now;
                    s->trail[s->steps % TOUCH_TRAIL].x = (int16_t)dx; s->trail[s->steps++ % TOUCH_TRAIL].y = (int16_t)dy;
                    s->scrolled = now; s->resting = false;
                }
            }
        }
        if (down >= 2 && !s->phase && !r.phase) r.phase = TOUCH_PHASE_MAY_BEGIN;
        if (down < 2 && s->phase) {
            r.phase = s->phase == TOUCH_PHASE_MAY_BEGIN ? TOUCH_PHASE_CANCELLED : TOUCH_PHASE_ENDED;
            if (r.phase == TOUCH_PHASE_ENDED) touch_throw(s, now);
            s->steps = 0;
        } else if (down > s->down && s->gliding) {   // a finger comes back: it holds what still moves
            if (s->glideBegan) r.phase = TOUCH_MOMENTUM_END;
            s->gliding = false;
        }
        if (!down && s->down) {
            const bool tap = !s->moving && now - s->began <= TOUCH_TAP_MS && s->most <= 2;
            if (tap) {
                s->click = s->most == 2 ? 2 : 1;
                s->clickUntil = now + TOUCH_CLICK_MS;
            }
            s->tapped = tap && s->most == 1;
            s->released = now;
            s->dragging = false;
        }
        s->down = down;
        for (unsigned f = 0; f < TOUCH_FINGERS; ++f) s->last[f] = fingers[f];
    }
    if (!r.phase && !s->resting && (s->phase == TOUCH_PHASE_BEGAN || s->phase == TOUCH_PHASE_CHANGED) && now - s->scrolled >= TOUCH_REST_MS) {
        r.phase = TOUCH_PHASE_CHANGED;   // no movement: the speed is zero from here
        s->resting = true;
    }
    if (!r.phase && s->gliding && now - s->glided >= TOUCH_GLIDE_MS) {
        int32_t x = 0, y = 0;
        for (uint32_t ms = touch_clamp((int32_t)(now - s->glided), 50); ms; --ms) {   // UIScrollView's rate, 0.998 a millisecond
            x += s->glideX; y += s->glideY;
            s->glideX = s->glideX * 499 / 500; s->glideY = s->glideY * 499 / 500;
        }
        s->glided = now;
        r.scrollX = x / 16; r.scrollY = y / 16;
        r.phase = !s->glideBegan ? TOUCH_MOMENTUM_START : TOUCH_MOMENTUM_CONTINUE;
        s->glideBegan = true;
        if (touch_abs(s->glideX) + touch_abs(s->glideY) < TOUCH_THROW_STOP) {r.phase = TOUCH_MOMENTUM_END; s->gliding = false;}
    }
    if (r.phase & 0xff) s->phase = r.phase & (TOUCH_PHASE_ENDED | TOUCH_PHASE_CANCELLED) ? 0 : (uint8_t)r.phase;
    if (s->click && (int32_t)(now - s->clickUntil) >= 0) s->click = 0;
    r.buttons = (uint8_t)(s->click | (s->dragging ? 1 : 0));
    const bool send = r.buttons != s->sent || r.dx || r.dy || r.phase;
    if (send) {s->sent = r.buttons; *out = r;}
    return send;
}
#endif
