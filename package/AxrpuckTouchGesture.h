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
// The phases of a scroll (IOHIDFamily's kIOHIDEventPhase*). visionOS lets a list glide on by itself with the speed at the end, but only for
// a pointer with a touch surface (axrpuck_hid_surface), and not after 0.13 s without movement; momentum events of a driver it drops.
#define TOUCH_PHASE_BEGAN 0x01u
#define TOUCH_PHASE_CHANGED 0x02u
#define TOUCH_PHASE_ENDED 0x04u
#define TOUCH_PHASE_CANCELLED 0x08u
#define TOUCH_PHASE_MAY_BEGIN 0x80u  // two fingers rest on the pad: stops what is still moving
// visionOS loses the first moments of a scroll: a flick of 0.1 s turned the Home View's page 5 times in 10, one of 0.2 s always, at any
// speed. So a scroll whose fingers lift sooner, still moving, goes on at its mean speed until this long after its start, and ends then.
#define TOUCH_FLICK_MS 240u
#define TOUCH_FLICK_STEP_MS 8u   // between two reports of it
#define TOUCH_FLICK_REST_MS 40u  // fingers that rested this long before they lifted did not flick
#define TOUCH_FLICK_TRAVEL 60    // counts (2.4 mm) that make a flick
// Pad counts per pointer count. visionOS moves its pointer 0.34 pixels of a 1920-pixel eye image per count (steps of 5; a little more
// for larger steps), and the pad is 1500 counts wide: a slow swipe across it goes 255 pixels, a fast one (counts a frame) twice that,
// about the width of the Home View.
#define TOUCH_MOVE_DIVISOR 2
#define TOUCH_FAST 40
#define TOUCH_JUMP 400           // a larger step between two frames is another finger, not movement

enum {AXRPUCK_HID_KEYBOARD = 3};   // the HID device after those of AxrpuckAdsp.h (AXRPUCK_HID_*): keys from the Mac

struct touch_finger {bool down; uint16_t x, y;};
struct touch_report {uint8_t buttons; int16_t dx, dy; int8_t wheel, pan; uint8_t phase; int16_t scrollX, scrollY;};   // scroll: the fingers' way, counts
struct touch_state {
    struct touch_finger last[TOUCH_FINGERS];
    unsigned down, most;         // fingers now, and the most in this touch
    uint32_t began, released, clickUntil;
    int32_t travel, moveX, moveY;
    uint8_t click, sent;         // the tap's button while it is held; the buttons last reported
    uint8_t phase;               // the scroll's last phase, 0 without one
    bool dragging, tapped, moving, coasting;
    uint32_t scrollBegan, scrollMoved, coasted;   // when the scroll began and last moved, and up to when a flick's rest is sent
    int32_t scrollX, scrollY;    // the scroll's way since then
};

static inline int32_t touch_abs(int32_t v) {return v < 0 ? -v : v;}
static inline int32_t touch_clamp(int32_t v, int32_t limit) {return v > limit ? limit : v < -limit ? -limit : v;}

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
        if (s->coasting && down > s->down) {   // a new touch stops the flick
            s->coasting = false;
            r.phase = TOUCH_PHASE_ENDED;
        }
        if (down && !s->down) {
            s->began = now; s->most = 0; s->travel = 0; s->moving = false; s->moveX = s->moveY = 0;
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
                    r.scrollX = (int16_t)dx; r.scrollY = (int16_t)dy;
                    if (r.phase == TOUCH_PHASE_BEGAN) {s->scrollBegan = now; s->scrollX = s->scrollY = 0;}
                    else {s->scrollX += dx; s->scrollY += dy;}
                    s->scrollMoved = now;
                }
            }
        }
        if (down >= 2 && !s->phase && !r.phase) r.phase = TOUCH_PHASE_MAY_BEGIN;
        if (down < 2 && s->phase && !s->coasting && !r.phase) {
            const uint32_t lasted = s->scrollMoved - s->scrollBegan;
            if (s->phase == TOUCH_PHASE_MAY_BEGIN) r.phase = TOUCH_PHASE_CANCELLED;
            else if (lasted && now - s->scrollBegan < TOUCH_FLICK_MS && now - s->scrollMoved < TOUCH_FLICK_REST_MS
                     && s->travel >= TOUCH_FLICK_TRAVEL) {
                s->coasting = true; s->coasted = s->scrollMoved;
            } else r.phase = TOUCH_PHASE_ENDED;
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
    if (s->coasting && now - s->coasted >= TOUCH_FLICK_STEP_MS) {
        if (now - s->scrollBegan >= TOUCH_FLICK_MS) {
            s->coasting = false;
            r.phase = TOUCH_PHASE_ENDED;
        } else {
            // The way at the mean speed up to now, less that up to the last step: no remainder is lost.
            const int32_t lasted = (int32_t)(s->scrollMoved - s->scrollBegan), to = (int32_t)(now - s->scrollMoved), from = (int32_t)(s->coasted - s->scrollMoved);
            r.phase = TOUCH_PHASE_CHANGED;
            r.scrollX = (int16_t)(s->scrollX * to / lasted - s->scrollX * from / lasted);
            r.scrollY = (int16_t)(s->scrollY * to / lasted - s->scrollY * from / lasted);
            s->coasted = now;
        }
    }
    if (r.phase) s->phase = r.phase & (TOUCH_PHASE_ENDED | TOUCH_PHASE_CANCELLED) ? 0 : r.phase;
    if (s->click && (int32_t)(now - s->clickUntil) >= 0) s->click = 0;
    r.buttons = (uint8_t)(s->click | (s->dragging ? 1 : 0));
    const bool send = r.buttons != s->sent || r.dx || r.dy || r.phase;
    if (send) {s->sent = r.buttons; *out = r;}
    return send;
}
#endif
