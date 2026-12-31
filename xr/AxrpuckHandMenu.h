// SPDX-License-Identifier: BSD-2-Clause-Patent
// Part of AxrpuckXr.c, used once there. Looking at one's open hand brings up visionOS's hand menu (Home; turned over: Control Center). Apple's
// input session recognises that from ARKit's hands and tells RCPNaturalInputHandler, which moves the menu's anchor and shows it; the simulated
// hands we drive do without both. So: recognise it here, from the palm and the head, and tell a handler of our own the same way. There is no
// eye tracking: where the head points counts as the gaze.
#include <simd/simd.h>

#include "AxrpuckKnuckles.h"

enum { VP_MENU_AWAY = 0, VP_MENU_PALM = 1, VP_MENU_BACK = 2 };      /* the last two are Apple's gesture numbers */
typedef struct { int state; int wait, lost, shown; float facing, look, moves; int at; } vp_hand_menu_t;     /* moves: metres a second; at: below */
enum { VP_MENU_AT_NOTHING = 0, VP_MENU_AT_HAND = 1, VP_MENU_AT_BUTTON = 2 };
enum { VP_MENU_WAIT = 14, VP_MENU_SEEN = 18, VP_MENU_DEAF = 40,
       VP_MENU_AIM = 6, VP_MENU_HOLD = 8 };     /* pictures: open palm until it comes, until it can be pressed, deaf after a press; a press: below */

static simd_float3 vp_turn(const float q[4], simd_float3 v) {
    const simd_float3 u = { q[0], q[1], q[2] };
    const simd_float3 t = 2.0f * simd_cross(u, v);
    return v + q[3] * t + simd_cross(u, t);
}
/* What the head points at, from the cosines to the palm and to the button. As on a Vision Pro (user, 2026-12-31): a pinch counts while one looks at the
 * button and does nothing while one looks at the hand, and the menu goes when one looks at neither. A wearer's presses were 0 to 6 degrees off the
 * button, with the palm 19 to 25 away. */
static int vp_hand_menu_at(float palm, float button) {
    if (button > 0.978f && button >= palm) return VP_MENU_AT_BUTTON;    /* 12 degrees */
    return palm > 0.92f && palm > button ? VP_MENU_AT_HAND : VP_MENU_AT_NOTHING;
}
/* Whether a pinch that begins now is for the menu, by how the hand was just before: the button in view, the palm clearly open, the hand at rest.
 * Any pinch with the hand turned that way used to count, and the Home View came and went by itself (user, 2026-12-30). */
static bool vp_hand_menu_meant(const vp_hand_menu_t *m) {
    return m->shown >= VP_MENU_SEEN && m->at == VP_MENU_AT_BUTTON && m->moves < 0.30f && (m->state == VP_MENU_BACK || m->facing > 0.70f);
}
/* One step for one hand, about 72 a second. facing: 1 = the palm towards the head, -1 = its back. look: cosine between the head's direction and
 * the hand. It takes a clear look at an open palm to begin, and less to go on. While fingers pinch, the hand turns a little: nothing changes then.
 * But a pinch that is not a press (vp_hand_menu_meant) has something else to do: the menu goes. */
static int vp_hand_menu_step(vp_hand_menu_t *m, bool tracked, bool pinched, bool pressing, float facing, float look, float away) {
    const bool near = tracked && away > 0.15f && away < 0.80f;
    if (m->state == VP_MENU_AWAY) {
        m->wait = near && !pinched && facing > 0.80f && look > 0.94f ? m->wait + 1 : 0;
        m->lost = m->shown = 0;
        if (m->wait >= VP_MENU_WAIT) m->state = VP_MENU_PALM;
        return m->state;
    }
    m->wait = 0;
    if (pinched && !pressing) { *m = (vp_hand_menu_t){ 0 }; return m->state; }
    if (!pinched && m->shown < VP_MENU_SEEN) m->shown++;
    if (pinched && tracked) { m->lost = 0; return m->state; }
    if (near && look > 0.92f && facing > 0.35f) { m->lost = 0; return m->state = VP_MENU_PALM; }
    if (near && look > 0.92f && facing < -0.35f) { m->lost = 0; return m->state = VP_MENU_BACK; }
    if (++m->lost > (near && look > 0.92f ? 36 : 12)) *m = (vp_hand_menu_t){ 0 };     /* half a second for turning it over */
    return m->state;
}
/* Whether visionOS is told that this hand's fingers are VP_MENU_ASIDE lower than they are, in the lap. Home hangs a few centimetres beside the
 * fingertips: for visionOS they touched it, and the pinch that should press it from afar was cancelled as a direct one. No hand touches its own menu.
 * (Further away instead of lower is no way out: that is a finger pushed through the button.) With the back of the hand up it is the same: a wearer's
 * index finger hung 1 to 5 cm behind Control Center's button before every press (2026-12-31). That is also how one types, so the menu goes when the
 * hand leaves its place (vp_hand_menu_left). A pinch ends where it began: a jump in between would be a drag. */
#define VP_MENU_ASIDE 0.5f
static bool vp_hand_menu_aside(bool aside, int state, bool pinched) { return pinched ? aside : state != VP_MENU_AWAY; }
/* Whether a hand turned over, not pinching, has left the place where it came to rest or pinched last. Turning over moves it a good way, too. */
typedef struct { bool rests; simd_float3 at; } vp_hand_rest_t;
static bool vp_hand_menu_left(vp_hand_rest_t *r, int state, bool pinched, float speed, simd_float3 palm) {
    if (state != VP_MENU_BACK) r->rests = false;
    else if (speed < 0.10f && !r->rests) { r->rests = true; r->at = palm; }
    if (pinched) r->at = palm;
    return r->rests && !pinched && simd_distance(r->at, palm) > 0.12f;
}
/* Where the menu hangs and how it is turned, as in Apple's own input session (nis::MauiAnchorPose::update_anchor_pose and its defaults in
 * 24N124): from the index finger's knuckle, in the hand's own axes and for a finger of 10 cm; beside the fingertips for an open palm, above
 * the knuckles for the back of the hand. It faces the head; its top is where the fingers point. angle: between palm and head, degrees. */
static simd_float4x4 vp_hand_menu_place(const axrpuck_knuckles_hand_t *k, bool right, float angle, simd_float3 head) {
    const simd_float3 wrist = { k->wrist[0], k->wrist[1], k->wrist[2] }, index = { k->index[0], k->index[1], k->index[2] };
    const simd_float3 little = { k->little[0], k->little[1], k->little[2] };
    const simd_float3 back = wrist - 0.5f * (index + little);           /* towards the wrist */
    const simd_float3 out = simd_normalize(simd_cross(back, little - index)), side = simd_normalize(simd_cross(out, back)), down = simd_normalize(back);
    const float size = k->finger / 0.1f, hand = right ? 1.0f : -1.0f, t = simd_clamp((angle - 10.0f) / 120.0f, 0.0f, 1.0f);
    const simd_float3 palm = -0.050f * side - 0.060f * hand * out - 0.065f * down;
    const simd_float3 over = (-0.0225f - 0.015f / size) * side - 0.070f * hand * out - 0.070f * down;
    const simd_float3 p = index + size * simd_mix(palm, over, (simd_float3){ t, t, t });
    const simd_float3 z = simd_normalize(head - p);
    simd_float3 x = simd_cross(index - wrist, z);
    x = simd_length_squared(x) > 1e-8f ? simd_normalize(x) : (simd_float3){ 1, 0, 0 };
    return (simd_float4x4){ { simd_make_float4(x, 0), simd_make_float4(simd_cross(z, x), 0), simd_make_float4(z, 0), simd_make_float4(p, 1) } };
}
/* The model's noise must not shake it: slow changes are followed slowly, quick ones at once. */
static simd_float4x4 vp_hand_menu_calm(simd_float4x4 from, simd_float4x4 to) {
    const float gone = simd_distance(from.columns[3].xyz, to.columns[3].xyz), t = simd_clamp(gone / 0.03f, 0.12f, 1.0f);
    const simd_float4x4 mixed = simd_linear_combination(1 - t, from, t, to);
    const simd_float3 z = simd_normalize(mixed.columns[2].xyz), x = simd_normalize(simd_cross(mixed.columns[1].xyz, z));
    return (simd_float4x4){ { simd_make_float4(x, 0), simd_make_float4(simd_cross(z, x), 0), simd_make_float4(z, 0), mixed.columns[3] } };
}
/* The turn that brings from to to, before q. */
static simd_float4 vp_turn_towards(simd_float4 q, simd_float3 from, simd_float3 to) {
    const float v[4] = { q.x, q.y, q.z, q.w };
    const simd_float3 axis = simd_cross(from, to);
    const simd_float4 d = simd_normalize(simd_make_float4(axis, 1.0f + simd_dot(from, to)));
    const float a[4] = { d.x, d.y, d.z, d.w };
    float r[4];
    vphone_openxr_quat_mul(a, v, r);
    return (simd_float4){ r[0], r[1], r[2], r[3] };
}

static struct { id handler; bool tried; int told; vp_hand_menu_t hand[2]; simd_float4x4 place[2]; int aims; simd_float3 aim; int press[2], deaf[2]; bool down[2], ignored[2], aside[2], waits; vphone_openxr_hand_t last[2]; simd_float3 palm[2], speed[2]; vp_hand_rest_t rest[2]; } s_menu;

static bool vp_peek(uint64_t at, void *out, size_t size) {
    vm_size_t got = 0;
    return at && vm_read_overwrite(mach_task_self(), (vm_address_t)at, size, (vm_address_t)out, &got) == KERN_SUCCESS && got == size;
}
/* RCPSharedSimulation -> its anchor manager, a std::shared_ptr (24N124). The two identifiers of the hand menu's anchors, 0x14 and 0x15, tell
 * that this is it: the handler writes the places next to them. */
static bool vp_anchor_manager(uint64_t simulation, uint64_t out[2]) {
    uint64_t all = 0, service = 0, computed = 0;
    uint8_t left[24], right[24];
    if (!vp_peek(simulation + 0x10, &all, 8) || !vp_peek((uint64_t)all + 0xe0, &service, 8) || !vp_peek(service + 0x20, out, 16) ||
        !vp_peek(out[0] + 0x48, &computed, 8) || !vp_peek(computed + 0x1c8, left, sizeof(left)) || !vp_peek(computed + 0x1e0, right, sizeof(right))) {
        vp_xr_log("hand menu: no anchor manager (%d %d %d)", all != 0, service != 0, computed != 0);
        return false;
    }
    int at = -1;
    for (int i = 0; i < 24 && at < 0; i++) if (left[i] == 0x14 && right[i] == 0x15) at = i;
    if (at < 0) vp_xr_log("hand menu: unknown anchor manager %02x %02x", left[0], right[0]);
    return at >= 0;
}
static id vp_menu_handler(id driver) {
    if (s_menu.tried) return s_menu.handler;
    s_menu.tried = true;
    const Ivar host_at = class_getInstanceVariable(object_getClass(driver), "_sharedSimulationHost");
    const Class cls = objc_getClass("RCPNaturalInputHandler");
    void *(*const stream_of)(void *) = (void *(*)(void *))dlsym(RTLD_DEFAULT, "RCPSharedSimulationGetHIDEventStream");
    const char *const needs[] = { "setAnchorManager:", "addProviderToEventStream:", "handleMauiGesture:phase:pose:progress:anchorNormalizedMotion:forHand:" };
    bool ok = host_at && cls && stream_of;
    for (int i = 0; ok && i < 3; i++) ok = class_getInstanceMethod(cls, sel_registerName(needs[i])) != NULL;
    const id host = ok ? object_getIvar(driver, host_at) : nil;
    void *const simulation = host ? ((void *(*)(id, SEL))objc_msgSend)(host, sel_registerName("sharedSimulation")) : NULL;
    void *const stream = simulation ? stream_of(simulation) : NULL;
    uint64_t manager[2];
    if (!stream || !vp_anchor_manager((uint64_t)simulation, manager)) {
        vp_xr_log("hand menu: not available (%d %d %d)", ok, simulation != NULL, stream != NULL);
        return nil;
    }
    const id handler = ((id (*)(id, SEL))objc_msgSend)(((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc")), sel_registerName("init"));
    if (!handler) return nil;
    ((void (*)(id, SEL, const void *))objc_msgSend)(handler, sel_registerName(needs[0]), manager);
    ((void (*)(id, SEL, void *))objc_msgSend)(handler, sel_registerName(needs[1]), stream);
    vp_xr_log("hand menu: ready");
    return s_menu.handler = handler;
}
/* Every frame, on the simulation's queue. */
static void vp_hand_menu(id driver, simd_float4 base, const float head_q[4], const vphone_openxr_pose_packet_t *pkt, const bool tracked[2]) {
    const simd_float3 head = base.xyz + (simd_float3){ pkt->head_pos[0], pkt->head_pos[1], pkt->head_pos[2] };
    const simd_float3 ahead = vp_turn(head_q, (simd_float3){ 0, 0, -1 });
    const char *const page = (const char *)vp_xr_get_shm();
    axrpuck_knuckles_hand_t knuckles[2] = { 0 };
    if (!page || !axrpuck_knuckles_read((const axrpuck_knuckles_t *)(page + AXRPUCK_KNUCKLES_AT), knuckles)) memset(knuckles, 0, sizeof(knuckles));
    if (s_menu.aims) s_menu.aims--;
    for (int h = 0; h < 2; h++) {
        const vphone_openxr_hand_t *const hand = &pkt->hands[h];
        vp_hand_menu_t *const m = &s_menu.hand[h];
        const int before = m->state;
        const bool pressing = s_menu.press[h] != 0, pinched = pressing || ((hand->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) != 0 && !s_menu.ignored[h]);
        float facing = 0, look = 0, away = 0, q[4];
        int at = VP_MENU_AT_NOTHING;
        const bool known = tracked[h] && knuckles[h].finger > 0.03f && vphone_openxr_quat_normalize(hand->palm_quat, q);
        if (known) {
            const simd_float3 palm = base.xyz + (simd_float3){ hand->palm_pos[0], hand->palm_pos[1], hand->palm_pos[2] }, to = palm - head;
            away = simd_length(to);
            if (away > 0.01f) {
                look = simd_dot(ahead, to / away);
                facing = simd_dot(vp_turn(q, (simd_float3){ 0, -1, 0 }), -to / away);       /* OpenXR: +Y comes out of the hand's back */
            }
            if (before != VP_MENU_AWAY) {
                const float button = simd_dot(ahead, simd_normalize(s_menu.place[h].columns[3].xyz - head));
                at = vp_hand_menu_at(look, button);
                look = fmaxf(look, button);
            }
        }
        int now = vp_hand_menu_step(m, known, pinched, pressing, facing, look, away);
        if (known) {
            const simd_float3 palm = { hand->palm_pos[0], hand->palm_pos[1], hand->palm_pos[2] };
            s_menu.speed[h] += 0.2f * ((palm - s_menu.palm[h]) * 72.0f - s_menu.speed[h]);
            s_menu.palm[h] = palm;
            if (vp_hand_menu_left(&s_menu.rest[h], now, pinched, simd_length(s_menu.speed[h]), palm)) { *m = (vp_hand_menu_t){ 0 }; now = m->state; }
            if (!pinched) { m->at = at; m->facing = facing; m->look = look; m->moves = simd_length(s_menu.speed[h]); }
        }
        if (now == VP_MENU_AWAY && before == VP_MENU_AWAY) continue;
        const id handler = vp_menu_handler(driver);
        if (!handler) return;
        if (now != before && s_menu.told < 2000) {
            s_menu.told++;
            vp_xr_tell("hand menu: %s hand %s%s (facing %.2f, look %.2f)", h ? "right" : "left", now == VP_MENU_PALM ? "open" : now == VP_MENU_BACK ? "turned over" : "away",
                       now == VP_MENU_AWAY && pinched ? ", by a pinch" : "", (double)facing, (double)look);
        }
        if (known && (!pinched || before == VP_MENU_AWAY)) {        /* it stands still while it is pressed, and while the hand is lost */
            axrpuck_knuckles_hand_t k = knuckles[h];
            for (int i = 0; i < 3; i++) { k.wrist[i] += base[i]; k.index[i] += base[i]; k.little[i] += base[i]; }
            const simd_float4x4 place = vp_hand_menu_place(&k, h != 0, acosf(simd_clamp(facing, -1.0f, 1.0f)) * 57.29578f, head);
            s_menu.place[h] = before == VP_MENU_AWAY ? place : vp_hand_menu_calm(s_menu.place[h], place);
        }
        if (now != VP_MENU_AWAY && pressing) { s_menu.aims = 4; s_menu.aim = s_menu.place[h].columns[3].xyz; }     /* and a moment longer */
        for (int gesture = VP_MENU_PALM; gesture <= VP_MENU_BACK; gesture++) {
            ((void (*)(id, SEL, uint64_t, uint64_t, const simd_float4x4 *, float, float, uint64_t))objc_msgSend)(
                handler, sel_registerName("handleMauiGesture:phase:pose:progress:anchorNormalizedMotion:forHand:"), (uint64_t)gesture,
                now == gesture ? 3 : 0, &s_menu.place[h], now == gesture ? 1.0f : 0.0f, 0.0f, (uint64_t)h);
        }
    }
}

/* A pinch while the menu is there, and meant for it, presses it, wherever the fingers are (Apple: mauiInputRayOverride). So the gaze goes to the
 * menu first, and the pinch is told when it has arrived there. Not before: the menu turns away under a resting gaze (vp_menu_beside). How long the fingers really
 * touch, a tenth of a second for many, must not matter: with two pictures for the gaze and the rest for the pinch, Control Center mostly missed
 * its press and wanted dropped pictures (user, 2026-12-30). So a press takes its course: AIM pictures of gaze, then HOLD of pinch, or more. */
static bool vp_hand_menu_pinch(int h, bool pinched) {
    const vp_hand_menu_t *const m = &s_menu.hand[h];
    /* Home and Control Center open and close with the same press. Fingers that let go may touch again at once, and the tracker may lose them for a
     * picture: that second press closed what had just opened. So for half a second after a press this hand's pinches do not count, however long. */
    if (s_menu.deaf[h]) s_menu.deaf[h]--;
    if (s_menu.press[h]) {
        if (s_menu.press[h]++ < VP_MENU_AIM) return false;
        if (s_menu.press[h] <= VP_MENU_AIM + VP_MENU_HOLD) return true;
        s_menu.press[h] = VP_MENU_AIM + VP_MENU_HOLD;
        if (pinched) return true;
        s_menu.press[h] = 0;
        s_menu.deaf[h] = VP_MENU_DEAF;
        return false;
    }
    if (!pinched) return s_menu.down[h] = s_menu.ignored[h] = false;
    if (s_menu.ignored[h]) return false;
    if (s_menu.down[h]) return true;
    if (s_menu.deaf[h]) {
        s_menu.ignored[h] = true;
        if (s_menu.told < 2000) { s_menu.told++; vp_xr_tell("hand menu: a second press, %d pictures after the first, is not counted", VP_MENU_DEAF - s_menu.deaf[h]); }
        return false;
    }
    if (m->state != VP_MENU_AWAY) {
        const bool meant = vp_hand_menu_meant(m), hand = !meant && m->at == VP_MENU_AT_HAND;
        if (s_menu.told < 2000) {
            s_menu.told++;
            vp_xr_tell("hand menu: %s, %s hand, %s (facing %.2f, look %.2f, %.2f m/s, %d pictures)", meant ? "pressed" : hand ? "a pinch, looking at the hand" : "a pinch, but not for it", h ? "right" : "left",
                       m->state == VP_MENU_PALM ? "open" : "turned over", (double)m->facing, (double)m->look, (double)m->moves, m->shown);
        }
        if (meant) { s_menu.press[h] = 1; return false; }
        if (hand) { s_menu.ignored[h] = true; return false; }
    }
    return s_menu.down[h] = true;
}
/* The hand as visionOS is told of it, pinched or not. A press mostly takes longer than the fingers touch, and when they open, their tips go some
 * centimetres: with the pinch still told, a drag. So until the press is over, that picture included, the hand is where the fingers last touched. */
static void vp_hand_menu_press(int h, bool tracked, vphone_openxr_hand_t *told) {
    const bool pinched = tracked && (told->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) != 0u, pressing = s_menu.press[h] != 0;
    if (pinched) s_menu.last[h] = *told;
    else if (tracked && pressing) *told = s_menu.last[h];
    if (vp_hand_menu_pinch(h, pinched)) told->flags |= VPHONE_OPENXR_HAND_FLAG_PINCHED;
    else told->flags &= ~VPHONE_OPENXR_HAND_FLAG_PINCHED;
}
typedef struct { uint64_t unused[2]; simd_float4 place, turn; uint64_t rest[2]; } vp_gaze_state_t;
_Static_assert(sizeof(vp_gaze_state_t) == 64, "24N124");
static struct { void (*orig)(id, SEL, id, id); void (*get)(void *, vp_gaze_state_t *); void (*set)(void *, const vp_gaze_state_t *); ptrdiff_t provider; } s_gaze;
/* Where the gaze goes instead of the menu it rests on, or false if it does not. The menu turns its edge to a gaze that rests on it, and what is
 * behind it gets the press: one who looked at Control Center's button before pinching never hit it, one who looked past it did (2026-12-31).
 * So such a gaze waits VP_MENU_BESIDE above it, and only a press (aims) goes there. */
#define VP_MENU_BESIDE 0.14f            /* radians, 5 cm at arm's length */
static bool vp_menu_beside(const simd_float4x4 *place, simd_float3 eye, simd_float3 ahead, simd_float3 *aim) {
    const simd_float3 to = place->columns[3].xyz - eye;
    const float away = simd_length(to);
    if (away < 0.05f || simd_dot(ahead, to / away) < cosf(VP_MENU_BESIDE)) return false;
    *aim = place->columns[3].xyz + away * tanf(VP_MENU_BESIDE) * place->columns[1].xyz;
    return true;
}
static void vp_hook_gaze(id self, SEL _cmd, id headset, id frame) {
    s_gaze.orig(self, _cmd, headset, frame);
    const bool shown = s_menu.hand[0].state != VP_MENU_AWAY || s_menu.hand[1].state != VP_MENU_AWAY;
    s_menu.waits = false;
    void *const provider = s_menu.aims || shown ? *(void **)((char *)(void *)self + s_gaze.provider) : NULL;
    if (!provider) return;
    vp_gaze_state_t state;
    s_gaze.get(provider, &state);
    simd_float3 aim = s_menu.aim;
    if (!s_menu.aims) {
        const float now[4] = { state.turn.x, state.turn.y, state.turn.z, state.turn.w };
        const simd_float3 looks = vp_turn(now, (simd_float3){ 0, 0, -1 });
        bool beside = false;
        for (int h = 0; h < 2 && !beside; h++)
            beside = s_menu.hand[h].state != VP_MENU_AWAY && vp_menu_beside(&s_menu.place[h], state.place.xyz, looks, &aim);
        if (!beside) return;
        s_menu.waits = true;
    }
    const simd_float3 to = aim - state.place.xyz;
    const float q[4] = { state.turn.x, state.turn.y, state.turn.z, state.turn.w };
    const simd_float3 ahead = vp_turn(q, (simd_float3){ 0, 0, -1 });
    if (simd_length(to) < 0.05f || simd_dot(ahead, simd_normalize(to)) < 0.5f) return;
    state.turn = vp_turn_towards(state.turn, ahead, simd_normalize(to));
    s_gaze.set(provider, &state);
}
static void vp_gaze_install(void) {
    const Class cls = objc_getClass("RSGazeInputProvider");
    const Method m = cls ? class_getInstanceMethod(cls, sel_registerName("headsetDidUpdate:withFrameDescription:")) : NULL;
    const Ivar provider = cls ? class_getInstanceVariable(cls, "_poseProvider") : NULL;
    s_gaze.get = (void (*)(void *, vp_gaze_state_t *))dlsym(RTLD_DEFAULT, "RCPInputPoseProviderGetState");
    s_gaze.set = (void (*)(void *, const vp_gaze_state_t *))dlsym(RTLD_DEFAULT, "RCPInputPoseProviderSetState");
    if (!m || !provider || !s_gaze.get || !s_gaze.set) { vp_xr_log("hand menu: the gaze cannot be aimed"); return; }
    s_gaze.provider = ivar_getOffset(provider);
    s_gaze.orig = (void (*)(id, SEL, id, id))method_getImplementation(m);
    method_setImplementation(m, (IMP)vp_hook_gaze);
}
