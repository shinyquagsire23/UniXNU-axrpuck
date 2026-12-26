// SPDX-License-Identifier: BSD-2-Clause-Patent
// Part of AxrpuckXr.c, used once there. Looking at one's open hand brings up visionOS's hand menu (Home; turned over: Control Center). Apple's
// input session recognises that from ARKit's hands and tells RCPNaturalInputHandler, which moves the menu's anchor and shows it; the simulated
// hands we drive do without both. So: recognise it here, from the palm and the head, and tell a handler of our own the same way. There is no
// eye tracking: where the head points counts as the gaze.
#include <simd/simd.h>

enum { VP_MENU_AWAY = 0, VP_MENU_PALM = 1, VP_MENU_BACK = 2 };      /* the last two are Apple's gesture numbers */
typedef struct { int state; int wait, lost; } vp_hand_menu_t;

static simd_float3 vp_turn(const float q[4], simd_float3 v) {
    const simd_float3 u = { q[0], q[1], q[2] };
    const simd_float3 t = 2.0f * simd_cross(u, v);
    return v + q[3] * t + simd_cross(u, t);
}
/* One step for one hand, about 72 a second. facing: 1 = the palm towards the head, -1 = its back. look: cosine between the head's direction and
 * the hand. It takes a clear look at an open palm to begin, and less to go on. While fingers pinch, the hand turns a little: nothing changes then. */
static int vp_hand_menu_step(vp_hand_menu_t *m, bool tracked, bool pinched, float facing, float look, float away) {
    const bool near = tracked && away > 0.15f && away < 0.80f;
    if (m->state == VP_MENU_AWAY) {
        m->wait = near && !pinched && facing > 0.75f && look > 0.93f ? m->wait + 1 : 0;
        m->lost = 0;
        if (m->wait >= 8) m->state = VP_MENU_PALM;
        return m->state;
    }
    m->wait = 0;
    if (pinched && tracked) { m->lost = 0; return m->state; }
    if (near && look > 0.85f && facing > 0.35f) { m->lost = 0; return m->state = VP_MENU_PALM; }
    if (near && look > 0.85f && facing < -0.35f) { m->lost = 0; return m->state = VP_MENU_BACK; }
    if (++m->lost > (near && look > 0.85f ? 36 : 12)) *m = (vp_hand_menu_t){ 0 };     /* half a second for turning it over */
    return m->state;
}
/* Where the menu hangs: a little above the palm and towards the head, upright, facing the head. */
static simd_float4x4 vp_hand_menu_place(simd_float3 palm, simd_float3 head) {
    const simd_float3 to = head - palm;
    const simd_float3 z = simd_length_squared(to) > 1e-6f ? simd_normalize(to) : (simd_float3){ 0, 0, 1 };
    simd_float3 x = simd_cross((simd_float3){ 0, 1, 0 }, z);
    x = simd_length_squared(x) > 1e-4f ? simd_normalize(x) : (simd_float3){ 1, 0, 0 };
    const simd_float3 y = simd_cross(z, x), p = palm + 0.05f * y + 0.03f * z;
    return (simd_float4x4){ { simd_make_float4(x, 0), simd_make_float4(y, 0), simd_make_float4(z, 0), simd_make_float4(p, 1) } };
}

static struct { id handler; bool tried; int told; vp_hand_menu_t hand[2]; } s_menu;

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
    for (int h = 0; h < 2; h++) {
        const vphone_openxr_hand_t *const hand = &pkt->hands[h];
        vp_hand_menu_t *const m = &s_menu.hand[h];
        const int before = m->state;
        simd_float3 palm = { 0, 0, 0 };
        float facing = 0, look = 0, away = 0, q[4];
        const bool known = tracked[h] && vphone_openxr_quat_normalize(hand->palm_quat, q);
        if (known) {
            palm = base.xyz + (simd_float3){ hand->palm_pos[0], hand->palm_pos[1], hand->palm_pos[2] };
            const simd_float3 to = palm - head;
            away = simd_length(to);
            if (away > 0.01f) {
                look = simd_dot(ahead, to / away);
                facing = simd_dot(vp_turn(q, (simd_float3){ 0, -1, 0 }), -to / away);       /* OpenXR: +Y comes out of the hand's back */
            }
        }
        const int now = vp_hand_menu_step(m, known, (hand->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) != 0, facing, look, away);
        if (now == VP_MENU_AWAY && before == VP_MENU_AWAY) continue;
        const id handler = vp_menu_handler(driver);
        if (!handler) return;
        if (now != before && s_menu.told < 40) {
            s_menu.told++;
            vp_xr_log("hand menu: %s hand %s", h ? "right" : "left", now == VP_MENU_PALM ? "open" : now == VP_MENU_BACK ? "turned over" : "away");
        }
        if (!known && now != VP_MENU_AWAY) continue;                /* it stays where it was */
        static simd_float4x4 place[2];
        if (known) place[h] = vp_hand_menu_place(palm, head);
        for (int gesture = VP_MENU_PALM; gesture <= VP_MENU_BACK; gesture++) {
            ((void (*)(id, SEL, uint64_t, uint64_t, const simd_float4x4 *, float, float, uint64_t))objc_msgSend)(
                handler, sel_registerName("handleMauiGesture:phase:pose:progress:anchorNormalizedMotion:forHand:"), (uint64_t)gesture,
                now == gesture ? 3 : 0, &place[h], now == gesture ? 1.0f : 0.0f, 0.0f, (uint64_t)h);
        }
    }
}
