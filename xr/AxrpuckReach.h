// SPDX-License-Identifier: BSD-2-Clause-Patent
// How far a pinch from a distance reaches. backboardd's half of the library; after AxrpuckHandMenu.h.
//
// With real cameras visionOS moves the pinched point by more than the hand: 24N124, NaturalInputSupport, IndirectInteraction::
// _update_interaction_pose, and the values of its data store. Simulated hands go past that code (RealitySystemSupport, update_manipulator: the
// point moves as far as the hand, metre for metre), so the hand that visionOS is told of goes the longer way here.
//
// Not while a window is moved: that one lies on the line from the head or the shoulder through the hand itself (ProxyPlacementBehavior), so it
// goes the longer way already, and with it every tremble of the hand. Apple smooths real hands before that; ours are smoothed here.
#ifndef AXRPUCK_REACH_H
#define AXRPUCK_REACH_H
#include <math.h>
#include <stdbool.h>

#define VP_REACH_AFTER 0.1
#define VP_REACH_CLEAR 0.10f        // visionOS takes a hand less than 5 cm before a window, seen from the head, for a finger on it

typedef struct {bool on, near, moves; float smooth[3], drift[3]; float away, speed, last[3], more[3], shift[3], went, told; double at;} vp_reach_t;

// Apple's AccelerationCurveParameters {1.15, 2.8, 5, 1.5}: the gain of a hand at rest, of a fast one, how steep, how lopsided. m/s.
static inline float vp_reach_gain(float speed) {
    const float slow = 1.15f, fast = 2.8f, steep = 5, side = 1.5f, middle = 0.75f;
    const float rest = powf(1 + expf(steep * middle), side), low = (slow - fast / rest) / (1 - 1 / rest);
    return low + (fast - low) / powf(1 + expf(-steep * (speed - middle)), side);
}

// A "one euro" filter: a hand at rest is held still, a fast one is hardly late.
static inline void vp_reach_smooth(vp_reach_t *r, float gone, bool afresh, float at[3]) {
    const float still = 1.0f, quick = 40, turn = 6.2831853f;           // Hz, Hz for each m/s
    if (afresh) for (int i = 0; i < 3; i++) r->smooth[i] = at[i], r->drift[i] = 0;
    else if (gone > 0.0005f) {
        float speed = 0;
        const float slow = 1 - expf(-turn * 2 * gone);
        for (int i = 0; i < 3; i++) {
            r->drift[i] += ((at[i] - r->last[i]) / gone - r->drift[i]) * slow;
            speed += r->drift[i] * r->drift[i];
        }
        const float take = 1 - expf(-turn * (still + quick * sqrtf(speed)) * gone);
        for (int i = 0; i < 3; i++) r->smooth[i] += (at[i] - r->smooth[i]) * take;
    }
    for (int i = 0; i < 3; i++) at[i] = r->smooth[i];
}

// `at`: the place of the pinching fingers in the world, of which visionOS is told what this leaves there. `head`: the eyes. `away`: how far it is
// to what is pinched; only the value at the pinch's beginning counts, as with Apple. `moves`: a window is being moved.
static inline void vp_reach_step(vp_reach_t *r, bool pinched, bool moves, double now, float away, const float head[3], float at[3]) {
    if (!pinched) {
        // visionOS sees the end of a pinch a picture or two late, and must not see the hand jump back before it.
        if (r->on) r->on = false, r->at = now;
        if (now - r->at < VP_REACH_AFTER) for (int i = 0; i < 3; i++) at[i] += r->shift[i];
        return;
    }
    if (!r->on) {
        *r = (vp_reach_t){.on = true, .away = away > 1 ? fminf(away, 10) : 1, .at = now};     // 1 also when it is not a number
        float reach = 0;
        for (int i = 0; i < 3; i++) {r->last[i] = at[i]; reach += (at[i] - head[i]) * (at[i] - head[i]);}
        r->near = away > 0 && sqrtf(reach) > away - VP_REACH_CLEAR;         // the finger is at the thing itself: that goes as far as the finger
        return;
    }
    if (r->near) return;
    const float gone = (float)(now - r->at);
    float by[3], way = 0;
    for (int i = 0; i < 3; i++) {by[i] = at[i] - r->last[i]; way += by[i] * by[i];}
    way = sqrtf(way);
    if (moves) {
        const float hand[3] = {at[0], at[1], at[2]};
        vp_reach_smooth(r, gone, !r->moves || way > 0.2f, at);
        if (!r->moves) memcpy(r->more, r->shift, sizeof(r->more));      // stays as it is from here on, for no jump
        r->moves = true;
        for (int i = 0; i < 3; i++) {
            at[i] += r->more[i];
            r->shift[i] = at[i] - hand[i];
            r->last[i] = hand[i];
        }
        if (gone > 0.0005f) r->at = now;
        return;
    }
    if (gone > 0.0005f) {
        // Apple's hands come at an even pace. Ours are read when a picture is made, so the speed is taken over 40 ms.
        r->speed += (way / gone - r->speed) * (1 - expf(-gone / 0.04f));
        const float gain = r->away * vp_reach_gain(r->speed);
        const bool jump = way > 0.2f;                               // recentred, or another hand
        for (int i = 0; i < 3; i++) {
            if (!jump) r->more[i] += by[i] * (gain * (i == 1 ? 1 : 1.25f) - 1);
            r->last[i] = at[i];
        }
        r->at = now;
        if (!jump) r->went += way;
    }
    const float hand[3] = {at[0], at[1], at[2]};
    float before = 0, after = 0, told = 0;
    for (int i = 0; i < 3; i++) {
        before += (at[i] - head[i]) * (at[i] - head[i]);
        at[i] += r->more[i];
        after += (at[i] - head[i]) * (at[i] - head[i]);
    }
    before = sqrtf(before); after = sqrtf(after);
    const float most = fmaxf(before, r->away - VP_REACH_CLEAR);
    if (after > most) for (int i = 0; i < 3; i++) at[i] = head[i] + (at[i] - head[i]) * most / after;
    for (int i = 0; i < 3; i++) {r->shift[i] = at[i] - hand[i]; told += r->shift[i] * r->shift[i];}
    r->told = fmaxf(r->told, sqrtf(told));
}

static vp_reach_t s_reach[2];
static atomic_bool s_window_moves;
// visionOS begins to move a window, or all of them (24N124), on a queue of its own. These two are asked for by message; what they share,
// _addRepositioningAssertionForIdentifier:, is called directly, so that a replacement of it is never reached. All arguments are whole registers.
static void (*s_orig_move)(id, SEL, id, uintptr_t, uintptr_t, id, id, id);
static void (*s_orig_move_all)(id, SEL, id, uintptr_t, id);
static void vp_hook_move(id self, SEL _cmd, id identifier, uintptr_t hand, uintptr_t behavior, id angle, id grabber, id completion) {
    atomic_store(&s_window_moves, true);
    s_orig_move(self, _cmd, identifier, hand, behavior, angle, grabber, completion);
}
static void vp_hook_move_all(id self, SEL _cmd, id identifier, uintptr_t hand, id completion) {
    atomic_store(&s_window_moves, true);
    s_orig_move_all(self, _cmd, identifier, hand, completion);
}
static void vp_reach_install(void) {
    const Class cls = objc_getClass("RSPlacementServer");
    const Method one = cls ? class_getInstanceMethod(cls, sel_registerName(
        "beginRepositioningPlacementWithIdentifier:handChirality:behavior:viewingAngle:grabberOffset:completion:")) : NULL;
    const Method all = cls ? class_getInstanceMethod(cls, sel_registerName("beginRepositioningWorkspaceWithPlacementIdentifier:handChirality:completion:"))
                           : NULL;
    if (!one || !all) {vp_xr_log("reach: moving windows is not seen"); return;}
    s_orig_move = (void (*)(id, SEL, id, uintptr_t, uintptr_t, id, id, id))method_getImplementation(one);
    s_orig_move_all = (void (*)(id, SEL, id, uintptr_t, id))method_getImplementation(all);
    method_setImplementation(one, (IMP)vp_hook_move);
    method_setImplementation(all, (IMP)vp_hook_move_all);
}

// How far the thing is that the head points at: visionOS puts the ring of the gaze on it. 0: not known.
static float vp_reach_away(id driver, simd_float3 head) {
    static simd_float4x4 (*matrix)(void *);
    static bool asked;
    if (!asked) {asked = true; matrix = (simd_float4x4 (*)(void *))dlsym(RTLD_DEFAULT, "REEntityCalculateWorldMatrix4x4F");}
    const Ivar host_of = class_getInstanceVariable(object_getClass(driver), "_sharedSimulationHost");
    const id host = host_of ? object_getIvar(driver, host_of) : nil;
    const Ivar gaze = host ? class_getInstanceVariable(object_getClass(host), "_gazeCursorEntity") : NULL;
    void *const ring = gaze ? *(void **)((char *)(void *)host + ivar_getOffset(gaze)) : NULL;
    if (!matrix || !ring) return 0;
    const float away = simd_distance(matrix(ring).columns[3].xyz, head);
    return away > 0 && away < 100 ? away : 0;
}

static void vp_reach(id driver, int h, bool pinched, simd_float3 head, vp_re_pose_f *index, vp_re_pose_f *thumb, vp_re_pose_f *palm) {
    vp_reach_t *const r = &s_reach[h];
    const bool was = r->on;
    if (pinched && !was) atomic_store(&s_window_moves, false);
    const float away = pinched && !was ? vp_reach_away(driver, head) : 0;
    const float eyes[3] = {head.x, head.y, head.z};
    float at[3] = {index->position.x, index->position.y, index->position.z};
    vp_reach_step(r, pinched, atomic_load(&s_window_moves), (double)clock_gettime_nsec_np(CLOCK_UPTIME_RAW) * 1e-9, away, eyes, at);
    const simd_float4 by = (simd_float4){at[0], at[1], at[2], 0} - (simd_float4){index->position.x, index->position.y, index->position.z, 0};
    index->position += by; thumb->position += by; palm->position += by;
    if (pinched && !was) vp_xr_log("reach: %s pinch at %.2f m%s", h ? "right" : "left", (double)away, r->near ? ", by touch" : "");
    if (was && !pinched && r->moves) vp_xr_log("reach: %s hand moved a window", h ? "right" : "left");
    else if (was && !pinched && r->told > 0.01f)
        vp_xr_log("reach: %s hand went %.0f mm, visionOS was told up to %.0f mm more", h ? "right" : "left", (double)r->went * 1e3, (double)r->told * 1e3);
}
#endif
