// SPDX-License-Identifier: BSD-2-Clause-Patent
// Part of AxrpuckXr.c, used once there. The glasses turn a picture for what the head did since it was drawn, but cannot move it: a window
// a metre away stood still only as often as visionOS drew it, and as well as the head's place could be told 0.1 s ahead. So the composite,
// made for every refresh, looks every layer up from where the eyes will be when this picture is lit (AxrpuckMoveMath.h), and turns the
// layers to the pose of one of them, as AxrpuckLayerTurn.h does. It takes the place of _rt_monocular_composite_encode_and_commit: one pass
// with the same blending, and the pose's stamp behind it in the same command buffer, so no other job of the GPU gets in between.
#include "AxrpuckHands.h"
#include "AxrpuckMoveMath.h"
#include "AxrpuckPlaces.h"
#include <dispatch/dispatch.h>

static const unsigned char s_move_lib[] = {
#include "AxrpuckMoveLib.inc"
};
static struct {
    id device, library, pipeline[5], seat, hands, holes;    // over what is there. seat: one layer from the camera's place; hands: AxrpuckHands.h; holes: the same, for recordings
    uintptr_t format;
    bool failed, seat_failed, hands_failed, holes_failed;
} s_move;
typedef struct {bool ready, moves; uint32_t mode; vphone_openxr_frame_stamp_t stamp; axrpuck_view drawn[5]; bool known[5], placed[5]; axrpuck_view shown;} vp_move_plan_t;
static struct {bool valid, placed; uint64_t frame; float p[3];} s_move_told[5];
// What the last picture was made of, to draw it again from another place while its layers are there.
static struct {bool valid; size_t count; axrpuck_moves moves[2]; axrpuck_view shown, drawn[5]; bool inverted[2][5]; id pictures[2][5], depths[2][5]; float row[2][5];} s_move_last;
static struct {uint32_t pictures, moved, lost, slow, slower; double took, worst, way, furthest;} s_move_sum;
// Why pictures were only turned, not moved: counted for every refresh, told every ten seconds while there are any. vp_xr_log would be silent by then.
static struct {
    uint32_t all, flat, nowhere, unmoved;       // refreshes; a layer without two eyes; no layer with a pose; no place of the head for the time it is lit
    struct {uint32_t all, fresh, unknown, unplaced, shallow, late; double age, oldest, lost;} layer[5];   // fresh: new pictures; late: drawn for over 0.1 s before; lost: how old the pose of the last one without a place was
} s_move_why;
static void vp_move_told(void) {
    static uint32_t read;
    char text[VP_NEWS_TEXT];
    const vphone_openxr_latched_shm_t *const page = vp_xr_get_latched_shm_ro();
    for (int i = 0; page && i < 2 && vp_news_read((const vp_news_t *)((const char *)page + VP_NEWS_AT), &read, text); i++) vp_xr_tell("backboardd: %s", text);
    if (++s_move_why.all < 720) return;
    for (int i = 0; i < 5; i++) {
        if (!s_move_why.layer[i].all) continue;
        vp_xr_tell("still: layer %d in %u of %u, %u new; %u no pose, %u no place (last %.0f ms), %u no depth; %.0f ms old, at most %.0f, %u over 100; all: %u flat, %u nowhere, %u unmoved",
                     i, s_move_why.layer[i].all, s_move_why.all, s_move_why.layer[i].fresh, s_move_why.layer[i].unknown, s_move_why.layer[i].unplaced, s_move_why.layer[i].lost * 1e3,
                     s_move_why.layer[i].shallow, s_move_why.layer[i].age / s_move_why.layer[i].all * 1e3, s_move_why.layer[i].oldest * 1e3,
                     s_move_why.layer[i].late, s_move_why.flat, s_move_why.nowhere, s_move_why.unmoved);
    }
    memset(&s_move_why, 0, sizeof s_move_why);
}

#include "AxrpuckDepth.h"

static const axrpuck_places_t *vp_places(void) {
    const uint8_t *page = (const uint8_t *)vp_xr_get_shm();
    const axrpuck_places_t *places = page ? (const axrpuck_places_t *)(page + AXRPUCK_PLACES_AT) : NULL;
    return places && places->magic == AXRPUCK_PLACES_MAGIC ? places : NULL;
}
static bool vp_own_anchors(void) {return vp_places() != NULL;}
static uint64_t vp_ticks_to_ns(uint64_t ticks) {return (uint64_t)(vp_mach_ticks_to_seconds(ticks) * 1e9);}

// The wearer's hands as they are now. They come and go within a sixth of a second.
static struct {axrpuck_hand_model_t hand[2]; float opacity[2]; uint64_t looked;} s_hands;
static bool vp_hands_now(uint64_t now) {
    const uint8_t *page = (const uint8_t *)vp_xr_get_shm();
    axrpuck_hand_model_t hand[2];
    uint64_t ns = 0;
    const bool fresh = page && axrpuck_hands_read((const axrpuck_hands_t *)(page + AXRPUCK_HANDS_AT), &ns, hand) && (int64_t)(now - ns) < 200000000;
    const float step = s_hands.looked ? fminf(1, (float)(now - s_hands.looked) * 6e-9f) : 0;
    s_hands.looked = now;
    for (int i = 0; i < 2; i++) {
        const bool here = fresh && hand[i].tracked;
        if (here) s_hands.hand[i] = hand[i];
        s_hands.opacity[i] = fminf(1, fmaxf(0, s_hands.opacity[i] + (here ? step : -step)));
    }
    return s_hands.opacity[0] > 0 || s_hands.opacity[1] > 0;
}

static bool vp_move_pipelines(id device, uintptr_t format) {
    if (s_move.device == device && s_move.format == format && s_move.pipeline[4]) return true;
    if (s_move.failed) return false;
    for (int i = 0; i < 5; i++) {
        if (s_move.pipeline[i]) objc_release(s_move.pipeline[i]);
        s_move.pipeline[i] = nil;
    }
    id error = nil;
    if (s_move.device != device || !s_move.library) {
        if (s_move.library) objc_release(s_move.library);
        dispatch_data_t data = dispatch_data_create(s_move_lib, sizeof s_move_lib, NULL, DISPATCH_DATA_DESTRUCTOR_DEFAULT);
        s_move.library = ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_registerName("newLibraryWithData:error:"), (id)(void *)data, &error);
        dispatch_release(data);
        s_move.device = device;
    }
    id vertex = s_move.library ? ((id (*)(id, SEL, id))objc_msgSend)(s_move.library, sel_registerName("newFunctionWithName:"), vp_string("move_vertex")) : nil;
    bool ok = vertex != nil;
    for (int i = 0; i < 5 && ok; i++) {
        const char name[] = {'m', 'o', 'v', 'e', '_', (char)('1' + i), 0};
        id fragment = ((id (*)(id, SEL, id))objc_msgSend)(s_move.library, sel_registerName("newFunctionWithName:"), vp_string(name));
        id d = vp_send(vp_send((id)objc_getClass("MTLRenderPipelineDescriptor"), "alloc"), "init");
        vp_set_id(d, "setVertexFunction:", vertex);
        vp_set_id(d, "setFragmentFunction:", fragment);
        vp_set_u(vp_send_u(vp_send(d, "colorAttachments"), "objectAtIndexedSubscript:", 0), "setPixelFormat:", format);
        if (fragment) s_move.pipeline[i] = ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_registerName("newRenderPipelineStateWithDescriptor:error:"), d, &error);
        if (d) objc_release(d);
        if (fragment) objc_release(fragment);
        ok = s_move.pipeline[i] != nil;
    }
    if (vertex) objc_release(vertex);
    if (s_move.seat) objc_release(s_move.seat);
    if (s_move.hands) objc_release(s_move.hands);
    if (s_move.holes) objc_release(s_move.holes);
    s_move.seat = s_move.hands = s_move.holes = nil;
    s_move.format = format;
    s_move.failed = !ok;
    if (ok) vp_xr_log("move: ready, format %lu", (unsigned long)format);
    else vp_xr_log("move: not possible, %s: %s", s_move.library ? "pipeline" : "library", vp_error_text(error));
    return ok;
}

// What each layer was drawn for and what this picture is for. Not ready: composite as before.
static void vp_move_plan(uint8_t *desc, vp_move_plan_t *plan) {
    memset(plan, 0, sizeof *plan);
    const axrpuck_places_t *places = vp_places();
    if (!places || !places->mode || s_move.failed) return;
    vp_move_told();
    const uint64_t now = mach_absolute_time();
    vp_stereo_drawable_info_t info[5];
    vphone_openxr_frame_stamp_t stamp[5];
    int mode[5] = {-1, -1, -1, -1, -1};
    size_t main = 5;
    for (size_t i = 0; i < 5; i++) {
        const bool on = desc[0x80u + i] != 0u || (i == 0 && desc[0x85u] != 0u);
        if (!on) continue;
        if (!vp_extract_stereo_layer_drawable(desc, i, &info[i])) {s_move_why.flat++; return;}       // not two eyes: not ours
        mode[i] = 0;
        s_move_why.layer[i].all++;
        if (!vp_resolve_rendered_pose_stamp(desc, &info[i], &stamp[i], &mode[i])) mode[i] = -1;
        if (mode[i] <= 0) {s_move_why.layer[i].unknown++; continue;}
        plan->known[i] = true;
        memcpy(plan->drawn[i].q, stamp[i].head_quat, 16);
        if (!s_move_told[i].valid || s_move_told[i].frame != info[i].frame_num) {
            s_move_told[i].valid = true;
            s_move_told[i].frame = info[i].frame_num;
            // An app that draws for itself says with its picture where it took the head to be (userspace/arkit gave it the place).
            const float *const own = info[i].anchor_world_p;
            const bool anchored = mode[i] == 2 && isfinite(own[0] + own[1] + own[2]);
            if (anchored) memcpy(s_move_told[i].p, own, sizeof s_move_told[i].p);
            s_move_told[i].placed = anchored || axrpuck_places_told(places, stamp[i].host_timestamp_ns, s_move_told[i].p);
            if (!s_move_told[i].placed) {
                s_move_sum.lost++;
                s_move_why.layer[i].lost = stamp[i].host_timestamp_ns ? (double)(int64_t)(vp_ticks_to_ns(now) - stamp[i].host_timestamp_ns) * 1e-9 : -1;
            }
            s_move_why.layer[i].fresh++;
        }
        const double age = vp_mach_ticks_to_seconds(now) - info[i].presentation_time_s;
        s_move_why.layer[i].age += age;
        s_move_why.layer[i].late += age > 0.1;
        if (age > s_move_why.layer[i].oldest) s_move_why.layer[i].oldest = age;
        s_move_why.layer[i].unplaced += !s_move_told[i].placed;
        plan->placed[i] = s_move_told[i].placed;
        memcpy(plan->drawn[i].p, s_move_told[i].p, 12);
        if (main == 5 || info[i].presentation_time_s > info[main].presentation_time_s) main = i;
    }
    if (main == 5) {s_move_why.nowhere++; return;}
    if (plan->known[0] && info[main].presentation_time_s - info[0].presentation_time_s < 0.1) main = 0;     // as in vp_align_layers
    vp_report_layers(desc, info, stamp, mode, main);
    plan->stamp = stamp[main];
    memcpy(plan->shown.q, stamp[main].head_quat, 16);
    const uint64_t light = vp_ticks_to_ns(axr_frames_light(&s_frames.at, now, vp_ticks_to_ns(1000000)));
    static const uint32_t turns[4] = {0, 1, 4, 3};
    plan->mode = places->mode == 2 ? turns[light / 40000000000ull % 4] : places->mode;
    plan->moves = plan->mode && axrpuck_places_at(places, light, plan->shown.p);
    s_move_why.unmoved += plan->mode && !plan->moves;
    plan->ready = true;
}

static void vp_move_draw(id encoder, const axrpuck_moves *moves, const id *pictures, const id *depths, size_t count) {
    ((void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("setFragmentBytes:length:atIndex:"), moves, sizeof *moves, 0);
    for (size_t n = 0; n < count; n++)
        ((void (*)(id, SEL, id, uintptr_t))objc_msgSend)(encoder, sel_registerName("setFragmentTexture:atIndex:"), pictures[n], n);
    for (size_t n = 0; n < count; n++)
        if (depths[n]) ((void (*)(id, SEL, id, uintptr_t))objc_msgSend)(encoder, sel_registerName("setFragmentTexture:atIndex:"), depths[n], 5 + n);
    ((void (*)(id, SEL, uintptr_t, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("drawPrimitives:vertexStart:vertexCount:"), 3, 0, 3);
}
static bool vp_move_blended(id *pipeline, bool *failed, const char *corners, const char *colours, bool holes, const char *what) {
    if (*pipeline) return true;
    if (*failed || !s_move.library) return false;
    id error = nil;
    id vertex = ((id (*)(id, SEL, id))objc_msgSend)(s_move.library, sel_registerName("newFunctionWithName:"), vp_string(corners));
    id fragment = ((id (*)(id, SEL, id))objc_msgSend)(s_move.library, sel_registerName("newFunctionWithName:"), vp_string(colours));
    id d = vp_send(vp_send((id)objc_getClass("MTLRenderPipelineDescriptor"), "alloc"), "init");
    vp_set_id(d, "setVertexFunction:", vertex);
    vp_set_id(d, "setFragmentFunction:", fragment);
    id colour = vp_send_u(vp_send(d, "colorAttachments"), "objectAtIndexedSubscript:", 0);
    vp_set_u(colour, "setPixelFormat:", s_move.format);
    vp_set_u(colour, "setBlendingEnabled:", 1);
    vp_set_u(colour, "setSourceRGBBlendFactor:", 1 /* one */);
    vp_set_u(colour, "setSourceAlphaBlendFactor:", holes ? 0 : 1);
    vp_set_u(colour, "setDestinationRGBBlendFactor:", 5 /* one minus source alpha */);
    vp_set_u(colour, "setDestinationAlphaBlendFactor:", 5);
    if (vertex && fragment) *pipeline = ((id (*)(id, SEL, id, id *))objc_msgSend)(s_move.device, sel_registerName("newRenderPipelineStateWithDescriptor:error:"), d, &error);
    if (d) objc_release(d);
    if (fragment) objc_release(fragment);
    if (vertex) objc_release(vertex);
    *failed = !*pipeline;
    vp_xr_log("move: %s %s %s", what, *pipeline ? "ready" : "not possible", error ? vp_error_text(error) : "");
    return *pipeline != nil;
}
// The hands over what `encoder` has drawn, the farther one first. holes, for recordings: what is black, and so nothing in the glasses, lets the
// room's picture through, which has the hand itself; the sticks and balls are light on top of that, as they are for the wearer.
static void vp_hands_draw(id encoder, id pipeline, const axrpuck_view *shown, float side, const float tangents[4], float width) {
    void (*const bytes)(id, SEL, const void *, uintptr_t, uintptr_t) = (void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend;
    float away[2] = {0, 0};
    for (int i = 0; i < 2; i++) for (int k = 0; k < 3; k++) {
        const float d = s_hands.hand[i].joint[0][k] - shown->p[k];
        away[i] += d * d;
    }
    for (int n = 0; n < 2; n++) {
        const int i = n ^ (away[1] > away[0]);
        axrpuck_hand_seen seen;
        const uint32_t cells = s_hands.opacity[i] <= 0 ? 0 : axrpuck_hand_look(&s_hands.hand[i], i == 0, shown, side, tangents, width, s_hands.opacity[i], &seen);
        if (!cells) continue;
        vp_set_id(encoder, "setRenderPipelineState:", pipeline);
        bytes(encoder, sel_registerName("setVertexBytes:length:atIndex:"), &seen, sizeof seen, 0);
        bytes(encoder, sel_registerName("setFragmentBytes:length:atIndex:"), &seen, sizeof seen, 1);
        ((void (*)(id, SEL, uintptr_t, uintptr_t, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("drawPrimitives:vertexStart:vertexCount:instanceCount:"), 4 /* strips */, 0, 4, cells);
    }
}
// The right eye's picture again, into `to` (of the composite's format), with the eye at `seat` (axrpuck_view_from) and a view of `tangents`. False: not possible.
static bool vp_move_again(id commands, id to, const float seat[3], const float tangents[4]) {
    if (!s_move_last.valid || !vp_move_blended(&s_move.seat, &s_move.seat_failed, "move_vertex", "seat_fragment", false, "from the camera's place")) return false;
    const float side = 0.5f * s_cur_ipd_m;
    const axrpuck_view shown[2] = {axrpuck_view_from(&s_move_last.shown, -side, seat), axrpuck_view_from(&s_move_last.shown, side, seat)};
    id pass = vp_send((id)objc_getClass("MTLRenderPassDescriptor"), "renderPassDescriptor");
    id colour = vp_send_u(vp_send(pass, "colorAttachments"), "objectAtIndexedSubscript:", 0);
    const float *const behind = s_move_last.moves[1].background;
    vp_set_id(colour, "setTexture:", to);
    vp_set_u(colour, "setLoadAction:", 2);      // begins with the background
    vp_set_u(colour, "setStoreAction:", 1);
    ((void (*)(id, SEL, vp_mtl_clear_t))objc_msgSend)(colour, sel_registerName("setClearColor:"), (vp_mtl_clear_t){behind[0], behind[1], behind[2], behind[3]});
    id encoder = colour ? ((id (*)(id, SEL, id))objc_msgSend)(commands, sel_registerName("renderCommandEncoderWithDescriptor:"), pass) : nil;
    if (!encoder) return false;
    void (*const bytes)(id, SEL, const void *, uintptr_t, uintptr_t) = (void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend;
    void (*const texture)(id, SEL, id, uintptr_t) = (void (*)(id, SEL, id, uintptr_t))objc_msgSend;
    vp_set_id(encoder, "setRenderPipelineState:", s_move.seat);
    for (size_t n = 0; n < s_move_last.count; n++) {
        const float how[4] = {0.15f /* metres: nothing is nearer */, 1, 0, 0};
        bytes(encoder, sel_registerName("setFragmentBytes:length:atIndex:"), how, sizeof how, 1);
        for (int eye = 1; eye >= 0; eye--) {        // what the right one does not see, the left one may
            axrpuck_layer layer = s_move_last.moves[eye].layer[n];
            float kept[3];      // at's fourth column is not the view's
            for (int k = 0; k < 3; k++) kept[k] = layer.at[k][3];
            axrpuck_layer_look(&s_move_last.drawn[n], &shown[eye], eye ? side : -side, eye ? s_cur_right_tangents : s_cur_left_tangents, tangents,
                               s_move_last.inverted[eye][n], &layer);
            for (int k = 0; k < 3; k++) layer.at[k][3] = k < 2 ? kept[k] : s_move_last.row[eye][n];
            const uintptr_t at = eye ? 0 : 2;
            bytes(encoder, sel_registerName("setFragmentBytes:length:atIndex:"), &layer, sizeof layer, at);
            texture(encoder, sel_registerName("setFragmentTexture:atIndex:"), s_move_last.pictures[eye][n], at);
            if (s_move_last.depths[eye][n]) texture(encoder, sel_registerName("setFragmentTexture:atIndex:"), s_move_last.depths[eye][n], at + 1);
        }
        ((void (*)(id, SEL, uintptr_t, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("drawPrimitives:vertexStart:vertexCount:"), 3, 0, 3);
    }
    if ((s_hands.opacity[0] > 0 || s_hands.opacity[1] > 0) && vp_move_blended(&s_move.holes, &s_move.holes_failed, "hands_vertex", "hands_fragment", true, "hands in recordings")) {
        // In front of everything: from here the tries of hands_fragment do not find what is nearer.
        static const axrpuck_moves none;
        bytes(encoder, sel_registerName("setFragmentBytes:length:atIndex:"), &none, sizeof none, 0);
        vp_hands_draw(encoder, s_move.holes, &shown[1], side, tangents, (float)((uintptr_t (*)(id, SEL))objc_msgSend)(to, s_sel_width));
    }
    ((void (*)(id, SEL))objc_msgSend)(encoder, s_sel_endEncoding);
    return true;
}

static bool vp_move_composite(uint8_t *desc, void *metal_ctx, id target, const vp_move_plan_t *plan, vp_rt_pair_t *out) {
    static const uint8_t order[5] = {4, 1, 0, 2, 3};    // from the farthest, as wakeboardd's; the intermission (layer 0's place) is last
    const axrpuck_places_t *places = vp_places();
    s_move_last.valid = false;
    if (!plan->ready || !places) return false;
    size_t layers[5], count = 0;
    for (int i = 0; i < 5; i++) if (desc[0x80u + order[i]]) layers[count++] = order[i];
    if (desc[0x85u] && !desc[0x80u]) layers[count++] = 0;
    if (!count) return false;
    const uintptr_t width = ((uintptr_t (*)(id, SEL))objc_msgSend)(target, s_sel_width), height = ((uintptr_t (*)(id, SEL))objc_msgSend)(target, s_sel_height);
    id device = ((id (*)(id, SEL))objc_msgSend)(target, s_sel_device);
    if (!vp_move_pipelines(device, ((uintptr_t (*)(id, SEL))objc_msgSend)(target, s_sel_pixelFormat))) return false;
    axrpuck_moves moves[2];
    id pictures[2][5], depths[2][5];
    memset(moves, 0, sizeof moves);
    const float *behind = desc[0x84u] ? *(const float *const *)(desc + 0x330u) : NULL;
    const float dark = desc[0x84u] ? *(const float *)(desc + 0x348u) : 0;
    for (uint32_t eye = 0; eye < 2u; eye++) {
        for (int k = 0; k < 3; k++) moves[eye].background[k] = behind ? *(const float *)((const uint8_t *)behind + 0xcd0u + 4 * k) * dark : 0;
        moves[eye].background[3] = dark;
        moves[eye].how[0] = plan->mode == 4;
        moves[eye].how[1] = (float)count;
        for (size_t n = 0; n < count; n++) {
            const size_t i = layers[n];
            const uint8_t *layer = desc + 0x1610u + i * 0x4a0u;
            pictures[eye][n] = *(const id *)(layer + 0x1c0u + eye * 0x150u);
            if (!pictures[eye][n]) return false;
            axrpuck_view drawn = plan->known[i] ? plan->drawn[i] : plan->shown;
            const bool moved = plan->moves && plan->known[i] && plan->placed[i];
            axrpuck_layer *const out = &moves[eye].layer[n];
            if (!moved) memcpy(drawn.p, plan->shown.p, sizeof drawn.p);
            axrpuck_layer_move(&drawn, &plan->shown, (eye ? 0.5f : -0.5f) * s_cur_ipd_m,
                               eye ? s_cur_right_tangents : s_cur_left_tangents, layer[0x1a2u] != 0u, out);
            if (!moved) memset(out->shift, 0, sizeof out->shift);
            s_move_last.drawn[n] = drawn;
            s_move_last.inverted[eye][n] = layer[0x1a2u] != 0u;
            out->at[0][3] = *(const float *)(layer + 0x80u);
            out->at[1][3] = i == 4 ? 0 : 1;             // layer 4 is an environment: all round, and far away where it has no depth
            if (i != 4) {
                out->guess[0] = places->near;
                out->guess[1] = 2 * places->near;
            }
            const uint8_t *view = layer + 0x1c0u + eye * 0x150u;
            const float *const project = (const float *)(view + 0xd0u);     // the drawn picture's projection, columns
            depths[eye][n] = *(const id *)(view + 8);
            // The display needs it only to move the layer; the camera's place is always another one (vp_move_again). Without it there, while a busy
            // processor told the head's place late, a hand's joints were 100 pixels beside the hand.
            const bool deep = depths[eye][n] && project[11] != 0 && project[14] != 0, used = (moved || plan->mode == 4) && plan->mode != 3;
            if (deep) {
                out->guess[2] = (float)((uintptr_t)vp_send(depths[eye][n], "width") / AXR_DEPTH_STEP);
                out->guess[3] = (float)((uintptr_t)vp_send(depths[eye][n], "height") / AXR_DEPTH_STEP);
            }
            depths[eye][n] = deep ? vp_depth_small(depths[eye][n], 1) : nil;
            if (!eye && !depths[eye][n]) s_move_why.layer[i].shallow++;
            s_move_last.depths[eye][n] = depths[eye][n];
            s_move_last.row[eye][n] = depths[eye][n] ? (float)*(const uint64_t *)(view + 0x128u) * out->guess[3] : -1;
            out->at[2][3] = used ? s_move_last.row[eye][n] : -1;
            if (!used) depths[eye][n] = nil;
            // value = (p10 * z + p14) / (p11 * z + p15) with z = -distance
            out->depth[0] = -project[10];
            out->depth[1] = project[14];
            out->depth[2] = -project[11];
            out->depth[3] = project[15];
            if (moved && !eye && n + 1 == count) {
                float way = 0;
                for (int k = 0; k < 3; k++) way += (plan->shown.p[k] - drawn.p[k]) * (plan->shown.p[k] - drawn.p[k]);
                way = sqrtf(way);
                s_move_sum.moved++;
                s_move_sum.way += way;
                if (way > s_move_sum.furthest) s_move_sum.furthest = way;
            }
        }
    }
    static uint32_t told;       // whether the layers bring their depth
    for (size_t n = 0; n < count; n++) {
        const size_t i = layers[n];
        if (told & 1u << i) continue;
        told |= 1u << i;
        const uint8_t *view = desc + 0x1610u + i * 0x4a0u + 0x1c0u;
        id depth = *(const id *)(view + 8);
        const float *const f = (const float *)(view + 0xd0);
        if (!depth) {vp_xr_log("move: layer %zu has no depth", i); continue;}
        vp_xr_log("move: layer %zu depth %p of %p, format %lu, %lux%lu, %lu slices, usage %#lx, storage %lu, surface %d; projection %f %f, %f %f %f %f", i, (void *)depth, (void *)vp_send(depth, "parentTexture"),
                  (unsigned long)vp_send(depth, "pixelFormat"), (unsigned long)vp_send(depth, "width"), (unsigned long)vp_send(depth, "height"),
                  (unsigned long)vp_send(depth, "arrayLength"), (unsigned long)vp_send(depth, "usage"), (unsigned long)vp_send(depth, "storageMode"),
                  vp_send(depth, "iosurface") != nil, (double)f[0], (double)f[5], (double)f[10], (double)f[14], (double)f[11], (double)f[15]);
    }
    void *pool = objc_autoreleasePoolPush();
    id queue = *(id *)((uint8_t *)metal_ctx + 0x18u);
    id commands = queue ? ((id (*)(id, SEL))objc_msgSend)(queue, s_sel_commandBuffer) : nil;
    id pass = vp_send((id)objc_getClass("MTLRenderPassDescriptor"), "renderPassDescriptor");
    id colour = vp_send_u(vp_send(pass, "colorAttachments"), "objectAtIndexedSubscript:", 0);
    vp_set_id(colour, "setTexture:", target);
    vp_set_u(colour, "setLoadAction:", 0);      // every pixel is written
    vp_set_u(colour, "setStoreAction:", 1);
    id encoder = commands && colour ? ((id (*)(id, SEL, id))objc_msgSend)(commands, sel_registerName("renderCommandEncoderWithDescriptor:"), pass) : nil;
    if (encoder) {
        const bool hands = vp_hands_now(vp_ticks_to_ns(mach_absolute_time())) &&
            vp_move_blended(&s_move.hands, &s_move.hands_failed, "hands_vertex", "hands_fragment", false, "hands");
        for (uint32_t eye = 0; eye < 2u; eye++) {
            ((void (*)(id, SEL, vp_mtl_viewport_t))objc_msgSend)(encoder, sel_registerName("setViewport:"),
                                                                 (vp_mtl_viewport_t){eye * (double)(width / 2), 0, (double)(width / 2), (double)height, 0, 1});
            vp_set_id(encoder, "setRenderPipelineState:", s_move.pipeline[count - 1]);
            vp_move_draw(encoder, &moves[eye], pictures[eye], depths[eye], count);
            if (hands) vp_hands_draw(encoder, s_move.hands, &plan->shown, (eye ? 0.5f : -0.5f) * s_cur_ipd_m, eye ? s_cur_right_tangents : s_cur_left_tangents, (float)(width / 2));
        }
        ((void (*)(id, SEL))objc_msgSend)(encoder, s_sel_endEncoding);
        memcpy(s_move_last.moves, moves, sizeof moves);
        s_move_last.shown = plan->shown;
        s_move_last.count = count;
        memcpy(s_move_last.pictures, pictures, sizeof pictures);
        s_move_last.valid = true;       // until the caller lets the layers go
        (void)vp_stamp_texture_via_metal_blit(metal_ctx, target, &plan->stamp, commands);
        const uint64_t from = mach_absolute_time();
        out->a = mach_continuous_time();
        ((void (*)(id, SEL))objc_msgSend)(commands, s_sel_commit);
        out->b = mach_continuous_time();
        ((void (*)(id, SEL))objc_msgSend)(commands, s_sel_waitUntilCompleted);
        // Nearly nothing but the GPU's time for others' jobs ahead of this one makes these differ.
        const double took = vp_mach_ticks_to_seconds(mach_absolute_time() - from);
        s_move_sum.took += took;
        s_move_sum.slow += took > 4e-3;
        s_move_sum.slower += took > 8e-3;
        if (took > s_move_sum.worst) s_move_sum.worst = took;
        if (++s_move_sum.pictures == 720) {
            vp_xr_log("move: 720 pictures, %u moved by %.1f mm, at most %.1f, %u drawn at an unknown place; done after %.2f ms, %u after more than 4, %u than 8, at most %.1f",
                      s_move_sum.moved, s_move_sum.moved ? s_move_sum.way / s_move_sum.moved * 1e3 : 0.0, s_move_sum.furthest * 1e3, s_move_sum.lost,
                      s_move_sum.took / 720 * 1e3, s_move_sum.slow, s_move_sum.slower, s_move_sum.worst * 1e3);
            memset(&s_move_sum, 0, sizeof s_move_sum);
        }
    }
    objc_autoreleasePoolPop(pool);
    return encoder != nil;
}
