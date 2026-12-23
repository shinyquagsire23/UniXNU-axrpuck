// SPDX-License-Identifier: BSD-2-Clause-Patent
// Part of AxrpuckXr.c, used once there. visionOS hands wakeboardd the windows (layer 0) and an environment (layer 4) as separate
// pictures, each drawn when its program got to it and so for its own head pose. The monocular composite lays them over each other as
// they are, and the glasses then turn the result by the one pose in its header: with an environment open, the windows shook (seen by
// the wearer, 2026-12-22). So before the composite every other layer is turned to the pose of one of them. The drawing is done with two
// shaders of wakeboardd's own library, which put a textured rectangle through a matrix; the matrix is AxrpuckLayerTurnMath.h's.
#include "AxrpuckLayerTurnMath.h"

typedef struct {double x, y, w, h, near, far;} vp_mtl_viewport_t;
typedef struct {double r, g, b, a;} vp_mtl_clear_t;

static struct {
    id device, library, pipeline, target[5][2];
    uintptr_t format;
    bool failed;
} s_turn;

static id vp_send(id object, const char *name) {return object ? ((id (*)(id, SEL))objc_msgSend)(object, sel_registerName(name)) : nil;}
static id vp_send_u(id object, const char *name, uintptr_t a) {return object ? ((id (*)(id, SEL, uintptr_t))objc_msgSend)(object, sel_registerName(name), a) : nil;}
static void vp_set_u(id object, const char *name, uintptr_t a) {if (object) ((void (*)(id, SEL, uintptr_t))objc_msgSend)(object, sel_registerName(name), a);}
static void vp_set_id(id object, const char *name, id a) {if (object) ((void (*)(id, SEL, id))objc_msgSend)(object, sel_registerName(name), a);}
static id vp_string(const char *text) {
    return ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"), text);
}
static const char *vp_error_text(id error) {
    id text = vp_send(error, "localizedDescription");
    return text ? ((const char *(*)(id, SEL))objc_msgSend)(text, sel_registerName("UTF8String")) : "no reason given";
}

static bool vp_turn_pipeline(id device, uintptr_t format) {
    if (s_turn.pipeline && s_turn.device == device && s_turn.format == format) return true;
    if (s_turn.failed) return false;
    if (s_turn.device != device) {
        if (s_turn.library) objc_release(s_turn.library);
        s_turn.library = nil;
        for (int i = 0; i < 10; i++) {
            id *slot = &s_turn.target[i / 2][i % 2];
            if (*slot) objc_release(*slot);
            *slot = nil;
        }
        s_turn.device = device;
    }
    if (s_turn.pipeline) objc_release(s_turn.pipeline);
    s_turn.pipeline = nil;
    id error = nil;
    if (!s_turn.library) {
        id url = ((id (*)(id, SEL, id))objc_msgSend)((id)objc_getClass("NSURL"), sel_registerName("fileURLWithPath:"),
                                                      vp_string("/usr/share/wakeboardd.bundle/default.metallib"));
        s_turn.library = ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_registerName("newLibraryWithURL:error:"), url, &error);
    }
    id vertex = s_turn.library ? ((id (*)(id, SEL, id))objc_msgSend)(s_turn.library, sel_registerName("newFunctionWithName:"),
                                                                    vp_string("intermission_renderer_vertex_shader")) : nil;
    id fragment = s_turn.library ? ((id (*)(id, SEL, id))objc_msgSend)(s_turn.library, sel_registerName("newFunctionWithName:"),
                                                                      vp_string("renderer_material_fragment_shader")) : nil;
    if (vertex && fragment) {
        id d = vp_send(vp_send((id)objc_getClass("MTLRenderPipelineDescriptor"), "alloc"), "init");
        vp_set_id(d, "setVertexFunction:", vertex);
        vp_set_id(d, "setFragmentFunction:", fragment);
        vp_set_u(vp_send_u(vp_send(d, "colorAttachments"), "objectAtIndexedSubscript:", 0), "setPixelFormat:", format);
        s_turn.pipeline = ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_registerName("newRenderPipelineStateWithDescriptor:error:"), d, &error);
        if (d) objc_release(d);
    }
    if (vertex) objc_release(vertex);
    if (fragment) objc_release(fragment);
    s_turn.format = format;
    s_turn.failed = !s_turn.pipeline;
    if (s_turn.failed) vp_xr_log("layers: no turning, %s: %s", s_turn.library ? "pipeline" : "library", vp_error_text(error));
    else vp_xr_log("layers: turning ready, format %lu", (unsigned long)format);
    return !s_turn.failed;
}

// One eye of one layer: draws it turned into a texture of ours, which takes its place in the descriptor.
static bool vp_turn_eye(id commands, uint8_t *layer, size_t index, uint32_t eye, const float from[4], const float to[4]) {
    uint8_t *view = layer + 0x1c0u + (size_t)eye * 0x150u;
    id source = *(id *)view;
    if (!source) return false;
    const uintptr_t width = ((uintptr_t (*)(id, SEL))objc_msgSend)(source, s_sel_width);
    const uintptr_t height = ((uintptr_t (*)(id, SEL))objc_msgSend)(source, s_sel_height);
    const uintptr_t format = ((uintptr_t (*)(id, SEL))objc_msgSend)(source, s_sel_pixelFormat);
    const uintptr_t slices = ((uintptr_t (*)(id, SEL))objc_msgSend)(source, s_sel_arrayLength);
    const uint64_t slice = *(const uint64_t *)(view + 0x128u);
    id device = ((id (*)(id, SEL))objc_msgSend)(source, s_sel_device);
    if (!width || !height || slice >= slices || !vp_turn_pipeline(device, format)) return false;
    id *target = &s_turn.target[index][eye];
    if (*target && (((uintptr_t (*)(id, SEL))objc_msgSend)(*target, s_sel_width) != width ||
                    ((uintptr_t (*)(id, SEL))objc_msgSend)(*target, s_sel_height) != height ||
                    ((uintptr_t (*)(id, SEL))objc_msgSend)(*target, s_sel_pixelFormat) != format)) {
        objc_release(*target);
        *target = nil;
    }
    if (!*target) {
        id d = vp_send(vp_send((id)objc_getClass("MTLTextureDescriptor"), "alloc"), "init");
        vp_set_u(d, "setTextureType:", 3);  // 2D array: the composite samples slice 0 of one
        vp_set_u(d, "setPixelFormat:", format);
        vp_set_u(d, "setWidth:", width);
        vp_set_u(d, "setHeight:", height);
        vp_set_u(d, "setArrayLength:", 1);
        vp_set_u(d, "setStorageMode:", 2);  // private
        vp_set_u(d, "setUsage:", 1 | 4);    // read by shaders, drawn into
        *target = ((id (*)(id, SEL, id))objc_msgSend)(device, sel_registerName("newTextureWithDescriptor:"), d);
        if (d) objc_release(d);
        if (!*target) return false;
    }
    const vp_nsrange_t level = {0u, 1u}, one = {(uintptr_t)slice, 1u};
    id flat = ((id (*)(id, SEL, uintptr_t, uintptr_t, vp_nsrange_t, vp_nsrange_t))objc_msgSend)(source, s_sel_newTextureView, format, (uintptr_t)2u, level, one);
    if (!flat) return false;
    id pass = vp_send((id)objc_getClass("MTLRenderPassDescriptor"), "renderPassDescriptor");
    id colour = vp_send_u(vp_send(pass, "colorAttachments"), "objectAtIndexedSubscript:", 0);
    vp_set_id(colour, "setTexture:", *target);
    vp_set_u(colour, "setLoadAction:", 2);  // clear: nothing was drawn beyond the edge
    vp_set_u(colour, "setStoreAction:", 1);
    if (colour) ((void (*)(id, SEL, vp_mtl_clear_t))objc_msgSend)(colour, sel_registerName("setClearColor:"), (vp_mtl_clear_t){0, 0, 0, 0});
    id encoder = pass ? ((id (*)(id, SEL, id))objc_msgSend)(commands, sel_registerName("renderCommandEncoderWithDescriptor:"), pass) : nil;
    if (encoder) {
        axrpuck_turn_vertex vertices[4];
        axrpuck_turn_params params;
        const uint8_t zero = 0;
        const SEL bytes = sel_registerName("setVertexBytes:length:atIndex:");
        axrpuck_layer_turn(from, to, eye ? s_cur_right_tangents : s_cur_left_tangents, layer[0x1a2u] != 0u, vertices, &params);
        vp_set_id(encoder, "setRenderPipelineState:", s_turn.pipeline);
        ((void (*)(id, SEL, vp_mtl_viewport_t))objc_msgSend)(encoder, sel_registerName("setViewport:"),
                                                             (vp_mtl_viewport_t){0, 0, (double)width, (double)height, 0, 1});
        ((void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend)(encoder, bytes, vertices, sizeof vertices, 0);
        ((void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend)(encoder, bytes, &params, sizeof params, 1);
        ((void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend)(encoder, bytes, &zero, sizeof zero, 2);
        ((void (*)(id, SEL, id, uintptr_t))objc_msgSend)(encoder, sel_registerName("setFragmentTexture:atIndex:"), flat, 0);
        ((void (*)(id, SEL, uintptr_t, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("drawPrimitives:vertexStart:vertexCount:"), 4, 0, 4);
        ((void (*)(id, SEL))objc_msgSend)(encoder, s_sel_endEncoding);
    }
    objc_release(flat);
    return encoder != nil;
}

// What each layer says about itself, whenever that changes and every 300 composites with two layers: at most 200 lines a boot.
static void vp_report_layers(const uint8_t *desc, const vp_stereo_drawable_info_t info[5], const vphone_openxr_frame_stamp_t stamp[5],
                             const int mode[5], size_t main) {
    static uint64_t last;
    static uint32_t since, lines;
    uint64_t signature = main;
    unsigned active = 0;
    for (size_t i = 0; i < 5; i++) {
        const uint8_t *layer = desc + 0x1610u + i * 0x4a0u;
        const bool on = desc[0x80u + i] != 0u || (i == 0 && desc[0x85u] != 0u);
        active += on;
        signature = signature * 256 + (on ? 128u + (layer[0x1b8u] & 3u) * 32u + (layer[0x1a1u] & 1u) * 16u + (layer[0x179u] & 3u) * 4u + (uint32_t)mode[i] : 0u);
    }
    if (lines >= 200 || (signature == last && (active < 2 || ++since < 300))) return;
    last = signature;
    since = 0;
    lines++;
    const double shown = *(const double *)(desc + 0x30);
    for (size_t i = 0; i < 5; i++) {
        const uint8_t *layer = desc + 0x1610u + i * 0x4a0u;
        if (!desc[0x80u + i] && !(i == 0 && desc[0x85u])) continue;
        vp_xr_log("layer %zu%s: views %u opacity %.2f headlocked %u anchor %u/%d flipped %u mode %d frame %llu age %.0f ms, %.2f degrees off",
                  i, i == main ? " (main)" : i == 0 && desc[0x85u] ? " (intermission)" : "", *(const uint32_t *)(layer + 0x1b8u),
                  (double)*(const float *)(layer + 0x80u), layer[0x1a1u], layer[0x179u], *(const int32_t *)(layer + 0x150u), layer[0x1a2u], mode[i],
                  (unsigned long long)*(const uint64_t *)(layer + 0x68u), mode[i] >= 0 ? (shown - info[i].presentation_time_s) * 1e3 : 0.0,
                  mode[i] >= 0 && main < 5 ? (double)axrpuck_turn_angle(stamp[i].head_quat, stamp[main].head_quat) : 0.0);
    }
}

// True when *out_stamp holds the pose that every layer now has; false leaves the choice to vp_resolve_rendered_pose_stamp, as with one layer.
static bool vp_align_layers(uint8_t *desc, void *metal_ctx, vphone_openxr_frame_stamp_t *out_stamp) {
    static uint32_t composites, turned;
    static float furthest;
    vp_stereo_drawable_info_t info[5];
    vphone_openxr_frame_stamp_t stamp[5];
    int mode[5] = {-1, -1, -1, -1, -1};
    bool usable[5] = {false};
    unsigned count = 0;
    size_t main = 5;
    for (size_t i = 0; i < 5; i++) {
        // Mode 0 is only the newest pose, not the layer's own. The layer's "headlocked" byte (0x1a1) does not count: with it as a reason
        // to leave a layer alone, v256 aligned nothing while the wearer saw windows and environment move apart.
        if (!vp_extract_stereo_layer_drawable(desc, i, &info[i])) continue;
        mode[i] = 0;
        if (!vp_resolve_rendered_pose_stamp(desc, &info[i], &stamp[i], &mode[i])) {mode[i] = -1; continue;}
        if (mode[i] == 0) continue;
        usable[i] = true;
        count++;
        if (main == 5 || info[i].presentation_time_s > info[main].presentation_time_s) main = i;
    }
    // The windows as they are, for sharp text, unless their picture has become old: turned far, it would show its edge.
    if (usable[0] && info[main].presentation_time_s - info[0].presentation_time_s < 0.1) main = 0;
    vp_report_layers(desc, info, stamp, mode, main);
    if (count < 2 || s_turn.failed) return false;
    void *pool = objc_autoreleasePoolPush();
    id queue = *(id *)((uint8_t *)metal_ctx + 0x18u);
    id commands = queue ? ((id (*)(id, SEL))objc_msgSend)(queue, s_sel_commandBuffer) : nil;
    bool done = commands != nil;
    for (size_t i = 0; i < 5 && done; i++) {
        if (!usable[i] || i == main) continue;
        const float angle = axrpuck_turn_angle(stamp[i].head_quat, stamp[main].head_quat);
        if (angle > furthest) furthest = angle;
        if (angle < 0.01f) continue;
        uint8_t *layer = desc + 0x1610u + i * 0x4a0u;
        for (uint32_t eye = 0; eye < 2u && done; eye++) done = vp_turn_eye(commands, layer, i, eye, stamp[i].head_quat, stamp[main].head_quat);
        if (!done) break;
        for (uint32_t eye = 0; eye < 2u; eye++) {
            uint8_t *view = layer + 0x1c0u + (size_t)eye * 0x150u;
            *(id *)view = s_turn.target[i][eye];
            *(uint64_t *)(view + 0x128u) = 0;
        }
        layer[0x1a2u] = 0;  // drawn the right way up
        turned++;
    }
    if (commands) ((void (*)(id, SEL))objc_msgSend)(commands, s_sel_commit);  // the composite follows on the same queue
    objc_autoreleasePoolPop(pool);
    if (++composites % 600 == 1) {
        vp_xr_log("layers: %u aligned to layer %zu, %u turned, at most %.2f degrees, layer times %.3f %.3f", composites, main, turned,
                  (double)furthest, info[0].presentation_time_s, usable[4] ? info[4].presentation_time_s : 0.0);
        furthest = 0;
    }
    if (done) *out_stamp = stamp[main];
    return done;
}
