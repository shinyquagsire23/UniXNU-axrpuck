// SPDX-License-Identifier: BSD-2-Clause-Patent
// How far away things are in a drawn picture, from backboardd to wakeboardd. Both hold a shared depth texture for it, but the GPU's depth
// unit draws into no linear memory, so NativeMetal gives each process an image of its own and the shared surface stays empty. Here
// backboardd writes every such picture that a pass has stored into that surface, a quarter as wide and high (AXR_DEPTH_STEP), slice below
// slice, as 32-bit floats (and more while somebody records); wakeboardd's composite (AxrpuckMove.h) reads it there. Included by AxrpuckXr.c.
#include "AxrpuckRoom.h"
#include <notify.h>
#include <objc/runtime.h>

enum {AXR_DEPTH_STEP = 4, AXR_DEPTH32 = 252, AXR_R32F = 55};
static const char s_depth_small_key, s_depth_written_key;

// The surface's texture for a shared depth texture (or a view of it), made once. nil: it is none.
static id vp_depth_small(id depth, uintptr_t usage) {
    if (!depth || vp_send(depth, "pixelFormat") != (id)(uintptr_t)AXR_DEPTH32) return nil;
    const SEL shareable = sel_registerName("isShareable");
    if (!((bool (*)(id, SEL))objc_msgSend)(depth, shareable)) {
        depth = vp_send(depth, "parentTexture");
        if (!depth || !((bool (*)(id, SEL))objc_msgSend)(depth, shareable)) return nil;
    }
    id small = objc_getAssociatedObject(depth, &s_depth_small_key);
    if (small) return small;
    id handle = vp_send(depth, "newSharedTextureHandle");
    void *surface = handle ? ((void *(*)(id, SEL))objc_msgSend)(handle, sel_registerName("ioSurface")) : NULL;
    id d = vp_send(vp_send((id)objc_getClass("MTLTextureDescriptor"), "alloc"), "init");
    vp_set_u(d, "setPixelFormat:", AXR_R32F);
    vp_set_u(d, "setWidth:", (uintptr_t)vp_send(depth, "width"));
    vp_set_u(d, "setHeight:", (uintptr_t)vp_send(depth, "height"));
    vp_set_u(d, "setUsage:", usage);
    if (surface) small = ((id (*)(id, SEL, id, void *, uintptr_t))objc_msgSend)(vp_send(depth, "device"), sel_registerName("newTextureWithDescriptor:iosurface:plane:"), d, surface, 0);
    static atomic_uint told;
    if (atomic_fetch_add(&told, 1) < 8) vp_xr_log("depth: %lux%lu, surface %p, %s", (unsigned long)vp_send(depth, "width"), (unsigned long)vp_send(depth, "height"), surface, small ? "small copy ready" : "no small copy");
    if (small) {
        objc_setAssociatedObject(depth, &s_depth_small_key, small, OBJC_ASSOCIATION_RETAIN);
        objc_release(small);
    }
    if (d) objc_release(d);
    if (handle) objc_release(handle);
    return small;
}

// backboardd's half: a pass that keeps such a depth picture is noted at its command buffer, which copies it at the end.
static id (*s_orig_render_encoder)(id, SEL, id);
static void (*s_orig_commit)(id, SEL);
static id s_depth_pipeline[3];      // depth_small, and while somebody records with the room behind: depth_fine, depth_tiles (seat_fragment)

static bool vp_depth_wanted(void) {
    static int s_token = -1;
    static atomic_bool s_wanted;
    static atomic_int s_state;      // 0: not registered, 1: being so, 2: is
    int none = 0, changed = 0;
    if (atomic_compare_exchange_strong(&s_state, &none, 1)) atomic_store(&s_state, notify_register_check(AXRPUCK_ROOM_WANTED, &s_token) == NOTIFY_STATUS_OK ? 2 : 1);
    uint64_t state = 0;
    if (atomic_load(&s_state) == 2 && notify_check(s_token, &changed) == NOTIFY_STATUS_OK && changed && notify_get_state(s_token, &state) == NOTIFY_STATUS_OK)
        atomic_store(&s_wanted, state != 0);
    return atomic_load(&s_wanted);
}

static id vp_hook_render_encoder(id self, SEL _cmd, id pass) {
    id attachment = vp_send(pass, "depthAttachment"), depth = vp_send(attachment, "texture");
    if (depth) {
        const uintptr_t store = (uintptr_t)vp_send(attachment, "storeAction");
        if (store == 2 || store == 3) depth = vp_send(attachment, "resolveTexture");    // MultisampleResolve, StoreAndMultisampleResolve
        if (store && vp_depth_small(depth, 2 | 1)) objc_setAssociatedObject(self, &s_depth_written_key, depth, OBJC_ASSOCIATION_RETAIN);
    }
    return s_orig_render_encoder(self, _cmd, pass);
}
static void vp_hook_commit(id self, SEL _cmd) {
    id depth = objc_getAssociatedObject(self, &s_depth_written_key);
    if (depth) {
        void *pool = objc_autoreleasePoolPush();
        id small = vp_depth_small(depth, 2 | 1), encoder = vp_send(self, "computeCommandEncoder");
        if (small && encoder) {
            const uint32_t rows = (uint32_t)(uintptr_t)vp_send(depth, "height") / AXR_DEPTH_STEP;
            const vp_mtl_size_t grid = {(uintptr_t)vp_send(depth, "width") / AXR_DEPTH_STEP, rows, (uintptr_t)vp_send(depth, "arrayLength")}, group = {16, 4, 1};
            vp_set_id(encoder, "setComputePipelineState:", s_depth_pipeline[0]);
            ((void (*)(id, SEL, id, uintptr_t))objc_msgSend)(encoder, sel_registerName("setTexture:atIndex:"), depth, 0);
            ((void (*)(id, SEL, id, uintptr_t))objc_msgSend)(encoder, sel_registerName("setTexture:atIndex:"), small, 1);
            ((void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("setBytes:length:atIndex:"), &rows, sizeof rows, 0);
            ((void (*)(id, SEL, vp_mtl_size_t, vp_mtl_size_t))objc_msgSend)(encoder, sel_registerName("dispatchThreads:threadsPerThreadgroup:"), grid, group);
            if (grid.depth == 2 && vp_depth_wanted()) {
                const uint32_t size[2] = {(uint32_t)grid.width, rows};
                const vp_mtl_size_t grids[2] = {{grid.width * 2, rows * 2u, 2}, {(grid.width + 15) / 16, (rows + 15u) / 16u, 2}};
                ((void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("setBytes:length:atIndex:"), size, sizeof size, 0);
                for (int i = 0; i < 2; i++) {
                    vp_set_id(encoder, "setComputePipelineState:", s_depth_pipeline[1 + i]);
                    ((void (*)(id, SEL, vp_mtl_size_t, vp_mtl_size_t))objc_msgSend)(encoder, sel_registerName("dispatchThreads:threadsPerThreadgroup:"), grids[i], group);
                }
            }
        }
        vp_send(encoder, "endEncoding");
        objc_autoreleasePoolPop(pool);
        objc_setAssociatedObject(self, &s_depth_written_key, nil, OBJC_ASSOCIATION_RETAIN);
    }
    s_orig_commit(self, _cmd);
}
static void vp_depth_install(void) {
    static atomic_bool done;
    if (atomic_load_explicit(&done, memory_order_relaxed) || atomic_exchange(&done, true)) return;
    id (*create)(void) = (id (*)(void))dlsym(RTLD_DEFAULT, "MTLCreateSystemDefaultDevice");
    void *pool = objc_autoreleasePoolPush();
    id device = create ? create() : nil, queue = vp_send(device, "newCommandQueue"), buffer = vp_send(queue, "commandBuffer"), error = nil;
    dispatch_data_t data = dispatch_data_create(s_move_lib, sizeof s_move_lib, NULL, DISPATCH_DATA_DESTRUCTOR_DEFAULT);
    id library = device ? ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_registerName("newLibraryWithData:error:"), (id)(void *)data, &error) : nil;
    dispatch_release(data);
    static const char *const names[3] = {"depth_small", "depth_fine", "depth_tiles"};
    for (int i = 0; i < 3; i++) {
        id function = library ? ((id (*)(id, SEL, id))objc_msgSend)(library, sel_registerName("newFunctionWithName:"), vp_string(names[i])) : nil;
        if (function) s_depth_pipeline[i] = ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_registerName("newComputePipelineStateWithFunction:error:"), function, &error);
        if (function) objc_release(function);
    }
    Method render = buffer ? class_getInstanceMethod(object_getClass(buffer), sel_registerName("renderCommandEncoderWithDescriptor:")) : NULL;
    Method commit = buffer ? class_getInstanceMethod(object_getClass(buffer), sel_registerName("commit")) : NULL;
    if (s_depth_pipeline[0] && s_depth_pipeline[1] && s_depth_pipeline[2] && render && commit) {
        s_orig_commit = (void (*)(id, SEL))method_getImplementation(commit);
        s_orig_render_encoder = (id (*)(id, SEL, id))method_getImplementation(render);
        method_setImplementation(commit, (IMP)vp_hook_commit);
        method_setImplementation(render, (IMP)vp_hook_render_encoder);
    }
    vp_xr_log("depth: %s in %s", s_orig_commit ? "copied for the compositor" : "not copied", buffer ? object_getClassName(buffer) : "no buffer");
    if (library) objc_release(library);
    if (queue) objc_release(queue);
    objc_autoreleasePoolPop(pool);
}
