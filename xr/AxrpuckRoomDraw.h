// SPDX-License-Identifier: BSD-2-Clause-Patent
// Part of AxrpuckXr.c, used by AxrpuckCapture.h: puts the room behind one eye of a recorded picture (AxrpuckRoom.h).
#include "AxrpuckRoom.h"
#include <notify.h>

static struct {
    id device, pipeline, texture[3], drawn;     // drawn: what visionOS drew, as seen from the camera
    struct AxrpuckRoomHead head[3];
    _Atomic uint32_t turn;          // goes up whenever the room begins or ceases to be wanted
    _Atomic uint32_t latest;        // which has the newest picture, from 1, + 4 x the turn it came in
    dispatch_queue_t queue;
    uintptr_t format;
    uint64_t since;                 // when the recorder came; 0: there is none
    int token;
    bool registered, failed, told;
} s_room;

static const axrpuck_room_t *vp_room(void) {
    const uint8_t *page = (const uint8_t *)vp_xr_get_shm();
    const axrpuck_room_t *room = page ? (const axrpuck_room_t *)(page + AXRPUCK_ROOM_AT) : NULL;
    return room && room->magic == AXRPUCK_ROOM_MAGIC && atomic_load_explicit(&room->offered, memory_order_relaxed) ? room : NULL;
}
// Which texture has the newest picture, from 1; 0: none since the room is wanted this time.
static uint32_t vp_room_latest(void) {
    const uint32_t latest = atomic_load_explicit(&s_room.latest, memory_order_acquire);
    return latest >> 2 == (atomic_load_explicit(&s_room.turn, memory_order_relaxed) & 0x3fffffff) ? latest & 3 : 0;
}
// The camera needs a second to start and to find its exposure. Until then recorders are told of no picture: a screenshot takes the first.
static bool vp_room_wait(void) {
    const axrpuck_room_t *room = s_room.since && !s_room.failed ? vp_room() : NULL;
    if (!room) return false;
    const uint32_t latest = vp_room_latest(), count = latest ? s_room.head[latest - 1].count : 0;
    const double waited = vp_mach_ticks_to_seconds(mach_absolute_time() - s_room.since);
    const bool here = count >= AXRPUCK_ROOM_SETTLED;
    if (!here && waited < 3.3 /* royad has 4.2, from a little earlier (build-axrpuck-royad.py) */) return true;
    if (!s_room.told) vp_xr_log("room: %u pictures after %.2f s", count, waited);
    s_room.told = true;
    return false;
}
// Out of the processor's caches, into which this GPU does not look, and nobody else does this for a surface that a program wrote. Apple's
// GPUs do look; sys_dcache_flush() is only a barrier there.
static void vp_room_flush(const void *at, size_t size) {
#ifdef __arm64__
    for (uintptr_t line = (uintptr_t)at & ~(uintptr_t)63; line < (uintptr_t)at + size; line += 64) __asm__ volatile("dc cvac, %0" :: "r"(line));
    __asm__ volatile("dsb sy");
#endif
}
// Fetches the pictures as they come, on a queue of its own, into three surfaces in turn: the last one and the one before are left alone.
static void vp_room_fetch(void *of) {
    const uint32_t turn = (uint32_t)(uintptr_t)of;
    int (*const lock)(void *, uint32_t, uint32_t *) = (int (*)(void *, uint32_t, uint32_t *))dlsym(RTLD_DEFAULT, "IOSurfaceLock");
    int (*const unlock)(void *, uint32_t, uint32_t *) = (int (*)(void *, uint32_t, uint32_t *))dlsym(RTLD_DEFAULT, "IOSurfaceUnlock");
    void *(*const base)(void *) = (void *(*)(void *))dlsym(RTLD_DEFAULT, "IOSurfaceGetBaseAddress");
    if (!lock || !unlock || !base || atomic_load(&s_room.turn) != turn) return;
    uint32_t next = 0, pictures = 0;
    int refused = 0;
    while (atomic_load_explicit(&s_room.turn, memory_order_acquire) == turn) {
        void *const surface = (void *)vp_send(s_room.texture[next % 3], "iosurface");
        if (!surface || lock(surface, 0, NULL) != 0) break;
        uint8_t *const at = base(surface);
        size_t size = AXRPUCK_ROOM_BYTES;
        const int error = sysctlbyname("kern.axrpuck_room", at, &size, NULL, 0) ? errno : 0;
        const struct AxrpuckRoomHead head = *(const struct AxrpuckRoomHead *)at;
        if (!error) vp_room_flush(at, AXRPUCK_ROOM_BYTES);
        unlock(surface, 0, NULL);
        if (error || size != AXRPUCK_ROOM_BYTES || head.magic != AXRPUCK_ROOM_PICTURE) {
            if (error != EAGAIN && !refused++) vp_xr_log("room: no picture from the kernel: %d, %zu bytes", error, size);
            usleep(error == EAGAIN ? 10000 : 100000);
            continue;
        }
        s_room.head[next % 3] = head;
        atomic_store_explicit(&s_room.latest, turn << 2 | (next % 3 + 1), memory_order_release);
        next++;
        pictures++;
    }
    usleep(50000);          // whatever still draws the last one
    for (int i = 0; i < 3; i++) {
        void *const surface = (void *)vp_send(s_room.texture[i], "iosurface");
        if (surface && lock(surface, 0, NULL) == 0) {
            memset(base(surface), 0, AXRPUCK_ROOM_BYTES);
            vp_room_flush(base(surface), AXRPUCK_ROOM_BYTES);
            unlock(surface, 0, NULL);
        }
    }
    vp_xr_log("room: %u pictures fetched", pictures);
}
static bool vp_room_surfaces(id device) {
    if (s_room.texture[2]) return true;
    for (int i = 0; i < 3; i++)
        if (!s_room.texture[i]) s_room.texture[i] = vp_capture_new_picture(device, 81 /* BGRA8Unorm_sRGB */, AXRPUCK_ROOM_WIDE, AXRPUCK_ROOM_HIGH + 1, false);
    return s_room.texture[2] != nil;
}
static void vp_room_want(bool wanted, id device) {
    if (!s_room.registered) s_room.registered = notify_register_check(AXRPUCK_ROOM_WANTED, &s_room.token) == NOTIFY_STATUS_OK;
    if (s_room.registered) {
        notify_set_state(s_room.token, wanted);
        notify_post(AXRPUCK_ROOM_WANTED);
    }
    s_room.since = wanted ? mach_absolute_time() : 0;
    s_room.told = false;
    const uint32_t turn = atomic_fetch_add_explicit(&s_room.turn, 1, memory_order_acq_rel) + 1;
    if (!wanted || !vp_room() || !vp_room_surfaces(device)) return;
    if (!s_room.queue) s_room.queue = dispatch_queue_create("org.unixnu.puck.room", NULL);
    dispatch_async_f(s_room.queue, (void *)(uintptr_t)turn, vp_room_fetch);
}
static bool vp_room_pipeline(id device, uintptr_t format) {
    if (s_room.device == device && s_room.format == format && s_room.pipeline) return true;
    if (s_room.failed || !s_move.library || s_move.device != device) return false;
    id error = nil;
    id vertex = ((id (*)(id, SEL, id))objc_msgSend)(s_move.library, sel_registerName("newFunctionWithName:"), vp_string("move_vertex"));
    id fragment = ((id (*)(id, SEL, id))objc_msgSend)(s_move.library, sel_registerName("newFunctionWithName:"), vp_string("room_fragment"));
    id d = vp_send(vp_send((id)objc_getClass("MTLRenderPipelineDescriptor"), "alloc"), "init");
    vp_set_id(d, "setVertexFunction:", vertex);
    vp_set_id(d, "setFragmentFunction:", fragment);
    vp_set_u(vp_send_u(vp_send(d, "colorAttachments"), "objectAtIndexedSubscript:", 0), "setPixelFormat:", format);
    if (s_room.pipeline) objc_release(s_room.pipeline);
    s_room.pipeline = vertex && fragment ? ((id (*)(id, SEL, id, id *))objc_msgSend)(device, sel_registerName("newRenderPipelineStateWithDescriptor:error:"), d, &error) : nil;
    if (d) objc_release(d);
    if (fragment) objc_release(fragment);
    if (vertex) objc_release(vertex);
    s_room.device = device;
    s_room.format = format;
    s_room.failed = !s_room.pipeline;
    vp_xr_log("room: %s, format %lu %s", s_room.pipeline ? "ready" : "not possible", (unsigned long)format, error ? vp_error_text(error) : "");
    return s_room.pipeline != nil;
}
// The right eye of `finished`, drawn for the head's orientation `shown`, into `to`. False: there is no room to show; nothing was drawn.
static bool vp_room_draw(id commands, id finished, id to, uintptr_t width, const float *shown) {
    const uint32_t latest = vp_room_latest();
    if (!s_room.since || !latest || !shown) return false;
    const struct AxrpuckRoomHead head = s_room.head[latest - 1];
    float taken[4];
    if (!vphone_openxr_quat_normalize(head.head, taken)) memcpy(taken, shown, sizeof taken);     // not tracked then: as if the head stood still
    id device = vp_send(finished, "device"), behind = s_room.texture[latest - 1];
    const uintptr_t format = (uintptr_t)vp_send(to, "pixelFormat");
    if (!vp_room_pipeline(device, format)) return false;
    if (!s_room.drawn && vp_send(finished, "pixelFormat") == vp_send(to, "pixelFormat")) {
        id descriptor = ((id (*)(id, SEL, uintptr_t, uintptr_t, uintptr_t, bool))objc_msgSend)((id)objc_getClass("MTLTextureDescriptor"),
            sel_registerName("texture2DDescriptorWithPixelFormat:width:height:mipmapped:"), format, width, (uintptr_t)vp_send(finished, "height"), false);
        vp_set_u(descriptor, "setUsage:", 5);
        vp_set_u(descriptor, "setStorageMode:", 2 /* private */);
        s_room.drawn = ((id (*)(id, SEL, id))objc_msgSend)(device, sel_registerName("newTextureWithDescriptor:"), descriptor);
    }
    float square[4];
    axrpuck_square_view(s_cur_right_tangents, (float)width, (float)(uintptr_t)vp_send(finished, "height"), square);
    const bool there = s_room.drawn && vp_move_again(commands, s_room.drawn, ((const axrpuck_room_t *)((const uint8_t *)vp_xr_get_shm() + AXRPUCK_ROOM_AT))->camera.seat, square);
    static int s_told = -1;
    if (s_told != there) vp_xr_log("room: drawn from the %s", there ? "camera's place" : "right eye's place, near things will not fit");
    s_told = there;
    axrpuck_room_view view;
    axrpuck_room_look(&((const axrpuck_room_t *)((const uint8_t *)vp_xr_get_shm() + AXRPUCK_ROOM_AT))->camera, shown, taken, 0.5f * s_cur_ipd_m, there ? square : s_cur_right_tangents, there ? INFINITY : 2, &view);
    view.more[2] = format != 81 && format != 71;        // the sRGB formats give and take light
    const uint32_t left = there ? 0 : (uint32_t)width;
    if (there) finished = s_room.drawn;
    id pass = vp_send((id)objc_getClass("MTLRenderPassDescriptor"), "renderPassDescriptor");
    id colour = vp_send_u(vp_send(pass, "colorAttachments"), "objectAtIndexedSubscript:", 0);
    vp_set_id(colour, "setTexture:", to);
    vp_set_u(colour, "setLoadAction:", 0);
    vp_set_u(colour, "setStoreAction:", 1);
    id encoder = colour ? ((id (*)(id, SEL, id))objc_msgSend)(commands, sel_registerName("renderCommandEncoderWithDescriptor:"), pass) : nil;
    if (!encoder) return false;
    vp_set_id(encoder, "setRenderPipelineState:", s_room.pipeline);
    void (*const bytes)(id, SEL, const void *, uintptr_t, uintptr_t) = (void (*)(id, SEL, const void *, uintptr_t, uintptr_t))objc_msgSend;
    void (*const texture)(id, SEL, id, uintptr_t) = (void (*)(id, SEL, id, uintptr_t))objc_msgSend;
    bytes(encoder, sel_registerName("setFragmentBytes:length:atIndex:"), &view, sizeof view, 0);
    bytes(encoder, sel_registerName("setFragmentBytes:length:atIndex:"), &left, sizeof left, 1);
    texture(encoder, sel_registerName("setFragmentTexture:atIndex:"), finished, 0);
    texture(encoder, sel_registerName("setFragmentTexture:atIndex:"), behind, 1);
    ((void (*)(id, SEL, uintptr_t, uintptr_t, uintptr_t))objc_msgSend)(encoder, sel_registerName("drawPrimitives:vertexStart:vertexCount:"), 3, 0, 3);
    ((void (*)(id, SEL))objc_msgSend)(encoder, s_sel_endEncoding);
    return true;
}
