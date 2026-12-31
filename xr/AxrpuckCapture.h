/* Pictures for recorders: screenshots, screen recordings.
 *
 * visionOS's royad takes the finished picture from wakeboardd and cuts one eye out of it. Where the eyes are it reads from the rate map
 * data, which we do not have: we draw both eyes side by side without a rate map. Without the data it takes the picture for one eye's and
 * shows its middle, half of either eye. So while a recorder is attached, one eye is copied into a picture of its own, and the finished
 * descriptor names that one.
 *
 * Found in wakeboardd of 24N124: rthmd + 0xc8 is the channel new pictures are announced on, + 0xd0 the list of recorders, whose number is
 * at + 0x190 of it. The announcements are cleared when the display starts anew, which also gives the display new pictures. Every picture
 * is told to every recorder; royad takes as many a second as its DefaultVideoFPS says (userspace/apps/installer.m sets it). */

/* So many a recorder can be behind before the one it was told of is drawn over: eight are 222 ms. With 56 ms royad was sometimes later, and
 * 2 of 250 pictures of a film were ahead of the next. */
#define VP_CAPTURE_PICTURES 8u

typedef struct {uintptr_t x, y, z;} vp_mtl_triple_t;
typedef void (*vp_fn_tap_add_texture_t)(void *channel, id texture);
static vp_fn_tap_add_texture_t s_tap_add_texture = NULL;
static struct {id pictures[VP_CAPTURE_PICTURES]; id told_for; uintptr_t width, height; uint32_t next; bool failed;} s_capture;

static id vp_capture_new_picture(id device, uintptr_t format, uintptr_t width, uintptr_t height, bool drawn) {
    void *(*const create)(id) = (void *(*)(id))dlsym(RTLD_DEFAULT, "IOSurfaceCreate");
    void (*const release)(void *) = (void (*)(void *))dlsym(RTLD_DEFAULT, "CFRelease");
    if (!create || !release) return nil;
    const uintptr_t row = (width * 4u + 255u) & ~(uintptr_t)255u;
    const struct {const char *key; uintptr_t value;} properties[] = {
        {"IOSurfaceWidth", width}, {"IOSurfaceHeight", height}, {"IOSurfaceBytesPerElement", 4}, {"IOSurfaceBytesPerRow", row},
        {"IOSurfaceAllocSize", (row * height + 16383u) & ~(uintptr_t)16383u}, {"IOSurfacePixelFormat", 0x42475241u /* BGRA */},
    };
    id wanted = vp_send((id)objc_getClass("NSMutableDictionary"), "dictionary");
    for (size_t i = 0; i < sizeof properties / sizeof properties[0]; i++) {
        id key = ((id (*)(id, SEL, const char *))objc_msgSend)((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"), properties[i].key);
        id value = vp_send_u((id)objc_getClass("NSNumber"), "numberWithUnsignedLong:", properties[i].value);
        ((void (*)(id, SEL, id, id))objc_msgSend)(wanted, sel_registerName("setObject:forKeyedSubscript:"), value, key);
    }
    void *surface = create(wanted);
    if (!surface) return nil;
    id descriptor = ((id (*)(id, SEL, uintptr_t, uintptr_t, uintptr_t, bool))objc_msgSend)(
        (id)objc_getClass("MTLTextureDescriptor"), sel_registerName("texture2DDescriptorWithPixelFormat:width:height:mipmapped:"), format, width, height, false);
    /* Read, and drawn to if so: the driver may keep a drawn one compressed elsewhere, and then does not see what a program writes here. */
    vp_set_u(descriptor, "setUsage:", drawn ? 5 : 1);
    id picture = ((id (*)(id, SEL, id, void *, uintptr_t))objc_msgSend)(device, sel_registerName("newTextureWithDescriptor:iosurface:plane:"),
                                                                           descriptor, surface, 0);
    release(surface);
    return picture;
}

#include "AxrpuckPace.h"
#include "AxrpuckRoomDraw.h"

/* Whether recorders are told of this picture. The byte + 0x4c of each of the five (0x50 bytes) is 1 until it was sent the display's data, and
 * those with its lowest bit are left out; 3 is only that. */
static void vp_capture_pause(uint8_t *hmd, bool pause) {
    for (size_t i = 0; i < 5; i++) {
        uint8_t *recorder = hmd + 0xd0 + i * 0x50u;
        if (pause && *(void **)recorder != NULL && recorder[0x4c] == 0) recorder[0x4c] = 3;
        if (!pause && recorder[0x4c] == 3) recorder[0x4c] = 0;
    }
}

/* After the finished picture was drawn, for the head's orientation `shown`: the picture recorders get instead of it, or nil. */
static id vp_capture_picture(uint8_t *hmd, void *metal_ctx, id finished, const float *shown) {
    if (!s_tap_add_texture || s_capture.failed || !finished) return nil;
    void *pool = objc_autoreleasePoolPush();
    id picture = nil;
    if (!s_capture.pictures[0]) {
        s_capture.width = (uintptr_t)vp_send(finished, "width") / 2u;
        s_capture.height = (uintptr_t)vp_send(finished, "height");
        for (size_t i = 0; i < VP_CAPTURE_PICTURES && !s_capture.failed; i++) {
            s_capture.pictures[i] = vp_capture_new_picture(vp_send(finished, "device"), (uintptr_t)vp_send(finished, "pixelFormat"),
                                                           s_capture.width, s_capture.height, true);
            s_capture.failed = s_capture.pictures[i] == nil;
        }
        vp_xr_log("capture: %u pictures of %lux%lu %s", VP_CAPTURE_PICTURES, (unsigned long)s_capture.width, (unsigned long)s_capture.height,
                  s_capture.failed ? "refused" : "ready");
    }
    /* The display's first picture changes when it starts anew: announce ours again then. */
    id first = *(id *)(hmd + 0x37a0);
    if (!s_capture.failed && s_capture.told_for != first) {
        s_capture.told_for = first;
        for (size_t i = 0; i < VP_CAPTURE_PICTURES; i++) s_tap_add_texture(hmd + 0xc8, s_capture.pictures[i]);
    }
    static uint64_t s_recorders = 0;
    const uint64_t recorders = *(const uint64_t *)(hmd + 0xd0 + 0x190);
    if (recorders != s_recorders) {
        vp_xr_log("capture: %llu recorders", (unsigned long long)recorders);
        if (!s_recorders != !recorders) vp_room_want(recorders != 0, vp_send(finished, "device"));
        s_recorders = recorders;
    }
    /* Recorders take at most 40 pictures a second (DefaultVideoFPS, set by userspace/apps/installer.m by the same rule), so of the display's 72
     * every second one is drawn for them. All of them cost a third of the GPU's time while recording. */
    static axr_pace_t s_pace;
    const uint32_t every = (uint32_t)ceil(*(const uint32_t *)(hmd + 0x3a8u) / 40.5);
    uint32_t jobs = 0;
    size_t size = sizeof jobs;
    const bool known = recorders != 0 && sysctlbyname("kern.axrpuck_recorder", &jobs, &size, NULL, 0) == 0 && size == sizeof jobs;
    const bool wait = recorders != 0 && (vp_room_wait() || !axr_pace_tell(&s_pace, *(const uint32_t *)(hmd + 0x3a8u), every, known, jobs));
    vp_capture_pause(hmd, wait);
    static uint32_t s_told = 0;
    if (recorders != 0 && !wait && ++s_told % 360 == 0) vp_xr_tell("capture: told of %u pictures, left out %u so far", s_told, s_pace.left_out);
    if (!s_capture.failed && recorders != 0 && !wait) {
        id queue = *(id *)((uint8_t *)metal_ctx + 0x18u);
        id commands = queue ? ((id (*)(id, SEL))objc_msgSend)(queue, s_sel_commandBuffer) : nil;
        id to = s_capture.pictures[s_capture.next++ % VP_CAPTURE_PICTURES];
        const bool room = commands && vp_room_draw(commands, finished, to, s_capture.width, shown);
        id blit = commands && !room ? ((id (*)(id, SEL))objc_msgSend)(commands, s_sel_blitCommandEncoder) : nil;
        if (blit) {
            /* The right eye: royad asks for that one first. */
            ((void (*)(id, SEL, id, uintptr_t, uintptr_t, vp_mtl_triple_t, vp_mtl_triple_t, id, uintptr_t, uintptr_t, vp_mtl_triple_t))objc_msgSend)(
                blit, sel_registerName("copyFromTexture:sourceSlice:sourceLevel:sourceOrigin:sourceSize:toTexture:destinationSlice:destinationLevel:destinationOrigin:"),
                finished, 0, 0, (vp_mtl_triple_t){s_capture.width, 0, 0}, (vp_mtl_triple_t){s_capture.width, s_capture.height, 1},
                to, 0, 0, (vp_mtl_triple_t){0, 0, 0});
            ((void (*)(id, SEL))objc_msgSend)(blit, s_sel_endEncoding);
        }
        if (blit || room) {
            ((void (*)(id, SEL))objc_msgSend)(commands, s_sel_commit);
            picture = to;
        }
    }
    objc_autoreleasePoolPop(pool);
    return picture;
}
