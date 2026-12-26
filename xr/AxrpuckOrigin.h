// SPDX-License-Identifier: BSD-2-Clause-Patent
// Part of AxrpuckXr.c, used once there. visionOS tells ARKit where it put an app's space, in the world of the head's pose
// (RSSceneEntityManager, RSPlacementServer: notifyARKitOfCoordinateSpaceChange). There is no ARKit here to be told and those two cannot be
// replaced, but each asks one replaceable method right before; so the place is read there, and left for our own service (AxrpuckOrigins.h).
#include "AxrpuckOrigins.h"

static struct {
    axrpuck_origins_t *shared;
    bool failed;
    void *entity; pthread_t thread;                                     /* the scene just anchored; retained */
    simd_float4x4 (*matrix)(void *);
    void *(*component)(void *); int (*pid)(void *); id (*scene)(void *);
    void (*retain)(void *); void (*release)(void *);
    void (*orig_focus)(id, SEL, void *); id (*orig_settings)(id, SEL, id); id (*orig_process)(id, SEL, void *);
} s_origin;

static simd_float4x4 vp_origin_place(simd_float4x4 world, simd_float4 base) {    /* without scale, in the tracker's space */
    for (int i = 0; i < 3; i++) {
        const float length = simd_length(world.columns[i].xyz);
        world.columns[i] = simd_make_float4(length > 1e-6f ? world.columns[i].xyz / length : matrix_identity_float4x4.columns[i].xyz, 0);
    }
    world.columns[3] = simd_make_float4(world.columns[3].xyz - base.xyz, 1);
    return world;
}
static void vp_origin_tell(int pid, void *entity, const char *what) {
    if (pid <= 0 || !entity || s_origin.failed) return;
    if (!s_origin.shared) {
        const int fd = open(AXRPUCK_ORIGINS_PATH, O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0644);
        void *const map = fd < 0 || fchmod(fd, 0644) || ftruncate(fd, 0) || ftruncate(fd, sizeof(axrpuck_origins_t)) ? MAP_FAILED :
            mmap(NULL, sizeof(axrpuck_origins_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (fd >= 0) close(fd);
        if (map == MAP_FAILED) { s_origin.failed = true; vp_xr_log("origins: no memory (%d)", errno); return; }
        s_origin.shared = map;
    }
    pthread_mutex_lock(&s_headset_pose_lock);
    const simd_float4 base = s_base_pos;
    pthread_mutex_unlock(&s_headset_pose_lock);
    const simd_float4x4 place = vp_origin_place(s_origin.matrix(entity), base);
    axrpuck_origins_write(s_origin.shared, pid, (const float *)&place);
    static int told;
    if (told < 24) {
        told++;
        vp_xr_log("origin of %d (%s): %.2f %.2f %.2f, turned %.0f degrees", pid, what, place.columns[3].x, place.columns[3].y, place.columns[3].z,
                  atan2f(place.columns[2].x, place.columns[2].z) * 57.29578f);
    }
}
static void vp_hook_updateFocusForEntity(id self, SEL _cmd, void *entity) {
    s_origin.orig_focus(self, _cmd, entity);
    if (s_origin.entity) s_origin.release(s_origin.entity);
    if (entity) s_origin.retain(entity);                                /* gives nothing back */
    s_origin.entity = entity;
    s_origin.thread = pthread_self();
}
static id vp_hook_sceneClientSettings(id self, SEL _cmd, id scene) {
    const id settings = s_origin.orig_settings(self, _cmd, scene);
    if (!s_origin.entity || !pthread_equal(s_origin.thread, pthread_self())) return settings;    /* only this thread sets it */
    void *const entity = s_origin.entity;
    s_origin.entity = NULL;
    const id own = s_origin.scene(entity);
    const SEL defines = sel_registerName("definesCoordinateSpaceOrigin");
    if (own && settings && ((bool (*)(id, SEL, id))objc_msgSend)(own, sel_registerName("isEqual:"), scene) &&
        ((bool (*)(id, SEL, SEL))objc_msgSend)(settings, sel_registerName("respondsToSelector:"), defines) &&
        ((bool (*)(id, SEL))objc_msgSend)(settings, defines)) {
        void *const component = s_origin.component(entity);
        if (component) vp_origin_tell(s_origin.pid(component), entity, "scene");
    }
    s_origin.release(entity);
    return settings;
}
static id vp_hook_processForOriginEntity(id self, SEL _cmd, void *entity) {
    const id process = s_origin.orig_process(self, _cmd, entity);
    const SEL pid = sel_registerName("pid");
    if (process && class_getInstanceMethod(object_getClass(process), pid)) vp_origin_tell(((int (*)(id, SEL))objc_msgSend)(process, pid), entity, "process");
    return process;
}
static void vp_origin_install(void) {
    static bool done;
    const Class focus = objc_getClass("RSSceneFocusManager"), settings = objc_getClass("RSSceneSettingsManager"), host = objc_getClass("RSSharedSimulationHost");
    if (done || !focus || !settings || !host) return;
    done = true;
    const Method a = class_getInstanceMethod(focus, sel_registerName("updateFocusForEntity:"));
    const Method b = class_getInstanceMethod(settings, sel_registerName("sceneClientSettingsWithIdentifier:"));
    const Method c = class_getInstanceMethod(host, sel_registerName("processHandleForCoordinateOriginEntity:"));
    s_origin.matrix = (simd_float4x4 (*)(void *))dlsym(RTLD_DEFAULT, "REEntityCalculateWorldMatrix4x4F");
    s_origin.component = (void *(*)(void *))dlsym(RTLD_DEFAULT, "RSSEntityGetApplicationSceneComponent");
    s_origin.pid = (int (*)(void *))dlsym(RTLD_DEFAULT, "RCPApplicationSceneComponentGetPID");
    s_origin.scene = (id (*)(void *))dlsym(RTLD_DEFAULT, "RSSEntityGetSceneIdentifier");
    s_origin.retain = (void (*)(void *))dlsym(RTLD_DEFAULT, "RERetain");
    s_origin.release = (void (*)(void *))dlsym(RTLD_DEFAULT, "RERelease");
    if (!a || !b || !c || !s_origin.matrix || !s_origin.component || !s_origin.pid || !s_origin.scene || !s_origin.retain || !s_origin.release) {
        vp_xr_log("origins: not available (%d %d %d, %d %d %d %d %d %d)", a != NULL, b != NULL, c != NULL, s_origin.matrix != NULL, s_origin.component != NULL,
                  s_origin.pid != NULL, s_origin.scene != NULL, s_origin.retain != NULL, s_origin.release != NULL);
        return;
    }
    s_origin.orig_settings = (id (*)(id, SEL, id))method_getImplementation(b);
    s_origin.orig_process = (id (*)(id, SEL, void *))method_getImplementation(c);
    s_origin.orig_focus = (void (*)(id, SEL, void *))method_getImplementation(a);
    method_setImplementation(b, (IMP)vp_hook_sceneClientSettings);
    method_setImplementation(c, (IMP)vp_hook_processForOriginEntity);
    method_setImplementation(a, (IMP)vp_hook_updateFocusForEntity);
}
