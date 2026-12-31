// SPDX-License-Identifier: BSD-2-Clause-Patent
// The rings of the gaze and the pointer: a faint grey instead of black. backboardd's half of the library; after AxrpuckHandMenu.h.
//
// visionOS 24N124 (read in RealitySimulation, __RSCreateSystemCursorEntity) draws both rings with ignoreDepth.rematerial: opaque, and with the
// engine's own light (IBL and lamps) switched off. What is left is the light of the room, which ARKit measures as "environment probes".
// Nothing here makes those, so the rings came out black. They get a material that needs no light: CoreRE's uiDepthOnly.rematerial has a technique
// that blends its colour over the picture and also ignores the depth, and the rings' own pass of the render graph (ProximityIndicators) takes it.
//
// They are always in the middle of the display, so they must not be bright (OLED). Where there is something to point at, visionOS shows a ring
// (CursorExpanded.obj); on nothing, or an environment, a full disc (CursorShrunk.obj). The gaze's is of no use there and not drawn; the pointer's
// has to be found again, and stays, faintly. While the gaze waits beside the hand menu (AxrpuckHandMenu.h) its ring is not where one looks: none then.
#include <objc/message.h>

#define VP_CURSOR_GREY 0.4f         // of linear white: on black the ring is about 95 of 255, on a white page a little darker than it
#define VP_CURSOR_ALPHA 0.3f
#define VP_CURSOR_DISC 0.09f

static struct { bool done; int tries, told; struct { void *mesh, *blocks, *block, *shape; bool disc; float alpha; } ring[2]; void *(*shape_of)(void *); bool (*is)(void *, const char *); } s_cursor;

static float vp_cursor_alpha(int i, bool disc, bool waits) { return i == 0 && (disc || waits) ? 0 : disc ? VP_CURSOR_DISC : VP_CURSOR_ALPHA; }
static void vp_cursor_colour(int i, float alpha) {
    static void (*set_colour)(void *, const char *, simd_float4, uint8_t);
    static void (*set_block)(void *, size_t, void *), (*changed)(void *);
    if (!set_colour) {
        set_colour = (void (*)(void *, const char *, simd_float4, uint8_t))dlsym(RTLD_DEFAULT, "REMaterialParameterBlockSetColor4");
        set_block = (void (*)(void *, size_t, void *))dlsym(RTLD_DEFAULT, "REMaterialParameterBlockArrayComponentSetBlockAtIndex");
        changed = (void (*)(void *))dlsym(RTLD_DEFAULT, "RENetworkMarkComponentDirty");
    }
    if (!set_colour || !set_block || !changed) return;
    s_cursor.ring[i].alpha = alpha;
    set_colour(s_cursor.ring[i].block, "colorTint", (simd_float4){ VP_CURSOR_GREY, VP_CURSOR_GREY, VP_CURSOR_GREY, alpha }, 0);
    set_block(s_cursor.ring[i].blocks, 0, s_cursor.ring[i].block);
    changed(s_cursor.ring[i].blocks);
}
// Every picture: visionOS changes the shape as the gaze meets something or leaves it.
static void vp_cursor_follow(void) {
    for (int i = 0; i < 2 && s_cursor.shape_of && s_cursor.is; i++) {
        void *const shape = s_cursor.ring[i].block ? s_cursor.shape_of(s_cursor.ring[i].mesh) : NULL;
        if (!shape) continue;
        if (shape != s_cursor.ring[i].shape) {
            s_cursor.ring[i].shape = shape;
            // Two handles of one asset are two pointers, and its name is a number: only the engine knows which it is.
            s_cursor.ring[i].disc = s_cursor.is(shape, "framework:com.apple.RealitySystemSupport/CursorShrunk.obj");
            if (s_cursor.told < 4) { s_cursor.told++; vp_xr_tell("cursor: ring %d is %s", i, s_cursor.ring[i].disc ? "a disc" : "a ring"); }
        }
        const float alpha = vp_cursor_alpha(i, s_cursor.ring[i].disc, s_menu.waits);
        if (alpha != s_cursor.ring[i].alpha) vp_cursor_colour(i, alpha);
    }
}

static bool vp_cursor_paint(void *simulation, void *entity, int i) {
    void *(*const locator_of)(void *) = (void *(*)(void *))dlsym(RTLD_DEFAULT, "RCPSharedSimulationGetServiceLocator");
    void *(*const assets_of)(void *) = (void *(*)(void *))dlsym(RTLD_DEFAULT, "REServiceLocatorGetAssetManager");
    void *(*const renderer_of)(void *) = (void *(*)(void *))dlsym(RTLD_DEFAULT, "REServiceLocatorGetRenderManager");
    void *(*const asset_named)(void *, const char *) = (void *(*)(void *, const char *))dlsym(RTLD_DEFAULT, "REAssetManagerCreateAssetHandle");
    void (*const load)(void *) = (void (*)(void *))dlsym(RTLD_DEFAULT, "REAssetHandleLoadNow");
    bool (*const loaded)(void *) = (bool (*)(void *))dlsym(RTLD_DEFAULT, "REAssetHandleIsLoaded");
    void *(*const component)(void *, void *) = (void *(*)(void *, void *))dlsym(RTLD_DEFAULT, "REEntityGetComponentByClass");
    void *(*const mesh_type)(void) = (void *(*)(void))dlsym(RTLD_DEFAULT, "REMeshComponentGetComponentType");
    void *(*const blocks_type)(void) = (void *(*)(void))dlsym(RTLD_DEFAULT, "REMaterialParameterBlockArrayComponentGetComponentType");
    size_t (*const materials)(void *) = (size_t (*)(void *))dlsym(RTLD_DEFAULT, "REMeshComponentGetMaterialCount");
    void (*const set_material)(void *, size_t, void *) = (void (*)(void *, size_t, void *))dlsym(RTLD_DEFAULT, "REMeshComponentSetMaterialAtIndex");
    void *(*const block_for)(void *, void *) = (void *(*)(void *, void *))dlsym(RTLD_DEFAULT, "RERenderManagerMaterialParameterBlockCreateWithAsset");
    void (*const map_pass)(void *, const char *, const char *) =
        (void (*)(void *, const char *, const char *))dlsym(RTLD_DEFAULT, "REMaterialParameterBlockAddPassTechniqueMapping");
    void (*const set_block)(void *, size_t, void *) = (void (*)(void *, size_t, void *))dlsym(RTLD_DEFAULT, "REMaterialParameterBlockArrayComponentSetBlockAtIndex");
    void (*const changed)(void *) = (void (*)(void *))dlsym(RTLD_DEFAULT, "RENetworkMarkComponentDirty");
    void (*const drop)(void *) = (void (*)(void *))dlsym(RTLD_DEFAULT, "RERelease");
    if (!locator_of || !assets_of || !renderer_of || !asset_named || !load || !loaded || !component || !mesh_type || !blocks_type || !materials || !set_material || !block_for ||
        !map_pass || !set_block || !changed || !drop) { vp_xr_log("cursor: a function of the engine is missing"); return false; }
    void *const locator = locator_of(simulation);
    void *const mesh = component(entity, mesh_type()), *const blocks = component(entity, blocks_type());
    if (!locator || !mesh || !blocks || materials(mesh) != 1) { vp_xr_log("cursor: not the ring of 24N124"); return false; }
    void *const asset = asset_named(assets_of(locator), "engine:BuiltinRenderGraphResources/SFBSystemShell/uiDepthOnly.rematerial");
    if (!asset) { vp_xr_log("cursor: no material"); return false; }
    load(asset);
    // A name the engine does not know still gives a handle, and would leave no ring at all.
    void *const block = loaded(asset) ? block_for(renderer_of(locator), asset) : NULL;
    if (block) {
        map_pass(block, "ProximityIndicators", "AlwaysWriteColorAndDepth");
        set_material(mesh, 0, asset);
        s_cursor.shape_of = (void *(*)(void *))dlsym(RTLD_DEFAULT, "REMeshComponentGetMesh");
        s_cursor.is = (bool (*)(void *, const char *))dlsym(RTLD_DEFAULT, "REAssetHandleResolvesToSameAssetPath");
        s_cursor.ring[i].mesh = mesh;
        s_cursor.ring[i].blocks = blocks;
        s_cursor.ring[i].block = block;                         // kept, for its colour
        vp_cursor_colour(i, vp_cursor_alpha(i, false, false));
        changed(mesh);
    }
    drop(asset);
    return block != NULL;
}

// On the simulation's queue, with the driver of the made-up hands: it knows the host, and the host has made both rings long before.
static void vp_cursor_step(id driver) {
    if (s_cursor.done) {vp_cursor_follow(); return;}
    s_cursor.done = true;
    const Ivar host_of = class_getInstanceVariable(object_getClass(driver), "_sharedSimulationHost");
    const id host = host_of ? object_getIvar(driver, host_of) : nil;
    const Class cls = host ? object_getClass(host) : Nil;
    const Ivar gaze = cls ? class_getInstanceVariable(cls, "_gazeCursorEntity") : NULL, pointer = cls ? class_getInstanceVariable(cls, "_pointerCursorEntity") : NULL;
    const Method simulation_of = cls ? class_getInstanceMethod(cls, sel_registerName("sharedSimulation")) : NULL;
    void *const simulation = simulation_of ? ((void *(*)(id, SEL))objc_msgSend)(host, sel_registerName("sharedSimulation")) : NULL;
    if (!gaze || !pointer || !simulation) { vp_xr_log("cursor: no host (%d %d %d)", gaze != NULL, pointer != NULL, simulation != NULL); return; }
    void *const rings[2] = { *(void **)((char *)(void *)host + ivar_getOffset(gaze)), *(void **)((char *)(void *)host + ivar_getOffset(pointer)) };
    if ((!rings[0] || !rings[1]) && ++s_cursor.tries < 1000) { s_cursor.done = false; return; }
    int painted = 0;
    for (int i = 0; i < 2; i++) painted += rings[i] && vp_cursor_paint(simulation, rings[i], i);
    vp_xr_log("cursor: %d of 2 rings are faint", painted);
}
