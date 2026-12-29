// SPDX-License-Identifier: BSD-2-Clause-Patent
// Drag and drop with a pinch. backboardd's half of the library; after AxrpuckReach.h.
//
// When something is picked up, visionOS's drag service (druid) asks backboardd for the touch, by its number ("detach"). The source of the
// simulated hands (24N124, RealitySystemSupport: AttentionEventProvider) can hand a pinch over as the real one does, but asks a switch first
// that nothing in visionOS ever sets: "Cannot begin drag: could not detach touches". An icon of the Home View then stayed where it was.
#define VP_HAND_OVER_AT 0x11        // of the provider: byte 0x10 "events on", 0x11 "may hand over", 0x12 "ends with its client"

static void vp_hand_over_step(id driver) {
    static int tries;
    if (tries < 0) return;
    const SEL controller_of = sel_registerName("naturalInputController"), attention = sel_registerName("attention");
    const id controller = ((id (*)(id, SEL))objc_msgSend)(driver, controller_of);
    if (!controller || !class_getInstanceMethod(object_getClass(controller), attention)) {if (++tries > 1000) tries = -1; return;}
    // What the C functions of that library take: the object is its third word (RCPAttentionEventProviderSetConfiguration).
    void *const *const wrapper = ((void *const *(*)(id, SEL))objc_msgSend)(controller, attention);
    uint8_t *const provider = wrapper ? (uint8_t *)wrapper[2] : NULL;
    if (!provider) {if (++tries > 1000) tries = -1; return;}
    tries = -1;
    const uint8_t *const is = provider + VP_HAND_OVER_AT - 1;
    if (is[0] > 1 || is[1] || is[2]) {vp_xr_log("hand over: not the provider of 24N124 (%u %u %u)", is[0], is[1], is[2]); return;}
    provider[VP_HAND_OVER_AT] = 1;
    vp_xr_log("hand over: a pinch can drag and drop");
}
