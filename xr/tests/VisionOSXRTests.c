#define VP_VISIONOS_XR_TESTING 1
#include "../AxrpuckXr.c"

#include <assert.h>
#include <stdio.h>

static bool s_test_is_mono = true;
static bool s_test_supports_foveation = true;
static uint64_t s_test_packed_size = ((uint64_t)1200u << 32) | 3840u;
static uint64_t s_test_screen_packed_size = ((uint64_t)5120u << 32) | 6528u;
static simd_float2 s_test_ppd_range = { 20.0f, 60.0f };
static float s_test_max_ppd_no_et = 45.0f;
static bool s_test_cfg_foveation_enabled = true;
static bool s_test_cfg_foveation_late = true;
static bool s_test_cfg_flipped_rrm = true;
static uint32_t s_test_cfg_layout_priv = 3u;

static void test_cp_set_is_mono(id caps, bool is_mono) {
    (void)caps;
    s_test_is_mono = is_mono;
}

static void test_cp_set_supports_foveation(id caps, bool supports) {
    (void)caps;
    s_test_supports_foveation = supports;
}

static uint64_t test_cp_get_size_per_view(id caps) {
    (void)caps;
    return s_test_packed_size;
}

static void test_cp_set_size_per_view(id caps, uint64_t packed) {
    (void)caps;
    s_test_packed_size = packed;
}

static void test_cp_set_screen_size_per_view(id caps, uint64_t packed) {
    (void)caps;
    s_test_screen_packed_size = packed;
}

static void test_cp_set_ppd_range(id caps, simd_float2 range) {
    (void)caps;
    s_test_ppd_range = range;
}

static void test_cp_set_max_ppd_no_et(id caps, float val) {
    (void)caps;
    s_test_max_ppd_no_et = val;
}

static void test_cp_cfg_set_foveation_enabled(id cfg, bool en) {
    (void)cfg;
    s_test_cfg_foveation_enabled = en;
}

static void test_cp_cfg_set_foveation_late(id cfg, bool en) {
    (void)cfg;
    s_test_cfg_foveation_late = en;
}

static void test_cp_cfg_set_flipped_rrm(id cfg, bool en) {
    (void)cfg;
    s_test_cfg_flipped_rrm = en;
}

static uint32_t test_cp_cfg_get_layout_private(id cfg) {
    (void)cfg;
    return s_test_cfg_layout_priv;
}

static void test_cp_cfg_set_layout_private(id cfg, uint32_t layout_priv) {
    (void)cfg;
    s_test_cfg_layout_priv = layout_priv;
}

static id test_orig_layer_capabilities(id self, SEL _cmd) {
    (void)_cmd;
    return self;
}

static id test_orig_layer_configuration(id self, SEL _cmd) {
    (void)_cmd;
    return self;
}

static void test_seqlock_and_validation(void) {
    vphone_openxr_shm_t shm;
    memset(&shm, 0, sizeof(shm));

    vphone_openxr_pose_packet_t out;
    assert(!vphone_openxr_shm_read(&shm, &out));

    vphone_openxr_pose_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = VPHONE_OPENXR_MAGIC;
    pkt.version = VPHONE_OPENXR_VERSION;
    pkt.flags = VPHONE_OPENXR_FLAG_SESSION_ACTIVE | VPHONE_OPENXR_FLAG_POSE_VALID |
                VPHONE_OPENXR_FLAG_FOV_VALID | VPHONE_OPENXR_FLAG_STEREO_ENABLED;
    pkt.recenter_serial = 3;
    pkt.host_timestamp_ns = 123456789ull;
    pkt.ipd_meters = 0.064f;
    pkt.head_pos[1] = 0.05f;
    pkt.head_quat[3] = 2.0f; /* non-unit to test normalization */
    pkt.eye_pos[0][0] = -0.032f;
    pkt.eye_pos[1][0] = +0.032f;
    pkt.eye_quat[0][3] = 1.0f;
    pkt.eye_quat[1][3] = 1.0f;
    float l_tan[4] = VPHONE_OPENXR_DEFAULT_LEFT_TANGENTS;
    float r_tan[4] = VPHONE_OPENXR_DEFAULT_RIGHT_TANGENTS;
    memcpy(pkt.eye_tangents[0], l_tan, 16);
    memcpy(pkt.eye_tangents[1], r_tan, 16);

    vphone_openxr_shm_write(&shm, &pkt);
    assert((shm.seq & 1ull) == 0ull && shm.seq > 0ull);
    assert(vphone_openxr_shm_read(&shm, &out));
    assert(out.recenter_serial == 3);
    assert(fabsf(out.ipd_meters - 0.064f) < 1e-6f);

    float qnorm[4] = { 0 };
    assert(vphone_openxr_quat_normalize(out.head_quat, qnorm));
    assert(fabsf(qnorm[3] - 1.0f) < 1e-6f);

    /* Odd sequence number simulates writer in progress -> reader must reject. */
    shm.seq |= 1ull;
    assert(!vphone_openxr_shm_read(&shm, &out));
    shm.seq += 1ull;
    assert(vphone_openxr_shm_read(&shm, &out));

    vphone_openxr_shm_clear_active(&shm);
    assert(vphone_openxr_shm_read(&shm, &out));
    assert((out.flags & VPHONE_OPENXR_FLAG_SESSION_ACTIVE) == 0);
    assert((out.flags & VPHONE_OPENXR_FLAG_POSE_VALID) == 0);
    assert((out.flags & VPHONE_OPENXR_FLAG_FOV_VALID) != 0);
}

static void test_wb_calibration_layout(void) {
    uint8_t calib[VP_WB_CALIBRATION_SIZE];
    const float left_t[4] = { 0.56f, 0.55f, 0.32f, 0.33f };
    const float right_t[4] = { 0.57f, 0.54f, 0.31f, 0.34f };
    vp_build_wb_calibration(calib, left_t, right_t, 0.064f);

    assert(memcmp(calib + 0x000, left_t, 16) == 0);
    assert(memcmp(calib + 0x010, right_t, 16) == 0);
    assert(memcmp(calib + 0x320, left_t, 16) == 0);
    assert(memcmp(calib + 0x330, right_t, 16) == 0);

    for (size_t i = 0; i < 4; i++) {
        simd_float4x4 cv_ext;
        memcpy(&cv_ext, calib + 0x020 + i * sizeof(simd_float4x4), sizeof(cv_ext));
        assert(fabsf(cv_ext.columns[0][0] - 1.0f) < 1e-6f);
        assert(fabsf(cv_ext.columns[1][1] - (-1.0f)) < 1e-6f);
        assert(fabsf(cv_ext.columns[2][2] - (-1.0f)) < 1e-6f);
        assert(fabsf(cv_ext.columns[3][3] - 1.0f) < 1e-6f);
    }

    /* Normal HMD display drawables (is_recorder_drawable == 0) read +0x120 / +0x160 */
    simd_float4x4 disp_left_m;
    simd_float4x4 disp_right_m;
    memcpy(&disp_left_m, calib + 0x120, sizeof(disp_left_m));
    memcpy(&disp_right_m, calib + 0x160, sizeof(disp_right_m));
    assert(fabsf(disp_left_m.columns[3][0] - (-0.032f)) < 1e-6f);
    assert(fabsf(disp_right_m.columns[3][0] - (+0.032f)) < 1e-6f);
    assert(fabsf(disp_left_m.columns[0][0] - 1.0f) < 1e-6f);
    assert(fabsf(disp_left_m.columns[1][1] - 1.0f) < 1e-6f);
    assert(fabsf(disp_left_m.columns[2][2] - 1.0f) < 1e-6f);
    assert(fabsf(disp_right_m.columns[3][3] - 1.0f) < 1e-6f);

    /* Recorder drawables (is_recorder_drawable == 1) read +0x340 / +0x380 */
    simd_float4x4 rec_left_m;
    simd_float4x4 rec_right_m;
    memcpy(&rec_left_m, calib + 0x340, sizeof(rec_left_m));
    memcpy(&rec_right_m, calib + 0x380, sizeof(rec_right_m));
    assert(fabsf(rec_left_m.columns[3][0] - (-0.032f)) < 1e-6f);
    assert(fabsf(rec_right_m.columns[3][0] - (+0.032f)) < 1e-6f);
    /* OpenXR flat SBS panels must keep WBCalibration[0x3d0] == 0 so CompositorNonUI
     * does not apply physical N301's +/-45 deg per-eye Z-rotation cant. */
    assert(calib[0x3d0] == 0u);
}

static void test_vrr_fastpath_decoder(void) {
    const uint32_t wakeboardd_insns[7] = {
        0xb0000368u, /* adrp x8, 0x100124000 (at pc=0x1000b787c) */
        0xf9436908u, /* ldr  x8, [x8, #0x6d0] */
        0xb100051fu, /* cmn  x8, #0x1 */
        0x54000081u, /* b.ne +0x10 */
        0xb0000368u, /* adrp x8, 0x100124000 */
        0x395ac500u, /* ldrb w0, [x8, #0x6b1] */
        0xd65f03c0u, /* ret */
    };
    uintptr_t once_addr = 0;
    uintptr_t val_addr = 0;
    assert(vp_decode_vrr_fastpath_globals(wakeboardd_insns, 0x1000b787cull, &once_addr, &val_addr));
    assert(once_addr == 0x1001246d0ull);
    assert(val_addr == 0x1001246b1ull);

    /* Slid image base (+0x04200000) must shift both decoded globals identically. */
    assert(vp_decode_vrr_fastpath_globals(wakeboardd_insns, 0x1042b787cull, &once_addr, &val_addr));
    assert(once_addr == 0x1043246d0ull);
    assert(val_addr == 0x1043246b1ull);

    /* Non-matching prologue must be rejected cleanly. */
    uint32_t bad_insns[7];
    memcpy(bad_insns, wakeboardd_insns, sizeof(bad_insns));
    bad_insns[6] = 0xd503201fu; /* nop instead of ret */
    assert(!vp_decode_vrr_fastpath_globals(bad_insns, 0x1000b787cull, &once_addr, &val_addr));
}

static void test_layer_capabilities_hook(void) {
    s_orig_layerCapabilities = test_orig_layer_capabilities;
    s_orig_layerConfiguration = test_orig_layer_configuration;
    s_cp_set_is_mono = test_cp_set_is_mono;
    s_cp_set_supports_foveation = test_cp_set_supports_foveation;
    s_cp_get_size_per_view = test_cp_get_size_per_view;
    s_cp_set_size_per_view = test_cp_set_size_per_view;
    s_cp_set_screen_size_per_view = test_cp_set_screen_size_per_view;
    s_cp_set_foveation_ppd_range = test_cp_set_ppd_range;
    s_cp_set_foveation_max_ppd_no_et = test_cp_set_max_ppd_no_et;
    s_cp_cfg_set_foveation_enabled = test_cp_cfg_set_foveation_enabled;
    s_cp_cfg_set_foveation_late_update = test_cp_cfg_set_foveation_late;
    s_cp_cfg_set_flipped_rrm = test_cp_cfg_set_flipped_rrm;
    s_cp_cfg_get_layout_private = test_cp_cfg_get_layout_private;
    s_cp_cfg_set_layout_private = test_cp_cfg_set_layout_private;

    id dummy = (id)(uintptr_t)0x12340;
    id res = vp_hook_WBDHeadsetProperties_layerCapabilities(dummy, sel_registerName("_layerCapabilities"));
    assert(res == dummy);
    assert(s_test_is_mono == false);
    assert(s_test_supports_foveation == false);
    assert((uint32_t)(s_test_packed_size & 0xffffffffu) == 1920u);
    assert((uint32_t)(s_test_packed_size >> 32) == 1200u);
    assert((uint32_t)(s_test_screen_packed_size & 0xffffffffu) == 1920u);
    assert((uint32_t)(s_test_screen_packed_size >> 32) == 1200u);
    assert(s_test_ppd_range[0] == 0.0f && s_test_ppd_range[1] == 0.0f);
    assert(s_test_max_ppd_no_et == 0.0f);

    id cfg_res = vp_hook_WBDHeadsetProperties_layerConfiguration(dummy, sel_registerName("_layerConfiguration"));
    assert(cfg_res == dummy);
    assert(s_test_cfg_foveation_enabled == false);
    assert(s_test_cfg_foveation_late == false);
    assert(s_test_cfg_flipped_rrm == false);
    assert(s_test_cfg_layout_priv == 2u); /* mono (3) remapped to layered (2) */
}

/* Mock RSSimulatedHeadset runtime class for swizzle test */
static vp_re_pose_f s_mock_stored_pose;

static void mock_setHMDPose(id self, SEL _cmd, vp_re_pose_f pose) {
    (void)_cmd;
    uint8_t *bytes = (uint8_t *)self;
    memcpy(bytes + s_hmd_pose_ivar_offset, &pose, sizeof(pose));
    s_mock_stored_pose = pose;
}

static bool mock_getPose_update(id self, SEL _cmd, id pose_obj, double t, bool upd) {
    (void)self;
    (void)_cmd;
    (void)pose_obj;
    (void)t;
    (void)upd;
    return true;
}

static bool mock_getEyePose_atTime(id self, SEL _cmd, vp_re_pose_f *out_pose, double t, long eye) {
    (void)self;
    (void)_cmd;
    (void)t;
    (void)eye;
    out_pose->position = (simd_float4){ 9.0f, 9.0f, 9.0f, 0.0f };
    out_pose->orientation = (simd_float4){ 0.0f, 0.0f, 0.0f, 1.0f };
    return true;
}

static void test_simulated_headset_swizzle(void) {
    Class base_cls = objc_getClass("NSObject");
    assert(base_cls != Nil);
    Class mock_cls = objc_allocateClassPair(base_cls, "RSSimulatedHeadset", 0);
    assert(mock_cls != Nil);
    bool added_ivar = class_addIvar(mock_cls, "_hmdPose", sizeof(vp_re_pose_f), 4, "{REPoseF=[4f][4f]}");
    assert(added_ivar);
    class_addMethod(mock_cls, sel_registerName("setHMDPose:"), (IMP)mock_setHMDPose, "v48@0:8{REPoseF=[4f][4f]}16");
    class_addMethod(mock_cls, sel_registerName("getPose:atTime:updateInternalState:"), (IMP)mock_getPose_update, "B36@0:8@16d24B32");
    class_addMethod(mock_cls, sel_registerName("getEyePose:atTime:forEye:"), (IMP)mock_getEyePose_atTime, "B40@0:8^{REPoseF=[4f][4f]}16d24q32");
    objc_registerClassPair(mock_cls);

    id inst = class_createInstance(mock_cls, 0);
    assert(inst != nil);
    Ivar iv = class_getInstanceVariable(mock_cls, "_hmdPose");
    vp_re_pose_f init_pose = {
        .position = { 0.0f, 1.5f, 0.0f, 0.0f },
        .orientation = { 0.0f, 0.0f, 0.0f, 1.0f },
    };
    memcpy((uint8_t *)inst + ivar_getOffset(iv), &init_pose, sizeof(init_pose));

    static vphone_openxr_shm_t test_shm;
    memset(&test_shm, 0, sizeof(test_shm));
    atomic_store_explicit(&s_shm_ptr, &test_shm, memory_order_release);

    static vphone_openxr_latched_shm_t test_latched_shm;
    memset(&test_latched_shm, 0, sizeof(test_latched_shm));
    atomic_store_explicit(&s_latched_shm_rw_ptr, &test_latched_shm, memory_order_release);

    vp_try_swizzle_simulated_headset();

    vphone_openxr_pose_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = VPHONE_OPENXR_MAGIC;
    pkt.version = VPHONE_OPENXR_VERSION;
    pkt.flags = VPHONE_OPENXR_FLAG_SESSION_ACTIVE | VPHONE_OPENXR_FLAG_POSE_VALID;
    pkt.recenter_serial = 7u;
    pkt.host_timestamp_ns = 555000ull;
    pkt.head_pos[0] = 0.1f;
    pkt.head_pos[1] = 0.2f;
    pkt.head_pos[2] = -0.3f;
    /* 45 deg clockwise roll around -Z: qz = sin(-22.5 deg), qw = cos(-22.5 deg).
     * Must pass through normalized with its exact Hamilton roll sign preserved. */
    pkt.head_quat[0] = 0.0f;
    pkt.head_quat[1] = 0.0f;
    pkt.head_quat[2] = -0.38268343f * 2.0f; /* non-unit to test normalization */
    pkt.head_quat[3] = +0.92387953f * 2.0f;
    vphone_openxr_shm_write(&test_shm, &pkt);

    /* Non-camera query (updateInternalState:NO) must NOT push into the camera-latch ring */
    uint64_t ring_ts = 0ull;
    uint32_t ring_serial = 0u;
    float ring_q[4] = { 0 };
    bool ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 42.5, false);
    assert(ok);
    assert(!vphone_openxr_latched_ring_lookup(&test_latched_shm, 42.5, &ring_ts, &ring_serial, ring_q));

    /* Camera-latch query (updateInternalState:YES) MUST record exact at_time into ring */
    ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 1.0, true);
    assert(ok);
    assert(vphone_openxr_latched_ring_lookup(&test_latched_shm, 1.0, &ring_ts, &ring_serial, ring_q));
    assert(ring_ts == 555000ull && ring_serial == 7u);
    assert(fabsf(ring_q[2] - (-0.38268343f)) < 1e-5f);
    assert(fabsf(ring_q[3] - (+0.92387953f)) < 1e-5f);
    /* Base Y=1.5 + OpenXR Y=0.2 -> 1.7, and exact roll sign preserved */
    assert(fabsf(s_mock_stored_pose.position[0] - 0.1f) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.position[1] - 1.7f) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.orientation[2] - (-0.38268343f)) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.orientation[3] - (+0.92387953f)) < 1e-5f);

    /* Mid-tick update in vphone-openxr.shm MUST NOT mutate the pose already frozen for at_time = 1.0 */
    vphone_openxr_pose_packet_t mid_tick_pkt = pkt;
    mid_tick_pkt.host_timestamp_ns = 562000ull;
    mid_tick_pkt.head_pos[1] = 0.45f;
    mid_tick_pkt.head_quat[0] = 0.0f;
    mid_tick_pkt.head_quat[1] = 0.50f;
    mid_tick_pkt.head_quat[2] = 0.0f;
    mid_tick_pkt.head_quat[3] = 0.8660254f;
    vphone_openxr_shm_write(&test_shm, &mid_tick_pkt);

    ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 1.0, true);
    assert(ok);
    assert(fabsf(s_mock_stored_pose.position[1] - 1.7f) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.orientation[2] - (-0.38268343f)) < 1e-5f);
    assert(vphone_openxr_latched_ring_lookup(&test_latched_shm, 1.0, &ring_ts, &ring_serial, ring_q));
    assert(ring_ts == 555000ull);
    assert(fabsf(ring_q[2] - (-0.38268343f)) < 1e-5f);

    /* Advancing to the next frame at_time = 1.016667 MUST latch the newer mid_tick_pkt pose */
    ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 1.016667, true);
    assert(ok);
    assert(fabsf(s_mock_stored_pose.position[1] - 1.95f) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.orientation[1] - 0.50f) < 1e-5f);
    assert(vphone_openxr_latched_ring_lookup(&test_latched_shm, 1.016667, &ring_ts, &ring_serial, ring_q));
    assert(ring_ts == 562000ull && fabsf(ring_q[1] - 0.50f) < 1e-5f);

    /* Restore original pkt for remaining assertions */
    vphone_openxr_shm_write(&test_shm, &pkt);
    ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 1.25, true);
    assert(ok);
    assert(fabsf(s_mock_stored_pose.position[1] - 1.7f) < 1e-5f);

    /* Native getEyePose:atTime:forEye: must remain unhooked */
    vp_re_pose_f eye0 = { 0 };
    bool e0_ok = ((bool (*)(id, SEL, vp_re_pose_f *, double, long))objc_msgSend)(
        inst, sel_registerName("getEyePose:atTime:forEye:"), &eye0, 1.0, 0);
    assert(e0_ok);
    assert(fabsf(eye0.position[0] - 9.0f) < 1e-5f);

    /* Transient seqlock writer preemption (odd seq > 0) MUST hold the last valid pose
     * and record it for the new frame at_time instead of snapping to neutral identity! */
    test_shm.seq |= 1ull;
    ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 1.5, true);
    assert(ok);
    assert(s_was_xr_pose_active);
    assert(fabsf(s_mock_stored_pose.position[1] - 1.7f) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.orientation[2] - (-0.38268343f)) < 1e-5f);
    assert(vphone_openxr_latched_ring_lookup(&test_latched_shm, 1.5, &ring_ts, &ring_serial, ring_q));
    assert(fabsf(ring_q[2] - (-0.38268343f)) < 1e-5f);
    test_shm.seq += 1ull;

    /* A pose that is missing for a moment is held as well: no picture straight ahead */
    vphone_openxr_shm_clear_active(&test_shm);
    ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 1.75, true);
    assert(ok);
    assert(s_was_xr_pose_active);
    assert(fabsf(s_mock_stored_pose.position[1] - 1.7f) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.orientation[2] - (-0.38268343f)) < 1e-5f);

    /* A second later it is the end: neutral orientation at base position */
    s_last_valid_xr_ns -= VP_XR_POSE_HOLD_NS;
    ok = ((bool (*)(id, SEL, id, double, bool))objc_msgSend)(
        inst, sel_registerName("getPose:atTime:updateInternalState:"), nil, 2.0, true);
    assert(ok);
    assert(fabsf(s_mock_stored_pose.position[1] - 1.5f) < 1e-5f);
    assert(fabsf(s_mock_stored_pose.orientation[3] - 1.0f) < 1e-5f);
    atomic_store_explicit(&s_latched_shm_rw_ptr, NULL, memory_order_release);
}

static void test_heap_vtable_override(void) {
    /* Simulate HMD C++ object + contiguous rthmd/clientShared heap allocation */
    uint8_t *heap_block = (uint8_t *)calloc(1, 0x5000);
    assert(heap_block != NULL);
    uint8_t *rthmd = heap_block;
    uint8_t *client_shared = heap_block + 0x4000;
    *(uint8_t **)(rthmd + 0x360u) = client_shared;

    static void *fake_orig_vtable[VP_V201_VTABLE_SLOTS];
    memset(fake_orig_vtable, 0, sizeof(fake_orig_vtable));
    *(void **)(rthmd + 0x2d0u) = vp_sign_data_db((void *)fake_orig_vtable, (void *)(rthmd + 0x2d0u), 0xAD3Fu);

    uint8_t fake_hmd_cpp[0x100];
    memset(fake_hmd_cpp, 0, sizeof(fake_hmd_cpp));
    *(uint8_t **)(fake_hmd_cpp + 0x68u) = client_shared;
    *(uint8_t **)(fake_hmd_cpp + 0x70u) = rthmd + 0x370u;

    void *gp_hmd_var = fake_hmd_cpp;
    s_addr_orig_vtable = (uintptr_t)fake_orig_vtable;
    s_addr_gp_hmd = (uintptr_t)&gp_hmd_var;
    atomic_store_explicit(&s_heap_vtable_installed, false, memory_order_release);

    assert(vp_try_install_heap_vtable());
    assert(vp_strip_data_db(*(void **)(rthmd + 0x2d0u)) == (void *)s_custom_v201_vtable);

    s_addr_orig_vtable = 0;
    s_addr_gp_hmd = 0;
    free(heap_block);
}

static uintptr_t s_mock_last_view_tex_type = 0;
static uintptr_t s_mock_last_view_slice_loc = 0;
static uintptr_t s_mock_last_view_slice_len = 0;
static int s_mock_view_calls = 0;
static id s_mock_created_view_obj = nil;

static uintptr_t mock_tex_type(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return 3u; /* MTLTextureType2DArray */
}

static uintptr_t mock_tex_pixfmt(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return 81u; /* MTLPixelFormatBGRA8Unorm_sRGB */
}

static uintptr_t mock_tex_array_len(id self, SEL _cmd) {
    (void)_cmd;
    return (self == s_mock_created_view_obj) ? 1u : 2u;
}

static uintptr_t mock_tex_width(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return 1920u;
}

static uintptr_t mock_tex_height(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return 1200u;
}

static id mock_tex_new_view(id self,
                            SEL _cmd,
                            uintptr_t pix_fmt,
                            uintptr_t tex_type,
                            vp_nsrange_t levels,
                            vp_nsrange_t slices) {
    (void)self;
    (void)_cmd;
    assert(pix_fmt == 81u);
    assert(levels.location == 0u && levels.length == 1u);
    s_mock_last_view_tex_type = tex_type;
    s_mock_last_view_slice_loc = slices.location;
    s_mock_last_view_slice_len = slices.length;
    s_mock_view_calls++;
    return objc_retain(s_mock_created_view_obj);
}

static void test_stereo_layer_slice_view_rebind(void) {
    Class base_cls = objc_getClass("NSObject");
    Class tex_cls = objc_allocateClassPair(base_cls, "VPMockMTLTexture2DArray", 0);
    assert(tex_cls != Nil);
    class_addMethod(tex_cls, sel_registerName("textureType"), (IMP)mock_tex_type, "Q16@0:8");
    class_addMethod(tex_cls, sel_registerName("pixelFormat"), (IMP)mock_tex_pixfmt, "Q16@0:8");
    class_addMethod(tex_cls, sel_registerName("arrayLength"), (IMP)mock_tex_array_len, "Q16@0:8");
    class_addMethod(tex_cls, sel_registerName("width"), (IMP)mock_tex_width, "Q16@0:8");
    class_addMethod(tex_cls, sel_registerName("height"), (IMP)mock_tex_height, "Q16@0:8");
    class_addMethod(tex_cls,
                    sel_registerName("newTextureViewWithPixelFormat:textureType:levels:slices:"),
                    (IMP)mock_tex_new_view,
                    "@64@0:8Q16Q24{_NSRange=QQ}32{_NSRange=QQ}48");
    objc_registerClassPair(tex_cls);

    s_sel_textureType = sel_registerName("textureType");
    s_sel_pixelFormat = sel_registerName("pixelFormat");
    s_sel_arrayLength = sel_registerName("arrayLength");
    s_sel_width = sel_registerName("width");
    s_sel_height = sel_registerName("height");
    s_sel_newTextureView = sel_registerName("newTextureViewWithPixelFormat:textureType:levels:slices:");

    id layered_tex = class_createInstance(tex_cls, 0);
    s_mock_created_view_obj = class_createInstance(tex_cls, 0);
    assert(layered_tex != nil && s_mock_created_view_obj != nil);

    uint8_t *desc = (uint8_t *)calloc(1, 0x2d30u);
    assert(desc != NULL);
    uint8_t *layer0 = desc + 0x1610u;
    *(uint32_t *)(layer0 + 0x1b8u) = 2u;
    layer0[0x1a8u] = 1u;

    /* Eye 0: slice 0 -> must stay bound directly as layered_tex (no view created) */
    uint8_t *eye0 = layer0 + 0x1c0u;
    *(id *)eye0 = layered_tex;
    *(uint64_t *)(eye0 + 0x128u) = 0ull;

    /* Eye 1: slice 1 -> must rebind to a 1-slice MTLTextureType2DArray (3u) view at {1, 1} */
    uint8_t *eye1 = layer0 + 0x1c0u + 0x150u;
    *(id *)eye1 = layered_tex;
    *(uint64_t *)(eye1 + 0x128u) = 1ull;

    id temp_views[10] = { nil };
    size_t count = vp_rebind_stereo_layer_slice_views(desc, temp_views);
    assert(count == 1u);
    assert(s_mock_view_calls == 1);
    assert(layer0[0x1a8u] == 0u);
    assert(*(id *)eye0 == layered_tex);
    assert(*(id *)eye1 == s_mock_created_view_obj);
    assert(s_mock_last_view_tex_type == 3u); /* MTLTextureType2DArray, NOT MTLTextureType2D! */
    assert(s_mock_last_view_slice_loc == 1u);
    assert(s_mock_last_view_slice_len == 1u);

    for (size_t i = 0; i < count; i++) {
        objc_release(temp_views[i]);
    }
    free(desc);
}

typedef struct {
    uint32_t pixfmt;
    size_t width;
    size_t height;
    size_t stride;
    uint8_t *buf;
    int locks;
    int unlocks;
} mock_iosurface_t;

static kern_return_t mock_iosurf_lock(void *s, uint32_t opts, uint32_t *seed) {
    (void)opts;
    (void)seed;
    ((mock_iosurface_t *)s)->locks++;
    return KERN_SUCCESS;
}

static kern_return_t mock_iosurf_unlock(void *s, uint32_t opts, uint32_t *seed) {
    (void)opts;
    (void)seed;
    ((mock_iosurface_t *)s)->unlocks++;
    return KERN_SUCCESS;
}

static void *mock_iosurf_base(void *s) {
    return ((mock_iosurface_t *)s)->buf;
}

static size_t mock_iosurf_width(void *s) {
    return ((mock_iosurface_t *)s)->width;
}

static size_t mock_iosurf_height(void *s) {
    return ((mock_iosurface_t *)s)->height;
}

static size_t mock_iosurf_bpr(void *s) {
    return ((mock_iosurface_t *)s)->stride;
}

static uint32_t mock_iosurf_pixfmt(void *s) {
    return ((mock_iosurface_t *)s)->pixfmt;
}

static void make_hamilton_mat4_from_quat(const float q[4], simd_float4x4 *out_m) {
    const float x = q[0], y = q[1], z = q[2], w = q[3];
    *out_m = matrix_identity_float4x4;
    out_m->columns[0] = (simd_float4){
        x * x - y * y - z * z + w * w,
        2.0f * (x * y + z * w),
        2.0f * (x * z - y * w),
        0.0f,
    };
    out_m->columns[1] = (simd_float4){
        2.0f * (x * y - z * w),
        -x * x + y * y - z * z + w * w,
        2.0f * (y * z + x * w),
        0.0f,
    };
    out_m->columns[2] = (simd_float4){
        2.0f * (x * z + y * w),
        2.0f * (y * z - x * w),
        -x * x - y * y + z * z + w * w,
        0.0f,
    };
    out_m->columns[3] = (simd_float4){ -0.0315f, 1.50f, -0.02f, 1.0f };
}

static void test_shepperd_quat_from_mat3(void) {
    /* Exercise all 4 Shepperd branches (w-dominant, x-dominant, y-dominant, z-dominant) */
    const float cases[6][4] = {
        { 0.0f, 0.0f, 0.0f, 1.0f },
        { 0.18f, -0.34f, 0.21f, 0.90f },
        { 0.92f, 0.15f, -0.20f, 0.30f },   /* x-dominant (>140 deg pitch) */
        { -0.12f, 0.95f, 0.14f, 0.25f },   /* y-dominant (>150 deg yaw) */
        { 0.10f, -0.18f, 0.96f, 0.19f },   /* z-dominant (>155 deg roll) */
        { 0.0f, 1.0f, 0.0f, 0.0f },        /* exact 180 deg yaw (trace = -1) */
    };
    for (size_t i = 0; i < 6u; i++) {
        float q_in[4];
        assert(vphone_openxr_quat_normalize(cases[i], q_in));
        simd_float4x4 m;
        make_hamilton_mat4_from_quat(q_in, &m);
        const float c0[3] = { m.columns[0][0], m.columns[0][1], m.columns[0][2] };
        const float c1[3] = { m.columns[1][0], m.columns[1][1], m.columns[1][2] };
        const float c2[3] = { m.columns[2][0], m.columns[2][1], m.columns[2][2] };
        float q_out[4] = { 0 };
        assert(vphone_openxr_quat_from_mat3_cols(c0, c1, c2, q_out));
        assert(vphone_openxr_quat_abs_dot(q_in, q_out) > 0.99999f);
    }

    /* Zero / uninitialized and reflection (det = -1) matrices must be rejected */
    const float z[3] = { 0.0f, 0.0f, 0.0f };
    float dummy_q[4];
    assert(!vphone_openxr_quat_from_mat3_cols(z, z, z, dummy_q));
    const float rx[3] = { -1.0f, 0.0f, 0.0f };
    const float ry[3] = { 0.0f, 1.0f, 0.0f };
    const float rz[3] = { 0.0f, 0.0f, 1.0f };
    assert(!vphone_openxr_quat_from_mat3_cols(rx, ry, rz, dummy_q));
}

static uint8_t s_mock_mtl_buf_storage[16u * 1280u];
static uint8_t s_mock_gpu_stamped_bytes[1280];
static vp_mtl_size_t s_mock_blit_size;
static vp_mtl_origin_t s_mock_blit_origin;
static uintptr_t s_mock_blit_src_off = 0;
static uintptr_t s_mock_blit_bpr = 0;
static int s_mock_blit_end_calls = 0;
static int s_mock_cb_commit_calls = 0;
static int s_mock_cb_wait_calls = 0;
static id s_mock_mtl_dev_singleton = nil;
static id s_mock_mtl_cb_singleton = nil;
static id s_mock_mtl_blit_singleton = nil;
static Class s_mock_mtl_buf_cls = Nil;

static uintptr_t mock_dst_tex_w(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return 3840u;
}

static uintptr_t mock_dst_tex_h(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return 1200u;
}

static id mock_dst_tex_device(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return s_mock_mtl_dev_singleton;
}

static id mock_dev_new_buf(id self, SEL _cmd, uintptr_t len, uintptr_t opts) {
    (void)self;
    (void)_cmd;
    assert(len == 16u * 1280u && opts == 0u);
    return class_createInstance(s_mock_mtl_buf_cls, 0);
}

static void *mock_buf_contents(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return s_mock_mtl_buf_storage;
}

static id mock_queue_cb(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return s_mock_mtl_cb_singleton;
}

static id mock_cb_blit(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return s_mock_mtl_blit_singleton;
}

static void mock_blit_copy(id self,
                           SEL _cmd,
                           id src_buf,
                           uintptr_t src_off,
                           uintptr_t src_bpr,
                           uintptr_t src_bpi,
                           vp_mtl_size_t src_sz,
                           id dst_tex,
                           uintptr_t dst_slice,
                           uintptr_t dst_lvl,
                           vp_mtl_origin_t dst_orig) {
    (void)self;
    (void)_cmd;
    assert(src_buf != nil && dst_tex != nil);
    assert((src_off % 1280u) == 0u && src_off < 16u * 1280u && src_bpr == 1280u && src_bpi == 1280u);
    assert(dst_slice == 0u && dst_lvl == 0u);
    s_mock_blit_src_off = src_off;
    s_mock_blit_bpr = src_bpr;
    s_mock_blit_size = src_sz;
    s_mock_blit_origin = dst_orig;
    memcpy(s_mock_gpu_stamped_bytes, s_mock_mtl_buf_storage + src_off, 1280u);
}

static void mock_blit_end(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    s_mock_blit_end_calls++;
}

static void mock_cb_commit(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    s_mock_cb_commit_calls++;
}

static void mock_cb_wait(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    s_mock_cb_wait_calls++;
}

static void test_rendered_pose_stamp_and_latched_shm(void) {
    vp_reset_pose_stamp_calibration_for_tests();

    static vphone_openxr_latched_shm_t latched;
    memset(&latched, 0, sizeof(latched));

    uint64_t out_ts = 0;
    uint32_t out_serial = 0;
    float out_q[4] = { 0 };
    assert(!vphone_openxr_latched_read(&latched, &out_ts, &out_serial, out_q));

    const float newer_backboard_q[4] = { 0.0f, 0.25881905f, 0.0f, 0.96592583f }; /* +30 deg yaw */
    vphone_openxr_latched_write(&latched, 987654321098ull, 11u, newer_backboard_q);
    assert(vphone_openxr_latched_read(&latched, &out_ts, &out_serial, out_q));
    assert(out_ts == 987654321098ull);
    assert(out_serial == 11u);
    assert(fabsf(out_q[1] - newer_backboard_q[1]) < 1e-6f);
    assert(fabsf(out_q[3] - newer_backboard_q[3]) < 1e-6f);

    /* Register mock Metal classes to test GPU blit stamping + AAPCS64 struct forwarding */
    Class base_cls = objc_getClass("NSObject");
    Class dev_cls = objc_allocateClassPair(base_cls, "VPMockMTLDevice", 0);
    class_addMethod(dev_cls, sel_registerName("newBufferWithLength:options:"), (IMP)mock_dev_new_buf, "@32@0:8Q16Q24");
    objc_registerClassPair(dev_cls);

    s_mock_mtl_buf_cls = objc_allocateClassPair(base_cls, "VPMockMTLBuffer", 0);
    class_addMethod(s_mock_mtl_buf_cls, sel_registerName("contents"), (IMP)mock_buf_contents, "^v16@0:8");
    objc_registerClassPair(s_mock_mtl_buf_cls);

    Class dst_cls = objc_allocateClassPair(base_cls, "VPMockMTLDstTexture", 0);
    class_addMethod(dst_cls, sel_registerName("width"), (IMP)mock_dst_tex_w, "Q16@0:8");
    class_addMethod(dst_cls, sel_registerName("height"), (IMP)mock_dst_tex_h, "Q16@0:8");
    class_addMethod(dst_cls, sel_registerName("device"), (IMP)mock_dst_tex_device, "@16@0:8");
    objc_registerClassPair(dst_cls);

    Class q_cls = objc_allocateClassPair(base_cls, "VPMockMTLCommandQueue", 0);
    class_addMethod(q_cls, sel_registerName("commandBuffer"), (IMP)mock_queue_cb, "@16@0:8");
    objc_registerClassPair(q_cls);

    Class cb_cls = objc_allocateClassPair(base_cls, "VPMockMTLCommandBuffer", 0);
    class_addMethod(cb_cls, sel_registerName("blitCommandEncoder"), (IMP)mock_cb_blit, "@16@0:8");
    class_addMethod(cb_cls, sel_registerName("commit"), (IMP)mock_cb_commit, "v16@0:8");
    class_addMethod(cb_cls, sel_registerName("waitUntilCompleted"), (IMP)mock_cb_wait, "v16@0:8");
    objc_registerClassPair(cb_cls);

    Class blit_cls = objc_allocateClassPair(base_cls, "VPMockMTLBlitEncoder", 0);
    class_addMethod(blit_cls,
                    sel_registerName("copyFromBuffer:sourceOffset:sourceBytesPerRow:sourceBytesPerImage:sourceSize:"
                                     "toTexture:destinationSlice:destinationLevel:destinationOrigin:"),
                    (IMP)mock_blit_copy,
                    "v112@0:8@16Q24Q32Q40{?=QQQ}48@72Q80Q88{?=QQQ}96");
    class_addMethod(blit_cls, sel_registerName("endEncoding"), (IMP)mock_blit_end, "v16@0:8");
    objc_registerClassPair(blit_cls);

    s_mock_mtl_dev_singleton = class_createInstance(dev_cls, 0);
    s_mock_mtl_cb_singleton = class_createInstance(cb_cls, 0);
    s_mock_mtl_blit_singleton = class_createInstance(blit_cls, 0);
    id mock_dst_tex = class_createInstance(dst_cls, 0);
    id mock_queue = class_createInstance(q_cls, 0);
    uint8_t fake_metal_ctx[0x30];
    memset(fake_metal_ctx, 0, sizeof(fake_metal_ctx));
    *(id *)(fake_metal_ctx + 0x18u) = mock_queue;

    s_sel_width = sel_registerName("width");
    s_sel_height = sel_registerName("height");
    s_sel_device = sel_registerName("device");
    s_sel_newBufferWithLength = sel_registerName("newBufferWithLength:options:");
    s_sel_contents = sel_registerName("contents");
    s_sel_commandBuffer = sel_registerName("commandBuffer");
    s_sel_blitCommandEncoder = sel_registerName("blitCommandEncoder");
    s_sel_copyFromBufferToTexture = sel_registerName(
        "copyFromBuffer:sourceOffset:sourceBytesPerRow:sourceBytesPerImage:sourceSize:"
        "toTexture:destinationSlice:destinationLevel:destinationOrigin:");
    s_sel_endEncoding = sel_registerName("endEncoding");
    s_sel_commit = sel_registerName("commit");
    s_sel_waitUntilCompleted = sel_registerName("waitUntilCompleted");

    /* Wire mock IOSurface functions + latched ro shm into wakeboardd stamper */
    atomic_store_explicit(&s_shm_ptr, NULL, memory_order_release);
    atomic_store_explicit(&s_latched_shm_ro_ptr, &latched, memory_order_release);
    s_iosurface_lock = mock_iosurf_lock;
    s_iosurface_unlock = mock_iosurf_unlock;
    s_iosurface_base_addr = mock_iosurf_base;
    s_iosurface_width = mock_iosurf_width;
    s_iosurface_height = mock_iosurf_height;
    s_iosurface_bytes_per_row = mock_iosurf_bpr;
    s_iosurface_pixel_format = mock_iosurf_pixfmt;

    mock_iosurface_t surf = {
        .pixfmt = 0x42475241u, /* 'BGRA' */
        .width = 3840u,
        .height = 2u,
        .stride = 3840u * 4u,
        .buf = (uint8_t *)calloc(2u, 3840u * 4u),
        .locks = 0,
        .unlocks = 0,
    };
    assert(surf.buf != NULL);

    /* Case 1: No active stereo layer in desc -> falls back to latched shm via Metal ring blit
     * (waits on tiny 1,280-byte blit before submit_surface, with NO CPU IOSurfaceLock!). */
    uint8_t *desc = (uint8_t *)calloc(1, 0x2d30u);
    assert(desc != NULL);
    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(surf.locks == 0 && surf.unlocks == 0);
    assert(s_mock_blit_end_calls == 1 && s_mock_cb_commit_calls == 1 && s_mock_cb_wait_calls == 1);
    assert(s_mock_blit_src_off == 0u);
    assert(s_mock_blit_size.width == 320u && s_mock_blit_size.height == 1u && s_mock_blit_size.depth == 1u);
    assert(s_mock_blit_origin.x == 0u && s_mock_blit_origin.y == 0u && s_mock_blit_origin.z == 0u);

    /* Case 1b: CPU fallback when Metal context is absent locks & stamps IOSurface cleanly */
    vp_stamp_rendered_pose(desc, NULL, nil, &surf, NULL);
    assert(surf.locks == 1 && surf.unlocks == 1);

    /* Only the pixels under the kernel's pose header change (x = 0..319, y = 0). */
    for (size_t i = VPHONE_OPENXR_FRAME_STAMP_BARCODE_BYTES; i < 2u * 3840u * 4u; i++) {
        assert(surf.buf[i] == 0u);
    }

    const uint8_t *stamp_bytes = surf.buf;
    /* Every encoded pixel must be pure opaque black (0,0,0,255) or pure opaque white (255,255,255,255) */
    for (size_t p = 0; p < VPHONE_OPENXR_FRAME_STAMP_BARCODE_PIXELS; p++) {
        uint8_t b = stamp_bytes[p * 4u + 0u];
        uint8_t g = stamp_bytes[p * 4u + 1u];
        uint8_t r = stamp_bytes[p * 4u + 2u];
        uint8_t a = stamp_bytes[p * 4u + 3u];
        assert((b == 0u || b == 255u) && b == g && g == r && a == 255u);
    }
    vphone_openxr_frame_stamp_t decoded;
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(stamp_bytes, &decoded));
    assert(memcmp(s_mock_gpu_stamped_bytes, stamp_bytes, 1280u) == 0);
    assert(decoded.host_timestamp_ns == 987654321098ull);
    assert(decoded.recenter_serial == 11u);
    assert(fabsf(decoded.head_quat[1] - newer_backboard_q[1]) < 1e-6f);

    /* Simulated +/-60-count colorspace/gamma perturbation must still decode identically */
    uint8_t perturbed[1280];
    memcpy(perturbed, stamp_bytes, sizeof(perturbed));
    for (size_t p = 0; p < VPHONE_OPENXR_FRAME_STAMP_BARCODE_PIXELS; p++) {
        for (size_t c = 0; c < 3u; c++) {
            uint8_t v = perturbed[p * 4u + c];
            perturbed[p * 4u + c] = (v > 128u) ? (uint8_t)(v - 60u) : (uint8_t)(v + 60u);
        }
    }
    vphone_openxr_frame_stamp_t decoded_perturbed;
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(perturbed, &decoded_perturbed));
    assert(decoded_perturbed.host_timestamp_ns == decoded.host_timestamp_ns);
    assert(decoded_perturbed.recenter_serial == decoded.recenter_serial);
    assert(vphone_openxr_quat_abs_dot(decoded_perturbed.head_quat, decoded.head_quat) > 0.999999f);

    /* Case 2: Active stereo SurfBoard drawable on layer 4 WITH explicit RTPose.DeviceToWorld
     * (layer[0x179] == 1, InitializationID == 0, IsHeadlocked == 0) rendered at an OLDER pose
     * (-15 deg pitch), while layer + 0x250 (cp_view_get_transform) is identity and backboardd
     * has ALREADY raced ahead to +30 deg yaw! Stamped pose MUST equal DeviceToWorld (-15 deg pitch). */
    const float drawable_q[4] = { -0.13052619f, 0.0f, 0.0f, 0.99144486f };
    const float ident_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    uint8_t *layer4 = desc + 0x1610u + 4u * 0x4a0u;
    desc[0x84u] = 1u;
    *(uint64_t *)(layer4 + 0x50u) = 101ull; /* TargetVsyncId */
    *(uint64_t *)(layer4 + 0x68u) = 1ull;   /* Frame */
    *(uint32_t *)(layer4 + 0x1b8u) = 2u;
    *(id *)(layer4 + 0x1c0u) = mock_dst_tex;
    simd_float4x4 ident_view0;
    make_hamilton_mat4_from_quat(ident_q, &ident_view0);
    memcpy(layer4 + 0x250u, &ident_view0, sizeof(ident_view0));

    simd_float4x4 layer4_dev_to_world;
    make_hamilton_mat4_from_quat(drawable_q, &layer4_dev_to_world);
    memcpy(layer4 + 0x90u, &layer4_dev_to_world, sizeof(layer4_dev_to_world));
    *(int32_t *)(layer4 + 0x150u) = 0;      /* InitializationID >= 0 */
    *(uint64_t *)(layer4 + 0x158u) = 42ull; /* SessionID */
    layer4[0x179u] = 1u;                    /* RTPose.Type == 1 */
    layer4[0x1a1u] = 0u;                    /* IsHeadlocked == 0 */

    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(s_mock_blit_src_off == 1280u && s_mock_cb_wait_calls == 2 && surf.locks == 1);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(decoded.host_timestamp_ns == 0ull);
    assert(decoded.recenter_serial == 11u);
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, drawable_q) > 0.99999f);

    /* Case 3: Stationary world->guest offset calibration on RTPose.DeviceToWorld across >=12
     * DISTINCT client Frame numbers (verifying stale repeated Frame numbers do NOT miscalibrate). */
    vp_reset_pose_stamp_calibration_for_tests();
    const float q_world0[4] = { 0.0f, 0.70710678f, 0.0f, 0.70710678f };
    const float q_still_guest[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    vphone_openxr_latched_write(&latched, 1000ull, 12u, q_still_guest);
    float q_still_layer[4];
    vphone_openxr_quat_mul(q_world0, q_still_guest, q_still_layer);
    make_hamilton_mat4_from_quat(q_still_layer, &layer4_dev_to_world);
    memcpy(layer4 + 0x90u, &layer4_dev_to_world, sizeof(layer4_dev_to_world));
    for (int f = 0; f < 15; f++) {
        *(uint64_t *)(layer4 + 0x68u) = (uint64_t)(10 + f);
        vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    }
    assert(s_world_offset_calibrated);

    /* Now simulate a fast head roll where backboardd moved further, while drawable was rendered at 20 deg roll */
    const float q_roll_guest[4] = { 0.0f, 0.0f, 0.17364818f, 0.98480775f };
    float q_roll_layer[4];
    vphone_openxr_quat_mul(q_world0, q_roll_guest, q_roll_layer);
    make_hamilton_mat4_from_quat(q_roll_layer, &layer4_dev_to_world);
    memcpy(layer4 + 0x90u, &layer4_dev_to_world, sizeof(layer4_dev_to_world));
    *(uint64_t *)(layer4 + 0x68u) = 30ull;
    vphone_openxr_latched_write(&latched, 2000ull, 12u, newer_backboard_q);

    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(s_mock_blit_src_off == 15u * 1280u && s_mock_cb_wait_calls == 18 && surf.locks == 1);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(decoded.host_timestamp_ns == 0ull);
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, q_roll_guest) > 0.99999f);

    /* Next blit (17th since reset) must wrap ring index cleanly back to slot 0 */
    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(s_mock_blit_src_off == 0u && s_mock_cb_wait_calls == 19 && surf.locks == 1);

    /* Case 4: Simulation-mode SurfBoard drawable WITHOUT ar_device_anchor_t (layer[0x179] == 0,
     * layer + 0x250 == identity). Must NOT mistake identity cp_view transform for a world pose;
     * must resolve pose at (TargetVsyncId - 1) from wakeboardd's vsync pose ring buffer AND keep
     * that exact pose frozen across repeated composites of the same stale Frame during a hitch! */
    vp_reset_pose_stamp_calibration_for_tests();
    layer4[0x179u] = 0u;
    *(int32_t *)(layer4 + 0x150u) = -1;

    /* Vsync 200: SurfBoard queries pose (-15 deg pitch) to start rendering Frame 50 (TargetVsyncId = 201) */
    vphone_openxr_latched_write(&latched, 3000ull, 15u, drawable_q);
    vp_record_vsync_pose_sample(200ull);

    /* Vsyncs 201..204: SurfBoard is still rendering Frame 50 while head rotates to +20 deg roll, then +30 deg yaw */
    vphone_openxr_latched_write(&latched, 3016ull, 15u, q_roll_guest);
    vp_record_vsync_pose_sample(201ull);
    vphone_openxr_latched_write(&latched, 3033ull, 15u, newer_backboard_q);
    vp_record_vsync_pose_sample(202ull);
    vp_record_vsync_pose_sample(203ull);
    vp_record_vsync_pose_sample(204ull);

    /* Frame 50 finally arrives at vsync 204 with TargetVsyncId = 201 -> must stamp vsync 200's drawable_q! */
    *(uint64_t *)(desc + 0x08u) = 204ull;
    *(uint64_t *)(layer4 + 0x50u) = 201ull;
    *(uint64_t *)(layer4 + 0x68u) = 50ull;
    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(s_mock_blit_src_off == 0u && s_mock_cb_wait_calls == 20 && surf.locks == 1);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(decoded.host_timestamp_ns == 3000ull); /* ours: the pose's time, for the head's place then */
    assert(decoded.recenter_serial == 15u);
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, drawable_q) > 0.99999f);

    /* Vsyncs 205..208: SurfBoard hitches (Frame stays 50) while head rotates even further ->
     * stamped pose MUST remain locked to Frame 50's drawable_q so X1 LSR warps across the hitch! */
    for (uint64_t v = 205ull; v <= 208ull; v++) {
        vp_record_vsync_pose_sample(v);
        *(uint64_t *)(desc + 0x08u) = v;
        vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
        assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
        assert(vphone_openxr_quat_abs_dot(decoded.head_quat, drawable_q) > 0.99999f);
    }

    /* Vsync 209: New Frame 51 arrives targeting vsync 203 -> must advance cleanly to vsync 202's pose! */
    *(uint64_t *)(desc + 0x08u) = 209ull;
    *(uint64_t *)(layer4 + 0x50u) = 203ull;
    *(uint64_t *)(layer4 + 0x68u) = 51ull;
    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(s_mock_blit_src_off == 5u * 1280u && s_mock_cb_wait_calls == 25 && surf.locks == 1);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, newer_backboard_q) > 0.99999f);

    /* Case 5: Multi-frame drop / shader-compile hitch with RealitySimulation's exact at_time ring!
     * Frame 60 was assigned TargetVsyncId = 301 (presentation_time_s = 100.016667) back when vsync 300
     * was at drawable_q (-15 deg pitch). RealitySimulation hitched across vsyncs 300..303 while the
     * head turned to newer_backboard_q (+30 deg yaw), and ONLY THEN called
     * -[RSSimulatedHeadset getPose:atTime:100.016667 updateInternalState:YES] to render Frame 60!
     * Before wakeboardd composites Frame 60 at vsync 304, backboardd ALSO begins Frame 61
     * (presentation_time_s = 100.083333) at q_future (+45 deg yaw).
     * wakeboardd MUST stamp newer_backboard_q (the exact pose Frame 60 was rendered with) — NEITHER
     * the pre-hitch vsync-300 pose drawable_q NOR Frame 61's future pose q_future! */
    vp_reset_pose_stamp_calibration_for_tests();
    const float q_future[4] = { 0.0f, 0.38268343f, 0.0f, 0.92387953f }; /* +45 deg yaw */
    vphone_openxr_latched_write(&latched, 4000ull, 18u, drawable_q);
    vp_record_vsync_pose_sample(300ull);
    vphone_openxr_latched_write(&latched, 4016ull, 18u, q_roll_guest);
    vp_record_vsync_pose_sample(301ull);
    vp_record_vsync_pose_sample(302ull);

    /* At vsync 303 (after 50 ms hitch), RealitySimulation calls getPose:atTime:100.016667 twice
     * for Frame 60; the second call must preserve the initial camera-latched q_roll_guest
     * (ring_write_count stays 1, mid-frame pose overwrite prevented). */
    mach_timebase_info_data_t tb = { 0u, 0u };
    (void)mach_timebase_info(&tb);
    assert(tb.numer > 0u && tb.denom > 0u);
    uint64_t ticks_60 = (uint64_t)((100.016667 * 1e9 * (double)tb.denom) / (double)tb.numer + 0.5);
    uint64_t ticks_61 = (uint64_t)((100.083333 * 1e9 * (double)tb.denom) / (double)tb.numer + 0.5);

    vphone_openxr_latched_ring_record(
        &latched, 100.016667, 4049ull, 18u, VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE, q_roll_guest);
    assert(latched.ring_write_count == 1ull);
    vphone_openxr_latched_write(&latched, 4050ull, 18u, newer_backboard_q);
    vphone_openxr_latched_ring_record(
        &latched, 100.016667, 4050ull, 18u, VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE, newer_backboard_q);
    assert(latched.ring_write_count == 1ull);
    vp_record_vsync_pose_sample(303ull);

    /* Next, backboardd immediately latches Frame 61's pose at at_time = 100.083333 (q_future) */
    vphone_openxr_latched_write(&latched, 4066ull, 18u, q_future);
    vphone_openxr_latched_ring_record(
        &latched, 100.083333, 4066ull, 18u, VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE, q_future);
    assert(latched.ring_write_count == 2ull);
    vp_record_vsync_pose_sample(304ull);

    /* Frame 60 arrives late at wakeboardd vsync 304 (TargetVsyncId = 301, TargetPresentationTime = ticks_60) */
    *(uint64_t *)(desc + 0x08u) = 304ull;
    *(uint64_t *)(layer4 + 0x50u) = 301ull;
    *(uint64_t *)(layer4 + 0x58u) = ticks_60;
    *(uint64_t *)(layer4 + 0x68u) = 60ull;
    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(decoded.host_timestamp_ns == 4049ull);
    assert(decoded.recenter_serial == 18u);
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, q_roll_guest) > 0.99999f);

    /* Re-compositing Frame 60 across vsyncs 305..306 keeps q_roll_guest locked */
    for (uint64_t v = 305ull; v <= 306ull; v++) {
        vp_record_vsync_pose_sample(v);
        *(uint64_t *)(desc + 0x08u) = v;
        vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
        assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
        assert(decoded.host_timestamp_ns == 4049ull);
        assert(vphone_openxr_quat_abs_dot(decoded.head_quat, q_roll_guest) > 0.99999f);
    }

    /* Frame 61 arrives at vsync 307 (TargetPresentationTime = ticks_61) -> advances cleanly to q_future */
    *(uint64_t *)(desc + 0x08u) = 307ull;
    *(uint64_t *)(layer4 + 0x50u) = 305ull;
    *(uint64_t *)(layer4 + 0x58u) = ticks_61;
    *(uint64_t *)(layer4 + 0x68u) = 61ull;
    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(decoded.host_timestamp_ns == 4066ull);
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, q_future) > 0.99999f);

    /* Case 6: Frozen background RealityEnvironment on layer 0 WITHOUT ar_device_anchor_t
     * (desc[0x80] == 1, desc[0x85] == 1, vc == 2, Frame frozen at 13 with stale ticks_60)
     * while SurfBoard on layer 4 is rendering Frame 62 at ticks_62 (drawable_q).
     * wakeboardd MUST prioritize SurfBoard's layer 4 over non-anchored layer 0!
     * And if layer 1 later submits an explicit ar_device_anchor_t (Mode 2), layer 1 wins. */
    uint64_t ticks_62 = (uint64_t)((100.250000 * 1e9 * (double)tb.denom) / (double)tb.numer + 0.5);
    vphone_openxr_latched_write(&latched, 4250ull, 18u, drawable_q);
    vphone_openxr_latched_ring_record(
        &latched, 100.250000, 4250ull, 18u, VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE, drawable_q);

    uint8_t *layer0 = desc + 0x1610u + 0u * 0x4a0u;
    desc[0x80u] = 1u;
    desc[0x85u] = 1u;
    *(uint64_t *)(layer0 + 0x50u) = 301ull;
    *(uint64_t *)(layer0 + 0x58u) = ticks_60; /* stale presentation time -> newer_backboard_q */
    *(uint64_t *)(layer0 + 0x68u) = 13ull;    /* frozen RealityEnvironment frame */
    *(uint32_t *)(layer0 + 0x1b8u) = 2u;
    *(id *)(layer0 + 0x1c0u) = mock_dst_tex;
    layer0[0x179u] = 0u; /* NO ar_device_anchor_t */
    *(int32_t *)(layer0 + 0x150u) = -1;

    *(uint64_t *)(desc + 0x08u) = 315ull;
    *(uint64_t *)(layer4 + 0x50u) = 315ull;
    *(uint64_t *)(layer4 + 0x58u) = ticks_62;
    *(uint64_t *)(layer4 + 0x68u) = 62ull;
    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, drawable_q) > 0.99999f);

    /* Now activate an explicit ar_device_anchor_t full-immersive app on layer 1 -> layer 1 must win */
    uint8_t *layer1 = desc + 0x1610u + 1u * 0x4a0u;
    desc[0x81u] = 1u;
    *(uint64_t *)(layer1 + 0x50u) = 316ull;
    *(uint64_t *)(layer1 + 0x68u) = 5ull;
    *(uint32_t *)(layer1 + 0x1b8u) = 2u;
    *(id *)(layer1 + 0x1c0u) = mock_dst_tex;
    simd_float4x4 layer1_dev_to_world;
    make_hamilton_mat4_from_quat(q_roll_guest, &layer1_dev_to_world);
    memcpy(layer1 + 0x90u, &layer1_dev_to_world, sizeof(layer1_dev_to_world));
    *(int32_t *)(layer1 + 0x150u) = 0;
    *(uint64_t *)(layer1 + 0x158u) = 99ull;
    layer1[0x179u] = 1u;
    layer1[0x1a1u] = 0u;
    /* Its picture also says where the head was: the fourth column of the same matrix */
    const float anchor_place[3] = { 0.25f, -0.5f, 0.75f };
    memcpy(layer1 + 0x90u + 48u, anchor_place, sizeof(anchor_place));
    vp_stereo_drawable_info_t placed_info;
    assert(vp_extract_stereo_layer_drawable(desc, 1u, &placed_info) && placed_info.has_device_anchor);
    assert(memcmp(placed_info.anchor_world_p, anchor_place, sizeof(anchor_place)) == 0);

    vp_stamp_rendered_pose(desc, fake_metal_ctx, mock_dst_tex, &surf, NULL);
    assert(vphone_openxr_frame_stamp_decode_barcode_bgra(s_mock_gpu_stamped_bytes, &decoded));
    assert(vphone_openxr_quat_abs_dot(decoded.head_quat, q_roll_guest) > 0.99999f);

    /* Flipping 1 barcode pixel green channel must fail CRC verification */
    surf.buf[(VPHONE_OPENXR_FRAME_STAMP_BARCODE_PIXELS - 17u) * 4u + 1u] ^= 0xFFu;
    assert(!vphone_openxr_frame_stamp_decode_barcode_bgra(stamp_bytes, &decoded));

    vp_reset_pose_stamp_calibration_for_tests();
    atomic_store_explicit(&s_latched_shm_ro_ptr, NULL, memory_order_release);
    free(desc);
    free(surf.buf);
}

static void test_hand_entity_poses(void) {
    vphone_openxr_shm_t shm;
    memset(&shm, 0, sizeof(shm));
    vphone_openxr_pose_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = VPHONE_OPENXR_MAGIC;
    pkt.version = VPHONE_OPENXR_VERSION;
    pkt.flags = VPHONE_OPENXR_FLAG_SESSION_ACTIVE | VPHONE_OPENXR_FLAG_POSE_VALID |
                VPHONE_OPENXR_FLAG_HANDS_VALID;
    pkt.head_quat[3] = 1.0f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].flags = VPHONE_OPENXR_HAND_FLAG_TRACKED | VPHONE_OPENXR_HAND_FLAG_PINCHED;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].pinch_distance_m = 0.015f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].index_tip_pos[0] = -0.15f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].index_tip_pos[1] = -0.10f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].index_tip_pos[2] = -0.35f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].index_tip_quat[3] = 1.0f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].thumb_tip_pos[0] = -0.14f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].thumb_tip_pos[1] = -0.11f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].thumb_tip_pos[2] = -0.35f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].thumb_tip_quat[3] = 1.0f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].palm_pos[0] = -0.18f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].palm_pos[1] = -0.15f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].palm_pos[2] = -0.30f;
    pkt.hands[VPHONE_OPENXR_HAND_LEFT].palm_quat[3] = 1.0f;

    vphone_openxr_shm_write(&shm, &pkt);
    vphone_openxr_pose_packet_t out;
    assert(vphone_openxr_shm_read(&shm, &out));
    assert((out.flags & VPHONE_OPENXR_FLAG_HANDS_VALID) != 0u);
    assert(out.hands[VPHONE_OPENXR_HAND_LEFT].flags ==
           (VPHONE_OPENXR_HAND_FLAG_TRACKED | VPHONE_OPENXR_HAND_FLAG_PINCHED));

    const simd_float4 base = { 1.0f, 1.5f, 2.0f, 0.0f };
    vp_re_pose_f idx_p, thm_p, plm_p;
    vp_compute_hand_entity_poses(base, &out.hands[VPHONE_OPENXR_HAND_LEFT], false, &idx_p, &thm_p, &plm_p);
    /* Pinched -> thumb snaps to exact index world position */
    assert(fabsf(idx_p.position[0] - 0.85f) < 1e-5f);
    assert(fabsf(idx_p.position[1] - 1.40f) < 1e-5f);
    assert(fabsf(idx_p.position[2] - 1.65f) < 1e-5f);
    assert(fabsf(thm_p.position[0] - idx_p.position[0]) < 1e-6f);
    assert(fabsf(thm_p.position[1] - idx_p.position[1]) < 1e-6f);
    assert(fabsf(thm_p.position[2] - idx_p.position[2]) < 1e-6f);
    assert(fabsf(plm_p.position[0] - 0.82f) < 1e-5f);

    /* Unpinched inside 5 cm hysteresis deadzone -> pushed out to 5.0 cm */
    vphone_openxr_hand_t open_close = out.hands[VPHONE_OPENXR_HAND_LEFT];
    open_close.flags = VPHONE_OPENXR_HAND_FLAG_TRACKED;
    open_close.thumb_tip_pos[0] = open_close.index_tip_pos[0] + 0.030f;
    open_close.thumb_tip_pos[1] = open_close.index_tip_pos[1];
    open_close.thumb_tip_pos[2] = open_close.index_tip_pos[2];
    vp_compute_hand_entity_poses(base, &open_close, false, &idx_p, &thm_p, &plm_p);
    simd_float4 sep = thm_p.position - idx_p.position;
    float sep_len = sqrtf(sep[0] * sep[0] + sep[1] * sep[1] + sep[2] * sep[2]);
    assert(fabsf(sep_len - 0.050f) < 1e-5f);

    /* Unpinched far apart (8 cm) -> preserves exact thumb position */
    open_close.thumb_tip_pos[0] = open_close.index_tip_pos[0] + 0.080f;
    vp_compute_hand_entity_poses(base, &open_close, false, &idx_p, &thm_p, &plm_p);
    assert(fabsf((thm_p.position[0] - idx_p.position[0]) - 0.080f) < 1e-5f);

    /* Clearing active session must also clear HANDS_VALID and per-hand flags */
    vphone_openxr_shm_clear_active(&shm);
    assert(vphone_openxr_shm_read(&shm, &out));
    assert((out.flags & VPHONE_OPENXR_FLAG_HANDS_VALID) == 0u);
    assert(out.hands[VPHONE_OPENXR_HAND_LEFT].flags == 0u);
    assert(out.hands[VPHONE_OPENXR_HAND_RIGHT].flags == 0u);
}

/* Hands from a distance reach as far as with Apple's own formula; a finger on the thing, a tap and the end of a pinch add nothing. */
static void reach(vp_reach_t *r, float away, float speed, int axis, float want) {
    const float head[3] = {0, 1.5f, 0};
    float at[3];
    *r = (vp_reach_t){0};
    const int steps = 72;
    for (int i = 0; i <= steps; i++) {
        memcpy(at, (float[3]){0.1f, 1.3f, -0.4f}, sizeof(at));
        at[axis] += speed * (float)i / 72;
        const float hand = at[axis];
        vp_reach_step(r, true, false, 10 + i / 72.0, away, head, at);
        if (i == 0) assert(at[axis] == hand);
        if (i == steps) assert(fabsf((at[axis] - (hand - speed)) / speed - want) < 0.03f * want);
    }
}
static void test_reach(void) {
    assert(fabsf(vp_reach_gain(0) - 1.15f) < 1e-3f && fabsf(vp_reach_gain(0.75f) - 1.73f) < 0.01f && fabsf(vp_reach_gain(5) - 2.8f) < 1e-3f);
    vp_reach_t r;
    reach(&r, 1.0f, 0.1f, 0, 1.25f * vp_reach_gain(0.1f));
    reach(&r, 2.0f, 0.1f, 0, 2.5f * vp_reach_gain(0.1f));
    reach(&r, 2.0f, 0.1f, 1, 2.0f * vp_reach_gain(0.1f));
    reach(&r, 0.0f, 0.1f, 1, vp_reach_gain(0.1f));          /* distance not known: as at a metre */
    reach(&r, NAN, 0.1f, 1, vp_reach_gain(0.1f));
    reach(&r, 0.5f, 0.1f, 0, 1);                            /* a finger at the thing */
    /* pushed towards a window at 1.2 m: never so near that visionOS takes it for a touch */
    const float head[3] = {0, 1.5f, 0};
    float at[3];
    r = (vp_reach_t){0};
    for (int i = 0; i <= 72; i++) {
        memcpy(at, (float[3]){0, 1.5f, -0.4f - 0.3f * (float)i / 72}, sizeof(at));
        vp_reach_step(&r, true, false, i / 72.0, 1.2f, head, at);
        assert(-at[2] < 1.2f - VP_REACH_CLEAR + 1e-4f);
    }
    /* the end: no jump back at once, nothing left later */
    const float last = at[2];
    memcpy(at, (float[3]){0, 1.5f, -0.7f}, sizeof(at));
    vp_reach_step(&r, false, false, 73 / 72.0, 0, head, at);
    assert(fabsf(at[2] - last) < 1e-4f);
    at[2] = -0.7f;
    vp_reach_step(&r, false, false, 2, 0, head, at);
    assert(at[2] == -0.7f);
    /* recentred in the middle of a pinch: not multiplied */
    r = (vp_reach_t){0};
    for (int i = 0; i < 20; i++) {
        memcpy(at, (float[3]){i < 10 ? 0 : 3, 1.3f, -0.4f}, sizeof(at));
        vp_reach_step(&r, true, false, i / 72.0, 9, head, at);
        assert(at[0] == (i < 10 ? 0 : 3));
    }
    /* A window being moved: no jump when that begins, as far as the hand from then on, and a trembling hand held still. */
    r = (vp_reach_t){0};
    float before = 0, began = 0, late = 0;
    for (int i = 0; i <= 216; i++) {
        const float hand = 0.2f * (float)i / 72;                /* 20 cm a second */
        memcpy(at, (float[3]){hand, 1.3f, -0.4f}, sizeof(at));
        vp_reach_step(&r, true, i > 20, 5 + i / 72.0, 1.5f, head, at);
        if (i) assert(fabsf(at[0] - before) < 0.2f / 72 * 2.6f && at[0] >= before - 1e-6f);
        if (i == 20) began = at[0] - hand;
        late = hand + began - at[0];
        before = at[0];
    }
    assert(late > 0 && late < 0.2f * 0.03f);                    /* under 30 ms behind */
    r = (vp_reach_t){0};
    float in = 0, out = 0, noise = 0;
    uint32_t seed = 1;
    for (int i = 0; i < 1440; i++) {
        if (i % 2 == 0) seed = seed * 1664525u + 1013904223u, noise = ((float)(seed >> 16) / 65535 - 0.5f) * 0.004f;   /* 4 mm across */
        memcpy(at, (float[3]){noise, 1.3f, -0.4f}, sizeof(at));
        vp_reach_step(&r, true, i > 0, i / 72.0, 1.5f, head, at);
        if (i > 72) in += noise * noise, out += at[0] * at[0];
    }
    printf("reach: a moved window is %.0f ms late, a tremble of %.2f mm becomes %.2f\n", (double)late / 0.2 * 1e3, sqrt((double)in / 1367) * 1e3, sqrt((double)out / 1367) * 1e3);
    assert(out < in / 6);
}

/* A point seen in the old view, put through the matrix, lands where a camera turned to the new pose sees it. */
static void test_layer_turn(void) {
    const float tangents[4] = {0.5645f, 0.5575f, 0.3245f, 0.3226f};
    const float l = tangents[0], r = tangents[1], t = tangents[2], b = tangents[3];
    axrpuck_turn_vertex v[4];
    axrpuck_turn_params p;
    float q[4] = {0.1f, -0.2f, 0.05f, 0.97f}, from[4];
    assert(vphone_openxr_quat_normalize(q, from));
    axrpuck_layer_turn(from, from, tangents, 0, v, &p);
    for (int i = 0; i < 4; i++) { /* no turn: the corners stay the corners, each with its texel */
        const float in[4] = {v[i].position[0], v[i].position[1] - 0.09f, -1.0f, 1.0f};
        float clip[4] = {0};
        for (int row = 0; row < 4; row++) for (int c = 0; c < 4; c++) clip[row] += p.matrix[4 * c + row] * in[c];
        assert(fabsf(clip[3] - 1.0f) < 1e-5f && fabsf(clip[0] - (v[i].uv[0] * 2 - 1)) < 1e-5f && fabsf(clip[1] - (1 - v[i].uv[1] * 2)) < 1e-5f);
    }
    axrpuck_layer_turn(from, from, tangents, 1, v, &p);
    assert(v[0].uv[1] == 1.0f && v[3].uv[1] == 0.0f);
    /* Turned 3 degrees to the left (+Y), what was straight ahead is right of the middle by tan 3. */
    const float half = 1.5f / 57.29578f, ahead[4] = {0, 0, 0, 1}, left[4] = {0, sinf(half), 0, cosf(half)};
    axrpuck_layer_turn(ahead, left, tangents, 0, v, &p);
    const float x = -p.matrix[8] / -p.matrix[11], y = -p.matrix[9] / -p.matrix[11];
    assert(fabsf(x - (2 * tanf(2 * half) - (r - l)) / (r + l)) < 1e-5f && fabsf(y - (b - t) / (t + b)) < 1e-5f);
    assert(axrpuck_turn_angle(from, from) < 1e-4f && fabsf(axrpuck_turn_angle(ahead, left) - 3.0f) < 1e-3f);
    /* Turned 3 degrees up (+X), it is below the middle. */
    const float up[4] = {sinf(half), 0, 0, cosf(half)};
    axrpuck_layer_turn(ahead, up, tangents, 0, v, &p);
    assert(fabsf(-p.matrix[9] / -p.matrix[11] - (2 * -tanf(2 * half) - (t - b)) / (t + b)) < 1e-5f);
}

static void seen(const axrpuck_view *v, float side, const float point[3], const float tangents[4], float uv[2]) {
    float m[3][3], c[3] = {-side, 0, 0};
    axrpuck_view_matrix(v->q, m);
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) c[i] += m[k][i] * (point[k] - v->p[k]);
    uv[0] = (c[0] / -c[2] + tangents[0]) / (tangents[0] + tangents[1]);
    uv[1] = (tangents[2] - c[1] / -c[2]) / (tangents[2] + tangents[3]);
}
/* A point in the plane that the drawn eye faced is looked up in the drawn picture where that eye saw it, wherever the new eye is; so is a
 * very far one with no plane. */
static void test_layer_move(void) {
    const float tangents[4] = {0.5645f, 0.5575f, 0.3245f, 0.3226f};
    axrpuck_view drawn = {{0.1f, -0.2f, 0.05f, 0.97f}, {0.3f, 1.4f, -0.2f}}, shown = {{0.11f, -0.17f, 0.04f, 0.97f}, {0.34f, 1.38f, -0.17f}};
    assert(vphone_openxr_quat_normalize(drawn.q, drawn.q) && vphone_openxr_quat_normalize(shown.q, shown.q));
    float axes[3][3];
    axrpuck_view_matrix(drawn.q, axes);
    for (int round = 0; round < 72; round++) {
        const float side = round & 1 ? 0.0315f : -0.0315f, near = round & 2 ? 1.2f : 0;
        const int inverted = (round & 4) != 0;
        const float far = near > 0 ? near : 1e5f, x = ((round >> 3) % 3 - 1) * 0.2f, y = ((round >> 3) / 3 - 1) * 0.15f;
        const float at[3] = {side + x * far, y * far, -far};      /* in the drawn head's axes */
        float point[3], old[2], new[2], h[2];
        for (int i = 0; i < 3; i++) point[i] = drawn.p[i] + axes[i][0] * at[0] + axes[i][1] * at[1] + axes[i][2] * at[2];
        seen(&drawn, side, point, tangents, old);
        seen(&shown, side, point, tangents, new);
        axrpuck_layer m;
        axrpuck_layer_move(&drawn, &shown, side, tangents, inverted, &m);
        axrpuck_layer_seen(&m, new, near, h);
        if (inverted) old[1] = 1 - old[1];
        assert(fabsf(h[0] - old[0]) < 2e-4f && fabsf(h[1] - old[1]) < 2e-4f);
        assert(near == 0 || fabsf(old[0] - new[0]) > 1e-3f);
    }
    axrpuck_layer m;
    axrpuck_layer_move(&drawn, &drawn, 0.03f, tangents, 0, &m);
    for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) assert(fabsf(m.at[i][k] - (i == k)) < 1e-5f && fabsf(m.shift[i]) < 1e-6f);
}
/* From where the factory has the colour camera to where it was measured (AxrpuckRoom.h). */
static void as_measured(float p[3]) {
    static const float turn[3][3] = {{0.9999805f, -0.0002726f, 0.0062410f}, {0.0001993f, 0.9999309f, 0.0117573f}, {-0.0062438f, -0.0117559f, 0.9999114f}}, shift[3] = {-0.002256f, -0.000109f, -0.001054f};
    const float q[3] = {p[0] - shift[0], p[1] - shift[1], p[2] - shift[2]};
    for (int i = 0; i < 3; i++) p[i] = turn[i][0] * q[0] + turn[i][1] * q[1] + turn[i][2] * q[2];
}
/* A thing in the room, seen by the eye and by the camera: the factory's own transform of the right eye into the camera is the judge, corrected. */
static void test_room(void) {
    static const struct AxrpuckCalibration glasses = AXRPUCK_CALIBRATION_DEFAULT;
    axrpuck_room_camera camera;
    axrpuck_room_camera_of(&glasses, &camera);
    const float tangents[4] = {0.5675276f, 0.5485118f, 0.3256958f, 0.3250767f};
    const float eye[4] = {-0.000225f, -0.004876f, -0.015878f, 0.999862f}, place[3] = {0.031870f, 0.015727f, -0.036706f};     /* JPL */
    float jpl[3][3], uv[2], from[2];
    axrpuck_view_matrix(eye, jpl);
    const float level[4] = {0, 0, 0, 1};
    axrpuck_room_view v;
    axrpuck_room_look(&camera, level, level, 0.0314925f, tangents, 2, &v);
    for (int n = 0; n < 9; n++) {
        uv[0] = 0.5f * (float)(n % 3); uv[1] = 0.5f * (float)(n / 3);        /* to the corners: the part there is covers the eye */
        const float x = (-tangents[0] + uv[0] * (tangents[0] + tangents[1])) * 2, y = (-tangents[2] + uv[1] * (tangents[2] + tangents[3])) * 2, at[3] = {x, y, 2};
        float p[3];
        for (int i = 0; i < 3; i++) p[i] = place[i] + jpl[0][i] * at[0] + jpl[1][i] * at[1] + jpl[2][i] * at[2];
        as_measured(p);
        const float flat = hypotf(p[0], p[1]), a = atan2f(flat, p[2]), s = a * a;
        const float bent = a * (1 + 0.35959877f * s - 0.32440686f * s * s + 1.16763906f * s * s * s - 0.82427505f * s * s * s * s);
        const float want[2] = {951.069127f * (bent * p[0] / flat - 0.00509575f) + 1000.059160f, 951.499815f * (bent * p[1] / flat - 0.00169641f) + 758.795202f};
        assert(axrpuck_room_seen(&v, uv, from));
        assert(fabsf(from[0] * AXRPUCK_ROOM_WIDE + AXRPUCK_ROOM_LEFT - want[0]) < 9 && fabsf(from[1] * (AXRPUCK_ROOM_HIGH + 1) - 1 + AXRPUCK_ROOM_TOP - want[1]) < 9);        /* the eyes are turned by 0.3 degrees against the head */
    }
    /* The head turned to the left by 10 degrees since: what was in the middle is to the right of it now. */
    const float turned[4] = {0, sinf(0.0872665f), 0, cosf(0.0872665f)};
    uv[0] = uv[1] = 0.5f;
    axrpuck_room_seen(&v, uv, from);
    const float before = from[0];
    axrpuck_room_look(&camera, turned, level, 0.0314925f, tangents, 2, &v);
    assert(axrpuck_room_seen(&v, uv, from) && from[0] < before - 0.105f && from[0] > before - 0.15f);
    /* Turned about its own line of sight and back: nothing moves when both are the same. */
    float again[2];
    /* Close to v530's numbers, which were found with worse tracking cameras; the factory's alone for any other pair. */
    static const float mount[3][3] = {{0.999230f, 0.036753f, -0.013703f}, {0.036582f, -0.999252f, -0.012550f}, {-0.014154f, 0.012039f, -0.999827f}}, seat[3] = {-0.00336f, 0.01472f, -0.03176f};
    for (int i = 0; i < 3; i++) {assert(fabsf(camera.seat[i] - seat[i]) < 1e-3f); for (int k = 0; k < 3; k++) assert(fabsf(camera.mount[i][k] - mount[i][k]) < 1.2e-3f);}
    struct AxrpuckCalibration other = glasses;
    axrpuck_room_camera theirs;
    other.color.cx += 1;
    axrpuck_room_camera_of(&other, &theirs);
    assert(fabsf(theirs.mount[1][2] + 0.001721f) < 1e-5f && fabsf(theirs.middle[1] - 0.014974f) < 1e-5f);
    axrpuck_room_look(&camera, turned, turned, 0.0314925f, tangents, 2, &v);
    assert(axrpuck_room_seen(&v, uv, again) && fabsf(again[0] - before) < 1e-4f);
}
/* Things near and far, drawn for the right eye and drawn again from the camera's place, are where the camera has them, at any distance. */
static void test_room_near(void) {
    static const struct AxrpuckCalibration glasses = AXRPUCK_CALIBRATION_DEFAULT;
    axrpuck_room_camera camera;
    axrpuck_room_camera_of(&glasses, &camera);
    {
        const float eye[4] = {0.5675276f, 0.5485118f, 0.3256958f, 0.3250767f};
        float square[4];
        axrpuck_square_view(eye, 1920, 1200, square);
        assert(square[0] == eye[0] && square[1] == eye[1] && fabsf((square[0] + square[1]) / 1920 - (square[2] + square[3]) / 1200) < 1e-7f);
        assert(fabsf(square[2] / square[3] - eye[2] / eye[3]) < 1e-5f && (square[2] + square[3]) * 0.9f < eye[2] + eye[3]);   // 1080 rows are all seen
    }
    const float tangents[4] = {0.5675276f, 0.5485118f, 0.3256958f, 0.3250767f}, side = 0.0315f;
    const float eye[4] = {-0.000225f, -0.004876f, -0.015878f, 0.999862f}, place[3] = {0.031870f, 0.015727f, -0.036706f};     /* JPL */
    float jpl[3][3], axes[3][3];
    axrpuck_view_matrix(eye, jpl);
    axrpuck_view head = {{0.1f, -0.2f, 0.05f, 0.97f}, {0.3f, 1.4f, -0.2f}}, old = {{0.12f, -0.17f, 0.04f, 0.97f}, {0.32f, 1.39f, -0.21f}};
    assert(vphone_openxr_quat_normalize(head.q, head.q) && vphone_openxr_quat_normalize(old.q, old.q));
    axrpuck_view_matrix(head.q, axes);
    const axrpuck_view shown = axrpuck_view_from(&head, side, camera.seat);
    axrpuck_room_view v, wall;
    axrpuck_room_look(&camera, head.q, head.q, side, tangents, INFINITY, &v);
    axrpuck_room_look(&camera, head.q, head.q, side, tangents, 2, &wall);
    for (int n = 0; n < 27; n++) {
        const float far = (const float[]){0.36f, 0.7f, 3}[n / 9];
        const float at[3] = {((float)(n % 3) - 1) * 0.3f * far, ((float)(n / 3 % 3) - 1) * 0.15f * far, far};        /* from the right eye: right, down, ahead */
        float p[3], point[3], uv[2], before[2], from[2], where[2];
        for (int i = 0; i < 3; i++) p[i] = place[i] + jpl[0][i] * at[0] + jpl[1][i] * at[1] + jpl[2][i] * at[2];
        as_measured(p);
        for (int i = 0; i < 3; i++) point[i] = head.p[i] + axes[i][0] * (side + at[0]) - axes[i][1] * at[1] - axes[i][2] * at[2];
        const float flat = hypotf(p[0], p[1]), a = atan2f(flat, p[2]), s = a * a;
        const float bent = a * (1 + 0.35959877f * s - 0.32440686f * s * s + 1.16763906f * s * s * s - 0.82427505f * s * s * s * s);
        const float want[2] = {951.069127f * (bent * p[0] / flat - 0.00509575f) + 1000.059160f, 951.499815f * (bent * p[1] / flat - 0.00169641f) + 758.795202f};
        seen(&shown, side, point, tangents, uv);
        /* The picture drawn again has the thing there: it takes it from where the older picture has it. */
        axrpuck_layer m;
        axrpuck_layer_move(&old, &shown, side, tangents, 0, &m);
        float back[3][3], depth = 0;
        axrpuck_view_matrix(old.q, back);
        for (int i = 0; i < 3; i++) depth -= back[i][2] * (point[i] - old.p[i]);
        axrpuck_layer_seen(&m, uv, depth, from);
        seen(&old, side, point, tangents, before);
        assert(fabsf(from[0] - before[0]) < 2e-4f && fabsf(from[1] - before[1]) < 2e-4f);
        axrpuck_room_seen(&v, uv, where);
        assert(fabsf(where[0] * AXRPUCK_ROOM_WIDE + AXRPUCK_ROOM_LEFT - want[0]) < 12 && fabsf(where[1] * (AXRPUCK_ROOM_HIGH + 1) - 1 + AXRPUCK_ROOM_TOP - want[1]) < 12);
        if (far > 0.5f) continue;
        seen(&head, side, point, tangents, uv);         /* as it was before: far off */
        axrpuck_room_seen(&wall, uv, where);
        assert(fabsf(where[0] * AXRPUCK_ROOM_WIDE + AXRPUCK_ROOM_LEFT - want[0]) > 50);
    }
}
static void test_places(void) {
    static axrpuck_places_t s;
    float p[3];
    assert(!axrpuck_places_at(&s, 1, p) && !axrpuck_places_told(&s, 1, p));
    s.magic = AXRPUCK_PLACES_MAGIC;
    assert(!axrpuck_places_at(&s, 1, p));
    for (uint64_t n = 1; n <= 1500; n++) {
        const float told[3] = {(float)n, 0, 1};
        const double place[3] = {n * 0.01, 0, 0}, speed[3] = {2, 0, -1};
        axrpuck_places_write(&s, n * 2000000, told, place, speed);
    }
    assert(axrpuck_places_told(&s, 3000000000, p) && p[0] == 1500 && axrpuck_places_told(&s, 2874000000, p) && p[0] == 1437);
    assert(axrpuck_places_told(&s, 2870000000, p) && fabsf(p[0] - 1435) < 1e-2f && p[2] == 1 && axrpuck_places_told(&s, 1050000000, p) && fabsf(p[0] - 525) < 1e-2f);
    assert(!axrpuck_places_told(&s, 900000000, p) && !axrpuck_places_told(&s, 3000000001, p) && !axrpuck_places_told(&s, 0, p));
    assert(axrpuck_places_at(&s, 3020000000, p) && fabsf(p[0] - 15.04f) < 1e-5f && fabsf(p[2] + 0.02f) < 1e-5f);
    assert(axrpuck_places_at(&s, 3700000000, p) && fabsf(p[0] - 15.2f) < 1e-5f);    /* late poses: no further than 0.1 s ahead */
    assert(!axrpuck_places_at(&s, 4100000000, p));
}
/* A picture is lit halfway down the first refresh that it can still make. */
static void test_light(void) {
    const uint64_t ms = 24000, length = 333360;         /* 13.89 ms at 24 MHz */
    const axr_refresh_t at = {1000000, length << 16, 0};
    const uint64_t milli = 41666667;                    /* ns for a million ticks */
    assert(axr_frames_light(&at, 1000000 + 2 * ms, milli) == 1000000 + length + length / 2);
    assert(axr_frames_light(&at, 1000000 + 9 * ms, milli) == 1000000 + 2 * length + length / 2);       /* done at 13 ms: too late */
    const uint64_t light = axr_frames_light(&at, 1000000 + 72 * length + 2 * ms, milli);
    assert(light >= 1000000 + 73 * length + length / 2 - 80 && light <= 1000000 + 73 * length + length / 2 + 80);
    assert(axr_frames_light(&(axr_refresh_t){0, 0, 0}, 5 * ms, milli) - 25 * ms < 10);
}

/* wakeboardd's loop against a panel: a frame a refresh, in step with it, and never the same number twice. */
static void test_frames(void) {
    const uint64_t length = 13981157652ull;             /* 11.1112258 ms at 19.2 MHz: 213335.54, times 65536 */
    const double period = (double)length / 65536.0;
    const uint64_t early = 5760, origin = 987654321;    /* 300 us */
    axr_frames_t f = { 0 };
    axr_vsync_t next = { 0 }, after = { 0 };
    axr_frames_heard(&f, &(axr_refresh_t){ 0, length, early });
    assert(f.at.start == 0);
    uint64_t last = 777, before = 0;
    unsigned seed = 1;
    for (uint64_t k = 0; k < 200000; k++) {
        /* The loop comes round 50 to 900 us after refresh k, heard of or (one in 16) not yet. */
        seed = seed * 1103515245u + 12345u;
        const uint64_t start = origin + (uint64_t)((double)k * period), now = start + 960 + (seed >> 16) % 16000;
        if (k == 0 || (seed >> 8) % 16 != 0) {
            axr_frames_heard(&f, &(axr_refresh_t){ start + (seed >> 4) % 40, length, early });
        }
        assert(axr_frames_next(&f, now, last, 5000, &next, &after) == 0);
        assert(next.frame == 778 + k && next.frame_again == next.frame && after.frame == next.frame + 1);
        assert(next.frame > before && next.length == 213336 && next.continuous == next.absolute + 5000);
        const double due = (double)origin + (double)(k + 1) * period - (double)early;
        assert(fabs((double)next.absolute - due) < 60 && fabs((double)after.absolute - due - period) < 60);
        before = next.frame;
        if (k % 1000 == 0) {                            /* asked again at once: to wait, and then the next one */
            const uint64_t until = axr_frames_next(&f, now + 10, last, 5000, &next, &after);
            assert(until > now && fabs((double)until - due) < 60);
            assert(axr_frames_next(&f, until, last, 5000, &next, &after) == 0 && next.frame == before + 1);
            before = next.frame;
            k++;                                        /* that was refresh k + 1's frame */
        }
    }
    /* Three hours without a word: the count goes on, and is right again with the next one. */
    const uint64_t gap = 972000, start = origin + (uint64_t)((double)(200000 + gap) * period);
    assert(axr_frames_next(&f, start - 96000, last, 0, &next, &after) == 0 && next.frame > before);
    axr_frames_heard(&f, &(axr_refresh_t){ start, length, early });
    assert(axr_frames_next(&f, start + 960, last, 0, &next, &after) == 0 && next.frame == 778 + 200000 + gap);
}

static void test_hand_menu(void) {
    vp_hand_menu_t m = { 0 };
    for (int i = 0; i < 100; i++) assert(vp_hand_menu_step(&m, true, false, false, -0.9f, 0.99f, 0.4f) == VP_MENU_AWAY);   /* the back alone: no menu */
    for (int i = 0; i < 100; i++) assert(vp_hand_menu_step(&m, true, false, false, 0.9f, 0.80f, 0.4f) == VP_MENU_AWAY);    /* not looked at */
    for (int i = 0; i < 100; i++) assert(vp_hand_menu_step(&m, true, true, false, 0.9f, 0.99f, 0.4f) == VP_MENU_AWAY);     /* busy pinching */
    for (int i = 0; i < VP_MENU_WAIT - 1; i++) assert(vp_hand_menu_step(&m, true, false, false, 0.9f, 0.99f, 0.4f) == VP_MENU_AWAY);
    assert(vp_hand_menu_step(&m, true, false, false, 0.9f, 0.99f, 0.4f) == VP_MENU_PALM);
    for (int i = 0; i < VP_MENU_SEEN - 1; i++) assert(vp_hand_menu_step(&m, true, false, false, 0.9f, 0.99f, 0.4f) == VP_MENU_PALM);
    assert(vp_hand_menu_step(&m, true, true, false, 0.9f, 0.99f, 0.4f) == VP_MENU_AWAY);                                   /* a pinch for something else */
    assert(vp_hand_menu_step(&m, true, true, false, 0.9f, 0.99f, 0.4f) == VP_MENU_AWAY);
    for (int i = 0; i < VP_MENU_WAIT + VP_MENU_SEEN; i++) vp_hand_menu_step(&m, true, false, false, 0.9f, 0.99f, 0.4f);
    for (int i = 0; i < 50; i++) assert(vp_hand_menu_step(&m, true, true, true, 0.0f, 0.5f, 0.4f) == VP_MENU_PALM);  /* a press keeps it */
    for (int i = 0; i < 20; i++) assert(vp_hand_menu_step(&m, true, false, false, 0.0f, 0.99f, 0.4f) == VP_MENU_PALM);     /* turning over */
    assert(vp_hand_menu_step(&m, true, false, false, -0.9f, 0.99f, 0.4f) == VP_MENU_BACK);
    assert(vp_hand_menu_step(&m, true, false, false, 0.9f, 0.99f, 0.4f) == VP_MENU_PALM);
    for (int i = 0; i < 12; i++) assert(vp_hand_menu_step(&m, false, false, false, 0, 0, 0) == VP_MENU_PALM);
    assert(vp_hand_menu_step(&m, false, false, false, 0, 0, 0) == VP_MENU_AWAY);
    /* A palm held up before the face: turned a quarter about x, its -Y points back at the head. */
    const float up[4] = { -0.70710678f, 0, 0, 0.70710678f };
    const simd_float3 n = vp_turn(up, (simd_float3){ 0, -1, 0 });
    assert(fabsf(n.z - 1) < 1e-5f && fabsf(n.x) < 1e-5f && fabsf(n.y) < 1e-5f);
    /* A right hand 40 cm ahead, fingers up, palm to the head: its thumb and index finger are on the right. The menu is above the knuckle, further
     * right and nearer. The left hand is its mirror image. Turned over, the menu is above the knuckles, on the thumb's side, behind them. */
    axrpuck_knuckles_hand_t k = { .wrist = { 0, -0.09f, -0.4f }, .index = { 0.03f, 0, -0.4f }, .little = { -0.03f, 0, -0.4f }, .finger = 0.1f };
    simd_float4x4 at = vp_hand_menu_place(&k, true, 0, (simd_float3){ 0.08f, 0.065f, 0 });
    assert(simd_distance(at.columns[3].xyz, (simd_float3){ 0.08f, 0.065f, -0.34f }) < 1e-5f && fabsf(at.columns[2].z - 1) < 1e-5f);
    assert(at.columns[1].y > 0.99f - 0.05f && fabsf(simd_determinant(at) - 1) < 1e-5f);
    k.finger = 0.05f;
    assert(simd_distance(vp_hand_menu_place(&k, true, 0, (simd_float3){ 0 }).columns[3].xyz, (simd_float3){ 0.055f, 0.0325f, -0.37f }) < 1e-5f);
    k = (axrpuck_knuckles_hand_t){ .wrist = { 0, -0.09f, -0.4f }, .index = { -0.03f, 0, -0.4f }, .little = { 0.03f, 0, -0.4f }, .finger = 0.1f };
    assert(simd_distance(vp_hand_menu_place(&k, false, 5, (simd_float3){ 0 }).columns[3].xyz, (simd_float3){ -0.08f, 0.065f, -0.34f }) < 1e-5f);
    assert(simd_distance(vp_hand_menu_place(&k, true, 180, (simd_float3){ 0 }).columns[3].xyz, (simd_float3){ -0.0675f, 0.07f, -0.47f }) < 1e-5f);
    /* a gaze that rests on the menu waits above it, one that looks elsewhere stays; the way back to the menu is a press */
    const simd_float4x4 menu = vp_hand_menu_place(&k, true, 180, (simd_float3){ 0 });
    const simd_float3 on = simd_normalize(menu.columns[3].xyz);
    simd_float3 aim;
    assert(vp_menu_beside(&menu, (simd_float3){ 0 }, on, &aim));
    assert(fabsf(acosf(simd_dot(simd_normalize(aim), on)) - VP_MENU_BESIDE) < 1e-3f && simd_dot(aim - menu.columns[3].xyz, menu.columns[1].xyz) > 0.05f);
    assert(!vp_menu_beside(&menu, (simd_float3){ 0 }, simd_normalize(menu.columns[3].xyz + 0.2f * menu.columns[0].xyz), &aim));
    /* the hand does not touch its own menu, and nothing jumps while it pinches */
    assert(vp_hand_menu_aside(false, VP_MENU_PALM, false) && !vp_hand_menu_aside(false, VP_MENU_PALM, true));
    assert(vp_hand_menu_aside(true, VP_MENU_AWAY, true) && !vp_hand_menu_aside(true, VP_MENU_AWAY, false) && vp_hand_menu_aside(false, VP_MENU_BACK, false));
    /* a hand that goes to the keys takes no menu along */
    const simd_float3 side = { 0.18f, 0, -0.4f }, rest = { 0, 0, -0.4f }, near = { 0.05f, -0.05f, -0.4f }, keys = { 0, -0.15f, -0.4f };
    vp_hand_rest_t r = { 0 };
    assert(!vp_hand_menu_left(&r, VP_MENU_PALM, false, 0, side) && !vp_hand_menu_left(&r, VP_MENU_BACK, false, 1.5f, side));    /* turning over */
    assert(!vp_hand_menu_left(&r, VP_MENU_BACK, false, 0.5f, near) && !vp_hand_menu_left(&r, VP_MENU_BACK, false, 0.05f, rest));
    assert(!vp_hand_menu_left(&r, VP_MENU_BACK, false, 0.3f, near) && vp_hand_menu_left(&r, VP_MENU_BACK, false, 0.3f, keys));
    assert(!vp_hand_menu_left(&r, VP_MENU_BACK, true, 0.3f, keys) && !vp_hand_menu_left(&r, VP_MENU_BACK, false, 0, keys));     /* a pinch takes it along */
    assert(!vp_hand_menu_left(&r, VP_MENU_PALM, false, 0, rest) && !r.rests);
    const simd_float4x4 calm = vp_hand_menu_calm(at, at);
    assert(simd_almost_equal_elements(calm, at, 1e-5f));
    /* The gaze turns onto its target. */
    const simd_float3 want = simd_normalize((simd_float3){ 0.3f, -0.2f, -1 });
    const simd_float4 turned = vp_turn_towards((simd_float4){ 0, 0, 0, 1 }, (simd_float3){ 0, 0, -1 }, want);
    const float tq[4] = { turned.x, turned.y, turned.z, turned.w };
    assert(simd_distance(vp_turn(tq, (simd_float3){ 0, 0, -1 }), want) < 1e-5f);
    /* A pinch counts at once without the menu, and with a menu that it is not meant for. */
    const vp_hand_menu_t good = { .state = VP_MENU_PALM, .shown = VP_MENU_SEEN, .facing = 0.9f, .look = 0.98f, .moves = 0.05f, .at = VP_MENU_AT_BUTTON };
    vp_hand_menu_t *const hand = &s_menu.hand[1];
    assert(vp_hand_menu_pinch(1, true) && vp_hand_menu_pinch(1, true) && !vp_hand_menu_pinch(1, false));
    for (int i = 0; i < 4; i++) {
        *hand = good;
        if (i == 0) hand->shown--;
        if (i == 1) hand->at = VP_MENU_AT_NOTHING;
        if (i == 2) hand->facing = 0.5f;
        if (i == 3) hand->moves = 0.5f;
        assert(!vp_hand_menu_meant(hand) && vp_hand_menu_pinch(1, true) && vp_hand_menu_pinch(1, true) && !vp_hand_menu_pinch(1, false) && !s_menu.press[1]);
    }
    /* Nor for anything else while one looks at the hand. */
    *hand = good; hand->at = VP_MENU_AT_HAND;
    assert(!vp_hand_menu_pinch(1, true) && s_menu.ignored[1] && !vp_hand_menu_pinch(1, true) && !vp_hand_menu_pinch(1, false) && !s_menu.press[1] && !s_menu.ignored[1]);
#define AT(palm, button) vp_hand_menu_at(cosf((palm) * 0.01745329f), cosf((button) * 0.01745329f))
    assert(AT(19, 6) == VP_MENU_AT_BUTTON && AT(25, 0) == VP_MENU_AT_BUTTON && AT(4, 18) == VP_MENU_AT_HAND && AT(8, 11) == VP_MENU_AT_HAND);
    assert(AT(29, 17) == VP_MENU_AT_NOTHING && AT(30, 40) == VP_MENU_AT_NOTHING);
#undef AT
    /* A press takes its course, however short the pinch: the gaze first, then the pinch. Fingers that touch again right after it do not count. */
    for (int back = 0; back < 2; back++) {
        *hand = good;
        if (back) { hand->state = VP_MENU_BACK; hand->facing = -0.9f; }
        for (int i = 0; i < VP_MENU_AIM + VP_MENU_HOLD; i++) assert(vp_hand_menu_pinch(1, i < 3) == (i >= VP_MENU_AIM));
        for (int i = 0; i < 4; i++) assert(!vp_hand_menu_pinch(1, false));
        for (int i = 0; i < 100; i++) assert(!vp_hand_menu_pinch(1, true));     /* however long */
        assert(!vp_hand_menu_pinch(1, false));
        for (int i = 0; i < 60; i++) assert(vp_hand_menu_pinch(1, true) == (i >= VP_MENU_AIM));                 /* a long one lasts */
        assert(!vp_hand_menu_pinch(1, false));
        assert(!vp_hand_menu_pinch(0, false) && vp_hand_menu_pinch(0, true) && !vp_hand_menu_pinch(0, false));  /* the other hand hears */
        /* The fingers open after three pictures, and go away: until the press is over visionOS sees neither. */
        s_menu.press[1] = s_menu.deaf[1] = 0;
        for (int i = 0; i <= VP_MENU_AIM + VP_MENU_HOLD + 1; i++) {
            vphone_openxr_hand_t told = { .flags = VPHONE_OPENXR_HAND_FLAG_TRACKED | (i < 3 ? VPHONE_OPENXR_HAND_FLAG_PINCHED : 0) };
            told.index_tip_pos[0] = i < 3 ? 0.01f * (float)i : 1;
            vp_hand_menu_press(1, true, &told);
            const bool over = i > VP_MENU_AIM + VP_MENU_HOLD;
            assert(((told.flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) != 0) == (i >= VP_MENU_AIM && i < VP_MENU_AIM + VP_MENU_HOLD));
            assert((told.index_tip_pos[0] == 1) == over && (told.flags & VPHONE_OPENXR_HAND_FLAG_TRACKED));
        }
        vp_hand_menu_pinch(1, false);
        for (int i = 0; i < VP_MENU_DEAF; i++) assert(!vp_hand_menu_pinch(1, false));
    }
    *hand = (vp_hand_menu_t){ 0 };
    /* backboardd's lines: in order, none twice, and the oldest go when there are too many. */
    static vp_news_t news;
    uint32_t seen = 0;
    char text[VP_NEWS_TEXT], line[16];
    assert(!vp_news_read(&news, &seen, text));
    for (int i = 0; i < 3; i++) { snprintf(line, sizeof line, "line %d", i); vp_news_write(&news, line); }
    for (int i = 0; i < 3; i++) { snprintf(line, sizeof line, "line %d", i); assert(vp_news_read(&news, &seen, text) && !strcmp(text, line)); }
    assert(!vp_news_read(&news, &seen, text));
    for (int i = 0; i < 70000; i++) { snprintf(line, sizeof line, "line %d", i); vp_news_write(&news, line); }
    for (int i = 70000 - VP_NEWS_LINES; i < 70000; i++) { snprintf(line, sizeof line, "line %d", i); assert(vp_news_read(&news, &seen, text) && !strcmp(text, line)); }
    assert(!vp_news_read(&news, &seen, text));
    /* Origins: scale and visionOS's own height of the head go; the oldest entry makes room; a known app keeps its entry. */
    simd_float4x4 world = matrix_identity_float4x4;
    world.columns[0].x = 2; world.columns[3] = (simd_float4){ 1, 0, 2, 1 };
    world = vp_origin_place(world, (simd_float4){ 0, 1.6f, 0, 0 });
    assert(world.columns[0].x == 1 && world.columns[3].x == 1 && world.columns[3].y == -1.6f && world.columns[3].z == 2);
    static axrpuck_origins_t shared;
    axrpuck_origin_t read[AXRPUCK_ORIGINS];
    assert(!axrpuck_origins_read(&shared, read));
    for (int pid = 100; pid < 100 + AXRPUCK_ORIGINS; pid++) axrpuck_origins_write(&shared, pid, (const float *)&world);
    axrpuck_origins_write(&shared, 100, (const float *)&world);
    axrpuck_origins_write(&shared, 200, (const float *)&world);
    assert(axrpuck_origins_read(&shared, read));
    int found = 0;
    for (int i = 0; i < AXRPUCK_ORIGINS; i++) { assert(read[i].pid != 101); found += read[i].pid == 100 || read[i].pid == 200; }
    assert(found == 2 && read[0].place[14] == 2);
    uint64_t four = 4, copy = 0;
    assert(vp_peek((uint64_t)&four, &copy, 8) && copy == 4 && !vp_peek(0, &copy, 8) && !vp_peek(16, &copy, 8));
}

/* A recorder that makes one picture after the other, each with a job of `job` us, for 40 s of a display with 72 pictures a second; from 20 to
 * 22 s it does nothing. Returns how many it was told of; *late: the longest a picture waited for it to begin, outside of that, in us. */
static uint32_t pace_run(uint32_t job, bool stall, bool known, uint32_t *late, axr_pace_t *p) {
    enum { MAX = 4096 };
    static uint64_t told[MAX];
    uint32_t n = 0, begun = 0, jobs = 1000;
    uint64_t step = 0, idle = 0;    /* when its present job is handed in, 0: none; since when it has nothing to do */
    *late = 0;
    *p = (axr_pace_t){ 0 };
    for (uint32_t k = 0; k < 72 * 40; k++) {
        const uint64_t now = (uint64_t)k * 1000000 / 72 + 1;
        const bool still = stall && now > 20000000 && now < 22000000;
        while (!still) {
            if (step == 0) {
                if (begun == n) break;
                const uint64_t from = told[begun++], start = from > idle ? from : idle;
                step = start + job;
                if (start - from > *late && !(stall && now > 20000000 && now < 23000000)) *late = (uint32_t)(start - from);
            }
            if (step > now) break;
            jobs++;
            idle = step;
            step = 0;
        }
        if (axr_pace_tell(p, 72, 2, known, jobs)) { assert(n < MAX); told[n++] = now; }
    }
    return n;
}

static void test_pace(void) {
    axr_pace_t p;
    uint32_t late, n;
    for (uint32_t job = 8000; job <= 60000; job += job < 24000 ? 16000 : 6000) {
        n = pace_run(job, false, true, &late, &p);
        printf("pace: jobs of %u ms: %.1f pictures a second, at most %u ms late\n", job / 1000, n / 40.0, late / 1000);
    }
    n = pace_run(8000, false, true, &late, &p);
    assert(n == 1440 && p.left_out == 0 && late < 20000);       /* keeps up: every second picture */
    n = pace_run(36000, false, true, &late, &p);                /* 36 ms and more for each: as many as it can take, none waits long */
    assert(n > 800 && n < 1150 && p.left_out > 100 && late < 60000);
    n = pace_run(36000, false, false, &late, &p);               /* without the kernel's count, as before: seconds behind */
    assert(n == 1440 && late > 5000000);
    n = pace_run(8000, true, true, &late, &p);                  /* two seconds of nothing: a few more only, then as if nothing had been */
    assert(n > 1360 && n < 1420 && late < 60000);
    p = (axr_pace_t){ 0 };                                      /* a count that never moves does not end a recording */
    n = 0;
    for (uint32_t k = 0; k < 720; k++) n += axr_pace_tell(&p, 72, 2, true, 5);
    assert(n > 100);
}

int main(void) {
    /* Without VPHONE_OPENXR_MARKER_PATH present on the host, init routines stand down cleanly. */
    vp_init_wakeboardd();
    vp_init_backboardd();
    test_seqlock_and_validation();
    test_shepperd_quat_from_mat3();
    test_wb_calibration_layout();
    test_vrr_fastpath_decoder();
    test_layer_capabilities_hook();
    test_heap_vtable_override();
    test_stereo_layer_slice_view_rebind();
    test_rendered_pose_stamp_and_latched_shm();
    test_simulated_headset_swizzle();
    test_hand_entity_poses();
    test_reach();
    test_hand_menu();
    test_layer_turn();
    test_layer_move();
    test_room();
    test_room_near();
    test_places();
    test_light();
    test_frames();
    test_pace();
    printf("VisionOSXRTests passed\n");
    return 0;
}
