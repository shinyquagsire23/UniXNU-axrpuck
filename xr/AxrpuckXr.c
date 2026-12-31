/*
 * Stereo for the XREAL Aura on the Android XR Puck: visionOS's compositor (wakeboardd) draws an eye in each half of a 3840x1200
 * screen, and its simulated headset (backboardd) follows the glasses. This is vphone-cli's libvphonevisionosxr.c
 * (Copyright (c) 2026 @Lakr233, MIT, LICENSE.vphone-cli) with these changes:
 *   - it acts only while the kernel says that visionOS draws for the glasses (kern.axrpuck_glasses, bit 8), not by a marker file;
 *   - the head's pose comes from userspace/glassesd through the same shared memory;
 *   - the stamp of the pose a picture was drawn for goes to the picture's first pixels, where the kernel reads it for the glasses'
 *     pose header (package/AxrpuckDp.cpp) and that header covers it.
 *
 * Linked against libSystem and libobjc only so LinkGuard in wakeboardd and
 * backboardd admits the image without warning or aborting.
 */

#include "VPhoneVisionOSXRPacket.h"

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <mach-o/nlist.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <math.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/log.h>
#include <os/workgroup.h>
#include <pthread.h>
#include <simd/simd.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#if __has_feature(ptrauth_calls)
#include <ptrauth.h>
#endif

/* libobjc ARC runtime entry points used from plain C. */
extern id objc_retain(id value);
extern void objc_release(id value);
extern id objc_retainAutorelease(id value);
extern void *objc_autoreleasePoolPush(void);
extern void objc_autoreleasePoolPop(void *pool);

/* MARK: - Bounded Logger */

#include "AxrpuckNews.h"

#define VP_XR_LOG_MAX_LINES 128
#define VP_XR_LOG_MAX_BYTES (2 * 1024 * 1024)

__attribute__((format(printf, 1, 2)))
/* Without a limit on the lines: for reports every ten seconds or rarer. What wakeboardd gives to os_log does not reach the USB log; the file does,
 * by way of glassesd. */
static void vp_xr_tell(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void vp_xr_line(const char *line);
static void vp_xr_log(const char *fmt, ...) {
    static atomic_int s_lines = 0;
    if (atomic_fetch_add_explicit(&s_lines, 1, memory_order_relaxed) >= VP_XR_LOG_MAX_LINES) {
        return;
    }
    char line[512];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    vp_xr_line(line);
}
static void vp_xr_tell(const char *fmt, ...) {
    char line[512];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    vp_xr_line(line);
}
static vp_news_t *_Atomic s_news;       /* backboardd: there once it feeds poses */
static void vp_xr_line(const char *line) {
    os_log_error(OS_LOG_DEFAULT, "axrpuckxr: %{public}s", line);
    const char *prog = getprogname();
    if (prog && strcmp(prog, "backboardd") == 0) {
        vp_news_t *const news = atomic_load_explicit(&s_news, memory_order_acquire);
        if (news) vp_news_write(news, line);
        return; /* its sandbox refuses the file */
    }
    int fd = open(VPHONE_OPENXR_HOOK_LOG_PATH, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0666);
    if (fd < 0) {
        return;
    }
    (void)fchmod(fd, 0666);
    struct stat st;
    if (fstat(fd, &st) == 0 && st.st_size < VP_XR_LOG_MAX_BYTES) {
        dprintf(fd, "pid=%d %s: %s\n", (int)getpid(), prog ? prog : "?", line);
    }
    close(fd);
}

/* visionOS draws for the glasses: decided by the kernel before anything in user space runs. backboardd's sandbox refuses the question. */
static bool axr_glasses(void) {
    int state = 0;
    size_t size = sizeof(state);
    if (sysctlbyname("kern.axrpuck_glasses", &state, &size, NULL, 0) != 0) {
        vp_xr_log("kern.axrpuck_glasses: %s", strerror(errno));
        return false;
    }
    return (state & 8) != 0;
}

/* MARK: - Shared Memory Reader */

static const vphone_openxr_shm_t * _Atomic s_shm_ptr = NULL;
static atomic_uint_fast64_t s_shm_open_Cooldown = 0;

static const vphone_openxr_shm_t *vp_xr_get_shm(void) {
    const vphone_openxr_shm_t *existing = atomic_load_explicit(&s_shm_ptr, memory_order_acquire);
    if (existing != NULL) {
        return existing;
    }
    uint64_t tick = atomic_fetch_add_explicit(&s_shm_open_Cooldown, 1, memory_order_relaxed);
    if ((tick & 63ull) != 0ull) {
        return NULL;
    }
    int fd = open(VPHONE_OPENXR_SHM_PATH, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) {
        return NULL;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) ||
        (size_t)st.st_size < sizeof(vphone_openxr_shm_t)) {
        close(fd);
        return NULL;
    }
    void *mapped = mmap(NULL, VPHONE_OPENXR_SHM_TOTAL_SIZE, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (mapped == MAP_FAILED) {
        return NULL;
    }
    const vphone_openxr_shm_t *expected = NULL;
    if (!atomic_compare_exchange_strong_explicit(
            &s_shm_ptr, &expected, (const vphone_openxr_shm_t *)mapped,
            memory_order_release, memory_order_acquire)) {
        munmap(mapped, VPHONE_OPENXR_SHM_TOTAL_SIZE);
        return expected;
    }
    vp_xr_log("mapped shared OpenXR memory %s", VPHONE_OPENXR_SHM_PATH);
    return (const vphone_openxr_shm_t *)mapped;
}

#define VP_NEWS_AT sizeof(vphone_openxr_latched_shm_t)
_Static_assert(VP_NEWS_AT + sizeof(vp_news_t) <= VPHONE_OPENXR_SHM_TOTAL_SIZE, "behind the poses");

static vphone_openxr_latched_shm_t * _Atomic s_latched_shm_rw_ptr = NULL;
static atomic_uint_fast64_t s_latched_rw_cooldown = 0;

static vphone_openxr_latched_shm_t *vp_xr_get_latched_shm_rw(void) {
    vphone_openxr_latched_shm_t *existing = atomic_load_explicit(&s_latched_shm_rw_ptr, memory_order_acquire);
    if (existing != NULL) {
        return existing;
    }
    uint64_t tick = atomic_fetch_add_explicit(&s_latched_rw_cooldown, 1, memory_order_relaxed);
    if ((tick & 63ull) != 0ull) {
        return NULL;
    }
    int fd = open(VPHONE_OPENXR_LATCHED_SHM_PATH, O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0644);
    if (fd < 0) {
        return NULL;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
        close(fd);
        return NULL;
    }
    if ((size_t)st.st_size < VPHONE_OPENXR_SHM_TOTAL_SIZE) {
        if (ftruncate(fd, (off_t)VPHONE_OPENXR_SHM_TOTAL_SIZE) != 0) {
            close(fd);
            return NULL;
        }
    }
    (void)fchmod(fd, 0644);
    void *mapped = mmap(NULL, VPHONE_OPENXR_SHM_TOTAL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (mapped == MAP_FAILED) {
        return NULL;
    }
    vphone_openxr_latched_shm_t *expected = NULL;
    if (!atomic_compare_exchange_strong_explicit(
            &s_latched_shm_rw_ptr, &expected, (vphone_openxr_latched_shm_t *)mapped,
            memory_order_release, memory_order_acquire)) {
        munmap(mapped, VPHONE_OPENXR_SHM_TOTAL_SIZE);
        return expected;
    }
    atomic_store_explicit(&s_news, (vp_news_t *)((char *)mapped + VP_NEWS_AT), memory_order_release);
    return (vphone_openxr_latched_shm_t *)mapped;
}

static const vphone_openxr_latched_shm_t * _Atomic s_latched_shm_ro_ptr = NULL;
static atomic_uint_fast64_t s_latched_ro_cooldown = 0;

static const vphone_openxr_latched_shm_t *vp_xr_get_latched_shm_ro(void) {
    const vphone_openxr_latched_shm_t *existing = atomic_load_explicit(&s_latched_shm_ro_ptr, memory_order_acquire);
    if (existing != NULL) {
        return existing;
    }
    uint64_t tick = atomic_fetch_add_explicit(&s_latched_ro_cooldown, 1, memory_order_relaxed);
    if ((tick & 63ull) != 0ull) {
        return NULL;
    }
    int fd = open(VPHONE_OPENXR_LATCHED_SHM_PATH, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) {
        return NULL;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode) ||
        (size_t)st.st_size < sizeof(vphone_openxr_latched_shm_t)) {
        close(fd);
        return NULL;
    }
    void *mapped = mmap(NULL, VPHONE_OPENXR_SHM_TOTAL_SIZE, PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (mapped == MAP_FAILED) {
        return NULL;
    }
    const vphone_openxr_latched_shm_t *expected = NULL;
    if (!atomic_compare_exchange_strong_explicit(
            &s_latched_shm_ro_ptr, &expected, (const vphone_openxr_latched_shm_t *)mapped,
            memory_order_release, memory_order_acquire)) {
        munmap(mapped, VPHONE_OPENXR_SHM_TOTAL_SIZE);
        return expected;
    }
    return (const vphone_openxr_latched_shm_t *)mapped;
}

/* MARK: - WBCalibration Builder (0x3e0 bytes) */

#define VP_WB_CALIBRATION_SIZE 0x3e0u

static void vp_build_wb_calibration(uint8_t out_calib[VP_WB_CALIBRATION_SIZE],
                                    const float left_tangents[4],
                                    const float right_tangents[4],
                                    float ipd_meters) {
    memset(out_calib, 0, VP_WB_CALIBRATION_SIZE);

    memcpy(out_calib + 0x000, left_tangents, 16);
    memcpy(out_calib + 0x010, right_tangents, 16);

    float half_ipd = (isfinite(ipd_meters) && ipd_meters >= 0.040f && ipd_meters <= 0.085f)
                         ? (ipd_meters * 0.5f)
                         : (VPHONE_OPENXR_DEFAULT_IPD_M * 0.5f);

    /* OpenCV camera extrinsics (+0x020..+0x11f) use diag(+1, -1, -1, +1), matching
     * _rt_cvcalibration_init_dummy -> _rt_cvcalibration_wbcalibration. */
    simd_float4x4 flip_around_x = matrix_identity_float4x4;
    flip_around_x.columns[1][1] = -1.0f;
    flip_around_x.columns[2][2] = -1.0f;
    for (size_t i = 0; i < 4; i++) {
        memcpy(out_calib + 0x020 + i * sizeof(simd_float4x4), &flip_around_x, sizeof(simd_float4x4));
    }

    /* Normal HMD display drawables (is_recorder_drawable == 0) read per-eye head_T_eye
     * transforms from +0x120 (left) and +0x160 (right) in _cp_drawable_start_new_drawable,
     * while recorder drawables (is_recorder_drawable == 1) read +0x340 and +0x380. */
    simd_float4x4 left_eye_to_head = matrix_identity_float4x4;
    left_eye_to_head.columns[3] = (simd_float4){ -half_ipd, 0.0f, 0.0f, 1.0f };

    simd_float4x4 right_eye_to_head = matrix_identity_float4x4;
    right_eye_to_head.columns[3] = (simd_float4){ +half_ipd, 0.0f, 0.0f, 1.0f };

    memcpy(out_calib + 0x120, &left_eye_to_head, sizeof(simd_float4x4));
    memcpy(out_calib + 0x160, &right_eye_to_head, sizeof(simd_float4x4));

    const simd_float4x4 ident = matrix_identity_float4x4;
    for (size_t i = 0; i < 6; i++) {
        memcpy(out_calib + 0x1a0 + i * sizeof(simd_float4x4), &ident, sizeof(simd_float4x4));
    }

    memcpy(out_calib + 0x320, left_tangents, 16);
    memcpy(out_calib + 0x330, right_tangents, 16);

    memcpy(out_calib + 0x340, &left_eye_to_head, sizeof(simd_float4x4));
    memcpy(out_calib + 0x380, &right_eye_to_head, sizeof(simd_float4x4));
    /* WBCalibration[0x3d0] (drawable + 0x7b0 in CompositorNonUI) indicates whether
     * physical micro-OLED panels are canted +/-45 deg (true on physical N301 hardware,
     * causing _cp_drawable_compute_projection at +0x1dc to post-multiply eye 0/1
     * projections by +/-45 deg Z-rotations). OpenXR SBS output uses flat 0-deg panels. */
    out_calib[0x3d0] = 0u;
}

/* MARK: - Pointer Authentication Helpers */

static void *vp_strip_code_ptr(void *ptr) {
#if __has_feature(ptrauth_calls)
    return ptrauth_strip(ptr, ptrauth_key_function_pointer);
#else
    return ptr;
#endif
}

static void *vp_sign_c_fn(uintptr_t raw_addr) {
    if (raw_addr == 0) {
        return NULL;
    }
#if __has_feature(ptrauth_calls)
    return ptrauth_sign_unauthenticated((void *)raw_addr, ptrauth_key_function_pointer, 0);
#else
    return (void *)raw_addr;
#endif
}

static void *vp_sign_vtable_slot(void *fn_ptr, void *slot_addr, uint16_t discriminator) {
#if __has_feature(ptrauth_calls)
    void *raw = ptrauth_strip(fn_ptr, ptrauth_key_function_pointer);
    uintptr_t blended = ptrauth_blend_discriminator(slot_addr, discriminator);
    return ptrauth_sign_unauthenticated(raw, ptrauth_key_function_pointer, blended);
#else
    (void)slot_addr;
    (void)discriminator;
    return fn_ptr;
#endif
}

static void *vp_strip_data_db(void *ptr) {
#if __has_feature(ptrauth_calls)
    return ptrauth_strip(ptr, ptrauth_key_process_dependent_data);
#else
    return ptr;
#endif
}

static void *vp_sign_data_db(void *data_ptr, void *storage_addr, uint16_t discriminator) {
#if __has_feature(ptrauth_calls)
    void *raw = ptrauth_strip(data_ptr, ptrauth_key_process_dependent_data);
    uintptr_t blended = ptrauth_blend_discriminator(storage_addr, discriminator);
    return ptrauth_sign_unauthenticated(raw, ptrauth_key_process_dependent_data, blended);
#else
    (void)storage_addr;
    (void)discriminator;
    return data_ptr;
#endif
}

/* MARK: - Mach-O Symbol Resolver (unstripped executables) */

static uintptr_t vp_find_image_symbol(const struct mach_header_64 *hdr,
                                      intptr_t slide,
                                      const char *symbol_name) {
    if (!hdr || hdr->magic != MH_MAGIC_64 || !symbol_name) {
        return 0;
    }
    const uint8_t *lc_ptr = (const uint8_t *)(hdr + 1);
    const struct symtab_command *symtab = NULL;
    const struct segment_command_64 *linkedit = NULL;

    for (uint32_t i = 0; i < hdr->ncmds; i++) {
        const struct load_command *lc = (const struct load_command *)lc_ptr;
        if (lc->cmd == LC_SYMTAB) {
            symtab = (const struct symtab_command *)lc;
        } else if (lc->cmd == LC_SEGMENT_64) {
            const struct segment_command_64 *seg = (const struct segment_command_64 *)lc;
            if (strncmp(seg->segname, "__LINKEDIT", 16) == 0) {
                linkedit = seg;
            }
        }
        lc_ptr += lc->cmdsize;
    }
    if (!symtab || !linkedit || symtab->nsyms == 0) {
        return 0;
    }

    uintptr_t linkedit_base = (uintptr_t)(linkedit->vmaddr + (uint64_t)slide - linkedit->fileoff);
    const struct nlist_64 *syms = (const struct nlist_64 *)(linkedit_base + symtab->symoff);
    const char *strtab = (const char *)(linkedit_base + symtab->stroff);
    size_t strsize = (size_t)symtab->strsize;

    for (uint32_t i = 0; i < symtab->nsyms; i++) {
        uint32_t strx = syms[i].n_un.n_strx;
        if (strx == 0 || (size_t)strx >= strsize) {
            continue;
        }
        if ((syms[i].n_type & N_TYPE) != N_SECT) {
            continue;
        }
        if (strcmp(strtab + strx, symbol_name) == 0) {
            return (uintptr_t)(syms[i].n_value + (uint64_t)slide);
        }
    }
    return 0;
}

static bool vp_image_has_symbol_at_addr(const struct mach_header_64 *hdr,
                                        intptr_t slide,
                                        const char *symbol_name,
                                        uintptr_t target_addr) {
    if (!hdr || hdr->magic != MH_MAGIC_64 || !symbol_name || target_addr == 0) {
        return false;
    }
    const uint8_t *lc_ptr = (const uint8_t *)(hdr + 1);
    const struct symtab_command *symtab = NULL;
    const struct segment_command_64 *linkedit = NULL;

    for (uint32_t i = 0; i < hdr->ncmds; i++) {
        const struct load_command *lc = (const struct load_command *)lc_ptr;
        if (lc->cmd == LC_SYMTAB) {
            symtab = (const struct symtab_command *)lc;
        } else if (lc->cmd == LC_SEGMENT_64) {
            const struct segment_command_64 *seg = (const struct segment_command_64 *)lc;
            if (strncmp(seg->segname, "__LINKEDIT", 16) == 0) {
                linkedit = seg;
            }
        }
        lc_ptr += lc->cmdsize;
    }
    if (!symtab || !linkedit || symtab->nsyms == 0) {
        return false;
    }

    uintptr_t linkedit_base = (uintptr_t)(linkedit->vmaddr + (uint64_t)slide - linkedit->fileoff);
    const struct nlist_64 *syms = (const struct nlist_64 *)(linkedit_base + symtab->symoff);
    const char *strtab = (const char *)(linkedit_base + symtab->stroff);
    size_t strsize = (size_t)symtab->strsize;

    for (uint32_t i = 0; i < symtab->nsyms; i++) {
        uint32_t strx = syms[i].n_un.n_strx;
        if (strx == 0 || (size_t)strx >= strsize) {
            continue;
        }
        if ((syms[i].n_type & N_TYPE) != N_SECT) {
            continue;
        }
        uintptr_t addr = (uintptr_t)(syms[i].n_value + (uint64_t)slide);
        if (addr == target_addr && strcmp(strtab + strx, symbol_name) == 0) {
            return true;
        }
    }
    return false;
}

/* MARK: - wakeboardd Hooks */

typedef struct {
    uint64_t a;
    uint64_t b;
} vp_rt_pair_t;

typedef struct {
    uintptr_t location;
    uintptr_t length;
} vp_nsrange_t;

typedef void (*vp_fn_set_bool_prop_t)(id obj, bool flag);
typedef uint64_t (*vp_fn_get_size_per_view_t)(id caps);
typedef void (*vp_fn_set_size_per_view_t)(id caps, uint64_t packed_size);
typedef void (*vp_fn_set_float2_prop_t)(id caps, simd_float2 val);
typedef void (*vp_fn_set_float_prop_t)(id caps, float val);
typedef uint32_t (*vp_fn_get_layout_private_t)(id cfg);
typedef void (*vp_fn_set_layout_private_t)(id cfg, uint32_t layout_priv);

typedef uint64_t (*vp_fn_seqlock_write_start_t)(void *lock);
typedef void (*vp_fn_seqlock_write_end_t)(void *lock, uint64_t seq);

typedef void (*vp_fn_transition_config_to_ready_t)(void *rthmd);
typedef uint32_t (*vp_fn_v201_composite_t)(void *rthmd, const uint64_t *timings);
typedef void (*vp_fn_process_channels_messages_t)(void *rthmd, void *timings, uint64_t target_ticks, uint64_t arg3);
typedef void (*vp_fn_fill_descriptor_dest_t)(void *rthmd, void *desc, uint32_t view_count);
typedef void (*vp_fn_fill_descriptor_layers_t)(void *rthmd, void *desc, uint32_t view_count);
typedef void (*vp_fn_emit_wbstat_t)(void *desc);
typedef vp_rt_pair_t (*vp_fn_monocular_encode_commit_t)(void *comp, void *desc, void *metal, uint64_t arg3);
typedef void (*vp_fn_metal_end_capture_scope_t)(void *metal);
typedef void (*vp_fn_v201_submit_surface_t)(void *disp, void *iosurface, uint64_t present_ticks);
typedef void (*vp_fn_display_tap_composite_t)(void *tap, void *comp, void *metal, void *rthmd);

static id (*s_orig_layerCapabilities)(id, SEL) = NULL;
static id (*s_orig_layerConfiguration)(id, SEL) = NULL;
static vp_fn_set_bool_prop_t s_cp_set_is_mono = NULL;
static vp_fn_set_bool_prop_t s_cp_set_supports_foveation = NULL;
static vp_fn_get_size_per_view_t s_cp_get_size_per_view = NULL;
static vp_fn_set_size_per_view_t s_cp_set_size_per_view = NULL;
static vp_fn_set_size_per_view_t s_cp_set_screen_size_per_view = NULL;
static vp_fn_set_float2_prop_t s_cp_set_foveation_ppd_range = NULL;
static vp_fn_set_float_prop_t s_cp_set_foveation_max_ppd_no_et = NULL;
static vp_fn_set_bool_prop_t s_cp_cfg_set_foveation_enabled = NULL;
static vp_fn_set_bool_prop_t s_cp_cfg_set_foveation_late_update = NULL;
static vp_fn_set_bool_prop_t s_cp_cfg_set_flipped_rrm = NULL;
static vp_fn_get_layout_private_t s_cp_cfg_get_layout_private = NULL;
static vp_fn_set_layout_private_t s_cp_cfg_set_layout_private = NULL;

static vp_fn_seqlock_write_start_t s_seqlock_write_start = NULL;
static vp_fn_seqlock_write_end_t s_seqlock_write_end = NULL;
static vp_fn_transition_config_to_ready_t s_orig_transition_ready = NULL;
static vp_fn_v201_composite_t s_orig_v201_composite = NULL;
static vp_fn_process_channels_messages_t s_process_channels_messages = NULL;
static vp_fn_fill_descriptor_dest_t s_fill_descriptor_dest = NULL;
static vp_fn_fill_descriptor_layers_t s_fill_descriptor_layers = NULL;
static vp_fn_emit_wbstat_t s_emit_wbstat = NULL;
static vp_fn_monocular_encode_commit_t s_monocular_encode_commit = NULL;
static vp_fn_metal_end_capture_scope_t s_metal_end_capture_scope = NULL;
static vp_fn_v201_submit_surface_t s_v201_submit_surface = NULL;
static vp_fn_display_tap_composite_t s_display_tap_composite = NULL;

static SEL s_sel_beginScope = NULL;
static SEL s_sel_textureType = NULL;
static SEL s_sel_pixelFormat = NULL;
static SEL s_sel_arrayLength = NULL;
static SEL s_sel_width = NULL;
static SEL s_sel_height = NULL;
static SEL s_sel_newTextureView = NULL;
static SEL s_sel_device = NULL;
static SEL s_sel_newBufferWithLength = NULL;
static SEL s_sel_contents = NULL;
static SEL s_sel_commandBuffer = NULL;
static SEL s_sel_blitCommandEncoder = NULL;
static SEL s_sel_copyFromBufferToTexture = NULL;
static SEL s_sel_endEncoding = NULL;
static SEL s_sel_commit = NULL;
static SEL s_sel_waitUntilCompleted = NULL;

typedef struct {
    uintptr_t x;
    uintptr_t y;
    uintptr_t z;
} vp_mtl_origin_t;

typedef struct {
    uintptr_t width;
    uintptr_t height;
    uintptr_t depth;
} vp_mtl_size_t;

/* IOSurface entry points resolved dynamically via dlsym in wakeboardd so
 * libvphonevisionosxr.dylib links ONLY libSystem and libobjc for LinkGuard. */
typedef kern_return_t (*vp_fn_iosurface_lock_t)(void *surface, uint32_t options, uint32_t *seed);
typedef kern_return_t (*vp_fn_iosurface_unlock_t)(void *surface, uint32_t options, uint32_t *seed);
typedef void *(*vp_fn_iosurface_base_addr_t)(void *surface);
typedef size_t (*vp_fn_iosurface_dim_t)(void *surface);
typedef uint32_t (*vp_fn_iosurface_pixfmt_t)(void *surface);

static vp_fn_iosurface_lock_t s_iosurface_lock = NULL;
static vp_fn_iosurface_unlock_t s_iosurface_unlock = NULL;
static vp_fn_iosurface_base_addr_t s_iosurface_base_addr = NULL;
static vp_fn_iosurface_dim_t s_iosurface_width = NULL;
static vp_fn_iosurface_dim_t s_iosurface_height = NULL;
static vp_fn_iosurface_dim_t s_iosurface_bytes_per_row = NULL;
static vp_fn_iosurface_pixfmt_t s_iosurface_pixel_format = NULL;

/* Inspects the active stereo CompositorServices layer descriptor (from
 * _rt_hmd_fill_descriptor_layer at desc + 0x1610 + idx * 0x4a0):
 *   - layer + 0x50 (uint64_t): TargetVsyncId
 *   - layer + 0x68 (uint64_t): Frame (monotonic client drawable number)
 *   - layer + 0x90 (simd_float4x4): RTPose.DeviceToWorld (from cp_drawable_set_device_anchor)
 *   - layer + 0x150 (int32_t): RTPose.InitializationID (>= 0 when valid)
 *   - layer + 0x158 (uint64_t): RTPose.SessionID
 *   - layer + 0x179 (uint8_t): RTPose.Type (1..3 when ar_device_anchor_t is set, 0 when unset)
 *   - layer + 0x1a1 (uint8_t): IsHeadlocked
 * Note: layer + 0x250 is cp_view_get_transform (eye-to-device local offset), which is
 * identity in device space and must NEVER be mistaken for a world pose. */
typedef struct {
    size_t layer_idx;
    uint64_t frame_num;
    uint64_t target_vsync_id;
    double presentation_time_s;
    bool has_device_anchor;
    int32_t anchor_init_id;
    uint64_t anchor_session_id;
    float anchor_world_q[4];
    float anchor_world_p[3];
} vp_stereo_drawable_info_t;

static double vp_mach_ticks_to_seconds(uint64_t ticks) {
    if (ticks == 0ull) {
        return 0.0;
    }
    static mach_timebase_info_data_t s_tb = { 0u, 0u };
    if (s_tb.denom == 0u) {
        (void)mach_timebase_info(&s_tb);
    }
    if (s_tb.denom == 0u) {
        return 0.0;
    }
    uint64_t q = ticks / (uint64_t)s_tb.denom;
    uint64_t r = ticks % (uint64_t)s_tb.denom;
    double ns = (double)(q * (uint64_t)s_tb.numer) +
                ((double)(r * (uint64_t)s_tb.numer) / (double)s_tb.denom);
    return ns * 1e-9;
}

static bool vp_extract_stereo_layer_drawable(const uint8_t *desc,
                                             size_t idx,
                                             vp_stereo_drawable_info_t *out_info) {
    if (!desc || !out_info || idx >= 5u) {
        return false;
    }
    bool active = (desc[0x80u + idx] != 0u) || (idx == 0u && desc[0x85u] != 0u);
    if (!active) {
        return false;
    }
    const uint8_t *layer = desc + 0x1610u + idx * 0x4a0u;
    uint32_t vc = *(const uint32_t *)(layer + 0x1b8u);
    if (vc != 2u) {
        return false;
    }
    id eye0_tex = *(const id *)(layer + 0x1c0u);
    if (!eye0_tex) {
        return false;
    }
    memset(out_info, 0, sizeof(*out_info));
    out_info->layer_idx = idx;
    out_info->target_vsync_id = *(const uint64_t *)(layer + 0x50u);
    out_info->presentation_time_s = vp_mach_ticks_to_seconds(*(const uint64_t *)(layer + 0x58u));
    out_info->frame_num = *(const uint64_t *)(layer + 0x68u);

    uint8_t pose_type = layer[0x179u];
    int32_t init_id = *(const int32_t *)(layer + 0x150u);
    uint8_t is_headlocked = layer[0x1a1u];
    if (pose_type >= 1u && pose_type <= 3u && init_id >= 0 && is_headlocked == 0u) {
        simd_float4x4 dev_to_world;
        memcpy(&dev_to_world, layer + 0x90u, sizeof(dev_to_world));
        const float c0[3] = { dev_to_world.columns[0][0], dev_to_world.columns[0][1], dev_to_world.columns[0][2] };
        const float c1[3] = { dev_to_world.columns[1][0], dev_to_world.columns[1][1], dev_to_world.columns[1][2] };
        const float c2[3] = { dev_to_world.columns[2][0], dev_to_world.columns[2][1], dev_to_world.columns[2][2] };
        if (vphone_openxr_quat_from_mat3_cols(c0, c1, c2, out_info->anchor_world_q)) {
            out_info->has_device_anchor = true;
            for (int k = 0; k < 3; k++) out_info->anchor_world_p[k] = dev_to_world.columns[3][k];
            out_info->anchor_init_id = init_id;
            out_info->anchor_session_id = *(const uint64_t *)(layer + 0x158u);
        }
    }
    return true;
}

static bool vp_inspect_composited_stereo_drawable(const uint8_t *desc,
                                                  vp_stereo_drawable_info_t *out_info) {
    if (!desc || !out_info) {
        return false;
    }
    /* Tier 1: Prefer full-immersive CompositorServices stereo layers (1, 0, ...) ONLY when
     * they explicitly submit an ar_device_anchor_t (has_device_anchor == true).
     * RealityEnvironment occupies layer 0 WITHOUT ar_device_anchor_t and stops advancing
     * Frame once its skybox settles after boot; letting a non-anchored layer 0 outrank
     * SurfBoard's shared-simulation layer 4 freezes the stamped LSR pose on layer 0's stale
     * frame while SurfBoard continues rendering live head-tracked UI at 60 Hz on layer 4. */
    static const size_t k_anchored_priority[5] = { 1u, 0u, 4u, 2u, 3u };
    for (size_t k = 0; k < 5u; k++) {
        vp_stereo_drawable_info_t cand;
        if (vp_extract_stereo_layer_drawable(desc, k_anchored_priority[k], &cand) &&
            cand.has_device_anchor) {
            *out_info = cand;
            return true;
        }
    }

    /* Tier 2: No layer submitted an explicit ar_device_anchor_t -> always prioritize
     * SurfBoard's shared-simulation layer (4), which is the layer driven by backboardd's
     * RSSimulatedHeadset and recorded in vphone-openxr-latched.shm's at_time_ring. */
    static const size_t k_sim_priority[5] = { 4u, 1u, 0u, 2u, 3u };
    for (size_t k = 0; k < 5u; k++) {
        if (vp_extract_stereo_layer_drawable(desc, k_sim_priority[k], out_info)) {
            return true;
        }
    }
    return false;
}

#define VP_VSYNC_POSE_HISTORY_CAP 128u
typedef struct {
    uint64_t vsync_id;
    uint64_t host_ts_ns;
    uint32_t recenter_serial;
    float head_quat[4];
} vp_vsync_pose_sample_t;

static vp_vsync_pose_sample_t s_vsync_pose_ring[VP_VSYNC_POSE_HISTORY_CAP];
static size_t s_vsync_pose_count = 0u;
static size_t s_vsync_pose_head = 0u;

static float s_guest_from_world_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
static bool s_world_offset_calibrated = false;
static bool s_have_prev_pose_sample = false;
static uint32_t s_prev_pose_serial = 0u;
static int32_t s_prev_anchor_init_id = -1;
static uint64_t s_prev_anchor_session_id = 0ull;
static uint64_t s_prev_cal_frame_num = UINT64_MAX;
static uint32_t s_still_pose_frames = 0u;
static float s_prev_shm_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
static float s_prev_layer_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };

static bool s_have_cached_drawable_stamp = false;
static size_t s_cached_drawable_layer = 0u;
static uint64_t s_cached_drawable_frame = 0ull;
static vphone_openxr_frame_stamp_t s_cached_drawable_stamp;
/* The pose each layer's newest frame was drawn for, kept for as long as that frame is shown: two layers advance on their own. */
typedef struct {
    bool valid;
    uint64_t frame;
    vphone_openxr_frame_stamp_t stamp;
} vp_layer_stamp_t;
static vp_layer_stamp_t s_layer_stamps[5];


#define VP_STAMP_MTL_RING_SLOTS 16u
static id s_stamp_mtl_device = nil;
static id s_stamp_mtl_buffer = nil;
static uint32_t s_stamp_mtl_ring_idx = 0u;

#ifdef VP_VISIONOS_XR_TESTING
static void vp_reset_pose_stamp_calibration_for_tests(void) {
    s_guest_from_world_q[0] = 0.0f;
    s_guest_from_world_q[1] = 0.0f;
    s_guest_from_world_q[2] = 0.0f;
    s_guest_from_world_q[3] = 1.0f;
    s_world_offset_calibrated = false;
    s_have_prev_pose_sample = false;
    s_prev_pose_serial = 0u;
    s_prev_anchor_init_id = -1;
    s_prev_anchor_session_id = 0ull;
    s_prev_cal_frame_num = UINT64_MAX;
    s_still_pose_frames = 0u;
    s_vsync_pose_count = 0u;
    s_vsync_pose_head = 0u;
    s_have_cached_drawable_stamp = false;
    s_cached_drawable_layer = 0u;
    s_cached_drawable_frame = 0ull;
    memset(&s_cached_drawable_stamp, 0, sizeof(s_cached_drawable_stamp));
    memset(s_layer_stamps, 0, sizeof(s_layer_stamps));
    if (s_stamp_mtl_buffer) {
        objc_release(s_stamp_mtl_buffer);
        s_stamp_mtl_buffer = nil;
    }
    s_stamp_mtl_device = nil;
    s_stamp_mtl_ring_idx = 0u;
}
#endif

static bool vp_read_latest_live_pose(uint64_t *out_ts_ns,
                                     uint32_t *out_serial,
                                     float out_hq[4]) {
    const vphone_openxr_shm_t *shm = vp_xr_get_shm();
    vphone_openxr_pose_packet_t pkt;
    const uint32_t need = VPHONE_OPENXR_FLAG_SESSION_ACTIVE | VPHONE_OPENXR_FLAG_POSE_VALID;
    if (shm && vphone_openxr_shm_read(shm, &pkt) && (pkt.flags & need) == need &&
        vphone_openxr_quat_normalize(pkt.head_quat, out_hq)) {
        *out_ts_ns = pkt.host_timestamp_ns;
        *out_serial = pkt.recenter_serial;
        return true;
    }
    const vphone_openxr_latched_shm_t *latched = vp_xr_get_latched_shm_ro();
    if (latched && vphone_openxr_latched_read(latched, out_ts_ns, out_serial, out_hq)) {
        return true;
    }
    return false;
}

static void vp_record_vsync_pose_sample(uint64_t vsync_id) {
    if (vsync_id == 0ull) {
        return;
    }
    uint64_t ts_ns = 0ull;
    uint32_t serial = 0u;
    float hq[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    if (!vp_read_latest_live_pose(&ts_ns, &serial, hq)) {
        return;
    }
    if (s_vsync_pose_count > 0u) {
        size_t last_idx = (s_vsync_pose_head + VP_VSYNC_POSE_HISTORY_CAP - 1u) % VP_VSYNC_POSE_HISTORY_CAP;
        if (s_vsync_pose_ring[last_idx].vsync_id == vsync_id) {
            s_vsync_pose_ring[last_idx].host_ts_ns = ts_ns;
            s_vsync_pose_ring[last_idx].recenter_serial = serial;
            memcpy(s_vsync_pose_ring[last_idx].head_quat, hq, 16);
            return;
        }
    }
    vp_vsync_pose_sample_t *slot = &s_vsync_pose_ring[s_vsync_pose_head];
    slot->vsync_id = vsync_id;
    slot->host_ts_ns = ts_ns;
    slot->recenter_serial = serial;
    memcpy(slot->head_quat, hq, 16);
    s_vsync_pose_head = (s_vsync_pose_head + 1u) % VP_VSYNC_POSE_HISTORY_CAP;
    if (s_vsync_pose_count < VP_VSYNC_POSE_HISTORY_CAP) {
        s_vsync_pose_count++;
    }
}

static bool vp_lookup_vsync_pose_sample(uint64_t max_vsync_id,
                                        uint64_t *out_ts_ns,
                                        uint32_t *out_serial,
                                        float out_hq[4]) {
    if (s_vsync_pose_count == 0u || max_vsync_id == 0ull) {
        return false;
    }
    const vp_vsync_pose_sample_t *best_le = NULL;
    const vp_vsync_pose_sample_t *oldest = NULL;
    for (size_t i = 0u; i < s_vsync_pose_count; i++) {
        size_t idx = (s_vsync_pose_head + VP_VSYNC_POSE_HISTORY_CAP - s_vsync_pose_count + i) % VP_VSYNC_POSE_HISTORY_CAP;
        const vp_vsync_pose_sample_t *cand = &s_vsync_pose_ring[idx];
        if (!oldest || cand->vsync_id < oldest->vsync_id) {
            oldest = cand;
        }
        if (cand->vsync_id <= max_vsync_id) {
            if (!best_le || cand->vsync_id >= best_le->vsync_id) {
                best_le = cand;
            }
        }
    }
    const vp_vsync_pose_sample_t *chosen = best_le ? best_le : oldest;
    if (!chosen) {
        return false;
    }
    *out_ts_ns = chosen->host_ts_ns;
    *out_serial = chosen->recenter_serial;
    memcpy(out_hq, chosen->head_quat, 16);
    return true;
}

/* Counts the drawables whose time no pose in the ring has. Such a layer is taken for drawn at a guessed pose and swims with the head. One line in
 * ten seconds, and none while all are found; vp_xr_log would fall silent after the first minutes. */
static void vp_pose_misses(const vphone_openxr_latched_shm_t *latched, size_t layer, double when, bool found) {
    static struct {uint32_t all, missed; double nearest, behind;} s_layers[8];
    static double s_told;
    if (layer >= 8u) return;
    s_layers[layer].all++;
    if (!found) {
        double nearest = 1e9, newest = 0;
        for (size_t i = 0u; i < VPHONE_OPENXR_LATCHED_RING_SLOTS; i++) {
            const double at = latched->ring[i].at_time_s;
            if (fabs(at - when) < fabs(nearest)) nearest = at - when;
            if (at > newest) newest = at;
        }
        s_layers[layer].missed++;
        s_layers[layer].nearest = nearest;
        s_layers[layer].behind = newest - when;
    }
    if (when - s_told < 10 && when > s_told) return;
    s_told = when;
    for (size_t i = 0u; i < 8u; i++) {
        if (s_layers[i].missed) {
            vp_xr_tell("pose: layer %zu, %u of %u pictures without one; the last was %.2f ms from the nearest, %.1f behind the newest", i,
                         s_layers[i].missed, s_layers[i].all, s_layers[i].nearest * 1e3, s_layers[i].behind * 1e3);
        }
    }
    memset(s_layers, 0, sizeof s_layers);
}

/* A picture for a time that visionOS never asked a pose for was drawn with the last one it had asked for: the nearest earlier one. */
static double vp_latched_before(const vphone_openxr_latched_shm_t *latched, double when) {
    double best = 0;
    for (size_t i = 0u; i < VPHONE_OPENXR_LATCHED_RING_SLOTS; i++) {
        const double at = latched->ring[i].at_time_s;
        if ((latched->ring[i].flags & VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE) && at < when && at > best) best = at;
    }
    return when - best < 0.06 ? best : 0;
}
static bool vp_own_anchors(void);
/* only: this layer's pose, or NULL for the layer that vp_inspect_composited_stereo_drawable picks. */
static bool vp_resolve_rendered_pose_stamp(const uint8_t *desc,
                                           const vp_stereo_drawable_info_t *only,
                                           vphone_openxr_frame_stamp_t *out_stamp,
                                           int *out_pose_mode) {
    if (!out_stamp) {
        return false;
    }
    uint64_t live_ts_ns = 0ull;
    uint32_t serial = 0u;
    float live_hq[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    bool have_live = vp_read_latest_live_pose(&live_ts_ns, &serial, live_hq);

    vp_stereo_drawable_info_t info;
    bool have_drawable = true;
    if (only) {
        info = *only;
    } else {
        have_drawable = vp_inspect_composited_stereo_drawable(desc, &info);
    }

    /* Mode 2: Explicit RTPose.DeviceToWorld from cp_drawable_set_device_anchor */
    if (have_drawable && info.has_device_anchor) {
        static bool s_logged_first_anchor_pose = false;
        static int s_calib_logs = 0;
        const float *layer_q = info.anchor_world_q;
        /* On the puck the anchors come from our own arkitd, in the space of the head's pose: there is nothing to calibrate, and a head that turns
         * slowly would pass for a still one. */
        if (have_live && !vp_own_anchors()) {
            if (!s_logged_first_anchor_pose) {
                s_logged_first_anchor_pose = true;
                vp_xr_log("extracted stereo drawable DeviceToWorld pose (layer=%zu frame=%llu): q_layer=(%.4f,%.4f,%.4f,%.4f) q_shm=(%.4f,%.4f,%.4f,%.4f)",
                          info.layer_idx,
                          (unsigned long long)info.frame_num,
                          layer_q[0], layer_q[1], layer_q[2], layer_q[3],
                          live_hq[0], live_hq[1], live_hq[2], live_hq[3]);
            }
            if (!s_have_prev_pose_sample ||
                serial != s_prev_pose_serial ||
                info.anchor_init_id != s_prev_anchor_init_id ||
                info.anchor_session_id != s_prev_anchor_session_id) {
                s_have_prev_pose_sample = true;
                s_prev_pose_serial = serial;
                s_prev_anchor_init_id = info.anchor_init_id;
                s_prev_anchor_session_id = info.anchor_session_id;
                s_prev_cal_frame_num = info.frame_num;
                s_still_pose_frames = 0u;
                memcpy(s_prev_shm_q, live_hq, 16);
                memcpy(s_prev_layer_q, layer_q, 16);
            } else if (info.frame_num != s_prev_cal_frame_num) {
                /* Only count distinct rendered client frames so a frozen drawable never miscalibrates. */
                if (vphone_openxr_quat_abs_dot(live_hq, s_prev_shm_q) > 0.999995f &&
                    vphone_openxr_quat_abs_dot(layer_q, s_prev_layer_q) > 0.999995f) {
                    if (s_still_pose_frames < 1000u) {
                        s_still_pose_frames++;
                    }
                    if (s_still_pose_frames >= 12u) {
                        float inv_layer[4];
                        float raw_off[4];
                        float cand_off[4];
                        vphone_openxr_quat_conj(layer_q, inv_layer);
                        vphone_openxr_quat_mul(live_hq, inv_layer, raw_off);
                        if (vphone_openxr_quat_normalize(raw_off, cand_off)) {
                            if (!s_world_offset_calibrated ||
                                vphone_openxr_quat_abs_dot(cand_off, s_guest_from_world_q) < 0.99995f) {
                                memcpy(s_guest_from_world_q, cand_off, 16);
                                s_world_offset_calibrated = true;
                                if (s_calib_logs < 6) {
                                    s_calib_logs++;
                                    vp_xr_log("calibrated world->guest pose frame (layer=%zu): offset=(%.4f,%.4f,%.4f,%.4f)",
                                              info.layer_idx,
                                              cand_off[0], cand_off[1], cand_off[2], cand_off[3]);
                                }
                            }
                        }
                    }
                } else {
                    s_still_pose_frames = 0u;
                }
                s_prev_cal_frame_num = info.frame_num;
                memcpy(s_prev_shm_q, live_hq, 16);
                memcpy(s_prev_layer_q, layer_q, 16);
            }
        }

        float mapped_raw[4];
        float mapped_q[4];
        vphone_openxr_quat_mul(s_guest_from_world_q, layer_q, mapped_raw);
        if (!vphone_openxr_quat_normalize(mapped_raw, mapped_q)) {
            memcpy(mapped_q, layer_q, 16);
        }
        vphone_openxr_frame_stamp_encode(out_stamp, 0ull, serial, mapped_q);
        s_cached_drawable_stamp = *out_stamp;
        s_cached_drawable_layer = info.layer_idx;
        s_cached_drawable_frame = info.frame_num;
        s_have_cached_drawable_stamp = true;
        if (out_pose_mode) {
            *out_pose_mode = 2;
        }
        return true;
    }

    /* Mode 1: Active stereo simulation drawable without ar_device_anchor_t (e.g. SurfBoard layer 4).
     * Lock the stamp to the exact (layer_idx, Frame) drawable serial so re-composited stale frames
     * NEVER drift toward newer backboardd poses during hitches. For new drawables, match the exact
     * presentation_time_s (CFTimeInterval at layer + 0x60) that RealitySimulation passed as atTime:
     * to -[RSSimulatedHeadset getPose:atTime:updateInternalState:YES] when latching the camera pose
     * (even after multi-frame drops or shader-compile hitches), falling back to (TargetVsyncId - 1)
     * in wakeboardd's vsync pose ring only if no at_time ring match exists. */
    if (have_drawable && info.frame_num != 0ull) {
        vp_layer_stamp_t *remembered = &s_layer_stamps[info.layer_idx];
        if (remembered->valid && remembered->frame == info.frame_num) {
            *out_stamp = remembered->stamp;
            if (out_pose_mode) {
                *out_pose_mode = 1;
            }
            return true;
        }

        /* The pose's time goes into the stamp: the kernel finds the head's place then by it (0: not known), for the glasses to
         * correct the way since. */
        uint64_t sampled_ts = 0ull;
        uint32_t sampled_serial = serial;
        float sampled_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
        bool got_sample = false;
        bool got_at_time_ring = false;
        const vphone_openxr_latched_shm_t *latched = vp_xr_get_latched_shm_ro();
        if (latched && isfinite(info.presentation_time_s) && info.presentation_time_s > 0.0) {
            if (vphone_openxr_latched_ring_lookup(
                    latched, info.presentation_time_s, &sampled_ts, &sampled_serial, sampled_q)) {
                got_sample = true;
                got_at_time_ring = true;
            }
        }
        if (latched) vp_pose_misses(latched, info.layer_idx, info.presentation_time_s, got_at_time_ring);
        if (latched && !got_sample && isfinite(info.presentation_time_s) && info.presentation_time_s > 0.0) {
            got_sample = vphone_openxr_latched_ring_lookup(latched, vp_latched_before(latched, info.presentation_time_s), &sampled_ts, &sampled_serial, sampled_q);
        }
        if (!got_sample && info.target_vsync_id > 0ull) {
            uint64_t query_vsync = (info.target_vsync_id > 1ull) ? (info.target_vsync_id - 1ull) : info.target_vsync_id;
            got_sample = vp_lookup_vsync_pose_sample(query_vsync, &sampled_ts, &sampled_serial, sampled_q);
        }
        if (!got_sample) {
            if (latched && vphone_openxr_latched_read(latched, &sampled_ts, &sampled_serial, sampled_q)) {
                got_sample = true;
            } else if (have_live) {
                sampled_ts = live_ts_ns;
                sampled_serial = serial;
                memcpy(sampled_q, live_hq, 16);
                got_sample = true;
            }
        }
        if (got_sample) {
            uint64_t cur_vsync = desc ? *(const uint64_t *)(desc + 0x08u) : 0ull;
            static bool s_logged_first_at_time_lock = false;
            static bool s_logged_first_vsync_lock = false;
            static int s_logged_dropped_ring_locks = 0;
            static uint32_t s_window_total = 0u;
            static uint32_t s_window_at_time_hits = 0u;
            static bool s_logged_first_window = false;
            s_window_total++;
            if (got_at_time_ring) {
                s_window_at_time_hits++;
            }
            if (s_window_total >= 600u) {
                if (!s_logged_first_window || s_window_at_time_hits < s_window_total) {
                    s_logged_first_window = true;
                    vp_xr_log("Mode 1 stereo pose lock summary: at_time_ring=%u/%u (%.1f%%)",
                              s_window_at_time_hits,
                              s_window_total,
                              (double)s_window_at_time_hits * 100.0 / (double)s_window_total);
                }
                s_window_total = 0u;
                s_window_at_time_hits = 0u;
            }
            if (got_at_time_ring && !s_logged_first_at_time_lock) {
                s_logged_first_at_time_lock = true;
                vp_xr_log("locked stereo drawable pose via at_time_ring (layer=%zu frame=%llu presentation_t=%.6f target_vsync=%llu cur_vsync=%llu q=(%.4f,%.4f,%.4f,%.4f))",
                          info.layer_idx,
                          (unsigned long long)info.frame_num,
                          info.presentation_time_s,
                          (unsigned long long)info.target_vsync_id,
                          (unsigned long long)cur_vsync,
                          sampled_q[0], sampled_q[1], sampled_q[2], sampled_q[3]);
            } else if (!got_at_time_ring && !s_logged_first_vsync_lock) {
                s_logged_first_vsync_lock = true;
                vp_xr_log("locked stereo drawable pose via TargetVsyncId (layer=%zu frame=%llu presentation_t=%.6f target_vsync=%llu cur_vsync=%llu q=(%.4f,%.4f,%.4f,%.4f))",
                          info.layer_idx,
                          (unsigned long long)info.frame_num,
                          info.presentation_time_s,
                          (unsigned long long)info.target_vsync_id,
                          (unsigned long long)cur_vsync,
                          sampled_q[0], sampled_q[1], sampled_q[2], sampled_q[3]);
            } else if (got_at_time_ring &&
                       s_logged_dropped_ring_locks < 4 &&
                       info.target_vsync_id > 0ull &&
                       cur_vsync > info.target_vsync_id) {
                s_logged_dropped_ring_locks++;
                vp_xr_log("matched dropped-frame drawable pose via at_time_ring (layer=%zu frame=%llu dropped=%llu presentation_t=%.6f q=(%.4f,%.4f,%.4f,%.4f))",
                          info.layer_idx,
                          (unsigned long long)info.frame_num,
                          (unsigned long long)(cur_vsync - info.target_vsync_id),
                          info.presentation_time_s,
                          sampled_q[0], sampled_q[1], sampled_q[2], sampled_q[3]);
            }
            vphone_openxr_frame_stamp_encode(out_stamp, sampled_ts, sampled_serial, sampled_q);
            remembered->stamp = *out_stamp;
            remembered->frame = info.frame_num;
            remembered->valid = true;
            if (out_pose_mode) {
                *out_pose_mode = 1;
            }
            return true;
        }
    }

    if (!have_live) {
        return false;
    }
    uint64_t latched_ts = live_ts_ns;
    uint32_t latched_serial = serial;
    float latched_q[4];
    const vphone_openxr_latched_shm_t *latched = vp_xr_get_latched_shm_ro();
    if (!latched || !vphone_openxr_latched_read(latched, &latched_ts, &latched_serial, latched_q)) {
        memcpy(latched_q, live_hq, 16);
    }
    vphone_openxr_frame_stamp_encode(out_stamp, latched_ts, latched_serial, latched_q);
    if (out_pose_mode) {
        *out_pose_mode = 0;
    }
    return true;
}

static bool vp_stamp_texture_via_metal_blit(void *metal_ctx,
                                            id dst_tex,
                                            const vphone_openxr_frame_stamp_t *stamp,
                                            id given) {     /* a command buffer to put it into, which the caller commits */
    if (!metal_ctx || !dst_tex || !stamp ||
        !s_sel_width || !s_sel_height || !s_sel_device || !s_sel_newBufferWithLength ||
        !s_sel_contents || !s_sel_commandBuffer || !s_sel_blitCommandEncoder ||
        !s_sel_copyFromBufferToTexture || !s_sel_endEncoding || !s_sel_commit ||
        !s_sel_waitUntilCompleted) {
        return false;
    }
    id cmd_queue = *(id *)((uint8_t *)metal_ctx + 0x18u);
    if (!cmd_queue) {
        return false;
    }
    uintptr_t tex_w = ((uintptr_t (*)(id, SEL))objc_msgSend)(dst_tex, s_sel_width);
    uintptr_t tex_h = ((uintptr_t (*)(id, SEL))objc_msgSend)(dst_tex, s_sel_height);
    if (tex_w < VPHONE_OPENXR_FRAME_STAMP_BARCODE_MIN_WIDTH || tex_h < 1u) {
        return false;
    }

    bool ok = false;
    void *arp = objc_autoreleasePoolPush();
    id dev = ((id (*)(id, SEL))objc_msgSend)(dst_tex, s_sel_device);
    if (dev) {
        if (!s_stamp_mtl_buffer || s_stamp_mtl_device != dev) {
            if (s_stamp_mtl_buffer) {
                objc_release(s_stamp_mtl_buffer);
                s_stamp_mtl_buffer = nil;
            }
            /* options = 0 (MTLResourceStorageModeShared), 16-slot ring buffer for the
             * 1,280-byte pose barcode blit. */
            s_stamp_mtl_buffer = ((id (*)(id, SEL, uintptr_t, uintptr_t))objc_msgSend)(
                dev,
                s_sel_newBufferWithLength,
                (uintptr_t)(VP_STAMP_MTL_RING_SLOTS * VPHONE_OPENXR_FRAME_STAMP_BARCODE_BYTES),
                (uintptr_t)0u);
            s_stamp_mtl_device = s_stamp_mtl_buffer ? dev : nil;
            s_stamp_mtl_ring_idx = 0u;
        }
        if (s_stamp_mtl_buffer) {
            uint8_t *buf_ptr = (uint8_t *)((void *(*)(id, SEL))objc_msgSend)(s_stamp_mtl_buffer, s_sel_contents);
            if (buf_ptr) {
                uintptr_t slot_off = (uintptr_t)((s_stamp_mtl_ring_idx++) & (VP_STAMP_MTL_RING_SLOTS - 1u)) *
                                     (uintptr_t)VPHONE_OPENXR_FRAME_STAMP_BARCODE_BYTES;
                vphone_openxr_frame_stamp_encode_barcode_bgra(stamp, buf_ptr + slot_off);
                id cb = given ? given : ((id (*)(id, SEL))objc_msgSend)(cmd_queue, s_sel_commandBuffer);
                if (cb) {
                    id blit = ((id (*)(id, SEL))objc_msgSend)(cb, s_sel_blitCommandEncoder);
                    if (blit) {
                        vp_mtl_size_t src_size = { VPHONE_OPENXR_FRAME_STAMP_BARCODE_PIXELS, 1u, 1u };
                        vp_mtl_origin_t dst_origin = { 0u, 0u, 0u };
                        ((void (*)(id, SEL, id, uintptr_t, uintptr_t, uintptr_t, vp_mtl_size_t, id, uintptr_t, uintptr_t, vp_mtl_origin_t))objc_msgSend)(
                            blit,
                            s_sel_copyFromBufferToTexture,
                            s_stamp_mtl_buffer,
                            slot_off,
                            (uintptr_t)VPHONE_OPENXR_FRAME_STAMP_BARCODE_BYTES,
                            (uintptr_t)VPHONE_OPENXR_FRAME_STAMP_BARCODE_BYTES,
                            src_size,
                            dst_tex,
                            (uintptr_t)0u,
                            (uintptr_t)0u,
                            dst_origin);
                        ((void (*)(id, SEL))objc_msgSend)(blit, s_sel_endEncoding);
                        if (!given) ((void (*)(id, SEL))objc_msgSend)(cb, s_sel_commit);
                        /* _rt_monocular_composite_encode_and_commit already waited for the
                         * main stereo render pass to complete, and _rt_v201_display_submit_surface
                         * notifies host Virtualization.framework immediately without waiting on
                         * later Metal command buffers. Wait for this tiny 1,280-byte blit (~0.15 ms
                         * on the idle queue, still avoiding the 18.4 MB CPU IOSurfaceLock stall) so
                         * 100% of host FrameUpdate deliveries carry the stamped rendered pose. */
                        if (!given) ((void (*)(id, SEL))objc_msgSend)(cb, s_sel_waitUntilCompleted);
                        ok = true;
                    }
                }
            }
        }
    }
    objc_autoreleasePoolPop(arp);
    return ok;
}

static void vp_write_stamp_to_iosurface_cpu(void *iosurface,
                                            const vphone_openxr_frame_stamp_t *stamp) {
    if (!iosurface || !stamp || !s_iosurface_lock || !s_iosurface_unlock || !s_iosurface_base_addr ||
        !s_iosurface_width || !s_iosurface_height || !s_iosurface_bytes_per_row || !s_iosurface_pixel_format) {
        return;
    }
    /* 'BGRA' == 0x42475241 */
    if (s_iosurface_pixel_format(iosurface) != 0x42475241u) {
        return;
    }
    size_t width = s_iosurface_width(iosurface);
    size_t height = s_iosurface_height(iosurface);
    size_t stride = s_iosurface_bytes_per_row(iosurface);
    if (width < VPHONE_OPENXR_FRAME_STAMP_BARCODE_MIN_WIDTH || height < 1u || stride < width * 4u) {
        return;
    }
    if (s_iosurface_lock(iosurface, 0u, NULL) == KERN_SUCCESS) {
        uint8_t *base = (uint8_t *)s_iosurface_base_addr(iosurface);
        if (base) {
            vphone_openxr_frame_stamp_encode_barcode_bgra(stamp, base);
        }
        (void)s_iosurface_unlock(iosurface, 0u, NULL);
    }
}

static float s_cur_left_tangents[4] = VPHONE_OPENXR_DEFAULT_LEFT_TANGENTS;
static float s_cur_right_tangents[4] = VPHONE_OPENXR_DEFAULT_RIGHT_TANGENTS;
#include "AxrpuckLayerTurn.h"
#include "AxrpuckFrames.h"

static void vp_stamp_rendered_pose(const uint8_t *desc,
                                   void *metal_ctx,
                                   id dst_tex,
                                   void *iosurface,
                                   const vphone_openxr_frame_stamp_t *aligned) {
    vphone_openxr_frame_stamp_t stamp;
    int pose_mode = 0;
    if (aligned) {
        stamp = *aligned;
        pose_mode = 1;
    } else if (!vp_resolve_rendered_pose_stamp(desc, NULL, &stamp, &pose_mode)) {
        return;
    }
    /* Stamp the 320-pixel pose barcode via Metal blit on wakeboardd's serial
     * compositor command queue right after the completed stereo render pass,
     * waiting only on the 1,280-byte blit while skipping CPU IOSurfaceLock
     * (locking an active paravirt IOSurface on CPU forces a full 18.4 MB
     * guest-to-host dirty-page flush stall every frame). */
    bool gpu_ok = vp_stamp_texture_via_metal_blit(metal_ctx, dst_tex, &stamp, nil);
    if (!gpu_ok) {
        vp_write_stamp_to_iosurface_cpu(iosurface, &stamp);
    }

    static int s_logged_max_mode = -1;
    if (gpu_ok && pose_mode > s_logged_max_mode) {
        s_logged_max_mode = pose_mode;
        vp_xr_log("stamped rendered pose via Metal GPU blit (pose_mode=%d)", pose_mode);
    }
}

static float s_cur_ipd_m = VPHONE_OPENXR_DEFAULT_IPD_M;
static bool s_calib_published_once = false;

#define VP_V201_VTABLE_SLOTS 47u
static void *s_custom_v201_vtable[VP_V201_VTABLE_SLOTS];
static uintptr_t s_addr_orig_vtable = 0;
static uintptr_t s_addr_gp_hmd = 0;
static atomic_bool s_heap_vtable_installed = false;
static atomic_bool s_heap_vtable_aborted = false;
static pthread_mutex_t s_heap_vtable_lock = PTHREAD_MUTEX_INITIALIZER;

static bool vp_decode_vrr_fastpath_globals(const uint32_t *insns,
                                           uintptr_t fn_pc,
                                           uintptr_t *out_once_addr,
                                           uintptr_t *out_val_addr) {
    if (!insns || !out_once_addr || !out_val_addr) {
        return false;
    }
    /* Match _device_supports_variable_rate_rasterization fast path:
     *   0: adrp x8, page1
     *   1: ldr  x8, [x8, #once_off]
     *   2: cmn  x8, #0x1
     *   3: b.ne slowpath
     *   4: adrp x8, page2
     *   5: ldrb w0, [x8, #val_off]
     *   6: ret
     */
    if ((insns[0] & 0x9f00001fu) != 0x90000008u ||
        (insns[1] & 0xffc003ffu) != 0xf9400108u ||
        insns[2] != 0xb100051fu ||
        (insns[3] & 0xff00001fu) != 0x54000001u ||
        (insns[4] & 0x9f00001fu) != 0x90000008u ||
        (insns[5] & 0xffc003ffu) != 0x39400100u ||
        insns[6] != 0xd65f03c0u) {
        return false;
    }

    uint32_t immlo0 = (insns[0] >> 29) & 0x3u;
    uint32_t immhi0 = (insns[0] >> 5) & 0x7ffffu;
    int32_t imm21_0 = ((int32_t)(((immhi0 << 2) | immlo0) << 11)) >> 11;
    uintptr_t page1 = (fn_pc & ~(uintptr_t)0xfffu) + (uintptr_t)((intptr_t)imm21_0 * 4096);
    uintptr_t once_off = (uintptr_t)(((insns[1] >> 10) & 0xfffu) * 8u);

    uintptr_t pc4 = fn_pc + 16u;
    uint32_t immlo4 = (insns[4] >> 29) & 0x3u;
    uint32_t immhi4 = (insns[4] >> 5) & 0x7ffffu;
    int32_t imm21_4 = ((int32_t)(((immhi4 << 2) | immlo4) << 11)) >> 11;
    uintptr_t page2 = (pc4 & ~(uintptr_t)0xfffu) + (uintptr_t)((intptr_t)imm21_4 * 4096);
    uintptr_t val_off = (uintptr_t)((insns[5] >> 10) & 0xfffu);

    *out_once_addr = page1 + once_off;
    *out_val_addr = page2 + val_off;
    return true;
}

static bool vp_try_install_heap_vtable(void);

static id vp_hook_WBDHeadsetProperties_layerCapabilities(id self, SEL _cmd) {
    (void)vp_try_install_heap_vtable();
    id caps = s_orig_layerCapabilities(self, _cmd);
    if (!caps) {
        return nil;
    }
    if (s_cp_set_is_mono) {
        s_cp_set_is_mono(caps, false);
    }
    if (s_cp_set_supports_foveation) {
        s_cp_set_supports_foveation(caps, false);
    }
    if (s_cp_set_foveation_ppd_range) {
        s_cp_set_foveation_ppd_range(caps, (simd_float2){ 0.0f, 0.0f });
    }
    if (s_cp_set_foveation_max_ppd_no_et) {
        s_cp_set_foveation_max_ppd_no_et(caps, 0.0f);
    }
    if (s_cp_get_size_per_view && s_cp_set_size_per_view) {
        uint64_t packed = s_cp_get_size_per_view(caps);
        uint32_t w = (uint32_t)(packed & 0xffffffffu);
        uint32_t h = (uint32_t)(packed >> 32);
        if (w >= 4) {
            uint32_t per_eye_w = w / 2u;
            uint64_t per_eye_packed = ((uint64_t)h << 32) | (uint64_t)per_eye_w;
            s_cp_set_size_per_view(caps, per_eye_packed);
            if (s_cp_set_screen_size_per_view) {
                s_cp_set_screen_size_per_view(caps, per_eye_packed);
            }
            vp_xr_log("configured stereo layer capabilities: is_mono=false foveation=false per_view=%ux%u (total=%ux%u)",
                      per_eye_w, h, w, h);
        }
    }
    return caps;
}

static id vp_hook_WBDHeadsetProperties_layerConfiguration(id self, SEL _cmd) {
    (void)vp_try_install_heap_vtable();
    id cfg = s_orig_layerConfiguration(self, _cmd);
    if (!cfg) {
        return nil;
    }
    if (s_cp_cfg_set_foveation_enabled) {
        s_cp_cfg_set_foveation_enabled(cfg, false);
    }
    if (s_cp_cfg_set_foveation_late_update) {
        s_cp_cfg_set_foveation_late_update(cfg, false);
    }
    if (s_cp_cfg_set_flipped_rrm) {
        s_cp_cfg_set_flipped_rrm(cfg, false);
    }
    /* V201HMD's gp_ctx->is_mono causes _layerConfiguration to force layout_private=3
     * (mono), which _cp_layer_renderer_capabilities_supports_configuration rejects
     * when capabilities->is_mono is false. Restore layered (2) when mono (3) was set. */
    if (s_cp_cfg_get_layout_private && s_cp_cfg_set_layout_private) {
        if (s_cp_cfg_get_layout_private(cfg) == 3u) {
            s_cp_cfg_set_layout_private(cfg, 2u);
        }
    }
    return cfg;
}

static void vp_publish_wb_calibration(void *rthmd) {
    if (!rthmd || !s_seqlock_write_start || !s_seqlock_write_end) {
        return;
    }
    uint8_t *client_shared = *(uint8_t **)((uint8_t *)rthmd + 0x360);
    if (!client_shared) {
        return;
    }
    uint8_t calib[VP_WB_CALIBRATION_SIZE];
    vp_build_wb_calibration(calib, s_cur_left_tangents, s_cur_right_tangents, s_cur_ipd_m);

    uint64_t seq = s_seqlock_write_start(client_shared);
    memcpy(client_shared + 0x20, calib, VP_WB_CALIBRATION_SIZE);
    s_seqlock_write_end(client_shared, seq);
}

static void vp_refresh_wakeboard_optics(void *rthmd) {
    const vphone_openxr_shm_t *shm = vp_xr_get_shm();
    vphone_openxr_pose_packet_t pkt;
    if (!shm || !vphone_openxr_shm_read(shm, &pkt)) {
        return;
    }
    if ((pkt.flags & VPHONE_OPENXR_FLAG_FOV_VALID) == 0) {
        return;
    }
    if (!vphone_openxr_tangents_valid(pkt.eye_tangents[0]) ||
        !vphone_openxr_tangents_valid(pkt.eye_tangents[1])) {
        return;
    }
    float new_ipd = (isfinite(pkt.ipd_meters) && pkt.ipd_meters >= 0.040f && pkt.ipd_meters <= 0.085f)
                        ? pkt.ipd_meters
                        : s_cur_ipd_m;
    bool changed = !s_calib_published_once || fabsf(new_ipd - s_cur_ipd_m) > 1e-4f;
    for (int i = 0; i < 4; i++) {
        if (fabsf(pkt.eye_tangents[0][i] - s_cur_left_tangents[i]) > 1e-4f ||
            fabsf(pkt.eye_tangents[1][i] - s_cur_right_tangents[i]) > 1e-4f) {
            changed = true;
        }
    }
    if (changed) {
        memcpy(s_cur_left_tangents, pkt.eye_tangents[0], 16);
        memcpy(s_cur_right_tangents, pkt.eye_tangents[1], 16);
        s_cur_ipd_m = new_ipd;
        s_calib_published_once = true;
        vp_publish_wb_calibration(rthmd);
        vp_xr_log("updated WBCalibration ipd=%.4fm L=(%.3f,%.3f,%.3f,%.3f) R=(%.3f,%.3f,%.3f,%.3f)",
                  s_cur_ipd_m,
                  s_cur_left_tangents[0], s_cur_left_tangents[1],
                  s_cur_left_tangents[2], s_cur_left_tangents[3],
                  s_cur_right_tangents[0], s_cur_right_tangents[1],
                  s_cur_right_tangents[2], s_cur_right_tangents[3]);
    }
}

/* _rt_v201_vsync_queue_dequeue: the next frame and the one after it, from the panel's refreshes instead of wakeboardd's own timer
 * (AxrpuckFrames.h). Its own until the kernel knows the refreshes; from then on never again, because the count must not go back. Called by
 * the compositor's thread only. */
typedef void (*vp_fn_vsync_dequeue_t)(void *rthmd, axr_vsync_t *next, axr_vsync_t *after);
static vp_fn_vsync_dequeue_t s_orig_vsync_dequeue = NULL;
static axr_frames_t s_frames;

static void vp_v201_vsync_dequeue(void *rthmd, axr_vsync_t *next, axr_vsync_t *after) {
    uint8_t *hmd = rthmd;
    axr_refresh_t refresh;
    size_t size = sizeof(refresh);
    if (sysctlbyname("kern.axrpuck_refresh", &refresh, &size, NULL, 0) == 0 && size == sizeof(refresh)) {
        axr_frames_heard(&s_frames, &refresh);
    }
    if (s_frames.at.start == 0) {
        s_orig_vsync_dequeue(rthmd, next, after);
        return;
    }
    axr_vsync_t *seen = (axr_vsync_t *)(hmd + 0x3848u);
    if (s_frames.number == 0) {
        mach_timebase_info_data_t base;
        mach_timebase_info(&base);
        const double ns = (double)s_frames.at.length / 65536.0 * base.numer / base.denom;
        *(uint32_t *)(hmd + 0x3a8u) = (uint32_t)(1e9 / ns + 0.5);   /* hmd.compositor.fps, for its statistics */
        vp_xr_log("frames begin with the panel's refreshes, one in %.3f ms, after frame %llu", ns / 1e6, seen->frame);
    }
    const uint64_t continuous = *(uint64_t *)(hmd + 0x3d58u) - *(uint64_t *)(hmd + 0x3d50u);
    for (uint64_t until; (until = axr_frames_next(&s_frames, mach_absolute_time(), seen->frame, continuous, next, after)) != 0;) {
        mach_wait_until(until);
    }
    *seen = *next;
}

static void vp_transition_config_to_ready(void *rthmd) {
    s_orig_transition_ready(rthmd);
    s_calib_published_once = true;
    vp_publish_wb_calibration(rthmd);
    vp_refresh_wakeboard_optics(rthmd);
    vp_xr_log("V201HMD transitioned to ready with stereo WBCalibration");
}

/* _rt_monocular_composite_encode_and_commit's composite_%u_layers_frag_func
 * binds array<texture2d_array<float, sample>, N> (MTLTextureType2DArray == 3)
 * and always samples array slice 0. Eye 0 (slice 0) can therefore be bound
 * as-is, while Eye 1 (slice > 0) needs a 1-slice MTLTextureType2DArray (3)
 * texture view remapping {slice, 1} onto slice 0 of the view. */
static size_t vp_rebind_stereo_layer_slice_views(uint8_t *desc, id out_temp_views[10]) {
    static bool s_logged_first_stereo_layer = false;
    size_t temp_count = 0;
    for (size_t layer_idx = 0; layer_idx < 5; layer_idx++) {
        uint8_t *layer = desc + 0x1610u + layer_idx * 0x4a0u;
        uint32_t vc = *(uint32_t *)(layer + 0x1b8u);
        if (vc == 0 || vc > 2) {
            continue;
        }
        layer[0x1a8u] = 0u;
        for (uint32_t eye = 0; eye < vc; eye++) {
            uint8_t *view_entry = layer + 0x1c0u + (size_t)eye * 0x150u;
            id *tex_slot = (id *)view_entry;
            id tex = *tex_slot;
            if (!tex) {
                continue;
            }
            uintptr_t tex_type = ((uintptr_t (*)(id, SEL))objc_msgSend)(tex, s_sel_textureType);
            uint64_t slice = *(uint64_t *)(view_entry + 0x128u);
            if (tex_type == 3u && slice > 0u) { /* MTLTextureType2DArray, non-zero slice */
                uintptr_t arr_len = s_sel_arrayLength
                                        ? ((uintptr_t (*)(id, SEL))objc_msgSend)(tex, s_sel_arrayLength)
                                        : 2u;
                if ((uintptr_t)slice < arr_len) {
                    uintptr_t pix_fmt = ((uintptr_t (*)(id, SEL))objc_msgSend)(tex, s_sel_pixelFormat);
                    vp_nsrange_t levels = { 0u, 1u };
                    vp_nsrange_t slices = { (uintptr_t)slice, 1u };
                    id slice_view = ((id (*)(id, SEL, uintptr_t, uintptr_t, vp_nsrange_t, vp_nsrange_t))objc_msgSend)(
                        tex, s_sel_newTextureView, pix_fmt, (uintptr_t)3u /* MTLTextureType2DArray */, levels, slices);
                    if (slice_view && temp_count < 10) {
                        *tex_slot = slice_view;
                        out_temp_views[temp_count++] = slice_view;
                    }
                }
            }
        }
        if (vc == 2 && !s_logged_first_stereo_layer) {
            uint8_t *v0 = layer + 0x1c0u;
            uint8_t *v1 = layer + 0x1c0u + 0x150u;
            id t0 = *(id *)v0;
            id t1 = *(id *)v1;
            if (t0 && t1 && s_sel_width && s_sel_height && s_sel_arrayLength) {
                s_logged_first_stereo_layer = true;
                uintptr_t ty0 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t0, s_sel_textureType);
                uintptr_t w0 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t0, s_sel_width);
                uintptr_t h0 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t0, s_sel_height);
                uintptr_t al0 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t0, s_sel_arrayLength);
                uintptr_t ty1 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t1, s_sel_textureType);
                uintptr_t w1 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t1, s_sel_width);
                uintptr_t h1 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t1, s_sel_height);
                uintptr_t al1 = ((uintptr_t (*)(id, SEL))objc_msgSend)(t1, s_sel_arrayLength);
                vp_xr_log("stereo composite layer %zu: eye0=(type=%lu %lux%lu arr=%lu slice=%llu) eye1=(type=%lu %lux%lu arr=%lu orig_slice=%llu)",
                          layer_idx,
                          (unsigned long)ty0, (unsigned long)w0, (unsigned long)h0, (unsigned long)al0,
                          (unsigned long long)(*(uint64_t *)(v0 + 0x128u)),
                          (unsigned long)ty1, (unsigned long)w1, (unsigned long)h1, (unsigned long)al1,
                          (unsigned long long)(*(uint64_t *)(v1 + 0x128u)));
            }
        }
    }
    return temp_count;
}

/* Every 600 composites: how many of 48x30 sampled texels of each slice of the
 * first two layers' eye textures are not black (alpha apart), read from the
 * linear pages. Says whether an empty eye was never drawn or never read. */
static void vp_report_slices(const uint8_t *desc) {
    static unsigned s_count = 0;
    if (++s_count % 600u != 0) {
        return;
    }
    for (size_t layer_idx = 0; layer_idx < 2; layer_idx++) {
        const uint8_t *layer = desc + 0x1610u + layer_idx * 0x4a0u;
        const uint32_t vc = *(const uint32_t *)(layer + 0x1b8u);
        if (vc == 0 || vc > 2) {
            continue;
        }
        id tex = *(const id *)(layer + 0x1c0u);
        void *surface = tex ? ((void *(*)(id, SEL))objc_msgSend)(tex, sel_registerName("iosurface")) : NULL;
        const uint8_t *base = surface && s_iosurface_base_addr ? s_iosurface_base_addr(surface) : NULL;
        const uintptr_t w = tex ? ((uintptr_t (*)(id, SEL))objc_msgSend)(tex, s_sel_width) : 0;
        const uintptr_t h = tex ? ((uintptr_t (*)(id, SEL))objc_msgSend)(tex, s_sel_height) : 0;
        const uintptr_t format = tex ? ((uintptr_t (*)(id, SEL))objc_msgSend)(tex, s_sel_pixelFormat) : 0;
        const size_t row = surface && s_iosurface_bytes_per_row ? s_iosurface_bytes_per_row(surface) : 0;
        const size_t texel = w ? row / w : 0;
        unsigned lit[2] = { 0, 0 };
        if (base && (texel == 4 || texel == 8)) {
            const size_t pitch = (row * ((h + 3) & ~(size_t)3) + 4095) & ~(size_t)4095;
            for (int slice = 0; slice < 2; slice++) {
                for (uintptr_t y = h / 60; y < h; y += h / 30) {
                    for (uintptr_t x = w / 96; x < w; x += w / 48) {
                        uint64_t v = 0;
                        memcpy(&v, base + (size_t)slice * pitch + y * row + x * texel, texel);
                        v &= texel == 8 ? 0x0000ffffffffffffull : 0x00ffffffull;
                        lit[slice] += v != 0;
                    }
                }
            }
        }
        vp_xr_log("slices: layer %zu views %u format %lu surface %d row %zu lit %u and %u; eye 1 reads slice %llu",
                  layer_idx, vc, (unsigned long)format, surface != NULL, row, lit[0], lit[1],
                  (unsigned long long)*(const uint64_t *)(layer + 0x1c0u + 0x150u + 0x128u));
    }
}

#include "AxrpuckMove.h"

#include "AxrpuckCapture.h"

static uint32_t vp_rt_v201_hmd_composite(void *rthmd, const uint64_t *timings) {
    static mach_timebase_info_data_t s_tb = { 0, 0 };
    if (s_tb.denom == 0) {
        mach_timebase_info(&s_tb);
    }

    vp_refresh_wakeboard_optics(rthmd);
    if (timings) {
        vp_record_vsync_pose_sample(timings[0]);
    }

    uint8_t *hmd = (uint8_t *)rthmd;
    uint8_t *hmd3 = hmd + 0x3000;

    uint64_t t_start = mach_absolute_time();
    memset(hmd + 0x3270, 0, 0x88);
    *(uint64_t *)(hmd + 0x32f8) = t_start;
    memset(hmd + 0x3300, 0, 0x3a0);

    uint64_t vsync_ticks = timings[2];
    uint64_t vsync_ns = (uint64_t)(((__uint128_t)vsync_ticks * s_tb.numer) / s_tb.denom);
    int64_t off_d8_ns = (int64_t)(*(double *)(hmd + 0x38d8) * 1e9);
    uint64_t target_ns = vsync_ns + (uint64_t)off_d8_ns;
    uint64_t target_ticks = (uint64_t)(((__uint128_t)target_ns * s_tb.denom) / s_tb.numer);

    uint64_t timings_copy[5];
    memcpy(timings_copy, timings, sizeof(timings_copy));
    s_process_channels_messages(rthmd, timings_copy, target_ticks, 0);

    uint8_t *desc_base = *(uint8_t **)(hmd + 0x31f8);
    if (!desc_base) {
        return s_orig_v201_composite(rthmd, timings);
    }
    uint8_t cur_slot = desc_base[0x1f110];
    uint8_t *desc = desc_base + (size_t)cur_slot * 0x2d30u;
    memset(desc + 8, 0, 0x2d28u);

    uint64_t t_c = vsync_ns + (uint64_t)(int64_t)(*(double *)(hmd + 0x38d8) * 1e9);
    uint64_t t_d = vsync_ns + (uint64_t)(int64_t)(*(double *)(hmd + 0x38b0) * 1e9);
    uint64_t t_b = vsync_ns + (uint64_t)(int64_t)(*(double *)(hmd + 0x38c8) * 1e9);

    *(double *)(desc + 0x30) = (double)t_c / 1e9;
    *(uint64_t *)(desc + 0x38) = (uint64_t)(((__uint128_t)t_c * s_tb.denom) / s_tb.numer);
    *(double *)(desc + 0x48) = (double)t_d / 1e9;
    memcpy(desc + 0x50, hmd + 0x38b8, 16);
    *(double *)(desc + 0x60) = (double)t_b / 1e9;

    memcpy(desc + 0x08, timings, 16);
    *(uint64_t *)(desc + 0x18) = timings[2];
    memcpy(desc + 0x20, (const uint8_t *)timings + 0x18, 16);

    uint64_t base_398 = *(uint64_t *)(hmd + 0x398);
    uint8_t mult_4b0 = *(uint8_t *)(hmd + 0x4b0);
    uint64_t period_28 = *(uint64_t *)(desc + 0x28);
    *(uint64_t *)(desc + 0x40) = (timings[2] - base_398) + period_28 * (uint64_t)mult_4b0;

    /* Populate 2 stereo eye destinations and per-eye optical frustum tangents
     * BEFORE _rt_hmd_fill_descriptor_layers reads desc + 0xfd0 + eye * 0x320. */
    s_fill_descriptor_dest(rthmd, desc, 2u);
    memcpy(desc + 0xfd0, s_cur_left_tangents, 16);
    memcpy(desc + 0x12f0, s_cur_right_tangents, 16);
    s_fill_descriptor_layers(rthmd, desc, 2u);

    vp_report_slices(desc);
    vphone_openxr_frame_stamp_t aligned_stamp;
    vp_move_plan_t plan;
    vp_move_plan(desc, &plan);
    const bool aligned = !plan.ready && vp_align_layers(desc, hmd + 0x36d0, &aligned_stamp);
    id temp_views[10];
    size_t temp_count = vp_rebind_stereo_layer_slice_views(desc, temp_views);

    uint64_t idx9 = *(uint64_t *)(desc + 0x08);
    uint64_t mod5 = idx9 % 5ull;
    uint8_t next_slot = desc_base[0x1f112u + mod5];
    uint8_t *next_desc = desc_base + (size_t)next_slot * 0x2d30u;
    uint64_t seq = s_seqlock_write_start(next_desc);
    s_seqlock_write_end(next_desc, seq);

    uint8_t old_110 = desc_base[0x1f110u];
    desc_base[0x1f111u] = old_110;
    desc_base[0x1f110u] = next_slot;
    desc_base[0x1f112u + mod5] = old_110;

    uint64_t present_ticks = *(uint64_t *)(desc + 0x18);
    uint8_t mode_d0 = hmd3[0xd0];
    if (mode_d0 == 0) {
        uint64_t s2 = s_seqlock_write_start(hmd + 0x370);
        hmd3[0xd0] = hmd3[0x200];
        s_seqlock_write_end(hmd + 0x370, s2);
        *(uint32_t *)(hmd + 0x3204) = 0;
        mode_d0 = hmd3[0xd0];
    }
    uint64_t arg3_22 = (mode_d0 == 2) ? *(uint64_t *)(hmd + 0x388) : 0ull;
    if (hmd3[0x6b8] == 1) {
        s_emit_wbstat(desc);
    }

    const simd_float4x4 ident = matrix_identity_float4x4;
    memcpy(desc + 0x090, &ident, 64);
    memcpy(desc + 0x0d0, &ident, 64);
    memcpy(desc + 0x110, &ident, 64);
    *(int32_t *)(desc + 0x150) = -1;
    memset(desc + 0x154, 0, 0x2c);

    memcpy(desc + 0x3b0, &ident, 64);
    memcpy(desc + 0x3f0, &ident, 64);
    memcpy(desc + 0x430, &ident, 64);
    *(int32_t *)(desc + 0x470) = -1;
    memset(desc + 0x474, 0, 0x2c);

    memcpy(desc + 0xfe0, &ident, 64);
    memcpy(desc + 0x1020, &ident, 64);
    memcpy(desc + 0x10a0, &ident, 64);

    memcpy(desc + 0x1300, &ident, 64);
    memcpy(desc + 0x1340, &ident, 64);
    memcpy(desc + 0x13c0, &ident, 64);

    uint8_t divisor = hmd3[0x841];
    uint8_t surf_idx = divisor ? (uint8_t)((hmd3[0x840] + 1u) % divisor) : 0u;
    hmd3[0x840] = surf_idx;

    uint8_t *pool = hmd + 0x37a0u + (mode_d0 == 2 ? 0u : 0x50u);
    void *iosurface = ((void **)(pool + 0x28u))[surf_idx];
    id dst_tex = ((id *)pool)[surf_idx];
    if (dst_tex) {
        dst_tex = objc_retain(objc_retainAutorelease(dst_tex));
    }
    if (!iosurface || !dst_tex) {
        if (dst_tex) {
            objc_release(dst_tex);
        }
        for (size_t k = 0; k < temp_count; k++) {
            objc_release(temp_views[k]);
        }
        return 0;
    }

    void *arp = objc_autoreleasePoolPush();
    id capture_scope = *(id *)(hmd + 0x3740);
    if (capture_scope) {
        ((void (*)(id, SEL))objc_msgSend)(capture_scope, s_sel_beginScope);
    }
    objc_autoreleasePoolPop(arp);

    *(id *)(desc + 0x300) = dst_tex;
    vp_rt_pair_t res;
    const bool moved = arg3_22 == 0 && vp_move_composite(desc, hmd + 0x36d0, dst_tex, &plan, &res);     /* arg3_22: protected pictures */
    if (!moved) res = s_monocular_encode_commit(hmd + 0x3d10, desc, hmd + 0x36d0, arg3_22);
    *(uint64_t *)(hmd + 0x32d8) = res.a;
    *(uint64_t *)(hmd + 0x32e0) = res.b;

    s_metal_end_capture_scope(hmd + 0x36d0);
    if (!moved) vp_stamp_rendered_pose(desc, hmd + 0x36d0, dst_tex, iosurface, aligned ? &aligned_stamp : NULL);
    const float *const shown = moved ? plan.stamp.head_quat : aligned ? aligned_stamp.head_quat : NULL;
    id captured = arg3_22 == 0 ? vp_capture_picture(hmd, hmd + 0x36d0, dst_tex, shown) : nil;      /* arg3_22: protected pictures */
    if (captured) *(id *)(desc + 0x300) = captured;
    s_v201_submit_surface(hmd + 0x3770, iosurface, present_ticks);

    uint64_t t_end = mach_absolute_time();
    *(uint64_t *)(hmd + 0x3300) = t_end;
    *(uint64_t *)(hmd + 0x32d0) = t_end;

    objc_release(dst_tex);
    s_display_tap_composite(*(void **)(hmd + 0x268), hmd + 0x3d10, hmd + 0x36d0, rthmd);
    for (size_t k = 0; k < temp_count; k++) {
        objc_release(temp_views[k]);
    }
    return 0;
}

/* Fallback PAC IA discriminators for _rt_v201_hmd_vtable[0..46] (visionOS 26.4/27.2)
 * when on-disk dyld_chained_ptr_arm64e_auth_rebase words cannot be read directly. */
static const uint16_t k_v201_fallback_divs[VP_V201_VTABLE_SLOTS] = {
    0x96bbu, 0x1031u, 0x5b84u, 0x3ac8u, 0x7544u, 0x0759u, 0x6beau, 0xe2b3u,
    0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u,
    0x0000u, 0x0000u, 0x0000u, 0xdf58u, 0xc906u, 0x0000u, 0x0000u, 0x0000u,
    0x0000u, 0x8e3fu, 0x0000u, 0x0c6au, 0x0000u, 0x15ddu, 0x0000u, 0xfbafu,
    0x8a36u, 0x0000u, 0x0000u, 0x4677u, 0x0000u, 0x0000u, 0x0000u, 0x0000u,
    0x183eu, 0x9293u, 0xab84u, 0xa3dau, 0xcbddu, 0x0ffeu, 0x0000u,
};

static bool vp_read_disk_vtable_words(const struct mach_header_64 *hdr,
                                      intptr_t slide,
                                      const char *image_path,
                                      uintptr_t vtable_vmaddr_slid,
                                      uint64_t out_words[VP_V201_VTABLE_SLOTS]) {
    if (!hdr || !image_path || !out_words) {
        return false;
    }
    uintptr_t unslid = vtable_vmaddr_slid - (uintptr_t)slide;
    const uint8_t *lc_ptr = (const uint8_t *)(hdr + 1);
    uint64_t file_off = 0;
    bool found_seg = false;
    for (uint32_t i = 0; i < hdr->ncmds; i++) {
        const struct load_command *lc = (const struct load_command *)lc_ptr;
        if (lc->cmd == LC_SEGMENT_64) {
            const struct segment_command_64 *seg = (const struct segment_command_64 *)lc;
            if (unslid >= seg->vmaddr &&
                unslid + sizeof(uint64_t) * VP_V201_VTABLE_SLOTS <= seg->vmaddr + seg->filesize) {
                file_off = seg->fileoff + (unslid - seg->vmaddr);
                found_seg = true;
                break;
            }
        }
        lc_ptr += lc->cmdsize;
    }
    if (!found_seg) {
        return false;
    }
    int fd = open(image_path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
    ssize_t want = (ssize_t)(sizeof(uint64_t) * VP_V201_VTABLE_SLOTS);
    ssize_t got = pread(fd, out_words, (size_t)want, (off_t)file_off);
    close(fd);
    return got == want;
}

static bool vp_try_install_heap_vtable(void) {
    if (atomic_load_explicit(&s_heap_vtable_installed, memory_order_acquire)) {
        return true;
    }
    if (atomic_load_explicit(&s_heap_vtable_aborted, memory_order_acquire)) {
        return false;
    }
    if (!s_addr_gp_hmd || !s_addr_orig_vtable) {
        return false;
    }

    pthread_mutex_lock(&s_heap_vtable_lock);
    if (atomic_load_explicit(&s_heap_vtable_installed, memory_order_relaxed)) {
        pthread_mutex_unlock(&s_heap_vtable_lock);
        return true;
    }
    if (atomic_load_explicit(&s_heap_vtable_aborted, memory_order_relaxed)) {
        pthread_mutex_unlock(&s_heap_vtable_lock);
        return false;
    }

    void *hmd_cpp = *(void * volatile *)s_addr_gp_hmd;
    if (!hmd_cpp) {
        pthread_mutex_unlock(&s_heap_vtable_lock);
        return false;
    }

    uint8_t *client_shared = *(uint8_t **)((uint8_t *)hmd_cpp + 0x68u);
    uint8_t *gp_ctx = *(uint8_t **)((uint8_t *)hmd_cpp + 0x70u);
    if (!client_shared || !gp_ctx || (uintptr_t)gp_ctx < 0x1000u) {
        pthread_mutex_unlock(&s_heap_vtable_lock);
        return false;
    }

    uint8_t *rthmd = gp_ctx - 0x370u;
    if (*(uint8_t **)(rthmd + 0x360u) != client_shared) {
        vp_xr_log("wakeboardd rthmd layout mismatch (rthmd=%p client_shared=%p)",
                  (void *)rthmd, (void *)client_shared);
        atomic_store_explicit(&s_heap_vtable_aborted, true, memory_order_release);
        pthread_mutex_unlock(&s_heap_vtable_lock);
        return false;
    }

    _Atomic(void *) *vt_slot = (_Atomic(void *) *)(rthmd + 0x2d0u);
    void *cur_vt = atomic_load_explicit(vt_slot, memory_order_acquire);
    if (vp_strip_data_db(cur_vt) != (void *)s_addr_orig_vtable) {
        vp_xr_log("wakeboardd rthmd->vtable target mismatch (got=%p want=%p)",
                  vp_strip_data_db(cur_vt), (void *)s_addr_orig_vtable);
        atomic_store_explicit(&s_heap_vtable_aborted, true, memory_order_release);
        pthread_mutex_unlock(&s_heap_vtable_lock);
        return false;
    }

    /* Cryptographically verify our DB signature helper against _rt_v201_hmd_create's
     * live pacdb(vtable, &rthmd[0x2d0], 0xAD3F) pointer before replacing it! */
    void *expected_orig_db = vp_sign_data_db((void *)s_addr_orig_vtable, (void *)(rthmd + 0x2d0u), 0xAD3Fu);
    if (expected_orig_db != cur_vt) {
        vp_xr_log("wakeboardd rthmd->vtable PAC DB discriminator mismatch");
        atomic_store_explicit(&s_heap_vtable_aborted, true, memory_order_release);
        pthread_mutex_unlock(&s_heap_vtable_lock);
        return false;
    }

    void *signed_custom_vt = vp_sign_data_db((void *)s_custom_v201_vtable, (void *)(rthmd + 0x2d0u), 0xAD3Fu);
    atomic_store_explicit(vt_slot, signed_custom_vt, memory_order_release);

    /* Publish stereo WBCalibration immediately in case V201HMD already entered ready state. */
    s_calib_published_once = true;
    vp_publish_wb_calibration(rthmd);
    vp_refresh_wakeboard_optics(rthmd);

    atomic_store_explicit(&s_heap_vtable_installed, true, memory_order_release);
    pthread_mutex_unlock(&s_heap_vtable_lock);

    vp_xr_log("installed V201HMD heap vtable override & stereo WBCalibration (rthmd=%p)", (void *)rthmd);
    return true;
}

static void *vp_wakeboard_vtable_watcher(void *arg) {
    (void)arg;
    struct timespec ts = { .tv_sec = 0, .tv_nsec = 5 * 1000 * 1000 }; /* 5 ms */
    for (int i = 0; i < 6000; i++) {
        if (vp_try_install_heap_vtable() ||
            atomic_load_explicit(&s_heap_vtable_aborted, memory_order_acquire)) {
            return NULL;
        }
        nanosleep(&ts, NULL);
    }
    vp_xr_log("timed out waiting for ___gp_hmd initialization in wakeboardd");
    return NULL;
}

static void vp_init_wakeboardd(void) {
    if (!axr_glasses()) {
        vp_xr_log("inert in wakeboardd: not drawing for the glasses");
        return;
    }

    s_sel_beginScope = sel_registerName("beginScope");
    s_sel_textureType = sel_registerName("textureType");
    s_sel_pixelFormat = sel_registerName("pixelFormat");
    s_sel_arrayLength = sel_registerName("arrayLength");
    s_sel_width = sel_registerName("width");
    s_sel_height = sel_registerName("height");
    s_sel_newTextureView = sel_registerName("newTextureViewWithPixelFormat:textureType:levels:slices:");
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

    s_cp_set_is_mono = (vp_fn_set_bool_prop_t)dlsym(RTLD_DEFAULT, "cp_layer_renderer_capabilities_set_is_mono");
    s_cp_set_supports_foveation = (vp_fn_set_bool_prop_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_capabilities_set_supports_foveation");
    s_cp_get_size_per_view = (vp_fn_get_size_per_view_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_capabilities_get_physical_size_per_view");
    s_cp_set_size_per_view = (vp_fn_set_size_per_view_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_capabilities_set_physical_size_per_view");
    s_cp_set_screen_size_per_view = (vp_fn_set_size_per_view_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_capabilities_set_screen_size_per_view");
    s_cp_set_foveation_ppd_range = (vp_fn_set_float2_prop_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_capabilities_set_supported_foveation_max_ppd_range");
    s_cp_set_foveation_max_ppd_no_et = (vp_fn_set_float_prop_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_capabilities_set_foveation_max_ppd_no_eye_tracking");
    s_cp_cfg_set_foveation_enabled = (vp_fn_set_bool_prop_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_configuration_set_foveation_enabled");
    s_cp_cfg_set_foveation_late_update = (vp_fn_set_bool_prop_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_configuration_set_foveation_late_update_enabled");
    s_cp_cfg_set_flipped_rrm = (vp_fn_set_bool_prop_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_configuration_set_generate_flipped_rasterization_rate_maps");
    s_cp_cfg_get_layout_private = (vp_fn_get_layout_private_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_configuration_get_layout_private");
    s_cp_cfg_set_layout_private = (vp_fn_set_layout_private_t)dlsym(
        RTLD_DEFAULT, "cp_layer_renderer_configuration_set_layout_private");
    s_seqlock_write_start = (vp_fn_seqlock_write_start_t)dlsym(RTLD_DEFAULT, "channel_seqlock_write_start");
    s_seqlock_write_end = (vp_fn_seqlock_write_end_t)dlsym(RTLD_DEFAULT, "channel_seqlock_write_end");
    s_iosurface_lock = (vp_fn_iosurface_lock_t)dlsym(RTLD_DEFAULT, "IOSurfaceLock");
    s_iosurface_unlock = (vp_fn_iosurface_unlock_t)dlsym(RTLD_DEFAULT, "IOSurfaceUnlock");
    s_iosurface_base_addr = (vp_fn_iosurface_base_addr_t)dlsym(RTLD_DEFAULT, "IOSurfaceGetBaseAddress");
    s_iosurface_width = (vp_fn_iosurface_dim_t)dlsym(RTLD_DEFAULT, "IOSurfaceGetWidth");
    s_iosurface_height = (vp_fn_iosurface_dim_t)dlsym(RTLD_DEFAULT, "IOSurfaceGetHeight");
    s_iosurface_bytes_per_row = (vp_fn_iosurface_dim_t)dlsym(RTLD_DEFAULT, "IOSurfaceGetBytesPerRow");
    s_iosurface_pixel_format = (vp_fn_iosurface_pixfmt_t)dlsym(RTLD_DEFAULT, "IOSurfaceGetPixelFormat");

    Class props_cls = objc_getClass("WBDHeadsetProperties");
    Method props_m = props_cls ? class_getInstanceMethod(props_cls, sel_registerName("_layerCapabilities")) : NULL;
    Method props_cfg_m = props_cls ? class_getInstanceMethod(props_cls, sel_registerName("_layerConfiguration")) : NULL;
    if (!props_m || !s_cp_set_is_mono || !s_cp_get_size_per_view || !s_cp_set_size_per_view ||
        !s_seqlock_write_start || !s_seqlock_write_end) {
        vp_xr_log("inert in wakeboardd: missing WBDHeadsetProperties or CompositorServices symbols");
        return;
    }

    const struct mach_header_64 *main_hdr = NULL;
    intptr_t main_slide = 0;
    const char *main_path = NULL;
    for (uint32_t i = 0, n = _dyld_image_count(); i < n; i++) {
        const char *name = _dyld_get_image_name(i);
        if (name && strstr(name, "/wakeboardd") != NULL) {
            main_hdr = (const struct mach_header_64 *)_dyld_get_image_header(i);
            main_slide = _dyld_get_image_vmaddr_slide(i);
            main_path = name;
            break;
        }
    }
    if (!main_hdr) {
        vp_xr_log("inert in wakeboardd: main image header not found");
        return;
    }

    uintptr_t addr_vtable = vp_find_image_symbol(main_hdr, main_slide, "_rt_v201_hmd_vtable");
    uintptr_t addr_gp_hmd = vp_find_image_symbol(main_hdr, main_slide, "___gp_hmd");
    uintptr_t addr_proc_msg = vp_find_image_symbol(main_hdr, main_slide, "_rt_hmd_swapchains_process_channels_messages");
    uintptr_t addr_fill_dst = vp_find_image_symbol(main_hdr, main_slide, "_rt_hmd_fill_descriptor_destination");
    uintptr_t addr_fill_lay = vp_find_image_symbol(main_hdr, main_slide, "_rt_hmd_fill_descriptor_layers");
    uintptr_t addr_wbstat = vp_find_image_symbol(main_hdr, main_slide, "_rt_hmd_emit_client_wbstat_and_fill_descriptor");
    uintptr_t addr_encode = vp_find_image_symbol(main_hdr, main_slide, "_rt_monocular_composite_encode_and_commit");
    uintptr_t addr_end_cap = vp_find_image_symbol(main_hdr, main_slide, "_rt_hmd_metal_end_capture_scope");
    uintptr_t addr_submit = vp_find_image_symbol(main_hdr, main_slide, "_rt_v201_display_submit_surface");
    uintptr_t addr_tap = vp_find_image_symbol(main_hdr, main_slide, "_rt_monocular_display_tap_compositor_composite_if_needed");

    if (!addr_vtable || !addr_gp_hmd || !addr_proc_msg || !addr_fill_dst ||
        !addr_fill_lay || !addr_wbstat || !addr_encode || !addr_end_cap || !addr_submit || !addr_tap) {
        vp_xr_log("inert in wakeboardd: one or more V201HMD symbols missing");
        return;
    }

    /* wakeboardd contains multiple static _transition_config_to_ready functions
     * across its HMD backends, so read the exact V201HMD slot targets directly
     * from _rt_v201_hmd_vtable and verify both addresses against LC_SYMTAB. */
    void **vtable = (void **)addr_vtable;
    uintptr_t addr_comp = (uintptr_t)vp_strip_code_ptr(vtable[3]);
    uintptr_t addr_ready = (uintptr_t)vp_strip_code_ptr(vtable[27]);
    uintptr_t addr_vsync = (uintptr_t)vp_strip_code_ptr(vtable[7]);
    const bool own_frames = vp_image_has_symbol_at_addr(main_hdr, main_slide, "_rt_v201_vsync_queue_dequeue", addr_vsync);
    if (!own_frames) {
        vp_xr_log("wakeboardd keeps its own frame timer: V201HMD vtable slot 7 is 0x%lx", (unsigned long)addr_vsync);
    }
    if (!vp_image_has_symbol_at_addr(main_hdr, main_slide, "_rt_v201_hmd_composite", addr_comp) ||
        !vp_image_has_symbol_at_addr(main_hdr, main_slide, "_transition_config_to_ready", addr_ready)) {
        vp_xr_log("inert in wakeboardd: V201HMD vtable slot verification failed (slot3=0x%lx slot27=0x%lx)",
                  (unsigned long)addr_comp, (unsigned long)addr_ready);
        return;
    }

    /* SPTM on visionOS 27.2 seals __DATA_CONST strictly read-only (disallowing
     * even VM_PROT_COPY). Instead of mutating __DATA_CONST, construct a shadow
     * V201HMD vtable in our writable __DATA segment, cryptographically verifying
     * every slot's hardware PAC IA tag before re-signing for its new slot address,
     * and swap rthmd->vtable (at rthmd + 0x2d0) on the writable heap. */
    uint64_t disk_words[VP_V201_VTABLE_SLOTS];
    bool have_disk_words = vp_read_disk_vtable_words(main_hdr, main_slide, main_path, addr_vtable, disk_words);

    for (size_t i = 0; i < VP_V201_VTABLE_SLOTS; i++) {
        void *orig_entry = vtable[i];
        if (!orig_entry) {
            s_custom_v201_vtable[i] = NULL;
            continue;
        }
        uint16_t div = have_disk_words ? (uint16_t)((disk_words[i] >> 32) & 0xFFFFu) : k_v201_fallback_divs[i];
        void *expected = vp_sign_vtable_slot(orig_entry, &vtable[i], div);
        if (expected != orig_entry && have_disk_words) {
            div = k_v201_fallback_divs[i];
            expected = vp_sign_vtable_slot(orig_entry, &vtable[i], div);
        }
        if (expected != orig_entry) {
            vp_xr_log("inert in wakeboardd: PAC IA verification failed at vtable slot %zu (div=0x%04x)",
                      i, (unsigned)div);
            return;
        }
        void *target_fn = orig_entry;
        if (i == 3u) {
            target_fn = (void *)vp_rt_v201_hmd_composite;
        } else if (i == 27u) {
            target_fn = (void *)vp_transition_config_to_ready;
        } else if (i == 7u && own_frames) {
            target_fn = (void *)vp_v201_vsync_dequeue;
        }
        s_custom_v201_vtable[i] = vp_sign_vtable_slot(target_fn, &s_custom_v201_vtable[i], div);
    }

    s_orig_v201_composite = (vp_fn_v201_composite_t)vp_sign_c_fn(addr_comp);
    s_orig_vsync_dequeue = (vp_fn_vsync_dequeue_t)vp_sign_c_fn(addr_vsync);
    s_orig_transition_ready = (vp_fn_transition_config_to_ready_t)vp_sign_c_fn(addr_ready);
    s_process_channels_messages = (vp_fn_process_channels_messages_t)vp_sign_c_fn(addr_proc_msg);
    s_fill_descriptor_dest = (vp_fn_fill_descriptor_dest_t)vp_sign_c_fn(addr_fill_dst);
    s_fill_descriptor_layers = (vp_fn_fill_descriptor_layers_t)vp_sign_c_fn(addr_fill_lay);
    s_emit_wbstat = (vp_fn_emit_wbstat_t)vp_sign_c_fn(addr_wbstat);
    s_monocular_encode_commit = (vp_fn_monocular_encode_commit_t)vp_sign_c_fn(addr_encode);
    s_metal_end_capture_scope = (vp_fn_metal_end_capture_scope_t)vp_sign_c_fn(addr_end_cap);
    s_v201_submit_surface = (vp_fn_v201_submit_surface_t)vp_sign_c_fn(addr_submit);
    s_display_tap_composite = (vp_fn_display_tap_composite_t)vp_sign_c_fn(addr_tap);
    uintptr_t addr_tap_add = vp_find_image_symbol(main_hdr, main_slide, "_rt_channel_rt_to_gp_encoder_display_tap_add_texture");
    if (addr_tap_add != 0) s_tap_add_texture = (vp_fn_tap_add_texture_t)vp_sign_c_fn(addr_tap_add);

    s_addr_orig_vtable = addr_vtable;
    s_addr_gp_hmd = addr_gp_hmd;

    /* On virtualized non-hardware devices, _device_supports_variable_rate_rasterization
     * unconditionally caches true, causing wakeboardd to enable VRR foveation without an
     * inverse warper in _rt_monocular_composite_encode_and_commit (shrinking each eye to
     * a top-left sub-viewport and magnifying the foveal center ~2x). Pre-seed its cached
     * dispatch_once state to false for rectilinear full-viewport 1920x1200-per-eye SBS. */
    uintptr_t addr_vrr_fn = vp_find_image_symbol(
        main_hdr, main_slide, "_device_supports_variable_rate_rasterization");
    bool vrr_disabled_globally = false;
    if (addr_vrr_fn != 0) {
        uintptr_t vrr_once_addr = 0;
        uintptr_t vrr_val_addr = 0;
        if (vp_decode_vrr_fastpath_globals((const uint32_t *)addr_vrr_fn, addr_vrr_fn,
                                           &vrr_once_addr, &vrr_val_addr)) {
            *(uint8_t *)vrr_val_addr = 0u;
            atomic_store_explicit((_Atomic(intptr_t) *)vrr_once_addr, ~(intptr_t)0, memory_order_release);
            vrr_disabled_globally = true;
        }
    }

    s_orig_layerCapabilities = (id (*)(id, SEL))method_setImplementation(
        props_m, (IMP)vp_hook_WBDHeadsetProperties_layerCapabilities);
    if (props_cfg_m) {
        s_orig_layerConfiguration = (id (*)(id, SEL))method_setImplementation(
            props_cfg_m, (IMP)vp_hook_WBDHeadsetProperties_layerConfiguration);
    }

    if (!vp_try_install_heap_vtable()) {
        pthread_t tid;
        if (pthread_create(&tid, NULL, vp_wakeboard_vtable_watcher, NULL) == 0) {
            pthread_detach(tid);
        }
    }

    vp_xr_log("prepared V201HMD shadow vtable (disk=%d vrr_off=%d cfg_hook=%d) & swizzled WBDHeadsetProperties",
              (int)have_disk_words, (int)vrr_disabled_globally, props_cfg_m != NULL);
}

/* MARK: - backboardd (RealitySimulation RSSimulatedHeadset) Hooks */

typedef struct {
    simd_float4 position;
    simd_float4 orientation;
} vp_re_pose_f;

_Static_assert(sizeof(vp_re_pose_f) == 32, "vp_re_pose_f must be 32 bytes");

#define VP_AT_TIME_POSE_CACHE_SLOTS 4u

typedef struct {
    bool valid;
    double at_time_s;
    vphone_openxr_pose_packet_t pkt;
    float head_q[4];
} vp_at_time_pose_cache_entry_t;

static atomic_bool s_backboard_swizzled = false;
static atomic_bool s_driver_swizzled = false;
static ptrdiff_t s_hmd_pose_ivar_offset = 0;
static bool s_has_captured_base_pos = false;
static simd_float4 s_base_pos = { 0.0f, 0.0f, 0.0f, 0.0f };
static bool s_was_xr_pose_active = false;
static vphone_openxr_pose_packet_t s_last_valid_xr_pkt;
static float s_last_valid_head_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
static pthread_mutex_t s_headset_pose_lock = PTHREAD_MUTEX_INITIALIZER;
static vp_at_time_pose_cache_entry_t s_at_time_pose_cache[VP_AT_TIME_POSE_CACHE_SLOTS];
static uint32_t s_at_time_pose_cursor = 0u;

typedef void *(*vp_fn_re_transform_comp_type_t)(void);
typedef void *(*vp_fn_re_entity_get_or_add_comp_t)(void *entity, void *comp_type);
typedef void (*vp_fn_re_transform_set_world_pose_t)(void *transform_comp, vp_re_pose_f pose);

static vp_fn_re_transform_comp_type_t s_re_transform_comp_type = NULL;
static vp_fn_re_entity_get_or_add_comp_t s_re_entity_get_or_add_comp = NULL;
static vp_fn_re_transform_set_world_pose_t s_re_transform_set_world_pose = NULL;

static void (*s_orig_driver_headsetDidUpdate)(id, SEL, id, id) = NULL;
static SEL s_sel_naturalInputController = NULL;
static SEL s_sel_leftHand = NULL;
static SEL s_sel_rightHand = NULL;
static SEL s_sel_indexFinger = NULL;
static SEL s_sel_thumb = NULL;
static SEL s_sel_palm = NULL;
static SEL s_sel_setActive = NULL;
static SEL s_sel_setPinched = NULL;
static bool s_hand_driven_by_xr[2] = { false, false };
static bool s_hand_prev_pinched[2] = { false, false };
static bool s_hand_logged_once[2] = { false, false };

static void vp_reset_at_time_pose_cache_locked(void) {
    memset(s_at_time_pose_cache, 0, sizeof(s_at_time_pose_cache));
    s_at_time_pose_cursor = 0u;
}

static SEL s_sel_setHMDPose = NULL;
static void (*s_orig_setHMDPose)(id, SEL, vp_re_pose_f) = NULL;
static bool (*s_orig_getPose_update)(id, SEL, id, double, bool) = NULL;
static void (*s_orig_applyLocalTranslation)(id, SEL, simd_float4) = NULL;
static void (*s_orig_applyWorldTranslation)(id, SEL, simd_float4) = NULL;

static void vp_capture_base_pos_if_needed(id self) {
    if (s_has_captured_base_pos || s_hmd_pose_ivar_offset == 0 || !self) {
        return;
    }
    const vp_re_pose_f *cur = (const vp_re_pose_f *)((const uint8_t *)self + s_hmd_pose_ivar_offset);
    s_base_pos = (simd_float4){ cur->position[0], cur->position[1], cur->position[2], 0.0f };
    s_has_captured_base_pos = true;
    vp_xr_log("captured RSSimulatedHeadset base position (%.3f, %.3f, %.3f)",
              s_base_pos[0], s_base_pos[1], s_base_pos[2]);
}

typedef enum {
    VP_XR_PACKET_INACTIVE = 0,
    VP_XR_PACKET_ACTIVE = 1,
    VP_XR_PACKET_CONTENDED = 2,
} vp_xr_packet_status_t;

/* CoreRE's _REConvertPoseToMatrix4x4F uses the exact same right-handed Hamilton
 * world_T_camera convention (+X right, +Y up, -Z forward) as OpenXR, so normalized
 * OpenXR head_quat passes directly into RSSimulatedHeadset setHMDPose:. */
static vp_xr_packet_status_t vp_fetch_active_xr_packet(vphone_openxr_pose_packet_t *out_pkt,
                                                       float out_head_q[4]) {
    const vphone_openxr_shm_t *shm = vp_xr_get_shm();
    if (!shm) {
        return VP_XR_PACKET_INACTIVE;
    }
    if (!vphone_openxr_shm_read(shm, out_pkt)) {
        const _Atomic uint64_t *seq_ptr = (const _Atomic uint64_t *)&shm->seq;
        uint64_t cur_seq = atomic_load_explicit(seq_ptr, memory_order_acquire);
        if (cur_seq != 0ull && (cur_seq & 1ull) != 0ull) {
            /* Writer vCPU was preempted mid-seqlock update; hold last valid pose
             * instead of snapping RSSimulatedHeadset to neutral identity for 1 frame. */
            return VP_XR_PACKET_CONTENDED;
        }
        return VP_XR_PACKET_INACTIVE;
    }
    const uint32_t need = VPHONE_OPENXR_FLAG_SESSION_ACTIVE | VPHONE_OPENXR_FLAG_POSE_VALID;
    if ((out_pkt->flags & need) != need) {
        return VP_XR_PACKET_INACTIVE;
    }
    if (!vphone_openxr_pos_valid(out_pkt->head_pos) ||
        !vphone_openxr_quat_normalize(out_pkt->head_quat, out_head_q)) {
        return VP_XR_PACKET_INACTIVE;
    }
    return VP_XR_PACKET_ACTIVE;
}

/* The last pose goes on for a second when none can be read. With none at all the head looks straight ahead: somebody who looked into their lap saw the
 * Home View before them for one picture. Under s_headset_pose_lock. */
#define VP_XR_POSE_HOLD_NS 1000000000ull
static uint64_t s_last_valid_xr_ns = 0ull;
static bool vp_hold_last_pose(vp_xr_packet_status_t status) {
    if (status == VP_XR_PACKET_ACTIVE) {
        s_last_valid_xr_ns = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        return false;
    }
    return s_was_xr_pose_active && (status == VP_XR_PACKET_CONTENDED || clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - s_last_valid_xr_ns < VP_XR_POSE_HOLD_NS);
}

static bool vp_hook_RSSimulatedHeadset_getPose_update(id self,
                                                      SEL _cmd,
                                                      id pose_obj,
                                                      double at_time,
                                                      bool update_state) {
    const axrpuck_places_t *places = vp_places();
    if (places && places->mode) vp_depth_install();
    pthread_mutex_lock(&s_headset_pose_lock);
    vp_capture_base_pos_if_needed(self);

    vphone_openxr_pose_packet_t pkt;
    float hq[4];
    vp_xr_packet_status_t status = vp_fetch_active_xr_packet(&pkt, hq);
    if (vp_hold_last_pose(status)) {
        pkt = s_last_valid_xr_pkt;
        memcpy(hq, s_last_valid_head_q, sizeof(hq));
        status = VP_XR_PACKET_ACTIVE;
    }
    if (status == VP_XR_PACKET_ACTIVE) {
        /* Freeze the pose latched for a given frame presentation time `at_time` so all
         * 2-4 intra-tick RealitySimulation queries (camera render latch, gaze raycast,
         * hit-testing, end-of-tick update) see the exact same quaternion regardless of
         * guest CPU load spikes between the start and end of the tick. */
        if (isfinite(at_time) && at_time > 0.0) {
            bool matched_cached = false;
            for (uint32_t i = 0u; i < VP_AT_TIME_POSE_CACHE_SLOTS; i++) {
                const vp_at_time_pose_cache_entry_t *e = &s_at_time_pose_cache[i];
                if (e->valid &&
                    e->pkt.recenter_serial == pkt.recenter_serial &&
                    fabs(e->at_time_s - at_time) <= 1e-5) {
                    pkt = e->pkt;
                    memcpy(hq, e->head_q, sizeof(hq));
                    matched_cached = true;
                    break;
                }
            }
            if (!matched_cached) {
                vp_at_time_pose_cache_entry_t *dst =
                    &s_at_time_pose_cache[(s_at_time_pose_cursor++) % VP_AT_TIME_POSE_CACHE_SLOTS];
                dst->valid = true;
                dst->at_time_s = at_time;
                dst->pkt = pkt;
                memcpy(dst->head_q, hq, sizeof(dst->head_q));
            }
        }
        s_last_valid_xr_pkt = pkt;
        memcpy(s_last_valid_head_q, hq, sizeof(s_last_valid_head_q));
        vp_re_pose_f hmd_pose;
        hmd_pose.position = s_base_pos + (simd_float4){ pkt.head_pos[0], pkt.head_pos[1], pkt.head_pos[2], 0.0f };
        hmd_pose.orientation = (simd_float4){ hq[0], hq[1], hq[2], hq[3] };
        if (s_orig_setHMDPose) {
            s_orig_setHMDPose(self, s_sel_setHMDPose, hmd_pose);
        }
        vphone_openxr_latched_shm_t *latched_shm = vp_xr_get_latched_shm_rw();
        if (latched_shm) {
            vphone_openxr_latched_write(latched_shm, pkt.host_timestamp_ns, pkt.recenter_serial, hq);
            if (update_state && isfinite(at_time) && at_time > 0.0) {
                vphone_openxr_latched_ring_record(
                    latched_shm,
                    at_time,
                    pkt.host_timestamp_ns,
                    pkt.recenter_serial,
                    VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE,
                    hq);
            }
        }
        if (!s_was_xr_pose_active) {
            s_was_xr_pose_active = true;
            vp_xr_log("OpenXR 3DoF pose streaming active in RSSimulatedHeadset");
        }
    } else if (s_was_xr_pose_active) {
        s_was_xr_pose_active = false;
        vp_reset_at_time_pose_cache_locked();
        if (s_orig_setHMDPose) {
            vp_re_pose_f reset_pose;
            reset_pose.position = s_base_pos;
            reset_pose.orientation = (simd_float4){ 0.0f, 0.0f, 0.0f, 1.0f };
            s_orig_setHMDPose(self, s_sel_setHMDPose, reset_pose);
        }
        vp_xr_log("OpenXR 3DoF pose streaming ended; restored neutral headset pose");
    }
    pthread_mutex_unlock(&s_headset_pose_lock);

    return s_orig_getPose_update(self, _cmd, pose_obj, at_time, update_state);
}

static void vp_hook_RSSimulatedHeadset_applyLocalTranslation(id self, SEL _cmd, simd_float4 delta) {
    vp_capture_base_pos_if_needed(self);
    s_orig_applyLocalTranslation(self, _cmd, delta);
    if (s_hmd_pose_ivar_offset != 0 && self) {
        const vp_re_pose_f *cur = (const vp_re_pose_f *)((const uint8_t *)self + s_hmd_pose_ivar_offset);
        s_base_pos = (simd_float4){ cur->position[0], cur->position[1], cur->position[2], 0.0f };
    }
}

static void vp_hook_RSSimulatedHeadset_applyWorldTranslation(id self, SEL _cmd, simd_float4 delta) {
    vp_capture_base_pos_if_needed(self);
    s_base_pos += (simd_float4){ delta[0], delta[1], delta[2], 0.0f };
    s_orig_applyWorldTranslation(self, _cmd, delta);
}

static void vp_compute_hand_entity_poses(simd_float4 base_pos,
                                         const vphone_openxr_hand_t *hd,
                                         bool is_right_hand,
                                         vp_re_pose_f *out_index_pose,
                                         vp_re_pose_f *out_thumb_pose,
                                         vp_re_pose_f *out_palm_pose) {
    float idx_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    float thm_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    float plm_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    (void)vphone_openxr_quat_normalize(hd->index_tip_quat, idx_q);
    (void)vphone_openxr_quat_normalize(hd->thumb_tip_quat, thm_q);
    (void)vphone_openxr_quat_normalize(hd->palm_quat, plm_q);

    simd_float4 idx_pos = base_pos + (simd_float4){
        hd->index_tip_pos[0], hd->index_tip_pos[1], hd->index_tip_pos[2], 0.0f
    };
    simd_float4 plm_pos = base_pos + (simd_float4){
        hd->palm_pos[0], hd->palm_pos[1], hd->palm_pos[2], 0.0f
    };

    bool pinched = ((hd->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) != 0u);
    simd_float4 thm_pos;
    if (pinched) {
        /* Snap thumb tip to index tip for deterministic 0-mm pinch recognition in
         * RCPHandEventProvider (PinchAlgorithm == 0). */
        thm_pos = idx_pos;
    } else {
        simd_float4 raw_thm = base_pos + (simd_float4){
            hd->thumb_tip_pos[0], hd->thumb_tip_pos[1], hd->thumb_tip_pos[2], 0.0f
        };
        simd_float4 delta = raw_thm - idx_pos;
        float dist_sq = delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2];
        const float min_open_sep = 0.050f;
        if (dist_sq < min_open_sep * min_open_sep) {
            if (dist_sq > 1e-8f) {
                float scale = min_open_sep / sqrtf(dist_sq);
                thm_pos = idx_pos + (simd_float4){
                    delta[0] * scale, delta[1] * scale, delta[2] * scale, 0.0f
                };
            } else {
                float dx = is_right_hand ? -min_open_sep : +min_open_sep;
                thm_pos = idx_pos + (simd_float4){ dx, 0.0f, 0.0f, 0.0f };
            }
        } else {
            thm_pos = raw_thm;
        }
    }

    out_index_pose->position = idx_pos;
    out_index_pose->orientation = (simd_float4){ idx_q[0], idx_q[1], idx_q[2], idx_q[3] };
    out_thumb_pose->position = thm_pos;
    out_thumb_pose->orientation = (simd_float4){ thm_q[0], thm_q[1], thm_q[2], thm_q[3] };
    out_palm_pose->position = plm_pos;
    out_palm_pose->orientation = (simd_float4){ plm_q[0], plm_q[1], plm_q[2], plm_q[3] };
}

static void vp_set_re_entity_world_pose(void *entity, vp_re_pose_f pose) {
    if (!entity || !s_re_transform_comp_type || !s_re_entity_get_or_add_comp ||
        !s_re_transform_set_world_pose) {
        return;
    }
    void *comp_type = s_re_transform_comp_type();
    if (!comp_type) {
        return;
    }
    void *transform = s_re_entity_get_or_add_comp(entity, comp_type);
    if (!transform) {
        return;
    }
    s_re_transform_set_world_pose(transform, pose);
}

#include "AxrpuckHandMenu.h"
#include "AxrpuckOrigin.h"
#include "AxrpuckCursor.h"
#include "AxrpuckReach.h"
#include "AxrpuckHandOver.h"

static void vp_update_simulated_hands(id driver) {
    if (!driver || !s_sel_naturalInputController || !s_re_transform_set_world_pose) {
        return;
    }

    pthread_mutex_lock(&s_headset_pose_lock);
    bool has_base = s_has_captured_base_pos;
    simd_float4 base_pos = s_base_pos;
    vphone_openxr_pose_packet_t pkt;
    float hq[4];
    vp_xr_packet_status_t status = vp_fetch_active_xr_packet(&pkt, hq);
    if (vp_hold_last_pose(status)) {
        pkt = s_last_valid_xr_pkt;
        memcpy(hq, s_last_valid_head_q, sizeof(hq));
        status = VP_XR_PACKET_ACTIVE;
    }
    pthread_mutex_unlock(&s_headset_pose_lock);

    if (!has_base) {
        return;
    }

    id nic = ((id (*)(id, SEL))objc_msgSend)(driver, s_sel_naturalInputController);
    if (!nic) {
        return;
    }

    bool hands_valid = (status == VP_XR_PACKET_ACTIVE) &&
                       ((pkt.flags & VPHONE_OPENXR_FLAG_HANDS_VALID) != 0u);

    bool followed[2] = { false, false };
    vp_re_pose_f tips[2][3];
    void *parts[2][3] = { { NULL } };
    for (size_t h = 0u; h < 2u; h++) {
        id hand_provider = ((id (*)(id, SEL))objc_msgSend)(
            nic, (h == VPHONE_OPENXR_HAND_LEFT) ? s_sel_leftHand : s_sel_rightHand);
        if (!hand_provider) {
            continue;
        }
        vphone_openxr_hand_t told = pkt.hands[h];
        const vphone_openxr_hand_t *hd = &told;
        bool tracked = hands_valid &&
                       ((hd->flags & VPHONE_OPENXR_HAND_FLAG_TRACKED) != 0u) &&
                       vphone_openxr_pos_valid(hd->index_tip_pos) &&
                       vphone_openxr_pos_valid(hd->thumb_tip_pos) &&
                       vphone_openxr_pos_valid(hd->palm_pos);

        followed[h] = tracked;
        vp_hand_menu_press((int)h, tracked, &told);
        if (tracked) {
            bool pinched = ((hd->flags & VPHONE_OPENXR_HAND_FLAG_PINCHED) != 0u);
            if (!s_hand_driven_by_xr[h]) {
                ((void (*)(id, SEL, bool))objc_msgSend)(hand_provider, s_sel_setActive, true);
                s_hand_driven_by_xr[h] = true;
                s_hand_prev_pinched[h] = !pinched;
                if (!s_hand_logged_once[h]) {
                    s_hand_logged_once[h] = true;
                    vp_xr_log("OpenXR %s hand tracking active in RSHandEventProvider",
                              h == VPHONE_OPENXR_HAND_LEFT ? "left" : "right");
                }
            }
            if (pinched != s_hand_prev_pinched[h]) {
                ((void (*)(id, SEL, bool))objc_msgSend)(hand_provider, s_sel_setPinched, pinched);
                s_hand_prev_pinched[h] = pinched;
            }
            vp_re_pose_f idx_pose, thm_pose, plm_pose;
            vp_compute_hand_entity_poses(
                base_pos, hd, h == VPHONE_OPENXR_HAND_RIGHT, &idx_pose, &thm_pose, &plm_pose);
            vp_reach(driver, (int)h, pinched, base_pos.xyz + (simd_float3){ pkt.head_pos[0], pkt.head_pos[1], pkt.head_pos[2] }, &idx_pose, &thm_pose, &plm_pose);
            s_menu.aside[h] = vp_hand_menu_aside(s_menu.aside[h], s_menu.hand[h].state, pinched);
            if (s_menu.aside[h]) { idx_pose.position.y -= VP_MENU_ASIDE; thm_pose.position.y -= VP_MENU_ASIDE; plm_pose.position.y -= VP_MENU_ASIDE; }

            void *idx_ent = ((void *(*)(id, SEL))objc_msgSend)(hand_provider, s_sel_indexFinger);
            void *thm_ent = ((void *(*)(id, SEL))objc_msgSend)(hand_provider, s_sel_thumb);
            void *plm_ent = ((void *(*)(id, SEL))objc_msgSend)(hand_provider, s_sel_palm);
            vp_set_re_entity_world_pose(idx_ent, idx_pose);
            vp_set_re_entity_world_pose(thm_ent, thm_pose);
            vp_set_re_entity_world_pose(plm_ent, plm_pose);
            tips[h][0] = idx_pose; tips[h][1] = thm_pose; tips[h][2] = plm_pose;
            parts[h][0] = idx_ent; parts[h][1] = thm_ent; parts[h][2] = plm_ent;
        } else if (s_hand_driven_by_xr[h]) {
            s_hand_driven_by_xr[h] = false;
            s_reach[h] = (vp_reach_t){ 0 };
            s_menu.aside[h] = false;
            s_hand_prev_pinched[h] = false;
            ((void (*)(id, SEL, bool))objc_msgSend)(hand_provider, s_sel_setPinched, false);
            ((void (*)(id, SEL, bool))objc_msgSend)(hand_provider, s_sel_setActive, false);
        }
    }
    if (status == VP_XR_PACKET_ACTIVE) {
        vp_hand_menu(driver, base_pos, hq, &pkt, followed);
        /* In the picture in which the palm brings up the menu, too: one picture with the fingertips beside it is a touch, and visionOS holds on to that. */
        for (int h = 0; h < 2; h++) {
            if (!parts[h][0] || s_menu.aside[h] || s_hand_prev_pinched[h] || !vp_hand_menu_aside(false, s_menu.hand[h].state, false)) continue;
            s_menu.aside[h] = true;
            for (int i = 0; i < 3; i++) { tips[h][i].position.y -= VP_MENU_ASIDE; vp_set_re_entity_world_pose(parts[h][i], tips[h][i]); }
        }
    }
}

static void vp_hook_RSSyntheticNaturalInputDriver_headsetDidUpdate(id self,
                                                                   SEL _cmd,
                                                                   id headset,
                                                                   id frame_desc) {
    if (s_orig_driver_headsetDidUpdate) {
        s_orig_driver_headsetDidUpdate(self, _cmd, headset, frame_desc);
    }
    vp_cursor_step(self);
    vp_hand_over_step(self);
    vp_update_simulated_hands(self);
}

static void vp_try_swizzle_natural_input_driver(void) {
    if (atomic_load_explicit(&s_driver_swizzled, memory_order_acquire)) {
        return;
    }
    Class driver_cls = objc_getClass("RSSyntheticNaturalInputDriver");
    if (!driver_cls) {
        return;
    }
    Method m_update = class_getInstanceMethod(
        driver_cls, sel_registerName("headsetDidUpdate:withFrameDescription:"));
    if (!m_update) {
        return;
    }
    vp_fn_re_transform_comp_type_t fn_type =
        (vp_fn_re_transform_comp_type_t)dlsym(RTLD_DEFAULT, "RETransformComponentGetComponentType");
    vp_fn_re_entity_get_or_add_comp_t fn_get_comp =
        (vp_fn_re_entity_get_or_add_comp_t)dlsym(RTLD_DEFAULT, "REEntityGetOrAddComponentByClass");
    vp_fn_re_transform_set_world_pose_t fn_set_pose =
        (vp_fn_re_transform_set_world_pose_t)dlsym(RTLD_DEFAULT, "RETransformComponentSetWorldPose");
    if (!fn_type || !fn_get_comp || !fn_set_pose) {
        return;
    }

    bool expected = false;
    if (!atomic_compare_exchange_strong_explicit(
            &s_driver_swizzled, &expected, true,
            memory_order_acq_rel, memory_order_acquire)) {
        return;
    }

    s_re_transform_comp_type = fn_type;
    s_re_entity_get_or_add_comp = fn_get_comp;
    s_re_transform_set_world_pose = fn_set_pose;

    s_sel_naturalInputController = sel_registerName("naturalInputController");
    s_sel_leftHand = sel_registerName("leftHand");
    s_sel_rightHand = sel_registerName("rightHand");
    s_sel_indexFinger = sel_registerName("indexFinger");
    s_sel_thumb = sel_registerName("thumb");
    s_sel_palm = sel_registerName("palm");
    s_sel_setActive = sel_registerName("setActive:");
    s_sel_setPinched = sel_registerName("setPinched:");

    s_orig_driver_headsetDidUpdate = (void (*)(id, SEL, id, id))method_setImplementation(
        m_update, (IMP)vp_hook_RSSyntheticNaturalInputDriver_headsetDidUpdate);

    vp_xr_log("swizzled RSSyntheticNaturalInputDriver for OpenXR hand tracking");
    vp_gaze_install();
    vp_origin_install();
    vp_reach_install();
}

static void vp_try_swizzle_simulated_headset(void) {
    if (atomic_load_explicit(&s_backboard_swizzled, memory_order_acquire)) {
        return;
    }
    Class cls = objc_getClass("RSSimulatedHeadset");
    if (!cls) {
        return;
    }
    bool expected = false;
    if (!atomic_compare_exchange_strong_explicit(
            &s_backboard_swizzled, &expected, true,
            memory_order_acq_rel, memory_order_acquire)) {
        return;
    }

    Ivar pose_ivar = class_getInstanceVariable(cls, "_hmdPose");
    if (pose_ivar) {
        s_hmd_pose_ivar_offset = ivar_getOffset(pose_ivar);
    }

    s_sel_setHMDPose = sel_registerName("setHMDPose:");
    Method m_set = class_getInstanceMethod(cls, s_sel_setHMDPose);
    if (m_set) {
        s_orig_setHMDPose = (void (*)(id, SEL, vp_re_pose_f))method_getImplementation(m_set);
    }

    Method m_get = class_getInstanceMethod(cls, sel_registerName("getPose:atTime:updateInternalState:"));
    if (m_get) {
        s_orig_getPose_update = (bool (*)(id, SEL, id, double, bool))method_setImplementation(
            m_get, (IMP)vp_hook_RSSimulatedHeadset_getPose_update);
    }

    Method m_local_tr = class_getInstanceMethod(cls, sel_registerName("applyLocalTranslation:"));
    if (m_local_tr) {
        s_orig_applyLocalTranslation = (void (*)(id, SEL, simd_float4))method_setImplementation(
            m_local_tr, (IMP)vp_hook_RSSimulatedHeadset_applyLocalTranslation);
    }

    Method m_world_tr = class_getInstanceMethod(cls, sel_registerName("applyWorldTranslation:"));
    if (m_world_tr) {
        s_orig_applyWorldTranslation = (void (*)(id, SEL, simd_float4))method_setImplementation(
            m_world_tr, (IMP)vp_hook_RSSimulatedHeadset_applyWorldTranslation);
    }

    vp_xr_log("swizzled RSSimulatedHeadset (ivar_off=0x%zx getPose=%d)",
              (size_t)s_hmd_pose_ivar_offset, m_get != NULL);
}

/* MARK: - backboardd's own rate */

/* backboardd (RealitySimulation) draws at the panel's full rate or at half of it, by what it expects a picture to take: from the start of its
 * work to the GPU's end, plus some of the scatter, against one refresh. This only tells what it goes by; it changes nothing. */
static id s_render_loop;
static void (*s_orig_startWithDelegate)(id, SEL, id);
static ptrdiff_t s_pace_offset[4]; /* _frameTimeEstimator, _pacingWaitTimeEstimator, _baseFrameDuration, _compositorTargetFrameDuration */

static void *vp_pace_reporter(void *unused) {
    (void)unused;
    pthread_setname_np("axrpuck.pace");
    const SEL describe = sel_registerName("currentPacingDescription"), utf8 = sel_registerName("UTF8String");
    double sum[4] = {0};
    char states[96] = "", last[32] = "";
    unsigned samples = 0;
    /* The log stream costs enough to change the rate. So the last six minutes are told with each new one: switch it off, wait, switch it on. */
    char past[36][20] = {{0}}, told[sizeof past + 1];
    unsigned full = 0, reports = 0;
    for (;;) {
        sleep(1);
        const uint8_t *loop = (const uint8_t *)s_render_loop;
        const double *frame = *(const double *const *)(loop + s_pace_offset[0]), *slack = *(const double *const *)(loop + s_pace_offset[1]);
        if (!frame || !slack) continue;
        sum[0] += frame[0];             /* the filter's estimate, and at 0x18 its variance */
        sum[1] += sqrt(fabs(frame[3]));
        sum[2] += slack[0];
        sum[3] += sqrt(fabs(slack[3]));
        full += *(const double *)(loop + s_pace_offset[3]) < 1.5 * *(const double *)(loop + s_pace_offset[2]);
        void *pool = objc_autoreleasePoolPush();
        id text = ((id (*)(id, SEL))objc_msgSend)(s_render_loop, describe);
        const char *state = text ? ((const char *(*)(id, SEL))objc_msgSend)(text, utf8) : NULL;
        if (state && strncmp(state, last, sizeof last - 1) != 0) {
            strlcpy(last, state, sizeof last);
            if (states[0]) strlcat(states, " > ", sizeof states);
            strlcat(states, last, sizeof states);
        }
        objc_autoreleasePoolPop(pool);
        if (++samples < 10) continue;
        os_log_error(OS_LOG_DEFAULT, "axrpuckxr: pace: picture %.2f ms +- %.2f, wait %.2f ms +- %.2f, refresh %.2f, target %.2f ms; %{public}s",
                     sum[0] * 100.0, sum[1] * 100.0, sum[2] * 100.0, sum[3] * 100.0, *(const double *)(loop + s_pace_offset[2]) * 1e3,
                     *(const double *)(loop + s_pace_offset[3]) * 1e3, states[0] ? states : last);
        snprintf(past[reports++ % 36], sizeof past[0], " %.1f/%.1f/%u", sum[0] * 100.0, sum[2] * 100.0, full);
        for (unsigned part = 0; part < 36; part += 12) {   /* the log cuts longer lines off */
            told[0] = 0;
            for (unsigned i = part; i < part + 12; ++i) strlcat(told, past[(reports + i) % 36], sizeof told);
            os_log_error(OS_LOG_DEFAULT, "axrpuckxr: pace of 6 minutes at %llu s, part %u of 3, picture ms/wait ms/seconds of 10 at full rate:%{public}s",
                         clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000000000ull, part / 12 + 1, told);
        }
        full = 0;
        memset(sum, 0, sizeof sum);
        samples = 0;
        states[0] = 0;
        last[0] = 0;
    }
    return NULL;
}

static void vp_hook_RSXRRenderLoop_start(id self, SEL _cmd, id delegate) {
    s_orig_startWithDelegate(self, _cmd, delegate);
    if (s_render_loop) return;
    s_render_loop = objc_retain(self);
    pthread_t thread;
    if (pthread_create(&thread, NULL, vp_pace_reporter, NULL) == 0) pthread_detach(thread);
}

static void vp_try_watch_pace(void) {
    static atomic_bool done;
    Class cls = objc_getClass("RSXRRenderLoop");
    if (!cls || atomic_exchange(&done, true)) return;
    static const char *const names[4] = {"_frameTimeEstimator", "_pacingWaitTimeEstimator", "_baseFrameDuration", "_compositorTargetFrameDuration"};
    for (size_t i = 0; i < 4; i++) {
        Ivar ivar = class_getInstanceVariable(cls, names[i]);
        if (!ivar) {vp_xr_log("pace: no %s", names[i]); return;}
        s_pace_offset[i] = ivar_getOffset(ivar);
    }
    Method start = class_getInstanceMethod(cls, sel_registerName("startWithDelegate:"));
    if (!start || !class_getInstanceMethod(cls, sel_registerName("currentPacingDescription"))) {vp_xr_log("pace: no methods"); return;}
    s_orig_startWithDelegate = (void (*)(id, SEL, id))method_getImplementation(start);
    method_setImplementation(start, (IMP)vp_hook_RSXRRenderLoop_start);
}

/* MARK: - Drawing on a thread of its own */

/* RealityKit simulates and draws one after the other on one thread unless RealitySimulation's MultithreadedRenderingEnabled is set, which it
 * is not by default. Here the two together take longer than a refresh while other cores idle. re-mt=0 leaves it as Apple has it. */
static bool vp_draw_apart(void) {
    static int apart = -1;
    if (apart < 0) {
        char args[1024] = "";
        size_t size = sizeof args - 1;
        const int refused = sysctlbyname("kern.bootargs", args, &size, NULL, 0) ? errno : 0;
        apart = strstr(args, "re-mt=0") == NULL;
        vp_xr_log("drawing on a thread of its own: %s (boot arguments: %s)", apart ? "yes" : "no", refused ? strerror(refused) : "read");
    }
    return apart;
}

static bool vp_hook_multithreaded(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return true;
}

/* The drawing thread ends and starts the render loop's deadline interval when it takes its head pose, which only a member of that workgroup
 * may do. visionOS 27.2.1 hands it no workgroup to join (the check-in's _workgroup is always nil), so it joins the loop's here. */
static void (*s_orig_getHeadPosePostEncoding)(id, SEL, id *, id *, id *);
static ptrdiff_t s_checkin_parent, s_loop_interval;

static void vp_hook_getHeadPosePostEncoding(id self, SEL _cmd, id *main, id *environment, id *recording) {
    static _Thread_local bool asked;
    static _Thread_local os_workgroup_join_token_s token; /* these threads never leave */
    if (!asked) {
        const uint8_t *loop = *(const uint8_t *const *)((const uint8_t *)self + s_checkin_parent);
        os_workgroup_t interval = loop ? *(const os_workgroup_t *)(loop + s_loop_interval) : NULL;
        if (interval) {
            asked = true;
            const int refused = os_workgroup_join(interval, &token); /* EALREADY on the simulation's thread, which joined at its start */
            vp_xr_log("drawing thread joins the deadline's workgroup: %s", refused ? strerror(refused) : "yes");
        }
    }
    s_orig_getHeadPosePostEncoding(self, _cmd, main, environment, recording);
}

static void vp_try_draw_apart(void) {
    static atomic_bool done;
    Class settings = objc_getClass("RSUserSettings"), checkin = objc_getClass("RSXRRenderThreadCheckin"), loop = objc_getClass("RSXRRenderLoop");
    if (!settings || !checkin || !loop || atomic_exchange(&done, true) || !vp_draw_apart()) return;
    Method enabled = class_getInstanceMethod(settings, sel_registerName("isMultithreadedRenderingEnabled"));
    Method pose = class_getInstanceMethod(checkin, sel_registerName("getHeadPosePostEncoding:environmentPose:recordingPose:"));
    Ivar parent = class_getInstanceVariable(checkin, "_parent"), interval = class_getInstanceVariable(loop, "_renderingInterval");
    if (!enabled || !pose || !parent || !interval) {vp_xr_log("drawing apart: not this RealitySimulation"); return;}
    s_checkin_parent = ivar_getOffset(parent);
    s_loop_interval = ivar_getOffset(interval);
    s_orig_getHeadPosePostEncoding = (void (*)(id, SEL, id *, id *, id *))method_getImplementation(pose);
    method_setImplementation(pose, (IMP)vp_hook_getHeadPosePostEncoding);
    method_setImplementation(enabled, (IMP)vp_hook_multithreaded);
}

static void vp_backboard_image_added(const struct mach_header *mh, intptr_t vmaddr_slide) {
    (void)mh;
    (void)vmaddr_slide;
    vp_try_swizzle_simulated_headset();
    vp_try_swizzle_natural_input_driver();
    vp_try_watch_pace();
    vp_try_draw_apart();
}

static void vp_init_backboardd(void) {
    /* Before the GPU driver's first commit: with drawing on its own thread, the simulation's place in the GPU's queue for the next picture
     * must not hold back the end of this one (NativeMetal reads this). */
    if (vp_draw_apart()) setenv("NATIVE_METAL_RESERVATIONS_PER_THREAD", "1", 0);
    /* Always: without a live head pose in the shared memory (userspace/glassesd clears it when it starts) the hooks change nothing. */
    vp_try_swizzle_simulated_headset();
    vp_try_swizzle_natural_input_driver();
    vp_try_watch_pace();
    vp_try_draw_apart();
    if (!atomic_load_explicit(&s_backboard_swizzled, memory_order_acquire) ||
        !atomic_load_explicit(&s_driver_swizzled, memory_order_acquire)) {
        _dyld_register_func_for_add_image(vp_backboard_image_added);
    }
}

/* MARK: - Constructor */

#ifndef VP_VISIONOS_XR_TESTING
__attribute__((constructor))
static void vp_visionos_xr_init(void) {
    const char *prog = getprogname();
    if (!prog) {
        return;
    }
    if (strcmp(prog, "wakeboardd") == 0) {
        vp_init_wakeboardd();
    } else if (strcmp(prog, "backboardd") == 0) {
        vp_init_backboardd();
    }
}
#endif

int vphone_visionosxr_version(void) {
    return 1;
}
