// SPDX-License-Identifier: BSD-2-Clause-Patent
// axrpuck: the board side of NativeLegacyDisplay's optional GPU and display-controller hooks, for a board with neither.
//
// NativeLegacyDisplay declares these weak_import and tests their addresses, but the kernel is one static link that
// rejects undefined references, weak or not (xnu27: 10 undefined). On sheng they come from Adreno740 (fences, display
// watch), ShengUfs (DPU stage-1 window) and the GPU trace ring. Here each one reports the absent hardware:
//   - the GPU is idle: no command was ever submitted, so every fence query is known and complete (submitted = retired
//     = 0). The display then retires CPU-copied frames at once, as its own no-GPU branch does;
//   - no display wake interrupt or watch exists;
//   - the DPU window is not ready (state bit 31 clear), so direct scanout never starts and nothing is mapped;
//   - GPU tracing is off.
#include <stdint.h>

struct NativeAdrenoSurfaceFenceInfo {
    uint32_t global_submitted;
    uint32_t global_retired;
    uint32_t ring_done[2];
    uint32_t surf_target[2];
    uint32_t recovery_epoch;
    uint32_t detail_state;
    uint32_t flags;
};

extern "C" {
bool native_adreno_fences(uint32_t *submitted, uint32_t *retired) {
    *submitted = 0;
    *retired = 0;
    return true;
}
bool native_adreno_fences_detail(uint32_t *submitted, uint32_t *retired, uint32_t *detail) {
    *submitted = 0;
    *retired = 0;
    detail[0] = 0;
    detail[1] = 0;
    detail[2] = 4;  // NativeLegacyDisplay's initial value: no detail
    return true;
}
bool native_adreno_surface_fence(uint64_t, uint64_t, uint64_t, NativeAdrenoSurfaceFenceInfo *info) {
    *info = {};
    info->detail_state = 4;
    info->flags = 1;  // global fallback: the (complete) global fence decides
    return true;
}
void native_adreno_register_display_wake(void (*)(void *), void *) {}
void native_adreno_arm_display_watch(uint32_t, uint32_t, uint32_t, bool) {}
void native_adreno_disarm_display_watch(void) {}
volatile uint32_t native_ufs_dpu_state = 0;
uint32_t native_ufs_dpu_map(unsigned, const uint64_t *, unsigned) { return 0; }
int native_gpu_trace_enabled(void) { return 0; }
void native_gpu_trace_record(uint32_t, uint32_t, const uint64_t *, uint32_t) {}
}
