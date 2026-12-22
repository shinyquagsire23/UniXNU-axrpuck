#ifndef VPHONE_VISIONOS_XR_PACKET_H
#define VPHONE_VISIONOS_XR_PACKET_H

#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VPHONED_OPENXR_VSOCK_PORT 1340
#define VPHONE_OPENXR_SHM_DIRECTORY "/var/mobile/Library/Caches"
#define VPHONE_OPENXR_SHM_PATH "/var/mobile/Library/Caches/vphone-openxr.shm"
/* axrpuck: backboardd writes this one, and its sandbox lets it write only in its own cache directory. */
#define VPHONE_OPENXR_LATCHED_SHM_PATH "/var/mobile/Library/Caches/com.apple.backboardd/vphone-openxr-latched.shm"
#define VPHONE_OPENXR_DAEMON_LOG_PATH "/var/mobile/Library/Caches/vphone-openxr-daemon.log"
#define VPHONE_OPENXR_HOOK_LOG_PATH "/var/mobile/Library/Caches/vphone-visionosxr.log"
#define VPHONE_OPENXR_MARKER_PATH "/usr/lib/vphone-visionos-openxr"
#define VPHONE_OPENXR_SHM_TOTAL_SIZE 4096u

#define VPHONE_OPENXR_MAGIC 0x56505852u /* 'VPXR' */
#define VPHONE_OPENXR_VERSION 2u

#define VPHONE_OPENXR_FRAME_STAMP_MAGIC 0x56505053u /* 'VPPS' */
#define VPHONE_OPENXR_FRAME_STAMP_VERSION 1u
#define VPHONE_OPENXR_FRAME_STAMP_BYTES 40u
#define VPHONE_OPENXR_FRAME_STAMP_PIXELS 10u
#define VPHONE_OPENXR_FRAME_STAMP_MIN_WIDTH (1280u + VPHONE_OPENXR_FRAME_STAMP_PIXELS)
#define VPHONE_OPENXR_FRAME_STAMP_BARCODE_PIXELS (VPHONE_OPENXR_FRAME_STAMP_BYTES * 8u)
#define VPHONE_OPENXR_FRAME_STAMP_BARCODE_BYTES (VPHONE_OPENXR_FRAME_STAMP_BARCODE_PIXELS * 4u)
#define VPHONE_OPENXR_FRAME_STAMP_BARCODE_MIN_WIDTH (1280u + VPHONE_OPENXR_FRAME_STAMP_BARCODE_PIXELS)

#define VPHONE_OPENXR_FLAG_SESSION_ACTIVE (1u << 0)
#define VPHONE_OPENXR_FLAG_POSE_VALID     (1u << 1)
#define VPHONE_OPENXR_FLAG_FOV_VALID      (1u << 2)
#define VPHONE_OPENXR_FLAG_STEREO_ENABLED (1u << 3)
#define VPHONE_OPENXR_FLAG_HANDS_VALID    (1u << 4)

#define VPHONE_OPENXR_HAND_LEFT  0u
#define VPHONE_OPENXR_HAND_RIGHT 1u

#define VPHONE_OPENXR_HAND_FLAG_TRACKED (1u << 0)
#define VPHONE_OPENXR_HAND_FLAG_PINCHED (1u << 1)

/* Factory optical calibration defaults matching XREAL Aura (3840x1200 SBS,
 * 1920x1200 per eye, ~63.0 mm IPD, positive half-angle tangents in
 * CompositorServices order: left, right, top, bottom). */
#define VPHONE_OPENXR_DEFAULT_IPD_M 0.062985f
#define VPHONE_OPENXR_DEFAULT_LEFT_TANGENTS  { 0.5645063f, 0.5575153f, 0.3245050f, 0.3225678f }
#define VPHONE_OPENXR_DEFAULT_RIGHT_TANGENTS { 0.5675276f, 0.5485118f, 0.3256958f, 0.3250767f }

typedef struct __attribute__((aligned(8))) {
    uint32_t flags;             /* +0x00: VPHONE_OPENXR_HAND_FLAG_* */
    float    pinch_distance_m;  /* +0x04: thumb-tip to index-tip distance in meters */
    uint64_t reserved0;         /* +0x08: must be 0 */
    float    index_tip_pos[4];  /* +0x10: (x, y, z, 0) in guest world space (meters) */
    float    index_tip_quat[4]; /* +0x20: (qx, qy, qz, qw) unit quaternion */
    float    thumb_tip_pos[4];  /* +0x30: (x, y, z, 0) in guest world space (meters) */
    float    thumb_tip_quat[4]; /* +0x40: (qx, qy, qz, qw) unit quaternion */
    float    palm_pos[4];       /* +0x50: (x, y, z, 0) in guest world space (meters) */
    float    palm_quat[4];      /* +0x60: (qx, qy, qz, qw) unit quaternion */
} vphone_openxr_hand_t;

_Static_assert(sizeof(vphone_openxr_hand_t) == 112,
               "vphone_openxr_hand_t must be 112 bytes");

typedef struct __attribute__((aligned(8))) {
    uint32_t magic;              /* +0x00: VPHONE_OPENXR_MAGIC */
    uint32_t version;            /* +0x04: VPHONE_OPENXR_VERSION */
    uint32_t flags;              /* +0x08: VPHONE_OPENXR_FLAG_* */
    uint32_t recenter_serial;    /* +0x0c: increments on host recenter */
    uint64_t host_timestamp_ns;  /* +0x10: OpenXR predictedDisplayTime or host monotonic ns */
    float    ipd_meters;         /* +0x18: binocular eye separation in meters */
    uint32_t reserved0;          /* +0x1c: must be 0 */
    float    head_pos[4];        /* +0x20: (x, y, z, 0) right-handed Y-up meters */
    float    head_quat[4];       /* +0x30: (qx, qy, qz, qw) unit quaternion */
    float    eye_pos[2][4];      /* +0x40: eye 0 (L) & eye 1 (R) positions (x, y, z, 0) */
    float    eye_quat[2][4];     /* +0x60: eye 0 (L) & eye 1 (R) orientations (qx, qy, qz, qw) */
    float    eye_tangents[2][4]; /* +0x80: eye 0 (L) & eye 1 (R) positive tangents (L, R, T, B) */
    vphone_openxr_hand_t hands[2]; /* +0xa0: hand 0 (L) & hand 1 (R) tracked joints */
} vphone_openxr_pose_packet_t;

_Static_assert(sizeof(vphone_openxr_pose_packet_t) == 384,
               "vphone_openxr_pose_packet_t must be 384 bytes");

typedef struct __attribute__((aligned(64))) {
    uint64_t seq;                       /* +0x00: even (>0) = valid, odd = writing */
    uint32_t magic;                     /* +0x08: VPHONE_OPENXR_MAGIC */
    uint32_t version;                   /* +0x0c: VPHONE_OPENXR_VERSION */
    vphone_openxr_pose_packet_t packet; /* +0x10..0x18f */
    uint8_t  reserved[112];             /* +0x190..0x1ff */
} vphone_openxr_shm_t;

_Static_assert(sizeof(vphone_openxr_shm_t) == 512,
               "vphone_openxr_shm_t must be 512 bytes");
_Static_assert(sizeof(vphone_openxr_shm_t) <= VPHONE_OPENXR_SHM_TOTAL_SIZE,
               "vphone_openxr_shm_t must fit within VPHONE_OPENXR_SHM_TOTAL_SIZE");

static inline bool vphone_openxr_tangents_valid(const float t[4]) {
    for (int i = 0; i < 4; i++) {
        if (!isfinite(t[i]) || t[i] < 0.05f || t[i] > 10.0f) {
            return false;
        }
    }
    return true;
}

static inline bool vphone_openxr_pos_valid(const float p[4]) {
    for (int i = 0; i < 3; i++) {
        if (!isfinite(p[i]) || fabsf(p[i]) > 1000.0f) {
            return false;
        }
    }
    return true;
}

static inline bool vphone_openxr_quat_normalize(const float in_q[4], float out_q[4]) {
    if (!isfinite(in_q[0]) || !isfinite(in_q[1]) || !isfinite(in_q[2]) || !isfinite(in_q[3])) {
        return false;
    }
    float norm_sq = in_q[0] * in_q[0] + in_q[1] * in_q[1] + in_q[2] * in_q[2] + in_q[3] * in_q[3];
    if (!isfinite(norm_sq) || norm_sq < 1e-6f || norm_sq > 100.0f) {
        return false;
    }
    float inv = 1.0f / sqrtf(norm_sq);
    for (int i = 0; i < 4; i++) {
        out_q[i] = in_q[i] * inv;
    }
    return true;
}

static inline void vphone_openxr_quat_conj(const float in_q[4], float out_q[4]) {
    out_q[0] = -in_q[0];
    out_q[1] = -in_q[1];
    out_q[2] = -in_q[2];
    out_q[3] = +in_q[3];
}

static inline void vphone_openxr_quat_mul(const float a[4], const float b[4], float out_q[4]) {
    const float ax = a[0], ay = a[1], az = a[2], aw = a[3];
    const float bx = b[0], by = b[1], bz = b[2], bw = b[3];
    out_q[0] = aw * bx + ax * bw + ay * bz - az * by;
    out_q[1] = aw * by - ax * bz + ay * bw + az * bx;
    out_q[2] = aw * bz + ax * by - ay * bx + az * bw;
    out_q[3] = aw * bw - ax * bx - ay * by - az * bz;
}

static inline float vphone_openxr_quat_abs_dot(const float a[4], const float b[4]) {
    return fabsf(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
}

/* Extracts a right-handed Hamilton unit quaternion (qx, qy, qz, qw) from the
 * 3x3 rotation columns (c0, c1, c2) of a column-major simd_float4x4 transform
 * (exact inverse of wakeboardd's _rt_hmd_fill_descriptor_layer at layer + 0x250). */
static inline bool vphone_openxr_quat_from_mat3_cols(const float c0[3],
                                                     const float c1[3],
                                                     const float c2[3],
                                                     float out_q[4]) {
    if (!c0 || !c1 || !c2 || !out_q) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        if (!isfinite(c0[i]) || !isfinite(c1[i]) || !isfinite(c2[i])) {
            return false;
        }
    }
    const float r00 = c0[0], r10 = c0[1], r20 = c0[2];
    const float r01 = c1[0], r11 = c1[1], r21 = c1[2];
    const float r02 = c2[0], r12 = c2[1], r22 = c2[2];

    const float det = r00 * (r11 * r22 - r12 * r21) -
                      r01 * (r10 * r22 - r12 * r20) +
                      r02 * (r10 * r21 - r11 * r20);
    if (!isfinite(det) || det < 0.75f || det > 1.25f) {
        return false;
    }

    float q[4];
    const float trace = r00 + r11 + r22;
    if (trace > 0.0f) {
        float s = sqrtf(trace + 1.0f) * 2.0f;
        float inv_s = 1.0f / s;
        q[0] = (r21 - r12) * inv_s;
        q[1] = (r02 - r20) * inv_s;
        q[2] = (r10 - r01) * inv_s;
        q[3] = 0.25f * s;
    } else if (r00 > r11 && r00 > r22) {
        float s = sqrtf(1.0f + r00 - r11 - r22) * 2.0f;
        float inv_s = 1.0f / s;
        q[0] = 0.25f * s;
        q[1] = (r01 + r10) * inv_s;
        q[2] = (r02 + r20) * inv_s;
        q[3] = (r21 - r12) * inv_s;
    } else if (r11 > r22) {
        float s = sqrtf(1.0f + r11 - r00 - r22) * 2.0f;
        float inv_s = 1.0f / s;
        q[0] = (r01 + r10) * inv_s;
        q[1] = 0.25f * s;
        q[2] = (r12 + r21) * inv_s;
        q[3] = (r02 - r20) * inv_s;
    } else {
        float s = sqrtf(1.0f + r22 - r00 - r11) * 2.0f;
        float inv_s = 1.0f / s;
        q[0] = (r02 + r20) * inv_s;
        q[1] = (r12 + r21) * inv_s;
        q[2] = 0.25f * s;
        q[3] = (r10 - r01) * inv_s;
    }
    return vphone_openxr_quat_normalize(q, out_q);
}

static inline void vphone_openxr_shm_write(vphone_openxr_shm_t *shm,
                                           const vphone_openxr_pose_packet_t *pkt) {
    if (!shm || !pkt) {
        return;
    }
    _Atomic uint64_t *seq_ptr = (_Atomic uint64_t *)&shm->seq;
    uint64_t prev = atomic_load_explicit(seq_ptr, memory_order_relaxed);
    uint64_t writing = (prev | 1ull) + 2ull;
    atomic_store_explicit(seq_ptr, writing, memory_order_release);
    atomic_thread_fence(memory_order_seq_cst);

    shm->magic = VPHONE_OPENXR_MAGIC;
    shm->version = VPHONE_OPENXR_VERSION;
    memcpy(&shm->packet, pkt, sizeof(*pkt));

    atomic_store_explicit(seq_ptr, writing + 1ull, memory_order_release);
}

static inline void vphone_openxr_shm_clear_active(vphone_openxr_shm_t *shm) {
    if (!shm) {
        return;
    }
    _Atomic uint64_t *seq_ptr = (_Atomic uint64_t *)&shm->seq;
    uint64_t prev = atomic_load_explicit(seq_ptr, memory_order_relaxed);
    if (prev == 0) {
        return;
    }
    uint64_t writing = (prev | 1ull) + 2ull;
    atomic_store_explicit(seq_ptr, writing, memory_order_release);
    atomic_thread_fence(memory_order_seq_cst);

    shm->packet.flags &= ~(VPHONE_OPENXR_FLAG_SESSION_ACTIVE |
                           VPHONE_OPENXR_FLAG_POSE_VALID |
                           VPHONE_OPENXR_FLAG_HANDS_VALID);
    shm->packet.hands[0].flags = 0u;
    shm->packet.hands[1].flags = 0u;

    atomic_store_explicit(seq_ptr, writing + 1ull, memory_order_release);
}

static inline void vphone_openxr_cpu_relax(void) {
#if defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
    __asm__ volatile("pause" ::: "memory");
#else
    atomic_signal_fence(memory_order_seq_cst);
#endif
}

static inline bool vphone_openxr_shm_read(const vphone_openxr_shm_t *shm,
                                          vphone_openxr_pose_packet_t *out_pkt) {
    if (!shm || !out_pkt) {
        return false;
    }
    const _Atomic uint64_t *seq_ptr = (const _Atomic uint64_t *)&shm->seq;
    for (int attempt = 0; attempt < 64; attempt++) {
        uint64_t s1 = atomic_load_explicit(seq_ptr, memory_order_acquire);
        if (s1 == 0ull) {
            return false;
        }
        if ((s1 & 1ull) != 0ull) {
            vphone_openxr_cpu_relax();
            continue;
        }
        uint32_t magic = shm->magic;
        uint32_t version = shm->version;
        vphone_openxr_pose_packet_t snap;
        memcpy(&snap, &shm->packet, sizeof(snap));
        atomic_thread_fence(memory_order_acquire);
        uint64_t s2 = atomic_load_explicit(seq_ptr, memory_order_acquire);
        if (s1 == s2) {
            if (magic != VPHONE_OPENXR_MAGIC || version != VPHONE_OPENXR_VERSION ||
                snap.magic != VPHONE_OPENXR_MAGIC || snap.version != VPHONE_OPENXR_VERSION) {
                return false;
            }
            *out_pkt = snap;
            return true;
        }
        vphone_openxr_cpu_relax();
    }
    return false;
}

#define VPHONE_OPENXR_LATCHED_RING_SLOTS 64u
#define VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE (1u << 0)
#define VPHONE_OPENXR_LATCHED_AT_TIME_TOLERANCE_S 0.002

typedef struct __attribute__((aligned(8))) {
    uint64_t seq;               /* +0x00: even (>0) = valid, odd = writing */
    double   at_time_s;         /* +0x08: CFTimeInterval passed to getPose:atTime:updateInternalState: */
    uint64_t host_timestamp_ns; /* +0x10: latched OpenXR predictedDisplayTimeNs */
    uint32_t recenter_serial;   /* +0x18: latched host recenter serial */
    uint32_t flags;             /* +0x1c: VPHONE_OPENXR_LATCHED_SLOT_FLAG_* */
    float    head_quat[4];      /* +0x20: latched normalized guest head_quat[4] */
} vphone_openxr_latched_ring_slot_t;

_Static_assert(sizeof(vphone_openxr_latched_ring_slot_t) == 48,
               "vphone_openxr_latched_ring_slot_t must be 48 bytes");

typedef struct __attribute__((aligned(64))) {
    uint64_t seq;               /* +0x00: even (>0) = valid, odd = writing */
    uint32_t magic;             /* +0x08: VPHONE_OPENXR_FRAME_STAMP_MAGIC */
    uint32_t version;           /* +0x0c: VPHONE_OPENXR_FRAME_STAMP_VERSION */
    uint64_t host_timestamp_ns; /* +0x10: latched OpenXR predictedDisplayTimeNs */
    uint32_t recenter_serial;   /* +0x18: latched host recenter serial */
    uint32_t reserved0;         /* +0x1c: 0 */
    float    head_quat[4];      /* +0x20: latched normalized guest head_quat[4] */
    uint64_t ring_write_count;  /* +0x30: monotonic camera-latch write cursor into ring[] */
    uint64_t reserved1;         /* +0x38: 0 */
    vphone_openxr_latched_ring_slot_t ring[VPHONE_OPENXR_LATCHED_RING_SLOTS]; /* +0x40..0xc3f */
} vphone_openxr_latched_shm_t;

_Static_assert(sizeof(vphone_openxr_latched_shm_t) == 3136,
               "vphone_openxr_latched_shm_t must be 3136 bytes");
_Static_assert(sizeof(vphone_openxr_latched_shm_t) <= VPHONE_OPENXR_SHM_TOTAL_SIZE,
               "vphone_openxr_latched_shm_t must fit within VPHONE_OPENXR_SHM_TOTAL_SIZE");

typedef struct __attribute__((packed)) {
    uint32_t magic;             /* +0x00: VPHONE_OPENXR_FRAME_STAMP_MAGIC ('VPPS') */
    uint32_t version;           /* +0x04: VPHONE_OPENXR_FRAME_STAMP_VERSION (1) */
    uint64_t host_timestamp_ns; /* +0x08: latched OpenXR predictedDisplayTimeNs */
    float    head_quat[4];      /* +0x10: latched normalized guest head_quat[4] */
    uint32_t recenter_serial;   /* +0x20: latched host recenter serial */
    uint32_t crc32;             /* +0x24: IEEE CRC32 over bytes 0x00..0x23 */
} vphone_openxr_frame_stamp_t;

_Static_assert(sizeof(vphone_openxr_frame_stamp_t) == 40,
               "vphone_openxr_frame_stamp_t must be 40 bytes (10 BGRA pixels)");

static inline uint32_t vphone_openxr_crc32(const void *data, size_t len) {
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)bytes[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (crc & 1u) ? 0xEDB88320u : 0u;
            crc = (crc >> 1) ^ mask;
        }
    }
    return ~crc;
}

static inline void vphone_openxr_latched_write(vphone_openxr_latched_shm_t *shm,
                                               uint64_t host_timestamp_ns,
                                               uint32_t recenter_serial,
                                               const float head_quat[4]) {
    if (!shm || !head_quat) {
        return;
    }
    _Atomic uint64_t *seq_ptr = (_Atomic uint64_t *)&shm->seq;
    uint64_t prev = atomic_load_explicit(seq_ptr, memory_order_relaxed);
    uint64_t writing = (prev | 1ull) + 2ull;
    atomic_store_explicit(seq_ptr, writing, memory_order_release);
    atomic_thread_fence(memory_order_seq_cst);

    shm->magic = VPHONE_OPENXR_FRAME_STAMP_MAGIC;
    shm->version = VPHONE_OPENXR_FRAME_STAMP_VERSION;
    shm->host_timestamp_ns = host_timestamp_ns;
    shm->recenter_serial = recenter_serial;
    shm->reserved0 = 0u;
    memcpy(shm->head_quat, head_quat, 16);

    atomic_store_explicit(seq_ptr, writing + 1ull, memory_order_release);
}

static inline bool vphone_openxr_latched_read(const vphone_openxr_latched_shm_t *shm,
                                              uint64_t *out_host_timestamp_ns,
                                              uint32_t *out_recenter_serial,
                                              float out_head_quat[4]) {
    if (!shm || !out_host_timestamp_ns || !out_recenter_serial || !out_head_quat) {
        return false;
    }
    const _Atomic uint64_t *seq_ptr = (const _Atomic uint64_t *)&shm->seq;
    for (int attempt = 0; attempt < 64; attempt++) {
        uint64_t s1 = atomic_load_explicit(seq_ptr, memory_order_acquire);
        if (s1 == 0ull) {
            return false;
        }
        if ((s1 & 1ull) != 0ull) {
            vphone_openxr_cpu_relax();
            continue;
        }
        uint32_t magic = shm->magic;
        uint32_t version = shm->version;
        uint64_t ts = shm->host_timestamp_ns;
        uint32_t serial = shm->recenter_serial;
        float q[4];
        memcpy(q, shm->head_quat, 16);
        atomic_thread_fence(memory_order_acquire);
        uint64_t s2 = atomic_load_explicit(seq_ptr, memory_order_acquire);
        if (s1 == s2) {
            if (magic != VPHONE_OPENXR_FRAME_STAMP_MAGIC ||
                version != VPHONE_OPENXR_FRAME_STAMP_VERSION) {
                return false;
            }
            float qnorm[4];
            if (!vphone_openxr_quat_normalize(q, qnorm)) {
                return false;
            }
            *out_host_timestamp_ns = ts;
            *out_recenter_serial = serial;
            memcpy(out_head_quat, qnorm, 16);
            return true;
        }
        vphone_openxr_cpu_relax();
    }
    return false;
}

static inline void vphone_openxr_latched_ring_record(vphone_openxr_latched_shm_t *shm,
                                                     double at_time_s,
                                                     uint64_t host_timestamp_ns,
                                                     uint32_t recenter_serial,
                                                     uint32_t flags,
                                                     const float head_quat[4]) {
    if (!shm || !head_quat || !isfinite(at_time_s) || at_time_s <= 0.0) {
        return;
    }
    _Atomic uint64_t *count_ptr = (_Atomic uint64_t *)&shm->ring_write_count;
    uint64_t cur_count = atomic_load_explicit(count_ptr, memory_order_relaxed);
    uint64_t lookback = cur_count < 4ull ? cur_count : 4ull;
    for (uint64_t k = 1ull; k <= lookback; k++) {
        const vphone_openxr_latched_ring_slot_t *recent =
            &shm->ring[(size_t)((cur_count - k) % (uint64_t)VPHONE_OPENXR_LATCHED_RING_SLOTS)];
        if (isfinite(recent->at_time_s) && fabs(recent->at_time_s - at_time_s) <= 1e-5) {
            /* RealitySimulation queries getPose:atTime:updateInternalState:YES 2-4x across
             * a single tick (0..14 ms) for the same frame presentation time. Preserve the
             * first pose latched for at_time_s so all 64 slots hold 64 distinct frames and
             * late-tick queries never overwrite the camera's rendered quaternion. */
            return;
        }
    }
    uint64_t cursor = atomic_fetch_add_explicit(count_ptr, 1ull, memory_order_relaxed);
    vphone_openxr_latched_ring_slot_t *slot =
        &shm->ring[(size_t)(cursor % (uint64_t)VPHONE_OPENXR_LATCHED_RING_SLOTS)];

    _Atomic uint64_t *slot_seq_ptr = (_Atomic uint64_t *)&slot->seq;
    uint64_t prev_seq = atomic_load_explicit(slot_seq_ptr, memory_order_relaxed);
    uint64_t writing = (prev_seq | 1ull) + 2ull;
    atomic_store_explicit(slot_seq_ptr, writing, memory_order_release);
    atomic_thread_fence(memory_order_seq_cst);

    slot->at_time_s = at_time_s;
    slot->host_timestamp_ns = host_timestamp_ns;
    slot->recenter_serial = recenter_serial;
    slot->flags = flags;
    memcpy(slot->head_quat, head_quat, 16);

    atomic_store_explicit(slot_seq_ptr, writing + 1ull, memory_order_release);
}

static inline bool vphone_openxr_latched_ring_lookup(const vphone_openxr_latched_shm_t *shm,
                                                     double target_presentation_time_s,
                                                     uint64_t *out_host_timestamp_ns,
                                                     uint32_t *out_recenter_serial,
                                                     float out_head_quat[4]) {
    if (!shm || !out_host_timestamp_ns || !out_recenter_serial || !out_head_quat ||
        !isfinite(target_presentation_time_s) || target_presentation_time_s <= 0.0) {
        return false;
    }
    if (shm->magic != VPHONE_OPENXR_FRAME_STAMP_MAGIC ||
        shm->version != VPHONE_OPENXR_FRAME_STAMP_VERSION) {
        return false;
    }

    bool found = false;
    double best_diff = VPHONE_OPENXR_LATCHED_AT_TIME_TOLERANCE_S;
    uint64_t best_seq = 0ull;
    uint64_t best_ts = 0ull;
    uint32_t best_serial = 0u;
    float best_q[4] = { 0.0f, 0.0f, 0.0f, 1.0f };

    for (size_t i = 0u; i < VPHONE_OPENXR_LATCHED_RING_SLOTS; i++) {
        const vphone_openxr_latched_ring_slot_t *slot = &shm->ring[i];
        const _Atomic uint64_t *slot_seq_ptr = (const _Atomic uint64_t *)&slot->seq;
        for (int attempt = 0; attempt < 8; attempt++) {
            uint64_t s1 = atomic_load_explicit(slot_seq_ptr, memory_order_acquire);
            if (s1 == 0ull) {
                break;
            }
            if ((s1 & 1ull) != 0ull) {
                vphone_openxr_cpu_relax();
                continue;
            }
            double slot_t = slot->at_time_s;
            uint64_t slot_ts = slot->host_timestamp_ns;
            uint32_t slot_serial = slot->recenter_serial;
            uint32_t slot_flags = slot->flags;
            float slot_q[4];
            memcpy(slot_q, slot->head_quat, 16);
            atomic_thread_fence(memory_order_acquire);
            uint64_t s2 = atomic_load_explicit(slot_seq_ptr, memory_order_acquire);
            if (s1 != s2) {
                continue;
            }
            if ((slot_flags & VPHONE_OPENXR_LATCHED_SLOT_FLAG_UPDATE_STATE) == 0u ||
                !isfinite(slot_t) || slot_t <= 0.0) {
                break;
            }
            double diff = fabs(slot_t - target_presentation_time_s);
            if (diff <= VPHONE_OPENXR_LATCHED_AT_TIME_TOLERANCE_S &&
                (!found || diff + 1e-7 < best_diff ||
                 (fabs(diff - best_diff) <= 1e-7 && s1 > best_seq))) {
                float qnorm[4];
                if (vphone_openxr_quat_normalize(slot_q, qnorm)) {
                    found = true;
                    best_diff = diff;
                    best_seq = s1;
                    best_ts = slot_ts;
                    best_serial = slot_serial;
                    memcpy(best_q, qnorm, 16);
                }
            }
            break;
        }
    }

    if (!found) {
        return false;
    }
    *out_host_timestamp_ns = best_ts;
    *out_recenter_serial = best_serial;
    memcpy(out_head_quat, best_q, 16);
    return true;
}

static inline void vphone_openxr_frame_stamp_encode(vphone_openxr_frame_stamp_t *out_stamp,
                                                    uint64_t host_timestamp_ns,
                                                    uint32_t recenter_serial,
                                                    const float head_quat[4]) {
    if (!out_stamp || !head_quat) {
        return;
    }
    memset(out_stamp, 0, sizeof(*out_stamp));
    out_stamp->magic = VPHONE_OPENXR_FRAME_STAMP_MAGIC;
    out_stamp->version = VPHONE_OPENXR_FRAME_STAMP_VERSION;
    out_stamp->host_timestamp_ns = host_timestamp_ns;
    memcpy(out_stamp->head_quat, head_quat, 16);
    out_stamp->recenter_serial = recenter_serial;
    out_stamp->crc32 = vphone_openxr_crc32(out_stamp, offsetof(vphone_openxr_frame_stamp_t, crc32));
}

static inline bool vphone_openxr_frame_stamp_verify(const void *bytes40,
                                                    vphone_openxr_frame_stamp_t *out_stamp) {
    if (!bytes40) {
        return false;
    }
    vphone_openxr_frame_stamp_t tmp;
    memcpy(&tmp, bytes40, sizeof(tmp));
    if (tmp.magic != VPHONE_OPENXR_FRAME_STAMP_MAGIC ||
        tmp.version != VPHONE_OPENXR_FRAME_STAMP_VERSION) {
        return false;
    }
    uint32_t expected_crc = vphone_openxr_crc32(&tmp, offsetof(vphone_openxr_frame_stamp_t, crc32));
    if (tmp.crc32 != expected_crc) {
        return false;
    }
    float qnorm[4];
    if (!vphone_openxr_quat_normalize(tmp.head_quat, qnorm)) {
        return false;
    }
    memcpy(tmp.head_quat, qnorm, 16);
    if (out_stamp) {
        *out_stamp = tmp;
    }
    return true;
}

/* Encodes a 40-byte frame stamp into 320 opaque black/white BGRA pixels (1,280 bytes,
 * MSB-first per byte: bit 1 = {0xFF,0xFF,0xFF,0xFF}, bit 0 = {0x00,0x00,0x00,0xFF}).
 * Opaque black and opaque white are exact fixed points of every sRGB/linear/DisplayP3
 * colorspace conversion and alpha premultiplication across paravirtualized display paths. */
static inline void vphone_openxr_frame_stamp_encode_barcode_bgra(
    const vphone_openxr_frame_stamp_t *stamp,
    void *out_bgra1280) {
    if (!stamp || !out_bgra1280) {
        return;
    }
    const uint8_t *src = (const uint8_t *)stamp;
    uint8_t *dst = (uint8_t *)out_bgra1280;
    for (size_t byte_idx = 0; byte_idx < VPHONE_OPENXR_FRAME_STAMP_BYTES; byte_idx++) {
        uint8_t byte_val = src[byte_idx];
        for (size_t bit_idx = 0; bit_idx < 8u; bit_idx++) {
            uint8_t level = ((byte_val >> (7u - bit_idx)) & 1u) ? 0xFFu : 0x00u;
            size_t px_off = (byte_idx * 8u + bit_idx) * 4u;
            dst[px_off + 0u] = level; /* B */
            dst[px_off + 1u] = level; /* G */
            dst[px_off + 2u] = level; /* R */
            dst[px_off + 3u] = 0xFFu; /* A = 1.0 opaque */
        }
    }
}

static inline bool vphone_openxr_frame_stamp_decode_barcode_bgra(
    const void *bgra1280,
    vphone_openxr_frame_stamp_t *out_stamp) {
    if (!bgra1280) {
        return false;
    }
    const uint8_t *src = (const uint8_t *)bgra1280;
    uint8_t raw[VPHONE_OPENXR_FRAME_STAMP_BYTES];
    for (size_t byte_idx = 0; byte_idx < VPHONE_OPENXR_FRAME_STAMP_BYTES; byte_idx++) {
        uint8_t acc = 0u;
        for (size_t bit_idx = 0; bit_idx < 8u; bit_idx++) {
            size_t px_off = (byte_idx * 8u + bit_idx) * 4u;
            if (src[px_off + 1u] >= 128u) {
                acc |= (uint8_t)(1u << (7u - bit_idx));
            }
        }
        raw[byte_idx] = acc;
    }
    return vphone_openxr_frame_stamp_verify(raw, out_stamp);
}

#ifdef __cplusplus
}
#endif

#endif /* VPHONE_VISIONOS_XR_PACKET_H */
