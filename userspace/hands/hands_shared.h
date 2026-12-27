// Between glassesd, which has the tracking cameras, and the program that finds hands in their pictures. The memory is anonymous and handed
// down with the program's start (descriptor 3): nothing of the room reaches the disk or another program. A byte on descriptor 4 says a
// picture is there; the end of that pipe tells the program to end. Nothing here depends on the model used.
#pragma once
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>

enum {HANDS_MAGIC = 0x31444e48, HANDS_WIDTH = 640, HANDS_HEIGHT = 512, HANDS_JOINTS = 26, HANDS_MEMORY = 3, HANDS_BELL = 4};
// Joints in OpenXR's order (XR_EXT_hand_tracking); -Z along the bone to the fingertip, +Y out of the back of the hand. In the head's axes at
// the picture's time: X right, Y up, -Z ahead, metres from the middle between the eyes.
enum {HANDS_PALM = 0, HANDS_WRIST = 1, HANDS_THUMB_TIP = 5, HANDS_INDEX_TIP = 10};
struct HandsJoint {float p[3], q[4] /* x y z w */, radius;};
struct Hand {uint32_t tracked; float confidence; struct HandsJoint joint[HANDS_JOINTS];};
struct HandsResult {
    uint64_t ns;                        // of the picture (mach time, middle of the exposure)
    uint64_t done;                      // when the hands were found
    uint32_t pictures;                  // looked at so far
    float ms;                           // spent on this one
    struct Hand hand[2];                // left, right
};
struct HandsShared {
    uint32_t magic, size;
    _Atomic uint32_t full;              // 1: the picture below belongs to the hand program, 0: to glassesd
    uint32_t unused;
    uint64_t ns;
    _Atomic uint64_t seq;               // odd while the result is written
    struct HandsResult result;
    uint8_t picture[2][HANDS_WIDTH * HANDS_HEIGHT];     // left, right
};

static inline void hands_write(struct HandsShared *s, const struct HandsResult *r) {
    const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_relaxed) | 1;
    atomic_store_explicit(&s->seq, seq, memory_order_relaxed);
    atomic_thread_fence(memory_order_seq_cst);
    memcpy(&s->result, r, sizeof *r);
    atomic_store_explicit(&s->seq, seq + 1, memory_order_release);
}
// The newest result; 0 when there is none, or it is being written.
static inline int hands_read(struct HandsShared *s, struct HandsResult *r) {
    const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_acquire);
    if (!seq || seq & 1) return 0;
    memcpy(r, &s->result, sizeof *r);
    atomic_thread_fence(memory_order_acquire);
    return atomic_load_explicit(&s->seq, memory_order_relaxed) == seq;
}
