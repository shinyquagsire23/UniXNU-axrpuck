/*
 * Which of the display's pictures a recorder is told of. visionOS's royad makes one after the other, each with one job on the GPU. When that
 * waits behind long jobs of others it cannot keep up, and nothing holds the messages back: they pile up, and the picture it is told of has long
 * been drawn over with a newer one when it gets there. The film then has new pictures with old times: 82 s of picture to 103 s of sound at
 * worst. So it is told of a picture only while it owes at most one: a busy GPU makes a film of fewer pictures, each at its time.
 */
#ifndef AXRPUCK_PACE_H
#define AXRPUCK_PACE_H
#include <stdbool.h>
#include <stdint.h>

enum { AXR_PACE_JOBS = 1 };     /* royad's for a picture */

typedef struct {
    uint32_t jobs;              /* its count of jobs when last looked at */
    uint32_t owed;              /* jobs it has yet to hand in for the pictures it was told of */
    uint32_t since;             /* the display's pictures since the last one it was told of */
    uint32_t quiet;             /* and since it last did something */
    uint32_t left_out;          /* pictures not told of because it was behind */
} axr_pace_t;

/* For each of the display's pictures, `fps` of them a second: tell the recorder of this one? Every `every`th is wanted. `jobs`: the kernel's count
 * (kern.axrpuck_recorder), `known` whether it has one. A tenth of a second without a job means that it waits for nothing any more. */
static inline bool axr_pace_tell(axr_pace_t *p, uint32_t fps, uint32_t every, bool known, uint32_t jobs) {
    const uint32_t done = jobs - p->jobs;
    p->jobs = jobs;
    p->owed = done < p->owed ? p->owed - done : 0;
    p->quiet = done ? 0 : p->quiet + 1;
    if (p->quiet > fps / 10) p->owed = 0;
    if (++p->since < every) return false;
    if (known && p->owed > AXR_PACE_JOBS) {
        if (p->since == every) p->left_out++;
        return false;
    }
    if (p->owed == 0) p->quiet = 0;
    p->owed += AXR_PACE_JOBS;
    p->since = 0;
    return true;
}
#endif
