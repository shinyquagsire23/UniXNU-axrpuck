// The compositor's frame clock (AxrpuckFrames.h) across changes of the refresh rate. Built and run by scripts/check-frames-host.py.
#include "../AxrpuckFrames.h"
#include <stdio.h>
#include <stdlib.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)

enum { HZ = 24000000 };
static axr_frames_t f;
static uint64_t last;
/* One frame as wakeboardd asks for it: returns when it was handed out. */
static uint64_t frame(uint64_t now, const axr_refresh_t *heard) {
    if (heard) axr_frames_heard(&f, heard);
    axr_vsync_t next, after;
    for (uint64_t until; (until = axr_frames_next(&f, now, last, 0, &next, &after)) != 0;) {
        CHECK(until > now);
        now = until;
    }
    CHECK(next.frame > last && after.frame == next.frame + 1 && next.absolute > now);
    last = next.frame;
    return now;
}
static axr_refresh_t refresh(uint64_t now, unsigned hz) {
    const uint64_t period = HZ / hz;
    return (axr_refresh_t){ .start = now - now % period, .length = period * 65536, .early = HZ / 400 };
}
/* `seconds` at a rate; told: the kernel knows the refreshes. No frame may come later than two periods after the one before. */
static uint64_t run(uint64_t now, unsigned hz, unsigned seconds, bool told, unsigned was) {
    const uint64_t end = now + (uint64_t)seconds * HZ;
    for (unsigned n = 0; now < end; n++) {
        const axr_refresh_t at = refresh(now, hz);
        const uint64_t before = now;
        now = frame(now, told ? &at : NULL);
        CHECK(now - before <= 2 * (uint64_t)HZ / (n ? hz : was < hz ? was : hz));
    }
    return now;
}
int main(void) {
    uint64_t now = 1000ull * HZ;
    now = run(now, 72, 20, true, 72);
    now = run(now, 72, 10, false, 72);      // unplugged: nothing heard for ten seconds, the frames go on
    now = run(now, 4, 60, true, 72);        // at rest
    now = run(now, 72, 20, true, 4);        // plugged in again
    now = run(now, 12, 300, true, 72);      // not worn
    now = run(now, 4, 300, true, 12);
    now = run(now, 72, 5, true, 4);
    puts("frames: no wait over two periods, across all changes of the rate");
    return 0;
}
