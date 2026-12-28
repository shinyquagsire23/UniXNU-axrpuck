// boot-arg slam=1: the head's place. Takes the tracking cameras' pictures and the motion samples between them from the kernel
// (kern.axrpuck_camera), gives them to the camera tracker (userspace/slam, Basalt), lines its results up with our world (slamalign.h) and
// writes them back (kern.axrpuck_place), from where the kernel carries them on for every sample (AxrpuckHeadPlace.h). The head's
// orientation stays the kernel's own; the tracker only holds its heading.
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>
#include "../../package/AxrpuckHeadPlace.h"
#include "../../package/AxrpuckCameraFrames.h"
#include "../slam/slam_core.h"
#include "calibration.h"
#include "slamalign.h"
#include "slamstill.h"
#include "slamrec.h"
#include "slamfeed.h"
#include "handfeed.h"

static void (*say)(const char *line);
static struct SlamRec rec;
static int pauses;      // slam-thr=0, a test: no tracker in every other 100 seconds, to see what it costs the drawing

// The factory's correction of the motion sensor: (raw - bias) * scale, still in its own axes.
static void correct(const struct AxrpuckCalibration *glasses, const struct AxrpuckCameraSample *s, double gyro[3], double accel[3]) {
    for (int i = 0; i < 3; ++i) gyro[i] = (s->gyro[i] - glasses->gyroBias[i]) * glasses->gyroScale[i];
    axrpuck_place_accel(glasses, s->accel, accel);
}
static void place(const struct AxrpuckPlaceResult *r) {
    static int told;
    if (sysctlbyname("kern.axrpuck_place", NULL, NULL, (void *)(uintptr_t)r, sizeof *r) && errno != EBUSY && !told) {
        char line[120];
        snprintf(line, sizeof line, "tracking: the kernel refused a place (errno %d)", errno);
        say(line);
        told = 1;
    }
}

static _Atomic int worn = -1;     // -1: the glasses have not said
void slamFeedWorn(int now) {atomic_store(&worn, now);}

enum {kMoments = 32};
static void *track(void *unused) {
    (void)unused;
    char line[400];
    const size_t bytes = sizeof(struct AxrpuckCameraHead) + AXRPUCK_CAMERA_PIXELS;
    uint8_t *const data = malloc(bytes);
    if (!data) return NULL;
    const struct AxrpuckCameraHead *const h = (const void *)data;
    const uint8_t *const left = data + sizeof *h, *const right = left + AXRPUCK_CAMERA_PIXELS / 2;
    struct {uint64_t ns; float q[4];} moment[kMoments];     // our orientation at the last pictures: the tracker answers a picture or two later
    struct SlamAlign align;
    memset(&align, 0, sizeof align);
    struct SlamStill still = {0};
    struct SlamRest rest = {0};
    struct SlamUp up = {0};
    double leaned = 0;      // the most since the last line in the log
    int wasWorn = -1;
    void *slam = NULL;
    uint64_t lastSample = 0, lastPicture = 0, lastResult = 0, told = 0;
    int fresh = 0;      // just started: whatever was missed meanwhile does not matter
    unsigned pictures = 0, results = 0, refused = 0, restarts = 0, quiet = 0;
    // Until the glasses' clock follows ours, the pictures' times are not the samples' and the tracker takes none of them.
    for (int state = 0;; usleep(200000)) {
        size_t size = sizeof state;
        if (!sysctlbyname("kern.axrpuck_glasses", &state, &size, NULL, 0) && (state & 1)) break;
    }
    struct AxrpuckCalibration glasses;      // glassesd asks them for it as soon as they are there
    say(calibrationGet(&glasses, 20) ? "tracking: with the glasses' own calibration" : "tracking: with the built-in calibration");
    char args[1024] = "";
    size_t length = sizeof args - 1;
    const int test = !sysctlbyname("kern.bootargs", args, &length, NULL, 0) && strstr(args, "head-sway=") != NULL;     // a test without a wearer
    for (;;) {
        // Off for half a minute: no pictures, no tracker and no hands, which took two of the five cores all night. The kernel keeps the head where it was.
        if (!test && rest.off && !atomic_load(&worn) && clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - rest.off > SLAM_SLEEP_NS) {
            const uint64_t when = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
            if (slam) {
                slam_close(slam);
                slam = NULL;
                slam_align_restart(&align);
                const struct AxrpuckPlaceResult gone = {.ns = when};
                place(&gone);
            }
            if (when - told > 10000000000ull) {
                told = when;
                say("tracking: resting, not worn: held");
            }
            usleep(50000);
            continue;
        }
        size_t size = bytes;
        if (sysctlbyname("kern.axrpuck_camera", data, &size, NULL, 0) || size != bytes || h->magic != AXRPUCK_CAMERA_MAGIC) {
            // No glasses, or no picture in half a second. After three seconds the tracker cannot go on from where it was.
            if (errno != EAGAIN) usleep(200000);
            if (slam && ++quiet >= 6) {
                slam_close(slam);
                slam = NULL;
                slam_align_restart(&align);
                const struct AxrpuckPlaceResult gone = {.ns = clock_gettime_nsec_np(CLOCK_UPTIME_RAW)};
                place(&gone);
                say("tracking: no pictures, stopped");
            }
            continue;
        }
        quiet = 0;
        const int isWorn = atomic_load(&worn);
        if (isWorn != wasWorn) {
            wasWorn = isWorn;
            const uint64_t when = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
            if (!isWorn) slam_rest_off(&rest, when);
            else if (slam_rest_on(&rest, &align, when)) {
                if (slam) {
                    slam_close(slam);
                    ++restarts;
                }
                slam = NULL;
                const struct AxrpuckPlaceResult gone = {.ns = when};
                place(&gone);
                snprintf(line, sizeof line, "tracking: put on, from %.2f %.2f %.2f", rest.rest[0], rest.rest[1], rest.rest[2]);
                say(line);
            }
        }
        slam_rest_place(&rest, align.head, clock_gettime_nsec_np(CLOCK_UPTIME_RAW));
        if (pauses && h->ns / 100000000000ull % 2) {
            if (slam) slam_close(slam);
            slam = NULL;
            continue;
        }
        if (!slam || (!fresh && (h->lostSamples || h->ns <= lastPicture || h->ns - lastPicture > 1000000000ull))) {   // a gap in the motion is a lost way
            if (slam) {
                slam_close(slam);
                ++restarts;
            }
            char reason[200] = "";
            slam = slam_open(&glasses, reason, sizeof reason);
            slam_align_restart(&align);
            memset(moment, 0, sizeof moment);
            memset(&still, 0, sizeof still);
            memset(&up, 0, sizeof up);
            lastResult = lastSample = lastPicture = 0;
            if (!slam) {
                snprintf(line, sizeof line, "tracking: the tracker does not start: %s", reason);
                say(line);
                sleep(10);
            }
            fresh = 1;
            continue;       // these samples are old by now
        }
        fresh = 0;
        for (uint32_t i = 0; i < h->samples && i < AXRPUCK_CAMERA_SAMPLES; ++i) {
            double gyro[3], accel[3];
            if (h->sample[i].ns <= lastSample) {
                // The clock went back (the glasses' settles while we start): every sample would be too old, and no picture used.
                if (lastSample - h->sample[i].ns > 50000000) lastPicture = UINT64_MAX;
                continue;
            }
            lastSample = h->sample[i].ns;
            slamrec_sample(&rec, lastSample, h->sample[i].gyro, h->sample[i].accel);
            correct(&glasses, &h->sample[i], gyro, accel);
            slam_imu(slam, (int64_t)lastSample, gyro, accel);
            slam_still_sample(&still, gyro, accel);
            slam_up_sample(&up, accel);
        }
        if (lastPicture == UINT64_MAX) continue;    // starts over with the next picture
        lastPicture = h->ns;
        moment[pictures % kMoments].ns = h->ns;
        memcpy(moment[pictures % kMoments].q, h->head, sizeof h->head);
        ++pictures;
        slamrec_picture(&rec, h->ns, clock_gettime_nsec_np(CLOCK_UPTIME_RAW), h->head);
        if (rec.on == 2) {
            struct {double q[4]; uint64_t ns; double p[3];} head;
            size_t length = sizeof head;
            if (!sysctlbyname("kern.axrpuck_head", &head, &length, NULL, 0) && length == sizeof head) {
                struct SlamRecHead kept = {.type = 'H', .ns = head.ns};
                for (int i = 0; i < 4; ++i) kept.q[i] = (float)head.q[i];
                for (int i = 0; i < 3; ++i) kept.p[i] = (float)head.p[i];
                slamrec_add(&rec, &kept, sizeof kept);
            }
        }
        slam_frame(slam, (int64_t)h->ns, left, right);
        handFeedPicture(h->ns, left, right);
        struct slam_pose pose = {0};
        if (slam_pose(slam, &pose) && (uint64_t)pose.ns != lastResult) {
            lastResult = (uint64_t)pose.ns;
            if (slam_still_runaway(&still, pose.velocity) && !rest.holds) {
                const struct AxrpuckPlaceResult gone = {.ns = lastResult};
                place(&gone);
                slam_close(slam);
                slam = NULL;
                ++restarts;
                snprintf(line, sizeof line, "tracking: %.2f m/s with the head at rest, starting over", sqrt(pose.velocity[0] * pose.velocity[0] +
                         pose.velocity[1] * pose.velocity[1] + pose.velocity[2] * pose.velocity[2]));
                say(line);
                continue;
            }
            const double off = slam_up_off(&up, pose.orientation, lastResult);
            for (int i = 0; i < kMoments; ++i) {
                const float *const q = moment[i].q;
                if (moment[i].ns != lastResult || (q[0] == 0 && q[1] == 0 && q[2] == 0 && q[3] == 0)) continue;
                const double ours[4] = {q[0], q[1], q[2], q[3]};
                struct SlamPlace at;
                const int fit = slam_align(&align, &glasses, pose.position, pose.orientation, pose.velocity, ours, off, &at);
                struct AxrpuckPlaceResult r = {.ns = lastResult, .valid = fit != 1 ? 0 : at.upright ? 2 : 1};
                struct SlamRecResult kept = {.type = 'R', .ns = lastResult, .now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW), .fit = (int8_t)fit};
                memcpy(kept.p, pose.position, sizeof kept.p);
                memcpy(kept.q, pose.orientation, sizeof kept.q);
                memcpy(kept.v, pose.velocity, sizeof kept.v);
                memcpy(kept.accel, pose.accel_bias, sizeof kept.accel);
                if (fit == 1) {
                    slam_rest_hold(&rest, &at, clock_gettime_nsec_np(CLOCK_UPTIME_RAW));
                    memcpy(kept.ours, at.p, sizeof kept.ours);
                    kept.yaw = at.yaw;
                }
                slamrec_add(&rec, &kept, sizeof kept);
                if (fit == 1) {
                    memcpy(r.p, at.p, sizeof r.p);
                    memcpy(r.v, at.v, sizeof r.v);
                    memcpy(r.accel, pose.accel_bias, sizeof r.accel);
                    r.yaw = at.yaw;
                    memcpy(r.lean, at.lean, sizeof r.lean);
                    leaned = fmax(leaned, hypot(at.lean[0], at.lean[1]));
                    ++results;
                    place(&r);
                } else {
                    ++refused;
                    if (fit < 0) {          // lost for half a second: start over from where the head is
                        place(&r);
                        slam_close(slam);
                        slam = NULL;
                        ++restarts;
                    }
                }
                break;
            }
        }
        const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        if (now - told > 10000000000ull) {
            told = now;
            snprintf(line, sizeof line, "tracking: %u pictures, %u results (%u refused, %u dropped), %u restarts, %.1f ms a picture, result %.0f ms old, "
                     "head at %.3f %.3f %.3f, light %.0f contrast %.1f noise %.1f, upright off by at most %.1f degrees%s%s", pictures, results, refused, slam ? pose.dropped : 0, restarts, slam ? (double)pose.ms_per_frame : 0,
                     lastResult ? (now - lastResult) * 1e-6 : 0, align.head[0], align.head[1], align.head[2], slam ? (double)pose.mean : 0,
                     slam ? (double)pose.contrast : 0, slam ? (double)pose.noise : 0, leaned * 57.3, slam && pose.smoothed ? " (smoothed)" : "",
                     !rest.off ? "" : rest.holds ? ", not worn: held" : ", not worn");
            say(line);
            leaned = 0;
        }
    }
}
void slamFeedStart(void (*tell)(const char *)) {
    say = tell;
    char args[1024] = "";
    size_t length = sizeof args - 1;
    if (sysctlbyname("kern.bootargs", args, &length, NULL, 0) || !strstr(args, " slam=1")) return;
    rec.say = tell;
    rec.on = strstr(args, " slam-rec=1") != NULL;
    // slam-thr=N: 2 is one thread for the pictures and one for the solver, 3 and more add workers to both
    const char *threads = strstr(args, " slam-thr=");
    if (threads) {
        const char count[2] = {threads[10], 0};
        if (count[0] >= '1' && count[0] <= '5') setenv("SLAM_THREADS", count, 0);
        pauses = count[0] == '0';
    }
    setenv("SLAM_PRIORITY", "47", 0);       // as what draws the environments, below backboardd's 48 and wakeboardd
    pthread_attr_t attributes;
    pthread_t thread;
    pthread_attr_init(&attributes);
    pthread_attr_setstacksize(&attributes, 1 << 20);
    const struct sched_param priority = {.sched_priority = 47};
    pthread_attr_setinheritsched(&attributes, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attributes, SCHED_RR);
    pthread_attr_setschedparam(&attributes, &priority);
    if (!pthread_create(&thread, &attributes, track, NULL)) pthread_detach(thread);
    pthread_attr_destroy(&attributes);
}
