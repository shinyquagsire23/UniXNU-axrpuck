// The head's pose from the kernel (kern.axrpuck_head) to visionOS's simulated headset, through the shared memory that the stereo library
// in backboardd and wakeboardd reads (xr/AxrpuckXr.c). Also brings that library's log to the console.
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>
#include "../../xr/VPhoneVisionOSXRPacket.h"
#include "../../xr/AxrpuckPlaces.h"
#include "../arkit/headspace.h"
#include "calibration.h"
#include "handfeed.h"
#include "headfeed.h"
#include "headsway.h"

static void (*say)(const char *line);

static vphone_openxr_shm_t *openMemory(void) {
    const int fd = open(VPHONE_OPENXR_SHM_PATH, O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0644);
    if (fd < 0) return NULL;
    struct stat st;
    void *map = MAP_FAILED;
    if (!fstat(fd, &st) && S_ISREG(st.st_mode) && (st.st_size >= VPHONE_OPENXR_SHM_TOTAL_SIZE || !ftruncate(fd, VPHONE_OPENXR_SHM_TOTAL_SIZE))) {
        (void)fchmod(fd, 0644);
        map = mmap(NULL, VPHONE_OPENXR_SHM_TOTAL_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    }
    close(fd);
    return map == MAP_FAILED ? NULL : map;
}

// For apps that ask ARKit where the head is (../arkit): where it was at each moment, and where their own spaces are.
static void tellApps(uint64_t ns, const double q[4], const double place[3], const double speed[3]) {
    static struct HeadSpace *space;
    static bool made;
    static uint64_t looked;
    static axrpuck_origin_t origin[AXRPUCK_ORIGINS];
    if (!made) {
        made = true;
        unlink(HEADSPACE_PATH);                         // the last run's
        const int fd = open(HEADSPACE_PATH, O_RDWR | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0644);
        void *const map = fd < 0 || fchmod(fd, 0644) || ftruncate(fd, sizeof *space) ? MAP_FAILED : mmap(NULL, sizeof *space, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (fd >= 0) close(fd);
        if (map == MAP_FAILED) say("no memory for the head's place in apps");
        else {
            space = map;
            space->size = sizeof *space;
            atomic_thread_fence(memory_order_seq_cst);
            space->magic = HEADSPACE_MAGIC;
        }
    }
    if (!space) return;
    struct HeadSample s = {.ns = ns};
    for (int i = 0; i < 4; ++i) s.q[i] = (float)q[i];
    for (int i = 0; i < 3; ++i) {s.p[i] = (float)place[i]; s.speed[i] = (float)speed[i];}
    headspace_write(space, &s);
    if (ns - looked < 10000000) return;
    looked = ns;
    handFeedOrigins(clock_gettime_nsec_np(CLOCK_UPTIME_RAW), origin);
    headspace_origins(space, origin);
}
static void bringLog(void) {
    const int fd = open(VPHONE_OPENXR_HOOK_LOG_PATH, O_RDWR | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) return;
    char text[8192];
    const ssize_t size = read(fd, text, sizeof text - 1);
    if (size > 0) {
        text[size] = 0;
        (void)ftruncate(fd, 0);  // its writers append
        for (char *rest = text, *line; (line = strsep(&rest, "\n"));) if (*line) say(line);
    }
    close(fd);
}

// The field of view of each eye and the distance between them; the kernel puts the same field of view into the pictures' headers.
static int eyesOf(vphone_openxr_pose_packet_t *packet, int seconds) {
    struct AxrpuckCalibration glasses;
    const int own = calibrationGet(&glasses, seconds);
    packet->ipd_meters = glasses.ipd;
    packet->eye_pos[0][0] = -glasses.ipd / 2;
    packet->eye_pos[1][0] = glasses.ipd / 2;
    for (int e = 0; e < 2; ++e) for (int i = 0; i < 4; ++i) packet->eye_tangents[e][i] = tanf(glasses.fov[e][i]);
    return own;
}
// Every 2 ms, however busy the processor is: without news for 0.1 s the compositor cannot tell where the head is.
static void beOnTime(void) {
    mach_timebase_info_data_t base;
    if (mach_timebase_info(&base) || !base.numer) return;
    const double ticks = 1e3 * base.denom / base.numer;     // of a microsecond
    thread_time_constraint_policy_data_t want = {.period = (uint32_t)(2000 * ticks), .computation = (uint32_t)(200 * ticks), .constraint = (uint32_t)(1000 * ticks), .preemptible = 1};
    const thread_port_t self = mach_thread_self();
    const kern_return_t failed = thread_policy_set(self, THREAD_TIME_CONSTRAINT_POLICY, (thread_policy_t)&want, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
    mach_port_deallocate(mach_task_self(), self);
    say(failed ? "the head's pose has no fixed time" : "the head's pose has its fixed time");
}
static void *feed(void *unused) {
    (void)unused;
    beOnTime();
    vphone_openxr_shm_t *memory = openMemory();
    if (!memory) {
        char line[160];
        snprintf(line, sizeof line, "no shared memory for the head's pose: %s", strerror(errno));
        say(line);
    } else vphone_openxr_shm_clear_active(memory);  // it outlives a restart
    vphone_openxr_pose_packet_t packet;
    memset(&packet, 0, sizeof packet);
    packet.magic = VPHONE_OPENXR_MAGIC;
    packet.version = VPHONE_OPENXR_VERSION;
    packet.flags = VPHONE_OPENXR_FLAG_SESSION_ACTIVE | VPHONE_OPENXR_FLAG_POSE_VALID | VPHONE_OPENXR_FLAG_FOV_VALID | VPHONE_OPENXR_FLAG_STEREO_ENABLED;
    packet.recenter_serial = 1;
    packet.eye_quat[0][3] = packet.eye_quat[1][3] = 1;
    eyesOf(&packet, 0);
    // head-sway=1 (a test without a wearer): visionOS sees the head turn 6 degrees either way in 4 seconds, on top of its own movement.
    char args[1024] = "";
    size_t length = sizeof args - 1;
    const int told = !sysctlbyname("kern.bootargs", args, &length, NULL, 0);
    const int sway = told && strstr(args, "head-sway=1") != NULL, keys = told && strstr(args, "head-sway=3") != NULL,
              nods = told && strstr(args, "head-sway=4") != NULL, made = keys || nods || (told && strstr(args, "head-sway=2") != NULL);
    void (*const pose)(uint64_t, double[4], double[3]) = nods ? nod_pose : keys ? keys_pose : sway_pose;
    // head-flat=1 (a comparison for the wearer): 15 seconds with the head's place, 15 without, the tracker working all the time.
    const int flat = told && strstr(args, "head-flat=1") != NULL;
    double share = 1;
    if (flat) say("the head's place comes and goes (test)");
    // For the compositor (AxrpuckMove.h). view-move=0: windows stay where they were drawn; 2: 40 seconds so, 40 moved (more in AxrpuckPlaces.h).
    axrpuck_places_t *const places = memory ? (axrpuck_places_t *)((char *)memory + AXRPUCK_PLACES_AT) : NULL;
    const char *const moving = told ? strstr(args, "view-move=") : NULL, *const distance = told ? strstr(args, "view-near=") : NULL;
    if (places) {
        memset(places, 0, sizeof *places);
        places->mode = moving ? (uint32_t)atoi(moving + 10) : 1;
        places->near = distance && atoi(distance + 10) > 200 ? (float)atoi(distance + 10) * 1e-3f : 1.2f;
        atomic_thread_fence(memory_order_seq_cst);
        places->magic = AXRPUCK_PLACES_MAGIC;
    }
    if (sway || made) say(made ? "the head is made up (test 2 to 4)" : "the head sways (test)");
    int active = 0, own = 0;
    uint64_t lastGood = 0;
    for (unsigned round = 0;; ++round) {
        if (!own && round % 64 == 0) own = eyesOf(&packet, 0);          // the glasses say it a moment after the start
        struct {double q[4]; uint64_t ns; double p[3], now[3], speed[3];} head;   // p: the place when a picture drawn now is lit
        size_t size = sizeof head;
        const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        const int good = !sysctlbyname("kern.axrpuck_head", &head, &size, NULL, 0) && size == sizeof head &&
                         (int64_t)(now - head.ns) < 200000000; /* a pose may be newer than now */
        if (memory && good && head.ns != packet.host_timestamp_ns) {
            if (sway) {
                const double half = 6 * M_PI / 360 * sin(head.ns * 1e-9 * M_PI / 2), s = sin(half), c = cos(half), *q = head.q;
                const double turned[4] = {c * q[0] + s * q[2], c * q[1] + s * q[3], c * q[2] - s * q[0], c * q[3] - s * q[1]};
                memcpy(head.q, turned, sizeof turned);
            }
            if (made) {
                double q[4], later[3];
                pose(head.ns, head.q, head.now);
                pose(head.ns + 1000000, q, later);
                for (int i = 0; i < 3; ++i) {
                    head.speed[i] = (later[i] - head.now[i]) * 1e3;
                    head.p[i] = head.now[i];
                }
            }
#ifdef AWAY                             // a test: as if the wearer had walked off and turned by 40 degrees (AWAY=1 sh build.sh; never for the image)
            {
                const double s = sin(M_PI / 9), c = cos(M_PI / 9), *const q = head.q, away[3] = {0.7, 0.1, -0.9};
                const double turned[4] = {c * q[0] + s * q[2], c * q[1] + s * q[3], c * q[2] - s * q[0], c * q[3] - s * q[1]};
                memcpy(head.q, turned, sizeof turned);
                for (int i = 0; i < 3; ++i) {head.p[i] += away[i]; head.now[i] += away[i];}
            }
#endif
            if (flat) {                                                 // over half a second, not to jump
                const double step = packet.host_timestamp_ns && head.ns > packet.host_timestamp_ns ? (head.ns - packet.host_timestamp_ns) * 2e-9 : 0;
                share = head.ns / 15000000000ull % 2 ? fmax(0, share - step) : fmin(1, share + step);
                for (int i = 0; i < 3; ++i) {head.p[i] *= share; head.now[i] *= share; head.speed[i] *= share;}
            }
            packet.host_timestamp_ns = head.ns;
            for (int i = 0; i < 4; ++i) packet.head_quat[i] = (float)head.q[i];
            for (int i = 0; i < 3; ++i) packet.head_pos[i] = (float)head.p[i];   // zero until the cameras track
            if (places) axrpuck_places_write(places, head.ns, packet.head_pos, head.now, head.speed);    // first: a picture for this pose asks for it
            handFeedHead(head.ns, head.q, head.now, &packet, memory);
            tellApps(head.ns, head.q, head.now, head.speed);
            vphone_openxr_shm_write(memory, &packet);
        }
        // Without a pose visionOS's head looks straight ahead, and what hangs there jumps into view: not for one failed question.
        if (good) lastGood = now;
        if (good != active && (good || now - lastGood > 500000000)) {
            active = good;
            if (memory && !good) vphone_openxr_shm_clear_active(memory);
            say(good ? "the head's pose reaches visionOS" : "no head pose");
        }
        if (round % 512 == 0) bringLog();
        usleep(good || active ? 2000 : 20000);
    }
}

void headFeedStart(void (*line)(const char *)) {
    say = line;
    pthread_t thread;
    if (!pthread_create(&thread, NULL, feed, NULL)) pthread_detach(thread);
}
