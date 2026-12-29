#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "calibration.h"
#include "handfeed.h"
#include "handworld.h"

static void (*say)(const char *line);
static struct HandsShared *_Atomic shared;      // made once and kept, whichever program is running
static int memory = -1, bell[2] = {-1, -1};
static _Atomic int running, there;      // there: a hand was in the last picture

// Pictures of the room: memory without a name, that only we and our child have.
static struct HandsShared *makeMemory(void) {
    memory = shm_open("/com.unixnu.puck.hands", O_RDWR | O_CREAT | O_EXCL, 0600);
    shm_unlink("/com.unixnu.puck.hands");
    if (memory < 0 || ftruncate(memory, sizeof(struct HandsShared)) || pipe(bell)) return NULL;
    fcntl(memory, F_SETFD, FD_CLOEXEC);
    for (int i = 0; i < 2; ++i) fcntl(bell[i], F_SETFD, FD_CLOEXEC);    // the other child must not hold it open after us
    fcntl(bell[1], F_SETFL, O_NONBLOCK);
    struct HandsShared *const s = mmap(NULL, sizeof *s, PROT_READ | PROT_WRITE, MAP_SHARED, memory, 0);
    if (s == MAP_FAILED) return NULL;
    s->size = sizeof *s;
    s->magic = HANDS_MAGIC;
    return s;
}
static int findProgram(char path[1024]) {
    glob_t found;
    const int good = !glob("/private/var/containers/Bundle/Application/*/Hands.app/puck_hands", 0, NULL, &found) && found.gl_pathc;
    if (good) strlcpy(path, found.gl_pathv[0], 1024);
    globfree(&found);
    return good;
}
static void *keepRunning(void *unused) {
    (void)unused;
    char line[1200], path[1024], now[1024];
    struct HandsShared *const s = makeMemory();
    if (!s) {
        snprintf(line, sizeof line, "hands: no memory for the pictures: %s", strerror(errno));
        say(line);
        return NULL;
    }
    // In the environment and not in the shared memory, whose size both programs must agree on: an app from before goes on with what it has built in.
    static char known[sizeof "HANDS_CALIBRATION=" + 2 * sizeof(struct AxrpuckCalibration)] = "HANDS_CALIBRATION=";
    struct AxrpuckCalibration glasses;
    const int own = calibrationGet(&glasses, 60);      // not the built-in ones: the app has those itself
    for (size_t i = 0; i < sizeof glasses; ++i) snprintf(known + strlen("HANDS_CALIBRATION=") + 2 * i, 3, "%02x", ((const uint8_t *)&glasses)[i]);
    atomic_store(&shared, s);
    for (;; sleep(5)) {
        if (!findProgram(path)) continue;
        int words[2];
        if (pipe(words)) continue;
        fcntl(words[0], F_SETFD, FD_CLOEXEC);
        posix_spawn_file_actions_t files;
        posix_spawnattr_t how;
        posix_spawn_file_actions_init(&files);
        posix_spawnattr_init(&how);
        posix_spawnattr_setflags(&how, POSIX_SPAWN_CLOEXEC_DEFAULT);
        // Out of the way first: one of these could be the 3 or 4 that another one is to become.
        const int from[3] = {fcntl(memory, F_DUPFD_CLOEXEC, 20), fcntl(bell[0], F_DUPFD_CLOEXEC, 20), fcntl(words[1], F_DUPFD_CLOEXEC, 20)};
        posix_spawn_file_actions_addopen(&files, 0, "/dev/null", O_RDONLY, 0);
        posix_spawn_file_actions_addopen(&files, 1, "/dev/null", O_WRONLY, 0);
        posix_spawn_file_actions_adddup2(&files, from[2], 2);
        posix_spawn_file_actions_adddup2(&files, from[0], HANDS_MEMORY);
        posix_spawn_file_actions_adddup2(&files, from[1], HANDS_BELL);
        atomic_store(&s->full, 0);
        char *const arguments[] = {path, "track", NULL};
        pid_t child = 0;
        char *const environment[] = {"MallocAggressiveMadvise=0", own ? known : NULL, NULL};  // glassesd.mm, keepFreedMemory
        const int error = posix_spawn(&child, path, &files, &how, arguments, environment);
        posix_spawn_file_actions_destroy(&files);
        posix_spawnattr_destroy(&how);
        for (int i = 0; i < 3; ++i) close(from[i]);
        close(words[1]);
        snprintf(line, sizeof line, "hands: %s", error ? strerror(error) : "started");
        say(line);
        if (!error) {
            atomic_store(&running, 1);
            char text[512];
            size_t length = 0;
            for (;;) {
                struct pollfd p = {.fd = words[0], .events = POLLIN};
                if (!poll(&p, 1, 2000)) {
                    if (findProgram(now) && !strcmp(now, path)) continue;
                    kill(child, SIGKILL);               // the app was removed or replaced
                    break;
                }
                const ssize_t got = read(words[0], text + length, sizeof text - 1 - length);
                if (got <= 0) break;
                text[length += (size_t)got] = 0;
                char *start = text, *end;
                while ((end = strchr(start, '\n')) || (start == text && length == sizeof text - 1 && (end = text + length))) {
                    *end = 0;
                    say(start);
                    start = end + (end < text + length);
                }
                length -= (size_t)(start - text);
                memmove(text, start, length + 1);
            }
            atomic_store(&running, 0);
            int status = 0;
            while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
            snprintf(line, sizeof line, "hands: ended, status %#x", status);
            say(line);
        }
        close(words[0]);
    }
}
void handFeedStart(void (*tell)(const char *)) {
    say = tell;
    pthread_t thread;
    if (!pthread_create(&thread, NULL, keepRunning, NULL)) pthread_detach(thread);
}
void handFeedPicture(uint64_t ns, const uint8_t *left, const uint8_t *right) {
    static unsigned count;
    struct HandsShared *const s = atomic_load(&shared);
    if (!s || !atomic_load(&running) || (++count % 2 && !atomic_load(&there)) || atomic_load_explicit(&s->full, memory_order_acquire)) return;   // all 30 a second with a hand, or 15
    s->ns = ns;
    memcpy(s->picture[0], left, sizeof s->picture[0]);
    memcpy(s->picture[1], right, sizeof s->picture[1]);
    atomic_store_explicit(&s->full, 1, memory_order_release);
    (void)!write(bell[1], "", 1);
}
// The hands in the room, for apps: only positions of joints, never a picture.
static struct HandSpace *makeSpace(void) {
    unlink(HANDSPACE_PATH);                             // the last run's
    const int fd = open(HANDSPACE_PATH, O_RDWR | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0644);
    if (fd < 0) return NULL;
    (void)fchmod(fd, 0644);
    struct HandSpace *const s = ftruncate(fd, sizeof *s) ? MAP_FAILED : mmap(NULL, sizeof *s, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (s == MAP_FAILED) return NULL;
    s->size = sizeof *s;
    s->magic = HANDSPACE_MAGIC;
    return s;
}
// backboardd writes it with the first app that has a space of its own; it is made anew with each backboardd.
void handFeedOrigins(uint64_t now, axrpuck_origin_t out[AXRPUCK_ORIGINS]) {
    static const axrpuck_origins_t *from;
    static uint64_t looked;
    static ino_t file;
    if (now - looked > 1000000000) {
        looked = now;
        const int fd = open(AXRPUCK_ORIGINS_PATH, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
        struct stat st;
        if (fd >= 0 && !fstat(fd, &st) && S_ISREG(st.st_mode) && st.st_size >= (off_t)sizeof *from && (!from || st.st_ino != file)) {
            void *const map = mmap(NULL, sizeof *from, PROT_READ, MAP_SHARED, fd, 0);
            if (map != MAP_FAILED) {
                if (from) munmap((void *)from, sizeof *from);
                from = map;
                file = st.st_ino;
            }
        }
        if (fd >= 0) close(fd);
    }
    if (from) (void)axrpuck_origins_read(from, out);    // or as they were
}
// How far apart thumb and index finger were, picture by picture, to set handworld.h's limits by: between the last bones / the tips, in mm, and *
// while it counts as a pinch. Only while they are near each other.
static void tellGaps(int hand, const struct HandsResult *r, int pinched) {
    static struct {char text[200]; size_t length; uint64_t from;} of[2];
    const float touch = hand_touch(&r->hand[hand]) * 1e3f, tips = hand_gap(&r->hand[hand]) * 1e3f;
    if (of[hand].length && (of[hand].length > 170 || touch >= 60)) {
        char line[260];
        snprintf(line, sizeof line, "gaps %s, %u ms:%s", hand ? "right" : "left", (unsigned)((r->ns - of[hand].from) / 1000000), of[hand].text);
        say(line);
        of[hand].length = 0;
    }
    if (touch >= 60) return;
    if (!of[hand].length) of[hand].from = r->ns;
    of[hand].length += (size_t)snprintf(of[hand].text + of[hand].length, sizeof of[hand].text - of[hand].length, " %.0f/%.0f%s", (double)touch, (double)tips, pinched ? "*" : "");
}
void handFeedHead(uint64_t ns, const double q[4], const double p[3], vphone_openxr_pose_packet_t *packet, void *page) {
    static struct HandWorld world;
    static struct HandsResult r;
    static uint64_t seen, told;
    static unsigned pictures, with[2], pinches[2];
    static float gap[2] = {1, 1}, ms;
    hand_head(&world, ns, q, p);
    struct HandsShared *const s = atomic_load(&shared);
    if (!s) return;
    const uint64_t seq = atomic_load_explicit(&s->seq, memory_order_acquire), now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    if (seq != seen && hands_read(s, &r)) {
        seen = seq;
        static uint64_t since[2];
        const int before[2] = {world.pinched[0], world.pinched[1]};
        const struct HandHold held[2] = {world.motion[0].hold, world.motion[1].hold};
        hand_world(&world, &r, packet);
        for (int i = 0; i < 2; ++i) {                   // each pinch: how long, how far the fingers went, and how far they did for visionOS
            if (!before[i] && world.pinched[i]) since[i] = r.ns;
            if (!before[i] || world.pinched[i]) continue;
            char line[160];
            snprintf(line, sizeof line, "pinch %s: %u ms, went %.1f mm, visionOS was told %.1f mm%s", i ? "right" : "left", (unsigned)((r.ns - since[i]) / 1000000),
                     (double)held[i].went * 1e3, (double)held[i].moved * 1e3, r.hand[i].tracked ? "" : ", then the hand was lost");
            say(line);
        }
        ++pictures;
        ms += r.ms;
        atomic_store(&there, r.hand[0].tracked || r.hand[1].tracked);
        for (int i = 0; i < 2; ++i) {
            if (!r.hand[i].tracked) continue;
            ++with[i];
            gap[i] = fminf(gap[i], hand_touch(&r.hand[i]));
            tellGaps(i, &r, world.pinched[i]);
            pinches[i] += world.pinched[i] && !before[i];
        }
    } else if (packet->flags & VPHONE_OPENXR_FLAG_HANDS_VALID && (int64_t)(now - r.ns) > 400000000) hand_world(&world, NULL, packet);
#ifdef HANDS_BOARD
    // To measure where joints end up in a picture: a board of them at known places instead of a hand, three rows at three distances.
    r = (struct HandsResult){.ns = ns, .done = now};
    r.hand[1].tracked = 1;
    r.hand[1].confidence = 1;
    for (int j = 0; j < HANDS_JOINTS; ++j) {
        const int row = j / 9;
        r.hand[1].joint[j] = (struct HandsJoint){{((float)(j % 9) - 4) * 0.03f, 0.05f * (float)(1 - row), -0.3f - 0.15f * (float)row}, {0, 0, 0, 1}, 0.005f};
    }
    hand_world(&world, &r, packet);
    ++pictures;
#endif
    hand_move(&world, now, packet);
    static struct HandSpace *space;
    static struct HandSpaceData room;
    static uint64_t given;
    static bool made, models;
    if (pictures && !made) {
        made = true;
        char args[1024] = "";                           // view-hands=0: no hands drawn over the windows
        size_t length = sizeof args - 1;
        models = sysctlbyname("kern.bootargs", args, &length, NULL, 0) || !strstr(args, "view-hands=0");
        if (!(space = makeSpace())) say("hands: no memory for the joints");
    }
    if (space && now - given >= 7000000) {              // apps look 90 times a second
        hand_space(&world, &r, now, &room);
        handFeedOrigins(now, room.origin);
        if (page) {
            axrpuck_knuckles_hand_t knuckles[2];
            hand_knuckles(&room, knuckles);
            axrpuck_knuckles_write((axrpuck_knuckles_t *)((char *)page + AXRPUCK_KNUCKLES_AT), knuckles);
            if (models) {
                axrpuck_hand_model_t hands[2];
                hand_models(&room, hands);
                axrpuck_hands_write((axrpuck_hands_t *)((char *)page + AXRPUCK_HANDS_AT), now, hands);
            }
        }
        handspace_write(space, &room);
    }
    if (now - given >= 7000000) given = now;
    if (now - told > 10000000000ull) {
        told = now;
        if (!pictures) return;
        char line[240];
        snprintf(line, sizeof line, "hands: %u pictures, %.1f ms each, result %.0f ms after the picture; left in %u (closest %.0f mm, %u pinches), right in %u (%.0f mm, %u)",
                 pictures, (double)(ms / pictures), (double)(r.done - r.ns) * 1e-6, with[0], (double)gap[0] * 1e3, pinches[0], with[1], (double)gap[1] * 1e3, pinches[1]);
        say(line);
        pictures = with[0] = with[1] = pinches[0] = pinches[1] = 0;
        gap[0] = gap[1] = 1;
        ms = 0;
    }
}
