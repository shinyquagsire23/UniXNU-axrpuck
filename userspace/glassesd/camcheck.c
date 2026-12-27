// boot-arg cam-check=1: do the glasses' tracking cameras deliver? Reads kern.axrpuck_camera (AxrpuckGlassesUsb.cpp) for ten seconds, three
// times, and says how many pictures came, how far apart, with how many motion samples, and how bright. After each round one picture goes to
// the log, eight times smaller, as numbered lines of hex (twice, since the log loses lines): userspace/glassesd/campicture.py puts it together.
#include <errno.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>
#include "../../package/AxrpuckCameraFrames.h"
#include "camcheck.h"

enum {kWide = 640, kHigh = 1024, kSmall = 8};
static void (*say)(const char *line);

static void picture(const uint8_t *pixels, unsigned round) {
    for (int pass = 0; pass < 2; ++pass)
        for (int y = 0; y < kHigh / kSmall; ++y) {
            char line[64 + 2 * kWide / kSmall];
            int used = snprintf(line, sizeof line, "cam%u row %03d ", round, y);
            for (int x = 0; x < kWide / kSmall; ++x) {
                unsigned sum = 0;
                for (int j = 0; j < kSmall; ++j) for (int i = 0; i < kSmall; ++i) sum += pixels[(y * kSmall + j) * kWide + x * kSmall + i];
                used += snprintf(line + used, sizeof line - (size_t)used, "%02x", sum / (kSmall * kSmall));
            }
            say(line);
            usleep(15000);
        }
}
static void *check(void *unused) {
    (void)unused;
    const size_t bytes = sizeof(struct AxrpuckCameraHead) + AXRPUCK_CAMERA_PIXELS;
    uint8_t *const data = malloc(bytes);
    if (!data) return NULL;
    const struct AxrpuckCameraHead *const h = (const void *)data;
    for (unsigned round = 1; round <= 3; ++round) {
        sleep(round == 1 ? 60 : 30);
        const uint64_t start = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        unsigned good = 0, bad = 0, samples = 0, lost = 0, posed = 0, skipped = 0;
        int last = 0;
        uint64_t before = 0, least = UINT64_MAX, most = 0, oldest = 0, light[2] = {0, 0}, now;
        uint32_t count = 0;
        while ((now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW)) - start < 10000000000ull) {
            size_t size = bytes;
            if (sysctlbyname("kern.axrpuck_camera", data, &size, NULL, 0) || size != bytes || h->magic != AXRPUCK_CAMERA_MAGIC) {
                last = errno;
                ++bad;
                usleep(20000);
                continue;
            }
            now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
            if (good) {
                const uint64_t apart = h->ns - before;
                if (apart < least) least = apart;
                if (apart > most) most = apart;
                skipped += h->count - count - 1;
                samples += h->samples;
                lost += h->lostSamples;
            }
            if (now - h->ns > oldest) oldest = now - h->ns;
            before = h->ns;
            count = h->count;
            posed += h->head[0] != 0 || h->head[1] != 0 || h->head[2] != 0 || h->head[3] != 0;
            ++good;
        }
        const uint8_t *const pixels = data + sizeof *h;
        if (good) for (size_t i = 0; i < AXRPUCK_CAMERA_PIXELS; ++i) light[i >= AXRPUCK_CAMERA_PIXELS / 2] += pixels[i];
        char line[400];
        snprintf(line, sizeof line, "camera check %u: %u pictures in 10 s, %u refused (errno %d), %u skipped, %.1f to %.1f ms apart, at most %.1f ms old, "
                 "%u samples between them (%u lost), %u with a pose, exposure %llu, light %llu and %llu", round, good, bad, last, skipped,
                 good > 1 ? least * 1e-6 : 0, most * 1e-6, oldest * 1e-6, samples, lost, posed, good ? h->exposure : 0,
                 light[0] / (AXRPUCK_CAMERA_PIXELS / 2), light[1] / (AXRPUCK_CAMERA_PIXELS / 2));
        say(line);
        if (good) picture(pixels, round);
    }
    free(data);
    return NULL;
}
void camCheckStart(void (*line)(const char *)) {
    say = line;
    char args[1024] = "";
    size_t length = sizeof args - 1;
    pthread_t thread;
    if (sysctlbyname("kern.bootargs", args, &length, NULL, 0) || !strstr(args, "cam-check=1")) return;
    if (!pthread_create(&thread, NULL, check, NULL)) pthread_detach(thread);
}
