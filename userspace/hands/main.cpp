// The hand program: waits for glassesd's pictures (hands_shared.h), finds the hands in them and writes them back. Started by glassesd out
// of the installed app org.unixnu.puck.hands, whose folder also holds the runtime and the models. It is the app's own program, because
// visionOS's installer leaves no other file executable. Needs no rights: it gives up root first.
#include <cmath>
#include <fcntl.h>
#include <arpa/inet.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mach/mach.h>
#include <mach-o/dyld.h>
#include <pthread.h>
#include <string>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "hands_core.h"
#include "pinch.h"

// The window of the same app (app/main.swift) asks for the joints over the loopback, never the pictures: a byte every half second, and each result
// goes back to whoever asked within the last two.
static const sockaddr_in loopback(uint16_t port) {
    sockaddr_in a{};
    a.sin_len = sizeof a;
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return a;
}
static const uint16_t viewerPort = 47826;
static void show(const HandsResult &result) {
    static const int s = [] {
        const int made = socket(AF_INET, SOCK_DGRAM, 0);
        const sockaddr_in here = loopback(viewerPort);
        if (made >= 0 && bind(made, reinterpret_cast<const sockaddr *>(&here), sizeof here)) perror("hands: no port for the viewer");
        return made;
    }();
    static sockaddr_in viewer;
    static uint64_t asked;
    char byte[4];
    socklen_t size = sizeof viewer;
    while (recvfrom(s, byte, sizeof byte, MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&viewer), &size) > 0) asked = result.done;
    if (asked && result.done - asked < 2000000000) sendto(s, &result, sizeof result, MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&viewer), sizeof viewer);
}
// For the window: 1 and the newest result as numbers when there is a new one. out: pictures, ms, age in ms, then for each hand
// tracked, confidence, from thumb to index finger, whether they pinch, and 26 times x y z radius.
extern "C" int handsLook(float *out) {
    static int s = -1;                  // the system closes it while the app is away; writing then would end the app
    static uint64_t asked;
    const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    if (!asked || now - asked > 500000000) {
        const sockaddr_in there = loopback(viewerPort);
        const int on = 1;
        asked = now;
        if (s < 0 && (s = socket(AF_INET, SOCK_DGRAM, 0)) >= 0) setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof on);
        if (sendto(s, "?", 1, MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&there), sizeof there) < 0) {
            close(s);
            s = -1;
        }
    }
    HandsResult r;
    int found = 0;
    while (recv(s, &r, sizeof r, MSG_DONTWAIT) == ssize_t(sizeof r)) found = 1;
    if (!found) return 0;
    *out++ = float(r.pictures);
    *out++ = r.ms;
    *out++ = float(now - r.ns) * 1e-6f;
    static HandPinch pinch[2];
    static int pinched[2];
    for (int i = 0; i < 2; ++i) {
        const Hand &h = r.hand[i];
        const float gap = hand_touch(&h);
        pinched[i] = h.tracked && hand_pinch(&pinch[i], pinched[i], r.ns, gap);
        *out++ = float(h.tracked);
        *out++ = h.confidence;
        *out++ = gap;
        *out++ = float(pinched[i]);
        for (const HandsJoint &j : h.joint) {
            for (float p : j.p) *out++ = p;
            *out++ = j.radius;
        }
    }
    return 1;
}

// As the head tracker (glassesd's slamfeed.c), below what draws. As ordinary threads they were pushed down to priority 31 while Safari played a film,
// a picture took 41 ms instead of 19, 13 of 30 a second were left, and the model lost the hands in between. Whatever starts later, the search for new
// hands, stays an ordinary thread.
static void likeTheHeadTracker() {
    thread_act_array_t threads = nullptr;
    mach_msg_type_number_t count = 0;
    unsigned raised = 0;
    if (task_threads(mach_task_self(), &threads, &count)) return;
    for (unsigned i = 0; i < count; ++i) {
        sched_param p{};
        p.sched_priority = 47;
        const pthread_t t = pthread_from_mach_thread_np(threads[i]);
        raised += t && !pthread_setschedparam(t, SCHED_RR, &p);
        mach_port_deallocate(mach_task_self(), threads[i]);
    }
    vm_deallocate(mach_task_self(), vm_address_t(threads), count * sizeof *threads);
    fprintf(stderr, "hands: %u of %u threads at a fixed priority\n", raised, count);
}
#ifdef RECORD
// RECORD=1 sh build.sh: every hand's joints in the USB log, for doing a wearer's movements again. Numbers only, no pictures: "hands: rec NS HAND",
// then in hexadecimal, 16 bits each, 26 places in tenths of a millimetre and the turns of palm, thumb tip and index tip in 1/32767. The sandbox lets
// this program write no files.
static void record(const HandsResult &r) {
    for (int h = 0; h < 2; ++h) {
        if (!r.hand[h].tracked) continue;
        char line[480];
        size_t n = size_t(snprintf(line, sizeof line, "hands: rec %llu %d ", static_cast<unsigned long long>(r.ns), h));
        const auto put = [&](float v) {n += size_t(snprintf(line + n, sizeof line - n, "%04x", unsigned(uint16_t(int16_t(std::fmax(-32767.f, std::fmin(32767.f, v)))))));};
        for (const HandsJoint &j : r.hand[h].joint) for (float v : j.p) put(v * 1e4f);
        for (int j : {int(HANDS_PALM), int(HANDS_THUMB_TIP), int(HANDS_INDEX_TIP)}) for (float v : r.hand[h].joint[j].q) put(v * 32767);
        fprintf(stderr, "%s\n", line);
    }
}
#endif
extern "C" int handsRun(int threads) {
    setvbuf(stderr, nullptr, _IOLBF, 0);
    if (!getuid() && (setgid(501) || setuid(501))) return perror("hands: setuid"), 1;
    void *const memory = mmap(nullptr, sizeof(HandsShared), PROT_READ | PROT_WRITE, MAP_SHARED, HANDS_MEMORY, 0);
    if (memory == MAP_FAILED) return perror("hands: no shared memory"), 1;
    HandsShared *const shared = static_cast<HandsShared *>(memory);
    if (shared->magic != HANDS_MAGIC || shared->size != sizeof *shared) return fprintf(stderr, "hands: glassesd has another version of hands_shared.h\n"), 1;
    char path[1024];
    uint32_t size = sizeof path;
    if (_NSGetExecutablePath(path, &size)) return 1;
    std::string folder = path, error;
    folder.resize(folder.rfind('/'));
    HandFinder *const finder = hands_open(folder + "/models", threads, error);
    if (!finder) return fprintf(stderr, "hands: %s\n", error.c_str()), 1;
    likeTheHeadTracker();
    fprintf(stderr, "hands: ready, uid %d\n", getuid());
    static HandsResult result;
    char bell[16];
    while (read(HANDS_BELL, bell, sizeof bell) > 0) {
        if (!atomic_load_explicit(&shared->full, memory_order_acquire)) continue;
        const uint64_t start = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        hands_find(finder, shared->ns, shared->picture[0], shared->picture[1], result);
        atomic_store_explicit(&shared->full, 0, memory_order_release);
        result.done = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        result.ms = float(result.done - start) * 1e-6f;
        ++result.pictures;
        hands_write(shared, &result);
#ifdef RECORD
        record(result);
#endif
        show(result);
    }
    return 0;
}
