// boot-arg slam-rec=1 (with slam=1): what the tracker was given and answered, for looking at quick turns on the Mac (slamrec.py). Starts at
// the first quick turn half a minute after the tracker did, keeps 40 seconds in memory, then sends them over the log as numbered lines of
// base64; without four quick turns in them (someone put the glasses on) it waits for the next one instead. Motion samples, our orientation at each picture and the tracker's raw results; no pictures.
#pragma once
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifndef SLAMREC_PAUSE
#define SLAMREC_PAUSE 5000        // microseconds between lines: about a minute for all
#endif
enum {SLAMREC_BYTES = 1500000, SLAMREC_LINE = 240, SLAMREC_TURNS = 4};
#pragma pack(push, 1)
struct SlamRecSample {uint8_t type; uint64_t ns; float gyro[3], accel[3];};                 // 'I', as the glasses send it
struct SlamRecPicture {uint8_t type; uint64_t ns, now; float q[4];};                        // 'P', now: when it was given to the tracker
struct SlamRecResult {uint8_t type; uint64_t ns, now; int8_t fit; double p[3], q[4], v[3], accel[3], ours[3], yaw;};   // 'R', ours: in our world
struct SlamRecHead {uint8_t type; uint64_t ns; float q[4], p[3];};                          // 'H', what the kernel gives visionOS at each picture
#pragma pack(pop)
struct SlamRec {
    int on;                 // 0 off, 1 waiting for a quick turn, 2 recording, 3 sending or done
    uint64_t first, start;  // the first picture's time, and the quick turn's
    unsigned turns;         // quick ones since then
    int quick;
    uint32_t used, sent;    // sent: lines, once all are
    uint8_t *bytes;
    void (*say)(const char *);
};
static inline size_t slamrec_line(const uint8_t *bytes, size_t count, char *out) {
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t n = 0;
    for (size_t i = 0; i < count; i += 3) {
        const uint32_t v = (uint32_t)bytes[i] << 16 | (i + 1 < count ? bytes[i + 1] << 8 : 0) | (i + 2 < count ? bytes[i + 2] : 0);
        out[n++] = digits[v >> 18];
        out[n++] = digits[v >> 12 & 63];
        out[n++] = i + 1 < count ? digits[v >> 6 & 63] : '=';
        out[n++] = i + 2 < count ? digits[v & 63] : '=';
    }
    out[n] = 0;
    return n;
}
static void *slamrec_send(void *context) {
    struct SlamRec *const r = context;
    char line[SLAMREC_LINE * 4 / 3 + 64];
    const uint32_t lines = (r->used + SLAMREC_LINE - 1) / SLAMREC_LINE;
    for (uint32_t n = 0; n < 2 * lines; ++n) {      // twice: the log may lose some
        const uint32_t i = n % lines, at = i * SLAMREC_LINE, count = r->used - at < SLAMREC_LINE ? r->used - at : SLAMREC_LINE;
        const int head = snprintf(line, sizeof line, "slamrec %u/%u ", i, lines);
        slamrec_line(r->bytes + at, count, line + head);
        r->say(line);
        usleep(SLAMREC_PAUSE);
    }
    r->say("slamrec sent");
    __atomic_store_n(&r->sent, lines, __ATOMIC_RELEASE);
    return NULL;
}
static inline void slamrec_add(struct SlamRec *r, const void *record, uint32_t size) {
    if (r->on == 2 && r->used + size <= SLAMREC_BYTES) {memcpy(r->bytes + r->used, record, size); r->used += size;}
}
static inline void slamrec_picture(struct SlamRec *r, uint64_t ns, uint64_t now, const float q[4]) {
    if (!r->on || r->on == 3) return;
    if (!r->first) r->first = ns;
    if (r->on == 2 && (ns - r->start > 40000000000ull || r->used + 4096 > SLAMREC_BYTES)) {
        if (r->turns < SLAMREC_TURNS) {
            r->on = 1;
            r->used = 0;
            r->say("slamrec: too few quick turns, waiting for the next");
            return;
        }
        r->on = 3;
        r->say("slamrec recorded, sending");
        pthread_t thread;
        if (!pthread_create(&thread, NULL, slamrec_send, r)) pthread_detach(thread);
        return;
    }
    struct SlamRecPicture p = {.type = 'P', .ns = ns, .now = now};
    memcpy(p.q, q, sizeof p.q);
    slamrec_add(r, &p, sizeof p);
}
static inline void slamrec_sample(struct SlamRec *r, uint64_t ns, const float gyro[3], const float accel[3]) {
    const float rate = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);     // rad/s; a turn ends when the head nearly stops
    const int turned = !r->quick && rate > 2.2f;
    if (turned || rate < 0.5f) r->quick = turned;
    if (r->on == 1 && r->first && ns > r->first && ns - r->first > 30000000000ull && turned) {
        if (!r->bytes) r->bytes = malloc(SLAMREC_BYTES);
        r->turns = 0;
        r->on = r->bytes ? 2 : 0;
        r->start = ns;
        r->say(r->bytes ? "slamrec: a quick turn, recording 40 seconds" : "slamrec: no memory");
    }
    r->turns += turned;
    struct SlamRecSample s = {.type = 'I', .ns = ns};
    memcpy(s.gyro, gyro, sizeof s.gyro);
    memcpy(s.accel, accel, sizeof s.accel);
    slamrec_add(r, &s, sizeof s);
}
