// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test of AxrpuckCameraFrames.h: cc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I.. (or package) camera_host.c
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "AxrpuckCameraFrames.h"
#define CHECK(x) do {if (!(x)) {printf("FAIL: line %d: %s\n", __LINE__, #x); exit(1);}} while (0)

static uint8_t picture[AXRPUCK_CAMERA_BYTES], sentPicture[AXRPUCK_CAMERA_BYTES], stream[2000000];
static uint8_t *at_ = picture;
static unsigned seen; static uint32_t lastCount;
static void whole(void *c) {
    struct AxrpuckCameraTimes t;
    (void)c;
    CHECK(axrpuck_camera_times(picture, &t));
    for (unsigned i = 0; i < AXRPUCK_CAMERA_PIXELS; i += 997) CHECK(picture[i] == (uint8_t)(i * 7 + t.count));
    CHECK(t.ns == 1000000000ull * t.count + 2000000);
    lastCount = t.count; ++seen;
}
static void draw(uint32_t n, unsigned shift) {
    const uint32_t mark = 0xdeadbeafu; const uint64_t ns = 1000000000ull * n, exposure = 4000000;
    for (unsigned i = 0; i < sizeof sentPicture; ++i) sentPicture[i] = (uint8_t)(i * 7 + n);
    uint8_t *l = sentPicture + AXRPUCK_CAMERA_PIXELS + shift;
    if (shift) memset(l - shift, 0, shift);
    memcpy(l, &mark, 4); memcpy(l + 4, &n, 4); memcpy(l + 20, &ns, 8); memcpy(l + 28, &exposure, 8);
}
// Sends sentPicture in payloads, each payload in transfers of `asked`; drop: leaves out one payload; error: marks one.
static void send(struct AxrpuckCameraStream *s, unsigned n, uint32_t payload, uint32_t asked, int drop, int error) {
    uint32_t at = 0; int k = 0;
    while (at < AXRPUCK_CAMERA_BYTES) {
        uint32_t data = payload - 12; if (data > AXRPUCK_CAMERA_BYTES - at) data = AXRPUCK_CAMERA_BYTES - at;
        memset(stream, 0, 12); stream[0] = 12; stream[1] = (uint8_t)(0x80 | (n & 1) | (at + data == AXRPUCK_CAMERA_BYTES ? 2 : 0) | (k == error ? 0x40 : 0));
        memcpy(stream + 12, sentPicture + at, data);
        if (k != drop) for (uint32_t o = 0; o < data + 12; ) {
            uint32_t c = data + 12 - o; if (c > asked) c = asked;
            uint8_t *copy = malloc(c); memcpy(copy, stream + o, c);      // its own block, so that reading past it is caught
            axrpuck_camera_transfer(s, &at_, copy, c, asked, whole, 0);
            free(copy); o += c;
            if (o == data + 12 && c == asked && data + 12 < payload) {uint8_t z = 0; axrpuck_camera_transfer(s, &at_, &z, 0, asked, whole, 0);}
        }
        at += data; ++k;
    }
}
int main(void) {
    static const uint32_t payloads[] = {262144, 65536, 131072, 656652, 8192}, transfers[] = {262144, 65536, 16384};
    struct AxrpuckCameraStream s;
    for (unsigned p = 0; p < 5; ++p) for (unsigned t = 0; t < 3; ++t) {
        if (transfers[t] > payloads[p]) continue;
        axrpuck_camera_reset(&s, payloads[p]); seen = 0;
        for (unsigned n = 1; n <= 6; ++n) {draw(n, n & 1 ? 4 : 0); send(&s, n, payloads[p], transfers[t], -1, -1); CHECK(seen == n && lastCount == n);}
        CHECK(s.good == 6 && !s.broken);
        draw(7, 0); send(&s, 7, payloads[p], transfers[t], 0, -1); CHECK(seen == 6);       // a payload lost
        draw(8, 0); send(&s, 8, payloads[p], transfers[t], -1, 0); CHECK(seen == 6);       // one marked bad
        draw(9, 0); send(&s, 9, payloads[p], transfers[t], -1, -1); CHECK(seen == 7 && lastCount == 9);
        CHECK(s.broken >= 1);
    }
    axrpuck_camera_reset(&s, 65536); seen = 0; srand(1);                                   // noise, then a picture
    for (int i = 0; i < 3000; ++i) {uint8_t b[600]; for (unsigned k = 0; k < sizeof b; ++k) b[k] = (uint8_t)rand();
        axrpuck_camera_transfer(&s, &at_, b, 1 + (uint32_t)rand() % 599, 600, whole, 0); CHECK(!seen && s.length <= AXRPUCK_CAMERA_BYTES);}
    for (unsigned n = 20; n < 23; ++n) {draw(n, 0); send(&s, n, 65536, 65536, -1, -1);}
    CHECK(seen >= 2 && lastCount == 22);
    memset(picture, 0, sizeof picture); struct AxrpuckCameraTimes t; CHECK(!axrpuck_camera_times(picture, &t));
    printf("PASS: pictures over payloads and transfers, lost and bad ones, noise, times\n");
    return 0;
}
