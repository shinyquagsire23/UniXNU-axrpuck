// Host checks for AxrpuckAudioMix.c.
#include <math.h>
#include <stdio.h>

#include "AxrpuckAudioMix.h"

static int failures;
#define CHECK(condition) \
    do { \
        if (!(condition)) { \
            fprintf(stderr, "%s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #condition); \
            failures++; \
        } \
    } while (0)

int main(void) {
    AXAudioMix mix;
    AXAudioMixInit(&mix, 0.5f);

    // A bypassed crossover hands L, L, R, R: unity stereo.
    float block[4 * 480];
    for (int i = 0; i < 480; i++) {
        block[i * 4] = block[i * 4 + 1] = 0.25f;
        block[i * 4 + 2] = block[i * 4 + 3] = -0.5f;
    }
    AXAudioMixBlock(&mix, block, 480, 1000);
    CHECK(block[0] == 0.25f && block[1] == -0.5f && block[479 * 2] == 0.25f && block[479 * 2 + 1] == -0.5f);
    AXAudioMixBlock(&mix, (float[4]){0}, 1, 1300);
    AXAudioMixBlock(&mix, (float[4]){0}, 1, 1400);
    AXAudioMixCounters c = AXAudioMixTake(&mix);
    CHECK(c.frames == 482 && c.blocks == 3 && c.longestGap == 300 && c.inPeak == 0.5f && c.outPeak == 0.5f);
    c = AXAudioMixTake(&mix);
    CHECK(c.frames == 482 && c.longestGap == 0 && c.inPeak == 0 && c.outPeak == 0);

    // Muting ramps down across one block and then stays silent.
    for (int i = 0; i < 4 * 480; i++) block[i] = 0.5f;
    AXAudioMixSetGain(&mix, 0);
    AXAudioMixBlock(&mix, block, 480, 2000);
    CHECK(block[0] > 0.49f && fabsf(block[479 * 2]) < 1e-4f);
    for (int i = 0; i < 4 * 480; i++) block[i] = 0.5f;
    AXAudioMixTake(&mix);
    AXAudioMixBlock(&mix, block, 480, 2100);
    CHECK(block[0] == 0 && AXAudioMixTake(&mix).outPeak == 0);

    // Not-a-number samples are dropped, loud ones stay below full scale.
    AXAudioMixSetGain(&mix, 1);
    AXAudioMixBlock(&mix, (float[4]){0}, 1, 2200);
    float loud[4] = {NAN, 4.0f, -INFINITY, -8.0f};
    AXAudioMixBlock(&mix, loud, 1, 2300);
    CHECK(loud[0] > 0.37f && loud[0] < 0.38f && loud[1] < -0.74f && loud[1] > -0.76f);

    // The limiter keeps the balance between the sides, holds the ceiling, and is gone again after a second of quiet sound.
    AXAudioMix loudMix;
    AXAudioMixInit(&loudMix, 2.0f);
    for (int round = 0; round < 101; round++) {
        float level = round ? 0.05f : 0.5f;
        for (int i = 0; i < 480; i++) {
            float x = level * sinf((float)i * 0.0654498f);
            block[i * 4] = block[i * 4 + 1] = x;
            block[i * 4 + 2] = block[i * 4 + 3] = x / 2;
        }
        AXAudioMixBlock(&loudMix, block, 480, 1);
        float left = 0, right = 0;
        for (int i = 0; i < 480; i++) {
            left = fmaxf(left, fabsf(block[i * 2]));
            right = fmaxf(right, fabsf(block[i * 2 + 1]));
        }
        CHECK(left <= 0.7501f && fabsf(right - left / 2) < 0.01f);
        if (round == 0) CHECK(left > 0.74f);
        if (round == 100) CHECK(fabsf(left - 0.2f) < 0.002f);
    }

    AXAudioMixReset(&mix);
    c = AXAudioMixTake(&mix);
    CHECK(c.frames == 0 && c.blocks == 0);
    AXAudioMixBlock(&mix, loud, 0, 1);
    CHECK(AXAudioMixTake(&mix).blocks == 0);

    if (failures == 0) printf("AxrpuckAudioMixTests: passed\n");
    return failures != 0;
}
