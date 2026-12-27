// The colour camera's picture from the decoder's two planes to BGRA. Its stream says: all 256 steps, the matrix of BT.470BG (BT.601).
#pragma once
#include <stddef.h>
#include <stdint.h>

// One row; both of a pair of pixels get the pair's colour. Written so that the compiler does sixteen at once.
static inline void ycbcrRow(const uint8_t *__restrict light, const uint8_t *__restrict colour, uint8_t *__restrict bgra, size_t pairs) {
    for (size_t x = 0; x < pairs; ++x) {
        const int b = colour[2 * x] - 128, r = colour[2 * x + 1] - 128;
        const int blue = (454 * b + 128) >> 8, green = (-88 * b - 183 * r + 128) >> 8, red = (359 * r + 128) >> 8;
        for (int i = 0; i < 2; ++i) {
            const int y = light[2 * x + i], v[3] = {y + blue, y + green, y + red};
            for (int c = 0; c < 3; ++c) bgra[8 * x + 4 * i + c] = uint8_t(v[c] < 0 ? 0 : v[c] > 255 ? 255 : v[c]);
            bgra[8 * x + 4 * i + 3] = 255;
        }
    }
}
