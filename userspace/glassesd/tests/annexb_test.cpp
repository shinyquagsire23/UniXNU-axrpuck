#include <cassert>
#include <cmath>
#include <cstdio>
#include "../annexb.h"
#include "../ycbcr.h"
int main() {
    const std::vector<uint8_t> in = {0, 0, 0, 1, 0x40, 1, 7, 0, 0, 0, 1, 0x42, 1, 0, 0, 3, 1, 0, 0, 1, 0x44, 1, 9, 0, 0, 0, 1, 0x26, 1, 0xaf, 0, 0, 3, 0, 5, 0, 0};
    const Nals n = split(in.data(), in.size());
    assert(n.size() == 4 && n[0].type() == 32 && n[1].type() == 33 && n[2].type() == 34 && n[3].type() == 19);
    assert(n[0].size == 3 && n[1].size == 6 && n[2].size == 3 && n[3].size == 8);
    assert((pack(n) == std::vector<uint8_t>{0, 0, 0, 8, 0x26, 1, 0xaf, 0, 0, 3, 0, 5}));
    assert(split(in.data(), 0).empty() && split(in.data() + 4, 3).empty() && split(in.data(), 4).empty() && pack({}).empty());
    for (size_t cut = 0; cut <= in.size(); ++cut) {const std::vector<uint8_t> part(in.begin(), in.begin() + long(cut)); (void)pack(split(part.data(), part.size()));}
    puts("PASS: HEVC units");
    // Every colour, against the matrix itself: at most one step off.
    for (int b = 0; b < 256; ++b) for (int c = 0; c < 256; ++c) {
        uint8_t light[256], colour[256], out[1024];
        for (int y = 0; y < 256; ++y) {light[y] = uint8_t(y); colour[y] = uint8_t(y & 1 ? c : b);}
        ycbcrRow(light, colour, out, 128);
        for (int y = 0; y < 256; ++y) {
            const double want[3] = {y + 1.772 * (b - 128), y - 0.344136 * (b - 128) - 0.714136 * (c - 128), y + 1.402 * (c - 128)};
            for (int k = 0; k < 3; ++k) assert(std::fabs(out[4 * y + k] - std::fmin(255, std::fmax(0, want[k]))) <= 1.1);
            assert(out[4 * y + 3] == 255);
        }
    }
    puts("PASS: YCbCr to BGRA");
}
