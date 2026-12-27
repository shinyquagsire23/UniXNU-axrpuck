// On the Mac: hands_test MODELS. The tracker starts, finds nothing in empty and noisy pictures, and glassesd's side of the format holds.
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "../hands_core.h"
#define CHECK(x) do if (!(x)) {fprintf(stderr, "line %d: %s\n", __LINE__, #x); return 1;} while (0)
int main(int, char **v) {
    std::string error;
    HandFinder *const f = hands_open(v[1], 2, error);
    if (!f) return fprintf(stderr, "%s\n", error.c_str()), 1;
    CHECK(!hands_open("/nowhere", 2, error) && !error.empty());
    std::vector<uint8_t> left(HANDS_WIDTH * HANDS_HEIGHT), right(left.size());
    HandsResult r{};
    uint32_t s = 1;
    for (int i = 0; i < 40; ++i) {
        if (i >= 20) for (size_t k = 0; k < left.size(); ++k) {s = s * 1664525 + 1013904223; left[k] = uint8_t(s >> 26); right[k] = uint8_t(s >> 18 & 63);}
        hands_find(f, 1000000000ull + uint64_t(i) * 66666667, left.data(), right.data(), r);
        CHECK(r.ns == 1000000000ull + uint64_t(i) * 66666667 && !r.hand[0].tracked && !r.hand[1].tracked);
    }
    static HandsShared shared;
    HandsResult back;
    CHECK(!hands_read(&shared, &back));
    r.pictures = 7;
    hands_write(&shared, &r);
    CHECK(hands_read(&shared, &back) && back.pictures == 7 && back.ns == r.ns);
    atomic_fetch_add(&shared.seq, 1);
    CHECK(!hands_read(&shared, &back));
    puts("PASS: hand tracker starts, sees no hands where there are none, shared format");
}
