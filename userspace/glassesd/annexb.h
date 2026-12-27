// HEVC as the camera sends it (each unit behind 00 00 01) to what VideoToolbox takes (each behind its length, parameter sets apart).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <vector>
struct Nal {const uint8_t *bytes; size_t size; unsigned type() const {return bytes[0] >> 1 & 63;}};
using Nals = std::vector<Nal>;
inline Nals split(const uint8_t *bytes, size_t size) {
    Nals out;
    size_t start = 0, at = 0;
    bool open = false;
    const auto end = [&](size_t to) {
        while (to > start && !bytes[to - 1]) --to;      // the zeroes before the next start, or behind the last unit
        if (open && to - start >= 2) out.push_back({bytes + start, to - start});
    };
    while (at + 3 <= size) {
        if (bytes[at] || bytes[at + 1] || bytes[at + 2] != 1) {++at; continue;}
        end(at);
        start = at += 3;
        open = true;
    }
    if (open) end(size);
    return out;
}
inline std::vector<uint8_t> pack(const Nals &nals) {    // the pictures' units alone
    std::vector<uint8_t> out;
    for (const Nal &n : nals) {
        if (n.type() >= 32) continue;
        const uint8_t length[4] = {uint8_t(n.size >> 24), uint8_t(n.size >> 16), uint8_t(n.size >> 8), uint8_t(n.size)};
        out.insert(out.end(), length, length + 4);
        out.insert(out.end(), n.bytes, n.bytes + n.size);
    }
    return out;
}
