// The glasses' control protocol on the wire: protobuf fields, gRPC messages and the few HTTP/2 frames one bidirectional stream needs.
// No I/O here, so tests/wire_test.cpp runs it on the Mac. Message and field numbers: FRAMES_TLS_GRPC_AND_INTRINSICS.md.
#pragma once
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <functional>
#include <string>
#include <vector>

namespace wire {
using Bytes = std::vector<uint8_t>;

// ---- protobuf ----
inline void varint(Bytes &out, uint64_t v) {
    for (; v >= 0x80; v >>= 7) out.push_back(uint8_t(v | 0x80));
    out.push_back(uint8_t(v));
}
inline void number(Bytes &out, uint32_t field, uint64_t v) {varint(out, uint64_t(field) << 3); varint(out, v);}
inline void bytes(Bytes &out, uint32_t field, const void *data, size_t size) {
    varint(out, uint64_t(field) << 3 | 2);
    varint(out, size);
    const uint8_t *p = static_cast<const uint8_t *>(data);
    out.insert(out.end(), p, p + size);
}
inline void message(Bytes &out, uint32_t field, const Bytes &sub) {bytes(out, field, sub.data(), sub.size());}
inline void text(Bytes &out, uint32_t field, const std::string &s) {bytes(out, field, s.data(), s.size());}

// One field at a time; next() is false at the end and for malformed input. A length-delimited field's bytes are data/size.
struct Reader {
    const uint8_t *p, *end;
    uint32_t field = 0, type = 0;
    uint64_t value = 0;
    const uint8_t *data = nullptr;
    size_t size = 0;
    Reader(const uint8_t *bytes, size_t count) : p(bytes), end(bytes + count) {}
    bool raw(uint64_t &v) {
        v = 0;
        for (unsigned shift = 0; p < end && shift < 64; shift += 7) {
            const uint8_t b = *p++;
            v |= uint64_t(b & 0x7f) << shift;
            if (!(b & 0x80)) return true;
        }
        return false;
    }
    bool next() {
        uint64_t tag;
        if (p >= end || !raw(tag)) return false;
        field = uint32_t(tag >> 3);
        type = tag & 7;
        value = 0;
        data = nullptr;
        size = 0;
        if (type == 0) return raw(value);
        if (type == 1 || type == 5) {
            const size_t n = type == 1 ? 8 : 4;
            if (size_t(end - p) < n) return false;
            memcpy(&value, p, n);
            p += n;
            return true;
        }
        uint64_t n;
        if (type != 2 || !raw(n) || n > uint64_t(end - p)) return false;
        data = p;
        size = size_t(n);
        p += n;
        return true;
    }
};
// The first number field `field` of a message, or 0 (proto3 leaves zeros out).
inline uint64_t numberIn(const uint8_t *data, size_t size, uint32_t field) {
    for (Reader r(data, size); r.next();) if (r.field == field && r.type == 0) return r.value;
    return 0;
}

// ---- the glasses' buttons ----
// One Input message: field 1 is a key event {1: 1 down, 2 up; 2: the key}. The keys are Linux key codes. These glasses send
// 139, 225, 224 and 353, seen with the buttons pressed one by one (2026-12-22): their volume pair has the codes that Linux calls
// brightness, and monado-aura's aura_grpc.cpp takes it for that. Its other codes are kept for other firmware. Updates `held` with the bits kern.axrpuck_buttons takes, and
// kX, the button XREAL calls X, which is ours alone.
enum : uint32_t {kHome = 1, kVolumeUp = 2, kVolumeDown = 4, kTop = 8, kX = 16};
inline uint32_t buttonOf(uint64_t key) {
    switch (key) {
    case 1: case 28: case 102: case 116: case 125: case 139: case 172: return kHome;
    case 2: case 115: case 225: return kVolumeUp;
    case 3: case 114: case 224: return kVolumeDown;
    case 4: case 148: case 149: case 243: case 244: case 353: case 373: case 431: return kX;
    default: return 0;
    }
}
template <typename Seen> inline void keyEvents(const uint8_t *data, size_t size, uint32_t &held, Seen seen) {
    for (Reader r(data, size); r.next();) {
        if (r.field != 1 || r.type != 2) continue;
        const uint64_t action = numberIn(r.data, r.size, 1), key = numberIn(r.data, r.size, 2);
        if (action != 1 && action != 2) continue;
        const uint32_t button = buttonOf(key);
        held = action == 1 ? held | button : held & ~button;
        seen(key, action == 1, button);
    }
}

// What the kernel is told: home and the volume pair as they are; home and X together are the Crown and the top button,
// visionOS's screenshot (Android XR takes one with the same two). `heldLong`: X was already used for something else.
inline uint32_t passedOn(uint32_t held, bool heldLong) {
    const bool both = (held & kHome) && (held & kX) && !heldLong;
    return (held & (kHome | kVolumeUp | kVolumeDown)) | (both ? uint32_t(kTop) : 0);
}
// The panels' brightness in per cent for the choice in Settings > Appearance, which visionOS keeps as a factor: low 0.7, medium 1,
// high 1.3. 90 is the most that the glasses confirmed (they take per cent and report tens; 100 brought no new report).
inline uint32_t brightnessOf(double factor) {return factor < 0.85 ? 30 : factor > 1.15 ? 90 : 60;}
// The lens tint after one press of the X button: 0 clear to 4 darkest, then clear again (the range of monado-aura's aura_shared.c).
enum : uint32_t {kTints = 5};
inline uint32_t nextTint(uint64_t level) {return level + 1 >= kTints ? 0 : uint32_t(level + 1);}

// ---- HTTP/2 ----
enum : uint8_t {kData = 0, kHeaders = 1, kReset = 3, kSettings = 4, kPing = 6, kGoAway = 7, kWindow = 8};
enum : uint8_t {kAck = 1, kEndStream = 1, kEndHeaders = 4, kPadded = 8};
inline void be32(uint8_t *at, uint32_t v) {for (int i = 0; i < 4; ++i) at[i] = uint8_t(v >> (24 - 8 * i));}
inline uint32_t be32(const uint8_t *at) {return uint32_t(at[0]) << 24 | uint32_t(at[1]) << 16 | uint32_t(at[2]) << 8 | at[3];}
inline void frame(Bytes &out, uint8_t type, uint8_t flags, uint32_t stream, const uint8_t *payload, size_t size) {
    uint8_t head[9] = {uint8_t(size >> 16), uint8_t(size >> 8), uint8_t(size), type, flags};
    be32(head + 5, stream);
    out.insert(out.end(), head, head + 9);
    if (size) out.insert(out.end(), payload, payload + size);
}
// The preface, our settings (no push, 16 MiB windows) and stream 1: POST /frames.service.Frames/StartStreaming.
inline Bytes opening() {
    static const char preface[] = "PRI * HTTP/2.0\r\n\r\nSM\r\n\r\n";
    Bytes out(preface, preface + 24);
    const uint8_t settings[12] = {0, 2, 0, 0, 0, 0, 0, 4, 1, 0, 0, 0};
    frame(out, kSettings, 0, 0, settings, sizeof settings);
    uint8_t window[4];
    be32(window, (16u << 20) - 65535);
    frame(out, kWindow, 0, 0, window, 4);
    static const char *const headers[][2] = {{":method", "POST"}, {":scheme", "https"},
        {":path", "/frames.service.Frames/StartStreaming"}, {":authority", "localhost"}, {"content-type", "application/grpc"},
        {"te", "trailers"}, {"grpc-accept-encoding", "identity"}, {"user-agent", "glassesd/1.0"}};
    Bytes block;
    for (const auto &h : headers) {
        block.push_back(0);  // literal, not indexed, new name; every string here is shorter than 127 bytes
        for (const char *s : h) {
            block.push_back(uint8_t(strlen(s)));
            block.insert(block.end(), s, s + strlen(s));
        }
    }
    frame(out, kHeaders, kEndHeaders, 1, block.data(), block.size());
    return out;
}
// A request (its fields without the id) as one gRPC message in one DATA frame. Requests are far below the 16 KiB frame limit.
inline Bytes request(uint64_t id, const Bytes &fields) {
    Bytes body(5);
    number(body, 1, id);
    body.insert(body.end(), fields.begin(), fields.end());
    be32(body.data() + 1, uint32_t(body.size() - 5));
    Bytes out;
    frame(out, kData, 0, 1, body.data(), body.size());
    return out;
}

// What arrives: feed() takes any split of the byte stream, appends what must be sent back to `reply` and calls `response` for every
// gRPC message. False when the stream is over or malformed; `why` says which.
struct Receiver {
    std::function<void(const uint8_t *, size_t)> response;
    Bytes in, grpc;
    uint32_t unacked = 0;
    std::string why;
    bool over(const char *reason, uint32_t code) {why = std::string(reason) + " " + std::to_string(code); return false;}
    bool feed(const uint8_t *data, size_t count, Bytes &reply) {
        in.insert(in.end(), data, data + count);
        size_t at = 0;
        bool alive = true;
        while (alive && in.size() - at >= 9) {
            const uint8_t *h = in.data() + at, *payload = h + 9;
            const uint32_t size = uint32_t(h[0]) << 16 | uint32_t(h[1]) << 8 | h[2], stream = be32(h + 5) & 0x7fffffff;
            if (size > 8u << 20) return over("oversized frame", size);
            if (in.size() - at < 9 + size_t(size)) break;
            at += 9 + size_t(size);
            alive = take(h[3], h[4], stream, payload, size, reply);
        }
        in.erase(in.begin(), in.begin() + long(at));
        return alive;
    }

private:
    bool take(uint8_t type, uint8_t flags, uint32_t stream, const uint8_t *payload, uint32_t size, Bytes &reply) {
        if (type == kSettings && !(flags & kAck)) frame(reply, kSettings, kAck, 0, nullptr, 0);
        if (type == kPing && !(flags & kAck) && size == 8) frame(reply, kPing, kAck, 0, payload, 8);
        if (type == kReset) return over("stream reset", size >= 4 ? be32(payload) : 0);
        if (type == kGoAway) return over("go away", size >= 8 ? be32(payload + 4) : 0);
        if (type == kHeaders && flags & kEndStream) return over("stream ended by headers", 0);
        if (type != kData) return true;
        if ((unacked += size) >= 65536) {
            uint8_t window[4];
            be32(window, unacked);
            frame(reply, kWindow, 0, 0, window, 4);
            frame(reply, kWindow, 0, 1, window, 4);
            unacked = 0;
        }
        size_t from = 0, to = size;
        if (flags & kPadded) {
            if (!size || payload[0] >= size) return over("bad padding", size);
            from = 1;
            to = size - payload[0];
        }
        if (stream == 1) grpc.insert(grpc.end(), payload + from, payload + to);
        size_t at = 0;
        while (grpc.size() - at >= 5) {
            const uint32_t n = be32(grpc.data() + at + 1);
            if (n > 16u << 20) return over("oversized message", n);
            if (grpc.size() - at < 5 + size_t(n)) break;
            if (!grpc[at]) response(grpc.data() + at + 5, n);
            at += 5 + size_t(n);
        }
        grpc.erase(grpc.begin(), grpc.begin() + long(at));
        return flags & kEndStream ? over("stream ended", 0) : true;
    }
};
}  // namespace wire
