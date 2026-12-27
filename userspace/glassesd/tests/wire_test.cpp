#include "../wire.h"
#include <cstdio>
#include <cstdlib>
using namespace wire;
static int checks;
#define CHECK(x) do {++checks; if (!(x)) {printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); exit(1);}} while (0)
int main() {
    Bytes b;
    varint(b, 300);
    CHECK((b == Bytes{0xac, 2}));
    Bytes sub, msg;
    number(sub, 1, 1);
    message(msg, 7, sub);
    text(msg, 3, "xyz");
    number(msg, 9, ~0ull);
    Reader r(msg.data(), msg.size());
    CHECK(r.next() && r.field == 7 && r.type == 2 && numberIn(r.data, r.size, 1) == 1 && numberIn(r.data, r.size, 2) == 0);
    CHECK(r.next() && r.field == 3 && r.size == 3 && !memcmp(r.data, "xyz", 3));
    CHECK(r.next() && r.field == 9 && r.value == ~0ull);
    CHECK(!r.next());
    const uint8_t cut[] = {0x0a, 0x7f, 1};  // a length past the end
    Reader bad(cut, sizeof cut);
    CHECK(!bad.next());

    // Buttons: home down, volume up down and up in one message, then a key nobody knows, then home up.
    const auto event = [](Bytes &out, uint64_t action, uint64_t key) {
        Bytes e;
        number(e, 1, action);
        number(e, 2, key);
        message(out, 1, e);
    };
    uint32_t held = 0;
    unsigned seen = 0;
    const auto count = [&](uint64_t key, bool, uint32_t button) {++seen; CHECK((key == 777) == (button == 0));};
    Bytes keys;
    event(keys, 1, 102);
    keyEvents(keys.data(), keys.size(), held, count);
    CHECK(held == kHome && seen == 1);
    keys.clear();
    event(keys, 1, 2);
    event(keys, 2, 115);
    event(keys, 1, 114);
    event(keys, 1, 777);
    event(keys, 3, 102);  // neither down nor up
    keyEvents(keys.data(), keys.size(), held, count);
    CHECK(held == (kHome | kVolumeDown) && seen == 5);
    keys.clear();
    event(keys, 2, 1);
    event(keys, 2, 3);
    event(keys, 1, 353);
    keyEvents(keys.data(), keys.size() - 1, held, count);  // cut short: the last event does not count
    CHECK(held == 0 && seen == 7);
    keyEvents(keys.data(), keys.size(), held, count);
    CHECK(held == kX && seen == 10);

    CHECK(buttonOf(139) == kHome && buttonOf(225) == kVolumeUp && buttonOf(224) == kVolumeDown && buttonOf(353) == kX);

    CHECK(brightnessOf(0.7f) == 30 && brightnessOf(1) == 60 && brightnessOf(1.3f) == 90);
    CHECK(nextTint(0) == 1 && nextTint(3) == 4 && nextTint(4) == 0 && nextTint(~0ull) == 0);
    CHECK(!((kHome | kVolumeUp | kVolumeDown | kTop) & kX));
    CHECK(passedOn(kHome, false) == kHome && passedOn(kX, false) == 0 && passedOn(kVolumeUp | kX, false) == kVolumeUp);
    CHECK(passedOn(kHome | kX, false) == (kHome | kTop) && passedOn(kHome | kX, true) == kHome);
    const Bytes open = opening();
    CHECK(!memcmp(open.data(), "PRI * HTTP/2.0\r\n\r\nSM\r\n\r\n", 24) && open[24 + 3] == kSettings && open[24 + 21 + 3] == kWindow);
    CHECK(open[24 + 21 + 13 + 3] == kHeaders && open[24 + 21 + 13 + 4] == kEndHeaders);
    const Bytes req = request(5, msg);
    CHECK(req[3] == kData && req[8] == 1 && be32(req.data() + 10) == req.size() - 14 && numberIn(req.data() + 14, req.size() - 14, 1) == 5);

    // A conversation in every split size: settings, ping, two messages in three frames (one padded), then the end.
    Bytes body, all, m1 = {1, 2, 3}, m2(70000, 9);
    for (const Bytes &m : {m1, m2}) {
        uint8_t head[5] = {};
        be32(head + 1, uint32_t(m.size()));
        body.insert(body.end(), head, head + 5);
        body.insert(body.end(), m.begin(), m.end());
    }
    const uint8_t ping[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    frame(all, kSettings, 0, 0, nullptr, 0);
    frame(all, kPing, 0, 0, ping, 8);
    frame(all, kData, 0, 1, body.data(), 6);
    Bytes padded = {4};
    padded.insert(padded.end(), body.begin() + 6, body.begin() + 100);
    padded.insert(padded.end(), 4, 0);
    frame(all, kData, kPadded, 1, padded.data(), padded.size());
    frame(all, kData, 0, 1, body.data() + 100, body.size() - 100);
    const size_t live = all.size();
    frame(all, kData, kEndStream, 1, nullptr, 0);
    for (size_t step : {size_t(1), size_t(7), size_t(1000), all.size()}) {
        Receiver rx;
        std::vector<Bytes> got;
        rx.response = [&](const uint8_t *p, size_t n) {got.emplace_back(p, p + n);};
        Bytes reply;
        bool alive = true;
        for (size_t at = 0; at < all.size(); at += step) {
            const size_t n = std::min(step, all.size() - at);
            alive = rx.feed(all.data() + at, n, reply);
            CHECK(alive == (at + n < live + 9));
        }
        CHECK(!alive && got.size() == 2 && got[0] == m1 && got[1] == m2 && rx.why == "stream ended 0");
        CHECK(reply.size() == 9 + 17 + 13 + 13 && reply[3] == kSettings && reply[4] == kAck && !memcmp(reply.data() + 18, ping, 8));
    }
    printf("PASS: wire format, %d checks\n", checks);
}
