// SPDX-License-Identifier: BSD-2-Clause-Patent
// The sound of the DisplayPort input. The bridge hands it on as I2S to four pins of the audio block ("lpi_i2s1" in Android's device tree, the only
// I2S set that is switched on there); Android records it as its "handset microphone": MI2S-LPAIF_VA-TX-PRIMARY, 48 kHz, 16 bit, stereo
// (resourcemanager_niobe_qxr_wsa883x.xml). Here the audio DSP records it too: I2S source -> converter -> encoder -> shared memory, 10 ms at a time,
// into a ring that the app plays (AxrpuckAudioRing.h). Channel and memory are those of the sound output (AxrpuckDpAudio.cpp).
//
// The pins are inputs with a pull-down, Android's own resting state for them, and the DSP takes the clocks from outside: nothing here drives a
// pin against the bridge. The two votes are the ones Android's pin driver holds for its registers, asked of the DSP's resource manager like the
// port's clock (from outside), and are given back when the sound ends.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include "AxrpuckAudioReach.h"
#include "AxrpuckAudioRing.h"
#include "AxrpuckDpAudio.h"
#include "AxrpuckDpInSound.h"
#include "AxrpuckGpr.h"
#include "../drivers/QcomXnuUsbDebug/include/QcomXnuUsbDebug.h"

namespace {
constexpr uint32_t kPeriodBytes = AX_RING_PERIOD * AX_RING_CHANNELS * 2, kSlotBytes = 2048, kSlots = kDpInSoundBytes / kSlotBytes, kInFlight = 4;
static_assert(kPeriodBytes <= kSlotBytes && kInFlight <= kSlots, "buffer layout");
// lpi_pinctrl@3440000: a page a pin; clock, word select, data 0 and data 1 on pins 6 to 9, function 2.
constexpr uint64_t kPins = 0x3440000 + 6 * 0x1000;
constexpr uint32_t kPinCount = 4, kConfig = 0, kLevel = 4;
constexpr uint32_t kFields = 0x3ff, kAsInput = 1u | 2u << 2;            // pull-down, function 2, 2 mA, no output
constexpr uint32_t kGraphs[2] = {AR_SG_I2S, AR_SG_CAPTURE};

// The bridge's data was high in a quarter of all looks during a quiet tone: 16 bits in words of 32. The last way is only a test of the graph: the DSP's own
// clock, with the clock pins taken off it, so that nothing drives them against the bridge; what it records is thrown away.
struct Way {uint16_t bits; bool own;};
constexpr Way kWays[3] = {{32, false}, {16, false}, {32, true}};

struct Answer {uint32_t length; uint8_t data[AR_ANSWER_BYTES];};
struct State {
    IOLock *lock;                                      // the answers
    Answer answers[16];
    uint32_t head, count;
    uint32_t wanted;
    IOBufferMemoryDescriptor *ringMemory;
    AxRing *ring;
    volatile uint8_t *pins;
    uint8_t *buffer;
    uint64_t address;
    uint32_t token, handle, asked, back, errors;
    uint32_t line;                                     // the data pin that moved, from 1; 0: neither yet
    bool driving;                                      // the DSP's own clock could not be ended: its pins stay off the bridge
    uint32_t way;                                      // into kWays; the next one is tried when nothing comes
    int32_t peak;
    uint64_t ears;                                     // when a console last played on the emulated headset, ms
};
State *gS;

uint64_t nowMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
bool nextAnswer(ArAnswer &a, uint32_t ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    IOLockLock(gS->lock);
    while (!gS->count && mach_absolute_time() < deadline) IOLockSleepDeadline(gS->lock, &gS->count, deadline, THREAD_UNINT);
    const bool got = gS->count;
    Answer in = {};
    if (got) {
        in = gS->answers[gS->head];
        gS->head = (gS->head + 1) % 16;
        gS->count--;
    }
    IOLockUnlock(gS->lock);
    if (!got) return false;
    if (ar_parse(in.data, in.length, &a) == ArBad && !gS->errors++) printf("axrpuck dpin sound: an answer of %u bytes makes no sense\n", in.length);
    return true;
}
// Sends a command and waits up to 2 s for its result; the DSP's buffers that come back meanwhile are passed over.
bool command(const char *what, const uint8_t *packet, uint32_t length, uint32_t opcode) {
    uint32_t status = ~0u;
    if (length && axrpuck_dsp_sound_send(packet, length)) {
        const uint64_t end = nowMs() + 2000;
        ArAnswer a;
        for (uint64_t now = nowMs(); now < end && nextAnswer(a, (uint32_t)(end - now)); now = nowMs()) {
            if (a.token != gS->token || a.opcode == AR_OP_READ_DONE) continue;
            if (a.opcode == AR_OP_MEM_MAP_DONE) gS->handle = a.handle;
            else if (a.opcode == GPR_OP_BASIC_RESULT ? a.result_opcode != opcode : a.opcode != AR_OP_PRM_REQUEST_DONE && a.opcode != AR_OP_PRM_RELEASE_DONE) continue;
            status = a.status;
            break;
        }
    }
    if (status) printf("axrpuck dpin sound: %s: %#x\n", what, status);
    return !status;
}
bool graph(const char *what, uint32_t opcode, uint32_t subgraph) {
    uint8_t b[GPR_MAX_PACKET];
    return command(what, b, ar_graph_command(b, sizeof b, kDpInSoundPort, ++gS->token, opcode, subgraph), opcode);
}
bool clock(bool own, uint32_t hz) {
    uint8_t b[GPR_MAX_PACKET];
    return command("clock", b, ar_prm_clock(b, sizeof b, kDpInSoundPort, ++gS->token, own ? AR_CLK_VA_I2S_OWN : AR_CLK_VA_I2S_OUTSIDE, hz), hz ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE);
}
bool vote(uint32_t block, bool on) {
    uint8_t b[GPR_MAX_PACKET];
    return command(on ? "vote" : "vote back", b, ar_prm_vote(b, sizeof b, kDpInSoundPort, ++gS->token, block, on), on ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE);
}
uint32_t pin(uint32_t n, uint32_t at) {return *reinterpret_cast<volatile uint32_t *>(gS->pins + n * 0x1000 + at);}

void inputs(bool own) {
    for (uint32_t i = 0; i < kPinCount; ++i)
        *reinterpret_cast<volatile uint32_t *>(gS->pins + i * 0x1000 + kConfig) = (pin(i, kConfig) & ~kFields) | ((own || gS->driving) && i < 2 ? 1 : kAsInput);
    IOSleep(1);
}
// Which of the pins move: how often each was high among 1000 looks. Says so when a data pin moves for the first time.
bool listen() {
    uint32_t high[kPinCount] = {};
    for (uint32_t n = 0; n < 1000; ++n)
        for (uint32_t i = 0; i < kPinCount; ++i) high[i] += pin(i, kLevel) & 1;
    const uint32_t line = high[2] ? 1 : high[3] ? 2 : 0;
    if (!gS->asked || line != gS->line)
        printf("axrpuck dpin sound: high in 1000 looks: clock %u, words %u, data %u and %u\n", high[0], high[1], high[2], high[3]);
    if (line) gS->line = line;
    return high[0] && high[0] < 1000;
}
void ask() {
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t offset = gS->asked % kSlots * kSlotBytes;
    axrpuck_dsp_clean(gS->buffer + offset, kPeriodBytes);
    if (axrpuck_dsp_sound_send(b, ar_read(b, sizeof b, kDpInSoundPort, 0x10000u + gS->asked, gS->address + offset, gS->handle, kPeriodBytes))) gS->asked++;
}
void take(const ArAnswer &a, bool keep) {
    gS->back++;
    if (a.status) {gS->errors++; return;}
    const uint64_t offset = a.address - gS->address;
    if (offset > kDpInSoundBytes - kPeriodBytes) {gS->errors++; return;}
    const int16_t *in = reinterpret_cast<const int16_t *>(gS->buffer + offset);
    int16_t *out = axRingSamples(gS->ring);
    const uint32_t frames = (a.bytes < kPeriodBytes ? a.bytes : kPeriodBytes) / (AX_RING_CHANNELS * 2);
    const uint64_t at = gS->ring->written;
    for (uint32_t i = 0; i < frames * AX_RING_CHANNELS; ++i) {
        const int16_t v = in[i];
        if (keep) out[(at * AX_RING_CHANNELS + i) & (AX_RING_FRAMES * AX_RING_CHANNELS - 1)] = v;
        if (v > gS->peak) gS->peak = v;
        else if (-v > gS->peak) gS->peak = -v;
    }
    // A period that a console's headset got in between of is left out.
    uint64_t was = at;
    if (keep) (void)__atomic_compare_exchange_n(&gS->ring->written, &was, at + frames, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
}
// The console plays on the emulated controller's headset: the display's own sound is silent then, and its ring gets this one.
bool ears() {
    const uint64_t last = __atomic_load_n(&gS->ears, __ATOMIC_ACQUIRE);
    return last && nowMs() < last + 100;
}
bool wanted() {return __atomic_load_n(&gS->wanted, __ATOMIC_ACQUIRE);}

// Until the sound ends, or for 2 s when nothing comes or the data is on the other pin; true asks for another go at once.
bool record(const Way &way) {
    uint8_t b[GPR_MAX_PACKET];
    const ArFormat f = {48000, 16, AX_RING_CHANNELS}, outside = {48000, way.bits, AX_RING_CHANNELS};
    const uint32_t line = gS->line ? gS->line : 1;
    const uint32_t port = kDpInSoundPort;
    bool open[2] = {}, runs = true;
    if (!gS->handle && !command("map", b, ar_map(b, sizeof b, port, ++gS->token, gS->address, kDpInSoundBytes), AR_OP_MEM_MAP)) return false;
    open[0] = command("open i2s", b, ar_open_i2s_device(b, sizeof b, port, ++gS->token), AR_OP_GRAPH_OPEN);
    runs = open[0] && command("config i2s", b, ar_config_i2s_device(b, sizeof b, port, ++gS->token, &outside, AR_LPAIF_VA, 0, line, way.own), AR_OP_SET_CFG);
    if (runs) runs = open[1] = command("open capture", b, ar_open_capture_stream(b, sizeof b, port, ++gS->token), AR_OP_GRAPH_OPEN);
    runs = runs && command("config capture", b, ar_config_capture_stream(b, sizeof b, port, ++gS->token, &f), AR_OP_SET_CFG);
    for (uint32_t i = 0; i < 4 && runs; ++i) runs = i < 2 ? graph("prepare", AR_OP_GRAPH_PREPARE, kGraphs[i]) : graph("start", AR_OP_GRAPH_START, kGraphs[i - 2]);
    const uint64_t began = nowMs();
    uint64_t report = began + 2000, look = report;
    bool again = false;
    gS->asked = gS->back = gS->errors = 0;
    gS->peak = 0;
    if (runs) printf("axrpuck dpin sound: records, data line %u, %u bits, %s clock\n", line - 1, way.bits, way.own ? "own" : "the bridge's");
    while (runs && wanted()) {
        while (gS->asked - gS->back < kInFlight) {
            const uint32_t before = gS->asked;
            ask();
            if (gS->asked == before) break;
        }
        ArAnswer a;
        if (nextAnswer(a, 100)) {
            if (a.opcode == AR_OP_READ_DONE) take(a, !way.own && !ears());
            else if (a.opcode == GPR_OP_BASIC_RESULT && a.status && !gS->errors++) printf("axrpuck dpin sound: refused %#x: %#x\n", a.result_opcode, a.status);
        }
        const uint64_t now = nowMs();
        if (now >= look) {
            look = now + 2000;
            const bool moves = listen();
            if (moves && (!gS->back || way.own)) {gS->way = (gS->way + 1) % 3; again = true;}
            if (gS->line && gS->line != line) again = true;
        }
        if (now >= report || again) {
            printf("axrpuck dpin sound: %u periods in %llu ms, peak %d, errors %u\n", gS->back, now - began, gS->peak, gS->errors);
            gS->peak = 0;
            report = now + 30000;
            if (again) break;
        }
    }
    if (runs) for (uint32_t i = 2; i--;) (void)graph("stop", AR_OP_GRAPH_STOP, kGraphs[i]);
    for (uint32_t i = 2; i--;) if (open[i] && !graph("close", AR_OP_GRAPH_CLOSE, kGraphs[i]) && way.own) gS->driving = true;
    printf("axrpuck dpin sound: ended after %u periods\n", gS->back);
    return again;
}

[[noreturn]] void worker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "dpin sound");
    for (;;) {
        IOLockLock(gS->lock);
        while (!wanted()) IOLockSleep(gS->lock, &gS->wanted, THREAD_UNINT);
        IOLockUnlock(gS->lock);
        if (!axrpuck_dsp_sound(&gS->buffer, &gS->address)) {IOSleep(1000); continue;}
        const bool core = vote(AR_HW_LPASS, true), audio = core && vote(AR_HW_DCODEC, true);
        gS->asked = 0;
        if (audio) inputs(false);
        if (!audio || !listen()) printf("axrpuck dpin sound: %s\n", audio ? "no clock from the bridge" : "no votes, so its pins stay alone");
        else for (bool more = true; more && wanted();) {
            const Way way = kWays[gS->way];
            inputs(way.own);
            if (!clock(way.own, way.bits * 96000u)) break;
            more = record(way);
            (void)clock(way.own, 0);
            inputs(false);
        }
        if (audio) (void)vote(AR_HW_DCODEC, false);
        if (core) (void)vote(AR_HW_LPASS, false);
        for (uint32_t i = 0; i < 100 && wanted(); ++i) IOSleep(100);       // it should run and does not: another try in 10 s
    }
}
}  // namespace

void axrpuck_dpin_sound_answer(const uint8_t *packet, uint32_t length) {
    State *s = __atomic_load_n(&gS, __ATOMIC_ACQUIRE);
    if (!s) return;
    IOLockLock(s->lock);
    if (s->count < 16) {
        Answer &slot = s->answers[(s->head + s->count++) % 16];
        slot.length = length < sizeof slot.data ? length : (uint32_t)sizeof slot.data;
        memcpy(slot.data, packet, slot.length);
    }
    IOLockWakeup(s->lock, &s->count, false);
    IOLockUnlock(s->lock);
}
// From the USB poll, with interrupts off.
extern "C" void qcom_usb_debug_board_sound(const int16_t *samples, uint32_t frames, uint32_t gain) {
    State *s = __atomic_load_n(&gS, __ATOMIC_ACQUIRE);
    if (!s || frames > AX_RING_PERIOD) return;
    __atomic_store_n(&s->ears, nowMs(), __ATOMIC_RELEASE);
    int16_t *const out = axRingSamples(s->ring);
    uint64_t at = s->ring->written;
    for (uint32_t i = 0; i < frames * AX_RING_CHANNELS; ++i)
        out[(at * AX_RING_CHANNELS + i) & (AX_RING_FRAMES * AX_RING_CHANNELS - 1)] = int16_t(int64_t(samples[i]) * gain / 65536);
    (void)__atomic_compare_exchange_n(&s->ring->written, &at, at + frames, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
}
IOBufferMemoryDescriptor *axrpuck_dpin_sound_ring(void) {return gS ? gS->ringMemory : nullptr;}
void axrpuck_dpin_sound(bool on) {
    if (!gS || wanted() == on) return;
    IOLockLock(gS->lock);
    __atomic_store_n(&gS->wanted, on, __ATOMIC_RELEASE);
    IOLockWakeup(gS->lock, &gS->wanted, false);
    IOLockUnlock(gS->lock);
}
void axrpuck_dpin_sound_start(void) {
    State *s = IOMallocType(State);                    // zeroed
    s->lock = IOLockAlloc();
    s->ringMemory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryKernelUserShared),
                                                                round_page(AX_RING_BYTES), PAGE_SIZE);
    IOMemoryDescriptor *registers = IOMemoryDescriptor::withPhysicalAddress(kPins, kPinCount * 0x1000, kIODirectionInOut);
    IOMemoryMap *map = registers ? registers->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (!s->lock || !s->ringMemory || !map) {printf("axrpuck dpin sound: no memory\n"); return;}
    s->pins = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
    s->ring = static_cast<AxRing *>(s->ringMemory->getBytesNoCopy());
    memset(s->ring, 0, round_page(AX_RING_BYTES));
    s->ring->frames = AX_RING_FRAMES;
    s->ring->channels = AX_RING_CHANNELS;
    s->ring->rate = 48000;
    s->ring->magic = AX_RING_MAGIC;
    __atomic_store_n(&gS, s, __ATOMIC_RELEASE);
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
