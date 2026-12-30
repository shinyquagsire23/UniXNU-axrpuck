// SPDX-License-Identifier: BSD-2-Clause-Patent
// Sound over DisplayPort (boot-arg dpaud; needs adsp=2 ucsi=1 dp=4). The audio DSP plays: this driver opens its graph manager over the
// GLINK channel "adsp_apps", builds shared memory -> PCM decoder -> converter -> DisplayPort sink, switches the DisplayPort controller's
// audio packets on and keeps four 10 ms buffers queued. Sources of every value: DP_AUDIO.md.
//
//   dpaud=1  the plug-in's sound (aud=1), silence until it plays
//   dpaud=2  a test tone for 30 s, left 500 Hz and right 1 kHz at -18 dBFS, then as 1; needs nothing from visionOS
//   dpaud=3  only answers the channel and asks the DSP whether its audio framework is ready: no SMMU, no graph, no DP register
//   +16      first asks the DSP's resource manager for the LPASS hardware block (a diagnostic; Linux does not for DisplayPort)
//
// The DSP reads one 16 KiB buffer through a translated domain of its own for the two streams Android's device tree gives msm-audio-ion;
// tables and buffer stay until the board resets, also after an error.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckAudioReach.h"
#include "AxrpuckAudioRing.h"
#include "AxrpuckDpAudio.h"
#include "AxrpuckGpr.h"
#include "AxrpuckSmmu.h"

namespace {
constexpr uint32_t kIntentSize = 512, kIntentCount = 20;   // the device tree's qcom,intents of qcom,gpr
constexpr uint32_t kPort = 0x2001;                         // our GPR port; every answer comes back to it
constexpr uint32_t kPrmPort = 7;                           // the q6prm service's port (device tree reg), as audio_prm_dlkm sends
constexpr uint32_t kAnswers = 16, kAnswerBytes = AR_ANSWER_BYTES;
constexpr uint32_t kChannels = AX_RING_CHANNELS, kPeriodFrames = AX_RING_PERIOD, kPeriodBytes = kPeriodFrames * kChannels * 2;
constexpr uint32_t kSlots = 8, kSlotBytes = 2048, kInFlight = 4;
constexpr uint32_t kPage = 4096, kBufferBytes = kSlots * kSlotBytes, kTablePages = 3;
static_assert(kPeriodBytes <= kSlotBytes && kInFlight <= kSlots && !(kBufferBytes % kPage) && !(kDpInSoundBytes % kPage), "buffer layout");
// msm-audio-ion: streams 0x1001 and 0x1061, IOVA pool 0x10000000..0x1fffffff; the DSP takes an address as IOVA | (stream & 0xf) << 32.
constexpr uint16_t kStreams[2] = {0x1001, 0x1061};
constexpr uint64_t kIova = 0x10000000, kDspAddress = kIova | 1ull << 32;
constexpr uint32_t kToneSeconds = 30;

struct Answer {uint32_t length; uint8_t data[kAnswerBytes];};
struct State {
    AxrpuckAdspChannel *channel;
    IOLock *lock;                      // the answers and up
    Answer answers[kAnswers];
    uint32_t head, count, lost;
    bool up;
    unsigned mode, prm;
    bool ready;                        // the DSP's audio framework answered
    IOLock *memoryLock;                // the next three: sound out and sound in come at any time
    int mapped;                        // 0: not tried, 1, or -1: failed
    IOBufferMemoryDescriptor *memory;  // the tables, the buffer, and the DisplayPort input's buffer
    uint8_t *buffer;
    AxrpuckSmmuDomain domains[2];
    IOBufferMemoryDescriptor *ringMemory;
    AxRing *ring;
    AxRingReader reader;
    uint32_t token, handle, inFlight, toneAt, toneLeft, errors;
    uint64_t next, done, sound;        // periods sent, periods the DSP returned, periods that held sound
    int32_t peak;
};
State *gA;

uint64_t nowMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
void clean(const void *p, size_t bytes) {
    for (uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~63ul, end = reinterpret_cast<uintptr_t>(p) + bytes; a < end; a += 64)
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

// ---- the channel. Both callbacks run on the DSP thread: copy and wake. ----
void dspState(void *, int up) {
    IOLockLock(gA->lock);
    gA->up = up != 0;
    IOLockWakeup(gA->lock, &gA->count, false);
    IOLockUnlock(gA->lock);
}
void dspReceive(void *, const uint8_t *data, uint32_t length) {
    GprPacket p;
    if (gpr_decode(data, length, &p) == GprOk && p.dst_port == kDpInSoundPort) return axrpuck_dpin_sound_answer(data, length);
    IOLockLock(gA->lock);
    if (gA->count < kAnswers) {
        Answer &slot = gA->answers[(gA->head + gA->count++) % kAnswers];
        slot.length = length < kAnswerBytes ? length : kAnswerBytes;
        memcpy(slot.data, data, slot.length);
    } else {
        gA->lost++;
    }
    IOLockWakeup(gA->lock, &gA->count, false);
    IOLockUnlock(gA->lock);
}
// The next answer, waiting up to ms; false on a timeout.
bool nextAnswer(ArAnswer &a, uint32_t ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    for (;;) {
        Answer in;
        IOLockLock(gA->lock);
        while (!gA->count && mach_absolute_time() < deadline) IOLockSleepDeadline(gA->lock, &gA->count, deadline, THREAD_UNINT);
        if (!gA->count) {IOLockUnlock(gA->lock); return false;}
        in = gA->answers[gA->head];
        gA->head = (gA->head + 1) % kAnswers;
        gA->count--;
        IOLockUnlock(gA->lock);
        if (ar_parse(in.data, in.length, &a) != ArBad) return true;
    }
}
bool send(const uint8_t *packet, uint32_t length) {return length && axrpuck_adsp_send(gA->channel, packet, length) == 0;}
void returned(const ArAnswer &a);

// Sends a command and waits up to 2 s for its result. Buffers the DSP returns meanwhile are counted, not dropped.
bool command(const char *what, const uint8_t *packet, uint32_t length, uint32_t opcode) {
    if (!send(packet, length)) {printf("axrpuck dpaud: %s not sent (%u bytes)\n", what, length); return false;}
    const uint32_t token = gA->token;
    const uint64_t end = nowMs() + 2000;
    for (uint64_t now = nowMs(); now < end; now = nowMs()) {
        ArAnswer a;
        if (!nextAnswer(a, (uint32_t)(end - now))) break;
        if (a.opcode == AR_OP_WRITE_DONE) {returned(a); continue;}
        if (a.token != token) continue;
        const bool mapped = opcode == AR_OP_MEM_MAP && a.opcode == AR_OP_MEM_MAP_DONE;
        const bool voted = opcode == AR_OP_PRM_REQUEST && a.opcode == AR_OP_PRM_REQUEST_DONE;
        const bool basic = a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == opcode;
        if (!mapped && !voted && !basic) continue;
        if (mapped) gA->handle = a.handle;
        if (a.status || (basic && opcode == AR_OP_MEM_MAP)) {printf("axrpuck dpaud: %s refused, status %#x\n", what, a.status); return false;}
        printf("axrpuck dpaud: %s ok\n", what);
        return true;
    }
    printf("axrpuck dpaud: %s got no answer\n", what);
    return false;
}

// ---- memory ----
void faults(const char *when) {
    for (unsigned i = 0; i < 2; ++i) {
        const AxrpuckSmmuFault f = axrpuck_smmu_fault(&gA->domains[i]);
        if (f.fsr & 0xc00001fe) printf("axrpuck dpaud: smmu fault on %#x %s: fsr %#x fsynr %#x address %#llx\n", kStreams[i], when, f.fsr, f.fsynr, f.address);
    }
}
bool mapNow() {
    constexpr uint32_t bytes = kTablePages * kPage + kBufferBytes + kDpInSoundBytes;
    gA->memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), bytes, 0x0000fffffffff000ull);
    if (!gA->memory || gA->memory->prepare() != kIOReturnSuccess) return false;
    uint64_t *l1 = static_cast<uint64_t *>(gA->memory->getBytesNoCopy());
    IOByteCount segment = 0;
    const uint64_t pa = gA->memory->getPhysicalSegment(0, &segment, kIOMemoryMapperNone);
    if (!l1 || !pa || (pa & (kPage - 1)) || segment < bytes) return false;
    memset(l1, 0, bytes);
    uint64_t *l2 = l1 + 512, *l3 = l1 + 1024;
    gA->buffer = reinterpret_cast<uint8_t *>(l1) + kTablePages * kPage;
    l1[kIova >> 30] = (pa + kPage) | 3;
    l2[(kIova >> 21) & 511] = (pa + 2 * kPage) | 3;
    // XN, nG, AF, inner shareable, read and write, write-back: the audio device is dma-coherent. Only the buffer's pages are mapped.
    for (unsigned i = 0; i < (kBufferBytes + kDpInSoundBytes) / kPage; ++i)
        l3[((kIova >> 12) & 511) + i] = (pa + (kTablePages + i) * kPage) | 0x0060000000000f43ull;
    clean(l1, bytes);
    for (unsigned i = 0; i < 2; ++i)
        if (!axrpuck_smmu_attach(i ? "dpaud1" : "dpaud0", kStreams[i], 0, pa, 32, false, &gA->domains[i])) return false;
    return true;
}

bool mapMemory() {
    IOLockLock(gA->memoryLock);
    if (!gA->mapped) gA->mapped = mapNow() ? 1 : -1;
    const bool ok = gA->mapped > 0;
    IOLockUnlock(gA->memoryLock);
    return ok;
}

// ---- the stream ----
// 4096 sin(2 pi k / 96), the first quarter.
constexpr int16_t kQuarter[25] = {0, 268, 535, 799, 1060, 1317, 1567, 1812, 2048, 2276, 2493, 2701, 2896, 3080, 3250, 3406, 3547, 3674, 3784,
                                  3879, 3956, 4017, 4061, 4087, 4096};
int16_t sine(uint32_t k) {
    k %= 96;
    const uint32_t half = k % 48;
    const int16_t v = kQuarter[half <= 24 ? half : 48 - half];
    return k < 48 ? v : (int16_t)-v;
}
bool fill(int16_t *out) {
    if (gA->toneLeft) {
        for (uint32_t i = 0; i < kPeriodFrames; ++i, ++gA->toneAt) {
            out[2 * i] = sine(gA->toneAt);
            out[2 * i + 1] = sine(2 * gA->toneAt);
        }
        if (!--gA->toneLeft) printf("axrpuck dpaud: tone sent, now the plug-in's sound\n");
        return true;
    }
    return axRingTake(&gA->reader, gA->ring, axRingSamples(gA->ring), out) != 0;
}
// Fills and queues the next period.
bool submit() {
    const uint32_t offset = (uint32_t)(gA->next % kSlots) * kSlotBytes;
    int16_t *out = reinterpret_cast<int16_t *>(gA->buffer + offset);
    if (fill(out)) {
        gA->sound++;
        for (uint32_t i = 0; i < kPeriodFrames * kChannels; ++i) {
            const int32_t v = out[i] < 0 ? -out[i] : out[i];
            if (v > gA->peak) gA->peak = v;
        }
    }
    clean(out, kPeriodBytes);
    uint8_t b[GPR_MAX_PACKET];
    if (!send(b, ar_write(b, sizeof b, kPort, (uint32_t)gA->next, kDspAddress + offset, gA->handle, kPeriodBytes))) return false;
    gA->next++;
    gA->inFlight++;
    return true;
}
void returned(const ArAnswer &a) {
    if (a.status && !gA->errors++) printf("axrpuck dpaud: the DSP returned buffer %u with status %#x\n", a.token, a.status);
    if (gA->inFlight) gA->inFlight--;
    gA->done++;
}
bool graph(const char *what, uint32_t opcode, uint32_t subgraph) {
    uint8_t b[GPR_MAX_PACKET];
    return command(what, b, ar_graph_command(b, sizeof b, kPort, ++gA->token, opcode, subgraph), opcode);
}
bool openGraphs() {
    uint8_t b[GPR_MAX_PACKET];
    const ArFormat f = {48000, 16, kChannels};
    return command("map", b, ar_map(b, sizeof b, kPort, ++gA->token, kDspAddress, kBufferBytes), AR_OP_MEM_MAP) &&
           command("open dp", b, ar_open_dp_device(b, sizeof b, kPort, ++gA->token), AR_OP_GRAPH_OPEN) &&
           command("config dp", b, ar_config_dp_device(b, sizeof b, kPort, ++gA->token, &f, 0, 0), AR_OP_SET_CFG) &&
           command("open stream", b, ar_open_playback_stream(b, sizeof b, kPort, ++gA->token), AR_OP_GRAPH_OPEN) &&
           command("config stream", b, ar_config_playback_stream(b, sizeof b, kPort, ++gA->token, &f), AR_OP_SET_CFG) &&
           command("config input", b, ar_config_playback_shmem(b, sizeof b, kPort, ++gA->token, &f), AR_OP_SET_CFG);
}
bool startGraphs() {
    return graph("prepare dp", AR_OP_GRAPH_PREPARE, AR_SG_DP) && graph("prepare stream", AR_OP_GRAPH_PREPARE, AR_SG_PLAY) &&
           graph("start dp", AR_OP_GRAPH_START, AR_SG_DP) && graph("start stream", AR_OP_GRAPH_START, AR_SG_PLAY);
}

void report(const char *when, uint64_t since) {
    const uint64_t ms = nowMs() - since;
    const AxRingReader &r = gA->reader;
    printf("axrpuck dpaud %s: %llu.%llu s, %llu frames played (%llu/s), %llu periods with sound, peak %d; ring: starts %u dry %u jumps %u "
           "slewed %u distance %d; errors %u lost %u\n", when, ms / 1000, ms % 1000 / 100, gA->done * kPeriodFrames,
           ms ? gA->done * kPeriodFrames * 1000 / ms : 0, gA->sound, gA->peak, r.starts, r.dry, r.jumps, r.slewed, r.average / 256,
           gA->errors, gA->lost);
    gA->peak = 0;
}

// Keeps the DSP's queue full until the board resets. The graph runs on silence between sounds.
void play() {
    const uint64_t began = nowMs();
    uint64_t nextReport = began + 2000;
    bool stalled = false;
    for (;;) {
        while (gA->inFlight < kInFlight && submit()) {}
        ArAnswer a;
        if (nextAnswer(a, 1000)) {
            if (a.opcode == AR_OP_WRITE_DONE) {returned(a); stalled = false;}
            else if (a.opcode == GPR_OP_BASIC_RESULT && a.status && !gA->errors++)
                printf("axrpuck dpaud: the DSP refused %#x with status %#x\n", a.result_opcode, a.status);
        } else if (!stalled) {
            stalled = true;
            report("STALLED", began);
            faults("at the stall");
            axrpuck_dp_audio_report("at the stall");
        }
        const uint64_t now = nowMs();
        if (now >= nextReport) {
            report("playing", began);
            faults("while playing");
            if (now - began < 5000) axrpuck_dp_audio_report("playing");
            nextReport = now + (now - began < 60000 ? 10000 : 60000);
        }
    }
}

bool frameworkReady() {
    uint8_t b[GPR_HEADER_BYTES];
    uint32_t status = ~0u;
    for (unsigned tries = 0; tries < 100; ++tries) {
        const GprPacket q = {.dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS, .src_port = kPort, .dst_port = GPR_PORT_APM,
                             .token = ++gA->token, .opcode = GPR_OP_APM_GET_SPF_STATE};
        send(b, gpr_encode(b, sizeof b, &q, nullptr, 0));
        ArAnswer a;
        while (nextAnswer(a, 200)) {
            if (a.opcode != GPR_OP_APM_SPF_STATE) {status = a.status | 0x10000; continue;}
            status = a.status;
            break;
        }
        if (status == 1) {printf("axrpuck dpaud: the DSP's audio framework is ready (%u tries)\n", tries + 1); return true;}
        IOSleep(50);
    }
    printf("axrpuck dpaud: the audio framework is not ready (last answer %#x)\n", status);
    return false;
}

template <typename F> bool waitFor(uint32_t seconds, F done) {
    for (uint32_t i = 0; i < seconds * 10; ++i) {
        if (done()) return true;
        IOSleep(100);
    }
    return done();
}
void audioThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "dpaud");
    if (!waitFor(300, [] {IOLockLock(gA->lock); const bool up = gA->up; IOLockUnlock(gA->lock); return up;})) {
        printf("axrpuck dpaud: the DSP did not open adsp_apps\n");
        return;
    }
    printf("axrpuck dpaud: adsp_apps is up\n");
    if (!frameworkReady() || gA->mode == 3) return;
    __atomic_store_n(&gA->ready, true, __ATOMIC_RELEASE);
    // The graph's clock comes from the DisplayPort stream, so nothing of it is set up before there is one.
    if (!waitFor(300, axrpuck_dp_stream_up)) {printf("axrpuck dpaud: no DisplayPort stream\n"); return;}
    if (!axrpuck_dp_has_audio()) {printf("axrpuck dpaud: the glasses are the sink, they take sound over USB\n"); return;}
    axrpuck_dp_audio_report("before");
    if (gA->prm) {
        uint8_t b[GPR_MAX_PACKET];
        (void)command("lpass vote", b, ar_prm_vote(b, sizeof b, kPrmPort, ++gA->token, AR_HW_LPASS, 1), AR_OP_PRM_REQUEST);
    }
    printf("axrpuck dpaud: mapping %u bytes at %#llx for the DSP\n", kBufferBytes, kIova);
    IOSleep(300);   // the line reaches the log first: on sm8550 a translated domain for these streams reset the board (DP_AUDIO.md)
    if (!mapMemory()) {printf("axrpuck dpaud: no memory for the DSP\n"); return;}
    if (!openGraphs()) {faults("at open"); return;}
    if (axrpuck_dp_audio_on(kChannels)) {printf("axrpuck dpaud: the DisplayPort controller took no audio\n"); return;}
    axrpuck_dp_audio_report("on");
    if (!startGraphs()) {faults("at start"); return;}
    if (gA->mode == 2) gA->toneLeft = kToneSeconds * 100;
    printf("axrpuck dpaud: %s\n", gA->toneLeft ? "playing the test tone" : "playing");
    play();
}
}  // namespace

void axrpuck_dsp_clean(const void *p, size_t bytes) {clean(p, bytes);}
bool axrpuck_dsp_sound_send(const uint8_t *packet, uint32_t length) {return send(packet, length);}
bool axrpuck_dsp_sound(uint8_t **buffer, uint64_t *address) {
    if (!gA || !__atomic_load_n(&gA->ready, __ATOMIC_ACQUIRE) || !mapMemory()) return false;
    *buffer = gA->buffer + kBufferBytes;
    *address = kDspAddress + kBufferBytes;
    return true;
}

extern "C" IOBufferMemoryDescriptor *axrpuck_dp_audio_ring(void) {return gA ? gA->ringMemory : nullptr;}

// From axrpuck_adsp_start, before the DSP runs: the DSP opens the channel as soon as it is up.
extern "C" void axrpuck_dp_audio_start(void) {
    unsigned argument = 0;
    if (gA || !PE_parse_boot_argn("dpaud", &argument, sizeof argument) || !(argument & 15) || (argument & ~16u) > 3) return;
    State *a = IOMallocType(State);   // zeroed
    a->mode = argument & 15;
    a->prm = argument & 16;
    a->lock = IOLockAlloc();
    a->memoryLock = IOLockAlloc();
    if (a->mode != 3) {
        a->ringMemory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, IOOptionBits(kIODirectionInOut) |
            IOOptionBits(kIOMemoryKernelUserShared), round_page(AX_RING_BYTES), PAGE_SIZE);
        if (a->ringMemory) {
            a->ring = static_cast<AxRing *>(a->ringMemory->getBytesNoCopy());
            memset(a->ring, 0, round_page(AX_RING_BYTES));
            a->ring->frames = AX_RING_FRAMES;
            a->ring->channels = AX_RING_CHANNELS;
            a->ring->rate = 48000;
            a->ring->magic = AX_RING_MAGIC;
        }
    }
    if (!a->lock || !a->memoryLock || (a->mode != 3 && !a->ring)) {printf("axrpuck dpaud: no memory\n"); return;}
    gA = a;
    static const AxrpuckAdspClient client = {dspState, dspReceive};
    a->channel = axrpuck_adsp_channel("adsp_apps", kIntentSize, kIntentCount, 0, &client, nullptr);
    thread_t thread = nullptr;
    if (!a->channel || kernel_thread_start(audioThread, nullptr, &thread) != KERN_SUCCESS) {printf("axrpuck dpaud: no channel or thread\n"); return;}
    thread_deallocate(thread);
}
