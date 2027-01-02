// SPDX-License-Identifier: BSD-2-Clause-Patent
// The glasses' USB interfaces: sound (below) and the two vendor ones (3318:043a in their full mode, com.google.frames-protocol), from inside the kernel, because the
// display output needs both: interface 7 aligns the glasses' clock with ours, and only then do the pose headers in the picture mean
// anything to them (AxrpuckDp.cpp sends black headers until then); interface 8 streams the IMU once the clocks agree.
//
// Protocol from the user's own Monado driver for these glasses (xreal_aura/aura_usb.c) and captures of the puck's Android service:
//   every message  u32 payload bytes, u32 type
//   type 10000     33 bytes: u8 kind, i64 t1..t4 in ns. We send kind 1 (SYNC_REQUEST) with t1; they answer kind 0 with t2, t3; we return
//                  that as kind 2 (DELAY_REQUEST) with t4; they report kind 3 (converged) or 4 (not). Every 25 ms until then, every
//                  250 ms after it: they drop the alignment after 7.5 s of silence.
//   (the tracking cameras: AxrpuckCameraFrames.h)
//   type 11002     one or two IMU samples of 128 bytes: our clock +0, theirs +8, gyro f32[3] +0x1c, accelerometer f32[3] +0x28, id +0x48
//
// IOUSBHostInterface and IOUSBHostPipe are reached through their virtual methods alone, so no symbol of the USB family is needed;
// scripts/axrpuck_glasses.py checks at build time that the methods sit where the collection has them.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Weverything"
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/usb/IOUSBHostPipe.h>
#pragma clang diagnostic pop
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#include "AxrpuckAdsp.h"
#include "AxrpuckAudioRing.h"
#include "AxrpuckCameraFrames.h"
#include "AxrpuckDpAudio.h"
#include "AxrpuckHeadPlace.h"
#include "AxrpuckHeadTrack.h"
#include "AxrpuckMicRing.h"

extern "C" boolean_t IOTaskHasEntitlement(task_t task, const char *entitlement);

volatile uint32_t axrpuck_glasses_synced;

// kern.axrpuck_glasses, for userspace/glassesd: 1 the clocks agree, 2 frames carry pose headers, 4 the head is tracked,
// 8 visionOS draws an eye in each half, 16 time for the glasses to sleep: nobody has used anything for long. Writing 2 says that
// the glasses were sent to sleep; any other number but 0 says that somebody wears the glasses, which keeps the picture on a while longer.
static int glassesState SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    double q[4];
    uint64_t at, now;
    absolutetime_to_nanoseconds(mach_absolute_time(), &now);
    const bool tracked = axrpuck_glasses_head(q, &at, nullptr, nullptr) && int64_t(now - at) < 200000000;  // a sample may be newer than now
    int state = (__atomic_load_n(&axrpuck_glasses_synced, __ATOMIC_ACQUIRE) ? 1 : 0) | (axrpuck_dp_posing() ? 2 : 0) | (tracked ? 4 : 0) | (axrpuck_dp_wide() ? 8 : 0) |
                (axrpuck_dp_sleepy() ? 16 : 0);
    const int error = sysctl_handle_int(oidp, &state, 0, req);
    if (!error && req->newptr && state == 2) axrpuck_dp_asleep();
    else if (!error && req->newptr && state) axrpuck_dp_wake();
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_glasses, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0, glassesState, "I", "");

static int glassesHeadNow(double q[4], uint64_t *ns, double p[3], double v[3], double ahead[3]);
// kern.axrpuck_head, for the same program: the head's orientation (x, y, z, w; +Y up, -Z forward), when it was measured, in ns of
// mach_absolute_time, and its place in metres when the picture drawn for it is lit; then where it is at ns and its speed (m/s). Nothing
// before the first sample.
static int glassesHead SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    struct {double q[4]; uint64_t ns; double p[3], now[3], speed[3];} head;
    static_assert(sizeof head == 112);
    if (!glassesHeadNow(head.q, &head.ns, head.now, head.speed, head.p)) return ENOENT;
    return SYSCTL_OUT(req, &head, sizeof head);
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_head, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0, glassesHead, "S", "");

// kern.axrpuck_refresh, for the stereo library in wakeboardd (xr/AxrpuckFrames.h): when the last refresh started, how long one is in
// 1/65536, and how long before a refresh the compositor's deadline is, in units of mach_absolute_time.
static int glassesRefresh SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    struct {uint64_t start, length, early;} out;
    if (!axrpuck_dp_refresh(&out.start, &out.length, &out.early)) return ENOENT;
    return SYSCTL_OUT(req, &out, sizeof out);
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_refresh, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0, glassesRefresh, "S", "");

// kern.axrpuck_recorder: how many GPU jobs visionOS's recorder has handed in since the start (Adreno830). The stereo library tells it of a
// picture only when it is done with those before (xr/AxrpuckPace.h).
extern "C" volatile uint32_t native_adreno_recorder_jobs __attribute__((weak_import));
static int recorderJobs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    if (&native_adreno_recorder_jobs == nullptr) return ENOENT;
    const uint32_t jobs = native_adreno_recorder_jobs;
    return SYSCTL_OUT(req, &jobs, sizeof jobs);
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_recorder, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0, recorderJobs, "S", "");

namespace {
constexpr uint32_t kVendor = 0x3318, kProduct = 0x043a, kPacket = 1024, kTypeSync = 10000, kTypeImu = 11002, kSample = 128, kSyncBytes = 41;
constexpr unsigned kImuReads = 16, kSyncReads = 2;

uint64_t nowNs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
uint32_t le32(const uint8_t *p) {uint32_t v; memcpy(&v, p, 4); return v;}
uint64_t le64(const uint8_t *p) {uint64_t v; memcpy(&v, p, 8); return v;}

struct Transfer {IOBufferMemoryDescriptor *memory; uint8_t *bytes; uint32_t busy;};
struct Link {IOUSBHostInterface *interface; IOUSBHostPipe *in, *out;};
Link gSync, gImu;
IOService *gClient;                 // who holds the interfaces open
Transfer gImuIn[kImuReads], gSyncIn[kSyncReads], gRequest, gDelay;
uint32_t gInFlight, gLost;          // transfers the family still owns; an error that ends the session
uint32_t gAnswers, gSamples, gGaps, gLastId;
uint8_t gLastSample[kSample];
// The head, written by the IMU completions alone; readers retry while the count is odd or has moved on.
AxrpuckHeadTrack gHead;
// The factory's values for these glasses: gCalibration is the completions' own, gNewCalibration waits for them like gResult below.
AxrpuckCalibration gCalibration = AXRPUCK_CALIBRATION_DEFAULT, gNewCalibration;
uint32_t gCalibrationCount, gCalibrationTaken;
// ahead: the place for visionOS. The newest is number gPublishCount, and three older ones stay as they are: a reader never waits for the writer. One
// that gave up after a few tries left visionOS without a head for a picture, about once a minute.
struct Published {double q[4]; uint64_t ns; double p[3], v[3], ahead[3];} gPublished[4];
uint32_t gLagUs;                    // from a picture's pose to its light, averaged
// Its place (AxrpuckHeadPlace.h). The newest result waits in gResult for the next sample; its count is odd while it is written.
AxrpuckPlace gPlace;
AxrpuckPlaceResult gResult;
uint32_t gResultCount, gResultTaken;
AxrpuckPlaceMoment *gMoments;      // AXRPUCK_PLACE_MOMENTS, allocated once by the worker: the kernel's fixed data has no room for them
uint32_t gMomentCount;
uint32_t gPublishCount;
void track(const uint8_t *sample) {
    float gyro[3], accel[3];
    memcpy(gyro, sample + 0x1c, 12);
    memcpy(accel, sample + 0x28, 12);
    const uint32_t calibrations = __atomic_load_n(&gCalibrationCount, __ATOMIC_ACQUIRE);
    if (calibrations != gCalibrationTaken && !(calibrations & 1)) {     // written once a session: no retry needed but the next sample
        const AxrpuckCalibration calibration = gNewCalibration;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gCalibrationCount, __ATOMIC_RELAXED) == calibrations) {
            gCalibration = calibration;
            gCalibrationTaken = calibrations;
        }
    }
    gHead.held = axrpuck_place_upright(&gPlace);
    axrpuck_head_sample(&gHead, &gCalibration, gyro, accel, le64(sample + 8));
    if (!gHead.seeded) return;
    const uint32_t results = __atomic_load_n(&gResultCount, __ATOMIC_ACQUIRE);
    if (results != gResultTaken && !(results & 1)) {
        const AxrpuckPlaceResult result = gResult;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gResultCount, __ATOMIC_RELAXED) == results) {
            axrpuck_place_result(&gPlace, &result);
            gResultTaken = results;
        }
    }
    double p[3], v[3];
    axrpuck_place_step(&gPlace, &gCalibration, le64(sample), accel, gHead.q, p, v);
    double ahead[3];
    const int way = axrpuck_place_test() == 2 ? 1 : axrpuck_place_way();
    if (way == 0 && gPlace.known) axrpuck_place_neck(p, gHead.q, ahead);
    else axrpuck_place_ahead(p, v, way == 2 ? __atomic_load_n(&gLagUs, __ATOMIC_RELAXED) * 1e-6 : 0, ahead);
    AxrpuckPlaceMoment &m = gMoments[gMomentCount % AXRPUCK_PLACE_MOMENTS];
    m.ns = le64(sample);
    for (unsigned i = 0; i < 4; ++i) m.q[i] = float(gHead.q[i]);
    for (unsigned i = 0; i < 3; ++i) m.p[i] = float(ahead[i]);
    __atomic_store_n(&gMomentCount, gMomentCount + 1, __ATOMIC_RELEASE);
    const uint32_t count = gPublishCount + 1 ? gPublishCount + 1 : 4;       // 0: nothing yet
    Published &head = gPublished[count % 4];
    memcpy(head.q, gHead.q, sizeof head.q);
    head.ns = le64(sample);
    memcpy(head.p, p, sizeof p);
    memcpy(head.v, v, sizeof v);
    memcpy(head.ahead, ahead, sizeof ahead);
    __atomic_store_n(&gPublishCount, count, __ATOMIC_RELEASE);
}

// The last samples for the tracking program; written by the IMU completions alone.
constexpr uint32_t kKeptSamples = 1024;     // about a second
AxrpuckCameraSample *gKept;        // kKeptSamples, as gMoments
uint32_t gKeptCount;
int64_t gClockAhead;                // our clock less theirs, ns
void keep(const uint8_t *sample) {
    AxrpuckCameraSample &k = gKept[gKeptCount % kKeptSamples];
    k.ns = le64(sample);
    memcpy(k.gyro, sample + 0x1c, 12);
    memcpy(k.accel, sample + 0x28, 12);
    __atomic_store_n(&gClockAhead, int64_t(le64(sample) - le64(sample + 8)), __ATOMIC_RELAXED);
    __atomic_store_n(&gKeptCount, gKeptCount + 1, __ATOMIC_RELEASE);
}

bool allocate(Transfer &t, uint32_t bytes = kPacket) {
    if (t.memory) return true;
    const IOOptionBits contiguous = bytes <= 16384 ? IOOptionBits(kIOMemoryPhysicallyContiguous) : 0;
    t.memory = IOBufferMemoryDescriptor::withOptions(IOOptionBits(kIODirectionInOut) | contiguous, bytes, 4096);
    if (!t.memory || t.memory->prepare() != kIOReturnSuccess) {OSSafeReleaseNULL(t.memory); return false;}
    t.bytes = static_cast<uint8_t *>(t.memory->getBytesNoCopy());
    return true;
}
bool submit(IOUSBHostPipe *pipe, Transfer &t, uint32_t bytes, IOUSBHostCompletionAction action) {
    IOUSBHostCompletion completion = {nullptr, action, &t};
    __atomic_store_n(&t.busy, 1u, __ATOMIC_RELEASE);
    __atomic_add_fetch(&gInFlight, 1u, __ATOMIC_ACQ_REL);
    const IOReturn rc = pipe->io(t.memory, bytes, &completion, 0);   // interrupt endpoints take no timeout
    if (rc == kIOReturnSuccess) return true;
    __atomic_store_n(&t.busy, 0u, __ATOMIC_RELEASE);
    __atomic_sub_fetch(&gInFlight, 1u, __ATOMIC_ACQ_REL);
    if (!__atomic_exchange_n(&gLost, 1u, __ATOMIC_ACQ_REL)) printf("axrpuck glasses: transfer refused %#x\n", rc);
    return false;
}
// The end of one transfer: true when the next may follow.
bool finish(Transfer &t, IOReturn status) {
    __atomic_store_n(&t.busy, 0u, __ATOMIC_RELEASE);
    __atomic_sub_fetch(&gInFlight, 1u, __ATOMIC_ACQ_REL);
    if (status != kIOReturnSuccess && status != kIOReturnUnderrun && !__atomic_exchange_n(&gLost, 1u, __ATOMIC_ACQ_REL))
        printf("axrpuck glasses: transfer ended %#x\n", status);
    return !__atomic_load_n(&gLost, __ATOMIC_ACQUIRE);
}
void sent(void *, void *parameter, IOReturn status, uint32_t) {finish(*static_cast<Transfer *>(parameter), status);}

// The glasses' word that the clocks agree (kind 3) can come minutes late: a boot had neither reprojection nor sound for 5732 answers
// while the samples came stamped with our clock, 1.6 ms old (2026-12-22). So 100 samples in a row within 50 ms of it count as well,
// as in monado-aura's aura_usb.c. Kind 4 comes with each answer, 40 times a second, until kind 3 does. It counts only while the samples are
// not on time: as a veto (v255) and as a new start for the count (v257, 4059 answers) it kept the wait as long as before.
uint32_t gTimely;
void setSynced(uint32_t synced, const char *how) {
    if (__atomic_exchange_n(&axrpuck_glasses_synced, synced, __ATOMIC_ACQ_REL) != synced)
        printf("axrpuck glasses: clocks %s after %u answers%s\n", synced ? "agree" : "no longer agree", gAnswers, how);
}
void sampleTime(uint64_t stamped) {
    const int64_t age = int64_t(nowNs() - stamped);
    const bool timely = stamped && age > -50000000 && age < 50000000;
    const uint32_t before = __atomic_load_n(&gTimely, __ATOMIC_RELAXED), count = !timely ? 0 : before < 100 ? before + 1 : before;
    if (count != before) __atomic_store_n(&gTimely, count, __ATOMIC_RELAXED);  // this is its only writer while the interfaces are open
    if (count >= 100 && !__atomic_load_n(&axrpuck_glasses_synced, __ATOMIC_RELAXED)) setSynced(1, " (from the samples' times)");
}
void syncReceived(void *, void *parameter, IOReturn status, uint32_t count) {
    Transfer &t = *static_cast<Transfer *>(parameter);
    const uint64_t arrived = nowNs();
    if (!finish(t, status)) return;
    if (count >= 9 && le32(t.bytes + 4) == kTypeSync) {
        const uint8_t kind = t.bytes[8];
        if (kind == 0 && count >= kSyncBytes && le32(t.bytes) == kSyncBytes - 8) {
            ++gAnswers;
            if (!__atomic_load_n(&gDelay.busy, __ATOMIC_ACQUIRE)) {
                memcpy(gDelay.bytes, t.bytes, kSyncBytes);
                gDelay.bytes[8] = 2;
                memcpy(gDelay.bytes + 33, &arrived, 8);
                submit(gSync.out, gDelay, kSyncBytes, sent);
            }
        } else if (kind == 3 || kind == 4) {
            static uint32_t refusals;
            if (kind == 4 && ++refusals <= 5) printf("axrpuck glasses: they say the clocks do not agree (after %u answers)\n", gAnswers);
            if (kind == 3 || __atomic_load_n(&gTimely, __ATOMIC_RELAXED) < 100) setSynced(kind == 3, "");
        }
    }
    submit(gSync.in, t, kPacket, syncReceived);
}
void imuReceived(void *, void *parameter, IOReturn status, uint32_t count) {
    Transfer &t = *static_cast<Transfer *>(parameter);
    if (!finish(t, status)) return;
    if (count >= 8 + kSample && count <= kPacket && le32(t.bytes + 4) == kTypeImu && le32(t.bytes) == count - 8) {
        for (uint32_t at = 8; at + kSample <= count; at += kSample) {
            const uint32_t id = le32(t.bytes + at + 0x48);
            if (gSamples && id != gLastId + 1) ++gGaps;
            gLastId = id;
            memcpy(gLastSample, t.bytes + at, kSample);
            track(gLastSample);
            keep(gLastSample);
            sampleTime(le64(gLastSample));
            ++gSamples;
            // Turning faster than 0.05 rad/s about any axis (a float's bits order like its magnitude): on a head, not on a desk. For a while,
            // 60 samples of 1 ms more than without: knocks at the desk, it seems, began the five minutes to the long rest anew (v695).
            bool turning = false;
            for (uint32_t axis = 0; axis < 3; ++axis) turning |= (le32(gLastSample + 0x1c + 4 * axis) & 0x7fffffffu) > 0x3d4ccccdu;
            static uint32_t turned;    // this pipe's completions alone
            if (!turning) turned -= turned != 0;
            else if (++turned >= 60) {turned = 60; axrpuck_dp_wake();}
        }
    }
    submit(gImu.in, t, kPacket, imuReceived);
}

uint32_t number(IORegistryEntry *entry, const char *key) {
    OSObject *value = entry->copyProperty(key);
    OSNumber *n = OSDynamicCast(OSNumber, value);
    const uint32_t v = n ? n->unsigned32BitValue() : ~0u;
    OSSafeReleaseNULL(value);
    return v;
}
IOUSBHostInterface *copyInterface(uint32_t which) {
    OSDictionary *match = IOService::serviceMatching("IOUSBHostInterface");
    OSIterator *all = match ? IOService::getMatchingServices(match) : nullptr;
    IOUSBHostInterface *found = nullptr;
    while (OSObject *object = !found && all ? all->getNextObject() : nullptr) {
        IOService *service = OSDynamicCast(IOService, object);
        if (!service || service->isInactive() || number(service, "idVendor") != kVendor || number(service, "idProduct") != kProduct ||
            number(service, "bInterfaceNumber") != which) continue;
        service->retain();
        found = static_cast<IOUSBHostInterface *>(service);   // the class is what was matched
    }
    OSSafeReleaseNULL(all);
    OSSafeReleaseNULL(match);
    return found;
}
void closeLink(Link &link) {
    // Synchronous: every transfer has completed when it returns.
    if (link.in) link.in->abort(IOUSBHostIOSource::kAbortSynchronous, kIOReturnAborted, gClient);
    if (link.out) link.out->abort(IOUSBHostIOSource::kAbortSynchronous, kIOReturnAborted, gClient);
    OSSafeReleaseNULL(link.in);
    OSSafeReleaseNULL(link.out);
    if (link.interface) link.interface->close(gClient);
    OSSafeReleaseNULL(link.interface);
}
bool openLink(Link &link, uint32_t which, uint8_t in, uint8_t out) {
    IOUSBHostInterface *interface = copyInterface(which);
    if (!interface) return false;
    if (!interface->open(gClient)) {
        printf("axrpuck glasses: interface %u is taken\n", which);
        interface->release();
        return false;
    }
    link.interface = interface;
    link.in = interface->copyPipe(in);
    link.out = out ? interface->copyPipe(out) : nullptr;
    if (link.in && (link.out || !out)) return true;
    printf("axrpuck glasses: interface %u has no endpoint %#x/%#x\n", which, in, out);
    closeLink(link);
    return false;
}
void requestSync() {
    if (__atomic_load_n(&gRequest.busy, __ATOMIC_ACQUIRE)) return;
    const uint32_t head[2] = {kSyncBytes - 8, kTypeSync};
    memset(gRequest.bytes, 0, kSyncBytes);
    memcpy(gRequest.bytes, head, 8);
    gRequest.bytes[8] = 1;
    const uint64_t t1 = nowNs();
    memcpy(gRequest.bytes + 9, &t1, 8);
    submit(gSync.out, gRequest, kSyncBytes, sent);
}
void report() {
    printf("axrpuck glasses: %u sync answers, %u IMU samples, %u gaps; last id %u, our clock %lld us ago, gyro %#x %#x %#x accel %#x %#x %#x\n",
           gAnswers, gSamples, gGaps, gLastId, (long long)(nowNs() - le64(gLastSample)) / 1000, le32(gLastSample + 0x1c),
           le32(gLastSample + 0x20), le32(gLastSample + 0x24), le32(gLastSample + 0x28), le32(gLastSample + 0x2c), le32(gLastSample + 0x30));
}

// ---- the speakers ----
// Interface 10, USB Audio Class 1.0: alternate setting 1 has isochronous endpoint 0x05, 48 kHz stereo in 32-bit samples, a packet every
// millisecond. The endpoint is adaptive: the glasses follow the packets, so the bus clock is the clock and the ring's reader
// (AxrpuckAudioRing.h) takes up its drift against the host's. Feature unit 5 of interface 9 has the mute and the volume.
constexpr uint32_t kSoundInterface = 10, kSoundPackets = 10, kSoundPeriods = 4, kSoundBytes = AX_RING_PERIOD * 8;
static_assert(AX_RING_PERIOD == 48 * kSoundPackets && kSoundBytes <= 4096);
struct Period {IOUSBHostIsochronousTransaction packets[kSoundPackets]; IOBufferMemoryDescriptor *memory; int32_t *out;};
struct Sound {
    Period periods[kSoundPeriods];
    int16_t samples[AX_RING_PERIOD * AX_RING_CHANNELS];
    AxRingReader reader;
    const AxRing *ring;
    Link link;
    uint64_t next;                  // the bus frame the next period starts in; 0 when the controller has no count
    uint32_t inFlight, lost, sent, loud, peak, late, bad, badRun, lastBad;
};
Sound *gSound;
void soundSent(void *, void *, IOReturn, IOUSBHostIsochronousTransaction *);

// The next period of the ring in the endpoint's format, from frame `first` on.
void sendSound(Period &p, uint64_t first) {
    Sound &s = *gSound;
    const int16_t *data = axRingSamples(const_cast<AxRing *>(s.ring));
    if (axRingTake(&s.reader, s.ring, data, s.samples)) ++s.loud;
    for (uint32_t i = 0; i < AX_RING_PERIOD * AX_RING_CHANNELS; ++i) {
        const int32_t v = s.samples[i];
        const uint32_t size = (uint32_t)(v < 0 ? -v : v);
        if (size > s.peak) s.peak = size;
        p.out[i] = v * 65536;
    }
    for (uint32_t i = 0; i < kSoundPackets; ++i) {
        p.packets[i] = {};
        p.packets[i].requestCount = kSoundBytes / kSoundPackets;
        p.packets[i].offset = i * (kSoundBytes / kSoundPackets);
    }
    IOUSBHostIsochronousTransactionCompletion completion = {nullptr, soundSent, &p};
    __atomic_add_fetch(&s.inFlight, 1u, __ATOMIC_ACQ_REL);
    const IOReturn rc = s.link.out->io(p.memory, p.packets, kSoundPackets, first, kIsochronousTransferOptionsNone, &completion);
    if (rc == kIOReturnSuccess) return;
    __atomic_sub_fetch(&s.inFlight, 1u, __ATOMIC_ACQ_REL);
    if (!__atomic_exchange_n(&s.lost, 1u, __ATOMIC_ACQ_REL)) printf("axrpuck glasses: sound refused %#x\n", rc);
}
// Completions come one at a time, from the controller's work loop.
void soundSent(void *, void *parameter, IOReturn status, IOUSBHostIsochronousTransaction *) {
    Period &p = *static_cast<Period *>(parameter);
    Sound &s = *gSound;
    __atomic_sub_fetch(&s.inFlight, 1u, __ATOMIC_ACQ_REL);
    ++s.sent;
    uint32_t bad = 0;
    for (const IOUSBHostIsochronousTransaction &packet : p.packets)
        if (packet.status != kIOReturnSuccess) {++bad; s.lastBad = (uint32_t)packet.status;}
    s.bad += bad;
    s.badRun = bad == kSoundPackets ? s.badRun + 1 : 0;
    if (status == kIOReturnAborted || status == kIOReturnNotResponding || status == kIOReturnNoDevice || s.badRun >= 100) {
        if (!__atomic_exchange_n(&s.lost, 1u, __ATOMIC_ACQ_REL)) printf("axrpuck glasses: sound ended %#x, packets %#x\n", status, s.lastBad);
    }
    if (__atomic_load_n(&s.lost, __ATOMIC_ACQUIRE)) return;
    uint64_t first = s.next;
    if (first) {
        const uint64_t now = s.link.interface->getFrameNumber();
        if (first < now + 2) {first = now + 3; ++s.late;}
        s.next = first + kSoundPackets;
    }
    sendSound(p, first);
}

// A class request about the sound; false when the glasses refuse it.
bool soundRequest(const Link &link, uint8_t type, uint8_t request, uint16_t value, uint16_t index, void *data, uint16_t bytes) {
    StandardUSB::DeviceRequest r = {type, request, value, index, bytes};
    uint32_t moved = 0;
    return link.interface->deviceRequest(r, data, moved, 1000) == kIOReturnSuccess && moved == bytes;
}
// The feature unit's mute and volume; a mute is taken off. `rate` in Hz for the endpoint.
void soundControls(const Link &link, const char *what, uint8_t endpoint, uint8_t unit, uint32_t rate) {
    constexpr uint8_t kSet = 0x01, kCurrent = 0x81, kLowest = 0x82, kHighest = 0x83, kToUnit = 0x21, kFromUnit = 0xa1, kToEndpoint = 0x22;
    constexpr uint16_t kMute = 1 << 8, kVolume = 2 << 8, kRate = 1 << 8;
    const uint16_t at = uint16_t(unit << 8 | 9);
    uint8_t hz[3] = {uint8_t(rate), uint8_t(rate >> 8), uint8_t(rate >> 16)}, mute = 0xff, off = 0;
    int16_t volume = 0, lowest = 0, highest = 0;
    const bool rated = soundRequest(link, kToEndpoint, kSet, kRate, endpoint, hz, sizeof hz);
    const bool muted = soundRequest(link, kFromUnit, kCurrent, kMute, at, &mute, 1);
    const bool level = soundRequest(link, kFromUnit, kCurrent, kVolume, at, &volume, 2) && soundRequest(link, kFromUnit, kLowest, kVolume, at, &lowest, 2) &&
                       soundRequest(link, kFromUnit, kHighest, kVolume, at, &highest, 2);
    const bool opened = muted && mute && soundRequest(link, kToUnit, kSet, kMute, at, &off, 1);
    printf("axrpuck glasses: %s: %u Hz %s, mute %s%u%s, volume %s%d of %d..%d (1/256 dB)\n", what, rate, rated ? "set" : "refused", muted ? "" : "unread ",
           mute, opened ? " and now off" : "", level ? "" : "unread ", volume, lowest, highest);
}
bool openSound() {
    Link &link = gSound->link;
    link.interface = copyInterface(kSoundInterface);
    if (!link.interface) return false;
    if (!link.interface->open(gClient)) {
        OSSafeReleaseNULL(link.interface);
        return false;
    }
    const IOReturn rc = link.interface->selectAlternateSetting(1);
    if (rc == kIOReturnSuccess && (link.out = link.interface->copyPipe(0x05))) return true;
    printf("axrpuck glasses: the sound interface has no stream (%#x)\n", rc);
    closeLink(link);
    return false;
}
void soundThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "glasses-sound");
    Sound &s = *gSound;
    bool ok = true;
    for (Period &p : s.periods) {
        p.memory = IOBufferMemoryDescriptor::withOptions(IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), kSoundBytes, 4096);
        ok = ok && p.memory && p.memory->prepare() == kIOReturnSuccess && (p.out = static_cast<int32_t *>(p.memory->getBytesNoCopy()));
    }
    if (!ok) printf("axrpuck glasses: no memory for the sound\n");
    while (ok) {
        // After the clocks agree: until then the glasses may still start over (AxrpuckDp.cpp).
        if (!__atomic_load_n(&axrpuck_glasses_synced, __ATOMIC_ACQUIRE) || !openSound()) {IOSleep(500); continue;}
        soundControls(s.link, "sound", 0x05, 5, 48000);
        s.sent = s.loud = s.peak = s.late = s.bad = s.badRun = 0;
        s.reader = {};
        __atomic_store_n(&s.lost, 0u, __ATOMIC_RELEASE);
        const uint64_t now = s.link.interface->getFrameNumber();
        const uint64_t first = now ? now + 8 : 0;
        s.next = first ? first + kSoundPeriods * kSoundPackets : 0;   // the completions' from here on
        printf("axrpuck glasses: sound over USB from bus frame %llu\n", first);
        for (uint32_t i = 0; i < kSoundPeriods && !__atomic_load_n(&s.lost, __ATOMIC_ACQUIRE); ++i)
            sendSound(s.periods[i], first ? first + i * kSoundPackets : 0);
        for (uint32_t ms = 0; !__atomic_load_n(&s.lost, __ATOMIC_ACQUIRE) && !s.link.interface->isInactive(); ms += 100) {
            if (ms == 2000 || ms == 10000 || (ms && ms % 60000 == 0)) {
                printf("axrpuck glasses: sound: %u periods, %u with sound, peak %u; ring: starts %u dry %u jumps %u slewed %u distance %d; late %u bad "
                       "packets %u (%#x)\n", s.sent, s.loud, s.peak, s.reader.starts, s.reader.dry, s.reader.jumps, s.reader.slewed,
                       s.reader.average / 256, s.late, s.bad, s.lastBad);
                s.peak = 0;
            }
            IOSleep(100);
        }
        __atomic_store_n(&s.lost, 1u, __ATOMIC_RELEASE);
        closeLink(s.link);
        for (unsigned i = 0; __atomic_load_n(&s.inFlight, __ATOMIC_ACQUIRE) && i < 100; ++i) IOSleep(10);
        printf("axrpuck glasses: sound closed after %u periods, %u left\n", s.sent, s.inFlight);
        if (s.inFlight) break;
        IOSleep(500);
    }
    thread_terminate(current_thread());
}
void startSound() {
    IOBufferMemoryDescriptor *memory = axrpuck_dp_audio_ring();
    if (!memory || gSound) return;
    gSound = IOMallocType(Sound);   // zeroed
    gSound->ring = static_cast<const AxRing *>(memory->getBytesNoCopy());
    thread_t thread = nullptr;
    if (kernel_thread_start(soundThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

// ---- the microphones ----
// Interface 11: alternate setting 1 has isochronous endpoint 0x88, 16 kHz, 16-bit, four channels, a packet every millisecond; feature unit 6 of interface 9
// has the mute and the volume. On only while the ring is read (AxrpuckMicRing.h), or with mic-test=1, which prints levels and never sound.
constexpr uint32_t kMicInterface = 11, kMicPackets = 4, kMicPeriods = 8, kMicPacket = 400, kMicBytes = kMicPackets * kMicPacket;
static_assert(kMicBytes <= 4096);
struct MicPeriod {IOUSBHostIsochronousTransaction packets[kMicPackets]; IOBufferMemoryDescriptor *memory; const uint8_t *in;};
struct Mic {
    MicPeriod periods[kMicPeriods];
    IOBufferMemoryDescriptor *memory;
    AxMicRing *ring;
    AxMicLevels levels;
    Link link;
    uint64_t next, written;         // the bus frame of the next period; frames so far, over all openings
    uint32_t inFlight, lost, got, odd, late, bad, badRun, lastBad, test;
};
Mic *gMic;
void micReceived(void *, void *, IOReturn, IOUSBHostIsochronousTransaction *);

void askMic(MicPeriod &p, uint64_t first) {
    Mic &m = *gMic;
    for (uint32_t i = 0; i < kMicPackets; ++i) {
        p.packets[i] = {};
        p.packets[i].requestCount = kMicPacket;
        p.packets[i].offset = i * kMicPacket;
    }
    IOUSBHostIsochronousTransactionCompletion completion = {nullptr, micReceived, &p};
    __atomic_add_fetch(&m.inFlight, 1u, __ATOMIC_ACQ_REL);
    const IOReturn rc = m.link.in->io(p.memory, p.packets, kMicPackets, first, kIsochronousTransferOptionsNone, &completion);
    if (rc == kIOReturnSuccess) return;
    __atomic_sub_fetch(&m.inFlight, 1u, __ATOMIC_ACQ_REL);
    if (!__atomic_exchange_n(&m.lost, 1u, __ATOMIC_ACQ_REL)) printf("axrpuck glasses: microphones refused %#x\n", rc);
}
void micReceived(void *, void *parameter, IOReturn status, IOUSBHostIsochronousTransaction *) {
    MicPeriod &p = *static_cast<MicPeriod *>(parameter);
    Mic &m = *gMic;
    __atomic_sub_fetch(&m.inFlight, 1u, __ATOMIC_ACQ_REL);
    uint32_t bad = 0;
    for (const IOUSBHostIsochronousTransaction &packet : p.packets) {
        constexpr uint32_t kFrame = AX_MIC_CHANNELS * 2;
        // A short packet is what this kind of endpoint sends: it has room for more than a millisecond.
        if (packet.status != kIOReturnSuccess && packet.status != kIOReturnUnderrun) {++bad; m.lastBad = (uint32_t)packet.status; continue;}
        if (packet.completeCount > kMicPacket || packet.completeCount % kFrame) {++m.odd; continue;}
        const int16_t *const in = reinterpret_cast<const int16_t *>(p.in + packet.offset);
        const uint32_t frames = packet.completeCount / kFrame;
        if (m.test) axMicMeasure(&m.levels, in, frames);
        m.written = axMicWrite(m.ring, m.written, in, frames);
        m.got += frames;
    }
    m.bad += bad;
    m.badRun = bad == kMicPackets ? m.badRun + 1 : 0;
    if (status == kIOReturnAborted || status == kIOReturnNotResponding || status == kIOReturnNoDevice || m.badRun >= 100) {
        if (!__atomic_exchange_n(&m.lost, 1u, __ATOMIC_ACQ_REL)) printf("axrpuck glasses: microphones ended %#x, packets %#x\n", status, m.lastBad);
    }
    if (__atomic_load_n(&m.lost, __ATOMIC_ACQUIRE)) return;
    uint64_t first = m.next;
    if (first) {
        const uint64_t now = m.link.interface->getFrameNumber();
        if (first < now + 2) {first = now + 3; ++m.late;}
        m.next = first + kMicPackets;
    }
    askMic(p, first);
}
bool openMic() {
    Link &link = gMic->link;
    link.interface = copyInterface(kMicInterface);
    if (!link.interface) return false;
    if (!link.interface->open(gClient)) {OSSafeReleaseNULL(link.interface); return false;}
    const IOReturn rc = link.interface->selectAlternateSetting(1);
    if (rc == kIOReturnSuccess && (link.in = link.interface->copyPipe(0x88))) return true;
    printf("axrpuck glasses: the microphones' interface has no stream (%#x)\n", rc);
    closeLink(link);
    return false;
}
// mic-test=1: mean squares and products of two channels, per frame, for telling microphones from anything else.
void micLevels(AxMicLevels &l) {
    const int64_t n = int64_t(l.frames);
    if (!n) return;
    char line[200];
    int at = 0;
    for (uint32_t c = 0; c < AX_MIC_CHANNELS; ++c)
        for (uint32_t d = c; d < AX_MIC_CHANNELS && at < int(sizeof line) - 24; ++d) at += snprintf(line + at, sizeof line - size_t(at), " %lld", l.product[c][d] / n);
    printf("axrpuck glasses: mic test: %lld frames, peaks %u %u %u %u, means %lld %lld %lld %lld, products%s\n", n, l.peak[0], l.peak[1], l.peak[2], l.peak[3],
           l.sum[0] / n, l.sum[1] / n, l.sum[2] / n, l.sum[3] / n, line);
    l = {};
}
void micThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "glasses-mic");
    Mic &m = *gMic;
    const auto wanted = [&m] {return m.test || axMicWanted(__atomic_load_n(&m.ring->wanted, __ATOMIC_ACQUIRE), nowNs());};
    for (;;) {
        if (!wanted()) {IOSleep(20); continue;}
        if (!__atomic_load_n(&axrpuck_glasses_synced, __ATOMIC_ACQUIRE) || !openMic()) {IOSleep(200); continue;}
        soundControls(m.link, "microphones", 0x88, 6, AX_MIC_RATE);
        m.got = m.odd = m.late = m.bad = m.badRun = 0;
        __atomic_store_n(&m.lost, 0u, __ATOMIC_RELEASE);
        const uint64_t now = m.link.interface->getFrameNumber(), first = now ? now + 8 : 0;
        m.next = first ? first + kMicPeriods * kMicPackets : 0;
        printf("axrpuck glasses: microphones on\n");
        for (uint32_t i = 0; i < kMicPeriods && !__atomic_load_n(&m.lost, __ATOMIC_ACQUIRE); ++i) askMic(m.periods[i], first ? first + i * kMicPackets : 0);
        uint32_t ms = 0;
        for (; !__atomic_load_n(&m.lost, __ATOMIC_ACQUIRE) && !m.link.interface->isInactive() && wanted(); ms += 20) {
            if (m.test && ms && ms % 5000 == 0) micLevels(m.levels);
            IOSleep(20);
        }
        __atomic_store_n(&m.lost, 1u, __ATOMIC_RELEASE);
        if (!m.link.interface->isInactive()) m.link.interface->selectAlternateSetting(0);
        closeLink(m.link);
        for (unsigned i = 0; __atomic_load_n(&m.inFlight, __ATOMIC_ACQUIRE) && i < 100; ++i) IOSleep(10);
        printf("axrpuck glasses: microphones off after %u ms: %u frames, odd packets %u, late %u, bad %u (%#x), %u left\n", ms, m.got, m.odd, m.late, m.bad,
               m.lastBad, m.inFlight);
        if (m.inFlight) break;
        IOSleep(100);
    }
    thread_terminate(current_thread());
}
void startMic() {
    if (gMic) return;
    Mic *const m = IOMallocType(Mic);   // zeroed
    m->memory = IOBufferMemoryDescriptor::withOptions(IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryKernelUserShared), round_page(AX_MIC_BYTES), PAGE_SIZE);
    bool ok = m->memory != nullptr;
    for (MicPeriod &p : m->periods) {
        p.memory = IOBufferMemoryDescriptor::withOptions(IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), kMicBytes, 4096);
        ok = ok && p.memory && p.memory->prepare() == kIOReturnSuccess && (p.in = static_cast<const uint8_t *>(p.memory->getBytesNoCopy()));
    }
    if (!ok) {printf("axrpuck glasses: no memory for the microphones\n"); return;}
    m->ring = static_cast<AxMicRing *>(m->memory->getBytesNoCopy());
    memset(m->ring, 0, AX_MIC_BYTES);
    m->ring->frames = AX_MIC_FRAMES; m->ring->channels = AX_MIC_CHANNELS; m->ring->rate = AX_MIC_RATE; m->ring->magic = AX_MIC_MAGIC;
    PE_parse_boot_argn("mic-test", &m->test, sizeof m->test);
    __atomic_store_n(&gMic, m, __ATOMIC_RELEASE);
    thread_t thread = nullptr;
    if (kernel_thread_start(micThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

// ---- the cameras ----
// They run while kern.axrpuck_camera or kern.axrpuck_color is being read: they cost power, and the tracking cameras 20 MB/s of the bus.
constexpr uint32_t kCameraTransfers = 4, kCameraTransfer = 262144;
struct CameraUsb {
    const char *name;
    uint32_t streaming;             // the interface with the pictures; the one before it takes the wishes
    uint8_t endpoint;
    Link control, link;
    Transfer in[kCameraTransfers];
    AxrpuckCameraStream stream;
    uint8_t *filling;               // where the next picture goes
    void (*whole)(void *);
    uint32_t inFlight, lost, asked;
    uint64_t wantedNs;
};
struct Camera {
    CameraUsb usb;
    uint8_t *ready, *reading;       // with usb.filling the three pictures; both change under the lock
    IOLock *lock;
    uint32_t fresh, busy, lostSamples, keptRead;
    AxrpuckCameraHead *head;       // its own memory: too large for a typed allocation
};
Camera *gCamera;
// Compressed pictures build on each other, so all of them wait here in their order; a full queue loses the newest.
constexpr uint32_t kColorPictures = 8;
struct ColorCamera {
    CameraUsb usb;
    uint8_t *pictures;              // kColorPictures of AXRPUCK_COLOR_ROOM
    AxrpuckColorHead head[kColorPictures];
    IOLock *lock;
    uint32_t put, taken, count, busy;
    AxrpuckColorAsk ask, is;
};
ColorCamera *gColor;

void cameraWhole(void *) {
    Camera &c = *gCamera;
    IOLockLock(c.lock);
    uint8_t *const other = c.ready;
    c.ready = c.usb.filling;
    c.usb.filling = other;
    c.fresh = 1;
    IOLockWakeup(c.lock, &c.fresh, false);
    IOLockUnlock(c.lock);
}
void colorWhole(void *) {
    ColorCamera &c = *gColor;
    IOLockLock(c.lock);
    ++c.count;
    if (c.put - c.taken < kColorPictures - 1) {
        AxrpuckColorHead &h = c.head[c.put % kColorPictures];
        AxrpuckColorTimes times;
        h = {};
        h.magic = AXRPUCK_COLOR_MAGIC;
        h.bytes = c.usb.stream.done;
        h.count = c.count;
        h.is = c.is;
        h.arrived = nowNs();
        if (axrpuck_color_times(c.usb.filling, h.bytes, &times)) {
            h.ns = times.ns + uint64_t(__atomic_load_n(&gClockAhead, __ATOMIC_RELAXED));
            h.exposure = times.exposure;
            h.gain = times.gain;
            const AxrpuckPlaceMoment *const m = axrpuck_place_find(gMoments, __atomic_load_n(&gMomentCount, __ATOMIC_ACQUIRE), h.ns);
            for (unsigned i = 0; i < 4; ++i) h.head[i] = m ? m->q[i] : 0;
        }
        c.usb.filling = c.pictures + size_t(++c.put % kColorPictures) * AXRPUCK_COLOR_ROOM;
        IOLockWakeup(c.lock, &c.put, false);
    }
    IOLockUnlock(c.lock);
}
void cameraReceived(void *, void *parameter, IOReturn status, uint32_t count);
void cameraSubmit(CameraUsb &c, Transfer &t) {
    IOUSBHostCompletion completion = {&c, cameraReceived, &t};
    __atomic_add_fetch(&c.inFlight, 1u, __ATOMIC_ACQ_REL);
    const IOReturn rc = c.link.in->io(t.memory, c.asked, &completion, 0);
    if (rc == kIOReturnSuccess) return;
    __atomic_sub_fetch(&c.inFlight, 1u, __ATOMIC_ACQ_REL);
    if (!__atomic_exchange_n(&c.lost, 1u, __ATOMIC_ACQ_REL)) printf("axrpuck %s: transfer refused %#x\n", c.name, rc);
}
void cameraReceived(void *owner, void *parameter, IOReturn status, uint32_t count) {
    CameraUsb &c = *static_cast<CameraUsb *>(owner);
    Transfer &t = *static_cast<Transfer *>(parameter);
    __atomic_sub_fetch(&c.inFlight, 1u, __ATOMIC_ACQ_REL);
    if (status != kIOReturnSuccess && status != kIOReturnUnderrun) {
        if (!__atomic_exchange_n(&c.lost, 1u, __ATOMIC_ACQ_REL)) printf("axrpuck %s: transfer ended %#x\n", c.name, status);
        return;
    }
    if (count <= c.asked) axrpuck_camera_transfer(&c.stream, &c.filling, t.bytes, count, c.asked, c.whole, nullptr);
    if (!__atomic_load_n(&c.lost, __ATOMIC_ACQUIRE)) cameraSubmit(c, t);
}
bool cameraRequest(CameraUsb &c, uint8_t type, uint8_t request, uint16_t value, uint8_t (&data)[26]) {
    StandardUSB::DeviceRequest r = {type, request, value, uint16_t(c.streaming), sizeof data};
    uint32_t moved = 0;
    const IOReturn rc = c.link.interface->deviceRequest(r, data, moved, 1000);
    if (rc != kIOReturnSuccess || moved != sizeof data) printf("axrpuck %s: request %#x/%#x gave %#x, %u bytes\n", c.name, request, value, rc, moved);
    return rc == kIOReturnSuccess && moved == sizeof data;
}
// Probe, read back, commit (UVC 1.00). The stream's state is the caller's to reset, for the payload this returns; 0: not open.
uint32_t openCamera(CameraUsb &c, AxrpuckColorAsk ask) {
    if (!openLink(c.link, c.streaming, c.endpoint, 0)) return 0;
    c.control.interface = copyInterface(c.streaming - 1);
    if (c.control.interface && !c.control.interface->open(gClient)) OSSafeReleaseNULL(c.control.interface);
    constexpr uint8_t kSet = 0x01, kCurrent = 0x81, kTo = 0x21, kFrom = 0xa1;
    constexpr uint16_t kProbe = 0x0100, kCommit = 0x0200;
    const uint32_t interval = 10000000 / ask.rate;
    uint8_t want[26] = {}, have[26] = {};
    want[2] = ask.format;
    want[3] = ask.frame;
    memcpy(want + 4, &interval, 4);
    bool ok = cameraRequest(c, kTo, kSet, kProbe, want);
    if (ok && cameraRequest(c, kFrom, kCurrent, kProbe, have)) {
        memcpy(want, have, sizeof want);
        want[2] = ask.format;
        want[3] = ask.frame;
        memcpy(want + 4, &interval, 4);
    }
    uint32_t payload = le32(want + 22);
    if (payload < 4096 || payload > 1048576) payload = kCameraTransfer;
    ok = ok && cameraRequest(c, kTo, kSet, kCommit, want);
    if (!ok) {closeLink(c.link); closeLink(c.control); return 0;}
    c.asked = payload < kCameraTransfer ? payload : kCameraTransfer;
    const IOReturn rc = c.link.in->clearStall(true);
    printf("axrpuck %s: on, format %u, picture %u, at most %u bytes each, payload %u, transfers of %u, clear %#x\n", c.name, ask.format, ask.frame,
           le32(want + 18), payload, c.asked, rc);
    return payload;
}
bool cameraWanted(const CameraUsb &c) {return nowNs() - __atomic_load_n(&c.wantedNs, __ATOMIC_RELAXED) < 3000000000ull;}
// From an open camera to a closed one. False when transfers are left whose memory the family still owns.
bool runCamera(CameraUsb &c, bool (*more)()) {
    __atomic_store_n(&c.lost, 0u, __ATOMIC_RELEASE);
    for (Transfer &t : c.in) cameraSubmit(c, t);
    for (uint32_t ms = 0; cameraWanted(c) && more() && !__atomic_load_n(&c.lost, __ATOMIC_ACQUIRE) && !c.link.interface->isInactive(); ms += 100) {
        if (ms == 2000 || ms == 10000 || (ms && ms % 60000 == 0))
            printf("axrpuck %s: %u pictures, %u broken\n", c.name, c.stream.good, c.stream.broken);
        IOSleep(100);
    }
    __atomic_store_n(&c.lost, 1u, __ATOMIC_RELEASE);
    closeLink(c.link);
    closeLink(c.control);
    for (unsigned i = 0; __atomic_load_n(&c.inFlight, __ATOMIC_ACQUIRE) && i < 100; ++i) IOSleep(10);
    printf("axrpuck %s: off after %u pictures, %u broken, %u transfers left\n", c.name, c.stream.good, c.stream.broken, c.inFlight);
    return !c.inFlight;
}
bool cameraReady(const CameraUsb &c) {return cameraWanted(c) && __atomic_load_n(&axrpuck_glasses_synced, __ATOMIC_ACQUIRE);}
bool cameraMemory(CameraUsb &c) {
    bool ok = true;
    for (Transfer &t : c.in) ok = ok && allocate(t, kCameraTransfer);
    if (!ok) printf("axrpuck %s: no memory\n", c.name);
    return ok;
}
void cameraThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "glasses-camera");
    Camera &c = *gCamera;
    uint8_t *pictures = nullptr;
    for (;;) {
        if (!cameraReady(c.usb)) {IOSleep(100); continue;}
        if (!pictures) {
            pictures = static_cast<uint8_t *>(IOMallocData(3 * AXRPUCK_CAMERA_BYTES));
            if (!pictures || !cameraMemory(c.usb)) break;
            c.usb.filling = pictures;
            c.ready = pictures + AXRPUCK_CAMERA_BYTES;
            c.reading = pictures + 2 * AXRPUCK_CAMERA_BYTES;
        }
        const uint32_t payload = openCamera(c.usb, {1, 1, 30});     // 8 bits, 640 x 1026
        if (!payload) {IOSleep(1000); continue;}
        axrpuck_camera_reset(&c.usb.stream, payload);
        if (!runCamera(c.usb, [] {return true;})) break;
        IOLockLock(c.lock);
        c.fresh = 0;        // a picture nobody took would be the first one of the next time, however old
        IOLockUnlock(c.lock);
        IOSleep(500);
    }
    thread_terminate(current_thread());
}
bool sameAsk(AxrpuckColorAsk a, AxrpuckColorAsk b) {return a.format == b.format && a.frame == b.frame && a.rate == b.rate;}
void colorThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "glasses-color");
    ColorCamera &c = *gColor;
    for (;;) {
        if (!cameraReady(c.usb)) {IOSleep(50); continue;}
        if (!c.pictures) {
            c.pictures = static_cast<uint8_t *>(IOMallocData(size_t(kColorPictures) * AXRPUCK_COLOR_ROOM));
            if (!c.pictures || !cameraMemory(c.usb)) break;
        }
        IOLockLock(c.lock);
        c.is = c.ask;
        c.put = c.taken = c.count = 0;
        c.usb.filling = c.pictures;
        IOLockUnlock(c.lock);
        const uint32_t payload = openCamera(c.usb, c.is);
        if (!payload) {IOSleep(1000); continue;}
        axrpuck_color_reset(&c.usb.stream, payload, AXRPUCK_COLOR_ROOM);
        if (!runCamera(c.usb, [] {return sameAsk(gColor->ask, gColor->is);})) break;
        IOSleep(200);
    }
    thread_terminate(current_thread());
}
void startCameras() {
    thread_t thread = nullptr;
    gCamera = IOMallocType(Camera);        // zeroed
    gCamera->usb.name = "camera";
    gCamera->usb.streaming = 4;
    gCamera->usb.endpoint = 0x83;
    gCamera->usb.whole = cameraWhole;
    gCamera->head = static_cast<AxrpuckCameraHead *>(IOMallocZeroData(sizeof(AxrpuckCameraHead)));
    if (gCamera->head) gCamera->lock = IOLockAlloc();      // without the lock nothing starts and nobody reads
    if (gCamera->lock && kernel_thread_start(cameraThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck camera: not started\n");
    ColorCamera *const color = IOMallocType(ColorCamera);
    color->usb.name = "color";
    color->usb.streaming = 2;
    color->usb.endpoint = 0x82;
    color->usb.whole = colorWhole;
    color->ask = {1, 1, 30};
    color->lock = IOLockAlloc();
    __atomic_store_n(&gColor, color, __ATOMIC_RELEASE);
    if (color->lock && kernel_thread_start(colorThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck color: not started\n");
}

void worker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "glasses-usb");
    gClient = OSTypeAlloc(IOService);
    bool ok = gClient && gClient->init() && allocate(gRequest) && allocate(gDelay);
    for (Transfer &t : gImuIn) ok = ok && allocate(t);
    for (Transfer &t : gSyncIn) ok = ok && allocate(t);
    gMoments = static_cast<AxrpuckPlaceMoment *>(IOMallocZeroData(AXRPUCK_PLACE_MOMENTS * sizeof *gMoments));
    gKept = static_cast<AxrpuckCameraSample *>(IOMallocZeroData(kKeptSamples * sizeof *gKept));
    gPlace.past = static_cast<AxrpuckPlaceFelt *>(IOMallocZeroData(AXRPUCK_PLACE_FELT * sizeof *gPlace.past));
    ok = ok && gMoments && gKept && gPlace.past;
    if (!ok) printf("axrpuck glasses: no memory\n");
    else {startSound(); startMic(); startCameras();}
    while (ok) {
        if (!openLink(gSync, 7, 0x86, 0x03) || !openLink(gImu, 8, 0x87, 0)) {
            closeLink(gSync);
            IOSleep(500);
            continue;
        }
        gAnswers = gSamples = gGaps = gTimely = 0;
        axrpuck_head_reset(&gHead);
        axrpuck_place_reset(&gPlace);
        gMomentCount = 0;
        __atomic_store_n(&gLost, 0u, __ATOMIC_RELEASE);
        printf("axrpuck glasses: interfaces 7 and 8 open\n");
        for (Transfer &t : gSyncIn) submit(gSync.in, t, kPacket, syncReceived);
        for (Transfer &t : gImuIn) submit(gImu.in, t, kPacket, imuReceived);
        for (uint32_t ms = 0; !__atomic_load_n(&gLost, __ATOMIC_ACQUIRE) && !gSync.interface->isInactive(); ms += 25) {
            const bool synced = __atomic_load_n(&axrpuck_glasses_synced, __ATOMIC_ACQUIRE);
            if (!synced || ms % 250 == 0) requestSync();
            if (ms == 2000 || ms == 10000 || (ms && ms % 60000 == 0)) report();
            IOSleep(25);
        }
        __atomic_store_n(&gLost, 1u, __ATOMIC_RELEASE);   // nothing is submitted from here on
        __atomic_store_n(&axrpuck_glasses_synced, 0u, __ATOMIC_RELEASE);
        closeLink(gSync);
        closeLink(gImu);
        for (unsigned i = 0; __atomic_load_n(&gInFlight, __ATOMIC_ACQUIRE) && i < 100; ++i) IOSleep(10);
        printf("axrpuck glasses: closed, %u transfers left\n", gInFlight);
        if (gInFlight) break;     // buffers still owned by the family: do not reuse them
        IOSleep(500);
    }
    thread_terminate(current_thread());
}
}  // namespace

IOBufferMemoryDescriptor *axrpuck_mic_ring(void) {
    const Mic *const m = __atomic_load_n(&gMic, __ATOMIC_ACQUIRE);
    return m ? m->memory : nullptr;
}

int axrpuck_glasses_place_at(uint64_t ns, float p[3]) {
    const AxrpuckPlaceMoment *m = axrpuck_place_find(gMoments, __atomic_load_n(&gMomentCount, __ATOMIC_ACQUIRE), ns);
    if (m) memcpy(p, m->p, sizeof m->p);
    return m != nullptr;
}

static int glassesHeadNow(double q[4], uint64_t *ns, double p[3], double v[3], double ahead[3]) {
    for (unsigned i = 0; i < 8; ++i) {
        const uint32_t count = __atomic_load_n(&gPublishCount, __ATOMIC_ACQUIRE);
        if (!count) return false;
        const Published head = gPublished[count % 4];
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gPublishCount, __ATOMIC_RELAXED) - count > 2) continue;    // 3 ms passed while it was copied
        memcpy(q, head.q, sizeof head.q);
        *ns = head.ns;
        if (p) memcpy(p, head.p, sizeof head.p);
        if (v) memcpy(v, head.v, sizeof head.v);
        if (ahead) memcpy(ahead, head.ahead, sizeof head.ahead);
        return true;
    }
    return false;
}
int axrpuck_glasses_head(double q[4], uint64_t *ns, double p[3], double v[3]) {return glassesHeadNow(q, ns, p, v, nullptr);}
void axrpuck_glasses_lag(uint64_t ns) {
    if (ns > 200000000) return;         // a picture that stands
    const int32_t was = int32_t(__atomic_load_n(&gLagUs, __ATOMIC_RELAXED)), us = int32_t(ns / 1000);
    __atomic_store_n(&gLagUs, uint32_t(was ? was + (us - was) / 64 : us), __ATOMIC_RELAXED);
}
uint32_t axrpuck_glasses_lag_us(void) {return __atomic_load_n(&gLagUs, __ATOMIC_RELAXED);}
int axrpuck_place_way(void) {
    static uint32_t way = 3;
    if (way == 3) {
        uint32_t asked = 2;
        PE_parse_boot_argn("place-way", &asked, sizeof asked);
        way = asked < 3 ? asked : 2;
    }
    return int(way);
}
int axrpuck_place_test(void) {
    static uint32_t asked = 2;
    if (asked == 2) {
        uint32_t on = 0;
        PE_parse_boot_argn("place-test", &on, sizeof on);
        asked = on == 1;
    }
    return asked ? int(nowNs() / 10000000000ull % 3) + 1 : 0;
}

// kern.axrpuck_camera, for one root program at a time: an AxrpuckCameraHead and its pixels. Waits up to half a second for a picture newer
// than the last one read (EAGAIN without one); the cameras go off three seconds after the last call.
static int glassesCamera SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    Camera *const c = __atomic_load_n(&gCamera, __ATOMIC_ACQUIRE);
    if (proc_suser(req->p)) return EPERM;
    if (!c || !c->lock) return ENXIO;
    constexpr size_t kBytes = sizeof(AxrpuckCameraHead) + AXRPUCK_CAMERA_PIXELS;
    if (!req->oldptr) return SYSCTL_OUT(req, nullptr, kBytes);
    if (req->oldlen < kBytes) return ENOMEM;
    if (__atomic_exchange_n(&c->busy, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
    __atomic_store_n(&c->usb.wantedNs, nowNs(), __ATOMIC_RELAXED);
    uint64_t deadline;
    clock_interval_to_deadline(500, kMillisecondScale, &deadline);
    int error = 0;
    IOLockLock(c->lock);
    while (!c->fresh && !error)
        if (IOLockSleepDeadline(c->lock, &c->fresh, deadline, THREAD_ABORTSAFE) != THREAD_AWAKENED && !c->fresh) error = EAGAIN;
    if (!error) {
        uint8_t *const other = c->reading;
        c->reading = c->ready;
        c->ready = other;
        c->fresh = 0;
    }
    IOLockUnlock(c->lock);
    AxrpuckCameraTimes times;
    if (!error && !axrpuck_camera_times(c->reading, &times)) error = EAGAIN;
    if (!error) {
        AxrpuckCameraHead &h = *c->head;
        const uint32_t end = __atomic_load_n(&gKeptCount, __ATOMIC_ACQUIRE);
        uint32_t from = c->keptRead;
        if (end - from > AXRPUCK_CAMERA_SAMPLES) from = end - AXRPUCK_CAMERA_SAMPLES;
        h.lostSamples = from - c->keptRead;
        h.samples = end - from;
        for (uint32_t i = 0; i < h.samples; ++i) h.sample[i] = gKept[(from + i) % kKeptSamples];
        c->keptRead = end;
        h.magic = AXRPUCK_CAMERA_MAGIC;
        h.count = times.count;
        h.ns = times.ns + uint64_t(__atomic_load_n(&gClockAhead, __ATOMIC_RELAXED));
        h.exposure = times.exposure;
        const AxrpuckPlaceMoment *const m = axrpuck_place_find(gMoments, __atomic_load_n(&gMomentCount, __ATOMIC_ACQUIRE), h.ns);
        for (unsigned i = 0; i < 4; ++i) h.head[i] = m ? m->q[i] : 0;
        error = SYSCTL_OUT(req, &h, sizeof h);
        if (!error) error = SYSCTL_OUT(req, c->reading, AXRPUCK_CAMERA_PIXELS);
    }
    __atomic_store_n(&c->busy, 0u, __ATOMIC_RELEASE);
    return error;
}
// kern.axrpuck_color, for one root program at a time: the next picture of the colour camera, an AxrpuckColorHead and its bytes. Waits up to
// half a second (EAGAIN). The camera goes off three seconds after the last call.
static int glassesColor SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    ColorCamera *const c = __atomic_load_n(&gColor, __ATOMIC_ACQUIRE);
    if (proc_suser(req->p)) return EPERM;
    if (!c || !c->lock) return ENXIO;
    constexpr size_t kBytes = sizeof(AxrpuckColorHead) + AXRPUCK_COLOR_ROOM;
    if (!req->oldptr) return SYSCTL_OUT(req, nullptr, kBytes);
    if (req->oldlen < kBytes) return ENOMEM;
    if (__atomic_exchange_n(&c->busy, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
    int error = 0;
    if (req->newptr) {
        AxrpuckColorAsk ask;
        error = req->newlen == sizeof ask ? SYSCTL_IN(req, &ask, sizeof ask) : EINVAL;
        if (!error && !((ask.format == 1 && ask.frame >= 1 && ask.frame <= 8) || (ask.format == 2 && ask.frame >= 1 && ask.frame <= 2))) error = EINVAL;
        if (!error && (!ask.rate || ask.rate > 30)) error = EINVAL;
        if (!error && !sameAsk(ask, c->ask)) {
            IOLockLock(c->lock);
            c->ask = ask;
            c->taken = c->put;          // nothing of the old kind
            IOLockUnlock(c->lock);
        }
    }
    if (!error) {
        __atomic_store_n(&c->usb.wantedNs, nowNs(), __ATOMIC_RELAXED);
        uint64_t deadline;
        clock_interval_to_deadline(500, kMillisecondScale, &deadline);
        IOLockLock(c->lock);
        while (c->put == c->taken && !error)
            if (IOLockSleepDeadline(c->lock, &c->put, deadline, THREAD_ABORTSAFE) != THREAD_AWAKENED && c->put == c->taken) error = EAGAIN;
        const uint32_t at = c->taken % kColorPictures;
        const AxrpuckColorHead head = c->head[at];
        IOLockUnlock(c->lock);
        // The slot stays this call's until `taken` moves on: the camera never fills the one after the last waiting picture's.
        if (!error) error = SYSCTL_OUT(req, &head, sizeof head);
        if (!error) error = SYSCTL_OUT(req, c->pictures + size_t(at) * AXRPUCK_COLOR_ROOM, head.bytes);
        IOLockLock(c->lock);
        if (error != EAGAIN && c->put != c->taken) ++c->taken;
        IOLockUnlock(c->lock);
    }
    __atomic_store_n(&c->busy, 0u, __ATOMIC_RELEASE);
    return error;
}
// kern.axrpuck_room: the same program writes a decoded picture (AXRPUCK_ROOM_BYTES), or one byte when there will be no more, which wipes
// them. wakeboardd alone reads them, each once: waits up to half a second for the next (EAGAIN). In memory only.
struct Room {IOLock *lock; uint8_t *writing, *ready, *reading; uint32_t fresh, writer, reader;};
static Room gRoom;
static int glassesRoom SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    Room &r = gRoom;
    static const char kReader[] = "com.apple.private.PolarisSystemTransition.access";
    if (req->newptr) {
        if (proc_suser(req->p)) return EPERM;
        if (req->newlen != 1 && req->newlen != AXRPUCK_ROOM_BYTES) return EINVAL;
        if (__atomic_exchange_n(&r.writer, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
        int error = 0;
        if (!r.lock) {
            uint8_t *const memory = static_cast<uint8_t *>(IOMallocZeroData(3 * size_t(AXRPUCK_ROOM_BYTES)));
            IOLock *const lock = memory ? IOLockAlloc() : nullptr;
            if (lock) {
                r.writing = memory;
                r.ready = memory + AXRPUCK_ROOM_BYTES;
                r.reading = memory + 2 * size_t(AXRPUCK_ROOM_BYTES);
                __atomic_store_n(&r.lock, lock, __ATOMIC_RELEASE);
            } else {
                if (memory) IOFreeData(memory, 3 * size_t(AXRPUCK_ROOM_BYTES));
                error = ENOMEM;
            }
        }
        if (!error && req->newlen == 1) {
            IOLockLock(r.lock);
            r.fresh = 0;
            bzero(r.ready, AXRPUCK_ROOM_BYTES);
            IOLockUnlock(r.lock);
            bzero(r.writing, AXRPUCK_ROOM_BYTES);
            if (!__atomic_exchange_n(&r.reader, 1u, __ATOMIC_ACQUIRE)) {
                bzero(r.reading, AXRPUCK_ROOM_BYTES);
                __atomic_store_n(&r.reader, 0u, __ATOMIC_RELEASE);
            }
        } else if (!error && !(error = SYSCTL_IN(req, r.writing, AXRPUCK_ROOM_BYTES))) {
            IOLockLock(r.lock);
            uint8_t *const other = r.ready;
            r.ready = r.writing;
            r.writing = other;
            r.fresh = 1;
            IOLockWakeup(r.lock, &r.fresh, false);
            IOLockUnlock(r.lock);
        }
        __atomic_store_n(&r.writer, 0u, __ATOMIC_RELEASE);
        return error;
    }
    if (!IOTaskHasEntitlement(current_task(), kReader)) return EPERM;
    IOLock *const lock = __atomic_load_n(&r.lock, __ATOMIC_ACQUIRE);
    if (!lock) return EAGAIN;
    if (!req->oldptr || req->oldlen < AXRPUCK_ROOM_BYTES) return EINVAL;
    if (__atomic_exchange_n(&r.reader, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
    uint64_t deadline;
    clock_interval_to_deadline(500, kMillisecondScale, &deadline);
    int error = 0;
    IOLockLock(lock);
    while (!r.fresh && !error)
        if (IOLockSleepDeadline(lock, &r.fresh, deadline, THREAD_ABORTSAFE) != THREAD_AWAKENED && !r.fresh) error = EAGAIN;
    if (!error) {
        uint8_t *const other = r.reading;
        r.reading = r.ready;
        r.ready = other;
        r.fresh = 0;
    }
    IOLockUnlock(lock);
    if (!error) error = SYSCTL_OUT(req, r.reading, AXRPUCK_ROOM_BYTES);
    __atomic_store_n(&r.reader, 0u, __ATOMIC_RELEASE);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_room, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, nullptr, 0, glassesRoom, "S", "");

// kern.axrpuck_place, written by the same program: an AxrpuckPlaceResult.
static int glassesPlace SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    static_assert(sizeof(AxrpuckPlaceResult) == 112);
    if (proc_suser(req->p)) return EPERM;
    if (!req->newptr || req->newlen != sizeof(AxrpuckPlaceResult)) return EINVAL;
    AxrpuckPlaceResult result;
    const int error = SYSCTL_IN(req, &result, sizeof result);
    if (error) return error;
    // Numbers only, and within reason: a head does not move at 20 m/s, nor 1 km away. NaN fails every comparison.
    bool good = result.yaw > -4 && result.yaw < 4 && result.lean[0] > -1 && result.lean[0] < 1 && result.lean[1] > -1 && result.lean[1] < 1;
    for (unsigned i = 0; i < 3; ++i) good = good && result.p[i] > -1000 && result.p[i] < 1000 && result.v[i] > -20 && result.v[i] < 20 &&
        result.accel[i] > -5 && result.accel[i] < 5;
    if (!good) return EINVAL;
    static uint32_t writing;
    if (__atomic_exchange_n(&writing, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
    __atomic_store_n(&gResultCount, gResultCount + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    gResult = result;
    __atomic_store_n(&gResultCount, gResultCount + 1, __ATOMIC_RELEASE);
    __atomic_store_n(&writing, 0u, __ATOMIC_RELEASE);
    return 0;
}
// kern.axrpuck_calibration, written by the same program: what the glasses say about themselves (AxrpuckCalibration.h).
static int glassesCalibration SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    if (proc_suser(req->p)) return EPERM;
    if (!req->newptr || req->newlen != sizeof(AxrpuckCalibration)) return EINVAL;
    AxrpuckCalibration calibration;
    const int error = SYSCTL_IN(req, &calibration, sizeof calibration);
    if (error) return error;
    if (!axrpuck_calibration_good(&calibration)) return EINVAL;
    static uint32_t writing;
    if (__atomic_exchange_n(&writing, 1u, __ATOMIC_ACQUIRE)) return EBUSY;
    __atomic_store_n(&gCalibrationCount, gCalibrationCount + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    gNewCalibration = calibration;
    __atomic_store_n(&gCalibrationCount, gCalibrationCount + 1, __ATOMIC_RELEASE);
    __atomic_store_n(&writing, 0u, __ATOMIC_RELEASE);
    uint32_t fov[8];
    memcpy(fov, calibration.fov, sizeof fov);
    axrpuck_dp_fov(fov);
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_calibration, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED, nullptr, 0, glassesCalibration, "S", "");
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_color, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0, glassesColor, "S", "");
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_place, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED, nullptr, 0, glassesPlace, "S", "");
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_camera, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, nullptr, 0, glassesCamera, "S", "");

void axrpuck_glasses_usb_start(void) {
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
