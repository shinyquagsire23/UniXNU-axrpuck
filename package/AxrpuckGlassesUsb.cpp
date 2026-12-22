// SPDX-License-Identifier: BSD-2-Clause-Patent
// The glasses' two vendor USB interfaces (3318:043a in their full mode, com.google.frames-protocol), from inside the kernel, because the
// display output needs both: interface 7 aligns the glasses' clock with ours, and only then do the pose headers in the picture mean
// anything to them (AxrpuckDp.cpp sends black headers until then); interface 8 streams the IMU once the clocks agree.
//
// Protocol from the user's own Monado driver for these glasses (xreal_aura/aura_usb.c) and captures of the puck's Android service:
//   every message  u32 payload bytes, u32 type
//   type 10000     33 bytes: u8 kind, i64 t1..t4 in ns. We send kind 1 (SYNC_REQUEST) with t1; they answer kind 0 with t2, t3; we return
//                  that as kind 2 (DELAY_REQUEST) with t4; they report kind 3 (converged) or 4 (not). Every 25 ms until then, every
//                  250 ms after it: they drop the alignment after 7.5 s of silence.
//   type 11002     one or two IMU samples of 128 bytes: our clock +0, theirs +8, gyro f32[3] +0x1c, accelerometer f32[3] +0x28, id +0x48
//
// IOUSBHostInterface and IOUSBHostPipe are reached through their virtual methods alone, so no symbol of the USB family is needed;
// scripts/axrpuck_glasses.py checks at build time that the methods sit where the collection has them.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Weverything"
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/usb/IOUSBHostPipe.h>
#pragma clang diagnostic pop
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#include "AxrpuckAdsp.h"
#include "AxrpuckHeadTrack.h"

volatile uint32_t axrpuck_glasses_synced;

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
struct Published {double q[4]; uint64_t ns;} gPublished;
uint32_t gPublishCount;
void track(const uint8_t *sample) {
    float gyro[3], accel[3];
    memcpy(gyro, sample + 0x1c, 12);
    memcpy(accel, sample + 0x28, 12);
    axrpuck_head_sample(&gHead, gyro, accel, le64(sample + 8));
    if (!gHead.seeded) return;
    const uint32_t count = gPublishCount;
    __atomic_store_n(&gPublishCount, count + 1, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy(gPublished.q, gHead.q, sizeof gPublished.q);
    gPublished.ns = le64(sample);
    __atomic_store_n(&gPublishCount, count + 2, __ATOMIC_RELEASE);
}

bool allocate(Transfer &t) {
    if (t.memory) return true;
    t.memory = IOBufferMemoryDescriptor::withOptions(IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), kPacket, 4096);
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
            const uint32_t synced = kind == 3;
            if (__atomic_exchange_n(&axrpuck_glasses_synced, synced, __ATOMIC_ACQ_REL) != synced)
                printf("axrpuck glasses: clocks %s after %u answers\n", synced ? "agree" : "no longer agree", gAnswers);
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
            ++gSamples;
            // Turning faster than 0.05 rad/s about any axis (a float's bits order like its magnitude): on a head, not on a desk.
            for (uint32_t axis = 0; axis < 3; ++axis)
                if ((le32(gLastSample + 0x1c + 4 * axis) & 0x7fffffffu) > 0x3d4ccccdu) {axrpuck_dp_wake(); break;}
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

void worker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "glasses-usb");
    gClient = OSTypeAlloc(IOService);
    bool ok = gClient && gClient->init() && allocate(gRequest) && allocate(gDelay);
    for (Transfer &t : gImuIn) ok = ok && allocate(t);
    for (Transfer &t : gSyncIn) ok = ok && allocate(t);
    if (!ok) printf("axrpuck glasses: no memory\n");
    while (ok) {
        if (!openLink(gSync, 7, 0x86, 0x03) || !openLink(gImu, 8, 0x87, 0)) {
            closeLink(gSync);
            IOSleep(500);
            continue;
        }
        gAnswers = gSamples = gGaps = 0;
        axrpuck_head_reset(&gHead);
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

int axrpuck_glasses_head(double q[4], uint64_t *ns) {
    for (unsigned i = 0; i < 8; ++i) {
        const uint32_t count = __atomic_load_n(&gPublishCount, __ATOMIC_ACQUIRE);
        if (!count) return false;
        if (count & 1) continue;
        const Published head = gPublished;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&gPublishCount, __ATOMIC_RELAXED) != count) continue;
        memcpy(q, head.q, sizeof head.q);
        *ns = head.ns;
        return true;
    }
    return false;
}

void axrpuck_glasses_usb_start(void) {
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
