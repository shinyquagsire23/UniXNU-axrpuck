// SPDX-License-Identifier: MIT
// A stand-in for Apple's AppleDashboard service: the shared register page between the CPU, the GPU and the N301's streaming codec
// firmware. On a board with no headset displays there is no codec; this provides the page so visionOS's compositor can start.
// wakeboardd's streaming codec (rt_bora_streaming_codec_init) calls AppleDashboardCreateWithMappings and os_crashes "Can't create
// the dashboard" without it.
//
// What AppleDashboardService.framework (24N124, tmp/dashre of the bring-up workspace) does:
//   IOServiceMatching("AppleDashboard"), IOServiceOpen type 0
//   IOConnectTrap1(3, &tables)   maps the tables: tables = {u64 read base, u64 read bytes, u64 write base, u64 write bytes}
//                                in the caller's task; any failure and CreateWithMappings returns NULL
//   mapped read(i):  entry i of 16 bytes at read base, {u64 value, u64 meta}; out = {value, meta >> 10, meta bit 1, meta bit 0};
//                    i * 16 + 8 must be below read bytes (kIOReturnError otherwise)
//   mapped write(i, v): u64 i of the write table = v; i * 8 below write bytes
//   unmapped read(i) = IOConnectTrap2(1, i, &out)   and   unmapped write(i, v) = IOConnectTrap2(2, i, v)
//   subscribe: IOConnectMapMemory / IOConnectSetNotificationPort (an IODataQueue); wakeboardd does not subscribe.
// wakeboardd reads one entry ("Frame Status") and writes one ("CPU": the slot it committed, as slot << 32). The indices come from
// the codec's InitSession replies (AxrpuckScodec.cpp: entry 1 + stream id in both tables).
//
// The codec model (wakeboardd rt_bora_display_reserve_frame / commit_frame, tmp/vdk-re.md): a frame status is
// {u16 frame, u16 active slot, u16 next slot, u8 repeats, bit 56}. It must read 0 until the stream starts (os_crash "streaming codec
// is not running but its status is not set to 0"); once started, reserve takes slot `next` unless next == active, and commit writes
// that slot to the CPU entry. Here a started stream's status becomes {0, active 1, next 0}; while any stream runs, a 2 ms poll of
// the write table takes each committed slot as displayed (a started stream's entry is armed with all ones, so a commit of slot 0,
// written as 0, is seen too; each commit found re-arms it): active = slot, next = the other of the two buffers (Display-N301
// gives graphics-stereo 2), frame + 1, for every started stream. Stop zeroes the stream's status. No hardware is touched.
// The last committed slot and the commit count of each stream are kept for the display mirror (axrpuck_dashboard_committed, read
// through SCodecHost's AxrpuckStreams property). Boot argument niobe-dashboard=0 leaves the service out.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/libkern.h>
#include <sys/proc.h>
#include <kern/thread_call.h>
#include <pexpert/pexpert.h>

extern "C" void axrpuck_dashboard_start(void);
extern "C" void axrpuck_dashboard_stream(uint32_t stream, bool started);   // AxrpuckScodec.cpp, on Start and Stop
extern "C" bool axrpuck_dashboard_committed(uint32_t stream, uint32_t *slot, uint32_t *commits);

namespace {
constexpr uint32_t kTableBytes = 16384;   // a 16 KiB page each: 1024 read entries, 2048 write entries
enum : uint32_t {kTrapRead = 1, kTrapWrite = 2, kTrapMap = 3};
IOBufferMemoryDescriptor *gRead, *gWrite;   // shared by every client, as the hardware page is
uint32_t gTrapCalls[4];

// The codec model.
constexpr uint32_t kStreams = 256;            // stream ids are one byte
constexpr uint64_t kPollNs = 2 * 1000 * 1000;
IOLock *gCodecLock;
thread_call_t gPoll;
uint32_t gStarted[kStreams / 32];             // bitmap of started streams
uint32_t gRunning;                            // how many
constexpr uint64_t kArmed = ~0ull;            // a started stream's entry before each commit
uint16_t gFrame;
uint32_t gCommits;
uint8_t gSlot[kStreams + 1];                  // per write entry: the slot it last committed
uint32_t gEntryCommits[kStreams + 1];         // and how many commits it made

uint64_t *readEntry(uint32_t index) {return (uint64_t *)gRead->getBytesNoCopy() + 2 * index;}
uint64_t *writeEntry(uint32_t index) {return (uint64_t *)gWrite->getBytesNoCopy() + index;}
uint64_t status(uint16_t frame, uint16_t active, uint16_t next) {return frame | (uint64_t)active << 16 | (uint64_t)next << 32;}

void setStatus(uint32_t stream, uint64_t value)
{
    __atomic_store_n(readEntry(1 + stream), value, __ATOMIC_RELEASE);
}

void armPoll()
{
    uint64_t deadline;
    nanoseconds_to_absolutetime(kPollNs, &deadline);
    thread_call_enter_delayed(gPoll, mach_absolute_time() + deadline);
}

void poll(thread_call_param_t, thread_call_param_t)
{
    IOLockLock(gCodecLock);
    if (!gRunning) {
        IOLockUnlock(gCodecLock);
        return;
    }
    for (uint32_t s = 0; s < kStreams; s++) {
        if (!(gStarted[s / 32] & (1u << (s % 32)))) continue;
        const uint32_t i = 1 + s;
        uint64_t value = __atomic_load_n(writeEntry(i), __ATOMIC_ACQUIRE);
        if (value == kArmed) continue;
        // Re-arm; a commit that lands meanwhile stays for the next poll.
        __atomic_compare_exchange_n(writeEntry(i), &value, kArmed, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
        const uint16_t slot = (uint16_t)(value >> 32) & 1;
        gSlot[i] = (uint8_t)slot;
        gEntryCommits[i]++;
        gFrame++;
        if (gCommits++ < 3) printf("axrpuck dashboard: entry %u committed slot %u, frame %u\n", i, slot, gFrame);
        for (uint32_t t = 0; t < kStreams; t++)
            if (gStarted[t / 32] & (1u << (t % 32))) setStatus(t, status(gFrame, slot, slot ^ 1));
    }
    IOLockUnlock(gCodecLock);
    armPoll();
}

struct ReadOutput {
    uint64_t value, meta;
    uint8_t bit1, bit0;
};
}

class AppleDashboard : public IOService {
    OSDeclareDefaultStructors(AppleDashboard)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleDashboard, IOService)

class AppleDashboardUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleDashboardUserClient)
    task_t task_ = nullptr;
    IOMemoryMap *readMap_ = nullptr, *writeMap_ = nullptr;
public:
    bool setup(task_t task) {task_ = task; return true;}
    IOExternalTrap *getTargetAndTrapForIndex(IOService **target, UInt32 index) APPLE_KEXT_OVERRIDE;
    IOReturn trapRead(void *index, void *out, void *, void *, void *, void *);
    IOReturn trapWrite(void *index, void *value, void *, void *, void *, void *);
    IOReturn trapMap(void *tables, void *, void *, void *, void *, void *);
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
    void free() APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleDashboardUserClient, IOUserClient)

IOReturn AppleDashboard::newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                                       IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != 0) return kIOReturnUnsupported;
    AppleDashboardUserClient *client = new AppleDashboardUserClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties) || !client->setup(owningTask)) {
        client->release();
        return kIOReturnNoResources;
    }
    if (!client->attach(this)) {
        client->release();
        return kIOReturnNoResources;
    }
    if (!client->start(this)) {
        client->detach(this);
        client->release();
        return kIOReturnNoResources;
    }
    *handler = client;
    return kIOReturnSuccess;
}

IOExternalTrap *AppleDashboardUserClient::getTargetAndTrapForIndex(IOService **target, UInt32 index)
{
    static IOExternalTrap traps[] = {
        {nullptr, nullptr},
        {nullptr, (IOTrap)&AppleDashboardUserClient::trapRead},
        {nullptr, (IOTrap)&AppleDashboardUserClient::trapWrite},
        {nullptr, (IOTrap)&AppleDashboardUserClient::trapMap},
    };
    if (!target || index < kTrapRead || index > kTrapMap) return nullptr;
    if (gTrapCalls[index]++ < 2) printf("axrpuck dashboard: trap %u\n", (unsigned)index);
    *target = this;
    return &traps[index];
}

IOReturn AppleDashboardUserClient::trapRead(void *index, void *out, void *, void *, void *, void *)
{
    const uint64_t i = (uint64_t)index;
    if (!gRead || i >= kTableBytes / 16) return kIOReturnBadArgument;
    const uint64_t *entry = (const uint64_t *)gRead->getBytesNoCopy() + 2 * i;
    ReadOutput reply = {};
    reply.value = __atomic_load_n(&entry[0], __ATOMIC_ACQUIRE);
    const uint64_t meta = __atomic_load_n(&entry[1], __ATOMIC_ACQUIRE);
    reply.meta = meta >> 10;
    reply.bit1 = (meta >> 1) & 1;
    reply.bit0 = meta & 1;
    return copyout(&reply, (user_addr_t)out, sizeof reply) ? kIOReturnBadArgument : kIOReturnSuccess;
}

IOReturn AppleDashboardUserClient::trapWrite(void *index, void *value, void *, void *, void *, void *)
{
    const uint64_t i = (uint64_t)index;
    if (!gWrite || i >= kTableBytes / 8) return kIOReturnBadArgument;
    __atomic_store_n((uint64_t *)gWrite->getBytesNoCopy() + i, (uint64_t)value, __ATOMIC_RELEASE);
    return kIOReturnSuccess;
}

// The read table maps read-only, the write table read-write, both into the calling task (the client's own: traps run in it).
IOReturn AppleDashboardUserClient::trapMap(void *tables, void *, void *, void *, void *, void *)
{
    if (!gRead || !gWrite || !tables) return kIOReturnBadArgument;
    if (!readMap_) readMap_ = gRead->createMappingInTask(task_, 0, kIOMapAnywhere | kIOMapReadOnly);
    if (!writeMap_) writeMap_ = gWrite->createMappingInTask(task_, 0, kIOMapAnywhere);
    if (!readMap_ || !writeMap_) {
        printf("axrpuck dashboard: mapping the tables failed (read %p write %p)\n", readMap_, writeMap_);
        return kIOReturnNoMemory;
    }
    const uint64_t reply[4] = {readMap_->getAddress(), kTableBytes, writeMap_->getAddress(), kTableBytes};
    if (copyout(reply, (user_addr_t)tables, sizeof reply)) return kIOReturnBadArgument;
    printf("axrpuck dashboard: tables mapped for pid %d\n", proc_selfpid());
    return kIOReturnSuccess;
}

IOReturn AppleDashboardUserClient::clientClose()
{
    terminate();
    return kIOReturnSuccess;
}

void AppleDashboardUserClient::free()
{
    OSSafeReleaseNULL(readMap_);
    OSSafeReleaseNULL(writeMap_);
    IOUserClient::free();
}

extern "C" void axrpuck_dashboard_stream(uint32_t stream, bool started)
{
    if (!gCodecLock || stream >= kStreams) return;
    IOLockLock(gCodecLock);
    const uint32_t bit = 1u << (stream % 32);
    const bool was = gStarted[stream / 32] & bit;
    if (started && !was) {
        gStarted[stream / 32] |= bit;
        __atomic_store_n(writeEntry(1 + stream), kArmed, __ATOMIC_RELEASE);
        if (!gRunning++) armPoll();
        setStatus(stream, status(gFrame, 1, 0));
    } else if (!started && was) {
        gStarted[stream / 32] &= ~bit;
        gRunning--;
        setStatus(stream, 0);
    }
    IOLockUnlock(gCodecLock);
    printf("axrpuck dashboard: stream %u %s (%u running)\n", stream, started ? "started" : "stopped", gRunning);
}

// Stream `stream`'s CPU entry (1 + stream): the slot it last committed and its commit count; false before the service exists.
extern "C" bool axrpuck_dashboard_committed(uint32_t stream, uint32_t *slot, uint32_t *commits)
{
    if (!gCodecLock || stream >= kStreams) return false;
    IOLockLock(gCodecLock);
    *slot = gSlot[1 + stream];
    *commits = gEntryCommits[1 + stream];
    IOLockUnlock(gCodecLock);
    return true;
}

// From axrpuck_pst_start (bsd_init, after IOKit and the root file system are up), with the compositor's other stand-ins.
extern "C" void axrpuck_dashboard_start(void)
{
    uint32_t enabled = 1;
    PE_parse_boot_argn("niobe-dashboard", &enabled, sizeof enabled);
    if (!enabled) return;
    const IOOptionBits options = (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryKernelUserShared;
    gRead = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, options, kTableBytes, PAGE_SIZE);
    gWrite = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, options, kTableBytes, PAGE_SIZE);
    AppleDashboard *service = gRead && gWrite ? new AppleDashboard : nullptr;
    if (!service || !service->init() || !service->attach(IOService::getPlatform())) {
        printf("axrpuck dashboard: service setup failed\n");
        if (service) service->release();
        OSSafeReleaseNULL(gRead);
        OSSafeReleaseNULL(gWrite);
        return;
    }
    bzero(gRead->getBytesNoCopy(), kTableBytes);
    bzero(gWrite->getBytesNoCopy(), kTableBytes);
    gCodecLock = IOLockAlloc();
    gPoll = thread_call_allocate(poll, nullptr);
    service->setName("dashboard");
    service->registerService();
    printf("axrpuck dashboard: AppleDashboard registered\n");
}
