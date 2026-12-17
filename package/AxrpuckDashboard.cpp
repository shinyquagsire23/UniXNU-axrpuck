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
// wakeboardd reads one entry ("Frame Status": frame, active and next slot, which must read 0 until the codec starts) and writes
// one ("CPU": the slot it committed). Its entry indices come from VirtualDisplay's VDStream getDashBoardEntryForKey:. Both tables
// start zeroed and nothing here plays the codec yet. Boot argument niobe-dashboard=0 leaves the service out.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/libkern.h>
#include <sys/proc.h>
#include <pexpert/pexpert.h>

extern "C" void axrpuck_dashboard_start(void);

namespace {
constexpr uint32_t kTableBytes = 16384;   // a 16 KiB page each: 1024 read entries, 2048 write entries
enum : uint32_t {kTrapRead = 1, kTrapWrite = 2, kTrapMap = 3};
IOBufferMemoryDescriptor *gRead, *gWrite;   // shared by every client, as the hardware page is
uint32_t gTrapCalls[4];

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
    service->setName("dashboard");
    service->registerService();
    printf("axrpuck dashboard: AppleDashboard registered\n");
}
