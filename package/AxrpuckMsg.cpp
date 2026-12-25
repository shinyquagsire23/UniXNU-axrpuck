// SPDX-License-Identifier: MIT
// A stand-in for Apple's MSG (the sync-pulse generator: display vsync, camera and sensor triggers, kext com.apple.driver.AppleMSG on the
// N301's /arm-io/msg, its EPIC twin for the headset's Bora chip, and MSGManager), for visionOS on a board with none of that hardware.
// AppleMSG.framework's MSGController opens the services by class (IOServiceMatching("AppleMSGKext"), "AppleMSGKextEPIC" for the remote
// one, "MSGManager" lazily), IOServiceOpen type 0, and throws "Failed to Instantiate MSGController" without them: makod then
// crash-loops before its XPC listener (and backboardd's CoreBrightness waits for makod forever), wakeboardd and polarisd abort.
//
// What the clients do, from the 24N124 frameworks (tmp/applemsg-re.md of the bring-up workspace); struct methods unless noted:
//   main (AppleMSGKext, AppleMSGKextEPIC)
//     0x10 IsMSGSystemReady   in 8 {timeout}         out 0x20 {u8 ready}
//     8    SyncGetConfig      in 0x70 {.., u32 type@4 (1 active, 2 configured), u32 sync@0xc}   out 0xb0, sync_config_t at +8;
//                             an active query of a stopped sync answers kIOReturnOffline
//     4    SyncGetRunState    in 4 {sync}            out 0x30 {u8 running, sync_tracking_info_t@8}
//     0/1  SyncStart/Stop     in 0x20 {sync@0xc}     7 SyncSetConfig in 0x70 {sync@0xc, config@0x10?}; 5 interrupt enable
//     0x1f registerForTimingInfo in 4 {sync}         out 0x10 {u64 address, u32 size}: a read-only ring in the caller (RingBufferW1)
//     0x18-0x1b the liveness watchdog (scalars)      accepted, never enforced
//   MSGManager
//     9    registerForVirtualFrameIDInfo in 4        out 0x10 {address, size}: a ring of 0x20-byte {start frame, -, mult, offset}
//     0xb  SyncGetCurrentPulseRateCalibration in 4   out 0x48
//     0    GetState (scalar out)
// The pulse trains are arithmetic: every sync runs from one anchor T0 (boot of the service) at its nominal rate, timer 4 (the generic
// timebase, mach_absolute_time units on this board), no pulse messages. Durations and offsets in Apple's tables are 24 MHz ticks and
// are scaled to this board's timebase. Nothing here touches hardware. Boot argument niobe-msg=0 leaves the services out.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSDictionary.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" void axrpuck_msg_start(void);

namespace {
enum Kind : uint8_t {kLocal, kRemote, kManager};
constexpr unsigned kSyncs = 64;
constexpr IOReturn kOffline = (IOReturn)0xE00002D7;
constexpr uint32_t kRingBytes = 0x1000;

struct SyncConfig {   // sync_config_t, 0x40 bytes
    uint8_t kind;      // bit 0: slave
    uint8_t intrOnTrigger, intrOnErr, pad0;
    uint8_t trigger, pad1[3];
    uint32_t masterSel;
    uint16_t preset, swid;
    uint32_t timer;    // 4: the generic timebase
    uint8_t repeat, pad2;
    uint16_t frameSkip;
    uint32_t polarity, pad3;
    uint64_t assertDuration;
    uint16_t frac;
    uint8_t pad4[6];
    int64_t ticks;     // a master's frame duration, a slave's offset
    uint16_t frac6, num, den, pad5;
};
static_assert(sizeof(SyncConfig) == 0x40, "sync_config_t");

struct Sync {SyncConfig config; bool running;};
struct Block {Sync syncs[kSyncs];};
Block *gBlocks;          // kLocal and kRemote; not static, the prelinked __DATA has no room to spare
uint64_t gT0;            // every pulse train's anchor (frame 0)
uint64_t gFrequency;     // timebase ticks per second
IOBufferMemoryDescriptor *gTimingRing, *gVirtualRing;
uint8_t gLogged[3][0x40];

uint64_t fromApple(uint64_t ticks24MHz) {return ticks24MHz * gFrequency / 24000000ull;}
uint64_t periodHz(uint64_t numerator, uint64_t denominator) {return gFrequency * denominator / numerator;}

void master(Block &block, unsigned sync, uint64_t duration)
{
    SyncConfig &c = block.syncs[sync].config;
    c = {};
    c.kind = 0; c.timer = 4; c.ticks = (int64_t)duration; c.den = 1; c.swid = (uint16_t)sync;
}
void slave(Block &block, unsigned sync, unsigned masterSel, uint64_t offset)
{
    SyncConfig &c = block.syncs[sync].config;
    c = {};
    c.kind = 1; c.masterSel = masterSel; c.timer = 4; c.ticks = (int64_t)offset; c.den = 1; c.swid = (uint16_t)sync;
}
// The syncs the daemons read (offsets from the N301's sync-preset tables); every other one is a slave of sync 0 without offset.
void seed()
{
    const uint64_t frame90 = periodHz(90, 1);
    Block &local = gBlocks[kLocal], &remote = gBlocks[kRemote];
    for (unsigned b = kLocal; b <= kRemote; ++b)
        for (unsigned s = 0; s < kSyncs; ++s) {slave(gBlocks[b], s, 0, 0); gBlocks[b].syncs[s].running = true;}
    master(local, 0, frame90);                           // the display frame, ~90 Hz
    master(local, 1, periodHz(60, 1));                   // ~60 Hz (makod's EyeSight panel master)
    slave(local, 0x1b, 1, 0);                            // makod
    slave(local, 0x20, 0, fromApple(335496));            // wakeboardd and polarisd: the render deadline
    master(remote, 0, frame90);
    slave(remote, 9, 0, fromApple(429096));              // wakeboardd's Bora pipeline offset
}
uint64_t masterPeriod(const Block &block, unsigned sync)
{
    const SyncConfig &c = block.syncs[sync].config;
    const SyncConfig &m = (c.kind & 1) ? block.syncs[c.masterSel % kSyncs].config : c;
    return (m.kind & 1) || m.ticks <= 0 ? periodHz(90, 1) : (uint64_t)m.ticks;
}

// RingBufferW1 with one committed entry: head descriptor at +0, maxEntry at +8, data from +0x10, the descriptor repeated after the payload.
IOBufferMemoryDescriptor *ring(const void *payload, uint16_t length)
{
    IOBufferMemoryDescriptor *buffer = IOBufferMemoryDescriptor::withOptions((IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryKernelUserShared, kRingBytes,
                                                                             PAGE_SIZE);
    if (!buffer) return nullptr;
    uint8_t *base = (uint8_t *)buffer->getBytesNoCopy();
    bzero(base, kRingBytes);
    const uint64_t rounded = (length + 7u) & ~7u, stride = rounded + 8;
    *(uint16_t *)(base + 8) = (uint16_t)stride;   // maxEntry
    memcpy(base + 0x10, payload, length);
    const uint64_t descriptor = stride | (0ull << 32) | (stride << 48) | (1ull << 63);
    *(uint64_t *)(base + 0x10 + rounded) = descriptor;
    __atomic_store_n((uint64_t *)base, descriptor, __ATOMIC_RELEASE);
    return buffer;
}
}

class AppleMSGKext : public IOService {
    OSDeclareDefaultStructors(AppleMSGKext)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleMSGKext, IOService)

class AppleMSGKextEPIC : public IOService {
    OSDeclareDefaultStructors(AppleMSGKextEPIC)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleMSGKextEPIC, IOService)

class MSGManager : public IOService {
    OSDeclareDefaultStructors(MSGManager)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(MSGManager, IOService)

class AxrpuckMSGUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AxrpuckMSGUserClient)
    Kind kind_ = kLocal;
    task_t task_ = nullptr;
    IOMemoryMap *maps_[8] = {};
    mach_port_t ports_[8] = {};
    IOReturn mapRing(IOBufferMemoryDescriptor *ring, IOExternalMethodArguments *arguments);
    IOReturn main(uint32_t selector, IOExternalMethodArguments *arguments);
    IOReturn manager(uint32_t selector, IOExternalMethodArguments *arguments);
public:
    bool setup(Kind kind, task_t task) {kind_ = kind; task_ = task; return true;}
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon) APPLE_KEXT_OVERRIDE;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
    void free() APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AxrpuckMSGUserClient, IOUserClient)

// The user clients carry Apple's class names: a sandboxed client (makod) may open only the user-client classes its profile names
// (IOServiceOpen otherwise fails kIOReturnNotPermitted, MSGController.cpp:188).
class AppleMSGKextUserClient : public AxrpuckMSGUserClient {OSDeclareDefaultStructors(AppleMSGKextUserClient)};
OSDefineMetaClassAndStructors(AppleMSGKextUserClient, AxrpuckMSGUserClient)
class AppleMSGKextEPICUserClient : public AxrpuckMSGUserClient {OSDeclareDefaultStructors(AppleMSGKextEPICUserClient)};
OSDefineMetaClassAndStructors(AppleMSGKextEPICUserClient, AxrpuckMSGUserClient)
class MSGManagerUserClient : public AxrpuckMSGUserClient {OSDeclareDefaultStructors(MSGManagerUserClient)};
OSDefineMetaClassAndStructors(MSGManagerUserClient, AxrpuckMSGUserClient)

namespace {
IOReturn openClient(IOService *provider, Kind kind, task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                    IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != 0) return kIOReturnUnsupported;
    AxrpuckMSGUserClient *client = kind == kLocal ? (AxrpuckMSGUserClient *)new AppleMSGKextUserClient
                                 : kind == kRemote ? (AxrpuckMSGUserClient *)new AppleMSGKextEPICUserClient
                                                   : (AxrpuckMSGUserClient *)new MSGManagerUserClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties) || !client->setup(kind, owningTask) || !client->attach(provider)) {
        client->release();
        return kIOReturnNoResources;
    }
    if (!client->start(provider)) {
        client->detach(provider);
        client->release();
        return kIOReturnNoResources;
    }
    *handler = client;
    return kIOReturnSuccess;
}
const char *const kKindName[] = {"msg", "msg-epic", "msg-manager"};
}

IOReturn AppleMSGKext::newUserClient(task_t t, void *s, UInt32 type, OSDictionary *p, IOUserClient **h)
{return openClient(this, kLocal, t, s, type, p, h);}
IOReturn AppleMSGKextEPIC::newUserClient(task_t t, void *s, UInt32 type, OSDictionary *p, IOUserClient **h)
{return openClient(this, kRemote, t, s, type, p, h);}
IOReturn MSGManager::newUserClient(task_t t, void *s, UInt32 type, OSDictionary *p, IOUserClient **h)
{return openClient(this, kManager, t, s, type, p, h);}

IOReturn AxrpuckMSGUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t)
{
    // Pulse and calibration subscriptions (type = sync). No messages are ever sent; the right is kept until the client goes.
    for (mach_port_t &slot : ports_)
        if (slot == MACH_PORT_NULL) {slot = port; return kIOReturnSuccess;}
    releaseNotificationPort(port);
    return kIOReturnSuccess;
}

IOReturn AxrpuckMSGUserClient::registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon)
{
    return registerNotificationPort(port, type, (io_user_reference_t)refCon);
}

IOReturn AxrpuckMSGUserClient::mapRing(IOBufferMemoryDescriptor *ring, IOExternalMethodArguments *arguments)
{
    if (!ring || !arguments->structureOutput || arguments->structureOutputSize < 0x10) return kIOReturnBadArgument;
    unsigned slot = 0;
    while (slot < 8 && maps_[slot]) ++slot;
    if (slot == 8) return kIOReturnNoResources;
    IOMemoryMap *map = ring->createMappingInTask(task_, 0, kIOMapAnywhere | kIOMapReadOnly);
    if (!map) return kIOReturnNoMemory;
    maps_[slot] = map;
    bzero(arguments->structureOutput, arguments->structureOutputSize);
    *(uint64_t *)arguments->structureOutput = map->getAddress();
    *(uint32_t *)((uint8_t *)arguments->structureOutput + 8) = kRingBytes;
    return kIOReturnSuccess;
}

IOReturn AxrpuckMSGUserClient::main(uint32_t selector, IOExternalMethodArguments *a)
{
    Block &block = gBlocks[kind_ == kRemote ? kRemote : kLocal];
    const uint8_t *in = (const uint8_t *)a->structureInput;
    uint8_t *out = (uint8_t *)a->structureOutput;
    const uint32_t inSize = a->structureInputSize, outSize = a->structureOutputSize;
    auto syncAt = [&](uint32_t offset) -> unsigned {
        uint32_t sync = 0;
        if (in && inSize >= offset + 4) memcpy(&sync, in + offset, 4);
        return sync % kSyncs;
    };
    switch (selector) {
    case 0x10:   // IsMSGSystemReady
        if (!out || !outSize) return kIOReturnBadArgument;
        bzero(out, outSize);
        out[0] = 1;
        return kIOReturnSuccess;
    case 8: {    // SyncGetConfig
        if (!out || outSize < 0x48 || inSize < 0x10) return kIOReturnBadArgument;
        uint32_t type;
        memcpy(&type, in + 4, 4);
        const unsigned sync = syncAt(0xc);
        if (type == 1 && !block.syncs[sync].running) return kOffline;
        bzero(out, outSize);
        memcpy(out + 8, &block.syncs[sync].config, sizeof(SyncConfig));
        return kIOReturnSuccess;
    }
    case 4: {    // SyncGetRunState: running and the last pulse
        if (!out || outSize < 0x30) return kIOReturnBadArgument;
        const unsigned sync = syncAt(0);
        const uint64_t now = mach_absolute_time(), period = masterPeriod(block, sync);
        const uint64_t frame = (now - gT0) / period;
        bzero(out, outSize);
        out[0] = block.syncs[sync].running;
        *(uint64_t *)(out + 0x08) = now;
        *(uint64_t *)(out + 0x18) = gT0 + frame * period;
        *(uint32_t *)(out + 0x28) = 4;
        *(uint16_t *)(out + 0x2c) = (uint16_t)frame;
        return kIOReturnSuccess;
    }
    case 0:      // SyncStart
    case 1:      // SyncStop: {u8 scheduled, u8, u16, u32 sync@4, a 0x18-byte schedule request@8} (makod stops and starts 0x1b)
        block.syncs[syncAt(4)].running = selector == 0;
        return kIOReturnSuccess;
    case 7:      // SyncSetConfig: accepted; the arithmetic keeps the nominal train
    case 2: case 3: case 5: case 9: case 0xb: case 0xc: case 0xd: case 0x20:
    case 0x18: case 0x19: case 0x1a: case 0x1b:   // the watchdog: never enforced
        if (out && outSize) bzero(out, outSize);
        for (uint32_t i = 0; i < a->scalarOutputCount; ++i) a->scalarOutput[i] = 0;
        return kIOReturnSuccess;
    case 0x1f:   // registerForTimingInfo
        return mapRing(gTimingRing, a);
    default:
        return kIOReturnUnsupported;
    }
}

IOReturn AxrpuckMSGUserClient::manager(uint32_t selector, IOExternalMethodArguments *a)
{
    uint8_t *out = (uint8_t *)a->structureOutput;
    switch (selector) {
    case 0:      // GetState
        for (uint32_t i = 0; i < a->scalarOutputCount; ++i) a->scalarOutput[i] = 0;
        return kIOReturnSuccess;
    case 9:      // registerForVirtualFrameIDInfo
        return mapRing(gVirtualRing, a);
    case 0xb: {  // SyncGetCurrentPulseRateCalibration: a steady 90 Hz
        if (!out || a->structureOutputSize < 0x48) return kIOReturnBadArgument;
        uint32_t sync = 0;
        if (a->structureInput && a->structureInputSize >= 4) memcpy(&sync, a->structureInput, 4);
        bzero(out, a->structureOutputSize);
        uint64_t *words = (uint64_t *)out;
        words[0] = sync; words[1] = 90; words[2] = 90; words[7] = 1;
        return kIOReturnSuccess;
    }
    default:
        if (out && a->structureOutputSize) bzero(out, a->structureOutputSize);
        return selector <= 0xc ? kIOReturnSuccess : kIOReturnUnsupported;
    }
}

IOReturn AxrpuckMSGUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *,
                                              OSObject *, void *)
{
    if (!arguments) return kIOReturnBadArgument;
    const IOReturn result = kind_ == kManager ? manager(selector, arguments) : main(selector, arguments);
    if (selector < 0x40 && gLogged[kind_][selector] < 2) {
        ++gLogged[kind_][selector];
        uint32_t words[4] = {};
        if (arguments->structureInput)
            memcpy(words, arguments->structureInput, arguments->structureInputSize < sizeof words ? arguments->structureInputSize : sizeof words);
        printf("axrpuck msg: %s selector %#x in %u [%x %x %x %x] out %u ret %#x\n", kKindName[kind_], selector,
               arguments->structureInputSize, words[0], words[1], words[2], words[3], arguments->structureOutputSize, result);
    }
    return result;
}

IOReturn AxrpuckMSGUserClient::clientClose()
{
    terminate();
    return kIOReturnSuccess;
}

void AxrpuckMSGUserClient::free()
{
    for (IOMemoryMap *&map : maps_) OSSafeReleaseNULL(map);
    for (mach_port_t &port : ports_)
        if (port != MACH_PORT_NULL) {releaseNotificationPort(port); port = MACH_PORT_NULL;}
    IOUserClient::free();
}

// From axrpuck_pst_start (bsd_init), once, after IOKit and the root file system are up.
extern "C" void axrpuck_msg_start(void)
{
    uint32_t enabled = 1;
    PE_parse_boot_argn("niobe-msg", &enabled, sizeof enabled);
    if (!enabled) return;
    nanoseconds_to_absolutetime(1000000000ull, &gFrequency);
    if (!gFrequency) gFrequency = 24000000ull;
    gT0 = mach_absolute_time();
    gBlocks = static_cast<Block *>(IOMallocData(2 * sizeof(Block)));
    if (!gBlocks) return;
    bzero(gBlocks, 2 * sizeof(Block));
    seed();
    struct {uint8_t type, pad[7]; uint64_t ticks, packed, firstFrame, firstPulse; uint32_t timer, pad2;} timing = {};
    timing.ticks = (uint64_t)gBlocks[kLocal].syncs[0].config.ticks;
    timing.packed = 1ull << 32;   // frac6 0, num 0, den 1
    timing.firstPulse = gT0;
    timing.timer = 4;
    static_assert(sizeof timing == 0x30, "rt_vsync_entry_t");
    const uint64_t virtualFrame[4] = {0, 0, 1, 0};
    gTimingRing = ring(&timing, sizeof timing);
    gVirtualRing = ring(virtualFrame, sizeof virtualFrame);
    IOService *platform = IOService::getPlatform();
    IOService *services[] = {new AppleMSGKext, new AppleMSGKextEPIC, new MSGManager};
    const char *names[] = {"msg", "msg-epic", "msgmanager"};
    const char *clients[] = {"AppleMSGKextUserClient", "AppleMSGKextEPICUserClient", "MSGManagerUserClient"};
    for (unsigned i = 0; i < 3; ++i) {
        IOService *service = services[i];
        if (!service || !service->init() || !service->attach(platform)) {
            printf("axrpuck msg: %s setup failed\n", names[i]);
            if (service) service->release();
            continue;
        }
        service->setName(names[i]);
        service->setProperty("IOUserClientClass", clients[i]);
        service->registerService();
        service->release();
    }
    printf("axrpuck msg: AppleMSGKext AppleMSGKextEPIC MSGManager registered (frame %llu ticks at %llu Hz, rings %p %p)\n",
           gBlocks[kLocal].syncs[0].config.ticks, gFrequency, gTimingRing, gVirtualRing);
}
