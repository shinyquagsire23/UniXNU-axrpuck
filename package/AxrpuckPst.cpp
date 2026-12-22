// SPDX-License-Identifier: MIT
// A stand-in for Apple's PolarisSystemTransition server (kext com.apple.driver.PSTDriver, class PSTDriverServer on the N301's
// "pstdriver-server" node), for visionOS on a board with no headset displays. wakeboardd, the compositor, creates a PST client at start
// (PolarisSystemTransition.framework: IOServiceMatching("PSTDriverServer"), 1 s timeout, IOServiceOpen type 0) and aborts without one
// ("PST failed to get display info"); backboardd's RealitySimulation waits for wakeboardd synchronously, and the shell for backboardd.
//
// What the client does, from the 24N124 framework (tmp/pst-re.md of the bring-up workspace):
//   IOConnectSetCFProperty("PSTDriverServerClientDescriptionKey", <name>)  must succeed
//   IOConnectSetNotificationPort(type 0) and IOConnectMapMemory(type 0)       an IODataQueue for completion messages
//   struct methods (no scalars):
//     0 scheduleTransition    in 0x10 {u32 id, u32 pad, u64 time}   out 0x20 {u64 action time, u64 execute time, u64 nonce, u32 status}
//     2 isAgentRegistered     in 0x18 {char agent[20], u32 id}      out 1 byte
//     6 getDisplayInfo        in none                                out 0x220: 22 transition slots of 0x18 and a trailer
//     7 notifyClientFailure   in 0x30                                out none
//     8 getServerStatus       in none                                out 0x10 {u8 in progress, u64 nonce at +8}
//     9 requestNotification   in 8 {u64 nonce}                       out none; kIOReturn 0xE00002EE: "already complete"
// Every transition is answered as done at once: scheduled now, every agent registered, no notification needed. getDisplayInfo
// returns an empty table, which wakeboardd takes as no stream mode, 90 Hz and write-back off. Nothing here touches hardware.
// Boot argument niobe-pst=0 leaves the service out.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOSharedDataQueue.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" void axrpuck_pst_start(void);
extern "C" void axrpuck_dispfw_start(void);   // AxrpuckDispfw.cpp
extern "C" void axrpuck_msg_start(void);      // AxrpuckMsg.cpp
extern "C" void axrpuck_dashboard_start(void);   // AxrpuckDashboard.cpp
extern "C" void axrpuck_scodec_start(void);      // AxrpuckScodec.cpp
extern "C" void axrpuck_ccdrm_start(void);       // AxrpuckCcdrm.cpp
extern "C" void axrpuck_aes_start(void);     // AxrpuckAes.cpp

namespace {
enum : uint32_t {
    kScheduleTransition = 0, kIsAgentRegistered = 2, kGetDisplayInfo = 6, kNotifyClientFailure = 7, kGetServerStatus = 8,
    kRequestTransitionNotification = 9,
};
constexpr IOReturn kAlreadyComplete = (IOReturn)0xE00002EE;
constexpr uint32_t kQueueBytes = 4096;
uint64_t gNonce;
uint32_t gCalls[10];
}

class PSTDriverServer : public IOService {
    OSDeclareDefaultStructors(PSTDriverServer)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(PSTDriverServer, IOService)

class PSTDriverServerUserClient : public IOUserClient {
    OSDeclareDefaultStructors(PSTDriverServerUserClient)
    IOSharedDataQueue *queue_ = nullptr;
    mach_port_t port_ = MACH_PORT_NULL;
    char name_[40] = {};
public:
    bool setup();
    IOReturn setProperties(OSObject *properties) APPLE_KEXT_OVERRIDE;
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon) APPLE_KEXT_OVERRIDE;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
    void free() APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(PSTDriverServerUserClient, IOUserClient)

IOReturn PSTDriverServer::newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                                        IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != 0) return kIOReturnUnsupported;
    PSTDriverServerUserClient *client = new PSTDriverServerUserClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties) || !client->setup()) {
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

bool PSTDriverServerUserClient::setup()
{
    queue_ = IOSharedDataQueue::withCapacity(kQueueBytes);
    return queue_ != nullptr;
}

IOReturn PSTDriverServerUserClient::setProperties(OSObject *properties)
{
    OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);
    OSString *name = dictionary ? OSDynamicCast(OSString, dictionary->getObject("PSTDriverServerClientDescriptionKey")) : nullptr;
    if (!name) return kIOReturnBadArgument;
    strlcpy(name_, name->getCStringNoCopy(), sizeof name_);
    printf("axrpuck pst: client [%s] opened\n", name_);
    return kIOReturnSuccess;
}

IOReturn PSTDriverServerUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon)
{
    if (type != 0) return kIOReturnUnsupported;
    if (port_ != MACH_PORT_NULL) releaseNotificationPort(port_);
    port_ = port;
    if (queue_) queue_->setNotificationPort(port);
    return kIOReturnSuccess;
}

IOReturn PSTDriverServerUserClient::registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon)
{
    return registerNotificationPort(port, type, (io_user_reference_t)refCon);
}

IOReturn PSTDriverServerUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
    if (type != 0 || !queue_ || !memory) return kIOReturnUnsupported;
    *memory = queue_->getMemoryDescriptor();   // a new reference; the caller releases it after mapping
    if (options) *options = 0;
    return *memory ? kIOReturnSuccess : kIOReturnNoMemory;
}

IOReturn PSTDriverServerUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
                                                   IOExternalMethodDispatch *, OSObject *, void *)
{
    if (!arguments) return kIOReturnBadArgument;
    if (selector < 10 && gCalls[selector]++ < 2)
        printf("axrpuck pst: [%s] selector %u in %u out %u\n", name_, selector, arguments->structureInputSize,
               arguments->structureOutputSize);
    void *out = arguments->structureOutput;
    const uint32_t outSize = arguments->structureOutputSize;
    switch (selector) {
    case kScheduleTransition: {
        struct {uint64_t action, execute, nonce; uint32_t status, pad;} reply = {};
        reply.action = reply.execute = mach_continuous_time();
        reply.nonce = __atomic_add_fetch(&gNonce, 1, __ATOMIC_RELAXED);
        if (!out || outSize < sizeof reply) return kIOReturnBadArgument;
        bzero(out, outSize);
        memcpy(out, &reply, sizeof reply);
        return kIOReturnSuccess;
    }
    case kIsAgentRegistered:
        if (!out || outSize < 1) return kIOReturnBadArgument;
        bzero(out, outSize);
        *(uint8_t *)out = 1;
        return kIOReturnSuccess;
    case kGetDisplayInfo:
    case kGetServerStatus:
        if (out && outSize) bzero(out, outSize);
        return kIOReturnSuccess;
    case kNotifyClientFailure:
        printf("axrpuck pst: [%s] client failure reported\n", name_);
        return kIOReturnSuccess;
    case kRequestTransitionNotification:
        return kAlreadyComplete;
    default:
        return kIOReturnUnsupported;
    }
}

IOReturn PSTDriverServerUserClient::clientClose()
{
    terminate();
    return kIOReturnSuccess;
}

void PSTDriverServerUserClient::free()
{
    if (port_ != MACH_PORT_NULL) releaseNotificationPort(port_);
    OSSafeReleaseNULL(queue_);
    IOUserClient::free();
}

// bsd_init (niobe-board-late-start.patch), once, after IOKit and the root file system are up; it also starts the display-firmware
// endpoint stand-ins (AxrpuckDispfw.cpp), the MSG sync-pulse stand-in (AxrpuckMsg.cpp) and the streaming codec's dashboard
// and codec services (AxrpuckDashboard.cpp, AxrpuckScodec.cpp) and CoreComposite's CCDRMService (AxrpuckCcdrm.cpp), which the same
// compositor needs next.
extern "C" void axrpuck_pst_start(void)
{
    axrpuck_dispfw_start();
    axrpuck_msg_start();
    axrpuck_dashboard_start();
    axrpuck_scodec_start();
    axrpuck_ccdrm_start();
    axrpuck_aes_start();
    uint32_t enabled = 1;
    PE_parse_boot_argn("niobe-pst", &enabled, sizeof enabled);
    if (!enabled) return;
    PSTDriverServer *service = new PSTDriverServer;
    if (!service || !service->init() || !service->attach(IOService::getPlatform())) {
        printf("axrpuck pst: service setup failed\n");
        if (service) service->release();
        return;
    }
    service->setName("pstdriver-server");
    service->registerService();
    printf("axrpuck pst: PSTDriverServer registered\n");
}
