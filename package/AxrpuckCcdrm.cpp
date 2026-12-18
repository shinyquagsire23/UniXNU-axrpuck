// SPDX-License-Identifier: MIT
// Stand-in for CoreComposite.kext's CCDRMService (visionOS: com.apple.driver.CoreComposite, personality CoreCompositeDRM on
// IOResources, IOUserClientClass CCDRMServiceUserClient), which the iPadOS kernel this board links does not have.
//
// wakeboardd's compositor calls +[CCContext setProtectedProcess] (CoreComposite.framework, 24N124) at start-up. It makes the shared
// -[CCDRMServiceConnection init]: IOServiceGetMatchingService(IOServiceNameMatching("CCDRMService")), then IOServiceOpen of type 0,
// and os_crashes "Could not create CCDRMServiceConnection" if either fails. The open is all it needs. The real service guards
// protected content (protected warp intermediates, rate-limited depth hit queries). Two selectors are answered, as their callers
// in CoreComposite use them: 0 maps a surface (scalar in: IOSurface ID; scalar out: a map ID, kept by the caller, -[CCQueryDepthHitService
// reallocateBuffersWithDeviceGroup:] and -[CCWarpIntermediateDataProtected mapTexture:], which os_crash "Failed to map surface" on an
// error) and 1 unmaps one (scalar in: the map ID). This board has no protected memory, so a mapping guards nothing: each gets a new
// nonzero ID and an unmap is accepted. Any other call is logged (the first 4 per selector) and refused with kIOReturnUnsupported, so
// the next user shows up. Nothing here touches hardware.
// Boot argument niobe-ccdrm=0 leaves it out.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <pexpert/pexpert.h>

extern "C" void axrpuck_ccdrm_start(void);

namespace {
uint32_t gCalls[32];
volatile SInt32 gNextMapID;
}

// Class names are Apple's (the kext's metaclasses; its personality's IOUserClientClass, CCDRMServiceUserClient, names no class because
// newUserClient is overridden): the visionOS sandbox profiles filter iokit-open-service and iokit-open-user-client on them. Under
// CCDRMServiceUserClient the open failed MACF.
class CCDRMService : public IOService {
    OSDeclareDefaultStructors(CCDRMService)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(CCDRMService, IOService)

class CCDRMUserClient : public IOUserClient {
    OSDeclareDefaultStructors(CCDRMUserClient)
public:
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(CCDRMUserClient, IOUserClient)

IOReturn CCDRMService::newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                                     IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != 0) return kIOReturnUnsupported;
    CCDRMUserClient *client = new CCDRMUserClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties)) {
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

IOReturn CCDRMUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *,
                                                OSObject *, void *)
{
    if (!arguments) return kIOReturnBadArgument;
    if (selector == 0 && arguments->scalarInputCount == 1 && arguments->scalarOutputCount == 1) {
        const uint32_t id = (uint32_t)OSIncrementAtomic(&gNextMapID) + 1;
        arguments->scalarOutput[0] = id;
        if (gCalls[0]++ < 4) printf("axrpuck ccdrm: surface %llu mapped as %u\n", arguments->scalarInput[0], id);
        return kIOReturnSuccess;
    }
    if (selector == 1 && arguments->scalarInputCount == 1 && arguments->scalarOutputCount == 0) {
        if (gCalls[1]++ < 4) printf("axrpuck ccdrm: map %llu unmapped\n", arguments->scalarInput[0]);
        return kIOReturnSuccess;
    }
    if (selector < 32 && gCalls[selector]++ < 4)
        printf("axrpuck ccdrm: selector %u scalars %u/%u struct %u/%u refused\n", selector, arguments->scalarInputCount,
               arguments->scalarOutputCount, arguments->structureInputSize, arguments->structureOutputSize);
    return kIOReturnUnsupported;
}

IOReturn CCDRMUserClient::clientClose()
{
    terminate();
    return kIOReturnSuccess;
}

// From axrpuck_pst_start (bsd_init), with the compositor's other stand-ins.
extern "C" void axrpuck_ccdrm_start(void)
{
    uint32_t enabled = 1;
    PE_parse_boot_argn("niobe-ccdrm", &enabled, sizeof enabled);
    if (!enabled) return;
    CCDRMService *service = new CCDRMService;
    if (!service || !service->init() || !service->attach(IOService::getPlatform())) {
        printf("axrpuck ccdrm: setup failed\n");
        if (service) service->release();
        return;
    }
    service->setName("CCDRMService");
    service->setProperty("IOUserClientClass", "CCDRMServiceUserClient");
    service->registerService();
    printf("axrpuck ccdrm: CCDRMService registered\n");
}
