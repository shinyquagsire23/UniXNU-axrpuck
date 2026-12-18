// SPDX-License-Identifier: MIT
// Stand-ins for the N301's display-firmware endpoints, for visionOS on a board with no headset displays. On the Vision Pro these are
// EPIC services of the DCP firmwares on the PCIe-attached Bora chip, published by AppleFirmwareKit as AFKEndpointInterface nubs named
// "disp0-service" with an RTBuddy role (bora-dcpl, bora-dcpr, bora-dcps), plus the dispfwbics power-assertion driver. wakeboardd (and
// backboardd, cvcalibrationd, CoreBrightness, VirtualDisplay) reach them through AppleDCPDisplayService-DISPFW and abort without them
// ("Failed to create display interface", then "ctx != NULL" in DispFW_send_command).
//
// What the client does, from the 24N124 frameworks (tmp/dispfw-re.md of the bring-up workspace):
//   getEndpoint: IOServiceMatching("AFKEndpointInterface") + IOPropertyMatch {role} + IONameMatch "disp0-service", a matching
//     notification with a 180 s wait.
//   -[AFKEndpointInterface activate:]: IOServiceOpen type 'iopk', IOConnectMapMemory type 0 (an IODataQueue), IOConnectSetNotification-
//     Port type 0, method 0 (open; scalars {flags, 1}). Method 1 closes.
//   Commands: method 7, scalars in {packet type, timestamp, options, reply address in the caller, reply capacity}, the request as the
//     input structure; scalars out {timestamp, reply length}. The reply goes straight to the caller's buffer, usually the request's own.
//   dispfwbics: IOServiceOpen type 0, method 0 with an 8-byte structure in and out (the PrimaryRight power assertion).
// Every panel is answered as present and obedient: power follows the requests, properties are accepted, region uploads go nowhere,
// every region is 256 KiB but the tiled texture's (unbounded). Nothing here touches hardware. Boot argument niobe-dispfw=0 leaves the services out.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOSharedDataQueue.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>

extern "C" void axrpuck_dispfw_start(void);

namespace {
constexpr UInt32 kEndpointOpenType = 0x696f706b;   // 'iopk'
enum : uint32_t {kMethodOpen = 0, kMethodClose = 1, kMethodCommand = 7};
enum : uint32_t {
    kSetProperty = 0xc1, kGetProperty = 0xc2, kPptConfig = 0xd0, kRegionData = 0xd2, kRegionInfo = 0xd3, kRegionUpdate = 0xd4,
    kPanelPower = 0xd5, kGetPanelPower = 0xd7, kVbiTimestamp = 0xd9, kBrClipStatus = 0xda, kGfxHideConfig = 0xdb, kOutOfBand = 0xdc,
};
constexpr uint32_t kQueueBytes = 16384;
constexpr uint32_t kRegionBytes = 0x40000;   // every region's capacity (wakeboardd needs at least 0xa100 and its mesh sizes)
// Region 0x25 takes a texture as tiles (wakeboardd: texture_to_tiled_buffer, then send_region_data, which os_crashes "Data for region %d
// is too large" past the capacity): a whole linear texture of the panel's size, tens of MiB. Its capacity is only compared (wakeboardd
// callocs capacity-sized buffers for regions 38 to 41 only) and the data comes in 4000-byte pieces that go nowhere, so it is unbounded.
// send_region_data checks entry region - eye: 0x25 for the left eye, 0x24 for the right.
constexpr uint32_t kTiledRegionBytes = 0xffffffff;
constexpr bool tiledRegionEntry(unsigned i) { return i == 0x24 || i == 0x25; }
uint8_t gLogged[256];                         // per packet type, how many were logged
}

class AFKEndpointInterface : public IOService {
    OSDeclareDefaultStructors(AFKEndpointInterface)
public:
    uint32_t panelPower = 0;   // 0 off, 1 on; follows 0xd5
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
    const char *role() const
    {
        OSString *value = OSDynamicCast(OSString, getProperty("role"));
        return value ? value->getCStringNoCopy() : "?";
    }
};
OSDefineMetaClassAndStructors(AFKEndpointInterface, IOService)

// The class the endpoints are made as. Clients match on AFKEndpointInterface; the visionOS sandbox profiles name the subclasses
// (Protobox refused wakeboardd and makod `iokit-open-service AFKEndpointInterface`), and the sandbox walks a service's superclasses.
class AFKEPInterfaceKextV2 : public AFKEndpointInterface {
    OSDeclareDefaultStructors(AFKEPInterfaceKextV2)
};
OSDefineMetaClassAndStructors(AFKEPInterfaceKextV2, AFKEndpointInterface)

class AFKMailboxEndpointInterface : public AFKEPInterfaceKextV2 {
    OSDeclareDefaultStructors(AFKMailboxEndpointInterface)
};
OSDefineMetaClassAndStructors(AFKMailboxEndpointInterface, AFKEPInterfaceKextV2)

class AFKEndpointInterfaceUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AFKEndpointInterfaceUserClient)
    IOSharedDataQueue *queue_ = nullptr;
    mach_port_t port_ = MACH_PORT_NULL;
    task_t task_ = nullptr;
    AFKEndpointInterface *endpoint_ = nullptr;
    IOReturn command(IOExternalMethodArguments *arguments);
public:
    bool setup(task_t task, AFKEndpointInterface *endpoint);
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) APPLE_KEXT_OVERRIDE;
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon) APPLE_KEXT_OVERRIDE;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
    void free() APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AFKEndpointInterfaceUserClient, IOUserClient)

class dispfwbics : public IOService {
    OSDeclareDefaultStructors(dispfwbics)
public:
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(dispfwbics, IOService)

class dispfwbicsUserClient : public IOUserClient {
    OSDeclareDefaultStructors(dispfwbicsUserClient)
public:
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(dispfwbicsUserClient, IOUserClient)

namespace {
template <class Client, class Provider>
IOReturn attachClient(Client *client, Provider *provider, IOUserClient **handler)
{
    if (!client->attach(provider)) {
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
}

IOReturn AFKEndpointInterface::newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                                             IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != kEndpointOpenType) return kIOReturnUnsupported;
    AFKEndpointInterfaceUserClient *client = new AFKEndpointInterfaceUserClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties) || !client->setup(owningTask, this)) {
        client->release();
        return kIOReturnNoResources;
    }
    return attachClient(client, this, handler);
}

bool AFKEndpointInterfaceUserClient::setup(task_t task, AFKEndpointInterface *endpoint)
{
    task_ = task;
    endpoint_ = endpoint;
    queue_ = IOSharedDataQueue::withCapacity(kQueueBytes);
    return queue_ != nullptr;
}

IOReturn AFKEndpointInterfaceUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t)
{
    if (type != 0) return kIOReturnUnsupported;
    if (port_ != MACH_PORT_NULL) releaseNotificationPort(port_);
    port_ = port;
    if (queue_) queue_->setNotificationPort(port);
    return kIOReturnSuccess;
}

IOReturn AFKEndpointInterfaceUserClient::registerNotificationPort(mach_port_t port, UInt32 type, UInt32 refCon)
{
    return registerNotificationPort(port, type, (io_user_reference_t)refCon);
}

IOReturn AFKEndpointInterfaceUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
    if (type != 0 || !queue_ || !memory) return kIOReturnUnsupported;
    *memory = queue_->getMemoryDescriptor();   // a new reference; the caller releases it after mapping
    if (options) *options = 0;
    return *memory ? kIOReturnSuccess : kIOReturnNoMemory;
}

IOReturn AFKEndpointInterfaceUserClient::command(IOExternalMethodArguments *arguments)
{
    if (arguments->scalarInputCount < 5 || arguments->scalarOutputCount < 2 || !arguments->scalarOutput) return kIOReturnBadArgument;
    const uint32_t type = (uint32_t)arguments->scalarInput[0];
    const mach_vm_address_t replyAddress = arguments->scalarInput[3];
    const uint32_t capacity = (uint32_t)arguments->scalarInput[4];
    // The request (a few bytes; region data up to 4000 plus a 12-byte header; larger ones would come as a descriptor).
    uint8_t request[256] = {};
    uint32_t requestSize = arguments->structureInputSize;
    if (arguments->structureInputDescriptor) {
        requestSize = (uint32_t)arguments->structureInputDescriptor->getLength();
        arguments->structureInputDescriptor->readBytes(0, request, requestSize < sizeof request ? requestSize : sizeof request);
    } else if (arguments->structureInput && requestSize) {
        memcpy(request, arguments->structureInput, requestSize < sizeof request ? requestSize : sizeof request);
    }
    uint8_t reply[0xc4] = {};
    uint32_t replyWrite = 0;   // bytes written to the caller
    uint32_t replyLength = 0;  // the length reported
    IOReturn result = kIOReturnSuccess;
    switch (type) {
    case kSetProperty:
    case kPptConfig:
        break;
    case kGetProperty:
        memcpy(reply, request, 16);
        bzero(reply + 8, 8);
        replyWrite = replyLength = 16;
        break;
    case kRegionData:
        // The caller continues at reply.offset + reply.len: the header goes back unchanged (it is usually already there).
        memcpy(reply, request, 12);
        replyWrite = 12;
        break;
    case kRegionInfo:
        for (unsigned i = 0; i < 0xc4 / 4; ++i) ((uint32_t *)reply)[i] = tiledRegionEntry(i) ? kTiledRegionBytes : kRegionBytes;
        replyWrite = replyLength = 0xc4;
        break;
    case kRegionUpdate:
        memcpy(reply, request, 4);
        replyWrite = replyLength = 8;
        break;
    case kPanelPower: {
        uint32_t want;
        memcpy(&want, request, 4);
        endpoint_->panelPower = want ? 1 : 0;
        memcpy(reply, &want, 4);
        replyWrite = replyLength = 8;
        break;
    }
    case kGetPanelPower:
        memcpy(reply, &endpoint_->panelPower, 4);
        replyWrite = replyLength = 4;
        break;
    case kVbiTimestamp: {
        uint64_t now = mach_continuous_time();
        memcpy(reply, &now, 8);
        replyWrite = replyLength = 16;
        break;
    }
    case kBrClipStatus:
        replyWrite = replyLength = 0x24;
        break;
    case kGfxHideConfig:
        memcpy(reply, request, 8);
        replyWrite = replyLength = 8;
        break;
    case kOutOfBand:
    default:
        replyWrite = replyLength = requestSize < sizeof reply ? requestSize : (uint32_t)sizeof reply;
        memcpy(reply, request, replyWrite);
        break;
    }
    if (replyWrite > capacity) replyWrite = capacity;
    if (replyLength > capacity) replyLength = capacity;
    if (replyWrite && replyAddress) {
        IOMemoryDescriptor *target = IOMemoryDescriptor::withAddressRange(replyAddress, replyWrite, kIODirectionIn, task_);
        if (!target) {
            result = kIOReturnNoMemory;
        } else {
            result = target->prepare();
            if (result == kIOReturnSuccess) {
                if (target->writeBytes(0, reply, replyWrite) != replyWrite) result = kIOReturnVMError;
                target->complete();
            }
            target->release();
        }
    }
    if (gLogged[type & 0xff] < 2) {
        ++gLogged[type & 0xff];
        uint32_t first;
        memcpy(&first, request, 4);
        printf("axrpuck dispfw: %s type %#x in %u [%#x] cap %u reply %u power %u ret %#x\n", endpoint_->role(), type, requestSize,
               first, capacity, replyLength, endpoint_->panelPower, result);
    }
    arguments->scalarOutput[0] = mach_continuous_time();
    arguments->scalarOutput[1] = replyLength;
    arguments->scalarOutputCount = 2;
    return result;
}

IOReturn AFKEndpointInterfaceUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
                                                        IOExternalMethodDispatch *, OSObject *, void *)
{
    if (!arguments) return kIOReturnBadArgument;
    switch (selector) {
    case kMethodOpen:
        printf("axrpuck dispfw: %s opened\n", endpoint_->role());
        return kIOReturnSuccess;
    case kMethodClose:
        return kIOReturnSuccess;
    case kMethodCommand:
        return command(arguments);
    default:
        printf("axrpuck dispfw: %s selector %u unsupported\n", endpoint_->role(), selector);
        return kIOReturnUnsupported;
    }
}

IOReturn AFKEndpointInterfaceUserClient::clientClose()
{
    terminate();
    return kIOReturnSuccess;
}

void AFKEndpointInterfaceUserClient::free()
{
    if (port_ != MACH_PORT_NULL) releaseNotificationPort(port_);
    OSSafeReleaseNULL(queue_);
    IOUserClient::free();
}

IOReturn dispfwbics::newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                                   IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != 0) return kIOReturnUnsupported;
    dispfwbicsUserClient *client = new dispfwbicsUserClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties)) {
        client->release();
        return kIOReturnNoResources;
    }
    return attachClient(client, this, handler);
}

// Method 0: {u8 the PrimaryRight context, u8 assert} in, 8 bytes out; the assertion is granted.
IOReturn dispfwbicsUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *,
                                              OSObject *, void *)
{
    if (!arguments || selector != 0) return kIOReturnUnsupported;
    uint8_t in[8] = {};
    if (arguments->structureInput)
        memcpy(in, arguments->structureInput, arguments->structureInputSize < 8 ? arguments->structureInputSize : 8);
    if (arguments->structureOutput && arguments->structureOutputSize) bzero(arguments->structureOutput, arguments->structureOutputSize);
    printf("axrpuck dispfw: bics %s %s\n", in[0] ? "right" : "left", in[1] ? "assert" : "deassert");
    return kIOReturnSuccess;
}

IOReturn dispfwbicsUserClient::clientClose()
{
    terminate();
    return kIOReturnSuccess;
}

// From axrpuck_pst_start (bsd_init), once, after IOKit and the root file system are up.
extern "C" void axrpuck_dispfw_start(void)
{
    uint32_t enabled = 1;
    PE_parse_boot_argn("niobe-dispfw", &enabled, sizeof enabled);
    if (!enabled) return;
    IOService *platform = IOService::getPlatform();
    // PrimaryLeft opens bora-dcpr and PrimaryRight bora-dcpl (DispFW swaps them); bora-dcps is the secondary panel backboardd asks for.
    static const char *const roles[] = {"bora-dcpr", "bora-dcpl", "bora-dcps"};
    for (const char *role : roles) {
        AFKEndpointInterface *endpoint = new AFKMailboxEndpointInterface;
        if (!endpoint || !endpoint->init() || !endpoint->attach(platform)) {
            printf("axrpuck dispfw: %s setup failed\n", role);
            if (endpoint) endpoint->release();
            continue;
        }
        endpoint->setName("disp0-service");
        endpoint->setProperty("role", role);
        endpoint->setProperty("IOUserClientClass", "AFKEndpointInterfaceUserClient");
        endpoint->registerService();
        endpoint->release();   // the registry holds it
    }
    dispfwbics *bics = new dispfwbics;
    if (!bics || !bics->init() || !bics->attach(platform)) {
        printf("axrpuck dispfw: dispfwbics setup failed\n");
        if (bics) bics->release();
        return;
    }
    bics->setName("dispfwbics");
    bics->setProperty("IOUserClientClass", "dispfwbicsUserClient");
    // makod's calibration manager reads the cover glass's serial number with a recursive search of the IOService plane (data, UTF-8)
    // and os_crashes on a customer build without one ("missing cover glass serial number"). There is no cover glass here.
    static const char kCoverGlass[] = "AXRPUCK-NO-GLASS";
    if (OSData *serial = OSData::withBytes(kCoverGlass, sizeof kCoverGlass - 1)) {
        bics->setProperty("coverglass-serial-number", serial);
        serial->release();
    }
    bics->registerService();
    bics->release();
    printf("axrpuck dispfw: endpoints bora-dcpr bora-dcpl bora-dcps and dispfwbics registered\n");
}
