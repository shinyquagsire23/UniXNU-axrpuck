// SPDX-License-Identifier: MIT
// Stand-ins for the N301's streaming codec services SCodecHost (the send side) and SCodecRemote (the receive side), for visionOS on a
// board with no headset displays. wakeboardd's streaming codec opens every VirtualDisplay channel through StreamSession.framework,
// whose libscdc.dylib opens one connection to each service per stream (16 streams: graphics-stereo as 4, and 12 per-eye channels).
// Without them -[N301Display openChannel:error:] fails and wakeboardd os_crashes "Unable to open VD stream channels".
//
// The client (libscdc, 24N124; tmp/vdk-re.md of the bring-up workspace), every call IOConnectCallStructMethod on an open of type 0:
//   0 InitSession    in 0x66 (byte 0: stream id)   out 0x16 {u32 dash0, u32 dash1, u32 status0, u32 status1,
//                                                            u8 dash0 valid, dash1 valid, status0 valid, status1 valid, u8 flags, pad}
//                    dash0 is the stream's AppleDashboard write entry (wakeboardd's GPU and CPU entries), status0 its read entry
//                    (Frame Status); dash0 valid is required on every send-side stream. flags bit 0 skips a follow-up UpdateSession.
//   1 DeinitSession  in 4
//   2 UpdateSession  in 0xa9 {u32 stream, u32 op, ...}: SetProperty (the IOSurface list: u32 ids[32] at +8, count at +0xa0; rects),
//                    Start (op 1, the rest 0) and Stop (op 0, the rest 0)
//   8, 0xb, 0xc      not on the compositor's path; answered 0
// Both services hand out entry 1 + stream id in both tables (AxrpuckDashboard.cpp, whose codec model Start and Stop drive). Nothing
// here touches hardware. Boot argument niobe-scodec=0 leaves both out.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <pexpert/pexpert.h>

extern "C" void axrpuck_scodec_start(void);
extern "C" void axrpuck_dashboard_stream(uint32_t stream, bool started);   // AxrpuckDashboard.cpp

namespace {
enum : uint32_t {kInitSession = 0, kDeinitSession = 1, kUpdateSession = 2};
constexpr uint32_t kInitOut = 0x16, kUpdateIn = 0xa9;   // InitSession sends 0x66 bytes; only byte 0 is read
uint32_t gCalls[2][16];

struct __attribute__((packed)) InitReply {
    uint32_t dash0, dash1, status0, status1;
    uint8_t dash0Valid, dash1Valid, status0Valid, status1Valid, flags, pad;
};
static_assert(sizeof(InitReply) == kInitOut, "InitSession reply");

bool allZero(const uint8_t *bytes, uint32_t from, uint32_t to)
{
    for (uint32_t i = from; i < to; i++)
        if (bytes[i]) return false;
    return true;
}
}

class AxrpuckSCodecService : public IOService {
    OSDeclareDefaultStructors(AxrpuckSCodecService)
public:
    virtual bool remote() const {return false;}
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                           IOUserClient **handler) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AxrpuckSCodecService, IOService)

class SCodecHost : public AxrpuckSCodecService {
    OSDeclareDefaultStructors(SCodecHost)
};
OSDefineMetaClassAndStructors(SCodecHost, AxrpuckSCodecService)

class SCodecRemote : public AxrpuckSCodecService {
    OSDeclareDefaultStructors(SCodecRemote)
public:
    bool remote() const APPLE_KEXT_OVERRIDE {return true;}
};
OSDefineMetaClassAndStructors(SCodecRemote, AxrpuckSCodecService)

class AxrpuckSCodecUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AxrpuckSCodecUserClient)
    bool remote_ = false;
    int stream_ = -1;   // the stream this connection initialized
public:
    void setRemote(bool remote) {remote_ = remote;}
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AxrpuckSCodecUserClient, IOUserClient)

// The name the user client is made under: the visionOS sandbox profiles allow `iokit-open-user-client SCodecUserClient`.
class SCodecUserClient : public AxrpuckSCodecUserClient {
    OSDeclareDefaultStructors(SCodecUserClient)
};
OSDefineMetaClassAndStructors(SCodecUserClient, AxrpuckSCodecUserClient)

IOReturn AxrpuckSCodecService::newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
                                             IOUserClient **handler)
{
    if (!handler) return kIOReturnBadArgument;
    *handler = nullptr;
    if (type != 0) return kIOReturnUnsupported;
    AxrpuckSCodecUserClient *client = new SCodecUserClient;
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(owningTask, securityID, type, properties)) {
        client->release();
        return kIOReturnNoResources;
    }
    client->setRemote(remote());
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

IOReturn AxrpuckSCodecUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *,
                                                 OSObject *, void *)
{
    if (!arguments) return kIOReturnBadArgument;
    const char *side = remote_ ? "remote" : "host";
    const uint8_t *in = (const uint8_t *)arguments->structureInput;
    const uint32_t inSize = arguments->structureInputSize;
    if (selector < 16 && gCalls[remote_][selector]++ < 4)
        printf("axrpuck scodec %s: selector %u in %u out %u stream %d\n", side, selector, inSize, arguments->structureOutputSize,
               in && inSize ? in[0] : -1);
    switch (selector) {
    case kInitSession: {
        if (!in || inSize < 1 || !arguments->structureOutput || arguments->structureOutputSize < kInitOut) return kIOReturnBadArgument;
        stream_ = in[0];
        InitReply reply = {};
        reply.dash0 = reply.status0 = 1 + (uint32_t)stream_;
        reply.dash0Valid = reply.status0Valid = 1;
        reply.flags = 1;
        bzero(arguments->structureOutput, arguments->structureOutputSize);
        memcpy(arguments->structureOutput, &reply, sizeof reply);
        return kIOReturnSuccess;
    }
    case kUpdateSession:
        // Start and Stop are the only updates with nothing past the op; a send-side Start runs the stream in the codec model.
        if (!remote_ && in && inSize >= kUpdateIn && allZero(in, 8, kUpdateIn)) {
            const uint32_t op = *(const uint32_t *)(in + 4);
            if (op <= 1) axrpuck_dashboard_stream(*(const uint32_t *)in, op == 1);
        }
        return kIOReturnSuccess;
    case kDeinitSession:
    default:
        return kIOReturnSuccess;
    }
}

IOReturn AxrpuckSCodecUserClient::clientClose()
{
    if (!remote_ && stream_ >= 0) axrpuck_dashboard_stream((uint32_t)stream_, false);
    terminate();
    return kIOReturnSuccess;
}

// From axrpuck_pst_start (bsd_init), with the compositor's other stand-ins.
extern "C" void axrpuck_scodec_start(void)
{
    uint32_t enabled = 1;
    PE_parse_boot_argn("niobe-scodec", &enabled, sizeof enabled);
    if (!enabled) return;
    AxrpuckSCodecService *services[] = {new SCodecHost, new SCodecRemote};
    const char *names[] = {"scodec-host", "scodec-remote"};
    for (unsigned i = 0; i < 2; i++) {
        AxrpuckSCodecService *service = services[i];
        if (!service || !service->init() || !service->attach(IOService::getPlatform())) {
            printf("axrpuck scodec: %s setup failed\n", names[i]);
            if (service) service->release();
            continue;
        }
        service->setName(names[i]);
        service->setProperty("IOUserClientClass", "SCodecUserClient");
        service->registerService();
    }
    printf("axrpuck scodec: SCodecHost and SCodecRemote registered\n");
}
