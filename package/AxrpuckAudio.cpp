// SPDX-License-Identifier: BSD-2-Clause-Patent
// aud=1: the service visionOS's audio server plug-in (hal/AxrpuckAudio, loaded by audiomxd only while this class is published) opens.
// It touches no audio hardware. It corrects CoreAudio's host clock constant (setHostClock, from UniXNU-sheng's
// package/ShengAudioService.cpp), prints the plug-in's lines on the kernel console, which the USB log carries, and hands it the sound
// ring of the DisplayPort audio driver (AxrpuckDpAudio.cpp) when that runs.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAudioAbi.h"
#include "AxrpuckDpAudio.h"

extern "C" vm_offset_t phystokv(uint64_t pa);
extern "C" uint64_t pmap_find_pa(void *pmap, uint64_t va);
extern "C" void axrpuck_audio_start(void);

namespace {
constexpr uint32_t kMaximumLines = 400;   // of one boot, so a looping client cannot flood the console
uint32_t gLines;

// CoreAudio takes the host clock to be 24 MHz: AudioGetHostClockFrequency and the audio server's I/O clock read one constant. This
// board's timer runs at 19.2 MHz, so uncorrected I/O cycles last 25% too long. The constant is in the dyld shared cache, on a page with
// code, which the caller cannot write; this sets the shared page itself, for every process, until the page is read from disk again. Only
// a 24 MHz value inside the shared region is changed.
IOReturn setHostClock(task_t task, uint64_t address)
{
    constexpr uint64_t kApple = 0x4176e36000000000ULL;   // 24000000.0
    if ((address & 7) || address < 0x180000000ULL || address >= 0x400000000ULL) return kIOReturnBadArgument;
    IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(address, 8, kIODirectionOut, task);
    if (!memory) return kIOReturnNoMemory;
    IOReturn result = memory->prepare();
    if (result != kIOReturnSuccess) {
        memory->release();
        return result;
    }
    uint64_t seen = 0;
    uint64_t pa = 0;
    result = copyin(address, &seen, sizeof seen) ? kIOReturnNotReadable : kIOReturnSuccess;
    if (result == kIOReturnSuccess && !(pa = pmap_find_pa(get_task_pmap(task), address))) result = kIOReturnNoResources;
    if (result == kIOReturnSuccess) {
        mach_timebase_info_data_t timebase;
        clock_timebase_info(&timebase);
        // The timer frequency as a double, built from the integer: no floating point here.
        const uint64_t hz = 1000000000ULL * timebase.denom / timebase.numer;
        const unsigned top = 63 - (unsigned)__builtin_clzll(hz);
        const uint64_t bits = (uint64_t)(1023 + top) << 52 | ((hz << (52 - top)) & ((1ULL << 52) - 1));
        volatile uint64_t *value = reinterpret_cast<volatile uint64_t *>(phystokv(pa));
        if (*value != seen || (seen != kApple && seen != bits)) {
            result = kIOReturnUnsupported;
        } else if (seen != bits) {
            *value = bits;
            __asm__ volatile("dsb sy" ::: "memory");
            printf("axrpuck audio: CoreAudio host clock 24000000 -> %llu Hz\n", hz);
        }
    }
    memory->complete();
    memory->release();
    return result;
}

IOReturn logLine(const void *text, uint32_t length)
{
    if (!text || !length || length > AXRPUCK_AUDIO_LOG_BYTES) return kIOReturnBadArgument;
    const uint32_t line = __atomic_add_fetch(&gLines, 1, __ATOMIC_RELAXED);
    if (line > kMaximumLines) return kIOReturnNoSpace;
    char out[AXRPUCK_AUDIO_LOG_BYTES + 1];
    const char *in = static_cast<const char *>(text);
    uint32_t n = 0;
    for (; n < length && in[n]; n++) out[n] = in[n] >= 0x20 && in[n] < 0x7f ? in[n] : '?';
    out[n] = 0;
    printf("axrpuck audio: %s%s\n", out, line == kMaximumLines ? " (last line shown)" : "");
    return kIOReturnSuccess;
}
}

class AxrpuckAudio : public IOService {
    OSDeclareDefaultStructors(AxrpuckAudio)
};
OSDefineMetaClassAndStructors(AxrpuckAudio, IOService)

class AxrpuckAudioUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AxrpuckAudioUserClient)
    task_t owner_ = nullptr;
public:
    bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties) APPLE_KEXT_OVERRIDE;
    bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
    IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AxrpuckAudioUserClient, IOUserClient)

bool AxrpuckAudioUserClient::initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties)
{
    if (!IOUserClient::initWithTask(task, security, type, properties)) return false;
    owner_ = task;
    return true;
}

bool AxrpuckAudioUserClient::start(IOService *provider)
{
    if (!OSDynamicCast(AxrpuckAudio, provider) || !IOUserClient::start(provider)) return false;
    printf("axrpuck audio: plug-in connected\n");
    return true;
}

IOReturn AxrpuckAudioUserClient::clientClose()
{
    printf("axrpuck audio: plug-in disconnected\n");
    terminate();
    return kIOReturnSuccess;
}

IOReturn AxrpuckAudioUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
    IOBufferMemoryDescriptor *ring = type == AXRPUCK_AUDIO_MEMORY_RING ? axrpuck_dp_audio_ring() :
                                     type == AXRPUCK_AUDIO_MEMORY_MIC ? axrpuck_mic_ring() : nullptr;
    if (!ring || !memory) return kIOReturnUnsupported;
    ring->retain();
    if (options) *options = 0;
    *memory = ring;
    return kIOReturnSuccess;
}

IOReturn AxrpuckAudioUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *,
                                                OSObject *, void *)
{
    if (!arguments) return kIOReturnBadArgument;
    switch (selector) {
    case kAxrpuckAudioSetHostClock:
        if (arguments->scalarInputCount != 1 || arguments->structureInputSize) return kIOReturnBadArgument;
        return setHostClock(owner_, arguments->scalarInput[0]);
    case kAxrpuckAudioLog:
        if (arguments->scalarInputCount) return kIOReturnBadArgument;
        return logLine(arguments->structureInput, arguments->structureInputSize);
    default:
        return kIOReturnUnsupported;
    }
}

// The late probe (AxrpuckDisplayProbe.cpp), before userland.
extern "C" void axrpuck_audio_start(void)
{
    uint32_t enabled = 0;
    if (!PE_parse_boot_argn("aud", &enabled, sizeof enabled) || enabled != 1) return;
    AxrpuckAudio *service = new AxrpuckAudio;
    if (!service || !service->init() || !service->attach(IOService::getPlatform())) {
        printf("axrpuck audio: service setup failed\n");
        OSSafeReleaseNULL(service);
        return;
    }
    // audiomxd's sandbox does not know this user client; the kernel's grant list lets that process open it.
    service->setProperty("NativeSandboxGrantProcess", "audiomxd");
    service->setProperty("IOUserClientClass", "AxrpuckAudioUserClient");
    service->registerService();
    printf("axrpuck audio: service published\n");
}
