// SPDX-License-Identifier: BSD-2-Clause-Patent
// aks=1: the AppleKeyStore service of UniXNU's AppleKeyStoreState component (libAppleKeyStoreState.a), as UniXNU-sheng starts it
// (package/KeyStoreProbe.cpp). The puck has no SEP keystore: without the service MobileKeyBag fails to load the system bag
// ("failed to find AppleKeyStore service") and PreBoard asks for a passcode. The service answers the state queries; aks-sls=<n>
// sets the reported lock state (default 0 unlocked; 3 MobileKeyBag's "no passcode"). Key wrapping is software, keyed by
// /chosen/unique-chip-id: this is not hardware data protection.
#include <IOKit/IOService.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" void native_keyevents_static_init(void) __asm__("__GLOBAL__sub_I_NativeKeyStoreEvents.cpp");
extern "C" IOService *native_keyevents_allocate(void);

extern "C" {
volatile uint32_t axrpuck_aks_stage, axrpuck_aks_opens, axrpuck_aks_calls, axrpuck_aks_refused_opens;
volatile int axrpuck_aks_status = -1;

void native_keyevents_open_refused(void) {axrpuck_aks_refused_opens = axrpuck_aks_refused_opens + 1;}

bool native_aks_state_enabled(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned value = 0;
        cached = PE_parse_boot_argn("aks", &value, sizeof(value)) && value == 1;
    }
    return cached == 1;
}

uint32_t native_aks_lock_state(void) {
    static int cached = -1;
    if (cached < 0) {
        unsigned value = 0;
        if (!PE_parse_boot_argn("aks-sls", &value, sizeof(value)) || value > 7) value = 0;
        cached = (int)value;
    }
    return (uint32_t)cached;
}

// The first selectors the system calls, for the log (the service answers them; nothing here changes an answer).
void native_aks_call(uint32_t selector, int32_t result) {
    const uint32_t n = axrpuck_aks_calls + 1;
    axrpuck_aks_calls = n;
    if (n <= 24) printf("axrpuck keystore: call %u selector %u result %#x\n", n, selector, (unsigned)result);
}
void native_aks_opened(void) {axrpuck_aks_opens = axrpuck_aks_opens + 1;}

// The identity that keys software wrapping: the generated /chosen/unique-chip-id. Zero when absent, which fails wrapping.
size_t native_aks_device_id(uint8_t *out, size_t capacity) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    size_t n = 0;
    if (id && id->getLength() >= 8 && id->getLength() <= capacity) {
        const uint8_t *bytes = static_cast<const uint8_t *>(id->getBytesNoCopy());
        bool nonzero = false;
        for (unsigned i = 0; i < id->getLength(); ++i) {out[i] = bytes[i]; nonzero |= bytes[i] != 0;}
        if (nonzero) n = id->getLength();
    }
    OSSafeReleaseNULL(chosen);
    return n;
}

// Called from the late probe (AxrpuckDisplayProbe.cpp), before userland: registers the component's classes and starts one
// AppleKeyStore on the resource service, unless a class of that name is already loaded.
void axrpuck_keystore_start(void) {
    if (!native_aks_state_enabled() || axrpuck_aks_stage) return;
    axrpuck_aks_stage = 1;
    const OSSymbol *name = OSSymbol::withCString("AppleKeyStore");
    const bool absent = name && !OSMetaClass::getMetaClassWithName(name);
    OSSafeReleaseNULL(name);
    if (!absent) {printf("axrpuck keystore: an AppleKeyStore class is already loaded; not started\n"); return;}
    IOService *provider = IOService::getResourceService();
    void *handle = provider ? OSMetaClass::preModLoad(g_kernel_kmod_info.name) : nullptr;
    if (!handle) {printf("axrpuck keystore: no resource service or module load handle\n"); return;}
    native_keyevents_static_init();
    axrpuck_aks_status = OSMetaClass::postModLoad(handle);
    if (axrpuck_aks_status) {printf("axrpuck keystore: class registration failed %#x\n", (unsigned)axrpuck_aks_status); return;}
    axrpuck_aks_stage = 2;
    IOService *service = native_keyevents_allocate();
    const bool initialized = service && service->init();
    const bool attached = initialized && service->attach(provider);
    const bool started = attached && service->start(provider);
    if (!started) {
        if (attached) service->detach(provider);
        OSSafeReleaseNULL(service);
        axrpuck_aks_status = kIOReturnError;
        printf("axrpuck keystore: AppleKeyStore did not start (init %d attach %d)\n", initialized, attached);
        return;
    }
    axrpuck_aks_status = kIOReturnSuccess;
    axrpuck_aks_stage = 3;
    printf("axrpuck keystore: AppleKeyStore started, lock state %u\n", native_aks_lock_state());
}
}
