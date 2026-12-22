// SPDX-License-Identifier: BSD-2-Clause-Patent
// Starts UniXNU's software AES-CBC provider (drivers/SoftwareAES, NativeAES), after UniXNU-sheng's package/SoftwareAesProbe.cpp. The puck
// has no Apple AES engine, and AppleImage4 needs an IOAESAccelerator service to entangle its nonces (key 0x8a4); without one it fails with
// "crypto accelerator not yet available", which visionOS retries about 800 times a second once it is online and downloads assets.
// Keys are software keys derived from the generated /chosen/unique-chip-id: this is not hardware protection.
// aes=0 leaves it out.
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <pexpert/pexpert.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern "C" void native_aes_static_init(void) __asm__("__GLOBAL__sub_I_NativeAES.cpp");
extern "C" volatile uint32_t native_aes_kat_status, native_aes_nonce_key_uses, native_aes_completed, native_aes_unsupported_key,
    native_aes_last_unsupported_selector;
extern "C" void axrpuck_aes_start(void);

namespace {

// AppleImage4 panics when the accelerator refuses its key, and the driver refuses it without a chip id: then there is no service.
bool haveChipId() {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t chip = 0;
    if (id && id->getLength() >= sizeof chip) memcpy(&chip, id->getBytesNoCopy(), sizeof chip);
    OSSafeReleaseNULL(chosen);
    return chip != 0;
}

const char *startService() {
    if (!haveChipId()) return "no unique-chip-id";
    // The family has no personality here; loading it makes the parent class before NativeAES registers.
    const kern_return_t loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOCryptoAcceleratorFamily");
    if (loaded != kOSReturnSuccess && loaded != kOSKextReturnStartStopError) return "family not loaded";
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return "preModLoad";
    native_aes_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) return "postModLoad";
    OSObject *object = OSMetaClass::allocClassWithName("NativeAES");
    IOService *aes = OSDynamicCast(IOService, object);
    IOService *parent = IOService::getResourceService();
    if (!aes || !aes->init()) {OSSafeReleaseNULL(object); return "no object";}
    const char *problem = nullptr;
    if (!aes->attach(parent)) problem = "attach";
    else if (!aes->start(parent)) {aes->detach(parent); problem = "start or known-answer test";}   // registers itself when the test passes
    aes->release();
    return problem;
}

void worker(void *, wait_result_t) {
    const char *problem = startService();
    printf("axrpuck aes: %s%s\n", problem ? "not started: " : "IOAESAccelerator registered, known-answer tests passed", problem ? problem : "");
    if (problem) thread_terminate(current_thread());
    for (uint32_t last = 0, refused = 0;;) {    // what it was used for, when that changes
        const uint32_t nonces = native_aes_nonce_key_uses, unsupported = native_aes_unsupported_key;
        // 1: the driver's own self-test asks for a refused key once
        if ((nonces != last && (last == 0 || nonces - last >= 1000)) || (unsupported != refused && unsupported > 1))
            printf("axrpuck aes: %u requests, %u nonces, %u refused (last selector %#x)\n", native_aes_completed, nonces, unsupported,
                native_aes_last_unsupported_selector), last = nonces, refused = unsupported;
        IOSleep(5000);
    }
}

}  // namespace

extern "C" void axrpuck_aes_start(void) {
    unsigned on = 1;
    if (PE_parse_boot_argn("aes", &on, sizeof on) && !on) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
