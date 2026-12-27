// SPDX-License-Identifier: BSD-2-Clause-Patent
// AppleKeyStoreState service and board callbacks. Key wrapping and the optional keybag are software, not SEP protection.
#include <IOKit/IOService.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <sys/param.h>
#if defined(KERNEL) && !defined(NATIVE_AKS_HOST_TEST) && __has_include("NativeKeyStoreIdentityFile.h")
#include "NativeKeyStoreIdentityFile.h"
#define AXRPUCK_HAVE_AKS_IDENTITY_FILE 1
#endif
#if defined(KERNEL) && !defined(NATIVE_AKS_HOST_TEST) && __has_include("NativeKeyStoreKeybagFile.h")
#include "NativeKeyStoreKeybagFile.h"
#define AXRPUCK_HAVE_AKS_KEYBAG_FILE 1
#endif

extern kmod_info_t g_kernel_kmod_info;
extern "C" void native_keyevents_static_init(void) __asm__("__GLOBAL__sub_I_NativeKeyStoreEvents.cpp");
extern "C" IOService *native_keyevents_allocate(void);
extern "C" int32_t native_aks_keybag_load_slots(const uint8_t *slot0, const uint8_t *slot1) __attribute__((weak_import));
extern "C" volatile dev_t axrpuck_bridge_data_device __attribute__((weak_import));
extern "C" volatile int axrpuck_bridge_data_stage __attribute__((weak_import));
extern "C" volatile int axrpuck_bridge_data_status __attribute__((weak_import));

extern "C" {
volatile uint32_t axrpuck_aks_stage, axrpuck_aks_opens, axrpuck_aks_calls, axrpuck_aks_refused_opens;
volatile int axrpuck_aks_status = -1;

void native_keyevents_open_refused(void) {
    __atomic_add_fetch(&axrpuck_aks_refused_opens, 1u, __ATOMIC_RELAXED);
}

static int bootMode(const char *name, int defaultMode) {
    unsigned value = 0;
    return PE_parse_boot_argn(name, &value, sizeof(value)) ? (value != 0) : defaultMode;
}

bool native_aks_state_enabled(void) {
    static int cached = -1;
    if (cached < 0) cached = bootMode("aks", 0);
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

int native_aks_per_user_not_found(void) {
    static int cached = -2;
    if (cached == -2) cached = bootMode("aks-user-notfound", 0);
    return cached;
}

int native_aks_soft_screen_lock(void) {
    static int cached = -2;
    if (cached == -2) cached = bootMode("aks-screen-lock", 0);
    return cached;
}

int native_aks_ref_key_enabled(void) {
    static int cached = -2;
    if (cached == -2) cached = bootMode("aks-refkey", 1);
    return cached;
}

int native_aks_keybag_enabled(void) {
    static int cached = -2;
    if (cached == -2) cached = bootMode("aks-keybag", 0);
    return cached;
}

int native_aks_passcode_reset(void) {
    static int cached = -2;
    if (cached == -2) cached = bootMode("passcode-reset", 0);
    return cached;
}

static bool dataReady(void) {
    return &axrpuck_bridge_data_device && &axrpuck_bridge_data_stage && &axrpuck_bridge_data_status &&
           axrpuck_bridge_data_stage >= 4 && axrpuck_bridge_data_status == 0 && axrpuck_bridge_data_device != NODEV;
}

static dev_t dataDevice(void) {
    return dataReady() ? axrpuck_bridge_data_device : NODEV;
}

void native_aks_call(uint32_t selector, int32_t result) {
    static volatile uint32_t seen[6];
    const uint32_t n = __atomic_add_fetch(&axrpuck_aks_calls, 1u, __ATOMIC_RELAXED);
    uint32_t seenBefore = 0;
    if (selector < 192) {
        const uint32_t mask = 1u << (selector & 31);
        seenBefore = __atomic_fetch_or(&seen[selector >> 5], mask, __ATOMIC_RELAXED) & mask;
    }
    if (n <= 24 || (!seenBefore && (selector == 42 || selector == 43 || selector == 84 || selector == 94 || selector == 107))) {
        printf("axrpuck keystore: call %u selector %u result %#x\n", n, selector, (unsigned)result);
    }
}

void native_aks_call_detail(uint32_t selector, uint32_t scalar_in_count, uint64_t scalar_in0, int32_t result) {
    (void)scalar_in_count;
    (void)scalar_in0;
    native_aks_call(selector, result);
}

#ifdef AXRPUCK_HAVE_AKS_KEYBAG_FILE
static IOLock *volatile gKeybagLock = nullptr;

static IOLock *keybagLockGet(void) {
    IOLock *lock = __atomic_load_n(&gKeybagLock, __ATOMIC_ACQUIRE);
    if (!lock) {
        IOLock *created = IOLockAlloc();
        if (!created) return nullptr;
        IOLock *expected = nullptr;
        if (__atomic_compare_exchange_n(&gKeybagLock, &expected, created, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            lock = created;
        } else {
            IOLockFree(created);
            lock = expected;
        }
    }
    return lock;
}

void native_aks_keybag_lock(void) {
    if (IOLock *lock = keybagLockGet()) IOLockLock(lock);
}

void native_aks_keybag_unlock(void) {
    if (IOLock *lock = __atomic_load_n(&gKeybagLock, __ATOMIC_ACQUIRE)) IOLockUnlock(lock);
}

extern "C" int axrpuck_xnu_copyin(uint64_t uaddr, void *kaddr, size_t len) __asm__("_copyin") __attribute__((weak_import));
int native_aks_keybag_copyin(uint64_t uaddr, void *dst, size_t len) {
    if (len == 0) return 0;
    if (!dst || !uaddr || !&axrpuck_xnu_copyin) return EFAULT;
    return axrpuck_xnu_copyin(uaddr, dst, len);
}

uint64_t native_aks_keybag_now_seconds(void) {
    clock_sec_t seconds = 0;
    clock_nsec_t nanoseconds = 0;
    clock_get_system_nanotime(&seconds, &nanoseconds);
    return static_cast<uint64_t>(seconds);
}

void *native_aks_keybag_alloc_scratch(size_t bytes) {
    if (!bytes || bytes > (32u * 1024u * 1024u)) return nullptr;
    return IOMallocData(bytes);
}

void native_aks_keybag_free_scratch(void *ptr, size_t bytes) {
    if (!ptr) return;
    if (bytes) {
        volatile uint8_t *bytesPtr = static_cast<volatile uint8_t *>(ptr);
        for (size_t i = 0; i < bytes; ++i) bytesPtr[i] = 0;
    }
    IOFreeData(ptr, bytes);
}

bool native_aks_keybag_write_slot(uint32_t slotIndex, const uint8_t slotData[4096]) {
    if (!dataReady() || !slotData || slotIndex > 1u) return false;
    return unixnu::aks_keybag_file::writeSlot(dataDevice(), slotIndex, slotData) == 0;
}

static void keybagTryLoad(void) {
    static volatile uint32_t loaded = 0;
    if (__atomic_load_n(&loaded, __ATOMIC_ACQUIRE) != 0) return;
    if (native_aks_keybag_enabled() <= 0 || !&native_aks_keybag_load_slots || !dataReady()) return;
    uint32_t expected = 0;
    if (!__atomic_compare_exchange_n(&loaded, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;

    constexpr size_t dualBytes = unixnu::aks_keybag::kDualSlotBytes;
    uint8_t *buffer = static_cast<uint8_t *>(IOMallocData(dualBytes));
    if (!buffer) {
        __atomic_store_n(&loaded, 0u, __ATOMIC_RELEASE);
        return;
    }
    memset(buffer, 0, dualBytes);
    int error = unixnu::aks_keybag_file::loadDualSlots(dataDevice(), buffer);
    if (error == 0 || error == ENOENT) {
        int32_t result = native_aks_keybag_load_slots(buffer, buffer + unixnu::aks_keybag::kSlotSize);
        if (result != 0) {
            __atomic_store_n(&loaded, 2u, __ATOMIC_RELEASE);
            printf("axrpuck keystore: keybag load rejected %d\n", result);
        }
    } else {
        __atomic_store_n(&loaded, 2u, __ATOMIC_RELEASE);
        printf("axrpuck keystore: keybag file refused %d\n", error);
    }
    native_aks_keybag_free_scratch(buffer, dualBytes);
}
#endif

void native_aks_opened(void) {
    __atomic_add_fetch(&axrpuck_aks_opens, 1u, __ATOMIC_RELAXED);
#ifdef AXRPUCK_HAVE_AKS_KEYBAG_FILE
    keybagTryLoad();
#endif
}

size_t native_aks_device_id(uint8_t *out, size_t capacity) {
#ifdef AXRPUCK_HAVE_AKS_IDENTITY_FILE
    static uint8_t cachedFileId[unixnu::aks_identity::kIdentityBytes];
    static volatile uint32_t cachedFileValid = 0;
    unsigned fileMode = 0;
    if (capacity >= unixnu::aks_identity::kIdentityBytes &&
        PE_parse_boot_argn("aks-data-identity", &fileMode, sizeof(fileMode)) && fileMode >= 1u) {
        if (!__atomic_load_n(&cachedFileValid, __ATOMIC_ACQUIRE) && dataReady()) {
            uint8_t loaded[unixnu::aks_identity::kIdentityBytes] = {};
            if (unixnu::aks_identity::loadOrCreateDataIdentity(dataDevice(), loaded, fileMode >= 2u) == 0) {
                memcpy(cachedFileId, loaded, sizeof(cachedFileId));
                __atomic_store_n(&cachedFileValid, 1u, __ATOMIC_RELEASE);
            }
        }
        if (__atomic_load_n(&cachedFileValid, __ATOMIC_ACQUIRE)) {
            memcpy(out, cachedFileId, sizeof(cachedFileId));
            return sizeof(cachedFileId);
        }
    }
#endif
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    size_t length = 0;
    if (id && id->getLength() >= 8 && id->getLength() <= capacity) {
        const uint8_t *bytes = static_cast<const uint8_t *>(id->getBytesNoCopy());
        bool nonzero = false;
        for (unsigned i = 0; i < id->getLength(); ++i) {
            out[i] = bytes[i];
            nonzero |= bytes[i] != 0;
        }
        if (nonzero) length = id->getLength();
    }
    OSSafeReleaseNULL(chosen);
    return length;
}

void axrpuck_keystore_start(void) {
    if (!native_aks_state_enabled() || axrpuck_aks_stage) return;
    axrpuck_aks_stage = 1;
#ifdef AXRPUCK_HAVE_AKS_KEYBAG_FILE
    if (native_aks_keybag_enabled() > 0 && !keybagLockGet()) {
        axrpuck_aks_status = kIOReturnNoMemory;
        printf("axrpuck keystore: cannot allocate the keybag lock\n");
        return;
    }
#endif
    const OSSymbol *name = OSSymbol::withCString("AppleKeyStore");
    const bool absent = name && !OSMetaClass::getMetaClassWithName(name);
    OSSafeReleaseNULL(name);
    if (!absent) {
        printf("axrpuck keystore: an AppleKeyStore class is already loaded; not started\n");
        return;
    }
    IOService *provider = IOService::getResourceService();
    void *handle = provider ? OSMetaClass::preModLoad(g_kernel_kmod_info.name) : nullptr;
    if (!handle) {
        printf("axrpuck keystore: no resource service or module load handle\n");
        return;
    }
    native_keyevents_static_init();
    axrpuck_aks_status = OSMetaClass::postModLoad(handle);
    if (axrpuck_aks_status) {
        printf("axrpuck keystore: class registration failed %#x\n", (unsigned)axrpuck_aks_status);
        return;
    }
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
    printf("axrpuck keystore: AppleKeyStore started, lock state %u, refkey %d, keybag %d, Data stage %d\n",
           native_aks_lock_state(), native_aks_ref_key_enabled(), native_aks_keybag_enabled(),
           &axrpuck_bridge_data_stage ? axrpuck_bridge_data_stage : -1);
}
}
