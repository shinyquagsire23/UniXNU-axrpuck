// SPDX-License-Identifier: BSD-2-Clause-Patent
// apps=1: lets userspace/apps install apps that the Mac sends over the debug link. Without that boot argument
// none of the three calls does anything, and the kernel accepts no code hashes after its start (niobe-apps-trust.patch).
//
//   kern.axrpuck_apps_file    in {u32 id, u32 count, u64 lba}, out count * 512 bytes of the file the Mac has waiting (id 0: what it is)
//   kern.axrpuck_apps_report  in {u32 id, u32 state} and up to 511 bytes of text for the Mac; from state 3 on up to 32 KiB and 1 sector of a file
//   kern.axrpuck_apps_trust   in up to 512 code hashes of 20 bytes, which may run from now until the next start
//
// Each needs root and the entitlement com.unixnu.puck.apps. The file comes over USB alone (UXBK PACKAGE and REPORT, UxbkProtocol.h);
// nothing here listens on a network.
#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <kern/task.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/sysctl.h>

extern "C" {
IOReturn qcom_usb_block_package(bool report, uint32_t id, uint64_t lba, uint32_t count, void *data);  // QcomUsbBlock.cpp
kern_return_t load_legacy_trust_cache(const uint8_t *module, size_t size);                            // kern_trustcache.c
boolean_t IOTaskHasEntitlement(task_t task, const char *entitlement);
void read_random(void *buffer, u_int bytes);
}

namespace {
constexpr uint32_t kSector = 512, kMostSectors = 256, kPieceSectors = 65, kHash = 20, kEntry = 24, kModuleHeader = 24, kMostHashes = 512;
constexpr uint32_t kMostModules = 256;  // for one start: each stays in memory

int refused()
{
    uint32_t apps = 0;
    if (!PE_parse_boot_argn("apps", &apps, sizeof apps) || apps != 1) return ENOTSUP;
    if (kauth_cred_getuid(kauth_cred_get()) != 0 || !IOTaskHasEntitlement(current_task(), "com.unixnu.puck.apps")) return EPERM;
    return 0;
}

// Never EAGAIN: sysctl takes that as "call me again" and stays in the kernel, at full load, until the answer changes.
int errnoOf(IOReturn r)
{
    return r == kIOReturnSuccess ? 0 : r == kIOReturnBadArgument ? EINVAL : r == kIOReturnNotReady ? ENOTCONN :
           r == kIOReturnNotResponding ? ETIMEDOUT : r == kIOReturnNoMemory ? ENOMEM : EIO;
}
}  // namespace

static int appsFile SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    struct {uint32_t id, count; uint64_t lba;} ask;
    int error = refused();
    if (error) return error;
    if (req->newlen != sizeof ask || !req->oldptr) return EINVAL;
    if ((error = SYSCTL_IN(req, &ask, sizeof ask))) return error;
    if (!ask.count || ask.count > kMostSectors || req->oldlen < size_t(ask.count) * kSector) return EINVAL;
    const size_t bytes = size_t(ask.count) * kSector;
    void *data = IOMallocData(bytes);
    if (!data) return ENOMEM;
    error = errnoOf(qcom_usb_block_package(false, ask.id, ask.lba, ask.count, data));
    if (!error) error = SYSCTL_OUT(req, data, bytes);
    IOFreeData(data, bytes);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_apps_file, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0, appsFile, "S", "");

static int appsReport SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    struct {uint32_t id, state;} head;
    int error = refused();
    if (error) return error;
    if (req->newlen < sizeof head || req->newlen > sizeof head + kPieceSectors * kSector) return EINVAL;
    const size_t length = req->newlen - sizeof head;
    if ((error = SYSCTL_IN(req, &head, sizeof head))) return error;
    if (head.state <= 2 && length >= kSector) return EINVAL;
    const uint32_t sectors = length <= kSector ? 1 : uint32_t((length + kSector - 1) / kSector);
    char *text = static_cast<char *>(IOMallocZeroData(sectors * kSector));
    if (!text) return ENOMEM;
    if (!length || !(error = SYSCTL_IN(req, text, length))) error = errnoOf(qcom_usb_block_package(true, head.id, head.state, sectors, text));
    IOFreeData(text, sectors * kSector);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_apps_report, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED, nullptr, 0, appsReport, "S", "");

// A version-2 trust module: u32 version, 16 bytes of identity, u32 count, then sorted entries of 24 bytes: the hash, its type (2: SHA-256
// cut to 20 bytes), flags, constraint category, 0.
static int appsTrust SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    static uint32_t modules;
    int error = refused();
    if (error) return error;
    if (!req->newlen || req->newlen % kHash || req->newlen / kHash > kMostHashes) return EINVAL;
    const uint32_t given = uint32_t(req->newlen / kHash);
    const size_t room = kModuleHeader + size_t(given) * kEntry;
    uint8_t *module = static_cast<uint8_t *>(IOMallocZeroData(room));
    if (!module) return ENOMEM;
    uint8_t *entries = module + kModuleHeader;
    uint32_t count = 0;
    for (uint32_t i = 0; !error && i < given; i++) {
        uint8_t hash[kHash];
        if ((error = SYSCTL_IN(req, hash, kHash))) break;
        uint32_t at = 0;
        int order = 1;
        while (at < count && (order = memcmp(hash, entries + at * kEntry, kHash)) > 0) at++;
        if (at < count && !order) continue;  // given twice
        memmove(entries + (at + 1) * kEntry, entries + at * kEntry, (count - at) * kEntry);
        bzero(entries + at * kEntry, kEntry);
        memcpy(entries + at * kEntry, hash, kHash);
        entries[at * kEntry + kHash] = 2;
        count++;
    }
    if (!error && __atomic_fetch_add(&modules, 1, __ATOMIC_RELAXED) >= kMostModules) error = ENOSPC;
    if (!error) {
        const uint32_t version = 2;
        memcpy(module, &version, 4);
        read_random(module + 4, 16);
        memcpy(module + 20, &count, 4);
        const kern_return_t r = load_legacy_trust_cache(module, kModuleHeader + size_t(count) * kEntry);  // makes its own copy
        printf("AXRPUCK apps: %u code hashes %s (%d)\n", count, r ? "refused" : "accepted", r);
        if (r) error = EACCES;
    }
    IOFreeData(module, room);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_apps_trust, CTLTYPE_OPAQUE | CTLFLAG_WR | CTLFLAG_LOCKED, nullptr, 0, appsTrust, "S", "");
