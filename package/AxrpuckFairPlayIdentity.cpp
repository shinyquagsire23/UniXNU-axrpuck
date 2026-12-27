// SPDX-License-Identifier: BSD-2-Clause-Patent
// Optional FairPlayIOKit-only identity answers. The N301 product-id remains the board's existing ADT value.
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <libkern/OSAtomic.h>
#include <libkern/OSKextLibPrivate.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/crypto/sha2.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include "AxrpuckFairPlayIdentity.h"

extern "C" boolean_t preemption_enabled(void);

namespace {

OSData *volatile gAnswer[4];

bool enabled() {
    static int cached = -1;
    if (cached < 0) {
        unsigned value = 0;
        if (!PE_parse_boot_argn("fp-identity", &value, sizeof value)) value = 0;
        cached = value ? 1 : 0;
    }
    return cached > 0;
}

bool chipId(uint64_t *chip) {
    DTEntry chosen = nullptr;
    void const *value = nullptr;
    unsigned int size = 0;
    if (SecureDTLookupEntry(nullptr, "/chosen", &chosen) != kSuccess ||
        SecureDTGetProperty(chosen, "unique-chip-id", &value, &size) != kSuccess || !value || size < sizeof *chip) {
        return false;
    }
    memcpy(chip, value, sizeof *chip);
    return *chip != 0;
}

OSData *answer(enum axrpuck_fp_answer kind) {
    if (kind <= AXRPUCK_FP_NONE || kind > AXRPUCK_FP_MLB) return nullptr;
    if (OSData *ready = gAnswer[kind]) return ready;

    uint64_t chip = 0;
    if (!chipId(&chip)) return nullptr;
    const char *label = axrpuck_fp_device_id_label;
    size_t labelBytes = sizeof(axrpuck_fp_device_id_label) - 1;
    if (kind == AXRPUCK_FP_SERIAL) {
        label = axrpuck_fp_serial_label;
        labelBytes = sizeof(axrpuck_fp_serial_label) - 1;
    } else if (kind == AXRPUCK_FP_MLB) {
        label = axrpuck_fp_mlb_label;
        labelBytes = sizeof(axrpuck_fp_mlb_label) - 1;
    }

    uint8_t digest[SHA256_DIGEST_LENGTH];
    SHA256_CTX context;
    SHA256_Init(&context);
    SHA256_Update(&context, label, labelBytes);
    SHA256_Update(&context, &chip, sizeof chip);
    SHA256_Final(digest, &context);

    uint8_t value[AXRPUCK_FP_SERIAL_BYTES];
    size_t length = AXRPUCK_FP_DEVICE_ID_BYTES;
    if (kind == AXRPUCK_FP_SERIAL) {
        axrpuck_fp_serial_from_digest(digest, value);
        length = AXRPUCK_FP_SERIAL_BYTES;
    } else if (kind == AXRPUCK_FP_MLB) {
        axrpuck_fp_mlb_from_digest(digest, value);
        length = AXRPUCK_FP_MLB_BYTES;
    } else {
        axrpuck_fp_device_id_from_digest(digest, value);
    }
    memset(digest, 0, sizeof digest);
    OSData *made = OSData::withBytes(value, length);
    memset(value, 0, sizeof value);
    if (!made) return nullptr;
    if (!OSCompareAndSwapPtr(nullptr, made, (void *volatile *)&gAnswer[kind])) made->release();
    return gAnswer[kind];
}

}  // namespace

extern "C" OSObject *unixnu_dt_property_fallback(const IORegistryEntry *entry, const char *key, const void *caller) {
    if (!entry || !key || !caller || !axrpuck_fp_key_wanted(key) || !enabled()) return nullptr;
    const int isRoot = OSDynamicCast(IOPlatformExpertDevice, entry) != nullptr;
    if ((!strcmp(key, "serial-number") || !strcmp(key, "mlb-serial-number")) && !isRoot) return nullptr;
    if (!preemption_enabled()) return nullptr;

    OSKextLoadedKextSummary summary;
    if (OSKextGetLoadedKextSummaryForAddress(caller, &summary) != KERN_SUCCESS) return nullptr;
    const enum axrpuck_fp_answer kind = axrpuck_fp_answer_for(key, isRoot, summary.name, sizeof summary.name);
    if (kind == AXRPUCK_FP_NONE) return nullptr;
    static volatile uint32_t logged[4];
    if (!__atomic_exchange_n(&logged[kind], 1u, __ATOMIC_RELAXED)) {
        printf("axrpuck fairplay: answering %s to %s\n", key, summary.name);
    }
    return answer(kind);
}
