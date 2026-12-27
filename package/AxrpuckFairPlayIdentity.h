// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef AXRPUCK_FAIRPLAY_IDENTITY_H
#define AXRPUCK_FAIRPLAY_IDENTITY_H
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum {
    AXRPUCK_FP_SERIAL_BYTES = 32,
    AXRPUCK_FP_SERIAL_CHARS = 10,
    AXRPUCK_FP_MLB_BYTES = 32,
    AXRPUCK_FP_MLB_CHARS = 17,
    AXRPUCK_FP_DEVICE_ID_BYTES = 16,
};

enum axrpuck_fp_answer {
    AXRPUCK_FP_NONE = 0,
    AXRPUCK_FP_SERIAL = 1,
    AXRPUCK_FP_DEVICE_ID = 2,
    AXRPUCK_FP_MLB = 3,
};

static const char axrpuck_fp_bundle[] = "com.apple.driver.FairPlayIOKit";
static const char axrpuck_fp_serial_label[] = "UniXNU FairPlay serial-number";
static const char axrpuck_fp_mlb_label[] = "UniXNU FairPlay mlb-serial-number";
static const char axrpuck_fp_device_id_label[] = "UniXNU FairPlay unique-device-id";
static const char axrpuck_fp_serial_alphabet[] = "0123456789ABCDEFGHJKLMNPQRSTUVWXYZ";

static inline int axrpuck_fp_key_wanted(const char *key) {
    return key && (!strcmp(key, "serial-number") || !strcmp(key, "mlb-serial-number") ||
                   !strcmp(key, "unique-device-id"));
}

static inline enum axrpuck_fp_answer axrpuck_fp_answer_for(const char *key, int entry_is_root,
                                                            const char *bundle, size_t capacity) {
    if (!key || !bundle) return AXRPUCK_FP_NONE;
    const size_t wanted = sizeof(axrpuck_fp_bundle) - 1;
    size_t length = 0;
    while (length < capacity && bundle[length]) ++length;
    if (length != wanted || length == capacity || memcmp(bundle, axrpuck_fp_bundle, wanted) != 0) {
        return AXRPUCK_FP_NONE;
    }
    if (!strcmp(key, "serial-number")) return entry_is_root ? AXRPUCK_FP_SERIAL : AXRPUCK_FP_NONE;
    if (!strcmp(key, "mlb-serial-number")) return entry_is_root ? AXRPUCK_FP_MLB : AXRPUCK_FP_NONE;
    if (!strcmp(key, "unique-device-id")) return AXRPUCK_FP_DEVICE_ID;
    return AXRPUCK_FP_NONE;
}

static inline void axrpuck_fp_serial_from_digest(const uint8_t digest[32], uint8_t out[AXRPUCK_FP_SERIAL_BYTES]) {
    memset(out, 0, AXRPUCK_FP_SERIAL_BYTES);
    for (unsigned i = 0; i < AXRPUCK_FP_SERIAL_CHARS; ++i) {
        out[i] = (uint8_t)axrpuck_fp_serial_alphabet[digest[i] % (sizeof(axrpuck_fp_serial_alphabet) - 1)];
    }
}

static inline void axrpuck_fp_mlb_from_digest(const uint8_t digest[32], uint8_t out[AXRPUCK_FP_MLB_BYTES]) {
    memset(out, 0, AXRPUCK_FP_MLB_BYTES);
    for (unsigned i = 0; i < AXRPUCK_FP_MLB_CHARS; ++i) {
        out[i] = (uint8_t)axrpuck_fp_serial_alphabet[digest[i] % (sizeof(axrpuck_fp_serial_alphabet) - 1)];
    }
}

static inline void axrpuck_fp_device_id_from_digest(const uint8_t digest[32], uint8_t out[AXRPUCK_FP_DEVICE_ID_BYTES]) {
    memcpy(out, digest, AXRPUCK_FP_DEVICE_ID_BYTES);
}

#endif
