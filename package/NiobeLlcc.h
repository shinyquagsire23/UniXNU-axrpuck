// SPDX-License-Identifier: BSD-2-Clause-Patent
// The last level (system) cache controller of niobe: registers and the vendor's slices, without I/O, so scripts/check-llcc-host.py
// tests this file as the kernel builds it (AxrpuckLlcc.cpp).
//
// Sources: the puck's live device tree, cache-controller@25004000: compatible "qcom,niobe-llcc", "qcom,llcc-v50"; llcc_base
//   0x25000000, llcc_broadcast_base 0x25800000 (0x200000); cap-based-alloc-and-pwr-collapse.
//   The puck's own llcc-qcom.ko (vendor_boot): niobe_data, and what qcom_llcc_cfg_program and llcc_update_act_ctrl write for v50 (four
//   banks; the attributes are ATTR1 with the capacity from bit 16, ATTR0 the reserved ways, ATTR2 the bonus ways).
#ifndef NIOBE_LLCC_H
#define NIOBE_LLCC_H
#include <stdint.h>

namespace niobe_llcc {

constexpr uint64_t kBroadcast = 0x25800000;
constexpr uint32_t kWindow = 0x200000, kBanks = 4;

constexpr uint32_t actCtrl(unsigned s) {return s * 0x1000;}
constexpr uint32_t status(unsigned s) {return s * 0x1000 + 4;}
constexpr uint32_t actClear(unsigned s) {return s * 0x1000 + 8;}
constexpr uint32_t attr0(unsigned s) {return 0x21000 + 8 * s;}
constexpr uint32_t attr1(unsigned s) {return 0x21004 + 8 * s;}
constexpr uint32_t attr2(unsigned s) {return 0x21100 + 4 * s;}
// One bit for each slice.
constexpr uint32_t kDisCapAlloc = 0x21f00, kWriteScidEn = 0x21f20, kWriteCacheableEn = 0x21f2c;
// stale_en, stale_cap_en, mru_uncap_en, mru_rollover, alloc_oneway_en, ovcap_en, ovcap_prio, vict_prio
constexpr uint32_t kAlgo[8] = {0x21f0c, 0x21f10, 0x21f14, 0x21f18, 0x21f1c, 0x21f24, 0x21f28, 0x21f30};
constexpr unsigned kAllocOneway = 4;

constexpr uint32_t kActTrigger = 1u << 0, kOpcodeActivate = 1u << 1, kOpcodeDeactivate = 2u << 1, kStatusActive = 1u << 0, kStatusInactive = 1u << 1,
                   kStatusComplete = 1u << 4, kClear = 1u << 0;

struct Slice {const char *name; uint8_t id, priority; bool fixedSize, onAtStart, writeScid, writeCacheable, oneway; uint32_t maxKiB;
              bool gpu = false;   // gen8_start activates these
};
// niobe_data: every slice has all bonus ways, no reserved ones, mode 0 and none of the other flags.
constexpr Slice kSlices[] = {
    {"cpu", 1, 1, false, true, true, false, false, 4096},   {"video", 2, 3, true, false, false, false, false, 512},
    {"audio", 6, 1, true, false, false, false, false, 1024}, {"gpu-walks", 11, 1, true, false, false, false, false, 1024, true},
    {"gpu", 9, 1, false, false, true, true, false, 5120, true},    {"smmu-walks", 18, 1, true, true, false, false, false, 768},
    {"modem", 20, 3, true, false, false, false, false, 128}, {"write-cache", 31, 1, true, true, false, false, false, 512},
    {"use-40", 30, 3, true, true, false, false, true, 128},  {"use-64", 28, 3, true, false, false, false, false, 256},
    {"use-69", 8, 3, true, false, false, false, false, 1310},
};
constexpr uint32_t kBonusWays = 0xffffffff;

constexpr uint32_t attr1Value(const Slice &s) {
    return (s.maxKiB * 1024 / kBanks / 64) << 16 | uint32_t(s.priority) << 4 | uint32_t(s.fixedSize) << 3;
}
constexpr uint32_t withBit(uint32_t value, unsigned bit, bool on) {return on ? value | 1u << bit : value & ~(1u << bit);}

}  // namespace niobe_llcc
#endif
