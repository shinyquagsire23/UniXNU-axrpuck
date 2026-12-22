/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Private stage 1 domains on the apps SMMU (0x15000000) for this board's own DMA masters (AxrpuckSmmu.cpp): the DisplayPort scanout
 * (AxrpuckDp.cpp) and the USB host controller (AxrpuckUsbHost.cpp). */
#ifndef AXRPUCK_SMMU_H
#define AXRPUCK_SMMU_H
#include <stdint.h>
struct AxrpuckSmmuDomain {bool live; unsigned slot, cb; uint16_t asid; uint32_t base;};
/* Gives the stream (sid, mask) a context bank of its own over the caller's 4 KiB-granule tables at ttbr, with t0sz. MAIR attribute 0 is
 * normal write-back, 1 normal non-cacheable. Refuses a stream that is already matched, except when master_reset says that the caller has
 * just reset the only master behind it: then an entry the boot firmware left for exactly this stream is taken over (its context bank is
 * left alone, a new one is used). Nothing global is written, there is no bypass, and the domain stays until the board resets: the
 * caller's tables must too. Thread context. */
bool axrpuck_smmu_attach(const char *name, uint16_t sid, uint16_t mask, uint64_t ttbr, uint32_t t0sz, bool master_reset, AxrpuckSmmuDomain *domain);
struct AxrpuckSmmuFault {uint32_t fsr, fsynr; uint64_t address;};
AxrpuckSmmuFault axrpuck_smmu_fault(const AxrpuckSmmuDomain *domain);
#endif
