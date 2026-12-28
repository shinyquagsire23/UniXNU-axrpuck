/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared by the Wi-Fi (AxrpuckPcie.cpp, AxrpuckWifi.cpp) and Bluetooth (AxrpuckBluetooth.cpp) halves of the puck's WCN7850; the chip's
 * common power is AxrpuckWcnPower.cpp. Everything here runs in thread context and only with the boot arguments wifi or bt. */
#ifndef AXRPUCK_WIRELESS_H
#define AXRPUCK_WIRELESS_H
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include "AxrpuckSmmu.h"
#include "AxrpuckWcn.h"

/* wcn-allow, for the two steps that ask the power system for something (WIFI_BLUETOOTH.md, "For review"): without its bit a step prints
 * what it would do and stops. */
enum {AXRPUCK_WCN_ALLOW_RAILS = 1, AXRPUCK_WCN_ALLOW_CESTA = 2};
void axrpuck_wcn_settle(void);   // the radio threads start with it: the log over USB begins late, and the last line names a hang (wcn-wait=SECONDS, 40)
unsigned axrpuck_wcn_allow(void);

struct AxrpuckWindow {
    volatile uint8_t *va;
    bool map(uint64_t base, uint64_t size);   /* device memory; stays mapped */
    uint32_t rd(uint32_t offset) const {return *reinterpret_cast<volatile uint32_t *>(va + offset);}
    void wr(uint32_t offset, uint32_t value) const {
        *reinterpret_cast<volatile uint32_t *>(va + offset) = value;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    void update(uint32_t offset, uint32_t clear, uint32_t set) const {wr(offset, (rd(offset) & ~clear) | set);}
    bool wait(uint32_t offset, uint32_t mask, uint32_t value, unsigned ms) const;
};
extern AxrpuckWindow gAxrpuckGcc;    /* 0x100000 + 0x80000 */
extern AxrpuckWindow gAxrpuckPins;   /* TLMM pin registers 0xf100000, 127 pins */
bool axrpuck_wireless_windows(void);
/* The APCS votes at 0x52000..0x52018 are shared with other drivers of this board: set or cleared with preemption off, and read back. */
bool axrpuck_gcc_vote(uint32_t offset, uint32_t bits, bool on);
void axrpuck_pin(unsigned pin, uint32_t cfg, int level);   /* level -1: leave the output latch alone */
bool axrpuck_pin_level(unsigned pin);
/* The six rails, once; 0 or an errno. Never taken back: other parts of the board run from the same ones. */
int axrpuck_wcn_rails(void);

/* Kernel memory a bus master reaches through a private domain at bus addresses from `base`, and nothing else. Write-back: both masters
 * are dma-coherent in the DT. */
struct AxrpuckDma {
    IOBufferMemoryDescriptor *memory, *tables;
    uint8_t *va;
    uint32_t base, bytes;
    AxrpuckSmmuDomain domain;
};
/* stopped: the caller has stopped the only master behind the stream, so the entry the boot firmware left for it is taken over (AxrpuckSmmu.h, master_reset). */
bool axrpuck_dma_create(const char *name, uint16_t stream, uint32_t base, uint32_t bytes, AxrpuckDma *dma, bool stopped = false);
int axrpuck_wireless_chip_id(const char *radio, uint8_t address[6]);   /* a stable address for a radio; 0 or an errno */

/* AxrpuckPcie.cpp: the root port's link. up() runs once and returns 0 or the negative number of the step that failed. */
struct AxrpuckPcieLink {
    volatile uint32_t *cfg;   /* the endpoint's configuration space */
    volatile uint32_t *bar;   /* its first memory window, after axrpuck_pcie_bar */
    uint32_t id, bar_bytes, pcie_cap, msi_cap;
    AxrpuckDma dma;
};
void axrpuck_pcie_survey(void);
int axrpuck_pcie_up(AxrpuckPcieLink *link);
int axrpuck_pcie_bar(AxrpuckPcieLink *link);
void axrpuck_pcie_report(const char *when);

extern "C" {
int axrpuck_fw_load(const char *path, uint8_t **bytes, uint64_t *size);   /* AxrpuckAdspFirmware.c */
void axrpuck_fw_free(uint8_t *bytes, uint64_t size);
}
void axrpuck_wifi_start(void);
void axrpuck_bluetooth_start(void);
#endif
