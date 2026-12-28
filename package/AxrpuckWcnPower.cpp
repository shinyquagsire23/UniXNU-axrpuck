// SPDX-License-Identifier: BSD-2-Clause-Patent
// What the two radios of the puck's WCN7850 share: the chip's rails, the register windows, and memory for their bus masters.
//
// Sources: the live DT (cnss-kiwi, bt_kiwi and their regulators), gcc-niobe.c, pinctrl-niobe.c. The rail votes are apps' own active
// RPMh votes, the way Android's cnss2 and btpower make them; RPMh adds them to everybody else's and drops them at a reset. They are
// behind wcn-allow=1 until reviewed (WIFI_BLUETOOTH.md).
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckWireless.h"

extern "C" void _disable_preemption(void);
extern "C" void _enable_preemption(void);

AxrpuckWindow gAxrpuckGcc, gAxrpuckPins;

bool AxrpuckWindow::map(uint64_t base, uint64_t size) {
    if (va) return true;
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    IOMemoryMap *mapping = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    if (mapping) va = reinterpret_cast<volatile uint8_t *>(mapping->getVirtualAddress());
    return va != nullptr;
}
bool AxrpuckWindow::wait(uint32_t offset, uint32_t mask, uint32_t value, unsigned ms) const {
    for (unsigned i = 0; i < ms * 10; ++i) {
        if ((rd(offset) & mask) == value) return true;
        IODelay(100);
    }
    return (rd(offset) & mask) == value;
}

void axrpuck_wcn_settle(void) {
    unsigned seconds = 5;
    PE_parse_boot_argn("wcn-wait", &seconds, sizeof seconds);
    IOSleep((seconds < 600 ? seconds : 600) * 1000);
}

unsigned axrpuck_wcn_allow(void) {
    unsigned allow = 0;
    PE_parse_boot_argn("wcn-allow", &allow, sizeof allow);
    return allow;
}

bool axrpuck_wireless_windows(void) {
    return gAxrpuckGcc.map(0x100000, 0x80000) && gAxrpuckPins.map(0xf100000, 127 * 0x1000);
}

bool axrpuck_gcc_vote(uint32_t offset, uint32_t bits, bool on) {
    for (unsigned tries = 0; tries < 10; ++tries) {
        _disable_preemption();
        gAxrpuckGcc.update(offset, on ? 0 : bits, on ? bits : 0);
        _enable_preemption();
        IODelay(5);
        if ((gAxrpuckGcc.rd(offset) & bits) == (on ? bits : 0)) return true;   // else another driver wrote an older copy over it
    }
    printf("axrpuck wcn: clock vote %#x bits %#x does not stay\n", offset, bits);
    return false;
}

void axrpuck_pin(unsigned pin, uint32_t cfg, int level) {
    const uint32_t at = pin * 0x1000;
    if (level >= 0) gAxrpuckPins.wr(at + 4, level ? 2u : 0u);   // the latch before the direction
    gAxrpuckPins.update(at, AXRPUCK_PIN_CFG_MASK, cfg);
}
bool axrpuck_pin_level(unsigned pin) {return gAxrpuckPins.rd(pin * 0x1000 + 4) & 1u;}

int axrpuck_wcn_rails(void) {
    static uint32_t busy;
    static int result = -1;
    while (__atomic_exchange_n(&busy, 1u, __ATOMIC_ACQUIRE)) IOSleep(1);   // both radios may ask at once
    if (result == -1) {
        const bool allowed = axrpuck_wcn_allow() & AXRPUCK_WCN_ALLOW_RAILS;
        result = allowed ? 0 : EPERM;
        for (const axrpuck_wcn_rail &r : kAxrpuckWcnRails) {
            if (!allowed) {
                printf("axrpuck wcn: would vote %s (%s) %u mV%s on; needs wcn-allow=1\n", r.cmd_db, r.use, r.mv, r.mode ? " HPM" : "");
                continue;
            }
            const int rc = axrpuck_rpmh_rail(r.cmd_db, r.mv, r.mode);
            if (rc) {result = EIO; break;}
        }
        if (!result) IOSleep(5);
    }
    __atomic_store_n(&busy, 0u, __ATOMIC_RELEASE);
    return result;
}

bool axrpuck_dma_create(const char *name, uint16_t stream, uint32_t base, uint32_t bytes, AxrpuckDma *dma, bool stopped) {
    if (dma->domain.live) return true;
    if (!axrpuck_dma_window_ok(base, bytes)) return false;
    const size_t tableBytes = axrpuck_dma_table_bytes(bytes);
    const IOOptionBits inOut = static_cast<IOOptionBits>(kIODirectionInOut);
    if (!dma->memory) dma->memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, inOut, bytes, 0x000000fffffff000ull);
    if (!dma->tables) dma->tables = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        inOut | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous), tableBytes, 0x0000fffffffff000ull);
    if (!dma->memory || !dma->tables || dma->memory->prepare() != kIOReturnSuccess || dma->tables->prepare() != kIOReturnSuccess) {
        printf("axrpuck wcn: %s: no memory for %u MiB\n", name, bytes >> 20);
        return false;
    }
    dma->va = static_cast<uint8_t *>(dma->memory->getBytesNoCopy());
    axrpuck_dma_window w = {static_cast<uint64_t *>(dma->tables->getBytesNoCopy()), 0, base, bytes};
    IOByteCount segment = 0;
    w.tables_pa = dma->tables->getPhysicalSegment(0, &segment, kIOMemoryMapperNone);
    if (!dma->va || !w.tables || !w.tables_pa || segment < tableBytes) return false;
    memset(w.tables, 0, tableBytes);
    bzero(dma->va, bytes);
    bool good = axrpuck_dma_init(&w);
    for (uint32_t at = 0; good && at < bytes; at += 4096) good = axrpuck_dma_map(&w, at, dma->memory->getPhysicalSegment(at, &segment, kIOMemoryMapperNone));
    if (!good) {
        printf("axrpuck wcn: %s: DMA tables not built\n", name);
        return false;
    }
    for (uintptr_t a = reinterpret_cast<uintptr_t>(w.tables); a < reinterpret_cast<uintptr_t>(w.tables) + tableBytes; a += 64)
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
    dma->base = base;
    dma->bytes = bytes;
    return axrpuck_smmu_attach(name, stream, 0, w.tables_pa, AXRPUCK_DMA_T0SZ, stopped, &dma->domain);
}

int axrpuck_wireless_chip_id(const char *radio, uint8_t address[6]) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    const bool good = id && axrpuck_radio_address(static_cast<const uint8_t *>(id->getBytesNoCopy()), id->getLength(), radio, address);
    if (chosen) chosen->release();
    return good ? 0 : ENOENT;
}

// Called from axrpuck_adsp_start: the rail and bandwidth votes go through the DSP thread's command database and DRV-2 windows.
extern "C" void axrpuck_wireless_start(void) {
    axrpuck_wifi_start();
    axrpuck_bluetooth_start();
}
