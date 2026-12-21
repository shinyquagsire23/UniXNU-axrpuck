// SPDX-License-Identifier: BSD-2-Clause-Patent
// The board's I2C bus qupv3_se10_i2c (GENI QUP wrapper 2 SE6, 0x898000; niobe DT i2c@898000): the DisplayPort redriver
// NB7VPQ904M at 0x1c (AxrpuckDp.cpp) and the fan controller MAX31760 at 0x50 (AxrpuckThermal.cpp). FIFO mode, polled
// (upstream i2c-qcom-geni.c / qcom-geni-se.h; reference only). One transfer at a time: a spinning flag with a sleep, thread
// context only.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"

namespace {

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(const Window &w, uint32_t offset) {return *reinterpret_cast<volatile uint32_t *>(w.va + offset);}
void wr(const Window &w, uint32_t offset, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(w.va + offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}

constexpr uint64_t kSe6 = 0x898000;
// The SE's pins, TLMM GPIO 27 and 28 (TLMM 0xf000000 + REG_BASE 0x100000, 0x1000 each; pinctrl-niobe.c).
constexpr uint64_t kTlmmPin27 = 0xf100000 + 27 * 0x1000;

constexpr uint32_t kGeniStatus = 0x40, kGeniMClkCfg = 0x48, kGeniFw = 0x68, kGeniClkSel = 0x7c, kGeniByteGran = 0x254,
                   kGeniDmaMode = 0x258, kGeniTxPack0 = 0x260, kGeniTxPack1 = 0x264, kI2cTxLen = 0x26c, kI2cRxLen = 0x270,
                   kI2cScl = 0x278, kGeniRxPack0 = 0x284, kGeniRxPack1 = 0x288, kGeniMCmd0 = 0x600, kGeniMCmdCtrl = 0x604,
                   kGeniMIrqStatus = 0x610, kGeniMIrqClear = 0x618, kGeniTxFifo = 0x700, kGeniRxFifo = 0x780,
                   kGeniRxFifoStatus = 0x804, kGeniTxWatermark = 0x80c, kGeniRxWatermark = 0x810, kSeIrqEn = 0xe1c;
constexpr uint32_t kMCmdDone = 1u << 0, kMNack = 1u << 10, kMBusProto = 1u << 12, kMArbLost = 1u << 13, kMIllegal = 1u << 2,
                   kMCmdFailure = 1u << 3, kMRxLast = 1u << 27, kMRxWatermark = 1u << 26;
constexpr uint32_t kFailures = kMNack | kMBusProto | kMArbLost | kMIllegal | kMCmdFailure;
constexpr uint32_t kI2cWrite = 1, kI2cRead = 2, kStopStretch = 1u << 2;

Window gSe, gPins;
volatile uint32_t gBusy;
int gState;  // 0 not tried, 1 ready, -1 failed

void lock() {
    for (;;) {
        uint32_t expected = 0;
        if (__atomic_compare_exchange_n(&gBusy, &expected, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return;
        IOSleep(1);
    }
}
void unlock() {__atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);}

// Wrapper and SE clocks on and pins on qup2_se6 (func 1, pull-up, 2 mA): all left so by the boot firmware. FIFO mode, byte
// packing (geni_se_config_packing 8 bits, 4 per word, MSB first). Under the lock.
bool init() {
    if (gState) return gState > 0;
    gState = -1;
    if (!mapWindow(gSe, kSe6, 0x4000) || !mapWindow(gPins, kTlmmPin27, 0x2000)) {
        printf("axrpuck i2c: mapping failed\n");
        return false;
    }
    const uint32_t fw = rd(gSe, kGeniFw);
    if (((fw >> 8) & 0xff) != 3) {
        printf("axrpuck i2c: SE6 firmware %#x is not I2C\n", fw);
        return false;
    }
    for (uint32_t pin = 0; pin < 2; ++pin) {
        const uint32_t cfg = rd(gPins, pin * 0x1000);
        if (((cfg >> 2) & 0xf) != 1) wr(gPins, pin * 0x1000, (cfg & ~0x3ffu) | (1u << 2) | 3u);
    }
    // The boot firmware leaves the SE at 400 kHz (M_CLK_CFG 0x21, SCL counters 0x503018: geni_i2c_clk_map {400 kHz, 2, 5, 12, 24}).
    if (rd(gSe, kGeniMClkCfg) != 0x21 || rd(gSe, kI2cScl) != 0x503018) {
        wr(gSe, kGeniClkSel, 0);
        wr(gSe, kGeniMClkCfg, (7u << 4) | 1u);              // else 100 kHz: {100 kHz, 7, 10, 11, 26}
        wr(gSe, kI2cScl, (10u << 20) | (11u << 10) | 26u);
    }
    wr(gSe, kGeniDmaMode, 0);
    wr(gSe, kGeniTxPack0, 0x7f8fe);
    wr(gSe, kGeniTxPack1, 0xffefe);
    wr(gSe, kGeniRxPack0, 0x7f8fe);
    wr(gSe, kGeniRxPack1, 0xffefe);
    wr(gSe, kGeniByteGran, 0);
    wr(gSe, kGeniRxWatermark, 0);
    wr(gSe, kGeniTxWatermark, 0);
    wr(gSe, kGeniMIrqClear, 0xffffffffu);
    printf("axrpuck i2c: ready; fw %#x status %#x tlmm %#x/%#x irq_en %#x\n", fw, rd(gSe, kGeniStatus), rd(gPins, 0),
           rd(gPins, 0x1000), rd(gSe, kSeIrqEn));
    gState = 1;
    return true;
}
// Waits for the command's end; returns the M_IRQ status (cleared) or 0 on timeout (then the command is cancelled).
uint32_t wait(uint8_t *rx, unsigned rxLength, unsigned *got) {
    uint32_t status = 0;
    for (unsigned waited = 0; waited < 50000; waited += 10) {
        status = rd(gSe, kGeniMIrqStatus);
        if (rx && (status & (kMRxWatermark | kMRxLast))) {
            uint32_t words = rd(gSe, kGeniRxFifoStatus) & 0x1ffffff;
            while (words--) {
                const uint32_t word = rd(gSe, kGeniRxFifo);
                for (unsigned b = 0; b < 4 && *got < rxLength; ++b) rx[(*got)++] = (uint8_t)(word >> (8 * b));
            }
            wr(gSe, kGeniMIrqClear, status & (kMRxWatermark | kMRxLast));
        }
        if (status & (kMCmdDone | kFailures)) {
            wr(gSe, kGeniMIrqClear, status);
            return status | 0x80000000u;
        }
        IODelay(10);
    }
    wr(gSe, kGeniMCmdCtrl, 1u << 2);  // cancel
    IODelay(100);
    wr(gSe, kGeniMIrqClear, 0xffffffffu);
    return 0;
}
// Register read: write the index with STOP_STRETCH (repeated start), then read. Returns bytes read, or negative.
int readLocked(uint8_t device, uint8_t reg, uint8_t *out, unsigned count) {
    wr(gSe, kGeniMIrqClear, 0xffffffffu);
    wr(gSe, kI2cTxLen, 1);
    wr(gSe, kGeniMCmd0, (kI2cWrite << 27) | ((uint32_t)device << 9) | kStopStretch);
    wr(gSe, kGeniTxFifo, reg);
    unsigned got = 0;
    uint32_t status = wait(nullptr, 0, &got);
    if (!status || (status & kFailures)) {
        printf("axrpuck i2c %#x: write of index %#x status %#x\n", device, reg, status);
        return -1;
    }
    wr(gSe, kI2cRxLen, count);
    wr(gSe, kGeniMCmd0, (kI2cRead << 27) | ((uint32_t)device << 9));
    status = wait(out, count, &got);
    if (!status || (status & kFailures)) {
        printf("axrpuck i2c %#x: read status %#x got %u\n", device, status, got);
        return -2;
    }
    // Words left after CMD_DONE.
    uint32_t words = rd(gSe, kGeniRxFifoStatus) & 0x1ffffff;
    while (words--) {
        const uint32_t word = rd(gSe, kGeniRxFifo);
        for (unsigned b = 0; b < 4 && got < count; ++b) out[got++] = (uint8_t)(word >> (8 * b));
    }
    return (int)got;
}
int writeLocked(uint8_t device, uint8_t reg, uint8_t value) {
    wr(gSe, kGeniMIrqClear, 0xffffffffu);
    wr(gSe, kI2cTxLen, 2);
    wr(gSe, kGeniMCmd0, (kI2cWrite << 27) | ((uint32_t)device << 9));
    wr(gSe, kGeniTxFifo, (uint32_t)reg | (uint32_t)value << 8);
    unsigned got = 0;
    const uint32_t status = wait(nullptr, 0, &got);
    if (!status || (status & kFailures)) {
        printf("axrpuck i2c %#x: write %#x=%#x status %#x\n", device, reg, value, status);
        return -1;
    }
    return 0;
}

}  // namespace

extern "C" int axrpuck_i2c_init(void) {
    lock();
    const bool ready = init();
    unlock();
    return ready ? 0 : -1;
}

extern "C" int axrpuck_i2c_read(uint8_t device, uint8_t reg, uint8_t *out, unsigned count) {
    lock();
    const int rc = init() ? readLocked(device, reg, out, count) : -3;
    unlock();
    return rc;
}

extern "C" int axrpuck_i2c_write(uint8_t device, uint8_t reg, uint8_t value) {
    lock();
    const int rc = init() ? writeLocked(device, reg, value) : -3;
    unlock();
    return rc;
}
