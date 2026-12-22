// SPDX-License-Identifier: BSD-2-Clause-Patent
// The board's I2C buses, both engines of GENI QUP wrapper 2. FIFO mode, polled (upstream i2c-qcom-geni.c / qcom-geni-se.h;
// reference only). One transfer at a time per bus: a spinning flag with a sleep, thread context only.
//   qupv3_se10_i2c (SE6, 0x898000): the DisplayPort redriver NB7VPQ904M at 0x1c (AxrpuckDp.cpp) and the fan controller MAX31760 at
//     0x50 (AxrpuckThermal.cpp). The boot firmware leaves it clocked and set up.
//   qupv3_se9_i2c (SE5, 0x894000): the trackpad IQS9150 at 0x56 (AxrpuckTouch.cpp). Its clock is off until this driver votes for it
//     (gcc-niobe.c gcc_qupv3_wrap2_s5_clk: APCS vote 0x52010 bit 9, CBCR 0x1e4f4).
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

// TLMM 0xf000000 + REG_BASE 0x100000, 0x1000 a pin (pinctrl-niobe.c); function 1 is the engine on all four pins.
constexpr uint64_t kTlmmPins = 0xf100000, kGcc = 0x100000;
constexpr uint32_t kGccVote = 0x52010;

constexpr uint32_t kGeniStatus = 0x40, kGeniMClkCfg = 0x48, kGeniFw = 0x68, kGeniClkSel = 0x7c, kGeniByteGran = 0x254,
                   kGeniDmaMode = 0x258, kGeniTxPack0 = 0x260, kGeniTxPack1 = 0x264, kI2cTxLen = 0x26c, kI2cRxLen = 0x270,
                   kI2cScl = 0x278, kGeniRxPack0 = 0x284, kGeniRxPack1 = 0x288, kGeniMCmd0 = 0x600, kGeniMCmdCtrl = 0x604,
                   kGeniMIrqStatus = 0x610, kGeniMIrqClear = 0x618, kGeniTxFifo = 0x700, kGeniRxFifo = 0x780,
                   kGeniRxFifoStatus = 0x804, kGeniTxWatermark = 0x80c, kGeniRxWatermark = 0x810, kSeIrqEn = 0xe1c;
constexpr uint32_t kMCmdDone = 1u << 0, kMNack = 1u << 10, kMBusProto = 1u << 12, kMArbLost = 1u << 13, kMIllegal = 1u << 2,
                   kMCmdFailure = 1u << 3, kMRxLast = 1u << 27, kMRxWatermark = 1u << 26;
constexpr uint32_t kFailures = kMNack | kMBusProto | kMArbLost | kMIllegal | kMCmdFailure;
constexpr uint32_t kI2cWrite = 1, kI2cRead = 2, kStopStretch = 1u << 2;

struct Bus {
    const char *name;
    uint64_t base;
    uint32_t firstPin;         // SDA; SCL is the next one
    uint32_t vote, cbcr;       // the engine's clock, when this driver has to turn it on (0: left on by the boot firmware)
    Window se, pins;
    volatile uint32_t busy;
    int state;                 // 0 not tried, 1 ready, -1 failed
};
Bus gBuses[2] = {{"se6", 0x898000, 27, 0, 0, {}, {}, 0, 0}, {"se5", 0x894000, 23, 1u << 9, 0x1e4f4, {}, {}, 0, 0}};

void lock(Bus &bus) {
    for (;;) {
        uint32_t expected = 0;
        if (__atomic_compare_exchange_n(&bus.busy, &expected, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return;
        IOSleep(1);
    }
}
void unlock(Bus &bus) {__atomic_store_n(&bus.busy, 0u, __ATOMIC_RELEASE);}

// The engine's clock: the APCS vote bit, then the branch's CLK_OFF (CBCR bit 31) must clear.
bool clockOn(const Bus &bus) {
    if (!bus.vote) return true;
    Window gcc = {};
    if (!mapWindow(gcc, kGcc + (kGccVote & ~0xfffu), 0x1000)) return false;
    Window branch = {};
    if (!mapWindow(branch, kGcc + (bus.cbcr & ~0xfffu), 0x1000)) {gcc.map->release(); return false;}
    const uint32_t before = rd(gcc, kGccVote & 0xfff);
    wr(gcc, kGccVote & 0xfff, before | bus.vote);
    uint32_t cbcr = 0;
    for (unsigned i = 0; i < 100; ++i) {
        cbcr = rd(branch, bus.cbcr & 0xfff);
        if (!(cbcr & 0x80000000u)) break;
        IODelay(10);
    }
    printf("axrpuck i2c %s: clock vote %#x -> %#x, cbcr %#x\n", bus.name, before, rd(gcc, kGccVote & 0xfff), cbcr);
    gcc.map->release();
    branch.map->release();
    return !(cbcr & 0x80000000u);
}

// Wrapper and SE clocks on and pins on qup2_se6 (func 1, pull-up, 2 mA): all left so by the boot firmware. FIFO mode, byte
// packing (geni_se_config_packing 8 bits, 4 per word, MSB first). Under the lock.
bool init(Bus &bus) {
    if (bus.state) return bus.state > 0;
    bus.state = -1;
    if (!clockOn(bus)) {
        printf("axrpuck i2c %s: clock did not start\n", bus.name);
        return false;
    }
    if (!mapWindow(bus.se, bus.base, 0x4000) || !mapWindow(bus.pins, kTlmmPins + bus.firstPin * 0x1000ull, 0x2000)) {
        printf("axrpuck i2c %s: mapping failed\n", bus.name);
        return false;
    }
    const uint32_t fw = rd(bus.se, kGeniFw);
    if (((fw >> 8) & 0xff) != 3) {
        printf("axrpuck i2c %s: firmware %#x is not I2C\n", bus.name, fw);
        return false;
    }
    for (uint32_t pin = 0; pin < 2; ++pin) {
        const uint32_t cfg = rd(bus.pins, pin * 0x1000);
        if (((cfg >> 2) & 0xf) != 1) wr(bus.pins, pin * 0x1000, (cfg & ~0x3ffu) | (1u << 2) | 3u);
    }
    // The boot firmware leaves the SE at 400 kHz (M_CLK_CFG 0x21, SCL counters 0x503018: geni_i2c_clk_map {400 kHz, 2, 5, 12, 24}).
    if (rd(bus.se, kGeniMClkCfg) != 0x21 || rd(bus.se, kI2cScl) != 0x503018) {
        wr(bus.se, kGeniClkSel, 0);
        wr(bus.se, kGeniMClkCfg, (7u << 4) | 1u);              // else 100 kHz: {100 kHz, 7, 10, 11, 26}
        wr(bus.se, kI2cScl, (10u << 20) | (11u << 10) | 26u);
    }
    wr(bus.se, kGeniDmaMode, 0);
    wr(bus.se, kGeniTxPack0, 0x7f8fe);
    wr(bus.se, kGeniTxPack1, 0xffefe);
    wr(bus.se, kGeniRxPack0, 0x7f8fe);
    wr(bus.se, kGeniRxPack1, 0xffefe);
    wr(bus.se, kGeniByteGran, 0);
    wr(bus.se, kGeniRxWatermark, 0);
    wr(bus.se, kGeniTxWatermark, 0);
    wr(bus.se, kGeniMIrqClear, 0xffffffffu);
    printf("axrpuck i2c %s: ready; fw %#x status %#x tlmm %#x/%#x irq_en %#x\n", bus.name, fw, rd(bus.se, kGeniStatus), rd(bus.pins, 0),
           rd(bus.pins, 0x1000), rd(bus.se, kSeIrqEn));
    bus.state = 1;
    return true;
}
// Waits for the command's end; returns the M_IRQ status (cleared) or 0 on timeout (then the command is cancelled).
uint32_t wait(Bus &bus, uint8_t *rx, unsigned rxLength, unsigned *got) {
    uint32_t status = 0;
    for (unsigned waited = 0; waited < 50000; waited += 10) {
        status = rd(bus.se, kGeniMIrqStatus);
        if (rx && (status & (kMRxWatermark | kMRxLast))) {
            uint32_t words = rd(bus.se, kGeniRxFifoStatus) & 0x1ffffff;
            while (words--) {
                const uint32_t word = rd(bus.se, kGeniRxFifo);
                for (unsigned b = 0; b < 4 && *got < rxLength; ++b) rx[(*got)++] = (uint8_t)(word >> (8 * b));
            }
            wr(bus.se, kGeniMIrqClear, status & (kMRxWatermark | kMRxLast));
        }
        if (status & (kMCmdDone | kFailures)) {
            wr(bus.se, kGeniMIrqClear, status);
            return status | 0x80000000u;
        }
        IODelay(10);
    }
    wr(bus.se, kGeniMCmdCtrl, 1u << 2);  // cancel
    IODelay(100);
    wr(bus.se, kGeniMIrqClear, 0xffffffffu);
    return 0;
}
// Register read: write the index (one byte, or two, low byte first) with STOP_STRETCH (repeated start), then read. Returns bytes
// read, or negative.
int readLocked(Bus &bus, uint8_t device, uint32_t reg, unsigned regBytes, uint8_t *out, unsigned count) {
    wr(bus.se, kGeniMIrqClear, 0xffffffffu);
    wr(bus.se, kI2cTxLen, regBytes);
    wr(bus.se, kGeniMCmd0, (kI2cWrite << 27) | ((uint32_t)device << 9) | kStopStretch);
    wr(bus.se, kGeniTxFifo, reg);
    unsigned got = 0;
    uint32_t status = wait(bus, nullptr, 0, &got);
    if (!status || (status & kFailures)) {
        printf("axrpuck i2c %#x: write of index %#x status %#x\n", device, reg, status);
        return -1;
    }
    wr(bus.se, kI2cRxLen, count);
    wr(bus.se, kGeniMCmd0, (kI2cRead << 27) | ((uint32_t)device << 9));
    status = wait(bus, out, count, &got);
    if (!status || (status & kFailures)) {
        printf("axrpuck i2c %#x: read status %#x got %u\n", device, status, got);
        return -2;
    }
    // Words left after CMD_DONE.
    uint32_t words = rd(bus.se, kGeniRxFifoStatus) & 0x1ffffff;
    while (words--) {
        const uint32_t word = rd(bus.se, kGeniRxFifo);
        for (unsigned b = 0; b < 4 && got < count; ++b) out[got++] = (uint8_t)(word >> (8 * b));
    }
    return (int)got;
}
// The index, then the data, as one write. At most 60 bytes in all: the FIFO is filled at once.
int writeLocked(Bus &bus, uint8_t device, uint32_t reg, unsigned regBytes, const uint8_t *data, unsigned count) {
    uint8_t bytes[60] = {(uint8_t)reg, (uint8_t)(reg >> 8)};
    if (count > sizeof bytes - regBytes) return -4;
    for (unsigned i = 0; i < count; ++i) bytes[regBytes + i] = data[i];
    const unsigned total = regBytes + count;
    wr(bus.se, kGeniMIrqClear, 0xffffffffu);
    wr(bus.se, kI2cTxLen, total);
    wr(bus.se, kGeniMCmd0, (kI2cWrite << 27) | ((uint32_t)device << 9));
    for (unsigned at = 0; at < total; at += 4) {
        uint32_t word = 0;
        for (unsigned b = 0; b < 4 && at + b < total; ++b) word |= (uint32_t)bytes[at + b] << (8 * b);
        wr(bus.se, kGeniTxFifo, word);
    }
    unsigned got = 0;
    const uint32_t status = wait(bus, nullptr, 0, &got);
    if (!status || (status & kFailures)) {
        printf("axrpuck i2c %s %#x: write of %u at %#x status %#x\n", bus.name, device, count, reg, status);
        return -1;
    }
    return 0;
}

int readBus(Bus &bus, uint8_t device, uint32_t reg, unsigned regBytes, uint8_t *out, unsigned count) {
    lock(bus);
    const int rc = init(bus) ? readLocked(bus, device, reg, regBytes, out, count) : -3;
    unlock(bus);
    return rc;
}
int writeBus(Bus &bus, uint8_t device, uint32_t reg, unsigned regBytes, const uint8_t *data, unsigned count) {
    lock(bus);
    const int rc = init(bus) ? writeLocked(bus, device, reg, regBytes, data, count) : -3;
    unlock(bus);
    return rc;
}

}  // namespace

extern "C" int axrpuck_i2c_init(void) {
    lock(gBuses[0]);
    const bool ready = init(gBuses[0]);
    unlock(gBuses[0]);
    return ready ? 0 : -1;
}

extern "C" int axrpuck_i2c_read(uint8_t device, uint8_t reg, uint8_t *out, unsigned count) {
    return readBus(gBuses[0], device, reg, 1, out, count);
}

extern "C" int axrpuck_i2c_write(uint8_t device, uint8_t reg, uint8_t value) {
    return writeBus(gBuses[0], device, reg, 1, &value, 1);
}

extern "C" int axrpuck_touch_i2c_read(uint8_t device, uint16_t reg, uint8_t *out, unsigned count) {
    return readBus(gBuses[1], device, reg, 2, out, count);
}

extern "C" int axrpuck_touch_i2c_write(uint8_t device, uint16_t reg, const uint8_t *data, unsigned count) {
    return writeBus(gBuses[1], device, reg, 2, data, count);
}
