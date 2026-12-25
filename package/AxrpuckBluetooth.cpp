// SPDX-License-Identifier: BSD-2-Clause-Patent
// Bluetooth of the puck's WCN7850, boot argument bt=<n>. Off without it. Each number does what the ones below it do, and one step more:
//   1 prints what the boot chain left (always-on registers only, writes nothing)
//   2 powers the controller, asks for its version over the UART and switches it off again (needs wcn-allow=1)
//   3 loads its patch and NVM with UniXNU's QcaBluetooth, reports the result, services it for ten seconds and switches it off
//   4 listens for Bluetooth LE advertisements in those ten seconds (a passive scan: nothing is sent) and prints how many it heard, not whose
//   5 instead of all that, the controller belongs to visionOS: an IORegistry service "bluetooth", QcaBluetooth's UART.SK transport for
//     bluetoothd, and kern.qbt_power_on for the BlueTool that goes with it. Needs the adapted bluetoothd (WIFI_BLUETOOTH.md, section 9)
// Step 3 needs a kernel with that driver linked (scripts/axrpuck_wireless.py, AXRPUCK_QCABT) and the puck's own files hmtbtfw20.tlv and
// hmtnv20.* in /private/var/ngpu/fw/bt.
//
// The UART is serial engine 2 of QUP wrapper 3 (DT alias hsuart0, qup_uart@c88000; gcc-niobe.c for its clocks). That Bluetooth sits on
// it is an inference: it is the only four-wire UART, with the wake-up byte of the controller's protocol. Step 2 settles it: it moves a
// few bytes through the engine's FIFO, without DMA or interrupts. Step 3's glue follows UniXNU-sheng's BluetoothProbe.cpp
// (BSD-2-Clause-Patent, the UniXNU contributors).
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckWireless.h"
#if AXRPUCK_HAVE_QCABT
extern "C" {
#include "qbt.h"
#include "qbt_geni.h"
#include "qbt_transport.h"
}
#endif

extern "C" volatile int32_t native_adsp_stats[16];
extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);
extern "C" int armcpu_spi_mask(uint32_t intid, bool masked);
extern volatile uint32_t axrpuck_wifi_settled;

namespace {
IORegistryEntry *deviceTreeNode() {return IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);}   // retained; dts/axrpuck.dts
unsigned gStage;
AxrpuckWindow gUart, gWrapper;
bool gClocked;   // the engine's registers may be touched
constexpr uint64_t kUart = 0xc88000, kWrapper = 0xcc0000;
// GCC, from 0x100000 (gcc-niobe.c: gcc_qupv3_wrap3_core_clk, _core_2x_clk, gcc_qupv3_wrap_3_m_ahb_clk, _s_ahb_clk, gcc_qupv3_wrap3_s2_clk).
constexpr uint32_t kVoteCore = 0x52018, kVoteAhb = 0x52010, kVoteEngine = 0x52008, kRoot = 0x19158;
constexpr uint32_t kHalts[] = {0x233dc, 0x233e0, 0x233e4, 0x233f4, 0x1914c}, kClkOff = 1u << 31;
// The engine (public GENI register names: qcom_geni_serial.c, geni-se.h).
constexpr uint32_t kForceDefault = 0x20, kOutput = 0x24, kStatus = 0x40, kMClk = 0x48, kSClk = 0x4c, kFwRevision = 0x68, kClkSel = 0x7c,
                   kLoopback = 0x22c, kByteGran = 0x254, kDmaMode = 0x258, kTxCfg = 0x25c, kTxPack0 = 0x260, kTxPack1 = 0x264, kTxWord = 0x268,
                   kTxStop = 0x26c, kTxLen = 0x270, kRxCfg = 0x280, kRxPack0 = 0x284, kRxPack1 = 0x288, kRxWord = 0x28c, kRxStale = 0x294,
                   kTxParity = 0x2a4, kRxParity = 0x2a8, kManualRfr = 0x2ac, kMCmd = 0x600, kMCtrl = 0x604, kMIrq = 0x610, kMIrqClear = 0x618,
                   kSCmd = 0x630, kSCtrl = 0x634, kSIrq = 0x640, kSIrqClear = 0x648, kTxFifo = 0x700, kRxFifo = 0x780, kRxFifoStatus = 0x804,
                   kTxDmaIrq = 0xc40, kTxDmaIrqClear = 0xc44, kTxDmaIrqSet = 0xc4c, kTxDmaReset = 0xc58,
                   kRxDmaIrq = 0xd40, kRxDmaIrqClear = 0xd44, kRxDmaIrqSet = 0xd4c, kRxDmaReset = 0xd58, kDmaResetDone = 1u << 3,
                   kIrqEnable = 0xe1c, kHwParam1 = 0xe28;
constexpr uint32_t kMActive = 1u, kSActive = 1u << 12, kStart = 1u << 27, kReceive = kStart | 1u << 7 /* RTS under the engine's control */, kAbort = 1u << 1, kDone = 1u;

void lines(bool uart) {   // DT qupv3_se14: active, or plain pins while the controller is off
    axrpuck_pin(AXRPUCK_PIN_BT_CTS, axrpuck_pin_cfg(AXRPUCK_PULL_NONE, uart, 2, false), -1);
    axrpuck_pin(AXRPUCK_PIN_BT_RTS, axrpuck_pin_cfg(AXRPUCK_PULL_DOWN, uart, 2, false), -1);
    axrpuck_pin(AXRPUCK_PIN_BT_TX, axrpuck_pin_cfg(AXRPUCK_PULL_UP, uart, 2, false), -1);
    axrpuck_pin(AXRPUCK_PIN_BT_RX, axrpuck_pin_cfg(uart ? AXRPUCK_PULL_NONE : AXRPUCK_PULL_DOWN, uart, 2, false), -1);
}
void enable(bool on) {   // bt_en_active / bt_en_sleep
    axrpuck_pin(AXRPUCK_PIN_BT_EN, on ? axrpuck_pin_cfg(AXRPUCK_PULL_UP, 0, 16, true) : axrpuck_pin_cfg(AXRPUCK_PULL_DOWN, 0, 2, true), on);
}

bool clocks() {
    if (!axrpuck_gcc_vote(kVoteAhb, 1u << 30 | 1u << 31, true) || !axrpuck_gcc_vote(kVoteCore, 3, true) ||
        !axrpuck_gcc_vote(kVoteEngine, 1u << 27, true)) return false;
    for (const uint32_t halt : kHalts)
        if (!gAxrpuckGcc.wait(halt, kClkOff, 0, 5)) {
            printf("axrpuck bt: clock %#x stays off (%#x)\n", halt, gAxrpuckGcc.rd(halt));
            return false;
        }
    return gClocked = gUart.map(kUart, 0x4000) && gWrapper.map(kWrapper, 0x2000);
}
// The engine's own root clock, by hand instead of through the hardware's table of rates. Only while the engine is idle.
bool sourceRate(const struct axrpuck_uart_rate *r) {
    const AxrpuckWindow &g = gAxrpuckGcc;
    g.update(kRoot + 0x14, 1, 0);
    g.update(kRoot + 0x08, 0xffff, r->m);
    g.update(kRoot + 0x0c, 0xffff, ~(uint32_t(r->n) - r->m) & 0xffff);
    g.update(kRoot + 0x10, 0xffff, ~uint32_t(r->n) & 0xffff);
    g.update(kRoot + 0x04, 0x10371f, 2u << 12 | 6u << 8 | 1u);   // dual edge, GPLL0's half, undivided
    g.update(kRoot, 0, 1);
    return g.wait(kRoot, 1, 0, 5);
}
bool stopEngine() {
    gUart.wr(kIrqEnable, 0);
    if (gUart.rd(kStatus) & (kMActive | kSActive)) {
        gUart.wr(kMCtrl, kAbort);
        gUart.wr(kSCtrl, kAbort);
        if (!gUart.wait(kStatus, kMActive | kSActive, 0, 10)) return false;
    }
    // An aborted command leaves the DMA side with its old buffer: after a restart the first answer went there, unread.
    gUart.wr(kTxDmaIrqSet, kDmaResetDone);
    gUart.wr(kRxDmaIrqSet, kDmaResetDone);
    gUart.wr(kTxDmaReset, 1);
    gUart.wr(kRxDmaReset, 1);
    if (!gUart.wait(kTxDmaIrq, kDmaResetDone, kDmaResetDone, 10) || !gUart.wait(kRxDmaIrq, kDmaResetDone, kDmaResetDone, 10))
        printf("axrpuck bt: the engine's DMA does not report its reset (%#x %#x)\n", gUart.rd(kTxDmaIrq), gUart.rd(kRxDmaIrq));
    gUart.wr(kTxDmaIrqClear, ~0u);
    gUart.wr(kRxDmaIrqClear, ~0u);
    gUart.wr(kMIrqClear, ~0u);
    gUart.wr(kSIrqClear, ~0u);
    return true;
}

// Off, both supplies' order and the times of btpower.c: BT_EN low for 50 ms, high, 50 ms to start. The rails were voted before.
int powerOn() {
    if (!axrpuck_wireless_windows()) return ENOMEM;
    if (const int rc = axrpuck_wcn_rails()) return rc;
    lines(false);
    enable(false);
    IOSleep(100);
    if (!clocks()) return EIO;
    const uint32_t firmware = gUart.rd(kFwRevision);
    printf("axrpuck bt: engine firmware %#x, wrapper %#x, status %#x, parameters %#x, SW_CTRL %d\n", firmware, gWrapper.rd(4), gUart.rd(kStatus),
           gUart.rd(kHwParam1), axrpuck_pin_level(AXRPUCK_PIN_SW_CTRL));
    if ((firmware >> 8 & 0xff) != 2) return ENXIO;   // the boot firmware gave this engine no UART program
    if (!stopEngine()) return ETIMEDOUT;
    return 0;
}
void connect() {   // the controller out of reset, its lines connected
    enable(true);
    IOSleep(60);
    lines(true);
    printf("axrpuck bt: BT_EN 1, SW_CTRL %d, CTS %d RX %d\n", axrpuck_pin_level(AXRPUCK_PIN_SW_CTRL), axrpuck_pin_level(AXRPUCK_PIN_BT_CTS),
           axrpuck_pin_level(AXRPUCK_PIN_BT_RX));
}
void powerOff() {   // the lines and BT_EN are already low when the clocks never ran
    if (!gClocked) return;
    (void)stopEngine();
    lines(false);
    enable(false);
    gClocked = false;
    axrpuck_gcc_vote(kVoteEngine, 1u << 27, false);
}

int version() {
    const struct axrpuck_uart_rate *r = axrpuck_uart_rate(115200);
    if (!sourceRate(r)) return EIO;
    const uint32_t divider = axrpuck_uart_divider(r) << 4 | 1u;
    const struct {uint32_t reg, value;} setup[] = {
        {kOutput, 0x7f}, {kForceDefault, 1}, {kDmaMode, 0}, {kByteGran, 0}, {kLoopback, 0},
        {kTxPack0, 0x4380e}, {kTxPack1, 0xc3e0e}, {kRxPack0, 0x4380e}, {kRxPack1, 0xc3e0e},   // four bytes a word, low byte first
        {kTxWord, 8}, {kRxWord, 8}, {kTxStop, 0}, {kTxParity, 0}, {kRxParity, 0}, {kTxCfg, 0}, {kRxCfg, 0}, {kRxStale, 160},
        {kMClk, divider}, {kSClk, divider}, {kClkSel, 0}, {kManualRfr, 0}};
    for (const auto &s : setup) gUart.wr(s.reg, s.value);
    connect();
    gUart.wr(kMIrqClear, ~0u);
    gUart.wr(kSIrqClear, ~0u);
    gUart.wr(kSCmd, kReceive);
    uint8_t in[256];
    size_t have = 0;
    axrpuck_bt_version v = {};
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        uint32_t words[2] = {};
        memcpy(words, kAxrpuckBtVersion, sizeof kAxrpuckBtVersion);
        gUart.wr(kTxLen, sizeof kAxrpuckBtVersion);
        gUart.wr(kMCmd, kStart);
        for (const uint32_t w : words) gUart.wr(kTxFifo, w);
        const bool sent = gUart.wait(kMIrq, kDone, kDone, 50);
        gUart.wr(kMIrqClear, ~0u);
        for (unsigned ms = 0; ms < 1000; ++ms) {
            const uint32_t status = gUart.rd(kRxFifoStatus);
            const unsigned count = status & 0x1ffffff, last = status >> 28 & 7;
            for (unsigned i = 0; i < count && i < 64; ++i) {
                const uint32_t w = gUart.rd(kRxFifo);
                const unsigned bytes = i + 1 == count && (status >> 31) && last ? last : 4;
                for (unsigned b = 0; b < bytes && b < 4 && have < sizeof in; ++b) in[have++] = uint8_t(w >> 8 * b);
            }
            if (axrpuck_bt_version_find(in, have, &v)) {
                printf("axrpuck bt: controller product %#x SoC %#x ROM %#x patch %#x\n", v.product, v.soc, v.rom, v.patch);
                return 0;
            }
            IOSleep(1);
        }
        char hex[3 * 24 + 1] = "";
        for (size_t i = 0; i < have && i < 24; ++i) snprintf(hex + 3 * i, 4, "%02x ", in[i]);
        printf("axrpuck bt: no answer, try %u: sent %d, %zu bytes back: %s; irq %#x/%#x status %#x\n", attempt + 1, sent, have, hex,
               gUart.rd(kMIrq), gUart.rd(kSIrq), gUart.rd(kStatus));
        if (sent) continue;
        if (!stopEngine()) break;   // CTS holds the command back: the controller is not there or not awake
        gUart.wr(kSCmd, kReceive);
    }
    return ETIMEDOUT;
}

#if AXRPUCK_HAVE_QCABT
constexpr uint32_t kInterrupt = 32 + 73, kDmaBase = 0x40000000;   // DT: SPI 0x49; qcom,iommu-dma-addr-pool
constexpr uint16_t kStream = 0x123;                               // qupv3_3 iommus
AxrpuckDma gDma;
struct qbt *gCore;
struct qbt_geni gGeni;
uint32_t gPending, gPowerRequest;   // gPowerRequest: 1 on, 2 off, from the transport's threads
bool gAttached, gPowered;
constexpr uint32_t kBaud = 3200000;

uint64_t nowNs(void *) {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns;}
void wake(void *) {
    __atomic_store_n(&gPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(&gPending));
}
void waitUntil(void *, uint64_t deadline) {
    const uint64_t now = nowNs(nullptr), latest = now + 20000000;   // the interrupt may be missed: look at least every 20 ms
    if (deadline > latest) deadline = latest;
    if (deadline <= now || __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL)) return;
    uint64_t absolute = 0;
    nanoseconds_to_absolutetime(deadline, &absolute);
    assert_wait_deadline(reinterpret_cast<event_t>(&gPending), THREAD_UNINT, absolute);
    if (__atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL)) clear_wait(current_thread(), THREAD_AWAKENED);
    else thread_block(THREAD_CONTINUE_NULL);
}
uint32_t engineRead(void *, uint32_t reg) {return gUart.rd(reg);}
void engineWrite(void *, uint32_t reg, uint32_t value) {gUart.wr(reg, value);}
void barrier(void *) {__asm__ volatile("dsb sy" ::: "memory");}
void sync(void *, const struct qbt_dma_buffer *, size_t, bool, bool) {barrier(nullptr);}   // the wrapper is coherent (DT dma-coherent)
void irqMask(void *, bool masked) {if (gAttached) (void)armcpu_spi_mask(kInterrupt, masked);}
void interrupt(void *) {qbt_geni_irq(&gGeni);}
size_t uartReceived(void *, const uint8_t *p, size_t n) {return qbt_receive(gCore, p, n);}
size_t uartWrite(void *, const uint8_t *p, size_t n) {return qbt_geni_write(&gGeni, p, n);}
bool uartDrained(void *) {return qbt_geni_drained(&gGeni);}
int uartFlow(void *, bool on) {qbt_geni_set_flow(&gGeni, on); return 0;}
int uartClock(void *, bool on) {return on ? 0 : -EBUSY;}   // no wake-up through the RX pin yet: the clock stays on
void pump(void *) {
    if (qbt_geni_service(&gGeni)) wake(nullptr);
    if (gGeni.state == QBT_GENI_FAILED) qbt_fail(gCore, gGeni.error);
}
int quiesce() {
    const uint64_t end = nowNs(nullptr) + 40000000;
    for (;;) {
        const int e = qbt_geni_quiesce(&gGeni);
        if (!e || (e != -EINPROGRESS && e != -EBUSY)) return e;
        pump(nullptr);
        if (gGeni.state == QBT_GENI_STOPPED) return 0;
        if (nowNs(nullptr) >= end) return -ETIMEDOUT;
        waitUntil(nullptr, qbt_geni_deadline(&gGeni) < end ? qbt_geni_deadline(&gGeni) : end);
    }
}
int uartSpeed(void *, uint32_t baud) {
    const struct axrpuck_uart_rate *r = axrpuck_uart_rate(baud);
    if (!r) return -EINVAL;
    int e = quiesce();
    if (!e && !sourceRate(r)) e = -EIO;
    if (!e) e = qbt_geni_set_rate(&gGeni, baud, r->hz, 16);
    if (!e) e = qbt_geni_resume(&gGeni);
    return e;
}
void *allocate(void *, size_t n) {return IOMallocData(n);}
void release(void *, void *p, size_t n) {IOFreeData(p, n);}
size_t toHost(void *, const uint8_t *p, size_t n) {return gStage >= 5 ? qbt_transport_receive(p, static_cast<uint32_t>(n)) : n;}
int firmwareGet(void *, const char *path, const uint8_t **data, size_t *size) {
    const char *name = axrpuck_bt_file(path);
    if (!name) return -ENOENT;
    char full[96];
    snprintf(full, sizeof full, "/private/var/ngpu/fw/bt/%s", name);
    uint8_t *bytes = nullptr;
    uint64_t n = 0;
    const int rc = axrpuck_fw_load(full, &bytes, &n);
    printf("axrpuck bt: file %s: %s, %llu bytes\n", name, rc ? "missing" : "read", n);
    if (rc) return -ENOENT;
    *data = bytes;
    *size = static_cast<size_t>(n);
    return 0;
}
void firmwarePut(void *, const uint8_t *data, size_t n) {axrpuck_fw_free(const_cast<uint8_t *>(data), n);}
void logLine(void *, int level, const char *line) {
    char text[160];
    strlcpy(text, line, sizeof text);
    axrpuck_hide_addresses(text);
    if (level <= 6) printf("axrpuck bt: %s\n", text);
}

int boot() {   // after powerOn: the engine with DMA, the controller out of reset, its patch and NVM; 0 or a positive errno
    if (!axrpuck_dma_create("bluetooth", kStream, kDmaBase, 2u << 20, &gDma)) return ENOMEM;
    if (!gAttached) {
        const int rc = armcpu_spi_attach(kInterrupt, false, interrupt, nullptr, nullptr, nullptr);
        printf("axrpuck bt: interrupt %u: %d\n", kInterrupt, rc);
        gAttached = rc == 0;
        irqMask(nullptr, true);
    }
    struct qbt_dma_buffer tx = {gDma.va, gDma.base, QBT_GENI_TX_SIZE}, rx[QBT_GENI_RX_COUNT];
    for (unsigned i = 0; i < QBT_GENI_RX_COUNT; ++i) {
        const uint32_t at = 0x2000 + i * 0x1000;
        rx[i] = {gDma.va + at, uint64_t(gDma.base) + at, QBT_GENI_RX_SIZE};
    }
    const struct qbt_geni_ops engine = {nullptr, engineRead, engineWrite, barrier, sync, nowNs, irqMask, wake, uartReceived};
    static const struct qbt_platform platform = {nullptr, allocate, release, nowNs, uartWrite, uartDrained, uartSpeed, uartFlow, uartClock, pump,
                                                 waitUntil, toHost, firmwareGet, firmwarePut, logLine, nullptr};
    uint8_t address[6];
    if (axrpuck_wireless_chip_id("unixnu-bluetooth", address)) return ENOENT;
    if (!gCore) gCore = qbt_create(&platform);
    if (!gCore) return ENOMEM;
    const struct axrpuck_uart_rate *r = axrpuck_uart_rate(115200);
    if (!stopEngine() || !sourceRate(r)) return EIO;
    int e = qbt_geni_prepare(&gGeni, &engine, &tx, rx);
    if (!e) e = qbt_geni_set_rate(&gGeni, 115200, r->hz, 16);
    if (e) return -e;
    connect();
    e = qbt_geni_start(&gGeni);
    if (!e) e = qbt_boot(gCore, kBaud, address);
    struct qbt_info info;
    struct qbt_stats stats;
    qbt_get_info(gCore, &info);
    qbt_get_stats(gCore, &stats);
    const AxrpuckSmmuFault fault = axrpuck_smmu_fault(&gDma.domain);
    printf("axrpuck bt: start %d, state %u error %d, %u baud, product %#x SoC %#x ROM %#x patch %#x, file %s\n", e, info.state, info.error,
           info.baud, info.product, info.soc, info.rom, info.patch, info.firmware);
    if (stats.malformed || gGeni.stats.line_errors) printf("axrpuck bt: %llu malformed, %llu line errors\n", stats.malformed, uint64_t(gGeni.stats.line_errors));
    printf("axrpuck bt: sent %llu received %llu bytes, %llu commands, %llu timeouts, %llu interrupts; engine error %d irq %#x/%#x/%#x/%#x; smmu %#x at %#llx\n",
           stats.tx_bytes, stats.rx_bytes, stats.commands, stats.timeouts, gGeni.stats.interrupts, gGeni.error, gGeni.fault_irq[0],
           gGeni.fault_irq[1], gGeni.fault_irq[2], gGeni.fault_irq[3], fault.fsr, fault.address);
    return e < 0 ? -e : e;
}

int patch() {
    const int e = boot();
    if (!e) {
        struct qbt_stats stats;
        // H4 commands of the Core Specification, vol. 4 part E: Set_Event_Mask (7.3.1) with LE Meta events, LE_Set_Scan_Parameters (7.8.10)
        // passive, 50 ms of every 100 ms, and LE_Set_Scan_Enable (7.8.11) on, duplicates filtered; at the end off.
        static const struct {uint64_t at_ms; uint8_t length, bytes[12];} listen[] = {
            {200, 12, {1, 0x01, 0x0c, 8, 0xff, 0xff, 0xff, 0xff, 0xff, 0x1f, 0x00, 0x20}},
            {400, 11, {1, 0x0b, 0x20, 7, 0, 0xa0, 0x00, 0x50, 0x00, 0, 0}},
            {600, 6, {1, 0x0c, 0x20, 2, 1, 1}},
            {9500, 6, {1, 0x0c, 0x20, 2, 0, 0}},
        };
        unsigned next = 0;
        if (gStage >= 4) qbt_set_service(gCore, true);
        for (const uint64_t start = nowNs(nullptr), end = start + 10000000000ull; nowNs(nullptr) < end;) {
            if (gStage >= 4 && next < sizeof listen / sizeof *listen && nowNs(nullptr) - start >= listen[next].at_ms * 1000000) {
                const int sent = qbt_transmit(gCore, listen[next].bytes, listen[next].length);
                if (sent) printf("axrpuck bt: command %u refused: %d\n", next, sent);
                ++next;
            }
            pump(nullptr);
            qbt_step(gCore);
            waitUntil(nullptr, qbt_deadline(gCore));
        }
        if (gStage >= 4) {
            qbt_get_stats(gCore, &stats);
            const struct qbt_discovery_stats &d = stats.discovery;
            printf("axrpuck bt: listened: %u advertisements; scan parameters sent %u answered %u status %#x, on/off sent %u answered %u status %#x\n",
                   d.le_reports + d.le_extended_reports, d.sent[QBT_LE_SCAN_PARAMS], d.replied[QBT_LE_SCAN_PARAMS], d.status[QBT_LE_SCAN_PARAMS],
                   d.sent[QBT_LE_SCAN_ENABLE], d.replied[QBT_LE_SCAN_ENABLE], d.status[QBT_LE_SCAN_ENABLE]);
        }
        printf("axrpuck bt: shut down: %d\n", qbt_shutdown(gCore));
    }
    irqMask(nullptr, true);
    return e;
}

// What bluetoothd looks for before it starts a controller: a service named "bluetooth" that says H4 at 3.2 Mbaud. The numbers are
// little-endian words, as in Apple's device trees. BluetoothManager, and with it Settings, says "unavailable" while the daemon has no
// controller. As in UniXNU-sheng's BluetoothProbe.cpp, also into the device tree's node (deviceTreeNode below): the daemon may find that first.
bool publish() {
    uint8_t address[6];
    if (axrpuck_wireless_chip_id("unixnu-bluetooth", address)) return false;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        chosen->setProperty("mac-address-bluetooth0", address, sizeof address);   // MobileGestalt's BluetoothAddress
        chosen->release();
    }
    if (IORegistryEntry *node = deviceTreeNode()) {
        node->setProperty("local-mac-address", address, sizeof address);
        node->release();
    }
    uint32_t encoding = 1, speed = kBaud;
    IOService *platform = IOService::getPlatform(), *radio = new IOService;
    if (!radio || !radio->init()) return false;
    radio->setName("bluetooth");
    const bool good = platform && radio->setProperty("device_type", "bluetooth") &&
                      radio->setProperty("transport-encoding", &encoding, sizeof encoding) &&
                      radio->setProperty("transport-speed", &speed, sizeof speed) &&
                      radio->setProperty("local-mac-address", address, sizeof address) && radio->attach(platform);
    if (good) radio->registerService();   // stays for good
    else radio->release();
    return good;
}
int requestPower(void *, bool on) {
    uint32_t none = 0;
    if (!__atomic_compare_exchange_n(&gPowerRequest, &none, on ? 1u : 2u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return EBUSY;
    wake(nullptr);
    return 0;
}
int servicePower(bool on) {
    int e = 0;
    if (on && !gPowered) {
        e = powerOn();
        if (!e) e = boot();
        gPowered = !e;
    } else if (!on && gPowered) {
        e = qbt_shutdown(gCore);
        if (e < 0) e = -e;
        if (const int stopped = quiesce()) printf("axrpuck bt: service: the engine stopped by force (%d)\n", stopped);
        gPowered = false;
    }
    if (!gPowered) {
        irqMask(nullptr, true);
        powerOff();
    }
    struct qbt_info info = {};
    if (gCore) qbt_get_info(gCore, &info);
    qbt_transport_power_result(on, e, info.firmware, info.baud);
    printf("axrpuck bt: service: controller %s (%d)\n", gPowered ? "ready" : on ? "failed" : "off", e);
    return e;
}
void report(const char *when) {   // counts only
    struct qbt_stats s;
    qbt_get_stats(gCore, &s);
    const struct qbt_discovery_stats &d = s.discovery;
    printf("axrpuck bt: service: %s: sent %llu received %llu bytes, %llu malformed, %llu refused; classic scans %u (%#x) found %u; LE scans "
           "%u/%u (%#x/%#x) heard %u; engine error %d, %llu interrupts\n", when, s.tx_bytes, s.rx_bytes, s.malformed, s.tx_refused,
           d.sent[QBT_INQUIRY], d.status[QBT_INQUIRY], d.inquiry_results, d.sent[QBT_LE_SCAN_ENABLE], d.sent[QBT_LE_EXT_SCAN_ENABLE],
           d.status[QBT_LE_SCAN_ENABLE], d.status[QBT_LE_EXT_SCAN_ENABLE], d.le_reports + d.le_extended_reports, gGeni.error,
           gGeni.stats.interrupts);
}
// The controller's only executor from here on. A stopped controller starts again when BlueTool or bluetoothd's connection asks.
void serve() {
    constexpr uint64_t kSecond = 1000000000;
    static uint8_t out[2048];
    (void)servicePower(true);
    bool active = false;
    uint64_t closeAt = 0, reportAt = 0, reported = 0;
    for (;;) {
        const uint32_t request = __atomic_exchange_n(&gPowerRequest, 0u, __ATOMIC_ACQ_REL);
        if (request) (void)servicePower(request == 1);
        if (!gPowered) {
            active = false;
            closeAt = 0;
            assert_wait_timeout(reinterpret_cast<event_t>(&gPending), THREAD_UNINT, 1, NSEC_PER_SEC);
            if (__atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL)) clear_wait(current_thread(), THREAD_AWAKENED);
            else thread_block(THREAD_CONTINUE_NULL);
            continue;
        }
        pump(nullptr);
        const uint64_t now = nowNs(nullptr);
        if (const bool wanted = qbt_transport_active(); wanted != active) {
            active = wanted;
            qbt_set_service(gCore, active);
            closeAt = active ? 0 : now + kSecond / 2;
            reportAt = now + 20 * kSecond;
            printf("axrpuck bt: service: bluetoothd's channel is %s\n", active ? "open" : "closed");
        }
        size_t room = qbt_transmit_capacity(gCore);
        if (room > sizeof out) room = sizeof out;
        if (const uint32_t n = room ? qbt_transport_tx_take(out, static_cast<uint32_t>(room)) : 0) {
            if (const int e = qbt_transmit(gCore, out, n)) qbt_fail(gCore, e);
        }
        qbt_step(gCore);
        struct qbt_info info;
        qbt_get_info(gCore, &info);
        if (info.state == 3 || (closeAt && now >= closeAt)) {
            if (info.state == 3) printf("axrpuck bt: service: stopped by error %d\n", info.error);
            report("closing");
            (void)servicePower(false);
            continue;
        }
        if (active && now >= reportAt) {
            struct qbt_stats s;
            qbt_get_stats(gCore, &s);
            if (s.rx_bytes != reported) report("running");
            reported = s.rx_bytes;
            reportAt = now + 60 * kSecond;
        }
        waitUntil(nullptr, qbt_deadline(gCore));
    }
}
bool prepareService() {   // before the waits of the worker: bluetoothd may start first, and then waits for the result
    static const struct qbt_transport_ops transport = {nullptr, wake, requestPower};
    const int e = qbt_transport_init(&transport);
    const bool node = !e && publish();
    printf("axrpuck bt: service: transport %d, registry entry %s\n", e, node ? "published" : "missing");
    return node;
}
#else
bool prepareService() {
    printf("axrpuck bt: this kernel has no Bluetooth driver linked\n");
    return false;
}
void serve() {}
int patch() {
    printf("axrpuck bt: this kernel has no Bluetooth driver linked\n");
    return ENOSYS;
}
#endif

void waitForRadio() {
    for (unsigned i = 0; native_adsp_stats[0] < 1 && i < 100; ++i) IOSleep(100);          // the DSP thread maps what the votes go through
    for (unsigned i = 0; !axrpuck_wifi_settled && i < 1200; ++i) IOSleep(100);             // one change of the chip's enables at a time
}
void waitForFirmware() {
    uint8_t *probe = nullptr;
    uint64_t n = 0;
    for (unsigned i = 0; i < 120; ++i) {   // the add-on with the files is unpacked some time after the kernel starts
        if (!axrpuck_fw_load("/private/var/ngpu/fw/bt/hmtbtfw20.tlv", &probe, &n)) {axrpuck_fw_free(probe, n); break;}
        IOSleep(1000);
    }
}

void worker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "axrpuck-bt");
    if (gStage >= 5) {   // no settling time: bluetoothd is waiting
        if (prepareService()) {
            waitForRadio();
            waitForFirmware();
            serve();
        }
        thread_terminate(current_thread());
        return;
    }
    axrpuck_wcn_settle();
    if (axrpuck_wireless_windows()) {
        static const uint8_t pins[] = {AXRPUCK_PIN_BT_EN, AXRPUCK_PIN_SW_CTRL, AXRPUCK_PIN_BT_CTS, AXRPUCK_PIN_BT_RTS, AXRPUCK_PIN_BT_TX, AXRPUCK_PIN_BT_RX};
        for (const uint8_t p : pins) printf("axrpuck bt: gpio %u cfg %#x io %#x\n", p, gAxrpuckPins.rd(p * 0x1000u), gAxrpuckPins.rd(p * 0x1000u + 4));
        printf("axrpuck bt: clock votes %#x %#x %#x, root %#x %#x, engine clock %#x\n", gAxrpuckGcc.rd(kVoteEngine), gAxrpuckGcc.rd(kVoteAhb),
               gAxrpuckGcc.rd(kVoteCore), gAxrpuckGcc.rd(kRoot + 4), gAxrpuckGcc.rd(kRoot + 0x14), gAxrpuckGcc.rd(kHalts[4]));
    }
    if (gStage >= 2) {
        waitForRadio();
        int rc = powerOn();
        if (!rc) rc = version();
        printf("axrpuck bt: version read %s (%d)\n", rc ? "failed" : "done", rc);
        powerOff();
        if (!rc && gStage >= 3) {
            waitForFirmware();
            rc = powerOn();
            if (!rc) rc = patch();
            printf("axrpuck bt: patch and NVM %s (%d)\n", rc ? "failed" : "loaded", rc);
            powerOff();
        }
    }
    thread_terminate(current_thread());
}
}  // namespace

void axrpuck_bluetooth_start(void) {
    if (!PE_parse_boot_argn("bt", &gStage, sizeof gStage)) gStage = 0;
#if AXRPUCK_HAVE_QCABT
    const bool served = gStage >= 5;
#else
    const bool served = false;
#endif
    if (IORegistryEntry *node = served ? nullptr : deviceTreeNode()) {   // bluetoothd restarts for ever on a controller without an address
        node->setName("bluetooth-unused");
        node->setName("bluetooth-unused", gIODTPlane);
        node->removeProperty("device_type");
        node->release();
    }
    if (!gStage) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
