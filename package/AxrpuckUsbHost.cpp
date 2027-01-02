// SPDX-License-Identifier: BSD-2-Clause-Patent
// USB host on port 0, the display port (boot-arg usbh=1; more bits at gMode): the DWC3 core usb0 at 0xa600000 as a high-speed host under Apple's own
// xHCI driver. SuperSpeed when DisplayPort takes two of the port's four lanes and AxrpuckDp.cpp has started the PHY's USB3 half
// (axrpuck_usb3_phy; the glasses enumerate only there). High speed only when DisplayPort has all four, as Android does it
// (dwc3_msm_set_dp_mode with 4 lanes: maximum speed high, the pipe clock from UTMI). The QMP PHY and the redriver are not touched here.
// VBUS and the data role belong to the audio DSP's port manager (adsp=2 ucsi=1).
//
// The nub, the AppleUSBXHCI subclass and the SMMU table layout are from UniXNU's QcomDwc3 (QcomDwc3.cpp, BSD-2-Clause-Patent,
// Copyright (c) the UniXNU contributors), written there for the same core on SM8550.
//
// Register sources (reference only): the niobe Android DT (ssusb@a600000, dwc3@a600000, hsphy@88e3000, eusb2-repeater@fd00 of SID 7),
// gcc-niobe.c, tcsrcc-niobe.c, dwc3-msm-core.c (dwc3_otg_start_host, dwc3_msm_switch_utmi), repeater-qti-pmic-eusb2.c. The PHY's
// write list is the boot firmware's InitHSUSBPhySec, as AxrpuckUsbRepeater.cpp runs it on the twin PHY of port 1.
//
// PMIC writes (reviewed): only the volatile tuning, enable and clock-force registers of port 0's eUSB2 repeater (SID 7, 0xfd00), the
// ones and the values Android's repeater driver writes on every host start (DT qcom,param-override-seq and
// qcom,host-param-override-seq, EN_CTL1, FORCE_EN_5/FORCE_VAL_5). They return to their defaults with the PMIC's reset. No regulator
// is voted: both ports share L1D, L8B, L7B and L15B, and the debug link on port 1 already runs from them.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <libkern/c++/OSMetaClass.h>
#include <net/if.h>
#include <net/kpi_interface.h>
#include <netinet/in.h>
#include <pexpert/pexpert.h>
extern "C" {   // the header does not say so
#include <kern/timer_call.h>
}
#include "AxrpuckAdsp.h"
#include "AxrpuckSmmu.h"
#include "OriginalUsbXhciABI.h"

extern kmod_info_t g_kernel_kmod_info;
extern unsigned long gPhysBase, gPhysSize;
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern "C" IOReturn armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);
extern "C" IOReturn armcpu_spi_mask(uint32_t intid, bool masked);
extern "C" void axrpuck_usb_host_static_init(void) __asm__("__GLOBAL__sub_I_AxrpuckUsbHost.cpp");

namespace {
constexpr uint64_t kCore = 0x0a600000, kGlobals = kCore + 0xc000, kQscratchPage = kCore + 0xf8000, kGccUsb = 0x139000, kGccPhy = 0x112000,
                   kTcsrPage = 0x1ff1000, kPhy = 0x088e3000, kEud = 0x088e2000;
constexpr uint32_t kIrq = 32 + 133;
constexpr uint16_t kSid = 0x40;
// GCC_USB30_PRIM, from 0x139000. Master 200 MHz (GPLL0 600 MHz / 3: source 1, half divider 5), the DT's core-clk-rate: Android starts
// the host with it and goes down to core-clk-rate-hs only once a device is up.
constexpr uint32_t kBcr = 0x00, kGdsc = 0x04, kMasterCbcr = 0x18, kSleepCbcr = 0x24, kUtmiCbcr = 0x28, kMasterRcg = 0x2c, kUtmiRcg = 0x44,
                   kPipeCbcr = 0x68, kPipeMux = 0x6c, kCfgNocCbcr = 0x8c, kAggreCbcr = 0x90, kMasterCfg = 1u << 8 | 5u, kMasterCfgHs = 1u << 8 | 17u;
constexpr uint32_t kUsb2Clkref = 0x118;   // TCSR_USB2_CLKREF_EN: 0x1f40000 + 0xb1118
// From 0xa60c000.
constexpr uint32_t kGctl = 0x110, kGuctl1 = 0x11c, kGsnpsid = 0x120, kGuctl = 0x12c, kVersion = 0x1a0, kGusb2phycfg = 0x200,
                   kGusb3pipectl = 0x2c0, kGuctl3 = 0x60c, kGfladj = 0x630;
// From 0xa6f8000.
constexpr uint32_t kQsGeneralCfg = 0x808, kQsHsPhyCtrl = 0x810, kQsSsPhyCtrl = 0x830, kQsExtraInp = 0x9e4;

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
Window gGcc, gGccPhy, gTcsr, gPhy, gGlobals, gQs, gXhci, gGic, gLinkRegs;
bool gSuper;        // the port has USB3 on two lanes
unsigned gMode;     // usbh: 1 on; for comparison 2 the SuperSpeed side off, 4 the 66.67 MHz master clock, 8 a core soft reset; 16 the event trace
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
void update(const Window &w, uint32_t offset, uint32_t clear, uint32_t set) {wr(w, offset, (rd(w, offset) & ~clear) | set);}
bool waitBits(const Window &w, uint32_t offset, uint32_t mask, uint32_t value, unsigned ms) {
    for (unsigned i = 0; i < ms * 10; ++i) {
        if ((rd(w, offset) & mask) == value) return true;
        IODelay(100);
    }
    return (rd(w, offset) & mask) == value;
}

// ---- Clocks ----
bool rcg(uint32_t cmd, uint32_t cfg) {
    if ((rd(gGcc, cmd + 4) & 0x71fu) != cfg || (rd(gGcc, cmd) & 1u)) {
        update(gGcc, cmd + 4, 0x71fu, cfg);
        update(gGcc, cmd, 0, 1u);
    }
    return waitBits(gGcc, cmd, 1u, 0, 10);
}
// CLK_OFF clear, or the NOC handshake reports on (clk-branch.c, BRANCH_HALT_VOTED).
bool branch(uint32_t cbcr) {
    update(gGcc, cbcr, 0, 1u);
    for (unsigned i = 0; i < 1000; ++i) {
        const uint32_t v = rd(gGcc, cbcr);
        if (!(v >> 31) || ((v >> 28) & 7u) == 2u) return true;
        IODelay(10);
    }
    printf("axrpuck usb host: clock %#x stays off (%#x)\n", cbcr, rd(gGcc, cbcr));
    return false;
}
void pulse(const Window &w, uint32_t bcr) {
    update(w, bcr, 0, 1u);
    IODelay(200);
    update(w, bcr, 1u, 0);
    IODelay(20);
}
bool clocks() {
    printf("axrpuck usb host: before: gdsc %#x bcr %#x master %#x rcg %#x noc %#x aggre %#x utmi %#x sleep %#x clkref %#x\n",
           rd(gGcc, kGdsc), rd(gGcc, kBcr), rd(gGcc, kMasterCbcr), rd(gGcc, kMasterRcg + 4), rd(gGcc, kCfgNocCbcr), rd(gGcc, kAggreCbcr),
           rd(gGcc, kUtmiCbcr), rd(gGcc, kSleepCbcr), rd(gTcsr, kUsb2Clkref));
    update(gGcc, kGdsc, 1u, 1u << 11);   // SW_COLLAPSE off, RETAIN_FF_ENABLE on
    if (!waitBits(gGcc, kGdsc, 1u << 31, 1u << 31, 100)) {printf("axrpuck usb host: gdsc %#x\n", rd(gGcc, kGdsc)); return false;}
    pulse(gGcc, kBcr);
    if (!rcg(kMasterRcg, gMode & 4 ? kMasterCfgHs : kMasterCfg) || !rcg(kUtmiRcg, 0)) {printf("axrpuck usb host: clock source update stuck\n"); return false;}
    if (!branch(kCfgNocCbcr) || !branch(kMasterCbcr) || !branch(kAggreCbcr) || !branch(kSleepCbcr) || !branch(kUtmiCbcr)) return false;
    if (gSuper) {
        update(gGcc, kPipeMux, 3u, 0);   // GCC_USB3_PRIM_PHY_PIPE_CLK_SRC: the PHY
        update(gGcc, kPipeCbcr, 0, 1u);  // its status says nothing (BRANCH_HALT_DELAY)
        IODelay(10);
    }
    update(gTcsr, kUsb2Clkref, 0, 1u);
    IODelay(20);
    return true;
}

// ---- The port's eUSB2 repeater (PMIC arbiter v7, this EE's own channels of one APID; see AxrpuckUsbRepeater.cpp) ----
constexpr uint64_t kSpmiCore = 0xc400000, kSpmiCnfg = 0xc42d000, kSpmiObs = 0xc440000, kSpmiChn = 0xc500000;
constexpr uint32_t kPpid = 0x7fd;
Window gObs, gChn;
int spmiWait(const Window &w) {
    for (unsigned n = 0; n < 10000; ++n) {
        const uint32_t s = rd(w, 0x08);
        if (s & 1u) return (s & 0xeu) ? int(s) : 0;
        IODelay(1);
    }
    return -1;
}
// The arbiter drops or fails a transaction now and then while the other processors use the bus: a few tries, each failure in the log.
bool spmiAgain(const char *what, uint8_t address, int rc, unsigned &tries) {
    if (!rc) return false;
    printf("axrpuck usb host: repeater %s %#x: status %#x, try %u\n", what, address, (unsigned)rc, tries + 1);
    IODelay(200);
    return ++tries < 5;
}
int spmiRead(uint8_t address, uint8_t *value) {
    unsigned tries = 0;
    int rc;
    do {
        wr(gObs, 0, 1u << 27 | uint32_t(address) << 4);
        rc = spmiWait(gObs);
    } while (spmiAgain("read", address, rc, tries));
    if (!rc) *value = uint8_t(rd(gObs, 0x18));
    return rc;
}
int spmiWrite(uint8_t address, uint8_t value) {
    unsigned tries = 0;
    int rc;
    do {
        wr(gChn, 0x10, value);
        wr(gChn, 0, uint32_t(address) << 4);
        rc = spmiWait(gChn);
    } while (spmiAgain("write", address, rc, tries));
    return rc;
}
int spmiSet(uint8_t address, uint8_t bits) {
    uint8_t v = 0;
    const int rc = spmiRead(address, &v);
    return rc ? rc : spmiWrite(address, v | bits);
}
void repeaterReport(const char *when) {
    static const uint8_t regs[] = {0x08, 0x09, 0x0a, 0x40, 0x41, 0x46, 0x50, 0x57, 0xe8, 0xed};
    uint8_t v[sizeof regs] = {};
    int rc = 0;
    for (size_t i = 0; i < sizeof regs && !rc; ++i) rc = spmiRead(regs[i], &v[i]);
    printf("axrpuck usb host: repeater %s: rc %d st %#x infra %#x drop %#x mode %#x hiz %#x en %#x t50 %#x t57 %#x f5 %#x/%#x\n", when, rc,
           v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9]);
}
bool repeater() {
    Window core = {}, cnfg = {};
    if (!mapWindow(core, kSpmiCore, 0x3000) || !mapWindow(cnfg, kSpmiCnfg, 0x4000)) return false;
    const uint32_t version = rd(core, 0), apids = rd(core, 4) & 0x7ffu;
    int apid = -1;
    uint32_t owner = ~0u;
    if ((version >> 28) == 7 && apids <= 1024)
        for (uint32_t i = 0; i < apids; ++i) {
            const uint32_t map = rd(core, 0x2000 + 4 * i);
            if (!map || ((map >> 8) & 0xfff) != kPpid) continue;
            const uint32_t ee = rd(cnfg, 4 * i) & 7u;
            if (apid < 0 || ee == 0) {apid = int(i); owner = ee;}
        }
    core.map->release();
    cnfg.map->release();
    if (apid < 0 || owner != 0 || !mapWindow(gObs, kSpmiObs + 0x20u * uint32_t(apid), 0x20) ||
        !mapWindow(gChn, kSpmiChn + 0x1000ull * uint32_t(apid), 0x1000)) {
        printf("axrpuck usb host: repeater channel: arbiter %#x apid %d owner %u\n", version, apid, owner);
        return false;
    }
    uint8_t type = 0, subtype = 0, status = 0;
    if (spmiRead(0x04, &type) || spmiRead(0x05, &subtype)) return false;
    printf("axrpuck usb host: repeater apid %d type %#x/%#x\n", apid, type, subtype);
    repeaterReport("before");
    int rc = spmiSet(0x46, 0x80);               // EN_CTL1: RPTR_EN
    if (!rc) rc = spmiWrite(0x50, 0x03);        // the DT's overrides (value, register): crossover, pre-emphasis
    if (!rc) rc = spmiWrite(0x57, 0x05);
    if (!rc) rc = spmiSet(0xe8, 0x40);          // host: the 19.2 MHz clock forced on (CM.Lx workaround)
    if (!rc) rc = spmiSet(0xed, 0x40);
    for (unsigned i = 0; !rc && i < 20; ++i) {
        rc = spmiRead(0x08, &status);
        if (status & 0x80) break;
        IODelay(20);
    }
    repeaterReport("after");
    return !rc && (status & 0x80);
}

// ---- eUSB2 PHY ----
void phyInit() {
    pulse(gGccPhy, 0);                  // GCC_QUSB2PHY_PRIM_BCR
    wr(gPhy, 0x94, 2);                  // CFG0 CMN_CTRL_OVERRIDE_EN
    wr(gPhy, 0x50, 2);                  // UTMI_CTRL5 POR
    IODelay(100);
    wr(gPhy, 0x54, 9);                  // PHY_ENABLE, RETENABLEN
    wr(gPhy, 0x130, 4);                 // APB_LOGIC_RESET
    wr(gPhy, 0x98, 0);
    wr(gPhy, 0xb8, 1);                  // FSEL_SEL
    wr(gPhy, 0x54, 0x49);               // FSEL 38.4 MHz
    wr(gPhy, 0x5c, 0xc8);
    wr(gPhy, 0x60, 0);
    wr(gPhy, 0x58, 2);
    wr(gPhy, 0x68, 0x21);
    wr(gPhy, 0x6c, 0x50);
    wr(gPhy, 0x70, 0);
    wr(gPhy, 0x64, 0x17);
    wr(gPhy, 0x58, 0);                  // the DT's qcom,param-override-seq of this PHY
    wr(gPhy, 0x64, 0x1f);
    wr(gPhy, 0x3c, 1);                  // UTMI_CTRL0 SLEEPM
    wr(gPhy, 0x54, 0x4b);
    wr(gPhy, 0x50, 0);                  // POR released
    wr(gPhy, 0x64, 0x17);
    wr(gPhy, 0x94, 0);
    IODelay(200);
}

// ---- DMA: the stream's own domain, an identity map of XNU's memory and nothing else ----
AxrpuckSmmuDomain gDomain;
IOBufferMemoryDescriptor *gTables;
bool dmaDomain() {
    constexpr uint64_t kGiB = 1ull << 30, kBlock = 1ull << 21, kAttributes = 0x0060000000000f41ull;  // XN, nG, AF, inner shareable, RW, write-back
    const uint64_t first = gPhysBase & ~(kBlock - 1), last = (gPhysBase + gPhysSize + kBlock - 1) & ~(kBlock - 1);
    if (last <= first || last > 64 * kGiB) return false;
    gTables = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), 3 * 4096, 0x0000fffffffff000ull);
    if (!gTables || gTables->prepare() != kIOReturnSuccess) return false;
    uint64_t *l1 = static_cast<uint64_t *>(gTables->getBytesNoCopy());
    IOByteCount segment = 0;
    const uint64_t pa = gTables->getPhysicalSegment(0, &segment, kIOMemoryMapperNone);
    if (!l1 || !pa || (pa & 0xfff) || segment < 3 * 4096) return false;
    memset(l1, 0, 3 * 4096);
    unsigned partial = 0;
    for (uint64_t g = first & ~(kGiB - 1); g < last; g += kGiB) {
        if (g >= first && g + kGiB <= last) {l1[g >> 30] = g | kAttributes; continue;}
        if (++partial > 2) return false;    // at most the first and the last
        l1[g >> 30] = (pa + 4096 * partial) | 3;
        for (unsigned i = 0; i < 512; ++i) {
            const uint64_t at = g + i * kBlock;
            if (at >= first && at < last) l1[512 * partial + i] = at | kAttributes;
        }
    }
    for (uintptr_t a = (uintptr_t)l1; a < (uintptr_t)l1 + 3 * 4096; a += 64) __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
    printf("axrpuck usb host: DMA window %#llx..%#llx\n", first, last);
    return axrpuck_smmu_attach("usb0", kSid, 0, pa, 28, true, &gDomain);
}

// ---- The core ----
void coreHost() {
    // The pipe clock (dwc3_msm_switch_utmi): from the SuperSpeed PHY, or from UTMI when this core has none.
    update(gQs, kQsGeneralCfg, 0, 1u << 8);
    IODelay(100);
    if (gSuper) update(gQs, kQsGeneralCfg, 1u << 0 | 1u << 3, 0);
    else update(gQs, kQsGeneralCfg, 0, 1u << 0 | 1u << 3);
    IODelay(100);
    update(gQs, kQsGeneralCfg, 1u << 8, 0);
    update(gQs, kQsHsPhyCtrl, 1u << 20, 0);   // no VBUS override in host mode
    update(gQs, kQsSsPhyCtrl, 1u << 24, 0);
    if (gMode & 2) update(gQs, kQsExtraInp, 0, 1u << 5);      // EXTRA_INP_SS_DISABLE (dwc3_msm_host_ss_powerdown)
    // __dwc3_set_mode: the port capability. The core is fresh from its block reset, and from 1.90a on Linux gives a DWC_usb31 no soft
    // reset between the roles.
    if (gMode & 8) {
        update(gGlobals, kGctl, 0, 1u << 11);
        IOSleep(100);
        update(gGlobals, kGctl, 1u << 11, 0);
        IOSleep(1);
    }
    update(gGlobals, kGctl, 3u << 12 | 3u << 4 | 1u << 3 | 1u << 0, 1u << 12);  // host; no scale-down, scrambling on, clock gating on
    update(gGlobals, kGusb2phycfg, 1u << 6, 1u << 8);        // snps,dis_u2_susphy_quirk; ENBLSLPM
    update(gGlobals, kGuctl1, 0, 1u << 8);                   // L1_SUSP_THRLD_EN_FOR_HOST (dwc3_en_sleep_mode)
    update(gGlobals, kGusb3pipectl, 0, 1u << 17);
    // dwc3_otg_start_host: control stages in different microframes; the DWC_usb31 1.70a+ workarounds for endpoints that keep NAKing.
    update(gGlobals, kGuctl, 0, 1u << 17);
    if ((rd(gGlobals, kGsnpsid) >> 16) == 0x3331 && rd(gGlobals, kVersion) >= 0x3137302a) {
        update(gGlobals, kGuctl1, 7u << 21, 1u << 21);
        update(gGlobals, kGuctl3, 0, 1u << 16);
    }
}
}  // namespace

// The controller's provider: the register window and the core interrupt, in the terms IOFilterInterruptEventSource uses.
// Three interrupts, one per interrupter of the controller. Apple's driver asks for them by index until one is refused and services each
// interrupter's event ring from its own: 0 commands and ports, 1 control, bulk and interrupt transfers, 2 isochronous transfers. The
// device tree has the line of interrupter 0 only (SPI 133; Android gives number 2 to the audio DSP). 1 and 2 are looked at every
// millisecond, in interrupt context, by their pending bits (IMAN).
constexpr unsigned kInterrupters = 3;
class AxrpuckUsbHostNub : public IOService {
    OSDeclareDefaultStructors(AxrpuckUsbHostNub)
    struct Source {IOInterruptAction action; OSObject *target; void *refcon; bool enabled;};
    Source sources[kInterrupters] = {};
    bool attached = false;
    timer_call_t timer = nullptr;
    uint64_t period = 0;
    void deliver(unsigned n) {
        counts[n] = counts[n] + 1;
        if (IOInterruptAction action = __atomic_load_n(&sources[n].action, __ATOMIC_ACQUIRE)) action(sources[n].target, sources[n].refcon, this, (int)n);
    }
    static void primary(void *context) {static_cast<AxrpuckUsbHostNub *>(context)->deliver(0);}
    static void tick(timer_call_param_t context, timer_call_param_t) {
        AxrpuckUsbHostNub *self = static_cast<AxrpuckUsbHostNub *>(context);
        const uint32_t runtime = rd(gXhci, 0x18) & ~0x1fu;
        for (unsigned n = 1; n < kInterrupters; ++n) {
            if (!__atomic_load_n(&self->sources[n].enabled, __ATOMIC_ACQUIRE)) continue;
            const uint32_t iman = rd(gXhci, runtime + 0x20 + 32 * n);
            if ((gMode & 16) && n == 1) self->findLine(iman & 1);
            if (!(iman & 1)) continue;
            wr(gXhci, runtime + 0x20 + 32 * n, iman);   // write 1 to clear, the enable bit as it is
            self->deliver(n);
        }
        timer_call_enter(self->timer, mach_absolute_time() + self->period, TIMER_CALL_SYS_CRITICAL);
    }
    // With the event trace: which shared interrupts are pending at the interrupt controller whenever interrupter 1 is, and not otherwise.
    void findLine(bool pending) {
        unsigned &n = samples[pending];
        if (!gGic.map || n >= 40) return;
        ++n;
        for (unsigned w = 1; w < 31; ++w) {
            const uint32_t now = rd(gGic, 0x200 + 4 * w);
            if (pending) always[w] &= now; else never[w] |= now;
        }
    }
public:
    volatile uint32_t counts[kInterrupters] = {};
    unsigned samples[2] = {};
    uint32_t always[31], never[31] = {};
    bool init(OSDictionary *properties = nullptr) override {
        if (!IOService::init(properties)) return false;
        memset(always, 0xff, sizeof always);
        return true;
    }
    IOReturn getInterruptType(int source, int *type) override {
        if (source < 0 || source >= (int)kInterrupters || !type) return kIOReturnNoInterrupt;
        *type = kIOInterruptTypeLevel;
        return kIOReturnSuccess;
    }
    IOReturn registerInterrupt(int source, OSObject *owner, IOInterruptAction handler, void *context) override {
        if (source < 0 || source >= (int)kInterrupters || !handler) return kIOReturnNoInterrupt;
        Source &s = sources[source];
        if (s.action) return kIOReturnNoResources;
        s.target = owner; s.refcon = context;
        __atomic_store_n(&s.action, handler, __ATOMIC_RELEASE);
        if (source) {
            if (!timer) {
                nanoseconds_to_absolutetime(1000000, &period);
                timer = timer_call_alloc(tick, this);
                timer_call_enter(timer, mach_absolute_time() + period, TIMER_CALL_SYS_CRITICAL);
            }
            return kIOReturnSuccess;    // off until the event source is enabled
        }
        if (!attached) {
            const IOReturn rc = armcpu_spi_attach(kIrq, false, primary, this, nullptr, nullptr);
            if (rc != kIOReturnSuccess) {printf("axrpuck usb host: interrupt attach %#x\n", rc); s.action = nullptr; return kIOReturnNoResources;}
            attached = true;
        }
        armcpu_spi_mask(kIrq, true);    // until the event source is enabled
        return kIOReturnSuccess;
    }
    IOReturn unregisterInterrupt(int source) override {
        if (disableInterrupt(source) != kIOReturnSuccess) return kIOReturnNoInterrupt;
        __atomic_store_n(&sources[source].action, nullptr, __ATOMIC_RELEASE);
        return kIOReturnSuccess;
    }
    IOReturn enableInterrupt(int source) override {return enable(source, true);}
    IOReturn disableInterrupt(int source) override {return enable(source, false);}
    IOReturn enable(int source, bool on) {
        if (source < 0 || source >= (int)kInterrupters) return kIOReturnNoInterrupt;
        if (source) __atomic_store_n(&sources[source].enabled, on, __ATOMIC_RELEASE);
        else armcpu_spi_mask(kIrq, !on);
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(AxrpuckUsbHostNub, IOService)

// Apple's xHCI driver as it is on a PCI controller, with what Linux's dwc3 host glue requires of the core.
class AxrpuckXhci : public AppleUSBXHCI {
    OSDeclareDefaultStructors(AxrpuckXhci)
public:
    // An idle port would let the family drop the controller's power, and what wakes it on Apple's hardware is a cable report this class
    // does not have: kPowerStateOn for as long as it exists.
    uint32_t XHCI_DESIRED_POWER() override {return 3;}
    // write-64-hi-lo-quirk: a 64-bit register is two 32-bit accesses, the high half written first.
    uint64_t XHCI_READ64(void *base, uint32_t offset) override {
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        const uint64_t low = at[0];
        return low | (uint64_t)at[1] << 32;
    }
    void XHCI_WRITE64(void *base, uint32_t offset, uint64_t value) override {
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        at[1] = (uint32_t)(value >> 32);
        __asm__ volatile("dsb sy" ::: "memory");
        at[0] = (uint32_t)value;
        __asm__ volatile("dsb sy" ::: "memory");
    }
};
OSDefineMetaClassAndStructors(AxrpuckXhci, AppleUSBXHCI)

namespace {
AxrpuckUsbHostNub *gNub;
AxrpuckXhci *gHost;

bool bringUp() {
    Window eud = {};
    if (!mapWindow(gGcc, kGccUsb, 0x1000) || !mapWindow(gGccPhy, kGccPhy, 0x1000) || !mapWindow(gTcsr, kTcsrPage, 0x1000) ||
        !mapWindow(gPhy, kPhy, 0x1000) || !mapWindow(gGlobals, kGlobals, 0x1000) || !mapWindow(gQs, kQscratchPage, 0x1000) ||
        !mapWindow(gXhci, kCore, 0x8000) || !mapWindow(gLinkRegs, kCore + 0xd000, 0x1000) || !mapWindow(eud, kEud, 0x1000)) {
        printf("axrpuck usb host: map failed\n");
        return false;
    }
    if (!clocks()) return false;
    printf("axrpuck usb host: core %#x version %#x, eud enable %#x\n", rd(gGlobals, kGsnpsid), rd(gGlobals, kVersion), rd(eud, 0));
    eud.map->release();
    const uint32_t id = rd(gGlobals, kGsnpsid) >> 16;
    if (id != 0x5533 && id != 0x3331 && id != 0x3332) return false;
    if (!dmaDomain()) {printf("axrpuck usb host: no DMA domain\n"); return false;}
    if (!repeater()) {printf("axrpuck usb host: the repeater is not up\n"); return false;}
    phyInit();
    coreHost();
    printf("axrpuck usb host: gctl %#x usb2phycfg %#x guctl %#x/%#x/%#x general %#x; xhci cap %#x hcs1 %#x hcc1 %#x\n", rd(gGlobals, kGctl),
           rd(gGlobals, kGusb2phycfg), rd(gGlobals, kGuctl), rd(gGlobals, kGuctl1), rd(gGlobals, kGuctl3), rd(gQs, kQsGeneralCfg),
           rd(gXhci, 0), rd(gXhci, 4), rd(gXhci, 0x10));
    return true;
}

bool publish() {
    AxrpuckUsbHostNub *nub = OSTypeAlloc(AxrpuckUsbHostNub);
    // DWC3_XHCI_REGS_END: the host registers below the global ones.
    IODeviceMemory *range = IODeviceMemory::withRange(kCore, 0x8000);
    OSArray *ranges = range ? OSArray::withObjects((const OSObject **)&range, 1) : nullptr;
    OSData *zero = OSData::withBytes("\0\0\0\0", 4);
    const char *failed = "allocation";
    if (nub && nub->init() && ranges && zero) {
        nub->setDeviceMemory(ranges);
        nub->setName("usb-host0");
        nub->setProperty("bus-number", zero);
        failed = "nub attach";
        if (nub->attach(IOService::getPlatform())) {
            nub->registerService();
            AxrpuckXhci *host = OSTypeAlloc(AxrpuckXhci);
            failed = "controller init";
            if (host && host->init()) {
                failed = "controller attach";
                if (host->attach(nub)) {
                    failed = host->start(nub) ? nullptr : "controller start";
                    if (failed) host->detach(nub);
                    else gHost = host;   // our reference stays: the port lasts as long as the system
                }
            }
            if (failed) OSSafeReleaseNULL(host);
        }
    }
    OSSafeReleaseNULL(ranges);
    OSSafeReleaseNULL(range);
    OSSafeReleaseNULL(zero);
    if (failed) printf("axrpuck usb host: %s failed\n", failed);
    gNub = nub;
    return !failed;
}

// The core's registers in the order of Android's regdump, to compare with.
void dumpCore() {
    printf("axrpuck usb host: gsbuscfg %#x %#x txthr %#x rxthr %#x gctl %#x gsts %#x guctl1 %#x guctl %#x guctl3 %#x gfladj %#x usb2phy %#x "
           "usb3pipe %#x extra %#x\n", rd(gGlobals, 0x100), rd(gGlobals, 0x104), rd(gGlobals, 0x108), rd(gGlobals, 0x10c), rd(gGlobals, kGctl),
           rd(gGlobals, 0x118), rd(gGlobals, kGuctl1), rd(gGlobals, kGuctl), rd(gGlobals, kGuctl3), rd(gGlobals, kGfladj),
           rd(gGlobals, kGusb2phycfg), rd(gGlobals, kGusb3pipectl), rd(gQs, kQsExtraInp));
    printf("axrpuck usb host: txfifo %#x %#x %#x %#x %#x %#x rxfifo %#x %#x %#x %#x %#x %#x\n", rd(gGlobals, 0x300), rd(gGlobals, 0x304),
           rd(gGlobals, 0x308), rd(gGlobals, 0x30c), rd(gGlobals, 0x310), rd(gGlobals, 0x314), rd(gGlobals, 0x380), rd(gGlobals, 0x384),
           rd(gGlobals, 0x388), rd(gGlobals, 0x38c), rd(gGlobals, 0x390), rd(gGlobals, 0x394));
}
// A connected port without a device: is the frame counter running, and what the core's debug registers say.
void dumpStuck() {
    const uint32_t runtime = rd(gXhci, 0x18) & 0x7fe0u;
    const uint32_t frame = rd(gXhci, runtime);
    IODelay(1000);
    printf("axrpuck usb host: waiting: mfindex %#x, 1 ms later %#x; gsts %#x fifospace %#x ltssm %#x lnmcc %#x bmu %#x buserr %#x%08x pwr %#x "
           "general %#x sts %#x\n", frame, rd(gXhci, runtime), rd(gGlobals, 0x118), rd(gGlobals, 0x160), rd(gGlobals, 0x164), rd(gGlobals, 0x168),
           rd(gGlobals, 0x16c), rd(gGlobals, 0x134), rd(gGlobals, 0x130), rd(gQs, 0x858), rd(gQs, kQsGeneralCfg), rd(gQs, 0x8f8));
}

uint32_t number(IORegistryEntry *entry, const char *key) {
    OSObject *value = entry->copyProperty(key);
    OSNumber *n = OSDynamicCast(OSNumber, value);
    const uint32_t v = n ? n->unsigned32BitValue() : 0;
    OSSafeReleaseNULL(value);
    return v;
}
// A USB Ethernet adapter's interface: a line when the link, flags or addresses change, and one every 30 s while packets move. Only the
// kind and prefix of an address are printed, enough to tell DHCP from a self-assigned one.
void reportNetwork() {
    static uint32_t lastState = ~0u;
    static uint64_t lastPackets;
    static unsigned round;
    ifnet_t en = nullptr;
    if (ifnet_find_by_name("en0", &en) || !en) return;
    struct ifnet_stats_param stats = {};
    ifnet_stat(en, &stats);
    uint32_t v4 = 0, v6Local = 0, v6Other = 0;
    ifaddr_t *addresses = nullptr;
    if (!ifnet_get_address_list(en, &addresses) && addresses) {
        for (unsigned i = 0; addresses[i]; ++i) {
            struct sockaddr_storage at = {};
            if (ifaddr_address(addresses[i], reinterpret_cast<sockaddr *>(&at), sizeof at)) continue;
            if (at.ss_family == AF_INET) v4 = ntohl(reinterpret_cast<sockaddr_in *>(&at)->sin_addr.s_addr);
            else if (at.ss_family == AF_INET6) ++(IN6_IS_ADDR_LINKLOCAL(&reinterpret_cast<sockaddr_in6 *>(&at)->sin6_addr) ? v6Local : v6Other);
        }
        ifnet_free_address_list(addresses);
    }
    uint32_t link = 0, speed = 0;
    OSDictionary *match = IOService::nameMatching("AppleUSBNCMData");
    IOService *data = match ? IOService::copyMatchingService(match) : nullptr;
    if (data) {link = number(data, "IOLinkStatus"); speed = number(data, "IOLinkSpeed");}
    OSSafeReleaseNULL(data);
    OSSafeReleaseNULL(match);
    const uint32_t flags = ifnet_flags(en), state = flags ^ link << 16 ^ v4 * 31u ^ v6Local << 24 ^ v6Other << 28;
    const uint64_t packets = stats.packets_in + stats.packets_out;
    if (state != lastState || (++round >= 15 && packets != lastPackets)) {
        printf("axrpuck usb host: en0 flags %#x link %#x speed %u, in %llu packets %llu bytes %llu errors, out %llu packets %llu bytes %llu "
               "errors, ipv4 %u.%u.x.x, ipv6 %u link-local %u other\n", flags, link, speed, stats.packets_in, stats.bytes_in, stats.errors_in,
               stats.packets_out, stats.bytes_out, stats.errors_out, v4 >> 24, v4 >> 16 & 0xff, v6Local, v6Other);
        lastState = state;
        lastPackets = packets;
        round = 0;
    }
    ifnet_release(en);
}
// One line for the controller and one per device, printed when they changed.
uint32_t gDevices;
void report() {
    static uint32_t lastState = ~0u, lastDevices = ~0u;
    const uint32_t op = rd(gXhci, 0) & 0xffu, ports = rd(gXhci, 4) >> 24;
    const uint32_t cmd = rd(gXhci, op), status = rd(gXhci, op + 4);
    const uint32_t port1 = rd(gXhci, op + 0x400), port2 = ports > 1 ? rd(gXhci, op + 0x410) : 0;
    const AxrpuckSmmuFault fault = axrpuck_smmu_fault(&gDomain);
    const uint32_t state = cmd ^ (status & ~0x18u) * 3u ^ port1 * 5u ^ port2 * 7u ^ fault.fsr;
    if (state != lastState) {
        printf("axrpuck usb host: cmd %#x sts %#x portsc %#x %#x of %u, power %u, irqs %u/%u/%u, smmu fsr %#x far %#llx\n", cmd, status, port1, port2,
               ports, (unsigned)gHost->getPowerState(), gNub->counts[0], gNub->counts[1], gNub->counts[2], fault.fsr, fault.address);
        lastState = state;
        if (gSuper && ports > 1) {
            // DWC31_LINK_GDBGLTSSM, a few times in a row: where the SuperSpeed link's training gets to.
            uint32_t seen[8];
            for (uint32_t &s : seen) {s = rd(gLinkRegs, 0x50); IODelay(500);}
            printf("axrpuck usb host: link %#x %#x %#x %#x %#x %#x %#x %#x pipectl %#x\n", seen[0], seen[1], seen[2], seen[3], seen[4], seen[5],
                   seen[6], seen[7], rd(gGlobals, kGusb3pipectl));
        }
    }
    OSDictionary *match = IOService::serviceMatching("IOUSBHostDevice");
    OSIterator *devices = match ? IOService::getMatchingServices(match) : nullptr;
    OSArray *found = OSArray::withCapacity(8);
    uint32_t sum = 0;
    while (OSObject *object = devices ? devices->getNextObject() : nullptr) {
        IORegistryEntry *entry = OSDynamicCast(IORegistryEntry, object);
        if (!entry || !found) continue;
        found->setObject(entry);
        sum = sum * 31u + (number(entry, "idVendor") << 16 ^ number(entry, "idProduct") ^ number(entry, "locationID"));
    }
    if (found) gDevices = found->getCount();
    if (found && sum != lastDevices) {
        printf("axrpuck usb host: %u devices\n", found->getCount());
        for (unsigned i = 0; i < found->getCount(); ++i) {
            IORegistryEntry *entry = OSDynamicCast(IORegistryEntry, found->getObject(i));
            if (!entry) continue;
            printf("axrpuck usb host:   %04x:%04x at %#x, class %u, speed %u, configuration %u, \"%s\"\n", number(entry, "idVendor"),
                   number(entry, "idProduct"), number(entry, "locationID"), number(entry, "bDeviceClass"), number(entry, "USBSpeed"),
                   number(entry, "kUSBCurrentConfiguration"), entry->getName());
        }
        lastDevices = sum;
    }
    static unsigned stuck;
    if (found && !found->getCount() && (port1 & 1) && (cmd & 1) && stuck < 8) {
        if (!stuck++) dumpCore();
        dumpStuck();
    }
    OSSafeReleaseNULL(found);
    OSSafeReleaseNULL(devices);
    OSSafeReleaseNULL(match);
}

// usbh bit 4 (16): the controller's own record of what happened, the event rings of interrupters 0 and 1, read next to the driver (nothing is
// written): every event with its completion code, the command it answers, and for a transfer that was stopped or failed what the
// controller had: the endpoint context and the requests at its dequeue pointer.
// The driver's rings and contexts are ordinary memory: a cached read-only mapping of the one page an address is in, kept
// (the last 16). Never its neighbours: they may be page tables, and mapping one of those is a panic.
const uint64_t *traceMap(uint64_t address) {
    static struct {uint64_t page; IOMemoryMap *map;} pages[16];
    static unsigned used;
    const uint64_t page = address & ~(uint64_t)PAGE_MASK;
    if (page < gPhysBase || page + PAGE_SIZE > gPhysBase + gPhysSize) return nullptr;
    IOMemoryMap *map = nullptr;
    for (unsigned i = 0; i < used && i < 16; ++i) if (pages[i].page == page) map = pages[i].map;
    if (!map) {
        IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(page, PAGE_SIZE, kIODirectionIn, nullptr);
        map = memory ? memory->map(kIOMapAnywhere | kIOMapReadOnly) : nullptr;
        OSSafeReleaseNULL(memory);
        if (!map) return nullptr;
        if (used >= 16) OSSafeReleaseNULL(pages[used % 16].map);
        pages[used++ % 16] = {page, map};
        if (used == 32) used = 16;
    }
    return reinterpret_cast<const uint64_t *>(map->getVirtualAddress() + (address & PAGE_MASK));
}
void traceEndpoint(unsigned slot, unsigned ep) {
    const uint32_t op = rd(gXhci, 0) & 0xffu;
    const unsigned bytes = rd(gXhci, 0x10) & 4 ? 64 : 32;
    const uint64_t array = (uint64_t)rd(gXhci, op + 0x34) << 32 | (rd(gXhci, op + 0x30) & ~0x3fu);
    const uint64_t *entry = traceMap(array + 8 * slot), *slotCtx = entry ? traceMap(*entry) : nullptr, *ctx = entry ? traceMap(*entry + bytes * ep) : nullptr;
    if (!slotCtx || !ctx) return;
    const uint64_t dequeue = ctx[1] & ~0xfull;
    printf("axrpuck usb ev:  slot %u %#llx %#llx ep %u ctx %#llx %#llx %#llx dequeue %#llx\n", slot, slotCtx[0], slotCtx[1], ep, ctx[0], ctx[1],
           ctx[2], dequeue);
    for (unsigned i = 0; i < 4; ++i) {
        const uint64_t *trb = traceMap(dequeue + 16 * i);
        if (trb) printf("axrpuck usb ev:  trb %u: %#llx %#llx\n", i, trb[0], trb[1]);
    }
}
struct EventTrace {uint64_t base; const uint64_t *ring; uint32_t size, next, cycle, seen, printed, behindPrinted, lastDriver;};
EventTrace gTraces[2];
void traceEvents(unsigned n0) {
    EventTrace &t = gTraces[n0];
    uint64_t &base = t.base;
    const uint64_t *&ring = t.ring;
    uint32_t &size = t.size, &next = t.next, &cycle = t.cycle, &seen = t.seen, &printed = t.printed, &behindPrinted = t.behindPrinted,
             &lastDriver = t.lastDriver;
    const uint32_t rt = (rd(gXhci, 0x18) & ~0x1fu) + 0x20 + 32 * n0;
    if (!ring) {
        if (!(rd(gXhci, rd(gXhci, 0) & 0xffu) & 1)) return;
        const uint64_t *erst = traceMap((uint64_t)rd(gXhci, rt + 0x14) << 32 | (rd(gXhci, rt + 0x10) & ~0x3fu));
        if (!erst) return;
        base = erst[0] & ~0x3full;
        size = (uint32_t)erst[1] & 0xffffu;
        printf("axrpuck usb ev%u: ring %#llx, %u entries, segments %u, imod %#x\n", n0, base, size, rd(gXhci, rt + 8), rd(gXhci, rt + 4));
        if (!size || base < gPhysBase || base + size * 16ull > gPhysBase + gPhysSize) return;
        IOMemoryDescriptor *memory = IOMemoryDescriptor::withAddressRange(base, size * 16, kIODirectionIn, nullptr);
        IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapReadOnly) : nullptr;   // kept
        OSSafeReleaseNULL(memory);
        if (!map) return;
        cycle = 1; lastDriver = ~0u;
        ring = reinterpret_cast<const uint64_t *>(map->getVirtualAddress());
    }
    for (unsigned n = 0; n < size; ++n) {
        const uint64_t high = __atomic_load_n(&ring[2 * next + 1], __ATOMIC_ACQUIRE), pointer = ring[2 * next];
        const uint32_t status = (uint32_t)high, control = (uint32_t)(high >> 32), type = control >> 10 & 63, code = status >> 24;
        if ((control & 1) != cycle) break;
        ++seen;
        const bool odd = type != 39 && code != 1 && code != 13;
        if (type != 39 && (printed < 300 || (odd && printed < 600))) {
            ++printed;
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
            const uint64_t *trb = type == 33 || type == 32 ? traceMap(pointer) : nullptr;
            printf("axrpuck usb ev%u: %u at %llu ms type %u code %u slot %u ep %u left %u ptr %#llx: %#llx %#llx\n", n0, seen, ns / 1000000, type, code,
                   control >> 24, control >> 16 & 31, status & 0xffffffu, pointer, trb ? trb[0] : 0, trb ? trb[1] : 0);
            if (odd && type == 32) traceEndpoint(control >> 24, control >> 16 & 31);
        }
        if (++next == size) {next = 0; cycle ^= 1;}
    }
    const uint64_t dequeue = (uint64_t)rd(gXhci, rt + 0x1c) << 32 | rd(gXhci, rt + 0x18);
    const uint32_t driver = (uint32_t)(((dequeue & ~0xfull) - base) / 16), behind = (next + size - driver) % size;
    if (behind && driver == lastDriver && behindPrinted < 60) {   // the same place as 100 ms ago with events waiting
        ++behindPrinted;
        printf("axrpuck usb ev%u: driver %u behind at %u, iman %#x erdp %#llx sts %#x irqs %u\n", n0, behind, driver, rd(gXhci, rt), dequeue,
               rd(gXhci, (rd(gXhci, 0) & 0xffu) + 4), gNub->counts[n0]);
    }
    lastDriver = driver;
}

// The shared interrupts that were pending exactly when interrupter 1 was, once there are enough samples of both.
void reportLine() {
    static bool done;
    if (done || gNub->samples[0] < 40 || gNub->samples[1] < 40) return;
    done = true;
    unsigned found = 0;
    for (unsigned w = 1; w < 31; ++w) for (uint32_t bits = gNub->always[w] & ~gNub->never[w]; bits; bits &= bits - 1, ++found)
        printf("axrpuck usb host: interrupter 1 follows SPI %u\n", 32 * w + (unsigned)__builtin_ctz(bits) - 32);
    printf("axrpuck usb host: %u candidate lines for interrupter 1\n", found);
}

void worker(void *, wait_result_t) {
    // The DSP's port manager powers the port and settles its roles first; without a report, go on after 40 s.
    unsigned waited = 0;
    for (; !__atomic_load_n(&axrpuck_dp_events, __ATOMIC_ACQUIRE) && waited < 40; ++waited) IOSleep(1000);
    IOSleep(3000);
    // A display on the port: its driver decides about the lanes.
    for (unsigned i = 0; axrpuck_dp_events && !__atomic_load_n(&axrpuck_usb3_phy, __ATOMIC_ACQUIRE) && i < 100; ++i) IOSleep(100);
    gSuper = __atomic_load_n(&axrpuck_usb3_phy, __ATOMIC_ACQUIRE) > 0;
    printf("axrpuck usb host: starting after %u s, port state %#x, %s\n", waited, axrpuck_dp_state, gSuper ? "SuperSpeed" : "high speed");
    if (gMode & 16) mapWindow(gGic, 0x17200000, 0x10000);
    bool ok = bringUp();
    if (ok) {
        const kern_return_t loaded = OSKextLoadKextWithIdentifier("com.apple.driver.usb.AppleUSBXHCI");
        void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
        if (handle) axrpuck_usb_host_static_init();
        const OSReturn classes = handle ? OSMetaClass::postModLoad(handle) : kOSReturnError;
        printf("axrpuck usb host: AppleUSBXHCI load %#x, classes %#x\n", loaded, classes);
        ok = classes == kOSReturnSuccess && publish();
    }
    printf("axrpuck usb host: %s\n", ok ? "running" : "not started");
    if (ok) axrpuck_glasses_usb_start();
    // A SuperSpeed device looks for its host for a moment after it is attached and then gives up; the glasses attach when the DSP starts,
    // long before this host runs. Attach them again, twice at most, 10 s and 50 s from now: a connector reset, as if replugged. They also
    // restart themselves (for 72 Hz, about a minute after a start) and may miss the host again. Counted only while their DisplayPort is
    // there: unplugged glasses are not away, and a reset in the middle of plugging them in costs a start.
    if (!ok) thread_terminate(current_thread());
    // Once they have been there, sooner: a plug's SuperSpeed training sometimes never ends (the port stays in Polling, and a warm reset of it does
    // not help, v699), and a good one takes 1 to 1.5 s, once 2.9. Four times in a row at most: a monitor may have no USB at all.
    bool known = false;
    unsigned tries = 0;
    for (unsigned away = 0;; ++away) {
        const int32_t port = axrpuck_dp_state;
        if (gDevices || (port >= 0 && !(port & 0x40))) away = 0;
        if (gDevices) {known = true; tries = 0;}
        else if (port >= 0 && ((port >> 8) & 0xff) == 2) tries = 0;     // unplugged
        if (gSuper && !gDevices && tries < 4 && (away == (known ? 3 : 5) || away == 25)) {
            ++tries;
            printf("axrpuck usb host: nothing on the SuperSpeed port, attaching it again\n");
            axrpuck_port0_reset();
        }
        report();
        reportNetwork();
        for (unsigned i = 0; i < 20; ++i) {if (gMode & 16) {traceEvents(0); traceEvents(1); reportLine();} IOSleep(100);}
    }
}
}  // namespace

extern "C" void axrpuck_usb_host_start(void) {
    if (!PE_parse_boot_argn("usbh", &gMode, sizeof gMode) || !gMode) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
