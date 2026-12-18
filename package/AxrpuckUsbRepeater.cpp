// SPDX-License-Identifier: BSD-2-Clause-Patent
// The data port's eUSB2 repeater, for the USB debug gadget's link recovery (drivers/QcomXnuUsbDebug, link watchdog).
//
// When the audio DSP's USB-C stack starts (adsp=2) the host loses the debug device and the link never returns: the PHY and
// repeater bring-up was the boot chain's and nothing redid it. Android redoes it on every connect: msm_eusb2_phy_init calls
// msm_eusb2_repeater_reset_and_init (repeater-qti-pmic-eusb2.c, CodeLinaro msm-5.15 kernel.lnx.5.15.c21), which sets
// EN_CTL1.RPTR_EN, writes the devicetree's qcom,param-override-seq, clears the host-mode 19.2 MHz clock forces and polls
// RPTR_STATUS.OK ("eUSB2 repeater status:OK" in the Android log at every "DWC3 exited from low power mode" of a400000).
// The PHY's suspend path holds the repeater in reset (RPTR_EN clear) on cable disconnect.
//
// Facts (captures/dt/android-live.dts): dwc3@a400000 uses eusb2_phy1 hsphy@88e9000, whose usb-repeater is
// qcom,pm8550b_i@8 / qcom,repeater@fd00 (SPMI SID 8, peripheral 0xfd, PPID 0x8fd) with qcom,param-override-seq <0x03 0x50>.
// The SPMI arbiter is qcom,spmi@c42d000: cnfg 0xc42d000, core 0xc400000, chnls 0xc500000, obsrvr 0xc440000, EE 0. The
// register layout is the arbiter's version 7 as UniXNU-sheng's BootResetCore.h uses it.
//
// Writes are the ones Linux makes on every USB start; the repeater's registers do not survive a reset (AGENTS.md rule 3,
// approved by the user on 2026-12-18 for this recovery). Fail-closed: no write unless the arbiter is version 7, the APID
// serving PPID 0x8fd belongs to EE 0, and the repeater read enabled and OK at the baseline (before the DSP starts).
// The recovery hook runs with interrupts masked under the gadget's lock: it only touches pre-mapped registers, never sleeps
// or allocates, and skips (reports "busy") if a thread-context report holds the arbiter channel.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <kern/debug.h>
#include "AxrpuckAdsp.h"

namespace {
constexpr uint64_t kSpmiCore = 0xc400000, kSpmiCoreBytes = 0x3000, kSpmiCnfg = 0xc42d000, kSpmiCnfgBytes = 0x4000;
constexpr uint64_t kSpmiObs = 0xc440000, kSpmiChn = 0xc500000, kPhy = 0x88e9000;
// GCC_QUSB2PHY_SEC_BCR (vendor gcc-niobe.c gcc_niobe_resets[], index 28 = the DT's resets <&gcc 0x1c> of hsphy@88e9000):
// GCC 0x100000 + 0x12004, bit 0 BLK_ARES.
constexpr uint64_t kPhyBcrPage = 0x112000, kPhyBcr = 0x004;
constexpr uint32_t kEe = 0, kPpid = 0x8fd;
constexpr uint32_t kObsEeStride = 0x8000, kObsApidStride = 0x20, kChnApidStride = 0x1000, kApidMap = 0x2000;
constexpr uint32_t kCmd = 0x00, kStatus = 0x08, kWdata0 = 0x10, kRdata0 = 0x18;
constexpr uint32_t kOpWrite = 0, kOpRead = 1;
// Repeater registers (repeater-qti-pmic-eusb2.c).
constexpr uint8_t kRptrStatus = 0x08, kRptrOk = 0x80, kInfraStatus = 0x09, kDropout = 0x0a, kModeCtl = 0x40, kHizCtl = 0x41,
                  kEnCtl1 = 0x46, kRptrEn = 0x80, kTuneCrossover = 0x50, kOverride50 = 0x03, kForceEn5 = 0xe8,
                  kForceVal5 = 0xed, kClk19p2 = 0x40, kType = 0x04, kSubtype = 0x05;
// eUSB2 PHY registers (phy-msm-snps-eusb2.c).
constexpr uint32_t kPhyUtmiCtrl0 = 0x3c, kPhyUtmiCtrl5 = 0x50, kPhyCommon0 = 0x54, kPhyCfgCtrl1 = 0x58, kPhyCfgCtrl2 = 0x5c,
                   kPhyCfgCtrl3 = 0x60, kPhyCtrl2 = 0x64, kPhyCfgCtrl4 = 0x68, kPhyCfgCtrl5 = 0x6c, kPhyCfgCtrl6 = 0x70,
                   kPhyCfg0 = 0x94, kPhyCmnCtrl0 = 0x98, kPhyFselSel = 0xb8, kPhyApbCmd = 0x130;

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(volatile uint8_t *at) {return *reinterpret_cast<volatile uint32_t *>(at);}
void wr(volatile uint8_t *at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(at) = value; __asm__ volatile("dsb sy" ::: "memory");}
uint64_t ticks() {uint64_t v; __asm__ volatile("isb\nmrs %0, cntvct_el0" : "=r"(v) :: "memory"); return v;}
uint64_t frequency() {uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return v;}
void spin(uint32_t us) {
    const uint64_t start = ticks(), wait = frequency() * us / 1000000u + 1;
    while (ticks() - start < wait) __asm__ volatile("yield" ::: "memory");
}

struct {
    Window phy, gcc;
    volatile uint8_t *obs, *chn;  // this APID's observer (read) and read/write channels
    uint32_t version, apids, owner;
    int apid;
    uint8_t baseStatus, baseEn, base50;
    bool prepared, verified;
    char why[48];
} gR;
volatile uint32_t gBusy;
constexpr unsigned kNotes = 8, kNoteBytes = 520;
char *gNotes;                         // kNotes x kNoteBytes, from prepare
uint32_t gNoteHead, gNoteTail, gNoteAttempts, gNoteBack;  // head/attempts/back: written by the hook, read atomically
uint32_t gLostPanic;

bool lock() {uint32_t expected = 0; return __atomic_compare_exchange_n(&gBusy, &expected, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);}
void unlock() {__atomic_store_n(&gBusy, 0u, __ATOMIC_RELEASE);}

int waitDone(volatile uint8_t *ch) {
    for (unsigned n = 0; n < 100000; ++n) {
        const uint32_t s = rd(ch + kStatus);
        if (s & 1u) return (s & 0xeu) ? 2 : 0;
    }
    return 1;
}
uint32_t command(uint32_t op, uint8_t address) {return (op << 27) | (uint32_t(address) << 4);}
int read8(uint8_t address, uint8_t *value) {
    wr(gR.obs + kCmd, command(kOpRead, address));
    const int rc = waitDone(gR.obs);
    if (!rc) *value = uint8_t(rd(gR.obs + kRdata0));
    return rc;
}
int write8(uint8_t address, uint8_t value) {
    if (!gR.verified) return 9;
    wr(gR.chn + kWdata0, value);
    wr(gR.chn + kCmd, command(kOpWrite, address));
    return waitDone(gR.chn);
}
int masked(uint8_t address, uint8_t mask, uint8_t value) {
    uint8_t now = 0;
    int rc = read8(address, &now);
    return rc ? rc : write8(address, uint8_t((now & ~mask) | (value & mask)));
}

// Registers as "st 0x.. infra 0x.. drop 0x.. mode 0x.. hiz 0x.. en 0x.. t50 0x.. f5 0x../0x..".
size_t describe(char *text, size_t capacity) {
    static const uint8_t regs[] = {kRptrStatus, kInfraStatus, kDropout, kModeCtl, kHizCtl, kEnCtl1, kTuneCrossover, kForceEn5, kForceVal5};
    uint8_t v[sizeof regs] = {};
    int rc = 0;
    for (size_t i = 0; i < sizeof regs && !rc; ++i) rc = read8(regs[i], &v[i]);
    if (rc) return size_t(snprintf(text, capacity, "read rc %d", rc));
    return size_t(snprintf(text, capacity, "st %#x infra %#x drop %#x mode %#x hiz %#x en %#x t50 %#x f5 %#x/%#x", v[0], v[1], v[2],
                           v[3], v[4], v[5], v[6], v[7], v[8]));
}
size_t describePhy(char *text, size_t capacity) {
    if (!gR.phy.va) return 0;
    return size_t(snprintf(text, capacity, " phy cfg0 %#x utmi0 %#x utmi5 %#x com0 %#x ctrl2 %#x", rd(gR.phy.va + kPhyCfg0),
                           rd(gR.phy.va + kPhyUtmiCtrl0), rd(gR.phy.va + kPhyUtmiCtrl5), rd(gR.phy.va + kPhyCommon0),
                           rd(gR.phy.va + kPhyCtrl2)));
}

// Linux's eusb2_repeater_init in device mode, optionally preceded by the disconnect path's hold in reset.
int reinit(bool toggle) {
    int rc = 0;
    if (toggle) {
        rc = masked(kEnCtl1, kRptrEn, 0);
        if (rc) return 10 + rc;
        spin(1000);
    }
    if ((rc = masked(kEnCtl1, kRptrEn, kRptrEn))) return 20 + rc;
    if ((rc = write8(kTuneCrossover, kOverride50))) return 30 + rc;
    if ((rc = masked(kForceEn5, kClk19p2, 0))) return 40 + rc;
    if ((rc = masked(kForceVal5, kClk19p2, 0))) return 50 + rc;
    for (unsigned n = 0; n < 20; ++n) {
        uint8_t status = 0;
        if (!read8(kRptrStatus, &status) && (status & kRptrOk)) return 0;
        spin(20);
    }
    return 60;
}
// Linux's msm_eusb2_phy_init after the repeater init (device mode, no parameter override: hsphy@88e9000 has none): the GCC
// block reset, then the init writes. The 38.4 MHz reference is the board's: COMMON0.FSEL
// reads 4 at the baseline. The gadget holds the controller halted (soft disconnect) around this. MMIO of the APPS PHY only.
void phyUpdate(uint32_t at, uint32_t mask, uint32_t value) {
    wr(gR.phy.va + at, (rd(gR.phy.va + at) & ~mask) | value);
}
int phyInit() {
    if (!gR.phy.va || !gR.gcc.va || !gR.verified) return 70;
    // msm_eusb2_phy_reset: assert the block reset, 100-150 us, deassert (before the init writes, after the repeater init).
    wr(gR.gcc.va + kPhyBcr, rd(gR.gcc.va + kPhyBcr) | 1u);
    spin(120);
    wr(gR.gcc.va + kPhyBcr, rd(gR.gcc.va + kPhyBcr) & ~1u);
    spin(10);
    phyUpdate(kPhyCfg0, 1u << 1, 1u << 1);                       // CMN_CTRL_OVERRIDE_EN
    phyUpdate(kPhyUtmiCtrl5, 1u << 1, 1u << 1);                  // POR
    spin(10);
    phyUpdate(kPhyCommon0, (1u << 0) | (1u << 3), (1u << 0) | (1u << 3));  // PHY_ENABLE | RETENABLEN
    phyUpdate(kPhyApbCmd, 1u << 2, 1u << 2);                     // APB_LOGIC_RESET
    phyUpdate(kPhyCmnCtrl0, 1u << 6, 0);                         // TESTBURNIN off
    phyUpdate(kPhyFselSel, 1u << 0, 1u << 0);                    // FSEL_SEL
    phyUpdate(kPhyCommon0, 0x7u << 4, 0x4u << 4);                // FSEL 38.4 MHz
    phyUpdate(kPhyCfgCtrl2, 0xffu, 0xc8u);                       // PLL_FB_DIV_7_0
    phyUpdate(kPhyCfgCtrl3, 0xfu, 0x0u);                         // PLL_FB_DIV_11_8
    phyUpdate(kPhyCfgCtrl3, 0xfu << 4, 0);                       // PLL_REF_DIV
    phyUpdate(kPhyCfgCtrl1, 0xfeu, 0x1u << 1);                   // PLL_CPBIAS_CNTRL
    phyUpdate(kPhyCfgCtrl4, 0xfcu, 0x8u << 2);                   // PLL_INT_CNTRL
    phyUpdate(kPhyCfgCtrl4, 0x3u, 0x1u);                         // PLL_GMP_CNTRL
    phyUpdate(kPhyCfgCtrl5, 0x1fu, 0x10u);                       // PLL_PROP_CNTRL
    phyUpdate(kPhyCfgCtrl6, 0x7u, 0x0u);                         // PLL_VCO_CNTRL
    phyUpdate(kPhyCfgCtrl5, 0x3u << 6, 0x1u << 6);               // PLL_VREF_TUNE
    phyUpdate(kPhyCtrl2, 1u << 4, 1u << 4);                      // VBUS_DET_EXT_SEL
    phyUpdate(kPhyCtrl2, (1u << 3) | (1u << 2), (1u << 3) | (1u << 2));  // USB2_SUSPEND_N_SEL | USB2_SUSPEND_N
    phyUpdate(kPhyUtmiCtrl0, 1u << 0, 1u << 0);                  // SLEEPM
    phyUpdate(kPhyCommon0, 1u << 1, 1u << 1);                    // SIDDQ_SEL
    phyUpdate(kPhyCommon0, 1u << 2, 0);                          // SIDDQ off
    phyUpdate(kPhyUtmiCtrl5, 1u << 1, 0);                        // POR off
    phyUpdate(kPhyCtrl2, 1u << 3, 0);                            // USB2_SUSPEND_N_SEL off
    phyUpdate(kPhyCfg0, 1u << 1, 0);                             // CMN_CTRL_OVERRIDE_EN off
    return 0;
}
}  // namespace

// Thread context: maps the arbiter, finds and qualifies the repeater's APID, and records the baseline. Read-only.
extern "C" void axrpuck_usb_repeater_prepare(void) {
    if (gR.prepared) return;
    if (!PE_parse_boot_argn("usb-lost-panic", &gLostPanic, sizeof gLostPanic)) gLostPanic = 0;
    gNotes = static_cast<char *>(IOMallocZero(kNotes * kNoteBytes));
    Window core = {}, cnfg = {}, obs = {}, chn = {};
    gR.apid = -1;
    if (!mapWindow(core, kSpmiCore, kSpmiCoreBytes) || !mapWindow(cnfg, kSpmiCnfg, kSpmiCnfgBytes)) {
        snprintf(gR.why, sizeof gR.why, "map");
    } else {
        gR.version = rd(core.va);
        gR.apids = rd(core.va + 4) & 0x7ffu;
        if (gR.version < 0x70000000u || gR.version >= 0x80000000u) snprintf(gR.why, sizeof gR.why, "arbiter %#x", gR.version);
        else if (!gR.apids || gR.apids > 1024) snprintf(gR.why, sizeof gR.why, "apids %u", gR.apids);
        else {
            for (uint32_t i = 0; i < gR.apids; ++i) {
                const uint32_t map = rd(core.va + kApidMap + 4 * i);
                if (!map || ((map >> 8) & 0xfff) != kPpid) continue;
                const uint32_t owner = rd(cnfg.va + 4 * i) & 7u;
                if (gR.apid < 0 || owner == kEe) {gR.apid = int(i); gR.owner = owner;}
            }
            if (gR.apid < 0) snprintf(gR.why, sizeof gR.why, "no apid");
        }
    }
    if (gR.apid >= 0) {
        const uint64_t o = kSpmiObs + kObsEeStride * kEe + kObsApidStride * uint32_t(gR.apid);
        const uint64_t c = kSpmiChn + kChnApidStride * uint32_t(gR.apid);
        if (mapWindow(obs, o & ~0xfffull, 0x1000) && mapWindow(chn, c, 0x1000)) {
            gR.obs = obs.va + (o & 0xfff);
            gR.chn = chn.va;
        } else snprintf(gR.why, sizeof gR.why, "channel map");
    }
    (void)mapWindow(gR.phy, kPhy, 0x1000);
    (void)mapWindow(gR.gcc, kPhyBcrPage, 0x1000);
    // The core and cnfg windows were only for discovery; the channel windows stay mapped for the hook.
    if (core.map) core.map->release();
    if (cnfg.map) cnfg.map->release();
    char text[160] = "";
    uint8_t type = 0, subtype = 0;
    if (gR.obs && lock()) {
        if (!read8(kRptrStatus, &gR.baseStatus) && !read8(kEnCtl1, &gR.baseEn) && !read8(kTuneCrossover, &gR.base50) &&
            !read8(kType, &type) && !read8(kSubtype, &subtype)) {
            if (gR.owner != kEe) snprintf(gR.why, sizeof gR.why, "owner ee %u", gR.owner);
            else if (!(gR.baseStatus & kRptrOk) || !(gR.baseEn & kRptrEn)) snprintf(gR.why, sizeof gR.why, "baseline not ok");
            else gR.verified = true;
        } else snprintf(gR.why, sizeof gR.why, "baseline read");
        describe(text, sizeof text);
        unlock();
    }
    gR.prepared = true;
    char phy[120] = "";
    describePhy(phy, sizeof phy);
    printf("axrpuck usb repeater: arbiter %#x apids %u apid %d owner %u type %#x/%#x %s%s; %s%s\n", gR.version, gR.apids, gR.apid,
           gR.owner, type, subtype, gR.verified ? "verified" : "refused: ", gR.verified ? "" : gR.why, text, phy);
}

// The gadget's link lines (QcomXnuUsbDebug.c), kept for the DSP thread to print: while the link is down the console's only
// other sink is the RAM log (unixnu-ramlog), which a panic's escape to Linux preserves. Boot-arg usb-lost-panic=N panics after
// N recovery attempts without the link coming back, so the boot ends in that escape (DRAM kept) rather than a later reset.

extern "C" void qcom_usb_debug_board_link_note(const char *line, size_t length) {
    if (!gNotes) return;
    const uint32_t head = __atomic_load_n(&gNoteHead, __ATOMIC_RELAXED);
    if (head - __atomic_load_n(&gNoteTail, __ATOMIC_ACQUIRE) >= kNotes) return;  // the printer is behind; keep the oldest
    char *slot = gNotes + (head % kNotes) * kNoteBytes;
    size_t n = length < kNoteBytes - 1 ? length : kNoteBytes - 1;
    for (size_t i = 0; i < n; ++i) slot[i] = line[i];
    slot[n] = 0;
    if (n > 24 && line[14] == 'b') __atomic_fetch_add(&gNoteBack, 1u, __ATOMIC_RELAXED);  // "QCOM USB LINK back after ..."
    else __atomic_fetch_add(&gNoteAttempts, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&gNoteHead, head + 1, __ATOMIC_RELEASE);
}

// DSP thread: prints new link lines, and ends the boot if the link stays lost (usb-lost-panic).
extern "C" void axrpuck_usb_link_service(void) {
    if (!gNotes) return;
    while (gNoteTail != __atomic_load_n(&gNoteHead, __ATOMIC_ACQUIRE)) {
        printf("axrpuck usb link: %s", gNotes + (gNoteTail % kNotes) * kNoteBytes);
        __atomic_store_n(&gNoteTail, gNoteTail + 1, __ATOMIC_RELEASE);
    }
    const uint32_t attempts = __atomic_load_n(&gNoteAttempts, __ATOMIC_RELAXED);
    if (gLostPanic && !__atomic_load_n(&gNoteBack, __ATOMIC_RELAXED) && attempts >= gLostPanic)
        panic("axrpuck: USB debug link lost, %u recovery attempts without the host (usb-lost-panic)", attempts);
}

// Thread context, read-only: the repeater and PHY state now (e.g. after the DSP has started).
extern "C" void axrpuck_usb_repeater_report(const char *when) {
    if (!gR.obs) return;
    char text[160] = "", phy[120] = "";
    if (!lock()) return;
    describe(text, sizeof text);
    unlock();
    describePhy(phy, sizeof phy);
    printf("axrpuck usb repeater %s: %s%s\n", when, text, phy);
}

// The gadget's link-recovery hook (QcomXnuUsbDebug.c). Stage 0 and 1 report only; 2 re-inits; 3 holds in reset first;
// 4 and later also reset and bring up the eUSB2 PHY (the gadget then reprograms the controller at 5).
extern "C" int qcom_usb_debug_board_link_recover(unsigned int stage, char *text, size_t capacity) {
    if (!capacity) return -1;
    text[0] = 0;
    if (!gR.obs) {snprintf(text, capacity, "rptr unprepared"); return -1;}
    if (!lock()) {snprintf(text, capacity, "rptr busy"); return -2;}
    size_t at = size_t(snprintf(text, capacity, "rptr "));
    if (at < capacity) at += describe(text + at, capacity - at);
    int rc = 0;
    if (stage >= 2) {
        if (!gR.verified) rc = -3;
        else {
            rc = reinit(stage >= 3);
            const int phy = stage >= 4 ? phyInit() : 0;
            if (at < capacity)
                at += size_t(snprintf(text + at, capacity - at, " %s rc %d%s%d -> ", stage >= 3 ? "toggle+init" : "init", rc,
                                      stage >= 4 ? " phy " : "", stage >= 4 ? phy : 0));
            if (!rc) rc = phy;
            if (at < capacity) at += describe(text + at, capacity - at);
        }
    }
    unlock();
    if (at < capacity) describePhy(text + at, capacity - at);
    return rc;
}
