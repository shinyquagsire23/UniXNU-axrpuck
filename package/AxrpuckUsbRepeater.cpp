// SPDX-License-Identifier: BSD-2-Clause-Patent
// The data port's USB link recovery for the debug gadget (drivers/QcomXnuUsbDebug, link watchdog), plus read-only reports of
// the port's PMIC eUSB2 repeater.
//
// The gadget loses the host after ANY physical re-attach (a cable replug, or the audio DSP's USB-C stack restarting the port
// when adsp=2 starts it): the host sees the connect but no packet gets through. Soft reconnects, a DWC3 core soft reset, the
// GCC PHY block reset with Linux's msm_eusb2_phy_init, full speed, and Linux's repeater init over SPMI all failed (lab log 54).
// The boot firmware survives a replug at 480 Mbit/s. Its sequence (UsbConfigDxe/UsbfnDwc3Dxe of BOOT.MXF.2.5.2-00301,
// decompiled in tmp/ghidra-uefi-usb) on every attach of the sec core is, and stage 3 of the hook below repeats it:
//   SSUsb2InitCommon(sec, reinit): pulse GCC_USB30_SEC_BCR (GCC 0x1a5000), pulse GCC_QUSB2PHY_SEC_BCR (0x112004) and the
//   QMP PHY BCRs, InitHSUSBPhySec (another 0x112004 pulse, then a fixed write list on 0x88e9000), the HS-only
//   PIPE_UTMI_CLK_SEL sequence in QSCRATCH_GENERAL_CFG, and a common tail on the wrapper and DWC3 globals;
//   UsbfnDwcCoreCableStatus: the QSCRATCH VBUS/session overrides go off on detach and on at attach (the gadget does that part),
//   then UsbfnDwcCoreInitImpl (core soft reset and device programming: dwc3_reinit).
// The firmware never touches the PMIC repeater for this core. Neither does this hook any more; the repeater is only read.
// The QMP (USB3/DP combo) PHY BCRs are left alone: the PHY keeps running as the boot firmware set it up. Stage 4 is stage 3 for a gadget
// that offers SuperSpeed: the firmware's other branch, which leaves the pipe clock on the QMP PHY instead of moving it to UTMI.
//
// The recovery hook runs with interrupts masked under the gadget's lock: it only touches pre-mapped registers, never sleeps
// or allocates, and skips the repeater read (reports "busy") if a thread-context report holds the arbiter channel.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <kern/debug.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include "AxrpuckAdsp.h"

namespace {
constexpr uint64_t kSpmiCore = 0xc400000, kSpmiCoreBytes = 0x3000, kSpmiCnfg = 0xc42d000, kSpmiCnfgBytes = 0x4000;
constexpr uint64_t kSpmiObs = 0xc440000, kSpmiChn = 0xc500000, kPhy = 0x88e9000;
// GCC_QUSB2PHY_SEC_BCR (vendor gcc-niobe.c gcc_niobe_resets[], index 28 = the DT's resets <&gcc 0x1c> of hsphy@88e9000):
// GCC 0x100000 + 0x12004, bit 0 BLK_ARES.
constexpr uint64_t kPhyBcrPage = 0x112000, kPhyBcr = 0x004;
// GCC_USB30_SEC_BCR: GCC 0x100000 + 0xa5000 (gcc-niobe.c; UsbConfigDxe's gcc_usb30_sec_master_clk reset).
constexpr uint64_t kCoreBcrPage = 0x1a5000, kCoreBcr = 0x000;
// DWC3 (0xa400000): the global registers' page and the QSCRATCH wrapper's (dwc3-msm QSCRATCH_REG_OFFSET 0xf8800).
constexpr uint64_t kDwcGlobals = 0xa40c000, kDwcLink = 0xa40d000, kQscratch = 0xa4f8000;
// Shared IMEM (DT qcom,msm-imem@14680000, 4 KiB): the boot chain and Linux use 0x10-0x18, 0x1c, 0xc8-0x190, 0x6b0-0x6e0
// and 0x94c-0xa14. Boot-arg usb-imem-log=1 keeps the link notes in the unused 0xc00-0xfff so Android can read them after
// the board resets (physdump): a 16-byte header, then the first and the latest note, 504 bytes each. Test of whether
// IMEM survives that reset at all; DRAM does not (lab log 23).
constexpr uint64_t kImem = 0x14680000;
constexpr uint32_t kImemLog = 0xc00, kImemSlot = 504, kImemMagic = 0x4b4c5855;  // "UXLK"
constexpr uint32_t kGsbuscfg0 = 0x100, kGsbuscfg1 = 0x104, kGctl = 0x110, kGuctl1 = 0x11c, kGusb2phycfg = 0x200,
                   kGusb3pipectl = 0x2c0, kLu3lfpsrxtim = 0x010, kQsGeneralCfg = 0x808, kQs28 = 0x828;
constexpr uint32_t kEe = 0, kPpid = 0x8fd;
// The data port's charger USBIN block on the same PMIC (SID 8, SCHG base 0x2500 type 0x02/0xa8, USBIN 0x2900; the boot
// firmware's PmicDxe EFI_PmicSchgGetChargerPortType, decompiled in tmp/ghidra-pmic). Read only: 0x0a APSD_STATUS (bit 0
// BC1.2 detection done), 0x0b APSD_RESULT (bit 0 SDP, 1 OCP, 2 CDP, 3 DCP, 4 float, 5/6 QC), 0x10 the USBIN interrupt
// real-time status (smb5 order: bit 0 usbin-collapse, 3 usbin-ov, 4 usbin-plugin).
// Android with a working link reads 0x11 / 0x01 / 0x11.
constexpr uint32_t kPpidUsbin = 0x829;
constexpr uint8_t kApsdStatus = 0x0a, kApsdResult = 0x0b, kUsbinPlugin = 0x10;
// The two chargers' type-C blocks (SCHG base 0x2500 + 0x600): SID 7 serves port 0 (the DP-out port), SID 8 port 1. Read only,
// dumped at boot and after the audio DSP starts, to compare with Android's (whether port 0 is left sink-only, for example).
constexpr uint32_t kPpidTypec[2] = {0x72b, 0x82b};
constexpr uint32_t kObsEeStride = 0x8000, kObsApidStride = 0x20, kChnApidStride = 0x1000, kApidMap = 0x2000;
constexpr uint32_t kCmd = 0x00, kStatus = 0x08, kRdata0 = 0x18;
constexpr uint32_t kOpRead = 1;
// Repeater registers (repeater-qti-pmic-eusb2.c).
constexpr uint8_t kRptrStatus = 0x08, kRptrOk = 0x80, kInfraStatus = 0x09, kDropout = 0x0a, kModeCtl = 0x40, kHizCtl = 0x41,
                  kEnCtl1 = 0x46, kRptrEn = 0x80, kTuneCrossover = 0x50, kForceEn5 = 0xe8, kForceVal5 = 0xed,
                  kType = 0x04, kSubtype = 0x05;
// eUSB2 PHY registers (phy-msm-snps-eusb2.c).
constexpr uint32_t kPhyUtmiCtrl0 = 0x3c, kPhyUtmiCtrl5 = 0x50, kPhyCommon0 = 0x54, kPhyCtrl2 = 0x64, kPhyCfg0 = 0x94;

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
    Window phy, gcc, coreBcr, dwc, link, qs, imem;
    volatile uint8_t *obs, *chn;  // this APID's observer (read) and read/write channels
    volatile uint8_t *usbin;      // the charger USBIN APID's observer channel (read only)
    int usbinApid;
    volatile uint8_t *typec[2];   // the type-C blocks' observer channels (read only)
    int typecApid[2];
    uint32_t version, apids, owner;
    int apid;
    uint8_t baseStatus, baseEn, base50;
    bool prepared, verified;  // verified: the repeater read enabled and OK at the baseline (reports only)
    char why[48];
} gR;
volatile uint32_t gBusy;
constexpr unsigned kNotes = 8, kNoteBytes = 520;
char *gNotes;                         // kNotes x kNoteBytes, from prepare
uint32_t gNoteHead, gNoteTail, gNoteAttempts, gNoteBack;  // head/attempts/back: written by the hook, read atomically
uint32_t gLostPanic, gImemLog;
// Header words: magic, boot stamp (low 32 bits of the counter at prepare), notes seen, "back" notes seen.
void imemNote(const char *line, size_t length, bool back) {
    if (!gR.imem.va) return;
    volatile uint32_t *h = reinterpret_cast<volatile uint32_t *>(gR.imem.va + kImemLog);
    const uint32_t seen = h[2];
    if (back) h[3] = h[3] + 1;
    else h[2] = seen + 1;
    volatile uint8_t *slot = gR.imem.va + kImemLog + 16 + ((back || seen) ? kImemSlot : 0);
    size_t n = length < kImemSlot - 1 ? length : kImemSlot - 1;
    for (size_t i = 0; i < n; ++i) slot[i] = uint8_t(line[i]);
    slot[n] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
}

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
int readAt(volatile uint8_t *obs, uint8_t address, uint8_t *value) {
    wr(obs + kCmd, command(kOpRead, address));
    const int rc = waitDone(obs);
    if (!rc) *value = uint8_t(rd(obs + kRdata0));
    return rc;
}
int read8(uint8_t address, uint8_t *value) {
    wr(gR.obs + kCmd, command(kOpRead, address));
    const int rc = waitDone(gR.obs);
    if (!rc) *value = uint8_t(rd(gR.obs + kRdata0));
    return rc;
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

void update(volatile uint8_t *at, uint32_t clear, uint32_t set) {wr(at, (rd(at) & ~clear) | set);}
void pulse(volatile uint8_t *bcr) {
    wr(bcr, rd(bcr) | 1u);   // BLK_ARES
    spin(10);
    wr(bcr, rd(bcr) & ~1u);
    spin(10);
}
// The boot firmware's attach re-init of the sec core (SSUsb2InitCommon with reinit, HS-only branch), in its order. The gadget
// has halted the controller and cleared the VBUS overrides before, and sets them and runs dwc3_reinit after. MMIO only.
int uefiReinit(bool super) {
    if (!gR.phy.va || !gR.gcc.va || !gR.coreBcr.va || !gR.dwc.va || !gR.link.va || !gR.qs.va) return 70;
    volatile uint8_t *const phy = gR.phy.va, *const g = gR.dwc.va, *const qs = gR.qs.va;
    pulse(gR.coreBcr.va + kCoreBcr);   // GCC_USB30_SEC_BCR: the whole controller and wrapper back to reset values
    pulse(gR.gcc.va + kPhyBcr);        // GCC_QUSB2PHY_SEC_BCR (InitCommon)
    pulse(gR.gcc.va + kPhyBcr);        // and again at the start of InitHSUSBPhySec
    // InitHSUSBPhySec's write list (plain stores), 0x88e9000.
    wr(phy + 0x94, 2);                 // CFG0 CMN_CTRL_OVERRIDE_EN
    wr(phy + 0x50, 2);                 // UTMI_CTRL5 POR
    spin(100);
    wr(phy + 0x54, 9); wr(phy + 0x54, 9);
    wr(phy + 0x130, 4);                // APB_LOGIC_RESET
    wr(phy + 0x98, 0);
    wr(phy + 0xb8, 1);                 // FSEL_SEL
    wr(phy + 0x54, 0x49);              // FSEL 38.4 MHz
    wr(phy + 0x5c, 0xc8);
    wr(phy + 0x60, 0); wr(phy + 0x60, 0);
    wr(phy + 0x58, 2);
    wr(phy + 0x68, 0x21); wr(phy + 0x68, 0x21);
    wr(phy + 0x6c, 0x50);
    wr(phy + 0x70, 0);
    wr(phy + 0x6c, 0x50);
    wr(phy + 0x64, 0x17); wr(phy + 0x64, 0x17);
    wr(phy + 0x7c, 0xc8); wr(phy + 0x78, 0x18); wr(phy + 0x7c, 0xc8); wr(phy + 0x78, 0x18); wr(phy + 0x7c, 0xc8);
    wr(phy + 0x64, 0x1f); wr(phy + 0x64, 0x1f);
    wr(phy + 0x3c, 1);                 // UTMI_CTRL0 SLEEPM
    wr(phy + 0x54, 0x4b); wr(phy + 0x54, 0x4b);
    wr(phy + 0x50, 0);                 // POR released
    wr(phy + 0x64, 0x17);
    wr(phy + 0x94, 0);
    spin(200);
    if (super) {
        update(g + kGusb3pipectl, 1u << 18, 0);
        update(g + kGusb3pipectl, 0, 1u << 27);
    } else {
        // HS-only: clock the pipe domain from UTMI (QSCRATCH_GENERAL_CFG PIPE_UTMI_CLK_DIS/SEL, PIPE3_PHYSTATUS_SW).
        update(qs + kQsGeneralCfg, 0, 1u << 8);
        spin(100);
        update(qs + kQsGeneralCfg, 0, 1u << 0);
        update(qs + kQsGeneralCfg, 0, 1u << 3);
        update(qs + kQsGeneralCfg, 1u << 9, 0);
        spin(100);
        update(qs + kQsGeneralCfg, 1u << 8, 0);
    }
    // InitCommon's tail.
    update(qs + kQs28, 0, 1u << 1);
    update(g + kGctl, 0, 1u << 0);                         // DSBLCLKGTNG
    update(g + kGusb3pipectl, 0, 1u << 10);
    update(g + kGusb3pipectl, 0, 1u << 27);                // UX_EXIT_PX
    update(gR.link.va + kLu3lfpsrxtim, 0xffu, 5u);
    update(gR.link.va + kLu3lfpsrxtim, 0xff0000u, 0x60000u);
    update(g + kGuctl1, 0, 1u << 24);                      // DEV_L1_EXIT_BY_HW
    update(g + kGuctl1, 0, 1u << 31);                      // DEV_DECOUPLE_L1L2_EVT
    update(g + kGuctl1, 0xe00000u, 0x600000u);
    update(g + kGusb2phycfg, 1u << 8, 0);                  // ENBLSLPM off
    // UsbfnDwcCoreInitImpl's global programming (dwc3_reinit does the soft reset and the device registers).
    update(g + kGsbuscfg0, 0, 0xeu);                       // INCR16/8/4 bursts
    update(g + kGsbuscfg1, 0xf00u, 0xe00u);
    update(g + kGusb2phycfg, (1u << 8) | (1u << 6), 0);    // ENBLSLPM, SUSPHY off
    update(g + kGusb3pipectl, 1u << 0, 0);
    update(g + kGctl, 1u << 16, 0);
    update(g + kGctl, 0xfff80000u, 0x100000u);             // PWRDNSCALE 2
    return 0;
}
}  // namespace

namespace {
void typecDump(const char *when);
}  // namespace

// Thread context: maps the arbiter, finds and qualifies the repeater's APID, and records the baseline. Read-only.
extern "C" void axrpuck_usb_repeater_prepare(void) {
    if (gR.prepared) return;
    if (!PE_parse_boot_argn("usb-lost-panic", &gLostPanic, sizeof gLostPanic)) gLostPanic = 0;
    gNotes = static_cast<char *>(IOMallocZero(kNotes * kNoteBytes));
    Window core = {}, cnfg = {}, obs = {}, chn = {};
    gR.apid = -1;
    gR.usbinApid = -1;
    gR.typecApid[0] = gR.typecApid[1] = -1;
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
                if (map && ((map >> 8) & 0xfff) == kPpidUsbin && gR.usbinApid < 0) gR.usbinApid = int(i);
                for (int t = 0; t < 2; ++t)
                    if (map && ((map >> 8) & 0xfff) == kPpidTypec[t] && gR.typecApid[t] < 0) gR.typecApid[t] = int(i);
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
    for (int t = 0; t < 2; ++t) {
        if (gR.typecApid[t] < 0) continue;
        Window w = {};
        const uint64_t o = kSpmiObs + kObsEeStride * kEe + kObsApidStride * uint32_t(gR.typecApid[t]);
        if (mapWindow(w, o & ~0xfffull, 0x1000)) gR.typec[t] = w.va + (o & 0xfff);
    }
    if (gR.usbinApid >= 0) {
        Window u = {};
        const uint64_t o = kSpmiObs + kObsEeStride * kEe + kObsApidStride * uint32_t(gR.usbinApid);
        if (mapWindow(u, o & ~0xfffull, 0x1000)) gR.usbin = u.va + (o & 0xfff);
    }
    (void)mapWindow(gR.phy, kPhy, 0x1000);
    (void)mapWindow(gR.gcc, kPhyBcrPage, 0x1000);
    (void)mapWindow(gR.coreBcr, kCoreBcrPage, 0x1000);
    (void)mapWindow(gR.dwc, kDwcGlobals, 0x1000);
    (void)mapWindow(gR.link, kDwcLink, 0x1000);
    (void)mapWindow(gR.qs, kQscratch, 0x1000);
    if (PE_parse_boot_argn("usb-imem-log", &gImemLog, sizeof gImemLog) && gImemLog == 1 && mapWindow(gR.imem, kImem, 0x1000)) {
        for (uint32_t i = 0; i < 1024; i += 4) wr(gR.imem.va + kImemLog + i, 0);
        volatile uint32_t *h = reinterpret_cast<volatile uint32_t *>(gR.imem.va + kImemLog);
        h[1] = uint32_t(ticks());
        h[0] = kImemMagic;
        __asm__ volatile("dsb sy" ::: "memory");
    }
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
    uint8_t apsd = 0, result = 0, plugin = 0;
    int urc = -1;
    if (gR.usbin && lock()) {
        urc = readAt(gR.usbin, kApsdStatus, &apsd) | readAt(gR.usbin, kApsdResult, &result) | readAt(gR.usbin, kUsbinPlugin, &plugin);
        unlock();
    }
    printf("axrpuck usb repeater: arbiter %#x apids %u apid %d owner %u type %#x/%#x %s%s; %s%s; usbin apid %d rc %d apsd %#x "
           "result %#x plugin %#x\n", gR.version, gR.apids, gR.apid, gR.owner, type, subtype, gR.verified ? "verified" : "refused: ",
           gR.verified ? "" : gR.why, text, phy, gR.usbinApid, urc, apsd, result, plugin);
    typecDump("at boot");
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
    const bool back = n > 24 && line[14] == 'b';  // "QCOM USB LINK back after ..."
    if (back) __atomic_fetch_add(&gNoteBack, 1u, __ATOMIC_RELAXED);
    else __atomic_fetch_add(&gNoteAttempts, 1u, __ATOMIC_RELAXED);
    imemNote(line, n, back);
    __atomic_store_n(&gNoteHead, head + 1, __ATOMIC_RELEASE);
}

namespace {
// Thread context, read only: both type-C blocks, 0x00-0x7f, one line each.
void typecDump(const char *when) {
    static const char digits[] = "0123456789abcdef";
    for (int t = 0; t < 2; ++t) {
        if (!gR.typec[t]) {printf("axrpuck typec %s: sid %u apid %d unmapped\n", when, 7u + unsigned(t), gR.typecApid[t]); continue;}
        char hex[2 * 128 + 1];
        int rc = 0;
        if (!lock()) {printf("axrpuck typec %s: sid %u busy\n", when, 7u + unsigned(t)); continue;}
        for (unsigned i = 0; i < 128; ++i) {
            uint8_t v = 0;
            rc |= readAt(gR.typec[t], uint8_t(i), &v);
            hex[2 * i] = digits[v >> 4];
            hex[2 * i + 1] = digits[v & 15];
        }
        unlock();
        hex[256] = 0;
        printf("axrpuck typec %s: sid %u 0x2b00 rc %d %s\n", when, 7u + unsigned(t), rc, hex);
    }
}
uint64_t gTypecLaterAt;
bool gTypecLaterDone;
}  // namespace

// DSP thread: prints new link lines, and ends the boot if the link stays lost (usb-lost-panic).
extern "C" void axrpuck_usb_link_service(void) {
    if (gTypecLaterAt && !gTypecLaterDone) {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - gTypecLaterAt, &ns);
        if (ns > 15000000000ull) {gTypecLaterDone = true; typecDump("15 s after the DSP");}
    }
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
    typecDump(when);
    if (!gTypecLaterAt) gTypecLaterAt = mach_absolute_time();
}

// The gadget's link-recovery hook (QcomXnuUsbDebug.c). Stages 1 and 2 only report the repeater; 3 and later repeat the
// boot firmware's attach re-init of the controller and PHY (uefiReinit; stage 4 for SuperSpeed), then report what it left.
extern "C" int qcom_usb_debug_board_link_recover(unsigned int stage, char *text, size_t capacity) {
    if (!capacity) return -1;
    text[0] = 0;
    size_t at = 0;
    if (gR.obs && lock()) {
        at = size_t(snprintf(text, capacity, "rptr "));
        if (at < capacity) at += describe(text + at, capacity - at);
        unlock();
    } else at = size_t(snprintf(text, capacity, "rptr %s", gR.obs ? "busy" : "unprepared"));
    int rc = 0;
    if (stage >= 3) {
        rc = uefiReinit(stage == 4);
        if (at < capacity && gR.qs.va && gR.dwc.va)
            at += size_t(snprintf(text + at, capacity - at, " uefi rc %d gencfg %#x hsctl %#x gctl %#x u2cfg %#x pipe %#x", rc,
                                  rd(gR.qs.va + kQsGeneralCfg), rd(gR.qs.va + 0x810), rd(gR.dwc.va + kGctl),
                                  rd(gR.dwc.va + kGusb2phycfg), rd(gR.dwc.va + kGusb3pipectl)));
    }
    if (at < capacity) describePhy(text + at, capacity - at);
    return rc;
}

// The gadget's attach/detach hooks (QcomXnuUsbDebug.c link watchdog), run under its lock with interrupts masked: SPMI
// observer reads of the charger's USBIN block only. Returns the raw USBIN real-time status (bit 4 plug-in), negative
// when unknown (no channel, arbiter busy or a failed read).
extern "C" int qcom_usb_debug_board_vbus(void) {
    if (!gR.usbin) return -1;
    if (!lock()) return -2;
    uint8_t plugin = 0;
    const int rc = readAt(gR.usbin, kUsbinPlugin, &plugin);
    unlock();
    return rc ? -3 : int(plugin);
}
// 1 when BC1.2 detection (APSD) is done, 0 while it runs, negative unknown; *status = APSD_STATUS << 16 | RESULT << 8 | plugin.
extern "C" int qcom_usb_debug_board_apsd(uint32_t *status) {
    if (!gR.usbin) return -1;
    if (!lock()) return -2;
    uint8_t apsd = 0, result = 0, plugin = 0;
    const int rc = readAt(gR.usbin, kApsdStatus, &apsd) | readAt(gR.usbin, kApsdResult, &result) | readAt(gR.usbin, kUsbinPlugin, &plugin);
    unlock();
    if (status) *status = uint32_t(apsd) << 16 | uint32_t(result) << 8 | plugin;
    return rc ? -3 : (apsd & 1);
}
