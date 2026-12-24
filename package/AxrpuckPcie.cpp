// SPDX-License-Identifier: BSD-2-Clause-Patent
// PCIe 0 of the puck's SXR2330P, whose only device is the WCN7850: a Gen3 root port, cold when XNU starts (the DT has the WLAN driver
// start the link, and nothing in the boot chain does).
//
// Unlike SM8550, software does not own this port's clocks, core power domain and supplies: the PCIe resource manager ("CESTA": CRM at
// 0x1d01000, state manager at 0x1d07000) does. The driver loads the state manager's program from the DT, asks the CRM for a
// performance level, and may touch the port only once that arrived. Software keeps the PHY's power domain and one bus clock.
//
// Behaviour and register names after Qualcomm's public kernel for niobe (pci-msm.c, crm.c, gcc-niobe.c, niobe.c; read, not copied); the
// values are the live DT's. WIFI_BLUETOOTH.md lists each with its line.
//
// A register behind a clock that is off stalls the bus and resets the SoC, so each block is touched only after its clock or power
// status, read from the always-on GCC, says that it runs. A step that finds something else stops the start and undoes it.
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckPcieTables.h"
#include "AxrpuckWireless.h"

namespace {
constexpr uint64_t kParf = 0x1c00000, kPhy = 0x1c06000, kCrm = 0x1d01000, kCrmC = 0x1d05000, kSm = 0x1d07000, kDbi = 0x60000000,
                   kAtu = 0x60001000, kConf = 0x60100000;
constexpr uint32_t kConfBytes = 0x100000, kMem = 0x60300000, kMemBytes = 0x1d00000;
constexpr unsigned kRc = 0;            // root complex, and with it the CRM's hardware client and clock domain
constexpr uint16_t kStreamBase = 0x1480, kEndpointBdf = 0x100;
constexpr uint8_t kEndpointStream = 1; // iommu-map: BDF 1:0.0 is stream 0x1481

// GCC, from 0x100000.
constexpr uint32_t kVotes1 = 0x52008, kVotes2 = 0x52010, kGdscVotes = 0x5214c, kCnocSf = 0x10058, kRsccAhb = 0x11004, kCoreBcr = 0x6b000,
                   kCoreGdsc = 0x6b004, kPhyGdsc = 0x6c000, kPhyBcr = 0x6c01c, kSlvCbcr = 0x6b020, kMstrCbcr = 0x6b02c, kCfgAhbCbcr = 0x6b038,
                   kAuxCbcr = 0x6b03c, kPipeCbcr = 0x6b048, kRchngCbcr = 0x6b060;
constexpr uint32_t kClkOff = 1u << 31, kPowerOn = 1u << 31;

constexpr uint32_t kSysCtrl = 0x00, kPmCtrl = 0x20, kPmStatus = 0x24, kPhyCtrl = 0x40, kMhiClock = 0x174, kWrHalt = 0x1a8, kLtssm = 0x1b0,
                   kIntMask = 0x22c, kCfgBits3 = 0x2c4, kDbiBase = 0x350, kSlvSize = 0x358, kDeviceType = 0x1000, kSidTable = 0x2000,
                   kSidCfg = 0x2c00, kCestaCfg = 0x2c48;
constexpr uint32_t kElbiStatus = 0xf20 + 0x08, kLinkUp = 1u << 10;   // the ELBI block follows the DBI in the same page
constexpr uint32_t kCap = 0x70, kLinkCap = kCap + 0xc, kLinkControl = kCap + 0x10, kDllActive = 1u << 29;

AxrpuckWindow gParf, gPhy, gCrm, gCrmC, gSm, gDbi, gAtu, gConf;
bool gCrmOpen, gStarted, gPortOn;

bool running(uint32_t cbcr) {return !(gAxrpuckGcc.rd(cbcr) & kClkOff);}
int fail(int step, const char *what) {
    printf("axrpuck pcie: step %d failed: %s\n", step, what);
    return -step;
}

// ---- the resource manager ----
struct axrpuck_crm gCrmShape;
uint32_t gBcm[AXRPUCK_PCIE_BCMS];
int crmOpen() {
    if (gCrmOpen) return 0;
    if (!axrpuck_gcc_vote(kVotes2, 1u << 20 | 1u << 21, true) || !gAxrpuckGcc.wait(kRsccAhb, kClkOff, 0, 10)) return fail(3, "the CRM's clock");
    if (!gCrm.map(kCrm, 0x3000) || !gCrmC.map(kCrmC, 0x2000) || !gSm.map(kSm, 0x4000)) return fail(3, "CRM mapping");
    const uint32_t cfg1 = gCrm.rd(4), cfg2 = gCrm.rd(8), enable = gCrm.rd(0xc);
    gCrmShape = axrpuck_crm_parse(cfg1, cfg2, enable);
    printf("axrpuck pcie: crm version %#x cfg %#x %#x enable %#x update %#x busy %#x level %#x\n", gCrm.rd(0), cfg1, cfg2, enable,
           gCrm.rd(axrpuck_crm_update(kRc)), gCrm.rd(axrpuck_crm_busy(kRc)), gCrmC.rd(0xc));
    if (!axrpuck_crm_known(&gCrmShape)) return fail(3, "the CRM is off or not the one this was written for");
    gCrmOpen = true;
    return 0;
}
// Writes all votes of root complex 0 into the free channel and switches to it. Android panics when the switch does not complete; here the
// port then simply stays untouched.
bool crmApply(uint32_t level, bool bandwidth) {
    const int ch = axrpuck_crm_free_channel(gCrm.rd(axrpuck_crm_update(kRc)));
    if (ch < 0) return false;
    for (unsigned s = 0; s < gCrmShape.states; ++s) {
        const bool inUse = s < 2;
        for (unsigned v = 0; v < gCrmShape.vcds; ++v)
            gCrm.wr(axrpuck_crm_perf(&gCrmShape, kRc, (unsigned)ch, s, v), v == kRc && inUse ? level : 0u);
        for (unsigned n = 0; n < gCrmShape.nodes; ++n) {
            const uint32_t word = n < AXRPUCK_PCIE_BCMS ? (inUse && bandwidth ? gBcm[n] : axrpuck_bcm_word(0, 0)) : 0u;
            gCrm.wr(axrpuck_crm_bw(&gCrmShape, kRc, (unsigned)ch, s, n), word);
        }
    }
    gCrm.wr(axrpuck_crm_update(kRc), 1u << ch);
    const bool done = gCrm.wait(axrpuck_crm_busy(kRc), 1u << ch, 1u << ch, 20);
    printf("axrpuck pcie: crm level %u bandwidth %d channel %d: %s, busy %#x current %#x aggregate %#x sequencer %#x\n", level, bandwidth, ch,
           done ? "switched" : "NOT switched", gCrm.rd(axrpuck_crm_busy(kRc)), gCrmC.rd(0xc), gCrmC.rd(0x4), gCrmC.rd(0x1a0));
    return done;
}
bool bandwidthWords() {
    for (unsigned n = 0; n < AXRPUCK_PCIE_BCMS; ++n) {
        const axrpuck_pcie_bcm &b = kAxrpuckPcieBcms[n];
        gBcm[n] = b.mask ? axrpuck_bcm_word(0, b.mask) : axrpuck_bcm_word(0, 0);
        if (!b.width) continue;
        uint32_t unit = 0, width = 0;
        const int rc = axrpuck_cmd_db_bcm(b.cmd_db, &unit, &width);
        if (rc) {printf("axrpuck pcie: bcm %s: rc %d\n", b.cmd_db, rc); return false;}
        gBcm[n] = axrpuck_bcm_word(axrpuck_bcm_scale(AXRPUCK_PCIE_AVG_KBPS, width, (uint32_t)b.width * b.channels, unit),
                                   axrpuck_bcm_scale(AXRPUCK_PCIE_PEAK_KBPS, width, b.width, unit));
    }
    return true;
}
void loadStateManager() {
    gSm.wr(0x1040, 0);   // the overrides of this instance (kernel arguments pcie_sm_regs)
    gSm.wr(0x1048, 0);
    for (unsigned i = 0; i < sizeof kAxrpuckPcieSm / 4; ++i) gSm.wr(4 * i, kAxrpuckPcieSm[i]);
    for (unsigned i = 0; i < sizeof kAxrpuckPcieSmBranch / 4; ++i) gSm.wr(0x1000 + 4 * i, kAxrpuckPcieSmBranch[i]);
    gSm.update(0x1090, 0, 1);
}

void pulse(uint32_t bcr) {
    gAxrpuckGcc.update(bcr, 0, 1);
    IOSleep(1);
    gAxrpuckGcc.update(bcr, 1, 0);
    IOSleep(1);
}
void perst(bool asserted) {axrpuck_pin(AXRPUCK_PIN_PERST, axrpuck_pin_cfg(AXRPUCK_PULL_DOWN, 0, 2, true), asserted ? 0 : 1);}
void wlanEnable(bool on) {
    axrpuck_pin(AXRPUCK_PIN_WLAN_EN, on ? axrpuck_pin_cfg(AXRPUCK_PULL_UP, 0, 16, true) : axrpuck_pin_cfg(AXRPUCK_PULL_DOWN, 0, 2, true), on);
    printf("axrpuck pcie: WLAN_EN %d, SW_CTRL %d\n", on, axrpuck_pin_level(AXRPUCK_PIN_SW_CTRL));
}

// ---- controller ----
unsigned extendedCap(uint32_t id) {
    unsigned at = 0x100;
    for (unsigned i = 0; i < 48 && at >= 0x100 && at < 0xf00; ++i) {
        const uint32_t header = gDbi.rd(at);
        if (!header) break;
        if ((header & 0xffff) == id) return at;
        at = header >> 20 & 0xffc;
    }
    return 0;
}
void controllerSettings() {
    gDbi.update(0x80c, 0x1f00, 1u << 8);            // GEN2_CTRL: fast training sequences
    const uint32_t cap = gDbi.rd(kLinkCap), speed = cap & 15u;
    printf("axrpuck pcie: root port %#x, link capability %#x\n", gDbi.rd(0), cap);
    gDbi.update(0x8bc, 0, 1);                       // read-only registers writable
    if (speed >= 3) {
        gDbi.update(0x890, 3u << 24, 0);            // the Gen3 bank of the equalisation registers
        gDbi.update(0x8a8, 0xffff00, 0);
        gDbi.update(0x890, 1, 0);
        gDbi.update(0x8ac, 0x1f, 0);
        if (const unsigned secondary = extendedCap(0x19)) gDbi.wr(secondary + 0xc, 0x55555555);
    }
    gDbi.update(0x8bc, 1, 0);
    gDbi.update(kCap + 8, 0x7000, 5u << 12);        // largest read request
}
void translate(unsigned region, uint32_t type, uint32_t cpu, uint32_t bytes, uint32_t target) {
    const uint32_t at = region * 0x200;
    gAtu.wr(at + 0x04, 0);
    gAtu.wr(at + 0x00, type);
    gAtu.wr(at + 0x08, cpu);
    gAtu.wr(at + 0x0c, 0);
    gAtu.wr(at + 0x10, cpu + bytes - 1);
    gAtu.wr(at + 0x14, target);
    gAtu.wr(at + 0x18, 0);
    gAtu.wr(at + 0x04, 1u << 31);
    (void)gAtu.wait(at + 0x04, 1u << 31, 1u << 31, 5);
}
void streamTable() {
    gParf.update(kSidCfg, 1, 0);
    for (unsigned i = 0; i < 256; ++i) gParf.wr(kSidTable + 4 * i, 0);
    gParf.wr(kSidTable + 4 * axrpuck_sid_hash(0), axrpuck_sid_entry(0, 0));
    gParf.wr(kSidTable + 4 * axrpuck_sid_hash(kEndpointBdf), axrpuck_sid_entry(kEndpointBdf, kEndpointStream));
}

int bring(AxrpuckPcieLink *link) {
    if (!axrpuck_wireless_windows()) return fail(1, "mapping");
    axrpuck_pcie_survey();
    if (!(axrpuck_wcn_allow() & AXRPUCK_WCN_ALLOW_CESTA)) return fail(1, "the PCIe power manager needs wcn-allow bit 1 (2)");
    gStarted = true;
    perst(true);
    axrpuck_pin(AXRPUCK_PIN_WAKE, axrpuck_pin_cfg(AXRPUCK_PULL_UP, 0, 2, false), -1);
    axrpuck_pin(AXRPUCK_PIN_CLKREQ, axrpuck_pin_cfg(AXRPUCK_PULL_UP, 1, 2, false), -1);   // pcie0_clk_req_n
    IOSleep(1);
    if (axrpuck_wcn_rails()) return fail(2, "rails");
    wlanEnable(true);
    IOSleep(10);

    if (const int rc = crmOpen()) return rc;
    if (!bandwidthWords()) return fail(3, "bandwidth units");
    axrpuck_gcc_vote(kGdscVotes, 1u << 3, false);   // PHY power domain: the collapse vote off
    if (!gAxrpuckGcc.wait(kPhyGdsc, kPowerOn, kPowerOn, 20)) return fail(4, "the PHY's power domain");
    loadStateManager();
    if (!crmApply(AXRPUCK_CRM_D3COLD, true)) return fail(5, "the bandwidth vote");
    if (!axrpuck_gcc_vote(kVotes1, 1u << 6, true) || !gAxrpuckGcc.wait(kCnocSf, kClkOff, 0, 10)) return fail(5, "the bus clock");
    if (!crmApply(AXRPUCK_CRM_GEN3, true)) return fail(6, "the performance level");
    gPortOn = true;                                 // from here an undo has something to take back
    const bool domain = gAxrpuckGcc.wait(kCoreGdsc, kPowerOn, kPowerOn, 20);
    axrpuck_pcie_report("powered");
    if (!domain) return fail(6, "the core's power domain");
    if (!running(kCfgAhbCbcr) || !running(kSlvCbcr) || !running(kMstrCbcr) || !running(kAuxCbcr)) return fail(6, "the core's clocks");

    pulse(kCoreBcr);
    pulse(kPhyBcr);
    if (!gAxrpuckGcc.wait(kCfgAhbCbcr, kClkOff, 0, 5) || !gParf.map(kParf, 0x3000) || !gPhy.map(kPhy, 0x2000)) return fail(7, "after the reset");
    gParf.update(kCestaCfg, 0, 1u << 0 | 1u << 3);  // CLKREQ# and the L1 substate timeout go to the resource manager
    gParf.wr(kDeviceType, 4);                       // root port
    gParf.update(kPmCtrl, 1u << 5, 0);
    gParf.update(kPhyCtrl, 1, 0);
    gParf.wr(kDbiBase, 0);
    gParf.wr(kSysCtrl, 0x365e);
    gParf.update(kMhiClock, 0, 1u << 4);
    gParf.wr(kIntMask, 0);                          // nothing here takes its interrupts
    gParf.wr(kSlvSize, 0x4000000);
    gParf.update(kWrHalt, 0, 1u << 31);

    for (const auto &p : kAxrpuckPciePhy) gPhy.wr(p.reg, p.value);
    IOSleep(1);
    if (!gPhy.wait(0x214, 1u << 6, 0, 100)) {
        printf("axrpuck pcie: phy status %#x\n", gPhy.rd(0x214));
        return fail(8, "the PHY does not get ready");
    }
    IOSleep(10);                                    // qcom,ep-latency
    if (!gDbi.map(kDbi, 0x1000) || !gAtu.map(kAtu, 0x1000) || !gConf.map(kConf, 0x1000)) return fail(8, "controller mapping");
    gParf.update(kCfgBits3, 1, 0);
    gParf.update(kCfgBits3, 0, 1u << 8);
    gDbi.update(0x714, 0, 1u << 5);
    perst(false);
    IOSleep(1);
    controllerSettings();
    gParf.update(kLtssm, 0, 1u << 8);
    bool up = false;
    uint32_t status = 0;
    for (unsigned i = 0; i < 25 && !up; ++i) {
        IOSleep(5);
        status = gDbi.rd(kElbiStatus);
        up = (status & kLinkUp) && (gDbi.rd(kLinkControl) & kDllActive);
    }
    printf("axrpuck pcie: ltssm %#x, link %#x, power management %#x\n", status >> 12 & 0x3f, gDbi.rd(kLinkControl), gParf.rd(kPmStatus));
    if (!up) return fail(9, "the link does not train");

    streamTable();
    gDbi.wr(0x18, 0x00ff0100);                      // buses: 0 here, 1 to 255 behind
    gDbi.update(0x70c, 0, 1u << 15);                // N_FTS
    gDbi.wr(0xb40, 0x14);                           // qcom,aux-clk-freq
    translate(0, 4, static_cast<uint32_t>(kConf), kConfBytes, uint32_t(kEndpointBdf) << 16);
    uint32_t id = 0xffffffff;
    for (unsigned i = 0; i < 1000 && id == 0xffffffff; ++i) {
        id = gConf.rd(0);
        if (id == 0xffffffff) IOSleep(1);
    }
    printf("axrpuck pcie: endpoint %#x\n", id);
    if (id != AXRPUCK_WCN_PCI_ID) return fail(10, "no WCN7850 behind the link");
    link->id = id;
    link->cfg = reinterpret_cast<volatile uint32_t *>(gConf.va);
    return 0;
}
// Android's order after a failed start. The rails stay: others use them.
void down() {
    perst(true);
    if (gPortOn) {
        if (gPhy.va) gPhy.wr(0x240, 0);
        (void)crmApply(AXRPUCK_CRM_D3COLD, false);
        axrpuck_gcc_vote(kVotes1, 1u << 6, false);
        axrpuck_gcc_vote(kGdscVotes, 1u << 3, true);
        gPortOn = false;
    }
    wlanEnable(false);
}
}  // namespace

// Reads the always-on clock controller and the pin registers only.
void axrpuck_pcie_survey(void) {
    if (!axrpuck_wireless_windows()) return;
    static const uint8_t pins[] = {AXRPUCK_PIN_PERST, AXRPUCK_PIN_WAKE, AXRPUCK_PIN_CLKREQ, AXRPUCK_PIN_WLAN_EN, AXRPUCK_PIN_BT_EN, AXRPUCK_PIN_SW_CTRL};
    for (const uint8_t p : pins) printf("axrpuck pcie: gpio %u cfg %#x io %#x\n", p, gAxrpuckPins.rd(p * 0x1000u), gAxrpuckPins.rd(p * 0x1000u + 4));
    printf("axrpuck pcie: clock votes %#x %#x, power domain votes %#x, crm clock %#x\n", gAxrpuckGcc.rd(kVotes1), gAxrpuckGcc.rd(kVotes2),
           gAxrpuckGcc.rd(kGdscVotes), gAxrpuckGcc.rd(kRsccAhb));
    axrpuck_pcie_report("found");
}
void axrpuck_pcie_report(const char *when) {
    printf("axrpuck pcie: %s: gdsc core %#x phy %#x; clocks ahb %#x slv %#x mstr %#x aux %#x pipe %#x rchng %#x sf %#x\n", when,
           gAxrpuckGcc.rd(kCoreGdsc), gAxrpuckGcc.rd(kPhyGdsc), gAxrpuckGcc.rd(kCfgAhbCbcr), gAxrpuckGcc.rd(kSlvCbcr),
           gAxrpuckGcc.rd(kMstrCbcr), gAxrpuckGcc.rd(kAuxCbcr), gAxrpuckGcc.rd(kPipeCbcr), gAxrpuckGcc.rd(kRchngCbcr), gAxrpuckGcc.rd(kCnocSf));
}

int axrpuck_pcie_up(AxrpuckPcieLink *link) {
    const int rc = bring(link);
    if (rc && gStarted) down();
    return rc;
}

// The memory window: BAR 0 of the endpoint, its capabilities, bus mastering through the private domain of its own stream.
int axrpuck_pcie_bar(AxrpuckPcieLink *link) {
    volatile uint32_t *c = link->cfg;
    unsigned at = c[0x34 / 4] & 0xfc;
    for (unsigned i = 0; at >= 0x40 && i < 48; ++i) {
        const uint32_t w = c[at / 4];
        if ((w & 0xff) == 0x10) link->pcie_cap = at;
        if ((w & 0xff) == 0x05) link->msi_cap = at;
        at = w >> 8 & 0xfc;
    }
    if (!link->pcie_cap || !link->msi_cap) return fail(11, "endpoint capabilities");
    c[(link->pcie_cap + 0x10) / 4] = c[(link->pcie_cap + 0x10) / 4] & 0xffff & ~3u;   // no ASPM: the port's side is not set up for it
    c[0x10 / 4] = 0xffffffff;
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t mask = c[0x10 / 4], place = axrpuck_bar_place(mask, kMem, kMemBytes);
    if (!place) {
        printf("axrpuck pcie: BAR 0 mask %#x\n", mask);
        return fail(11, "BAR 0");
    }
    link->bar_bytes = ~(mask & ~15u) + 1u;
    // The stream's domain first: the endpoint may write to memory as soon as it is a bus master.
    if (!axrpuck_dma_create("wlan", kStreamBase + kEndpointStream, 0x98000000, 96u << 20, &link->dma)) return fail(12, "DMA domain");
    translate(1, 0, kMem, kMemBytes, kMem);
    gDbi.wr(0x20, ((kMem + kMemBytes - 1) & 0xfff00000u) | (kMem >> 16 & 0xfff0u));
    gDbi.update(0x04, 0xffff0000u, 6);              // the status half is write-one-to-clear: leave it
    c[0x10 / 4] = place;
    if ((mask & 6) == 4) c[0x14 / 4] = 0;
    c[0x04 / 4] = (c[0x04 / 4] & 0xffff) | 6;
    __asm__ volatile("dsb sy" ::: "memory");
    static AxrpuckWindow bar;
    if (!bar.map(place, link->bar_bytes)) return fail(11, "BAR mapping");
    link->bar = reinterpret_cast<volatile uint32_t *>(bar.va);
    const uint32_t length = bar.rd(0), version = bar.rd(8), bhi = bar.rd(0x28);
    printf("axrpuck pcie: BAR 0 %#x + %#x, command %#x, MHI length %#x version %#x boot interface %#x\n", place, link->bar_bytes, c[0x04 / 4],
           length, version, bhi);
    if (length == 0xffffffff || !bhi || bhi > link->bar_bytes - 0x100) return fail(11, "the endpoint's registers do not answer");
    printf("axrpuck pcie: execution environment %u, MHI status %#x\n", bar.rd(bhi + 0x28), bar.rd(0x48));
    return 0;
}
