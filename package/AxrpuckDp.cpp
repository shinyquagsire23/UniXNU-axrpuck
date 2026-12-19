// SPDX-License-Identifier: BSD-2-Clause-Patent
// The DisplayPort output on USB-C port 0 (boot-arg dp, needs adsp=2 ucsi=1): the audio DSP's USB-C stack enters DP alternate mode
// with the sink and reports the pin assignment and HPD (AxrpuckAltmode.c); this file brings up the MDSS0 DP controller, the
// primary QMP combo PHY's DP half and the NB7VPQ904M redriver behind it. Register sequences: tmp/dp-recipe/recipe.md (traced from the
// vendor msm_drm.ko and the niobe Android DT; reference only).
//
//   dp=1  survey only: what the boot firmware left powered and clocked (reads only blocks whose clock or GDSC reads on)
//   dp=2  at HPD: the supplies (RPMh: ldod1 1.2 V, ldod3 0.88 V, dcx.lvl >= SVS), the MDSS GDSC and the DP AHB/AUX clocks, the
//         USB3 PHY out of reset with its reference clock, then the controller, DP_COM (DP only), the AUX PHY and a DPCD read;
//         and a read of the redriver's registers over GENI I2C (QUP wrapper 2 SE6)
//
// Runs on its own thread; never touches the USB debug gadget's port (port 1) or its PHY.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"

namespace {

struct Window {IOMemoryMap *map; volatile uint8_t *va; uint64_t base, size;};
bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    w.base = base;
    w.size = size;
    return w.va != nullptr;
}
uint32_t rd(const Window &w, uint32_t offset) {return *reinterpret_cast<volatile uint32_t *>(w.va + offset);}
void wr(const Window &w, uint32_t offset, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(w.va + offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
void setBits(const Window &w, uint32_t offset, uint32_t bits) {wr(w, offset, rd(w, offset) | bits);}
// Polls until (value & mask) == want, every 10 us, for at most us; returns whether it got there.
bool poll(const Window &w, uint32_t offset, uint32_t mask, uint32_t want, uint32_t us) {
    for (uint32_t waited = 0;; waited += 10) {
        if ((rd(w, offset) & mask) == want) return true;
        if (waited >= us) return false;
        IODelay(10);
    }
}

// Blocks (physical bases from the niobe DT).
constexpr uint64_t kGcc = 0x100000, kGccSize = 0x200000;
constexpr uint64_t kTcsrClkref = 0x1ff1000;
constexpr uint64_t kTlmm = 0xf100000;  // the GPIO tiles: TLMM 0xf000000 + REG_BASE 0x100000 (pinctrl-niobe.c), 0x1000 each
constexpr uint64_t kDispcc = 0xaf00000, kDispccSize = 0x20000;
constexpr uint64_t kQup2 = 0x8c0000, kSe6 = 0x898000;
constexpr uint64_t kComboPhy = 0x88e6000, kComboPhySize = 0x3000;  // DP_COM +0, QSERDES COM +0x2000, DP_PHY +0x2a00
constexpr uint64_t kDpCtrl = 0xaf54000, kDpCtrlSize = 0x3000;      // ahb +0, aux +0x200, link +0x1000, p0 +0x2000

// GCC (gcc-niobe.c).
constexpr uint32_t kGccDispAhb = 0x27004, kGccDispQmipAhb = 0x27008, kGccDispHfAxi = 0x2700c, kGccDispXo = 0x27018;
constexpr uint32_t kGccVote = 0x52010;  // QUP wrapper 2: core bit0, s_ahb bit1, m_ahb bit2, core_2x bit3, s6 bit10
constexpr uint32_t kGccQup2Core = 0x23294, kGccQup2Core2x = 0x232a4, kGccQup2MAhb = 0x2328c, kGccQup2SAhb = 0x23290;
constexpr uint32_t kGccQup2S6 = 0x1e62c, kGccQup2S6Rcg = 0x1e638;
constexpr uint32_t kGccUsb30PrimGdsc = 0x39004, kGccUsb3PhyGdsc = 0x5000c, kGccUsb30PrimMaster = 0x39018;
constexpr uint32_t kGccUsb3PrimAux = 0x39060, kGccUsb3PrimComAux = 0x39064, kGccUsb3PrimPipe = 0x39068;
constexpr uint32_t kGccUsb3PrimPipeMux = 0x3906c, kGccUsb3PrimAuxRcg = 0x39070;
constexpr uint32_t kGccUsb3PhyPrimBcr = 0x50000, kGccUsb3DpPhyPrimBcr = 0x50008;
// dispcc0 (dispcc0-niobe.c).
constexpr uint32_t kDispGdsc = 0x9000, kDispAhb = 0x80a4, kDispAhbRcg = 0x82e8, kDispNonGdscAhb = 0xc004;
constexpr uint32_t kDispAux = 0x8058, kDispAuxRcg = 0x81bc, kDispLink = 0x8040, kDispLinkIntf = 0x8048, kDispLinkRcg = 0x8170;
constexpr uint32_t kDispLinkDiv = 0x8188, kDispPixel0 = 0x8050, kDispPixel0Rcg = 0x818c, kDispXo = 0xe054, kDispSleep = 0xe074;
// A branch (CBCR) runs when CLK_OFF (bit 31) reads 0; a GDSC is up when PWR_ON (bit 31) reads 1.
bool clockOn(uint32_t cbcr) {return !(cbcr >> 31);}
bool gdscOn(uint32_t gdscr) {return gdscr >> 31;}

Window gGcc, gTcsr, gTlmm, gDisp, gQup, gSe, gPhy, gCtrl;
unsigned gMode;
bool gDcxVoted;

void line(const char *what, const Window &w, const uint32_t *offsets, unsigned count) {
    char text[400];
    size_t at = 0;
    for (unsigned i = 0; i < count && at + 24 < sizeof text; ++i)
        at += (size_t)snprintf(text + at, sizeof text - at, " %x=%x", offsets[i], rd(w, offsets[i]));
    printf("axrpuck dp %s:%s\n", what, text);
}

// Read only, and only blocks whose clock or GDSC reads on: an unclocked MDSS or PHY register can stall the bus.
void survey(const char *when) {
    printf("axrpuck dp survey %s: state %#x events %u\n", when, (unsigned)axrpuck_dp_state, axrpuck_dp_events);
    static const uint32_t gccDisp[] = {kGccDispAhb, kGccDispQmipAhb, kGccDispHfAxi, kGccDispXo};
    line("gcc disp", gGcc, gccDisp, 4);
    static const uint32_t gccQup[] = {kGccVote, kGccQup2Core, kGccQup2Core2x, kGccQup2MAhb, kGccQup2SAhb, kGccQup2S6, kGccQup2S6Rcg,
                                      kGccQup2S6Rcg + 4};
    line("gcc qup2", gGcc, gccQup, 8);
    static const uint32_t gccUsb[] = {kGccUsb30PrimGdsc, kGccUsb30PrimGdsc + 4, kGccUsb3PhyGdsc, kGccUsb3PhyGdsc + 4, kGccUsb30PrimMaster,
                                      kGccUsb3PrimAux, kGccUsb3PrimComAux, kGccUsb3PrimPipe, kGccUsb3PrimPipeMux, kGccUsb3PrimAuxRcg,
                                      kGccUsb3PrimAuxRcg + 4, kGccUsb3PhyPrimBcr, kGccUsb3DpPhyPrimBcr};
    line("gcc usb0", gGcc, gccUsb, 13);
    static const uint32_t tcsr[] = {0x108, 0x120};
    line("tcsr clkref", gTcsr, tcsr, 2);
    static const uint32_t tlmm[] = {0x1b000, 0x1b004, 0x1c000, 0x1c004};
    line("tlmm gpio27/28", gTlmm, tlmm, 4);

    // dispcc0 sits in VDD_DISP_CX (dcx.lvl): with no vote on it, a read stalls the bus even though GCC_DISP_0_AHB reads on.
    const bool dispAhb = clockOn(rd(gGcc, kGccDispAhb)) && gDcxVoted;
    if (dispAhb) {
        static const uint32_t disp[] = {kDispGdsc, kDispGdsc + 4, kDispAhb, kDispAhbRcg, kDispAhbRcg + 4, kDispNonGdscAhb, kDispAux,
                                        kDispAuxRcg, kDispAuxRcg + 4, kDispLink, kDispLinkIntf, kDispLinkRcg, kDispLinkRcg + 4,
                                        kDispLinkDiv, kDispPixel0, kDispPixel0Rcg, kDispPixel0Rcg + 4, kDispXo, kDispSleep, 0x0, 0x1000};
        line("dispcc0", gDisp, disp, 21);
    } else printf("axrpuck dp dispcc0: skipped, GCC_DISP_0_AHB off or no dcx vote\n");

    const uint32_t vote = rd(gGcc, kGccVote);
    const bool qup = clockOn(rd(gGcc, kGccQup2SAhb)) && clockOn(rd(gGcc, kGccQup2MAhb)) && clockOn(rd(gGcc, kGccQup2Core));
    if (qup) {
        static const uint32_t wrapper[] = {0x0, 0x4};
        line("qup2", gQup, wrapper, 2);
        // GENI: FW_REVISION_RO (protocol in [15:8], 3 = I2C), IF_DISABLE_RO, STATUS, SER_M_CLK_CFG, CLK_SEL, DMA_MODE_EN,
        // I2C_SCL_COUNTERS, M_IRQ_STATUS, IRQ_EN.
        static const uint32_t se[] = {0x68, 0x64, 0x40, 0x48, 0x7c, 0x258, 0x278, 0x610, 0xe1c};
        if (clockOn(rd(gGcc, kGccQup2S6))) line("se6", gSe, se, 9);
        else printf("axrpuck dp se6: s6 clock off (vote %#x)\n", vote);
    } else printf("axrpuck dp qup2: skipped, wrapper clocks off (vote %#x)\n", vote);

    // The boot firmware leaves the USB3 PHY's block reset (GCC_USB3_PHY_PRIM_BCR) asserted: no PHY reads then.
    const bool phy = gdscOn(rd(gGcc, kGccUsb3PhyGdsc)) && clockOn(rd(gGcc, kGccUsb3PrimComAux)) &&
                     !(rd(gGcc, kGccUsb3PhyPrimBcr) & 1) && !(rd(gGcc, kGccUsb3DpPhyPrimBcr) & 1);
    if (phy) {
        static const uint32_t com[] = {0x0, 0x4, 0x8, 0xc, 0x10, 0x14, 0x18, 0x1c};
        line("dp_com", gPhy, com, 8);
        static const uint32_t dpPhy[] = {0x2a00, 0x2a04, 0x2a08, 0x2a0c, 0x2a10, 0x2a18, 0x2a1c, 0x2a70, 0x2ac8, 0x2ae4, 0x21d0, 0x21f8};
        line("dp_phy", gPhy, dpPhy, 12);
    } else printf("axrpuck dp phy: skipped, USB3 PHY GDSC or com_aux off, or a PHY BCR asserted\n");

    if (dispAhb && gdscOn(rd(gDisp, kDispGdsc)) && clockOn(rd(gDisp, kDispAhb)) && clockOn(rd(gDisp, kDispAux))) {
        // AHB and AUX only: the LINK block may need the link clock.
        static const uint32_t ctrl[] = {0x0, 0x4, 0x8, 0x10, 0x14, 0x20, 0x24, 0x28, 0x230, 0x244};
        line("ctrl", gCtrl, ctrl, 10);
    } else printf("axrpuck dp ctrl: skipped, MDSS GDSC/AHB/AUX off\n");
}

// ---- stage 2: power, controller, AUX, redriver read ----

// GDSC on: SW_COLLAPSE and HW_CONTROL clear, wait PWR_ON, then RETAIN_FF_ENABLE (gdsc-regulator.c).
bool gdscEnable(const Window &w, uint32_t gdscr, const char *name) {
    wr(w, gdscr, rd(w, gdscr) & ~3u);
    const bool ok = poll(w, gdscr, 1u << 31, 1u << 31, 1500);
    setBits(w, gdscr, 1u << 11);
    printf("axrpuck dp: %s gdsc %s (%#x)\n", name, ok ? "on" : "TIMEOUT", rd(w, gdscr));
    return ok;
}
// Branch on: CLK_ENABLE, then CLK_OFF clear (clk-branch.c BRANCH_HALT).
bool branchEnable(const Window &w, uint32_t cbcr, const char *name, bool check = true) {
    setBits(w, cbcr, 1);
    const bool ok = !check || poll(w, cbcr, 1u << 31, 0, 200);
    if (!ok) printf("axrpuck dp: %s clock stays off (%#x)\n", name, rd(w, cbcr));
    return ok;
}
// RCG: CFG, then CMD.UPDATE until it clears (clk-rcg2.c).
bool rcgSet(const Window &w, uint32_t cmd, uint32_t cfg, const char *name) {
    wr(w, cmd + 4, cfg);
    setBits(w, cmd, 1);
    const bool ok = poll(w, cmd, 1, 0, 500);
    if (!ok) printf("axrpuck dp: %s rcg update stuck (cmd %#x cfg %#x)\n", name, rd(w, cmd), rd(w, cmd + 4));
    return ok;
}

// The supplies, listed to the user before the first boot that sends them (values from the niobe DT and Android's live state).
bool votes() {
    int rc = axrpuck_rpmh_vote("ldod1", 0, 1200, 7);    // pm_v8d_l1: DP controller vdda-1p2, QMP PHY core
    rc |= axrpuck_rpmh_vote("ldod3", 0, 880, 7);         // pm_v8d_l3: QMP PHY (port 0) vdd and DP vdda-0p9; Android runs it at 0.88 V
    const int dcx = axrpuck_rpmh_vote("dcx.lvl", 1, 128, 0);  // VDD_DISP_CX >= SVS: dispcc0, the MDSS GDSC, link <= 540 MHz
    gDcxVoted = dcx == 0;
    return !rc && !dcx;
}

// Clocks and power for the controller's AHB and AUX, and the primary combo PHY.
bool power() {
    branchEnable(gGcc, kGccDispXo, "gcc disp xo");
    branchEnable(gGcc, kGccDispHfAxi, "gcc disp hf_axi", false);  // halt check skipped in Linux
    wr(gDisp, kDispXo, rd(gDisp, kDispXo) | 1);
    if (!gdscEnable(gDisp, kDispGdsc, "mdss core")) return false;
    rcgSet(gDisp, kDispAhbRcg, 0x1, "mdss ahb");           // 19.2 MHz XO
    bool ok = branchEnable(gDisp, kDispAhb, "mdss ahb");
    ok &= branchEnable(gDisp, kDispNonGdscAhb, "mdss non-gdsc ahb", false);  // HALT_VOTED
    rcgSet(gDisp, kDispAuxRcg, 0x1, "dptx0 aux");          // 19.2 MHz XO
    ok &= branchEnable(gDisp, kDispAux, "dptx0 aux");
    // The PHY: its reference clock from TCSR, both PHY block resets pulsed (global first), the USB3 PHY GDSC and aux clocks on.
    setBits(gTcsr, 0x108, 1);  // TCSR_USB3_CLKREF_EN
    IODelay(10);
    wr(gGcc, kGccUsb3DpPhyPrimBcr, 1);
    wr(gGcc, kGccUsb3PhyPrimBcr, 1);
    IODelay(100);
    wr(gGcc, kGccUsb3PhyPrimBcr, 0);
    wr(gGcc, kGccUsb3DpPhyPrimBcr, 0);
    IODelay(100);
    if (!gdscOn(rd(gGcc, kGccUsb3PhyGdsc))) gdscEnable(gGcc, kGccUsb3PhyGdsc, "usb3 phy");
    branchEnable(gGcc, kGccUsb3PrimAux, "usb3 prim phy aux");
    branchEnable(gGcc, kGccUsb3PrimComAux, "usb3 prim phy com_aux");
    printf("axrpuck dp: power %s; tcsr clkref %#x bcr %#x/%#x\n", ok ? "ok" : "INCOMPLETE", rd(gTcsr, 0x108), rd(gGcc, kGccUsb3PhyPrimBcr),
           rd(gGcc, kGccUsb3DpPhyPrimBcr));
    return ok;
}

// Offsets in the combo PHY window.
constexpr uint32_t kCom = 0x0, kSerdes = 0x2000, kDpPhy = 0x2a00;  // TX0 +0x2200, TX1 +0x2600 (stage 3)
// The controller window: AHB +0, AUX +0x200, LINK +0x1000, P0 +0x2000.
constexpr uint32_t kAhb = 0x0, kAux = 0x200;
constexpr uint32_t kIntrStatus = kAhb + 0x20;
constexpr uint32_t kIntr1Status = 0x9249248u;        // AUX_I2C_DONE bit 3 ... AUX_ERROR bit 27 (dp_reg.h DP_INTERRUPT_STATUS1)
constexpr uint32_t kAuxErrors = kIntr1Status & ~8u & ~(1u << 24);  // all but DONE and PLL_UNLOCKED

uint32_t gPhyVersion;
int gOrientation;  // 0 CC1, 1 CC2

// Host init (dp_ctrl_host_init): controller reset, DP_COM for DP only, PHY reset, interrupt acks and masks, then the AUX PHY and AUX.
void hostInit() {
    wr(gCtrl, kAhb + 0x10, 1);  // SW_RESET
    IOSleep(1);
    wr(gCtrl, kAhb + 0x10, 0);
    // dp_catalog_ctrl_usb_reset (DP-only)
    wr(gPhy, kCom + 0x1c, 0x0a);
    wr(gPhy, kCom + 0x00, 0x02);
    wr(gPhy, kCom + 0x04, 0x01);
    wr(gPhy, kCom + 0x10, gOrientation ? 0x03 : 0x02);
    wr(gPhy, kCom + 0x0c, 0x00);
    wr(gPhy, kCom + 0x04, 0x00);
    wr(gPhy, kCom + 0x08, 0x01);
    wr(gPhy, kCom + 0x1c, 0x00);
    // dp_catalog_ctrl_phy_reset
    wr(gCtrl, kAhb + 0x14, 0x05);
    IOSleep(1);
    wr(gCtrl, kAhb + 0x14, 0x00);
    wr(gCtrl, kAhb + 0x20, 0x24924920);
    wr(gCtrl, kAhb + 0x24, 0x40000924);
    wr(gCtrl, kAhb + 0x28, 0x24924000);
    wr(gCtrl, kAhb + 0x34, 0x24);
    wr(gCtrl, kAhb + 0x38, 0x4cc);
    gPhyVersion = rd(gPhy, kDpPhy + 0xc) << 24 | rd(gPhy, kDpPhy + 0x8) << 16 | rd(gPhy, kDpPhy + 0x4) << 8 | rd(gPhy, kDpPhy + 0x0);
    // dp_catalog_aux_setup_v420
    wr(gPhy, kDpPhy + 0x18, 0x67);
    if (gPhyVersion >= 0x60000000u) wr(gPhy, kSerdes + 0xdc, 0x17);
    static const uint8_t auxCfg[10] = {0x00, 0x13, 0xa4, 0x00, 0x0a, 0x26, 0x0a, 0x03, 0xb7, 0x03};
    for (unsigned i = 0; i < 10; ++i) wr(gPhy, kDpPhy + 0x20 + 4 * i, auxCfg[i]);
    wr(gPhy, kDpPhy + 0x54, 0x1f);
    // aux_reset, aux_enable
    wr(gCtrl, kAux + 0x30, 0x2);
    IOSleep(1);
    wr(gCtrl, kAux + 0x30, 0x0);
    wr(gCtrl, kAux + 0x30, rd(gCtrl, kAux + 0x30) | 1);
    wr(gCtrl, kAux + 0x3c, 0xffff);
    wr(gCtrl, kAux + 0x40, 0xffff);
    printf("axrpuck dp: host init; ctrl hw %#x phy %#x dp_com mode %#x typec %#x\n", rd(gCtrl, kAhb + 0x0), gPhyVersion,
           rd(gPhy, kCom + 0x00), rd(gPhy, kCom + 0x10));
}

void auxClearHw() {
    (void)rd(gPhy, kDpPhy + 0xbc);
    wr(gPhy, kDpPhy + 0x4c, 0x1f);
    wr(gPhy, kDpPhy + 0x4c, 0x9f);
    wr(gPhy, kDpPhy + 0x4c, 0x00);
}
void ackIntr() {wr(gCtrl, kIntrStatus, (kIntr1Status << 1) | (kIntr1Status << 2));}

// One native AUX transaction (upstream dp_aux.c FIFO protocol). Returns the reply bytes read, or a negative code:
// -1 timeout, -2 controller error (status in *status), -3 NACK/DEFER reply.
int auxNative(bool read, uint32_t address, uint8_t *buffer, unsigned length, uint32_t *status) {
    if (!length || length > 16) return -4;
    const uint8_t header[4] = {(uint8_t)(((address >> 16) & 0xf) | (read ? 0x10 : 0)), (uint8_t)(address >> 8), (uint8_t)address,
                               (uint8_t)(length - 1)};
    const unsigned total = 4 + (read ? 0 : length);
    for (unsigned i = 0; i < total; ++i) {
        const uint32_t byte = i < 4 ? header[i] : buffer[i - 4];
        wr(gCtrl, kAux + 0x34, (byte << 8) | (i == 0 ? 0x80000000u : 0));
    }
    wr(gCtrl, kAux + 0x38, 0);
    auxClearHw();
    ackIntr();
    wr(gCtrl, kAux + 0x38, 1u << 9);  // GO, native
    uint32_t value = 0;
    for (unsigned waited = 0; waited < 250000; waited += 20) {
        value = rd(gCtrl, kIntrStatus);
        if (value & (8u | kAuxErrors)) break;
        IODelay(20);
    }
    *status = value;
    ackIntr();
    if (value & kAuxErrors) return -2;
    if (!(value & 8u)) return -1;
    if (!read) return 0;
    wr(gCtrl, kAux + 0x38, rd(gCtrl, kAux + 0x38) & ~(1u << 9));
    wr(gCtrl, kAux + 0x34, 0x80000001u);
    const uint32_t reply = rd(gCtrl, kAux + 0x34);
    for (unsigned i = 0; i < length; ++i) buffer[i] = (uint8_t)(rd(gCtrl, kAux + 0x34) >> 8);
    if ((reply >> 8) & 0xff & 3) return -3;  // AUX_NACK 1, AUX_DEFER 2 in the reply command's low bits
    return (int)length;
}

void hexLine(const char *what, const uint8_t *bytes, unsigned count) {
    static const char digits[] = "0123456789abcdef";
    char text[3 * 32 + 1];
    unsigned at = 0;
    for (unsigned i = 0; i < count && i < 32; ++i) {
        text[at++] = digits[bytes[i] >> 4];
        text[at++] = digits[bytes[i] & 15];
        text[at++] = ' ';
    }
    text[at] = 0;
    printf("axrpuck dp %s: %s\n", what, text);
}

// ---- GENI I2C, FIFO mode, polled (upstream i2c-qcom-geni.c / qcom-geni-se.h; reference only) ----
constexpr uint32_t kGeniStatus = 0x40, kGeniMClkCfg = 0x48, kGeniFw = 0x68, kGeniClkSel = 0x7c, kGeniByteGran = 0x254,
                   kGeniDmaMode = 0x258, kGeniTxPack0 = 0x260, kGeniTxPack1 = 0x264, kI2cTxLen = 0x26c, kI2cRxLen = 0x270,
                   kI2cScl = 0x278, kGeniRxPack0 = 0x284, kGeniRxPack1 = 0x288, kGeniMCmd0 = 0x600, kGeniMCmdCtrl = 0x604,
                   kGeniMIrqStatus = 0x610, kGeniMIrqClear = 0x618, kGeniTxFifo = 0x700, kGeniRxFifo = 0x780,
                   kGeniRxFifoStatus = 0x804, kGeniTxWatermark = 0x80c, kGeniRxWatermark = 0x810, kSeIrqEn = 0xe1c;
constexpr uint32_t kMCmdDone = 1u << 0, kMNack = 1u << 10, kMBusProto = 1u << 12, kMArbLost = 1u << 13, kMIllegal = 1u << 2,
                   kMCmdFailure = 1u << 3, kMRxLast = 1u << 27, kMRxWatermark = 1u << 26;
constexpr uint32_t kI2cWrite = 1, kI2cRead = 2, kStopStretch = 1u << 2;
constexpr uint8_t kRedriver = 0x1c;

bool gI2cReady;
// Wrapper and SE clocks on and pins on qup2_se6 (func 1, pull-up, 2 mA): all left so by the boot firmware. FIFO mode, byte
// packing (geni_se_config_packing 8 bits, 4 per word, MSB first).
bool i2cInit() {
    const uint32_t fw = rd(gSe, kGeniFw);
    if (((fw >> 8) & 0xff) != 3) {
        printf("axrpuck dp i2c: SE6 firmware %#x is not I2C\n", fw);
        return false;
    }
    for (uint32_t pin = 27; pin <= 28; ++pin) {
        const uint32_t cfg = rd(gTlmm, pin * 0x1000);
        if (((cfg >> 2) & 0xf) != 1) wr(gTlmm, pin * 0x1000, (cfg & ~0x3ffu) | (1u << 2) | 3u);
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
    printf("axrpuck dp i2c: ready; fw %#x status %#x tlmm %#x/%#x irq_en %#x\n", fw, rd(gSe, kGeniStatus), rd(gTlmm, 27 * 0x1000),
           rd(gTlmm, 28 * 0x1000), rd(gSe, kSeIrqEn));
    return true;
}
// Waits for the command's end; returns the M_IRQ status (cleared) or 0 on timeout (then the command is cancelled).
uint32_t i2cWait(uint8_t *rx, unsigned rxLength, unsigned *got) {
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
        if (status & (kMCmdDone | kMNack | kMBusProto | kMArbLost | kMIllegal | kMCmdFailure)) {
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
int i2cRead(uint8_t reg, uint8_t *out, unsigned count) {
    wr(gSe, kGeniMIrqClear, 0xffffffffu);
    wr(gSe, kI2cTxLen, 1);
    wr(gSe, kGeniMCmd0, (kI2cWrite << 27) | ((uint32_t)kRedriver << 9) | kStopStretch);
    wr(gSe, kGeniTxFifo, reg);
    unsigned got = 0;
    uint32_t status = i2cWait(nullptr, 0, &got);
    if (!status || (status & (kMNack | kMBusProto | kMArbLost | kMIllegal | kMCmdFailure))) {
        printf("axrpuck dp i2c: write of index %#x status %#x\n", reg, status);
        return -1;
    }
    wr(gSe, kI2cRxLen, count);
    wr(gSe, kGeniMCmd0, (kI2cRead << 27) | ((uint32_t)kRedriver << 9));
    status = i2cWait(out, count, &got);
    if (!status || (status & (kMNack | kMBusProto | kMArbLost | kMIllegal | kMCmdFailure))) {
        printf("axrpuck dp i2c: read status %#x got %u\n", status, got);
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

void stage2() {
    const int32_t state = axrpuck_dp_state;
    gOrientation = (state >> 8) & 1;
    printf("axrpuck dp: stage 2, pin %u hpd %u orientation CC%d mux %u\n", (unsigned)(state & 0x3f), (unsigned)((state >> 6) & 1),
           gOrientation + 1, (unsigned)((state >> 16) & 0xff));
    if (!votes()) {
        printf("axrpuck dp: votes failed, stopping\n");
        return;
    }
    if (!power()) {
        printf("axrpuck dp: power failed, stopping\n");
        survey("after power");
        return;
    }
    survey("after power");
    hostInit();
    uint8_t dpcd[16] = {};
    uint32_t status = 0;
    int rc = -1;
    for (unsigned attempt = 0; attempt < 5 && rc < 0; ++attempt) {
        rc = auxNative(true, 0x0, dpcd, 16, &status);
        if (rc < 0) IOSleep(10);
    }
    printf("axrpuck dp aux: DPCD read rc %d intr %#x\n", rc, status);
    if (rc > 0) hexLine("dpcd 000", dpcd, 16);

    gI2cReady = i2cInit();
    if (gI2cReady) {
        uint8_t regs[32] = {};
        rc = i2cRead(0x00, regs, 32);
        if (rc > 0) hexLine("redriver 00", regs, (unsigned)rc);
        else printf("axrpuck dp redriver: read rc %d\n", rc);
    }
}

void dpThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "dp");
    if (!mapWindow(gGcc, kGcc, kGccSize) || !mapWindow(gTcsr, kTcsrClkref, 0x1000) || !mapWindow(gTlmm, kTlmm, 0x20000) ||
        !mapWindow(gDisp, kDispcc, kDispccSize) || !mapWindow(gQup, kQup2, 0x1000) || !mapWindow(gSe, kSe6, 0x4000) ||
        !mapWindow(gPhy, kComboPhy, kComboPhySize) || !mapWindow(gCtrl, kDpCtrl, kDpCtrlSize)) {
        printf("axrpuck dp: mapping failed\n");
        return;
    }
    survey("at start");
    // Wait up to 4 minutes for the sink's HPD on port 0.
    for (unsigned i = 0; i < 2400 && !(axrpuck_dp_state >= 0 && (axrpuck_dp_state & 0x40)); ++i) IOSleep(100);
    if (!(axrpuck_dp_state >= 0 && (axrpuck_dp_state & 0x40))) {
        printf("axrpuck dp: no HPD on port 0 (state %#x)\n", (unsigned)axrpuck_dp_state);
        return;
    }
    survey("at HPD");
    if (gMode >= 2) stage2();
}

}  // namespace

extern "C" void axrpuck_dp_start(void) {
    if (!PE_parse_boot_argn("dp", &gMode, sizeof gMode) || !gMode) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(dpThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck dp: no thread\n");
}
