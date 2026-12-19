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
//   dp=3  then the redriver in DP mode, the PHY PLL (HBR, or dp-rate=20 for HBR2), the link and pixel clocks, link training and
//         the controller's test pattern at 1920x1080@60 RGB (milestone 1: no DPU)
//
// Runs on its own thread; never touches the USB debug gadget's port (port 1) or its PHY.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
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

Window gGcc, gTcsr, gTlmm, gDisp, gQup, gSe, gPhy, gCtrl, gIntf, gMdp, gSmmu;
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
constexpr uint32_t kCom = 0x0, kSerdes = 0x2000, kTx0 = 0x2200, kTx1 = 0x2600, kDpPhy = 0x2a00;
constexpr uint32_t kTxBlocks[2] = {kTx0, kTx1};
constexpr uint32_t kTpgZero[6] = {0x30, 0x38, 0x3c, 0x44, 0x40, 0x48};  // VSYNC/DISPLAY F1 and ACTIVE_V: unused
// The controller window: AHB +0, AUX +0x200, LINK +0x1000, P0 +0x2000.
constexpr uint32_t kAhb = 0x0, kAux = 0x200, kLink = 0x1000, kP0 = 0x2000;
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
    // 8-bit PHY registers read back with the byte copied into every lane of the word.
    gPhyVersion = (rd(gPhy, kDpPhy + 0xc) & 0xff) << 24 | (rd(gPhy, kDpPhy + 0x8) & 0xff) << 16 | (rd(gPhy, kDpPhy + 0x4) & 0xff) << 8 |
                  (rd(gPhy, kDpPhy + 0x0) & 0xff);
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
uint32_t gAuxReply;  // the last reply command byte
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
    // NACK and DEFER replies raise NACK_DEFER (bit 12, in kAuxErrors); upstream reads no reply byte (a write's first FIFO entry
    // read 0x12 on an ACKed write).
    if (!read) return 0;
    wr(gCtrl, kAux + 0x38, rd(gCtrl, kAux + 0x38) & ~(1u << 9));
    wr(gCtrl, kAux + 0x34, 0x80000001u);
    const uint32_t reply = rd(gCtrl, kAux + 0x34);
    for (unsigned i = 0; i < length; ++i) buffer[i] = (uint8_t)(rd(gCtrl, kAux + 0x34) >> 8);
    gAuxReply = (reply >> 8) & 0xff;  // discarded, as upstream does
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

int i2cWrite(uint8_t reg, uint8_t value) {
    wr(gSe, kGeniMIrqClear, 0xffffffffu);
    wr(gSe, kI2cTxLen, 2);
    wr(gSe, kGeniMCmd0, (kI2cWrite << 27) | ((uint32_t)kRedriver << 9));
    wr(gSe, kGeniTxFifo, (uint32_t)reg | (uint32_t)value << 8);
    unsigned got = 0;
    const uint32_t status = i2cWait(nullptr, 0, &got);
    if (!status || (status & (kMNack | kMBusProto | kMArbLost | kMIllegal | kMCmdFailure))) {
        printf("axrpuck dp i2c: write %#x=%#x status %#x\n", reg, value, status);
        return -1;
    }
    return 0;
}

// ---- stage 3 ----

uint8_t gDpcd[16];
unsigned gLanes, gRate;  // gRate: DPCD link-rate code, 0x0a HBR or 0x14 HBR2
bool gEnhanced;

int dpcdWrite(uint32_t address, const uint8_t *bytes, unsigned count) {
    uint8_t copy[16];
    for (unsigned i = 0; i < count && i < 16; ++i) copy[i] = bytes[i];
    uint32_t status = 0;
    int rc = -1;
    // DP 1.4 2.11.3.1: at least 7 retries on DEFER; a deferring sink usually answers within a few hundred microseconds.
    for (unsigned attempt = 0; attempt < 32 && rc < 0; ++attempt) {
        if (attempt) IODelay(500);
        rc = auxNative(false, address, copy, count, &status);
    }
    if (rc < 0) printf("axrpuck dp aux: write %#x rc %d intr %#x reply %#x\n", address, rc, status, gAuxReply);
    return rc;
}
int dpcdRead(uint32_t address, uint8_t *bytes, unsigned count) {
    uint32_t status = 0;
    int rc = -1;
    for (unsigned attempt = 0; attempt < 32 && rc < 0; ++attempt) {
        if (attempt) IODelay(500);
        rc = auxNative(true, address, bytes, count, &status);
    }
    if (rc < 0) printf("axrpuck dp aux: read %#x rc %d intr %#x reply %#x\n", address, rc, status, gAuxReply);
    return rc;
}

// NB7VPQ904M in DP mode (nb7vpq904m.c release_lanes with the niobe DT channel values): reg 0, then per channel A..D
// EQ (0x01+2ch), FLAT_GAIN (0x18+2ch), OUT_COMP (0x02+2ch), LOSS_MATCH (0x19+2ch).
bool redriverDp() {
    struct Chan {uint8_t eq, fg, oc, lm;};
    static const Chan dp[4] = {{0x0a, 0x00, 0x06, 0x02}, {0x0e, 0x03, 0x06, 0x02}, {0x0e, 0x03, 0x06, 0x02}, {0x0a, 0x00, 0x06, 0x02}};
    static const Chan usb[4] = {{0x08, 0x03, 0x06, 0x01}, {0x0c, 0x03, 0x06, 0x03}, {0x0c, 0x03, 0x06, 0x03}, {0x08, 0x03, 0x06, 0x01}};
    // 4 lanes: all DP (0xf5). 2 lanes CC1: A,B DP and C,D USB (0xf3); CC2: A,B USB and C,D DP (0xf1).
    const uint8_t mode = gLanes == 4 ? 0xf5 : (gOrientation ? 0xf1 : 0xf3);
    int rc = i2cWrite(0x00, mode);
    // AUX_SWITCH: the boot firmware leaves 0x03 (AUX off: the DPCD read timed out); Android runs with 0 (normal), never written there.
    rc |= i2cWrite(0x09, 0x00);
    for (unsigned ch = 0; ch < 4 && !rc; ++ch) {
        const bool isDp = gLanes == 4 || (gOrientation ? ch >= 2 : ch < 2);
        const Chan &c = isDp ? dp[ch] : usb[ch];
        rc |= i2cWrite((uint8_t)(0x01 + 2 * ch), c.eq);
        rc |= i2cWrite((uint8_t)(0x18 + 2 * ch), c.fg);
        rc |= i2cWrite((uint8_t)(0x02 + 2 * ch), c.oc);
        rc |= i2cWrite((uint8_t)(0x19 + 2 * ch), c.lm);
    }
    uint8_t regs[32] = {};
    const int got = i2cRead(0x00, regs, 32);
    if (got > 0) hexLine("redriver now", regs, (unsigned)got);
    return !rc;
}

// The vendor 4nm PLL (dp_config_vco_rate_4nm, 38.4 MHz reference table) for HBR or HBR2, then dp_pll_prepare.
bool pllConfigure() {
    const bool hbr2 = gRate == 0x14;
    const uint32_t spare0 = gLanes | (gOrientation ? 0x20u : 0x10u);
    wr(gPhy, kDpPhy + 0xc8, spare0);
    wr(gPhy, kTx0 + 0x5c, 0x0a);
    wr(gPhy, kTx1 + 0x5c, 0x0a);
    wr(gPhy, kDpPhy + 0x14, 0x0f);
    wr(gPhy, kDpPhy + 0x18, gLanes == 4 ? 0x7d : (gOrientation ? 0x6d : 0x75));
    struct W {uint16_t off; uint8_t hbr, hbr2;};
    static const W serdes[] = {
        {0x17c, 0x15, 0x15}, {0x110, 0x3b, 0x3b}, {0x0e4, 0x02, 0x02}, {0x0e0, 0x0c, 0x0c}, {0x0e8, 0x06, 0x06}, {0x164, 0x30, 0x30},
        {0x0f4, 0x0f, 0x0f}, {0x078, 0x36, 0x36}, {0x074, 0x16, 0x16}, {0x070, 0x06, 0x06}, {0x03c, 0x03, 0x01}, {0x088, 0x34, 0x46},
        {0x090, 0x00, 0x00}, {0x094, 0xc0, 0x00}, {0x098, 0x0b, 0x05}, {0x080, 0x07, 0x0f}, {0x084, 0x07, 0x0e}, {0x120, 0x08, 0x08}};
    for (const W &w : serdes) wr(gPhy, kSerdes + w.off, hbr2 ? w.hbr2 : w.hbr);
    wr(gPhy, kDpPhy + 0x70, hbr2 ? 0x02 : 0x01);
    static const W serdes2[] = {{0x174, 0x12, 0x12}, {0x0a0, 0x3f, 0x3f}, {0x0a4, 0x00, 0x00}, {0x140, 0x00, 0x00}, {0x0bc, 0x0a, 0x0a},
                                {0x07c, 0x14, 0x14}, {0x13c, 0x00, 0x00}, {0x0dc, 0x17, 0x17}, {0x170, 0x0f, 0x0f}, {0x058, 0x71, 0x97},
                                {0x05c, 0x0c, 0x10}};
    for (const W &w : serdes2) wr(gPhy, kSerdes + w.off, hbr2 ? w.hbr2 : w.hbr);
    wr(gPhy, kDpPhy + 0x1c, gOrientation ? 0x4c : 0x5c);
    wr(gPhy, kDpPhy + 0x24, 0x13);
    wr(gPhy, kDpPhy + 0x28, 0xa4);
    static const uint8_t txOff[11] = {0xc8, 0x20, 0x2c, 0x08, 0x1c, 0xc0, 0x60, 0xc4, 0x3c, 0x40, 0x24};
    static const uint8_t txVal[11] = {0x40, 0x30, 0x3b, 0x0f, 0x03, 0x0f, 0x00, 0x00, 0x0c, 0x0c, 0x04};
    wr(gPhy, kDpPhy + 0x78, 0x05);
    for (unsigned i = 0; i < 11; ++i) wr(gPhy, kTx0 + txOff[i], txVal[i]);
    wr(gPhy, kDpPhy + 0x9c, 0x05);
    for (unsigned i = 0; i < 11; ++i) wr(gPhy, kTx1 + txOff[i], txVal[i]);
    if (!gdscOn(rd(gDisp, kDispGdsc))) return false;
    wr(gPhy, kDpPhy + 0x70, (rd(gPhy, kDpPhy + 0x70) & ~3u) | (hbr2 ? 2u : 1u));
    // dp_pll_prepare
    wr(gPhy, kDpPhy + 0x10, 0x01);
    wr(gPhy, kDpPhy + 0x10, 0x05);
    wr(gPhy, kDpPhy + 0x10, 0x01);
    wr(gPhy, kDpPhy + 0x10, 0x09);
    wr(gPhy, kSerdes + 0x118, 0x20);
    const bool ready = poll(gPhy, kSerdes + 0x1f8, 1, 1, 10000);
    const bool freq = poll(gPhy, kSerdes + 0x1d0, 1, 1, 10000);
    const bool lock = poll(gPhy, kSerdes + 0x1d0, 2, 2, 10000);
    wr(gPhy, kDpPhy + 0x10, 0x19);
    const bool tsync = poll(gPhy, kDpPhy + 0xe4, 1, 1, 10000);
    const bool phyReady = poll(gPhy, kDpPhy + 0xe4, 2, 2, 10000);
    printf("axrpuck dp pll: %s c_ready %d freq %d lock %d tsync %d phy_ready %d (status %#x cmn %#x)\n", hbr2 ? "HBR2" : "HBR", ready,
           freq, lock, tsync, phyReady, rd(gPhy, kDpPhy + 0xe4), rd(gPhy, kSerdes + 0x1d0));
    return ready && lock && phyReady;
}

// Link and pixel clocks from the PHY PLL: link RCG src 1 /1 (link rate/10), pixel0 src 2 (vco_div 1350 MHz at HBR and HBR2)
// with M/N 11/100 for 148.5 MHz.
bool linkClocks() {
    bool ok = rcgSet(gDisp, kDispLinkRcg, 0x101, "dptx0 link");
    ok &= branchEnable(gDisp, kDispLink, "dptx0 link");
    ok &= branchEnable(gDisp, kDispLinkIntf, "dptx0 link_intf");
    wr(gDisp, kDispPixel0Rcg + 0x8, 0x000b);
    wr(gDisp, kDispPixel0Rcg + 0xc, 0xffa6);
    wr(gDisp, kDispPixel0Rcg + 0x10, 0xff9b);
    ok &= rcgSet(gDisp, kDispPixel0Rcg, 0x2200, "dptx0 pixel0");
    ok &= branchEnable(gDisp, kDispPixel0, "dptx0 pixel0");
    printf("axrpuck dp clocks: link %s; link_div %#x\n", ok ? "on" : "INCOMPLETE", rd(gDisp, kDispLinkDiv));
    return ok;
}

// dp_catalog_ctrl_late_phy_init (2 lanes: bias per orientation as upstream qmp v4/v6), then the reset of TX levels.
bool latePhyInit() {
    uint32_t bias0 = 0x3f, bias1 = 0x3f;
    if (gLanes == 2) {
        bias0 = gOrientation ? 0x3f : 0x15;
        bias1 = gOrientation ? 0x15 : 0x3f;
    }
    wr(gPhy, kTx0 + 0x58, 0x10);
    wr(gPhy, kTx0 + 0x54, bias0);
    wr(gPhy, kTx1 + 0x58, 0x10);
    wr(gPhy, kTx1 + 0x54, bias1);
    wr(gPhy, kDpPhy + 0x10, 0x18);
    IODelay(2000);
    wr(gPhy, kDpPhy + 0x10, 0x19);
    const bool ok = poll(gPhy, kDpPhy + 0xe4, 2, 2, 10000);
    for (uint32_t tx : kTxBlocks) {
        wr(gPhy, tx + 0x5c, 0x0a);
        wr(gPhy, tx + 0x14, 0x27);
        wr(gPhy, tx + 0x0c, 0x20);
    }
    if (!ok) printf("axrpuck dp: late phy init, PHY not ready (%#x)\n", rd(gPhy, kDpPhy + 0xe4));
    return ok;
}

// Swing and pre-emphasis (dp_catalog_ctrl_update_vx_px_v420) from the niobe DT tables.
void setLevels(unsigned v, unsigned p) {
    static const uint8_t swingLow[16] = {0x07, 0x0f, 0x16, 0x1f, 0x11, 0x1e, 0x1f, 0xff, 0x16, 0x1f, 0xff, 0xff, 0x1f, 0xff, 0xff, 0xff};
    static const uint8_t preLow[16] = {0x00, 0x0d, 0x14, 0x1a, 0x00, 0x0e, 0x15, 0xff, 0x00, 0x0e, 0xff, 0xff, 0x02, 0xff, 0xff, 0xff};
    static const uint8_t swingHigh[16] = {0x02, 0x12, 0x16, 0x1a, 0x09, 0x19, 0x1f, 0xff, 0x10, 0x1f, 0xff, 0xff, 0x1f, 0xff, 0xff, 0xff};
    static const uint8_t preHigh[16] = {0x00, 0x0c, 0x15, 0x1b, 0x02, 0x0e, 0x16, 0xff, 0x02, 0x11, 0xff, 0xff, 0x04, 0xff, 0xff, 0xff};
    if (v > 3) v = 3;
    if (v + p > 3) p = 3 - v;
    const uint8_t *swing = gRate >= 0x14 ? swingHigh : swingLow, *pre = gRate >= 0x14 ? preHigh : preLow;
    for (uint32_t tx : kTxBlocks) {
        wr(gPhy, tx + 0x14, 0x2a);
        wr(gPhy, tx + 0x0c, 0x20);
        wr(gPhy, tx + 0x14, swing[v * 4 + p] | 0x20u);
        wr(gPhy, tx + 0x0c, pre[v * 4 + p] | 0x20u);
    }
}

// dp_ctrl_configure_source_link_params.
void sourceLink() {
    wr(gCtrl, kLink + 0x38, 0xe4);
    uint32_t main = rd(gCtrl, kLink + 0x00) & ~3u;
    wr(gCtrl, kLink + 0x00, main);
    wr(gCtrl, kLink + 0x00, main | 2u);
    wr(gCtrl, kLink + 0x00, main);
    wr(gCtrl, kLink + 0x00, main | 1u | 0x02000000u);  // ENABLE | FB_BOUNDARY_SEL
    wr(gCtrl, kLink + 0x08, 0x1u | 0x2u | 0x4u | ((gLanes - 1) << 4) | (gEnhanced ? 0x40u : 0) | (1u << 8) | (2u << 13));
    wr(gCtrl, kLink + 0x44, 0x8);
}

bool setPattern(unsigned pattern) {  // 1 TPS1, 2 TPS2
    wr(gCtrl, kLink + 0x04, 1u << (pattern - 1));
    const bool ok = poll(gCtrl, kLink + 0x40, 1u << (3 + pattern - 1), 1u << (3 + pattern - 1), 10000);
    if (!ok) printf("axrpuck dp: pattern %u not ready (mainlink_ready %#x)\n", pattern, rd(gCtrl, kLink + 0x40));
    return ok;
}

bool train() {
    const uint8_t bw[2] = {(uint8_t)gRate, (uint8_t)(gLanes | (gEnhanced ? 0x80 : 0))};
    if (dpcdWrite(0x100, bw, 2) < 0) return false;
    unsigned v = 0, p = 0;
    uint8_t status[6] = {};
    // Clock recovery: TPS1, scrambling off.
    if (!setPattern(1)) return false;
    const uint8_t tps1 = 0x21;
    if (dpcdWrite(0x102, &tps1, 1) < 0) return false;
    bool cr = false;
    for (unsigned tries = 0; tries < 10 && !cr; ++tries) {
        setLevels(v, p);
        const uint8_t set = (uint8_t)(v | (p << 3) | (v == 3 ? 4 : 0) | (p == 3 ? 0x20 : 0));
        const uint8_t sets[2] = {set, set};
        if (dpcdWrite(0x103, sets, gLanes > 2 ? 2 : gLanes) < 0) return false;
        if (gLanes == 4 && dpcdWrite(0x105, sets, 2) < 0) return false;
        IODelay(500);
        if (dpcdRead(0x202, status, 6) < 0) return false;
        cr = true;
        for (unsigned lane = 0; lane < gLanes; ++lane) cr &= (status[lane / 2] >> (4 * (lane & 1))) & 1;
        if (!cr) {
            unsigned nv = 0, np = 0;
            for (unsigned lane = 0; lane < gLanes; ++lane) {
                const uint8_t adj = status[4 + lane / 2] >> (4 * (lane & 1));
                if ((adj & 3u) > nv) nv = adj & 3u;
                if (((adj >> 2) & 3u) > np) np = (adj >> 2) & 3u;
            }
            v = nv;
            p = np;
        }
    }
    hexLine("cr status 202", status, 6);
    if (!cr) {printf("axrpuck dp: clock recovery failed at v%u p%u\n", v, p); return false;}
    // Channel equalization: TPS2.
    if (!setPattern(2)) return false;
    const uint8_t tps2 = 0x22;
    if (dpcdWrite(0x102, &tps2, 1) < 0) return false;
    bool eq = false;
    for (unsigned tries = 0; tries < 6 && !eq; ++tries) {
        setLevels(v, p);
        const uint8_t set = (uint8_t)(v | (p << 3) | (v == 3 ? 4 : 0) | (p == 3 ? 0x20 : 0));
        const uint8_t sets[2] = {set, set};
        if (dpcdWrite(0x103, sets, gLanes > 2 ? 2 : gLanes) < 0) return false;
        if (gLanes == 4 && dpcdWrite(0x105, sets, 2) < 0) return false;
        IODelay(1000);
        if (dpcdRead(0x202, status, 6) < 0) return false;
        eq = (status[2] & 1) != 0;  // INTERLANE_ALIGN_DONE
        for (unsigned lane = 0; lane < gLanes; ++lane) eq &= ((status[lane / 2] >> (4 * (lane & 1))) & 7u) == 7u;
        if (!eq) {
            unsigned nv = 0, np = 0;
            for (unsigned lane = 0; lane < gLanes; ++lane) {
                const uint8_t adj = status[4 + lane / 2] >> (4 * (lane & 1));
                if ((adj & 3u) > nv) nv = adj & 3u;
                if (((adj >> 2) & 3u) > np) np = (adj >> 2) & 3u;
            }
            v = nv;
            p = np;
        }
    }
    hexLine("eq status 202", status, 6);
    const uint8_t off = 0;
    dpcdWrite(0x102, &off, 1);
    wr(gCtrl, kLink + 0x04, 0);
    printf("axrpuck dp: link training %s at %s x%u v%u p%u\n", eq ? "done" : "FAILED", gRate == 0x14 ? "HBR2" : "HBR", gLanes, v, p);
    return eq;
}

// 1920x1080@60 (CEA VIC 16) from the controller's timing engine and test pattern (dp_catalog_panel_timing_cfg, _tpg_cfg).
// dp_catalog_panel_dp_flush (vendor): stream 0's timing/MSA/TU registers are double-buffered and latch only after
// LINK+0x2f8 bit0 (stream 1: 0x2fc) is set.
void streamFlush(const char *when) {
    // dp_panel_hw_cfg ends with config_dto(!enable): P0+0x7c bit1 (DTO) is cleared whenever a stream is enabled; it resets to 1.
    wr(gCtrl, kP0 + 0x7c, rd(gCtrl, kP0 + 0x7c) & ~2u);
    const uint32_t before = rd(gCtrl, kLink + 0x2f8);
    wr(gCtrl, kLink + 0x2f8, before | 1);
    IODelay(100);
    const uint32_t soon = rd(gCtrl, kLink + 0x2f8);
    IODelay(1000);
    printf("axrpuck dp: flush %s (%#x -> %#x, 1 ms later %#x)\n", when, before, soon, rd(gCtrl, kLink + 0x2f8));
}

bool video(bool tpg = true) {
    wr(gCtrl, kLink + 0x1c, 0x04650898);  // TOTAL_HOR_VER
    wr(gCtrl, kLink + 0x20, 0x002900c0);  // START_HOR_VER_FROM_SYNC
    wr(gCtrl, kLink + 0x24, 0x0005002c);  // HSYNC_VSYNC_WIDTH_POLARITY (both active high)
    wr(gCtrl, kLink + 0x28, 0x04380780);  // ACTIVE_HOR_VER
    wr(gCtrl, kP0 + 0x14, rd(gCtrl, kP0 + 0x14) & ~0x10u);  // no widebus
    wr(gCtrl, kLink + 0x2c, 0x21);        // MISC0: 8 bpc RGB, sync clock
    wr(gCtrl, kLink + 0x18, 0x8000);      // NVID
    wr(gCtrl, kLink + 0x10, gRate == 0x14 ? 0x2333 : 0x4666);  // MVID = 148.5 MHz * 0x8000 / link clock
    // Transfer unit (upstream _dp_ctrl_calc_tu for 148.5 MHz, 1920 + 280, 24 bpp, 2 lanes; tmp/dp-recipe/upstream/tu_host.c).
    if (gLanes != 2) {printf("axrpuck dp: no TU values for %u lanes\n", gLanes); return false;}
    wr(gCtrl, kLink + 0x30, gRate == 0x14 ? 0x26000e : 0xf0021);
    wr(gCtrl, kLink + 0x4c, gRate == 0x14 ? 0x1f : 0x27);
    wr(gCtrl, kLink + 0x34, gRate == 0x14 ? 0x41001b : 0x0);
    if (!tpg) {
        // Pixels come from the DPU's INTF_0: controller BIST and its own timing engine off, stream enable (bit 8) kept.
        wr(gCtrl, kP0 + 0x00, 0);
        wr(gCtrl, kP0 + 0x10, 0x100);
    }
    // Test pattern generator.
    if (tpg) {
    wr(gCtrl, kP0 + 0x18, 0x0898002c);
    wr(gCtrl, kP0 + 0x1c, 0x0025c3f8);
    wr(gCtrl, kP0 + 0x24, 0x00002af8);
    wr(gCtrl, kP0 + 0x20, 0);
    wr(gCtrl, kP0 + 0x28, 0);
    wr(gCtrl, kP0 + 0x4c, 0x083f00c0);
    wr(gCtrl, kP0 + 0x50, 0);
    wr(gCtrl, kP0 + 0x2c, 0x00016118);
    wr(gCtrl, kP0 + 0x34, 0x0025a13f);
    for (uint32_t off : kTpgZero) wr(gCtrl, kP0 + off, 0);
    wr(gCtrl, kP0 + 0x58, 0);
    wr(gCtrl, kP0 + 0x60, 0x100);
    wr(gCtrl, kP0 + 0x64, 0x5);
    wr(gCtrl, kP0 + 0x00, 0x1);
    setBits(gCtrl, kP0 + 0x10, 1);
    }
    // dp_catalog_panel_config_ctrl (stream 0): CONFIGURATION_CTRL, then P0+0x88 = MAINLINK_CTRL bit 8 and P0+0x10 bit 8 (the
    // stream's enable next to TIMING_ENGINE_EN; traced from the vendor binary).
    wr(gCtrl, kLink + 0x08, 0x1u | 0x2u | 0x4u | ((gLanes - 1) << 4) | (gEnhanced ? 0x40u : 0) | (1u << 8) | (2u << 13));
    wr(gCtrl, kP0 + 0x88, (rd(gCtrl, kLink + 0x00) >> 8) & 1);
    setBits(gCtrl, kP0 + 0x10, 0x100);
    streamFlush("tpg");
    wr(gCtrl, kLink + 0x04, 0x80);  // SEND_VIDEO (BIT 7; BIT 8 is PUSH_IDLE). Android reads 0x80 here with video on.
    const bool ok = poll(gCtrl, kLink + 0x40, 1, 1, 250000);  // upstream waits up to 200 ms for READY_FOR_VIDEO
    printf("axrpuck dp: video %s (mainlink_ready %#x state %#x intr %#x/%#x p0 bist %#x te %#x intf %#x)\n", ok ? "ON" : "not ready",
           rd(gCtrl, kLink + 0x40), rd(gCtrl, kLink + 0x04), rd(gCtrl, kAhb + 0x20), rd(gCtrl, kAhb + 0x24), rd(gCtrl, kP0 + 0x00),
           rd(gCtrl, kP0 + 0x10), rd(gCtrl, kP0 + 0x14));
    return ok;
}

// Clock frequency meter (vendor debugcc-niobe tables): dispcc debug mux 0x11000 (post-div 0xd004 = /4, CBCR 0xd000) feeds GCC
// debug mux 0x62024 sel 0x8e (post-div 0x62004 = /2, CBCR 0x62000); the GCC counter (ctl 0x62048, status 0x6204c, XO/4 CBCR
// 0x62008) counts the result against XO/4. A short and a full run with the same count mean the clock is stopped.
uint32_t meterRun(uint32_t ticks) {
    wr(gGcc, 0x62048, ticks);
    for (unsigned i = 0; i < 20000 && (rd(gGcc, 0x6204c) & (1u << 25)); ++i) IODelay(1);
    wr(gGcc, 0x62048, (1u << 20) | ticks);
    for (unsigned i = 0; i < 200000 && !(rd(gGcc, 0x6204c) & (1u << 25)); ++i) IODelay(1);
    return rd(gGcc, 0x6204c) & 0x1ffffff;
}
uint64_t clockRate(uint32_t dispSel) {
    wr(gDisp, 0x11000, (rd(gDisp, 0x11000) & ~0x1ffu) | dispSel);
    wr(gDisp, 0xd004, (rd(gDisp, 0xd004) & ~0xfu) | 3);
    setBits(gDisp, 0xd000, 1);
    wr(gGcc, 0x62024, (rd(gGcc, 0x62024) & ~0x3ffu) | 0x8e);
    wr(gGcc, 0x62004, (rd(gGcc, 0x62004) & ~0xfu) | 1);
    setBits(gGcc, 0x62000, 1);
    setBits(gGcc, 0x62008, 1);
    const uint32_t shortCount = meterRun(0x1000);
    const uint32_t fullCount = meterRun(0x10000);
    wr(gGcc, 0x62008, rd(gGcc, 0x62008) & ~1u);
    if (shortCount == fullCount) return 0;
    return (((uint64_t)fullCount * 10 + 15) * 4800000 / (0x10000 * 10 + 35)) * 8;
}
void clockReport() {
    static const struct {const char *name; uint32_t sel;} kClocks[] = {
        {"xo", 0x57}, {"aux", 0x51}, {"link", 0x30}, {"link_intf", 0x32}, {"pixel0", 0x3c}, {"mdp", 0x58}};
    char text[160];
    size_t at = 0;
    for (const auto &c : kClocks)
        at += (size_t)snprintf(text + at, sizeof text - at, "%s %llu kHz; ", c.name, (unsigned long long)(clockRate(c.sel) / 1000));
    printf("axrpuck dp clock meter: %s\n", text);
}
// Watch INTR_STATUS2 for 3 s: READY_FOR_VIDEO (bit0) and FRAME_END (bit6) times tell a stopped pixel clock from a slow one.
void frameWatch() {
    int readyMs = -1, frameMs = -1;
    for (int ms = 0; ms < 3000 && (readyMs < 0 || frameMs < 0); ++ms) {
        const uint32_t st = rd(gCtrl, kAhb + 0x24);
        if (readyMs < 0 && ((st & 1) || (rd(gCtrl, kLink + 0x40) & 1))) readyMs = ms;
        if (frameMs < 0 && (st & 0x40)) frameMs = ms;
        IODelay(1000);
    }
    printf("axrpuck dp: frame watch ready %d ms, frame_end %d ms (intr2 %#x mainlink_ready %#x)\n", readyMs, frameMs,
           rd(gCtrl, kAhb + 0x24), rd(gCtrl, kLink + 0x40));
}

// Two dumps 50 ms apart: which P0/LINK registers move (a running timing engine, FIFO status).
void blockDump(const char *what, uint32_t base, unsigned words) {
    char text[64 * 9 + 1];
    for (unsigned pass = 0; pass < 2; ++pass) {
        size_t at = 0;
        for (unsigned i = 0; i < words && at + 10 < sizeof text; ++i)
            at += (size_t)snprintf(text + at, sizeof text - at, "%x ", rd(gCtrl, base + 4 * i));
        printf("axrpuck dp %s %c: %s\n", what, pass ? 'b' : 'a', text);
        if (!pass) IOSleep(50);
    }
}
// Second try: SEND_VIDEO on the idle link first, then the test pattern (the DPU path starts its source before SEND_VIDEO, but
// the P0 timing engine may want the link in video state first).
bool videoRetry() {
    wr(gCtrl, kLink + 0x04, 0);
    wr(gCtrl, kP0 + 0x10, 0);
    wr(gCtrl, kP0 + 0x00, 0);
    IOSleep(20);
    wr(gCtrl, kLink + 0x04, 0x80);
    IOSleep(1);
    wr(gCtrl, kP0 + 0x00, 0x1);
    wr(gCtrl, kP0 + 0x10, 0x101);
    streamFlush("retry");
    const bool ok = poll(gCtrl, kLink + 0x40, 1, 1, 250000);
    printf("axrpuck dp: video retry %s (mainlink_ready %#x state %#x intr2 %#x)\n", ok ? "ON" : "not ready", rd(gCtrl, kLink + 0x40),
           rd(gCtrl, kLink + 0x04), rd(gCtrl, kAhb + 0x24));
    return ok;
}

// MDP core clock at XO (RCG 0x80d8 CFG 1, CBCR 0x800c): the DPU registers and the INTF timing engine run on it.
bool mdpClock() {
    bool ok = rcgSet(gDisp, 0x80d8, 0x1, "mdp");
    ok &= branchEnable(gDisp, 0x800c, "mdp");
    printf("axrpuck dp: mdp clock %s\n", ok ? "on (xo)" : "FAILED");
    return ok;
}
// DPU INTF_0 (DP, MDP+0x35000 [niobe DT sde-intf-off]) timing for 1080p60 with the upstream DP adjustment
// (dpu_hw_intf_setup_timing_engine); with no layer mixer behind it the interface sends its underflow colour.
void intfPath() {
    if (!gIntf.va && !mapWindow(gIntf, 0xae35000, 0x1000)) {printf("axrpuck dp: intf map failed\n"); return;}
    wr(gCtrl, kLink + 0x04, 0);
    wr(gCtrl, kP0 + 0x00, 0);
    wr(gCtrl, kP0 + 0x10, 0x100);
    IOSleep(5);
    printf("axrpuck dp intf0 before: te %#x cfg %#x status %#x frames %#x\n", rd(gIntf, 0x0), rd(gIntf, 0x4), rd(gIntf, 0x26c),
           rd(gIntf, 0xac));
    wr(gIntf, 0x08, 0x0898002c);
    wr(gIntf, 0x0c, 0x0025c3f8);
    wr(gIntf, 0x14, 0x00002af8);
    wr(gIntf, 0x3c, 0x083f00c0);
    wr(gIntf, 0x1c, 0x00016118);
    wr(gIntf, 0x24, 0x0025a13f);
    wr(gIntf, 0x40, 0x083f00c0);
    wr(gIntf, 0x2c, 0x00016118);
    wr(gIntf, 0x34, 0x0025a257);
    wr(gIntf, 0x44, 0);
    wr(gIntf, 0x48, 0xff);
    wr(gIntf, 0x4c, 0);
    wr(gIntf, 0x50, 0);
    wr(gIntf, 0xa8, 0x3);
    wr(gIntf, 0x04, rd(gIntf, 0x04) | (3u << 29));
    wr(gIntf, 0x90, 0x213f);
    wr(gIntf, 0x60, 0x10);
    wr(gIntf, 0x64, 0x083f00c0);
    wr(gIntf, 0x68, 0);
    wr(gIntf, 0x00, 1);
    IOSleep(1);
    streamFlush("intf");
    wr(gCtrl, kLink + 0x04, 0x80);
    for (unsigned pass = 0; pass < 2; ++pass) {
        printf("axrpuck dp intf0 %c: te %#x status %#x frames %#x line %#x\n", pass ? 'b' : 'a', rd(gIntf, 0x0), rd(gIntf, 0x26c),
               rd(gIntf, 0xac), rd(gIntf, 0xb0));
        IOSleep(50);
    }
}

// ---- DPU scanout (dp=4). Offsets are vendor DT sde-*-off values, relative to MDSS 0xae00000 (upstream's MDP base is +0x1000).
// niobe's DPU reports v11 (MDSS HW_VERSION 0xb0000000) but uses the v12 mixer/CTL scheme: Android's live LM reads the
// BG/FG_SRC_SEL reset value 0xc0c0 at 0x14/0x44 and its CTL_LAYER registers stay 0 (tmp/dp-recipe/android-live/sde-blocks.txt).
constexpr uint32_t kMdpCtl0 = 0x16000, kMdpDma0 = 0x25000, kMdpIntf0 = 0x35000, kMdpLm0 = 0x45000;
constexpr uint32_t kGopPa = 0xb8000000, kGopStride = 1920 * 4;

// dispcc PLL1 (Lucid OLE, 600 MHz: clk_lucid_ole_pll_configure + alpha_pll_lucid_evo_enable with the niobe config) and the
// MDP clock at PLL1/3 = 200 MHz (map_6 src 4; LOW_SVS on disp_cx and mx, inside the dcx SVS vote).
bool mdpClockPll() {
    constexpr uint32_t pll = 0x1000;
    const uint32_t mode = rd(gDisp, pll);
    printf("axrpuck dp: disp pll1 mode %#x opmode %#x l %#x\n", mode, rd(gDisp, pll + 0x04), rd(gDisp, pll + 0x10));
    if ((mode & 0x80000001u) != 0x80000001u) {
        wr(gDisp, pll + 0x10, 0x4444001f);   // L 31 | CAL_L 0x44 << 16 | RINGOSC_CAL_L 0x44 << 24
        wr(gDisp, pll + 0x14, 0x4000);       // ALPHA: 19.2 MHz * 31.25 = 600 MHz
        wr(gDisp, pll + 0x20, 0x20485699);
        wr(gDisp, pll + 0x24, 0x00182261);
        wr(gDisp, pll + 0x28, 0x82aa299c);
        wr(gDisp, pll + 0x1c, 0x5);          // USER_CTL_U (USER_CTL and TEST_CTL are 0: write_config skips zeros)
        wr(gDisp, pll + 0x30, 0x3);
        wr(gDisp, pll + 0x34, 0x9000);
        wr(gDisp, pll + 0x38, 0x34);
        wr(gDisp, pll, rd(gDisp, pll) & ~1u);  // OUTCTRL off
        wr(gDisp, pll + 0x04, 0);              // STANDBY
        wr(gDisp, pll, rd(gDisp, pll) | 4u);   // RESET_N
        wr(gDisp, pll + 0x04, 1);              // RUN
        if (!poll(gDisp, pll, 0x80000000u, 0x80000000u, 5000)) {
            printf("axrpuck dp: disp pll1 did not lock (mode %#x)\n", rd(gDisp, pll));
            return false;
        }
        wr(gDisp, pll + 0x18, rd(gDisp, pll + 0x18) | 0x7);  // PLL_OUT_MASK
        wr(gDisp, pll, rd(gDisp, pll) | 1u);                 // OUTCTRL
    }
    bool ok = rcgSet(gDisp, 0x80d8, 0x405, "mdp pll1/3");
    ok &= branchEnable(gDisp, 0x800c, "mdp");
    printf("axrpuck dp: disp pll1 mode %#x; mdp clock %s\n", rd(gDisp, pll), ok ? "on" : "FAILED");
    return ok;
}

void intfTiming() {
    const uint32_t i = kMdpIntf0;
    wr(gMdp, i + 0x08, 0x0898002c);
    wr(gMdp, i + 0x0c, 0x0025c3f8);
    wr(gMdp, i + 0x14, 0x00002af8);
    wr(gMdp, i + 0x3c, 0x083f00c0);
    wr(gMdp, i + 0x1c, 0x00016118);
    wr(gMdp, i + 0x24, 0x0025a13f);
    wr(gMdp, i + 0x40, 0x083f00c0);
    wr(gMdp, i + 0x2c, 0x00016118);
    wr(gMdp, i + 0x34, 0x0025a257);
    wr(gMdp, i + 0x44, 0);
    wr(gMdp, i + 0x48, 0xff);      // underflow colour
    wr(gMdp, i + 0x4c, 0);
    wr(gMdp, i + 0x50, 0);
    wr(gMdp, i + 0xa8, 0x3);
    wr(gMdp, i + 0x04, rd(gMdp, i + 0x04) | (3u << 29));
    wr(gMdp, i + 0x90, 0x213f);
    wr(gMdp, i + 0x60, 0x10);
    wr(gMdp, i + 0x64, 0x083f00c0);
    wr(gMdp, i + 0x68, 0);
    wr(gMdp, i + 0x25c, (rd(gMdp, i + 0x25c) & ~0xfu) | 0x0);  // INTF_MUX: PINGPONG_0 (Android: 0x000f0004 for PP4)
}

// CTL0 flush (upstream dpu_hw_ctl_trigger_flush_v1): INTF_0 and its DP peripheral, LM0, the CTL itself, optionally DMA0.
void ctlFlush(bool dma0) {
    wr(gMdp, kMdpCtl0 + 0x110, 1);   // CTL_INTF_FLUSH: INTF_0
    wr(gMdp, kMdpCtl0 + 0x128, 1);   // CTL_PERIPH_FLUSH: INTF_0 (DP)
    wr(gMdp, kMdpCtl0 + 0x18, (1u << 31) | (1u << 30) | (1u << 17) | (1u << 6) | (dma0 ? (1u << 11) : 0));
}

void dpuStatus(const char *when) {
    printf("axrpuck dp dpu %s: intf te %#x status %#x frames %#x line %#x; ctl flush %#x; lm out %#x fg0 %#x; dma0 fmt %#x addr %#x\n",
           when, rd(gMdp, kMdpIntf0), rd(gMdp, kMdpIntf0 + 0x26c), rd(gMdp, kMdpIntf0 + 0xac), rd(gMdp, kMdpIntf0 + 0xb0),
           rd(gMdp, kMdpCtl0 + 0x18), rd(gMdp, kMdpLm0 + 0x04), rd(gMdp, kMdpLm0 + 0x44), rd(gMdp, kMdpDma0 + 0x30),
           rd(gMdp, kMdpDma0 + 0x14));
    printf("axrpuck dp dpu %s: intf underflow colour %#x intr en %#x status %#x raw %#x\n", when, rd(gMdp, kMdpIntf0 + 0x48),
           rd(gMdp, kMdpIntf0 + 0x1c0), rd(gMdp, kMdpIntf0 + 0x1c4), rd(gMdp, kMdpIntf0 + 0x1c8));
}

// Read-only: where does the apps SMMU send MDSS0's unsecure stream (DT smmu_sde_unsec iommus <0x1c00 0x2>; the SMMU node lists
// qcom,handoff-smrs <0x1c00 0x2 ...>, i.e. the boot loader's splash setup)? True only when a fetch of a physical address
// can work: SMMU off, a bypass S2CR, or a context bank with translation disabled.
bool smmuDisplayPhysical() {
    if (!gSmmu.va && !mapWindow(gSmmu, 0x15000000, 0x100000)) {printf("axrpuck dp smmu: map failed\n"); return false;}
    const uint32_t cr0 = rd(gSmmu, 0), id0 = rd(gSmmu, 0x20), id1 = rd(gSmmu, 0x24);
    const bool exids = (cr0 >> 3) & 1;
    const unsigned nsmr = id0 & 0xff, ncb = id1 & 0xff;
    const uint32_t shift = (id1 >> 31) ? 16 : 12, pages = 2u << ((id1 >> 28) & 7);
    printf("axrpuck dp smmu: cr0 %#x id0 %#x id1 %#x smrs %u banks %u%s\n", cr0, id0, id1, nsmr, ncb, exids ? " exids" : "");
    if (cr0 & 1) return true;  // CLIENTPD: every stream bypasses
    const uint32_t idMask = exids ? 0xffffu : 0x7fffu;
    bool matched = false, physical = true;
    for (unsigned n = 0; n < nsmr && n < 256; ++n) {
        const uint32_t smr = rd(gSmmu, 0x800 + 4 * n), s2cr = rd(gSmmu, 0xc00 + 4 * n);
        if (exids ? !((s2cr >> 10) & 1) : !(smr >> 31)) continue;
        const uint32_t id = smr & idMask, mask = (smr >> 16) & idMask;
        if (((0x1c00u ^ id) & ~mask & idMask) && ((0x1c02u ^ id) & ~mask & idMask)) continue;
        matched = true;
        const unsigned type = (s2cr >> 16) & 3, cb = s2cr & 0xff;
        if (type == 0 && cb < ncb && (((uint64_t)pages + cb + 1) << shift) <= gSmmu.size) {
            const uint32_t base = (pages + cb) << shift;
            const uint32_t sctlr = rd(gSmmu, base), cbar = rd(gSmmu, (1u << shift) + 4 * cb);
            printf("axrpuck dp smmu: smr[%u] %#x s2cr %#x -> cb %u cbar %#x sctlr %#x ttbr0 %#x_%08x tcr %#x fsr %#x\n", n, smr, s2cr, cb,
                   cbar, sctlr, rd(gSmmu, base + 0x24), rd(gSmmu, base + 0x20), rd(gSmmu, base + 0x30), rd(gSmmu, base + 0x58));
            if (sctlr & 1) physical = false;
        } else {
            printf("axrpuck dp smmu: smr[%u] %#x s2cr %#x type %u\n", n, smr, s2cr, type);
            if (type != 1) physical = false;
        }
    }
    if (!matched) {
        printf("axrpuck dp smmu: no SMR for 0x1c00; unmatched streams %s\n", (cr0 >> 10) & 1 ? "fault" : "bypass");
        physical = !((cr0 >> 10) & 1);
    }
    return physical;
}

// Private S1 domain for MDSS0's unsecure stream (SID 0x1c00, mask 0x2), shaped like QcomXnuUsbDebug's QcomUsbDmaDomain:
// a free context bank and SMR slot (nothing else covers the SID, bank unreferenced, translation off, FSR idle), the same
// CBA2R/CBAR/TCR2/TCR/MAIR/SCTLR values, the same write order (bank, TLBIASID + sync, SCTLR, S2CR, SMR, verify, SMR valid).
// The tables map only the GOP framebuffer: IOVA 0xb8000000 = PA, 4 x 2 MiB read-only non-cacheable blocks. No bypass.
// Run-time tables: a static 8 KiB array grows __DATA into a retained prelink segment.
IOBufferMemoryDescriptor *gDispTableMemory;
struct DispDomain {bool live; unsigned slot, cb; uint16_t asid; uint32_t cbBase;} gDispDomain;
void wr64(const Window &w, uint32_t offset, uint64_t value) {
    *reinterpret_cast<volatile uint64_t *>(w.va + offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
uint64_t rd64(const Window &w, uint32_t offset) {return *reinterpret_cast<volatile uint64_t *>(w.va + offset);}

bool dispDomainInstall() {
    if (gDispDomain.live) return true;
    if (!gSmmu.va && !mapWindow(gSmmu, 0x15000000, 0x100000)) return false;
    if (!gDispTableMemory)
        gDispTableMemory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), 8192, 0x0000fffffffff000ull);
    if (!gDispTableMemory || gDispTableMemory->prepare() != kIOReturnSuccess) {printf("axrpuck dp smmu: no table memory\n"); return false;}
    uint8_t *gDispTables = static_cast<uint8_t *>(gDispTableMemory->getBytesNoCopy());
    IOByteCount segment = 0;
    const uint64_t l1 = gDispTableMemory->getPhysicalSegment(0, &segment, kIOMemoryMapperNone), l2 = l1 + 4096;
    if (!gDispTables || !l1 || (l1 & 0xfff) || segment < 8192) {printf("axrpuck dp smmu: tables not contiguous (%#llx, %llu)\n", l1, (unsigned long long)segment); return false;}
    uint64_t *t = reinterpret_cast<uint64_t *>(gDispTables);
    memset(gDispTables, 0, 8192);
    t[(kGopPa >> 30) & 3] = l2 | 3;
    for (unsigned b = 0; b < 4; ++b) t[512 + ((kGopPa >> 21) & 511) + b] = (uint64_t)(kGopPa + (b << 21)) | 0x0060000000000ec5ull;
    for (uintptr_t a = (uintptr_t)gDispTables; a < (uintptr_t)gDispTables + 8192; a += 64)
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");

    const uint32_t cr0 = rd(gSmmu, 0), id0 = rd(gSmmu, 0x20), id1 = rd(gSmmu, 0x24), id2 = rd(gSmmu, 0x28);
    if ((cr0 >> 3) & 1) {printf("axrpuck dp smmu: extended stream ids, not handled\n"); return false;}
    const unsigned nsmr = id0 & 0xff, ncb = id1 & 0xff, ns2 = (id1 >> 16) & 0xff;
    const uint32_t shift = (id1 >> 31) ? 16 : 12, pages = 2u << ((id1 >> 28) & 7), gr1 = 1u << shift;
    if (nsmr > 128 || ncb > 128 || (((uint64_t)pages + ncb) << shift) > gSmmu.size) return false;
    bool used[128] = {};
    unsigned slot = ~0u;
    for (unsigned n = 0; n < nsmr; ++n) {
        const uint32_t smr = rd(gSmmu, 0x800 + 4 * n), s2cr = rd(gSmmu, 0xc00 + 4 * n);
        if (!(smr >> 31)) {if (slot == ~0u) slot = n; continue;}
        if ((s2cr & 0xff) < ncb) used[s2cr & 0xff] = true;
        const uint32_t id = smr & 0x7fff, mask = (smr >> 16) & 0x7fff;
        if (!((0x1c00u ^ id) & ~mask & 0x7fff) || !((0x1c02u ^ id) & ~mask & 0x7fff)) {
            printf("axrpuck dp smmu: smr[%u] %#x already covers the display stream\n", n, smr);
            return false;
        }
    }
    bool asidUsed[0x100] = {};  // ASIDs 0xfc00..0xfcff
    for (unsigned i = 0; i < ncb; ++i) {
        const uint32_t cbar = rd(gSmmu, gr1 + 4 * i);
        if (((cbar >> 16) & 3) == 3 && ((cbar >> 8) & 0xff) < ncb) used[(cbar >> 8) & 0xff] = true;
        if (((cbar >> 16) & 3) == 0) continue;
        const uint32_t base = (pages + i) << shift;
        for (uint32_t off = 0x20; off <= 0x28; off += 8) {
            const uint16_t a = (uint16_t)(rd64(gSmmu, base + off) >> 48);
            if ((a & 0xff00) == 0xfc00) asidUsed[a & 0xff] = true;
        }
    }
    unsigned cb = ~0u;
    for (unsigned i = ns2; i < ncb; ++i) {
        if (used[i]) continue;
        const uint32_t base = (pages + i) << shift;
        if (rd(gSmmu, base) & 1) continue;
        if (rd(gSmmu, base + 0x58) & 0xc00001feu) continue;
        cb = i;
        break;
    }
    uint16_t asid = 0;
    for (unsigned a = 0xff; a > 0; --a) if (!asidUsed[a]) {asid = (uint16_t)(0xfc00 | a); break;}
    if (slot == ~0u || cb == ~0u || !asid) {printf("axrpuck dp smmu: no free slot/bank/asid (%u %u %#x)\n", slot, cb, asid); return false;}
    const uint32_t base = (pages + cb) << shift;
    printf("axrpuck dp smmu: display domain: smr slot %u, bank %u (%#x), asid %#x, tables %#llx\n", slot, cb, base, asid, l1);
    const uint32_t ps = id2 & 15;
    wr(gSmmu, gr1 + 0x800 + 4 * cb, 1);                                       // CBA2R: VA64
    wr(gSmmu, gr1 + 4 * cb, 0x1f300);                                         // CBAR: S1 translate, S2 bypass, WB, NSH
    wr(gSmmu, base + 0x10, (rd(gSmmu, base + 0x10) & ~0x38017u) | 0x38010u | ps);  // TCR2: SEP, AS (16-bit ASID), PASize
    wr(gSmmu, base + 0x30, 0x803520);                                         // TCR: EPD1, IS, WBWA walks, T0SZ 32
    wr64(gSmmu, base + 0x20, l1 | ((uint64_t)asid << 48));                    // TTBR0
    wr64(gSmmu, base + 0x28, (uint64_t)asid << 48);                           // TTBR1
    wr(gSmmu, base + 0x38, 0x44ff);                                           // MAIR0: 0 normal WBWA, 1 normal NC
    wr(gSmmu, base + 0x3c, 0);
    wr(gSmmu, base + 0x34, 0);
    wr(gSmmu, base + 0x610, asid);                                            // TLBIASID
    wr(gSmmu, base + 0x7f0, 0xffffffffu);                                     // TLBSYNC
    unsigned spins = 0;
    while ((rd(gSmmu, base + 0x7f4) & 1) && spins++ < 1000) IODelay(1);
    if (spins >= 1000) {printf("axrpuck dp smmu: TLB sync timeout\n"); return false;}
    wr(gSmmu, base, 0x27);                                                    // SCTLR: CFRE AFE TRE M
    wr(gSmmu, 0xc00 + 4 * slot, cb);                                          // S2CR: translate via cb
    wr(gSmmu, 0x800 + 4 * slot, 0x00021c00);                                  // SMR, not yet valid
    if (rd(gSmmu, 0xc00 + 4 * slot) != cb || rd(gSmmu, 0x800 + 4 * slot) != 0x00021c00 || rd(gSmmu, base) != 0x27 ||
        (rd(gSmmu, base + 0x58) & 0xc00001feu)) {
        printf("axrpuck dp smmu: readback mismatch (s2cr %#x smr %#x sctlr %#x fsr %#x)\n", rd(gSmmu, 0xc00 + 4 * slot),
               rd(gSmmu, 0x800 + 4 * slot), rd(gSmmu, base), rd(gSmmu, base + 0x58));
        return false;
    }
    wr(gSmmu, 0x800 + 4 * slot, 0x80021c00);                                  // SMR valid: SID 0x1c00 mask 0x2
    gDispDomain = {true, slot, cb, asid, base};
    printf("axrpuck dp smmu: display domain live (smr %#x s2cr %#x ttbr0 %#llx)\n", rd(gSmmu, 0x800 + 4 * slot),
           rd(gSmmu, 0xc00 + 4 * slot), rd64(gSmmu, base + 0x20));
    return true;
}
void dispDomainFaults(const char *when) {
    if (!gDispDomain.live) return;
    const uint32_t b = gDispDomain.cbBase;
    printf("axrpuck dp smmu %s: fsr %#x far %#llx fsynr0 %#x\n", when, rd(gSmmu, b + 0x58), rd64(gSmmu, b + 0x60), rd(gSmmu, b + 0x68));
}

// CPU memory bandwidth probe: best of 4 copies of 4 MiB (cached, so DRAM-bound), in MB/s.
void cpuCopyRate(const char *when) {
    static uint8_t *buf;
    constexpr size_t kBytes = 4u << 20;
    if (!buf) buf = static_cast<uint8_t *>(IOMallocData(2 * kBytes));
    if (!buf) return;
    uint64_t best = ~0ull;
    for (unsigned i = 0; i < 4; ++i) {
        const uint64_t t0 = mach_absolute_time();
        memcpy(buf + kBytes, buf, kBytes);
        uint64_t ns;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        if (ns < best) best = ns;
    }
    // ALU only: 20M dependent adds, no memory traffic.
    uint64_t spin = ~0ull, acc = 1;
    for (unsigned i = 0; i < 2; ++i) {
        const uint64_t t0 = mach_absolute_time();
        for (uint32_t n = 0; n < 20000000; ++n) __asm__ volatile("add %0, %0, %1" : "+r"(acc) : "r"((uint64_t)n));
        uint64_t ns;
        absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        if (ns < spin) spin = ns;
    }
    uint64_t mpidr;
    __asm__ volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    printf("axrpuck dp cpu copy %s: 4 MiB in %llu us (%llu MB/s); 20M adds in %llu us; mpidr %#llx\n", when, best / 1000,
           best ? (4ull << 20) * 1000 / best : 0, spin / 1000, mpidr & 0xffffff);
}

// SSPP DMA0 fetching the GOP framebuffer (linear XRGB8888 = B,G,R,X bytes; upstream dpu_hw_sspp setup_format/rects/pe/address).
void dma0Dump(const char *when) {
    for (uint32_t off = 0; off < 0x1d0; off += 0x20)
        printf("axrpuck dp dma0 %s %03x: %08x %08x %08x %08x %08x %08x %08x %08x\n", when, off, rd(gMdp, kMdpDma0 + off),
               rd(gMdp, kMdpDma0 + off + 4), rd(gMdp, kMdpDma0 + off + 8), rd(gMdp, kMdpDma0 + off + 12), rd(gMdp, kMdpDma0 + off + 16),
               rd(gMdp, kMdpDma0 + off + 20), rd(gMdp, kMdpDma0 + off + 24), rd(gMdp, kMdpDma0 + off + 28));
}

void dma0Fetch(uint32_t w = 1920, uint32_t h = 1080, uint32_t stride = kGopStride) {
    const uint32_t d = kMdpDma0, size = (h << 16) | w;
    // The boot loader's splash used this pipe: clear what shapes the fetch (exclusion rect, UBWC, decimation, CDP, multirect).
    wr(gMdp, d + 0x40, 0);            // EXCL_REC_CTL
    wr(gMdp, d + 0x44, 0);            // UBWC_STATIC_CTRL
    wr(gMdp, d + 0x48, 0x87);         // FETCH_CONFIG: reset value
    wr(gMdp, d + 0xb4, 0);            // DECIMATION_CONFIG
    wr(gMdp, d + 0x134, 0);           // CDP_CNTL
    wr(gMdp, d + 0x13c, 0);           // CDP_CNTL_REC1
    wr(gMdp, d + 0x170, 0);           // MULTIRECT_OPMODE
    wr(gMdp, d + 0x00, size);         // SRC_SIZE
    wr(gMdp, d + 0x08, 0);            // SRC_XY
    wr(gMdp, d + 0x0c, size);         // OUT_SIZE
    wr(gMdp, d + 0x10, 0);            // OUT_XY
    wr(gMdp, d + 0x14, kGopPa);       // SRC0_ADDR
    wr(gMdp, d + 0x18, 0);
    wr(gMdp, d + 0x1c, 0);
    wr(gMdp, d + 0x20, 0);
    wr(gMdp, d + 0x24, stride);       // SRC_YSTRIDE0
    wr(gMdp, d + 0x28, 0);
    wr(gMdp, d + 0x30, 0x000236ff);   // SRC_FORMAT: 8 bpc x4, 4 bytes, tight, unpack count 4
    wr(gMdp, d + 0x34, 0x03020001);   // UNPACK: B, G, R, A
    wr(gMdp, d + 0x38, 0x80000000);   // OP_MODE: PE_OVERRIDE
    static constexpr uint32_t kPeZero[] = {0x100, 0x104, 0x110, 0x114, 0x120, 0x124}, kPeReq[] = {0x108, 0x118, 0x128};
    for (uint32_t off : kPeZero) wr(gMdp, d + off, 0);
    for (uint32_t off : kPeReq) wr(gMdp, d + off, size);  // REQ_PIXELS
    wr(gMdp, d + 0x138, 1u << 31);
    // LM0 stage 0 (v12): opaque DMA0 over the border.
    wr(gMdp, kMdpLm0 + 0x40, 0x100);        // BLEND0_OP: FG const, BG const
    wr(gMdp, kMdpLm0 + 0x48, 0x03ff0000);   // CONST_ALPHA_V12: fg 0x3ff, bg 0
    wr(gMdp, kMdpLm0 + 0x44, 0xc000);       // FG_SRC_SEL: rec0 = DMA0 (type 0, id 0), rec1 none
    wr(gMdp, kMdpCtl0 + 0x12c, 1);          // CTL_PIPE_ACTIVE: DMA0
    wr(gMdp, kMdpCtl0 + 0xfc, 1);           // CTL_FETCH_PIPE_ACTIVE: DMA0
    ctlFlush(true);
}

void dpuScanout() {
    if (!mdpClockPll()) return;
    if (!gMdp.va && !mapWindow(gMdp, 0xae00000, 0x80000)) {printf("axrpuck dp: mdp map failed\n"); return;}
    clockReport();
    printf("axrpuck dp: mdss hw %#x\n", rd(gMdp, 0));
    intfTiming();
    // LM0: 1920x1080, nothing staged, purple border (v12 border colour: c0 G, c1 B, c2 R, c3 A; 10 bits each).
    wr(gMdp, kMdpLm0 + 0x00, 0);
    wr(gMdp, kMdpLm0 + 0x04, 0x04380780);
    wr(gMdp, kMdpLm0 + 0x14, 0xc0c0);
    wr(gMdp, kMdpLm0 + 0x1c, 0x03ff0000);
    wr(gMdp, kMdpLm0 + 0x20, 0x03ff03ff);
    for (uint32_t stage = 0; stage < 11; ++stage) wr(gMdp, kMdpLm0 + 0x40 + 0x30 * stage + 4, 0xc0c0);
    wr(gMdp, kMdpCtl0 + 0x14, 0xf0000000);  // CTL_TOP: video mode, group id 0xf
    wr(gMdp, kMdpCtl0 + 0xf4, 1);           // CTL_INTF_ACTIVE: INTF_0
    wr(gMdp, kMdpCtl0 + 0x130, 1);          // CTL_LAYER_ACTIVE: LM_0
    wr(gMdp, kMdpCtl0 + 0x12c, 0);
    wr(gMdp, kMdpCtl0 + 0xfc, 0);
    ctlFlush(false);
    IOSleep(1);
    wr(gMdp, kMdpIntf0 + 0x00, 1);          // INTF timing engine on
    IOSleep(40);
    dpuStatus("border");
    const bool ready = video(false);
    frameWatch();
    dpuStatus("sent");
    if (!ready) return;
    printf("axrpuck dp: border colour up; fetch in 20 s\n");
    for (unsigned i = 0; i < 10; ++i) {cpuCopyRate("border"); IOSleep(2000);}
    if (!smmuDisplayPhysical() && !dispDomainInstall()) {printf("axrpuck dp: no path from the display stream to the GOP; not fetching\n"); return;}
    // Step the fetch up (the first full-frame fetch ended in an interrupts-masked timeout panic): 64x64, half, full.
    // QoS test. Any SSPP fetch, even 64x64, cut the CPU's memcpy from ~12 GB/s to ~80 MB/s (ALU unaffected), and it stayed
    // there after the fetch stopped: DMA0's danger/safe signalling at reset values throttling the CPUs. Paint bars into the GOP,
    // fetch the full frame, then step DMA0's QoS: reset values, upstream SM8750 linear LUTs with danger/safe on, danger/safe off.
    Window gop{};
    if (mapWindow(gop, kGopPa, 1920 * 4 * 270)) {
        static constexpr uint32_t kBars[8] = {0xffffff, 0xffff00, 0x00ffff, 0x00ff00, 0xff00ff, 0xff0000, 0x0000ff, 0x202020};
        for (uint32_t y = 0; y < 270; ++y)
            for (uint32_t x = 0; x < 1920; ++x)
                *reinterpret_cast<volatile uint32_t *>(gop.va + y * kGopStride + x * 4) = kBars[x / 240];
        __asm__ volatile("dsb sy" ::: "memory");
        printf("axrpuck dp: bars painted into the top quarter of the GOP\n");
    }
    auto qos = [](const char *when) {
        printf("axrpuck dp qos %s: danger %#x safe %#x; dma0 danger_lut %#x safe_lut %#x creq %#x %#x/%#x qos_ctrl %#x\n", when,
               rd(gMdp, 0x1000 + 0x360), rd(gMdp, 0x1000 + 0x364), rd(gMdp, kMdpDma0 + 0x60), rd(gMdp, kMdpDma0 + 0x64),
               rd(gMdp, kMdpDma0 + 0x68), rd(gMdp, kMdpDma0 + 0x74), rd(gMdp, kMdpDma0 + 0x78), rd(gMdp, kMdpDma0 + 0x6c));
        cpuCopyRate(when);
    };
    qos("pre-fetch");
    // Display bandwidth, sized like Android's mdss_mdp votes (interconnect_summary): 2.5 GB/s peak on the hf path into the LLCC,
    // 800 MB/s on DDR. Upstream sm8750.c: MM0 = qns_mem_noc_hf (32 B), SH0 = qns_llcc (16 B), MC0 = ebi (4 B); ACV and SH1
    // (qnm_mnoc_hf, chm_apps) are enable-mask BCMs. User-approved per-boot votes, 2026-12-19.
    int bw = axrpuck_rpmh_bcm_vote("SH1", 0, 0, 1);
    bw |= axrpuck_rpmh_bcm_vote("ACV", 0, 0, 1);
    bw |= axrpuck_rpmh_bcm_vote("MC0", 800000, 4, 0);
    bw |= axrpuck_rpmh_bcm_vote("SH0", 2500000, 16, 0);
    bw |= axrpuck_rpmh_bcm_vote("MM0", 2500000, 32, 0);
    IOSleep(50);
    qos(bw ? "bandwidth vote failed" : "bandwidth voted");
    dma0Dump("as left");
    dma0Fetch();
    dma0Dump("ours");
    IOSleep(300);
    dpuStatus("fetch");
    dispDomainFaults("fetch");
    qos("fetch, reset qos");
    wr(gMdp, kMdpDma0 + 0x60, 0x3ffff);
    wr(gMdp, kMdpDma0 + 0x64, 0xfe00);
    wr(gMdp, kMdpDma0 + 0x74, 0x22335777);
    wr(gMdp, kMdpDma0 + 0x78, 0x00112222);
    wr(gMdp, kMdpDma0 + 0x6c, 1);
    IOSleep(300);
    qos("fetch, upstream luts");
    wr(gMdp, kMdpDma0 + 0x6c, 0);
    IOSleep(300);
    qos("fetch, danger/safe off");
    printf("axrpuck dp: stride 7680 window\n");
    IOSleep(12000);
    dma0Fetch(1920, 1080, kGopStride + 128);
    printf("axrpuck dp: stride 7808 window\n");
    IOSleep(12000);
    dpuStatus("fetch +12s");
    dispDomainFaults("fetch +12s");
    qos("fetch +12s");
    wr(gMdp, kMdpLm0 + 0x44, 0xc0c0);
    wr(gMdp, kMdpCtl0 + 0x12c, 0);
    wr(gMdp, kMdpCtl0 + 0xfc, 0);
    ctlFlush(true);
    IOSleep(300);
    dpuStatus("fetch off");
    qos("fetch off");
    printf("axrpuck dp: fetch off; border again\n");
}

void stage3() {
    const unsigned pin = (unsigned)(axrpuck_dp_state & 0x3f);
    gLanes = (pin == 3 || pin == 5) ? 4 : 2;
    if ((gDpcd[2] & 0x1f) < gLanes) gLanes = gDpcd[2] & 0x1f;
    gEnhanced = (gDpcd[2] & 0x80) != 0;
    unsigned force = 0;
    PE_parse_boot_argn("dp-rate", &force, sizeof force);
    gRate = force == 0x14 && gDpcd[1] >= 0x14 ? 0x14 : 0x0a;
    if (gDpcd[1] < 0x0a || gLanes != 2) {
        printf("axrpuck dp: sink max rate %#x lanes %u: need HBR x2\n", gDpcd[1], gLanes);
        return;
    }
    printf("axrpuck dp: stage 3, %s x%u%s\n", gRate == 0x14 ? "HBR2" : "HBR", gLanes, gEnhanced ? " enhanced framing" : "");
    if (!gI2cReady || !redriverDp()) {printf("axrpuck dp: redriver not set, stopping\n"); return;}
    if (!pllConfigure()) return;
    if (!linkClocks()) return;
    if (!latePhyInit()) return;
    sourceLink();
    if (!train()) return;
    clockReport();
    if (gMode >= 4) {dpuScanout(); return;}
    if (video()) return;
    frameWatch();
    blockDump("p0", kP0, 40);
    blockDump("link", kLink, 32);
    if (!mdpClock()) return;
    clockReport();
    if (videoRetry()) return;
    frameWatch();
    intfPath();
    frameWatch();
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
    for (unsigned i = 0; i < 16; ++i) gDpcd[i] = dpcd[i];

    gI2cReady = i2cInit();
    if (gI2cReady) {
        uint8_t regs[32] = {};
        rc = i2cRead(0x00, regs, 32);
        if (rc > 0) hexLine("redriver 00", regs, (unsigned)rc);
        else printf("axrpuck dp redriver: read rc %d\n", rc);
    }
    if (gMode >= 3) {
        if (gDpcd[0]) stage3();
        else {
            // No DPCD yet: the redriver may gate AUX too. Set it and try again.
            const unsigned pin = (unsigned)(axrpuck_dp_state & 0x3f);
            gLanes = (pin == 3 || pin == 5) ? 4 : 2;
            if (gI2cReady && redriverDp()) {
                IOSleep(20);
                rc = dpcdRead(0x0, dpcd, 16);
                if (rc > 0) {
                    hexLine("dpcd 000", dpcd, 16);
                    for (unsigned i = 0; i < 16; ++i) gDpcd[i] = dpcd[i];
                    stage3();
                }
            }
        }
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
