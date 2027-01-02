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
//         the controller's test pattern (milestone 1: no DPU)
//   dp=4  the DPU instead, scanning out the boot framebuffer (1920x1080)
//
// The sink's EDID picks the picture once, when it appears (AxrpuckDpMode.h): 1920x1080@60 for a monitor, 3840x1200@72 side by side
// for the glasses (dp-hz=60 or 90; 72 and 90 in YCbCr 4:2:2), which get the framebuffer in both eyes and a pose header in the first row
// (dp-pose=0: black instead; 1: once their clock follows ours, AxrpuckGlassesUsb.cpp; 2: always). When the sink
// leaves (the glasses restart themselves about 30 s after Android's service goes quiet), everything stops and starts over with the next
// HPD, EDID included. The framebuffer's own size never changes.
//
// Runs on its own thread; never touches the USB debug gadget's port (port 1) or its PHY.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckDpAudioRegs.h"
#include "AxrpuckDpMode.h"
#include "AxrpuckHeadTrack.h"
#include "AxrpuckUsb3Phy.h"
#include "AxrpuckSmmu.h"

extern "C" volatile uint32_t pagani_screen_state;   // A830Dcvs.h: bit 0, nobody sees the display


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
const AxrpuckDpMode *gPicture = &kAxrpuckDpMonitor;  // set in stage3 from the EDID, while nothing is scanned out
uint32_t gDropsAtStart;  // axrpuck_dp_drops when this attempt began
bool sinkGone() {return __atomic_load_n(&axrpuck_dp_drops, __ATOMIC_ACQUIRE) != gDropsAtStart;}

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
    const int dcx = axrpuck_rpmh_vote("dcx.lvl", 1, 128, 0);  // VDD_DISP_CX >= SVS: dispcc0, the MDSS GDSC, link <= 270 MHz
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
unsigned gPortLanes;  // DisplayPort lanes of the pin assignment: 4 (C, E) or 2 (D), the other two are USB3's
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

uint64_t uptimeMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000;
}
bool sharesUsb3() {
    uint32_t usb3 = 1;
    PE_parse_boot_argn("dp-usb3", &usb3, sizeof usb3);
    return usb3 && gPortLanes == 2;
}
// Host init (dp_ctrl_host_init): controller reset, DP_COM for DP only, PHY reset, interrupt acks and masks, then the AUX PHY and AUX.
// Two lanes of DisplayPort leave the other two to USB3 (msm_ssphy_qmp_init, phy-msm-ssusb-qmp.c): the PHY's common block in combined
// mode and its USB3 half started. The host controller runs from this PHY's clock, so that clock comes from the crystal while the PHY starts
// again. It does for every plug, as on Android: turned, the lanes have changed sides, and also on the same side the link often did not train
// (GCC_USB3_PRIM_PHY_PIPE_CLK_SRC: 0 the PHY, 2 the crystal; gcc-niobe.c, gcc_parent_map_15). Nothing is on the SuperSpeed port then.
// dp-usb3=0: DisplayPort only, as with four lanes.
bool gPhyAgain;  // a display left since: the PHY starts again for the next one
bool usb3Phy() {
    static bool up, parked;
    static int orientation;
    if (up && orientation == gOrientation && !gPhyAgain) return true;
    gPhyAgain = false;
    if (up) {
        printf("axrpuck dp: the USB3 PHY starts again (CC%d, before CC%d)\n", gOrientation + 1, orientation + 1);
        wr(gGcc, kGccUsb3PrimPipeMux, (rd(gGcc, kGccUsb3PrimPipeMux) & ~3u) | 2u);
        IODelay(10);
        parked = true;
    }
    wr(gPhy, kCom + 0x08, 0x01);    // POWER_DOWN_CTRL: common block up
    wr(gPhy, 0x1c40, 0x01);         // USB3 PCS POWER_DOWN_CONTROL: up
    wr(gPhy, kCom + 0x04, 0x01);
    wr(gPhy, kCom + 0x04, 0x00);
    wr(gPhy, kCom + 0x1c, 0x0f);    // both PHYs held in reset by software
    wr(gPhy, kCom + 0x10, gOrientation ? 0x03 : 0x02);
    wr(gPhy, kCom + 0x00, 0x03);    // USB3 and DP
    (void)rd(gPhy, kCom + 0x00);
    wr(gPhy, kCom + 0x1c, 0x00);
    wr(gPhy, kCom + 0x08, 0x01);    // again: the reset above powered both down
    wr(gPhy, 0x1c40, 0x01);
    for (const auto &r : kAxrpuckUsb3PhyInit) wr(gPhy, r.offset, r.value);
    wr(gPhy, 0x1c00, 0x00);         // PCS SW_RESET
    wr(gPhy, 0x1c44, 0x03);         // PCS START
    up = poll(gPhy, 0x1c14, 1u << 6, 0, 10000);
    orientation = gOrientation;
    if (up && parked) {
        wr(gGcc, kGccUsb3PrimPipeMux, rd(gGcc, kGccUsb3PrimPipeMux) & ~3u);
        parked = false;
    }
    printf("axrpuck dp: usb3 phy %s (status %#x power %#x start %#x mode %#x typec %#x)\n", up ? "up" : "NOT READY", rd(gPhy, 0x1c14),
           rd(gPhy, 0x1c40), rd(gPhy, 0x1c44), rd(gPhy, kCom + 0x00), rd(gPhy, kCom + 0x10));
    return up;
}
void auxReset() {  // aux_reset, aux_enable; the channel's own time limits: 0xffff of 19.2 MHz, 3.4 ms
    wr(gCtrl, kAux + 0x30, 0x2);
    IOSleep(1);
    wr(gCtrl, kAux + 0x30, 0x0);
    wr(gCtrl, kAux + 0x30, rd(gCtrl, kAux + 0x30) | 1);
    wr(gCtrl, kAux + 0x3c, 0xffff);
    wr(gCtrl, kAux + 0x40, 0xffff);
}
void hostInit() {
    wr(gCtrl, kAhb + 0x10, 1);  // SW_RESET
    IOSleep(1);
    wr(gCtrl, kAhb + 0x10, 0);
    const bool shared = sharesUsb3() && usb3Phy();
    if (!shared) {
        // dp_catalog_ctrl_usb_reset (DP-only)
        wr(gPhy, kCom + 0x1c, 0x0a);
        wr(gPhy, kCom + 0x00, 0x02);
        wr(gPhy, kCom + 0x04, 0x01);
        wr(gPhy, kCom + 0x10, gOrientation ? 0x03 : 0x02);
        wr(gPhy, kCom + 0x0c, 0x00);
        wr(gPhy, kCom + 0x04, 0x00);
        wr(gPhy, kCom + 0x08, 0x01);
        wr(gPhy, kCom + 0x1c, 0x00);
    }
    __atomic_store_n(&axrpuck_usb3_phy, shared ? 1 : -1, __ATOMIC_RELEASE);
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
    auxReset();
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
int auxTransfer(bool read, uint32_t address, uint8_t *buffer, unsigned length, uint32_t *status, uint32_t control) {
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
    wr(gCtrl, kAux + 0x38, (1u << 9) | control);  // GO
    uint32_t value = 0;
    for (unsigned waited = 0; waited < 20000; waited += 20) {
        value = rd(gCtrl, kIntrStatus);
        if (value & (8u | kAuxErrors)) break;
        IODelay(20);
    }
    *status = value;
    ackIntr();
    if (value & kAuxErrors) return -2;
    if (!(value & 8u)) {
        // Neither done nor an error: the channel hangs, in one start of four at the first write after the training pattern came on. Waiting on
        // does not help, and after 1.1 to 1.2 s without training the glasses leave DisplayPort mode (v691). Linux's msm_dp_aux_transfer resets it, too.
        printf("axrpuck dp aux: no answer about %#x after 20 ms, the channel is reset\n", address);
        auxReset();
        return -1;
    }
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
int auxNative(bool read, uint32_t address, uint8_t *buffer, unsigned length, uint32_t *status) {
    return auxTransfer(read, address, buffer, length, status, 0);
}

// The base EDID block over I2C-over-AUX, 16 bytes at a time with the offset sent before each (upstream dp_aux_transfer_helper).
bool readEdid(uint8_t edid[128]) {
    constexpr uint32_t i2c = 1u << 8, noAddress = 1u << 10, noStop = 1u << 11;
    uint32_t status = 0;
    for (unsigned at = 0; at < 128; at += 16) {
        int rc = -1;
        for (unsigned attempt = 0; attempt < 16 && rc < 0 && !sinkGone(); ++attempt) {
            if (attempt) IODelay(500);
            uint8_t offset = (uint8_t)at;
            rc = auxTransfer(false, 0x50, &offset, 1, &status, i2c | noAddress | noStop);
            if (rc >= 0) rc = auxTransfer(true, 0x50, edid + at, 16, &status, i2c | noAddress);
        }
        if (rc < 0) {printf("axrpuck dp edid: read at %u rc %d intr %#x\n", at, rc, status); return false;}
    }
    return true;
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

// ---- the redriver over the shared GENI I2C bus (AxrpuckI2c.cpp) ----
constexpr uint8_t kRedriver = 0x1c;

bool gI2cReady;
bool i2cInit() {return axrpuck_i2c_init() == 0;}
int i2cRead(uint8_t reg, uint8_t *out, unsigned count) {return axrpuck_i2c_read(kRedriver, reg, out, count);}
int i2cWrite(uint8_t reg, uint8_t value) {return axrpuck_i2c_write(kRedriver, reg, value);}

// ---- stage 3 ----

uint8_t gDpcd[16];
unsigned gLanes, gRate;  // gRate: DPCD link-rate code, 0x0a HBR or 0x14 HBR2
bool gEnhanced;
uint32_t gStreamUp;  // 1 once the sink gets a steady picture: the audio registers may be used (axrpuck_dp_audio_*)

int dpcdWrite(uint32_t address, const uint8_t *bytes, unsigned count) {
    uint8_t copy[16];
    for (unsigned i = 0; i < count && i < 16; ++i) copy[i] = bytes[i];
    uint32_t status = 0;
    int rc = -1;
    // DP 1.4 2.11.3.1: at least 7 retries on DEFER; a deferring sink usually answers within a few hundred microseconds.
    for (unsigned attempt = 0; attempt < 32 && rc < 0 && !sinkGone(); ++attempt) {
        if (attempt) IODelay(500);
        rc = auxNative(false, address, copy, count, &status);
    }
    if (rc < 0) printf("axrpuck dp aux: write %#x rc %d intr %#x reply %#x\n", address, rc, status, gAuxReply);
    return rc;
}
int dpcdRead(uint32_t address, uint8_t *bytes, unsigned count) {
    uint32_t status = 0;
    int rc = -1;
    for (unsigned attempt = 0; attempt < 32 && rc < 0 && !sinkGone(); ++attempt) {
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
    // AUX_SWITCH: the boot firmware leaves 0x03 (AUX off: the DPCD read timed out). 0 normal, 1 swapped for a turned plug
    // (AUX_NORMAL_VAL, AUX_FLIP_VAL in nb7vpq904m.c); Android has 0 on CC1. With 0 on CC2 the glasses never answered (v273, v274).
    rc |= i2cWrite(0x09, gOrientation ? 0x01 : 0x00);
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
// with the picture's M/N (N and D registers hold ~(N-M) and ~N). A 540 MHz link clock needs SVS_L1 (dispcc0-niobe.c).
bool linkClocks() {
    if (gRate == 0x14 && axrpuck_rpmh_vote("dcx.lvl", 1, 192, 0)) {printf("axrpuck dp: no SVS_L1 vote for HBR2\n"); return false;}
    bool ok = rcgSet(gDisp, kDispLinkRcg, 0x101, "dptx0 link");
    ok &= branchEnable(gDisp, kDispLink, "dptx0 link");
    ok &= branchEnable(gDisp, kDispLinkIntf, "dptx0 link_intf");
    wr(gDisp, kDispPixel0Rcg + 0x8, gPicture->pixelM);
    wr(gDisp, kDispPixel0Rcg + 0xc, ~(gPicture->pixelN - gPicture->pixelM) & 0xffff);
    wr(gDisp, kDispPixel0Rcg + 0x10, ~gPicture->pixelN & 0xffff);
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

// CONFIGURATION_CTRL, for the training and for the picture; bits 11-12: 4:2:2.
void linkConfig() {
    wr(gCtrl, kLink + 0x08, 0x1u | 0x2u | 0x4u | ((gLanes - 1) << 4) | (gEnhanced ? 0x40u : 0) | (1u << 8) | (2u << 13) |
       (gPicture->yuv422 ? 2u << 11 : 0));
}
// dp_ctrl_configure_source_link_params.
void sourceLink() {
    wr(gCtrl, kLink + 0x38, 0xe4);
    uint32_t main = rd(gCtrl, kLink + 0x00) & ~3u;
    wr(gCtrl, kLink + 0x00, main);
    wr(gCtrl, kLink + 0x00, main | 2u);
    wr(gCtrl, kLink + 0x00, main);
    wr(gCtrl, kLink + 0x00, main | 1u | 0x02000000u);  // ENABLE | FB_BOUNDARY_SEL
    linkConfig();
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
    const uint8_t awake = 1;
    dpcdWrite(0x600, &awake, 1);  // SET_POWER: D0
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

// The VSC packet that tells the sink about 4:2:2 (dp_catalog_panel_config_sdp, _setup_vsc_sdp; the values are Android's live ones with
// the glasses): header 00 07 05 13 with its parity bytes, then byte 16 = 4:2:2 and BT.709, 17 = CTA range and 8 bits, 18 = graphics.
void colourPacket() {
    const bool on = gPicture->yuv422;
    const uint32_t cfg = rd(gCtrl, kLink + 0x228), cfg2 = rd(gCtrl, kLink + 0x22c);
    wr(gCtrl, kLink + 0x228, on ? cfg | 1u << 17 : cfg & ~(1u << 17));    // GENERIC0 enable; the sound driver owns other bits
    wr(gCtrl, kLink + 0x22c, on ? cfg2 | 1u << 16 : cfg2 & ~(1u << 16));  // its size is valid
    if (on) {
        static constexpr uint32_t kPacket[9] = {0x16070000, 0x8a13d805, 0, 0, 0, 0, 0x00018121, 0, 0};
        for (unsigned i = 0; i < 9; ++i) wr(gCtrl, kLink + 0x300 + 4 * i, kPacket[i]);
    }
    wr(gCtrl, kLink + 0x24c, 1);  // take it over
    wr(gCtrl, kLink + 0x24c, 0);
}

// The picture on the link: its timing (dp_catalog_panel_timing_cfg), then the test pattern (_tpg_cfg) or the DPU as the source.
bool video(bool tpg = true) {
    AxrpuckDpStream s;
    if (gLanes != 2 || !axrpuck_dp_stream(gPicture, (uint8_t)gRate, &s)) {
        printf("axrpuck dp: no stream values for %s at rate %#x x%u\n", gPicture->name, gRate, gLanes);
        return false;
    }
    const AxrpuckDpTiming t = axrpuck_dp_timing(gPicture, gPicture->yuv422 ? 2 : 1, 0);
    wr(gCtrl, kLink + 0x1c, s.total);   // TOTAL_HOR_VER
    wr(gCtrl, kLink + 0x20, s.start);   // START_HOR_VER_FROM_SYNC
    wr(gCtrl, kLink + 0x24, s.sync);    // HSYNC_VSYNC_WIDTH_POLARITY (bits 15 and 31: active low)
    wr(gCtrl, kLink + 0x28, s.active);  // ACTIVE_HOR_VER
    wr(gCtrl, kP0 + 0x14, (rd(gCtrl, kP0 + 0x14) & ~0x10u) | (gPicture->yuv422 ? 0x10u : 0));  // the wide bus
    wr(gCtrl, kLink + 0x2c, s.misc);      // MISC0 and MISC1
    colourPacket();
    wr(gCtrl, kLink + 0x18, 0x8000);      // NVID
    wr(gCtrl, kLink + 0x10, s.mvid);      // MVID = pixel clock * 0x8000 / link clock
    wr(gCtrl, kLink + 0x30, s.boundary);  // the transfer unit
    wr(gCtrl, kLink + 0x4c, s.tu);
    wr(gCtrl, kLink + 0x34, s.boundary2);
    if (!tpg) {
        // Pixels come from the DPU's INTF_0: controller BIST and its own timing engine off, stream enable (bit 8) kept.
        wr(gCtrl, kP0 + 0x00, 0);
        wr(gCtrl, kP0 + 0x10, 0x100);
    }
    // Test pattern generator.
    if (tpg) {
    wr(gCtrl, kP0 + 0x18, t.hsyncCtl);
    wr(gCtrl, kP0 + 0x1c, t.vsyncPeriod);
    wr(gCtrl, kP0 + 0x24, t.vsyncWidth);
    wr(gCtrl, kP0 + 0x20, 0);
    wr(gCtrl, kP0 + 0x28, 0);
    wr(gCtrl, kP0 + 0x4c, t.hctl);
    wr(gCtrl, kP0 + 0x50, 0);
    wr(gCtrl, kP0 + 0x2c, t.vStart);
    wr(gCtrl, kP0 + 0x34, t.vEnd);
    for (uint32_t off : kTpgZero) wr(gCtrl, kP0 + off, 0);
    wr(gCtrl, kP0 + 0x58, 0);
    wr(gCtrl, kP0 + 0x60, 0x100);
    wr(gCtrl, kP0 + 0x64, 0x5);
    wr(gCtrl, kP0 + 0x00, 0x1);
    setBits(gCtrl, kP0 + 0x10, 1);
    }
    // dp_catalog_panel_config_ctrl (stream 0): CONFIGURATION_CTRL, then P0+0x88 = MAINLINK_CTRL bit 8 and P0+0x10 bit 8 (the
    // stream's enable next to TIMING_ENGINE_EN; traced from the vendor binary).
    linkConfig();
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
// DPU INTF_0 (DP, MDP+0x35000 [niobe DT sde-intf-off]) timing with the upstream DP adjustment
// (dpu_hw_intf_setup_timing_engine); with no layer mixer behind it the interface sends its underflow colour.
void intfPath() {
    if (!gIntf.va && !mapWindow(gIntf, 0xae35000, 0x1000)) {printf("axrpuck dp: intf map failed\n"); return;}
    wr(gCtrl, kLink + 0x04, 0);
    wr(gCtrl, kP0 + 0x00, 0);
    wr(gCtrl, kP0 + 0x10, 0x100);
    IOSleep(5);
    printf("axrpuck dp intf0 before: te %#x cfg %#x status %#x frames %#x\n", rd(gIntf, 0x0), rd(gIntf, 0x4), rd(gIntf, 0x26c),
           rd(gIntf, 0xac));
    const AxrpuckDpTiming t = axrpuck_dp_timing(gPicture, 1, gPicture->foldPorches);
    wr(gIntf, 0x08, t.hsyncCtl);
    wr(gIntf, 0x0c, t.vsyncPeriod);
    wr(gIntf, 0x14, t.vsyncWidth);
    wr(gIntf, 0x3c, t.hctl);
    wr(gIntf, 0x1c, t.vStart);
    wr(gIntf, 0x24, t.vEnd);
    wr(gIntf, 0x40, t.hctl);
    wr(gIntf, 0x2c, t.vStart);
    wr(gIntf, 0x34, t.activeVEnd);
    wr(gIntf, 0x44, 0);
    wr(gIntf, 0x48, 0xff);
    wr(gIntf, 0x4c, 0);
    wr(gIntf, 0x50, 0);
    wr(gIntf, 0xa8, 0x3);
    wr(gIntf, 0x04, rd(gIntf, 0x04) | (3u << 29));
    wr(gIntf, 0x90, 0x213f);
    wr(gIntf, 0x60, 0x10);
    wr(gIntf, 0x64, t.hctl);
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
constexpr uint32_t kMdpDmaStep = 0x2000, kMdpLmStep = 0x1000, kMdpMerge0 = 0x4f000, kMdpPp0 = 0x6a000;
// The framebuffer: 1920x1080 from the boot loader, or 3840x1200 with an eye in each half once axrpuck_dp_choose_screen has seen the
// glasses. The boot loader's memory map reserves 157 MiB here (Display_Reserved, Splash_Reserved), so XNU never uses what follows.
constexpr uint32_t kGopPa = 0xb8000000, kGopBlocks = 10, kEyeWidth = 1920;
uint32_t gScreenWidth = kEyeWidth, gScreenHeight = 1080;
uint32_t gPicked;  // 1 once an EDID has picked the picture
// The pose rows, two buffers of two lines each, at the end of the 20 MiB that the display can read.
constexpr uint32_t kPosePa = kGopPa + (kGopBlocks << 21) - 0x10000, kPoseStride = AXRPUCK_POSE_PIXELS * 4, kPoseStep = 0x4000;
// Pictures for the glasses go into four more buffers of the same size behind the first (axrpuck_flip_*).
constexpr uint32_t kPictureStep = kGopBlocks << 21;
static_assert(kGopPa + AXRPUCK_PICTURES * (uint64_t)kPictureStep <= 0xc1500000 && ((kGopPa >> 21) & 511) + AXRPUCK_PICTURES * kGopBlocks <= 512);
static_assert(2 * kEyeWidth * 1200 * 4 <= kPosePa - kGopPa && 2 * kPoseStep <= 0x10000 && kPoseStep >= 2 * kPoseStride);

// dispcc PLL1 (Lucid OLE, 600 MHz: clk_lucid_ole_pll_configure + alpha_pll_lucid_evo_enable with the niobe config) and the
// MDP clock at PLL1/3 = 200 MHz (map_6 src 4; LOW_SVS on disp_cx and mx, inside the dcx SVS vote). Two mixers put out two pixels a
// clock, and at 90 Hz a line of 3840 lasts 8.95 us: that takes 215 MHz, so PLL1/2 = 300 MHz there (SVS allows 342 MHz).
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
    bool ok = rcgSet(gDisp, 0x80d8, gPicture->khz > 400000 ? 0x403 : 0x405, "mdp pll1");
    ok &= branchEnable(gDisp, 0x800c, "mdp");
    printf("axrpuck dp: disp pll1 mode %#x; mdp clock %s\n", rd(gDisp, pll), ok ? "on" : "FAILED");
    return ok;
}

void intfTiming() {
    const uint32_t i = kMdpIntf0;
    const bool wide = gPicture->yuv422;
    const AxrpuckDpTiming t = axrpuck_dp_timing(gPicture, wide ? 2 : 1, gPicture->foldPorches);
    wr(gMdp, i + 0x08, t.hsyncCtl);
    wr(gMdp, i + 0x0c, t.vsyncPeriod);
    wr(gMdp, i + 0x14, t.vsyncWidth);
    wr(gMdp, i + 0x3c, t.hctl);
    wr(gMdp, i + 0x1c, t.vStart);
    wr(gMdp, i + 0x24, t.vEnd);
    wr(gMdp, i + 0x40, t.hctl);
    wr(gMdp, i + 0x2c, t.vStart);
    wr(gMdp, i + 0x34, t.activeVEnd);
    wr(gMdp, i + 0x44, 0);
    wr(gMdp, i + 0x48, 0xff);      // underflow colour
    wr(gMdp, i + 0x4c, 0);
    wr(gMdp, i + 0x50, gPicture->syncLow ? 3 : 0);  // the syncs' polarity
    wr(gMdp, i + 0xa8, 0x3);
    wr(gMdp, i + 0x04, wide ? 0x00800000 : rd(gMdp, i + 0x04) | (3u << 29));  // wide: Android's live values, also below
    wr(gMdp, i + 0x90, wide ? 0x2100 : 0x213f);  // the panel's format: YCbCr or 8-bit RGB
    wr(gMdp, i + 0x60, wide ? 0x11 : 0x10);      // bit 0: two pixels per clock
    wr(gMdp, i + 0x64, t.hctl);
    wr(gMdp, i + 0x68, 0);
    wr(gMdp, i + 0x25c, (rd(gMdp, i + 0x25c) & ~0xfu) | 0x0);  // INTF_MUX: PINGPONG_0 (Android: 0x000f0004 for PP4)
}

// RGB to YCbCr 4:2:2 between the mixers and INTF_0 (sde_hw_cdm_setup_csc_10bit, _setup_cdwn, _bind_pingpong_blk and _enable; the values
// are Android's live ones with the glasses): BT.709 over the full range, chroma halved across with the sample on the left pixel.
constexpr uint32_t kMdpCdm = 0x7a200;
void chromaDown() {
    const bool on = gPicture->yuv422;
    if (on) {
        static constexpr uint32_t kMatrix[5] = {0x016e006d, 0x1fc50025, 0x01001f3b, 0x1f170100, 0x1fe9};
        for (unsigned n = 0; n < 5; ++n) wr(gMdp, kMdpCdm + 0x04 + 4 * n, kMatrix[n]);
        for (unsigned n = 0; n < 6; ++n) wr(gMdp, kMdpCdm + 0x18 + 4 * n, 0x3ff);   // clamps before and after: none
        for (unsigned n = 0; n < 6; ++n) wr(gMdp, kMdpCdm + 0x30 + 4 * n, n < 4 ? 0 : 0x200);  // bias before and after: Cb and Cr
        wr(gMdp, kMdpCdm + 0x110, 0x16);        // the filter across
        wr(gMdp, kMdpCdm + 0x114, 0x1cc);
        wr(gMdp, kMdpCdm + 0x118, 0x0100009e);
        wr(gMdp, kMdpCdm + 0x130, gPicture->height << 16 | gPicture->width);
        wr(gMdp, kMdpCdm + 0x100, 0x93);
        wr(gMdp, kMdpCdm + 0x104, 0x03ff0000);
        wr(gMdp, kMdpCdm + 0x224, 0);           // from PINGPONG_0
        wr(gMdp, kMdpCdm + 0x00, 5);            // the matrix: on, to YCbCr
        wr(gMdp, kMdpCdm + 0x200, 3);           // out to the interface as 4:2:2
        printf("axrpuck dp: 4:2:2 on (csc %#x %#x cdwn %#x pack %#x %#x mux %#x)\n", rd(gMdp, kMdpCdm), rd(gMdp, kMdpCdm + 0x48),
               rd(gMdp, kMdpCdm + 0x100), rd(gMdp, kMdpCdm + 0x200), rd(gMdp, kMdpCdm + 0x210), rd(gMdp, kMdpCdm + 0x224));
    } else if (rd(gMdp, kMdpCtl0 + 0xf8)) wr(gMdp, kMdpCdm + 0x224, 0xf);  // left on by a faster picture before this one
    wr(gMdp, kMdpCtl0 + 0xf8, on);              // CTL_CDM_ACTIVE
}

// CTL0 flush (upstream dpu_hw_ctl_trigger_flush_v1): INTF_0 and its DP peripheral, the picture's mixers and merge block, the CTL
// itself, and the DMA pipes in the mask (bit n: DMAn).
constexpr uint32_t kFlushDma[4] = {1u << 11, 1u << 12, 1u << 24, 1u << 25};
void ctlFlush(uint32_t pipes) {
    uint32_t bits = (1u << 31) | (1u << 30) | (1u << 17) | (1u << 6);
    wr(gMdp, kMdpCtl0 + 0x110, 1);   // CTL_INTF_FLUSH: INTF_0
    wr(gMdp, kMdpCtl0 + 0x128, 1);   // CTL_PERIPH_FLUSH: INTF_0 (DP)
    if (gPicture->eyes == 2) {
        wr(gMdp, kMdpCtl0 + 0x100, 1);  // CTL_MERGE_3D_FLUSH: MERGE_3D_0
        bits |= (1u << 7) | (1u << 23);  // LM1, MERGE_3D
    }
    if (gPicture->yuv422) {
        wr(gMdp, kMdpCtl0 + 0x114, 1);  // CTL_CDM_FLUSH: CDM_0
        bits |= 1u << 26;
    }
    for (unsigned n = 0; n < 4; ++n) if (pipes >> n & 1) bits |= kFlushDma[n];
    wr(gMdp, kMdpCtl0 + 0x18, bits);
}

void dpuStatus(const char *when) {
    printf("axrpuck dp dpu %s: intf te %#x status %#x frames %#x line %#x; ctl flush %#x; lm out %#x fg0 %#x; dma0 fmt %#x addr %#x\n",
           when, rd(gMdp, kMdpIntf0), rd(gMdp, kMdpIntf0 + 0x26c), rd(gMdp, kMdpIntf0 + 0xac), rd(gMdp, kMdpIntf0 + 0xb0),
           rd(gMdp, kMdpCtl0 + 0x18), rd(gMdp, kMdpLm0 + 0x04), rd(gMdp, kMdpLm0 + 0x44), rd(gMdp, kMdpDma0 + 0x30),
           rd(gMdp, kMdpDma0 + 0x14));
    printf("axrpuck dp dpu %s: intf underflow colour %#x intr en %#x status %#x raw %#x\n", when, rd(gMdp, kMdpIntf0 + 0x48),
           rd(gMdp, kMdpIntf0 + 0x1c0), rd(gMdp, kMdpIntf0 + 0x1c4), rd(gMdp, kMdpIntf0 + 0x1c8));
    if (gPicture->eyes == 2)
        printf("axrpuck dp dpu %s: lm1 op %#x out %#x fg0 %#x; merge %#x/%#x; ctl merge %#x layers %#x pipes %#x; pp0 %#x %#x pp1 %#x %#x\n",
               when, rd(gMdp, kMdpLm0 + kMdpLmStep), rd(gMdp, kMdpLm0 + kMdpLmStep + 0x04), rd(gMdp, kMdpLm0 + kMdpLmStep + 0x44),
               rd(gMdp, kMdpMerge0), rd(gMdp, kMdpMerge0 + 4), rd(gMdp, kMdpCtl0 + 0xe4), rd(gMdp, kMdpCtl0 + 0x130),
               rd(gMdp, kMdpCtl0 + 0x12c), rd(gMdp, kMdpPp0 + 4), rd(gMdp, kMdpPp0 + 0x1c), rd(gMdp, kMdpPp0 + 0x1004),
               rd(gMdp, kMdpPp0 + 0x101c));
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

// Private S1 domain for MDSS0's unsecure stream (SID 0x1c00, mask 0x2; AxrpuckSmmu.cpp). The tables map only the GOP framebuffer:
// IOVA 0xb8000000 = PA, the picture buffers as 2 MiB read-only non-cacheable blocks. Run-time tables: a static 8 KiB array grows __DATA into a
// retained prelink segment.
IOBufferMemoryDescriptor *gDispTableMemory;
AxrpuckSmmuDomain gDispDomain;

bool dispDomainInstall() {
    if (gDispDomain.live) return true;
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
    for (unsigned b = 0; b < AXRPUCK_PICTURES * kGopBlocks; ++b) t[512 + ((kGopPa >> 21) & 511) + b] = (uint64_t)(kGopPa + (b << 21)) | 0x0060000000000ec5ull;
    for (uintptr_t a = (uintptr_t)gDispTables; a < (uintptr_t)gDispTables + 8192; a += 64)
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
    return axrpuck_smmu_attach("display", 0x1c00, 0x2, l1, 32, false, &gDispDomain);
}
void dispDomainFaults(const char *when) {
    if (!gDispDomain.live) return;
    const AxrpuckSmmuFault f = axrpuck_smmu_fault(&gDispDomain);
    printf("axrpuck dp smmu %s: fsr %#x far %#llx fsynr0 %#x\n", when, f.fsr, f.address, f.fsynr);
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

// DMA pipe n shows a linear XRGB8888 image at x, y of layer mixer lm, opaque, as its blend stage `stage`.
void pipeFetch(unsigned n, uint32_t address, uint32_t w, uint32_t h, uint32_t stride, unsigned lm, unsigned stage, uint32_t x, uint32_t y) {
    const uint32_t d = kMdpDma0 + n * kMdpDmaStep, blend = kMdpLm0 + lm * kMdpLmStep + 0x40 + stage * 0x30, size = (h << 16) | w;
    // The boot loader's splash used DMA0: clear what shapes the fetch (exclusion rect, UBWC, decimation, CDP, multirect).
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
    wr(gMdp, d + 0x10, (y << 16) | x);  // OUT_XY
    wr(gMdp, d + 0x14, address);      // SRC0_ADDR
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
    // QoS as Android programs every DMA pipe (tmp/dp-recipe/android-live/sde-qos.txt).
    wr(gMdp, d + 0x60, 0x55aaff);
    wr(gMdp, d + 0x64, 0xf000);
    wr(gMdp, d + 0x74, 0x44556677);
    wr(gMdp, d + 0x78, 0x00112233);
    wr(gMdp, d + 0x6c, 1);
    // The blend stage (v12 mixer).
    wr(gMdp, blend + 0x0, 0x100);        // BLEND_OP: FG const, BG const
    wr(gMdp, blend + 0x8, 0x03ff0000);   // CONST_ALPHA_V12: fg 0x3ff, bg 0
    wr(gMdp, blend + 0x4, 0xc000 | n);   // FG_SRC_SEL: rec0 = DMAn (type 0), rec1 none
    setBits(gMdp, kMdpCtl0 + 0x12c, 1u << n);  // CTL_PIPE_ACTIVE
    setBits(gMdp, kMdpCtl0 + 0xfc, 1u << n);   // CTL_FETCH_PIPE_ACTIVE
}

// ---- the pose header (glasses) ----
// Two buffers: the one not on screen gets the next header, then DMA2's address moves to it with a flush, which takes effect at the
// next frame. The glasses' clock is not known yet, so the time is this side's uptime.
Window gPoseRows, gStampRow;
uint32_t gPoseRun;  // 1 while the pose pipe is on screen
// The pictures (axrpuck_flip_*). A picture and the header of its pose go on screen with one flush: the glasses move every picture by
// the difference between that pose and the head's, so a new picture under the old header jumps for a frame.
volatile uint8_t *gPictures;  // buffers 1 to 4
uint32_t gFlip = AXRPUCK_FLIP_START, gFlips, gFlipsDropped;
extern "C" void qcom_usb_debug_move_framebuffer(const volatile uint8_t *pixels) __attribute__((weak_import));
// The GPU driver's write-combining walk before each submission (NativeAdrenoSubmit.cpp, NativeAdrenoCpu.cpp).
extern "C" volatile uint32_t native_adreno_wc_check[3] __attribute__((weak_import));
extern "C" volatile uint32_t native_adreno_wc_reassert[3] __attribute__((weak_import));
extern "C" volatile uint64_t native_adreno_reassert_ticks __attribute__((weak_import));
// Compositor surfaces the display reads itself (axrpuck_dp_show_surface): pictures AXRPUCK_PICTURES and up. Each has 20 MiB of the
// display domain's addresses below the framebuffer, with page tables of its own; it is mapped once and stays until reset, because a
// surface comes back every few frames and an address that never changes needs no TLB maintenance.
constexpr unsigned kSurfaces = 8;
constexpr uint32_t kSurfaceIova = 0x80000000;
static_assert(kSurfaceIova + kSurfaces * (uint64_t)kPictureStep <= kGopPa && kSurfaceIova >> 30 == kGopPa >> 30);
struct Surface {IOMemoryDescriptor *memory; IOMemoryMap *map; IOBufferMemoryDescriptor *tables; uint64_t first; const volatile uint8_t *va;};
Surface *gSurfaces;           // kSurfaces of them
unsigned gSurfaceCount;
void *gShowing;               // the display driver waits for its picture gShowingId to be on screen
unsigned gShowingId;
void *gShown;                 // it is: shownThread tells the driver
uint32_t gShownCount;
const volatile uint8_t *pictureAt(unsigned n) {
    return n >= AXRPUCK_PICTURES ? gSurfaces[n - AXRPUCK_PICTURES].va : gPictures + (n - 1) * (size_t)kPictureStep;
}
uint32_t pictureIova(unsigned n) {
    return n >= AXRPUCK_PICTURES ? kSurfaceIova + (n - AXRPUCK_PICTURES) * kPictureStep : kGopPa + n * kPictureStep;
}
// The driver's work loop may be held for long, so the pose thread leaves the call to this one.
extern "C" void native_legacy_gpu_complete(void *display, int status);
void shownThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "dp-shown");
    for (;;) {
        assert_wait(&gShown, THREAD_UNINT);
        if (void *display = __atomic_exchange_n(&gShown, nullptr, __ATOMIC_ACQ_REL)) {
            clear_wait(current_thread(), THREAD_AWAKENED);
            thread_block(THREAD_CONTINUE_NULL);
            native_legacy_gpu_complete(display, 0);
        } else thread_block(THREAD_CONTINUE_NULL);
    }
}
void surfaceShown() {
    if (void *display = __atomic_exchange_n(&gShowing, nullptr, __ATOMIC_ACQ_REL)) {
        ++gShownCount;
        __atomic_store_n(&gShown, display, __ATOMIC_RELEASE);
        thread_wakeup((event_t)&gShown);
    }
}
bool gPoseThread, gPoseAlways;  // gPoseAlways (dp-pose=2): headers even while the glasses' clock does not follow ours
// The flush comes this long after the start of a refresh (dp-late, ms): late, so that a picture finished in this refresh is on screen
// in the next one and the header has a fresh pose, but before the next refresh starts: 1.7 ms unless told otherwise (dp-late, dp-cut in us).
uint32_t gPoseLateNs;
uint32_t gFov[8];       // the glasses' field of view for the header (axrpuck_pose_forward); all 0: not told, the built-in one
void poseWrite(unsigned buffer, bool valid, unsigned picture) {
    volatile uint32_t *row = reinterpret_cast<volatile uint32_t *>(gPoseRows.va + buffer * kPoseStep);
    AxrpuckPose pose;
    uint64_t ns;
    static const AxrpuckCalibration builtIn = AXRPUCK_CALIBRATION_DEFAULT;
    uint32_t fov[8];
    const bool told = __atomic_load_n(&gFov[7], __ATOMIC_ACQUIRE);
    for (unsigned i = 0; told && i < 8; ++i) fov[i] = __atomic_load_n(&gFov[i], __ATOMIC_RELAXED);
    if (!told) __builtin_memcpy(fov, builtIn.fov, sizeof fov);
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    axrpuck_pose_forward(&pose, ns, ns + axrpuck_dp_period(gPicture) * 3ull / 2 - gPoseLateNs, fov);  // on the panel half a refresh after the next one starts
    // The picture moves with the head so far: drawn for the pose the head has now. The glasses filter over the time stamps, which must
    // never stand still.
    double q[4], place[3], speed[3];
    uint64_t at;
    static uint64_t last;
    if (axrpuck_glasses_head(q, &at, place, speed) && int64_t(ns - at) < 100000000) {  // a sample may have come since ns was read
        if (at <= last) at = last + 1000000;
        axrpuck_pose_turn(&pose, q, at);
        const bool placed = axrpuck_place_way() == 1;       // the glasses correct turns only (LSR_3DOF_REPROJECTION): no place, as Monado's pictures
        if (placed) axrpuck_pose_move(&pose, place, speed);
        // A stereo picture says itself which pose it was drawn for (xr/AxrpuckXr.c), in the pixels this header covers. The last one
        // stays good while a new picture is being copied over it.
        static uint32_t drawn[4];
        static float drawnAt[3];
        static uint64_t drawnNs;
        static bool stamped;
        if (gStampRow.va) {
            const volatile uint32_t *const first = reinterpret_cast<const volatile uint32_t *>(picture ? pictureAt(picture) : gStampRow.va);
            uint32_t pixels[AXRPUCK_STAMP_PIXELS];
            for (unsigned x = 0; x < AXRPUCK_STAMP_PIXELS; ++x) pixels[x] = first[x];
            uint64_t when = 0;
            if (axrpuck_stamp_read(pixels, drawn, &when)) stamped = true;
            else when = drawnNs;
            if (when != drawnNs) drawnNs = when && axrpuck_glasses_place_at(when, drawnAt) ? when : 0;
            if (stamped) {
                memcpy(pose.render, drawn, sizeof drawn);
                if (drawnNs && placed) memcpy(pose.renderAt, drawnAt, sizeof drawnAt);   // not known: as if drawn where the head is now
                if (when) axrpuck_glasses_lag(uint32_t(pose.illuminationUs - uint32_t(when / 1000)) * 1000ull);
                if (axrpuck_place_test() == 1) {    // 3 cm to the head's right and left in 2 s: does the picture move with a head that is still?
                    const double phase = double(ns / 1000000 % 2000) / 2000, wave = phase < 0.5 ? 4 * phase - 1 : 3 - 4 * phase;
                    const double side[3] = {0.03 * wave, 0, 0};
                    double way[3];
                    axrpuck_quat_rotate(q, side, way);
                    for (unsigned i = 0; i < 3; ++i) {
                        float moved;
                        memcpy(&moved, &pose.baseAt[i], sizeof moved);
                        moved += float(way[i]);
                        memcpy(&pose.renderAt[i], &moved, sizeof moved);
                    }
                }
            }
        }
    }
    last = pose.timeNs;
    axrpuck_pose_seal(&pose);
    for (unsigned x = 0; x < AXRPUCK_POSE_PIXELS; ++x) row[x] = valid ? axrpuck_pose_pixel(&pose, x) : 0xff000000u;
    for (unsigned x = 0; x < AXRPUCK_POSE_PIXELS; ++x) row[AXRPUCK_POSE_PIXELS + x] = 0xff000000u;
    __asm__ volatile("dsb sy" ::: "memory");
}
// When the refresh now on the panel started (mach_absolute_time), from the interface's line counter; 0: not known.
uint64_t gRefresh;
uint64_t refreshStart() {
    const uint32_t width = gPicture->width + gPicture->hfp + gPicture->hsw + gPicture->hbp;
    const uint32_t height = gPicture->height + gPicture->vfp + gPicture->vsw + gPicture->vbp;
    for (unsigned i = 0; i < 4; ++i) {
        const uint64_t before = mach_absolute_time();
        const uint32_t line = rd(gMdp, kMdpIntf0 + 0xb0);
        uint64_t took, since;
        absolutetime_to_nanoseconds(mach_absolute_time() - before, &took);
        if (took > 10000 || line >= height) continue;
        nanoseconds_to_absolutetime((uint64_t)line * width * 1000000 / gPicture->khz, &since);
        return before - since;
    }
    return 0;
}
// How far into a refresh the compositor hands a picture in (0) and the GPU is done with it (1), since the last report.
struct {uint32_t count; uint64_t us;} gInto[2];
extern "C" void axrpuck_dp_into(unsigned what) {
    const uint64_t start = __atomic_load_n(&gRefresh, __ATOMIC_ACQUIRE), now = mach_absolute_time();
    uint64_t ns;
    if (!start || now < start || what > 1) return;
    absolutetime_to_nanoseconds(now - start, &ns);
    __atomic_fetch_add(&gInto[what].us, ns / 1000, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gInto[what].count, 1, __ATOMIC_RELAXED);
}
uint32_t gCutUs, gLeast = ~0u;      // dp-cut: the flush comes so long after a refresh starts; the least time left before the next one
// The compositor's deadline comes so long before a refresh. wakeboardd starts a picture 5 ms before it (hmd.compositor.overhead) and
// needs 3 to 4: handed in after the flush above, a picture is a refresh late and the next one is not started at all. Measured at 90 Hz:
// the menu has every refresh from 3.5 ms on, 45 a second below 1; Joshua Tree about 75 from 3 on. At 72 Hz (2026-12-25) the menu over a
// window: 91 % of the refreshes with 5 ms, 98 % with 6, all of them from 7 on, and the time from pose to light stays the same. 0 stands
// for 7.5 ms at refreshes of 13 ms and more, 5 ms at shorter ones. wb-early=<us>; wb-sweep=1 tries 5 to
// 13 ms, 10 seconds each at 72 Hz, and tells what they give.
// It does not help where backboardd's own passes are long: a film in full screen with Joshua Tree around it gets 57 of 72 with 8 to 12 ms alike
// (2026-12-28), because the GPU cannot leave a job for the compositor's.
uint32_t gEarlyUs = 0;
void earlySweep() {
    static uint32_t on, refreshes, flips, step;
    static bool read;
    if (!read) {
        PE_parse_boot_argn("wb-early", &gEarlyUs, sizeof gEarlyUs);
        PE_parse_boot_argn("wb-sweep", &on, sizeof on);
        if (on) gEarlyUs = 5000;
        else if (!gEarlyUs) gEarlyUs = axrpuck_dp_period(gPicture) >= 13000000 ? 7500 : 5000;
        read = true;
    }
    if (!on) return;
    if (++refreshes == 120) {
        flips = gFlips; gLeast = ~0u;
        for (auto &i : gInto) i.count = 0, i.us = 0;
    }
    if (refreshes < 720) return;
    printf("axrpuck dp: deadline %u us early: %u pictures in 600 refreshes, %u us from pose to light; handed in at %llu us, least left %u us\n",
           gEarlyUs, gFlips - flips, axrpuck_glasses_lag_us(), gInto[0].us / (gInto[0].count ? gInto[0].count : 1), gLeast);
    refreshes = 0;
    step = (step + 1) % 9;
    __atomic_store_n(&gEarlyUs, 5000 + step * 1000, __ATOMIC_RELEASE);
}
void poseThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "dp-pose");
    uint32_t written = 0, busy = 0, asked = 0, missed = 0;
    const bool told = PE_parse_boot_argn("dp-late", &asked, sizeof asked);
    PE_parse_boot_argn("dp-cut", &gCutUs, sizeof gCutUs);       // us, finer than dp-late
    uint64_t lastStart = 0;
    auto rest = [](uint64_t from, uint32_t ns) {
        uint64_t length;
        nanoseconds_to_absolutetime(ns, &length);
        if (mach_absolute_time() >= from + length) return;
        assert_wait_deadline(&gPoseLateNs, THREAD_UNINT, from + length);
        thread_block(THREAD_CONTINUE_NULL);
    };
    for (unsigned next = 1;; next ^= 1) {
        // The previous flush must have been taken: until then the buffer about to be written may still be on screen.
        if (!__atomic_load_n(&gPoseRun, __ATOMIC_ACQUIRE)) {surfaceShown(); IOSleep(20); continue;}
        unsigned waited = 0;
        uint64_t start = 0;
        while ((rd(gMdp, kMdpCtl0 + 0x18) & kFlushDma[2]) && waited < 500) {rest(mach_absolute_time(), 100000); ++waited;}
        if (waited == 500) {++busy; IOSleep(100);}
        else {
            lastStart = 0;
            // Seen within a tenth of a millisecond of the start of the refresh, unless this thread came late. The flush can be taken a
            // few lines before the counter starts over: that is the refresh about to start.
            start = refreshStart();
            const uint64_t seen = mach_absolute_time();
            uint64_t age = 0;
            if (start && seen > start) absolutetime_to_nanoseconds(seen - start, &age);
            if (age + 300000 > axrpuck_dp_period(gPicture)) {
                uint64_t whole;
                nanoseconds_to_absolutetime(axrpuck_dp_period(gPicture), &whole);
                start += whole;
                age = 0;
            }
            __atomic_store_n(&gRefresh, start, __ATOMIC_RELEASE);
            if (age > 1000000) ++missed;
            earlySweep();
            // The picture that flush brought is on screen, and the compositor gets the one before it back.
            uint32_t at = __atomic_load_n(&gFlip, __ATOMIC_ACQUIRE), now;
            while (!__atomic_compare_exchange_n(&gFlip, &at, axrpuck_flip_taken(at), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {}
            if (axrpuck_flip_next(at) != AXRPUCK_NO_PICTURE && axrpuck_flip_next(at) == __atomic_load_n(&gShowingId, __ATOMIC_ACQUIRE)) surfaceShown();
            const uint32_t period = axrpuck_dp_period(gPicture);
            uint32_t late = told ? asked * 1000000 : gCutUs ? gCutUs * 1000 : period - 1700000;
            if (late > period - 800000) late = period - 800000;
            __atomic_store_n(&gPoseLateNs, late, __ATOMIC_RELEASE);
            rest(start ? start : mach_absolute_time(), late);
            at = __atomic_load_n(&gFlip, __ATOMIC_ACQUIRE);
            do now = axrpuck_flip_send(at); while (!__atomic_compare_exchange_n(&gFlip, &at, now, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE));
            const unsigned coming = axrpuck_flip_next(now);
            const bool flip = coming != AXRPUCK_NO_PICTURE;
            poseWrite(next, gPoseAlways || __atomic_load_n(&axrpuck_glasses_synced, __ATOMIC_ACQUIRE), flip ? coming : axrpuck_flip_shown(now));
            uint32_t bits = kFlushDma[2];
            wr(gMdp, kMdpDma0 + 2 * kMdpDmaStep + 0x14, kPosePa + next * kPoseStep);
            if (flip) {
                for (unsigned eye = 0; eye < 2; ++eye)
                    wr(gMdp, kMdpDma0 + eye * kMdpDmaStep + 0x14, pictureIova(coming) + eye * kEyeWidth * 4);
                bits |= kFlushDma[0] | kFlushDma[1];
                if (&qcom_usb_debug_move_framebuffer) qcom_usb_debug_move_framebuffer(pictureAt(coming));
                ++gFlips;
            }
            wr(gMdp, kMdpCtl0 + 0x18, bits);
            ++written;
            uint64_t took = 0;
            if (start && mach_absolute_time() > start) absolutetime_to_nanoseconds(mach_absolute_time() - start, &took);
            const uint32_t left = took < period ? uint32_t(period - took) / 1000 : 0;
            if (start && left < gLeast) gLeast = left;
            lastStart = start;
        }
        // New pictures in each 72 refreshes: at 72 Hz a second each, 72 at the full rate and 36 at half.
        static uint8_t each[50];
        static uint32_t before;
        if (written && written % 72 == 0) {
            each[(written / 72 - 1) % 50] = uint8_t(gFlips - before);
            before = gFlips;
            if (written % 3600 == 0) {
                char line[50 * 4 + 1];
                for (unsigned i = 0, n = 0; i < 50; ++i) n += snprintf(line + n, sizeof line - n, " %u", each[i]);
                printf("axrpuck dp rate:%s\n", line);
            }
        }
        if (written == 60 || (written && written % 3600 == 0)) {
            printf("axrpuck dp pose: %u headers, %u stuck flushes, %u late, %u pictures (%u without a copy), %u never shown, %u us from pose to light; display smmu fsr %#x; handed in at %llu us, drawn at %llu us, least left %u us\n", written, busy, missed, gFlips,
            gShownCount, gFlipsDropped, axrpuck_glasses_lag_us(), gDispDomain.live ? axrpuck_smmu_fault(&gDispDomain).fsr : 0,
                gInto[0].us / (gInto[0].count ? gInto[0].count : 1), gInto[1].us / (gInto[1].count ? gInto[1].count : 1), gLeast);
            for (auto &i : gInto) i.count = 0, i.us = 0;
            gLeast = ~0u;
        }
        if (written && written % 3600 == 0 && &native_adreno_wc_check && &native_adreno_wc_reassert && &native_adreno_reassert_ticks) {
            uint64_t ns = 0;
            absolutetime_to_nanoseconds(native_adreno_reassert_ticks, &ns);
            printf("axrpuck gpu submit: %u, %u walked all, %u pages lost, %u pages reset, walk %llu ms\n", native_adreno_wc_check[0],
                native_adreno_wc_check[1], native_adreno_wc_check[2], native_adreno_wc_reassert[1], ns / 1000000);
        }
        // Up again just after the next refresh starts.
        if (lastStart) rest(lastStart, axrpuck_dp_period(gPicture) + 50000);
        else IOSleep(1);
    }
}

// The glasses' micro-OLED panels keep an image that stands still for long, and nothing here knows whether anybody wears them: the
// picture goes black after dp-idle seconds (60) without a moving head, a touch or a button, and is back within a tenth of a second.
// Never for a monitor.
uint64_t gActiveNs;
uint64_t gAsleepNs;         // when the glasses were sent to sleep; 0: they are awake
uint32_t gIdle;             // black since then: what draws and computes may rest (axrpuck_dp_idle); 2: for long, or no display at all
constexpr uint64_t kLongIdleHz = 4;     // visionOS's pictures a second then
constexpr uint64_t kAloneIdle = 10;  // seconds without use, with no display; with one: dp-rest, 300
// The GPU's driver reads the same as "the display is off" (A830Dcvs.h): a lower clock, and with pagani-screenoff=2 none between pictures.
uint32_t setIdle(uint32_t idle) {
    const uint32_t before = __atomic_exchange_n(&gIdle, idle, __ATOMIC_ACQ_REL);
    if (before != idle) __atomic_store_n(&pagani_screen_state, idle == 2 ? 1u : 0u, __ATOMIC_RELEASE);
    return before;
}
uint64_t unusedNs() {
    uint64_t now;
    absolutetime_to_nanoseconds(mach_absolute_time(), &now);
    const uint64_t active = __atomic_load_n(&gActiveNs, __ATOMIC_ACQUIRE);
    return now > active ? now - active : 0;
}
// No display: nobody can see anything, but the cable's pictures, pointer and keys go on working, and the use of them counts.
// The display's bandwidth. At a long rest, or with no display, nothing of the picture is read, and its votes go down to what the glasses' row
// of numbers needs; the processors' own traffic then decides with the other voters. Votes before reading, and reading off before votes.
uint32_t gScanDdr, gScanFabric;    // while a picture is read, kB/s; 0: no display yet, no vote
constexpr uint32_t kRestDdr = 200000, kRestFabric = 400000;
bool gScanLow;
int scanVotes(bool full) {
    gScanLow = !full;
    const int rc = axrpuck_memory_vote(0, full ? gScanDdr : kRestDdr, full ? gScanFabric : kRestFabric);
    return rc | axrpuck_rpmh_bcm_vote("MM0", full ? gScanFabric : kRestFabric, 32, 0);
}
bool scanRests() {
    static uint32_t on = 1;
    static bool read;
    if (!read) {
        PE_parse_boot_argn("dp-restfetch", &on, sizeof on);   // 0: go on reading
        read = true;
    }
    return on;
}
// The two pipes with the picture; the mixers' border is black. Their own registers stay as they are, so pictures go on being handed over.
void pictureFetch(bool on) {
    static constexpr uint32_t kActive[2] = {kMdpCtl0 + 0x12c, kMdpCtl0 + 0xfc};   // CTL_PIPE_ACTIVE, CTL_FETCH_PIPE_ACTIVE
    for (const uint32_t at : kActive) wr(gMdp, at, on ? rd(gMdp, at) | 3u : rd(gMdp, at) & ~3u);
    ctlFlush(on ? 3 : 0);
}
void idleAlone() {
    // The first use counts from the start of the kernel: three minutes for visionOS to come up at full speed.
    const uint64_t limit = __atomic_load_n(&gActiveNs, __ATOMIC_ACQUIRE) ? kAloneIdle : 180;
    const uint32_t idle = unusedNs() > limit * 1000000000ull ? 2 : 0;
    if (setIdle(idle) != idle) printf("axrpuck dp: no display, %s\n", idle ? "resting" : "in use");
    if (idle == 2 && gScanDdr && !gScanLow && scanRests()) printf("axrpuck dp: nothing is read for the display (%d)\n", scanVotes(false));
}
// dp-replug=S, a test for glasses that lie on the desk: at rest the port is connected anew S seconds after each start of the picture, in
// turn with the port prepared early or only with the display's start (2), and with the USB3 PHY started again or left running as up to v692 (1).
bool gPrepareLate, gPhyKeep;
void replugTest() {
    static uint32_t every, cycle, start;
    static uint64_t since;
    static bool read;
    if (!read) {
        PE_parse_boot_argn("dp-replug", &every, sizeof every);
        read = true;
    }
    if (!every || cycle >= 48) return;
    const uint64_t now = uptimeMs();
    if (start != axrpuck_dp_events) {start = axrpuck_dp_events; since = now;}
    if (now - since < every * 1000ull || !axrpuck_dp_idle()) return;
    gPhyKeep = ++cycle & 1;
    gPrepareLate = cycle & 2;
    printf("axrpuck dp replug test: %u, USB3 %s, %s\n", cycle, gPhyKeep ? "as it was" : "again", gPrepareLate ? "late" : "early");
    axrpuck_port0_reset();
    since = now;
}
bool idleBlank(bool blank) {
    replugTest();
    static uint32_t limit = 60, longLimit = 300;
    static bool read;
    if (!read) {
        PE_parse_boot_argn("dp-idle", &limit, sizeof limit);
        PE_parse_boot_argn("dp-rest", &longLimit, sizeof longLimit);
        read = true;
    }
    const uint64_t unused = unusedNs();
    const bool idle = unused > limit * 1000000000ull;
    const uint32_t depth = !idle ? 0u : unused > longLimit * 1000000000ull ? 2u : 1u;
    const uint32_t before = setIdle(depth);
    if (before != depth && depth == 2) printf("axrpuck dp: resting for long\n");
    if (depth == 2 && !gScanLow && blank && scanRests()) {
        pictureFetch(false);
        IOSleep(40);               // the next refresh reads no more
        printf("axrpuck dp: the picture is not read any more (%d)\n", scanVotes(false));
    } else if (depth != 2 && gScanLow) {
        const int rc = scanVotes(true);
        pictureFetch(true);
        printf("axrpuck dp: the picture is read again (%d)\n", rc);
    }
    if (idle == blank) return blank;
    for (unsigned eye = 0; eye < 2; ++eye) wr(gMdp, kMdpLm0 + eye * kMdpLmStep + 0x40 + 0x8, idle ? 0 : 0x03ff0000);  // CONST_ALPHA
    ctlFlush(0);
    printf("axrpuck dp: the glasses are %s\n", idle ? "idle, black" : "in use");
    return idle;
}

// Does each eye's half leave the DPU? Checksums of one frame (upstream dpu_hw_setup_misr: a one-frame count, free running) at both
// mixers and at the interface, whose input select is 1. Nothing here needs somebody to look through the glasses.
struct EyeSums {uint32_t lm[2], intf;};
EyeSums eyeSums() {
    static constexpr uint32_t kAt[3] = {kMdpLm0 + 0x310, kMdpLm0 + kMdpLmStep + 0x310, kMdpIntf0 + 0x180};
    uint32_t sum[3];
    for (uint32_t at : kAt) wr(gMdp, at, 1u << 10);  // clear
    for (unsigned i = 0; i < 3; ++i) wr(gMdp, kAt[i], 1u << 31 | 1u << 8 | 1 | (i == 2 ? 1u << 24 : 0));
    IOSleep(50);
    for (unsigned i = 0; i < 3; ++i) sum[i] = rd(gMdp, kAt[i]) >> 9 & 1 ? rd(gMdp, kAt[i] + 4) : 0;  // 0: no frame was summed
    for (uint32_t at : kAt) wr(gMdp, at, 0);
    return {{sum[0], sum[1]}, sum[2]};
}
// The border alone, white in no eye, the left, the right, both. True when either eye changes what the interface sends.
bool eyeBorders(const char *when) {
    EyeSums s[4];
    for (unsigned lit = 0; lit < 5; ++lit) {
        for (unsigned eye = 0; eye < 2; ++eye) {
            const uint32_t m = kMdpLm0 + eye * kMdpLmStep;
            const bool white = lit < 4 && (lit >> eye & 1);
            wr(gMdp, m + 0x1c, white ? 0x03ff03ff : 0);
            wr(gMdp, m + 0x20, white ? 0x03ff03ff : 0x03ff0000);
        }
        ctlFlush(0);
        IOSleep(40);
        if (lit == 4) break;  // black again
        s[lit] = eyeSums();
        printf("axrpuck dp eyes %s: white %s: lm0 %#x lm1 %#x intf %#x\n", when, lit == 0 ? "none" : lit == 1 ? "left" : lit == 2 ? "right" : "both",
               s[lit].lm[0], s[lit].lm[1], s[lit].intf);
    }
    const bool left = s[1].intf != s[0].intf, right = s[2].intf != s[0].intf;
    printf("axrpuck dp eyes %s: left %s, right %s\n", when, left ? "sent" : "MISSING", right ? "sent" : "MISSING");
    return left && right;
}

void dpuScanout() {
    if (!mdpClockPll()) return;
    if (!gMdp.va && !mapWindow(gMdp, 0xae00000, 0x80000)) {printf("axrpuck dp: mdp map failed\n"); return;}
    clockReport();
    printf("axrpuck dp: mdss hw %#x\n", rd(gMdp, 0));
    intfTiming();
    chromaDown();
    // One mixer per eye, nothing staged, purple border on the monitor and black in the glasses (v12 border colour: c0 G, c1 B, c2 R,
    // c3 A; 10 bits each).
    const bool stereo = gPicture->eyes == 2;
    for (unsigned lm = 0; lm < gPicture->eyes; ++lm) {
        const uint32_t m = kMdpLm0 + lm * kMdpLmStep;
        wr(gMdp, m + 0x00, lm ? 1u << 31 : 0);  // OP_MODE: the right half
        wr(gMdp, m + 0x04, gPicture->height << 16 | gPicture->width / gPicture->eyes);
        wr(gMdp, m + 0x14, 0xc0c0);
        wr(gMdp, m + 0x1c, stereo ? 0 : 0x03ff0000);
        wr(gMdp, m + 0x20, stereo ? 0x03ff0000 : 0x03ff03ff);
        for (uint32_t stage = 0; stage < 11; ++stage) wr(gMdp, m + 0x40 + 0x30 * stage + 4, 0xc0c0);
    }
    wr(gMdp, kMdpMerge0 + 0x04, stereo ? 3 : 0);  // MERGE_3D_MODE: on, horizontal row interleave (Android's live value)
    wr(gMdp, kMdpCtl0 + 0xe4, stereo ? 1 : 0);    // CTL_MERGE_3D_ACTIVE: MERGE_3D_0 (PINGPONG_0 and 1)
    wr(gMdp, kMdpCtl0 + 0x14, 0xf0000000);      // CTL_TOP: video mode, group id 0xf
    wr(gMdp, kMdpCtl0 + 0xf4, 1);               // CTL_INTF_ACTIVE: INTF_0
    wr(gMdp, kMdpCtl0 + 0x130, stereo ? 3 : 1);  // CTL_LAYER_ACTIVE: LM_0, LM_1
    wr(gMdp, kMdpCtl0 + 0x12c, 0);
    wr(gMdp, kMdpCtl0 + 0xfc, 0);
    ctlFlush(0);
    IOSleep(1);
    wr(gMdp, kMdpIntf0 + 0x00, 1);          // INTF timing engine on
    IOSleep(40);
    dpuStatus("border");
    const bool ready = video(false);
    frameWatch();
    dpuStatus("sent");
    if (!ready) return;
    printf("axrpuck dp: border colour up\n");
    if (stereo && !eyeBorders("as is")) {
        for (unsigned eye = 0; eye < 2; ++eye) wr(gMdp, kMdpPp0 + eye * 0x1000 + 0x1c, gPicture->width / 2);  // Android's live value
        eyeBorders("with the ping-pong width");
    }
    if (!smmuDisplayPhysical() && !dispDomainInstall()) {printf("axrpuck dp: no path from the display stream to the GOP; not fetching\n"); return;}
    // Display bandwidth, sized like Android's mdss_mdp votes (interconnect_summary): 2.5 GB/s peak on the hf path into the LLCC,
    // 800 MB/s on DDR. Upstream sm8750.c: MM0 = qns_mem_noc_hf (32 B), SH0 = qns_llcc (16 B), MC0 = ebi (4 B); ACV and SH1
    // (qnm_mnoc_hf, chm_apps) are enable-mask BCMs. Without them the full frame underflows and any fetch throttles CPU memory
    // ~140x (lab log 56). User-approved per-boot votes, 2026-12-19. The glasses' two pipes read 3840 pixels a line: 1.15 GB/s while
    // a line lasts, 1 GB/s on average, at 60 Hz, and more in step with the pixel clock.
    gScanDdr = stereo ? gPicture->khz / 1000 * 2000 / 310 * 1000 : 800000;
    gScanFabric = stereo ? 2 * gScanDdr : 2500000;
    int bw = axrpuck_rpmh_bcm_vote("SH1", 0, 0, 1);
    bw |= axrpuck_rpmh_bcm_vote("ACV", 0, 0, 1);
    bw |= scanVotes(true);
    if (bw) {printf("axrpuck dp: bandwidth vote failed (%d); not fetching\n", bw); return;}
    cpuCopyRate("before scanout");
    // The framebuffer in every eye, centred. x counts across both mixers: the one marked as the right half starts at half the width.
    // A framebuffer with an eye in each half gives each eye its own; a monitor that replaced the glasses shows the left one's top.
    uint32_t pipes = 0;
    const bool wide = gScreenWidth == 2 * kEyeWidth;
    const uint32_t lines = gScreenHeight < gPicture->height ? gScreenHeight : gPicture->height;
    for (unsigned eye = 0; eye < gPicture->eyes; ++eye) {
        pipeFetch(eye, kGopPa + (wide ? eye * kEyeWidth * 4 : 0), kEyeWidth, lines, gScreenWidth * 4, eye, 0, eye * kEyeWidth,
                  (gPicture->height - lines) / 2);
        pipes |= 1u << eye;
    }
    unsigned pose = 1;
    PE_parse_boot_argn("dp-pose", &pose, sizeof pose);
    const bool poseRow = stereo && (gPoseRows.va || mapWindow(gPoseRows, kPosePa, 2 * kPoseStep));
    if (stereo && wide && !gStampRow.va) mapWindow(gStampRow, kGopPa, 0x4000);
    if (stereo) {
        ctlFlush(pipes);
        IOSleep(40);
        for (unsigned i = 0; i < 3; ++i) {  // the same picture in both eyes: the same sums, unless it changed in between
            const EyeSums s = eyeSums();
            printf("axrpuck dp eyes framebuffer: lm0 %#x lm1 %#x intf %#x\n", s.lm[0], s.lm[1], s.intf);
        }
    }
    if (poseRow) {
        gPoseAlways = pose == 2;
        __atomic_store_n(&gFlip, (uint32_t)AXRPUCK_FLIP_START, __ATOMIC_RELEASE);
        poseWrite(0, gPoseAlways, 0);
        pipeFetch(2, kPosePa, AXRPUCK_POSE_PIXELS, 2, kPoseStride, 0, 1, 0, 0);
        pipes |= 1u << 2;
    }
    ctlFlush(pipes);
    if (poseRow && pose) {
        __atomic_store_n(&gPoseRun, 1u, __ATOMIC_RELEASE);
        thread_t thread = nullptr;
        if (!gPoseThread && kernel_thread_start(poseThread, nullptr, &thread) == KERN_SUCCESS) {
            gPoseThread = true;
            thread_deallocate(thread);
        }
    }
    IOSleep(500);
    dpuStatus("scanout");
    dispDomainFaults("scanout");
    dma0Dump("scanout");
    cpuCopyRate("scanout");
    printf("axrpuck dp: scanning out the GOP framebuffer (%#x, %ux%u XRGB8888) on the %s\n", kGopPa, gScreenWidth, gScreenHeight, gPicture->name);
    __atomic_store_n(&gStreamUp, 1u, __ATOMIC_RELEASE);
    axrpuck_dp_wake();
    bool blank = false;
    for (unsigned tenths = 1; !sinkGone(); ++tenths) {
        IOSleep(100);
        if (stereo) blank = idleBlank(blank);
        if (tenths > 1200 || tenths % 100) continue;
        dpuStatus("scanout");
        dispDomainFaults("scanout");
    }
}

void branchDisable(uint32_t cbcr, const char *name) {
    wr(gDisp, cbcr, rd(gDisp, cbcr) & ~1u);
    if (!poll(gDisp, cbcr, 1u << 31, 1u << 31, 500)) printf("axrpuck dp: %s clock stays on (%#x)\n", name, rd(gDisp, cbcr));
}
// After the sink left: the pipes and the timing engine first, then the link, then its clocks, parked on the crystal because the next
// start resets the PHY that feeds them. Power, the MDP clock, the bandwidth votes and the SMMU domain stay.
void stopStream() {
    __atomic_store_n(&gStreamUp, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gPoseRun, 0u, __ATOMIC_RELEASE);
    IOSleep(100);  // the pose thread finishes the header it is on (at most 50 ms)
    if (gMdp.va) {
        wr(gMdp, kMdpCtl0 + 0x12c, 0);
        wr(gMdp, kMdpCtl0 + 0xfc, 0);
        ctlFlush(0);
        IOSleep(40);
        wr(gMdp, kMdpIntf0 + 0x00, 0);
        IOSleep(40);
    }
    // A display that never answered never had its clocks on, and the link and pixel registers must not be touched without them: v274
    // reset the puck about here.
    if ((rd(gDisp, kDispLink) | rd(gDisp, kDispPixel0)) & (1u << 31)) {
        printf("axrpuck dp: stopped, the link was not running (link %#x pixel %#x)\n", rd(gDisp, kDispLink), rd(gDisp, kDispPixel0));
        return;
    }
    // Linux's order (dp_ctrl_push_idle, dp_ctrl_off): idle, main link off, then the controller's reset while the link clocks still run.
    // Without that reset the link block stays in its video state and the next training pattern never becomes ready (v230).
    wr(gCtrl, kLink + 0x04, 0x100);
    IOSleep(20);
    wr(gCtrl, kLink + 0x04, 0);
    wr(gCtrl, kP0 + 0x10, 0);
    wr(gCtrl, kP0 + 0x00, 0);
    wr(gCtrl, kLink + 0x00, rd(gCtrl, kLink + 0x00) & ~1u);
    wr(gCtrl, kAhb + 0x10, 1);
    IOSleep(2);
    wr(gCtrl, kAhb + 0x10, 0);
    printf("axrpuck dp: link reset (mainlink_ready %#x state %#x)\n", rd(gCtrl, kLink + 0x40), rd(gCtrl, kLink + 0x04));
    branchDisable(kDispPixel0, "dptx0 pixel0");
    branchDisable(kDispLinkIntf, "dptx0 link_intf");
    branchDisable(kDispLink, "dptx0 link");
    rcgSet(gDisp, kDispPixel0Rcg, 0x1, "dptx0 pixel0 park");
    rcgSet(gDisp, kDispLinkRcg, 0x1, "dptx0 link park");
    printf("axrpuck dp: stopped\n");
}

void stage3() {
    const unsigned pin = (unsigned)(axrpuck_dp_state & 0x3f);
    gLanes = (pin == 3 || pin == 5) ? 4 : 2;
    if ((gDpcd[2] & 0x1f) < gLanes) gLanes = gDpcd[2] & 0x1f;
    gEnhanced = (gDpcd[2] & 0x80) != 0;
    unsigned force = 0;
    PE_parse_boot_argn("dp-rate", &force, sizeof force);
    uint8_t edid[128] = {};
    const bool edidRead = readEdid(edid);
    unsigned hz = 72;
    PE_parse_boot_argn("dp-hz", &hz, sizeof hz);
    gPicture = axrpuck_dp_pick(edid, edidRead ? sizeof edid : 0, hz);
    printf("axrpuck dp: %s (EDID %s, %02x%02x %02x%02x)\n", gPicture->name, edidRead ? "read" : "not read", edid[8], edid[9], edid[10],
           edid[11]);
    __atomic_store_n(&gPicked, 1u, __ATOMIC_RELEASE);
    gRate = (force == 0x14 || gPicture->minRate == 0x14) && gDpcd[1] >= 0x14 ? 0x14 : 0x0a;
    if (gDpcd[1] < gPicture->minRate || gLanes != 2) {
        printf("axrpuck dp: sink max rate %#x lanes %u: need %#x x2\n", gDpcd[1], gLanes, gPicture->minRate);
        return;
    }
    printf("axrpuck dp: stage 3, %s x%u%s\n", gRate == 0x14 ? "HBR2" : "HBR", gLanes, gEnhanced ? " enhanced framing" : "");
    const uint64_t began = uptimeMs();
    if (!gI2cReady || !redriverDp()) {printf("axrpuck dp: redriver not set, stopping\n"); return;}
    if (!pllConfigure()) return;
    if (!linkClocks()) return;
    if (!latePhyInit()) return;
    const uint64_t clocked = uptimeMs();
    sourceLink();
    const bool trained = train();
    printf("axrpuck dp: stage 3 from %llu ms, link clocks %llu ms later, training %s %llu ms later\n", began, clocked - began,
           trained ? "done" : "FAILED", uptimeMs() - clocked);
    if (!trained) return;
    clockReport();
    if (gMode >= 4) {dpuScanout(); return;}
    if (video()) {__atomic_store_n(&gStreamUp, 1u, __ATOMIC_RELEASE); return;}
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

// What the plug's side decides, once per report of the port: the redriver and the USB3 half of the PHY. From the wait for a display as soon
// as the pin assignment is there, as Android does it at the plug, or else with the display's start.
bool preparePort() {
    const int32_t state = axrpuck_dp_state;
    gOrientation = (state >> 8) & 1;
    gPortLanes = (state & 0x3f) == 3 || (state & 0x3f) == 5 ? 4 : 2;
    printf("axrpuck dp: stage 2, pin %u hpd %u orientation CC%d mux %u\n", (unsigned)(state & 0x3f), (unsigned)((state >> 6) & 1),
           gOrientation + 1, (unsigned)((state >> 16) & 0xff));
    static bool powered;
    if (!powered) {
        if (!votes()) {
            printf("axrpuck dp: votes failed, stopping\n");
            return false;
        }
        if (!power()) {
            printf("axrpuck dp: power failed, stopping\n");
            survey("after power");
            return false;
        }
        survey("after power");
        powered = true;
    }
    // The redriver first: it keeps the setting of the last plug. For one that was turned, AUX then has the wrong polarity and USB3 the wrong
    // lanes. Until v687 the first reads failed every time, and the glasses often left DisplayPort mode right after.
    gLanes = gPortLanes;
    gI2cReady = i2cInit();
    if (gI2cReady) {
        uint8_t regs[32] = {};
        const int got = i2cRead(0x00, regs, 32);
        if (got > 0) hexLine("redriver 00", regs, (unsigned)got);
        else printf("axrpuck dp redriver: read rc %d\n", got);
        if (!redriverDp()) printf("axrpuck dp redriver: not set\n");
    }
    if (sharesUsb3()) usb3Phy();
    return true;
}

// The side and pin assignment the port was prepared for since the last display left; -1 none.
int32_t gPrepared = -1;
int32_t plugOf(int32_t state) {return state & 0xff3f;}
bool prepared() {return gPrepared == plugOf(axrpuck_dp_state);}
void stage2() {
    if (!prepared() && !preparePort()) return;
    hostInit();
    uint8_t dpcd[16] = {};
    uint32_t status = 0;
    int rc = -1;
    for (unsigned attempt = 0; attempt < 5 && rc < 0; ++attempt) {
        rc = auxNative(true, 0x0, dpcd, 16, &status);
        if (rc < 0) IOSleep(10);
    }
    printf("axrpuck dp aux: DPCD read rc %d intr %#x at %llu ms\n", rc, status, uptimeMs());
    if (rc > 0) hexLine("dpcd 000", dpcd, 16);
    for (unsigned i = 0; i < 16; ++i) gDpcd[i] = dpcd[i];

    if (gMode >= 3) {
        if (gDpcd[0]) stage3();
        else {
            // No DPCD yet: set the redriver once more and try again.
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
    unsigned failed = 0;
    bool anew = false;
    for (unsigned attempt = 1;; ++attempt) {
        for (unsigned tenths = 0;; ++tenths) {
            gDropsAtStart = __atomic_load_n(&axrpuck_dp_drops, __ATOMIC_ACQUIRE);
            const int32_t state = axrpuck_dp_state;
            if (state >= 0 && (state & 0x40) && !sinkGone()) break;
            // A sink that was there and stays away: the glasses restart themselves when Android's service stops, and once they have done
            // that under this kernel nobody negotiates DisplayPort with them again. Android sees them back after 19 s.
            // Plugged in (bits 8 to 15 are the plug's side, 2 for an empty port) but without DisplayPort: they left that mode by themselves, as
            // after a quick replug, and show their own logo. Then sooner.
            // Sent to sleep (glassesd) they leave USB and DisplayPort and come back when somebody puts them on, or 3 to 7 s after a new connection
            // of the port: for the first use of the puck since.
            if (const uint64_t asleep = __atomic_load_n(&gAsleepNs, __ATOMIC_ACQUIRE)) {
                if (__atomic_load_n(&gActiveNs, __ATOMIC_ACQUIRE) > asleep) {
                    __atomic_store_n(&gAsleepNs, 0ull, __ATOMIC_RELEASE);
                    printf("axrpuck dp: in use again, the glasses are called back at %llu ms\n", uptimeMs());
                    axrpuck_port0_reset();
                    tenths = 100;      // past the six seconds, which are less than they need
                } else tenths = 1;
            }
            const bool attached = state >= 0 && ((state >> 8) & 0xff) < 2;
            if (axrpuck_dp_drops && ((tenths && tenths % 250 == 0 && tenths <= 750) || (attached && tenths == 60))) {
                printf("axrpuck dp: no DisplayPort after %u s (state %#x), connecting the port anew\n", tenths / 10, (unsigned)state);
                axrpuck_port0_reset();
            }
            if (tenths % 300 == 0 && tenths <= 6000)
                printf("axrpuck dp: waiting for HPD on port 0 (state %#x, events %u, drops %u)\n", (unsigned)state, axrpuck_dp_events,
                       axrpuck_dp_drops);
            idleAlone();
            const uint32_t events = axrpuck_dp_events;
            if (!gPrepareLate && gMode >= 3 && state >= 0 && !(state & 0x40) && (state & 0x3f) == 4 && !prepared() && preparePort()) gPrepared = plugOf(state);
            for (unsigned i = 0; i < 10 && axrpuck_dp_events == events; ++i) IOSleep(10);
        }
        __atomic_store_n(&gAsleepNs, 0ull, __ATOMIC_RELEASE);
        if (attempt == 1) survey("at HPD");
        if (gMode < 2) return;
        printf("axrpuck dp: start %u at %llu ms, the port %s\n", attempt, uptimeMs(), prepared() ? "is prepared" : "comes with it");
        for (unsigned i = 0; i < sizeof gDpcd; ++i) gDpcd[i] = 0;
        stage2();
        // The survey modes keep what they set up.
        if (gMode < 3) return;
        // Up and then gone: the next try is for the next HPD. There, but it never came up: again after a second, three times, and then
        // the port is connected anew, once until a display has worked.
        if (gMode >= 4 && !sinkGone()) {
            ++failed;
            for (unsigned i = 0; i < 10 && !sinkGone(); ++i) IOSleep(100);
            printf("axrpuck dp: start %u failed, %u in a row\n", attempt, failed);
            stopStream();
            if (failed < 3) continue;
            if (!anew) axrpuck_port0_reset();
            anew = true;
        } else if (__atomic_load_n(&gStreamUp, __ATOMIC_ACQUIRE)) anew = false;
        failed = 0;
        while (!sinkGone()) IOSleep(100);
        printf("axrpuck dp: the display left at %llu ms\n", uptimeMs());
        gPrepared = -1;
        gPhyAgain = !gPhyKeep;
        gPhyKeep = false;
        stopStream();
    }
}

// The audio registers of the LINK block (AxrpuckDpAudioRegs.c) for the DisplayPort audio driver.
uint32_t linkRead(void *, uint32_t offset) {return rd(gCtrl, kLink + offset);}
void linkWrite(void *, uint32_t offset, uint32_t value) {wr(gCtrl, kLink + offset, value);}
constexpr DpaIo kAudioIo = {linkRead, linkWrite, nullptr};
}  // namespace

volatile int32_t axrpuck_usb3_phy;
int axrpuck_dp_wide(void) {return gScreenWidth == 2 * kEyeWidth;}
// Before the display driver looks at the boot framebuffer (AxrpuckDisplayProbe.cpp): waits for the display on the other end, and gives
// visionOS a 3840x1200 framebuffer when that is the glasses. Without a display, or for a monitor, everything stays as it was.
// dp-wide=0: always 1920x1080, the same picture in both eyes.
// The framebuffer's size when it is not the boot loader's any more. PE_state, which has the boot loader's, is read-only by then.
extern "C" int axrpuck_dp_screen(uint32_t *width, uint32_t *height) {
    *width = gScreenWidth;
    *height = gScreenHeight;
    return gScreenWidth != kEyeWidth;
}
extern "C" void axrpuck_dp_choose_screen(void) {
    unsigned mode = 0, dsp = 0, wide = 1;
    PE_parse_boot_argn("dp", &mode, sizeof mode);
    PE_parse_boot_argn("adsp", &dsp, sizeof dsp);
    PE_parse_boot_argn("dp-wide", &wide, sizeof wide);
    if (mode < 4 || !dsp || !wide) return;
    unsigned tenths = 0;
    for (; !__atomic_load_n(&gPicked, __ATOMIC_ACQUIRE); ++tenths) {
        const int32_t state = axrpuck_dp_state;
        if (tenths >= 200 || (tenths >= 100 && !(state >= 0 && (state & 0x40)))) break;  // 10 s for a display to report itself
        IOSleep(100);
    }
    const bool glasses = __atomic_load_n(&gPicked, __ATOMIC_ACQUIRE) && gPicture->eyes == 2;
    Window all;
    if (glasses && mapWindow(all, kGopPa, 2 * kEyeWidth * 1200 * 4)) {
        volatile uint64_t *word = reinterpret_cast<volatile uint64_t *>(all.va);
        for (uint32_t i = 0; i < all.size / 8; ++i) word[i] = 0xff000000ff000000ull;
        __asm__ volatile("dsb sy" ::: "memory");
        all.map->release();
        gScreenWidth = 2 * kEyeWidth;
        gScreenHeight = 1200;
        unsigned flip = 1;
        PE_parse_boot_argn("dp-flip", &flip, sizeof flip);  // 0: draw over the picture on screen, as before
        if (flip) {
            IODeviceMemory *memory = IODeviceMemory::withRange(kGopPa + kPictureStep, (AXRPUCK_PICTURES - 1) * (uint64_t)kPictureStep);
            IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapWriteCombineCache) : nullptr;  // kept until reset
            if (memory) memory->release();
            if (map) gPictures = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
            if (!gPictures) printf("axrpuck dp: the picture buffers do not map; drawing on screen\n");
        }
    }
    printf("axrpuck dp: visionOS draws %ux%u (%s after %u ms)\n", gScreenWidth, gScreenHeight,
           !gPicked ? "no display" : glasses ? "glasses" : "monitor", tenths * 100);
}
// The display driver's copy (AxrpuckLegacyCopy.h), one at a time: where to draw the next picture (nullptr: the boot framebuffer), and done.
static unsigned gDrawing, gDrawn;
extern "C" volatile void *axrpuck_dp_draw_begin(uint64_t bytes, uint64_t stride, uint32_t width, uint32_t height) {
    if (!gPictures || !axrpuck_dp_wide() || !__atomic_load_n(&gPoseRun, __ATOMIC_ACQUIRE) || width != gScreenWidth || height != gScreenHeight ||
        stride != gScreenWidth * 4 || bytes > kPictureStep) return nullptr;
    gDrawing = axrpuck_flip_free(__atomic_load_n(&gFlip, __ATOMIC_ACQUIRE), gDrawn);
    return gPictures + (gDrawing - 1) * (size_t)kPictureStep;
}
extern "C" void axrpuck_dp_draw_end(volatile void *, int good) {
    __asm__ volatile("dsb sy" ::: "memory");
    if (!good || !__atomic_load_n(&gPoseRun, __ATOMIC_ACQUIRE)) return;  // the glasses went away: they start with the boot framebuffer
    gDrawn = gDrawing;
    uint32_t at = __atomic_load_n(&gFlip, __ATOMIC_ACQUIRE);
    while (!__atomic_compare_exchange_n(&gFlip, &at, axrpuck_flip_drawn(at, gDrawing), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {}
    if (axrpuck_flip_ready(at) != AXRPUCK_NO_PICTURE) ++gFlipsDropped;
}
// A compositor's surface, finished by the GPU: show it as it is, without a copy (the driver's native_legacy_gpu_offer). True: taken, and
// native_legacy_gpu_complete follows once it is on screen, which is when the one before it is free again (early-retire=0). On the
// driver's work loop, one at a time.
static int surfaceSlot(IOMemoryDescriptor *memory, uint32_t bytes) {
    static thread_t thread;
    if (!gSurfaces) {
        gSurfaces = static_cast<Surface *>(IOMallocZeroData(kSurfaces * sizeof *gSurfaces));
        if (!gSurfaces || kernel_thread_start(shownThread, nullptr, &thread) != KERN_SUCCESS) return -1;
    }
    IOByteCount length = 0;
    const uint64_t first = memory->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
    for (unsigned n = 0; n < gSurfaceCount; ++n) if (gSurfaces[n].memory == memory && gSurfaces[n].first == first) return n;
    if (gSurfaceCount == kSurfaces || !gDispDomain.live || !first || first & 4095) return -1;
    Surface s = {};
    s.first = first;
    s.map = memory->map(kIOMapAnywhere | kIOMapReadOnly | kIOMapWriteCombineCache);  // for the pose stamp and pictures over USB
    s.tables = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), kGopBlocks * 4096, 0x0000fffffffff000ull);
    if (!s.map || !s.tables || s.tables->prepare() != kIOReturnSuccess || memory->prepare() != kIOReturnSuccess) {
        OSSafeReleaseNULL(s.map);
        OSSafeReleaseNULL(s.tables);
        return -1;
    }
    uint64_t *const pages = static_cast<uint64_t *>(s.tables->getBytesNoCopy());
    const uint64_t tables = s.tables->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
    bool good = tables && !(tables & 4095) && length >= kGopBlocks * 4096;
    unsigned pieces = 0;
    memset(pages, 0, kGopBlocks * 4096);
    for (uint32_t at = 0; good && at < bytes;) {
        const uint64_t pa = memory->getPhysicalSegment(at, &length, kIOMemoryMapperNone);
        if (!pa || pa & 4095 || !length || (length & 4095 && at + length < bytes)) {good = false; break;}
        ++pieces;
        for (uint64_t end = at + length; at < end && at < bytes; at += 4096)
            pages[at >> 12] = (pa + (length - (end - at))) | 0x0060000000000ec7ull;  // as the framebuffer's blocks: read only, not cached
    }
    if (!good) {
        printf("axrpuck dp: a surface of %u bytes cannot be shown in place\n", bytes);
        memory->complete();
        OSSafeReleaseNULL(s.map);
        OSSafeReleaseNULL(s.tables);
        return -1;
    }
    const unsigned n = gSurfaceCount;
    uint64_t *const l2 = static_cast<uint64_t *>(gDispTableMemory->getBytesNoCopy()) + 512 + (kSurfaceIova >> 21 & 511) + n * kGopBlocks;
    for (uintptr_t a = (uintptr_t)pages; a < (uintptr_t)pages + kGopBlocks * 4096; a += 64) __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
    for (unsigned b = 0; b < kGopBlocks; ++b) {
        l2[b] = (tables + b * 4096) | 3;
        __asm__ volatile("dc cvac, %0" :: "r"(&l2[b]) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
    memory->retain();
    s.memory = memory;
    s.va = reinterpret_cast<const volatile uint8_t *>(s.map->getVirtualAddress());
    gSurfaces[n] = s;
    gSurfaceCount = n + 1;
    printf("axrpuck dp: surface %u of the compositor is shown in place (%u pieces at %#llx)\n", n, pieces, first);
    return n;
}
extern "C" void flush_dcache64(addr64_t address, unsigned count, int physical);
bool axrpuck_dp_show_surface(void *display, IOMemoryDescriptor *memory, uint64_t stride, uint32_t width, uint32_t height) {
    static uint32_t direct = 1;
    static bool read;
    if (!read) {PE_parse_boot_argn("dp-direct", &direct, sizeof direct); read = true;}  // 0: copy every picture
    if (!direct || !gPictures || !axrpuck_dp_wide() || !__atomic_load_n(&gPoseRun, __ATOMIC_ACQUIRE) || width != gScreenWidth ||
        height != gScreenHeight || stride != gScreenWidth * 4 || __atomic_load_n(&gShowing, __ATOMIC_ACQUIRE)) return false;
    const int slot = surfaceSlot(memory, width * height * 4);
    if (slot < 0) return false;
    flush_dcache64(gSurfaces[slot].first, 4096, 1);  // the pose stamp is written by the CPU
    axrpuck_dp_into(1);
    const unsigned id = AXRPUCK_PICTURES + slot;
    __atomic_store_n(&gShowingId, id, __ATOMIC_RELEASE);
    __atomic_store_n(&gShowing, display, __ATOMIC_RELEASE);
    uint32_t at = __atomic_load_n(&gFlip, __ATOMIC_ACQUIRE);
    while (!__atomic_compare_exchange_n(&gFlip, &at, axrpuck_flip_drawn(at, id), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {}
    if (axrpuck_flip_ready(at) != AXRPUCK_NO_PICTURE) ++gFlipsDropped;
    return true;
}
// See AxrpuckAdsp.h; wakeboardd's frames follow it (kern.axrpuck_refresh, xr/AxrpuckFrames.h).
int axrpuck_dp_refresh(uint64_t *start, uint64_t *length, uint64_t *early) {
    *start = __atomic_load_n(&gRefresh, __ATOMIC_ACQUIRE);
    const int idle = axrpuck_dp_idle();
    uint64_t second;
    nanoseconds_to_absolutetime(1000000000ull, &second);
    if (!__atomic_load_n(&gPoseRun, __ATOMIC_ACQUIRE)) {
        // No glasses: wakeboardd goes on at the last rate it heard of. At rest it hears of a slow one, from refreshes that are made up.
        if (!idle) return 0;
        const uint64_t period = second / kLongIdleHz, now = mach_absolute_time();
        *start = now - now % period;
        *length = period * 65536;
        nanoseconds_to_absolutetime(__atomic_load_n(&gEarlyUs, __ATOMIC_ACQUIRE) * 1000ull, early);
        return 1;
    }
    if (!*start || !gPicture) return 0;
    const uint64_t pixels = uint64_t(gPicture->width + gPicture->hfp + gPicture->hsw + gPicture->hbp) *
                            (gPicture->height + gPicture->vfp + gPicture->vsw + gPicture->vbp);
    *length = pixels * second / 1000 * 65536 / gPicture->khz;       // 5.2e6 * 19200 * 65536: far from 2^64
    // Nobody looks: a sixth of the pictures. visionOS goes on, or its watchdogs would end programs, and the first turn of the head brings them all back.
    if (idle) *length = idle == 2 ? second * 65536 / kLongIdleHz : *length * 6;
    nanoseconds_to_absolutetime(__atomic_load_n(&gEarlyUs, __ATOMIC_ACQUIRE) * 1000ull, early);
    return 1;
}
int axrpuck_dp_idle(void) {return (int)__atomic_load_n(&gIdle, __ATOMIC_ACQUIRE);}
int axrpuck_dp_posing(void) {return __atomic_load_n(&gPoseRun, __ATOMIC_ACQUIRE) != 0;}
void axrpuck_dp_fov(const uint32_t fov[8]) {     // the last one says that all are there
    for (unsigned i = 0; i < 8; ++i) __atomic_store_n(&gFov[i], fov[i], i == 7 ? __ATOMIC_RELEASE : __ATOMIC_RELAXED);
}
// Awake the glasses take 1.9 of the 4.8 W of a long rest, asleep next to nothing (v697). Put on, they come back by themselves, in about 10 s.
int axrpuck_dp_sleepy(void) {
    static uint32_t limit = 900;
    static bool read;
    if (!read) {
        PE_parse_boot_argn("dp-sleep", &limit, sizeof limit);
        read = true;
    }
    return limit && axrpuck_dp_idle() == 2 && unusedNs() > limit * 1000000000ull;
}
void axrpuck_dp_asleep(void) {
    uint64_t now;
    absolutetime_to_nanoseconds(mach_absolute_time(), &now);
    __atomic_store_n(&gAsleepNs, now, __ATOMIC_RELEASE);
}
void axrpuck_dp_wake(void) {
    uint64_t now;
    absolutetime_to_nanoseconds(mach_absolute_time(), &now);
    __atomic_store_n(&gActiveNs, now, __ATOMIC_RELEASE);
}

extern "C" int axrpuck_dp_stream_up(void) {return __atomic_load_n(&gStreamUp, __ATOMIC_ACQUIRE) != 0;}
// The glasses' EDID lists no audio: they are a USB audio device.
extern "C" int axrpuck_dp_has_audio(void) {return gPicture->eyes == 1;}
extern "C" int axrpuck_dp_audio_on(unsigned channels) {
    if (!axrpuck_dp_stream_up() || dpa_setup(&kAudioIo, channels, gRate)) return -1;
    dpa_enable(&kAudioIo, 1);
    return 0;
}
extern "C" void axrpuck_dp_audio_report(const char *when) {
    if (!axrpuck_dp_stream_up()) return;
    printf("axrpuck dpaud regs %s: cfg %#x status %#x acr %#x sdp %#x %#x stream %#x %#x link %#x\n", when, rd(gCtrl, kLink + DPA_AUDIO_CFG),
           rd(gCtrl, kLink + DPA_AUDIO_STATUS), rd(gCtrl, kLink + DPA_ACR_CTRL), rd(gCtrl, kLink + DPA_SDP_CFG),
           rd(gCtrl, kLink + DPA_SDP_CFG2), rd(gCtrl, kLink + 0x240), rd(gCtrl, kLink + 0x244), rd(gCtrl, kLink + 0x40));
}

extern "C" void axrpuck_dp_start(void) {
    if (!PE_parse_boot_argn("dp", &gMode, sizeof gMode) || !gMode) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(dpThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck dp: no thread\n");
}
