// SPDX-License-Identifier: BSD-2-Clause-Patent
// The DisplayPort output on USB-C port 0 (boot-arg dp, needs adsp=2 ucsi=1): the audio DSP's USB-C stack enters DP alternate mode
// with the sink and reports the pin assignment and HPD (AxrpuckAltmode.c); this file brings up the MDSS0 DP controller, the
// primary QMP combo PHY's DP half and the NB7VPQ904M redriver behind it. Register sequences: tmp/dp-recipe/recipe.md (traced from the
// vendor msm_drm.ko and the niobe Android DT; reference only).
//
//   dp=1  survey only: what the boot firmware left powered and clocked (reads only blocks whose clock or GDSC reads on)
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
        static const uint32_t ctrl[] = {0x0, 0x4, 0x8, 0x10, 0x14, 0x20, 0x24, 0x28, 0x230, 0x244, 0x1000, 0x1004, 0x1008, 0x1040};
        line("ctrl", gCtrl, ctrl, 14);
    } else printf("axrpuck dp ctrl: skipped, MDSS GDSC/AHB/AUX off\n");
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
}

}  // namespace

extern "C" void axrpuck_dp_start(void) {
    if (!PE_parse_boot_argn("dp", &gMode, sizeof gMode) || !gMode) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(dpThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck dp: no thread\n");
}
