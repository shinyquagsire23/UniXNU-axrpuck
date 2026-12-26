/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The video processor (VPU, "iris3") of niobe: addresses, stream IDs, operating points, and the clock controller's sequences, over register
 * callbacks, so that scripts/check-video-host.py tests this file as the kernel builds it (AxrpuckVideo.cpp).
 *
 * Every value has a niobe source; VIDEO_CODEC.md, sections 1 to 3, has the lines:
 *   DT       the puck's live Android device tree: qcom,vidc@aa00000, clock-controller@aaf0000, qcom,gdsc@aaf804c, qcom,gdsc@aaf80a4
 *   videocc  Qualcomm's videocc-niobe.c, and the tables of the puck's own videocc-niobe.ko
 *   gcc      gcc-niobe.c
 * The order of the steps is that of Qualcomm's drivers for these blocks (clk-alpha-pll.c, clk-rcg2.c, gdsc-regulator.c, msm_vidc's iris3
 * variant), read for behaviour; no code is taken from them.
 *
 * An offset outside kNiobeVideoKnown is never touched: a read of an unlisted register resets this SoC. The tablet SM8550 has its sleep
 * clock at 0x8140, which niobe does not list; niobe's is at 0x8150. The camera-vision processor's half (PLL1, MVS1, MVS1C, AXI1) is left alone. */
#ifndef NIOBE_VIDEO_H
#define NIOBE_VIDEO_H
#include <stdbool.h>
#include <stdint.h>

#define NIOBE_VPU_BASE 0x0aa00000ull       /* DT reg */
#define NIOBE_VPU_BYTES 0x000f0000ull
#define NIOBE_VIDEOCC_BASE 0x0aaf0000ull   /* DT reg */
#define NIOBE_VIDEOCC_BYTES 0x00010000ull
#define NIOBE_VPU_SPI 174u                 /* DT interrupts, level high */
#define NIOBE_VPU_SID 0x1980u              /* DT non_secure_cb: queues, bitstreams, the firmware's own buffers */
#define NIOBE_VPU_SID_PIXEL 0x1987u        /* DT non_secure_pixel_cb: pictures */
#define NIOBE_VPU_REGION 0x9bb00000ull     /* DT video_region, no-map; inside the UEFI map's PIL_Reserved */
#define NIOBE_VPU_REGION_BYTES 0x00800000ull
#define NIOBE_VPU_PAS 9u                   /* msm_video.ko, with the firmware's name vpu33_4v.mbn */
#define NIOBE_VPU_PIPES 4u

enum {NIOBE_VIDEO_GCC, NIOBE_VIDEO_CC};    /* the windows: GCC at 0x100000, videocc at NIOBE_VIDEOCC_BASE */
enum {
    NV_GCC_AHB = 0x32004, NV_GCC_XO = 0x32030, NV_GCC_AXI0 = 0x32018,
    NV_PLL0 = 0x0000, NV_MVS0_RCG = 0x8000,
    NV_MVS0C_GDSC = 0x804c, NV_MVS0C_CLK = 0x8064, NV_MVS0C_DIV = 0x8070,
    NV_MVS0_GDSC = 0x80a4, NV_MVS0_CLK = 0x80b8, NV_MVS0_DIV = 0x80c4,
    NV_AHB = 0x80f4, NV_XO = 0x8124, NV_SLEEP = 0x8150,
    /* the PLL's registers, Lucid OLE layout */
    NV_PLL_MODE = 0x00, NV_PLL_OPMODE = 0x04, NV_PLL_L = 0x10, NV_PLL_ALPHA = 0x14, NV_PLL_USER = 0x18, NV_PLL_USER1 = 0x1c, NV_PLL_CONFIG = 0x20,
    NV_PLL_CONFIG1 = 0x24, NV_PLL_CONFIG2 = 0x28, NV_PLL_TEST = 0x2c, NV_PLL_TEST1 = 0x30, NV_PLL_TEST2 = 0x34, NV_PLL_TEST3 = 0x38,
};
#define NV_CLK_ON 1u
#define NV_CLK_GATED 2u                    /* the hardware gates it: its state bit says nothing */
#define NV_CLK_OFF (1u << 31)
#define NV_GDSC_COLLAPSE 1u
#define NV_GDSC_HW 2u
#define NV_GDSC_OVERRIDE 4u
#define NV_GDSC_RETAIN (1u << 11)
#define NV_GDSC_UP (1u << 16)              /* in the register after the domain's */
#define NV_GDSC_DOWN (1u << 15)
#define NV_PLL_OUT 1u
#define NV_PLL_RESET_N 4u
#define NV_PLL_LOCKED (1u << 31)
#define NV_PLL_VOTED (1u << 25)            /* in USER: another master runs it */

struct niobe_video_register {uint8_t window; bool writable; uint32_t offset;};
static const struct niobe_video_register kNiobeVideoKnown[] = {
    {NIOBE_VIDEO_GCC, true, NV_GCC_AHB}, {NIOBE_VIDEO_GCC, true, NV_GCC_XO}, {NIOBE_VIDEO_GCC, true, NV_GCC_AXI0},
    {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_MODE}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_OPMODE}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_L},
    {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_ALPHA}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_USER}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_USER1},
    {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_CONFIG}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_CONFIG1}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_CONFIG2},
    {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_TEST1}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_TEST2}, {NIOBE_VIDEO_CC, true, NV_PLL0 + NV_PLL_TEST3},
    {NIOBE_VIDEO_CC, true, NV_MVS0_RCG}, {NIOBE_VIDEO_CC, true, NV_MVS0_RCG + 4},
    {NIOBE_VIDEO_CC, true, NV_MVS0C_GDSC}, {NIOBE_VIDEO_CC, false, NV_MVS0C_GDSC + 4}, {NIOBE_VIDEO_CC, true, NV_MVS0C_CLK},
    {NIOBE_VIDEO_CC, false, NV_MVS0C_DIV}, {NIOBE_VIDEO_CC, true, NV_MVS0_GDSC}, {NIOBE_VIDEO_CC, false, NV_MVS0_GDSC + 4},
    {NIOBE_VIDEO_CC, true, NV_MVS0_CLK}, {NIOBE_VIDEO_CC, false, NV_MVS0_DIV}, {NIOBE_VIDEO_CC, true, NV_AHB}, {NIOBE_VIDEO_CC, true, NV_XO},
    {NIOBE_VIDEO_CC, true, NV_SLEEP},
};
static inline bool niobe_video_known(unsigned window, uint32_t offset, bool write)
{
    for (unsigned i = 0; i < sizeof kNiobeVideoKnown / sizeof kNiobeVideoKnown[0]; ++i)
        if (kNiobeVideoKnown[i].window == window && kNiobeVideoKnown[i].offset == offset) return kNiobeVideoKnown[i].writable || !write;
    return false;
}

/* videocc: the rates of the MVS0 root (the VPU's core runs at a third of it), and the RPMh level each needs of MMCX and MXC: the larger of the
 * root's own table and, for MXC, the PLL's. The levels are those of qcom,rpmh-regulator-levels.h. */
struct niobe_video_rate {uint32_t mhz; uint16_t mmcx, mxc;};
static const struct niobe_video_rate kNiobeVideoRates[] = {
    {504, 56, 56}, {720, 64, 128}, {1014, 128, 128}, {1098, 192, 192}, {1332, 256, 256}, {1600, 384, 384},
};
static inline const struct niobe_video_rate *niobe_video_rate(uint32_t mhz)
{
    for (unsigned i = 0; i < sizeof kNiobeVideoRates / sizeof kNiobeVideoRates[0]; ++i) if (kNiobeVideoRates[i].mhz == mhz) return &kNiobeVideoRates[i];
    return 0;
}
/* The PLL's multiplier of the 19.2 MHz crystal: L with the two calibration values, and a 16-bit fraction. */
static inline uint32_t niobe_video_pll_l(uint32_t mhz) {return mhz * 10 / 192 | 0x44440000u;}
static inline uint32_t niobe_video_pll_alpha(uint32_t mhz) {return (uint32_t)(((uint64_t)(mhz * 10 % 192) << 16) / 192);}

struct niobe_video_io {
    void *context;
    uint32_t (*read)(void *context, unsigned window, uint32_t offset);
    void (*write)(void *context, unsigned window, uint32_t offset, uint32_t value);   /* completes the store */
    void (*delay_us)(void *context, unsigned us);
};
struct niobe_video_cc {
    const struct niobe_video_io *io;
    uint32_t mhz;
    bool prepared, controller, core;
    const char *step;       /* the step that failed, with the register's value */
    uint32_t value;
    unsigned refused;       /* accesses outside the list: a mistake in this file */
};

static inline uint32_t nv_rd(struct niobe_video_cc *c, unsigned window, uint32_t offset)
{
    if (!niobe_video_known(window, offset, false)) {c->refused++; return 0;}
    return c->io->read(c->io->context, window, offset);
}
static inline void nv_wr(struct niobe_video_cc *c, unsigned window, uint32_t offset, uint32_t value)
{
    if (!niobe_video_known(window, offset, true)) {c->refused++; return;}
    c->io->write(c->io->context, window, offset, value);
}
static inline void nv_update(struct niobe_video_cc *c, unsigned window, uint32_t offset, uint32_t clear, uint32_t set)
{
    nv_wr(c, window, offset, (nv_rd(c, window, offset) & ~clear) | set);
}
static inline bool nv_wait(struct niobe_video_cc *c, unsigned window, uint32_t offset, uint32_t mask, uint32_t value, unsigned us)
{
    for (unsigned i = 0; i < us; ++i) {
        if ((nv_rd(c, window, offset) & mask) == value) return true;
        c->io->delay_us(c->io->context, 1);
    }
    return (nv_rd(c, window, offset) & mask) == value;
}
static inline bool nv_fail(struct niobe_video_cc *c, const char *step, unsigned window, uint32_t offset)
{
    c->step = step;
    c->value = nv_rd(c, window, offset);
    return false;
}

static inline bool nv_domain(struct niobe_video_cc *c, uint32_t gdsc, bool on)
{
    nv_update(c, NIOBE_VIDEO_CC, gdsc, NV_GDSC_COLLAPSE, on ? 0 : NV_GDSC_COLLAPSE);
    c->io->delay_us(c->io->context, 1);
    if (!nv_wait(c, NIOBE_VIDEO_CC, gdsc + 4, on ? NV_GDSC_UP : NV_GDSC_DOWN, on ? NV_GDSC_UP : NV_GDSC_DOWN, 2000)) return false;
    if (on) nv_update(c, NIOBE_VIDEO_CC, gdsc, 0, NV_GDSC_RETAIN);
    c->io->delay_us(c->io->context, 2);
    return true;
}
/* The root clock: held on while its source changes. Source 1 is PLL0, 0 the crystal. */
static inline bool nv_root(struct niobe_video_cc *c, uint32_t source)
{
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_RCG, 0, 2);
    bool ok = nv_wait(c, NIOBE_VIDEO_CC, NV_MVS0_RCG, NV_CLK_OFF, 0, 500);
    if (ok) {
        nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_RCG + 4, 0x1f | 7u << 8 | 3u << 12 | 1u << 20, 1 | source << 8 | 1u << 20);   /* undivided, hardware clock control */
        nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_RCG, 0, 1);
        ok = nv_wait(c, NIOBE_VIDEO_CC, NV_MVS0_RCG, 1, 0, 500);
    }
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_RCG, 2, 0);
    return ok;
}
static inline bool nv_pll_running(struct niobe_video_cc *c)
{
    return (nv_rd(c, NIOBE_VIDEO_CC, NV_PLL_OPMODE) & 1) && (nv_rd(c, NIOBE_VIDEO_CC, NV_PLL_MODE) & NV_PLL_OUT);
}

/* The two bus clocks that let the CPUs reach videocc at all. Android leaves them on for good; so does this. */
static inline bool niobe_video_reachable(struct niobe_video_cc *c)
{
    return nv_rd(c, NIOBE_VIDEO_GCC, NV_GCC_AHB) & nv_rd(c, NIOBE_VIDEO_GCC, NV_GCC_XO) & NV_CLK_ON;
}
/* Once: the always-on clocks, PLL0 set up for `mhz` and in standby, both power domains under software control. Refuses a PLL that already
 * runs: then somebody else uses this block. The rails must be at the rate's levels, and stay there. */
static inline bool niobe_video_prepare(struct niobe_video_cc *c, uint32_t mhz)
{
    static const struct {uint32_t offset, value;} setup[] = {   /* videocc video_cc_pll0_config; its zero values are not written */
        {NV_PLL_CONFIG, 0x20485699}, {NV_PLL_CONFIG1, 0x00182261}, {NV_PLL_CONFIG2, 0x82aa299c}, {NV_PLL_USER1, 0x00000005},
        {NV_PLL_TEST1, 0x00000003}, {NV_PLL_TEST2, 0x00009000}, {NV_PLL_TEST3, 0x00000034},
    };
    if (c->prepared) return c->mhz == mhz;
    if (!niobe_video_rate(mhz)) {c->step = "rate"; c->value = mhz; return false;}
    nv_update(c, NIOBE_VIDEO_GCC, NV_GCC_AHB, 0, NV_CLK_ON);
    nv_update(c, NIOBE_VIDEO_GCC, NV_GCC_XO, 0, NV_CLK_ON);
    c->io->delay_us(c->io->context, 10);
    if (nv_pll_running(c) || (nv_rd(c, NIOBE_VIDEO_CC, NV_PLL_USER) & NV_PLL_VOTED)) return nv_fail(c, "PLL0 in use", NIOBE_VIDEO_CC, NV_PLL_MODE);
    /* In reset first: the PLL takes L and the fraction when it leaves reset, whatever the boot firmware had set. */
    nv_update(c, NIOBE_VIDEO_CC, NV_PLL_MODE, NV_PLL_OUT | NV_PLL_RESET_N, 0);
    nv_update(c, NIOBE_VIDEO_CC, NV_PLL_USER, 0, 7);           /* its three outputs */
    nv_wr(c, NIOBE_VIDEO_CC, NV_PLL_L, niobe_video_pll_l(mhz));
    nv_wr(c, NIOBE_VIDEO_CC, NV_PLL_ALPHA, niobe_video_pll_alpha(mhz));
    for (unsigned i = 0; i < sizeof setup / sizeof setup[0]; ++i) nv_wr(c, NIOBE_VIDEO_CC, setup[i].offset, setup[i].value);
    nv_wr(c, NIOBE_VIDEO_CC, NV_PLL_OPMODE, 0);
    nv_update(c, NIOBE_VIDEO_CC, NV_PLL_MODE, 0, NV_PLL_RESET_N);
    nv_update(c, NIOBE_VIDEO_CC, NV_AHB, 0, NV_CLK_ON);
    nv_update(c, NIOBE_VIDEO_CC, NV_SLEEP, 0, NV_CLK_ON);
    nv_update(c, NIOBE_VIDEO_CC, NV_XO, 0, NV_CLK_ON);
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0C_GDSC, NV_GDSC_HW | NV_GDSC_OVERRIDE, 0);
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_GDSC, NV_GDSC_HW | NV_GDSC_OVERRIDE, 0);
    c->mhz = mhz;
    c->prepared = true;
    return true;
}
/* The controller half (MVS0C) off: what the VPU's own registers need of clocks and power. */
static inline void niobe_video_controller_off(struct niobe_video_cc *c)
{
    if (!c->prepared || c->core) return;
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0C_CLK, NV_CLK_ON, 0);
    nv_wait(c, NIOBE_VIDEO_CC, NV_MVS0C_CLK, NV_CLK_OFF, NV_CLK_OFF, 200);
    nv_update(c, NIOBE_VIDEO_GCC, NV_GCC_AXI0, NV_CLK_ON, 0);
    if (nv_pll_running(c)) {
        nv_root(c, 0);
        nv_update(c, NIOBE_VIDEO_CC, NV_PLL_MODE, NV_PLL_OUT, 0);
    }
    nv_wr(c, NIOBE_VIDEO_CC, NV_PLL_OPMODE, 0);
    if (!nv_domain(c, NV_MVS0C_GDSC, false)) nv_fail(c, "MVS0C off", NIOBE_VIDEO_CC, NV_MVS0C_GDSC + 4);
    c->controller = false;
}
/* Its order is the vendor's: domain, bus clock, controller clock with the PLL and the root under it. The device tree names no reset, so
 * none is pulsed (Linux pulses the bus clock's on SM8550). */
static inline bool niobe_video_controller_on(struct niobe_video_cc *c)
{
    if (!c->prepared) return false;
    if (c->controller) return true;
    if (!nv_domain(c, NV_MVS0C_GDSC, true)) nv_fail(c, "MVS0C domain", NIOBE_VIDEO_CC, NV_MVS0C_GDSC + 4);
    else {
        nv_update(c, NIOBE_VIDEO_GCC, NV_GCC_AXI0, 0, NV_CLK_ON);
        nv_update(c, NIOBE_VIDEO_CC, NV_PLL_MODE, 0, NV_PLL_RESET_N);
        nv_wr(c, NIOBE_VIDEO_CC, NV_PLL_OPMODE, 1);
        if (!nv_wait(c, NIOBE_VIDEO_CC, NV_PLL_MODE, NV_PLL_LOCKED, NV_PLL_LOCKED, 200)) nv_fail(c, "PLL0 lock", NIOBE_VIDEO_CC, NV_PLL_MODE);
        else {
            nv_update(c, NIOBE_VIDEO_CC, NV_PLL_MODE, 0, NV_PLL_OUT);
            if (!nv_root(c, 1)) nv_fail(c, "MVS0 root", NIOBE_VIDEO_CC, NV_MVS0_RCG);
            else {
                nv_update(c, NIOBE_VIDEO_CC, NV_MVS0C_CLK, 0, NV_CLK_ON);
                if (nv_wait(c, NIOBE_VIDEO_CC, NV_MVS0C_CLK, NV_CLK_OFF, 0, 200)) return c->controller = true;
                nv_fail(c, "MVS0C clock", NIOBE_VIDEO_CC, NV_MVS0C_CLK);
            }
        }
    }
    const char *step = c->step;
    const uint32_t value = c->value;
    niobe_video_controller_off(c);
    c->step = step;
    c->value = value;
    return false;
}
/* The core's domain handed to the firmware, which switches it between pictures, or taken back. */
static inline bool niobe_video_core_by_firmware(struct niobe_video_cc *c, bool firmware)
{
    if (!c->core) return false;
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_GDSC, firmware ? 0 : NV_GDSC_HW, firmware ? NV_GDSC_HW : 0);
    c->io->delay_us(c->io->context, 1);
    if (!firmware && !nv_wait(c, NIOBE_VIDEO_CC, NV_MVS0_GDSC + 4, NV_GDSC_UP, NV_GDSC_UP, 2000))
        return nv_fail(c, "MVS0 back", NIOBE_VIDEO_CC, NV_MVS0_GDSC + 4);
    return true;
}
/* The core half (MVS0), which decodes and encodes. */
static inline void niobe_video_core_off(struct niobe_video_cc *c)
{
    if (!c->controller) return;
    if (c->core) niobe_video_core_by_firmware(c, false);
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_CLK, NV_CLK_ON, 0);
    if (!nv_domain(c, NV_MVS0_GDSC, false)) nv_fail(c, "MVS0 off", NIOBE_VIDEO_CC, NV_MVS0_GDSC + 4);
    c->core = false;
}
static inline bool niobe_video_core_on(struct niobe_video_cc *c)
{
    if (!c->controller) return false;
    if (c->core) return true;
    if (!nv_domain(c, NV_MVS0_GDSC, true)) {
        nv_fail(c, "MVS0 domain", NIOBE_VIDEO_CC, NV_MVS0_GDSC + 4);
        const uint32_t value = c->value;
        niobe_video_core_off(c);
        c->step = "MVS0 domain";
        c->value = value;
        return false;
    }
    nv_update(c, NIOBE_VIDEO_CC, NV_MVS0_CLK, 0, NV_CLK_ON);   /* its state is a vote of several: the vendor does not wait either */
    return c->core = true;
}
#endif
