/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host checks of the VPU's clock and power sequences (NiobeVideo.h) against a model of the registers; run by scripts/check-video-host.py. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../NiobeVideo.h"

static int checks;
#define CHECK(x) do {++checks; if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);}} while (0)

/* The model: a register answers only while what it hangs on has its clock, and each step checks that the ones before it were made. */
struct model {
    uint32_t gcc[0x40], cc[0x8200 / 4];
    int no_lock, no_c, no_core, no_root, no_clock;    /* faults */
    unsigned writes, us;
    bool rails;
    bool sleep_seen;
};
static struct model m;
static uint32_t *slot(unsigned window, uint32_t offset)
{
    CHECK(!(offset & 3));
    if (window == NIOBE_VIDEO_GCC) {CHECK(offset >= 0x32000 && offset < 0x32100); return &m.gcc[(offset - 0x32000) / 4];}
    CHECK(window == NIOBE_VIDEO_CC && offset < sizeof m.cc);
    CHECK((m.gcc[1] & 1) && (m.gcc[0xc] & 1));                              /* the bus clocks: without them the access hangs */
    CHECK(offset != 0x8140);                                                /* SM8550's sleep clock: not a niobe register */
    CHECK(offset < 0x1000 || offset >= 0x8000);                             /* PLL1 */
    CHECK(offset != 0x8018 && offset != 0x801c && offset != 0x8078 && offset != 0x80cc && offset != 0x80e0);   /* MVS1 */
    CHECK(offset != 0x8120);                                                /* a domain the device tree disables */
    return &m.cc[offset / 4];
}
static bool up(uint32_t gdsc) {return m.cc[(gdsc + 4) / 4] & NV_GDSC_UP;}
static bool running(void) {return (m.cc[NV_PLL_OPMODE / 4] & 1) && (m.cc[0] & NV_PLL_LOCKED);}
static uint32_t model_read(void *context, unsigned window, uint32_t offset) {CHECK(context == &m); return *slot(window, offset);}
static void model_write(void *context, unsigned window, uint32_t offset, uint32_t value)
{
    CHECK(context == &m);
    uint32_t *r = slot(window, offset);
    const uint32_t before = *r;
    ++m.writes;
    *r = value;
    if (window == NIOBE_VIDEO_GCC) return;
    switch (offset) {
    case NV_PLL_MODE:
        *r = (value & ~NV_PLL_LOCKED) | (before & NV_PLL_LOCKED);
        if ((value & NV_PLL_RESET_N) && !(before & NV_PLL_RESET_N)) CHECK((m.cc[NV_PLL_L / 4] & 0xffff0000u) == 0x44440000u && m.cc[NV_PLL_CONFIG / 4] == 0x20485699);
        if (!(value & NV_PLL_RESET_N)) *r &= ~NV_PLL_LOCKED;
        if ((value & NV_PLL_OUT) && !(before & NV_PLL_OUT)) CHECK(running());
        break;
    case NV_PLL_OPMODE:
        if (value & 1) {CHECK(m.rails && (m.cc[0] & NV_PLL_RESET_N)); if (!m.no_lock) m.cc[0] |= NV_PLL_LOCKED;}
        else m.cc[0] &= ~NV_PLL_LOCKED;
        break;
    case NV_PLL_L: case NV_PLL_ALPHA: CHECK(!(m.cc[0] & NV_PLL_RESET_N)); break;
    case NV_MVS0_RCG:
        CHECK(!(value & 1) || (value & 2) || (before & 1));                                /* a new source only while held on */
        *r = value & 3;
        if (value & 1) {
            if ((m.cc[NV_MVS0_RCG / 4 + 1] >> 8 & 7) == 1) CHECK(running() && (m.cc[0] & NV_PLL_OUT));
            if (!m.no_root) *r &= ~1u;
        }
        break;
    case NV_MVS0C_GDSC: case NV_MVS0_GDSC: {
        const bool on = !(value & NV_GDSC_COLLAPSE), core = offset == NV_MVS0_GDSC;
        CHECK(m.rails && !(value & NV_GDSC_OVERRIDE));
        if (core && on) CHECK(up(NV_MVS0C_GDSC));                           /* its supply */
        if (!core && !on) CHECK(!up(NV_MVS0_GDSC));
        if (!on) CHECK(!(m.cc[(core ? NV_MVS0_CLK : NV_MVS0C_CLK) / 4] & 1));   /* the clock goes first */
        if (!on || !(core ? m.no_core : m.no_c)) m.cc[offset / 4 + 1] = on ? NV_GDSC_UP : NV_GDSC_DOWN;
        break;
    }
    case NV_MVS0C_CLK:
        if (value & 1) CHECK(up(NV_MVS0C_GDSC) && (m.gcc[6] & 1) && running());
        *r = (value & 1) && !m.no_clock ? value & ~NV_CLK_OFF : value | NV_CLK_OFF;
        break;
    case NV_MVS0_CLK:
        if (value & 1) CHECK(up(NV_MVS0_GDSC) && !(m.cc[NV_MVS0C_CLK / 4] & NV_CLK_OFF));
        break;
    case NV_SLEEP: m.sleep_seen = value & 1; break;
    default: break;
    }
}
static void model_delay(void *context, unsigned us) {CHECK(context == &m); m.us += us;}
static const struct niobe_video_io io = {&m, model_read, model_write, model_delay};
static struct niobe_video_cc fresh(void)
{
    memset(&m, 0, sizeof m);
    m.rails = true;
    m.gcc[1] = m.gcc[0xc] = 1;
    m.cc[NV_MVS0C_CLK / 4] = NV_CLK_OFF;
    m.cc[NV_MVS0C_GDSC / 4] = m.cc[NV_MVS0_GDSC / 4] = NV_GDSC_COLLAPSE | NV_GDSC_HW;
    m.cc[NV_MVS0C_GDSC / 4 + 1] = m.cc[NV_MVS0_GDSC / 4 + 1] = NV_GDSC_DOWN;
    return (struct niobe_video_cc){.io = &io};
}
static bool dark(void) {return !up(NV_MVS0C_GDSC) && !up(NV_MVS0_GDSC) && !running() && !(m.gcc[6] & 1) && (m.cc[NV_MVS0C_CLK / 4] & NV_CLK_OFF);}

static void numbers(void)
{
    CHECK(niobe_video_pll_l(504) == 0x4444001a && niobe_video_pll_alpha(504) == 0x4000);   /* video_cc_pll0_config itself */
    CHECK(niobe_video_pll_l(840) == 0x4444002b && niobe_video_pll_alpha(840) == 0xc000);   /* video_cc_pll1_config, as a second sample */
    CHECK(niobe_video_pll_l(1014) == 0x44440034 && niobe_video_pll_alpha(1014) == 0xd000);
    for (unsigned i = 0; i < sizeof kNiobeVideoRates / sizeof kNiobeVideoRates[0]; ++i) {
        const struct niobe_video_rate *r = &kNiobeVideoRates[i];
        const double hz = 19.2e6 * ((niobe_video_pll_l(r->mhz) & 0xffff) + niobe_video_pll_alpha(r->mhz) / 65536.0);
        CHECK(hz > r->mhz * 1e6 - 500 && hz <= r->mhz * 1e6);
        CHECK(niobe_video_rate(r->mhz) == r && r->mxc >= r->mmcx);
        if (i) CHECK(r->mhz > r[-1].mhz && r->mmcx > r[-1].mmcx && r->mxc >= r[-1].mxc);
    }
    CHECK(!niobe_video_rate(1000));
    CHECK(!niobe_video_known(NIOBE_VIDEO_CC, 0x8140, false) && !niobe_video_known(NIOBE_VIDEO_CC, 0x1000, false));
    CHECK(niobe_video_known(NIOBE_VIDEO_CC, 0x8150, true) && !niobe_video_known(NIOBE_VIDEO_CC, 0x80c4, true));
    CHECK(!niobe_video_known(NIOBE_VIDEO_GCC, 0x8150, false) && !niobe_video_known(NIOBE_VIDEO_GCC, 0x32024, false));
}

static void cycle(void)
{
    struct niobe_video_cc c = fresh();
    m.gcc[1] = m.gcc[0xc] = 0;
    CHECK(!niobe_video_reachable(&c) && !m.writes);
    CHECK(!niobe_video_controller_on(&c) && !niobe_video_core_on(&c) && !m.writes);        /* nothing out of order */
    CHECK(!niobe_video_prepare(&c, 1000) && !m.writes);
    CHECK(niobe_video_prepare(&c, 1014) && niobe_video_reachable(&c) && m.sleep_seen && dark());
    CHECK(niobe_video_prepare(&c, 1014) && !niobe_video_prepare(&c, 720));
    for (int round = 0; round < 3; ++round) {
        CHECK(niobe_video_controller_on(&c) && niobe_video_controller_on(&c) && !up(NV_MVS0_GDSC));
        CHECK((m.cc[NV_MVS0_RCG / 4 + 1] & 0x1007ff) == 0x100101);
        CHECK(niobe_video_core_on(&c) && niobe_video_core_on(&c) && (m.cc[NV_MVS0_GDSC / 4] & NV_GDSC_RETAIN));
        niobe_video_controller_off(&c);                                                     /* refused under a running core */
        CHECK(c.controller && up(NV_MVS0C_GDSC));
        CHECK(niobe_video_core_by_firmware(&c, true) && (m.cc[NV_MVS0_GDSC / 4] & NV_GDSC_HW));
        if (round) CHECK(niobe_video_core_by_firmware(&c, false) && !(m.cc[NV_MVS0_GDSC / 4] & NV_GDSC_HW));
        niobe_video_core_off(&c);                                                           /* takes it back itself */
        CHECK(!(m.cc[NV_MVS0_GDSC / 4] & NV_GDSC_HW));
        CHECK(!up(NV_MVS0_GDSC) && up(NV_MVS0C_GDSC));
        niobe_video_controller_off(&c);
        CHECK(dark() && (m.gcc[1] & 1) && (m.gcc[0xc] & 1));                                /* the bus clocks stay */
    }
    CHECK(!c.refused && !strcmp(c.step, "rate"));                                           /* from the one bad rate above */
}

static void faults(void)
{
    struct niobe_video_cc c = fresh();
    m.cc[0] = NV_PLL_OUT | NV_PLL_RESET_N | NV_PLL_LOCKED; m.cc[NV_PLL_OPMODE / 4] = 1;     /* somebody runs the PLL */
    CHECK(!niobe_video_prepare(&c, 1014) && !strcmp(c.step, "PLL0 in use") && running() && !c.prepared);
    c = fresh(); m.no_lock = 1;
    CHECK(niobe_video_prepare(&c, 504) && !niobe_video_controller_on(&c) && !strcmp(c.step, "PLL0 lock") && dark());
    c = fresh(); m.no_c = 1;
    CHECK(niobe_video_prepare(&c, 504) && !niobe_video_controller_on(&c) && !strcmp(c.step, "MVS0C domain") && dark() && m.us < 10000);
    c = fresh(); m.no_root = 1;
    CHECK(niobe_video_prepare(&c, 504) && !niobe_video_controller_on(&c) && !strcmp(c.step, "MVS0 root") && dark());
    c = fresh(); m.no_clock = 1;
    CHECK(niobe_video_prepare(&c, 504) && !niobe_video_controller_on(&c) && !strcmp(c.step, "MVS0C clock") && c.value & NV_CLK_OFF && dark());
    c = fresh(); m.no_core = 1;
    CHECK(niobe_video_prepare(&c, 504) && niobe_video_controller_on(&c) && !niobe_video_core_on(&c) && !strcmp(c.step, "MVS0 domain"));
    niobe_video_controller_off(&c);
    CHECK(dark() && !c.refused);
}

int main(void)
{
    numbers();
    cycle();
    faults();
    printf("PASS: %d checks of the VPU's clocks and power domains\n", checks);
    return 0;
}
