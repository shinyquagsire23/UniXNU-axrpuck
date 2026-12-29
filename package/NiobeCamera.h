/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The part of niobe's camera block (Titan 736) that the DisplayPort input needs: its power domain, two PLLs and clocks, and the I2C controller
 * CCI0, behind which the LT7911UXC bridge sits. Over register callbacks, so that scripts/check-dpin-host.py tests this file as the kernel
 * builds it (AxrpuckDpInCamera.cpp).
 *
 * Every value has a source for this chip; DP_INPUT.md has the details:
 *   DT       the puck's live Android device tree: qcom,cci0, clock-controller@ade0000, qcom,gdsc@adf32bc (its reg: 0xadf4024), qcom,ife-lite9
 *   camcc    the tables of the puck's own camcc-niobe.ko: offsets, dividers, PLL settings, and the clocks its probe leaves on
 *   gcc      the same of gcc-niobe.ko
 *   pinctrl  pinctrl-niobe.ko: gpio82 and gpio83 are cci0_i2c_sda0 and _scl0 as function 1
 * The queue format of the I2C controller is that of UniXNU's QcomCamera (BSD, drivers/QcomCamera/src/QcomCamCci.c).
 *
 * An offset outside kNiobeCameraKnown is never touched: a read of an unlisted register resets this SoC. */
#ifndef NIOBE_CAMERA_H
#define NIOBE_CAMERA_H
#include <stdbool.h>
#include <stdint.h>

#define NIOBE_CAMCC_BASE 0x0ade0000ull     /* DT reg */
#define NIOBE_CAMCC_BYTES 0x00020000ull
#define NIOBE_CCI0_BASE 0x0ac15000ull      /* DT reg */
#define NIOBE_CCI0_BYTES 0x00001000ull
#define NIOBE_CCI0_SDA 82u
#define NIOBE_CCI0_SCL 83u

enum {NIOBE_CAM_GCC, NIOBE_CAM_CC, NIOBE_CAM_CCI, NIOBE_CAM_PHY, NIOBE_CAM_LITE};     /* the last two: NiobeCameraReceiver.h */
enum {
    /* gcc: the first and the last are the two its probe leaves on for good */
    NC_GCC_AHB = 0x26004, NC_GCC_HF_AXI = 0x26010, NC_GCC_SF_AXI = 0x26014, NC_GCC_XO = 0x26020,
    /* camcc: the clocks its probe leaves on */
    NC_XO = 0x14054, NC_SLEEP = 0x14070, NC_GDSC_CLK = 0x1407c, NC_DRV = 0x14080,
    NC_TITAN_GDSC = 0x14024,
    NC_PLL0 = 0x0000, NC_PLL5 = 0x5000,
    /* roots */
    NC_SLOW_AHB_RCG = 0x10034, NC_FAST_AHB_RCG = 0x10018, NC_CPHY_RX_RCG = 0x1104c, NC_CCI0_RCG = 0x130c4, NC_AXI_RT_RCG = 0x131a8,
    NC_LITE_RCG = 0x13000, NC_LITE_CSID_RCG = 0x13028, NC_PHYTIMER_RCG = 0x15150,
    /* branches */
    NC_CORE_AHB = 0x14038, NC_CPAS_AHB = 0x1316c, NC_CPAS_FAST_AHB = 0x13178, NC_AXI_RT = 0x131c0, NC_CAMNOC_AHB = 0x131dc,
    NC_CAMNOC_DCD_XO = 0x131e0, NC_CAMNOC_XO = 0x131e4, NC_CCI0 = 0x130dc,
    NC_LITE = 0x13018, NC_CPAS_LITE = 0x13024, NC_LITE_CSID = 0x13040, NC_LITE_CPHY_RX = 0x1304c, NC_LITE_AHB = 0x13050,
    NC_PHYTIMER = 0x15168, NC_CSIPHY0 = 0x1516c,
    /* a PLL's registers, Lucid OLE layout */
    NC_PLL_MODE = 0x00, NC_PLL_OPMODE = 0x04, NC_PLL_L = 0x10, NC_PLL_ALPHA = 0x14, NC_PLL_USER = 0x18, NC_PLL_USER1 = 0x1c, NC_PLL_CONFIG = 0x20,
    NC_PLL_CONFIG1 = 0x24, NC_PLL_CONFIG2 = 0x28, NC_PLL_TEST1 = 0x30, NC_PLL_TEST2 = 0x34, NC_PLL_TEST3 = 0x38, NC_PLL_BYTES = 0x3c,
    /* CCI */
    NC_CCI_VERSION = 0x000, NC_CCI_RESET = 0x004, NC_CCI_START = 0x008, NC_CCI_HALT = 0x034, NC_CCI_SCL = 0x100, NC_CCI_SDA0 = 0x104,
    NC_CCI_SDA1 = 0x108, NC_CCI_SDA2 = 0x10c, NC_CCI_MISC = 0x110, NC_CCI_DATA = 0x118, NC_CCI_LEVEL = 0x11c,
    NC_CCI_Q0 = 0x300, NC_CCI_Q1 = 0x400,      /* master 0's queues: +0 words to run, +4 words loaded, +0x10 load */
    NC_CCI_IRQ_GLOBAL = 0xc00, NC_CCI_IRQ_MASK = 0xc04, NC_CCI_IRQ_CLEAR = 0xc08, NC_CCI_IRQ = 0xc0c,
};
#define NC_ON 1u
#define NC_OFF (1u << 31)
#define NC_PLL_LOCKED (1u << 31)

static inline bool niobe_camera_known(unsigned window, uint32_t offset)
{
    static const uint32_t gcc[] = {NC_GCC_AHB, NC_GCC_HF_AXI, NC_GCC_SF_AXI, NC_GCC_XO};
    static const uint32_t cc[] = {
        NC_XO, NC_SLEEP, NC_GDSC_CLK, NC_DRV, NC_TITAN_GDSC, NC_TITAN_GDSC + 4,
        NC_SLOW_AHB_RCG, NC_SLOW_AHB_RCG + 4, NC_FAST_AHB_RCG, NC_FAST_AHB_RCG + 4, NC_CPHY_RX_RCG, NC_CPHY_RX_RCG + 4,
        NC_CCI0_RCG, NC_CCI0_RCG + 4, NC_AXI_RT_RCG, NC_AXI_RT_RCG + 4, NC_LITE_RCG, NC_LITE_RCG + 4,
        NC_LITE_CSID_RCG, NC_LITE_CSID_RCG + 4, NC_PHYTIMER_RCG, NC_PHYTIMER_RCG + 4,
        NC_CORE_AHB, NC_CPAS_AHB, NC_CPAS_FAST_AHB, NC_AXI_RT, NC_CAMNOC_AHB, NC_CAMNOC_DCD_XO, NC_CAMNOC_XO, NC_CCI0,
        NC_LITE, NC_CPAS_LITE, NC_LITE_CSID, NC_LITE_CPHY_RX, NC_LITE_AHB, NC_PHYTIMER, NC_CSIPHY0,
    };
    static const uint32_t cci[] = {
        NC_CCI_VERSION, NC_CCI_RESET, NC_CCI_START, NC_CCI_HALT, NC_CCI_SCL, NC_CCI_SDA0, NC_CCI_SDA1, NC_CCI_SDA2, NC_CCI_MISC, NC_CCI_DATA,
        NC_CCI_LEVEL, NC_CCI_Q0, NC_CCI_Q0 + 4, NC_CCI_Q0 + 0x10, NC_CCI_Q1, NC_CCI_Q1 + 4, NC_CCI_Q1 + 0x10,
        NC_CCI_IRQ_GLOBAL, NC_CCI_IRQ_MASK, NC_CCI_IRQ_CLEAR, NC_CCI_IRQ,
    };
    const uint32_t *list = window == NIOBE_CAM_GCC ? gcc : window == NIOBE_CAM_CC ? cc : cci;
    const unsigned count = window == NIOBE_CAM_GCC ? sizeof gcc / 4 : window == NIOBE_CAM_CC ? sizeof cc / 4 : window == NIOBE_CAM_CCI ? sizeof cci / 4 : 0;
    for (unsigned i = 0; i < count; ++i) if (list[i] == offset) return true;
    if (window != NIOBE_CAM_CC || offset & 3) return false;
    const uint32_t pll = offset >= NC_PLL5 ? offset - NC_PLL5 : offset;
    return pll < NC_PLL_BYTES && pll != 0x08 && pll != 0x0c && pll != 0x2c;
}

struct niobe_camera_io {
    void *context;
    uint32_t (*read)(void *context, unsigned window, uint32_t offset);
    void (*write)(void *context, unsigned window, uint32_t offset, uint32_t value);   /* completes the store */
    void (*delay_us)(void *context, unsigned us);
};
struct niobe_camera {
    const struct niobe_camera_io *io;
    bool on;
    const char *step;       /* the step that failed, with the register's value */
    uint32_t value;
    unsigned refused;       /* accesses outside the list: a mistake in this file */
};

static inline uint32_t nc_rd(struct niobe_camera *c, unsigned window, uint32_t offset)
{
    if (!niobe_camera_known(window, offset)) {c->refused++; return 0;}
    return c->io->read(c->io->context, window, offset);
}
static inline void nc_wr(struct niobe_camera *c, unsigned window, uint32_t offset, uint32_t value)
{
    if (!niobe_camera_known(window, offset)) {c->refused++; return;}
    c->io->write(c->io->context, window, offset, value);
}
static inline void nc_update(struct niobe_camera *c, unsigned window, uint32_t offset, uint32_t clear, uint32_t set)
{
    nc_wr(c, window, offset, (nc_rd(c, window, offset) & ~clear) | set);
}
static inline bool nc_wait(struct niobe_camera *c, unsigned window, uint32_t offset, uint32_t mask, uint32_t value, unsigned us)
{
    for (unsigned i = 0; i < us; ++i) {
        if ((nc_rd(c, window, offset) & mask) == value) return true;
        c->io->delay_us(c->io->context, 1);
    }
    return (nc_rd(c, window, offset) & mask) == value;
}
static inline bool nc_fail(struct niobe_camera *c, const char *step, unsigned window, uint32_t offset)
{
    c->step = step;
    c->value = nc_rd(c, window, offset);
    return false;
}

/* camcc cam_cc_pll0_config and cam_cc_pll5_config: both 1200 MHz (62.5 times the crystal's 19.2), different only in the USER word. */
static inline bool nc_pll(struct niobe_camera *c, uint32_t pll, uint32_t user)
{
    static const struct {uint32_t offset, value;} setup[] = {
        {NC_PLL_L, 0x4444003e}, {NC_PLL_ALPHA, 0x8000}, {NC_PLL_CONFIG, 0x20485699}, {NC_PLL_CONFIG1, 0x00182261}, {NC_PLL_CONFIG2, 0x82aa299c},
        {NC_PLL_USER1, 0x00000005}, {NC_PLL_TEST1, 0x00000003}, {NC_PLL_TEST2, 0x00009000}, {NC_PLL_TEST3, 0x00000034},
    };
    nc_update(c, NIOBE_CAM_CC, pll + NC_PLL_MODE, 1 | 4, 0);
    nc_wr(c, NIOBE_CAM_CC, pll + NC_PLL_OPMODE, 0);
    for (unsigned i = 0; i < sizeof setup / sizeof setup[0]; ++i) nc_wr(c, NIOBE_CAM_CC, pll + setup[i].offset, setup[i].value);
    nc_wr(c, NIOBE_CAM_CC, pll + NC_PLL_USER, user | 7);        /* its outputs */
    nc_update(c, NIOBE_CAM_CC, pll + NC_PLL_MODE, 0, 4);
    c->io->delay_us(c->io->context, 10);
    nc_wr(c, NIOBE_CAM_CC, pll + NC_PLL_OPMODE, 1);
    if (!nc_wait(c, NIOBE_CAM_CC, pll + NC_PLL_MODE, NC_PLL_LOCKED, NC_PLL_LOCKED, 1500)) return nc_fail(c, "PLL lock", NIOBE_CAM_CC, pll + NC_PLL_MODE);
    nc_update(c, NIOBE_CAM_CC, pll + NC_PLL_MODE, 0, 1);
    return true;
}
static inline bool nc_root(struct niobe_camera *c, uint32_t root, uint32_t source, uint32_t divider)
{
    nc_update(c, NIOBE_CAM_CC, root, 0, 2);
    bool ok = nc_wait(c, NIOBE_CAM_CC, root, NC_OFF, 0, 500);
    if (ok) {
        nc_wr(c, NIOBE_CAM_CC, root + 4, source << 8 | divider);
        nc_update(c, NIOBE_CAM_CC, root, 0, 1);
        ok = nc_wait(c, NIOBE_CAM_CC, root, 1, 0, 500);
    }
    nc_update(c, NIOBE_CAM_CC, root, 2, 0);
    return ok ? true : nc_fail(c, "root", NIOBE_CAM_CC, root);
}
static const uint32_t kNiobeCameraBranches[] = {
    NC_CORE_AHB, NC_CAMNOC_XO, NC_CAMNOC_DCD_XO, NC_CPAS_AHB, NC_CPAS_FAST_AHB, NC_CAMNOC_AHB, NC_AXI_RT, NC_CCI0,
    NC_LITE_AHB, NC_LITE_CSID, NC_LITE_CPHY_RX, NC_LITE, NC_CPAS_LITE, NC_PHYTIMER, NC_CSIPHY0,
};
enum {NIOBE_CAMERA_BRANCHES = sizeof kNiobeCameraBranches / sizeof kNiobeCameraBranches[0]};

/* Once, and on until the next reset: UniXNU's camera driver for the sister chip found that taking the domain down with traffic pending resets
 * the SoC. After a failure everything stays as it is, for the log. The rails (MMCX, MXC) and the bus vote MM1 must be there. The rates are those of the level Android calls svs, twice what 1080p60 needs. */
static inline bool niobe_camera_on(struct niobe_camera *c)
{
    static const struct {uint32_t root, source, divider;} roots[] = {   /* source 1: PLL0, 2: its half, 3: its third, 5: PLL5 */
        {NC_SLOW_AHB_RCG, 2, 14},       /* 80 MHz */
        {NC_FAST_AHB_RCG, 2, 5},        /* 200 */
        {NC_AXI_RT_RCG, 2, 3},          /* 300 */
        {NC_CCI0_RCG, 2, 31},           /* 37.5 */
        {NC_CPHY_RX_RCG, 1, 5},         /* 400 */
        {NC_LITE_CSID_RCG, 1, 5},       /* 400 */
        {NC_LITE_RCG, 5, 5},            /* 400 */
        {NC_PHYTIMER_RCG, 3, 1},        /* 400 */
    };
    if (c->on) return true;
    c->step = 0;
    nc_update(c, NIOBE_CAM_GCC, NC_GCC_AHB, 0, NC_ON);
    nc_update(c, NIOBE_CAM_GCC, NC_GCC_XO, 0, NC_ON);
    c->io->delay_us(c->io->context, 10);
    nc_update(c, NIOBE_CAM_CC, NC_DRV, 0, NC_ON);
    nc_update(c, NIOBE_CAM_CC, NC_GDSC_CLK, 0, NC_ON);
    nc_update(c, NIOBE_CAM_CC, NC_XO, 0, NC_ON);
    nc_update(c, NIOBE_CAM_CC, NC_SLEEP, 0, NC_ON);
    bool ok = true;
    nc_update(c, NIOBE_CAM_CC, NC_TITAN_GDSC, 1 | 2 | 4, 0);
    if (!nc_wait(c, NIOBE_CAM_CC, NC_TITAN_GDSC + 4, 1u << 16, 1u << 16, 2000)) ok = nc_fail(c, "titan domain", NIOBE_CAM_CC, NC_TITAN_GDSC + 4);
    if (ok) {
        nc_update(c, NIOBE_CAM_CC, NC_TITAN_GDSC, 0, 1u << 11);  /* keep the registers' contents */
        nc_update(c, NIOBE_CAM_GCC, NC_GCC_HF_AXI, 0, NC_ON);
        nc_update(c, NIOBE_CAM_GCC, NC_GCC_SF_AXI, 0, NC_ON);
        ok = nc_pll(c, NC_PLL0, 0x8400) && nc_pll(c, NC_PLL5, 0x0400);
    }
    for (unsigned i = 0; ok && i < sizeof roots / sizeof roots[0]; ++i) ok = nc_root(c, roots[i].root, roots[i].source, roots[i].divider);
    for (unsigned i = 0; ok && i < NIOBE_CAMERA_BRANCHES; ++i) {
        nc_update(c, NIOBE_CAM_CC, kNiobeCameraBranches[i], 0, NC_ON);
        c->io->delay_us(c->io->context, 5);
        if (!i) continue;       /* camcc: the core AHB clock's state is not to be asked for */
        if (!nc_wait(c, NIOBE_CAM_CC, kNiobeCameraBranches[i], NC_OFF, 0, 500)) ok = nc_fail(c, "branch", NIOBE_CAM_CC, kNiobeCameraBranches[i]);
    }
    return c->on = ok;
}

/* CCI0, master 0, polled. 0, or the interrupt bits of the error, or NC_CCI_TIMEOUT. */
#define NC_CCI_TIMEOUT 0xdead0001u
#define NC_CCI_SHORT 0xdead0002u
#define NC_CCI_LENGTH 0xdead0003u
#define NC_CCI_M0_ERROR 0x18000ee6u
#define NC_CCI_M0_DONE (1u << 0 | 1u << 4 | 1u << 8)
static inline void nc_cci_clear(struct niobe_camera *c, uint32_t bits)
{
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_IRQ_CLEAR, bits);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_IRQ_GLOBAL, 1);
}
static inline bool niobe_cci_init(struct niobe_camera *c)
{
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_IRQ_MASK, 0xffffffffu);
    nc_cci_clear(c, 0xffffffffu);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_RESET, 0x0f73f3f7);
    const bool ok = nc_wait(c, NIOBE_CAM_CCI, NC_CCI_IRQ, 1u << 24, 1u << 24, 10000);
    nc_cci_clear(c, 0xffffffffu);
    /* DT qcom,i2c_fast_mode of cci0, for 37.5 MHz: 400 kHz */
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_SCL, 0x26u << 16 | 0x38);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_SDA0, 0x28u << 16 | 0x28);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_SDA1, 0x16u << 16 | 0x23);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_SDA2, 0x3eu << 16);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_MISC, 6u << 4 | 3);
    return ok ? true : nc_fail(c, "CCI reset", NIOBE_CAM_CCI, NC_CCI_IRQ);
}
static inline uint32_t nc_cci_run(struct niobe_camera *c, unsigned queue)
{
    const uint32_t q = queue ? NC_CCI_Q1 : NC_CCI_Q0;
    nc_wr(c, NIOBE_CAM_CCI, q, nc_rd(c, NIOBE_CAM_CCI, q + 4));
    nc_cci_clear(c, 0xffffffffu);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_START, 1u << queue);
    for (unsigned i = 0; i < 1000; ++i) {
        const uint32_t status = nc_rd(c, NIOBE_CAM_CCI, NC_CCI_IRQ);
        if (status & NC_CCI_M0_ERROR) {
            nc_wr(c, NIOBE_CAM_CCI, NC_CCI_HALT, 1);
            c->io->delay_us(c->io->context, 100);
            nc_wr(c, NIOBE_CAM_CCI, NC_CCI_RESET, 0x3f1);
            c->io->delay_us(c->io->context, 100);
            nc_cci_clear(c, 0xffffffffu);
            return status;
        }
        if (status & NC_CCI_M0_DONE) {nc_cci_clear(c, status); return 0;}
        c->io->delay_us(c->io->context, 20);
    }
    return NC_CCI_TIMEOUT;
}
static inline uint32_t niobe_cci_write(struct niobe_camera *c, uint8_t address, const uint8_t *bytes, unsigned count)
{
    uint8_t load[12] = {0};
    if (!count || count > sizeof load - 1) return NC_CCI_LENGTH;
    load[0] = (uint8_t)(9 | count << 4);
    for (unsigned i = 0; i < count; ++i) load[1 + i] = bytes[i];
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_Q0 + 0x10, 1 | (uint32_t)address << 4);
    for (unsigned i = 0; i < 1 + count; i += 4)
        nc_wr(c, NIOBE_CAM_CCI, NC_CCI_Q0 + 0x10, load[i] | (uint32_t)load[i + 1] << 8 | (uint32_t)load[i + 2] << 16 | (uint32_t)load[i + 3] << 24);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_Q0 + 0x10, 8 | 1u << 8);      /* report, with an interrupt bit */
    return nc_cci_run(c, 0);
}
static inline uint32_t niobe_cci_read(struct niobe_camera *c, uint8_t address, uint8_t reg, uint8_t *out, unsigned count)
{
    unsigned have = 0, skip = 1;       /* the first byte is the address's echo */
    if (!count || count > 12) return NC_CCI_LENGTH;
    const uint32_t error = niobe_cci_write(c, address, &reg, 1);
    if (error) return error;
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_Q1 + 0x10, 1 | (uint32_t)address << 4);
    nc_wr(c, NIOBE_CAM_CCI, NC_CCI_Q1 + 0x10, 10 | count << 4);
    const uint32_t failed = nc_cci_run(c, 1);
    if (failed) return failed;
    for (uint32_t level = nc_rd(c, NIOBE_CAM_CCI, NC_CCI_LEVEL); level && level < 256; --level) {
        const uint32_t word = nc_rd(c, NIOBE_CAM_CCI, NC_CCI_DATA);
        for (unsigned i = 0; i < 4; ++i) {
            if (skip) {skip = 0; continue;}
            if (have < count) out[have++] = (uint8_t)(word >> 8 * i);
        }
    }
    return have == count ? 0 : NC_CCI_SHORT;
}

/* The bridge, as dpin_cci_util.ko asks it: register FF picks a page, EE=01 opens the bus while it is used. Its flash has pages of its own,
 * which nothing here names. */
#define LT7911_ADDRESS 0x43u               /* DT reg 0x86, with the read/write bit */
enum {LT7911_PAGE = 0xff, LT7911_PAGE_INFO = 0xe0, LT7911_BUS = 0xee, LT7911_MIPI = 0xb0, LT7911_INFO = 0x84, LT7911_INFO_BYTES = 17, LT7911_FORMAT = 0xa0};
struct lt7911_picture {uint8_t event, format, audio; uint32_t clock, htotal, vtotal, width, height, audio_khz, fps100;};
/* `info`: 17 bytes from 0x84, `format`: 3 from 0xa0. The pixel clock is in kHz. */
static inline void lt7911_parse(const uint8_t info[LT7911_INFO_BYTES], const uint8_t format[3], struct lt7911_picture *p)
{
    p->event = info[0];
    p->clock = (uint32_t)info[1] << 16 | (uint32_t)info[2] << 8 | info[3];
    p->htotal = (uint32_t)info[4] << 8 | info[5];
    p->vtotal = (uint32_t)info[6] << 8 | info[7];
    p->width = (uint32_t)info[8] << 8 | info[9];
    p->height = (uint32_t)info[10] << 8 | info[11];
    p->audio_khz = (uint32_t)info[12] << 8 | info[13];
    p->format = format[1];
    p->audio = format[2];
    const uint64_t total = (uint64_t)p->htotal * p->vtotal;
    p->fps100 = total ? (uint32_t)((uint64_t)p->clock * 100000 / total) : 0;
}
static inline bool lt7911_shows(const struct lt7911_picture *p) {return p->width && p->height && p->clock && p->htotal >= p->width && p->vtotal >= p->height;}
/* The same picture, whatever the sound does. The measured clock moves by a few kHz from one report to the next. */
static inline bool lt7911_same(const struct lt7911_picture *a, const struct lt7911_picture *b)
{
    const uint32_t apart = a->clock > b->clock ? a->clock - b->clock : b->clock - a->clock;
    return a->width == b->width && a->height == b->height && a->htotal == b->htotal && a->vtotal == b->vtotal && a->format == b->format && apart < 1000;
}
#endif
