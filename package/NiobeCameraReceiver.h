/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The camera receiver behind the DisplayPort bridge: CSIPHY0 (D-PHY, four lanes), then CSID lite 9 and its write engine, which put every byte of the
 * picture lines into memory as they come. Over the register callbacks of NiobeCamera.h, whose power-up must have run; tested by
 * scripts/check-dpin-host.py. The picture is 1920x1080 in YCbCr 4:2:2, 8 bits: MIPI data type 0x1e, 3840 bytes a line.
 *
 * Sources for this chip: the live device tree (qcom,csiphy0, qcom,csid-lite9, qcom,ife-lite9) and the register maps in the puck's own camera.ko
 * (csiphy 1.2.6, csid lite 650, vfe lite 73x), read for facts. The order of the steps is that of UniXNU's QcomCamera for the sister chip (BSD).
 * Two things differ from it: the write engine's channels start at 0x1700 and have no frame drop registers.
 *
 * An offset outside the list is never touched. */
#ifndef NIOBE_CAMERA_RECEIVER_H
#define NIOBE_CAMERA_RECEIVER_H
#include "NiobeCamera.h"

#define NIOBE_CSIPHY0_BASE 0x0ace4000ull   /* DT reg */
#define NIOBE_CSIPHY0_BYTES 0x00002000ull
#define NIOBE_LITE9_BASE 0x0ad24000ull     /* DT reg; the receiver's registers below 0xa00, the write engine's from 0x1000 */
#define NIOBE_LITE9_BYTES 0x00004000ull
#define NIOBE_CAMERA_SID 0x0800u           /* DT msm_cam_smmu_ife */
#define NIOBE_CAMERA_SID_CDM 0x18a0u

enum {
    NR_PHY_RESET = 0x1000, NR_PHY_LANES = 0x1014, NR_PHY_POWER = 0x1018, NR_PHY_CTRL7 = 0x101c, NR_PHY_CTRL33 = 0x1084, NR_PHY_CTRL35 = 0x108c,
    NR_PHY_STATUS = 0x10b0,                /* eleven words */
    NR_CSID_VERSION = 0x000, NR_CSID_RST_CFG = 0x00c, NR_CSID_RST = 0x010, NR_CSID_IRQ_CMD = 0x014, NR_CSID_UPDATE = 0x018,
    NR_CSID_TOP = 0x07c, NR_CSID_DONE = 0x08c, NR_CSID_RX = 0x09c, NR_CSID_RDI0 = 0x0ec,   /* status, +4 mask, +8 clear */
    NR_CSID_RX_CFG0 = 0x200, NR_CSID_RX_CFG1 = 0x204,
    NR_RDI_CFG0 = 0x500, NR_RDI_CTRL = 0x504, NR_RDI_CFG1 = 0x510, NR_RDI_PATTERN = 0x548, NR_RDI_PERIOD = 0x54c,
    NR_WM_CGC = 0x1208,
    NR_WM = 0x1700, NR_WM_ADDRESS = 0x1704, NR_WM_FRAME = 0x1708, NR_WM_SIZE = 0x170c, NR_WM_STRIDE = 0x1714, NR_WM_PACKER = 0x1718, NR_WM_LIMIT = 0x171c,
    NR_WM_PERIOD = 0x1730, NR_WM_PATTERN = 0x1734, NR_WM_PREFETCH = 0x1760, NR_WM_PREFETCH_MAX = 0x1764,
};
#define NR_DATA_TYPE_YUV422_8 0x1eu
#define NR_RDI_UPDATED (1u << 23)

static inline bool niobe_receiver_known(unsigned window, uint32_t offset)
{
    static const uint32_t lite[] = {
        NR_CSID_VERSION, NR_CSID_RST_CFG, NR_CSID_RST, NR_CSID_IRQ_CMD, NR_CSID_UPDATE,
        NR_CSID_TOP, NR_CSID_TOP + 4, NR_CSID_TOP + 8, NR_CSID_DONE, NR_CSID_DONE + 4, NR_CSID_DONE + 8,
        NR_CSID_RX, NR_CSID_RX + 4, NR_CSID_RX + 8, NR_CSID_RDI0, NR_CSID_RDI0 + 4, NR_CSID_RDI0 + 8, NR_CSID_RX_CFG0, NR_CSID_RX_CFG1,
        NR_RDI_CFG0, NR_RDI_CTRL, NR_RDI_CFG1, NR_RDI_PATTERN, NR_RDI_PERIOD, NR_WM_CGC,
        NR_WM, NR_WM_ADDRESS, NR_WM_FRAME, NR_WM_SIZE, NR_WM_STRIDE, NR_WM_PACKER, NR_WM_LIMIT, NR_WM_PERIOD, NR_WM_PATTERN, NR_WM_PREFETCH,
        NR_WM_PREFETCH_MAX,
    };
    static const uint32_t common[] = {NR_PHY_RESET, NR_PHY_LANES, NR_PHY_POWER, NR_PHY_CTRL7, NR_PHY_CTRL33, NR_PHY_CTRL35};
    static const uint8_t lane[] = {0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x20, 0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x90, 0x94, 0x98, 0xa0};
    if (window == NIOBE_CAM_LITE) {
        for (unsigned i = 0; i < sizeof lite / 4; ++i) if (lite[i] == offset) return true;
        return false;
    }
    if (window != NIOBE_CAM_PHY) return false;
    if (offset >= NR_PHY_STATUS && offset < NR_PHY_STATUS + 44) return !(offset & 3);
    for (unsigned i = 0; i < sizeof common / 4; ++i) if (common[i] == offset) return true;
    const uint32_t at = offset & 0x3ff;
    const uint32_t base = offset - at;
    if (offset >= 0x1000) return false;
    for (unsigned i = 0; i < sizeof lane; ++i) if (lane[i] == at && base != 0xe00) return true;      /* the data lanes: 0, 0x400, 0x800, 0xc00 */
    for (unsigned i = 0; i < sizeof lane; ++i) if (offset == 0xe00u + lane[i]) return true;          /* the clock lane */
    return false;
}

static inline uint32_t nr_rd(struct niobe_camera *c, unsigned window, uint32_t offset)
{
    if (!niobe_receiver_known(window, offset)) {c->refused++; return 0;}
    return c->io->read(c->io->context, window, offset);
}
static inline void nr_wr(struct niobe_camera *c, unsigned window, uint32_t offset, uint32_t value)
{
    if (!niobe_receiver_known(window, offset)) {c->refused++; return;}
    c->io->write(c->io->context, window, offset, value);
}

/* The time a lane waits before it listens, in periods of the 400 MHz timer: 85 ns and six unit intervals, less six periods. */
static inline uint8_t niobe_receiver_settle(uint32_t lane_kbps)
{
    const uint32_t ps = 85000 + (uint32_t)(6ull * 1000000000 / lane_kbps);
    return (uint8_t)(ps / 2500 - 6);
}
static inline void niobe_receiver_phy(struct niobe_camera *c, bool on, uint32_t lane_kbps)
{
    static const struct {uint8_t at, clock, data;} lane[] = {
        {0x94, 0x00, 0x00}, {0xa0, 0x00, 0x00}, {0x90, 0x0f, 0x0f}, {0x98, 0x08, 0x08}, {0x94, 0x07, 0x07}, {0x30, 0x00, 0x00}, {0x28, 0x04, 0xff},
        {0x00, 0x80, 0x8e}, {0x0c, 0xff, 0xff}, {0x38, 0x1f, 0xfe}, {0x2c, 0x01, 0x01}, {0x34, 0x0f, 0x0f}, {0x1c, 0x0a, 0x0a}, {0x14, 0x60, 0x60},
        {0x3c, 0xb8, 0xb8}, {0x04, 0x0c, 0x0c}, {0x20, 0x00, 0x00}, {0x08, 0x00, 0x00}, {0x10, 0x52, 0x52},
    };
    static const uint16_t bases[] = {0xe00, 0x000, 0x400, 0x800, 0xc00};
    nr_wr(c, NIOBE_CAM_PHY, NR_PHY_RESET, 1);
    c->io->delay_us(c->io->context, 10);
    if (!on) {
        nr_wr(c, NIOBE_CAM_PHY, NR_PHY_LANES, 0);
        nr_wr(c, NIOBE_CAM_PHY, NR_PHY_POWER, 0);
        return;
    }
    nr_wr(c, NIOBE_CAM_PHY, NR_PHY_CTRL33, 0);
    nr_wr(c, NIOBE_CAM_PHY, NR_PHY_CTRL35, 0);
    c->io->delay_us(c->io->context, 10);
    nr_wr(c, NIOBE_CAM_PHY, NR_PHY_LANES, 0xd5);            /* the clock lane and data lanes 0 to 3 */
    nr_wr(c, NIOBE_CAM_PHY, NR_PHY_CTRL7, 0x7a);
    nr_wr(c, NIOBE_CAM_PHY, NR_PHY_POWER, 1);
    for (unsigned b = 0; b < sizeof bases / sizeof bases[0]; ++b)
        for (unsigned i = 0; i < sizeof lane / sizeof lane[0]; ++i) {
            if (b && (lane[i].at == 0x28 || lane[i].at == 0x0c)) continue;      /* the data lanes leave these two alone */
            nr_wr(c, NIOBE_CAM_PHY, bases[b] + lane[i].at, lane[i].at == 0x08 ? niobe_receiver_settle(lane_kbps) : b ? lane[i].data : lane[i].clock);
            if (lane[i].at == 0x08) c->io->delay_us(c->io->context, 10);
        }
    nr_wr(c, NIOBE_CAM_PHY, NR_PHY_RESET, 2);               /* released, D-PHY */
}

static inline void nr_clear(struct niobe_camera *c)
{
    static const uint32_t groups[] = {NR_CSID_TOP, NR_CSID_DONE, NR_CSID_RX, NR_CSID_RDI0};
    for (unsigned i = 0; i < 4; ++i) nr_wr(c, NIOBE_CAM_LITE, groups[i] + 8, 0xffffffffu);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_IRQ_CMD, 1);
}
/* The next picture's address, 256-byte aligned and below 4 GiB: in bytes. Android shifts it by 8 on boards with "expanded memory" alone, which
 * this one is not (v621 wrote to 0x100000 for 0x10000000). Taken over with the next update. */
static inline void niobe_receiver_target(struct niobe_camera *c, uint64_t address)
{
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_ADDRESS, (uint32_t)address);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_UPDATE, 1u << 4 | 1u << 20);
}
static inline void niobe_receiver_stop(struct niobe_camera *c)
{
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_CTRL, 0);
    c->io->delay_us(c->io->context, 20000);                 /* over one picture: the write engine is quiet then */
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_CFG0, 0);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM, 0);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_UPDATE, 1u << 4 | 1u << 20);
    niobe_receiver_phy(c, false, 1);
    nr_clear(c);
}
/* `bytes` a picture, all of its lines one after the other. */
static inline bool niobe_receiver_start(struct niobe_camera *c, uint64_t address, uint32_t bytes, uint32_t lane_kbps)
{
    if (!c->on || address & 0xff || !address || address >> 32 || !bytes || bytes & 0xff || !lane_kbps) return false;
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_TOP + 4, 1);
    nr_clear(c);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RST_CFG, 1u << 4 | 1);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RST, 1 | 1u << 2);
    bool reset = false;
    for (unsigned i = 0; i < 200 && !reset; ++i) {
        c->io->delay_us(c->io->context, 50);
        reset = nr_rd(c, NIOBE_CAM_LITE, NR_CSID_TOP) & 1;
    }
    if (!reset) {
        c->step = "receiver reset";
        c->value = nr_rd(c, NIOBE_CAM_LITE, NR_CSID_TOP);
        return false;
    }
    nr_clear(c);
    /* Everything is noted in the status registers; no interrupt line is used, the caller asks. */
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_DONE + 4, 0xffffffffu);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RX + 4, 0xffffffffu);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RDI0 + 4, 0xffffffffu);

    nr_wr(c, NIOBE_CAM_LITE, NR_WM_CGC, 0x07ffffff);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_LIMIT, 0xf);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_ADDRESS, (uint32_t)address);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_FRAME, bytes);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_SIZE, 0xffff);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_STRIDE, 0xffff);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_PACKER, 0);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_PERIOD, 0);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_PATTERN, 1);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_PREFETCH, 1);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM_PREFETCH_MAX, 0xffffffffu);
    nr_wr(c, NIOBE_CAM_LITE, NR_WM, 1 | 1u << 16);          /* on, whole pictures instead of lines */

    const uint32_t path = 0xfu << 12 | NR_DATA_TYPE_YUV422_8 << 16;     /* the payload as it is; virtual channel 0 */
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_CFG0, path);
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_CFG1, 1u << 15);        /* MIPI's packing; no cropping, nothing dropped */
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_PERIOD, 0);
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_PATTERN, 1);
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_CTRL, 0);
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_CFG0, path | 1u << 31);
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RX_CFG0, 3 | 0x3210u << 4 | 1u << 20);     /* four lanes in order, from PHY 0 (counted from 1) */
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RX_CFG1, 1);           /* correct single wrong bits in headers */
    nr_wr(c, NIOBE_CAM_LITE, NR_CSID_UPDATE, 1u << 4 | 1u << 20);
    nr_wr(c, NIOBE_CAM_LITE, NR_RDI_CTRL, 1);
    niobe_receiver_phy(c, true, lane_kbps);
    return true;
}
/* What happened since the last question; the bits are cleared. */
struct niobe_receiver_events {uint32_t top, done, rx, path;};
static inline struct niobe_receiver_events niobe_receiver_poll(struct niobe_camera *c)
{
    struct niobe_receiver_events e;
    e.top = nr_rd(c, NIOBE_CAM_LITE, NR_CSID_TOP);
    e.done = nr_rd(c, NIOBE_CAM_LITE, NR_CSID_DONE);
    e.rx = nr_rd(c, NIOBE_CAM_LITE, NR_CSID_RX);
    e.path = nr_rd(c, NIOBE_CAM_LITE, NR_CSID_RDI0);
    if (e.top) nr_wr(c, NIOBE_CAM_LITE, NR_CSID_TOP + 8, e.top);
    if (e.done) nr_wr(c, NIOBE_CAM_LITE, NR_CSID_DONE + 8, e.done);
    if (e.rx) nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RX + 8, e.rx);
    if (e.path) nr_wr(c, NIOBE_CAM_LITE, NR_CSID_RDI0 + 8, e.path);
    if (e.top | e.done | e.rx | e.path) nr_wr(c, NIOBE_CAM_LITE, NR_CSID_IRQ_CMD, 1);
    return e;
}
#endif
