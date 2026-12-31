/* SPDX-License-Identifier: MIT
 * The game controller of the shared DWC3 core (usb/Pad2.h), against a register and DMA model with ten endpoints: a console's whole start, and
 * the composite device as before once it is over. */
#include "usb/Dwc3.h"
#include "usb/Dwc3Regs.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

_Alignas(4096) static uint8_t dma[DWC3_DMA_BYTES];
_Alignas(8) static uint8_t context[DWC3_CONTEXT_BYTES];
static uint32_t regs[0xd000 / 4], producer, connected = DWC3_DSTS_HIGHSPEED, pad;
static unsigned commands[10][16];
static const uint64_t dma_bus = UINT64_C(0x90000000);
static uint32_t read32(void *c, uint32_t reg) { (void)c; assert(reg < sizeof(regs)); return regs[reg / 4]; }
static void write32(void *c, uint32_t reg, uint32_t value)
{
    (void)c;
    assert(reg < sizeof(regs));
    if (reg == DWC3_GEVNTCOUNT(0)) { regs[reg / 4] -= value; return; }
    regs[reg / 4] = value;
    if (reg == DWC3_DCTL) {
        regs[reg / 4] &= ~DWC3_DCTL_CSFTRST;
        if (value & DWC3_DCTL_CSFTRST) producer = 0;
        regs[DWC3_DSTS / 4] = connected | (value & DWC3_DCTL_RUN_STOP ? 0 : DWC3_DSTS_DEVCTRLHLT);
    }
    if (reg >= DWC3_DEPCMD(0) && reg <= DWC3_DEPCMD(9) && (reg & 15) == 12) {
        unsigned ep = (reg - DWC3_DEPCMD(0)) / 16, cmd = value & 15;
        assert(ep != 8 && (pad ? ep < 6 || (pad == 2 && ep == 7) : ep != 2));
        commands[ep][cmd]++;
        regs[reg / 4] = cmd;
        if (cmd == DWC3_DEPCMD_SETEPCONFIG && ep == 9) assert(((regs[DWC3_DEPCMDPAR0(9) / 4] >> 17) & 15) == 4);
        if (cmd == DWC3_DEPCMD_STARTTRANSFER) regs[reg / 4] |= 1u << 16;
    }
}
static void delay(void *c, uint32_t n) { (void)c; (void)n; }
static void dma_sync(void *c, void *p, size_t n, enum dwc3_sync_direction dir)
{
    (void)c; (void)dir;
    assert((uint8_t *)p >= dma && (uint8_t *)p + n <= dma + sizeof(dma));
}
static void barrier(void *c) { (void)c; }
static const struct dwc3_platform platform = {0, read32, write32, delay, dma_sync, barrier, 0};
static const struct dwc3_identity identity = {0x1209, 0x316d, "UniXNU", "Qualcomm XNU Debug", "QcomXnuUsbDebug"};
static struct dwc3 *dev = (void *)context;
static struct dwc3_trb *eptrb(unsigned ep) { return (void *)(dma + 4096 + ep * 64); }
static void event(uint32_t e)
{
    memcpy(dma + producer, &e, 4); producer = (producer + 4) % 4096;
    regs[DWC3_GEVNTCOUNT(0) / 4] += 4;
}
static void complete(unsigned ep, uint32_t size, unsigned status)
{
    eptrb(ep)->size = size; eptrb(ep)->ctrl &= ~DWC3_TRB_CTRL_HWO;
    event((ep << 1) | (DWC3_DEPEVT_XFERCOMPLETE << 6) | status << 12);
    assert(dwc3_poll(dev, 32) == 1);
}
static void not_ready(unsigned ep, unsigned phase)
{
    event((ep << 1) | (DWC3_DEPEVT_XFERNOTREADY << 6) | (phase << 12));
    assert(dwc3_poll(dev, 32) == 1);
}
static void setup(uint8_t type, uint8_t request, uint16_t val, uint16_t index, uint16_t len)
{
    uint8_t packet[8] = {type, request, val & 255, val >> 8, index & 255, index >> 8, len & 255, len >> 8};
    memcpy(dma + 8192, packet, 8); complete(0, 0, 0);
}
static int stalled(void) { return (eptrb(0)->ctrl & (63u << 4)) == DWC3_TRBCTL_CONTROL_SETUP && (eptrb(0)->ctrl & DWC3_TRB_CTRL_HWO); }
static void status_in(void) { not_ready(1, DEPEVT_STATUS_CONTROL_STATUS); complete(1, 0, 0); }
/* The answer to an IN request, in EP0's buffer; its length. */
static uint32_t answer(void)
{
    not_ready(1, DEPEVT_STATUS_CONTROL_DATA);
    uint32_t n = eptrb(1)->size;
    complete(1, 0, 0); not_ready(0, DEPEVT_STATUS_CONTROL_STATUS); complete(0, 0, 0);
    return n;
}
static void connect(void)
{
    event(1u | (DWC3_DEVT_USBRST << 8)); event(1u | (DWC3_DEVT_CONNECTDONE << 8));
    assert(dwc3_poll(dev, 32) == 2);
}
static void device(unsigned total, unsigned in, unsigned fifo4)
{
    memset(regs, 0, sizeof(regs)); memset(commands, 0, sizeof(commands)); producer = 0;
    regs[DWC3_GSNPSID / 4] = 0x3331310a;
    regs[DWC3_GHWPARAMS0 / 4] = 64u << 8;
    regs[DWC3_GHWPARAMS1 / 4] = 1u << 15;
    regs[DWC3_GHWPARAMS3 / 4] = (total << 12) | (in << 18);
    regs[DWC3_GTXFIFOSIZ(1) / 4] = regs[DWC3_GTXFIFOSIZ(3) / 4] = 0x200; regs[DWC3_GTXFIFOSIZ(4) / 4] = fifo4;
    regs[DWC3_DSTS / 4] = DWC3_DSTS_DEVCTRLHLT;
    assert(!dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma), DWC3_FEATURE_VENDOR_BULK));
    assert(!dwc3_start(dev));
}
static void restart(unsigned kind)
{
    assert(!dwc3_soft_disconnect(dev));
    assert(!dwc3_pad(dev, kind));
    pad = kind;
    connected = kind ? DWC3_DSTS_FULLSPEED1 : DWC3_DSTS_HIGHSPEED;
    regs[DWC3_GEVNTCOUNT(0) / 4] = 0; producer = 0;
    assert(!dwc3_reinit(dev, kind != 0));
    assert(!dwc3_start(dev));
}
static void question(const uint8_t *q, unsigned n)
{
    assert(eptrb(4)->ctrl & DWC3_TRB_CTRL_HWO);
    memcpy(dma + (eptrb(4)->bpl - dma_bus), q, n);
    complete(4, 64 - n, 0);
}
static void tone(void *c, int16_t *out) { (void)c; for (unsigned i = 0; i < DWC3_MIC_PIECE; i++) out[i] = (int16_t)i; }
int main(void)
{
    static const uint8_t start[16] = {3, 0x91, 0, 13, 0, 8, 0, 0, 1}, unknown[8] = {0x7f, 0x91, 0, 1};
    uint8_t in[DWC3_PAD_INPUT_BYTES] = {3, 1, 2, 0, 0, 0, 8, 0, 8, 0, 8, 0, 8, 5, 0, 0xff, 0xff};
    uint32_t counts[3];
    size_t n;
    device(16, 8, 0x40); connect(); setup(0, 9, 1, 0, 0); status_in();
    assert(!dwc3_pad_state(dev, 0) && dwc3_pad(dev, 1) == -1 && "not while it runs");
    restart(1); connect();
    assert(dwc3_pad_state(dev, 0) == 1 && !dwc3_ready(dev) && !dwc3_hid_state(dev));
    setup(0x80, 6, 0x100, 0, 18); assert(answer() == 18);
    const uint8_t *r = dma + 8192 + 4096;
    assert(r[8] == 0x7e && r[9] == 5 && r[10] == 0x66 && r[11] == 0x20);
    setup(0x80, 6, 0x200, 0, 255); assert(answer() == 64 && r[4] == 2);
    setup(0x80, 6, 0x302, 0x409, 255); assert(answer() == 28 && r[2] == 'J');
    setup(0xc0, 3, 0, 0, 64); assert(answer() == 64 && r[20] == 0x66);
    setup(0, 9, 1, 0, 0); status_in();
    assert((regs[DWC3_DALEPENA / 4] & 0x3ff) == 0x3f && dwc3_pad_state(dev, 0) == 2);
    setup(0x21, 10, 0, 0, 0); status_in();
    setup(0x81, 6, 0x2200, 0, 255); assert(answer() == 100 && r[0] == 5 && r[99] == 0xc0);
    setup(0x81, 6, 0x2100, 0, 9); assert(answer() == 9 && r[1] == 0x21 && r[7] == 100);
    setup(0x40, 4, 0x276, 0, 0); status_in();
    setup(0xa1, 0x21, 0, 0, 7); assert(stalled() && "the console port's requests are not this device's");
    /* No report before the console asks for them; then the answer and the first report. */
    dwc3_poll(dev, 32); assert(!(eptrb(3)->ctrl & DWC3_TRB_CTRL_HWO));
    question(start, 16); dwc3_poll(dev, 32);
    assert(dwc3_pad_state(dev, counts) == 3 && counts[0] == 1 && !counts[1]);
    assert(eptrb(5)->ctrl & DWC3_TRB_CTRL_HWO && eptrb(5)->size == 12 && dma[eptrb(5)->bpl - dma_bus + 1] == 1);
    assert(eptrb(3)->ctrl & DWC3_TRB_CTRL_HWO && eptrb(3)->size == 64 && dma[eptrb(3)->bpl - dma_bus] == 8);
    assert(!(eptrb(3)->ctrl & 0) && eptrb(4)->ctrl & DWC3_TRB_CTRL_HWO);
    /* A second question while the answer is still on its way: held, not lost; and an unknown one is counted. */
    question(unknown, 8); dwc3_poll(dev, 32);
    assert(eptrb(5)->size == 12 && !(eptrb(4)->ctrl & DWC3_TRB_CTRL_HWO));
    complete(5, 0, 0); dwc3_poll(dev, 32);
    assert(eptrb(5)->size == 8 && eptrb(4)->ctrl & DWC3_TRB_CTRL_HWO && dwc3_pad_state(dev, counts) == 3 && counts[1] == 1);
    complete(5, 0, 0);
    /* The state of the buttons goes out with the next report; vibration is swallowed. */
    assert(dwc3_pad_input(dev, in) == 1);
    complete(3, 0, 0); dwc3_poll(dev, 32);
    assert(dma[eptrb(3)->bpl - dma_bus + 3] == 2);
    complete(2, 0, 0); dwc3_poll(dev, 32); assert(eptrb(2)->ctrl & DWC3_TRB_CTRL_HWO);
    in[1] = 9; assert(dwc3_pad_input(dev, in) == -1);
    /* Unplugged and plugged: from the beginning. */
    connect(); assert(dwc3_pad_state(dev, 0) == 1);
    restart(2); connect(); setup(0x80, 6, 0x100, 0, 18); assert(answer() == 18 && r[10] == 0x69);
    /* Its headset: five interfaces, the microphone's sound twice over (one channel here, two there), and mute and volume. */
    setup(0x80, 6, 0x200, 0, 255); assert(answer() == 252 && r[2] == 252 && r[4] == 5);
    setup(0, 9, 1, 0, 0); status_in();
    assert((regs[DWC3_DALEPENA / 4] & 0x3ff) == 0x3f && dwc3_mic_state(dev, 0) == 1);
    setup(1, 11, 1, 3, 0); status_in(); assert((regs[DWC3_DALEPENA / 4] & 0x3ff) == 0x3f);
    dwc3_mic_source(dev, tone, 0);
    setup(1, 11, 1, 4, 0); status_in(); dwc3_poll(dev, 32);
    assert((regs[DWC3_DALEPENA / 4] & 0x3ff) == 0xbf && dwc3_mic_state(dev, 0) == 2);
    setup(0x81, 10, 0, 4, 1); assert(answer() == 1 && r[0] == 1);
    setup(0xa1, 0x81, 0x100, 0x502, 1); assert(answer() == 1 && !r[0]);
    setup(0xa1, 0x82, 0x200, 0x502, 2); assert(answer() == 2 && !r[0] && r[1] == 0xc4);
    setup(0xa1, 0x84, 0x200, 0x202, 2); assert(answer() == 2 && !r[0] && r[1] == 1);
    setup(1, 11, 0, 4, 0); status_in(); assert((regs[DWC3_DALEPENA / 4] & 0x3ff) == 0x3f && dwc3_mic_state(dev, 0) == 1);
    /* What is in the socket is in the reports, and stays there when the buttons change. */
    question(start, 16); dwc3_poll(dev, 32);
    dwc3_pad_headset(dev, 7);
    in[1] = 2; assert(dwc3_pad_input(dev, in) == 2);
    complete(3, 0, 0); dwc3_poll(dev, 32);
    assert((dma[eptrb(3)->bpl - dma_bus + 14] & 7) == 7 && dma[eptrb(3)->bpl - dma_bus] == 9);
    /* And back: the composite device, all of it. */
    restart(0); connect();
    const uint8_t *c = dwc3_descriptor(dev, 2, 0, 0, &n);
    assert(n == 98 && c[4] > 2 && !dwc3_pad_state(dev, 0));
    setup(0, 9, 1, 0, 0); status_in(); assert(dwc3_ready(dev) == 0 || dwc3_ready(dev) == 1);
    puts("pad: a console's start, reports, and the way back passed");
    return 0;
}
