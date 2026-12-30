/* SPDX-License-Identifier: MIT
 * The optional mouse and keyboard of the shared DWC3 core, against a register and DMA model with ten endpoints: offered from the next
 * connection on, descriptors, class requests, reports, and nothing of it otherwise. */
#include "usb/Dwc3.h"
#include "usb/Dwc3Regs.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

_Alignas(4096) static uint8_t dma[DWC3_DMA_BYTES];
_Alignas(8) static uint8_t context[DWC3_CONTEXT_BYTES];
static uint32_t regs[0xd000 / 4], producer, connected = DWC3_DSTS_HIGHSPEED;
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
        assert(ep != 2 && ep != 8);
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
    regs[DWC3_GTXFIFOSIZ(3) / 4] = 0x200; regs[DWC3_GTXFIFOSIZ(4) / 4] = fifo4;
    regs[DWC3_DSTS / 4] = DWC3_DSTS_DEVCTRLHLT;
    assert(!dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma), DWC3_FEATURE_VENDOR_BULK));
    assert(!dwc3_start(dev));
}
static size_t config(int type, int fs)
{
    size_t n; const uint8_t *p = dwc3_descriptor(dev, (unsigned)type, 0, fs, &n);
    size_t at; unsigned interfaces = 0, endpoints = 0;
    assert(p[2] == n && p[1] == type);
    for (at = 0; at < n; at += p[at]) { assert(p[at]); interfaces += p[at + 1] == 4; endpoints += p[at + 1] == 5; }
    assert(at == n && interfaces == p[4] && endpoints == (n == 98 ? 5 : 6));
    return n;
}
/* Walks the report descriptor's items: the bits of each input report. */
static void reports(const uint8_t *p, size_t n)
{
    unsigned bits[4] = {0}, size = 0, count = 0, id = 0, depth = 0;
    size_t at = 0;
    while (at < n) {
        unsigned item = p[at], bytes = (item & 3) == 3 ? 4 : item & 3, value = bytes ? p[at + 1] : 0;
        switch (item & 0xfc) {
        case 0x74: size = value; break;
        case 0x94: count = value; break;
        case 0x84: id = value; assert(id && id < 4); break;
        case 0x80: bits[id] += size * count; break;
        case 0xa0: depth++; break;
        case 0xc0: assert(depth--); break;
        case 0x90: case 0xb0: assert(!"output or feature report");
        }
        at += 1 + bytes;
    }
    assert(at == n && !depth && bits[1] == 7 * 8 && bits[2] == 8 * 8 && bits[3] == 5 * 8);
}
int main(void)
{
    static const uint8_t click[8] = {1, 1, 0xff, 0x3f, 0xff, 0x3f, 0, 0}, key[9] = {2, 2, 0, 4};
    const uint32_t on = 1u << 9;
    /* Not asked for: the composite device as it was. */
    device(16, 8, 0x40); connect();
    assert(config(2, 0) == 98 && config(7, 1) == 98 && !dwc3_hid_state(dev));
    setup(0, 9, 1, 0, 0); status_in();
    assert(!(regs[DWC3_DALEPENA / 4] & on) && dwc3_hid_send(dev, click, 8) == -1);
    setup(0x81, 6, 0x2200, 3, 255); assert(stalled());
    /* Asked for while connected: from the next connection on. */
    dwc3_hid_offer(dev, 1); assert(config(2, 0) == 98 && !dwc3_hid_state(dev));
    connect();
    assert(config(2, 0) == 123 && config(2, 1) == 123 && config(7, 0) == 123 && config(7, 1) == 123 && !dwc3_hid_state(dev));
    setup(0, 9, 1, 0, 0); status_in();
    assert(regs[DWC3_DALEPENA / 4] & on && dwc3_hid_state(dev) == 2);
    setup(0x81, 6, 0x2200, 3, 255);
    const size_t n = answer(); size_t whole;
    const uint8_t *c = dwc3_descriptor(dev, 2, 0, 0, &whole);
    assert(c[107] == 9 && c[108] == 0x21 && c[114] == n);
    reports(dma + 8192 + 4096, n);
    setup(0x81, 6, 0x2100, 3, 9); assert(answer() == 9 && !memcmp(dma + 8192 + 4096, c + 107, 9));
    setup(0x21, 10, 0, 3, 0); status_in();
    setup(0xa1, 1, 0x102, 3, 9); assert(answer() == 9 && dma[8192 + 4096] == 2 && !dma[8192 + 4097]);
    setup(0xa1, 1, 0x104, 3, 9); assert(stalled());
    setup(0x21, 9, 0x202, 3, 0); assert(stalled());
    setup(0x82, 0, 0, 0x84, 2); assert(answer() == 2);
    /* Reports: one at a time, and one that failed does not end the console. */
    assert(!dwc3_hid_send(dev, click, 8) && dwc3_hid_state(dev) == 1 && dwc3_hid_send(dev, click, 8) == -1);
    assert(eptrb(9)->size == 8 && eptrb(9)->bpl == dma_bus + 4096 + 2048 && !memcmp(dma + 4096 + 2048, click, 8));
    complete(9, 0, 0); assert(dwc3_hid_state(dev) == 2);
    assert(!dwc3_hid_send(dev, key, 9)); complete(9, 9, DEPEVT_STATUS_BUSERR); assert(dwc3_hid_state(dev) == 2);
    assert(dwc3_hid_send(dev, key, 17) == -1 && dwc3_hid_send(dev, key, 0) == -1 && dwc3_hid_send(dev, 0, 8) == -1);
    /* A new connection with a report on its way, then without the offer. */
    assert(!dwc3_hid_send(dev, click, 8)); const unsigned ended = commands[9][DWC3_DEPCMD_ENDTRANSFER];
    dwc3_hid_offer(dev, 0); connect();
    assert(commands[9][DWC3_DEPCMD_ENDTRANSFER] == ended + 1 && config(2, 0) == 98 && !dwc3_hid_state(dev));
    /* After a recovery the endpoint is there again. */
    dwc3_hid_offer(dev, 1); connect(); setup(0, 9, 1, 0, 0); status_in(); assert(!dwc3_recover(dev)); connect(); setup(0, 9, 1, 0, 0); status_in();
    assert(!dwc3_hid_send(dev, click, 8));
    /* A controller without a fifth IN endpoint, or without its FIFO, keeps the block bridge alone. */
    device(8, 4, 0x40); dwc3_hid_offer(dev, 1); connect(); assert(config(2, 0) == 98 && !commands[9][DWC3_DEPCMD_SETEPCONFIG]);
    device(16, 8, 1); dwc3_hid_offer(dev, 1); connect(); assert(config(2, 0) == 98 && !commands[9][DWC3_DEPCMD_SETEPCONFIG]);
    puts("hid: descriptors, requests, reports and refusals passed");
    return 0;
}
