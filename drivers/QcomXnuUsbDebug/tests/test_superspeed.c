/* SPDX-License-Identifier: MIT */
/* SuperSpeed with a register and DMA model: what a USB 3 host sees, and the way back to high speed. The PHY and the link are not modelled. */
#include "usb/Dwc3.h"
#include "usb/Dwc3Regs.h"
#include "include/UxbkProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

_Alignas(4096) static uint8_t dma[DWC3_DMA_BYTES];
_Alignas(4096) static uint8_t window[2 * 4096 * 33];
_Alignas(8) static uint8_t context[DWC3_CONTEXT_BYTES];
static uint32_t regs[0xd000 / 4], producer, config[8];
static unsigned sequence[8], resources;
static const uint64_t dma_bus = UINT64_C(0x90000000), window_bus = UINT64_C(0x90010000);
static struct dwc3 *dev = (void *)context;
static uint32_t read32(void *c, uint32_t reg) { (void)c; assert(reg < sizeof(regs)); return regs[reg / 4]; }
static void write32(void *c, uint32_t reg, uint32_t value)
{
    (void)c; assert(reg < sizeof(regs));
    if (reg == DWC3_GEVNTCOUNT(0)) { regs[reg / 4] -= value; return; }
    regs[reg / 4] = value;
    if (reg == DWC3_DCTL) {
        regs[reg / 4] &= ~DWC3_DCTL_CSFTRST;
        if (value & DWC3_DCTL_CSFTRST) producer = 0;
        if (value & DWC3_DCTL_RUN_STOP) regs[DWC3_DSTS / 4] &= ~DWC3_DSTS_DEVCTRLHLT;
        else regs[DWC3_DSTS / 4] |= DWC3_DSTS_DEVCTRLHLT;
    }
    if (reg >= DWC3_DEPCMD(0) && reg <= DWC3_DEPCMD(7) && (reg & 15) == 12) {
        unsigned ep = (reg - DWC3_DEPCMD(0)) / 16, cmd = value & 15;
        regs[reg / 4] = cmd | (cmd == DWC3_DEPCMD_STARTTRANSFER ? 1u << 16 : 0);
        if (cmd == DWC3_DEPCMD_SETEPCONFIG) {
            config[ep] = regs[DWC3_DEPCMDPAR0(ep) / 4];
            if (!(config[ep] >> 30)) sequence[ep] = 0;          /* initialise; "modify" keeps the number */
        }
        if (cmd == DWC3_DEPCMD_SETTRANSFRESOURCE) resources++;
    }
}
static void delay(void *c, uint32_t n) { (void)c; (void)n; }
static void dma_sync(void *c, void *p, size_t n, enum dwc3_sync_direction dir) { (void)c; (void)p; (void)n; (void)dir; }
static void barrier(void *c) { (void)c; }
static const struct dwc3_platform platform = {0, read32, write32, delay, dma_sync, barrier, 0};
static const struct dwc3_identity identity = {0x1209, 0x316d, "Core test", "USB debug", "GenericDwc3"};
static struct dwc3_trb *eptrb(unsigned ep) { return (void *)(dma + 4096 + ep * 64); }
static void event(uint32_t e)
{
    memcpy(dma + producer, &e, 4); producer = (producer + 4) % 4096;
    regs[DWC3_GEVNTCOUNT(0) / 4] += 4;
}
static void complete(unsigned ep, unsigned residual)
{
    eptrb(ep)->size = residual; eptrb(ep)->ctrl &= ~DWC3_TRB_CTRL_HWO;
    event((ep << 1) | (DWC3_DEPEVT_XFERCOMPLETE << 6));
    assert(dwc3_poll(dev, 32) >= 1);
}
static void not_ready(unsigned ep, unsigned phase)
{
    event((ep << 1) | (DWC3_DEPEVT_XFERNOTREADY << 6) | (phase << 12));
    assert(dwc3_poll(dev, 32) >= 1);
}
static void setup(uint8_t type, uint8_t request, uint16_t val, uint16_t index, uint16_t len)
{
    uint8_t packet[8] = {type, request, val & 255, val >> 8, index & 255, index >> 8, len & 255, len >> 8};
    memcpy(dma + 8192, packet, 8); complete(0, 0);
}
static unsigned trbtype(unsigned ep) { return eptrb(ep)->ctrl & (63u << 4); }
static void accepted(void)
{
    not_ready(1, DEPEVT_STATUS_CONTROL_STATUS);
    assert(trbtype(1) == DWC3_TRBCTL_CONTROL_STATUS2); complete(1, 0);
}
/* A refused request: STALL, and the next SETUP is armed at once. */
static void refused(void)
{
    assert((regs[DWC3_DEPCMD(0) / 4] & 15) == DWC3_DEPCMD_STARTTRANSFER && trbtype(0) == DWC3_TRBCTL_CONTROL_SETUP && eptrb(0)->size == 8);
    not_ready(1, DEPEVT_STATUS_CONTROL_STATUS);
    assert(!(eptrb(1)->ctrl & DWC3_TRB_CTRL_HWO));
}
static const uint8_t *get(uint8_t type, uint16_t len, unsigned want)
{
    setup(0x80, 6, (uint16_t)(type << 8), 0, len);
    not_ready(1, DEPEVT_STATUS_CONTROL_DATA);
    assert(eptrb(1)->size == want);
    complete(1, 0); not_ready(0, DEPEVT_STATUS_CONTROL_STATUS); complete(0, 0);
    return dma + 8192 + 4096;
}
static void hardware(uint32_t id, uint32_t fifo2, uint32_t fifo3)
{
    memset(regs, 0, sizeof(regs)); producer = 0;
    regs[DWC3_GSNPSID / 4] = id;
    regs[DWC3_GHWPARAMS0 / 4] = 64u << 8;
    regs[DWC3_GHWPARAMS1 / 4] = 1u << 15;
    regs[DWC3_GHWPARAMS3 / 4] = (8 << 12) | (4 << 18);
    regs[DWC3_GTXFIFOSIZ(0) / 4] = 0x42; regs[DWC3_GTXFIFOSIZ(1) / 4] = 0x42;
    regs[DWC3_GTXFIFOSIZ(2) / 4] = fifo2; regs[DWC3_GTXFIFOSIZ(3) / 4] = fifo3;
    regs[DWC3_GUSB3PIPECTL(0) / 4] = DWC3_GUSB3PIPECTL_SUSPHY;
    regs[DWC3_DCTL / 4] = DWC3_DCTL_ACCEPTU1ENA | DWC3_DCTL_INITU2ENA;
    regs[DWC3_DSTS / 4] = DWC3_DSTS_DEVCTRLHLT;
}
static int init(unsigned features) { return dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma), features); }
static void connect(unsigned speed)
{
    event(1u | (DWC3_DEVT_USBRST << 8));
    assert(dwc3_poll(dev, 32) >= 1);
    regs[DWC3_DSTS / 4] = (regs[DWC3_DSTS / 4] & ~7u) | speed;
    event(1u | (DWC3_DEVT_CONNECTDONE << 8));
    assert(dwc3_poll(dev, 32) >= 1);
}
static unsigned packet(unsigned ep) { return (config[ep] >> 3) & 0x7ff; }
static unsigned burst(unsigned ep) { return (config[ep] >> 22) & 15; }

int main(void)
{
    const uint8_t *p;
    size_t n, at;
    unsigned endpoints = 0;
    struct dwc3_vendor_status v;
    const unsigned all = DWC3_FEATURE_VENDOR_BULK | DWC3_FEATURE_SUPERSPEED_PLUS;

    /* Offered only where the hardware can. */
    hardware(0x33313130, 781, 781); assert(!init(DWC3_FEATURE_VENDOR_BULK) && dwc3_max_speed(dev) == 0);
    p = dwc3_descriptor(dev, 1, 0, 0, &n); assert(p[2] == 0 && p[3] == 2);
    assert(!dwc3_descriptor(dev, 15, 0, 0, &n));
    assert((regs[DWC3_DCFG / 4] & 7) == DWC3_DCFG_HIGHSPEED && regs[DWC3_GUSB3PIPECTL(0) / 4] == DWC3_GUSB3PIPECTL_SUSPHY);
    hardware(0x33313130, 781, 400); assert(!init(all) && dwc3_max_speed(dev) == 0);     /* no room for a burst */
    hardware(0x33313130, 100, 781); assert(!init(all) && dwc3_max_speed(dev) == 0);     /* nor for one packet */
    hardware(0x5533330a, 781, 781); assert(!init(all) && dwc3_max_speed(dev) == 4);     /* DWC_usb3: 5 Gbit/s */
    p = dwc3_descriptor(dev, 15, 0, 2, &n); assert(p && n == 22 && p[2] == 22 && p[4] == 2);
    hardware(0x33313130, 781, 781); assert(!init(all) && dwc3_max_speed(dev) == 5);
    assert((regs[DWC3_DCFG / 4] & 7) == DWC3_DCFG_SUPERSPEED_PLUS);
    assert(!(regs[DWC3_GUSB3PIPECTL(0) / 4] & DWC3_GUSB3PIPECTL_SUSPHY));
    assert(!(regs[DWC3_DCTL / 4] & (DWC3_DCTL_ACCEPTU1ENA | DWC3_DCTL_INITU1ENA | DWC3_DCTL_ACCEPTU2ENA | DWC3_DCTL_INITU2ENA)));
    puts("PASS: SuperSpeed only when asked for and when the FIFOs hold the packets; no U1 or U2");

    /* Every descriptor walks to its end, and each endpoint has its companion. */
    p = dwc3_descriptor(dev, 2, 0, 2, &n);
    assert(n == 128 && p[2] == 128 && p[4] == 3);
    for (at = 0; at < n; at += p[at]) {
        assert(p[at] >= 2 && at + p[at] <= n);
        if (p[at + 1] == 5) {
            const uint8_t *c = p + at + 7;
            unsigned size = p[at + 4] | p[at + 5] << 8;
            endpoints++;
            assert(c[0] == 6 && c[1] == 0x30 && size == ((p[at + 3] & 3) == 3 ? 16 : 1024));
            assert(c[2] == ((p[at + 2] & 15) == 3 ? 3 : 0));
        }
    }
    assert(at == n && endpoints == 5);
    p = dwc3_descriptor(dev, 15, 0, 2, &n);
    assert(n == 42 && p[2] == 42 && p[4] == 3);
    for (at = 5, endpoints = 0; at < n; at += p[at]) { assert(p[at + 1] == 0x10); endpoints++; }
    assert(at == n && endpoints == 3);
    assert(!dwc3_descriptor(dev, 6, 0, 2, &n) && !dwc3_descriptor(dev, 7, 0, 2, &n));
    puts("PASS: SuperSpeed configuration with companions, object store, no qualifier");

    assert(!dwc3_start(dev) && !dwc3_super_speed(dev));
    connect(DWC3_DSTS_SUPERSPEED_PLUS);
    assert(dwc3_super_speed(dev) == 5 && dwc3_super_link_up(dev));
    assert(packet(0) == 512 && packet(1) == 512 && packet(4) == 1024 && packet(5) == 1024 && packet(6) == 1024 && packet(7) == 1024);
    assert(burst(6) == 3 && burst(7) == 3 && !burst(4) && !burst(5) && !burst(0));
    p = get(1, 18, 18); assert(p[2] == 0x10 && p[3] == 3 && p[7] == 9 && p[8] == 0x09 && p[9] == 0x12);
    p = get(15, 5, 5); assert(p[1] == 15 && p[2] == 42);
    p = get(2, 255, 128); assert(p[1] == 2);
    setup(0x80, 6, 6 << 8, 0, 10); refused();
    setup(0, 0x31, 40, 0, 0); accepted();                          /* SET_ISOCH_DELAY */
    setup(0, 0x30, 0, 0, 6); not_ready(0, DEPEVT_STATUS_CONTROL_DATA);  /* SET_SEL: a whole packet is armed */
    assert(eptrb(0)->size == 512); memcpy(dma + 8192, "\1\2\3\4\5\6", 6); complete(0, 506);
    not_ready(1, DEPEVT_STATUS_CONTROL_STATUS); assert(trbtype(1) == DWC3_TRBCTL_CONTROL_STATUS3); complete(1, 0);
    setup(0, 5, 9, 0, 0); accepted();
    setup(0, 9, 1, 0, 0); accepted();
    assert(dwc3_configured(dev));
    setup(0, 3, 48, 0, 0); refused();                              /* U1 */
    setup(0, 3, 49, 0, 0); refused();                              /* U2 */
    setup(0, 1, 48, 0, 0); accepted();
    setup(1, 3, 0, 0x0302, 0); accepted();                         /* FUNCTION_SUSPEND, interface 2 */
    setup(1, 3, 0, 0x0305, 0); refused();
    /* The line coding still works, and SET_SEL's bytes did not end up in it. */
    setup(0xa1, 0x21, 0, 0, 7); not_ready(1, DEPEVT_STATUS_CONTROL_DATA);
    assert(dma[8192 + 4096] == 0 && dma[8192 + 4096 + 1] == 0xc2); complete(1, 0);
    not_ready(0, DEPEVT_STATUS_CONTROL_STATUS); complete(0, 0);
    setup(0x21, 0x20, 0, 0, 7); not_ready(0, DEPEVT_STATUS_CONTROL_DATA);
    assert(eptrb(0)->size == 512); memcpy(dma + 8192, "1234567", 7); complete(0, 505);
    not_ready(1, DEPEVT_STATUS_CONTROL_STATUS); complete(1, 0);
    setup(0x21, 0x22, 1, 0, 0); accepted();
    puts("PASS: a USB 3 host's enumeration at 10 Gbit/s: 512-byte control packets, SET_SEL, U1 and U2 refused");

    /* The block bridge's messages fit SuperSpeed's packets. */
    assert(!(UXBK_OUT_ARM_BYTES % 1024) && UXBK_OUT_ARM_BYTES >= UXBK_MESSAGE_BYTES);
    assert(dwc3_vendor_submit(dev, 0, window, window_bus, UXBK_OUT_ARM_BYTES - 512) == -1);
    assert(dwc3_vendor_submit(dev, 0, window, window_bus, UXBK_OUT_ARM_BYTES) == 0);
    assert(dwc3_vendor_submit(dev, 1, window + 4096 * 33, window_bus + 4096 * 33, 1024) == -1);
    assert(dwc3_vendor_submit(dev, 1, window + 4096 * 33, window_bus + 4096 * 33, 32) == 0);
    complete(7, 0); complete(6, UXBK_OUT_ARM_BYTES - UXBK_MESSAGE_BYTES);
    dwc3_vendor_status(dev, &v); assert(v.in_done && !v.in_result && v.out_done && v.out_actual == UXBK_MESSAGE_BYTES);
    /* The console: 1024 bytes are a whole packet and need an empty one after them, 512 do not. */
    { uint8_t text[1024]; memset(text, 'x', sizeof(text));
      assert(dwc3_queue(dev, text, 512) == 512); dwc3_poll(dev, 1); assert(eptrb(5)->size == 512); complete(5, 0);
      assert(!(eptrb(5)->ctrl & DWC3_TRB_CTRL_HWO));
      assert(dwc3_queue(dev, text, 1024) == 1024); dwc3_poll(dev, 1); assert(eptrb(5)->size == 1024); complete(5, 0);
      assert((eptrb(5)->ctrl & DWC3_TRB_CTRL_HWO) && eptrb(5)->size == 0); complete(5, 0); }
    puts("PASS: block and console transfers in 1024-byte packets");

    /* The port drops and the host enumerates again, without any recovery here: every endpoint starts at sequence number 0, as the host's
     * side does. The second connection of 2026-12-27 carried no disk data because they went on counting. */
    { unsigned ep, before = resources;
      for (ep = 3; ep < 8; ep++) sequence[ep] = ep;
      connect(DWC3_DSTS_SUPERSPEED_PLUS);
      setup(0, 9, 1, 0, 0); accepted();
      for (ep = 3; ep < 8; ep++) assert(!sequence[ep] && packet(ep) == (ep == 3 ? 16 : 1024) && burst(ep) == (ep > 5 ? 3 : 0));
      assert(resources == before);
      assert(!dwc3_data_transfers(dev) && !dwc3_vendor_submit(dev, 1, window, window_bus, 32));
      assert(dwc3_queue(dev, "x", 1) == 1); setup(0x21, 0x22, 1, 0, 0); accepted(); dwc3_poll(dev, 1); complete(5, 0);
      assert(!dwc3_data_transfers(dev)); complete(7, 0); assert(dwc3_data_transfers(dev) == 1); }
    puts("PASS: a second connection starts its sequence numbers anew; the console does not stand in for the disk");

    /* A recovery on the bus keeps the sizes of the connection. */
    assert(!dwc3_recover(dev) && packet(0) == 512 && packet(7) == 1024 && burst(7) == 3);
    /* The link leaves U0. */
    regs[DWC3_DSTS / 4] |= 6u << 18; assert(!dwc3_super_link_up(dev)); regs[DWC3_DSTS / 4] &= ~(15u << 18);
    /* The host may take the same device at high speed. */
    connect(DWC3_DSTS_HIGHSPEED);
    assert(!dwc3_super_speed(dev) && packet(0) == 64 && packet(5) == 512 && packet(7) == 512 && !burst(7));
    p = get(1, 18, 18); assert(p[2] == 0x10 && p[3] == 2 && p[7] == 64);
    p = get(2, 255, 98); assert(p[2] == 98);
    setup(0, 0x30, 0, 0, 6); refused();
    /* And the fallback offers nothing else any more. */
    (void)dwc3_soft_disconnect(dev);
    dwc3_limit_speed(dev, 0); assert(dwc3_max_speed(dev) == 0);
    assert(!dwc3_reinit(dev, 0) && (regs[DWC3_DCFG / 4] & 7) == DWC3_DCFG_HIGHSPEED && !dwc3_start(dev));
    connect(DWC3_DSTS_HIGHSPEED);
    setup(0, 9, 1, 0, 0); accepted(); assert(dwc3_configured(dev));
    dwc3_limit_speed(dev, 5); assert(dwc3_max_speed(dev) == 0);
    /* A block reset of the controller takes the firmware's set-up with it: dwc3_reinit writes it back, and says so. */
    hardware(0x33313130, 781, 781); regs[DWC3_GSBUSCFG0 / 4] = 0xe; regs[DWC3_GRXFIFOSIZ(0) / 4] = 0x385;
    assert(!init(all) && !dwc3_start(dev) && dwc3_kept_restored(dev, 0) == 0);
    connect(DWC3_DSTS_SUPERSPEED_PLUS); assert(!dwc3_data_transfers(dev));
    setup(0, 9, 1, 0, 0); accepted(); assert(!dwc3_data_transfers(dev));
    assert(!dwc3_vendor_submit(dev, 1, window, window_bus, 32)); complete(7, 0); assert(dwc3_data_transfers(dev) == 1);
    (void)dwc3_soft_disconnect(dev);
    hardware(0x33313130, 42, 42);
    assert(!dwc3_reinit(dev, 0));
    { uint32_t found[DWC3_KEPT]; assert(dwc3_kept_restored(dev, found) == 4 && found[3] == 42 && dwc3_kept_offset(3) == DWC3_GTXFIFOSIZ(3)); }
    assert(regs[DWC3_GTXFIFOSIZ(2) / 4] == 781 && regs[DWC3_GTXFIFOSIZ(3) / 4] == 781 && regs[DWC3_GSBUSCFG0 / 4] == 0xe && regs[DWC3_GRXFIFOSIZ(0) / 4] == 0x385);
    assert(!dwc3_start(dev)); connect(DWC3_DSTS_SUPERSPEED_PLUS); assert(!dwc3_data_transfers(dev));
    puts("PASS: recovery at SuperSpeed, the same device at high speed, and the fallback");
    return 0;
}
