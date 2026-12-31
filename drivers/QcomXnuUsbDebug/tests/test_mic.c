/* SPDX-License-Identifier: MIT
 * The optional microphone of the shared DWC3 core, against a register and DMA model with twelve endpoints: descriptors, the alternate setting,
 * the ring of isochronous transfers with a slow and a stopped poll, and the sound ring with two clocks. */
#include "usb/Dwc3.h"
#include "usb/Dwc3Regs.h"
#include "usb/MicRing.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

_Alignas(4096) static uint8_t dma[DWC3_DMA_BYTES];
_Alignas(8) static uint8_t context[DWC3_CONTEXT_BYTES];
static uint32_t regs[0xd000 / 4], producer, connected = DWC3_DSTS_HIGHSPEED;
static unsigned commands[12][16], refuse, last_frame;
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
    if (reg >= DWC3_DEPCMD(0) && reg <= DWC3_DEPCMD(11) && (reg & 15) == 12) {
        unsigned ep = (reg - DWC3_DEPCMD(0)) / 16, cmd = value & 15;
        assert(ep != 2 && ep != 8 && ep != 10);
        commands[ep][cmd]++;
        regs[reg / 4] = cmd;
        if (cmd == DWC3_DEPCMD_SETEPCONFIG && ep == 11) assert(((regs[DWC3_DEPCMDPAR0(11) / 4] >> 17) & 15) == 5 && ((regs[DWC3_DEPCMDPAR0(11) / 4] >> 1) & 3) == 1);
        if (cmd == DWC3_DEPCMD_STARTTRANSFER && ep == 11) {
            last_frame = value >> 16;
            if (refuse) { refuse--; regs[reg / 4] |= 2u << 12; return; }
        }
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
static void device(unsigned total, unsigned in, unsigned fifo5)
{
    memset(regs, 0, sizeof(regs)); memset(commands, 0, sizeof(commands)); producer = 0;
    regs[DWC3_GSNPSID / 4] = 0x3331310a;
    regs[DWC3_GHWPARAMS0 / 4] = 64u << 8;
    regs[DWC3_GHWPARAMS1 / 4] = 1u << 15;
    regs[DWC3_GHWPARAMS3 / 4] = (total << 12) | (in << 18);
    regs[DWC3_GTXFIFOSIZ(3) / 4] = 0x200; regs[DWC3_GTXFIFOSIZ(4) / 4] = 0x40; regs[DWC3_GTXFIFOSIZ(5) / 4] = fifo5;
    regs[DWC3_DSTS / 4] = DWC3_DSTS_DEVCTRLHLT;
    assert(!dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma), DWC3_FEATURE_VENDOR_BULK));
    assert(!dwc3_start(dev));
}

static struct dwc3_trb *ring = (void *)(dma + 4096 + 1024);
static int16_t next;
static unsigned taken;
static void take(void *cookie, int16_t *out) { assert(cookie == &next); for (unsigned i = 0; i < DWC3_MIC_PIECE; i++) out[i] = next++; taken++; }
static void ask(uint32_t frame) { regs[DWC3_DSTS / 4] = connected | (frame & 0x3fff) << 3; event(11u << 1 | DWC3_DEPEVT_XFERNOTREADY << 6 | (frame & 0xffff) << 16); assert(dwc3_poll(dev, 32) == 1); }
/* The controller sends n packets; the sound has to go on where it was. */
static unsigned place;
static int16_t heard;
static void send(unsigned n, unsigned status)
{
    for (; n; n--) {
        struct dwc3_trb *t = ring + place;
        const int16_t *pcm = (void *)(dma + (t->bpl - (uint32_t)dma_bus));
        assert(t->ctrl & DWC3_TRB_CTRL_HWO && !(t->ctrl & DWC3_TRB_CTRL_LST) && (t->ctrl & (63u << 4)) == DWC3_TRBCTL_ISOCHRONOUS_FIRST && t->size == 96);
        assert(!!(t->ctrl & DWC3_TRB_CTRL_IOC) == (place % 4 == 3));
        for (unsigned i = 0; i < 48; i++) assert(pcm[i] == heard++);
        t->ctrl &= ~DWC3_TRB_CTRL_HWO; t->size = status << 28;
        if (++place == 12) { assert((ring[12].ctrl & (63u << 4)) == DWC3_TRBCTL_LINK_TRB && ring[12].ctrl & DWC3_TRB_CTRL_HWO && ring[12].bpl == dma_bus + 5120); place = 0; }
    }
}
static struct mic_ring sound;
/* A tone from a writer whose clock is off: no gap and no jump between two samples. */
static void drift(double ppm, unsigned piece)
{
    int16_t in[2048], out[MIC_RING_PIECE], before = 0;
    double due = 0; unsigned long long n = 0, quiet = 0;
    unsigned starts = sound.starts, dry = sound.dry;
    for (unsigned k = 0; k < 60 * 250; k++) {
        for (due += MIC_RING_PIECE * (1 + ppm / 1e6); due >= piece; due -= piece) {
            for (unsigned i = 0; i < piece; i++) in[i] = (int16_t)lrint(10000 * sin((double)n++ * 0.05));
            mic_ring_put(&sound, in, piece);
        }
        mic_ring_take(&sound, out);
        /* Large pieces may ask for more distance in the first second, never later. */
        if (k == 250) { assert(sound.starts - starts <= 4 && sound.starts - starts == sound.dry - dry + 1); starts = sound.starts - 1; dry = sound.dry; }
        if (!sound.playing) { quiet++; continue; }
        for (unsigned i = 0; i < MIC_RING_PIECE; before = out[i++]) if (k > 250) assert(abs(out[i] - before) < 520);
    }
    assert(sound.starts == starts + 1 && sound.dry == dry && quiet < 80);
    printf("mic: %+.0f ppm, pieces of %u: %.0f ms behind\n", ppm, piece, sound.distance / 48.0);
    for (unsigned k = 0; k < 90; k++) mic_ring_take(&sound, out);
    assert(!sound.playing && sound.dry == dry + 1 && !out[0] && !out[MIC_RING_PIECE - 1]);
}
int main(void)
{
    size_t n; uint32_t counts[3];
    const uint32_t on = 1u << 11;
    /* Only next to the mouse and keyboard, and not without a FIFO. */
    device(32, 16, 0x40); connect(); assert(dwc3_descriptor(dev, 2, 0, 0, &n) && n == 98 && dwc3_mic_state(dev, counts) == 0 && !dwc3_descriptor(dev, 3, 4, 0, &n));
    device(32, 16, 1); dwc3_hid_offer(dev, 1); connect(); assert(dwc3_descriptor(dev, 2, 0, 0, &n) && n == 123 && dwc3_mic_state(dev, 0) == -1 && !commands[11][DWC3_DEPCMD_SETEPCONFIG]);
    device(32, 16, 0x40); dwc3_hid_offer(dev, 1); dwc3_mic_source(dev, take, &next); connect();
    for (unsigned k = 0; k < 4; k++) {
        const uint8_t *p = dwc3_descriptor(dev, k & 2 ? 7 : 2, 0, k & 1, &n);
        const int full = (k & 1) != (k >> 1);
        unsigned interfaces = 0, endpoints = 0, audio = 0;
        assert(n == 222 && p[2] == n && p[4] == 6);
        for (size_t at = 0; at < n; at += p[at]) {
            assert(p[at]);
            interfaces += p[at + 1] == 4 && !p[at + 3]; endpoints += p[at + 1] == 5;
            if (p[at + 1] == 0x24 && at > 130 && !audio) { assert(p[at + 5] == 9 + 12 + 9); audio = 1; }
            if (p[at + 1] == 5 && p[at + 2] == 0x85) assert(p[at] == 9 && p[at + 3] == 0x0d && p[at + 4] == 96 && p[at + 6] == (full ? 1 : 4));
        }
        assert(interfaces == 6 && endpoints == 7 && audio);
    }
    const uint8_t *name = dwc3_descriptor(dev, 3, 4, 0, &n); assert(n == 38 && name[0] == 38 && name[2] == 'G');
    setup(1, 11, 1, 5, 0); assert(stalled());                                          /* not configured yet */
    setup(0, 9, 1, 0, 0); status_in(); assert(dwc3_mic_state(dev, 0) == 1 && !(regs[DWC3_DALEPENA / 4] & on));
    setup(1, 11, 2, 5, 0); assert(stalled());
    ask(80); assert(!commands[11][DWC3_DEPCMD_STARTTRANSFER]);                         /* no alternate setting, no stream */
    setup(1, 11, 1, 5, 0); status_in(); assert(dwc3_mic_state(dev, 0) == 2 && regs[DWC3_DALEPENA / 4] & on);
    setup(0x81, 10, 0, 5, 1); assert(answer() == 1 && dma[8192 + 4096] == 1);
    /* The stream: from a microframe ahead of now, a multiple of eight, also when it was refused once and when the short counter went round. */
    refuse = 1; ask(0x7ffe); assert(commands[11][DWC3_DEPCMD_STARTTRANSFER] == 2 && taken == 3 && last_frame == ((0x7ffe + 48) & ~7u));
    regs[DWC3_DSTS / 4] = connected | 5u << 3;
    for (unsigned k = 0; k < 40; k++) { send(k % 7 + 1, 0); assert(dwc3_poll(dev, 32) == 0); }
    assert(commands[11][DWC3_DEPCMD_UPDATETRANSFER] && !commands[11][DWC3_DEPCMD_ENDTRANSFER]);
    send(1, DWC3_TRBSTS_MISSED_ISOC); send(3, 0); dwc3_poll(dev, 32); dwc3_mic_state(dev, counts); assert(counts[1] == 1 && counts[2] == 1);
    /* Nobody polled for too long: ended, and begun again when the controller asks. */
    while (ring[place].ctrl & DWC3_TRB_CTRL_HWO) send(1, 0);
    dwc3_poll(dev, 32); assert(commands[11][DWC3_DEPCMD_ENDTRANSFER] == 1);
    place = 0; heard = next; event(11u << 1 | DWC3_DEPEVT_XFERNOTREADY << 6 | 0x4000u << 16); assert(dwc3_poll(dev, 32) == 1);
    assert(last_frame == ((0x4000 + 5 + 24) & ~7u)); send(5, 0); dwc3_poll(dev, 32);
    dwc3_mic_state(dev, counts); assert(counts[1] == 2);
    /* Refused every time: the controller is asked to ask again, and the console goes on. */
    setup(1, 11, 0, 5, 0); status_in(); assert(dwc3_mic_state(dev, 0) == 1 && !(regs[DWC3_DALEPENA / 4] & on));
    setup(1, 11, 1, 5, 0); status_in(); refuse = 3; ask(800); ask(1600); dwc3_mic_state(dev, counts); assert(counts[1] == 3 && !refuse);
    /* A reset while it runs, full speed after it, and a recovery. */
    connected = DWC3_DSTS_FULLSPEED1; regs[DWC3_DSTS / 4] = connected; connect(); assert(dwc3_mic_state(dev, 0) == 0);
    setup(0, 9, 1, 0, 0); status_in(); setup(1, 11, 1, 5, 0); status_in(); ask(101); assert(last_frame == 104);
    assert(!dwc3_recover(dev)); producer = 0; connect(); setup(0, 9, 1, 0, 0); status_in(); setup(1, 11, 1, 5, 0); status_in(); ask(7); assert(last_frame == 10);
    dwc3_hid_offer(dev, 0); connect(); assert(dwc3_mic_state(dev, 0) == 0 && dwc3_descriptor(dev, 2, 0, 0, &n) && n == 98);
    drift(0, 480); drift(300, 480); drift(-300, 960); drift(80, 1024);
    puts("mic: descriptors, stream, refusals, a late poll and two clocks passed");
    return 0;
}
