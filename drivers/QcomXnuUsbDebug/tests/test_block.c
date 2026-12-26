/* SPDX-License-Identifier: MIT
 * UXBK block bridge: the composite descriptors, the vendor bulk endpoints of the shared DWC3 core (against a
 * register/DMA model with eight endpoints) and the protocol codec. */
#include "usb/Dwc3.h"
#include "usb/Dwc3Regs.h"
#include "include/UxbkProtocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

_Alignas(4096) static uint8_t dma[DWC3_DMA_BYTES];
_Alignas(4096) static uint8_t window[2 * 4096 * 33];
_Alignas(4096) static uint8_t other_dma[DWC3_DMA_BYTES];
_Alignas(8) static uint8_t context[DWC3_CONTEXT_BYTES];
static uint32_t regs[0xd000 / 4], producer;
static unsigned commands[8][16], window_syncs, window_from_syncs, ep7_fifo = 99;
static const uint64_t dma_bus = UINT64_C(0x90000000), window_bus = UINT64_C(0x90010000);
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
        if (value & DWC3_DCTL_RUN_STOP) regs[DWC3_DSTS / 4] &= ~DWC3_DSTS_DEVCTRLHLT;
        else regs[DWC3_DSTS / 4] |= DWC3_DSTS_DEVCTRLHLT;
    }
    if (reg >= DWC3_DEPCMD(0) && reg <= DWC3_DEPCMD(7) && (reg & 15) == 12) {
        unsigned ep = (reg - DWC3_DEPCMD(0)) / 16, cmd = value & 15;
        commands[ep][cmd]++;
        regs[reg / 4] = cmd;
        if (cmd == DWC3_DEPCMD_SETEPCONFIG && ep == 7) ep7_fifo = (regs[DWC3_DEPCMDPAR0(7) / 4] >> 17) & 15;
        if (cmd == DWC3_DEPCMD_STARTTRANSFER) {
            uint64_t trb_bus = (uint64_t)regs[DWC3_DEPCMDPAR0(ep) / 4] << 32 | regs[DWC3_DEPCMDPAR1(ep) / 4];
            assert(trb_bus == dma_bus + 4096 + ep * 64);
            regs[reg / 4] |= 1u << 16;
        }
    }
}
static void delay(void *c, uint32_t n) { (void)c; (void)n; }
static void dma_sync(void *c, void *p, size_t n, enum dwc3_sync_direction dir)
{
    (void)c;
    if ((uint8_t *)p >= window && (uint8_t *)p < window + sizeof(window)) {
        assert((uint8_t *)p + n <= window + sizeof(window));
        window_syncs++;
        if (dir == DWC3_FROM_DEVICE) window_from_syncs++;
        return;
    }
    if ((uint8_t *)p >= other_dma && (uint8_t *)p < other_dma + sizeof(other_dma)) return;
    assert((uint8_t *)p >= dma && (uint8_t *)p + n <= dma + sizeof(dma));
}
static void barrier(void *c) { (void)c; }
static const struct dwc3_platform platform = {0, read32, write32, delay, dma_sync, barrier, 0};
static struct dwc3 *dev = (void *)context;
static const struct dwc3_identity identity = {0x1209, 0x316d, "UniXNU", "Qualcomm XNU Debug", "QcomXnuUsbDebug"};
static struct dwc3_trb *eptrb(unsigned ep) { return (void *)(dma + 4096 + ep * 64); }
static void event(uint32_t e)
{
    memcpy(dma + producer, &e, 4); producer = (producer + 4) % 4096;
    regs[DWC3_GEVNTCOUNT(0) / 4] += 4;
}
static void complete_status(unsigned ep, unsigned residual, unsigned trbsts)
{
    eptrb(ep)->size = residual | (trbsts << 28); eptrb(ep)->ctrl &= ~DWC3_TRB_CTRL_HWO;
    event((ep << 1) | (DWC3_DEPEVT_XFERCOMPLETE << 6));
    assert(dwc3_poll(dev, 32) >= 1);
}
static void complete(unsigned ep, unsigned residual) { complete_status(ep, residual, 0); }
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
static int stalled_setup(void)
{
    /* After a stall the core rearms SETUP immediately and leaves no status stage pending. */
    return (eptrb(0)->ctrl & (63u << 4)) == DWC3_TRBCTL_CONTROL_SETUP;
}
static void status_in(void)
{
    not_ready(1, DEPEVT_STATUS_CONTROL_STATUS); complete(1, 0);
}
static void hardware(unsigned total, unsigned in, unsigned fifo3)
{
    memset(regs, 0, sizeof(regs)); memset(commands, 0, sizeof(commands)); producer = 0;
    regs[DWC3_GSNPSID / 4] = 0x3331310a;
    regs[DWC3_GHWPARAMS1 / 4] = 1u << 15;
    regs[DWC3_GHWPARAMS3 / 4] = (total << 12) | (in << 18);
    regs[DWC3_GTXFIFOSIZ(3) / 4] = fifo3;
    regs[DWC3_DSTS / 4] = DWC3_DSTS_DEVCTRLHLT;
}
static void enumerate(void)
{
    assert(dwc3_start(dev) == 0);
    event(1u | (DWC3_DEVT_USBRST << 8));
    event(1u | (DWC3_DEVT_CONNECTDONE << 8));
    assert(dwc3_poll(dev, 32) == 2);
    setup(0, 9, 1, 0, 0); status_in();
}
static void walk_config(const uint8_t *p, size_t n, unsigned *interfaces, unsigned *endpoints, unsigned *iads,
                        unsigned mps)
{
    size_t offset;
    *interfaces = *endpoints = *iads = 0;
    for (offset = 0; offset < n; offset += p[offset]) {
        assert(p[offset] >= 2 && offset + p[offset] <= n);
        if (p[offset + 1] == 4) (*interfaces)++;
        if (p[offset + 1] == 11) {
            (*iads)++; assert(p[offset] == 8 && p[offset + 2] == 0 && p[offset + 3] == 2 && p[offset + 4] == 2);
        }
        if (p[offset + 1] == 5) {
            (*endpoints)++;
            if (p[offset + 3] == 2) assert((unsigned)(p[offset + 4] | (p[offset + 5] << 8)) == mps);
        }
        if (p[offset + 1] == 4 && p[offset + 2] == 2)
            assert(p[offset + 4] == 2 && p[offset + 5] == 0xff && p[offset + 6] == 0x55 && p[offset + 7] == 0x42);
    }
    assert(offset == n);
}
static void descriptor_tests(void)
{
    size_t n;
    unsigned interfaces, endpoints, iads;
    const uint8_t *p = dwc3_descriptor(dev, 1, 0, 0, &n);
    assert(n == 18 && p[4] == 0xef && p[5] == 2 && p[6] == 1 && p[12] == 1 && p[13] == 1);
    assert(p[8] == 0x09 && p[9] == 0x12 && p[10] == 0x6d && p[11] == 0x31);
    p = dwc3_descriptor(dev, 2, 0, 0, &n);
    assert(n == 98 && p[2] == 98 && p[3] == 0 && p[4] == 3);
    walk_config(p, n, &interfaces, &endpoints, &iads, 512);
    assert(interfaces == 3 && endpoints == 5 && iads == 1);
    /* The CDC-ACM function is byte-identical inside the composite: same descriptors after the IAD. */
    {
        size_t legacy_n;
        const uint8_t *legacy;
        _Alignas(8) static uint8_t other[DWC3_CONTEXT_BYTES];
        uint32_t saved[sizeof(regs) / 4];
        memcpy(saved, regs, sizeof(regs));
        assert(dwc3_init(other, sizeof(other), &platform, &identity, other_dma, dma_bus, sizeof(other_dma)) == 0);
        legacy = dwc3_descriptor((void *)other, 2, 0, 0, &legacy_n);
        assert(legacy_n == 67 && !memcmp(p + 9 + 8, legacy + 9, 67 - 9));
        legacy = dwc3_descriptor((void *)other, 1, 0, 0, &legacy_n);
        assert(legacy[4] == 2 && legacy[12] == 0 && legacy[13] == 1);
        memcpy(regs, saved, sizeof(regs));
    }
    p = dwc3_descriptor(dev, 2, 0, 1, &n);
    walk_config(p, n, &interfaces, &endpoints, &iads, 64);
    assert(n == 98 && interfaces == 3 && endpoints == 5);
    p = dwc3_descriptor(dev, 7, 0, 0, &n);
    assert(n == 98 && p[1] == 7);
    walk_config(p, n, &interfaces, &endpoints, &iads, 64);
    p = dwc3_descriptor(dev, 6, 0, 0, &n);
    assert(n == 10 && p[4] == 0xef && p[5] == 2 && p[6] == 1);
    puts("PASS: composite device (EF/02/01, IAD over the unchanged CDC-ACM pair, vendor interface 2 with 0x03/0x83)");
}
static void protocol_tests(void)
{
    uint8_t buf[UXBK_HEADER_BYTES + UXBK_INFO_BYTES];
    uint32_t status = 99;
    struct uxbk_info info;
    const uint64_t cookie = UINT64_C(0x0807060504030201);
    assert(uxbk_request_encode(buf, UXBK_OP_READ, 7, 0, 100, 0) == 0);
    assert(uxbk_request_encode(buf, UXBK_OP_READ, 7, 0, 100, UXBK_MAX_SECTORS + 1) == 0);
    assert(uxbk_request_encode(buf, UXBK_OP_FLUSH, 7, 0, 1, 0) == 0);
    assert(uxbk_request_encode(buf, 9, 7, 0, 0, 0) == 0);
    assert(uxbk_request_encode(buf, UXBK_OP_FRAME, 7, 1, uxbk_frame_lba(1920, 1080, 0), 0) == 0);
    assert(uxbk_request_encode(buf, UXBK_OP_FRAME, 7, 0xfedcba98, uxbk_frame_lba(1920, 1080, 12000), 150) == 32 + 150 * 512);
    assert(uxbk_get32(buf + 12) == 0xfedcba98 && uxbk_get32(buf + 16) == 12000 && uxbk_get16(buf + 20) == 1920 && uxbk_get16(buf + 22) == 1080);
    assert(uxbk_request_encode(buf, UXBK_OP_WRITE, 7, UXBK_FLAG_FUA, 100, 256) == 32 + 131072);
    assert(uxbk_request_encode(buf, 8, 7, 0, 0, 1) == 0 && uxbk_request_encode(buf, UXBK_OP_PACKAGE, 7, 5, 0, 0) == 0);
    assert(uxbk_request_encode(buf, UXBK_OP_PACKAGE, 7, 5, 1000, 256) == 32 && uxbk_response_payload(UXBK_OP_PACKAGE, 256) == 131072);
    assert(uxbk_request_encode(buf, UXBK_OP_REPORT, 7, 5, UXBK_REPORT_DONE, 1) == 32 + 512 && uxbk_get32(buf + 12) == 5 && uxbk_get32(buf + 16) == 1);
    assert(uxbk_request_encode(buf, UXBK_OP_REPORT, 7, 5, 3 + 64, 64) == 32 + 64 * 512);
    assert(uxbk_request_encode(buf, UXBK_OP_REPORT, 7, 5, UXBK_REPORT_FAILED, 2) == 0);
    assert(uxbk_request_encode(buf, UXBK_OP_REPORT, 7, 5, 0, 2) == 0 && uxbk_response_payload(UXBK_OP_REPORT, 1) == 0);
    assert(uxbk_request_encode(buf, UXBK_OP_READ, 0x11223344, 0, UINT64_C(0x123456789a), 8) == 32);
    assert(!memcmp(buf, "UXBK\1\0\2\0\x44\x33\x22\x11\0\0\0\0\x9a\x78\x56\x34\x12\0\0\0\x08\0\0\0\0\0\0\0", 32));
    /* Every message is 32 + n*512 or 96 bytes: never a whole number of 64- or 512-byte packets. */
    for (uint32_t c = 1; c <= UXBK_MAX_SECTORS; c++) assert(((32 + c * 512) % 64) && ((32 + c * 512) % 512));
    memset(buf, 0, sizeof(buf));
    uxbk_put32(buf, UXBK_MAGIC); uxbk_put16(buf + 4, 1); uxbk_put16(buf + 6, UXBK_OP_READ);
    uxbk_put32(buf + 8, 5); uxbk_put32(buf + 16, 1); uxbk_put32(buf + 20, 512); uxbk_put64(buf + 24, cookie);
    assert(uxbk_response_check(buf, 32 + 512, UXBK_OP_READ, 5, 1, cookie, 1, &status) == UXBK_CHECK_OK && !status);
    assert(uxbk_response_check(buf, 32 + 511, UXBK_OP_READ, 5, 1, cookie, 1, &status) == UXBK_CHECK_MALFORMED);
    assert(uxbk_response_check(buf, 32 + 512, UXBK_OP_READ, 6, 1, cookie, 1, &status) == UXBK_CHECK_STALE);
    assert(uxbk_response_check(buf, 32 + 512, UXBK_OP_READ, 5, 2, cookie, 1, &status) == UXBK_CHECK_MALFORMED);
    assert(uxbk_response_check(buf, 32 + 512, UXBK_OP_WRITE, 5, 1, cookie, 1, &status) == UXBK_CHECK_MALFORMED);
    assert(uxbk_response_check(buf, 32 + 512, UXBK_OP_READ, 5, 1, cookie + 1, 1, &status) == UXBK_CHECK_WRONG_IMAGE);
    assert(uxbk_response_check(buf, 31, UXBK_OP_READ, 5, 1, cookie, 1, &status) == UXBK_CHECK_MALFORMED);
    uxbk_put32(buf + 12, UXBK_EROFS); uxbk_put32(buf + 20, 0);
    assert(uxbk_response_check(buf, 32, UXBK_OP_READ, 5, 1, cookie, 1, &status) == UXBK_CHECK_OK && status == UXBK_EROFS);
    buf[0] ^= 1;
    assert(uxbk_response_check(buf, 32, UXBK_OP_READ, 5, 1, cookie, 1, &status) == UXBK_CHECK_MALFORMED);
    memset(buf, 0, sizeof(buf));
    uxbk_put64(buf + 32, UINT64_C(1) << 26); uxbk_put32(buf + 40, 512); uxbk_put32(buf + 44, UXBK_INFO_OVERLAY);
    uxbk_put32(buf + 48, UXBK_MAX_TRANSFER); uxbk_put32(buf + 52, 1);
    for (unsigned i = 0; i < 16; i++) buf[56 + i] = (uint8_t)(i + 1);
    memcpy(buf + 72, "uxbk-test", 9);
    assert(uxbk_info_decode(buf + 32, &info) == 1 && info.bytes == (UINT64_C(1) << 26) &&
           !strcmp(info.label, "uxbk-test") && uxbk_info_cookie(&info) == cookie);
    uxbk_put32(buf + 40, 4096); assert(uxbk_info_decode(buf + 32, &info) == 0);
    uxbk_put32(buf + 40, 512); uxbk_put64(buf + 32, 1000); assert(uxbk_info_decode(buf + 32, &info) == 0);
    puts("PASS: UXBK request encoding, response tag/op/count/length/cookie checks, INFO decoding");
}
int main(void)
{
    struct dwc3_vendor_status v;
    size_t n;
    protocol_tests();
    /* Without enough endpoints or the EP3 IN FIFO the feature is refused and the device stays CDC-only. */
    hardware(6, 3, 0x100);
    assert(dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma),
                        DWC3_FEATURE_VENDOR_BULK) == 0);
    dwc3_vendor_status(dev, &v); assert(v.state == DWC3_VENDOR_NO_ENDPOINTS);
    assert(dwc3_descriptor(dev, 2, 0, 0, &n) && n == 67 && !commands[6][DWC3_DEPCMD_SETEPCONFIG]);
    hardware(8, 4, 0);
    assert(dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma),
                        DWC3_FEATURE_VENDOR_BULK) == 0);
    dwc3_vendor_status(dev, &v); assert(v.state == DWC3_VENDOR_NO_FIFO);
    assert(dwc3_descriptor(dev, 2, 0, 0, &n) && n == 67);
    hardware(8, 4, 0x100);
    assert(dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma), 0) == 0);
    dwc3_vendor_status(dev, &v); assert(v.state == DWC3_VENDOR_OFF && dwc3_descriptor(dev, 2, 0, 0, &n) && n == 67);
    assert(dwc3_vendor_submit(dev, 1, window, window_bus, 32) == -1);
    puts("PASS: feature off or unsupported hardware keeps the exact CDC-only device");

    hardware(16, 8, 0x100);
    assert(dwc3_init_ex(context, sizeof(context), &platform, &identity, dma, dma_bus, sizeof(dma),
                        DWC3_FEATURE_VENDOR_BULK) == 0);
    dwc3_vendor_status(dev, &v); assert(v.state == DWC3_VENDOR_ON && v.fifo == 0x100);
    assert(commands[6][DWC3_DEPCMD_SETEPCONFIG] == 1 && commands[7][DWC3_DEPCMD_SETEPCONFIG] == 1);
    assert(ep7_fifo == 3); /* EP3 IN uses TX FIFO 3 */
    descriptor_tests();
    assert(dwc3_vendor_submit(dev, 1, window, window_bus, 32) == -1); /* not configured yet */
    enumerate();
    assert(regs[DWC3_DALEPENA / 4] == (3u | (1u << 3) | (1u << 4) | (1u << 5) | (1u << 6) | (1u << 7)));
    dwc3_vendor_status(dev, &v); assert(v.configured);
    /* Interface 2 requests and endpoint 0x03/0x83 halts are accepted; interface 3 still stalls. */
    setup(0x81, 0, 0, 2, 2); not_ready(1, DEPEVT_STATUS_CONTROL_DATA); complete(1, 0);
    not_ready(0, DEPEVT_STATUS_CONTROL_STATUS); complete(0, 0);
    setup(1, 11, 0, 2, 0); status_in();
    setup(2, 1, 0, 0x83, 0); status_in(); assert(commands[7][DWC3_DEPCMD_CLEARSTALL] == 1);
    setup(2, 1, 0, 0x03, 0); status_in(); assert(commands[6][DWC3_DEPCMD_CLEARSTALL] == 1);
    setup(1, 11, 0, 3, 0); assert(stalled_setup());
    setup(2, 1, 0, 0x84, 0); assert(stalled_setup() && commands[0][DWC3_DEPCMD_SETSTALL] == 2);
    puts("PASS: SET_CONFIGURATION enables EP 6/7; interface 2 and its endpoint halts handled, others stall");

    /* Argument rules: IN never a whole number of packets, OUT always whole packets. */
    assert(dwc3_vendor_submit(dev, 1, window, window_bus, 512) == -1);
    assert(dwc3_vendor_submit(dev, 0, window, window_bus, 100) == -1);
    assert(dwc3_vendor_submit(dev, 0, window, window_bus + 1, 512) == -1);
    assert(dwc3_vendor_submit(dev, 0, window, window_bus, 0) == -1);
    /* One exchange: OUT armed for a whole response, IN carries a 32 + 512-byte request. */
    {
        uint8_t *req = window, *resp = window + 4096 * 33;
        const uint64_t resp_bus = window_bus + 4096 * 33;
        unsigned before = window_syncs;
        assert(dwc3_vendor_submit(dev, 0, resp, resp_bus, UXBK_OUT_ARM_BYTES) == 0);
        assert(dwc3_vendor_submit(dev, 0, resp, resp_bus, UXBK_OUT_ARM_BYTES) == -1); /* already armed */
        assert(dwc3_vendor_submit(dev, 1, req, window_bus, 32 + 512) == 0);
        assert(window_syncs == before + 2);
        assert(eptrb(6)->bpl == (uint32_t)resp_bus && eptrb(6)->size == UXBK_OUT_ARM_BYTES);
        assert(eptrb(7)->bpl == (uint32_t)window_bus && eptrb(7)->bph == 0 && eptrb(7)->size == 32 + 512);
        assert(eptrb(7)->ctrl & DWC3_TRB_CTRL_HWO);
        dwc3_vendor_status(dev, &v); assert(v.in_active && v.out_active && !v.in_done && !v.out_done);
        complete(7, 0);
        dwc3_vendor_status(dev, &v); assert(v.in_done && !v.in_active && v.in_result == 0 && v.in_actual == 544);
        before = window_from_syncs;
        complete(6, UXBK_OUT_ARM_BYTES - 96);
        dwc3_vendor_status(dev, &v);
        assert(v.out_done && v.out_actual == 96 && v.out_result == 0 && window_from_syncs == before + 1);
        /* A failed TRB is reported to the block layer, not latched as a console failure. */
        assert(dwc3_vendor_submit(dev, 0, resp, resp_bus, 512) == 0);
        complete_status(6, 0, 1);
        dwc3_vendor_status(dev, &v); assert(v.out_done && v.out_result == -8);
        /* Cancel ends an armed transfer; the buffer is free again. */
        assert(dwc3_vendor_submit(dev, 1, req, window_bus, 32) == 0);
        before = commands[7][DWC3_DEPCMD_ENDTRANSFER];
        assert(dwc3_vendor_cancel(dev, 1) == 0 && commands[7][DWC3_DEPCMD_ENDTRANSFER] == before + 1);
        dwc3_vendor_status(dev, &v); assert(!v.in_active && !v.in_done);
        complete(7, 0); /* a completion racing the cancel is ignored */
        dwc3_vendor_status(dev, &v); assert(!v.in_done);
        /* Bus reset: both transfers are ended and the generation moves on. */
        assert(dwc3_vendor_submit(dev, 0, resp, resp_bus, 512) == 0);
        assert(dwc3_vendor_submit(dev, 1, req, window_bus, 32) == 0);
        uint32_t generation = v.generation;
        unsigned end6 = commands[6][DWC3_DEPCMD_ENDTRANSFER], end7 = commands[7][DWC3_DEPCMD_ENDTRANSFER];
        event(1u | (DWC3_DEVT_USBRST << 8));
        assert(dwc3_poll(dev, 32) == 1);
        dwc3_vendor_status(dev, &v);
        assert(v.generation != generation && !v.in_active && !v.out_active && !v.configured);
        assert(commands[6][DWC3_DEPCMD_ENDTRANSFER] == end6 + 1 && commands[7][DWC3_DEPCMD_ENDTRANSFER] == end7 + 1);
        assert(dwc3_vendor_submit(dev, 1, req, window_bus, 32) == -1);
        event(1u | (DWC3_DEVT_CONNECTDONE << 8));
        assert(dwc3_poll(dev, 32) == 1);
        setup(0, 9, 1, 0, 0); status_in();
        /* SET_CONFIGURATION again (host re-config) also aborts and advances the generation. */
        assert(dwc3_vendor_submit(dev, 1, req, window_bus, 32) == 0);
        dwc3_vendor_status(dev, &v); generation = v.generation;
        setup(0, 9, 1, 0, 0); status_in();
        dwc3_vendor_status(dev, &v); assert(v.generation != generation && !v.in_active);
        /* dwc3_recover abandons vendor transfers too. */
        assert(dwc3_vendor_submit(dev, 1, req, window_bus, 32) == 0);
        dwc3_vendor_status(dev, &v); generation = v.generation;
        assert(dwc3_recover(dev) == 0);
        producer = 0; /* the model's event writer follows the core's restarted ring */
        dwc3_vendor_status(dev, &v); assert(v.generation != generation && !v.in_active);
        puts("PASS: vendor exchange on external buffers, error reporting, cancel, reset/reconfigure/recover aborts");
    }
    /* The CDC console keeps working next to the vendor function. */
    setup(0x21, 0x22, 1, 0, 0); status_in();
    assert(dwc3_ready(dev));
    assert(dwc3_queue(dev, "console\n", 8) == 8);
    assert(dwc3_poll(dev, 32) == 0 && eptrb(5)->size == 8 && !memcmp(dma + 8192 + 5 * 4096, "console\n", 8));
    complete(5, 0); assert(dwc3_queued(dev) == 0);
    assert(dwc3_stop(dev) == 0);
    puts("PASS: CDC-ACM console output alongside the vendor function; stop");
    return 0;
}
