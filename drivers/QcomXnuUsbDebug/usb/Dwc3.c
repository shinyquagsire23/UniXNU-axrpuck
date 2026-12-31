/* SPDX-License-Identifier: MIT
 * Derived from Asahi Linux m1n1 v1.4.17 usb_dwc3.c. See LICENSE.m1n1 and
 * ../docs/architecture.md. DART, allocation, Apple platform and the second CDC port removed.
 */
#include "Dwc3.h"
#include "Dwc3Regs.h"
#include "Pad2.h"
#include "MicRing.h"

#define EP_COUNT 12u
#define EP_HID_COUNT 10u
#define EP_VENDOR_COUNT 8u
#define EP_LEGACY_COUNT 6u
/* Physical endpoint 2, EP1 OUT, is only the game controller's (dwc3_pad): what a console tells it. That device uses 2 to 5. */
#define EP_TOLD 2u
#define EP_NOTIFY 3u
#define EP_OUT 4u
#define EP_IN 5u
/* Vendor bulk pair of the optional UXBK function: physical endpoint 6 = EP3 OUT, 7 = EP3 IN (FIFO 3). */
#define EP_VOUT 6u
#define EP_VIN 7u
/* The optional mouse and keyboard: physical endpoint 9 = EP4 IN (FIFO 4). Its reports lie behind the TRBs. */
#define EP_HID 9u
#define HID_OFFSET (TRB_OFFSET + 2048u)
/* The optional microphone: physical endpoint 11 = EP5 IN (FIFO 5), isochronous. A ring of 12 TRBs, one for each millisecond, and a link back to the
 * first; they are given and taken back by the cache line, four at a time. The ring lies behind the other endpoints' TRBs, the sound in the part of
 * the buffers of endpoints 2 and 3 that those never use. */
#define EP_MIC 11u
/* The Pro Controller's own microphone: physical endpoint 7 = EP3 IN (FIFO 3), two channels. */
#define EP_PAD_MIC 7u
#define MIC_TRB_OFFSET (TRB_OFFSET + 1024u)
#define MIC_GROUPS 3u
#define MIC_PACKET 96u                     /* one channel; the controller's has two */
#define MIC_ROOM 192u
#define MIC_OFFSET (BUFFER_OFFSET + 2u * EP_BUFFER_BYTES + 1024u)
/* The Pro Controller's headset: physical endpoint 6 = EP3 OUT, 48 kHz, two channels. Its descriptor says interval 1: a packet a
 * millisecond at full speed, and at high speed one every microframe, 24 bytes each (v680 was there by mistake and heard an eighth of the sound). The
 * same kind of ring, 16 ms long in four groups; the sound of each lies behind the short messages in a buffer of the endpoints 1, 3, 4 and 5. */
#define EP_EAR 6u
#define EAR_GROUPS 4u
#define EAR_TRB_OFFSET (MIC_TRB_OFFSET + 512u)
#define EAR_FAST 32u                       /* packets of a group at high speed */
#define EAR_FAST_ROOM 96u
#define EVENT_BYTES 4096u
#define TRB_OFFSET 4096u
#define BUFFER_OFFSET 8192u
#define EP_BUFFER_BYTES 4096u
#define TX_BYTES DWC3_TX_BYTES
#define COMMAND_POLLS 10000u
#define CONFIG_ACTION_MODIFY (2u << 30)
/* What configure_ep does: the first set-up with its transfer resource; new sizes for an endpoint that stays; the endpoint anew with the
 * resource it has, which also puts its data toggle or sequence number back to 0. */
enum { CONFIGURE_FIRST, CONFIGURE_MODIFY, CONFIGURE_AGAIN };
/* Packets in a row on the vendor endpoints at SuperSpeed. */
#define SUPER_BURST 4u

enum control_state {
    CTRL_SETUP, CTRL_IN_WAIT, CTRL_IN_ACTIVE, CTRL_OUT_WAIT, CTRL_OUT_ACTIVE,
    CTRL_STATUS_IN_WAIT, CTRL_STATUS_IN_ACTIVE, CTRL_STATUS_OUT_WAIT,
    CTRL_STATUS_OUT_ACTIVE
};

struct dwc3 {
    struct dwc3_platform io;
    uint8_t *dma_cpu;
    uint64_t dma_device;
    uint32_t event_offset, tx_head, tx_tail, tx_used, in_length;
    uint32_t rx_head, rx_tail, rx_used, rx_generation;
    uint64_t rx_overflow;
    uint32_t packet_size;
    uint32_t resource[EP_COUNT];
    uint8_t active[EP_COUNT];
    uint8_t tx[TX_BYTES], rx[DWC3_RX_BYTES], line_coding[7], control_reply[256];
    uint16_t control_length;
    uint8_t control_state, control_three_stage, configured, dtr;
    uint8_t zlp_pending, running, initialized, full_speed, usb31, force_full_speed;
    uint32_t link_events[4]; /* USB reset, connect done, disconnect, last connect speed (dwc3_link_events) */
    uint32_t setups, command_failures; /* SETUP packets received, endpoint commands that failed (dwc3_link_counts) */
    uint32_t ep0_events, ep0_not_ready, first_failure; /* dwc3_link_diag; first_failure clears on dwc3_reinit */
    uint8_t max_speed, offered_speed, super_speed, sel_request; /* DCFG speed offered; DSTS speed of a SuperSpeed connection; SET_SEL data expected */
    uint16_t control_packet;
    uint32_t data_transfers;
    int failed;
    uint32_t events, commands, last_event;
    uint64_t dropped;
    uint8_t device_descriptor[18], super_descriptor[18], manufacturer[64], product[64], serial[64];
    /* Optional vendor function. ep_limit is 6 without it, so the CDC-only device never touches EP 6/7. */
    uint8_t vendor, ep_limit, interfaces;
    uint8_t hid_able, hid_wanted, hid; /* the controller can; asked for; part of the present connection */
    uint8_t pad_able, pad; /* the game controller: the controller can; the kind that is on the bus now instead of everything else */
    uint8_t pad_mic, mic_able, mic, mic_alt, mic_group; /* the microphone, next to the mouse and keyboard: the controller can; part of the connection; streaming; the next four TRBs */
    uint8_t ear_alt, ear_group, ear_mute, ear_set; /* the headset: streaming; the next four TRBs; muted; what a SET_CUR is about to change */
    int16_t ear_volume; /* 1/256 dB */
    uint32_t ear_counts[4]; /* packets heard, starts, milliseconds missed or empty, frames in the packets */
    void (*ear_give)(void *, const int16_t *, uint32_t, uint32_t);
    void *ear_cookie;
    uint32_t mic_counts[3]; /* pieces sent, starts, milliseconds missed */
    void (*mic_take)(void *, int16_t *);
    void *mic_cookie;
    uint32_t pad_frame;
    struct pad2 pad2;
    uint32_t vendor_state, vendor_generation, vendor_fifo;
    struct vendor_xfer {
        uint8_t *cpu;
        uint32_t length, actual;
        int32_t result;
        uint8_t done;
    } vx[2];
};

_Static_assert(sizeof(struct dwc3) <= DWC3_CONTEXT_BYTES,
               "DWC3 context exceeds the public storage budget");

static const uint8_t device_descriptor[] = {
    18, 1, 0, 2, 2, 0, 0, 64, 0, 0, 0, 0,
    0, 1, 1, 2, 3, 1
};
static const uint8_t qualifier[] = {10, 6, 0, 2, 2, 0, 0, 64, 1, 0};
#define CONFIG_BYTES(mpslo, mpshi, dtype) \
    9, dtype, 67, 0, 2, 1, 0, 0x80, 50, \
    9, 4, 0, 0, 1, 2, 2, 1, 0, \
    5, 0x24, 0, 0x10, 1, \
    5, 0x24, 1, 0, 1, \
    4, 0x24, 2, 2, \
    5, 0x24, 6, 0, 1, \
    7, 5, 0x81, 3, 16, 0, 10, \
    9, 4, 1, 0, 2, 0x0a, 0, 0, 0, \
    7, 5, 0x02, 2, mpslo, mpshi, 0, \
    7, 5, 0x82, 2, mpslo, mpshi, 0
static const uint8_t config_hs[] = {CONFIG_BYTES(0, 2, 2)};
static const uint8_t config_fs[] = {CONFIG_BYTES(64, 0, 2)};
static const uint8_t other_hs[] = {CONFIG_BYTES(0, 2, 7)};
static const uint8_t other_fs[] = {CONFIG_BYTES(64, 0, 7)};
/* Composite form, only with DWC3_FEATURE_VENDOR_BULK: an IAD groups the unchanged CDC-ACM pair (interfaces 0-1)
 * and interface 2 is the vendor bulk function. 98 = 67 + IAD 8 + interface 9 + two endpoints 14. */
#define VENDOR_CONFIG_BYTES(mpslo, mpshi, dtype, total, count) \
    9, dtype, total, 0, count, 1, 0, 0x80, 50, \
    8, 0x0b, 0, 2, 2, 2, 1, 0, \
    9, 4, 0, 0, 1, 2, 2, 1, 0, \
    5, 0x24, 0, 0x10, 1, \
    5, 0x24, 1, 0, 1, \
    4, 0x24, 2, 2, \
    5, 0x24, 6, 0, 1, \
    7, 5, 0x81, 3, 16, 0, 10, \
    9, 4, 1, 0, 2, 0x0a, 0, 0, 0, \
    7, 5, 0x02, 2, mpslo, mpshi, 0, \
    7, 5, 0x82, 2, mpslo, mpshi, 0, \
    9, 4, 2, 0, 2, 0xff, 0x55, 0x42, 0, \
    7, 5, 0x03, 2, mpslo, mpshi, 0, \
    7, 5, 0x83, 2, mpslo, mpshi, 0
static const uint8_t vconfig_hs[] = {VENDOR_CONFIG_BYTES(0, 2, 2, 98, 3)};
static const uint8_t vconfig_fs[] = {VENDOR_CONFIG_BYTES(64, 0, 2, 98, 3)};
static const uint8_t vother_hs[] = {VENDOR_CONFIG_BYTES(0, 2, 7, 98, 3)};
static const uint8_t vother_fs[] = {VENDOR_CONFIG_BYTES(64, 0, 7, 98, 3)};
static const uint8_t vqualifier[] = {10, 6, 0, 2, 0xef, 2, 1, 64, 1, 0};
_Static_assert(sizeof(vconfig_hs) == 98 && sizeof(config_hs) == 67, "configuration descriptor lengths");
/* The optional mouse and keyboard: 98 + 25 bytes. */
#define HID_REPORT_BYTES 112
#define HID_FUNCTION \
    9, 4, 3, 0, 1, 3, 0, 0, 0, \
    9, 0x21, 0x11, 1, 33, 1, 0x22, HID_REPORT_BYTES, 0, \
    7, 5, 0x84, 3, 16, 0, 4
static const uint8_t hid_report[] = {
    5, 1, 9, 2, 0xa1, 1, 0x85, 1, 9, 1, 0xa1, 0,                                          /* 1: mouse, absolute */
    5, 9, 0x19, 1, 0x29, 3, 0x15, 0, 0x25, 1, 0x95, 3, 0x75, 1, 0x81, 2, 0x95, 1, 0x75, 5, 0x81, 3,
    5, 1, 9, 0x30, 9, 0x31, 0x26, 0xff, 0x7f, 0x75, 16, 0x95, 2, 0x81, 2,
    9, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 8, 0x95, 1, 0x81, 6, 5, 12, 10, 0x38, 2, 0x81, 6, 0xc0, 0xc0,
    5, 1, 9, 6, 0xa1, 1, 0x85, 2, 5, 7,                                                   /* 2: keyboard */
    0x19, 0xe0, 0x29, 0xe7, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2, 0x95, 1, 0x75, 8, 0x81, 3,
    0x19, 0, 0x29, 0xe7, 0x26, 0xe7, 0, 0x95, 6, 0x81, 0, 0xc0};
_Static_assert(sizeof(hid_report) == HID_REPORT_BYTES, "report descriptor length");
static const uint8_t hid_config_hs[] = {VENDOR_CONFIG_BYTES(0, 2, 2, 123, 4), HID_FUNCTION};
static const uint8_t hid_config_fs[] = {VENDOR_CONFIG_BYTES(64, 0, 2, 123, 4), HID_FUNCTION};
static const uint8_t hid_other_hs[] = {VENDOR_CONFIG_BYTES(0, 2, 7, 123, 4), HID_FUNCTION};
static const uint8_t hid_other_fs[] = {VENDOR_CONFIG_BYTES(64, 0, 7, 123, 4), HID_FUNCTION};
_Static_assert(sizeof(hid_config_hs) == 123, "configuration descriptor length");
/* The optional microphone behind them: USB Audio 1.0, 48 kHz, 16 bit, one channel, paced by the bus. 123 + 99 bytes. */
#define MIC_FUNCTION(interval) \
    8, 0x0b, 4, 2, 1, 1, 0, 4, \
    9, 4, 4, 0, 0, 1, 1, 0, 4, \
    9, 0x24, 1, 0, 1, 30, 0, 1, 5, \
    12, 0x24, 2, 1, 1, 2, 0, 1, 0, 0, 0, 0, \
    9, 0x24, 3, 2, 1, 1, 0, 1, 0, \
    9, 4, 5, 0, 0, 1, 2, 0, 0, \
    9, 4, 5, 1, 1, 1, 2, 0, 0, \
    7, 0x24, 1, 2, 1, 1, 0, \
    11, 0x24, 2, 1, 1, 2, 16, 1, 0x80, 0xbb, 0, \
    9, 5, 0x85, 0x0d, MIC_PACKET, 0, interval, 0, 0, \
    7, 0x25, 1, 0, 0, 0, 0
static const uint8_t mic_config_hs[] = {VENDOR_CONFIG_BYTES(0, 2, 2, 222, 6), HID_FUNCTION, MIC_FUNCTION(4)};
static const uint8_t mic_config_fs[] = {VENDOR_CONFIG_BYTES(64, 0, 2, 222, 6), HID_FUNCTION, MIC_FUNCTION(1)};
static const uint8_t mic_other_hs[] = {VENDOR_CONFIG_BYTES(0, 2, 7, 222, 6), HID_FUNCTION, MIC_FUNCTION(4)};
static const uint8_t mic_other_fs[] = {VENDOR_CONFIG_BYTES(64, 0, 7, 222, 6), HID_FUNCTION, MIC_FUNCTION(1)};
_Static_assert(sizeof(mic_config_hs) == 222, "configuration descriptor length");
static const uint8_t mic_name[] = {38, 3, 'G', 0, 'l', 0, 'a', 0, 's', 0, 's', 0, 'e', 0, 's', 0, ' ', 0, 'M', 0, 'i', 0, 'c', 0, 'r', 0, 'o', 0, 'p', 0, 'h', 0, 'o', 0, 'n', 0, 'e', 0};
_Static_assert(sizeof(mic_name) == 38, "string descriptor length");
/* SuperSpeed: 1024-byte packets, a companion after every endpoint, power in units of 8 mA. */
#define COMPANION(burst, interval) 6, 0x30, burst, 0, interval, 0
#define SUPER_CDC_BYTES \
    9, 4, 0, 0, 1, 2, 2, 1, 0, \
    5, 0x24, 0, 0x10, 1, \
    5, 0x24, 1, 0, 1, \
    4, 0x24, 2, 2, \
    5, 0x24, 6, 0, 1, \
    7, 5, 0x81, 3, 16, 0, 10, COMPANION(0, 16), \
    9, 4, 1, 0, 2, 0x0a, 0, 0, 0, \
    7, 5, 0x02, 2, 0, 4, 0, COMPANION(0, 0), \
    7, 5, 0x82, 2, 0, 4, 0, COMPANION(0, 0)
static const uint8_t config_ss[] = {9, 2, 85, 0, 2, 1, 0, 0x80, 12, SUPER_CDC_BYTES};
static const uint8_t vconfig_ss[] = {
    9, 2, 128, 0, 3, 1, 0, 0x80, 12,
    8, 0x0b, 0, 2, 2, 2, 1, 0,
    SUPER_CDC_BYTES,
    9, 4, 2, 0, 2, 0xff, 0x55, 0x42, 0,
    7, 5, 0x03, 2, 0, 4, 0, COMPANION(SUPER_BURST - 1, 0),
    7, 5, 0x83, 2, 0, 4, 0, COMPANION(SUPER_BURST - 1, 0)};
_Static_assert(sizeof(config_ss) == 85 && sizeof(vconfig_ss) == 128, "SuperSpeed configuration lengths");
/* Binary object store: USB 2.0 extension (no LPM), SuperSpeed (full, high and 5 Gbit/s; the longest U1 and U2 exit times, so a host has
 * no reason to use them) and, for 10 Gbit/s, SuperSpeedPlus with one symmetric lane. */
#define BOS_BYTES(total, count) \
    5, 15, total, 0, count, \
    7, 0x10, 2, 0, 0, 0, 0, \
    10, 0x10, 3, 0, 0x0e, 0, 1, 0x0a, 0xff, 0x07
static const uint8_t bos_ss[] = {BOS_BYTES(22, 2)};
static const uint8_t bos_ssp[] = {BOS_BYTES(42, 3), 20, 0x10, 10, 0, 1, 0, 0, 0, 0, 0x11, 0, 0, 0x30, 0x40, 0x0a, 0, 0xb0, 0x40, 0x0a, 0};
_Static_assert(sizeof(bos_ss) == 22 && sizeof(bos_ssp) == 42, "BOS lengths");
static const uint8_t language[] = {4, 3, 9, 4};
/* Per-instance fixed storage; identity does not retain caller pointers. */
static size_t identity_chars(const char *text)
{
    size_t n;
    if (!text) return 0;
    for (n = 0; n < 32u; ++n) {
        unsigned char c = (unsigned char)text[n];
        if (!c) return n;
        if (c < 32u || c > 126u) return 0;
    }
    return 0;
}
static void string_descriptor(uint8_t *out, const char *text, size_t chars)
{
    size_t i;
    out[0] = (uint8_t)(2 + 2 * chars); out[1] = 3;
    for (i = 0; i < chars; ++i) {
        out[2 + 2 * i] = (uint8_t)text[i]; out[3 + 2 * i] = 0;
    }
}

static void zero(void *p, size_t n)
{
    uint8_t *d = p;
    while (n--) *d++ = 0;
}
static void copy(void *to, const void *from, size_t n)
{
    uint8_t *d = to;
    const uint8_t *s = from;
    while (n--) *d++ = *s++;
}
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd(struct dwc3 *d, uint32_t r) { return d->io.read32(d->io.cookie, r); }
static void wr(struct dwc3 *d, uint32_t r, uint32_t v) { d->io.write32(d->io.cookie, r, v); }
static void trace(struct dwc3 *d, enum dwc3_trace e, uint32_t a, uint32_t b)
{
    if (d->io.trace) d->io.trace(d->io.cookie, e, a, b);
}
static void sync(struct dwc3 *d, void *p, size_t n, enum dwc3_sync_direction dir)
{
    d->io.dma_sync(d->io.cookie, p, n, dir);
    d->io.barrier(d->io.cookie);
}
static unsigned ear_packets(const struct dwc3 *d) { return d->full_speed ? 4u : EAR_FAST; }
static unsigned ear_room(const struct dwc3 *d) { return d->full_speed ? MIC_ROOM : EAR_FAST_ROOM; }
static uint32_t ear_place(const struct dwc3 *d) { return BUFFER_OFFSET + (d->ear_group ? d->ear_group + 2u : 1u) * EP_BUFFER_BYTES + 1024u; }
static unsigned mic_ep(const struct dwc3 *d) { return d->pad ? EP_PAD_MIC : EP_MIC; }
static uint8_t *buffer(struct dwc3 *d, unsigned ep)
{
    return d->dma_cpu + BUFFER_OFFSET + ep * EP_BUFFER_BYTES;
}
static struct dwc3_trb *trb(struct dwc3 *d, unsigned ep)
{
    return (struct dwc3_trb *)(void *)(d->dma_cpu + TRB_OFFSET + ep * 64u);
}
static void rx_reset(struct dwc3 *d)
{
    zero(d->rx, sizeof(d->rx));
    d->rx_head = d->rx_tail = d->rx_used = 0;
    d->rx_generation++;
}
static void rx_push(struct dwc3 *d, const uint8_t *bytes, size_t count)
{
    size_t i, accepted = count;
    if (accepted > DWC3_RX_BYTES - d->rx_used)
        accepted = DWC3_RX_BYTES - d->rx_used;
    for (i = 0; i < accepted; i++) {
        d->rx[d->rx_head] = bytes[i];
        d->rx_head = (d->rx_head + 1u) % DWC3_RX_BYTES;
    }
    d->rx_used += (uint32_t)accepted;
    d->rx_overflow += count - accepted;
}
static int wait_mask(struct dwc3 *d, uint32_t reg, uint32_t mask, uint32_t want)
{
    unsigned i;
    for (i = 0; i < COMMAND_POLLS; i++) {
        if ((rd(d, reg) & mask) == want) return 0;
        d->io.delay_us(d->io.cookie, 1);
    }
    trace(d, DWC3_TRACE_TIMEOUT, reg, rd(d, reg));
    return -3;
}
/* Run/Stop off, until the controller says that it has halted. It does not while an event waits for its acknowledgement, and new ones may come
 * meanwhile: they are passed over, with the place in the ring kept in step. Without this a reconnect on a live bus left a controller that no
 * later attempt could stop, and the link fell back to high speed (2026-12-29). */
static int halt(struct dwc3 *d)
{
    unsigned i;
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
    for (i = 0; i < COMMAND_POLLS; i++) {
        const uint32_t pending = rd(d, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
        if (pending) {
            wr(d, DWC3_GEVNTCOUNT(0), pending);
            d->event_offset = (d->event_offset + pending) % EVENT_BYTES;
        }
        if (rd(d, DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) return 0;
        d->io.delay_us(d->io.cookie, 1);
    }
    trace(d, DWC3_TRACE_TIMEOUT, DWC3_DSTS, rd(d, DWC3_DSTS));
    return -3;
}
static int ep_command(struct dwc3 *d, unsigned ep, uint32_t cmd,
                      uint32_t p0, uint32_t p1, uint32_t p2)
{
    uint32_t result;
    uint32_t phy = rd(d, DWC3_GUSB2PHYCFG(0));
    uint32_t suspend = DWC3_GUSB2PHYCFG_SUSPHY | (1u << 8); /* ENBLSLPM */
    int ret = 0;
    d->commands++;
    /* DWC_usb31 1.90a guide 3.2.2, also Linux dwc3_send_gadget_ep_cmd:
     * HS/FS endpoint commands require both PHY suspend controls disabled. */
    if (phy & suspend) wr(d, DWC3_GUSB2PHYCFG(0), phy & ~suspend);
    wr(d, DWC3_DEPCMDPAR0(ep), p0);
    wr(d, DWC3_DEPCMDPAR1(ep), p1);
    wr(d, DWC3_DEPCMDPAR2(ep), p2);
    wr(d, DWC3_DEPCMD(ep), cmd | DWC3_DEPCMD_CMDACT);
    /* USB31 cannot use CMDACT polling to guarantee ENDTRANSFER completion.
     * The documented no-IOC sequence waits 1ms before buffer reuse. */
    if (d->usb31 && (cmd & 15u) == DWC3_DEPCMD_ENDTRANSFER) {
        d->io.delay_us(d->io.cookie, 1000);
        goto out;
    }
    if (wait_mask(d, DWC3_DEPCMD(ep), DWC3_DEPCMD_CMDACT, 0)) { ret = -3; goto out; }
    result = rd(d, DWC3_DEPCMD(ep));
    /* Command status is a four-bit field, unlike the old m1n1 header. */
    if ((result >> 12) & 15u) {
        trace(d, DWC3_TRACE_COMMAND, (ep << 16) | cmd, result);
        ret = -4; goto out;
    }
    if ((cmd & 15u) == DWC3_DEPCMD_STARTTRANSFER)
        d->resource[ep] = DWC3_DEPCMD_GET_RSC_IDX(result);
out:
    if (phy & suspend) wr(d, DWC3_GUSB2PHYCFG(0), phy);
    if (ret) {
        d->command_failures++;
        /* ep << 12 | command << 8 | status << 4 | 1 (15 << 4: CMDACT never cleared) */
        if (!d->first_failure)
            d->first_failure = (ep & 31u) << 12 | (cmd & 15u) << 8 |
                               (ret == -3 ? 15u : (rd(d, DWC3_DEPCMD(ep)) >> 12) & 15u) << 4 | 1u;
    }
    return ret;
}
static int end_transfer(struct dwc3 *d, unsigned ep)
{
    if (!d->active[ep]) return 0;
    if (ep_command(d, ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
                   DWC3_DEPCMD_PARAM(d->resource[ep]), 0, 0, 0)) return -4;
    d->active[ep] = 0;
    return 0;
}
static int end_noncontrol(struct dwc3 *d)
{
    unsigned ep;
    for (ep = EP_TOLD; ep < EP_COUNT; ep++) if (end_transfer(d, ep)) return -4;
    d->zlp_pending = 0;
    return 0;
}
static int configure_ep(struct dwc3 *d, unsigned ep, unsigned type,
                        unsigned packet, unsigned how)
{
    uint32_t p0 = DWC3_DEPCFG_EP_TYPE(type) | DWC3_DEPCFG_MAX_PACKET_SIZE(packet);
    uint32_t p1 = (type == DWC3_DEPCMD_TYPE_ISOC ? DWC3_DEPCFG_XFER_IN_PROGRESS_EN : DWC3_DEPCFG_XFER_COMPLETE_EN) |
                  DWC3_DEPCFG_XFER_NOT_READY_EN | DWC3_DEPCFG_EP_NUMBER(ep);
    /* FIFO number is the USB IN endpoint number, not physical endpoint index. */
    if (ep & 1u) p0 |= DWC3_DEPCFG_FIFO_NUMBER(ep >> 1);
    if (d->super_speed && (ep == EP_VOUT || ep == EP_VIN)) p0 |= DWC3_DEPCFG_BURST_M1(SUPER_BURST - 1u);
    if (type == DWC3_DEPCMD_TYPE_INTR) p1 |= DWC3_DEPCFG_BINTERVAL_M1(ep == EP_HID ? 3 : 9);
    if (type == DWC3_DEPCMD_TYPE_ISOC) p1 |= DWC3_DEPCFG_BINTERVAL_M1(d->full_speed || ep == EP_EAR ? 0 : 3);
    if (how == CONFIGURE_MODIFY) p0 |= CONFIG_ACTION_MODIFY;
    if (ep_command(d, ep, DWC3_DEPCMD_SETEPCONFIG, p0, p1, 0)) return -4;
    if (how == CONFIGURE_FIRST && ep_command(d, ep, DWC3_DEPCMD_SETTRANSFRESOURCE, 1, 0, 0)) return -4;
    return 0;
}
static int ep_used(const struct dwc3 *d, unsigned ep)
{
    if (d->pad) return ep < EP_LEGACY_COUNT || ((ep == EP_PAD_MIC || ep == EP_EAR) && d->pad_mic && d->pad == PAD2_PRO);
    return ep < d->ep_limit && ep != EP_TOLD && (ep < EP_VENDOR_COUNT || (ep & 1u));
}
/* What an endpoint is when the controller is programmed anew, before a connection says more; 0 for one that is not used. */
static int ep_kind(const struct dwc3 *d, unsigned ep, unsigned *type, unsigned *packet)
{
    if (!ep_used(d, ep)) return 0;
    *type = ep < 2 ? DWC3_DEPCMD_TYPE_CONTROL : ep == mic_ep(d) || (d->pad && ep == EP_EAR) ? DWC3_DEPCMD_TYPE_ISOC :
            ep == EP_TOLD || ep == EP_NOTIFY || ep == EP_HID ? DWC3_DEPCMD_TYPE_INTR : DWC3_DEPCMD_TYPE_BULK;
    *packet = ep < 2 ? d->control_packet : d->pad && ep == EP_EAR ? ear_room(d) : d->pad && ep > EP_EAR ? MIC_ROOM : ep == mic_ep(d) ? MIC_PACKET : d->pad ? 64 : ep == EP_NOTIFY || ep == EP_HID ? 16 : d->super_speed ? 1024 : 512;
    return 1;
}
/* One TRB for a buffer that is clean in memory. The TRB is cleaned last, then the command orders after both. */
static int arm(struct dwc3 *d, unsigned ep, uint32_t type, uint64_t data_dma, uint32_t bytes)
{
    struct dwc3_trb *t = trb(d, ep);
    uint64_t trb_dma = d->dma_device + TRB_OFFSET + ep * 64u;
    t->bpl = (uint32_t)data_dma;
    t->bph = (uint32_t)(data_dma >> 32);
    t->size = bytes;
    t->ctrl = type | DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST |
              DWC3_TRB_CTRL_ISP_IMI | DWC3_TRB_CTRL_IOC;
    sync(d, t, 64, DWC3_TO_DEVICE);
    if (ep_command(d, ep, DWC3_DEPCMD_STARTTRANSFER,
                   (uint32_t)(trb_dma >> 32), (uint32_t)trb_dma, 0)) return -4;
    d->active[ep] = 1;
    return 0;
}
static int transfer(struct dwc3 *d, unsigned ep, uint32_t type, unsigned bytes)
{
    if (d->active[ep] || bytes > EP_BUFFER_BYTES) return -5;
    sync(d, buffer(d, ep), EP_BUFFER_BYTES, DWC3_TO_DEVICE);
    return arm(d, ep, type, d->dma_device + BUFFER_OFFSET + ep * EP_BUFFER_BYTES, bytes);
}
static int setup_phase(struct dwc3 *d)
{
    d->control_state = CTRL_SETUP;
    return transfer(d, 0, DWC3_TRBCTL_CONTROL_SETUP, 8);
}
static int stall(struct dwc3 *d)
{
    trace(d, DWC3_TRACE_UNSUPPORTED, buffer(d, 0)[0], buffer(d, 0)[1]);
    if (ep_command(d, 0, DWC3_DEPCMD_SETSTALL, 0, 0, 0)) return -4;
    return setup_phase(d);
}

const void *dwc3_descriptor(const struct dwc3 *d, unsigned type, unsigned index, int fs, size_t *length)
{
    const uint8_t *p = 0;
    size_t n = 0;
    if (!d || !d->initialized) { if (length) *length = 0; return 0; }
    if (d->pad) {
        p = pad2_descriptor(d->pad == PAD2_PRO && !d->pad_mic ? PAD2_PRO_MUTE : d->pad, type, index, (uint8_t *)d->control_reply, &n);
        if (length) *length = n;
        return p;
    }
    if (index == 0) {
        switch (type) {
        case 1: p = fs == 2 ? d->super_descriptor : d->device_descriptor; n = sizeof(d->device_descriptor); break;
        case 2:
            if (fs == 2) {
                p = d->vendor ? vconfig_ss : config_ss; n = d->vendor ? sizeof(vconfig_ss) : sizeof(config_ss);
                break;
            }
            if (d->mic) { p = fs ? mic_config_fs : mic_config_hs; n = sizeof(mic_config_hs); }
            else if (d->hid) { p = fs ? hid_config_fs : hid_config_hs; n = sizeof(hid_config_hs); }
            else if (d->vendor) { p = fs ? vconfig_fs : vconfig_hs; n = sizeof(vconfig_hs); }
            else { p = fs ? config_fs : config_hs; n = sizeof(config_hs); }
            break;
        case 6:
            if (fs == 2) break;
            if (d->vendor) { p = vqualifier; n = sizeof(vqualifier); }
            else { p = qualifier; n = sizeof(qualifier); }
            break;
        case 7:
            if (fs == 2) break;
            if (d->mic) { p = fs ? mic_other_hs : mic_other_fs; n = sizeof(mic_other_hs); }
            else if (d->hid) { p = fs ? hid_other_hs : hid_other_fs; n = sizeof(hid_other_hs); }
            else if (d->vendor) { p = fs ? vother_hs : vother_fs; n = sizeof(vother_hs); }
            else { p = fs ? other_hs : other_fs; n = sizeof(other_hs); }
            break;
        case 15:
            if (d->super_descriptor[0]) {
                p = d->super_descriptor[2] == 0x10 ? bos_ssp : bos_ss;
                n = d->super_descriptor[2] == 0x10 ? sizeof(bos_ssp) : sizeof(bos_ss);
            }
            break;
        }
    }
    if (type == 3) {
        switch (index) {
        case 0: p = language; n = sizeof(language); break;
        case 1: p = d->manufacturer; n = p[0]; break;
        case 2: p = d->product; n = p[0]; break;
        case 3: p = d->serial; n = p[0]; break;
        case 4: if (d->mic) { p = mic_name; n = sizeof(mic_name); } break;
        }
    }
    if (length) *length = n;
    return p;
}

/* Forget both vendor transfers; the caller has already ended any active one. */
static void vendor_reset(struct dwc3 *d)
{
    unsigned i;
    for (i = 0; i < 2; i++) {
        d->vx[i].cpu = 0; d->vx[i].length = d->vx[i].actual = 0;
        d->vx[i].result = 0; d->vx[i].done = 0;
    }
    d->vendor_generation++;
}
static int ep_known(const struct dwc3 *d, unsigned index)
{
    /* USB endpoint addresses of this configuration (CLEAR_FEATURE / GET_STATUS). */
    return index == 0 || index == 0x81 || index == 2 || index == 0x82 || (d->pad && index == 1) || (d->pad && d->mic && (index == 3 || index == 0x83)) ||
           (d->vendor && (index == 3 || index == 0x83)) || (d->hid && index == 0x84) || (!d->pad && d->mic && index == 0x85);
}
static int set_configuration(struct dwc3 *d, unsigned value)
{
    if (value > 1) return -1;
    if (d->configured && end_noncontrol(d)) return -4;
    d->configured = (uint8_t)value;
    d->dtr = d->mic_alt = d->ear_alt = 0;
    vendor_reset(d);
    if (d->pad) {
        struct pad2_input in;                  /* copied by hand: no memcpy here */
        const uint8_t headset = d->pad2.headset;
        pad2_copy(&in, &d->pad2.in, sizeof in);
        pad2_begin(&d->pad2, d->pad);
        pad2_copy(&d->pad2.in, &in, sizeof in);
        d->pad2.headset = headset;
        if (value && (configure_ep(d, EP_TOLD, DWC3_DEPCMD_TYPE_INTR, PAD2_BYTES, CONFIGURE_AGAIN) ||
                      configure_ep(d, EP_NOTIFY, DWC3_DEPCMD_TYPE_INTR, PAD2_BYTES, CONFIGURE_AGAIN) ||
                      configure_ep(d, EP_OUT, DWC3_DEPCMD_TYPE_BULK, PAD2_BYTES, CONFIGURE_AGAIN) ||
                      configure_ep(d, EP_IN, DWC3_DEPCMD_TYPE_BULK, PAD2_BYTES, CONFIGURE_AGAIN))) return -4;
        wr(d, DWC3_DALEPENA, 3u | (value ? 1u << EP_TOLD | 1u << EP_NOTIFY | 1u << EP_OUT | 1u << EP_IN : 0u));
        return 0;
    }
    /* The host starts every endpoint at sequence number 0 now. "Modify" at CONNECTDONE keeps the numbers of the connection before. */
    if (value && (configure_ep(d, EP_NOTIFY, DWC3_DEPCMD_TYPE_INTR, 16, CONFIGURE_AGAIN) ||
                  configure_ep(d, EP_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_AGAIN) ||
                  configure_ep(d, EP_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_AGAIN) ||
                  (d->vendor && (configure_ep(d, EP_VOUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_AGAIN) ||
                                 configure_ep(d, EP_VIN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_AGAIN))) ||
                  (d->hid && configure_ep(d, EP_HID, DWC3_DEPCMD_TYPE_INTR, 16, CONFIGURE_AGAIN)))) return -4;
    wr(d, DWC3_DALEPENA, 3u | (value ? ((1u << EP_NOTIFY) | (1u << EP_OUT) | (1u << EP_IN) |
                                       (d->vendor ? (1u << EP_VOUT) | (1u << EP_VIN) : 0u) | (d->hid ? 1u << EP_HID : 0u)) : 0u));
    return 0;
}
/* The interface of the microphone or the headset: alternate setting 1 has the stream. The endpoint is off without it. */
static int set_stream(struct dwc3 *d, unsigned ep, uint8_t *setting, unsigned alt)
{
    if (end_transfer(d, ep)) return -4;
    *setting = (uint8_t)alt;
    if (alt && configure_ep(d, ep, DWC3_DEPCMD_TYPE_ISOC, ep == EP_EAR ? ear_room(d) : d->pad ? MIC_ROOM : MIC_PACKET, CONFIGURE_AGAIN)) return -4;
    wr(d, DWC3_DALEPENA, (rd(d, DWC3_DALEPENA) & ~(1u << ep)) | (alt ? 1u << ep : 0u));
    return 0;
}
/* The host is ready and there is no transfer: the ring from a (micro)frame a little ahead. `asked` is the one of the event, which may be some time ago. */
static int start_stream(struct dwc3 *d, unsigned ep, uint32_t offset, unsigned trbs, uint32_t asked)
{
    const uint32_t interval = d->full_speed ? 1u : 8u, now = (rd(d, DWC3_DSTS) >> 3) & 0x3fffu;
    const uint64_t ring = d->dma_device + offset;
    struct dwc3_trb *const link = (struct dwc3_trb *)(void *)(d->dma_cpu + offset) + trbs;
    uint32_t frame = (asked & 0xc000u) | now;
    unsigned i;
    if (now < (asked & 0x3fffu)) frame += 0x4000u;
    if (d->full_speed) frame = asked;       /* DSTS has fewer of its bits then; the first free millisecond is looked for */
    link->bpl = (uint32_t)ring; link->bph = (uint32_t)(ring >> 32); link->size = 0;
    link->ctrl = DWC3_TRBCTL_LINK_TRB | DWC3_TRB_CTRL_HWO;
    sync(d, link, 64, DWC3_TO_DEVICE);
    for (i = 3; i <= (d->full_speed ? 24u : 9u); i += 3) {
        const uint32_t from = (frame + i * interval) & ~(interval - 1u) & 0xffffu;
        if (ep_command(d, ep, DWC3_DEPCMD_STARTTRANSFER | DWC3_DEPCMD_PARAM(from), (uint32_t)(ring >> 32), (uint32_t)ring, 0) == 0) {
            d->active[ep] = 1;
            return 1;
        }
    }
    /* Too late each time. Ending it makes the controller ask again. */
    d->active[ep] = 1;
    (void)end_transfer(d, ep);
    d->active[ep] = 0;
    return 0;
}
/* Four TRBs of a ring: 1 when the controller is done with all of them. */
static int group_done(struct dwc3 *d, struct dwc3_trb *t)
{
    unsigned i;
    sync(d, t, 64, DWC3_FROM_DEVICE);
    for (i = 0; i < 4 && !(t[i].ctrl & DWC3_TRB_CTRL_HWO); i++) { }
    return i == 4;
}
static struct dwc3_trb *mic_trb(struct dwc3 *d, unsigned n) { return (struct dwc3_trb *)(void *)(d->dma_cpu + MIC_TRB_OFFSET) + n; }
/* Four milliseconds of sound and their TRBs. */
static void mic_fill(struct dwc3 *d)
{
    const unsigned first = d->mic_group * 4u;
    const uint32_t packet = d->pad ? MIC_ROOM : MIC_PACKET, at = MIC_OFFSET + first * MIC_ROOM;
    int16_t *const sound = (int16_t *)(void *)(d->dma_cpu + at);
    struct dwc3_trb *const t = mic_trb(d, first);
    unsigned i;
    if (d->mic_take) d->mic_take(d->mic_cookie, sound);
    else zero(sound, 4u * MIC_PACKET);
    if (d->pad) for (i = 4u * MIC_PACKET / 2u; i--;) sound[2u * i] = sound[2u * i + 1u] = sound[i];
    sync(d, sound, 4u * packet, DWC3_TO_DEVICE);
    for (i = 0; i < 4; i++) {
        t[i].bpl = (uint32_t)(d->dma_device + at + i * packet);
        t[i].bph = (uint32_t)((d->dma_device + at + i * packet) >> 32);
        t[i].size = packet;
        t[i].ctrl = DWC3_TRBCTL_ISOCHRONOUS_FIRST | DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_ISP_IMI | (i == 3 ? DWC3_TRB_CTRL_IOC : 0u);
    }
    sync(d, t, 64, DWC3_TO_DEVICE);
    d->mic_group = (uint8_t)((d->mic_group + 1u) % MIC_GROUPS);
    d->mic_counts[0]++;
}
static int mic_start(struct dwc3 *d, uint32_t asked)
{
    unsigned i;
    d->mic_group = 0;
    for (i = 0; i < MIC_GROUPS; i++) mic_fill(d);
    d->mic_counts[1] += (uint32_t)start_stream(d, mic_ep(d), MIC_TRB_OFFSET, 4u * MIC_GROUPS, asked);
    return 0;
}
static int mic_pump(struct dwc3 *d)
{
    unsigned done = 0, i;
    if (!d->active[mic_ep(d)]) return 0;
    while (done < MIC_GROUPS) {
        struct dwc3_trb *const t = mic_trb(d, d->mic_group * 4u);
        if (!group_done(d, t)) break;
        for (i = 0; i < 4; i++) d->mic_counts[2] += DWC3_TRB_SIZE_TRBSTS(t[i].size) == DWC3_TRBSTS_MISSED_ISOC;
        mic_fill(d); done++;
    }
    /* All of it gone: this was away for 12 ms, and the controller's schedule is in the past. From the start, when it asks. */
    if (done == MIC_GROUPS) return end_transfer(d, mic_ep(d));
    return done ? ep_command(d, mic_ep(d), DWC3_DEPCMD_UPDATETRANSFER | DWC3_DEPCMD_PARAM(d->resource[mic_ep(d)]), 0, 0, 0) : 0;
}
/* The headset's next group of packets is free for the console. A short packet asks for no event: there are 8000 a second. */
static void ear_arm(struct dwc3 *d)
{
    const unsigned packets = ear_packets(d), room = ear_room(d);
    struct dwc3_trb *const t = (struct dwc3_trb *)(void *)(d->dma_cpu + EAR_TRB_OFFSET) + d->ear_group * packets;
    unsigned i;
    for (i = 0; i < packets; i++) {
        const uint64_t at = d->dma_device + ear_place(d) + i * room;
        t[i].bpl = (uint32_t)at; t[i].bph = (uint32_t)(at >> 32); t[i].size = room;
        t[i].ctrl = DWC3_TRBCTL_ISOCHRONOUS_FIRST | DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_CSP | (i == packets - 1u ? DWC3_TRB_CTRL_IOC : 0u);
    }
    sync(d, t, packets * 16u, DWC3_TO_DEVICE);
    d->ear_group = (uint8_t)((d->ear_group + 1u) % EAR_GROUPS);
}
static int ear_start(struct dwc3 *d, uint32_t asked)
{
    unsigned i;
    d->ear_group = 0;
    for (i = 0; i < EAR_GROUPS; i++) ear_arm(d);
    d->ear_counts[1] += (uint32_t)start_stream(d, EP_EAR, EAR_TRB_OFFSET, EAR_GROUPS * ear_packets(d), asked);
    return 0;
}
/* What the volume makes of a sample, 65536 as it is: whole dB. */
static uint32_t ear_gain(const struct dwc3 *d)
{
    uint32_t gain = 65536u;
    int v = d->ear_volume;
    if (d->ear_mute || v < -60 * 256) return 0;
    for (; v <= -256; v += 256) gain = gain * 58409u >> 16;
    return gain;
}
static int ear_pump(struct dwc3 *d)
{
    const unsigned packets = ear_packets(d), room = ear_room(d);
    int16_t piece[MIC_ROOM / 2u];           /* a millisecond for the board */
    unsigned done = 0, i, j, have;
    if (!d->active[EP_EAR]) return 0;
    while (done < EAR_GROUPS) {
        struct dwc3_trb *const t = (struct dwc3_trb *)(void *)(d->dma_cpu + EAR_TRB_OFFSET) + d->ear_group * packets;
        uint8_t *const sound = d->dma_cpu + ear_place(d);
        if (!group_done(d, t + packets - 4u)) break;      /* they are done in order */
        sync(d, t, packets * 16u, DWC3_FROM_DEVICE);
        sync(d, sound, packets * room, DWC3_FROM_DEVICE);
        for (i = have = 0; i < packets; i++) {
            const int16_t *const in = (const int16_t *)(const void *)(sound + i * room);
            const uint32_t left = t[i].size & DWC3_TRB_SIZE_MASK;
            if (DWC3_TRB_SIZE_TRBSTS(t[i].size) != DWC3_TRBSTS_OK || left > room - 4u) { d->ear_counts[2]++; continue; }
            d->ear_counts[0]++; d->ear_counts[3] += (room - left) / 4u;
            if (have + (room - left) / 2u > MIC_ROOM / 2u) { if (d->ear_give) d->ear_give(d->ear_cookie, piece, have / 2u, ear_gain(d)); have = 0; }
            for (j = 0; j < (room - left) / 4u * 2u; j++) piece[have++] = in[j];
        }
        if (have && d->ear_give) d->ear_give(d->ear_cookie, piece, have / 2u, ear_gain(d));
        ear_arm(d); done++;
    }
    if (done == EAR_GROUPS) return end_transfer(d, EP_EAR);
    return done ? ep_command(d, EP_EAR, DWC3_DEPCMD_UPDATETRANSFER | DWC3_DEPCMD_PARAM(d->resource[EP_EAR]), 0, 0, 0) : 0;
}
static int setup_request(struct dwc3 *d)
{
    const uint8_t *s = buffer(d, 0), *reply = 0;
    uint16_t value = le16(s + 2), index = le16(s + 4), length = le16(s + 6);
    size_t n = 0;
    int ok = 0;
    trace(d, DWC3_TRACE_SETUP, ((uint32_t)s[0] << 24) | ((uint32_t)s[1] << 16) | value,
          ((uint32_t)index << 16) | length);
    d->control_three_stage = length != 0;
    d->control_length = 0;
    d->sel_request = d->ear_set = 0;
    if (s[0] == 0x80 && s[1] == 6) {
        reply = dwc3_descriptor(d, value >> 8, value & 255, d->super_speed ? 2 : d->full_speed, &n);
        ok = reply != 0;
    } else if (d->pad && pad2_setup(d->pad, s, d->control_reply, &n)) {
        reply = d->control_reply; ok = 1;
    } else if (d->pad && index == 0 && s[0] == 0x81 && s[1] == 6 && (value == 0x2100 || value == 0x2200)) {
        if (value == 0x2200) reply = pad2_hid_report(d->pad, &n);
        else { reply = pad2_descriptor(d->pad, 2, 0, d->control_reply, &n) + 18; n = 9; }
        ok = 1;
    } else if (d->pad && d->mic && (s[0] == 0xa1 || s[0] == 0x21) && (index == 0x202 || index == 0x502) && (value == 0x100 || value == 0x200) &&
               length == value >> 8 && s[1] >= (s[0] >> 7 ? 0x81 : 1) && s[1] <= (s[0] >> 7 ? 0x84 : 1)) {
        /* Mute and volume of the headset and its microphone: -60 to 0 dB in steps of one. The microphone stays at 0 whatever the console sets. */
        const int ears = index == 0x202;
        if (s[0] == 0x21) {
            d->sel_request = 1; d->ear_set = ears ? (uint8_t)length : 0;
            d->control_length = length; d->control_state = CTRL_OUT_WAIT; return 0;
        }
        d->control_reply[0] = 0; d->control_reply[1] = length == 1 ? 0 : s[1] == 0x82 ? 0xc4 : s[1] == 0x84 ? 1 : 0;
        if (ears && s[1] == 0x81) {
            d->control_reply[0] = length == 1 ? d->ear_mute : (uint8_t)d->ear_volume;
            d->control_reply[1] = (uint8_t)((uint16_t)d->ear_volume >> 8);
        }
        reply = d->control_reply; n = length; ok = 1;
    } else if (d->pad && d->mic && d->configured && s[0] == 1 && s[1] == 11 && value <= 1 && index == 3 && length == 0) {
        if (set_stream(d, EP_EAR, &d->ear_alt, value)) return -4;
        ok = 1;
    } else if (d->pad && (s[0] & 0x60)) {
        ok = s[0] == 0x21 && s[1] == 10 && length == 0; /* SET_IDLE; no other class request, and none of the console port's below */
    } else if (d->hid && index == 3 && s[0] == 0x81 && s[1] == 6 && (value == 0x2100 || value == 0x2200)) {
        reply = value == 0x2200 ? hid_report : hid_config_hs + 107; n = value == 0x2200 ? sizeof(hid_report) : 9; ok = 1;
    } else if (d->hid && index == 3 && s[0] == 0x21 && s[1] == 10 && length == 0) {
        ok = 1; /* SET_IDLE: a report comes when something changed, whatever the host asks for */
    } else if (d->hid && index == 3 && s[0] == 0xa1 && s[1] == 1 && (value == 0x101 || value == 0x102)) {
        zero(d->control_reply, 9); d->control_reply[0] = (uint8_t)value; /* GET_REPORT: nothing pressed */
        reply = d->control_reply; n = value == 0x101 ? 8 : 9; ok = 1;
    } else if ((s[0] == 0x80 || s[0] == 0x81 || s[0] == 0x82) && s[1] == 0 &&
               value == 0 && length == 2 && ((s[0] == 0x80 && index == 0) ||
               (s[0] == 0x81 && index < d->interfaces) ||
               (s[0] == 0x82 && (index == 0x80 || ep_known(d, index))))) {
        d->control_reply[0] = 0; d->control_reply[1] = 0;
        reply = d->control_reply; n = 2; ok = 1;
    } else if (s[0] == 0 && s[1] == 5 && value <= 127 && index == 0 && length == 0) {
        wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~DWC3_DCFG_DEVADDR_MASK) |
                         DWC3_DCFG_DEVADDR(value));
        ok = 1;
    } else if (s[0] == 0 && s[1] == 9 && index == 0 && length == 0 && value <= 1) {
        int ret = set_configuration(d, value);
        if (ret) return ret;
        ok = 1;
    } else if (s[0] == 0x80 && s[1] == 8 && value == 0 && index == 0 && length == 1) {
        d->control_reply[0] = d->configured; reply = d->control_reply; n = 1; ok = 1;
    } else if (s[0] == 0x81 && s[1] == 10 && value == 0 && index < d->interfaces && length == 1) {
        d->control_reply[0] = d->mic && index == (d->pad ? 4 : 5) ? d->mic_alt : d->mic && d->pad && index == 3 ? d->ear_alt : 0; reply = d->control_reply; n = 1; ok = 1;
    } else if (d->mic && d->configured && s[0] == 1 && s[1] == 11 && value <= 1 && index == (d->pad ? 4 : 5) && length == 0) {
        if (set_stream(d, mic_ep(d), &d->mic_alt, value)) return -4;
        ok = 1;
    } else if (s[0] == 1 && s[1] == 11 && value == 0 && index < d->interfaces && length == 0) {
        ok = 1;
    } else if (s[0] == 0x21 && s[1] == 0x22 && index == 0 && length == 0 && value <= 3) {
        d->dtr = (uint8_t)(value & 1);
        trace(d, DWC3_TRACE_READY, d->configured, d->dtr); ok = 1;
    } else if (s[0] == 0xa1 && s[1] == 0x21 && index == 0 && value == 0 && length == 7) {
        reply = d->line_coding; n = 7; ok = 1;
    } else if (s[0] == 0x21 && s[1] == 0x20 && index == 0 && value == 0 && length == 7) {
        d->control_length = 7; d->control_state = CTRL_OUT_WAIT; return 0;
    } else if (d->super_speed && s[0] == 0 && s[1] == 0x30 && value == 0 && index == 0 && length == 6) {
        /* SET_SEL: six bytes of exit latencies, for a U1 and U2 this device never enters. */
        d->sel_request = 1;
        d->control_length = 6; d->control_state = CTRL_OUT_WAIT; return 0;
    } else if (d->super_speed && s[0] == 0 && s[1] == 0x31 && index == 0 && length == 0) {
        ok = 1; /* SET_ISOCH_DELAY */
    } else if (d->super_speed && s[0] == 0 && s[1] == 1 && value >= 48 && value <= 50 && index == 0 && length == 0) {
        ok = 1; /* CLEAR_FEATURE U1, U2, LTM: they are never on. Setting them is refused below. */
    } else if (d->super_speed && s[0] == 1 && (s[1] == 1 || s[1] == 3) && value == 0 && (index & 255u) < d->interfaces && length == 0) {
        ok = 1; /* FUNCTION_SUSPEND: nothing to do */
    } else if (s[0] == 2 && s[1] == 1 && value == 0 && length == 0 &&
               index != 0 && ep_known(d, index)) {
        unsigned ep = ((index & 15u) << 1) | ((index >> 7) & 1u);
        ok = ep_command(d, ep, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0) == 0;
    }
    if (!ok) return stall(d);
    if (length) {
        if (!(s[0] & 0x80) || !reply) return stall(d);
        if (n > length) n = length;
        if (n > sizeof(d->control_reply)) return stall(d);
        copy(buffer(d, 1), reply, n);
        d->control_length = (uint16_t)n;
        d->control_state = CTRL_IN_WAIT;
    } else d->control_state = CTRL_STATUS_IN_WAIT;
    return 0;
}

static int control_not_ready(struct dwc3 *d, unsigned ep, unsigned status)
{
    uint32_t status_type = d->control_three_stage ? DWC3_TRBCTL_CONTROL_STATUS3 :
                                                  DWC3_TRBCTL_CONTROL_STATUS2;
    switch (d->control_state) {
    case CTRL_IN_WAIT:
        if (ep != 1 || status != DEPEVT_STATUS_CONTROL_DATA) return 0;
        d->control_state = CTRL_IN_ACTIVE;
        return transfer(d, 1, DWC3_TRBCTL_CONTROL_DATA, d->control_length);
    case CTRL_OUT_WAIT:
        if (ep != 0 || status != DEPEVT_STATUS_CONTROL_DATA) return 0;
        d->control_state = CTRL_OUT_ACTIVE;
        return transfer(d, 0, DWC3_TRBCTL_CONTROL_DATA, d->control_packet);
    case CTRL_STATUS_IN_WAIT:
        if (ep != 1 || status != DEPEVT_STATUS_CONTROL_STATUS) return 0;
        d->control_state = CTRL_STATUS_IN_ACTIVE;
        return transfer(d, 1, status_type, 0);
    case CTRL_STATUS_OUT_WAIT:
        if (ep != 0 || status != DEPEVT_STATUS_CONTROL_STATUS) return 0;
        d->control_state = CTRL_STATUS_OUT_ACTIVE;
        return transfer(d, 0, status_type, 0);
    default: return 0;
    }
}
static int control_complete(struct dwc3 *d, unsigned ep, uint32_t residual)
{
    switch (d->control_state) {
    case CTRL_SETUP:
        if (ep != 0 || residual) return stall(d);
        d->setups++;
        sync(d, buffer(d, 0), EP_BUFFER_BYTES, DWC3_FROM_DEVICE);
        return setup_request(d);
    case CTRL_IN_ACTIVE:
        if (ep != 1 || residual) return stall(d);
        d->control_state = CTRL_STATUS_OUT_WAIT; return 0;
    case CTRL_OUT_ACTIVE:
        if (ep != 0 || residual != (uint32_t)d->control_packet - d->control_length) return stall(d);
        sync(d, buffer(d, 0), EP_BUFFER_BYTES, DWC3_FROM_DEVICE);
        if (!d->sel_request) copy(d->line_coding, buffer(d, 0), 7);
        if (d->ear_set == 1) d->ear_mute = buffer(d, 0)[0] != 0;
        if (d->ear_set == 2) d->ear_volume = (int16_t)(buffer(d, 0)[0] | buffer(d, 0)[1] << 8);
        d->control_state = CTRL_STATUS_IN_WAIT; return 0;
    case CTRL_STATUS_IN_ACTIVE:
    case CTRL_STATUS_OUT_ACTIVE: return setup_phase(d);
    default: return stall(d);
    }
}
/* The game controller: both OUT endpoints always listen, answers before new questions, and a report whenever the last one is gone. */
static int pad_pump(struct dwc3 *d)
{
    if (mic_pump(d) || ear_pump(d)) return -4;
    if (!d->active[EP_TOLD] && transfer(d, EP_TOLD, DWC3_TRBCTL_NORMAL, PAD2_BYTES)) return -4;
    if (d->pad2.reply_bytes && !d->active[EP_IN]) {
        copy(buffer(d, EP_IN), d->pad2.reply, d->pad2.reply_bytes);
        if (transfer(d, EP_IN, DWC3_TRBCTL_NORMAL, d->pad2.reply_bytes)) return -4;
        d->pad2.reply_bytes = 0;
    }
    if (!d->pad2.reply_bytes && !d->active[EP_OUT] && transfer(d, EP_OUT, DWC3_TRBCTL_NORMAL, PAD2_BYTES)) return -4;
    if (d->pad2.started && !d->active[EP_NOTIFY]) {
        const uint32_t frame = (rd(d, DWC3_DSTS) >> 3) & 0x3fffu; /* one each millisecond at full speed */
        pad2_input_report(&d->pad2, (frame - d->pad_frame) & 0xffu, buffer(d, EP_NOTIFY));
        d->pad_frame = frame;
        if (transfer(d, EP_NOTIFY, DWC3_TRBCTL_NORMAL, PAD2_BYTES)) return -4;
    }
    return 0;
}
static int pump(struct dwc3 *d)
{
    uint32_t n, i;
    if (!d->configured) return 0;
    if (d->pad) return pad_pump(d);
    if (mic_pump(d)) return -4;
    /* Keep one bulk-OUT transfer armed. Completed bytes are copied into the
     * finite RX ring by handle_event before this function rearms it. */
    if (!d->active[EP_OUT] && transfer(d, EP_OUT, DWC3_TRBCTL_NORMAL, EP_BUFFER_BYTES)) return -4;
    if (!d->dtr || d->active[EP_IN]) return 0;
    n = d->tx_used < EP_BUFFER_BYTES ? d->tx_used : EP_BUFFER_BYTES;
    if (!n && !d->zlp_pending) return 0;
    for (i = 0; i < n; i++) buffer(d, EP_IN)[i] = d->tx[(d->tx_tail + i) % TX_BYTES];
    if (transfer(d, EP_IN, DWC3_TRBCTL_NORMAL, n)) return -4;
    d->in_length = n;
    return 0;
}
static int device_event(struct dwc3 *d, unsigned event)
{
    unsigned i, speed;
    trace(d, DWC3_TRACE_DEVICE_EVENT, event, rd(d, DWC3_DSTS));
    if (event == DWC3_DEVT_USBRST) d->link_events[0]++;
    else if (event == DWC3_DEVT_CONNECTDONE) d->link_events[1]++;
    else if (event == DWC3_DEVT_DISCONN) d->link_events[2]++;
    if (event == DWC3_DEVT_USBRST || event == DWC3_DEVT_DISCONN) {
        /* A SETUP transfer armed on EP0 stays armed in the controller across a USB reset (Linux
         * dwc3_gadget_reset_interrupt leaves it, and CONNECTDONE does not restart it). Forgetting it here
         * made the next CONNECTDONE start a second one, which the controller refuses: EP0 then never took
         * another SETUP and the host's SET_ADDRESS failed until "persistent enumeration failures". It
         * took a second reset without a SETUP in between to happen, as after a cable replug. */
        const int keep_setup = d->control_state == CTRL_SETUP && d->active[0];
        d->configured = d->dtr = d->zlp_pending = d->mic_alt = 0;
        rx_reset(d);
        if (end_noncontrol(d)) return -4;
        vendor_reset(d);
        /* EP0 SETUP/STATUS have special hardware rules; only an active DATA
         * transfer needs ENDTRANSFER before resetting the control state. */
        if (!keep_setup && d->active[0] && end_transfer(d, 0)) return -4;
        if (d->active[1] && end_transfer(d, 1)) return -4;
        for (i = 0; i < EP_COUNT; i++) d->active[i] = 0;
        d->active[0] = (uint8_t)keep_setup;
        wr(d, DWC3_DALEPENA, 3);
        wr(d, DWC3_DCFG, rd(d, DWC3_DCFG) & ~DWC3_DCFG_DEVADDR_MASK);
        d->control_state = CTRL_SETUP;
        /* The next CONNECTDONE arms a new SETUP transfer. */
        return 0;
    }
    if (event == DWC3_DEVT_CONNECTDONE) {
        speed = rd(d, DWC3_DSTS) & DWC3_DSTS_CONNECTSPD;
        d->link_events[3] = speed;
        d->super_speed = d->max_speed && (speed == DWC3_DSTS_SUPERSPEED || speed == DWC3_DSTS_SUPERSPEED_PLUS) ? (uint8_t)speed : 0;
        if (!d->super_speed && speed != DWC3_DSTS_HIGHSPEED && speed != DWC3_DSTS_FULLSPEED1 &&
            speed != DWC3_DSTS_FULLSPEED2) return -6;
        d->full_speed = !d->super_speed && speed != DWC3_DSTS_HIGHSPEED;
        d->packet_size = d->super_speed ? 1024 : d->full_speed ? 64 : 512;
        d->control_packet = d->super_speed ? 512 : 64;
        d->data_transfers = 0;
        d->hid = d->hid_able && d->hid_wanted && !d->super_speed && !d->pad;
        d->mic = d->pad ? d->pad_mic && d->pad == PAD2_PRO : d->mic_able && d->hid;
        if (d->pad) d->interfaces = d->mic ? 5 : 2;
        else if (d->vendor) d->interfaces = d->mic ? 6 : d->hid ? 4 : 3;
        if (configure_ep(d, 0, DWC3_DEPCMD_TYPE_CONTROL, d->control_packet, CONFIGURE_MODIFY) ||
            configure_ep(d, 1, DWC3_DEPCMD_TYPE_CONTROL, d->control_packet, CONFIGURE_MODIFY) ||
            configure_ep(d, EP_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_MODIFY) ||
            configure_ep(d, EP_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_MODIFY)) return -4;
        if (d->vendor && !d->pad &&
            (configure_ep(d, EP_VIN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_MODIFY) ||
             configure_ep(d, EP_VOUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, CONFIGURE_MODIFY))) return -4;
        if (d->control_state == CTRL_SETUP && d->active[0]) return 0;   /* still armed from before the reset */
        return setup_phase(d);
    }
    if (event == DWC3_DEVT_EVNTOVERFLOW || event == DWC3_DEVT_ERRTICERR) return -7;
    return 0;
}
/* A vendor transfer error is the block layer's to retry; it never latches the console's failure state. */
static int vendor_complete(struct dwc3 *d, unsigned ep, unsigned status, uint32_t residual)
{
    struct vendor_xfer *x = &d->vx[ep - EP_VOUT];
    uint32_t trbsts = DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size);
    x->done = 1;
    if ((status & DEPEVT_STATUS_BUSERR) || trbsts != DWC3_TRBSTS_OK || residual > x->length ||
        (ep == EP_VIN && residual)) {
        x->result = -8; x->actual = 0; return 0;
    }
    x->actual = x->length - residual;
    x->result = 0;
    /* Discard lines the CPU may have fetched speculatively while the controller wrote. */
    if (ep == EP_VOUT && x->actual) sync(d, x->cpu, x->length, DWC3_FROM_DEVICE);
    return 0;
}
static int handle_event(struct dwc3 *d, uint32_t event)
{
    unsigned ep, type, status;
    uint32_t residual;
    if (event & 1u) {
        if (((event >> 1) & 127u) == 0) return device_event(d, (event >> 8) & 15u);
        trace(d, DWC3_TRACE_BAD_EVENT, event, 0); return 0;
    }
    ep = (event >> 1) & 31u;
    type = (event >> 6) & 15u;
    status = (event >> 12) & 15u;
    if (!ep_used(d, ep)) {
        trace(d, DWC3_TRACE_BAD_EVENT, event, 1); return 0;
    }
    if (ep == mic_ep(d) && d->mic) /* what went out is looked at in mic_pump */
        return type == DWC3_DEPEVT_XFERNOTREADY && d->mic_alt && !d->active[ep] ? mic_start(d, event >> 16) : 0;
    if (d->pad && ep == EP_EAR)
        return type == DWC3_DEPEVT_XFERNOTREADY && d->ear_alt && !d->active[ep] ? ear_start(d, event >> 16) : 0;
    if (ep < 2) {
        d->ep0_events++;
        if (type == DWC3_DEPEVT_XFERNOTREADY) d->ep0_not_ready++;
    }
    if (type == DWC3_DEPEVT_XFERCOMPLETE) {
        if (ep >= (d->vendor ? EP_VOUT : EP_OUT) && ep != EP_HID) d->data_transfers++;
        if (!d->active[ep]) return 0;
        sync(d, trb(d, ep), 64, DWC3_FROM_DEVICE);
        residual = trb(d, ep)->size & DWC3_TRB_SIZE_MASK;
        d->active[ep] = 0;
        if (ep == EP_HID) return 0; /* a report that failed is followed by the next one */
        if (ep >= EP_VOUT) return vendor_complete(d, ep, status, residual);
        if (status & DEPEVT_STATUS_BUSERR) return -8;
        if (ep < 2 && DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size) == DWC3_TRBSTS_SETUP_PENDING)
            return setup_phase(d);
        if (ep < 2) return control_complete(d, ep, residual);
        if (DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size) != DWC3_TRBSTS_OK) return -8;
        if (d->pad) {
            if (ep == EP_OUT && residual <= PAD2_BYTES) {
                sync(d, buffer(d, EP_OUT), PAD2_BYTES, DWC3_FROM_DEVICE);
                trace(d, DWC3_TRACE_SETUP, (uint32_t)buffer(d, EP_OUT)[0] << 24 | (uint32_t)buffer(d, EP_OUT)[1] << 16 | buffer(d, EP_OUT)[3], ~0u);
                pad2_question(&d->pad2, buffer(d, EP_OUT), PAD2_BYTES - residual);
            }
            return 0; /* EP_TOLD: vibration, which there is none of */
        }
        if (ep == EP_OUT) {
            if (residual > EP_BUFFER_BYTES) return -8;
            sync(d, buffer(d, EP_OUT), EP_BUFFER_BYTES, DWC3_FROM_DEVICE);
            rx_push(d, buffer(d, EP_OUT), EP_BUFFER_BYTES - residual);
        }
        if (ep == EP_IN) {
            if (residual > d->in_length) return -8;
            d->tx_tail = (d->tx_tail + d->in_length - residual) % TX_BYTES;
            d->tx_used -= d->in_length - residual;
            d->zlp_pending = d->in_length != 0 && residual == 0 &&
                             (d->in_length % d->packet_size) == 0;
        }
    } else if (type == DWC3_DEPEVT_XFERNOTREADY && !d->active[ep] && ep < 2) {
        return control_not_ready(d, ep, status);
    }
    return 0;
}

size_t dwc3_context_bytes(void) { return sizeof(struct dwc3); }
int dwc3_init(void *context, size_t context_bytes,
                  const struct dwc3_platform *platform,
                  const struct dwc3_identity *identity,
                  void *dma_cpu, uint64_t dma_device, size_t dma_bytes)
{
    return dwc3_init_ex(context, context_bytes, platform, identity, dma_cpu, dma_device, dma_bytes, 0);
}
/* The controller programming dwc3_init_ex and dwc3_reinit share: halt, core soft reset, the event buffer, device mode
 * at the speed offered, the device events and every endpoint's configuration. */
static int program(struct dwc3 *d, unsigned interrupts)
{
    unsigned ep;
    uint32_t params;
    if (halt(d)) return -3;
    d->event_offset = 0;
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) | DWC3_DCTL_CSFTRST);
    if (wait_mask(d, DWC3_DCTL, DWC3_DCTL_CSFTRST, 0)) return -3;
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0);
    /* A previous USB owner may have left other interrupters and unacknowledged
     * event counts. Halt precedes replacing any event-DMA mapping. */
    for (ep = 0; ep < interrupts; ep++) {
        wr(d, DWC3_GEVNTSIZ(ep), 1u << 31);
        params = rd(d, DWC3_GEVNTCOUNT(ep)) & DWC3_GEVNTCOUNT_MASK;
        wr(d, DWC3_GEVNTCOUNT(ep), params);
        wr(d, DWC3_GEVNTADRLO(ep), 0); wr(d, DWC3_GEVNTADRHI(ep), 0);
    }
    zero(d->dma_cpu, DWC3_DMA_BYTES);
    sync(d, d->dma_cpu, DWC3_DMA_BYTES, DWC3_TO_DEVICE);
    wr(d, DWC3_GCTL, (rd(d, DWC3_GCTL) & ~(DWC3_GCTL_PRTCAPDIR(3) |
         DWC3_GCTL_GBLHIBERNATIONEN)) | DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_DEVICE));
    wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~(DWC3_DCFG_SPEED_MASK | DWC3_DCFG_DEVADDR_MASK |
         DWC3_DCFG_LPM_CAP)) | (d->force_full_speed ? DWC3_DCFG_FULLSPEED2 /* 1; with 3 the DWC_usb31 comes up at high speed (v658 to v680) */ : d->max_speed));
    if (d->max_speed && !d->force_full_speed) {
        wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) & ~(DWC3_DCTL_INITU1ENA | DWC3_DCTL_ACCEPTU1ENA | DWC3_DCTL_INITU2ENA |
                                              DWC3_DCTL_ACCEPTU2ENA | DWC3_DCTL_ULSTCHNGREQ_MASK));
        wr(d, DWC3_GUSB3PIPECTL(0), rd(d, DWC3_GUSB3PIPECTL(0)) & ~DWC3_GUSB3PIPECTL_SUSPHY);
    }
    wr(d, DWC3_GEVNTADRLO(0), (uint32_t)d->dma_device);
    wr(d, DWC3_GEVNTADRHI(0), (uint32_t)(d->dma_device >> 32));
    /* Mask the event IRQ; status still accumulates for polling. */
    wr(d, DWC3_GEVNTSIZ(0), EVENT_BYTES | (1u << 31));
    wr(d, DWC3_GEVNTCOUNT(0), 0);
    wr(d, DWC3_DEVTEN, DWC3_DEVTEN_DISCONNEVTEN | DWC3_DEVTEN_USBRSTEN |
         DWC3_DEVTEN_CONNECTDONEEN | DWC3_DEVTEN_EVNTOVERFLOWEN | DWC3_DEVTEN_ERRTICERREN);
    if (ep_command(d, 0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0)) goto fail;
    for (ep = 0; ep < EP_COUNT; ep++) {
        unsigned type, mps;
        if (!ep_kind(d, ep, &type, &mps)) continue;
        if (configure_ep(d, ep, type, mps, CONFIGURE_FIRST)) goto fail;
    }
    wr(d, DWC3_DALEPENA, 3);
    return 0;
fail:
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0); return -4;
}
/* Whether TX FIFO n holds this many packets of this size (GHWPARAMS0: the RAM's width in bits; one word more for each packet and one over). */
static int fifo_holds(struct dwc3 *d, unsigned n, unsigned bytes, unsigned packets)
{
    uint32_t width = ((rd(d, DWC3_GHWPARAMS0) >> 8) & 255u) / 8u;
    uint32_t words = rd(d, DWC3_GTXFIFOSIZ(n)) & (d->usb31 ? 0x7fffu : 0xffffu);
    return width && words >= packets * ((bytes + width) / width) + 1u;
}
int dwc3_init_ex(void *context, size_t context_bytes,
                 const struct dwc3_platform *platform,
                 const struct dwc3_identity *identity,
                 void *dma_cpu, uint64_t dma_device, size_t dma_bytes, unsigned features)
{
    struct dwc3 *d = context;
    unsigned interrupts, total_eps, in_eps;
    uint32_t id, params, fifo = 0;
    size_t manufacturer_chars, product_chars, serial_chars;
    if (!context || ((uintptr_t)context & 7u) || context_bytes < sizeof(*d) ||
        !platform || !platform->read32 || !platform->write32 || !platform->delay_us ||
        !platform->dma_sync || !platform->barrier || !dma_cpu ||
        ((uintptr_t)dma_cpu & (DWC3_DMA_ALIGNMENT - 1)) ||
        (dma_device & (DWC3_DMA_ALIGNMENT - 1)) ||
        dma_device > UINT64_MAX - DWC3_DMA_BYTES || dma_bytes < DWC3_DMA_BYTES)
        return -1;
    if (!identity || !identity->vid || !identity->pid ||
        !(manufacturer_chars = identity_chars(identity->manufacturer)) ||
        !(product_chars = identity_chars(identity->product)) ||
        !(serial_chars = identity_chars(identity->serial))) return -1;
    zero(d, sizeof(*d)); copy(&d->io, platform, sizeof(*platform));
    copy(d->device_descriptor, device_descriptor, sizeof(device_descriptor));
    d->device_descriptor[8] = (uint8_t)identity->vid;
    d->device_descriptor[9] = (uint8_t)(identity->vid >> 8);
    d->device_descriptor[10] = (uint8_t)identity->pid;
    d->device_descriptor[11] = (uint8_t)(identity->pid >> 8);
    string_descriptor(d->manufacturer, identity->manufacturer, manufacturer_chars);
    string_descriptor(d->product, identity->product, product_chars);
    string_descriptor(d->serial, identity->serial, serial_chars);
    d->dma_cpu = dma_cpu; d->dma_device = dma_device;
    d->packet_size = 512; d->control_packet = 64;
    d->line_coding[0] = 0; d->line_coding[1] = 0xc2;
    d->line_coding[2] = 1; d->line_coding[6] = 8;
    id = rd(d, DWC3_GSNPSID); trace(d, DWC3_TRACE_ID, id, 0);
    if ((id & 0xffff0000u) != 0x55330000u && (id & 0xffff0000u) != 0x33310000u)
        return -2;
    d->usb31 = (id & 0xffff0000u) == 0x33310000u;
    params = rd(d, DWC3_GHWPARAMS3);
    total_eps = (params >> 12) & 63u;
    in_eps = (params >> 18) & 31u;
    if (total_eps < EP_LEGACY_COUNT || in_eps < 3 || in_eps > total_eps || total_eps - in_eps < 3)
        return -2;
    d->ep_limit = EP_LEGACY_COUNT; d->interfaces = 2;
    if (features & DWC3_FEATURE_VENDOR_BULK) {
        /* EP 6/7 need eight physical endpoints, four of them IN (EP0..EP3 IN), and a TX FIFO for EP3 IN.
         * Anything less keeps the exact CDC-only device rather than advertising endpoints that cannot move data. */
        fifo = DWC3_GTXFIFOSIZ_TXFDEF(rd(d, DWC3_GTXFIFOSIZ(3)));
        d->vendor_fifo = fifo;
        if (total_eps < EP_VENDOR_COUNT || in_eps < 4 || total_eps - in_eps < 4)
            d->vendor_state = DWC3_VENDOR_NO_ENDPOINTS;
        else if (!fifo)
            d->vendor_state = DWC3_VENDOR_NO_FIFO;
        else {
            d->vendor_state = DWC3_VENDOR_ON;
            d->vendor = 1; d->interfaces = 3;
            d->hid_able = total_eps >= EP_HID_COUNT && in_eps >= 5 && fifo_holds(d, 4, 16, 1);
            d->mic_able = d->hid_able && total_eps >= EP_COUNT && in_eps >= 6 && fifo_holds(d, 5, MIC_PACKET, 2);
            d->ep_limit = d->mic_able ? EP_COUNT : d->hid_able ? EP_HID_COUNT : EP_VENDOR_COUNT;
            d->pad_able = fifo_holds(d, 1, PAD2_BYTES, 1);
            d->pad_mic = d->pad_able && fifo_holds(d, 3, MIC_ROOM, 2);
            /* Composite device class (IAD), bcdDevice 1.01 so a host never confuses it with the CDC-only device. */
            d->device_descriptor[4] = 0xef; d->device_descriptor[5] = 2; d->device_descriptor[6] = 1;
            d->device_descriptor[12] = 1;
        }
    }
    if ((features & (DWC3_FEATURE_SUPERSPEED | DWC3_FEATURE_SUPERSPEED_PLUS)) && fifo_holds(d, 0, 512, 1) &&
        fifo_holds(d, 2, 1024, 1) && (!d->vendor || fifo_holds(d, 3, 1024, SUPER_BURST))) {
        d->max_speed = (features & DWC3_FEATURE_SUPERSPEED_PLUS) && d->usb31 ? DWC3_DCFG_SUPERSPEED_PLUS : DWC3_DCFG_SUPERSPEED;
        d->offered_speed = d->max_speed;
        /* bcdUSB 2.10 tells a high-speed host that there is a BOS; 3.10 or 3.00 with 2^9-byte control packets at SuperSpeed. */
        d->device_descriptor[2] = 0x10;
        copy(d->super_descriptor, d->device_descriptor, sizeof(d->super_descriptor));
        d->super_descriptor[2] = d->max_speed == DWC3_DCFG_SUPERSPEED_PLUS ? 0x10 : 0;
        d->super_descriptor[3] = 3;
        d->super_descriptor[7] = 9;
    }
    interrupts = (rd(d, DWC3_GHWPARAMS1) >> 15) & 63u;
    if (!interrupts || interrupts > 32) return -2;
    d->initialized = program(d, interrupts) == 0;
    return d->initialized ? 0 : -4;
}
int dwc3_start(struct dwc3 *d)
{
    if (!d || !d->initialized || d->failed) return -1;
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) | DWC3_DCTL_RUN_STOP);
    d->running = 1; return 0;
}
int dwc3_poll(struct dwc3 *d, unsigned budget)
{
    uint32_t bytes, event;
    unsigned done = 0;
    int ret = 0;
    if (!d || !d->running || d->failed) return -1;
    if (budget > 256) budget = 256;
    bytes = rd(d, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
    if (bytes > EVENT_BYTES) { d->failed = -7; return -7; }
    while (bytes >= 4 && done < budget) {
        uint8_t *p = d->dma_cpu + d->event_offset;
        sync(d, p, 4, DWC3_FROM_DEVICE);
        event = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                ((uint32_t)p[3] << 24);
        d->event_offset = (d->event_offset + 4) % EVENT_BYTES;
        ret = handle_event(d, event);
        d->events++; d->last_event = event;
        wr(d, DWC3_GEVNTCOUNT(0), 4);
        done++; bytes -= 4;
        if (ret) { d->failed = ret; return ret; }
    }
    ret = pump(d);
    if (ret) { d->failed = ret; return ret; }
    return (int)done;
}
/* One DWC3 error used to end the console for the rest of the boot. dwc3_poll() latches
 * d->failed on an event-ring overflow or on any handle_event/pump error and nothing in this
 * file clears it, so every later poll returns -1 at its first line; the debug layer turns that
 * into IO_FAILED, its worker thread exits on the next status read, nothing drains the event
 * ring or answers IN tokens, and the host resets the port. Observed 2026-10-28 as the CDC
 * device leaving the USB bus at t=5 s, 35 s and 110 s in different boots, while the system
 * kept running. Bring the controller back instead of giving up: acknowledge whatever is
 * outstanding in the event ring so the device re-arms, restart the ring pointer, and clear
 * the latch. dwc3_init() is not needed: the configuration, the endpoints and the DMA buffers
 * are all still valid, only the event bookkeeping and the latch are not. */
int dwc3_recover(struct dwc3 *d)
{
    unsigned ep;
    uint32_t pending;
    if (!d || !d->initialized) return -1;
    d->failed = 0;
    pending = rd(d, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
    if (pending) wr(d, DWC3_GEVNTCOUNT(0), pending);
    d->event_offset = 0;
    /* EP0 is configured again below: end what it has armed first (a SETUP included), so the SETUP
     * armed again afterwards (here, or by the next CONNECTDONE) is the only one. */
    (void)end_transfer(d, 0);
    (void)end_transfer(d, 1);
    d->active[0] = d->active[1] = 0;
    d->control_state = CTRL_SETUP;
    /* Re-run the endpoint configuration exactly as dwc3_init does. Clearing the latch alone
     * leaves the controller on the bus with stalled endpoints: a DEPCFG or DEPSTARTCFG that
     * never completed, or a transfer nothing ever ended. That state recovers on paper and
     * carries no data, which is worse than the failure it hides. */
    (void)ep_command(d, 0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0);
    /* The reconfiguration below abandons whatever a vendor transfer had armed. */
    if (d->vendor) {
        d->active[EP_VOUT] = d->active[EP_VIN] = d->active[EP_HID] = d->active[EP_MIC] = 0;
        d->mic_alt = 0;
        vendor_reset(d);
    }
    for (ep = 0; ep < EP_COUNT; ep++) {
        unsigned type, mps;
        if (!ep_kind(d, ep, &type, &mps)) continue;
        (void)configure_ep(d, ep, type, mps, CONFIGURE_FIRST);
    }
    wr(d, DWC3_DALEPENA, 3);
    if (!d->running) {
        wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) | DWC3_DCTL_RUN_STOP);
        d->running = 1;
    } else (void)setup_phase(d);   /* still on the bus: no CONNECTDONE is coming to arm it */
    d->failed = 0;
    return 0;
}
/* Link recovery: drops the device off the bus as a DISCONN event would (ends transfers, resets the control and
 * configuration state), clears RUN_STOP and waits for the halt. dwc3_recover puts it back on the bus. */
int dwc3_soft_disconnect(struct dwc3 *d)
{
    int ret;
    if (!d || !d->initialized) return -1;
    ret = device_event(d, DWC3_DEVT_DISCONN);
    if (halt(d) && !ret) ret = -3;
    d->running = 0;
    return ret;
}
/* Link recovery after the PHY was reset under the controller: the core soft reset and the whole of dwc3_init_ex's
 * programming again, with the software state of a fresh device. full_speed limits the device to full speed from now
 * on (no high-speed chirp). The caller restarts it with dwc3_start. */
int dwc3_reinit(struct dwc3 *d, int full_speed)
{
    unsigned ep, interrupts;
    int ret;
    if (!d || !d->initialized) return -1;
    interrupts = (rd(d, DWC3_GHWPARAMS1) >> 15) & 63u;
    if (!interrupts || interrupts > 32) return -2;
    d->configured = d->dtr = d->zlp_pending = 0;
    rx_reset(d);
    if (d->vendor) vendor_reset(d);
    for (ep = 0; ep < EP_COUNT; ep++) d->active[ep] = 0;
    d->control_state = CTRL_SETUP;
    d->event_offset = 0;
    d->running = 0;
    d->force_full_speed = full_speed != 0;
    d->super_speed = 0; d->control_packet = 64; d->packet_size = 512;
    d->first_failure = 0;
    ret = program(d, interrupts);
    d->failed = ret;
    return ret;
}
void dwc3_link_events(const struct dwc3 *d, uint32_t out[4])
{
    unsigned i;
    for (i = 0; i < 4; i++) out[i] = d ? d->link_events[i] : 0;
}
void dwc3_link_counts(const struct dwc3 *d, uint32_t *setups, uint32_t *command_failures)
{
    if (setups) *setups = d ? d->setups : 0;
    if (command_failures) *command_failures = d ? d->command_failures : 0;
}
void dwc3_link_diag(const struct dwc3 *d, uint32_t out[3])
{
    out[0] = d ? d->ep0_events : 0;
    out[1] = d ? d->ep0_not_ready : 0;
    out[2] = d ? d->first_failure : 0;
}
int dwc3_configured(const struct dwc3 *d) { return d && d->running && !d->failed && d->configured; }
/* DSTS.SOFFN (bits 17:3): the host's (micro)frame number, which only advances while a host drives the bus. */
uint32_t dwc3_frame(struct dwc3 *d) { return d && d->initialized ? (rd(d, DWC3_DSTS) >> 3) & 0x3fffu : 0; }
unsigned dwc3_max_speed(const struct dwc3 *d) { return d && d->initialized ? d->max_speed : 0; }
void dwc3_limit_speed(struct dwc3 *d, unsigned speed)
{
    if (d && d->initialized && speed < d->max_speed) d->max_speed = speed >= DWC3_DCFG_SUPERSPEED ? DWC3_DCFG_SUPERSPEED : 0;
}
void dwc3_unlimit_speed(struct dwc3 *d) { if (d && d->initialized) d->max_speed = d->offered_speed; }
unsigned dwc3_super_speed(const struct dwc3 *d) { return d && d->initialized && d->running ? d->super_speed : 0; }
uint32_t dwc3_data_transfers(const struct dwc3 *d) { return d && d->initialized ? d->data_transfers : 0; }
int dwc3_super_link_up(struct dwc3 *d) { return dwc3_super_speed(d) && !DWC3_DSTS_USBLNKST(rd(d, DWC3_DSTS)); }
size_t dwc3_queue(struct dwc3 *d, const void *bytes, size_t count)
{
    const uint8_t *p = bytes;
    size_t n = count, i;
    if (!d || !d->initialized || !bytes) return 0;
    if (n > TX_BYTES - d->tx_used) n = TX_BYTES - d->tx_used;
    for (i = 0; i < n; i++) { d->tx[d->tx_head] = p[i]; d->tx_head = (d->tx_head + 1) % TX_BYTES; }
    d->tx_used += (uint32_t)n;
    d->dropped += count - n;
    return n;
}
size_t dwc3_read(struct dwc3 *d, void *bytes, size_t count)
{
    uint8_t *to = bytes;
    size_t n, i;
    if (!d || !bytes || !count) return 0;
    n = count < d->rx_used ? count : d->rx_used;
    for (i = 0; i < n; i++) {
        to[i] = d->rx[d->rx_tail];
        d->rx_tail = (d->rx_tail + 1u) % DWC3_RX_BYTES;
    }
    d->rx_used -= (uint32_t)n;
    return n;
}
int dwc3_ready(const struct dwc3 *d) { return d && d->running && !d->failed && d->configured && d->dtr; }
size_t dwc3_queued(const struct dwc3 *d) { return d ? d->tx_used : 0; }
uint64_t dwc3_dropped(const struct dwc3 *d) { return d ? d->dropped : 0; }
size_t dwc3_rx_pending(const struct dwc3 *d) { return d ? d->rx_used : 0; }
uint64_t dwc3_rx_overflow(const struct dwc3 *d) { return d ? d->rx_overflow : 0; }
uint32_t dwc3_rx_generation(const struct dwc3 *d) { return d ? d->rx_generation : 0; }
void dwc3_snapshot(struct dwc3 *d, struct dwc3_snapshot *s)
{
    unsigned ep;
    if (!d || !s) return;
    zero(s, sizeof(*s));
    s->events = d->events; s->commands = d->commands; s->last_event = d->last_event;
    s->event_offset = d->event_offset; s->failed = d->failed;
    s->snpsid = rd(d, DWC3_GSNPSID); s->gctl = rd(d, DWC3_GCTL);
    s->dcfg = rd(d, DWC3_DCFG); s->dctl = rd(d, DWC3_DCTL); s->dsts = rd(d, DWC3_DSTS);
    s->event_count = rd(d, DWC3_GEVNTCOUNT(0)); s->enabled_endpoints = rd(d, DWC3_DALEPENA);
    s->configured = d->configured; s->dtr = d->dtr; s->queued = d->tx_used;
    s->rx_pending = d->rx_used; s->rx_generation = d->rx_generation;
    s->rx_overflow = d->rx_overflow;
    for (ep = 0; ep < EP_COUNT; ep++) if (d->active[ep]) s->active_endpoints |= 1u << ep;
}
int dwc3_stop(struct dwc3 *d)
{
    unsigned ep;
    if (!d || !d->initialized) return -1;
    d->dtr = d->configured = 0;
    rx_reset(d);
    for (ep = 0; ep < EP_COUNT; ep++) {
        if (ep < 2 && d->control_state != CTRL_IN_ACTIVE && d->control_state != CTRL_OUT_ACTIVE)
            continue;
        if (end_transfer(d, ep)) return -4;
    }
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0);
    if (halt(d)) return -3;
    d->running = 0; return 0;
}

/* Vendor bulk function. The caller serializes these with dwc3_poll on the same CPU, exactly as for dwc3_read. */
int dwc3_vendor_submit(struct dwc3 *d, unsigned in, void *cpu, uint64_t dma, uint32_t bytes)
{
    unsigned ep = in ? EP_VIN : EP_VOUT;
    struct vendor_xfer *x;
    if (!d || !d->initialized || !d->running || d->failed || !d->vendor || d->pad || !d->configured || !cpu ||
        d->active[ep] || !bytes || bytes > DWC3_VENDOR_MAX_BYTES || (dma & 3u) || ((uintptr_t)cpu & 3u) ||
        dma > UINT64_MAX - bytes) return -1;
    /* OUT buffers are whole packets (DWC3 requirement); an IN transfer that ends on a packet boundary would need a
     * ZLP the host cannot tell from "more to come", so the protocol never builds one and this refuses it. */
    if (in ? (bytes % d->packet_size) == 0 : (bytes % d->packet_size) != 0) return -1;
    x = &d->vx[in ? 1 : 0];
    x->cpu = cpu; x->length = bytes; x->actual = 0; x->result = 0; x->done = 0;
    /* Clean the whole buffer in both directions: an OUT buffer must hold no dirty line that a later eviction could
     * write over the controller's data. */
    sync(d, cpu, bytes, DWC3_TO_DEVICE);
    if (arm(d, ep, DWC3_TRBCTL_NORMAL, dma, bytes)) {
        x->cpu = 0; x->length = 0; return -4;
    }
    return 0;
}
int dwc3_vendor_cancel(struct dwc3 *d, unsigned in)
{
    unsigned ep = in ? EP_VIN : EP_VOUT;
    struct vendor_xfer *x;
    if (!d || !d->initialized || !d->vendor) return -1;
    x = &d->vx[in ? 1 : 0];
    if (d->active[ep] && end_transfer(d, ep)) return -4;
    x->cpu = 0; x->length = x->actual = 0; x->result = 0; x->done = 0;
    return 0;
}
void dwc3_vendor_status(const struct dwc3 *d, struct dwc3_vendor_status *s)
{
    if (!s) return;
    zero(s, sizeof(*s));
    if (!d || !d->initialized) return;
    s->state = d->vendor_state; s->configured = d->vendor && !d->pad && d->configured;
    s->generation = d->vendor_generation; s->fifo = d->vendor_fifo;
    s->out_active = d->active[EP_VOUT]; s->in_active = d->active[EP_VIN];
    s->out_done = d->vx[0].done; s->in_done = d->vx[1].done;
    s->out_actual = d->vx[0].actual; s->in_actual = d->vx[1].actual;
    s->out_result = d->vx[0].result; s->in_result = d->vx[1].result;
}

/* The mouse and keyboard. The caller serializes these with dwc3_poll as well. */
void dwc3_hid_offer(struct dwc3 *d, int on) { if (d && d->initialized) d->hid_wanted = on != 0; }
int dwc3_hid_state(const struct dwc3 *d)
{
    return dwc3_configured(d) && d->hid ? d->active[EP_HID] ? 1 : 2 : 0;
}
int dwc3_hid_send(struct dwc3 *d, const void *report, size_t bytes)
{
    if (dwc3_hid_state(d) != 2 || !report || !bytes || bytes > DWC3_HID_MAX_BYTES) return -1;
    copy(d->dma_cpu + HID_OFFSET, report, bytes);
    sync(d, d->dma_cpu + HID_OFFSET, 64, DWC3_TO_DEVICE);
    return arm(d, EP_HID, DWC3_TRBCTL_NORMAL, d->dma_device + HID_OFFSET, (uint32_t)bytes);
}

/* The microphone. */
void dwc3_mic_source(struct dwc3 *d, void (*take)(void *, int16_t *), void *cookie)
{
    if (!d || !d->initialized) return;
    d->mic_cookie = cookie; d->mic_take = take;
}
int dwc3_mic_state(const struct dwc3 *d, uint32_t counts[3])
{
    unsigned i;
    for (i = 0; counts && i < 3; i++) counts[i] = d ? d->mic_counts[i] : 0;
    return !d || !d->initialized || !(d->pad ? d->pad_mic : d->mic_able) ? -1 : !dwc3_configured(d) || !d->mic ? 0 : d->mic_alt ? 2 : 1;
}

/* The game controller instead of everything else (Pad2.h). */
int dwc3_pad(struct dwc3 *d, unsigned kind)
{
    if (!d || !d->initialized || d->running || kind > PAD2_GC || (kind && !d->pad_able)) return -1;
    d->pad = (uint8_t)kind;
    pad2_begin(&d->pad2, kind);
    return 0;
}
int dwc3_pad_state(const struct dwc3 *d, uint32_t counts[3])
{
    if (!d || !d->initialized || !d->pad) return 0;
    if (counts) { counts[0] = d->pad2.questions; counts[1] = d->pad2.unknown; counts[2] = d->pad2.reports; }
    return !dwc3_configured(d) ? 1 : d->pad2.started ? 3 : 2;
}
void dwc3_ear_sink(struct dwc3 *d, void (*give)(void *, const int16_t *, uint32_t, uint32_t), void *cookie)
{
    if (!d || !d->initialized) return;
    d->ear_cookie = cookie; d->ear_give = give;
}
int dwc3_ear_state(const struct dwc3 *d, uint32_t counts[4], int *volume)
{
    unsigned i;
    if (!d || !d->initialized) return 0;
    for (i = 0; counts && i < 4; i++) counts[i] = d->ear_counts[i];
    if (volume) *volume = d->ear_mute ? -32768 : d->ear_volume;
    return d->pad && d->configured && d->ear_alt;
}
void dwc3_pad_headset(struct dwc3 *d, unsigned state) { if (d && d->initialized) d->pad2.headset = (uint8_t)state; }
const uint8_t *dwc3_pad_question(const struct dwc3 *d) { return d && d->initialized && d->pad ? d->pad2.asked : 0; }
int dwc3_pad_input(struct dwc3 *d, const uint8_t report[PAD2_INPUT_BYTES])
{
    uint8_t kind;
    if (!d || !d->initialized || !report || pad2_take(&d->pad2.in, report, &kind)) return -1;
    return kind;
}
