/* SPDX-License-Identifier: MIT */
#ifndef DWC3_H
#define DWC3_H
#include <stddef.h>
#include <stdint.h>

/* One caller-owned, contiguous device-DMA mapping. Never assume DMA == PA. */
#define DWC3_DMA_BYTES 32768u
#define DWC3_DMA_ALIGNMENT 4096u
#define DWC3_CONTEXT_ALIGNMENT 8u
#define DWC3_CONTEXT_BYTES 20480u
#define DWC3_TX_BYTES 16384u
#define DWC3_RX_BYTES 512u

/* Copied at init; no SoC configuration, OS headers or platform IDs here.
 * Each string must contain 1..31 printable ASCII characters. */
struct dwc3_identity {
    uint16_t vid, pid;
    const char *manufacturer, *product, *serial;
};

enum dwc3_sync_direction {
    DWC3_TO_DEVICE,
    DWC3_FROM_DEVICE
};

enum dwc3_trace {
    DWC3_TRACE_ID = 1,
    DWC3_TRACE_TIMEOUT,
    DWC3_TRACE_COMMAND,
    DWC3_TRACE_DEVICE_EVENT,
    DWC3_TRACE_SETUP,
    DWC3_TRACE_UNSUPPORTED,
    DWC3_TRACE_BAD_EVENT,
    DWC3_TRACE_READY
};

struct dwc3_platform {
    void *cookie;
    uint32_t (*read32)(void *cookie, uint32_t offset);
    void (*write32)(void *cookie, uint32_t offset, uint32_t value);
    void (*delay_us)(void *cookie, uint32_t usec);
    /* Must also handle noncoherent DMA. Event/TRB cache lines are separate. */
    void (*dma_sync)(void *cookie, void *cpu, size_t bytes,
                     enum dwc3_sync_direction direction);
    void (*barrier)(void *cookie);
    void (*trace)(void *cookie, enum dwc3_trace event, uint32_t a, uint32_t b);
};

struct dwc3;
size_t dwc3_context_bytes(void);
/* Platform must have already established device role, PHY/clocks, power and
 * SMMU mapping. This resets only the DWC device side; it never initializes PHY.
 * Buffers must remain mapped at the same CPU/DMA addresses for this instance.
 * Returns 0 or a negative code. On failure controller is left stopped. */
int dwc3_init(void *context, size_t context_bytes,
                  const struct dwc3_platform *platform,
                  const struct dwc3_identity *identity,
                  void *dma_cpu, uint64_t dma_device, size_t dma_bytes);
int dwc3_start(struct dwc3 *dev);
/* Each poll is bounded to min(budget, 256) events. Call from one CPU only;
 * no interrupts, allocation, scheduler, EFI or platform-library calls occur. */
int dwc3_poll(struct dwc3 *dev, unsigned int budget);
/* Nonblocking ring; accepts early messages before the host opens the port. */
size_t dwc3_queue(struct dwc3 *dev, const void *bytes, size_t count);
/* Nonblocking bulk-OUT receive ring. The caller must serialize this with poll
 * on the same CPU. A device reset/disconnect clears pending RX bytes and
 * advances rx_generation so a protocol parser can invalidate its state. */
size_t dwc3_read(struct dwc3 *dev, void *bytes, size_t count);
int dwc3_ready(const struct dwc3 *dev);
size_t dwc3_queued(const struct dwc3 *dev);
uint64_t dwc3_dropped(const struct dwc3 *dev);
size_t dwc3_rx_pending(const struct dwc3 *dev);
uint64_t dwc3_rx_overflow(const struct dwc3 *dev);
uint32_t dwc3_rx_generation(const struct dwc3 *dev);
struct dwc3_snapshot {
    uint32_t events, commands, last_event, event_offset;
    uint32_t snpsid, gctl, dcfg, dctl, dsts, event_count, enabled_endpoints;
    uint32_t configured, dtr, queued, active_endpoints;
    uint32_t rx_pending, rx_generation;
    uint64_t rx_overflow;
    int32_t failed;
};
/* Read-only diagnostics, for callers that already own powered MMIO access. */
void dwc3_snapshot(struct dwc3 *dev, struct dwc3_snapshot *snapshot);
/* Stops DMA. Do not release mapping until this succeeds. */
int dwc3_stop(struct dwc3 *dev);
int dwc3_recover(struct dwc3 *dev);
/* Link recovery: soft disconnect (dwc3_recover reconnects), the configured state without the CDC DTR, and the
 * SOF frame number. */
/* SETUP packets received and endpoint commands that failed, since init (link diagnostics). */
void dwc3_link_counts(const struct dwc3 *dev, uint32_t *setups, uint32_t *command_failures);
/* EP0/EP1 endpoint events and XferNotReady events since init, and the first endpoint command that failed since
 * dwc3_reinit (ep << 12 | command << 8 | status << 4 | 1; status 15: the command never completed; 0: none). */
void dwc3_link_diag(const struct dwc3 *dev, uint32_t out[3]);
int dwc3_soft_disconnect(struct dwc3 *dev);
int dwc3_reinit(struct dwc3 *dev, int full_speed);
/* Device events since init: [0] USB resets, [1] connect-done, [2] disconnects, [3] the last connect speed (DSTS). */
void dwc3_link_events(const struct dwc3 *dev, uint32_t out[4]);
int dwc3_configured(const struct dwc3 *dev);
uint32_t dwc3_frame(struct dwc3 *dev);

/* SuperSpeed, only with DWC3_FEATURE_SUPERSPEED (5 Gbit/s) or DWC3_FEATURE_SUPERSPEED_PLUS (10 Gbit/s, DWC_usb31 only). The platform
 * hands over a USB3 PHY that already runs; this code never programs it. The controller itself falls back to high speed when the host
 * does not answer at SuperSpeed. U1 and U2 are refused, so a configured link stays in U0.
 * dwc3_max_speed: the highest speed offered, as DCFG counts (0 high speed, 4, 5). dwc3_limit_speed lowers it from the next dwc3_reinit on,
 * dwc3_unlimit_speed takes that back, also from the next dwc3_reinit on.
 * dwc3_super_speed: 0, or the speed of the present connection (4, 5). dwc3_super_link_up: at SuperSpeed and in U0. */
unsigned int dwc3_max_speed(const struct dwc3 *dev);
void dwc3_limit_speed(struct dwc3 *dev, unsigned int speed);
void dwc3_unlimit_speed(struct dwc3 *dev);
unsigned int dwc3_super_speed(const struct dwc3 *dev);
int dwc3_super_link_up(struct dwc3 *dev);
/* Transfers completed since the present connection began: the vendor function's when there is one, otherwise the console's. */
uint32_t dwc3_data_transfers(const struct dwc3 *dev);

/* Optional vendor bulk function (the UXBK block bridge).
 *
 * dwc3_init_ex(..., DWC3_FEATURE_VENDOR_BULK) adds interface 2 (class 0xff, subclass 0x55, protocol 0x42) with
 * bulk EP 0x03 OUT and EP 0x83 IN, wraps the CDC-ACM pair in an IAD and reports the device as a composite
 * (0xef/0x02/0x01). Without the feature, or when the controller lacks the endpoints (GHWPARAMS3) or the FIFO for
 * EP3 IN (GTXFIFOSIZ(3)), every descriptor and every register write is exactly the CDC-ACM-only device.
 *
 * The vendor endpoints transfer from caller-owned buffers (cpu/dma pairs outside the core's 32 KiB arena). One
 * transfer per direction may be armed. Completion is only recorded by dwc3_poll; the caller observes it through
 * dwc3_vendor_status. A bus reset, disconnect, SET_CONFIGURATION or dwc3_recover ends both transfers and advances
 * the vendor generation, so a caller can tell an aborted exchange from a slow one. */
#define DWC3_FEATURE_VENDOR_BULK 1u
#define DWC3_FEATURE_SUPERSPEED 2u
#define DWC3_FEATURE_SUPERSPEED_PLUS 4u
#define DWC3_VENDOR_MAX_BYTES 0x00fff000u
enum dwc3_vendor_refusal {
    DWC3_VENDOR_OFF = 0,          /* not requested */
    DWC3_VENDOR_ON = 1,           /* active in the descriptors */
    DWC3_VENDOR_NO_ENDPOINTS = 2, /* GHWPARAMS3: fewer than 8 endpoints or 4 IN endpoints */
    DWC3_VENDOR_NO_FIFO = 3       /* GTXFIFOSIZ(3) depth 0 */
};
struct dwc3_vendor_status {
    uint32_t state, configured, generation, fifo;
    uint32_t in_active, out_active, in_done, out_done;
    uint32_t in_actual, out_actual;
    int32_t in_result, out_result;
};
int dwc3_init_ex(void *context, size_t context_bytes,
                 const struct dwc3_platform *platform,
                 const struct dwc3_identity *identity,
                 void *dma_cpu, uint64_t dma_device, size_t dma_bytes, unsigned int features);
/* direction_in 1: EP 0x83 (device to host), bytes must not be a multiple of the packet size (no ZLP is sent).
 * direction_in 0: EP 0x03 (host to device), bytes must be a nonzero multiple of the packet size; a short packet
 * ends the transfer early. Returns 0, -1 bad argument/state, -4 controller command failure. */
int dwc3_vendor_submit(struct dwc3 *dev, unsigned int direction_in, void *cpu, uint64_t dma, uint32_t bytes);
/* Ends an armed vendor transfer (ENDTRANSFER, ForceRM). Its buffer may be reused once this returns 0. */
int dwc3_vendor_cancel(struct dwc3 *dev, unsigned int direction_in);
void dwc3_vendor_status(const struct dwc3 *dev, struct dwc3_vendor_status *status);

/* Optional mouse and keyboard (HID, interface 3, interrupt EP 0x84), for a host whose screen this device shows.
 *
 * Only next to the vendor function, at high or full speed, and with a fifth IN endpoint and its TX FIFO. dwc3_hid_offer takes effect with the
 * next connection (CONNECTDONE), before the host reads any descriptor; without it nothing on the bus differs. There is no output or feature
 * report. The reports, little endian, each with its number first:
 *   1, 8 bytes: buttons, x and y (absolute, 0..32767), wheel, sideways wheel (signed, relative)
 *   2, 9 bytes: modifiers, 0, six key usages
 * One mouse only: macOS makes one of all mice of an interface, and the buttons of a second one, never pressed, clear the first one's (v642). */
#define DWC3_HID_MAX_BYTES 16u
void dwc3_hid_offer(struct dwc3 *dev, int on);
/* 0: no host has taken it; 1: a report is on its way; 2: ready for one. */
int dwc3_hid_state(const struct dwc3 *dev);
/* Copies the report. Returns 0, -1 not ready or a bad length, -4 controller command failure. */
int dwc3_hid_send(struct dwc3 *dev, const void *report, size_t bytes);

/* Optional microphone (USB Audio 1.0, interfaces 4 and 5, isochronous EP 0x85): 48 kHz, 16 bit, one channel. It comes and goes with the mouse and
 * keyboard, on a controller with a sixth IN endpoint and its TX FIFO. take is called from dwc3_poll while a host records, for DWC3_MIC_PIECE
 * samples (4 ms) each time; without it the host hears silence. The caller has to poll every 12 ms at least.
 * dwc3_mic_state: -1 the controller has no room for it, 0 not part of the connection, 1 there, 2 a host records; counts: pieces sent, starts of the
 * stream, milliseconds that the controller missed. */
#define DWC3_MIC_PIECE 192u
void dwc3_mic_source(struct dwc3 *dev, void (*take)(void *cookie, int16_t *samples), void *cookie);
int dwc3_mic_state(const struct dwc3 *dev, uint32_t counts[3]);

/* A Switch 2 controller (Pad2.h) in place of the whole composite device, for a console; full speed only. dwc3_pad chooses the kind (0: the device
 * this was before) between dwc3_soft_disconnect and dwc3_reinit(dev, full_speed), and fails when the controller cannot. While it is on, dwc3_ready
 * and the vendor function say no, and what is queued for the console port waits.
 * dwc3_pad_state: 0 off, 1 not configured by the host, 2 configured, 3 the host has asked for reports; counts: questions answered, questions
 * nobody knows, reports sent. dwc3_pad_question: the first 24 bytes of the last question (0x15 is the pairing: addresses and keys). dwc3_pad_input takes one state of the buttons, sticks and mouse, and returns the kind that it was made for. */
#define DWC3_PAD_INPUT_BYTES 19u
int dwc3_pad(struct dwc3 *dev, unsigned kind);
int dwc3_pad_state(const struct dwc3 *dev, uint32_t counts[3]);
const uint8_t *dwc3_pad_question(const struct dwc3 *dev);
/* The Pro Controller has a socket for a headset, on a controller whose third IN FIFO is large enough. state: 0 empty; bits: 1 something is in it, 2 with a
 * microphone, 4 for the ears. What the console records comes from dwc3_mic_source and shows in dwc3_mic_state.
 * dwc3_ear_sink: gets what the console plays there, 48 kHz, two channels, up to 48 frames at a time, from within the poll, and the console's volume
 * (65536: as it is). dwc3_ear_state: 1 while the console has that stream open; counts: packets (8000 a second at high speed), starts, packets without sound, frames; volume in 1/256 dB,
 * -32768 when muted. */
void dwc3_ear_sink(struct dwc3 *dev, void (*give)(void *cookie, const int16_t *samples, uint32_t frames, uint32_t gain), void *cookie);
int dwc3_ear_state(const struct dwc3 *dev, uint32_t counts[4], int *volume);
void dwc3_pad_headset(struct dwc3 *dev, unsigned state);
int dwc3_pad_input(struct dwc3 *dev, const uint8_t report[DWC3_PAD_INPUT_BYTES]);

/* Descriptor view for host conformance tests and the firmware USB backend.
 * type uses USB descriptor IDs; full_speed 0 is high speed, 1 full speed (bulk wMaxPacketSize 64), 2 SuperSpeed (1024). */
const void *dwc3_descriptor(const struct dwc3 *dev, unsigned int type, unsigned int index,
                               int full_speed, size_t *length);
#endif
