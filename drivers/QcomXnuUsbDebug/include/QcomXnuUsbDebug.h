/* SPDX-License-Identifier: MIT */
#ifndef QCOM_XNU_USB_DEBUG_H
#define QCOM_XNU_USB_DEBUG_H
#include <stddef.h>
#include <stdint.h>
#include "QcomUsbScreenshot.h"

enum qcom_usb_debug_phase {
    QCOM_USB_DEBUG_NOT_INITIALIZED,
    QCOM_USB_DEBUG_DISABLED,
    QCOM_USB_DEBUG_PREPARING,
    QCOM_USB_DEBUG_ACTIVE,
    QCOM_USB_DEBUG_STOPPED,
    QCOM_USB_DEBUG_REFUSED,
    QCOM_USB_DEBUG_IO_FAILED
};

enum qcom_usb_debug_error {
    QCOM_USB_DEBUG_OK,
    QCOM_USB_DEBUG_CONTEXT_TOO_SMALL,
    QCOM_USB_DEBUG_BAD_COUNTER,
    QCOM_USB_DEBUG_CACHE_GRANULE_UNSUPPORTED,
    QCOM_USB_DEBUG_DMA_NOT_CONTIGUOUS,
    QCOM_USB_DEBUG_MAP_FAILED,
    QCOM_USB_DEBUG_INHERITED_STATE_REFUSED,
    QCOM_USB_DEBUG_UNSTABLE_POWER_STATE,
    QCOM_USB_DEBUG_CORE_NOT_DEVICE,
    QCOM_USB_DEBUG_HALT_TIMEOUT,
    QCOM_USB_DEBUG_DMA_REFUSED,
    QCOM_USB_DEBUG_CORE_INIT_FAILED,
    QCOM_USB_DEBUG_CORE_START_FAILED,
    QCOM_USB_DEBUG_CORE_POLL_FAILED,
    QCOM_USB_DEBUG_DEADLINE_EXPIRED,
    QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED,
    QCOM_USB_DEBUG_RESTORE_FAILED,
    QCOM_USB_DEBUG_VBUS_FAILED,
    QCOM_USB_DEBUG_DMA_WIDTH_UNSUPPORTED,
    QCOM_USB_DEBUG_TABLES_NOT_CONTIGUOUS,
    QCOM_USB_DEBUG_DOMAIN_STATE_INVALID,
    QCOM_USB_DEBUG_ACQUIRE_REFUSED,
    QCOM_USB_DEBUG_PHY_LEASE_FAILED
};

/* Opt-in preparing-panic delay is 100 + 2*checkpoint seconds. */
enum qcom_usb_debug_diag_checkpoint {
    QCOM_USB_DEBUG_DIAG_NONE,
    QCOM_USB_DEBUG_DIAG_BEFORE_ACQUIRE,
    QCOM_USB_DEBUG_DIAG_AFTER_ACQUIRE,
    QCOM_USB_DEBUG_DIAG_COUNTER_CACHE,
    QCOM_USB_DEBUG_DIAG_DATA_VTOP,
    QCOM_USB_DEBUG_DIAG_TABLE_VTOP,
    QCOM_USB_DEBUG_DIAG_MAP_GCC,
    QCOM_USB_DEBUG_DIAG_MAP_USB,
    QCOM_USB_DEBUG_DIAG_MAP_SMMU,
    QCOM_USB_DEBUG_DIAG_INSPECT,
    QCOM_USB_DEBUG_DIAG_GATES_WIDTH,
    QCOM_USB_DEBUG_DIAG_HALT,
    QCOM_USB_DEBUG_DIAG_DOMAIN,
    QCOM_USB_DEBUG_DIAG_VERIFY_DOMAIN,
    QCOM_USB_DEBUG_DIAG_VBUS,
    QCOM_USB_DEBUG_DIAG_CORE_INIT,
    QCOM_USB_DEBUG_DIAG_CORE_START,
    QCOM_USB_DEBUG_DIAG_CORE_STARTED,
    QCOM_USB_DEBUG_DIAG_FIRST_POLL,
    QCOM_USB_DEBUG_DIAG_ENUM_DONE
};

enum qcom_usb_debug_dma_mode {
    QCOM_USB_DEBUG_DMA_NONE = 0,
    QCOM_USB_DEBUG_DMA_PRIVATE_TRANSLATED = 16
};

typedef struct qcom_usb_debug_status {
    uint32_t phase, error;
    int32_t core_result;
    uint32_t qcom_result, restore_result, dma_mode, dma_lease_active;
    uint32_t vbus_owned, vbus_saved;
    uint32_t phy_owned, phy_saved, phy_applied, phy_restoring, stop_failed;
    uint32_t dma_address_width, hwparams0;
    uint32_t last_trace, trace_a, trace_b, traces;
    uint32_t poll_calls, last_poll_events, io_failed;
    uint64_t dma_pa, counter_frequency, cache_line, dropped;
    uint32_t domain_result, domain_stage, domain_bank, domain_slot, domain_asid;
    uint64_t tables_pa, dma_iova, domain_last_address, domain_last_expected, domain_last_readback;
    uint32_t diag_enabled, diag_checkpoint;
    uint64_t buffer_capacity, buffer_pending, buffer_high_water, buffer_accepted;
    uint64_t buffer_overflow, buffer_contended, buffer_replayed, transport_pending;
    uint64_t rx_overflow, control_replies;
    uint32_t rx_pending, rx_generation;
    uint32_t control_enabled, control_hook_owned, control_reboot_state, control_rejected;
    /* UXBK vendor function: dwc3_vendor_refusal (0 off, 1 on, 2 no endpoints, 3 no FIFO), GTXFIFOSIZ(3) depth,
     * runtime window pages mapped behind the arena and its IOVA. */
    uint32_t block_state, block_fifo, block_pages, block_map_result;
    uint64_t block_iova;
} qcom_usb_debug_status;

#ifdef __cplusplus
extern "C" {
#endif

/* Call once on the boot CPU, after arm_vm_init and ExitBootServices, at or
 * before PE_init_kprintf. Requires exclusive USB ownership and no competing
 * firmware callbacks. Returns 1 only when the fresh native core is running.
 * Explicit qcom-usb-debug=1 is mandatory. No hook is installed here. */
int qcom_usb_debug_init(void);
/* Candidate PE_kputc sink. All CPUs can enqueue before/during initialization.
 * IRQ-safe nonspinning CPU-only backlog preserves the oldest bytes; overflow
 * and producer contention are counted. Hardware service stays on the boot CPU.
 * A write accepts at most 16KiB; excess is counted and the prefix is returned.
 * No console, printf, allocation, scheduler or EFI functions are called. */
void qcom_usb_debug_putc(char c);
size_t qcom_usb_debug_write(const void *bytes, size_t count);
/* Backlog only, with no controller poll or delay, for callers that hold a kernel lock.
 * Use qcom_usb_debug_write everywhere else: it also services the controller. */
size_t qcom_usb_debug_enqueue(const void *bytes, size_t count);
/* At most one USB event and a bounded pump; schedule externally if needed. */
void qcom_usb_debug_poll(void);
/* The board may define this: sound that a console plays on the emulated controller's headset (usb/Dwc3.h), 48 kHz, two channels; gain 65536 is as it
 * is. Called from within the poll with interrupts off: copy and return. */
void qcom_usb_debug_board_sound(const int16_t *samples, uint32_t frames, uint32_t gain);
/* Worker-only opt-in. A qualified SoC profile may install the final PSCI
 * restart callback once, only when PE_halt_restart is NULL. No command runs. */
/* The POINTER command: synthetic pointer input from the host, for tests. Bits 63..48 dx, 47..32 dy (signed), 31..24 buttons,
 * 23..16 wheel, 15..8 pan (signed), 7..0 how many reports to send. Called on the control worker: it must only queue the value.
 * Returns 1 when queued, 0 when still busy with the last one, -1 without a pointer. One handler, registered once. */
typedef int (*qcom_usb_pointer_handler)(uint64_t argument);
/* The data port's fast lanes were lent out and are back: a link at high speed is reconnected once, at SuperSpeed. */
void qcom_usb_debug_lanes_back(void);
int qcom_usb_debug_register_pointer(qcom_usb_pointer_handler handler);
/* A mouse and keyboard for the host (dwc3_hid_offer in usb/Dwc3.h has the reports). offer: part of the device from the next connection on, or
 * no more; any thread. ready: a host has configured it. send: 1 queued, 0 the queue is full, -1 no host or a bad length; the caller serializes
 * its calls. The queue goes out from the poll, a report each time, and is emptied when the host goes. */
void qcom_usb_debug_hid_offer(int on);
int qcom_usb_debug_hid_ready(void);
int qcom_usb_debug_hid_send(const void *report, size_t bytes);
/* A microphone for the host (dwc3_mic_source in usb/Dwc3.h), next to the mouse and keyboard and without an offer of its own. state: -1 the controller
 * has no room, 0 none, 1 there, 2 a host records. send: 48 kHz, one channel, up to 2048 samples; the caller serializes its calls. The host hears
 * silence while nothing is sent. */
int qcom_usb_debug_mic_state(void);
void qcom_usb_debug_mic_send(const int16_t *samples, size_t count);
/* The port as a Switch 2 controller instead of this whole device (dwc3_pad in usb/Dwc3.h), for a console that this board feeds and that has no use
 * for a debug console. offer: 1 the right Joy-Con 2, 2 the Pro Controller 2, 0 the debug device again; both ways with a reconnect, at the next
 * poll. The cable watch rests meanwhile, so the caller has to take the offer back when the cable goes. state: 0 off, 1 waiting for the console,
 * 2 enumerated, 3 asked for reports. send takes DWC3_PAD_INPUT_BYTES: 1 queued, 0 full, -1 off. */
void qcom_usb_debug_pad_offer(unsigned int kind);
int qcom_usb_debug_pad_state(void);
int qcom_usb_debug_pad_send(const void *report, size_t bytes);
/* The FRAME command: pictures of the display over the block bridge. Bits 63..32 the first frame's id, 15..8 how many frames (one after the
 * other), 7..0 the reduction (1: every pixel, 2: every second one, ... 8). Same rules and results as the pointer handler. */
typedef int (*qcom_usb_frame_handler)(uint64_t argument);
int qcom_usb_debug_register_frame(qcom_usb_frame_handler handler);
int qcom_usb_debug_control_start(void);
/* One-shot handoff from the USB worker to a dedicated normal reboot thread. */
int qcom_usb_debug_control_take_reboot(void);
/* Consume the final restart request only after the ACK and TX backlog drained. */
int qcom_usb_debug_control_arm_reboot(void);
/* Write the IMEM bootloader reason cell and issue PSCI SYSTEM_RESET, with no filesystem
 * unmount. Use this instead of reboot_kernel on a board whose orderly shutdown panics. */
void qcom_usb_debug_control_reset_now(void);
void qcom_usb_debug_control_reboot_failed(int result);
/* Bounded normal-thread drain wait used before reboot_kernel(0, NULL). */
int qcom_usb_debug_wait_drained(unsigned int timeout_ms);
/* Early PREPARING diagnosis only; inactive/ACTIVE calls return promptly. */
void qcom_usb_debug_panic_prepare(void);
/* Tries to drain messages and an end marker for at most two seconds using
 * CNTVCT. Explicit reset diagnostics can reboot afterwards; normal mode
 * neither reboots nor stops XNU. Recursive calls return immediately. */
void qcom_usb_debug_panic_drain(void);
/* On success the core is halted and any exact-stream lease restored. Static
 * DMA arena remains resident even after failure; no allocation is freed. */
int qcom_usb_debug_stop(void);
void qcom_usb_debug_get_status(struct qcom_usb_debug_status *status);

/* UXBK block bridge transport, compiled with QUD_USB_BLOCK=1 and enabled by qcom-usb-block=1 at init (the vendor
 * interface must exist before the host enumerates). The protocol lives in UxbkProtocol.h; these calls only move
 * bytes. Callers: one normal thread bound to the boot CPU. Every call takes the module's guard for a bounded time
 * and never sleeps; the caller sleeps between qcom_usb_block_progress calls.
 * Returns 0 on success, QCOM_USB_BLOCK_E* otherwise. */
#define QCOM_USB_BLOCK_EINVAL (-1)  /* bad argument or call order */
#define QCOM_USB_BLOCK_EDOWN (-2)   /* controller not active, vendor interface absent or not configured */
#define QCOM_USB_BLOCK_EBUSY (-3)   /* guard held by another context (wrong CPU or nested): retry later */
#define QCOM_USB_BLOCK_EIO (-4)     /* controller command or SMMU mapping failure */
/* First IOVA page of the runtime window, after the 8 arena pages and a 32 KiB unmapped guard gap. */
#define QCOM_USB_BLOCK_FIRST_PAGE 16u
#define QCOM_USB_BLOCK_MAX_PAGES (512u - QCOM_USB_BLOCK_FIRST_PAGE)
struct qcom_usb_block_progress {
    uint32_t phase, vendor_state, configured, generation, attached;
    uint32_t in_active, out_active, in_done, out_done, in_actual, out_actual;
    int32_t in_result, out_result;
};
/* 1 when the vendor interface is part of the running device's descriptors. */
int qcom_usb_block_supported(void);
/* Map count wired 4 KiB pages (cpu: page-aligned, virtually contiguous; pages[i]: physical address of cpu+4096*i)
 * at IOVA QUSB_DOMAIN_IOVA + 4096 * QCOM_USB_BLOCK_FIRST_PAGE through the private SMMU domain. Once per boot. The
 * buffer must stay allocated and wired for the rest of the boot: the mapping is never removed. */
int qcom_usb_block_attach(void *cpu, const uint64_t *pages, uint32_t count, uint64_t *iova);
/* Arm the OUT (response) transfer, then the IN (request) transfer, both inside the attached buffer.
 * response_bytes must be a multiple of 512; request_bytes must not be (0: re-arm only the response). */
int qcom_usb_block_post(uint32_t request_offset, uint32_t request_bytes,
                        uint32_t response_offset, uint32_t response_bytes);
/* Service the controller (bounded event budget) and report both transfers and the vendor generation. */
int qcom_usb_block_progress(struct qcom_usb_block_progress *progress);
/* End whatever is armed (ENDTRANSFER); the buffer is the caller's again when this returns 0. */
int qcom_usb_block_cancel(void);
#ifdef __cplusplus
}
#endif
#endif
