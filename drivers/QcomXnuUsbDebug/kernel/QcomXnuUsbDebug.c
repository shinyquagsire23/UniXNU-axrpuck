/* SPDX-License-Identifier: MIT
 * Native XNU backend for the freestanding DWC3 core. No EFI state,
 * Android, pstore, partition, filesystem, allocation or scheduler dependency.
 */
#include "QcomXnuUsbDebug.h"
#include "QcomUsbBuffer.h"
#include "QcomUsbControl.h"
#include "QcomUsbScreenshot.h"
#include "../usb/Dwc3.h"
#include "../usb/MicRing.h"
#include "../soc/QcomUsbQualify.h"
#include "../soc/QcomUsbDmaDomain.h"
#include <machine/machine_routines.h>
#include <kern/cpu_number.h>
#include <pexpert/pexpert.h>

/* Build switch for the UXBK block bridge's vendor interface (scripts/build.py --usb-block). Off, nothing below
 * changes the CDC-only device; on, the boot-arg qcom-usb-block=1 still has to ask for it. */
#ifndef QUD_USB_BLOCK
#define QUD_USB_BLOCK 0
#endif
#define NATIVE_CONTEXT_BYTES DWC3_CONTEXT_BYTES
#define GCC_BYTES QUD_GCC_BYTES
#define USB_BYTES QUD_DWC3_BYTES
#define PAGE_BYTES 4096u
#define USB_GCTL 0xc110u
#define USB_DCTL 0xc704u
#define USB_DSTS 0xc70cu
#define USB_GHWPARAMS0 0xc140u
#define USB_GUSB2PHYCFG 0xc200u
#define USB_GHWPARAMS0 0xc140u
#define USB_GTXFIFOSIZ0 0xc300u
#define USB_PHY_KEEP_AWAKE_MASK ((1u << 6) | (1u << 8))
#define USB_RUN_STOP (1u << 31)
#define USB_HALTED (1u << 22)
#define USB_HS_PHY_CTRL QUD_QSCRATCH_HS_PHY_CTRL_OFFSET
#define USB_SW_VBUS_MASK QUD_QSCRATCH_VBUS_MASK
#define COUNTER_MAX_FREQUENCY UINT64_C(1000000000)
#define CONTROL_PE_RESTART_CPU 1u
/* Optional board hooks (boot_progress_persist, boot_reset_bootloader) are weak imports. An arm64e kernel cannot link
 * an undefined weak import (its authenticated pointer stub needs the symbol), so on arm64e the hooks are compiled
 * out and the refusal details are only in qcom_usb_debug_get_status(). */
#if __has_feature(ptrauth_calls)
#define QUD_WEAK_BOARD_HOOKS 0
#else
#define QUD_WEAK_BOARD_HOOKS 1
#endif
/* The boot CPU's logical number. Darwin 25 (xnu-12377) renamed kern/cpu_number.h's master_cpu to boot_cpu_id;
 * scripts/build.py --xnu-profile darwin26 selects the new name. */
#if QUD_XNU_BOOT_CPU_ID
#define QUD_BOOT_CPU boot_cpu_id
#else
#define QUD_BOOT_CPU master_cpu
#endif

/* The platform callback ABI is unchanged from Darwin22 IOPlatformExpert.h.
 * Only the control opt-in may atomically install into this NULL global. */
extern int (*PE_halt_restart)(unsigned int);

#ifdef QUD_SMALL_CODE
#pragma clang attribute push(__attribute__((minsize)), apply_to = function)
#endif

static uint8_t usb_dma[DWC3_DMA_BYTES] __attribute__((aligned(DWC3_DMA_ALIGNMENT)));
static uint8_t usb_tables[QUSB_DOMAIN_PT_BYTES] __attribute__((aligned(PAGE_BYTES)));
static uint8_t usb_context[NATIVE_CONTEXT_BYTES] __attribute__((aligned(DWC3_CONTEXT_ALIGNMENT)));
static volatile unsigned int usb_busy;
static volatile unsigned int usb_diag_enabled, usb_diag_checkpoint, usb_diag_resetting, usb_diag_target;
static volatile unsigned int usb_diag_mode, usb_diag_polling;
/* Runtime block window (qcom_usb_block_attach): CPU view of the pages mapped behind the arena. Set once. */
static uint8_t *block_cpu;
static size_t block_bytes;
static uint8_t usb_log_bytes[SOC_USB_LOG_BUFFER_BYTES];
static struct soc_usb_buffer usb_log_buffer = {
    .data = usb_log_bytes, .capacity = sizeof(usb_log_bytes)
};
static uint64_t usb_log_replayed, usb_log_loss_reported;
static struct {
    struct qcom_usb_debug_status status;
    vm_offset_t gcc_va, usb_va, smmu_va;
    struct dwc3 *core;
    QUSB_DOMAIN_LEASE lease;
    QUSB_DOMAIN_PLATFORM domain_platform;
    uint64_t deadline;
    unsigned int deadline_active, deadline_expired, core_initialized;
} native;
static struct {
    struct sxnu_control_parser parser;
    struct sxnu_control_state state;
    uint64_t seed;
} usb_control_context;
static volatile unsigned int control_started, control_enabled;
static volatile unsigned int control_hook_owned, control_reboot_requested;
static volatile unsigned int control_reboot_taken, control_reboot_armed;
static volatile uint32_t control_rejected, control_reply_count, control_failures;
static volatile uint32_t control_reboot_seq, control_reboot_generation;
static volatile uint64_t control_reboot_session;

static void platform_smc_reset(void) __attribute__((noreturn));
static int qcom_usb_control_halt_restart(unsigned int type);

static void bytes_zero(void *pointer, size_t bytes)
{
    volatile uint8_t *p = pointer;
    while (bytes--) *p++ = 0;
}
static void bytes_copy(void *to, const void *from, size_t bytes)
{
    volatile uint8_t *d = to;
    const volatile uint8_t *s = from;
    while (bytes--) *d++ = *s++;
}
static uint64_t counter(void)
{
    uint64_t value;
    /* Match XNU nonspeculative_timebase and the hardware-qualified UEFI
     * TimerLib: intervals use CNTVCT with CNTFRQ, not the physical counter. */
    __asm__ volatile("isb\nmrs %0, cntvct_el0" : "=r"(value) :: "memory");
    return value;
}
static void diag_reset(unsigned int seconds);
static void platform_smc_reset(void)
{
    /* Existing hardware-qualified final reset sequence. The diagnostic path
     * and the opted-in control callback share this exact clobber contract. */
#if QUD_PSCI_SMC_RESET
    __asm__ volatile("movz w0, #9\nmovk w0, #0x8400, lsl #16\n"
                     "mov x1, xzr\nmov x2, xzr\nmov x3, xzr\ndsb sy\nsmc #0"
                     ::: "x0", "x1", "x2", "x3", "x4", "x5", "x6", "x7",
                         "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15",
                         "x16", "x17", "memory");
#endif
    for (;;) __asm__ volatile("wfe" ::: "memory");
}
/* Reset straight to the bootloader, skipping the orderly shutdown path.
 *
 * reboot_kernel(0, NULL) unmounts every filesystem first, and measured 2026-10-27 that
 * path panics on this board: vfs_unmountall -> dounmount -> apfs_unmount -> vflush ->
 * vnode_rele_ext reports "usecount -ve : 4294967295" at vfs_subr.c:2692, because the
 * SystemOS union mount drops one more reference on the root vnode than it took. The
 * panic lands before the reset, so the IMEM reason cell is never written and the phone
 * cannot come back to fastboot.
 *
 * This path writes the reason cell and issues PSCI SYSTEM_RESET with no filesystem work
 * at all. A reset discards nothing that the volumes hold, which is what a reset is. */
void qcom_usb_debug_control_reset_now(void)
{
    /* Hand the reset to the board's own implementation instead of writing IMEM here.
     *
     * BootReset.c maps the devicetree IMEM window with ml_io_map_unmappable(..., 7)
     * because ml_io_map hands out permanent io_submap mappings that ml_io_unmap cannot
     * free, and it reads the cell back and compares against the values the bootloader is
     * known to accept. Measured 2026-10-27: this module's own 4-byte ml_io_map write
     * restarted the kernel instead of returning to fastboot, twice.
     *
     * boot_reset_bootloader writes the cell, verifies it, then issues PSCI SYSTEM_RESET,
     * and returns only when something refused; text says what. */
#if QUD_WEAK_BOARD_HOOKS
    extern int boot_reset_bootloader(char *, unsigned) __attribute__((weak_import));
    if (&boot_reset_bootloader) {
        char text[160];
        int rc = boot_reset_bootloader(text, sizeof(text));
        /* Only reached when it refused, since success resets the SoC. */
        {
            char line[192];
            char *q = line;
            const char *pre = "QCOM USB REBOOT refused: rc=";
            while (*pre) *q++ = *pre++;
            if (rc < 0 || rc > 99) rc = 99;
            *q++ = (char)('0' + (rc / 10) % 10);
            *q++ = (char)('0' + rc % 10);
            *q++ = ' ';
            for (const char *s = text; *s && q < line + sizeof(line) - 2; ++s) *q++ = *s;
            *q++ = '\n';
            (void)qcom_usb_debug_enqueue(line, (size_t)(q - line));
        }
        (void)qcom_usb_debug_wait_drained(200);
    }
#endif
    platform_smc_reset();
}
static int qcom_usb_control_halt_restart(unsigned int type)
{
    if (type == CONTROL_PE_RESTART_CPU &&
        __atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&control_reboot_armed, __ATOMIC_ACQUIRE))
        platform_smc_reset();
    return -1;
}
static void diag_checkpoint(unsigned int checkpoint)
{
    if (!usb_diag_enabled) return;
    usb_diag_checkpoint = checkpoint;
    native.status.diag_checkpoint = checkpoint;
    __asm__ volatile("dsb ishst" ::: "memory");
    if (usb_diag_target == checkpoint) diag_reset(0);
}
static void diag_reset(unsigned int seconds)
{
    uint64_t frequency, start, ticks;
    if (!usb_diag_enabled) return;
    /* Standalone early-panic path: no CPU-data, USB guard, EFI or deadline
     * dependency. A second panic while timing goes directly to reset. */
    __asm__ volatile("msr daifset, #15" ::: "memory");
    if (__atomic_exchange_n(&usb_diag_resetting, 1u, __ATOMIC_RELAXED)) seconds = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    /* Probe204 uses the separately device-verified 19.2MHz reference so
     * an incorrect advertised CNTFRQ cannot corrupt its own classification. */
    if (usb_diag_mode == 204u) frequency = UINT64_C(19200000);
    if (frequency >= 1000u && frequency <= COUNTER_MAX_FREQUENCY && seconds <= 256u) {
        start = counter(); ticks = frequency * seconds;
        while (counter() - start < ticks) __asm__ volatile("yield" ::: "memory");
    }
    platform_smc_reset();
}
static void barrier(void *cookie)
{
    (void)cookie;
    __asm__ volatile("dsb sy" ::: "memory");
}
static int deadline_expired(void)
{
    if (native.deadline_active && counter() >= native.deadline) {
        native.deadline_expired = 1;
        return 1;
    }
    return 0;
}
static int acquire(uint64_t *saved_daif)
{
    if (cpu_number() != QUD_BOOT_CPU) return 0;
    __asm__ volatile("mrs %0, daif\nmsr daifset, #3" : "=r"(*saved_daif) :: "memory");
    if (__atomic_exchange_n(&usb_busy, 1u, __ATOMIC_ACQUIRE)) {
        __asm__ volatile("msr daif, %0" :: "r"(*saved_daif) : "memory");
        return 0;
    }
    return 1;
}
/* For the panic drain only. The other CPUs are stopped for good, maybe inside one of the two guards, and the panic can be on any
 * CPU: acquire() would refuse and the panic text would be lost without a trace. Wait 20 ms for each guard, then take it over; a
 * reset follows, and the drain has its own deadline should the controller's state be half written. */
static void acquire_panic(uint64_t *saved_daif)
{
    const uint64_t start = counter(), ticks = native.status.counter_frequency / 50u;
    __asm__ volatile("mrs %0, daif\nmsr daifset, #3" : "=r"(*saved_daif) :: "memory");
    while (__atomic_exchange_n(&usb_busy, 1u, __ATOMIC_ACQUIRE) && counter() - start < ticks) __asm__ volatile("yield" ::: "memory");
    while (__atomic_load_n(&usb_log_buffer.busy, __ATOMIC_ACQUIRE) && counter() - start < 2u * ticks) __asm__ volatile("yield" ::: "memory");
    __atomic_store_n(&usb_log_buffer.busy, 0u, __ATOMIC_RELEASE);
}
static void release(uint64_t saved_daif)
{
    __atomic_store_n(&usb_busy, 0u, __ATOMIC_RELEASE);
    __asm__ volatile("msr daif, %0" :: "r"(saved_daif) : "memory");
}
static size_t backlog_write(const void *bytes, size_t count)
{
    uint64_t flags;
    size_t accepted;
    /* No CPU-data access: console hooks may run before PE_init_kprintf.
     * Local IRQ/FIQ masking prevents self-interruption inside the ring guard;
     * other CPUs and recursive producers never spin waiting for this CPU. */
    __asm__ volatile("mrs %0, daif\nmsr daifset, #3" : "=r"(flags) :: "memory");
    accepted = soc_usb_buffer_write(&usb_log_buffer, bytes, count);
    __asm__ volatile("msr daif, %0" :: "r"(flags) : "memory");
    return accepted;
}
static size_t backlog_sink(void *cookie, const void *bytes, size_t count)
{
    (void)cookie;
    return dwc3_queue(native.core, bytes, count);
}
static void backlog_drain_owned(void)
{
    size_t free_bytes = DWC3_TX_BYTES - dwc3_queued(native.core);
    /* usb_busy already owns DWC3 and masks local IRQ/FIQ. Only queue CPU
     * memory while the backlog guard is held; MMIO is serviced afterwards. */
    if (free_bytes)
        usb_log_replayed += soc_usb_buffer_drain(&usb_log_buffer, backlog_sink, 0, free_bytes);
}
static void buffer_status_owned(void)
{
    native.status.buffer_capacity = sizeof(usb_log_bytes);
    native.status.buffer_pending = soc_usb_buffer_pending(&usb_log_buffer);
    native.status.buffer_high_water = __atomic_load_n(&usb_log_buffer.high_water, __ATOMIC_RELAXED);
    native.status.buffer_accepted = __atomic_load_n(&usb_log_buffer.accepted, __ATOMIC_RELAXED);
    native.status.buffer_overflow = __atomic_load_n(&usb_log_buffer.overflow, __ATOMIC_RELAXED);
    native.status.buffer_contended = __atomic_load_n(&usb_log_buffer.contended, __ATOMIC_RELAXED);
    native.status.buffer_replayed = usb_log_replayed;
    native.status.transport_pending = native.core_initialized ? dwc3_queued(native.core) : 0;
    native.status.dropped = soc_usb_buffer_dropped(&usb_log_buffer) +
                           (native.core_initialized ? dwc3_dropped(native.core) : 0);
    native.status.rx_pending = native.core_initialized ? (uint32_t)dwc3_rx_pending(native.core) : 0;
    native.status.rx_overflow = native.core_initialized ? dwc3_rx_overflow(native.core) : 0;
    native.status.rx_generation = native.core_initialized ? dwc3_rx_generation(native.core) : 0;
    native.status.control_enabled = __atomic_load_n(&control_enabled, __ATOMIC_ACQUIRE);
    native.status.control_hook_owned = __atomic_load_n(&control_hook_owned, __ATOMIC_ACQUIRE);
    native.status.control_rejected = __atomic_load_n(&control_rejected, __ATOMIC_RELAXED);
    native.status.control_replies = __atomic_load_n(&control_reply_count, __ATOMIC_RELAXED);
    native.status.control_reboot_state = !__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ? 0u :
        (__atomic_load_n(&control_reboot_taken, __ATOMIC_ACQUIRE) ? 2u : 1u);
}
static char *append_text(char *to, const char *text)
{
    while (*text) *to++ = *text++;
    return to;
}
static char *append_decimal(char *to, uint64_t value)
{
    char digits[20];
    unsigned int n = 0;
    do { digits[n++] = (char)('0' + value % 10u); value /= 10u; } while (value);
    while (n) *to++ = digits[--n];
    return to;
}
/* Registers are read as words; decimal would make them unreadable against the manual. */
static __attribute__((unused)) char *append_hex(char *to, uint64_t value)
{
    static const char digits[16] = "0123456789abcdef";
    int shift;
    for (shift = 60; shift > 0 && !((value >> shift) & 0xfu); shift -= 4) { }
    for (; shift >= 0; shift -= 4) *to++ = digits[(value >> shift) & 0xfu];
    return to;
}
/* Small in-band accounting records use no printf/console recursion. */
static size_t loss_record(char *text, int final)
{
    char *p = append_text(text, final ? "\nQCOM USB DRAIN pending=0" : "\nQCOM USB LOSS");
    p = append_text(p, " overflow=");
    p = append_decimal(p, __atomic_load_n(&usb_log_buffer.overflow, __ATOMIC_RELAXED));
    p = append_text(p, " contention=");
    p = append_decimal(p, __atomic_load_n(&usb_log_buffer.contended, __ATOMIC_RELAXED));
    p = append_text(p, " transport=");
    p = append_decimal(p, dwc3_dropped(native.core));
    *p++ = '\n';
    return (size_t)(p - text);
}
static void loss_notice_owned(void)
{
    char text[160];
    size_t bytes;
    uint64_t dropped = soc_usb_buffer_dropped(&usb_log_buffer) + dwc3_dropped(native.core);
    if (dropped == usb_log_loss_reported || soc_usb_buffer_pending(&usb_log_buffer)) return;
    bytes = loss_record(text, 0);
    if (DWC3_TX_BYTES - dwc3_queued(native.core) >= bytes &&
        dwc3_queue(native.core, text, bytes) == bytes) usb_log_loss_reported = dropped;
}
/* Panel-visible state. The console cannot report its own failure: once dwc3 stops being
 * serviced the CDC device leaves the bus and every later line is lost, so the only channel
 * that survives is the frame buffer overlay. BootProgress reads these four. */
volatile uint32_t qcom_usb_diag_phase, qcom_usb_diag_failed, qcom_usb_diag_recoveries, qcom_usb_diag_dropped;
static uint32_t usb_recoveries;
static uint32_t usb_poll_errors;
static int usb_poll_last_error;
static uint64_t usb_recover_at;
/* Boot-arg qcom-usb-link-park=1: on the first link loss, take the pull-up away (RUN_STOP off) and never reconnect or
 * recover. A test of who holds the line after a re-attach: if the host still sees a device, it is not this controller. */
static unsigned int link_park, link_parked;
/* qcom-usb-link-test=N, for tests: N seconds after the link came up the attach sequence of a replugged cable runs, N seconds after that
 * the fallback to high speed. */
static unsigned int link_test, link_tests;
/* link_hold: the watchdog owns the pull-up (detached, waiting for the charger, or signalling), so a failed poll must not
 * put the device back on the bus. link_beacon (qcom-usb-link-beacon=1): after a failed re-attach, report what the
 * device saw by switching the pull-up in a slow pattern the host can time (see link_beacon_owned). */
static void link_line(const char *what, uint32_t value, uint64_t ms);
static unsigned int link_hold, link_beacon;
static void usb_diag_update(void)
{
    qcom_usb_diag_phase = (uint32_t)native.status.phase;
    qcom_usb_diag_recoveries = usb_recoveries;
    qcom_usb_diag_dropped = native.status.dropped;
    if (native.core_initialized && native.core) {
        struct dwc3_snapshot snap;
        dwc3_snapshot(native.core, &snap);
        qcom_usb_diag_failed = (uint32_t)snap.failed;
    } else qcom_usb_diag_failed = 0;
}
static void fail(unsigned int error, int core_result)
{
    native.status.error = error;
    native.status.core_result = core_result;
    native.status.phase = QCOM_USB_DEBUG_REFUSED;
    native.status.dma_lease_active = native.lease.active;
    /* Say which check refused, on the panel. The module otherwise gives up silently: no USB
     * device appears and nothing anywhere says why, because the console it would have reported
     * on is the one that failed. boot_progress_stage writes into the diagnostic page the board
     * already draws, so one photograph names the failing precondition. Weak, so a board without
     * that page still links and simply loses the line. */
    /* A persistent row, not boot_progress_stage: that ring keeps six lines, and this runs at
     * time=0s, so the exit log overwrites the line within seconds and a refused controller then
     * looks exactly like one that never ran. boot_progress_persist redraws every frame.
     * Built by hand: the module's import audit allows only a fixed set of XNU symbols and
     * snprintf is not one of them, so the in-band append helpers format the line. */
#if QUD_WEAK_BOARD_HOOKS
    extern void boot_progress_persist(const char *, uint32_t) __attribute__((weak_import));
    if (&boot_progress_persist) {
        char line[384];
        char *p = append_text(line, "QCOM USB REFUSED error=");
        p = append_decimal(p, error);
        p = append_text(p, " core=");
        p = append_decimal(p, (uint64_t)(unsigned int)core_result);
        /* The domain refusal at error 10 is one of twelve distinct results (QusbDomainOkay=0
         * through QusbDomainCleanFailed=12 in QcomUsbDmaDomain.h), and which one it is decides
         * the fix: StreamExists means firmware still owns the stream, NoSlot means the SMMU has
         * no free context, ReadFailed means the registers did not answer at all. */
        p = append_text(p, " domain=");
        p = append_decimal(p, (uint64_t)native.status.domain_result);
        /* For StreamExists, scan() records what firmware mapped SID 0 to: smr and s2cr.
         * s2cr bits 17:16 are the memory-access type (0 translation, 1 bypass, 2 fault), and
         * that decides the fix, so both words are printed. */
        p = append_text(p, " smr=");
        p = append_hex(p, native.status.domain_last_address);
        p = append_text(p, " s2cr=");
        p = append_hex(p, native.status.domain_last_readback & 0xffffffffu);
        /* The endpoint-command timeout that returns -4 from dwc3_init leaves no trace of why:
         * the controller answered the reset and passed every parameter check, then a DEPSTARTCFG
         * or DEPCFG never completed. Those commands share exactly one dependency, the event ring
         * the controller writes completions into, so the register set that decides it is the
         * event base and its count next to the device state. Read them here, while the MMIO is
         * still ours: restore_after_failure() runs right after this and gives the lease back. */
        if (native.core_initialized && native.core) {
            struct dwc3_snapshot snap;
            dwc3_snapshot(native.core, &snap);
            p = append_text(p, " gctl="); p = append_hex(p, snap.gctl);
            p = append_text(p, " dctl="); p = append_hex(p, snap.dctl);
            p = append_text(p, " dsts="); p = append_hex(p, snap.dsts);
            p = append_text(p, " evt="); p = append_decimal(p, snap.event_count);
            p = append_text(p, " eps="); p = append_decimal(p, snap.enabled_endpoints);
            p = append_text(p, " iova="); p = append_hex(p, native.status.dma_iova);
            /* ep_command() reports a non-zero completion status by calling trace() with
             * (ep << 16) | cmd and the raw DEPCMD result, and core_trace() stores both. That is
             * the pair that says which endpoint command the controller refused and why, so it
             * belongs on this line rather than needing a new capture path. */
            p = append_text(p, " cmd="); p = append_hex(p, native.status.trace_a);
            p = append_text(p, " st="); p = append_hex(p, native.status.trace_b);
            p = append_text(p, " tr="); p = append_decimal(p, native.status.traces);
        }
        p = append_text(p, " sctlr=");
        p = append_hex(p, native.status.domain_last_readback >> 32);
        p = append_text(p, " ttbr0=");
        p = append_hex(p, native.status.domain_last_expected);
        *p = 0;
        /* 0xffff6600: the amber refusal colour the panel already uses for failures. */
        boot_progress_persist(line, 0xffff6600u);
    }
#else
    (void)error; (void)core_result;
#endif
}
static int in_range(uint64_t address, uint64_t base, uint64_t bytes)
{
    return !(address & 3u) && address >= base && address - base <= bytes - 4;
}
static volatile uint32_t *mmio(uint64_t physical)
{
    vm_offset_t base = 0;
    uint64_t offset = 0;
    if (in_range(physical, QUSB_GCC_BASE, GCC_BYTES)) {
        base = native.gcc_va; offset = physical - QUSB_GCC_BASE;
    } else if (in_range(physical, QUSB_DWC3_BASE, USB_BYTES)) {
        base = native.usb_va; offset = physical - QUSB_DWC3_BASE;
    } else if (in_range(physical, QUSB_SMMU_BASE, QUSB_SMMU_BYTES)) {
        base = native.smmu_va; offset = physical - QUSB_SMMU_BASE;
    }
    if (!base) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    return (volatile uint32_t *)(uintptr_t)(base + offset);
}
static int physical_read(void *cookie, QUSB_U64 address, QUSB_U32 *value)
{
    volatile uint32_t *p;
    (void)cookie;
    if (!value || deadline_expired()) {
        native.status.io_failed = 1;
        return 0;
    }
    p = mmio(address);
    if (!p) return 0;
    barrier(0); *value = *p; barrier(0);
    return 1;
}
static int physical_write(void *cookie, QUSB_U64 address, QUSB_U32 value)
{
    volatile uint32_t *p;
    (void)cookie;
    if (deadline_expired()) { native.status.io_failed = 1; return 0; }
    /* Only USB registers or shared-policy-approved selected-domain registers
     * can be written. Private CB, local TLB and exact SID40 SMR/S2CR writes
     * must match the recorded phase/value. Global SMMU/GCC writes are denied. */
    if (!in_range(address, QUSB_DWC3_BASE, USB_BYTES) &&
        !in_range(address, QUSB_SMMU_BASE, QUSB_SMMU_BYTES)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    if (in_range(address, QUSB_SMMU_BASE, QUSB_SMMU_BYTES) &&
        !QcomUsbDomainWriteAllowed(&native.lease, address, value, 4)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    if (in_range(address, QUSB_SMMU_BASE, QUSB_SMMU_BYTES)) {
        QUSB_U32 cr0;
        if (!physical_read(0, QUSB_SMMU_BASE, &cr0) ||
            (cr0 & 0x409u) != (native.lease.original_cr0 & 0x409u)) {
            native.status.io_failed = 1;
            native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
            return 0;
        }
    }
    p = mmio(address);
    if (!p) return 0;
    barrier(0); *p = value; barrier(0);
    return 1;
}
static int physical_read64(void *cookie, QUSB_U64 address, QUSB_U64 *value)
{
    volatile QUSB_U64 *p;
    (void)cookie;
    if (!value || (address & 7u) || address < QUSB_SMMU_BASE ||
        address - QUSB_SMMU_BASE > QUSB_SMMU_BYTES - 8u || !native.smmu_va || deadline_expired()) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    p = (volatile QUSB_U64 *)(uintptr_t)(native.smmu_va + address - QUSB_SMMU_BASE);
    barrier(0); *value = *p; barrier(0);
    return 1;
}
static int physical_write64(void *cookie, QUSB_U64 address, QUSB_U64 value)
{
    volatile QUSB_U64 *p;
    QUSB_U32 cr0;
    (void)cookie;
    if ((address & 7u) || address < QUSB_SMMU_BASE ||
        address - QUSB_SMMU_BASE > QUSB_SMMU_BYTES - 8u || !native.smmu_va || deadline_expired() ||
        !QcomUsbDomainWriteAllowed(&native.lease, address, value, 8) ||
        !physical_read(0, QUSB_SMMU_BASE, &cr0) ||
        (cr0 & 0x409u) != (native.lease.original_cr0 & 0x409u)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    /* One aligned volatile 64-bit access: never split a high TTBR into two
     * 32-bit writes with an intermediate truncated translation-table base. */
    p = (volatile QUSB_U64 *)(uintptr_t)(native.smmu_va + address - QUSB_SMMU_BASE);
    barrier(0); *p = value; barrier(0);
    return 1;
}
static uint32_t core_read(void *cookie, uint32_t offset)
{
    QUSB_U32 value;
    if (offset >= USB_BYTES || (offset & 3u) ||
        !physical_read(cookie, QUSB_DWC3_BASE + offset, &value)) return UINT32_MAX;
    if (usb_diag_polling && usb_diag_mode == 201u && offset == 0xc40cu)
        diag_reset(value == 0u ? 0u : (value <= 4096u && !(value & 3u)) ? 4u : 8u);
    return value;
}
static void core_write(void *cookie, uint32_t offset, uint32_t value)
{
    if (offset >= USB_BYTES || (offset & 3u)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return;
    }
    (void)physical_write(cookie, QUSB_DWC3_BASE + offset, value);
}
static void delay_us(void *cookie, uint32_t usec)
{
    uint64_t start, ticks, iterations;
    (void)cookie;
    if (!usec || deadline_expired()) return;
    /* Core and qualification delays are 1us or 1ms; refuse unbounded input. */
    if (usec > 10000u || !native.status.counter_frequency) {
        native.status.io_failed = 1;
        return;
    }
    start = counter();
    ticks = (native.status.counter_frequency * usec + 999999u) / 1000000u;
    iterations = (uint64_t)usec * 1024u + 1024u;
    while (counter() - start < ticks && iterations--) {
        if (deadline_expired()) return;
        __asm__ volatile("yield" ::: "memory");
    }
    if (counter() - start < ticks) native.status.io_failed = 1;
}
static int cache_sync(void *cpu, size_t bytes, enum dwc3_sync_direction direction,
                       const void *arena, size_t arena_bytes)
{
    uintptr_t address = (uintptr_t)cpu, start, end;
    uintptr_t base = (uintptr_t)arena;
    size_t line = (size_t)native.status.cache_line;
    if (!bytes) return 1;
    if (!line || address < base || address - base >= arena_bytes ||
        bytes > arena_bytes - (address - base)) {
        native.status.io_failed = 1;
        native.status.error = QCOM_USB_DEBUG_CALLBACK_RANGE_FAILED;
        return 0;
    }
    start = address & ~(line - 1u);
    end = (address + bytes + line - 1u) & ~(line - 1u);
    for (; start < end; start += line) {
        if (direction == DWC3_TO_DEVICE)
            __asm__ volatile("dc cvac, %0" :: "r"(start) : "memory");
        else
            __asm__ volatile("dc ivac, %0" :: "r"(start) : "memory");
    }
    barrier(0);
    return 1;
}
static void dma_sync(void *cookie, void *cpu, size_t bytes,
                     enum dwc3_sync_direction direction)
{
    (void)cookie;
    if (usb_diag_polling && usb_diag_mode == 202u && direction == DWC3_FROM_DEVICE)
        diag_reset(0);
    if ((block_cpu && (uintptr_t)cpu >= (uintptr_t)block_cpu &&
         (uintptr_t)cpu - (uintptr_t)block_cpu < block_bytes ?
         cache_sync(cpu, bytes, direction, block_cpu, block_bytes) :
         cache_sync(cpu, bytes, direction, usb_dma, sizeof(usb_dma))) &&
        usb_diag_polling && usb_diag_mode == 203u && direction == DWC3_FROM_DEVICE)
        diag_reset(0);
}
static int clean_tables(void *cookie, void *cpu, QUSB_U32 bytes)
{
    (void)cookie;
    if (deadline_expired()) return 0;
    return cache_sync(cpu, bytes, DWC3_TO_DEVICE, usb_tables, sizeof(usb_tables));
}
static void core_trace(void *cookie, enum dwc3_trace event, uint32_t a, uint32_t b)
{
    (void)cookie;
    native.status.last_trace = (uint32_t)event;
    native.status.trace_a = a; native.status.trace_b = b;
    native.status.traces++;
}
static int halt_inherited(void)
{
    QUSB_U32 control, status;
    unsigned int i;
    if (!physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &control) ||
        !physical_write(0, QUSB_DWC3_BASE + USB_DCTL, control & ~USB_RUN_STOP)) return 0;
    for (i = 0; i < 10000u; i++) {
        if (!physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &control) ||
            !physical_read(0, QUSB_DWC3_BASE + USB_DSTS, &status)) return 0;
        if (!(control & USB_RUN_STOP) && (status & USB_HALTED)) return 1;
        delay_us(0, 1);
    }
    return 0;
}
static int restore_lease(void)
{
    QUSB_DOMAIN_RESULT result;
    if (!native.lease.active) return 1;
    if (!halt_inherited()) return 0;
    result = QcomUsbDomainRestore(&native.domain_platform, &native.lease);
    native.status.restore_result = (uint32_t)result;
    native.status.dma_lease_active = native.lease.active;
    native.status.domain_stage = native.lease.stage;
    native.status.domain_last_address = native.lease.last_address;
    native.status.domain_last_expected = native.lease.last_expected;
    native.status.domain_last_readback = native.lease.last_readback;
    return result == QusbDomainOkay;
}
static int acquire_vbus(void)
{
    QUSB_U32 saved, check;
    if (!halt_inherited() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &saved)) return 0;
    native.status.vbus_saved = saved;
    if ((saved & USB_SW_VBUS_MASK) == USB_SW_VBUS_MASK) return 1;
    /* The pinned dwc3-msm-core.c uses QSCRATCH software session-valid/VBUS.
     * Mark ownership before a write because even a failed readback can leave
     * a side effect. Only these two bits will be restored after a proven halt. */
    native.status.vbus_owned = 1;
    if (!physical_write(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, saved | USB_SW_VBUS_MASK) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &check)) return 0;
    return (check & USB_SW_VBUS_MASK) == USB_SW_VBUS_MASK;
}
static int restore_vbus(void)
{
    QUSB_U32 current, wanted, check;
    if (!native.status.vbus_owned) return 1;
    if (!halt_inherited() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &current)) return 0;
    /* Preserve all unrelated bits. If our failed set never took effect, the
     * original selected bits already prove no restoration write is needed. */
    if ((current & USB_SW_VBUS_MASK) == (native.status.vbus_saved & USB_SW_VBUS_MASK)) {
        native.status.vbus_owned = 0;
        return 1;
    }
    if ((current & USB_SW_VBUS_MASK) != USB_SW_VBUS_MASK) return 0;
    wanted = (current & ~USB_SW_VBUS_MASK) | (native.status.vbus_saved & USB_SW_VBUS_MASK);
    if (!physical_write(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, wanted) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &check) ||
        (check & USB_SW_VBUS_MASK) != (wanted & USB_SW_VBUS_MASK)) return 0;
    native.status.vbus_owned = 0;
    return 1;
}
static int phy_core_halted(void)
{
    QUSB_U32 control, status;
    return physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &control) &&
           physical_read(0, QUSB_DWC3_BASE + USB_DSTS, &status) &&
           !(control & USB_RUN_STOP) && (status & USB_HALTED);
}
static int acquire_phy(void)
{
    QUSB_U32 current, check;
    if (native.status.phy_owned || !phy_core_halted() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &current)) return 0;
    native.status.phy_saved = current & USB_PHY_KEEP_AWAKE_MASK;
    native.status.phy_applied = native.status.phy_restoring = 0;
    /* DT dis_u2_susphy requires bit6 clear. Holding bit8 clear is this
     * HS-only, non-LPM polling diagnostic's keep-awake policy. Save only the
     * selected controls and record a possible side effect before writing. */
    native.status.phy_owned = 1;
    if (!physical_write(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG,
                         current & ~USB_PHY_KEEP_AWAKE_MASK) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &check) ||
        (check & USB_PHY_KEEP_AWAKE_MASK)) return 0;
    native.status.phy_applied = 1;
    return 1;
}
static int restore_phy(void)
{
    QUSB_U32 current, selected, wanted, check;
    if (!native.status.phy_owned) return 1;
    if (native.status.stop_failed || native.status.vbus_owned || native.lease.active ||
        !phy_core_halted() ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &current)) return 0;
    selected = current & USB_PHY_KEEP_AWAKE_MASK;
    if ((!native.status.phy_applied || native.status.phy_restoring) &&
        selected == native.status.phy_saved) {
        /* Failed acquire never changed the controls, or a prior restore
         * write completed despite its callback/readback failing. */
        native.status.phy_owned = native.status.phy_applied = native.status.phy_restoring = 0;
        return 1;
    }
    if (selected) return 0; /* Unexpected owner changed our active lease. */
    wanted = (current & ~USB_PHY_KEEP_AWAKE_MASK) | native.status.phy_saved;
    native.status.phy_restoring = 1;
    if (!physical_write(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, wanted) ||
        !physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &check) ||
        (check & USB_PHY_KEEP_AWAKE_MASK) != native.status.phy_saved) return 0;
    native.status.phy_owned = native.status.phy_applied = native.status.phy_restoring = 0;
    return 1;
}
static int restore_after_failure(void)
{
    /* A failed stop must retain both leases and all static DMA buffers.
     * Never change VBUS or SMMU merely because another status bit looked idle. */
    if (native.status.stop_failed) return 0;
    if ((native.core_initialized && dwc3_stop(native.core)) || !halt_inherited()) {
        native.status.stop_failed = 1; return 0;
    }
    if (!restore_vbus() || !restore_lease() || !restore_phy()) return 0;
    return 1;
}
static int dma_addressable(uint64_t physical, size_t bytes, uint32_t width)
{
    uint64_t last;
    if (!bytes || width < 32u || width > 64u || physical > UINT64_MAX - (bytes - 1u)) return 0;
    last = physical + bytes - 1u;
    return width == 64u || (last >> width) == 0;
}
static int validate_static_pages(const uint8_t *arena, size_t arena_bytes, uint64_t *address)
{
    uint64_t base, physical;
    size_t offset;
    if (!arena_bytes || (arena_bytes & (PAGE_BYTES - 1u))) return 0;
    base = (uint64_t)ml_static_vtop((vm_offset_t)(uintptr_t)arena);
    if ((base & (PAGE_BYTES - 1u)) || base > UINT64_MAX - arena_bytes) return 0;
    for (offset = 0; offset < arena_bytes; offset += PAGE_BYTES) {
        physical = (uint64_t)ml_static_vtop((vm_offset_t)(uintptr_t)(arena + offset));
        if (physical != base + offset) return 0;
        physical = (uint64_t)ml_static_vtop((vm_offset_t)(uintptr_t)(arena + offset + PAGE_BYTES - 1));
        if (physical != base + offset + PAGE_BYTES - 1) return 0;
    }
    *address = base;
    return 1;
}

int qcom_usb_debug_init(void)
{
    uint64_t flags, frequency, ctr;
    int enabled = 0, ret = 0;
    QUSB_RESULT result;
    QUSB_DOMAIN_RESULT domain_result;
    QUSB_INHERITED inherited;
    struct dwc3_platform platform;
    static const struct dwc3_identity identity = {
        QUD_USB_VID, QUD_USB_PID, "UniXNU", QUD_USB_PRODUCT, QUD_USB_SERIAL
    };
    if (native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED) {
        int diagnostic = 0;
        if (QUD_PSCI_SMC_RESET &&
            PE_parse_boot_argn("qcom-usb-diag", &diagnostic, sizeof(diagnostic)) &&
            (diagnostic == 1 || diagnostic == 2 || (diagnostic >= 101 && diagnostic <= 119) ||
             (diagnostic >= 201 && diagnostic <= 205))) {
            usb_diag_enabled = 1;
            usb_diag_mode = (unsigned int)diagnostic;
            native.status.diag_enabled = 1;
            usb_diag_target = diagnostic >= 101 && diagnostic <= 119 ? (unsigned int)diagnostic - 100u : 0u;
            diag_checkpoint(QCOM_USB_DEBUG_DIAG_BEFORE_ACQUIRE);
            /* Mode2 measures this exact kernel/handoff path's zero-delay
             * reboot baseline before interpreting mode1's encoded delays. */
            if (diagnostic == 2) diag_reset(0);
        }
    }
    if (!acquire(&flags)) {
        if (usb_diag_enabled && native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED) {
            fail(QCOM_USB_DEBUG_ACQUIRE_REFUSED, 0);
            diag_reset(12u + 4u * native.status.error);
        }
        return 0;
    }
    if (native.status.phase != QCOM_USB_DEBUG_NOT_INITIALIZED) {
        ret = native.status.phase == QCOM_USB_DEBUG_ACTIVE; goto out;
    }
    if (!PE_parse_boot_argn("qcom-usb-debug", &enabled, sizeof(enabled)) || enabled != 1) {
        native.status.phase = QCOM_USB_DEBUG_DISABLED; goto out;
    }
    native.status.phase = QCOM_USB_DEBUG_PREPARING;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_AFTER_ACQUIRE);
    if (dwc3_context_bytes() > sizeof(usb_context)) {
        fail(QCOM_USB_DEBUG_CONTEXT_TOO_SMALL, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_COUNTER_CACHE);
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(frequency));
    if (usb_diag_mode == 204u)
        diag_reset(frequency == UINT64_C(19200000) ? 0u :
                   frequency == UINT64_C(24000000) ? 4u :
                   frequency == UINT64_C(1000000000) ? 8u : 12u);
    if (frequency < 1000u || frequency > COUNTER_MAX_FREQUENCY) {
        fail(QCOM_USB_DEBUG_BAD_COUNTER, 0); goto out;
    }
    if (usb_diag_mode == 205u) {
        uint64_t v0 = counter(), p0, p1, vd, pd;
        unsigned int samples = 100000000u;
        __asm__ volatile("isb\nmrs %0, cntpct_el0" : "=r"(p0) :: "memory");
        while (samples-- && counter() - v0 < frequency / 4u) __asm__ volatile("yield" ::: "memory");
        __asm__ volatile("isb\nmrs %0, cntpct_el0" : "=r"(p1) :: "memory");
        vd = counter() - v0; pd = p1 - p0;
        /*4s=matching progress;8s=physical frozen;12s=different rate;
         *16s=virtual sampling budget exhausted. Waits use virtual time. */
        diag_reset(vd < frequency / 4u ? 16u : !pd ? 8u :
                   (pd > vd ? pd - vd : vd - pd) > vd / 10u ? 12u : 4u);
    }
    native.status.counter_frequency = frequency;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    native.status.cache_line = UINT64_C(4) << ((ctr >> 16) & 15u);
    if (native.status.cache_line > 64u || native.status.cache_line < 16u) {
        fail(QCOM_USB_DEBUG_CACHE_GRANULE_UNSUPPORTED, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_DATA_VTOP);
    if (!validate_static_pages(usb_dma, sizeof(usb_dma), &native.status.dma_pa)) {
        fail(QCOM_USB_DEBUG_DMA_NOT_CONTIGUOUS, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_TABLE_VTOP);
    if (!validate_static_pages(usb_tables, sizeof(usb_tables), &native.status.tables_pa)) {
        fail(QCOM_USB_DEBUG_TABLES_NOT_CONTIGUOUS, 0); goto out;
    }
    native.status.dma_iova = QUSB_DOMAIN_IOVA;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_MAP_GCC);
    native.gcc_va = ml_io_map((vm_offset_t)QUSB_GCC_BASE, GCC_BYTES);
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_MAP_USB);
    native.usb_va = ml_io_map((vm_offset_t)QUSB_DWC3_BASE, USB_BYTES);
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_MAP_SMMU);
    native.smmu_va = ml_io_map((vm_offset_t)QUSB_SMMU_BASE, QUSB_SMMU_BYTES);
    if (!native.gcc_va || !native.usb_va || !native.smmu_va) {
        fail(QCOM_USB_DEBUG_MAP_FAILED, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_INSPECT);
    result = QcomUsbInspectInherited(physical_read, 0, &inherited);
    native.status.qcom_result = (uint32_t)result;
    if (result != QusbQualified) {
        /* In particular do not wake a clock-gated old DMA engine: the native
         * kernel cannot prove ABL's original DMA buffers are still retained. */
        fail(QCOM_USB_DEBUG_INHERITED_STATE_REFUSED, 0); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_GATES_WIDTH);
    /* GDSCR HW_CONTROL is bit1; CFG_GDSCR.POWER_UP_COMPLETE is a separate
     * register's bit16, already checked by QcomUsbInspectInherited. */
    if (inherited.gcc_gdscr & 3u) {
        fail(QCOM_USB_DEBUG_UNSTABLE_POWER_STATE, 0); goto out;
    }
    if (((inherited.gctl >> 12) & 3u) != 2u) {
        fail(QCOM_USB_DEBUG_CORE_NOT_DEVICE, 0); goto out;
    }
    {
        QUSB_U32 hwparams0;
        if (!physical_read(0, QUSB_DWC3_BASE + USB_GHWPARAMS0, &hwparams0)) {
            fail(QCOM_USB_DEBUG_DMA_WIDTH_UNSUPPORTED, 0); goto out;
        }
        native.status.hwparams0 = hwparams0;
        /* Linux drivers/usb/dwc3/core.h DWC3_GHWPARAMS0_AWIDTH and TI
         * SPRUHJ7A table3-91: bits31:24 are master address width in bits.
         * DWC3 sees only the fixed IOVA span. The domain backend separately
         * checks high physical DMA/table addresses against SMMU output width.
         * No truncation, identity mapping or BYPASS fallback is used. */
        native.status.dma_address_width = (hwparams0 >> 24) & 0xffu;
        if (!dma_addressable(native.status.dma_iova, sizeof(usb_dma), native.status.dma_address_width)) {
            fail(QCOM_USB_DEBUG_DMA_WIDTH_UNSUPPORTED, 0); goto out;
        }
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_HALT);
    if (!halt_inherited()) { fail(QCOM_USB_DEBUG_HALT_TIMEOUT, 0); goto out; }
    bytes_zero(&native.domain_platform, sizeof(native.domain_platform));
    native.domain_platform.read32 = physical_read;
    native.domain_platform.write32 = physical_write;
    native.domain_platform.read64 = physical_read64;
    native.domain_platform.write64 = physical_write64;
    native.domain_platform.barrier = barrier;
    native.domain_platform.delay_us = delay_us;
    native.domain_platform.clean_tables = clean_tables;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_DOMAIN);
    domain_result = QcomUsbDomainInstall(&native.domain_platform, usb_tables, native.status.tables_pa,
                                         sizeof(usb_tables), native.status.dma_pa, sizeof(usb_dma), &native.lease);
    native.status.domain_result = (uint32_t)domain_result;
    native.status.domain_stage = native.lease.stage;
    native.status.domain_bank = native.lease.cb;
    native.status.domain_slot = native.lease.index;
    native.status.domain_asid = native.lease.asid;
    native.status.domain_last_address = native.lease.last_address;
    native.status.domain_last_expected = native.lease.last_expected;
    native.status.domain_last_readback = native.lease.last_readback;
    native.status.dma_lease_active = native.lease.active;
    if (domain_result != QusbDomainOkay) {
        fail(QCOM_USB_DEBUG_DMA_REFUSED, 0); (void)restore_lease(); goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_VERIFY_DOMAIN);
    {
        QUSB_U32 sctlr, s2cr;
        if (!native.lease.active || native.status.io_failed ||
            native.lease.iova != native.status.dma_iova ||
            native.lease.dma_pa != native.status.dma_pa || native.lease.table_pa != native.status.tables_pa ||
            !in_range(native.lease.cb_base, QUSB_SMMU_BASE, QUSB_SMMU_BYTES) ||
            native.lease.index >= native.lease.stream_count ||
            !physical_read(0, native.lease.cb_base, &sctlr) || !(sctlr & 1u) ||
            !physical_read(0, QUSB_SMMU_BASE + 0xc00u + 4u * native.lease.index, &s2cr) ||
            ((s2cr >> 16) & 3u) != 0u || (s2cr & 0xffu) != native.lease.cb) {
            fail(QCOM_USB_DEBUG_DOMAIN_STATE_INVALID, 0); (void)restore_lease(); goto out;
        }
    }
    native.status.dma_mode = QCOM_USB_DEBUG_DMA_PRIVATE_TRANSLATED;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_VBUS);
    if (!acquire_phy()) {
        fail(QCOM_USB_DEBUG_PHY_LEASE_FAILED, 0); (void)restore_after_failure(); goto out;
    }
    if (!acquire_vbus()) {
        fail(QCOM_USB_DEBUG_VBUS_FAILED, 0); (void)restore_after_failure(); goto out;
    }
    bytes_zero(&platform, sizeof(platform));
    platform.read32 = core_read; platform.write32 = core_write;
    platform.delay_us = delay_us; platform.dma_sync = dma_sync;
    platform.barrier = barrier; platform.trace = core_trace;
    native.core = (struct dwc3 *)(void *)usb_context;
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_CORE_INIT);
    {
        unsigned int features = 0;
#if QUD_USB_BLOCK
        int block = 0, park = 0, beacon = 0;
        if (PE_parse_boot_argn("qcom-usb-link-park", &park, sizeof(park)) && park == 1) link_park = 1;
        if (PE_parse_boot_argn("qcom-usb-link-beacon", &beacon, sizeof(beacon)) && beacon == 1) link_beacon = 1;
        (void)PE_parse_boot_argn("qcom-usb-link-test", &link_test, sizeof(link_test));
        /* Read here, not later: the vendor interface has to be in the descriptors before the host enumerates. */
        if (PE_parse_boot_argn("qcom-usb-block", &block, sizeof(block)) && block == 1)
            features |= DWC3_FEATURE_VENDOR_BULK;
#endif
#ifdef QUD_SUPERSPEED
        /* The boot firmware hands over a USB3 PHY that runs. qcom-usb-ss: 0 high speed only, 1 5 Gbit/s, 2 (default) 10 Gbit/s. */
        {
            int super = 2;
            (void)PE_parse_boot_argn("qcom-usb-ss", &super, sizeof(super));
            if (super == 1) features |= DWC3_FEATURE_SUPERSPEED;
            else if (super) features |= DWC3_FEATURE_SUPERSPEED_PLUS;
        }
#endif
        ret = dwc3_init_ex(usb_context, sizeof(usb_context), &platform, &identity, usb_dma,
                           native.status.dma_iova, sizeof(usb_dma), features);
    }
    if (ret || native.status.io_failed) {
        fail(QCOM_USB_DEBUG_CORE_INIT_FAILED, ret); (void)restore_after_failure(); ret = 0; goto out;
    }
    native.core_initialized = 1;
    {
        static const char banner[] = "QCOM XNU USB CDC ACM v1\n";
        struct dwc3_vendor_status vendor;
        (void)backlog_write(banner, sizeof(banner) - 1);
        dwc3_vendor_status(native.core, &vendor);
        native.status.block_state = vendor.state;
        native.status.block_fifo = vendor.fifo;
        if (vendor.state != DWC3_VENDOR_OFF) {
            char line[128];
            char *p = append_text(line, "QCOM XNU USB UXBK interface 2 (EP 0x03/0x83) state=");
            p = append_decimal(p, vendor.state);
            p = append_text(p, vendor.state == DWC3_VENDOR_ON ? " composite" : " refused, CDC only");
            p = append_text(p, " fifo3=");
            p = append_decimal(p, vendor.fifo);
            *p++ = '\n';
            (void)backlog_write(line, (size_t)(p - line));
        }
#ifdef QUD_SUPERSPEED
        {
            char line[160];
            char *p = append_text(line, "QCOM XNU USB speed offered ");
            QUSB_U32 v = 0;
            unsigned int n;
            p = append_decimal(p, dwc3_max_speed(native.core));
            p = append_text(p, " (5: 10 Gbit/s, 4: 5, 0: 480 Mbit/s) width/fifos");
            (void)physical_read(0, QUSB_DWC3_BASE + USB_GHWPARAMS0, &v);
            p = append_text(p, " 0x"); p = append_hex(p, v);
            for (n = 0; n < 4u; n++) {
                (void)physical_read(0, QUSB_DWC3_BASE + USB_GTXFIFOSIZ0 + 4u * n, &v);
                p = append_text(p, " 0x"); p = append_hex(p, v);
            }
            *p++ = '\n';
            (void)backlog_write(line, (size_t)(p - line));
        }
#endif
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_CORE_START);
    ret = dwc3_start(native.core);
    if (ret || native.status.io_failed) {
        fail(QCOM_USB_DEBUG_CORE_START_FAILED, ret);
        (void)restore_after_failure(); ret = 0; goto out;
    }
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_CORE_STARTED);
    usb_diag_polling = 1;
    /* Let the host complete EP0 enumeration before early kernel startup can
     * reach a path with no more log output. Once-per-character polling alone
     * may stop before the host has even requested the device descriptor.
     * This is bounded without installing an asynchronous worker or IRQ. */
    {
        uint64_t start = counter();
        unsigned int attempts = 50000u;
        while (attempts-- && counter() - start < frequency * 5u) {
            int events;
            backlog_drain_owned();
            events = dwc3_poll(native.core, 64);
            native.status.poll_calls++;
            native.status.last_poll_events = events < 0 ? 0u : (uint32_t)events;
            if (events < 0 || native.status.io_failed) {
                usb_diag_polling = 0;
                fail(QCOM_USB_DEBUG_CORE_POLL_FAILED, events);
                (void)restore_after_failure(); ret = 0; goto out;
            }
            if (native.status.poll_calls == 1u) diag_checkpoint(QCOM_USB_DEBUG_DIAG_FIRST_POLL);
            if (dwc3_ready(native.core)) break;
            /* SuperSpeed did not come up: start over at high speed, while there is nothing to lose yet. */
            if (dwc3_max_speed(native.core) && !dwc3_configured(native.core) && counter() - start > frequency * 5u / 2u) {
                unsigned int i;
                link_line("no SuperSpeed at the start, high speed from now on; offered", dwc3_max_speed(native.core), 2500u);
                (void)dwc3_soft_disconnect(native.core);
                for (i = 0; i < 10u; i++) delay_us(0, 10000u);
                dwc3_limit_speed(native.core, 0);
                events = dwc3_reinit(native.core, 0);
                if (!events) events = dwc3_start(native.core);
                if (events) {
                    usb_diag_polling = 0;
                    fail(QCOM_USB_DEBUG_CORE_START_FAILED, events);
                    (void)restore_after_failure(); ret = 0; goto out;
                }
                start = counter();
                attempts = 50000u;
            }
            delay_us(0, 100);
        }
    }
    usb_diag_polling = 0;
    if (usb_diag_mode >= 201u && usb_diag_mode <= 203u) diag_reset(12);
    diag_checkpoint(QCOM_USB_DEBUG_DIAG_ENUM_DONE);
    native.status.phase = QCOM_USB_DEBUG_ACTIVE;
    /* The success counterpart of fail()'s persistent row. Without it a working controller and a
     * controller that never ran both leave the row empty, which is the ambiguity this whole
     * change exists to remove. */
#if QUD_WEAK_BOARD_HOOKS
    {
        extern void boot_progress_persist(const char *, uint32_t) __attribute__((weak_import));
        if (&boot_progress_persist)
            boot_progress_persist("QCOM USB ACTIVE (CDC-ACM up)", 0xff00ff88u);
    }
#endif
    ret = 1;
out:
    buffer_status_owned();
    release(flags);
    if (usb_diag_enabled && native.status.phase == QCOM_USB_DEBUG_REFUSED)
        diag_reset(12u + 4u * native.status.error);
    return ret;
}

static int poll_owned_budget(unsigned int budget)
{
    int ret;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) return 0;
    backlog_drain_owned();
    loss_notice_owned();
    ret = dwc3_poll(native.core, budget);
    native.status.poll_calls++;
    native.status.last_poll_events = ret < 0 ? 0u : (uint32_t)ret;
    buffer_status_owned();
    usb_diag_update();
    if (ret < 0 || native.status.io_failed) {
        /* Recover before reporting. dwc3_poll latches d->failed and nothing cleared it, so a
         * single bad poll used to end the console permanently: the phase became IO_FAILED, the
         * worker thread exited on its next status read, nothing drained the event ring or
         * answered IN tokens, and the host reset the port (the CDC device left the bus at
         * t=5 s, 35 s and 110 s in different boots while the system kept running). Bringing the
         * controller back here keeps the phase ACTIVE, so the worker never sees the failure.
         * The budget stops a genuinely dead controller from spinning forever. */
        /* A detach and re-attach (the audio DSP's USB-C stack resets the port when it starts) can fail polls faster
         * than any fixed budget: 64 recoveries used to last well under a second, then the worker exited and the
         * device stayed on the bus with nothing to answer EP0 (the host logged SET_ADDRESS transaction errors until
         * "persistent enumeration failures"). After the first 64, recover at most every 250 ms, without end. */
        usb_poll_errors++;
        usb_poll_last_error = ret;
        if (link_parked || link_hold) {
            native.status.io_failed = 0;
            return 1;
        }
        if (usb_recoveries >= 64u && native.status.counter_frequency &&
            counter() - usb_recover_at < native.status.counter_frequency / 4u) {
            native.status.io_failed = 0;
            return 1;
        }
        if (dwc3_recover(native.core) == 0) {
            usb_recoveries++;
            usb_recover_at = counter();
            native.status.io_failed = 0;
            native.status.core_result = 0;
            native.status.error = 0;
            return 1;
        }
        native.status.core_result = ret;
        native.status.error = native.deadline_active && native.deadline_expired ? QCOM_USB_DEBUG_DEADLINE_EXPIRED :
                                                      QCOM_USB_DEBUG_CORE_POLL_FAILED;
        native.status.phase = QCOM_USB_DEBUG_IO_FAILED;
        return 0;
    }
    return 1;
}
/* The mouse and keyboard's reports, from one caller to the poll. */
enum { HID_QUEUE = 32 };
static struct { uint8_t bytes, report[DWC3_HID_MAX_BYTES - 1u]; } hid_queue[HID_QUEUE];
static volatile uint32_t hid_head, hid_tail, hid_offered, hid_state;
void qcom_usb_debug_hid_offer(int on) { __atomic_store_n(&hid_offered, on != 0, __ATOMIC_RELEASE); }
int qcom_usb_debug_hid_ready(void) { return __atomic_load_n(&hid_state, __ATOMIC_ACQUIRE) != 0; }
int qcom_usb_debug_hid_send(const void *report, size_t bytes)
{
    const uint32_t head = hid_head;
    if (!report || !bytes || bytes > sizeof(hid_queue[0].report) || !qcom_usb_debug_hid_ready()) return -1;
    if (head - __atomic_load_n(&hid_tail, __ATOMIC_ACQUIRE) >= HID_QUEUE) return 0;
    bytes_copy(hid_queue[head % HID_QUEUE].report, report, bytes);
    hid_queue[head % HID_QUEUE].bytes = (uint8_t)bytes;
    __atomic_store_n(&hid_head, head + 1u, __ATOMIC_RELEASE);
    return 1;
}
/* The microphone: sound from one caller to the poll. */
static struct mic_ring mic_sound;
static volatile uint32_t mic_state;
static uint32_t mic_heard;
static uint64_t mic_heard_at;
static void mic_take(void *cookie, int16_t *out) { mic_ring_take(cookie, out); }
int qcom_usb_debug_mic_state(void) { return (int)__atomic_load_n(&mic_state, __ATOMIC_ACQUIRE); }
void qcom_usb_debug_mic_send(const int16_t *samples, size_t count)
{
    if (samples && count && count <= MIC_RING_SAMPLES / 4u) mic_ring_put(&mic_sound, samples, (uint32_t)count);
}
__attribute__((weak)) void qcom_usb_debug_board_sound(const int16_t *samples, uint32_t frames, uint32_t gain) { (void)samples; (void)frames; (void)gain; }
static void ear_give(void *cookie, const int16_t *samples, uint32_t frames, uint32_t gain) { (void)cookie; qcom_usb_debug_board_sound(samples, frames, gain); }
static int ear_plays, ear_volume;
static void ears_owned(void)
{
    uint32_t counts[4] = {0};
    int volume = 0, now;
    dwc3_ear_sink(native.core, ear_give, 0);
    now = dwc3_ear_state(native.core, counts, &volume);
    if (volume != ear_volume) link_line(volume < -16384 ? "the headset is muted" : "the headset's volume, dB down", volume < -16384 ? 0 : (uint32_t)(-volume / 256), 0);
    ear_volume = volume;
    if (now == ear_plays) return;
    ear_plays = now;
    link_line(now ? "the console plays on the headset, starts so far" : "the console plays there no more, packets", counts[now ? 1 : 0], 0);
    if (!now) { link_line("packets without sound", counts[2], 0); link_line("frames in them", counts[3], 0); }
}
static void hid_owned(void)
{
    const uint32_t head = __atomic_load_n(&hid_head, __ATOMIC_ACQUIRE), tail = hid_tail, at = tail % HID_QUEUE;
    int state;
    dwc3_hid_offer(native.core, (int)__atomic_load_n(&hid_offered, __ATOMIC_ACQUIRE));
    state = dwc3_hid_state(native.core);
    __atomic_store_n(&hid_state, (uint32_t)state, __ATOMIC_RELEASE);
    {
        uint32_t counts[3], now;
        dwc3_mic_source(native.core, mic_take, &mic_sound);
        now = (uint32_t)dwc3_mic_state(native.core, counts);
        if (now != mic_state) {
            if (now == 2u) link_line("the host records, starts so far", counts[1], 0);
            else if (mic_state == 2u) { link_line("the host records no more, pieces", counts[0], 0); link_line("milliseconds missed", counts[2], 0); link_line("times without sound", mic_sound.dry, 0); }
            else if (now == ~0u && hid_offered) link_line("no room for a microphone", 0, 0);
            __atomic_store_n(&mic_state, now, __ATOMIC_RELEASE);
        }
        /* The game controller has something in its socket while somebody sends sound: a headset, as the real controller says it. The console then
         * plays there instead of over the cable, whatever the bits say (3, a microphone without ears, did not keep it from that), and the board gets that sound. */
        now = __atomic_load_n(&mic_sound.written, __ATOMIC_ACQUIRE);
        if (now != mic_heard) { mic_heard = now; mic_heard_at = counter(); }
        dwc3_pad_headset(native.core, mic_heard_at && counter() - mic_heard_at < native.status.counter_frequency ? 7u : 0u);
        ears_owned();
    }
    if (!state) __atomic_store_n(&hid_tail, head, __ATOMIC_RELEASE);
    else if (state == 2 && head != tail) {
        (void)dwc3_hid_send(native.core, hid_queue[at].report, hid_queue[at].bytes);
        __atomic_store_n(&hid_tail, tail + 1u, __ATOMIC_RELEASE);
    }
}
/* The game controller. A change of the buttons waits until the last one went out with a report; the mouse adds up. */
static struct { uint8_t report[DWC3_PAD_INPUT_BYTES]; } pad_queue[HID_QUEUE];
static volatile uint32_t pad_head, pad_tail, pad_offered, pad_state;
static unsigned int pad_now;                             /* what the port is; changed by link_recover_owned */
void qcom_usb_debug_pad_offer(unsigned int kind) { __atomic_store_n(&pad_offered, kind, __ATOMIC_RELEASE); }
int qcom_usb_debug_pad_state(void) { return (int)__atomic_load_n(&pad_state, __ATOMIC_ACQUIRE); }
int qcom_usb_debug_pad_send(const void *report, size_t bytes)
{
    const uint32_t head = pad_head;
    if (!report || bytes != DWC3_PAD_INPUT_BYTES || !qcom_usb_debug_pad_state()) return -1;
    if (head - __atomic_load_n(&pad_tail, __ATOMIC_ACQUIRE) >= HID_QUEUE) return 0;
    bytes_copy(pad_queue[head % HID_QUEUE].report, report, bytes);
    __atomic_store_n(&pad_head, head + 1u, __ATOMIC_RELEASE);
    return 1;
}
static int poll_owned(void) { return poll_owned_budget(hid_state || pad_now ? 8u : 1u); }
/* Link watchdog. After any physical re-attach of the data port (a cable replug, or the audio DSP's USB-C stack restarting
 * the port when UniXNU-axrpuck adsp=2 starts it) the host sees the device connect but no packet gets through (lab log 54).
 * Once the device has been configured, a link that stays unconfigured, or whose SOF frame number stops, for
 * LINK_STALL_SECONDS is reconnected the way the boot firmware handles a detach and attach (UsbfnDwc3Dxe): every attempt
 * turns the QSCRATCH VBUS overrides off for 100 ms with the pull-up off, then on again. Stage 1 then just reconnects;
 * 2 also soft-resets the core and programs it again (dwc3_reinit); 3 (every later attempt) first has the board repeat
 * the firmware's block reset and re-init of the controller and PHY. The board hook (weak here; a board archive may
 * define it) gets the stage and reports its registers. Each attempt leaves a line in the backlog, which drains once the
 * host is back.
 * While SuperSpeed is offered, no attempt goes past stage 2. The boot firmware sets the USB3 PHY up again after the block reset of stage 3,
 * and nothing here does; a link that the audio DSP dropped came back without any of this (2026-12-27). From attempt 5 on only high speed is
 * offered, with stage 3 (which moves the controller to the USB2 PHY's clock), until the next boot. */
#define LINK_SUPER_ATTEMPTS 4u
#define LINK_DATA_SECONDS 5u
#define LINK_STALL_SECONDS 2u
#define LINK_RETRY_SECONDS 4u
#define LINK_ATTEMPTS 40u
__attribute__((weak)) int qcom_usb_debug_board_link_recover(unsigned int stage, char *text, size_t capacity)
{
    (void)stage;
    if (capacity) text[0] = 0;
    return -1;
}
/* Each link line also goes to the board (weak no-op here), which can print it from thread context once the console's
 * other sinks (a RAM log) are all that is left. Interrupts are masked: copy only. */
__attribute__((weak)) void qcom_usb_debug_board_link_note(const char *line, size_t length)
{
    (void)line; (void)length;
}
static struct {
    uint64_t stall_since, last_attempt, detached_at, attach_at;
    uint32_t frame;
    unsigned int seen, attempts, recoveries, detached, speed, data_seen, dataless, super_worked;
    uint64_t data_since, test_since, hid_since;
    uint32_t hid_tried;
    /* Beacon: what the device saw after the last attach, and the pattern state. */
    uint64_t observe_at, beacon_at;
    uint32_t observe_events[4], observe_frame, beacon_rst_base, word, apsd, observe_setups, observe_failures, observe_pollerr;
    uint32_t observe_diag[3];
    unsigned int observing, beaconing, frame_moved, detach_seen, attach_seen, bit, on, gap;
    unsigned int usbin_and, usbin_or, usbin_error;   /* every USBIN status read since the link was last good */
} link;
#define LINK_USBIN_PLUGIN 0x10u
/* Cable state from the board: the PMIC charger's raw USBIN real-time status (bit 4 plug-in), negative unknown. The boot
 * firmware (UsbfnDwc3Dxe) drops the VBUS overrides on detach, and on attach waits for the charger's BC1.2 detection
 * (APSD) to finish before it initialises the core and connects; these let the watchdog do the same. */
__attribute__((weak)) int qcom_usb_debug_board_vbus(void) { return -1; }
__attribute__((weak)) int qcom_usb_debug_board_apsd(uint32_t *status)
{
    if (status) *status = 0;
    return -1;
}
static __attribute__((noinline, minsize)) void link_line(const char *what, uint32_t value, uint64_t ms)
{
    char line[160], *p;
    QUSB_U32 dsts = 0;
    (void)physical_read(0, QUSB_DWC3_BASE + USB_DSTS, &dsts);
    p = append_text(line, "QCOM USB LINK ");
    p = append_text(p, what);
    p = append_text(p, " 0x"); p = append_hex(p, value);
    p = append_text(p, " after "); p = append_decimal(p, (unsigned int)ms);
    p = append_text(p, " ms dsts 0x"); p = append_hex(p, dsts);
    *p++ = '\n';
    (void)backlog_write(line, (size_t)(p - line));
    qcom_usb_debug_board_link_note(line, (size_t)(p - line));
}
static char *append_signed(char *to, int value)
{
    if (value < 0) *to++ = '-';
    /* Unsigned arithmetic: the build allows no sanitizer overflow imports. */
    return append_decimal(to, value < 0 ? (uint64_t)0 - (uint64_t)(int64_t)value : (uint64_t)value);
}
static __attribute__((noinline, minsize)) void link_recover_owned(unsigned int attempt)
{
    char board[320], line[520], *p;
    unsigned int stage = attempt < 3u ? attempt : 3u;
    uint32_t events[4];
    QUSB_U32 dsts = 0, dctl = 0, phycfg = 0, vbus = 0, vbus_after = 0, ss = 0;
    int off, rc, on;
    unsigned int i;
    (void)physical_read(0, QUSB_DWC3_BASE + USB_DSTS, &dsts);
    (void)physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &dctl);
    (void)physical_read(0, QUSB_DWC3_BASE + USB_GUSB2PHYCFG, &phycfg);
    if (attempt > LINK_SUPER_ATTEMPTS) dwc3_limit_speed(native.core, 0);
    else if (stage == 3u && dwc3_max_speed(native.core)) stage = 2u;
    off = dwc3_soft_disconnect(native.core);
    /* A detach as the boot firmware sees one (UsbfnDwc3Dxe VbusOverrideOff): the QSCRATCH VBUS/session-valid overrides
     * and the SS lane power-present go off, held for 100 ms with the pull-up off. */
    (void)physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &vbus);
    (void)physical_write(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, vbus & ~USB_SW_VBUS_MASK);
#ifdef QUD_QSCRATCH_SS_PHY_CTRL_OFFSET
    if (physical_read(0, QUSB_DWC3_BASE + QUD_QSCRATCH_SS_PHY_CTRL_OFFSET, &ss))
        (void)physical_write(0, QUSB_DWC3_BASE + QUD_QSCRATCH_SS_PHY_CTRL_OFFSET, ss & ~QUD_QSCRATCH_SS_LANE0_PWR_PRESENT);
#endif
    for (i = 0; i < 10u; i++) delay_us(0, 10000u);
    /* Stage 3 on: the board repeats the firmware's controller and PHY re-init (a block reset of both). */
    rc = qcom_usb_debug_board_link_recover(stage, board, sizeof(board));
    /* The attach (VbusOverrideOn): the overrides on again. */
    (void)physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &vbus_after);
    (void)physical_write(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, vbus_after | USB_SW_VBUS_MASK);
#ifdef QUD_QSCRATCH_SS_PHY_CTRL_OFFSET
    if (physical_read(0, QUSB_DWC3_BASE + QUD_QSCRATCH_SS_PHY_CTRL_OFFSET, &ss))
        (void)physical_write(0, QUSB_DWC3_BASE + QUD_QSCRATCH_SS_PHY_CTRL_OFFSET, ss | QUD_QSCRATCH_SS_LANE0_PWR_PRESENT);
#endif
    (void)physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &vbus_after);
    native.status.io_failed = 0;
    dwc3_link_events(native.core, events);
    if (dwc3_pad(native.core, pad_now)) { pad_now = 0; (void)dwc3_pad(native.core, 0); }
    /* Stage 2 on: a core soft reset and the device programming again (the firmware's UsbfnDwcCoreInitImpl). */
    if (stage >= 2u) {
        on = dwc3_reinit(native.core, pad_now != 0);
        if (!on) on = dwc3_start(native.core);
    } else {
        on = dwc3_recover(native.core);
    }
    p = append_text(line, "QCOM USB LINK lost attempt ");
    p = append_decimal(p, attempt);
    p = append_text(p, " stage ");
    p = append_decimal(p, stage);
    p = append_text(p, " dsts 0x"); p = append_hex(p, dsts);
    p = append_text(p, " dctl 0x"); p = append_hex(p, dctl);
    p = append_text(p, " phycfg 0x"); p = append_hex(p, phycfg);
    p = append_text(p, " ev rst "); p = append_decimal(p, events[0]);
    p = append_text(p, " done "); p = append_decimal(p, events[1]);
    p = append_text(p, " disc "); p = append_decimal(p, events[2]);
    p = append_text(p, " spd "); p = append_decimal(p, events[3]);
    p = append_text(p, " vbus 0x"); p = append_hex(p, vbus);
    p = append_text(p, "->0x"); p = append_hex(p, vbus_after);
    p = append_text(p, " off "); p = append_signed(p, off);
    p = append_text(p, " on "); p = append_signed(p, on);
    {
        QUSB_U32 post_dsts = 0, post_dctl = 0;
        (void)physical_read(0, QUSB_DWC3_BASE + USB_DSTS, &post_dsts);
        (void)physical_read(0, QUSB_DWC3_BASE + USB_DCTL, &post_dctl);
        p = append_text(p, " post dsts 0x"); p = append_hex(p, post_dsts);
        p = append_text(p, " dctl 0x"); p = append_hex(p, post_dctl);
    }
    p = append_text(p, " pollerr "); p = append_decimal(p, usb_poll_errors);
    p = append_text(p, " last "); p = append_signed(p, usb_poll_last_error);
    p = append_text(p, " recov "); p = append_decimal(p, usb_recoveries);
    p = append_text(p, " board "); p = append_signed(p, rc);
    *p++ = ' ';
    for (i = 0; board[i] && p < line + sizeof(line) - 2; i++) *p++ = board[i];
    *p++ = '\n';
    (void)backlog_write(line, (size_t)(p - line));
    qcom_usb_debug_board_link_note(line, (size_t)(p - line));
}
/* The beacon. After a re-attach fails to enumerate, the device has no console, but the host still sees its pull-up
 * (the qcom-usb-link-park test). Each bit is an off period between 5 s on periods; while the pull-up is on the host
 * tries to enumerate and logs a SET_ADDRESS failure every 1-4 s (macOS: AppleUSBXHCICommandRing::setAddress), so the
 * gaps between those log lines carry the bits: off 6 s = 0, off 13 s = 1, off 24 s = start of a word.
 * tmp/scripts/beacon_decode.py decodes it on the host. The word is short (the system can panic a minute or two
 * after its USB disk goes away) and leads with what matters most, least significant bit first, all about the 6 s
 * after the re-init: 0-3 the first endpoint command that failed since the re-init (DEPCMD type; 0 none), 4-6 its
 * endpoint (7: 7 or more), 7-10 its status (15: it never completed), 11 an EP0/EP1 event arrived, 12 an EP0/EP1
 * XferNotReady arrived, 13 a SETUP packet arrived, 14 the host's frame number moved (SOFs reached the controller),
 * 15 the last connect-done was high speed, 16 an endpoint command failed, 17 a poll failed, 18-19 the number of set
 * bits in 0-17, mod 4. 2026-12-18 findings, before the EP0 reset fix: 15+ USB resets and connect-dones (high speed)
 * in that window, SOFs arriving, no SETUP, a failed endpoint command; the USBIN plug-in bit never cleared. */
#define LINK_OBSERVE_SECONDS 6u
#define LINK_BEACON_BITS 20u
static uint32_t link_word(void)
{
    uint32_t w = link.word & 0x3ffffu, count = 0, i;
    for (i = 0; i < 18u; i++) count += (w >> i) & 1u;
    return w | ((count & 3u) << 18);
}
static void link_beacon_start(uint64_t now)
{
    uint32_t events[4], setups = 0, failures = 0, diag[3], first, ep;
    char line[96], *p;
    dwc3_link_events(native.core, events);
    dwc3_link_counts(native.core, &setups, &failures);
    dwc3_link_diag(native.core, diag);
    first = diag[2];
    ep = (first >> 12) & 31u;
    link.word = (first ? ((first >> 8) & 15u) | (ep > 7u ? 7u : ep) << 4 | ((first >> 4) & 15u) << 7 : 0u) |
                (diag[0] != link.observe_diag[0] ? 1u << 11 : 0u) | (diag[1] != link.observe_diag[1] ? 1u << 12 : 0u) |
                (setups != link.observe_setups ? 1u << 13 : 0u) | (link.frame_moved ? 1u << 14 : 0u) |
                (events[1] != link.observe_events[1] && events[3] == 0u ? 1u << 15 : 0u) |
                (failures != link.observe_failures ? 1u << 16 : 0u) |
                (usb_poll_errors != link.observe_pollerr ? 1u << 17 : 0u);
    link.beacon_rst_base = events[0];
    link.word = link_word();
    link.beaconing = 1;
    link.bit = 0;
    link.on = 0;
    link.gap = 24u;
    link.beacon_at = now;
    link_hold = 1;
    (void)dwc3_soft_disconnect(native.core);
    p = append_text(line, "QCOM USB LINK beacon word 0x");
    p = append_hex(p, link.word);
    *p++ = '\n';
    (void)backlog_write(line, (size_t)(p - line));
    qcom_usb_debug_board_link_note(line, (size_t)(p - line));
}
static void link_observe_start(void)
{
    link.observing = 1;
    link.observe_at = counter();
    dwc3_link_events(native.core, link.observe_events);
    dwc3_link_counts(native.core, &link.observe_setups, &link.observe_failures);
    dwc3_link_diag(native.core, link.observe_diag);
    link.observe_pollerr = usb_poll_errors;
    link.observe_frame = dwc3_frame(native.core);
    link.frame_moved = 0;
}
static void link_beacon_owned(uint64_t now, uint64_t frequency)
{
    if (now - link.beacon_at < frequency * (link.on ? 5u : link.gap)) return;
    link.beacon_at = now;
    if (!link.on) {
        link.on = 1;
        (void)dwc3_recover(native.core);
        return;
    }
    link.on = 0;
    (void)dwc3_soft_disconnect(native.core);
    if (link.bit == LINK_BEACON_BITS) {
        link.bit = 0;
        link.word = link_word();
        link.gap = 24u;
        return;
    }
    link.gap = ((link.word >> link.bit) & 1u) ? 13u : 6u;
    link.bit++;
}
/* For a board whose data port lends its fast lanes to something else for a while: they are back. A link that came up at high speed meanwhile is
 * then reconnected once, at SuperSpeed; when that comes up at high speed again, it stays so. */
static volatile uint32_t link_lanes_back;
/* 1: the port is a game controller, and nothing below applies. */
static __attribute__((noinline, minsize)) int pad_owned(void)
{
    static uint8_t buttons[3];
    static uint32_t questions, reports, lines, failed;
    static uint64_t since;
    const unsigned int wanted = __atomic_load_n(&pad_offered, __ATOMIC_ACQUIRE);
    const uint64_t frequency = native.status.counter_frequency, now = counter();
    uint32_t counts[3] = {0}, head, state;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !frequency || !native.core) return 0;
    if (!wanted) failed = 0;
    if (wanted != pad_now && !failed) {
        const unsigned int was = pad_now;
        pad_now = wanted;
        link_line(wanted ? "becomes a game controller," : "is the debug device again, was", wanted ? wanted : was, 0);
        /* Two at least: the whole device is another. Like an attach: the cable watch may have found "no cable", as this board feeds the console. */
        link.attempts = 3u;
        link.detached = link.beaconing = link.observing = link_hold = 0;
        link.attach_at = link.hid_since = link.data_since = 0;
        link_recover_owned(link.attempts);
        link.last_attempt = link.stall_since = since = counter();
        failed = wanted && !pad_now;
        if (failed) link_line("cannot be a game controller,", wanted, 0);
        questions = reports = lines = 0;
        bytes_zero(buttons, sizeof(buttons));
        __atomic_store_n(&pad_tail, __atomic_load_n(&pad_head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
    }
    state = (uint32_t)dwc3_pad_state(native.core, counts);
    if (state != pad_state) {
        if (state > 1u || pad_state > 1u) link_line("game controller: state", state, now > since ? (now - since) * 1000u / frequency : 0);
        __atomic_store_n(&pad_state, state, __ATOMIC_RELEASE);
    }
    if (!pad_now) return 0;
    if (counts[0] != questions && lines < 120u) {
        const uint8_t *q = dwc3_pad_question(native.core);
        char line[160], *p = append_text(line, "QCOM USB LINK game controller asked");
        unsigned int i;
        /* Pairing, the console's address and its key: not for a log. */
        const int private = q && (q[0] == 0x15 || (q[0] == 3 && (q[3] == 7 || q[3] == 0x0d)));
        for (i = 0; q && i < (private ? 8u : 24u); i++) {
            *p++ = i & 3u ? '.' : ' ';
            *p++ = "0123456789abcdef"[q[i] >> 4];
            *p++ = "0123456789abcdef"[q[i] & 15];
        }
        p = append_text(p, " unknown "); p = append_decimal(p, counts[1]);
        for (i = 24; q && counts[1] && i < 26u; i++) {
            *p++ = i & 1u ? '.' : ' ';
            *p++ = "0123456789abcdef"[q[i] >> 4];
            *p++ = "0123456789abcdef"[q[i] & 15];
        }
        *p++ = '\n';
        (void)backlog_write(line, (size_t)(p - line));
        qcom_usb_debug_board_link_note(line, (size_t)(p - line));
        lines++;
    }
    questions = counts[0];
    for (head = __atomic_load_n(&pad_head, __ATOMIC_ACQUIRE); pad_tail != head;) {
        const uint8_t *const r = pad_queue[pad_tail % HID_QUEUE].report;
        if (r[2] != buttons[0] || r[3] != buttons[1] || r[4] != buttons[2]) {
            if (state == 3u && counts[2] == reports) break;
            reports = counts[2];
            bytes_copy(buttons, r + 2, sizeof(buttons));
        }
        (void)dwc3_pad_input(native.core, r);
        __atomic_store_n(&pad_tail, pad_tail + 1u, __ATOMIC_RELEASE);
    }
    return 1;
}
void qcom_usb_debug_lanes_back(void) {__atomic_store_n(&link_lanes_back, 1u, __ATOMIC_RELEASE);}
static void link_watch_owned(void)
{
    const uint64_t frequency = native.status.counter_frequency;
    uint64_t now;
    uint32_t frame;
    int ok;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !frequency || !native.core) return;
    now = counter();
    frame = dwc3_frame(native.core);
    /* At SuperSpeed the link state says it; the frame number may rest between the host's timestamps. */
    ok = dwc3_configured(native.core) && (frame != link.frame || dwc3_super_link_up(native.core));
    link.frame = frame;
    if (ok) {
        if (link.attempts) {
            char line[160], *p;
            link.recoveries++;
            p = append_text(line, "QCOM USB LINK back after attempt ");
            p = append_decimal(p, link.attempts);
            p = append_text(p, " pollerr "); p = append_decimal(p, usb_poll_errors);
            p = append_text(p, " last "); p = append_signed(p, usb_poll_last_error);
            p = append_text(p, " recoveries ");
            p = append_decimal(p, link.recoveries);
            *p++ = '\n';
            (void)backlog_write(line, (size_t)(p - line));
            qcom_usb_debug_board_link_note(line, (size_t)(p - line));
        }
        if (!link.seen || link.attempts || link.speed != dwc3_super_speed(native.core)) {
            link.speed = dwc3_super_speed(native.core);
            link_line(link.speed == 5u ? "is 10 Gbit/s" : link.speed == 4u ? "is 5 Gbit/s" : "is 480 Mbit/s or less", link.speed, 0);
        }
        link.seen = 1;
        link.stall_since = 0;
        link.attempts = 0;
        link.beaconing = link.observing = link.detached = link_hold = 0;
        link.usbin_and = 0xffu;
        link.usbin_or = link.usbin_error = 0;
        /* A SuperSpeed link can be up, answer control requests and carry no data (seen on 2026-12-27 after a block reset). Once data has
         * moved before, five seconds without any on a new connection count as lost: once more at SuperSpeed, then at high speed. */
        if (dwc3_data_transfers(native.core)) {
            link.data_seen = 1;
            link.data_since = 0;
            if (dwc3_super_speed(native.core)) link.super_worked = 1;
        } else if (link.data_seen && dwc3_super_speed(native.core)) {
            if (!link.data_since) link.data_since = now;
            else if (now - link.data_since > frequency * LINK_DATA_SECONDS) {
                link.data_since = 0;
                link.dataless++;
                link_line("up but without data, times", link.dataless, 0);
                link.attempts = link.dataless > 1u ? LINK_SUPER_ATTEMPTS + 1u : 3u;
                link_recover_owned(link.attempts);
                link.last_attempt = link.stall_since = counter();
            }
        }
        if (__atomic_exchange_n(&link_lanes_back, 0u, __ATOMIC_ACQ_REL) && !dwc3_super_speed(native.core) &&
            (dwc3_max_speed(native.core) || (link.super_worked && link.dataless < 2u))) {
            /* Losses while the lanes were lent say nothing about SuperSpeed, but enough of them limit the port to high speed (v629). */
            dwc3_unlimit_speed(native.core);
            link.attempts = 2u;                        /* with the core programmed again: a plain reconnect failed (v627) */
            link_line("has its fast lanes back: reconnecting, attempt", link.attempts, 0);
            link_recover_owned(link.attempts);
            link.last_attempt = link.stall_since = counter();
            return;
        }
        /* The mouse and keyboard come and go with a connection. When the port was at high speed already, lending its lanes makes none (seen on
         * v640): once more then. After the end the lanes' own reconnect goes first. */
        if (dwc3_super_speed(native.core) || (dwc3_hid_state(native.core) != 0) == (hid_offered != 0)) {
            link.hid_since = 0;
            link.hid_tried = 0;
        } else if (!link.hid_since) link.hid_since = now;
        else if (!link.hid_tried && now - link.hid_since > frequency * (hid_offered ? 3u : 9u)) {
            link.hid_tried = 1;
            link.attempts = 2u;                        /* a plain one enumerates, but moves no bulk data afterwards (v627, v641) */
            link_line("reconnects for the mouse and keyboard, offered", hid_offered, 0);
            link_recover_owned(link.attempts);
            link.last_attempt = link.stall_since = counter();
            return;
        }
        if (link_test && link_tests < 2u) {
            if (!link.test_since) link.test_since = now;
            else if (now - link.test_since > frequency * link_test) {
                link.test_since = 0;
                link.attempts = link_tests++ ? LINK_SUPER_ATTEMPTS + 1u : 3u;
                link_line("test: dropping it, attempt", link.attempts, 0);
                link_recover_owned(link.attempts);
                link.last_attempt = link.stall_since = counter();
            }
        }
        return;
    }
    if (!link.seen) return;
    if (link.beaconing) { link_beacon_owned(now, frequency); return; }
    if (link.observing) {
        if (frame != link.observe_frame) link.frame_moved = 1;
        if (now - link.observe_at < frequency * LINK_OBSERVE_SECONDS) return;
        link.observing = 0;
        link_beacon_start(now);
        return;
    }
    if (!link_park) {
        const int usbin = qcom_usb_debug_board_vbus();
        const int vbus = usbin < 0 ? -1 : (usbin & (int)LINK_USBIN_PLUGIN) ? 1 : 0;
        if (usbin < 0) link.usbin_error = 1;
        else { link.usbin_and &= (unsigned int)usbin; link.usbin_or |= (unsigned int)usbin; }
        if (vbus == 0) {
            if (!link.detached) {
                QUSB_U32 v = 0;
                link.detached = 1;
                link.detach_seen = 1;
                link_hold = 1;
                link.detached_at = now;
                link.attach_at = 0;
                (void)dwc3_soft_disconnect(native.core);
                (void)physical_read(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, &v);
                (void)physical_write(0, QUSB_DWC3_BASE + USB_HS_PHY_CTRL, v & ~USB_SW_VBUS_MASK);
#ifdef QUD_QSCRATCH_SS_PHY_CTRL_OFFSET
                if (physical_read(0, QUSB_DWC3_BASE + QUD_QSCRATCH_SS_PHY_CTRL_OFFSET, &v))
                    (void)physical_write(0, QUSB_DWC3_BASE + QUD_QSCRATCH_SS_PHY_CTRL_OFFSET, v & ~QUD_QSCRATCH_SS_LANE0_PWR_PRESENT);
#endif
                link_line("detached: vbus off, pull-up and overrides off; frame", frame, 0);
            }
            link.stall_since = 0;
            return;
        }
        if (vbus == 1 && link.detached) {
            uint32_t apsd = 0;
            int done;
            if (!link.attach_at) link.attach_at = now;
            done = qcom_usb_debug_board_apsd(&apsd);
            /* The firmware polls APSD for about 1 s, then assumes SDP. */
            if (done == 0 && now - link.attach_at < frequency * 3u / 2u) return;
            link.detached = 0;
            link_line("attached: apsd status/result/plugin", apsd,
                      (now - link.attach_at) * 1000u / frequency);
            link.attach_at = 0;
            /* The full attach sequence (stage 3): the firmware's controller/PHY re-init, overrides on, core re-init. */
            link.attempts = link.attempts < 3u ? 3u : link.attempts + 1u;
            link.apsd = apsd;
            link.attach_seen = 1;
            link_hold = 0;
            link_recover_owned(link.attempts);
            link.last_attempt = counter();
            link.stall_since = counter();
            if (link_beacon) link_observe_start();
            return;
        }
    }
    if (!link.stall_since) { link.stall_since = now; return; }
    if (now - link.stall_since < frequency * LINK_STALL_SECONDS) return;
    if (link_park) {
        if (!link_parked) {
            static const char parked[] = "QCOM USB LINK lost: parked, pull-up off for good (qcom-usb-link-park)\n";
            link_parked = 1;
            (void)dwc3_soft_disconnect(native.core);
            (void)backlog_write(parked, sizeof(parked) - 1);
        }
        return;
    }
    if (link.attempts >= LINK_ATTEMPTS) return;
    if (link.attempts && now - link.last_attempt < frequency * LINK_RETRY_SECONDS) return;
    link_recover_owned(++link.attempts);
    link.last_attempt = counter();
    /* No cable events from the board (or the attach path never ran): beacon after three plain attempts. */
    if (link_beacon && link.attempts >= 3u) link_observe_start();
}
static uint64_t control_mix(uint64_t value)
{
    value ^= value >> 30;
    value *= UINT64_C(0xbf58476d1ce4e5b9);
    value ^= value >> 27;
    value *= UINT64_C(0x94d049bb133111eb);
    value ^= value >> 31;
    return value;
}
static void control_rotate_session_owned(void)
{
    qcom_usb_shot_cancel();
    uint64_t next = 0;
    unsigned int attempt;
    for (attempt = 0; attempt < 4u; attempt++) {
        usb_control_context.seed += UINT64_C(0x9e3779b97f4a7c15);
        next = control_mix(counter() ^ usb_control_context.seed);
        if (!next) next = UINT64_C(0x53584e55314b4559); /* "SXNU1KEY" */
        if (next != usb_control_context.state.session) break;
    }
    /* A transport generation change must never restart sequence numbering in
     * the same session. The bounded fallback also covers a theoretical mix
     * collision with the previous value. */
    if (next == usb_control_context.state.session)
        next = next == UINT64_MAX ? 1u : next + 1u;
    sxnu_control_state_reset(&usb_control_context.state, next,
                             usb_control_context.state.generation);
    sxnu_control_parser_reset(&usb_control_context.parser);
}
static size_t control_reply_queue(const char *reply, size_t bytes)
{
    uint8_t wire[SXNU_CONTROL_REPLY_BYTES + 1u];
    uint64_t flags;
    int queued = 0;
    if (!reply || !bytes || bytes > SXNU_CONTROL_REPLY_BYTES || !acquire(&flags)) return 0;
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE) {
        backlog_drain_owned();
        if (DWC3_TX_BYTES - dwc3_queued(native.core) >= bytes + 1u) {
            wire[0] = (uint8_t)'\n';
            bytes_copy(wire + 1u, reply, bytes);
            if (dwc3_queue(native.core, wire, bytes + 1u) == bytes + 1u) queued = 1;
        }
    }
    release(flags);
    if (queued) (void)__atomic_add_fetch(&control_reply_count, 1u, __ATOMIC_RELAXED);
    return queued ? bytes : 0;
}
static size_t control_reply_hello(char *reply, size_t capacity,
                                  const struct sxnu_control_frame *frame)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, usb_control_context.state.session, frame->seq,
                                  frame->verb, "OK") ||
        !sxnu_control_writer_text(&writer, " session=") ||
        !sxnu_control_writer_hex(&writer, usb_control_context.state.session,
                                 SXNU_CONTROL_SESSION_HEX) ||
        !sxnu_control_writer_text(&writer, " last_seq=") ||
        !sxnu_control_writer_hex(&writer, usb_control_context.state.last_seq,
                                 SXNU_CONTROL_SEQ_HEX) ||
        !sxnu_control_writer_text(&writer, " control=1")) return 0;
    return sxnu_control_reply_finish(&writer);
}
static size_t control_reply_ping(char *reply, size_t capacity,
                                 const struct sxnu_control_frame *frame,
                                 const struct qcom_usb_debug_status *status)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK") ||
        !sxnu_control_writer_text(&writer, " rx=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_pending) ||
        !sxnu_control_writer_text(&writer, " rxo=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_overflow) ||
        !sxnu_control_writer_text(&writer, " tx=") ||
        !sxnu_control_writer_decimal(&writer, status->transport_pending) ||
        !sxnu_control_writer_text(&writer, " poll=") ||
        !sxnu_control_writer_decimal(&writer, status->poll_calls)) return 0;
    return sxnu_control_reply_finish(&writer);
}
static size_t control_reply_status(char *reply, size_t capacity,
                                   const struct sxnu_control_frame *frame,
                                   const struct qcom_usb_debug_status *status)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK") ||
        !sxnu_control_writer_text(&writer, " usb=") ||
        !sxnu_control_writer_decimal(&writer, status->phase) ||
        !sxnu_control_writer_text(&writer, " er=") ||
        !sxnu_control_writer_decimal(&writer, status->error) ||
        !sxnu_control_writer_text(&writer, " rx=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_pending) ||
        !sxnu_control_writer_text(&writer, " rxo=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_overflow) ||
        !sxnu_control_writer_text(&writer, " tx=") ||
        !sxnu_control_writer_decimal(&writer, status->transport_pending) ||
        !sxnu_control_writer_text(&writer, " bp=") ||
        !sxnu_control_writer_decimal(&writer, status->buffer_pending) ||
        !sxnu_control_writer_text(&writer, " bo=") ||
        !sxnu_control_writer_decimal(&writer, status->buffer_overflow) ||
        !sxnu_control_writer_text(&writer, " poll=") ||
        !sxnu_control_writer_decimal(&writer, status->poll_calls) ||
        !sxnu_control_writer_text(&writer, " ev=") ||
        !sxnu_control_writer_decimal(&writer, status->last_poll_events) ||
        !sxnu_control_writer_text(&writer, " gen=") ||
        !sxnu_control_writer_decimal(&writer, status->rx_generation) ||
        !sxnu_control_writer_text(&writer, " rej=") ||
        !sxnu_control_writer_decimal(&writer, status->control_rejected)) return 0;
    return sxnu_control_reply_finish(&writer);
}
static size_t control_reply_reboot(char *reply, size_t capacity,
                                   const struct sxnu_control_frame *frame,
                                   const char *status, const char *reason)
{
    struct sxnu_control_writer writer;
    sxnu_control_writer_init(&writer, reply, capacity);
    if (!sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, status) ||
        !sxnu_control_writer_text(&writer, " state=") ||
        !sxnu_control_writer_text(&writer, reason)) return 0;
    return sxnu_control_reply_finish(&writer);
}
static qcom_usb_pointer_handler control_pointer_handler;
int qcom_usb_debug_register_pointer(qcom_usb_pointer_handler handler)
{
    qcom_usb_pointer_handler expected = 0;
    return handler && __atomic_compare_exchange_n(&control_pointer_handler, &expected, handler, 0,
                                                  __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
static qcom_usb_frame_handler control_frame_handler;
int qcom_usb_debug_register_frame(qcom_usb_frame_handler handler)
{
    qcom_usb_frame_handler expected = 0;
    return handler && __atomic_compare_exchange_n(&control_frame_handler, &expected, handler, 0,
                                                  __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
static void control_handle_frame(const struct sxnu_control_frame *frame,
                                 const struct qcom_usb_debug_status *status,
                                 uint32_t generation)
{
    enum sxnu_control_verb accepted = sxnu_control_accept(&usb_control_context.state, frame);
    char reply[SXNU_CONTROL_REPLY_BYTES];
    size_t reply_bytes = 0;
    int queued = 0;
    int reboot_accepted = 0;
    size_t shot_bytes = 0;

    if (accepted == SXNU_CONTROL_VERB_INVALID) {
        (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        return;
    }
    switch (accepted) {
    case SXNU_CONTROL_VERB_HELLO:
        reply_bytes = control_reply_hello(reply, sizeof(reply), frame);
        break;
    case SXNU_CONTROL_VERB_PING:
        reply_bytes = control_reply_ping(reply, sizeof(reply), frame, status);
        break;
    case SXNU_CONTROL_VERB_STATUS:
        reply_bytes = control_reply_status(reply, sizeof(reply), frame, status);
        break;
    case SXNU_CONTROL_VERB_SCREENSHOT: {
        struct qcom_usb_screenshot_info info;
        struct sxnu_control_writer writer;
        int result = __atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ?
                     -3 : qcom_usb_shot_capture(frame->seq);
        if (result != 1 || !qcom_usb_shot_info(&info)) {
            reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, "ERR",
                result == -1 ? "unavailable" : result == -3 ? "busy" : "capture-failed");
            break;
        }
        sxnu_control_writer_init(&writer, reply, sizeof(reply));
        (void)sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK");
        (void)sxnu_control_writer_text(&writer, " state=ready width=");
        (void)sxnu_control_writer_decimal(&writer, info.width);
        (void)sxnu_control_writer_text(&writer, " height=");
        (void)sxnu_control_writer_decimal(&writer, info.height);
        (void)sxnu_control_writer_text(&writer, " bytes=");
        (void)sxnu_control_writer_decimal(&writer, info.bytes);
        (void)sxnu_control_writer_text(&writer, " encoded=");
        (void)sxnu_control_writer_decimal(&writer, info.encoded_bytes);
        (void)sxnu_control_writer_text(&writer, " crc32=");
        (void)sxnu_control_writer_hex(&writer, info.crc32, 8);
        (void)sxnu_control_writer_text(&writer, " frame=");
        (void)sxnu_control_writer_decimal(&writer, info.frame);
        (void)sxnu_control_writer_text(&writer, info.rle ? " encoding=rle" : " encoding=rgb");
        reply_bytes = sxnu_control_reply_finish(&writer);
        break;
    }
    case SXNU_CONTROL_VERB_SHOTNEXT: {
        struct qcom_usb_screenshot_info info;
        struct sxnu_control_writer writer;
        uint8_t chunk[QUD_SCREENSHOT_CHUNK];
        uint32_t offset;
        if (!qcom_usb_shot_info(&info)) {
            reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, "ERR", "noimage");
            break;
        }
        shot_bytes = qcom_usb_shot_peek(chunk, sizeof(chunk), &offset);
        if (!shot_bytes) {
            reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, "ERR", "done");
            break;
        }
        sxnu_control_writer_init(&writer, reply, sizeof(reply));
        (void)sxnu_control_reply_start(&writer, frame->session, frame->seq, frame->verb, "OK");
        (void)sxnu_control_writer_text(&writer, " state=data frame=");
        (void)sxnu_control_writer_decimal(&writer, info.frame);
        (void)sxnu_control_writer_text(&writer, " offset=");
        (void)sxnu_control_writer_decimal(&writer, offset);
        (void)sxnu_control_writer_text(&writer, " data=");
        for (size_t i = 0; i < shot_bytes; ++i)
            (void)sxnu_control_writer_hex(&writer, chunk[i], 2);
        reply_bytes = sxnu_control_reply_finish(&writer);
        break;
    }
    case SXNU_CONTROL_VERB_POINTER: {
        const qcom_usb_pointer_handler handler = __atomic_load_n(&control_pointer_handler, __ATOMIC_ACQUIRE);
        const int result = handler ? handler(frame->argument) : -1;
        reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, result > 0 ? "OK" : "ERR",
            result > 0 ? "queued" : result < 0 ? "unavailable" : "busy");
        break;
    }
    case SXNU_CONTROL_VERB_FRAME: {
        const qcom_usb_frame_handler handler = __atomic_load_n(&control_frame_handler, __ATOMIC_ACQUIRE);
        const int result = handler ? handler(frame->argument) : -1;
        reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, result > 0 ? "OK" : "ERR",
            result > 0 ? "queued" : result < 0 ? "unavailable" : "busy");
        break;
    }
    case SXNU_CONTROL_VERB_REBOOT:
        if (!__atomic_load_n(&control_hook_owned, __ATOMIC_ACQUIRE))
            reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, "ERR", "nohook");
        else if (__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ||
                 __atomic_load_n(&control_reboot_taken, __ATOMIC_ACQUIRE))
            reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, "ERR", "busy");
        else {
            reply_bytes = control_reply_reboot(reply, sizeof(reply), frame, "OK", "queued");
            reboot_accepted = 1;
        }
        break;
    default:
        return;
    }
    if (!reply_bytes) {
        (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        return;
    }
    queued = control_reply_queue(reply, reply_bytes) == reply_bytes;
    if (!queued || !sxnu_control_commit(&usb_control_context.state, frame, accepted)) {
        (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        return;
    }
    if (shot_bytes) (void)qcom_usb_shot_commit(shot_bytes);
    if (accepted == SXNU_CONTROL_VERB_REBOOT && reboot_accepted) {
        qcom_usb_shot_cancel();
        __atomic_store_n(&control_reboot_seq, frame->seq, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_session, frame->session, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_generation, generation, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_taken, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_armed, 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&control_reboot_requested, 1u, __ATOMIC_RELEASE);
    }
}
static void control_service(const uint8_t *bytes, size_t count, uint32_t generation,
                            const struct qcom_usb_debug_status *status)
{
    size_t i;
    if (!__atomic_load_n(&control_enabled, __ATOMIC_ACQUIRE)) return;
    if (generation != usb_control_context.state.generation) {
        usb_control_context.state.generation = generation;
        control_rotate_session_owned();
    }
    for (i = 0; i < count; i++) {
        char line[SXNU_CONTROL_FRAME_BYTES];
        size_t line_bytes = 0;
        int complete = sxnu_control_parser_feed(&usb_control_context.parser, bytes[i], line,
                                                 sizeof(line), &line_bytes);
        if (complete > 0) {
            struct sxnu_control_frame frame;
            if (sxnu_control_parse(line, line_bytes, &frame))
                control_handle_frame(&frame, status, generation);
            else
                (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        } else if (complete < 0) {
            (void)__atomic_add_fetch(&control_rejected, 1u, __ATOMIC_RELAXED);
        }
    }
}
int qcom_usb_debug_control_start(void)
{
    uint64_t flags;
    unsigned int expected = 0;
    int (*halt_expected)(unsigned int) = 0;
    int installed;
    if (!__atomic_compare_exchange_n(&control_started, &expected, 1u, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return __atomic_load_n(&control_started, __ATOMIC_ACQUIRE) == 2u;
    if (!acquire(&flags)) {
        __atomic_store_n(&control_started, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) {
        release(flags);
        __atomic_store_n(&control_started, 0u, __ATOMIC_RELEASE);
        return 0;
    }
    usb_control_context.seed = counter() ^
                               ((uint64_t)native.status.counter_frequency << 32) ^
                               UINT64_C(0x53584e554354524c);
    usb_control_context.state.generation = dwc3_rx_generation(native.core);
    control_rotate_session_owned();
    release(flags);
    installed = QUD_PSCI_SMC_RESET &&
                __atomic_compare_exchange_n(&PE_halt_restart, &halt_expected,
                  qcom_usb_control_halt_restart, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    __atomic_store_n(&control_hook_owned, installed ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&control_enabled, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&control_started, 2u, __ATOMIC_RELEASE);
    return 1;
}
int qcom_usb_debug_control_take_reboot(void)
{
    unsigned int expected = 0;
    unsigned int claimed;
    if (!__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE)) return 0;
    if (!__atomic_compare_exchange_n(&control_reboot_taken, &expected, 1u, 0,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return 0;
    if (__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE)) return 1;
    /* A concurrent failure cleared the request after the initial load. Release
     * our now-empty claim so a later acknowledged REBOOT is not left busy. */
    claimed = 1u;
    (void)__atomic_compare_exchange_n(&control_reboot_taken, &claimed, 0u, 0,
                                      __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    return 0;
}
int qcom_usb_debug_control_arm_reboot(void)
{
    uint64_t flags;
    uint32_t generation;
    int armed = 0;
    if (!__atomic_load_n(&control_hook_owned, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&control_reboot_requested, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&control_reboot_taken, __ATOMIC_ACQUIRE) || !acquire(&flags)) return 0;
    generation = __atomic_load_n(&control_reboot_generation, __ATOMIC_ACQUIRE);
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE && native.core_initialized &&
        dwc3_ready(native.core) && dwc3_rx_generation(native.core) == generation) {
        __atomic_store_n(&control_reboot_armed, 1u, __ATOMIC_RELEASE);
        armed = 1;
    }
    release(flags);
    return armed;
}
void qcom_usb_debug_control_reboot_failed(int result)
{
    struct sxnu_control_frame frame;
    struct sxnu_control_writer writer;
    char reply[SXNU_CONTROL_REPLY_BYTES];
    unsigned int requested;
    requested = __atomic_exchange_n(&control_reboot_requested, 0u, __ATOMIC_ACQ_REL);
    __atomic_store_n(&control_reboot_taken, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&control_reboot_armed, 0u, __ATOMIC_RELEASE);
    if (!requested) return;
    (void)__atomic_add_fetch(&control_failures, 1u, __ATOMIC_RELAXED);
    frame.session = __atomic_load_n(&control_reboot_session, __ATOMIC_RELAXED);
    frame.seq = __atomic_load_n(&control_reboot_seq, __ATOMIC_RELAXED);
    frame.verb = SXNU_CONTROL_VERB_REBOOT;
    frame.crc = 0;
    sxnu_control_writer_init(&writer, reply, sizeof(reply));
    if (sxnu_control_reply_start(&writer, frame.session, frame.seq, frame.verb, "ERR") &&
        sxnu_control_writer_text(&writer, " state=reboot result=") &&
        sxnu_control_writer_signed(&writer, result)) {
        size_t bytes = sxnu_control_reply_finish(&writer);
        if (bytes) (void)control_reply_queue(reply, bytes);
    }
}
int qcom_usb_debug_wait_drained(unsigned int timeout_ms)
{
    uint64_t start, ticks;
    if (timeout_ms > 10000u) timeout_ms = 10000u;
    if (!timeout_ms || !native.status.counter_frequency) return 0;
    start = counter();
    ticks = native.status.counter_frequency * timeout_ms / 1000u;
    for (;;) {
        uint64_t flags;
        int pending;
        if (!acquire(&flags)) return 0;
        if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !poll_owned()) {
            release(flags);
            return 0;
        }
        buffer_status_owned();
        pending = native.status.buffer_pending != 0 || native.status.transport_pending != 0;
        release(flags);
        if (!pending) return 1;
        if (counter() - start >= ticks) return 0;
        delay_us(0, 1000);
    }
}
size_t qcom_usb_debug_write(const void *bytes, size_t count)
{
    uint64_t flags;
    size_t accepted = 0;
    if (!bytes || !count || native.status.phase == QCOM_USB_DEBUG_DISABLED ||
        native.status.phase == QCOM_USB_DEBUG_STOPPED) return 0;
    /* Recovery. poll_owned() latches IO_FAILED and nothing else clears it, so a single failed
     * DWC3 poll silences the console for the rest of the boot while the machine keeps running:
     * measured 2026-10-28, silence at t=35 s in one boot and t=110 s in another, with the home
     * screen still appearing after both. That turned every later diagnosis into guesswork.
     * Retry one poll at a bounded interval; poll_owned() puts the phase back to ACTIVE itself
     * when the controller answers again. */
    if (native.status.phase == QCOM_USB_DEBUG_IO_FAILED) {
        static uint32_t recover_budget;
        if (++recover_budget >= 256u) {
            recover_budget = 0;
            if (acquire(&flags)) {
                native.status.io_failed = 0;
                native.status.phase = QCOM_USB_DEBUG_ACTIVE;
                (void)poll_owned();
                release(flags);
            }
        }
    }
    accepted = backlog_write(bytes, count);
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !acquire(&flags)) return accepted;
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE) {
        (void)poll_owned();
        /* Explicit diagnostic mode uses a 1ms flush window for a ready host so
         * the last character remains observable if a later kernel path
         * stops servicing USB. One bounded core operation may extend it.
         * No-host and normal mode remain nonblocking. */
        if (usb_diag_enabled && native.status.phase == QCOM_USB_DEBUG_ACTIVE && dwc3_ready(native.core)) {
            uint64_t start = counter();
            unsigned int attempts = 128u;
            while (attempts-- && (dwc3_queued(native.core) || soc_usb_buffer_pending(&usb_log_buffer)) &&
                   counter() - start < native.status.counter_frequency / 1000u) {
                if (!poll_owned()) break;
                delay_us(0, 10);
            }
        }
    }
    release(flags); return accepted;
}
void qcom_usb_debug_putc(char c) { (void)qcom_usb_debug_write(&c, 1); }
/* Backlog only: no controller poll, no delay, no lock beyond the local IRQ mask that
 * backlog_write already takes. A kernel path that holds the name cache or vnode locks
 * cannot use qcom_usb_debug_write, because in the ACTIVE phase that also polls the
 * controller and can spin for a millisecond, which stalls every lookup behind it. */
size_t qcom_usb_debug_enqueue(const void *bytes, size_t count)
{
    if (!bytes || !count) return 0;
    if (native.status.phase == QCOM_USB_DEBUG_DISABLED ||
        native.status.phase == QCOM_USB_DEBUG_STOPPED) return 0;
    return backlog_write(bytes, count);
}
void qcom_usb_debug_poll(void)
{
    uint64_t flags;
    uint8_t control_bytes[SXNU_CONTROL_WORK_BYTES];
    struct qcom_usb_debug_status control_status = {0};
    uint32_t generation = 0;
    size_t control_bytes_count = 0;
    int observed = 0;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !acquire(&flags)) return;
    (void)poll_owned();
    hid_owned();
    if (!pad_owned()) link_watch_owned();
    if (__atomic_load_n(&control_enabled, __ATOMIC_ACQUIRE) &&
        native.status.phase == QCOM_USB_DEBUG_ACTIVE) {
        buffer_status_owned();
        bytes_copy(&control_status, &native.status, sizeof(control_status));
        generation = dwc3_rx_generation(native.core);
        control_bytes_count = dwc3_read(native.core, control_bytes,
                                            sizeof(control_bytes));
        observed = 1;
    }
    release(flags);
    if (observed)
        control_service(control_bytes, control_bytes_count, generation, &control_status);
}
void qcom_usb_debug_panic_prepare(void)
{
    /* An early panic can stall in platform/debugger handling before the final
     * spin hook. Diagnose PREPARING before entering those paths. */
    if (usb_diag_enabled && (native.status.phase == QCOM_USB_DEBUG_PREPARING ||
        (native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED && usb_diag_checkpoint)))
        diag_reset(100u + 2u * usb_diag_checkpoint);
}
void qcom_usb_debug_panic_drain(void)
{
    static const char end[] = "\nQCOM PANIC END\n";
    uint64_t flags, now;
    unsigned int iterations = 200000u, marker_queued = 0, announced = 0;
    char announcement[192];
    size_t announcement_bytes;
    if (usb_diag_enabled && (native.status.phase == QCOM_USB_DEBUG_PREPARING ||
        (native.status.phase == QCOM_USB_DEBUG_NOT_INITIALIZED && usb_diag_checkpoint)))
        diag_reset(100u + 2u * usb_diag_checkpoint);
    /* panic_spin_forever can precede CPU-data initialization. Inactive USB
     * must not call cpu_number(), touch MMIO or acquire a guard in that case. */
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) return;
    acquire_panic(&flags);
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) goto out;
    {
        char *p = append_text(announcement, "\nQCOM USB PANIC pending_at_start=");
        p = append_decimal(p, soc_usb_buffer_pending(&usb_log_buffer) + dwc3_queued(native.core));
        p = append_text(p, " dropped_at_start=");
        p = append_decimal(p, soc_usb_buffer_dropped(&usb_log_buffer) + dwc3_dropped(native.core));
        p = append_text(p, " buffer_capacity=");
        p = append_decimal(p, sizeof(usb_log_bytes));
        *p++ = '\n';
        announcement_bytes = (size_t)(p - announcement);
    }
    now = counter();
    native.deadline = now + native.status.counter_frequency * 2u;
    if (native.deadline < now) goto out;
    native.deadline_expired = 0; native.deadline_active = 1;
    while (iterations-- && !deadline_expired()) {
        if (!announced && DWC3_TX_BYTES - dwc3_queued(native.core) >= announcement_bytes)
            announced = dwc3_queue(native.core, announcement, announcement_bytes) == announcement_bytes;
        /* End marker follows all queued bytes, and appears only after there
         * is room for the entire marker. Never partially queue it. */
        if (announced && !marker_queued && dwc3_queued(native.core) == 0 &&
            soc_usb_buffer_pending(&usb_log_buffer) == 0) {
            char text[160];
            size_t bytes = loss_record(text, 1);
            (void)dwc3_queue(native.core, text, bytes);
            marker_queued = dwc3_queue(native.core, end, sizeof(end) - 1) == sizeof(end) - 1;
        }
        if (!poll_owned()) break;
        if (marker_queued && dwc3_queued(native.core) == 0 &&
            soc_usb_buffer_pending(&usb_log_buffer) == 0) break;
        delay_us(0, 10);
    }
    native.deadline_active = 0;
    if (native.deadline_expired) {
        native.status.error = QCOM_USB_DEBUG_DEADLINE_EXPIRED;
        if (native.status.io_failed) native.status.phase = QCOM_USB_DEBUG_IO_FAILED;
    }
out:
    buffer_status_owned();
    release(flags);
    if (usb_diag_enabled) diag_reset(10);
}
int qcom_usb_debug_stop(void)
{
    uint64_t flags;
    int ret = 0;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE && native.status.phase != QCOM_USB_DEBUG_IO_FAILED &&
        !native.lease.active && !native.status.vbus_owned && !native.status.phy_owned) return 0;
    if (native.status.stop_failed) return 0;
    if (!acquire(&flags)) return 0;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE && native.status.phase != QCOM_USB_DEBUG_IO_FAILED &&
        !native.lease.active && !native.status.vbus_owned && !native.status.phy_owned)
        goto out;
    native.deadline_active = 0;
    if ((native.core_initialized && dwc3_stop(native.core)) ||
        (!native.core_initialized && !halt_inherited())) {
        native.status.stop_failed = 1;
        fail(QCOM_USB_DEBUG_HALT_TIMEOUT, 0); goto out;
    }
    if (!restore_vbus() || !restore_lease() || !restore_phy()) { fail(QCOM_USB_DEBUG_RESTORE_FAILED, 0); goto out; }
    native.status.phase = QCOM_USB_DEBUG_STOPPED; ret = 1;
out:
    release(flags); return ret;
}
void qcom_usb_debug_get_status(struct qcom_usb_debug_status *status)
{
    uint64_t flags;
    if (!status || !acquire(&flags)) return;
    buffer_status_owned();
    bytes_copy(status, &native.status, sizeof(*status)); release(flags);
}

/* ---- UXBK block bridge transport ------------------------------------------------------------------------------ */
static uint64_t block_iova;
int qcom_usb_block_supported(void)
{
    struct dwc3_vendor_status vendor;
    uint64_t flags;
    int supported = 0;
    if (!QUD_USB_BLOCK || native.status.phase != QCOM_USB_DEBUG_ACTIVE || !acquire(&flags)) return 0;
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE && native.core_initialized) {
        dwc3_vendor_status(native.core, &vendor);
        supported = vendor.state == DWC3_VENDOR_ON;
    }
    release(flags);
    return supported;
}
int qcom_usb_block_attach(void *cpu, const uint64_t *pages, uint32_t count, uint64_t *iova)
{
    uint64_t flags;
    struct dwc3_vendor_status vendor;
    QUSB_DOMAIN_RESULT result;
    int ret = QCOM_USB_BLOCK_EDOWN;
    if (!QUD_USB_BLOCK || !cpu || ((uintptr_t)cpu & (PAGE_BYTES - 1u)) || !pages || !count ||
        count > QCOM_USB_BLOCK_MAX_PAGES || !iova) return QCOM_USB_BLOCK_EINVAL;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) return QCOM_USB_BLOCK_EDOWN;
    if (!acquire(&flags)) return QCOM_USB_BLOCK_EBUSY;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE || !native.core_initialized || !native.lease.active) goto out;
    dwc3_vendor_status(native.core, &vendor);
    if (vendor.state != DWC3_VENDOR_ON) goto out;
    if (block_cpu) { ret = QCOM_USB_BLOCK_EINVAL; goto out; }
    /* The domain refuses pages that alias the arena or the tables, leaves already used, a lease that is not live
     * and addresses above the SMMU's output size; it cleans the table and syncs the ASID's TLB before returning. */
    result = QcomUsbDomainMapPages(&native.domain_platform, &native.lease, usb_tables, QCOM_USB_BLOCK_FIRST_PAGE,
                                   pages, count);
    native.status.block_map_result = (uint32_t)result;
    if (result != QusbDomainOkay || native.status.io_failed) { ret = QCOM_USB_BLOCK_EIO; goto out; }
    block_iova = QUSB_DOMAIN_IOVA + (uint64_t)PAGE_BYTES * QCOM_USB_BLOCK_FIRST_PAGE;
    block_bytes = (size_t)count * PAGE_BYTES;
    __atomic_store_n(&block_cpu, (uint8_t *)cpu, __ATOMIC_RELEASE);
    native.status.block_pages = count;
    native.status.block_iova = block_iova;
    *iova = block_iova;
    ret = 0;
out:
    release(flags);
    return ret;
}
static int block_range(uint32_t offset, uint32_t bytes)
{
    return block_cpu && bytes && !(offset & 63u) && offset < block_bytes && bytes <= block_bytes - offset;
}
int qcom_usb_block_post(uint32_t request_offset, uint32_t request_bytes,
                        uint32_t response_offset, uint32_t response_bytes)
{
    uint64_t flags;
    int ret = QCOM_USB_BLOCK_EDOWN, r;
    /* request_bytes 0 re-arms only the response (after a stale answer was dropped). */
    if (!QUD_USB_BLOCK || (request_bytes && !block_range(request_offset, request_bytes)) ||
        !block_range(response_offset, response_bytes) ||
        (request_bytes && request_offset < response_offset + response_bytes &&
         response_offset < request_offset + request_bytes))
        return QCOM_USB_BLOCK_EINVAL;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) return QCOM_USB_BLOCK_EDOWN;
    if (!acquire(&flags)) return QCOM_USB_BLOCK_EBUSY;
    if (native.status.phase != QCOM_USB_DEBUG_ACTIVE) goto out;
    /* Response first: the host can only answer a request it has seen, so OUT is always armed in time. */
    r = dwc3_vendor_submit(native.core, 0, block_cpu + response_offset, block_iova + response_offset, response_bytes);
    if (r) { ret = r == -1 ? QCOM_USB_BLOCK_EDOWN : QCOM_USB_BLOCK_EIO; goto out; }
    r = request_bytes ? dwc3_vendor_submit(native.core, 1, block_cpu + request_offset, block_iova + request_offset,
                                           request_bytes) : 0;
    if (r) {
        (void)dwc3_vendor_cancel(native.core, 0);
        ret = r == -1 ? QCOM_USB_BLOCK_EDOWN : QCOM_USB_BLOCK_EIO; goto out;
    }
    ret = 0;
out:
    if (native.status.io_failed) ret = QCOM_USB_BLOCK_EIO;
    release(flags);
    return ret;
}
int qcom_usb_block_progress(struct qcom_usb_block_progress *progress)
{
    uint64_t flags;
    struct dwc3_vendor_status vendor;
    if (!progress) return QCOM_USB_BLOCK_EINVAL;
    bytes_zero(progress, sizeof(*progress));
    progress->phase = native.status.phase;
    if (!QUD_USB_BLOCK || native.status.phase != QCOM_USB_DEBUG_ACTIVE) return QCOM_USB_BLOCK_EDOWN;
    if (!acquire(&flags)) return QCOM_USB_BLOCK_EBUSY;
    /* Up to 32 events: a block exchange completes two transfers and may follow control and console traffic. */
    (void)poll_owned_budget(32);
    progress->phase = native.status.phase;
    if (native.core_initialized) {
        dwc3_vendor_status(native.core, &vendor);
        progress->vendor_state = vendor.state; progress->configured = vendor.configured;
        progress->generation = vendor.generation; progress->attached = block_cpu != 0;
        progress->in_active = vendor.in_active; progress->out_active = vendor.out_active;
        progress->in_done = vendor.in_done; progress->out_done = vendor.out_done;
        progress->in_actual = vendor.in_actual; progress->out_actual = vendor.out_actual;
        progress->in_result = vendor.in_result; progress->out_result = vendor.out_result;
    }
    release(flags);
    return progress->phase == QCOM_USB_DEBUG_ACTIVE ? 0 : QCOM_USB_BLOCK_EDOWN;
}
int qcom_usb_block_cancel(void)
{
    uint64_t flags;
    int ret = 0;
    if (!QUD_USB_BLOCK || native.status.phase != QCOM_USB_DEBUG_ACTIVE) return QCOM_USB_BLOCK_EDOWN;
    if (!acquire(&flags)) return QCOM_USB_BLOCK_EBUSY;
    if (native.status.phase == QCOM_USB_DEBUG_ACTIVE && native.core_initialized &&
        (dwc3_vendor_cancel(native.core, 1) || dwc3_vendor_cancel(native.core, 0)))
        ret = QCOM_USB_BLOCK_EIO;
    release(flags);
    return ret;
}
#ifdef QUD_SMALL_CODE
#pragma clang attribute pop
#endif
