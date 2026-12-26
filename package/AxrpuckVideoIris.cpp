// SPDX-License-Identifier: BSD-2-Clause-Patent
// What the QcomIris driver asks of its board, for the puck (steps 4 to 7 of boot argument vpu; AxrpuckVideo.cpp has the first three, all power
// and the argument). After UniXNU-sheng's VideoProbe.cpp (BSD-2-Clause-Patent, the UniXNU contributors).
//
//   vpu=34       the VPU's address space (one SMMU bank for its two unprotected streams), the message queues, the interrupt, the threads;
//                the VPU stays off
//   vpu=75       its firmware: loaded, started, asked for its version, shut down
//   vpu=76       the same with a suspend and a resume between
//   vpu=77       VideoToolbox's paravirtualized codecs: AppleVideoToolboxParavirtualizationDriver appears and videocodecd uses it. The
//                firmware is loaded when a program opens the first codec.
//   vpu-log=1    the firmware's error and warning messages in the log
//
// This file is ours, but it is compiled against QcomIris, whose core is GPL-2.0-only: a kernel with it is for the puck's owner and is not
// passed on. It is built only when AXRPUCK_IRIS names a checkout (scripts/axrpuck_video.py).
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckSmmu.h"
#include "AxrpuckVideo.h"
#include "QcomIrisDevice.h"
extern "C" {
#include "ArmSmmu4KLive.h"
#include "QcomIrisMmu.h"
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);
int armcpu_spi_mask(uint32_t, bool);
int vt_paravirt_attach(void);
}
static_assert(NIOBE_VPU_BASE == QCOM_IRIS_BASE && NIOBE_VPU_BYTES == QCOM_IRIS_SIZE && NIOBE_VPU_SPI == QCOM_IRIS_SPI &&
              NIOBE_VPU_PAS == QCOM_IRIS_PAS_ID, "the driver's SM8550 constants hold on niobe");

namespace {
constexpr uint32_t kIntid = 32 + NIOBE_VPU_SPI;
constexpr unsigned kPollBudget = 1000;
constexpr unsigned kRestarts = 5;   // of a firmware that failed, for each boot

void barrier() {__asm__ volatile("dsb sy" ::: "memory");}
uint64_t nowMs() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}
void cleanToPoc(const volatile void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15), end = reinterpret_cast<uintptr_t>(start) + length;
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1); a < end; a += line) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    barrier();
}

// ---- pages of the translation tables, sorted by physical address ----
struct TablePages {
    struct Page {uint64_t physical; volatile uint64_t *mapping; IOBufferMemoryDescriptor *memory;};
    Page *pages;
    size_t count, capacity;
    uint64_t limit;
    ArmSmmu4KTablePages provider;
    size_t lowerBound(uint64_t physical) const {
        size_t low = 0, high = count;
        while (low < high) {
            const size_t middle = low + (high - low) / 2;
            if (pages[middle].physical < physical) low = middle + 1;
            else high = middle;
        }
        return low;
    }
    static int allocate(void *cookie, uint64_t *physical, volatile uint64_t **mapping) {
        auto *self = static_cast<TablePages *>(cookie);
        if (self->count == self->capacity) {
            const size_t size = self->capacity ? self->capacity * 2 : 64;
            Page *made = IONewData(Page, size);
            if (!made) return 1;
            if (self->count) memcpy(made, self->pages, sizeof(Page) * self->count);
            if (self->pages) IODeleteData(self->pages, Page, self->capacity);
            self->pages = made;
            self->capacity = size;
        }
        IOBufferMemoryDescriptor *page = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous), 4096,
            (self->limit - 1) & ~UINT64_C(4095));
        if (!page) return 1;
        if (page->prepare() != kIOReturnSuccess) {page->release(); return 1;}
        IOByteCount length = 0;
        const addr64_t at = page->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
        void *va = page->getBytesNoCopy();
        if (!at || (at & 4095) || at >= self->limit || length < 4096 || !va) {page->complete(); page->release(); return 1;}
        bzero(va, 4096);
        cleanToPoc(va, 4096);
        const size_t i = self->lowerBound(at);
        memmove(self->pages + i + 1, self->pages + i, sizeof(Page) * (self->count - i));
        self->pages[i] = {at, static_cast<volatile uint64_t *>(va), page};
        ++self->count;
        *physical = at;
        *mapping = static_cast<volatile uint64_t *>(va);
        return 0;
    }
    static volatile uint64_t *find(void *cookie, uint64_t physical) {
        auto *self = static_cast<TablePages *>(cookie);
        const size_t i = self->lowerBound(physical);
        return i < self->count && self->pages[i].physical == physical ? self->pages[i].mapping : nullptr;
    }
    static int overlaps(void *cookie, uint64_t physical, uint64_t bytes) {
        auto *self = static_cast<TablePages *>(cookie);
        if (!bytes || !self->count) return 0;
        const size_t i = self->lowerBound(physical > 4095 ? physical - 4095 : 0);
        return i < self->count && self->pages[i].physical < physical + bytes;
    }
};
int publishTable(void *, volatile uint64_t *page, size_t bytes) {cleanToPoc(page, bytes); return 0;}   // the kit's walks do not snoop

struct Video {
    volatile uint8_t *vpu;
    IOLock *lock;
    IOSimpleLock *irqLock;
    qcom_iris_core core;
    qcom_iris_vpu_io io;
    qcom_iris_mmu mmu;
    AxrpuckSmmuShared bank;
    TablePages tables;
    QcomIrisBuffer queues;
    bool ready, initSignalled;
    unsigned irqDepth, interrupts, suspends, restarts;
    bool mayRestart;   // not in the firmware's tests: one try there
    uint32_t irqPending, workPending;
    uint64_t suspendAt, recoveryAt;   // 0: none
};
Video *v;   // on the heap: the kernel's data segment has no room for it

// ---- registers ----
uint32_t vpuRead(void *, uint32_t at) {return *reinterpret_cast<volatile uint32_t *>(v->vpu + at);}
void vpuWrite(void *, uint32_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(v->vpu + at) = value; barrier();}
void delayUs(void *, unsigned us) {IODelay(us);}
template <typename T> int kitRead(void *cookie, size_t at, T *value) {
    const auto *s = static_cast<const AxrpuckSmmuShared *>(cookie);
    if (at + sizeof(T) > s->bytes || (at & (sizeof(T) - 1))) return 1;
    *value = *reinterpret_cast<volatile T *>(s->va + at);
    return 0;
}
template <typename T> int kitWrite(void *cookie, size_t at, T value) {
    const auto *s = static_cast<const AxrpuckSmmuShared *>(cookie);
    if (at + sizeof(T) > s->bytes || (at & (sizeof(T) - 1))) return 1;
    *reinterpret_cast<volatile T *>(s->va + at) = value;
    barrier();
    return 0;
}
int kitBarrier(void *) {barrier(); return 0;}

// ---- the core's platform operations, with the lock held ----
int powerOnController(void *) {const int rc = axrpuck_video_votes(); return rc ? rc : axrpuck_video_controller(true);}
int powerOnHardware(void *) {return axrpuck_video_core(true);}
int setHwmode(void *) {return axrpuck_video_handover();}
void powerOffHardware(void *) {(void)axrpuck_video_core(false);}
void powerOffController(void *) {(void)axrpuck_video_controller(false);}
int loadFirmware(void *) {
    if (!axrpuck_video_allowed(AXRPUCK_VPU_ALLOW_FIRMWARE)) {
        printf("axrpuck vpu: would load %s as PAS %u into %#llx; not allowed (vpu=4x)\n", kAxrpuckVideoFirmware, NIOBE_VPU_PAS, NIOBE_VPU_REGION);
        return -EPERM;
    }
    int rc = axrpuck_pas_load(kAxrpuckVideoFirmware, NIOBE_VPU_PAS, NIOBE_VPU_REGION, NIOBE_VPU_REGION_BYTES);
    if (rc) return rc > 0 ? -rc : rc;
    // The split of the VPU's bus addresses that msm_vidc gives on niobe: protected content below 0x25800000.
    rc = axrpuck_scm_video_memory(0, 0x25800000, 0x01000000, 0x24800000);
    if (rc) axrpuck_pas_shutdown(NIOBE_VPU_PAS);
    return rc;
}
void unloadFirmware(void *) {axrpuck_pas_shutdown(NIOBE_VPU_PAS);}
int setRemoteState(void *, bool resume) {return axrpuck_scm_video_state(resume);}

// The line's disable depth: masked while above zero.
void irqDepth(int change) {
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(v->irqLock);
    const unsigned before = v->irqDepth;
    v->irqDepth = change > 0 ? before + 1 : before ? before - 1 : 0;
    if (!before != !v->irqDepth) armcpu_spi_mask(kIntid, v->irqDepth != 0);
    IOSimpleLockUnlockEnableInterrupt(v->irqLock, state);
}
void enableIrq(void *) {irqDepth(-1);}
void disableIrq(void *) {irqDepth(1);}
void primary(void *) {
    irqDepth(1);
    ++v->interrupts;
    __atomic_store_n(&v->irqPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&v->irqPending);
}
bool waitInit(void *, unsigned ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!v->initSignalled && mach_absolute_time() < deadline) IOLockSleepDeadline(v->lock, &v->initSignalled, deadline, THREAD_UNINT);
    const bool signalled = v->initSignalled;
    v->initSignalled = false;
    return signalled;
}
void signalInit(void *) {v->initSignalled = true; IOLockWakeup(v->lock, &v->initSignalled, false);}
void scheduleWork(uint64_t *when, unsigned ms) {
    *when = nowMs() + ms;
    __atomic_store_n(&v->workPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&v->workPending);
}
void scheduleRecovery(void *, unsigned ms) {scheduleWork(&v->recoveryAt, ms);}
void scheduleSuspend(void *, unsigned ms) {scheduleWork(&v->suspendAt, ms);}
uint64_t nowOp(void *) {return nowMs();}
void logText(void *, const char *text) {
    static unsigned lines;
    if (++lines <= 200) printf("axrpuck vpu: %s\n", text);   // a broken stream must not fill the log
}
const qcom_iris_core_ops kOps = {nullptr, powerOnController, powerOnHardware, setHwmode, powerOffHardware, powerOffController, loadFirmware,
                                 unloadFirmware, setRemoteState, enableIrq, disableIrq, waitInit, signalInit, scheduleRecovery,
                                 scheduleSuspend, nowOp, logText};

// ---- threads ----
void sleepOn(uint32_t *pending, uint64_t untilMs) {   // untilMs 0: no limit
    if (untilMs) {
        const uint64_t now = nowMs();
        uint64_t deadline;
        clock_interval_to_deadline(untilMs > now ? static_cast<uint32_t>(untilMs - now) : 0, kMillisecondScale, &deadline);
        assert_wait_deadline((event_t)pending, THREAD_UNINT, deadline);
    } else assert_wait((event_t)pending, THREAD_UNINT);
    if (__atomic_exchange_n(pending, 0u, __ATOMIC_ACQ_REL)) {clear_wait(current_thread(), THREAD_AWAKENED); return;}
    thread_block(THREAD_CONTINUE_NULL);
    __atomic_store_n(pending, 0u, __ATOMIC_RELEASE);
}
void irqThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "vpu-irq");
    for (;;) {
        sleepOn(&v->irqPending, 0);
        // A wake without an interrupt has nothing to enable again.
        if (!v->irqDepth) continue;
        IOLockLock(v->lock);
        const bool enable = qcom_iris_core_thread(&v->core);
        IOLockUnlock(v->lock);
        if (enable) irqDepth(-1);
    }
}
void workThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "vpu-work");
    for (;;) {
        IOLockLock(v->lock);
        if (v->recoveryAt && nowMs() >= v->recoveryAt) {
            v->recoveryAt = 0;
            const bool again = v->mayRestart && v->restarts < kRestarts;
            printf("axrpuck vpu: system error %#x, %s\n", v->core.last_error, again ? "starting over" : "left stopped");
            if (again) {++v->restarts; qcom_iris_core_recover(&v->core);}
        }
        if (v->suspendAt && nowMs() >= v->suspendAt) {
            v->suspendAt = 0;
            const bool was = v->core.suspended;
            qcom_iris_core_autosuspend(&v->core);
            if (!was && v->core.suspended) ++v->suspends;
        }
        uint64_t next = v->recoveryAt;
        if (v->suspendAt && (!next || v->suspendAt < next)) next = v->suspendAt;
        IOLockUnlock(v->lock);
        sleepOn(&v->workPending, next);
    }
}

// ---- memory for the VPU ----
void *hostAllocate(void *, size_t bytes) {return IOMallocData(bytes);}
void hostRelease(void *, void *memory, size_t bytes) {IOFreeData(memory, bytes);}
uint64_t reach() {return UINT64_C(1) << v->mmu.arena.config.output_bits;}

int mapPrepared(IOMemoryDescriptor *memory, uint64_t first, uint64_t end, uint32_t align, uint32_t *iova) {
    size_t count = 0;
    qcom_iris_segment *segments = nullptr;
    for (unsigned pass = 0; pass < 2; ++pass) {   // counted, then written
        size_t n = 0;
        for (uint64_t at = first; at < end; ++n) {
            IOByteCount length = 0;
            const addr64_t physical = memory->getPhysicalSegment(at, &length, kIOMemoryMapperNone);
            const uint64_t take = length > end - at ? end - at : length;
            const bool good = physical && take && !(physical & 4095) && (!(take & 4095) || at + take == end) && physical + take <= reach();
            if (!good || (pass && n >= count)) {
                if (segments) IODeleteData(segments, qcom_iris_segment, count);
                return -EFAULT;
            }
            if (pass) segments[n] = {physical, (take + 4095) & ~UINT64_C(4095)};
            at += take;
        }
        if (pass) break;
        count = n;
        segments = IONewData(qcom_iris_segment, count);
        if (!segments) return -ENOMEM;
    }
    const int rc = qcom_iris_mmu_map(&v->mmu, segments, count, align, iova);
    IODeleteData(segments, qcom_iris_segment, count);
    return rc;
}
int allocate(uint64_t bytes, uint32_t align, QcomIrisBuffer *b) {
    *b = {};
    bytes = (bytes + 4095) & ~UINT64_C(4095);
    // Pageable memory that prepare() wires, in whatever pages there are: a wired or contiguous request of this size fails when memory is short.
    IOBufferMemoryDescriptor *memory = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPageable), bytes, PAGE_SIZE);
    if (!memory) return -ENOMEM;
    if (memory->prepare() != kIOReturnSuccess) {memory->release(); return -ENOMEM;}
    bzero(memory->getBytesNoCopy(), bytes);
    cleanToPoc(memory->getBytesNoCopy(), bytes);
    uint32_t iova = 0;
    const int rc = mapPrepared(memory, 0, bytes, align, &iova);
    if (rc) {
        printf("axrpuck vpu: a buffer of %llu bytes was refused (%d, table status %d)\n", bytes, rc, v->mmu.last_status);
        memory->complete();
        memory->release();
        return rc;
    }
    *b = {memory, iova, 0, bytes, memory->getBytesNoCopy(), nullptr};
    return 0;
}

// ---- step 4 ----
int program(void *, const AxrpuckSmmuShared *shared) {
    v->bank = *shared;
    v->tables.limit = UINT64_C(1) << shared->output_bits;
    v->tables.provider = {&v->tables, TablePages::allocate, TablePages::find, TablePages::overlaps};
    const qcom_iris_mmu_memory memory = {nullptr, hostAllocate, hostRelease};
    const ArmSmmu4KLiveVisibility visibility = {nullptr, publishTable};
    int rc = qcom_iris_mmu_prepare(&v->mmu, &memory, &v->tables.provider, &visibility, shared->output_bits);
    const ArmSmmu4KIo kit = {&v->bank, shared->bytes, kitRead<uint32_t>, kitRead<uint64_t>, kitWrite<uint32_t>, kitWrite<uint64_t>, kitBarrier};
    if (!rc) rc = qcom_iris_mmu_program(&v->mmu, &kit, shared->bank, shared->asid, kPollBudget);
    if (rc) printf("axrpuck vpu: translation bank %u: %d, table status %d\n", shared->bank, rc, v->mmu.last_status);
    return rc;
}
bool startThread(thread_continue_t body) {
    thread_t thread = nullptr;
    if (kernel_thread_start(body, nullptr, &thread) != KERN_SUCCESS) return false;
    thread_deallocate(thread);
    return true;
}
int setUp() {
    v = IOMallocType(Video);
    v->vpu = axrpuck_video_registers();
    v->lock = IOLockAlloc();
    v->irqLock = IOSimpleLockAlloc();
    if (!v->vpu || !v->lock || !v->irqLock) return -ENOMEM;
    v->io = {nullptr, vpuRead, vpuWrite, delayUs};
    const uint16_t streams[] = {NIOBE_VPU_SID, NIOBE_VPU_SID_PIXEL};
    int rc = axrpuck_smmu_share("vpu", streams, 2, program, nullptr, &v->bank);
    if (rc) return rc;
    // The queue table, the queues and the firmware's crash record, in one region of the size it is told, 1 MiB aligned.
    if ((rc = allocate(qcom_iris_uc_region_size(), 1u << 20, &v->queues))) return rc;
    uint8_t *base = static_cast<uint8_t *>(v->queues.cpu);
    const qcom_iris_queues queues = {base, v->queues.iova};
    qcom_iris_core_setup(&v->core, &kOps, &v->io, &queues, reinterpret_cast<volatile uint32_t *>(base + QCOM_IRIS_QUEUE_BYTES),
                         v->queues.iova + static_cast<uint32_t>(QCOM_IRIS_QUEUE_BYTES), NIOBE_VPU_PIPES);
    unsigned log = 0;
    if (PE_parse_boot_argn("vpu-log", &log, sizeof log) && log) v->core.debug_level = 1 | 2 | 8;
    v->irqDepth = 1;   // masked until the first power-on
    for (unsigned tries = 0;; ++tries) {   // the interrupt controller's driver may not have started yet
        rc = armcpu_spi_attach(kIntid, false, primary, nullptr, nullptr, nullptr);
        if (rc != static_cast<int>(kIOReturnNotReady) || tries == 240) break;
        IOSleep(250);
    }
    if (rc) return -EIO;
    armcpu_spi_mask(kIntid, true);
    if (!startThread(irqThread) || !startThread(workThread)) return -ENOMEM;
    __atomic_store_n(&v->ready, true, __ATOMIC_RELEASE);
    return 0;
}

// ---- steps 5 and 6 ----
void tellCore(const char *when) {
    printf("axrpuck vpu: %s: state %d powered %d suspended %d interrupts %u error %#x firmware %s\n", when, v->core.state, v->core.powered,
           v->core.suspended, v->interrupts, v->core.last_error, v->core.version[0] ? v->core.version : "?");
}
void tellFault() {
    const AxrpuckSmmuDomain domain = {true, v->bank.slots[0], v->bank.bank, static_cast<uint16_t>(v->bank.asid), v->bank.base};
    const AxrpuckSmmuFault f = axrpuck_smmu_fault(&domain);
    constexpr uint32_t kFaults = 0xc00001fe;   // the rest names the table format, and has a value before any fault
    if (f.fsr & kFaults) printf("axrpuck vpu: translation fault %#x at %#llx (syndrome %#x)\n", f.fsr, f.address, f.fsynr);
}
void firmwareTest(bool sleep) {
    IOLockLock(v->lock);
    int rc = qcom_iris_core_get(&v->core);
    if (!rc) {
        rc = qcom_iris_core_init(&v->core);
        tellCore(rc ? "firmware failed" : "firmware runs");
        if (!rc) printf("axrpuck vpu: answered the initialization\n");
        if (!rc && sleep) {
            qcom_iris_core_put(&v->core);   // idle from here: the work thread suspends it
            IOLockUnlock(v->lock);
            IOSleep(QCOM_IRIS_AUTOSUSPEND_MS + 2000);
            IOLockLock(v->lock);
            tellCore("after the pause");
            rc = v->suspends ? qcom_iris_core_get(&v->core) : -EBUSY;
            tellCore(rc ? "resume failed" : "resumed");
            if (rc) v->core.usage++;       // as after a get, for the put below
        }
        tellFault();
        qcom_iris_core_deinit(&v->core);
        qcom_iris_core_put(&v->core);
        tellCore("shut down");
    }
    IOLockUnlock(v->lock);
    printf("axrpuck vpu: firmware test: %d\n", rc);
}
}  // namespace

bool QcomIrisDeviceReady(void) {return v && __atomic_load_n(&v->ready, __ATOMIC_ACQUIRE);}
IOLock *QcomIrisDeviceLock(void) {return v->lock;}
qcom_iris_core *QcomIrisDeviceCore(void) {return QcomIrisDeviceReady() ? &v->core : nullptr;}
int QcomIrisDeviceAllocate(uint64_t bytes, QcomIrisBuffer *b) {return allocate(bytes, 4096, b);}
int QcomIrisDeviceMap(IOMemoryDescriptor *memory, uint64_t offset, uint64_t length, QcomIrisBuffer *b) {
    *b = {};
    if (!memory || !length || offset + length < offset || offset + length > memory->getLength()) return -EINVAL;
    const uint64_t first = offset & ~UINT64_C(4095);
    uint64_t end = (offset + length + 4095) & ~UINT64_C(4095);
    if (end > memory->getLength()) end = memory->getLength();
    if (memory->prepare(kIODirectionInOut) != kIOReturnSuccess) return -ENOMEM;
    uint32_t iova = 0;
    const int rc = mapPrepared(memory, first, end, 4096, &iova);
    if (rc) {memory->complete(kIODirectionInOut); return rc;}
    memory->retain();
    *b = {memory, iova, first, end - first, nullptr, nullptr};
    return 0;
}
void QcomIrisDeviceRelease(QcomIrisBuffer *b) {
    if (!b->memory) return;
    // A buffer whose translation could not be removed stays wired: the VPU may still reach it.
    if (!qcom_iris_mmu_unmap(&v->mmu, b->iova, (b->bytes + 4095) & ~UINT64_C(4095))) {
        b->memory->complete(kIODirectionInOut);
        b->memory->release();
    } else printf("axrpuck vpu: a buffer of %llu bytes stays mapped (table status %d)\n", b->bytes, v->mmu.last_status);
    *b = {};
}
int QcomIrisDeviceSend(const void *message, uint32_t size) {return qcom_iris_core_send(&v->core, message, size);}
bool QcomIrisDeviceWait(qcom_iris_session *s, unsigned ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!s->responded && s->state != QcomIrisError && mach_absolute_time() < deadline) IOLockSleepDeadline(v->lock, s, deadline, THREAD_UNINT);
    return s->responded;
}
void QcomIrisDeviceSignal(qcom_iris_session *s) {IOLockWakeup(v->lock, s, false);}
int QcomIrisDeviceAllocateInternal(uint32_t bytes, uint64_t *address, void **handle) {
    QcomIrisBuffer *b = IOMallocType(QcomIrisBuffer);
    const int rc = allocate(bytes, 4096, b);
    if (rc) {IOFreeType(b, QcomIrisBuffer); return rc;}
    *address = b->iova;
    *handle = b;
    return 0;
}
void QcomIrisDeviceReleaseInternal(void *handle) {
    auto *b = static_cast<QcomIrisBuffer *>(handle);
    if (!b) return;
    QcomIrisDeviceRelease(b);
    IOFreeType(b, QcomIrisBuffer);
}

extern "C" void axrpuck_video_iris(unsigned step) {
    const int rc = setUp();
    printf("axrpuck vpu: address space, queues and interrupt: %d\n", rc);
    if (rc) return;
    if (step == AXRPUCK_VPU_FIRMWARE || step == AXRPUCK_VPU_SLEEP) firmwareTest(step == AXRPUCK_VPU_SLEEP);
    v->mayRestart = step >= AXRPUCK_VPU_SERVE;
    if (step >= AXRPUCK_VPU_SERVE) printf("axrpuck vpu: codecs offered to VideoToolbox: %d\n", vt_paravirt_attach());
}
