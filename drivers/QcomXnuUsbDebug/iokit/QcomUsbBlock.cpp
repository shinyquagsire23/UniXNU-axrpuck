// SPDX-License-Identifier: MIT
// UXBK block bridge: an IOBlockStorageDevice whose medium is a disk image on the Mac at the other end of the debug
// link. The transport is QcomXnuUsbDebug's vendor bulk interface (qcom_usb_block_* in QcomXnuUsbDebug.h), the
// protocol is include/UxbkProtocol.h, the host side is tools/puck_usbdisk/puck_usbdisk.py of the bring-up workspace.
//
// Built into the kernel (scripts/build.py --usb-block, then the board's archive builder) next to a source-built
// IOBlockStorageDevice whose metaclass registers late, below the original IOStorageFamily class, the way
// UniXNU's build-sheng-source-storage.py does for NativeUfs. Both units' static initializers are removed from
// __mod_init_func and run from qcom_usb_block_runtime_start(), after the original family is loaded.
//
// Threads: doAsyncReadWrite only queues. One "qcom-usb-block" thread, bound to the boot CPU (the only CPU the
// controller is served from), runs every exchange, sleeps between polls and calls each completion from its own
// context with no lock held. Nothing here panics: every failure ends as kIOReturnIOError (EIO) on the request, or
// as a console line and no device.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IOService.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/kmod.h>
#include <kern/clock.h>
#include <kern/cpu_number.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <pexpert/pexpert.h>
#include <sys/types.h>
#include <sys/conf.h>
#include "QcomXnuUsbDebug.h"
#include "QcomUsbScreenshot.h"
#include "QcomUsbBlockLocal.h"
#include "UxbkProtocol.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
// Static initializers of this unit and of the source IOBlockStorageDevice, globalized by the archive builder.
void qcom_usb_block_base_init(void) __asm__("__GLOBAL__sub_I_IOBlockStorageDevice.cpp");
void qcom_usb_block_class_init(void) __asm__("__GLOBAL__sub_I_QcomUsbBlock.cpp");
const OSMetaClass *qcom_usb_block_storage_parent(void);
void qcom_usb_block_runtime_start(void);
// Mach-private; the same prototypes bsd_init.c's USB worker spells out.
processor_t cpu_to_processor(int cpu);
processor_t thread_bind(processor_t processor);
extern int boot_cpu_id;
// Diagnostics, readable from a debugger or a RAM dump.
volatile uint32_t qcom_usb_block_state;          // see BridgeState
volatile uint64_t qcom_usb_block_reads, qcom_usb_block_writes, qcom_usb_block_flushes;
volatile uint64_t qcom_usb_block_read_bytes, qcom_usb_block_write_bytes;
volatile uint64_t qcom_usb_block_retries, qcom_usb_block_timeouts, qcom_usb_block_stale, qcom_usb_block_failures;
volatile uint64_t qcom_usb_block_down_waits;  // 100 ms waits for a dropped link (exchange)
}

namespace {
enum BridgeState : uint32_t {
  kOff = 0, kStarting, kWaitingForHost, kOnline, kHostLost, kRefused, kPoisoned
};
// Buffer layout inside the attached window: [request: header + 128 KiB][response: header + 128 KiB, whole packets].
constexpr uint32_t kPage = 4096;
constexpr uint32_t kRequestOffset = 0;
constexpr uint32_t kRequestBytes = (UXBK_MESSAGE_BYTES + kPage - 1) & ~(kPage - 1);
constexpr uint32_t kResponseOffset = kRequestBytes;
constexpr uint32_t kResponseBytes = (UXBK_OUT_ARM_BYTES + kPage - 1) & ~(kPage - 1);
constexpr uint32_t kWindowBytes = kRequestBytes + kResponseBytes;
constexpr uint32_t kWindowPages = kWindowBytes / kPage;
static_assert(kWindowPages <= QCOM_USB_BLOCK_MAX_PAGES, "block window larger than the SMMU table leaves");
constexpr uint32_t kAttempts = 3;            // per request, same tag
constexpr uint32_t kIoTimeoutMs = 5000;      // per attempt: host disk + 128 KiB at full speed fit easily
constexpr uint32_t kProbeTimeoutMs = 1000;   // INFO while waiting for the host
constexpr uint32_t kLostProbeTimeoutMs = 500;
constexpr uint32_t kFirstTriesMs = 1500;     // the first two attempts of I/O: a request lost in a link drop is asked again soon. A
                                             // retry has the same tag, so a late answer to the first one still counts
constexpr uint32_t kRetryBudgetMs = 30000;   // per request: how long I/O retries attempts that fail
constexpr uint32_t kDownBudgetMs = 60000;    // per request: how long I/O waits for a dropped link to come back

struct Pending {
  Pending *next;
  IOMemoryDescriptor *buffer;  // retained until completion; null for FLUSH, PACKAGE and REPORT
  void *data;                  // PACKAGE and REPORT: the waiter's memory
  uint64_t block, count;
  uint32_t op, flags;
  IOStorageCompletion completion;  // action null: a synchronous waiter
  volatile bool done;
  IOReturn status;
  qcom_usb_block_local local;  // while the board has it
};

uint64_t nowNs()
{
  uint64_t ns = 0;
  absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
  return ns;
}

// A blocking wait of `us` microseconds (a timer, not a spin: the controller is served from the only CPU), urgent so timer
// coalescing does not stretch it to a millisecond. Short requests are answered within a few hundred microseconds.
char waitEvent;  // nothing wakes it; the deadline ends the wait
uint32_t pollMicroseconds = 50;  // boot-arg qcom-usb-block-poll-us; 0: 1 ms sleeps from the fifth poll on (the old policy)

void waitMicroseconds(uint32_t us)
{
  uint64_t interval = 0;
  nanoseconds_to_absolutetime(uint64_t(us) * 1000ull, &interval);
  if (assert_wait_deadline_with_leeway(reinterpret_cast<event_t>(&waitEvent), THREAD_UNINT,
                                       TIMEOUT_URGENCY_SYS_CRITICAL, mach_absolute_time() + interval, 0) == THREAD_WAITING)
    thread_block(THREAD_CONTINUE_NULL);
}

uint32_t crc32Update(uint32_t crc, const uint8_t *p, size_t n)
{
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}
}  // namespace

class QcomUsbBlock : public IOBlockStorageDevice {
  OSDeclareDefaultStructors(QcomUsbBlock)
public:
  uint64_t sectors;
  bool readOnly;
  bool start(IOService *provider) override;
  IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
  IOReturn doFormatMedia(UInt64) override { return kIOReturnUnsupported; }
  UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
  char *getVendorString() override { return const_cast<char *>("UniXNU"); }
  char *getProductString() override { return const_cast<char *>("UXBK USB Block Bridge"); }
  char *getRevisionString() override { return const_cast<char *>("1"); }
  char *getAdditionalDeviceInfoString() override { return const_cast<char *>("Mac-served image over the debug link"); }
  IOReturn reportBlockSize(UInt64 *value) override { *value = UXBK_SECTOR_BYTES; return kIOReturnSuccess; }
  IOReturn reportEjectability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportMaxValidBlock(UInt64 *value) override { *value = sectors - 1; return kIOReturnSuccess; }
  IOReturn reportMediaState(bool *present, bool *changed) override
  {
    *present = true;
    if (changed) *changed = false;
    return kIOReturnSuccess;
  }
  IOReturn reportRemovability(bool *value) override { *value = false; return kIOReturnSuccess; }
  IOReturn reportWriteProtection(bool *value) override { *value = readOnly; return kIOReturnSuccess; }
  IOReturn doSynchronizeCache() override { return doSynchronize(0, 0, 0); }
  IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override;
  // The host buffers writes in its page cache until FLUSH/FUA: report a write cache so filesystems flush.
  IOReturn getWriteCacheState(bool *value) override { *value = true; return kIOReturnSuccess; }
  IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }
  IOReturn doAsyncReadWrite(IOMemoryDescriptor *, UInt64, UInt64, IOStorageAttributes *,
                            IOStorageCompletion *) override;
};

OSDefineMetaClassAndStructors(QcomUsbBlock, IOBlockStorageDevice)

namespace {
// All bridge state. Plain data (zero-initialized, no constructor): this unit's initializers run late.
struct Bridge {
  IOLock *lock;
  Pending *head, *tail;
  IOBufferMemoryDescriptor *memory;
  uint8_t *window;
  uint64_t iova;
  uint32_t tag, generation;
  uint64_t cookie;        // first 8 bytes of the INFO image id, echoed in every response
  struct uxbk_info info;
  bool haveInfo;
  QcomUsbBlock *device;
  IOService *provider;
  bool usb;               // the link has the window
  bool alone;             // the board has the whole disk (QcomUsbBlockLocal.h): the host is not needed, and never asked for a sector
} bridge;

void setState(BridgeState state) { __atomic_store_n(&qcom_usb_block_state, state, __ATOMIC_RELEASE); }
BridgeState state() { return static_cast<BridgeState>(__atomic_load_n(&qcom_usb_block_state, __ATOMIC_ACQUIRE)); }
uint8_t *requestBuffer() { return bridge.window + kRequestOffset; }
uint8_t *responseBuffer() { return bridge.window + kResponseOffset; }

// Ends whatever the controller still holds. If the controller cannot confirm within two seconds the window is
// never handed to it again: a transfer that might still be live must not see a new request in the same pages.
bool abortExchange()
{
  const uint64_t deadline = nowNs() + 2000000000ull;
  for (;;) {
    const int r = qcom_usb_block_cancel();
    if (r == 0) return true;
    if (nowNs() > deadline) {
      setState(kPoisoned);
      printf("QCOM USB BLOCK: cannot end the vendor transfers (%d); bridge disabled for this boot\n", r);
      return false;
    }
    IOSleep(r == QCOM_USB_BLOCK_EBUSY ? 1 : 10);
  }
}

enum Outcome { kAnswered, kTimedOut, kAborted, kDown, kBroken };

// Why the last attempt did not answer: the step, the USB module's result and the core it ran on (the module refuses every core but the
// boot core as "busy"). Printed when a request is retried past its attempts or fails.
struct {
  const char *where;
  int result, cpu;
  uint32_t outResult;
} failure;
Outcome failed(Outcome outcome, const char *where, int result, uint32_t outResult = 0)
{
  failure.where = where;
  failure.result = result;
  failure.cpu = cpu_number();
  failure.outResult = outResult;
  return outcome;
}

// One attempt: post request (already in the request buffer, requestBytes long), wait for the matching response.
Outcome attempt(uint32_t op, uint32_t tag, uint32_t count, uint32_t requestBytes, uint32_t timeoutMs,
                uint32_t *status, uint32_t *responseBytes)
{
  struct qcom_usb_block_progress progress;
  int r;
  // EBUSY: the console worker or a printf holds the controller this instant; it is never held for long.
  for (unsigned busy = 0; (r = qcom_usb_block_progress(&progress)) == QCOM_USB_BLOCK_EBUSY && busy < 1000; busy++)
    IOSleep(1);
  if (r || !progress.configured) return failed(kDown, "not configured", r);
  const uint32_t generation = progress.generation;
  const uint64_t deadline = nowNs() + uint64_t(timeoutMs) * 1000000ull;
  for (unsigned busy = 0; (r = qcom_usb_block_post(kRequestOffset, requestBytes, kResponseOffset, kResponseBytes));) {
    if (r != QCOM_USB_BLOCK_EBUSY || ++busy > 1000) return failed(r == QCOM_USB_BLOCK_EDOWN ? kDown : kBroken, "post", r);
    IOSleep(1);
  }
  bool answered = false;
  const uint64_t posted = nowNs();
  for (unsigned polls = 0;; polls++) {
    r = qcom_usb_block_progress(&progress);
    if (r == 0 && progress.generation != generation) return failed(kAborted, "reconfigured", r);  // the transfers are gone
    if (r == 0 && progress.out_done) {
      if (progress.out_result) {
        const Outcome outcome = failed(kAborted, "response transfer", r, uint32_t(progress.out_result));
        return abortExchange() ? outcome : kBroken;
      }
      const enum uxbk_check check = uxbk_response_check(responseBuffer(), progress.out_actual, op, tag, count,
                                                        op == UXBK_OP_INFO ? 0 : bridge.cookie,
                                                        op != UXBK_OP_INFO, status);
      if (check == UXBK_CHECK_OK) {
        *responseBytes = progress.out_actual;
        answered = true;
      } else {
        // A late answer to an abandoned attempt (or noise): drop it, listen again for ours.
        __atomic_fetch_add(&qcom_usb_block_stale, 1, __ATOMIC_RELAXED);
        if (check == UXBK_CHECK_WRONG_IMAGE) {
          printf("QCOM USB BLOCK: response from a different image (host restarted with another file?)\n");
          (void)abortExchange();
          setState(bridge.alone ? kHostLost : kRefused);  // alone, another image does not matter: ask who it is
          return kBroken;
        }
        int rearm;
        for (unsigned busy = 0; (rearm = qcom_usb_block_post(0, 0, kResponseOffset, kResponseBytes)) ==
                                QCOM_USB_BLOCK_EBUSY && busy < 1000; busy++)
          IOSleep(1);
        if (rearm) {
          (void)abortExchange();
          return failed(kAborted, "rearm after a stale response", rearm);
        }
      }
    }
    // The host only answers after it has read the whole request, so IN completes first or within the same poll.
    if (answered && (progress.in_done || nowNs() > deadline)) {
      if (!progress.in_done && !abortExchange()) return kBroken;
      return kAnswered;
    }
    if (r == QCOM_USB_BLOCK_EDOWN || nowNs() > deadline) {
      const Outcome outcome = failed(r == QCOM_USB_BLOCK_EDOWN ? kDown : kTimedOut, answered ? "request not taken" : "no response", r);
      return abortExchange() ? outcome : kBroken;
    }
    // A short request usually completes within a millisecond of being read: poll a few times, then wait 50 us at a time for
    // the first 3 ms (a 4 KiB exchange took about 1.5 ms with 1 ms sleeps), then 1 ms at a time.
    if (polls >= 4) {
      if (pollMicroseconds && nowNs() - posted < 3000000ull)
        waitMicroseconds(pollMicroseconds);
      else
        IOSleep(1);
    }
  }
}

// One logical request with retries. io: READ fills from the response, WRITE was already copied in by the caller.
// Returns 0 and the UXBK status, or -1 when the host could not be reached.
int exchange(uint32_t op, uint32_t flags, uint64_t lba, uint32_t count, uint32_t timeoutMs, uint32_t attempts,
             uint32_t *status)
{
  if (state() == kPoisoned || state() == kRefused) return -1;
  const uint32_t tag = ++bridge.tag;
  const uint32_t requestBytes = uxbk_request_encode(requestBuffer(), op, tag, flags, lba, count);
  if (!requestBytes) return -1;
  // A real I/O request rides out a link that is down (not configured) for up to kDownBudgetMs without spending its attempts:
  // the port can drop for seconds when the audio DSP's USB-C stack takes it over, and the console's link watchdog
  // (QcomXnuUsbDebug.c) brings it back. Probes keep their short budget.
  // The same goes for attempts that fail at once (a refused post, an aborted transfer): three of them can pass in milliseconds, and an EIO
  // for a page of dyld's or launchd's ends the boot. I/O keeps trying, 100 ms apart, until kRetryBudgetMs have passed.
  uint32_t downMs = 0;
  const uint64_t began = nowNs();
  bool reported = false;
  for (uint32_t n = 0;; n++) {
    if (n >= attempts) {
      const bool more = timeoutMs >= kIoTimeoutMs && state() != kPoisoned && state() != kRefused &&
                        nowNs() - began < uint64_t(kRetryBudgetMs) * 1000000ull;
      if ((!more || !reported) && !(bridge.alone && op == UXBK_OP_INFO))  // nobody there is normal then
        printf("QCOM USB BLOCK: op %u tag %u lba %llu: %u attempts failed in %llu ms, last: %s result %d transfer %#x on cpu %d%s\n", op, tag,
               lba, n, (nowNs() - began) / 1000000ull, failure.where ? failure.where : "?", failure.result, failure.outResult, failure.cpu,
               more ? "; still trying" : "");
      reported = true;
      if (!more) break;
      IOSleep(100);
    }
    uint32_t responseBytes = 0;
    if (n) __atomic_fetch_add(&qcom_usb_block_retries, 1, __ATOMIC_RELAXED);
    const Outcome outcome = attempt(op, tag, count, requestBytes, n < 2 && timeoutMs > kFirstTriesMs ? kFirstTriesMs : timeoutMs, status,
                                    &responseBytes);
    if (outcome == kAnswered) {
      if (reported) printf("QCOM USB BLOCK: tag %u answered after %llu ms\n", tag, (nowNs() - began) / 1000000ull);
      return 0;
    }
    // Nothing was posted when the post itself was refused: that is retried as well.
    if (outcome == kBroken && (state() == kPoisoned || state() == kRefused)) return -1;
    if (outcome == kTimedOut) __atomic_fetch_add(&qcom_usb_block_timeouts, 1, __ATOMIC_RELAXED);
    if (outcome == kDown) {
      IOSleep(timeoutMs < 100 ? timeoutMs : 100);  // not configured: give the host a moment
      if (timeoutMs >= kIoTimeoutMs && downMs < kDownBudgetMs) {
        downMs += 100;
        __atomic_fetch_add(&qcom_usb_block_down_waits, 1, __ATOMIC_RELAXED);
        n--;  // the attempt never reached the host
      }
    }
  }
  return -1;
}

bool probeInfo(uint32_t timeoutMs, uint32_t attempts, uxbk_info *info)
{
  uint32_t status = 0;
  if (exchange(UXBK_OP_INFO, 0, 0, 0, timeoutMs, attempts, &status) || status != UXBK_OK) return false;
  return uxbk_info_decode(responseBuffer() + UXBK_HEADER_BYTES, info) == 1;
}

uint64_t cookieOf(const uxbk_info &info) { return uxbk_info_cookie(&info); }

// After a failure: the host must answer INFO for the same image before more data moves.
bool reconnect(uint32_t timeoutMs)
{
  uxbk_info info;
  if (!probeInfo(timeoutMs, 1, &info)) return false;
  if (bridge.alone) {
    bridge.info.flags = info.flags;
    bridge.info.max_transfer = info.max_transfer;
    bridge.cookie = cookieOf(info);
    setState(kOnline);
    printf("QCOM USB BLOCK: host there, for files and pictures\n");
    return true;
  }
  if (info.bytes != bridge.info.bytes || cookieOf(info) != bridge.cookie ||
      ((info.flags ^ bridge.info.flags) & UXBK_INFO_READ_ONLY)) {
    printf("QCOM USB BLOCK: host now serves a different image (%llu bytes, label %s); refusing it\n",
           info.bytes, info.label);
    setState(kRefused);
    return false;
  }
  bridge.info.flags = info.flags;  // the host may have been restarted with or without --frames
  setState(kOnline);
  printf("QCOM USB BLOCK: host back\n");
  return true;
}

// kIOReturnNotResponding: the link failed (the caller reports EIO and marks the host lost); other errors are the
// host's answer for this request only.
IOReturn transfer(Pending *p)
{
  const bool write = p->op == UXBK_OP_WRITE;
  if (p->op == UXBK_OP_FLUSH) {
    uint32_t status = 0;
    __atomic_fetch_add(&qcom_usb_block_flushes, 1, __ATOMIC_RELAXED);
    if (exchange(UXBK_OP_FLUSH, 0, 0, 0, kIoTimeoutMs, kAttempts, &status)) return kIOReturnNotResponding;
    return status == UXBK_OK ? kIOReturnSuccess : kIOReturnIOError;
  }
  uint32_t chunk = bridge.info.max_transfer / UXBK_SECTOR_BYTES;
  if (chunk > UXBK_MAX_SECTORS) chunk = UXBK_MAX_SECTORS;
  for (uint64_t done = 0; done < p->count;) {
    const uint32_t n = p->count - done < chunk ? uint32_t(p->count - done) : chunk;
    const uint32_t bytes = n * UXBK_SECTOR_BYTES;
    uint32_t status = 0;
    if (write && p->buffer->readBytes(done * UXBK_SECTOR_BYTES, requestBuffer() + UXBK_HEADER_BYTES, bytes) != bytes)
      return kIOReturnIOError;
    if (exchange(p->op, p->flags, p->block + done, n, kIoTimeoutMs, kAttempts, &status)) return kIOReturnNotResponding;
    if (status != UXBK_OK)
      return status == UXBK_EROFS ? kIOReturnNotWritable : status == UXBK_EINVAL ? kIOReturnBadArgument :
             kIOReturnIOError;
    if (!write &&
        p->buffer->writeBytes(done * UXBK_SECTOR_BYTES, responseBuffer() + UXBK_HEADER_BYTES, bytes) != bytes)
      return kIOReturnIOError;
    if (write) {
      __atomic_fetch_add(&qcom_usb_block_write_bytes, bytes, __ATOMIC_RELAXED);
    } else {
      __atomic_fetch_add(&qcom_usb_block_read_bytes, bytes, __ATOMIC_RELAXED);
    }
    done += n;
  }
  __atomic_fetch_add(write ? &qcom_usb_block_writes : &qcom_usb_block_reads, 1, __ATOMIC_RELAXED);
  return kIOReturnSuccess;
}

// PACKAGE and REPORT (qcom_usb_block_package). A host without them does not answer, and the disk waits meanwhile: the question what is
// waiting gets one short attempt. Their failures say nothing about the disk.
IOReturn transferPackage(Pending *p)
{
  const bool report = p->op == UXBK_OP_REPORT, question = !report && !p->flags;
  const uint32_t bytes = uint32_t(p->count) * UXBK_SECTOR_BYTES;
  uint32_t status = 0;
  if (state() != kOnline) return kIOReturnNotReady;
  if (report) memcpy(requestBuffer() + UXBK_HEADER_BYTES, p->data, bytes);
  if (exchange(p->op, p->flags, p->block, uint32_t(p->count), question ? kLostProbeTimeoutMs : kFirstTriesMs, question ? 1 : kAttempts, &status))
    return kIOReturnNotResponding;
  if (status != UXBK_OK) return status == UXBK_EINVAL ? kIOReturnBadArgument : kIOReturnIOError;
  if (!report) memcpy(p->data, responseBuffer() + UXBK_HEADER_BYTES, bytes);
  return kIOReturnSuccess;
}

void finish(Pending *p, IOReturn status)
{
  if (status != kIOReturnSuccess) __atomic_fetch_add(&qcom_usb_block_failures, 1, __ATOMIC_RELAXED);
  if (!p->completion.action) {  // a synchronous waiter: FLUSH, PACKAGE, REPORT
    IOLockLock(bridge.lock);
    p->status = status;
    p->done = true;
    IOLockWakeup(bridge.lock, p, false);
    IOLockUnlock(bridge.lock);
    return;
  }
  const UInt64 actual = status == kIOReturnSuccess ? p->count * UXBK_SECTOR_BYTES : 0;
  IOStorageCompletion completion = p->completion;
  if (p->buffer) p->buffer->release();
  IOFree(p, sizeof(*p));
  completion.action(completion.target, completion.parameter, status, actual);
}

// First 1 MiB read and CRC32 (compare with the host's "first MiB crc32" line), then an identical rewrite of LBA 0
// and a read-back when the image is writable. Runs before the device is registered.
void selfTest()
{
  uint32_t selftest = 0;
  if (!PE_parse_boot_argn("qcom-usb-block-selftest", &selftest, sizeof(selftest)) || selftest != 1) return;
  const uint64_t total = bridge.info.bytes / UXBK_SECTOR_BYTES;
  const uint32_t want = total < 2048 ? uint32_t(total) : 2048;
  uint32_t crc = 0, status = 0;
  const uint64_t start = nowNs();
  for (uint32_t done = 0; done < want;) {
    const uint32_t n = want - done < UXBK_MAX_SECTORS ? want - done : UXBK_MAX_SECTORS;
    if (exchange(UXBK_OP_READ, 0, done, n, kIoTimeoutMs, kAttempts, &status) || status) {
      printf("QCOM USB BLOCK selftest: read at %u failed (status %u)\n", done, status);
      return;
    }
    crc = crc32Update(crc, responseBuffer() + UXBK_HEADER_BYTES, n * UXBK_SECTOR_BYTES);
    done += n;
  }
  const uint64_t ms = (nowNs() - start) / 1000000ull;
  printf("QCOM USB BLOCK selftest: read %u sectors crc32=%08x in %llu ms\n", want, crc, ms);
  // Latency of the small reads that dominate after early boot: 256 single 4 KiB reads spread over the first 1 MiB.
  const uint64_t smallStart = nowNs();
  unsigned small = 0;
  for (; small < 256 && total >= 2048; small++) {
    if (exchange(UXBK_OP_READ, 0, (small * 8u * 37u) % 2048u, 8, kIoTimeoutMs, kAttempts, &status) || status) break;
  }
  if (small)
    printf("QCOM USB BLOCK selftest: %u reads of 4 KiB, %llu us each (poll %u us)\n", small,
           (nowNs() - smallStart) / 1000ull / small, pollMicroseconds);
  if (bridge.info.flags & UXBK_INFO_READ_ONLY) return;
  uint8_t *sector = static_cast<uint8_t *>(IOMalloc(UXBK_SECTOR_BYTES));
  if (!sector) return;
  bool ok = !exchange(UXBK_OP_READ, 0, 0, 1, kIoTimeoutMs, kAttempts, &status) && !status;
  if (ok) {
    memcpy(sector, responseBuffer() + UXBK_HEADER_BYTES, UXBK_SECTOR_BYTES);
    memcpy(requestBuffer() + UXBK_HEADER_BYTES, sector, UXBK_SECTOR_BYTES);
    ok = !exchange(UXBK_OP_WRITE, UXBK_FLAG_FUA, 0, 1, kIoTimeoutMs, kAttempts, &status) && !status &&
         !exchange(UXBK_OP_FLUSH, 0, 0, 0, kIoTimeoutMs, kAttempts, &status) && !status &&
         !exchange(UXBK_OP_READ, 0, 0, 1, kIoTimeoutMs, kAttempts, &status) && !status &&
         !memcmp(sector, responseBuffer() + UXBK_HEADER_BYTES, UXBK_SECTOR_BYTES);
  }
  printf("QCOM USB BLOCK selftest: identical rewrite of LBA 0 + flush + read-back %s (status %u)\n",
         ok ? "passed" : "FAILED", status);
  IOFree(sector, UXBK_SECTOR_BYTES);
}

void printTree(IORegistryEntry *entry, unsigned depth)
{
  if (depth > 6) return;
  OSIterator *children = entry->getChildIterator(gIOServicePlane);
  if (!children) return;
  while (IORegistryEntry *child = OSDynamicCast(IORegistryEntry, children->getNextObject())) {
    OSString *bsd = OSDynamicCast(OSString, child->getProperty("BSD Name"));
    OSNumber *size = OSDynamicCast(OSNumber, child->getProperty("Size"));
    OSString *content = OSDynamicCast(OSString, child->getProperty("Content"));
    OSString *hint = OSDynamicCast(OSString, child->getProperty("Content Hint"));
    IOService *service = OSDynamicCast(IOService, child);
    printf("QCOM USB BLOCK registry: depth %u %s%s%s size=%llu busy=%u%s%s%s%s\n", depth,
           child->getMetaClass()->getClassName(), bsd ? " bsd=" : "", bsd ? bsd->getCStringNoCopy() : "",
           size ? size->unsigned64BitValue() : 0ull, service ? service->getBusyState() : 0u,
           content ? " content=" : "", content ? content->getCStringNoCopy() : "", hint ? " hint=" : "",
           hint ? hint->getCStringNoCopy() : "");
    printTree(child, depth + 1);
  }
  children->release();
}

// Separate thread: matching above the device reads through the bridge thread, which must stay free to serve it.
void reportThread(void *, wait_result_t)
{
  thread_set_thread_name(current_thread(), "qcom-usb-block-report");
  for (unsigned waited = 0; waited < 30; waited++) {
    IOSleep(1000);
    if (bridge.device->getChildEntry(gIOServicePlane) && waited >= 4) break;
  }
  printTree(bridge.device, 0);
  // Whether the IOCatalogue holds APFS's container-scheme personalities (UniXNU's prelink sends them at bootstrap).
  OSDictionary *query = OSDictionary::withCapacity(1);
  OSString *apfsClass = OSString::withCString("AppleAPFSContainerScheme");
  SInt32 generation = 0;
  OSOrderedSet *found = (query && apfsClass && query->setObject(gIOClassKey, apfsClass)) ?
      gIOCatalogue->findDrivers(query, &generation) : nullptr;
  printf("QCOM USB BLOCK: IOCatalogue AppleAPFSContainerScheme personalities %u (generation %d)\n",
         found ? found->getCount() : 0u, (int)generation);
  OSSafeReleaseNULL(found); OSSafeReleaseNULL(apfsClass); OSSafeReleaseNULL(query);
}

bool publish()
{
  QcomUsbBlock *device = OSDynamicCast(QcomUsbBlock, OSMetaClass::allocClassWithName("QcomUsbBlock"));
  if (!device) {
    printf("QCOM USB BLOCK: cannot allocate the device\n");
    return false;
  }
  device->sectors = bridge.info.bytes / UXBK_SECTOR_BYTES;
  device->readOnly = (bridge.info.flags & UXBK_INFO_READ_ONLY) != 0;
  bridge.device = device;
  const char *step = !device->init(nullptr) ? "init" : !device->attach(bridge.provider) ? "attach" :
                     !device->start(bridge.provider) ? "start" : nullptr;
  if (step) {
    printf("QCOM USB BLOCK: device %s failed\n", step);
    bridge.device = nullptr;
    device->release();
    return false;
  }
  thread_t report;
  if (kernel_thread_start(reportThread, nullptr, &report) == KERN_SUCCESS) thread_deallocate(report);
  return true;
}

// ---- Frames: pictures of the display for the host (FRAME in UxbkProtocol.h) ----
// The control worker only leaves the request; this file's thread copies the scanout once per frame, then sends one piece between any two
// disk requests, so a picture never holds the disk up for longer than one exchange.
struct {
  uint64_t asked;               // written by the control worker: the FRAME argument; 0: nothing asked
  qcom_usb_framebuffer source;
  uint32_t *row;                // one line of the scanout, behind the pixels (the kernel's __DATA has no room for it)
  uint8_t *pixels;              // packed RGB888, the whole scanout and up to one sector of padding; kept until a larger one is asked for
  size_t capacity, rowBytes;
  uint32_t id, left, reduction; // of the frames still to take
  uint32_t width, height, sectors, sent;  // of the frame being sent; sent == sectors: none
  uint32_t taken;
  uint64_t began, copyNs;
} frames;

int askFrame(uint64_t argument)
{
  const uint32_t reduction = argument & 0xff, count = (argument >> 8) & 0xff;
  qcom_usb_framebuffer source;
  if (state() != kOnline || !(bridge.info.flags & UXBK_INFO_FRAMES) || !count || !reduction || reduction > 8 ||
      !qcom_usb_debug_framebuffer(&source)) return -1;
  uint64_t none = 0;
  return __atomic_compare_exchange_n(&frames.asked, &none, argument, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) ? 1 : 0;
}

bool framePending() { return __atomic_load_n(&frames.asked, __ATOMIC_ACQUIRE) != 0; }

void endFrames(const char *why)
{
  const uint64_t ns = nowNs() - frames.began;
  printf("QCOM USB BLOCK: %u frames of %ux%u %s in %llu ms (copying %llu ms)\n", frames.taken, frames.width, frames.height, why,
         ns / 1000000ull, frames.copyNs / 1000000ull);
  frames.left = frames.sent = frames.sectors = 0;
  __atomic_store_n(&frames.asked, 0ull, __ATOMIC_RELEASE);
}

bool takeFrame()
{
  qcom_usb_framebuffer now;
  if (qcom_usb_debug_framebuffer(&now) && now.width == frames.source.width && now.height == frames.source.height &&
      now.stride == frames.source.stride && !(uintptr_t(now.pixels) & 15)) frames.source.pixels = now.pixels;  // the buffer on screen now
  const qcom_usb_framebuffer &from = frames.source;
  const uint32_t step = frames.reduction, red = from.format == QCOM_USB_BGRA8888 ? 16 : 0;
  frames.width = from.width / step;
  frames.height = from.height / step;
  const size_t bytes = size_t(frames.width) * frames.height * 3, padded = (bytes + UXBK_SECTOR_BYTES - 1) & ~size_t(UXBK_SECTOR_BYTES - 1);
  if (!bytes || padded > frames.capacity) return false;
  const uint64_t start = nowNs();
  uint8_t *to = frames.pixels;
  for (uint32_t y = 0; y < frames.height; y++) {
    // The mapping is not cached: every read goes to memory, so whole rows come in 16 bytes at a time (4 at a time took 510 ms a frame).
    const volatile unsigned __int128 *line = reinterpret_cast<const volatile unsigned __int128 *>(from.pixels + size_t(y) * step * from.stride);
    unsigned __int128 *row = reinterpret_cast<unsigned __int128 *>(frames.row);
    for (uint32_t i = 0; i < (from.width * 4 + 15) / 16; i++) row[i] = line[i];
    for (uint32_t x = 0; x < frames.width; x++, to += 3) {
      const uint32_t pixel = frames.row[size_t(x) * step];
      to[0] = uint8_t(pixel >> red);
      to[1] = uint8_t(pixel >> 8);
      to[2] = uint8_t(pixel >> (16 - red));
    }
  }
  bzero(to, padded - bytes);
  frames.copyNs += nowNs() - start;
  frames.sectors = uint32_t(padded / UXBK_SECTOR_BYTES);
  frames.sent = 0;
  return true;
}

// One piece of the frame in progress (the next frame is copied when there is none).
void sendFramePiece()
{
  if (!frames.left) {
    const uint64_t argument = __atomic_load_n(&frames.asked, __ATOMIC_ACQUIRE);
    frames.id = uint32_t(argument >> 32);
    frames.left = (argument >> 8) & 0xff;
    frames.reduction = argument & 0xff;
    frames.taken = frames.width = frames.height = 0;
    frames.copyNs = 0;
    frames.began = nowNs();
    if (!qcom_usb_debug_framebuffer(&frames.source) || (uintptr_t(frames.source.pixels) | frames.source.stride) & 15 ||
        frames.source.stride < ((frames.source.width * 4 + 15) & ~15u))
      return endFrames("not available");
    // The display changes its size when it goes from the firmware's picture to its own: room for this one, a line included.
    const size_t want = (size_t(frames.source.width) * frames.source.height * 3 + UXBK_SECTOR_BYTES - 1) & ~size_t(UXBK_SECTOR_BYTES - 1);
    if (!frames.pixels || want > frames.capacity || frames.source.stride > frames.rowBytes) {
      if (frames.pixels) IOFreeData(frames.pixels, frames.capacity + frames.rowBytes);
      frames.capacity = want;
      frames.rowBytes = frames.source.stride;
      frames.pixels = static_cast<uint8_t *>(IOMallocData(frames.capacity + frames.rowBytes));
      if (!frames.pixels) return endFrames("without memory");
      frames.row = reinterpret_cast<uint32_t *>(frames.pixels + frames.capacity);  // whole sectors, so aligned
    }
  }
  if (frames.sent == frames.sectors && !takeFrame()) return endFrames("too large");
  uint32_t chunk = bridge.info.max_transfer / UXBK_SECTOR_BYTES, status = 0;
  if (chunk > UXBK_MAX_SECTORS) chunk = UXBK_MAX_SECTORS;
  if (chunk > frames.sectors - frames.sent) chunk = frames.sectors - frames.sent;
  memcpy(requestBuffer() + UXBK_HEADER_BYTES, frames.pixels + size_t(frames.sent) * UXBK_SECTOR_BYTES, chunk * UXBK_SECTOR_BYTES);
  if (exchange(UXBK_OP_FRAME, frames.id, uxbk_frame_lba(frames.width, frames.height, frames.sent), chunk, kFirstTriesMs, kAttempts,
               &status) || status != UXBK_OK)
    return endFrames("sent, then the host stopped taking them");
  frames.sent += chunk;
  if (frames.sent < frames.sectors) return;
  frames.taken++;
  frames.id++;
  if (!--frames.left) endFrames("sent");
}

bool localOn;  // the board answers for part of the disk (QcomUsbBlockLocal.h); set before the device exists
volatile bool hostWritten;  // the host got a write, so a flush concerns it

bool readHost(uint64_t block, uint32_t count, void *out)
{
  uint32_t status = 0;
  if (!count || count > UXBK_MAX_SECTORS || exchange(UXBK_OP_READ, 0, block, count, kIoTimeoutMs, kAttempts, &status) || status != UXBK_OK) return false;
  memcpy(out, responseBuffer() + UXBK_HEADER_BYTES, count * UXBK_SECTOR_BYTES);
  return true;
}

void serve();  // the disk's and the host's requests; does not return

void bridgeThread(void *, wait_result_t)
{
  thread_set_thread_name(current_thread(), "qcom-usb-block");
  // The module serves the controller from the CPU it captured at init: bind there, then prove it (as the worker).
  processor_t processor = cpu_to_processor(boot_cpu_id);
  if (processor) {
    thread_bind(processor);
    thread_block(THREAD_CONTINUE_NULL);
  }
  if (!processor || cpu_number() != boot_cpu_id) {
    printf("QCOM USB BLOCK: bind to boot cpu %d failed (on %d)\n", boot_cpu_id, cpu_number());
    setState(kRefused);
    if (processor) thread_bind(PROCESSOR_NULL);
    return;
  }
  if (const uint64_t bytes = qcom_usb_block_local_alone()) {
    bridge.alone = localOn = true;
    bridge.info.bytes = bytes;
    bridge.info.max_transfer = UXBK_MAX_TRANSFER;
    strlcpy(bridge.info.label, "on the device", sizeof(bridge.info.label));
    if (!publish()) {
      setState(kRefused);
      thread_bind(PROCESSOR_NULL);
      return;
    }
    printf("QCOM USB BLOCK: device registered, %llu bytes without a host\n", bytes);
  }
  if (!bridge.usb) {
    setState(kRefused);
    thread_bind(PROCESSOR_NULL);
    return;
  }
  if (bridge.alone) {
    setState(kHostLost);
    return serve();
  }
  // Wait for a host as long as it takes; nothing else waits on this thread until the device exists.
  setState(kWaitingForHost);
  printf("QCOM USB BLOCK: waiting for the host (tools/puck_usbdisk) on interface 2\n");
  for (;;) {
    if (probeInfo(kProbeTimeoutMs, 1, &bridge.info)) break;
    if (state() == kPoisoned) {
      thread_bind(PROCESSOR_NULL);
      return;
    }
    IOSleep(500);
  }
  bridge.cookie = cookieOf(bridge.info);
  printf("QCOM USB BLOCK: host image \"%s\" %llu bytes (%llu sectors of 512)%s%s, max transfer %u\n",
         bridge.info.label, bridge.info.bytes, bridge.info.bytes / UXBK_SECTOR_BYTES,
         (bridge.info.flags & UXBK_INFO_READ_ONLY) ? " read-only" : " read-write",
         (bridge.info.flags & UXBK_INFO_OVERLAY) ? " (overlay)" : "", bridge.info.max_transfer);
  setState(kOnline);
  selfTest();
  localOn = qcom_usb_block_local_start(readHost);
  if (!publish()) {
    setState(kRefused);
    thread_bind(PROCESSOR_NULL);
    return;
  }
  printf("QCOM USB BLOCK: device registered\n");
  serve();
}

void serve()
{
  const bool canSendFrames = qcom_usb_debug_register_frame(askFrame) != 0;
  bool frameTurn = false;  // a disk request and a piece of a frame take turns
  uint64_t probed = 0;
  for (;;) {
    if (bridge.alone && state() == kHostLost && nowNs() - probed > 2000000000ull) {  // no disk request would ask for it
      (void)reconnect(kLostProbeTimeoutMs);
      probed = nowNs();
    }
    if (canSendFrames && frameTurn && framePending()) {
      frameTurn = false;
      if (state() == kOnline) sendFramePiece(); else endFrames("sent, then the host went away");
    }
    IOLockLock(bridge.lock);
    // The control worker must not take locks, so it cannot wake this thread: look for its request every 20 ms.
    while (!bridge.head && !(canSendFrames && framePending()) &&
           !(bridge.alone && state() == kHostLost && nowNs() - probed > 2000000000ull)) {
      AbsoluteTime deadline;
      clock_interval_to_deadline(20, kMillisecondScale, &deadline);
      IOLockSleepDeadline(bridge.lock, &bridge.head, deadline, THREAD_UNINT);
    }
    frameTurn = true;
    Pending *p = bridge.head;
    if (p) {
      bridge.head = p->next;
      if (!bridge.head) bridge.tail = nullptr;
    }
    IOLockUnlock(bridge.lock);
    if (!p) continue;
    IOReturn status = kIOReturnIOError;
    if (p->op == UXBK_OP_PACKAGE || p->op == UXBK_OP_REPORT) {
      status = transferPackage(p);
      if (bridge.alone && status == kIOReturnNotResponding && state() == kOnline) setState(kHostLost);  // no disk request would notice
    } else if (bridge.alone) {
      status = kIOReturnIOError;  // the board could not answer; a host's image may be another one
    } else if (state() == kHostLost && !reconnect(kLostProbeTimeoutMs)) {
      status = kIOReturnIOError;  // fail fast while the host is away; each request probes once
    } else if (state() == kOnline) {
      status = transfer(p);
      if (status == kIOReturnNotResponding) {
        status = kIOReturnIOError;
        if (state() == kOnline) {
          setState(kHostLost);
          printf("QCOM USB BLOCK: host not answering; I/O fails with EIO until it returns\n");
        }
      }
    }
    finish(p, status);
  }
}

IOReturn submitPending(Pending *p)
{
  IOLockLock(bridge.lock);
  p->next = nullptr;
  if (bridge.tail) bridge.tail->next = p; else bridge.head = p;
  bridge.tail = p;
  IOLockWakeup(bridge.lock, &bridge.head, true);
  IOLockUnlock(bridge.lock);
  return kIOReturnSuccess;
}

IOReturn waitDone(Pending *p)  // frees p
{
  IOLockLock(bridge.lock);
  while (!p->done) IOLockSleep(bridge.lock, p, THREAD_UNINT);
  const IOReturn status = p->status;
  IOLockUnlock(bridge.lock);
  IOFree(p, sizeof(*p));
  return status;
}

IOReturn waitPending(Pending *p)  // frees p
{
  (void)submitPending(p);
  return waitDone(p);
}
}  // namespace

bool QcomUsbBlock::start(IOService *provider)
{
  if (!IOBlockStorageDevice::start(provider)) return false;
  OSDictionary *device = OSDictionary::withCapacity(3);
  OSDictionary *protocol = OSDictionary::withCapacity(3);
  OSString *ssd = OSString::withCString(kIOPropertyMediumTypeSolidStateKey);
  OSString *vendor = OSString::withCString("UniXNU");
  OSString *product = OSString::withCString("UXBK USB Block Bridge");
  // Presented like iOS's own NAND root (Apple Fabric, Internal): iOS's AppleAPFSContainerScheme::probe refused this
  // media as USB/External without reading it (xnu19), leaving external APFS to userspace; a bridge root needs the
  // kernel container. The variable names keep their first meaning.
  OSString *usb = OSString::withCString(kIOPropertyPhysicalInterconnectTypeAppleFabric);
  OSString *external = OSString::withCString(kIOPropertyInternalKey);
  if (device && ssd && vendor && product) {
    device->setObject(kIOPropertyMediumTypeKey, ssd);
    device->setObject(kIOPropertyVendorNameKey, vendor);
    device->setObject(kIOPropertyProductNameKey, product);
    setProperty(kIOPropertyDeviceCharacteristicsKey, device);
  }
  if (protocol && usb && external) {
    protocol->setObject(kIOPropertyPhysicalInterconnectTypeKey, usb);
    protocol->setObject(kIOPropertyPhysicalInterconnectLocationKey, external);
    setProperty(kIOPropertyProtocolCharacteristicsKey, protocol);
  }
  OSSafeReleaseNULL(device); OSSafeReleaseNULL(protocol); OSSafeReleaseNULL(ssd); OSSafeReleaseNULL(vendor);
  OSSafeReleaseNULL(product); OSSafeReleaseNULL(usb); OSSafeReleaseNULL(external);
  // IOBlockStorageDriver splits larger requests to these limits (the bridge would also chunk them).
  const uint32_t maxBlocks = UXBK_MAX_SECTORS;
  setProperty("IOMaximumBlockCountRead", maxBlocks, 64);
  setProperty("IOMaximumBlockCountWrite", maxBlocks, 64);
  setProperty("IOMaximumByteCountRead", UXBK_MAX_TRANSFER, 64);
  setProperty("IOMaximumByteCountWrite", UXBK_MAX_TRANSFER, 64);
  setProperty("UXBK Image Label", bridge.info.label);
  registerService();
  return true;
}

IOReturn QcomUsbBlock::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 count,
                                        IOStorageAttributes *attributes, IOStorageCompletion *completion)
{
  if (!buffer || !completion || !completion->action || !count || block >= sectors || count > sectors - block ||
      buffer->getLength() < count * UXBK_SECTOR_BYTES)
    return kIOReturnBadArgument;
  const IODirection direction = buffer->getDirection();
  if (direction != kIODirectionIn && direction != kIODirectionOut) return kIOReturnBadArgument;
  if (direction == kIODirectionOut && readOnly) return kIOReturnNotWritable;
  const BridgeState now = state();
  const bool dead = now == kPoisoned || now == kRefused;
  if (dead && !localOn) return kIOReturnIOError;
  Pending *p = static_cast<Pending *>(IOMallocZero(sizeof(Pending)));
  if (!p) return kIOReturnNoMemory;
  buffer->retain();
  p->buffer = buffer;
  p->block = block;
  p->count = count;
  p->op = direction == kIODirectionIn ? UXBK_OP_READ : UXBK_OP_WRITE;
  p->flags = (attributes && (attributes->options & kIOStorageOptionForceUnitAccess) &&
              direction == kIODirectionOut) ? UXBK_FLAG_FUA : 0;
  p->completion = *completion;
  if (localOn) {
    p->local.buffer = buffer;
    p->local.block = block;
    p->local.count = count;
    p->local.what = p->op == UXBK_OP_READ ? kQcomUsbBlockLocalRead : kQcomUsbBlockLocalWrite;
    p->local.through = p->flags != 0;
    if (qcom_usb_block_local_take(&p->local)) return kIOReturnSuccess;
    if (p->op == UXBK_OP_WRITE) qcom_usb_block_local_written(block, count);
    if (dead) {
      buffer->release();
      IOFree(p, sizeof(*p));
      return kIOReturnIOError;
    }
  }
  if (p->op == UXBK_OP_WRITE) hostWritten = true;
  return submitPending(p);
}

extern "C" void qcom_usb_block_local_done(qcom_usb_block_local *request, uint32_t how)
{
  Pending *p = reinterpret_cast<Pending *>(reinterpret_cast<uint8_t *>(request) - __builtin_offsetof(Pending, local));
  if (how == kQcomUsbBlockLocalAskHost) (void)submitPending(p);
  else finish(p, how == kQcomUsbBlockLocalGood ? kIOReturnSuccess : kIOReturnIOError);
}
extern "C" __attribute__((weak)) uint64_t qcom_usb_block_local_alone(void) { return 0; }
extern "C" __attribute__((weak)) bool qcom_usb_block_local_start(bool (*)(uint64_t, uint32_t, void *)) { return false; }
extern "C" __attribute__((weak)) bool qcom_usb_block_local_take(qcom_usb_block_local *) { return false; }
extern "C" __attribute__((weak)) void qcom_usb_block_local_written(uint64_t, uint64_t) {}

IOReturn QcomUsbBlock::doSynchronize(UInt64, UInt64, IOOptionBits)
{
  if (readOnly) return kIOReturnSuccess;
  if (localOn) {
    Pending *l = static_cast<Pending *>(IOMallocZero(sizeof(Pending)));
    if (!l) return kIOReturnNoMemory;
    l->op = UXBK_OP_FLUSH;
    l->local.what = kQcomUsbBlockLocalFlush;
    if (qcom_usb_block_local_take(&l->local)) {
      const IOReturn status = waitDone(l);
      if (status != kIOReturnSuccess || !hostWritten) return status;
    } else {
      IOFree(l, sizeof(*l));
    }
  }
  const BridgeState now = state();
  if (now == kPoisoned || now == kRefused) return kIOReturnIOError;
  Pending *p = static_cast<Pending *>(IOMallocZero(sizeof(Pending)));
  if (!p) return kIOReturnNoMemory;
  p->op = UXBK_OP_FLUSH;
  return waitPending(p);
}

// For package/AxrpuckApps.cpp: read from the file the host has waiting (UXBK PACKAGE) or answer about it (REPORT). Waits; the disk's
// requests go in between. data: count sectors, count at most UXBK_MAX_SECTORS.
extern "C" IOReturn qcom_usb_block_package(bool report, uint32_t id, uint64_t lba, uint32_t count, void *data)
{
  if (!data || !count || count > UXBK_MAX_SECTORS || (report && count != 1 && lba <= UXBK_REPORT_FAILED)) return kIOReturnBadArgument;
  if (state() != kOnline || !bridge.device) return kIOReturnNotReady;
  Pending *p = static_cast<Pending *>(IOMallocZero(sizeof(Pending)));
  if (!p) return kIOReturnNoMemory;
  p->op = report ? UXBK_OP_REPORT : UXBK_OP_PACKAGE;
  p->flags = id;
  p->block = lba;
  p->count = count;
  p->data = data;
  return waitPending(p);
}

static const OSMetaClass *storageParent;

extern "C" const OSMetaClass *qcom_usb_block_storage_parent(void)
{
  // Only reachable from qcom_usb_block_base_init below, after the lookup succeeded.
  return storageParent;
}

// bsd_init.c (niobe-usb-block-start.patch) calls this once, after vfsinit and the USB worker start.
extern "C" void qcom_usb_block_runtime_start(void)
{
  (void)PE_parse_boot_argn("qcom-usb-block-poll-us", &pollMicroseconds, sizeof(pollMicroseconds));
  uint32_t enabled = 0, wait = 0;
  if (!PE_parse_boot_argn("qcom-usb-block", &enabled, sizeof(enabled)) || enabled != 1) return;
  if (state() != kOff) return;
  setState(kStarting);
  bridge.usb = qcom_usb_block_supported() != 0;
  if (!bridge.usb) {
    qcom_usb_debug_status status = {};
    qcom_usb_debug_get_status(&status);
    printf("QCOM USB BLOCK: vendor interface not active (usb phase %u, uxbk state %u, fifo3 %u)\n",
           status.phase, status.block_state, status.block_fifo);  // the board may still have the disk
  }
  OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
  if (loaded != kOSReturnSuccess) {
    printf("QCOM USB BLOCK: IOStorageFamily load failed 0x%x\n", loaded);
    setState(kRefused);
    return;
  }
  const OSSymbol *name = OSSymbol::withCString("IOBlockStorageDevice");
  storageParent = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
  OSSafeReleaseNULL(name);
  if (!storageParent || storageParent->getClassSize() != sizeof(IOBlockStorageDevice)) {
    printf("QCOM USB BLOCK: original IOBlockStorageDevice size %u differs from source %lu\n",
           storageParent ? storageParent->getClassSize() : 0, sizeof(IOBlockStorageDevice));
    setState(kRefused);
    return;
  }
  void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
  if (!handle) {
    printf("QCOM USB BLOCK: cannot begin class registration\n");
    setState(kRefused);
    return;
  }
  qcom_usb_block_base_init();
  qcom_usb_block_class_init();
  if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) {
    printf("QCOM USB BLOCK: class registration failed\n");
    setState(kRefused);
    return;
  }
  OSDictionary *matching = IOService::serviceMatching("IOPlatformExpertDevice");
  bridge.provider = matching ? IOService::waitForMatchingService(matching, 5000000000ull) : nullptr;
  OSSafeReleaseNULL(matching);
  bridge.lock = IOLockAlloc();
  // Runtime DMA window: wired, page-aligned, physically contiguous when possible (only IOVA contiguity is
  // required: each page gets its own SMMU leaf). Never freed: the SMMU keeps the mapping for the boot.
  bridge.memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
      IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryPhysicallyContiguous), kWindowBytes, 0x0000fffffffff000ull);
  if (!bridge.provider || !bridge.lock || !bridge.memory || bridge.memory->prepare() != kIOReturnSuccess) {
    printf("QCOM USB BLOCK: setup failed (provider %p lock %p memory %p)\n", bridge.provider, bridge.lock,
           bridge.memory);
    setState(kRefused);
    return;
  }
  bridge.window = static_cast<uint8_t *>(bridge.memory->getBytesNoCopy());
  uint64_t *pages = static_cast<uint64_t *>(IOMallocZero(sizeof(uint64_t) * kWindowPages));
  bool contiguous = bridge.window && pages && !(uintptr_t(bridge.window) & (kPage - 1));
  for (uint32_t i = 0; contiguous && i < kWindowPages; i++) {
    IOByteCount length = 0;
    pages[i] = bridge.memory->getPhysicalSegment(uint64_t(i) * kPage, &length, kIOMemoryMapperNone);
    contiguous = pages[i] && !(pages[i] & (kPage - 1)) && length >= kPage;
  }
  bzero(bridge.window, kWindowBytes);
  const int attached = contiguous && bridge.usb ? qcom_usb_block_attach(bridge.window, pages, kWindowPages, &bridge.iova) : -1;
  printf("QCOM USB BLOCK: window %u pages pa=0x%llx..0x%llx iova=0x%llx attach=%d\n", kWindowPages,
         pages ? pages[0] : 0ull, pages ? pages[kWindowPages - 1] + kPage - 1 : 0ull, bridge.iova, attached);
  if (pages) IOFree(pages, sizeof(uint64_t) * kWindowPages);
  if (attached) bridge.usb = false;
  thread_t thread;
  if (kernel_thread_start(bridgeThread, nullptr, &thread) != KERN_SUCCESS) {
    printf("QCOM USB BLOCK: thread start failed\n");
    setState(kRefused);
    return;
  }
  thread_deallocate(thread);
  // qcom-usb-block-wait=<seconds>: hold the boot until the device is registered (for a root on the bridge).
  if (PE_parse_boot_argn("qcom-usb-block-wait", &wait, sizeof(wait)) && wait) {
    for (uint32_t ms = 0; ms < wait * 1000u && !bridge.device && state() != kRefused && state() != kPoisoned;
         ms += 100)
      IOSleep(100);
    printf("QCOM USB BLOCK: boot continues (device %s)\n", bridge.device ? "registered" : "not registered");
  }
}

// ---- Development root and SystemOS on the bridge (niobe-bridge-root.patch) ----
#ifndef NODEV
#define NODEV ((dev_t)-1) // sys/conf.h spells it only under KERNEL_PRIVATE
#endif
// Trust policy for development: an IOMedia whose provider chain reaches this bridge is served by the Mac the
// developer controls. bsd_init.c accepts such a read-only root without root authentication only with
// niobe-bridge-root=1; kern_exec.c looks the SystemOS volume up by UUID only on the bridge.
static bool mediaOnBridge(IOService *media)
{
  unsigned depth = 0;
  for (IOService *provider = media; provider && depth < 64; provider = provider->getProvider(), ++depth)
    if (OSDynamicCast(QcomUsbBlock, provider)) return true;
  return false;
}

extern "C" int qcom_usb_block_media_on_bridge(dev_t device)
{
  if (device == NODEV) return 0;
  OSDictionary *matching = IOService::serviceMatching("IOMedia");
  OSDictionary *properties = OSDictionary::withCapacity(2);
  OSNumber *mjr = OSNumber::withNumber(static_cast<unsigned>(major(device)), 32);
  OSNumber *mnr = OSNumber::withNumber(static_cast<unsigned>(minor(device)), 32);
  bool ready = matching && properties && mjr && mnr && properties->setObject("BSD Major", mjr) &&
               properties->setObject("BSD Minor", mnr) && matching->setObject("IOPropertyMatch", properties);
  OSSafeReleaseNULL(mnr); OSSafeReleaseNULL(mjr); OSSafeReleaseNULL(properties);
  OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
  OSSafeReleaseNULL(matching);
  if (!iterator) return 0;
  unsigned matches = 0;
  bool onBridge = false;
  while (OSObject *object = iterator->getNextObject()) {
    IOService *media = OSDynamicCast(IOService, object);
    if (!media) continue;
    ++matches;
    onBridge = mediaOnBridge(media);
  }
  iterator->release();
  return matches == 1 && onBridge;
}

extern "C" int qcom_usb_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size)
{
  if (!uuid || !device || !path || size < 8 || strlen(uuid) != 36) return 0;
  *device = NODEV;
  path[0] = 0;
  OSDictionary *matching = IOService::serviceMatching("IOMedia");
  OSDictionary *properties = OSDictionary::withCapacity(1);
  OSString *wanted = OSString::withCString(uuid);
  bool ready = matching && properties && wanted && properties->setObject("UUID", wanted) &&
               matching->setObject("IOPropertyMatch", properties);
  OSSafeReleaseNULL(wanted); OSSafeReleaseNULL(properties);
  OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
  OSSafeReleaseNULL(matching);
  if (!iterator) return 0;
  unsigned matches = 0;
  dev_t candidate = NODEV;
  char candidatePath[64] = {};
  while (OSObject *object = iterator->getNextObject()) {
    IOService *media = OSDynamicCast(IOService, object);
    if (!media) continue;
    ++matches;
    OSString *name = OSDynamicCast(OSString, media->getProperty("BSD Name"));
    OSNumber *mjr = OSDynamicCast(OSNumber, media->getProperty("BSD Major"));
    OSNumber *mnr = OSDynamicCast(OSNumber, media->getProperty("BSD Minor"));
    if (!name || !mjr || !mnr || !name->getLength() || name->getLength() + 6 >= sizeof(candidatePath) ||
        !mediaOnBridge(media)) continue;
    candidate = static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue()));
    snprintf(candidatePath, sizeof(candidatePath), "/dev/%s", name->getCStringNoCopy());
  }
  iterator->release();
  if (matches != 1 || candidate == NODEV || strlen(candidatePath) + 1 > size) return 0;
  *device = candidate;
  strlcpy(path, candidatePath, size);
  return 1;
}
