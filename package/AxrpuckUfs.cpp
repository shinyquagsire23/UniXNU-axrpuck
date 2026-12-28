// SPDX-License-Identifier: BSD-2-Clause-Patent
// The internal storage (boot-arg ufs; without it 5). It holds Android and there is no EDL recovery: see AGENTS.md, rule 2.
//
//   ufs=0   nothing is mapped or read, all comes from the Mac
//   ufs=1   a look: the power, clock, controller and IOMMU state the boot firmware left. No write to any register, no command
//   ufs=2   then reads: takes over the idle controller as it is, wakes the link if the firmware left it in hibernate (NiobeUfs.h says which registers may be written) and reads the partition table and
//           pieces of rawdump and testparti into its own memory. Nothing of it is offered to visionOS
//   ufs=3   then the write test: a pattern into 64 MiB in the middle of testparti (kWritten), which must be empty or hold that pattern already, and back
//   ufs=4   no tests: reads of visionOS's system partition are answered from the packed copy in rawdump, instead of by the Mac over USB. Before the disk
//           appears, the copy's checksums and samples of it are compared with the Mac's; if anything differs, or later fails, the Mac answers as before
//   ufs=5   (default) as 4, and visionOS's Data partition lives in kArea, the 64 GiB behind the end of Android's filesystem: reads, writes and flushes. Without the two
//           markers there the Mac's Data is used. With them the Mac's copy is old, so an error there is an error and is never answered by the Mac
//           Then the disk's edges with its partition table are kept there, too, and from the next start on no Mac is needed: it is not asked for any block
//   ufs=6   as 5, but without markers the Mac's Data is first copied there and read back. Only into an area that scripts/storage/area.cpp has released (SHRINK.md)
//   ufs=7   as 6, on a puck that has none of this: a rehearsal for one whose filesystem was not made smaller. All must come from the Mac, nothing may be written
//
// No command here changes a setting of the storage. One wakes the chip (Ask::Wake), two write, into what gOut names, one empties the chip's write cache. ring() is the only place that starts a request, and it asks harmless() first.
// Any surprise stops the driver for good: no retry, no reset of the controller or the link.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <libkern/crypto/sha2.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "AxrpuckSmmu.h"
#include "AxrpuckWireless.h"
#include "NiobeUfs.h"
#include "QcomUsbBlockLocal.h"

namespace {
using namespace niobe_ufs;

const volatile uint8_t *mapReadOnly(uint64_t base, uint32_t bytes) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, bytes);
    IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) : nullptr;
    if (memory) memory->release();
    return map ? reinterpret_cast<const volatile uint8_t *>(map->getVirtualAddress()) : nullptr;   // kept
}
uint32_t rd(const volatile uint8_t *window, uint32_t at) {return *reinterpret_cast<const volatile uint32_t *>(window + at);}

bool look() {
    const volatile uint8_t *gcc = mapReadOnly(kGccUfs, kGccUfsBytes), *phy = mapReadOnly(kPhyGdsc, kPhyGdscBytes);
    if (!gcc || !phy) {printf("axrpuck ufs: no window\n"); return false;}
    const uint32_t reset = rd(gcc, kReset), power = rd(gcc, kHostGdsc), ahb = rd(gcc, kAhb);
    printf("axrpuck ufs: reset %#x, host power %#x, phy power %#x\n", reset, power, rd(phy, 0));
    char line[256];
    size_t used = 0;
    line[0] = 0;
    for (const Branch &b : kBranches) used += size_t(snprintf(line + used, sizeof line - used, " %s %#x", b.name, rd(gcc, b.at)));
    printf("axrpuck ufs: clocks%s\n", line);
    printf("axrpuck ufs: stream %#x %s\n", kStream, axrpuck_smmu_matched("ufs", kStream) ? "has an entry" : "has no entry");
    if (!readable(power, ahb, reset)) {printf("axrpuck ufs: the controller is off, not read\n"); return false;}
    const volatile uint8_t *host = mapReadOnly(kHost, kHostBytes);
    if (!host) {printf("axrpuck ufs: no host window\n"); return false;}
    for (const Branch &r : kHostRegisters) printf("axrpuck ufs: %s %#x\n", r.name, rd(host, r.at));
    printf("axrpuck ufs: look done\n");
    return true;
}

// ---- ufs=2
AxrpuckWindow gHost;
AxrpuckDma gDma;
unsigned gLinkErrors;   // the link repeats what was damaged; the request itself came through
bool gBlind;     // ufs=7
uint32_t sign(uint32_t lba) {return gBlind ? elsewhere(lba) : lba;}   // where to look for what says that something is there
bool gStopped;   // after a surprise: nothing is started any more
const Extent *gOut;   // what may be written: nothing, until writeTest() or prepareData() has seen that the table and the area are as expected

void put(uint32_t at, uint32_t value) {if (writable(at)) gHost.wr(at, value);}
uint64_t now() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns;}
bool until(uint32_t at, uint32_t mask, uint32_t value, unsigned ms) {
    for (const uint64_t end = now() + ms * 1000000ull;;) {
        const uint64_t t = now();
        if ((gHost.rd(at) & mask) == value) return true;
        if (t > end) return false;
        if (t + ms * 1000000ull < end + 1000000) IODelay(5); else IOSleep(1);                // after a millisecond it is a long one: leave the core to others
    }
}
bool surprise(const char *what) {
    gStopped = true;
    put(kRun, 0);
    const AxrpuckSmmuFault f = axrpuck_smmu_fault(&gDma.domain);
    printf("axrpuck ufs: STOPPED: %s (hcs %#x is %#x doorbell %#x run %#x link %#x %#x, fault %#x %#x at %#llx)\n", what, gHost.rd(kHcs), gHost.rd(kIs),
           gHost.rd(kDoorbell), gHost.rd(kRun), gHost.rd(kLinkCommand), gHost.rd(kLinkArg2), f.fsr, f.fsynr, f.address);
    if (gDma.domain.live) printf("axrpuck ufs: list %#x %#x %#x %#x, answer %#x\n", le32(gDma.va), le32(gDma.va + 8), le32(gDma.va + 16), le32(gDma.va + 28),
                                 be32(gDma.va + kCommandAt + kResponseAt));
    return false;
}

// The one write besides put(): behind asleep(), so only as the counterpart of what the firmware did last.
bool wakeLink() {
    const uint32_t last = gHost.rd(kLinkCommand), arg2 = gHost.rd(kLinkArg2);
    if (!asleep(last, arg2)) {printf("axrpuck ufs: the last link command was %#x (%#x), not hibernate: link left as it is\n", last, arg2); return true;}
    printf("axrpuck ufs: the link hibernates, waking it\n");
    put(kIs, kIsAwake | kIsLinkDone);
    gHost.wr(kLinkArg2 - 4, 0);
    gHost.wr(kLinkArg2, 0);
    gHost.wr(kLinkArg2 + 4, 0);
    gHost.wr(kLinkCommand, kLinkWake);
    if (!until(kIs, kIsAwake, kIsAwake, 500)) return surprise("the link does not wake");
    const uint32_t hcs = gHost.rd(kHcs), is = gHost.rd(kIs);
    printf("axrpuck ufs: link awake, hcs %#x is %#x\n", hcs, is);
    if (!wokeWell(hcs) || (is & kIsFatal)) return surprise("the link woke badly");
    put(kIs, is);
    return true;
}

bool takeOver() {
    if (!gHost.map(kHost, kHostBytes)) return false;
    if (!adoptable(gHost.rd(kHce), gHost.rd(kHcs), gHost.rd(kIs), gHost.rd(kDoorbell), gHost.rd(kTmDoorbell))) {
        printf("axrpuck ufs: not idle and ready, left alone\n");
        return false;
    }
    put(kIe, 0);
    if (!wakeLink()) return false;
    put(kRun, 0);
    if (!until(kRun, 1, 0, 100)) return surprise("the firmware's list does not stop");
    if (!axrpuck_dma_create("ufs", kStream, kBus, kMemory, &gDma, true)) return surprise("no address space of its own");
    put(kList, kBus);
    put(kListHi, 0);
    if (gHost.rd(kList) != kBus || gHost.rd(kListHi)) return surprise("list address");
    put(kIs, gHost.rd(kIs));
    put(kRun, 1);
    if (!until(kRun, 1, 1, 100) || !until(kHcs, kHcsReady, kHcsReady, 100)) return surprise("our list does not start");
    printf("axrpuck ufs: taken over\n");
    return true;
}

// One request and its answer. 0, judge()'s number, or ~0 when the driver has stopped.
uint32_t ring(Ask ask, uint32_t lba = 0, uint32_t blocks = 0) {
    uint8_t *list = gDma.va, *command = gDma.va + kCommandAt;
    if (gStopped) return ~0u;
    bzero(list, 1024);
    bzero(command, kCommandBytes);
    if (build(list, command, ask, lba, blocks) == ~0u || !harmless(list, command, gOut)) {surprise("a request that may not be sent"); return ~0u;}
    __asm__ volatile("dsb sy" ::: "memory");
    put(kDoorbell, 1);
    if (!until(kDoorbell, 1, 0, ask >= Ask::Write ? 30000 : 10000)) {surprise("no answer"); return ~0u;}
    __asm__ volatile("dsb sy" ::: "memory");
    const uint32_t is = gHost.rd(kIs), verdict = judge(list, command);
    if ((is & kIsFatal) && ((is & kIsFatal) != kIsLinkError || verdict)) {surprise("controller error"); return ~0u;}
    if ((is & kIsLinkError) && ++gLinkErrors <= 10) printf("axrpuck ufs: link error %u, corrected: %#x %#x %#x\n", gLinkErrors, gHost.rd(0x38), gHost.rd(0x3c), gHost.rd(0x40));
    put(kIs, is);
    return verdict;
}
bool good(const char *what, uint32_t verdict) {
    if (!verdict) return true;
    if (gStopped) return false;
    const uint8_t *a = gDma.va + kCommandAt + kResponseAt;
    printf("axrpuck ufs: %s: %#x, ocs %#x, answer %#x %#x %#x, sense %#x %#x %#x\n", what, verdict, le32(gDma.va + 8), be32(a), be32(a + 4), be32(a + 8), a[36], a[46], a[47]);
    return false;
}

// Reads `blocks` blocks from `lba` in pieces of a MiB over a pattern, so that bytes which never came are seen. How many bytes were not zero, or -1.
int64_t survey(uint32_t lba, uint32_t blocks, uint64_t *ns) {
    int64_t other = 0;
    *ns = 0;
    uint64_t *data = reinterpret_cast<uint64_t *>(gDma.va + kDataAt);
    for (uint32_t done = 0; done < blocks;) {
        const uint32_t n = blocks - done < kMostBlocks ? blocks - done : kMostBlocks;
        memset(data, 0xa5, n * kBlock);
        const uint64_t began = now();
        if (!good("read", ring(Ask::Read, lba + done, n))) return -1;
        *ns += now() - began;
        for (uint32_t i = 0; i < n * kBlock / 8; ++i) if (data[i]) ++other;
        done += n;
    }
    return other * 8;
}

bool powerMode(uint32_t *mode) {
    if (!good("power mode", ring(Ask::PowerMode))) return false;
    *mode = be32(gDma.va + kCommandAt + kResponseAt + 20);
    printf("axrpuck ufs: power mode %#x\n", *mode);
    return true;
}

// Takes the controller over and wakes the chip; true when it is this puck's storage with the known partition table.
bool begin() {
    if (!takeOver() || !good("ping", ring(Ask::Ping))) return false;
    printf("axrpuck ufs: the storage answers\n");
    uint32_t power = 0;
    if (!powerMode(&power)) return false;
    if ((power & 0xff) == kPowerDown) {
        uint32_t woke = ~0u;
        for (unsigned i = 0; i < 3 && woke && !gStopped; ++i) woke = ring(Ask::Wake);        // the first answer may be a notice of the last reset
        if (!good("wake", woke)) return false;
        IOSleep(50);
        if (!powerMode(&power)) return false;
    }
    if ((power & 0xff) != kActive) {printf("axrpuck ufs: neither active nor in power-down, this ends here\n"); put(kRun, 0); return false;}
    uint32_t ready = ~0u;
    for (unsigned i = 0; i < 5 && ready && !gStopped; ++i) ready = ring(Ask::Ready);         // the first answers may be a notice of the last reset
    if (!good("ready", ready) || !good("capacity", ring(Ask::Capacity))) return false;
    const uint8_t *data = gDma.va + kDataAt;
    printf("axrpuck ufs: %u blocks of %u bytes\n", be32(data) + 1, be32(data + 4));
    if (be32(data) + 1 != kUnitBlocks || be32(data + 4) != kBlock) {surprise("another size than this puck's"); return false;}
    if (!good("table", ring(Ask::Read, kTable.first, kTable.blocks))) return false;
    const unsigned wrong = checkTable(data);
    printf("axrpuck ufs: partition table: %u, crc of its %u blocks %#x\n", wrong, kTable.blocks, crc32(data, kTable.blocks * kBlock));
    if (wrong) {surprise("the partition table is not the known one"); return false;}
    return true;
}

bool readSome() {
    if (!begin()) return false;
    for (const Extent &e : kExtents) {
        const uint32_t places[] = {0, e.blocks / 2, e.blocks - 16384};                       // 64 MiB each
        for (const uint32_t at : places) {
            uint64_t ns;
            const int64_t other = survey(e.first + at, 16384, &ns);
            if (other < 0) return false;
            printf("axrpuck ufs: %s +%u: 64 MiB in %llu ms, %lld bytes not zero\n", e.name, at, ns / 1000000, other);
        }
        uint64_t ns = 0, sum = 0;
        for (uint32_t i = 0; i < 500; ++i) {if (survey(e.first + i * 7919 % e.blocks, 1, &ns) < 0) return false; sum += ns;}
        printf("axrpuck ufs: %s: a block here and there takes %llu us\n", e.name, sum / 500000);
    }
    const AxrpuckSmmuFault f = axrpuck_smmu_fault(&gDma.domain);
    printf("axrpuck ufs: reads done (hcs %#x is %#x fault %#x)\n", gHost.rd(kHcs), gHost.rd(kIs), f.fsr);
    return true;
}

constexpr uint32_t kSteps[] = {kMostBlocks, 1};
// Reads kWritten in pieces of `step` blocks. Words that are neither zero nor the pattern in *wrong, zero ones in *zero.
bool compare(uint32_t step, uint64_t *zero, uint64_t *wrong, uint64_t *ns) {
    const uint64_t *data = reinterpret_cast<const uint64_t *>(gDma.va + kDataAt);
    *zero = *wrong = *ns = 0;
    for (uint32_t done = 0; done < kWritten.blocks; done += step) {
        memset(gDma.va + kDataAt, 0xa5, step * kBlock);
        const uint64_t began = now();
        if (!good("read", ring(Ask::Read, kWritten.first + done, step))) return false;
        *ns += now() - began;
        for (uint32_t b = 0; b < step; ++b)
            for (uint32_t w = 0; w < 512; ++w) {
                const uint64_t is = data[b * 512 + w];
                if (!is) ++*zero;
                else if (is != patternWord(kWritten.first + done + b, w)) ++*wrong;
            }
    }
    return true;
}
bool write(uint32_t first, uint32_t blocks, uint64_t *ns) {
    uint64_t *data = reinterpret_cast<uint64_t *>(gDma.va + kDataAt);
    for (uint32_t b = 0; b < blocks; ++b) for (uint32_t w = 0; w < 512; ++w) data[b * 512 + w] = patternWord(first + b, w);
    const uint64_t began = now();
    const bool well = good("write", ring(Ask::Write, first, blocks));
    *ns += now() - began;
    return well;
}

void writeTest() {
    uint64_t zero, wrong, ns, small = 0;
    constexpr uint64_t kWords = uint64_t(kWritten.blocks) * 512;
    constexpr uint32_t kSmall = 256;                                                         // the last MiB goes out block by block
    if (!compare(kMostBlocks, &zero, &wrong, &ns)) return;
    printf("axrpuck ufs: write test at %u, %u blocks: before, %llu of %llu words are zero, %llu are neither zero nor the pattern\n", kWritten.first, kWritten.blocks,
           zero, kWords, wrong);
    if (wrong) {printf("axrpuck ufs: the area holds something else: not written\n"); return;}
    ns = 0;
    gOut = &kWritten;
    bool well = true;
    for (uint32_t done = 0; well && done < kWritten.blocks - kSmall; done += kMostBlocks) well = write(kWritten.first + done, kMostBlocks, &ns);
    for (uint32_t done = kWritten.blocks - kSmall; well && done < kWritten.blocks; ++done) well = write(kWritten.first + done, 1, &small);
    gOut = nullptr;
    if (!well) {surprise("a write failed"); return;}
    printf("axrpuck ufs: written: 63 MiB in %llu ms, a single block in %llu us\n", ns / 1000000, small / kSmall / 1000);
    for (const uint32_t step : kSteps) {
        if (!compare(step, &zero, &wrong, &ns)) return;
        printf("axrpuck ufs: read back, %u blocks at a time, in %llu ms: %llu words zero, %llu wrong\n", step, ns / 1000000, zero, wrong);
        if (zero || wrong) {surprise("what was written does not come back"); return;}
    }
    printf("axrpuck ufs: write test GOOD\n");
}

// ---- ufs=4
Packed gPacked;
uint32_t *gMap;
IOLock *gLock;
qcom_usb_block_local *gHead, *gTail;
bool gServing;                 // the system comes from here; under gLock
const Disk *gDisk = kDisks;     // how large it is: set with gData, before the disk exists
bool gData;                    // Data lives here, from the first request to the last: an error is an error, the Mac's copy is old. Set before the disk exists
struct Count {const char *name; uint64_t n, bytes, ns, longest;} gCounts[] = {{"system", 0, 0, 0, 0}, {"data read", 0, 0, 0, 0}, {"data written", 0, 0, 0, 0}, {"flushed", 0, 0, 0, 0}};
uint64_t gBack, gFailed;
bool gAlone;                   // the whole disk is here, no Mac is asked for any of it. Set before the disk exists

// The chip may turn a request down (busy, a notice): the same again does no harm.
bool again(Ask ask, uint32_t lba = 0, uint32_t blocks = 0) {
    for (unsigned i = 0; i < 3 && !gStopped; ++i) {if (good("request", ring(ask, lba, blocks))) return true; IOSleep(10);}
    return false;
}

// Blocks of the system partition into gDma's data memory: at most `most`, and no further than one piece. How many, or 0 when they must come from the Mac.
uint32_t fetch(uint32_t block, uint32_t most) {
    uint32_t run = 0;
    const uint32_t at = place(gPacked, gMap, block, &run), n = most < run ? most : run;
    if (!at) return 0;
    if (at == kHole) bzero(gDma.va + kDataAt, n * kBlock);
    else if (!again(Ask::Read, at, n)) return 0;
    return n;
}

bool answer(qcom_usb_block_local *r) {
    uint32_t block = 0;
    if (r->what != kQcomUsbBlockLocalRead || !inSystem(r->block, r->count, &block)) return false;
    const uint64_t bytes = r->count * 512;
    uint32_t skip = uint32_t((r->block - kSystemSector) % 8 * 512);
    for (uint64_t done = 0; done < bytes; skip = 0) {
        const uint64_t left = (skip + bytes - done + kBlock - 1) / kBlock;
        const uint32_t n = fetch(block, left < kMostBlocks ? uint32_t(left) : kMostBlocks);
        if (!n) return false;
        const uint32_t have = n * kBlock - skip, give = bytes - done < have ? uint32_t(bytes - done) : have;
        if (r->buffer->writeBytes(done, gDma.va + kDataAt + skip, give) != give) return false;
        done += give;
        block += n;
    }
    return true;
}

// A read or write of Data, or a read of the disk's first or last MiB, of any length and place. The disk has sectors of 512 bytes, the storage blocks of 4096: what does not fit is read first.
bool answerRegion(qcom_usb_block_local *r, const Region &region) {
    const bool write = r->what == kQcomUsbBlockLocalWrite;
    if (!within(region, r->block, r->count) || (write && !region.writes)) return false;
    const uint64_t from = (r->block - region.sector) * 512, bytes = r->count * 512;
    uint8_t *data = gDma.va + kDataAt;
    for (uint64_t done = 0; done < bytes;) {
        const uint32_t skip = uint32_t((from + done) % kBlock), lba = region.first + uint32_t((from + done) / kBlock), room = kMostBlocks * kBlock - skip;
        const uint32_t n = bytes - done < room ? uint32_t(bytes - done) : room, blocks = (skip + n + kBlock - 1) / kBlock;
        if ((!write || skip || n % kBlock) && !again(Ask::Read, lba, blocks)) return false;
        if (write) {
            if (r->buffer->readBytes(done, data + skip, n) != n || !again(r->through ? Ask::Write : Ask::WriteBack, lba, blocks)) return false;
        } else if (r->buffer->writeBytes(done, data + skip, n) != n) return false;
        done += n;
    }
    return true;
}

void serveThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "ufs-disk");
    for (uint64_t told = now();;) {
        IOLockLock(gLock);
        while (!gHead) IOLockSleep(gLock, &gHead, THREAD_UNINT);
        qcom_usb_block_local *r = gHead;
        gHead = r->next;
        if (!gHead) gTail = nullptr;
        const bool serving = gServing;
        IOLockUnlock(gLock);
        const bool flush = r->what == kQcomUsbBlockLocalFlush, data = flush || (gData && gDisk->touchesData(r->block, r->count));
        const uint64_t began = now(), bytes = r->count * 512;
        const bool well = flush ? again(Ask::Flush) : data ? answerRegion(r, gDisk->data()) : serving && (answer(r) || (gAlone && !gStopped && (answerRegion(r, gDisk->head()) || answerRegion(r, gDisk->tail()))));
        const uint64_t ended = now();
        if (well) {
            Count &c = gCounts[flush ? 3 : !data ? 0 : r->what == kQcomUsbBlockLocalWrite ? 2 : 1];
            ++c.n; c.bytes += bytes; c.ns += ended - began;
            if (ended - began > c.longest) c.longest = ended - began;
        } else if (data) {
            if (!gFailed++) printf("axrpuck ufs: DATA FAILED: request %u at sector %llu, %llu; the Mac's copy is older and is not used\n", r->what, r->block, r->count);
        } else {
            if (!gBack++ && gAlone) printf("axrpuck ufs: FAILED: request %u at sector %llu, %llu, outside Data\n", r->what, r->block, r->count);
        }
        if (!well && gStopped && serving) {
            IOLockLock(gLock);
            gServing = false;
            IOLockUnlock(gLock);
            printf("axrpuck ufs: the system %s\n", gAlone ? "is gone, too" : "comes from the Mac again");
        }
        qcom_usb_block_local_done(r, well ? kQcomUsbBlockLocalGood : data || gAlone ? kQcomUsbBlockLocalFailed : kQcomUsbBlockLocalAskHost);   // r is gone after this
        if (ended - told > 30000000000ull) {
            told = ended;
            for (const Count &c : gCounts) if (c.n) printf("axrpuck ufs: %s: %llu, %llu MiB, %llu us each, longest %llu us\n", c.name, c.n, c.bytes >> 20, c.ns / c.n / 1000, c.longest / 1000);
            if (gBack || gFailed) printf("axrpuck ufs: %llu %s, %llu of Data failed\n", gBack, gAlone ? "others failed" : "given back to the Mac", gFailed);
        }
    }
}

bool sumIs(const void *data, size_t bytes, const uint8_t *want) {
    SHA256_CTX c;
    uint8_t is[SHA256_DIGEST_LENGTH];
    SHA256_Init(&c);
    SHA256_Update(&c, data, bytes);
    SHA256_Final(is, &c);
    return !memcmp(is, want, sizeof is);
}

// With a host, samples are compared with its disk. *sum: over those samples, for a start without one.
bool prepareSystem(bool (*host)(uint64_t, uint32_t, void *), uint64_t *sum) {
    constexpr uint32_t kSamples = 64, kSampleBlocks = 32;                                     // 128 KiB each, evenly over the partition, the last one at its end
    const uint8_t *data = gDma.va + kDataAt;
    if (!good("header", ring(Ask::Read, sign(kExtents[0].first), 1 + kMapBlocks))) return false;
    if (!readPacked(data, &gPacked)) {printf("axrpuck ufs: no packed system in rawdump\n"); return false;}
    if (!sumIs(data, 0x70, data + 0x70) || !sumIs(data + kBlock, kSystemPieces * 4, data + 0x50)) {printf("axrpuck ufs: the packed system's header or map is damaged\n"); return false;}
    if (!gMap) gMap = static_cast<uint32_t *>(IOMallocData(kSystemPieces * 4));
    uint8_t *theirs = static_cast<uint8_t *>(IOMallocData(kSampleBlocks * kBlock));
    if (!gMap || !theirs) return false;
    memcpy(gMap, data + kBlock, kSystemPieces * 4);
    const uint64_t last = kSystemBytes / kBlock - kSampleBlocks;
    uint32_t same = 0, holes = 0;
    *sum = 1;
    for (uint32_t i = 0; i < kSamples; ++i) {
        const uint32_t block = uint32_t(last * i / (kSamples - 1));
        if (host && !host(kSystemSector + uint64_t(block) * 8, kSampleBlocks * 8, theirs)) {printf("axrpuck ufs: the Mac does not answer\n"); break;}
        uint32_t done = 0;
        while (done < kSampleBlocks) {
            const uint32_t n = fetch(block + done, kSampleBlocks - done);
            if (!n || (host && memcmp(theirs + done * kBlock, data, n * kBlock))) break;
            *sum = mix(*sum, reinterpret_cast<const uint64_t *>(data), n * 512);
            done += n;
        }
        if (done < kSampleBlocks) {printf("axrpuck ufs: block %u of the system is not to be read or differs from the Mac's\n", block + done); break;}
        if (gMap[block / kPieceBlocks] == kHole) ++holes;
        ++same;
    }
    IOFreeData(theirs, kSampleBlocks * kBlock);
    printf("axrpuck ufs: packed system: %u of %u pieces stored, %u of %u samples %s (%u in holes)\n", gPacked.stored, kSystemPieces, same, kSamples,
           host ? "like the Mac's" : "read", holes);
    return same == kSamples;
}

// ---- ufs=5 and 6: Data
// 16 pieces of 1 MiB evenly over the whole area, its first and last included, all written before the first is read: a write that lands in another place shows.
bool tryArea() {
    constexpr uint32_t kPieces = 16;
    uint64_t *data = reinterpret_cast<uint64_t *>(gDma.va + kDataAt), ns = 0, wrong = 0;
    for (uint32_t i = 0; i < kPieces; ++i) if (!write(kArea.first + uint32_t(uint64_t(kArea.blocks - kMostBlocks) * i / (kPieces - 1)), kMostBlocks, &ns)) return false;
    for (uint32_t i = 0; i < kPieces; ++i) {
        const uint32_t first = kArea.first + uint32_t(uint64_t(kArea.blocks - kMostBlocks) * i / (kPieces - 1));
        memset(data, 0xa5, kMostBlocks * kBlock);
        if (!good("read", ring(Ask::Read, first, kMostBlocks))) return false;
        for (uint32_t w = 0; w < kMostBlocks * 512; ++w) if (data[w] != patternWord(first + w / 512, w % 512)) ++wrong;
    }
    printf("axrpuck ufs: the area at %u, %u blocks: %u MiB written in %llu ms and read back, %llu words wrong\n", kArea.first, kArea.blocks, kPieces, ns / 1000000, wrong);
    return !wrong;
}

// The Mac's Data into the area, everything read back, and only then the markers. The disk does not exist yet, so nothing changes meanwhile.
bool copyData(bool (*host)(uint64_t, uint32_t, void *), const uint8_t *guid, const Disk &disk) {
    constexpr uint32_t kStep = 32;                                                           // blocks the Mac sends at once
    uint8_t *data = gDma.va + kDataAt;
    const uint64_t *words = reinterpret_cast<const uint64_t *>(data);
    uint64_t sent = 1, back = 1, began = now();
    if (!tryArea()) return false;                                                            // this also ends any old marker
    for (uint32_t done = 0; done < disk.blocks; done += kMostBlocks) {
        for (uint32_t at = 0; at < kMostBlocks; at += kStep)
            if (!host(kDataSector + uint64_t(done + at) * 8, kStep * 8, data + at * kBlock)) {printf("axrpuck ufs: the Mac does not answer at block %u\n", done + at); return false;}
        sent = mix(sent, words, kMostBlocks * 512);
        if (!good("copy", ring(Ask::WriteBack, kDataFirst + done, kMostBlocks))) return false;
        if (!((done + kMostBlocks) % 524288)) printf("axrpuck ufs: copied %u of %u MiB in %llu s\n", (done + kMostBlocks) / 256, disk.blocks / 256, (now() - began) / 1000000000);
    }
    if (!good("flush", ring(Ask::Flush))) return false;
    began = now();
    for (uint32_t done = 0; done < disk.blocks; done += kMostBlocks) {
        memset(data, 0xa5, kMostBlocks * kBlock);
        if (!good("read back", ring(Ask::Read, kDataFirst + done, kMostBlocks))) return false;
        back = mix(back, words, kMostBlocks * 512);
    }
    printf("axrpuck ufs: read back in %llu s: %#llx, sent %#llx\n", (now() - began) / 1000000000, back, sent);
    if (back != sent) return false;
    for (const uint32_t at : kMarkers) {
        makeMarker(data, guid, disk);
        if (!good("marker", ring(Ask::Write, at, 1))) return false;
    }
    return good("flush", ring(Ask::Flush));
}

bool markersThere(const uint8_t *guid, const Disk &disk) {
    for (const uint32_t at : kMarkers) if (!good("marker", ring(Ask::Read, sign(at), 1)) || !isMarker(gDma.va + kDataAt, guid, disk)) return false;
    return true;
}

bool released() {
    for (const uint32_t at : kMarkers) if (!good("release", ring(Ask::Read, sign(at), 1)) || !isPermit(gDma.va + kDataAt)) return false;
    return true;
}

bool prepareData(bool (*host)(uint64_t, uint32_t, void *), bool copy) {
    uint8_t *table = static_cast<uint8_t *>(IOMallocData(34 * 512));
    const uint8_t *guid = nullptr;
    const Disk *disk = nullptr;
    bool there = false;
    if (!table) return false;
    if (!host(0, 34, table) || !(disk = hostData(table, &guid))) printf("axrpuck ufs: the Mac's disk has no Data where it is expected\n");
    else if (markersThere(guid, *disk)) {there = true; if (copy) printf("axrpuck ufs: Data is here already, not copied again\n");}
    else if (!copy) printf("axrpuck ufs: no Data in the area; the Mac's is used\n");
    else if (!released()) printf("axrpuck ufs: the area was not released from Android (SHRINK.md): nothing is written, the Mac's Data is used\n");
    else {
        gOut = &kArea;
        there = copyData(host, guid, *disk) && markersThere(guid, *disk);
        printf("axrpuck ufs: copy of Data %s\n", there ? "GOOD" : "FAILED, the Mac's is used");
    }
    gOut = there ? &kArea : nullptr;
    if (there) gDisk = disk;
    IOFreeData(table, 34 * 512);
    return there;
}

// ---- The disk without a Mac
// One of the disk's edges into the area, and back; its checksum, or 0.
uint64_t copyEdge(bool (*host)(uint64_t, uint32_t, void *), const Region &edge) {
    uint8_t *data = gDma.va + kDataAt;
    const uint64_t *words = reinterpret_cast<const uint64_t *>(data);
    for (uint32_t at = 0; at < kEdgeSectors; at += 256) if (!host(edge.sector + at, 256, data + at * 512)) return 0;
    if (edge.sector && memcmp(data + (kEdgeSectors - 1) * 512, "EFI PART", 8)) return 0;     // the second table's header is the disk's last sector
    const uint64_t sum = mix(1, words, kEdgeBlocks * 512);
    if (!good("edge", ring(Ask::Write, edge.first, kEdgeBlocks))) return 0;
    memset(data, 0xa5, kEdgeBlocks * kBlock);
    return good("edge", ring(Ask::Read, edge.first, kEdgeBlocks)) && mix(1, words, kEdgeBlocks * 512) == sum ? sum : 0;
}
void keepDisk(bool (*host)(uint64_t, uint32_t, void *), uint64_t system) {
    uint8_t *data = gDma.va + kDataAt;
    memset(data, 0, kBlock);
    bool well = good("record", ring(Ask::Write, gDisk->recordAt(), 1));
    Record record = {0, 0, system};
    well = well && (record.head = copyEdge(host, gDisk->head())) && (record.tail = copyEdge(host, gDisk->tail()));
    if (well) {makeRecord(data, record, *gDisk); well = good("record", ring(Ask::Write, gDisk->recordAt(), 1)) && good("flush", ring(Ask::Flush));}
    printf("axrpuck ufs: the disk's partition table %s\n", well ? "is kept here now: the next start needs no Mac" : "could not be kept here");
}
bool wholeDisk(const Disk &disk) {
    uint8_t *data = gDma.va + kDataAt, guid[16];
    const uint64_t *words = reinterpret_cast<const uint64_t *>(data);
    const uint8_t *in = nullptr;
    Record record;
    uint64_t system = 0;
    if (!good("record", ring(Ask::Read, sign(disk.recordAt()), 1))) return false;
    if (!readRecord(data, &record, disk)) return false;
    if (!good("edge", ring(Ask::Read, disk.tail().first, kEdgeBlocks)) || mix(1, words, kEdgeBlocks * 512) != record.tail) return false;
    if (!good("edge", ring(Ask::Read, disk.head().first, kEdgeBlocks)) || mix(1, words, kEdgeBlocks * 512) != record.head || hostData(data, &in) != &disk) return false;
    memcpy(guid, in, sizeof guid);
    if (!markersThere(guid, disk) || !prepareSystem(nullptr, &system) || system != record.system) return false;
    gDisk = &disk;
    return true;
}

bool gBegun;
bool serve() {
    thread_t thread = nullptr;
    if (kernel_thread_start(serveThread, nullptr, &thread) != KERN_SUCCESS) {gServing = gData = gAlone = false; gOut = nullptr; put(kRun, 0); return false;}
    thread_deallocate(thread);
    return true;
}

unsigned gMode = 5;            // without a packed system and without the markers it reads a few blocks, writes nothing and leaves all to the Mac

void ufsThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "ufs");
    IOSleep(60000);   // the log leaves the device by then: the last line names a read that never returned
    printf("axrpuck ufs: looking\n");
    IOSleep(1000);
    if (!look() || gMode < 2) return;
    IOSleep(1000);
    if (readSome() && gMode == 3) writeTest();
    if (gHost.va && gDma.domain.live) put(kRun, 0);
    printf("axrpuck ufs: end\n");
}
}  // namespace

extern "C" void axrpuck_ufs_start(void) {
    PE_parse_boot_argn("ufs", &gMode, sizeof gMode);
    if (gMode < 1 || gMode > 3) return;                                                     // the others start with the disk, below
    thread_t thread = nullptr;
    if (kernel_thread_start(ufsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

// ---- For the USB disk (QcomUsbBlockLocal.h)
extern "C" uint64_t qcom_usb_block_local_alone(void) {
    PE_parse_boot_argn("ufs", &gMode, sizeof gMode);
    if (gMode < 4 || gMode > 7) return 0;
    gBlind = gMode == 7;
    const uint64_t began = now();
    gLock = IOLockAlloc();
    gBegun = gLock && look() && begin();
    if (!gBegun || gMode < 5) return 0;
    // The markers fit one size only. What an older, smaller disk left where Data is now is therefore nothing to go by.
    if (!wholeDisk(kDisks[1]) && !wholeDisk(kDisks[0])) {printf("axrpuck ufs: no record of the whole disk here: the Mac is needed\n"); return 0;}
    gServing = gData = gAlone = true;
    gOut = &kArea;
    if (!serve()) {gBegun = false; return 0;}
    printf("axrpuck ufs: the whole disk is here, Data of %u GiB (ready in %llu ms)\n", (gDisk->blocks + 131072) / 262144, (now() - began) / 1000000);
    return gDisk->sectors() * 512;
}
extern "C" bool qcom_usb_block_local_start(bool (*host)(uint64_t, uint32_t, void *)) {
    const uint64_t began = now();
    uint64_t system = 0;
    if (!gBegun || gStopped) return false;
    gServing = prepareSystem(host, &system);
    gData = !gStopped && gMode > 4 && prepareData(host, gMode >= 6);
    if (gServing && gData && !gStopped) keepDisk(host, system);
    if (gStopped) gServing = gData = false;
    if (!gServing && !gData) {if (!gStopped) put(kRun, 0); return false;}
    if (!serve()) return false;
    printf("axrpuck ufs: the system comes from %s, Data from %s (ready in %llu ms)\n", gServing ? "rawdump" : "the Mac", gData ? "the puck" : "the Mac", (now() - began) / 1000000);
    return true;
}
extern "C" bool qcom_usb_block_local_take(qcom_usb_block_local *request) {
    uint32_t block;
    const bool data = gData && (request->what == kQcomUsbBlockLocalFlush || gDisk->touchesData(request->block, request->count));
    if (!gAlone && !data && (request->what != kQcomUsbBlockLocalRead || !inSystem(request->block, request->count, &block))) return false;
    IOLockLock(gLock);
    const bool taken = data || gAlone || gServing;
    if (taken) {
        request->next = nullptr;
        if (gTail) gTail->next = request; else gHead = request;
        gTail = request;
        IOLockWakeup(gLock, &gHead, true);
    }
    IOLockUnlock(gLock);
    return taken;
}
extern "C" void qcom_usb_block_local_written(uint64_t block, uint64_t count) {
    if (!touchesSystem(block, count)) return;
    IOLockLock(gLock);
    const bool was = gServing;
    gServing = false;                                                                        // what is still queued goes back to the Mac, behind the write
    IOLockUnlock(gLock);
    if (was) printf("axrpuck ufs: visionOS writes to its system (sector %llu, %llu): the Mac answers from now on\n", block, count);
}
