// SPDX-License-Identifier: BSD-2-Clause-Patent
// The audio DSP (ADSP, LPASS) of the puck. It runs the USB-C power delivery stack (the charger_pd protection domain): the port's
// alternate mode, orientation and DisplayPort hot plug reach us only through its PMIC GLINK channel. Boot argument adsp=1 surveys what
// the boot stages left (SMEM items, the DSP's SMP2P state, the AOSS mailbox) and writes nothing. adsp=2 starts the DSP from the images
// the GPU add-on carries (/private/var/ngpu/fw) and brings up GLINK for the router link (AxrpuckQrtr.c) and the altmode client (AxrpuckAltmode.c).
//
// Ported from UniXNU-sheng's AdspProbe.cpp (SM8550). The niobe facts come from the Android live devicetree
// (captures/dt/android-live.dts):
// - remoteproc-adsp@03000000 (qcom,niobe-adsp-pas): PAS id 1 for adsp.mbn in adsp_region 0x9dc00000 + 0x2800000, and id 36 for
//   adsp_dtb.mbn in q6_adsp_dtb_region 0x9db80000 + 0x80000. Both regions lie inside the UEFI map's PIL_Reserved, so XNU never
//   treats them as RAM.
// - Proxy supplies cx = lcx.lvl and mx = lmx.lvl at RPMH_REGULATOR_LEVEL_TURBO (384), plus the AOSS load_state "adsp".
// - SMEM 0x81d00000 + 0x200000 with TCSR mutex 3 (0x1f40000, stride 0x1000).
// - SMP2P items 443 (in) and 429 (out), remote pid 2.
// - IPCC 0x404000 (SPI 229): LPASS client 3 with signal 0 for GLINK and 2 for SMP2P.
// - GLINK items 478 (descriptor), 479 (our FIFO), 480 (the DSP's FIFO).
//
// Unlike sheng, the RPMh votes and the AOSS message go through the GPU driver's shared helpers (Sm8750Rpmh, Sm8750AossQmp). Those take
// the DRV-2 and QMP lock words the GPU start sequence takes, so the two never program the same TCS or mailbox at once. Both poll, so
// the only interrupt here is the IPCC doorbell.
//
// Design: one kernel thread owns every step and all protocol state. The interrupt handler only acknowledges the IPCC, records which
// doorbell rang and wakes the thread. Clients register channels and queue sends from any thread; their callbacks run on this thread.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
extern "C" {
#include "QcomGlink.h"
#include "QcomMdt.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "AxrpuckAdsp.h"
}
#include "Sm8750AossQmp.h"
#include "Sm8750Rpmh.h"

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
// The images as files from the GPU add-on (AxrpuckAdspFirmware.c): too large for the kernel's own segments.
extern "C" {
int axrpuck_fw_load(const char *path, uint8_t **bytes, uint64_t *size);
void axrpuck_fw_free(uint8_t *bytes, uint64_t size);
// The lock word the GPU's QMP message takes (Adreno830Start.cpp); one weak copy survives the link.
__attribute__((weak)) volatile uint32_t sm8750_aoss_qmp_owner;
}

// [0] stage (see Stage; negative: the step that failed), [1] last error, [2] IPCC interrupts, [3] the DSP's slave-kernel bits (-1 no
// item), [4] items (bit 0 SMP2P in 443, 1 out 429, 2 GLINK 478, 3 479, 4 480, 8 our partition, 9 global partition), [5] QMP result,
// [6] AOSS link bits, [7] adsp.mbn KiB, [8] ms from the start call to "ready", [9] GLINK messages in, [10] out, [11] channels up (bit
// per client) | version agreed << 14 | link broken << 15, [12] channel opens nobody serves, [13] last SCM x0, [14] its x1, [15] votes:
// lcx index | lmx index << 8 | RPMh result << 16
extern "C" {volatile int32_t native_adsp_stats[16]; char native_adsp_text[96];}

namespace {
enum Stage {
    StMapped = 1, StSurveyed = 2, StFirmware = 3, StSmp2p = 4, StDoorbells = 5, StLoadState = 6, StRails = 7, StDtb = 8, StLoaded = 9,
    StStarted = 10, StReady = 11, StGlink = 12, StChannel = 13,
};
const char *const kStageNames[] = {"none", "mapped", "surveyed", "firmware", "smp2p", "doorbells", "load_state", "rails", "dtb",
                                   "loaded", "started", "ready", "glink", "channel"};
constexpr uint64_t kSmem = 0x81d00000, kSmemSize = 0x200000, kMutex = 0x1f40000 + 3 * 0x1000, kIpcc = 0x404000, kAoss = 0xc300000;
constexpr uint64_t kRscDrv = 0x17a20000, kCmdDb = 0x81c60000;
constexpr uint64_t kAdspBase = 0x9dc00000, kAdspSize = 0x2800000, kDtbBase = 0x9db80000, kDtbSize = 0x80000;
constexpr uint32_t kPasAdsp = 1, kPasDtb = 36, kRemotePid = 2, kItemIn = 443, kItemOut = 429, kItemCrash = 423;
constexpr uint32_t kItemGlinkDesc = 478, kItemGlinkTx = 479, kItemGlinkRx = 480, kGlinkFifo = 0x4000;
constexpr uint32_t kSpiIpcc = 229, kTurbo = 384, kQmpOwner = 0x41445350;  // 'ADSP'
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1, kHandover = 1u << 2;
constexpr uint32_t kEvSmp2p = 1, kEvGlink = 2, kEvSend = 16;
constexpr unsigned kClients = 4, kQueue = 8;

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmap(Window &w) {if (w.map) w.map->release(); w = {};}
uint32_t rd(const Window &w, uint64_t at) {return *reinterpret_cast<volatile uint32_t *>(w.va + at);}
void wr(const Window &w, uint64_t at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(w.va + at) = value; __asm__ volatile("dsb sy" ::: "memory");}
void note(const char *prefix, const char *text) {
    size_t at = 0;
    for (; prefix[at] && at < sizeof native_adsp_text - 1; ++at) native_adsp_text[at] = prefix[at];
    for (size_t i = 0; text[i] && at < sizeof native_adsp_text - 1; ++i) native_adsp_text[at++] = text[i];
    native_adsp_text[at] = 0;
}
// Every stage change and failure goes to the console (printf reaches the USB log; IOLog does not). Thread context only.
void stage(int value) {
    native_adsp_stats[0] = value;
    printf("axrpuck adsp: %s\n", value > 0 && value <= StChannel ? kStageNames[value] : "?");
}
void fail(int step, int error) {
    native_adsp_stats[1] = error;
    native_adsp_stats[0] = -step;
    printf("axrpuck adsp: failed at %s (%d) x0 %d x1 %d %s\n", step > 0 && step <= StChannel ? kStageNames[step] : "?", error,
           native_adsp_stats[13], native_adsp_stats[14], native_adsp_text);
}

Window gSmemW, gMutex, gIpcc, gAoss, gRsc, gDb;
QcomSmem gSmem;
QcomSmemPartition gPart;
int gStopEntry = -1;
bool gGlinkStarted;
volatile uint32_t gPending;

// ---- clients ----
struct Message {uint32_t length; uint8_t data[AXRPUCK_ADSP_MAX_MESSAGE];};
}  // namespace
struct AxrpuckAdspChannel {
    char name[QCOM_GLINK_NAME];
    uint32_t intent_size, intent_count;
    int initiator;
    AxrpuckAdspClient client;
    void *context;
    uint8_t *storage;
    QcomGlinkChannel *glink;
    Message *queue;  // kQueue slots
    uint32_t head, count;
};
namespace {
uint32_t gClientCount;
IOLock *gClientLock;

void wake(uint32_t bits) {
    __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

// ---- the interrupt: acknowledge, record, wake ----
void ipccIrq(void *) {
    uint32_t bits = 0;
    for (unsigned n = 0; n < 32; ++n) {
        const uint32_t id = rd(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
        if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
    }
    native_adsp_stats[2] = native_adsp_stats[2] + 1;
    if (bits) wake(bits);
}

// Waits for an event up to ms milliseconds; returns the event bits (0: the deadline passed).
uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
    if (bits) {clear_wait(current_thread(), THREAD_AWAKENED); return bits;}
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0, __ATOMIC_ACQ_REL);
}

void ring(uint32_t client, uint32_t signal) {wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal));}
void kickGlink(void *) {ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP);}
void kickSmp2p() {ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P);}

// ---- SMEM helpers (allocation under the TCSR hardware mutex) ----
bool lockSmem() {
    for (unsigned i = 0; i < 1000; ++i) {
        wr(gMutex, 0, 1);
        if (rd(gMutex, 0) == 1) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() {wr(gMutex, 0, 0);}
int allocItem(uint16_t item, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, item, size);
    unlockSmem();
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}

void readCrashReason() {
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
        qcom_smem_find(&gSmem, &global, kItemCrash, &at, &size) || !size)
        return;
    char text[80];
    size_t n = 0;
    for (; n < sizeof text - 1 && n < size; ++n) {const char c = (char)gSmemW.va[at + n]; if (!c) break; text[n] = c >= 32 && c < 127 ? c : '.';}
    text[n] = 0;
    if (n) {note("crash: ", text); printf("axrpuck adsp: %s\n", native_adsp_text);}
}

// ---- the survey (adsp=1, and the first step of 2): reads only ----
void survey() {
    int32_t bits = 0;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart)) {
        bits |= 1 << 8;
        const uint16_t ids[5] = {kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx};
        for (unsigned i = 0; i < 5; ++i) if (item(ids[i], nullptr)) bits |= 1 << i;
    }
    QcomSmemPartition global;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) bits |= 1 << 9;
    native_adsp_stats[4] = bits;
    native_adsp_stats[3] = -1;
    if (volatile uint8_t *in = item(kItemIn, nullptr)) {
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0; view.remote_pid = kRemotePid;
        const int index = qcom_smp2p_check_in(view.in, 0, kRemotePid) ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
        if (index >= 0) native_adsp_stats[3] = (int32_t)qcom_smp2p_in_value(&view, index);
    }
    const uint32_t up = 0xffff;
    native_adsp_stats[6] = (rd(gAoss, 0) == 0x4d41494cu ? 1 : 0) << 4 | (rd(gAoss, 0xc) == up) << 0 | (rd(gAoss, 0x24) == up) << 1 |
                           (rd(gAoss, 0x14) == up) << 2 | (rd(gAoss, 0x2c) == up) << 3;
    readCrashReason();
    printf("axrpuck adsp: survey items %#x slave %d aoss %#x rsc %#x\n", bits, native_adsp_stats[3], native_adsp_stats[6], rd(gRsc, 0));
}

// ---- RPMh and AOSS through the GPU driver's helpers ----
uint32_t ioRead(void *context, uint32_t offset) {return rd(*static_cast<const Window *>(context), offset);}
void ioWrite(void *context, uint32_t offset, uint32_t value) {wr(*static_cast<const Window *>(context), offset, value);}
void ioDelay(void *, unsigned us) {IODelay(us);}
void ioSleep(void *, unsigned us) {if (us >= 1000) IOSleep(us / 1000); else IODelay(us);}
const Sm8750RpmhIo gDrv2Io = {&gRsc, ioRead, ioWrite, ioDelay}, gDbIo = {&gDb, ioRead, ioWrite, ioDelay};
const Sm8750AossQmpIo gMsgramIo = {&gAoss, ioRead, ioWrite, ioSleep}, gIpccIo = {&gIpcc, ioRead, ioWrite, ioSleep};
Sm8750RpmhArc gLcx, gLmx;

// Looks up lcx.lvl and lmx.lvl in a copy of the command database (128 KiB, held only for the lookup).
int findRails() {
    Sm8750CmdDb *db = static_cast<Sm8750CmdDb *>(IOMallocData(sizeof(Sm8750CmdDb)));
    if (!db) return -12;
    unsigned count = 0;
    int rc = Sm8750CmdDbCopy(&gDbIo, db);
    if (!rc) rc = Sm8750CmdDbArc(db, "lcx.lvl", &gLcx.addr, gLcx.vlvl, &count);
    gLcx.count = (uint8_t)count; gLcx.present = count != 0;
    if (!rc) rc = Sm8750CmdDbArc(db, "lmx.lvl", &gLmx.addr, gLmx.vlvl, &count);
    gLmx.count = (uint8_t)count; gLmx.present = count != 0;
    IOFreeData(db, sizeof(Sm8750CmdDb));
    return rc;
}
// Votes both rails to the given ARC indexes through an idle active TCS of DRV-2, under the DRV-2 lock.
int vote(uint32_t lcx, uint32_t lmx) {
    const Sm8750RpmhCmd cmds[2] = {{gLcx.addr, lcx}, {gLmx.addr, lmx}};
    Sm8750RpmhResult result = {};
    const int rc = Sm8750RpmhWriteActive(&gDrv2Io, cmds, 2, 3, &result);
    native_adsp_stats[15] = (int32_t)(lcx | lmx << 8 | (uint32_t)(rc & 0xff) << 16);
    printf("axrpuck adsp: vote lcx %u lmx %u rc %d tcs %d step %u\n", lcx, lmx, rc, (int)result.tcs, result.step);
    return rc;
}
}  // namespace

// One active-set vote on apps DRV-2 by cmd-db name, for the DisplayPort supplies (AxrpuckDp.cpp; thread context). A VRM gets
// {voltage mV, mode, enable} in Linux rpmh-regulator's register order; an ARC gets the first hlvl whose vlvl reaches `value`.
// Needs the DSP thread's cmd-db and DRV-2 windows; prints what it sent.
extern "C" int axrpuck_rpmh_vote(const char *name, int arc, uint32_t value, uint32_t mode) {
    if (!gDb.va || !gRsc.va) return -19;
    Sm8750CmdDb *db = static_cast<Sm8750CmdDb *>(IOMallocData(sizeof(Sm8750CmdDb)));
    if (!db) return -12;
    Sm8750RpmhCmd cmds[3] = {};
    unsigned n = 0, count = 0;
    uint32_t addr = 0, hlvl = 0;
    int rc = Sm8750CmdDbCopy(&gDbIo, db);
    if (!rc && arc) {
        Sm8750RpmhArc a = {};
        rc = Sm8750CmdDbArc(db, name, &a.addr, a.vlvl, &count);
        a.count = (uint8_t)count;
        a.present = count != 0;
        if (!rc) rc = Sm8750RpmhArcLevel(&a, value, &hlvl);
        addr = a.addr;
        if (!rc) cmds[n++] = {addr, hlvl};
    } else if (!rc) {
        rc = Sm8750CmdDbVrm(db, name, &addr);
        if (!rc) {
            cmds[n++] = {addr + 0, value};
            cmds[n++] = {addr + 8, mode};
            cmds[n++] = {addr + 4, 1};
        }
    }
    IOFreeData(db, sizeof(Sm8750CmdDb));
    Sm8750RpmhResult result = {};
    if (!rc) rc = Sm8750RpmhWriteActive(&gDrv2Io, cmds, n, (1u << n) - 1, &result);
    printf("axrpuck rpmh: %s %s %u%s addr %#x hlvl %u rc %d tcs %d step %u\n", name, arc ? "level" : "mV", value,
           arc ? "" : (mode == 7 ? " HPM" : ""), addr, hlvl, rc, (int)result.tcs, result.step);
    return rc;
}

// One regulator's active-set vote by cmd-db name for the radio chip (AxrpuckWcnPower.cpp): voltage, the mode only if there is one (not 0),
// then enable. Regulators to which the DT gives no modes must not get a mode command (rpmh-regulator.c sends none for them).
extern "C" int axrpuck_rpmh_rail(const char *name, uint32_t mv, uint32_t mode) {
    if (!gDb.va || !gRsc.va) return -19;
    Sm8750CmdDb *db = static_cast<Sm8750CmdDb *>(IOMallocData(sizeof(Sm8750CmdDb)));
    if (!db) return -12;
    uint32_t addr = 0;
    int rc = Sm8750CmdDbCopy(&gDbIo, db);
    if (!rc) rc = Sm8750CmdDbVrm(db, name, &addr);
    IOFreeData(db, sizeof(Sm8750CmdDb));
    Sm8750RpmhCmd cmds[3] = {};
    unsigned n = 0;
    cmds[n++] = {addr + 0, mv};
    if (mode) cmds[n++] = {addr + 8, mode};
    cmds[n++] = {addr + 4, 1};
    Sm8750RpmhResult result = {};
    if (!rc) rc = Sm8750RpmhWriteActive(&gDrv2Io, cmds, n, (1u << n) - 1, &result);
    printf("axrpuck rpmh: %s mV %u mode %u addr %#x rc %d tcs %d step %u\n", name, mv, mode, addr, rc, (int)result.tcs, result.step);
    return rc;
}

// A BCM's scale from the command database (its unit and width), for votes that go through the PCIe resource manager; nothing is sent.
extern "C" int axrpuck_cmd_db_bcm(const char *name, uint32_t *unit, uint32_t *width) {
    if (!gDb.va) return -19;
    Sm8750CmdDb *db = static_cast<Sm8750CmdDb *>(IOMallocData(sizeof(Sm8750CmdDb)));
    if (!db) return -12;
    uint32_t addr = 0;
    uint16_t w = 0;
    uint8_t vcd = 0;
    int rc = Sm8750CmdDbCopy(&gDbIo, db);
    if (!rc) rc = Sm8750CmdDbBcm(db, name, &addr, unit, &w, &vcd);
    IOFreeData(db, sizeof(Sm8750CmdDb));
    *width = w;
    return rc;
}

// One active-set BCM vote on apps DRV-2 (display bandwidth; AxrpuckDp.cpp, thread context). `enable` != 0: an on/off BCM
// (ACV, SH1: Linux sm8750.c enable_mask), sent as x 0, y enable. Otherwise x = y = Linux bcm-voter's peak vote:
// kBps * aux width / node buswidth * 1000 / aux unit, clamped to the 14-bit field. Released by reset.
extern "C" int axrpuck_rpmh_bcm_vote(const char *name, uint32_t kbps, uint32_t buswidth, uint32_t enable) {
    if (!gDb.va || !gRsc.va) return -19;
    Sm8750CmdDb *db = static_cast<Sm8750CmdDb *>(IOMallocData(sizeof(Sm8750CmdDb)));
    if (!db) return -12;
    uint32_t addr = 0, unit = 0;
    uint16_t width = 0;
    uint8_t vcd = 0;
    int rc = Sm8750CmdDbCopy(&gDbIo, db);
    if (!rc) rc = Sm8750CmdDbBcm(db, name, &addr, &unit, &width, &vcd);
    IOFreeData(db, sizeof(Sm8750CmdDb));
    uint64_t vote = 0;
    uint32_t data = 0;
    if (!rc && enable) {
        data = Sm8750BcmCommand(1, 1, 0, enable);
    } else if (!rc) {
        if (!unit || !buswidth) rc = -22;
        vote = unit && buswidth ? (uint64_t)kbps * width / buswidth * 1000 / unit : 0;
        if (!vote) vote = 1;
        if (vote > 0x3fff) vote = 0x3fff;
        data = Sm8750BcmCommand(1, 1, (uint32_t)vote, (uint32_t)vote);
    }
    Sm8750RpmhResult result = {};
    const Sm8750RpmhCmd cmd = {addr, data};
    if (!rc) rc = Sm8750RpmhWriteActive(&gDrv2Io, &cmd, 1, 1, &result);
    printf("axrpuck rpmh: bcm %s %u kBps (unit %u width %u vcd %u) addr %#x data %#x rc %d tcs %d step %u\n", name, kbps, unit,
           width, vcd, addr, data, rc, (int)result.tcs, result.step);
    return rc;
}

// MC0 and SH0 hold one active-set vote for all of apps, so the last writer would drop the other's need. Thread context.
extern "C" int axrpuck_memory_vote(unsigned who, uint32_t ddr, uint32_t llcc) {
    static uint32_t need[3][2];
    static bool busy;
    if (who > 2) return -22;
    while (__atomic_exchange_n(&busy, true, __ATOMIC_ACQUIRE)) IOSleep(1);
    need[who][0] = ddr;
    need[who][1] = llcc;
    uint32_t most[2] = {};
    for (const auto &n : need) for (unsigned i = 0; i < 2; ++i) if (n[i] > most[i]) most[i] = n[i];
    int rc = axrpuck_rpmh_bcm_vote("MC0", most[0], 4, 0);
    rc |= axrpuck_rpmh_bcm_vote("SH0", most[1], 16, 0);
    __atomic_store_n(&busy, false, __ATOMIC_RELEASE);
    return rc;
}

namespace {
// The AOSS load_state message, under the lock word the GPU's ACD message takes.
int loadState() {
    bool locked = false;
    for (unsigned waited = 0; waited < 3000 && !locked; ++waited) {
        uint32_t expected = 0;
        locked = __atomic_compare_exchange_n(&sm8750_aoss_qmp_owner, &expected, kQmpOwner, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
        if (!locked) IOSleep(1);
    }
    if (!locked) return -16;
    Sm8750AossQmp qmp;
    Sm8750AossQmpInit(&qmp, &gMsgramIo, 0x400, &gIpccIo);
    const int rc = Sm8750AossQmpSend(&qmp, "{class: image, res: load_state, name: adsp, val: on}");
    uint32_t expected = kQmpOwner;
    __atomic_compare_exchange_n(&sm8750_aoss_qmp_owner, &expected, 0u, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
    native_adsp_stats[5] = rc;
    printf("axrpuck adsp: load_state rc %d step %u reused %u\n", rc, qmp.step, qmp.reused);
    return rc;
}

// ---- secure world calls (PAS; lab log 33 rule 3) ----
struct ScmResult {int64_t x0; uint64_t x1;};
uint32_t gScmBusy;  // one call at a time, with its resumes: the DSP's thread and the video processor's (AxrpuckVideoIris.cpp) both make them
ScmResult scmCall(uint32_t service, uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c, uint64_t d) {
    ScmResult result = {-1, 0};
    for (unsigned busy = 0; busy < 20; ++busy) {
        while (__atomic_exchange_n(&gScmBusy, 1u, __ATOMIC_ACQUIRE)) IOSleep(1);
        uint64_t function = qcom_scm_fn(service, command), session = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t x0 __asm__("x0") = function, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = a, x3 __asm__("x3") = b,
                              x4 __asm__("x4") = c, x5 __asm__("x5") = d, x6 __asm__("x6") = session, x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            result = {(int64_t)x0, x1};
            if ((int64_t)x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000) break;
            function = QCOM_SCM_INTERRUPTED;  // resume the interrupted call in its session
            session = x6;
        }
        __atomic_store_n(&gScmBusy, 0u, __ATOMIC_RELEASE);
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    return result;
}
ScmResult scm(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    const ScmResult result = scmCall(QCOM_SCM_SVC_PIL, command, arginfo, a, b, c, 0);
    native_adsp_stats[13] = (int32_t)result.x0;
    native_adsp_stats[14] = (int32_t)result.x1;
    return result;
}
bool scmOk(const ScmResult &r) {return r.x0 == 0 && r.x1 == 0;}

void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1); a < reinterpret_cast<uintptr_t>(start) + length; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

// ---- a firmware image: a file read whole, its metadata handed over, its segments written into the carveout ----
struct Image {uint8_t *bytes; uint64_t size; QcomMdtImage mdt; IOBufferMemoryDescriptor *meta;};
// The large state lives on the heap, allocated once by axrpuck_adsp_start: the kernel's __DATA has no room for it (the fileset
// layout places native __DATA before a retained segment).
struct Heavy {
    QcomGlink glink;
    QcomSmp2p p2p;
    AxrpuckAdspChannel clients[kClients];
    Image dtb, adsp;  // a few KiB of header table each
};
Heavy *gH;
int blobRead(void *context, uint64_t offset, void *to, size_t length) {
    const Image *image = static_cast<const Image *>(context);
    if (offset > image->size || length > image->size - offset) return -5;
    memcpy(to, image->bytes + offset, length);
    return 0;
}
void release(Image &image) {
    if (image.meta) image.meta->release();
    axrpuck_fw_free(image.bytes, image.size);
    image.meta = nullptr;
    image.bytes = nullptr;
}
int openImage(Image &image, const char *path) {
    const int error = axrpuck_fw_load(path, &image.bytes, &image.size);
    if (error) return error;
    const int rc = qcom_mdt_parse(&image.mdt, image.size, blobRead, &image);
    if (rc) release(image);
    return rc ? 1000 - rc : 0;
}
// The Data volume and the add-on may not be up when this thread starts: a few tries with growing pauses (about four minutes in all).
int openFirmware(Image &dtb, Image &adsp) {
    static const uint32_t pauses[] = {1, 2, 4, 8, 16, 30, 30, 30, 30, 30, 30, 30};
    for (unsigned i = 0;; ++i) {
        int rc = openImage(dtb, "/private/var/ngpu/fw/adsp_dtb.mbn");
        if (!rc && (rc = openImage(adsp, "/private/var/ngpu/fw/adsp.mbn"))) release(dtb);
        if (!rc || (rc != ENOENT && rc != ENXIO && rc != EIO) || i == sizeof pauses / sizeof pauses[0]) return rc;
        IOSleep(pauses[i] * 1000);
    }
}
// init_image with the metadata in physically contiguous memory, then the memory setup of a relocatable image.
int authenticateHeader(Image &image, uint32_t pas, uint64_t base) {
    const uint64_t bytes = qcom_mdt_metadata_size(&image.mdt);
    image.meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, bytes,
                                                                 0xfffffffffffff000ull);
    if (!image.meta || image.meta->prepare() != kIOReturnSuccess) return -12;
    uint8_t *va = static_cast<uint8_t *>(image.meta->getBytesNoCopy());
    if (qcom_mdt_metadata(&image.mdt, blobRead, &image, va, bytes)) return -5;
    cleanToPoc(va, bytes);
    const uint64_t phys = image.meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    if (!scmOk(scm(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, phys, 0))) return -1;
    if (image.mdt.relocatable &&
        !scmOk(scm(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), pas, base, qcom_mdt_span(&image.mdt))))
        return -2;
    return 0;
}
int loadSegments(Image &image, uint64_t base, uint64_t size) {
    Window region = {};
    if (!mapWindow(region, base, size, kIOMapWriteCombineCache)) return -12;
    int rc = 0;
    for (unsigned i = 0; !rc && i < image.mdt.count; ++i) {
        const QcomMdtSegment &s = image.mdt.segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        if (qcom_mdt_place(&image.mdt, i, base, size, &at)) {rc = -7; break;}
        if (s.file_offset > image.size || s.file_size > image.size - s.file_offset) {rc = -5; break;}
        uint8_t *to = const_cast<uint8_t *>(region.va) + at;
        memcpy(to, image.bytes + s.file_offset, (size_t)s.file_size);
        if (s.memory_size > s.file_size) bzero(to + s.file_size, (size_t)(s.memory_size - s.file_size));
    }
    __asm__ volatile("dsb sy" ::: "memory");
    unmap(region);
    return rc;
}

// ---- events ----
uint32_t gSlave;
bool gHandedOver;
void serviceSmp2p() {
    if (!gH->p2p.in) {
        if (volatile uint8_t *in = item(kItemIn, nullptr)) gH->p2p.in = reinterpret_cast<volatile uint32_t *>(in);
        else return;
    }
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&gH->p2p, "slave-kernel", &value, &changed)) kickSmp2p();
    if (value != gSlave) printf("axrpuck adsp: slave-kernel %#x\n", value);
    gSlave = value;
    native_adsp_stats[3] = (int32_t)value;
    if ((changed & value & kFatal)) readCrashReason();
    if ((value & kHandover) && !gHandedOver) {
        gHandedOver = true;
        vote(0, 0);  // the DSP holds its own votes now
    }
}

void applyClients();
void pumpSends();
void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gH->glink.rx.data) {
        uint32_t size = 0;
        if (volatile uint8_t *rx = item(kItemGlinkRx, &size)) qcom_glink_set_rx(&gH->glink, rx, size);
    }
    qcom_glink_poll(&gH->glink);
    pumpSends();
    uint32_t up = 0;
    for (unsigned i = 0; i < gClientCount; ++i) if (gH->clients[i].glink && gH->clients[i].glink->up) up |= 1u << i;
    native_adsp_stats[9] = (int32_t)gH->glink.rx_messages;
    native_adsp_stats[10] = (int32_t)gH->glink.tx_messages;
    const int32_t channels = (int32_t)(up | (uint32_t)gH->glink.version_agreed << 14 | (uint32_t)gH->glink.broken << 15);
    if (channels != native_adsp_stats[11]) printf("axrpuck adsp: channels up %#x version %u broken %u\n", up, gH->glink.version_agreed, gH->glink.broken);
    native_adsp_stats[11] = channels;
    if ((int32_t)gH->glink.unknown_opens != native_adsp_stats[12]) printf("axrpuck adsp: unserved opens: %s\n", gH->glink.unknown_names);
    native_adsp_stats[12] = (int32_t)gH->glink.unknown_opens;
    if (gH->glink.version_agreed && native_adsp_stats[0] >= StReady && native_adsp_stats[0] < StGlink) stage(StGlink);
    if (up && native_adsp_stats[0] >= StGlink && native_adsp_stats[0] < StChannel) stage(StChannel);
}
void service(uint32_t bits) {
    if (bits & (kEvSmp2p | kEvGlink)) serviceSmp2p();
    if (bits & (kEvGlink | kEvSend)) {applyClients(); serviceGlink();}
    axrpuck_altmode_report();
    axrpuck_usb_link_service();
}
// Runs events until done() holds or ms pass; returns done().
template <typename F> bool waitUntil(uint32_t ms, F done) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!done()) {
        const uint64_t now = mach_absolute_time();
        if (now >= deadline) return done();
        uint64_t left = 0;
        absolutetime_to_nanoseconds(deadline - now, &left);
        service(waitEvents((uint32_t)(left / 1000000) + 1));
    }
    return true;
}

// ---- client glue (DSP thread side) ----
void clientState(void *context, QcomGlinkChannel *, int up) {
    AxrpuckAdspChannel *c = static_cast<AxrpuckAdspChannel *>(context);
    if (c->client.state) c->client.state(c->context, up);
}
void clientReceive(void *context, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    AxrpuckAdspChannel *c = static_cast<AxrpuckAdspChannel *>(context);
    if (c->client.receive) c->client.receive(c->context, data, length);
}
void applyClients() {
    if (!gGlinkStarted) return;
    const QcomGlinkClient glue = {clientState, clientReceive};
    IOLockLock(gClientLock);
    for (unsigned i = 0; i < gClientCount; ++i) {
        AxrpuckAdspChannel &c = gH->clients[i];
        if (!c.glink) c.glink = qcom_glink_channel(&gH->glink, c.name, c.intent_size, c.intent_count, c.storage, &glue, &c, c.initiator);
    }
    IOLockUnlock(gClientLock);
}
void pumpSends() {
    for (unsigned i = 0; i < gClientCount; ++i) {
        AxrpuckAdspChannel &c = gH->clients[i];
        if (!c.glink || !c.glink->up) continue;
        for (;;) {
            IOLockLock(gClientLock);
            if (!c.count) {IOLockUnlock(gClientLock); break;}
            Message *m = &c.queue[c.head];
            IOLockUnlock(gClientLock);
            // Only this thread takes messages off the queue, so m stays valid while the lock is dropped for the send.
            if (qcom_glink_send(&gH->glink, c.glink, m->data, m->length) != QcomGlinkOk) break;
            IOLockLock(gClientLock);
            c.head = (c.head + 1) % kQueue;
            c.count--;
            IOLockUnlock(gClientLock);
        }
    }
}

// ---- the bring-up ----
bool attachIrqs() {
    if (!armcpu_spi_attach) {fail(StDoorbells, -6); return false;}
    int rc = 0;
    for (unsigned tries = 0;; ++tries) {  // the GIC driver may not have started yet
        rc = armcpu_spi_attach(32 + kSpiIpcc, false, ipccIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady || tries == 240) break;
        IOSleep(250);
    }
    if (rc) {fail(StDoorbells, rc); return false;}
    const uint32_t enable[2] = {qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P),
                                qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)};
    for (uint32_t id : enable) wr(gIpcc, QCOM_IPCC_RECV_ENABLE, id);
    return true;
}

void shutdownDsp(bool dtb, bool adsp) {
    if (adsp) scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0);
    if (dtb) scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0);
}

bool start() {
    Image &dtb = gH->dtb, &adsp = gH->adsp;
    int rc = openFirmware(dtb, adsp);
    if (rc) {note("fw: ", "/private/var/ngpu/fw"); fail(StFirmware, rc); return false;}
    native_adsp_stats[7] = (int32_t)(adsp.size >> 10);
    stage(StFirmware);
    if (native_adsp_stats[3] > 0) {fail(StFirmware, -114); release(dtb); release(adsp); return false;}  // running already: left alone

    // Our SMP2P item, before the DSP starts (it looks for it at boot).
    if ((rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES))) {fail(StSmp2p, rc); release(dtb); release(adsp); return false;}
    qcom_smp2p_init_out(&gH->p2p, reinterpret_cast<volatile uint32_t *>(item(kItemOut, nullptr)), 0, kRemotePid);
    gStopEntry = qcom_smp2p_add_entry(&gH->p2p, "master-kernel");
    stage(StSmp2p);
    if (!attachIrqs()) {release(dtb); release(adsp); return false;}
    kickSmp2p();
    stage(StDoorbells);

    if ((rc = loadState())) {fail(StLoadState, rc); release(dtb); release(adsp); return false;}
    stage(StLoadState);

    uint32_t lcx = 0, lmx = 0;
    if ((rc = findRails())) {fail(StRails, rc); release(dtb); release(adsp); return false;}
    if (Sm8750RpmhArcLevel(&gLcx, kTurbo, &lcx) && Sm8750RpmhArcTop(&gLcx, &lcx)) {fail(StRails, -34); release(dtb); release(adsp); return false;}
    if (Sm8750RpmhArcLevel(&gLmx, kTurbo, &lmx) && Sm8750RpmhArcTop(&gLmx, &lmx)) {fail(StRails, -34); release(dtb); release(adsp); return false;}
    if ((rc = vote(lcx, lmx))) {fail(StRails, rc); release(dtb); release(adsp); return false;}
    stage(StRails);

    // The DSP's devicetree image first, as its own authenticated image, then the DSP image.
    if ((rc = authenticateHeader(dtb, kPasDtb, kDtbBase)) || (rc = loadSegments(dtb, kDtbBase, kDtbSize)) ||
        (rc = scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0)) ? 0 : -3)) {
        fail(StDtb, rc); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StDtb);
    if ((rc = authenticateHeader(adsp, kPasAdsp, kAdspBase)) || (rc = loadSegments(adsp, kAdspBase, kAdspSize))) {
        fail(StLoaded, rc); shutdownDsp(true, false); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StLoaded);
    const uint64_t began = mach_absolute_time();
    if (!scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0))) {
        fail(StStarted, -3); shutdownDsp(true, false); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StStarted);
    const bool ready = waitUntil(5000, [] {return (gSlave & (kReady | kFatal)) != 0;});
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    native_adsp_stats[8] = (int32_t)(ns / 1000000);
    release(dtb);
    release(adsp);  // the metadata may go once the images are authenticated
    if (!ready || (gSlave & kFatal)) {
        readCrashReason();
        fail(StReady, ready ? -5 : -60);
        shutdownDsp(true, true);
        if (!gHandedOver) vote(0, 0);
        return false;
    }
    printf("axrpuck adsp: ready after %d ms\n", native_adsp_stats[8]);
    stage(StReady);
    axrpuck_usb_repeater_report("at ready");
    return true;
}

bool startGlink() {
    int rc = allocItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, nullptr), *txf = item(kItemGlinkTx, &size);
    if (rc || !desc || !txf) {fail(StGlink, rc ? rc : -2); return false;}
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    // Descriptor words: our FIFO's tail and head, then the DSP's FIFO's tail and head.
    const QcomGlinkFifo tx = {&d[1], &d[0], txf, size}, rx = {&d[3], &d[2], nullptr, 0};
    qcom_glink_init(&gH->glink, tx, rx, kickGlink, nullptr);
    gGlinkStarted = true;
    applyClients();
    serviceGlink();
    return true;
}

void adspThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "adsp");
    unsigned mode = 0;
    PE_parse_boot_argn("adsp", &mode, sizeof mode);
    if (!mapWindow(gSmemW, kSmem, kSmemSize) || !mapWindow(gMutex, kMutex, 0x1000) || !mapWindow(gIpcc, kIpcc, 0x1000) ||
        !mapWindow(gAoss, kAoss, 0x1000) || !mapWindow(gRsc, kRscDrv, 0x10000) || !mapWindow(gDb, kCmdDb, Sm8750CmdDbBytes)) {
        fail(StMapped, -12);
        return;
    }
    gSmem = {gSmemW.va, (uint32_t)kSmemSize};
    stage(StMapped);
    survey();
    stage(StSurveyed);
    if (mode < 2 || !start() || !startGlink()) return;
    // From here on the thread only answers doorbells and client sends. It wakes at least every 5 s so a client can retry a request
    // the DSP never answered (AxrpuckAltmode.c), and every second while a send waits for an intent or FIFO room.
    for (;;) {
        bool pending = false;
        for (unsigned i = 0; i < gClientCount; ++i) pending |= gH->clients[i].count != 0;
        service(waitEvents(pending ? 1000 : 5000) | kEvSend);
    }
}
}  // namespace

extern "C" AxrpuckAdspChannel *axrpuck_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator,
                                                    const AxrpuckAdspClient *client, void *context) {
    if (!gH || !gClientLock || !name || !client || !intent_size || !intent_count || intent_count > QCOM_GLINK_MAX_LOCAL_INTENTS) return nullptr;
    uint8_t *storage = static_cast<uint8_t *>(IOMallocData((vm_size_t)intent_size * intent_count));
    Message *queue = static_cast<Message *>(IOMallocData(sizeof(Message) * kQueue));
    IOLockLock(gClientLock);
    AxrpuckAdspChannel *c = gClientCount < kClients && storage && queue ? &gH->clients[gClientCount] : nullptr;
    if (c) {
        bzero(c, sizeof *c);
        strlcpy(c->name, name, sizeof c->name);
        c->intent_size = intent_size; c->intent_count = intent_count; c->initiator = initiator;
        c->client = *client; c->context = context; c->storage = storage; c->queue = queue;
        __atomic_store_n(&gClientCount, gClientCount + 1, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gClientLock);
    if (!c) {
        if (storage) IOFreeData(storage, (vm_size_t)intent_size * intent_count);
        if (queue) IOFreeData(queue, sizeof(Message) * kQueue);
        return nullptr;
    }
    wake(kEvSend);
    return c;
}

extern "C" int axrpuck_adsp_send(AxrpuckAdspChannel *c, const void *data, uint32_t length) {
    if (!c || !data || !length) return -2;
    if (length > AXRPUCK_ADSP_MAX_MESSAGE) return -1;
    IOLockLock(gClientLock);
    if (c->count == kQueue) {IOLockUnlock(gClientLock); return -1;}
    Message &m = c->queue[(c->head + c->count) % kQueue];
    memcpy(m.data, data, length);
    m.length = length;
    c->count++;
    IOLockUnlock(gClientLock);
    wake(kEvSend);
    return 0;
}

// ---- the same service for another processor's image (the video processor's: AxrpuckVideo.cpp, AxrpuckVideoIris.cpp) ----
namespace {
// Reads the file and checks that it fits the region; on success the image is the caller's to release.
int openFor(Image &image, const char *path, uint64_t size) {
    const int rc = openImage(image, path);
    if (rc) return rc;
    const uint64_t span = qcom_mdt_span(&image.mdt);
    printf("axrpuck pas: %s: %llu bytes, %u segments, %#llx in memory, %s\n", path, image.size, image.mdt.count, span,
           image.mdt.relocatable ? "relocatable" : "at a fixed address");
    if (span <= size) return 0;
    release(image);
    return -27;
}
}  // namespace
extern "C" int axrpuck_pas_check(const char *path, uint64_t size) {
    Image *image = IOMallocType(Image);
    const int rc = openFor(*image, path, size);
    if (!rc) release(*image);
    IOFreeType(image, Image);
    return rc;
}
extern "C" int axrpuck_pas_load(const char *path, uint32_t pas, uint64_t base, uint64_t size) {
    Image *image = IOMallocType(Image);
    int rc = openFor(*image, path, size);
    if (!rc) {
        rc = authenticateHeader(*image, pas, base);
        const bool known = !rc || rc == -2;   // the secure world has the header
        if (!rc) rc = loadSegments(*image, base, size);
        if (!rc && !scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), pas, 0, 0))) rc = -3;
        if (rc) printf("axrpuck pas %u: failed (%d) x0 %d x1 %d\n", pas, rc, native_adsp_stats[13], native_adsp_stats[14]);
        if (rc && known) axrpuck_pas_shutdown(pas);
        release(*image);
    }
    IOFreeType(image, Image);
    return rc;
}
extern "C" void axrpuck_pas_shutdown(uint32_t pas) {scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), pas, 0, 0);}
extern "C" int axrpuck_scm_video_memory(uint32_t start, uint32_t bytes, uint32_t nonpixel, uint32_t nonpixel_bytes) {
    const ScmResult r = scmCall(QCOM_SCM_SVC_MP, QCOM_SCM_MP_VIDEO_VAR, qcom_scm_args(4, 0, 0, 0), start, bytes, nonpixel, nonpixel_bytes);
    if (!scmOk(r)) printf("axrpuck scm: video memory x0 %lld x1 %llu\n", r.x0, r.x1);
    return scmOk(r) ? 0 : -5;
}
extern "C" int axrpuck_scm_video_state(int resume) {
    const ScmResult r = scmCall(QCOM_SCM_SVC_BOOT, QCOM_SCM_SET_REMOTE_STATE, qcom_scm_args(2, 0, 0, 0), resume ? 1 : 0, 0, 0, 0);
    if (!scmOk(r)) printf("axrpuck scm: video %s x0 %lld x1 %llu\n", resume ? "resume" : "suspend", r.x0, r.x1);
    return scmOk(r) ? 0 : -5;
}

// Started from the display probe's late probe (AxrpuckDisplayProbe.cpp) with boot argument adsp=1 or 2.
extern "C" void axrpuck_adsp_start(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("adsp", &mode, sizeof mode) || !mode || native_adsp_stats[0] || gH) return;
    // The data port's repeater baseline, before the DSP's USB-C stack can touch the port (gadget link recovery).
    axrpuck_usb_repeater_prepare();
    gH = IOMallocType(Heavy);
    gClientLock = gH ? IOLockAlloc() : nullptr;
    if (gClientLock && mode >= 2) {
        axrpuck_qrtr_start();  // the router link registers before the DSP can open it
        axrpuck_altmode_start();
        axrpuck_dp_start();
        axrpuck_dp_audio_start();
        axrpuck_usb_host_start();
        axrpuck_wireless_start();
        axrpuck_video_start();
        axrpuck_dpin_start();
    }
    thread_t thread = nullptr;
    if (!gClientLock || kernel_thread_start(adspThread, nullptr, &thread) != KERN_SUCCESS) {fail(StMapped, -7); return;}
    thread_deallocate(thread);
}
