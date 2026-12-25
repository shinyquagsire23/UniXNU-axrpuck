// SPDX-License-Identifier: BSD-2-Clause-Patent
// Wi-Fi of the puck, boot argument wifi=<n>. Off without it. Each number does what the ones below it do, and one step more:
//   1 prints what the boot chain left (always-on registers only, writes nothing)
//   2 powers the chip and starts the PCIe link: ends with the endpoint's ID (needs wcn-allow=3)
//   3 maps the chip's registers and gives it a DMA domain
//   4 runs the driver (UniXNU's Ath12kWifi: MHI boot, firmware, QMI) until it reports its state
//   5 asks it for one ordinary scan and prints how many networks it sees, not which
//   6 instead of that scan: the network interface (AxrpuckWlan.cpp, AxrpuckWifiNet.cpp) for visionOS's wifid, and the kernel control
//     org.unixnu.wifi.control, through which the supplicant (tools/wifi-supplicant) owns joining
// Step 4 needs a kernel with the driver linked (scripts/axrpuck_wireless.py, AXRPUCK_ATH12K) and the files amss.bin, m3.bin, board.bin and
// regdb.bin in /private/var/ngpu/fw/wlan. Step 6 also needs the supplicant in the add-on.
//
// The driver's glue (clock, memory, files, configuration space) follows UniXNU-sheng's WifiProbe.cpp (BSD-2-Clause-Patent, the UniXNU
// contributors). The chip's interrupts are message SPIs of the GIC on this SoC; until those are tried the driver polls every millisecond.
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckWireless.h"
#if AXRPUCK_HAVE_ATH12K
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>
#include "AxrpuckWlan.h"
#include "nw_abi.h"
#include "nw_control_endpoint.h"
extern "C" void _disable_preemption(void);
extern "C" unsigned nwk_ath12k_debug_mask;   // ath12k's debug.h: which detailed messages it prints
extern "C" void _enable_preemption(void);
#endif

extern "C" volatile int32_t native_adsp_stats[16];
volatile uint32_t axrpuck_wifi_settled;   // the chip's Wi-Fi half is through its power steps: Bluetooth may start

namespace {
unsigned gStage;
AxrpuckPcieLink gLink;
#if AXRPUCK_HAVE_ATH12K
constexpr const char *kFirmware = "/private/var/ngpu/fw/wlan/";

uint64_t nowNs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns;}
uint64_t bootNs() {uint64_t ns = 0; absolutetime_to_nanoseconds(mach_continuous_time(), &ns); return ns;}
uint64_t nowMs() {return nowNs() / 1000000;}
void sleepMs(unsigned ms) {IOSleep(ms);}
void delayUs(unsigned us) {IODelay(us);}
void poll() {
    nw_wifi_irq_mode(0);
    nw_wifi_poll();
}
void halt() {
    printf("axrpuck wifi: the driver gave up\n");
    for (;;) IOSleep(60000);
}
// The driver's lines, without repeats and without anything that looks like a hardware address.
void logLine(int level, const char *line) {
    static char last[96];
    static unsigned repeats, lines;
    if (!strncmp(line, last, sizeof last - 1)) {++repeats; return;}
    if (repeats) printf("axrpuck wifi: (%u times more)\n", repeats);
    repeats = 0;
    strlcpy(last, line, sizeof last);
    if (level > (nwk_ath12k_debug_mask ? 7 : 6) || ++lines > 4000) return;
    char text[160];
    strlcpy(text, line, sizeof text);
    axrpuck_hide_addresses(text);
    printf("axrpuck wifi: <%d> %s\n", level, text);
}

void *heapAlloc(size_t n) {
    if (n > (64u << 20)) return nullptr;
    uint8_t *p = static_cast<uint8_t *>(IOMallocData(n + 16));
    if (!p) return nullptr;
    *reinterpret_cast<size_t *>(p) = n + 16;
    return p + 16;
}
void heapFree(void *q) {
    if (!q) return;
    uint8_t *p = static_cast<uint8_t *>(q) - 16;
    IOFreeData(p, *reinterpret_cast<size_t *>(p));
}

// DMA memory. The driver may ask from any thread.
constexpr unsigned kBlocks = 32768;
axrpuck_arena gArena;
IOLock *gArenaLock;
bool arenaStart() {
    axrpuck_block *blocks = static_cast<axrpuck_block *>(IOMallocData(kBlocks * sizeof(axrpuck_block)));
    gArenaLock = IOLockAlloc();
    if (!blocks || !gArenaLock) return false;
    axrpuck_arena_init(&gArena, blocks, kBlocks, 4096, gLink.dma.bytes);   // the first page takes the interrupt messages nobody reads
    return true;
}
void *dmaAlloc(size_t n, uint64_t *bus) {
    IOLockLock(gArenaLock);
    const uint32_t at = axrpuck_arena_alloc(&gArena, n);
    IOLockUnlock(gArenaLock);
    if (!at) {printf("axrpuck wifi: DMA memory: no room for %zu, %u in use\n", n, gArena.used); return nullptr;}
    bzero(gLink.dma.va + at, n);
    if (bus) *bus = uint64_t(gLink.dma.base) + at;
    return gLink.dma.va + at;
}
void dmaFree(size_t, void *p, uint64_t) {
    const uint8_t *b = static_cast<const uint8_t *>(p);
    if (!b || b < gLink.dma.va || b >= gLink.dma.va + gLink.dma.bytes) return;
    IOLockLock(gArenaLock);
    (void)axrpuck_arena_free(&gArena, static_cast<uint32_t>(b - gLink.dma.va));
    IOLockUnlock(gArenaLock);
}
uint64_t dmaMap(void *p, size_t n, int) {
    const uint8_t *b = static_cast<const uint8_t *>(p);
    if (b < gLink.dma.va || n > gLink.dma.bytes || b > gLink.dma.va + gLink.dma.bytes - n) return 0;
    return uint64_t(gLink.dma.base) + static_cast<uint64_t>(b - gLink.dma.va);
}
void dmaSync(uint64_t, size_t, int) {__asm__ volatile("dsb sy" ::: "memory");}   // the port is coherent (DT dma-coherent)

// Files are read once and kept.
int fileGet(const char *path, const uint8_t **data, size_t *size) {
    static struct {const char *name; uint8_t *bytes; uint64_t size;} files[4];
    const char *base = path;
    for (const char *c = path; *c; ++c) if (*c == '/') base = c + 1;
    if (!strcmp(base, "wlan_mac.bin")) {
        static char text[32];
        uint8_t a[6];
        if (axrpuck_wireless_chip_id("unixnu-wlan", a)) return -1;
        *size = static_cast<size_t>(snprintf(text, sizeof text, "address=%02x%02x%02x%02x%02x%02x\n", a[0], a[1], a[2], a[3], a[4], a[5]));
        *data = reinterpret_cast<const uint8_t *>(text);
        return 0;
    }
    const char *name = axrpuck_wifi_file(path);
    if (!name) {printf("axrpuck wifi: file %s is not used on this board\n", base); return -1;}
    for (auto &f : files) {
        if (f.name && f.name != name) continue;
        if (!f.name) {
            char full[96];
            snprintf(full, sizeof full, "%s%s", kFirmware, name);
            const int rc = axrpuck_fw_load(full, &f.bytes, &f.size);
            printf("axrpuck wifi: file %s: %s, %llu bytes\n", name, rc ? "missing" : "read", rc ? 0ull : f.size);
            if (rc) return -1;
            f.name = name;
        }
        *data = f.bytes;
        *size = static_cast<size_t>(f.size);
        return 0;
    }
    return -1;
}

uint32_t cfgOffset(int offset) {
    const uint32_t o = static_cast<uint32_t>(offset);
    return (o & 0x80000000u ? gLink.pcie_cap + (o & 0x7fffffffu) : o) & 0xfffu;
}
int cfgRead(int offset, int size, uint32_t *value) {
    const uint32_t o = cfgOffset(offset), w = gLink.cfg[o / 4], shift = (o & 3) * 8;
    *value = size == 4 ? w : size == 2 ? w >> shift & 0xffff : w >> shift & 0xff;
    return 0;
}
int cfgWrite(int offset, int size, uint32_t value) {
    const uint32_t o = cfgOffset(offset), shift = (o & 3) * 8, mask = size == 4 ? ~0u : (size == 2 ? 0xffffu : 0xffu) << shift;
    gLink.cfg[o / 4] = size == 4 ? value : (gLink.cfg[o / 4] & ~mask) | (value << shift & mask);
    __asm__ volatile("dsb sy" ::: "memory");
    return 0;
}
int msiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data) {*lo = gLink.dma.base; *hi = 0; *data = 0; return 0;}

void scanDone() {
    printf("axrpuck wifi: %llu ms: scan %u done, %d networks, error %d\n", nowMs(), nw_wifi_stats.scans, nw_wifi_bss_count(),
           nw_wifi_stats.last_err);
}
void connectDone(int) {}
void linkLost(int) {}
void received(const uint8_t *, size_t) {}
void flushed() {}

// The driver leaves scanning and joining to one client outside it. For wifi=5 this is the smallest one: it opens the interface and asks for
// ordinary scans. All of it runs on the driver's own thread.
uint64_t gSession, gGeneration;
bool gOpen, gScanning;
int controlSend(void *, uint64_t, const void *bytes, size_t length) {
    nw_control_header h;
    if (length < sizeof h) return NW_CONTROL_SEND_CLOSED;
    memcpy(&h, bytes, sizeof h);
    gGeneration = h.generation;   // every request after the first has to name the one it means
    if (h.kind == NW_CONTROL_REPLY) {
        printf("axrpuck wifi: %llu ms: %s: %d\n", nowMs(), h.operation == NW_CONTROL_INFO ? "interface opened" : "scan accepted", h.status);
        if (h.operation == NW_CONTROL_INFO) gOpen = !h.status;
        else gScanning = !h.status;
    } else if (h.operation == NW_CONTROL_SCAN_DONE) gScanning = false;
    return NW_CONTROL_SEND_OK;
}
void controlWake(void *) {}
int copyRequest(void *from, void *to, size_t length) {memcpy(to, from, length); return 0;}
int ask(unsigned operation) {
    static uint32_t sequence;
    uint8_t bytes[128];
    nw_control_builder b;
    int rc = nw_control_begin(&b, bytes, sizeof bytes, NW_CONTROL_REQUEST, operation, ++sequence, gSession, gGeneration, 0);
    const uint8_t anyName[33] = {};   // one name of length 0: every network may answer
    if (!rc && operation == NW_CONTROL_SCAN) rc = nw_control_put(&b, NW_CONTROL_ATTR_SCAN_SSIDS, anyName, sizeof anyName);
    return rc ? rc : nw_wifi_control_receive(gSession, b.length, copyRequest, bytes);
}

// For wifi=6 the client is the supplicant, over a kernel control socket; what follows, up to endpointStart, is UniXNU-sheng's
// package/WifiProbe.cpp. One client at a time: the driver refuses a second one (EWOULDBLOCK).
struct Client {uint64_t session; uint32_t unit;};
kern_ctl_ref gEndpoint;
IOLock *gClientLock;
Client *gClient;
errno_t endpointError(int status) {
    switch (status) {
        case NW_CONTROL_OK: return 0;
        case NW_CONTROL_INVALID: return EINVAL;
        case NW_CONTROL_BUSY: return EWOULDBLOCK;
        case NW_CONTROL_NOT_READY: return ENXIO;
        case NW_CONTROL_AUTH_FAILED: return EACCES;
        case NW_CONTROL_TIMED_OUT: return ETIMEDOUT;
        case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP;
        case NW_CONTROL_NO_MEMORY: return ENOBUFS;
        case NW_CONTROL_NOT_FOUND: return ENOENT;
        case NW_CONTROL_STALE: return ESTALE;
        default: return EIO;
    }
}
errno_t endpointConnect(kern_ctl_ref, sockaddr_ctl *address, void **information) {
    Client *client = static_cast<Client *>(IOMallocData(sizeof(Client)));
    if (!client) return ENOMEM;
    const int status = nw_wifi_control_attach(&client->session);
    printf("axrpuck wifi: supplicant connects: %d\n", status);
    if (status) {IOFreeData(client, sizeof *client); return endpointError(status);}
    client->unit = address->sc_unit;
    IOLockLock(gClientLock);
    gClient = client;
    IOLockUnlock(gClientLock);
    *information = client;
    return 0;
}
errno_t endpointDisconnect(kern_ctl_ref, uint32_t, void *information) {
    if (!information) return 0;   // XNU calls this after a refused connect too
    Client *client = static_cast<Client *>(information);
    printf("axrpuck wifi: supplicant left\n");
    nw_wifi_control_detach(client->session);
    IOLockLock(gClientLock);
    if (gClient == client) gClient = nullptr;
    IOLockUnlock(gClientLock);
    IOFreeData(client, sizeof *client);
    return 0;
}
int endpointRead(void *source, void *to, size_t length) {return mbuf_copydata(static_cast<mbuf_t>(source), 0, length, to);}
errno_t endpointReceive(kern_ctl_ref, uint32_t, void *information, mbuf_t packet, int) {
    const int status = nw_wifi_control_receive(static_cast<Client *>(information)->session, mbuf_pkthdr_len(packet), endpointRead, packet);
    mbuf_freem(packet);
    return endpointError(status);
}
void endpointReceived(kern_ctl_ref, uint32_t, void *information, int) {nw_wifi_control_writable(static_cast<Client *>(information)->session);}
errno_t endpointOption(kern_ctl_ref, uint32_t, void *information, int option, void *bytes, size_t *length) {
    if (option != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!length) return EINVAL;
    if (!bytes || *length < sizeof(uint64_t)) {*length = sizeof(uint64_t); return EMSGSIZE;}
    memcpy(bytes, &static_cast<Client *>(information)->session, sizeof(uint64_t));
    *length = sizeof(uint64_t);
    return 0;
}
int endpointSend(void *, uint64_t session, const void *bytes, size_t length) {
    IOLockLock(gClientLock);
    const bool active = gClient && gClient->session == session;
    const uint32_t unit = active ? gClient->unit : 0;
    IOLockUnlock(gClientLock);
    if (!active) return NW_CONTROL_SEND_CLOSED;
    const errno_t error = ctl_enqueuedata(gEndpoint, unit, const_cast<void *>(bytes), length, CTL_DATA_EOR);
    return !error ? NW_CONTROL_SEND_OK : error == ENOBUFS || error == EWOULDBLOCK ? NW_CONTROL_SEND_AGAIN : NW_CONTROL_SEND_CLOSED;
}
void endpointWake(void *) {axrpuck_wifi_wake();}
int endpointStart() {
    gClientLock = IOLockAlloc();
    if (!gClientLock) return ENOMEM;
    kern_ctl_reg registration = {};
    strlcpy(registration.ctl_name, NW_CONTROL_NAME, sizeof registration.ctl_name);
    registration.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;   // root only
    registration.ctl_sendsize = 256 * 1024;
    registration.ctl_recvsize = 512 * 1024;
    registration.ctl_connect = endpointConnect; registration.ctl_disconnect = endpointDisconnect;
    registration.ctl_send = endpointReceive; registration.ctl_getopt = endpointOption; registration.ctl_rcvd = endpointReceived;
    if (const errno_t error = ctl_register(&registration, &gEndpoint)) return error;
    static const nw_control_transport supplicant = {nullptr, endpointSend, endpointWake};
    if (const int status = nw_wifi_control_transport_set(&supplicant)) {
        ctl_deregister(gEndpoint);
        gEndpoint = nullptr;
        return endpointError(status);
    }
    return 0;
}

// The driver's thread sleeps a millisecond at a time (it polls the chip), or until a frame or a request wants it.
volatile uint32_t gWake;
void rest() {
    if (!__atomic_exchange_n(&gWake, 0u, __ATOMIC_ACQ_REL)) {
        assert_wait_timeout(event_t(&gWake), THREAD_UNINT, 1, kMillisecondScale);
        if (__atomic_load_n(&gWake, __ATOMIC_ACQUIRE)) clear_wait(current_thread(), THREAD_AWAKENED);
        thread_block(THREAD_CONTINUE_NULL);
        __atomic_store_n(&gWake, 0u, __ATOMIC_RELEASE);
    }
}

void runDriver() {
    if (!arenaStart()) return;
    // The add-on with the files is unpacked some time after the kernel starts.
    const uint8_t *data = nullptr;
    size_t size = 0;
    for (unsigned i = 0; i < 24 && fileGet("amss.bin", &data, &size); ++i) IOSleep(5000);
    if (!data || fileGet("m3.bin", &data, &size) || fileGet("board.bin", &data, &size) || fileGet("regdb.bin", &data, &size)) {
        printf("axrpuck wifi: not started: this puck's own firmware, board data and regulatory file are all needed\n");
        return;
    }
    static const lx_platform platform = {nowMs, sleepMs, poll, logLine, halt, heapAlloc, heapFree, dmaAlloc, dmaFree, dmaMap, dmaSync, fileGet,
                                         nowNs, bootNs, delayUs, _disable_preemption, _enable_preemption};
    static nw_board board;
    board.bar = const_cast<uint32_t *>(gLink.bar);
    board.bar_len = gLink.bar_bytes;
    board.device_id = static_cast<uint16_t>(gLink.id >> 16);
    board.msi_cap = static_cast<uint16_t>(gLink.msi_cap);
    board.irq_base = 1000;
    board.cfg_read = cfgRead; board.cfg_write = cfgWrite; board.msi_target = msiTarget;
    static const nw_wifi_events events = {scanDone, connectDone, linkLost, received, flushed, nullptr, nullptr};
    nw_wifi_set_platform(&platform);
    nw_wifi_set_events(&events);
    PE_parse_boot_argn("wifi-log", &nwk_ath12k_debug_mask, sizeof nwk_ath12k_debug_mask);
    const bool network = gStage >= 6;
    static const nw_control_transport client = {nullptr, controlSend, controlWake};
    if (const int rc = network ? endpointStart() : nw_wifi_control_transport_set(&client)) {printf("axrpuck wifi: control transport %d\n", rc); return;}
    const int rc = nw_wifi_start(&platform, &board);
    printf("axrpuck wifi: driver start %d\n", rc);
    if (rc) return;
    uint32_t stage = ~0u;
    unsigned scans = gStage == 5 ? 3 : 0;   // a single pass can miss a beacon
    bool published = !network;
    uint64_t scanAt = 0;
    for (uint64_t next = 0;;) {
        const int busy = nw_wifi_step();
        const uint64_t now = nowMs();
        if (nw_wifi_stats.stage != stage || now >= next) {
            stage = nw_wifi_stats.stage;
            next = now + 30000;
            const AxrpuckSmmuFault fault = axrpuck_smmu_fault(&gLink.dma.domain);
            printf("axrpuck wifi: stage %u (4: registered), error %d; DMA %u of %u KiB, peak %u, refused %u; smmu %#x at %#llx\n", stage,
                   nw_wifi_stats.last_err, gArena.used >> 10, gLink.dma.bytes >> 10,
                   gArena.peak >> 10, gArena.failures, fault.fsr, fault.address);
        }
        if (!published && stage >= 4) {
            published = true;
            nw_wifi_status status;
            nw_wifi_status_get(&status);
            if (axrpuck_wifi_net_start(status.mac)) printf("axrpuck wifi: supplicant asked for: %s\n", axrpuck_wlan_want_supplicant() ? "yes" : "no service");
        }
        if (scans && stage >= 4 && now >= scanAt) {
            scanAt = now + (gOpen ? 25000 : 3000);   // all bands take the WCN7850 about 16 s
            int asked = 0;
            if (!gSession) asked = nw_wifi_control_attach(&gSession);
            if (!asked && !gOpen) asked = ask(NW_CONTROL_INFO);
            else if (!asked && !gScanning) {--scans; asked = ask(NW_CONTROL_SCAN);}
            if (asked) {printf("axrpuck wifi: request refused: %d\n", asked); scans = 0;}
        }
        if (!busy) rest();
    }
}
#else
void runDriver() {printf("axrpuck wifi: this kernel has no Wi-Fi driver linked\n");}
#endif

// MobileGestalt's WifiAddressData. wifid asks for it once when it starts and aborts at the first join without it (a missing value in a
// dictionary of its private-address code), so it must be there before launchd runs.
void publishAddress() {
    uint8_t address[6];
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    const bool good = chosen && !axrpuck_wireless_chip_id("unixnu-wlan", address) && chosen->setProperty("mac-address-wifi0", address, sizeof address);
    if (chosen) chosen->release();
    printf("axrpuck wifi: address for MobileGestalt %s\n", good ? "published" : "missing");
}
void worker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "axrpuck-wifi");
    axrpuck_wcn_settle();
    axrpuck_pcie_survey();
    if (gStage >= 2) {
        for (unsigned i = 0; native_adsp_stats[0] < 1 && i < 100; ++i) IOSleep(100);   // the DSP thread maps what the votes go through
        int rc = axrpuck_pcie_up(&gLink);
        if (!rc && gStage >= 3) rc = axrpuck_pcie_bar(&gLink);
        printf("axrpuck wifi: link %s (%d)\n", rc ? "not up" : "up", rc);
        axrpuck_wifi_settled = 1;
        if (!rc && gStage >= 4) runDriver();
    }
    axrpuck_wifi_settled = 1;
    thread_terminate(current_thread());
}
}  // namespace

#if AXRPUCK_HAVE_ATH12K
extern "C" void axrpuck_wifi_wake(void) {
    __atomic_store_n(&gWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(event_t(&gWake));
}
#endif

void axrpuck_wifi_start(void) {
    thread_t thread = nullptr;
    if (PE_parse_boot_argn("wifi", &gStage, sizeof gStage) && gStage >= 6) publishAddress();
    if (gStage && kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS)
        thread_deallocate(thread);
    else axrpuck_wifi_settled = 1;
}
