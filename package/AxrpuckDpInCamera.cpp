// SPDX-License-Identifier: BSD-2-Clause-Patent
// The DisplayPort input's way into the camera block: power and clocks (once, until the next reset), and the questions to the LT7911UXC bridge over
// the camera's own I2C controller. Sequences and sources: NiobeCamera.h, DP_INPUT.md. Only AxrpuckDpIn.cpp's thread comes here.
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckDpInCamera.h"
#include "AxrpuckVideo.h"
#include "AxrpuckWireless.h"
#include "NiobeCameraReceiver.h"

namespace {
AxrpuckWindow gCc, gCci, gPhy, gLite;
AxrpuckWindow &window(unsigned which) {
    return which == NIOBE_CAM_GCC ? gAxrpuckGcc : which == NIOBE_CAM_CC ? gCc : which == NIOBE_CAM_CCI ? gCci : which == NIOBE_CAM_PHY ? gPhy : gLite;
}
uint32_t camRead(void *, unsigned which, uint32_t offset) {return window(which).rd(offset);}
void camWrite(void *, unsigned which, uint32_t offset, uint32_t value) {window(which).wr(offset, value);}
void camDelay(void *, unsigned us) {IODelay(us);}
const niobe_camera_io kIo = {nullptr, camRead, camWrite, camDelay};
niobe_camera gCamera = {&kIo, false, nullptr, 0, 0};
bool gTried;

int failed(const char *what) {
    printf("axrpuck dpin: camera: %s failed at %s: %#x, refused %u\n", what, gCamera.step ? gCamera.step : "?", gCamera.value, gCamera.refused);
    return -EIO;
}

// The pictures: a ring the write engine alone reaches, through a private domain. The memory and the domain stay until the next reset.
constexpr uint32_t kBase = 0x10000000;
AxrpuckDma gRing;
AxrpuckSmmuDomain gSecond;                             // the stream of the block's command reader, which is not used: a stray access must not leave
volatile uint32_t gRun, gQuiet = 1;                    // the receiver wanted; its thread at rest
volatile uint32_t gLatest;                             // number of the last whole picture << 2 | its slot
uint32_t gLaneKbps;

bool ring() {
    if (gRing.domain.live) return true;
    if (!axrpuck_dma_create("dpin", NIOBE_CAMERA_SID, kBase, AXRPUCK_DPIN_SLOT * AXRPUCK_DPIN_SLOTS, &gRing)) return false;
    IOByteCount segment = 0;
    return axrpuck_smmu_attach("dpin", NIOBE_CAMERA_SID_CDM, 0, gRing.tables->getPhysicalSegment(0, &segment, kIOMemoryMapperNone), AXRPUCK_DMA_T0SZ,
                               false, &gSecond);
}
// For the tests, with dpin-thumb=1 alone: the picture as 36 lines of 64 brightness values. It is somebody's screen, and the log is kept.
void thumbnail(unsigned slot) {
    static const char digit[] = "0123456789abcdef";
    const uint8_t *picture = gRing.va + slot * AXRPUCK_DPIN_SLOT;
    for (unsigned y = 0; y < 36; ++y) {
        char line[129];
        for (unsigned x = 0; x < 64; ++x) {
            unsigned sum = 0;
            for (unsigned i = 0; i < 16; ++i) sum += picture[(y * 30 + 7 + (i >> 2) * 5) * 3840 + (x * 30 + (i & 3) * 7) * 2 + 1];
            line[2 * x] = digit[sum >> 8];
            line[2 * x + 1] = digit[sum >> 4 & 15];
        }
        line[128] = 0;
        printf("axrpuck dpin: thumb %02u %s\n", y, line);
        IOSleep(5);
    }
}
void told(const char *when, const niobe_receiver_events &all, uint32_t pictures, uint32_t updates) {
    const AxrpuckSmmuFault a = axrpuck_smmu_fault(&gRing.domain), b = axrpuck_smmu_fault(&gSecond);
    printf("axrpuck dpin: receiver %s: %u pictures, %u updates; events top %#x done %#x rx %#x path %#x; faults %#x at %#llx, %#x; refused %u\n", when,
           pictures, updates, all.top, all.done, all.rx, all.path, a.fsr, a.address, b.fsr, gCamera.refused);
}
// A picture cut off by a pulled cable can run past the ring's end. The IOMMU stops that, but then refuses every later picture as well until the
// fault is cleared: the window showed the four old ones in turn (v637, a Mac after a Switch 2).
void clearFault(const char *when) {
    AxrpuckSmmuFault f;
    static unsigned told;
    if (axrpuck_smmu_fault_clear(&gRing.domain, &f) && told++ < 20)
        printf("axrpuck dpin: fault %#x at %#llx cleared, %s\n", f.fsr, f.address, when);
}
[[noreturn]] void captureThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "dpin");
    uint32_t thumbnails = 0;
    PE_parse_boot_argn("dpin-thumb", &thumbnails, sizeof thumbnails);
    for (;;) {
        while (!__atomic_load_n(&gRun, __ATOMIC_ACQUIRE)) IOSleep(20);
        __atomic_store_n(&gQuiet, 0u, __ATOMIC_RELEASE);
        const auto address = [](unsigned slot) {return uint64_t(kBase) + slot * AXRPUCK_DPIN_SLOT;};
        clearFault("before the start");
        const bool started = niobe_receiver_start(&gCamera, address(0), AXRPUCK_DPIN_BYTES, gLaneKbps);
        if (!started) failed("receiver");
        printf("axrpuck dpin: receiver on, version %#x, %u Mbit/s a lane, settle %u\n", nr_rd(&gCamera, NIOBE_CAM_LITE, NR_CSID_VERSION),
               gLaneKbps / 1000, niobe_receiver_settle(gLaneKbps));
        niobe_receiver_events all = {};
        unsigned filling = 0, queued = 0;
        uint32_t pictures = 0, updates = 0, polls = 0;
        while (started && __atomic_load_n(&gRun, __ATOMIC_ACQUIRE)) {
            const niobe_receiver_events e = niobe_receiver_poll(&gCamera);
            if (polls < 2000 && (e.done || e.rx & ~all.rx || e.path & ~all.path) && pictures < 3)
                printf("axrpuck dpin: events %u: top %#x done %#x rx %#x path %#x\n", polls, e.top, e.done, e.rx, e.path);
            all.top |= e.top; all.done |= e.done; all.rx |= e.rx; all.path |= e.path;
            if (e.done) {
                ++pictures;
                __atomic_store_n(&gLatest, pictures << 2 | filling, __ATOMIC_RELEASE);
            }
            if (e.path & NR_RDI_UPDATED) {             // the engine took the queued address: the next one may go in
                ++updates;
                filling = queued;
                queued = (queued + 1) % AXRPUCK_DPIN_SLOTS;
                niobe_receiver_target(&gCamera, address(queued));
            }
            if (!(polls % 50)) clearFault("while running");
            if (++polls == 500) {
                char lanes[11 * 5 + 1];
                for (unsigned i = 0; i < 11; ++i) snprintf(lanes + 5 * i, 6, " %4x", nr_rd(&gCamera, NIOBE_CAM_PHY, NR_PHY_STATUS + 4 * i) & 0xffff);
                printf("axrpuck dpin: PHY status%s\n", lanes);
            }
            if (polls == 1000 || polls % 10000 == 0) told("runs", all, pictures, updates);
            if (thumbnails && polls == 1500 && pictures) thumbnail(gLatest & 3);
            IOSleep(2);
        }
        if (started) niobe_receiver_stop(&gCamera);
        __atomic_store_n(&gLatest, 0u, __ATOMIC_RELEASE);
        told("off", all, pictures, updates);
        while (__atomic_load_n(&gRun, __ATOMIC_ACQUIRE)) IOSleep(20);     // a failed start is not repeated by itself
        __atomic_store_n(&gQuiet, 1u, __ATOMIC_RELEASE);
    }
}

// 0, or the controller's error.
uint32_t put(uint8_t reg, uint8_t value) {
    const uint8_t bytes[2] = {reg, value};
    return niobe_cci_write(&gCamera, LT7911_ADDRESS, bytes, 2);
}
uint32_t bus(bool open) {
    uint32_t error = put(LT7911_PAGE, LT7911_PAGE_INFO);
    if (!error) error = put(LT7911_BUS, open);
    IOSleep(100);                                      // the vendor's wait, both ways
    return error;
}
}  // namespace

int axrpuck_dpin_camera_on(void) {
    if (gCamera.on) return 0;
    if (gTried) return -EIO;                           // a failure is left as it is, for the log
    gTried = true;
    // The rails and MM1 are the video processor's votes, made once and never taken back; nothing here needs more.
    const int rc = axrpuck_video_votes();
    if (rc) {printf("axrpuck dpin: camera: no votes (%d)\n", rc); return rc;}
    if (!axrpuck_wireless_windows() || !gCc.map(NIOBE_CAMCC_BASE, NIOBE_CAMCC_BYTES) || !gCci.map(NIOBE_CCI0_BASE, NIOBE_CCI0_BYTES) ||
        !gPhy.map(NIOBE_CSIPHY0_BASE, NIOBE_CSIPHY0_BYTES) || !gLite.map(NIOBE_LITE9_BASE, NIOBE_LITE9_BYTES)) return failed("map");
    if (!niobe_camera_on(&gCamera)) return failed("power");
    const uint32_t i2c = axrpuck_pin_cfg(AXRPUCK_PULL_UP, 1, 2, false);
    axrpuck_pin(NIOBE_CCI0_SDA, i2c, -1);
    axrpuck_pin(NIOBE_CCI0_SCL, i2c, -1);
    const bool ready = niobe_cci_init(&gCamera);
    printf("axrpuck dpin: camera block on, I2C controller %#x\n", nc_rd(&gCamera, NIOBE_CAM_CCI, NC_CCI_VERSION));
    return ready ? 0 : failed("I2C");
}

int axrpuck_dpin_link(uint8_t state[AXRPUCK_DPIN_LINK]) {
    static const uint16_t where[AXRPUCK_DPIN_LINK] = {0x100, 0x101, 0x202, 0x203, 0x204};
    if (!gCamera.on) return -ENXIO;
    uint32_t error = bus(true);
    if (!error) error = put(LT7911_PAGE, 0xf1);        // the page with a window on the DPCD: address in 3 to 5, byte at 0x54
    for (unsigned i = 0; i < AXRPUCK_DPIN_LINK && !error; ++i) {
        error = put(3, 0);
        if (!error) error = put(4, (uint8_t)(where[i] >> 8));
        if (!error) error = put(5, (uint8_t)where[i]);
        if (!error) error = niobe_cci_read(&gCamera, LT7911_ADDRESS, 0x54, state + i, 1);
    }
    const uint32_t closed = bus(false);
    return error || closed ? -EIO : 0;
}
int axrpuck_dpin_look(lt7911_picture *picture) {
    uint8_t info[LT7911_INFO_BYTES] = {}, format[3] = {};
    if (!gCamera.on) return -ENXIO;
    uint32_t error = bus(true);
    if (!error) error = put(LT7911_PAGE, LT7911_PAGE_INFO);
    if (!error) error = niobe_cci_read(&gCamera, LT7911_ADDRESS, LT7911_INFO, info, 12);
    if (!error) error = niobe_cci_read(&gCamera, LT7911_ADDRESS, LT7911_INFO + 12, info + 12, sizeof info - 12);
    if (!error) error = niobe_cci_read(&gCamera, LT7911_ADDRESS, LT7911_FORMAT, format, sizeof format);
    const uint32_t closed = bus(false);
    if (error || closed) {
        printf("axrpuck dpin: the bridge does not answer: %#x, %#x\n", error, closed);
        return -EIO;
    }
    lt7911_parse(info, format, picture);
    return 0;
}

int axrpuck_dpin_mipi(bool on) {
    static const uint8_t page[2] = {LT7911_PAGE, LT7911_PAGE_INFO};
    const uint8_t steps[6][2] = {{page[0], page[1]}, {LT7911_BUS, 1}, {page[0], page[1]}, {LT7911_MIPI, on}, {page[0], page[1]}, {LT7911_BUS, 0}};
    if (!gCamera.on) return -ENXIO;
    for (const auto &step : steps)
        if (const uint32_t error = put(step[0], step[1])) {
            printf("axrpuck dpin: camera output %s: %#x at %#x\n", on ? "on" : "off", error, step[0]);
            return -EIO;
        }
    return 0;
}

int axrpuck_dpin_capture_start(uint32_t clock_khz) {
    static bool threaded;
    if (!gCamera.on || !clock_khz) return -ENXIO;
    axrpuck_dpin_capture_stop();
    if (!ring()) {printf("axrpuck dpin: no memory for the pictures\n"); return -ENOMEM;}
    if (!threaded) {
        thread_t thread = nullptr;
        if (kernel_thread_start(captureThread, nullptr, &thread) != KERN_SUCCESS) return -ENOMEM;
        thread_deallocate(thread);
        threaded = true;
    }
    // The PHY's two 1.2 V and 0.88 V rails: the first is the display's vote already (AxrpuckDp.cpp), at the same voltage.
    int rc = axrpuck_rpmh_vote("ldod1", 0, 1200, 7);
    rc |= axrpuck_rpmh_vote("ldof1", 0, 880, 7);
    if (rc) {printf("axrpuck dpin: no rails for the receiver (%d)\n", rc); return -EIO;}
    gLaneKbps = clock_khz * 4;                         // 16 bits a pixel over four lanes
    __atomic_store_n(&gQuiet, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gRun, 1u, __ATOMIC_RELEASE);
    IOSleep(30);                                       // the lanes listen before the bridge talks
    return axrpuck_dpin_mipi(true);
}
uint32_t axrpuck_dpin_latest(void) {return __atomic_load_n(&gLatest, __ATOMIC_ACQUIRE);}
IOMemoryMap *axrpuck_dpin_map(task_t task) {
    return gRing.domain.live ? gRing.memory->createMappingInTask(task, 0, kIOMapAnywhere | kIOMapReadOnly) : nullptr;
}
void axrpuck_dpin_capture_stop(void) {
    if (!__atomic_load_n(&gRun, __ATOMIC_ACQUIRE)) return;
    axrpuck_dpin_mipi(false);
    __atomic_store_n(&gRun, 0u, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < 100 && !__atomic_load_n(&gQuiet, __ATOMIC_ACQUIRE); ++i) IOSleep(10);
}
