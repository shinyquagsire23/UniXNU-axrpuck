// SPDX-License-Identifier: BSD-2-Clause-Patent
// The puck's video processor (VPU, Qualcomm "iris3"): votes, clocks and power domains (VIDEO_CODEC.md).
//
// One short argument, since the command line is nearly full: vpu=AS, the step S (the last digit) and what is allowed A (the digits before it:
// 1 rails, 2 clocks, 4 firmware, added up). Without its permission a step prints what it would do and stops.
//   vpu=0        (default) nothing is mapped or read
//   vpu=1        what the boot firmware left: clocks, command database entries, translation entries, the firmware file. Writes nothing.
//   vpu=12       the rails' and the bus's votes
//   vpu=33       clocks and power domains on, three of the VPU's registers read, off again
//   vpu=34 .. 77 the driver, in kernels built with AXRPUCK_IRIS: AxrpuckVideoIris.cpp
//   vpu-wait=S   seconds before the first step, 20 by default: the log over USB starts late. Step 7 does not wait.
//
// The rails are apps' own votes for the active set, as Android's clock driver makes them; RPMh keeps the largest of everybody's, and a reset
// drops ours. They are made once and not taken back: what the boot firmware had voted in the same place is not known.
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckVideo.h"
#include "AxrpuckWireless.h"

const char kAxrpuckVideoFirmware[] = "/private/var/ngpu/fw/vpu33_4v.mbn";
niobe_video_cc gAxrpuckVideoCc;

namespace {
// 1014 MHz: the VPU's core at 338 MHz, the highest rate at which both rails need only their middle level (SVS). By the vendor's load
// formula it carries an encoder at 3840x2160 and 60 pictures a second.
constexpr uint32_t kRate = 1014;
// Our vote replaces the one the boot firmware may have made for these rails, which cannot be read: never below nominal.
constexpr uint32_t kLeastLevel = 256;
constexpr uint32_t kMemoryKBps = 4000000;   // both ways, for one 4K stream or the puck's screen at 90 pictures a second
AxrpuckWindow gCc, gVpu;
unsigned argument() {
    unsigned value = 0;
    return PE_parse_boot_argn("vpu", &value, sizeof value) ? value : 0;
}

uint32_t ccRead(void *, unsigned window, uint32_t offset) {return (window == NIOBE_VIDEO_GCC ? gAxrpuckGcc : gCc).rd(offset);}
void ccWrite(void *, unsigned window, uint32_t offset, uint32_t value) {(window == NIOBE_VIDEO_GCC ? gAxrpuckGcc : gCc).wr(offset, value);}
void ccDelay(void *, unsigned us) {IODelay(us);}
const niobe_video_io kIo = {nullptr, ccRead, ccWrite, ccDelay};

int failed(const char *what) {
    printf("axrpuck vpu: %s failed at %s: %#x, refused %u\n", what, gAxrpuckVideoCc.step ? gAxrpuckVideoCc.step : "?", gAxrpuckVideoCc.value,
           gAxrpuckVideoCc.refused);
    return -EIO;
}

bool map() {
    if (!axrpuck_wireless_windows() || !gCc.map(NIOBE_VIDEOCC_BASE, NIOBE_VIDEOCC_BYTES) || !gVpu.map(NIOBE_VPU_BASE, NIOBE_VPU_BYTES)) {
        printf("axrpuck vpu: map failed\n");
        return false;
    }
    gAxrpuckVideoCc.io = &kIo;
    return true;
}

void survey() {
    niobe_video_cc *c = &gAxrpuckVideoCc;
    const bool reachable = niobe_video_reachable(c);
    printf("axrpuck vpu: gcc ahb %#x xo %#x axi0 %#x: the clock controller is %s\n", nv_rd(c, NIOBE_VIDEO_GCC, NV_GCC_AHB),
           nv_rd(c, NIOBE_VIDEO_GCC, NV_GCC_XO), nv_rd(c, NIOBE_VIDEO_GCC, NV_GCC_AXI0), reachable ? "reachable" : "not clocked, not read");
    if (reachable) {
        for (const niobe_video_register &r : kNiobeVideoKnown)
            if (r.window == NIOBE_VIDEO_CC) printf("axrpuck vpu: videocc %#06x %#x\n", r.offset, nv_rd(c, NIOBE_VIDEO_CC, r.offset));
    }
    uint32_t unit = 0, width = 0;
    const int rc = axrpuck_cmd_db_bcm("MM1", &unit, &width);
    printf("axrpuck vpu: MM1 in the command database: %d (unit %u width %u)\n", rc, unit, width);
    const bool taken = axrpuck_smmu_matched("vpu", NIOBE_VPU_SID), takenPixel = axrpuck_smmu_matched("vpu", NIOBE_VPU_SID_PIXEL);
    printf("axrpuck vpu: streams %#x and %#x %s\n", NIOBE_VPU_SID, NIOBE_VPU_SID_PIXEL, taken || takenPixel ? "have an entry already" : "are free");
    printf("axrpuck vpu: firmware file: %d\n", axrpuck_pas_check(kAxrpuckVideoFirmware, NIOBE_VPU_REGION_BYTES));
}

// The wrapper registers that the vendor's driver reads before there is a firmware (msm_vidc_iris3.c): core power, interrupt status and mask.
void look() {
    printf("axrpuck vpu: core power %#x, interrupts %#x mask %#x\n", gVpu.rd(0xb0080), gVpu.rd(0xb000c), gVpu.rd(0xb0010));
}

int powerTest() {
    int rc = axrpuck_video_votes();
    if (!rc) rc = axrpuck_video_controller(true);
    if (rc) return rc;
    niobe_video_cc *c = &gAxrpuckVideoCc;
    printf("axrpuck vpu: controller on at %u MHz, dividers %#x %#x\n", c->mhz, nv_rd(c, NIOBE_VIDEO_CC, NV_MVS0C_DIV), nv_rd(c, NIOBE_VIDEO_CC, NV_MVS0_DIV));
    rc = axrpuck_video_core(true);
    if (!rc) {
        printf("axrpuck vpu: core on\n");
        look();
        rc = axrpuck_video_core(false);
    }
    const int off = axrpuck_video_controller(false);
    printf("axrpuck vpu: off again: %d\n", rc ? rc : off);
    return rc ? rc : off;
}

void videoThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "vpu");
    unsigned step = argument() % 10, seconds = 20;
    PE_parse_boot_argn("vpu-wait", &seconds, sizeof seconds);
    if (step < AXRPUCK_VPU_SERVE) IOSleep((seconds < 600 ? seconds : 600) * 1000);
    if (!map()) return;
    if (step >= AXRPUCK_VPU_SERVE) {axrpuck_video_iris(step); return;}
    survey();
    if (step == AXRPUCK_VPU_RAILS) printf("axrpuck vpu: votes: %d\n", axrpuck_video_votes());
    if (step >= AXRPUCK_VPU_CLOCKS && powerTest()) return;
    if (step >= AXRPUCK_VPU_MEMORY) axrpuck_video_iris(step);
}
}  // namespace

extern "C" bool axrpuck_video_allowed(unsigned bit) {return argument() / 10 & bit;}

extern "C" int axrpuck_video_votes(void) {
    static bool made;
    if (made) return 0;   // the callers are serialized: this file's thread, then the driver's lock
    const struct niobe_video_rate *rate = niobe_video_rate(kRate);
    const uint32_t mxc = rate->mxc > kLeastLevel ? rate->mxc : kLeastLevel, mmcx = rate->mmcx > kLeastLevel ? rate->mmcx : kLeastLevel;
    if (!axrpuck_video_allowed(AXRPUCK_VPU_ALLOW_RAILS)) {
        printf("axrpuck vpu: would vote mxc.lvl %u, mmcx.lvl %u, bus MM1 on, memory %u kBps; not allowed (vpu=1x)\n", mxc, mmcx, kMemoryKBps);
        return -EPERM;
    }
    // The memory rail before the logic's. -19: the DSP's thread has not mapped RPMh yet (adsp=2).
    int rc = -ENODEV;
    for (unsigned tries = 0; tries < 60 && (rc = axrpuck_rpmh_vote("mxc.lvl", 1, mxc, 0)) == -ENODEV; ++tries) IOSleep(500);
    if (!rc) rc = axrpuck_rpmh_vote("mmcx.lvl", 1, mmcx, 0);
    if (!rc) rc = axrpuck_rpmh_bcm_vote("MM1", 0, 0, 1);
    if (!rc) rc = axrpuck_memory_vote(2, kMemoryKBps, kMemoryKBps);
    if (rc) {printf("axrpuck vpu: votes failed (%d)\n", rc); return rc > 0 ? -rc : rc;}
    IOSleep(5);
    made = true;
    return 0;
}

extern "C" int axrpuck_video_controller(bool on) {
    niobe_video_cc *c = &gAxrpuckVideoCc;
    if (!on) {
        niobe_video_controller_off(c);
        return 0;
    }
    if (!axrpuck_video_allowed(AXRPUCK_VPU_ALLOW_CLOCKS)) {
        printf("axrpuck vpu: would set PLL0 to %u MHz and turn on MVS0C, MVS0 and their clocks; not allowed (vpu=2x)\n", kRate);
        return -EPERM;
    }
    if (!niobe_video_prepare(c, kRate) || !niobe_video_controller_on(c)) return failed("power on");
    return 0;
}
extern "C" int axrpuck_video_core(bool on) {
    if (on) return niobe_video_core_on(&gAxrpuckVideoCc) ? 0 : failed("core on");
    niobe_video_core_off(&gAxrpuckVideoCc);
    return 0;
}
extern "C" int axrpuck_video_handover(void) {return niobe_video_core_by_firmware(&gAxrpuckVideoCc, true) ? 0 : failed("handover");}
extern "C" volatile uint8_t *axrpuck_video_registers(void) {return gVpu.va;}

extern "C" __attribute__((weak)) void axrpuck_video_iris(unsigned step) {
    printf("axrpuck vpu: step %u needs a kernel built with AXRPUCK_IRIS\n", step);
}

// From axrpuck_adsp_start (adsp=2).
extern "C" void axrpuck_video_start(void) {
    if (!(argument() % 10)) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(videoThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
