// SPDX-License-Identifier: BSD-2-Clause-Patent
// The DisplayPort input on the data port (port 1), Android's "wired mirror": the PS8822 multiplexer hands the plug's fast lanes to a Lontium
// LT7911UXC, which turns DisplayPort into MIPI CSI-2 for the camera receiver. This file is the USB-C half: it tells the DSP's port manager to
// offer the input, powers the bridge, turns the multiplexer and raises the hot plug signal. The order and the times are those of Android's
// lontium-lt7911uxc.ko and usbmux_ps8822.ko (GPL, read for facts only).
//
// The input is off unless somebody wants it: then the port offers it and reconnects, which the other end sees as a cable pulled and plugged
// again. The debug gadget lives on the same port, at USB 2 while DisplayPort has all four fast lanes.
// The bridge's own firmware (its flash) is never touched.
//
//   dpin-test=N    N seconds after the start on for 60 s, then off, and all of it once more after a minute
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckDpInCamera.h"
#include "AxrpuckDpInLink.h"
#include "AxrpuckWireless.h"

namespace {
// TLMM pins of the device tree's lt7911uxc node.
constexpr unsigned kReset = 58, kInterrupt = 59, k1v1 = 60, k3v3 = 61;
constexpr unsigned kMuxHpd = 75;                       // the multiplexer's node: hpd-gpios
constexpr uint32_t kOutput = 1u << 9;                  // GPIO function, no pull, 2 mA, output
constexpr uint8_t kMux = 0x10;                         // PS8822, page 0
constexpr unsigned kAttentionMs = 400;                 // attention_delay_ms

volatile uint32_t gWanted;
volatile uint32_t gReport, gReports;                   // the DSP's last report and how many there were
bool gPowered;
unsigned gFlip, gLanes;

void muxWrite(uint8_t reg, uint8_t value) {
    const int rc = axrpuck_i2c_write(kMux, reg, value);
    uint8_t back = 0;
    const int got = axrpuck_i2c_read(kMux, reg, &back, 1);
    printf("axrpuck dpin: mux %#x = %#x rc %d, reads %#x (%d)\n", reg, value, rc, back, got);
}
void hotPlug(bool high) {
    muxWrite(DPIN_MUX_HPD, dpin_mux_hpd(high));
    axrpuck_pin(kMuxHpd, kOutput, high);
}
void power(bool on) {
    if (on == gPowered) return;
    gPowered = on;
    if (!on) {
        axrpuck_pin(k3v3, kOutput, 0);
        IOSleep(20);
        axrpuck_pin(k1v1, kOutput, 0);
        axrpuck_pin(kReset, kOutput, 0);
        printf("axrpuck dpin: bridge off\n");
        return;
    }
    const int rc = axrpuck_rpmh_vote("ldob4", 0, 1800, 7);   // stays on: the two switches below are the bridge's own
    IOSleep(20);
    axrpuck_pin(kReset, kOutput, 0);
    IOSleep(10);
    axrpuck_pin(k1v1, kOutput, 1);
    IOSleep(10);
    axrpuck_pin(k3v3, kOutput, 1);
    IOSleep(40);
    axrpuck_pin(kReset, kOutput, 1);
    IOSleep(20);
    printf("axrpuck dpin: bridge on, rail %d, interrupt pin %d\n", rc, axrpuck_pin_level(kInterrupt));
}
// What the bridge says about the picture, when it is something new.
void look() {
    static lt7911_picture last;
    lt7911_picture now = {};
    if (axrpuck_dpin_camera_on() || axrpuck_dpin_look(&now) || !memcmp(&now, &last, sizeof now)) return;
    last = now;
    printf("axrpuck dpin: picture %ux%u of %ux%u at %u kHz, %u.%02u Hz, format %u, event %#x; sound %u kHz, %u channels\n", now.width, now.height,
           now.htotal, now.vtotal, now.clock, now.fps100 / 100, now.fps100 % 100, now.format, now.event, now.audio_khz, now.audio);
}
void detach(bool acknowledge) {
    muxWrite(DPIN_MUX_MODE, dpin_mux_mode(0, gFlip));
    hotPlug(false);
    if (acknowledge) axrpuck_altmode_dpin(DPIN_PAN_ACK, 0x81);
    gLanes = 0;
    power(false);
}
void report(uint32_t value) {
    const unsigned lanes = dpin_lanes(value);
    gFlip = dpin_flip(value, gFlip);
    printf("axrpuck dpin: the port says dp %#x orientation %u mux %u: %u lanes\n", value & 0xff, (value >> 8) & 0xff, value >> 16, lanes);
    if (!lanes) {
        if (gLanes) detach(true);
        else axrpuck_altmode_dpin(DPIN_PAN_ACK, 0x81);
        return;
    }
    if (gLanes == lanes) {axrpuck_altmode_dpin(DPIN_PAN_ACK, 0x81); return;}
    power(true);
    muxWrite(DPIN_MUX_MODE, dpin_mux_mode(lanes, gFlip));
    gLanes = lanes;
    axrpuck_altmode_dpin(DPIN_PAN_ACK, 0x81);
    const uint32_t before = gReports;
    IOSleep(kAttentionMs);
    if (gReports != before) return;                    // something new meanwhile: that decides
    hotPlug(true);
    axrpuck_altmode_dpin(DPIN_ATTENTION, 1);
    printf("axrpuck dpin: hot plug raised\n");
}
[[noreturn]] void worker(void *, wait_result_t) {
    unsigned test = 0;
    (void)PE_parse_boot_argn("dpin-test", &test, sizeof test);
    uint32_t seen = 0, on = 0;
    uint64_t lastPin = 2, nextLook = 0;
    for (uint64_t ms = 0;; ms += 20) {
        if (test) {
            const uint64_t s = ms / 1000;
            __atomic_store_n(&gWanted, (s >= test && s < test + 60) || (s >= test + 120 && s < test + 180) ? 1u : 0u, __ATOMIC_RELAXED);
        }
        const uint32_t wanted = __atomic_load_n(&gWanted, __ATOMIC_ACQUIRE);
        if (wanted != on) {
            on = wanted;
            if (!axrpuck_wireless_windows()) {printf("axrpuck dpin: no pins\n"); break;}
            uint8_t mode = 0, hpd = 0;
            const int a = axrpuck_i2c_read(kMux, DPIN_MUX_MODE, &mode, 1), b = axrpuck_i2c_read(kMux, DPIN_MUX_HPD, &hpd, 1);
            printf("axrpuck dpin: %s; mux mode %#x (%d) hpd %#x (%d), pins %d %d %d %d\n", on ? "on" : "off", mode, a, hpd, b,
                   axrpuck_pin_level(kReset), axrpuck_pin_level(kInterrupt), axrpuck_pin_level(k1v1), axrpuck_pin_level(k3v3));
            if (on) gFlip = (mode >> 5) & 1;           // as the boot firmware left it for USB
            else if (gLanes) detach(false);
            axrpuck_altmode_dpin_offer(on);
        }
        const uint32_t reports = __atomic_load_n(&gReports, __ATOMIC_ACQUIRE);
        if (reports != seen) {
            seen = reports;
            report(gReport);
        }
        if (gPowered) {
            const uint64_t pin = axrpuck_pin_level(kInterrupt);
            if (pin != lastPin) {
                printf("axrpuck dpin: interrupt pin %llu at %llu ms\n", lastPin = pin, ms);
                nextLook = ms + 200;
            }
            if (gLanes && ms >= nextLook) {look(); nextLook = ms + 3000;}
        }
        IOSleep(20);
    }
    thread_terminate(current_thread());
    for (;;) IOSleep(1000000);
}
}  // namespace

extern "C" int axrpuck_dpin_report(uint8_t dp, uint8_t orientation, uint8_t mux) {
    if (!dpin_is_input(dp) || !__atomic_load_n(&gWanted, __ATOMIC_ACQUIRE)) return 0;
    gReport = dpin_report(dp, orientation, mux);
    __atomic_fetch_add(&gReports, 1u, __ATOMIC_RELEASE);
    return 1;
}
extern "C" void axrpuck_dpin_want(int on) {__atomic_store_n(&gWanted, on ? 1u : 0u, __ATOMIC_RELEASE);}
extern "C" void axrpuck_dpin_start(void) {
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
