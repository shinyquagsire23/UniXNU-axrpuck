// SPDX-License-Identifier: BSD-2-Clause-Patent
// The puck's three buttons, and the same three on the glasses, as the Apple Vision Pro's Digital Crown (boot-arg buttons): home presses it, volume up and down turn it.
//
//   buttons=0  off
//   buttons=1  read the buttons and print changes only
//   buttons=2  (default) then publish them as two HID devices (AxrpuckTouchHid.cpp). Volume up and down turn the Crown: 16 steps a
//              press, more while held (AxrpuckButtonSteps.h). SurfBoard's SFBRealityDialObserver takes scroll events (their Y value is the step) from any
//              built-in service with usage page 0xff0b, usage 1. Home is consumer Menu (0x0c/0x40), the "menu" button of Apple's
//              device tree; SurfBoard tells single, double, triple and long presses apart itself.
//              The top button is consumer Power (0x0c/0x30), as on Apple's other devices; only the glasses' program presses it.
//   buttons=3  as 2, but volume up and down are the plain volume keys (consumer 0xe9/0xea), which SurfBoard also takes
//
// The PMIC is only read, never written: the boot firmware sets these inputs up. Each poll starts one one-byte SPMI read per register
// on its own observer channel (as AxrpuckThermal.cpp).
//
// Sources (reference only): the niobe Android DT (tmp/android-dt/fdt.dts): pmk8550 (SID 0) pon_hlos@1300 pwrkey KEY_POWER and resin
// KEY_VOLUMEUP; gpio_keys "volume_up" on pm8550vs@2 gpio6, active low, linux,code 0x72 = KEY_VOLUMEDOWN (its label is wrong: the
// button was pressed and read under Android). Upstream pm8941-pwrkey.c (PON_RT_STS 0x10: GEN3_RESIN_N_SET bit 6, GEN3_KPDPWR_N_SET
// bit 7, both set while pressed), pinctrl-spmi-gpio.c (input value: RT_STS 0x10 bit 0; EN_CTL 0x46 bit 7), spmi-pmic-arb.c v7.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckButtonSteps.h"

namespace {

struct Window {IOMemoryMap *map; volatile uint8_t *va;};
bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(volatile uint8_t *at) {return *reinterpret_cast<volatile uint32_t *>(at);}
void wr(volatile uint8_t *at, uint32_t value) {*reinterpret_cast<volatile uint32_t *>(at) = value; __asm__ volatile("dsb sy" ::: "memory");}

constexpr uint64_t kSpmiCore = 0xc400000, kSpmiCnfg = 0xc42d000, kSpmiObs = 0xc440000;
constexpr uint32_t kObsApidStride = 0x20, kApidMap = 0x2000, kEe = 0;
constexpr uint32_t kCmd = 0x00, kStatus = 0x08, kRdata0 = 0x18, kOpRead = 1;
constexpr uint8_t kRealTime = 0x10;

enum {kPon, kGpio, kPeripherals};
const uint32_t kPpid[kPeripherals] = {0x013, 0x28d};   // SID 0 at 0x1300; SID 2 at 0x8d00 (GPIO 6)
Window gChannel[kPeripherals];

int spmiRead(int which, uint8_t address, uint8_t *value) {
    volatile uint8_t *ch = gChannel[which].va;
    wr(ch + kCmd, (kOpRead << 27) | (uint32_t(address) << 4));
    for (unsigned n = 0; n < 2000; ++n) {
        const uint32_t s = rd(ch + kStatus);
        if (s & 1u) {
            if (s & 0xeu) return int(s);
            *value = uint8_t(rd(ch + kRdata0));
            return 0;
        }
        IODelay(1);
    }
    return -1;
}
bool spmiPrepare() {
    Window core = {}, cnfg = {};
    bool ok = mapWindow(core, kSpmiCore, 0x3000) && mapWindow(cnfg, kSpmiCnfg, 0x4000);
    const uint32_t version = ok ? rd(core.va) : 0, apids = ok ? rd(core.va + 4) & 0x7ffu : 0;
    if (version >> 28 != 7 || !apids || apids > 1024) {
        printf("axrpuck buttons: SPMI arbiter %#x apids %u\n", version, apids);
        ok = false;
    }
    for (int k = 0; ok && k < kPeripherals; ++k) {
        int apid = -1;
        for (uint32_t i = 0; i < apids; ++i) {
            const uint32_t map = rd(core.va + kApidMap + 4 * i);
            if (map && ((map >> 8) & 0xfff) == kPpid[k] && (apid < 0 || (rd(cnfg.va + 4 * i) & 7u) == kEe)) apid = int(i);
        }
        if (apid < 0) printf("axrpuck buttons: no APID for PPID %#x\n", kPpid[k]);
        ok = apid >= 0 && mapWindow(gChannel[k], kSpmiObs + kObsApidStride * uint32_t(apid), kObsApidStride);
    }
    if (core.map) core.map->release();
    if (cnfg.map) cnfg.map->release();
    return ok;
}

uint32_t gMode = 2;
uint32_t gInjected;   // the buttons held from the Mac (axrpuck_buttons_inject)
uint32_t gGlasses;    // the buttons held on the glasses (kern.axrpuck_buttons)

void submit(IOService *device, const char *name, uint8_t value) {
    uint8_t bytes[8] = {1, value};
    static uint32_t failed;
    const int rc = device ? axrpuck_hid_submit(device, bytes) : 0;
    if (rc && ++failed <= 5) printf("axrpuck buttons: %s report %#x rc %#x\n", name, value, rc);
}

void buttonsThread(void *, wait_result_t) {
    if (!spmiPrepare()) return;
    uint8_t pon = 0, gpio = 1, enabled = 0, mode = 0, pull = 0;
    const int rc[] = {spmiRead(kPon, kRealTime, &pon), spmiRead(kGpio, kRealTime, &gpio), spmiRead(kGpio, 0x46, &enabled),
                      spmiRead(kGpio, 0x40, &mode), spmiRead(kGpio, 0x42, &pull)};
    printf("axrpuck buttons: pon %#x rc %d, gpio6 value %#x rc %d en %#x mode %#x pull %#x rc %d/%d/%d\n", pon, rc[0], gpio, rc[1],
           enabled, mode, pull, rc[2], rc[3], rc[4]);
    // A disabled input reads as pressed forever: leave volume down out rather than turn the Crown on its own.
    const bool down = !rc[1] && !rc[2] && (enabled & 0x80);
    IOService *keys = gMode >= 2 ? axrpuck_hid_publish(AXRPUCK_HID_KEYS) : nullptr;
    IOService *dial = gMode == 2 ? axrpuck_hid_publish(AXRPUCK_HID_DIAL) : nullptr;
    button_state state = {};
    uint32_t last = 0;
    unsigned errors = 0;
    while (errors < 100) {
        IOSleep(BUTTON_POLL_MS);
        if (spmiRead(kPon, kRealTime, &pon) || (down && spmiRead(kGpio, kRealTime, &gpio))) {++errors; continue;}
        errors = 0;
        uint32_t raw = __atomic_load_n(&gInjected, __ATOMIC_RELAXED) | __atomic_load_n(&gGlasses, __ATOMIC_RELAXED);
        if (pon & 0x80) raw |= BUTTON_HOME;
        if (pon & 0x40) raw |= BUTTON_UP;
        if (down && !(gpio & 1)) raw |= BUTTON_DOWN;
        int step = 0;
        const uint32_t held = button_step(&state, raw, &step);
        if (held != last) {
            printf("axrpuck buttons:%s%s%s\n", held & BUTTON_HOME ? " home" : "", held & BUTTON_UP ? " up" : "",
                   held & BUTTON_DOWN ? " down" : held & BUTTON_TOP ? " top" : held ? "" : " released");
            const uint32_t mask = gMode == 3 ? BUTTON_HOME | BUTTON_UP | BUTTON_DOWN | BUTTON_TOP : BUTTON_HOME | BUTTON_TOP;
            if ((held ^ last) & mask) submit(keys, "key", uint8_t(held & mask));
            last = held;
        }
        if (step && dial) {
            submit(dial, "dial", uint8_t(int8_t(step)));
            static uint32_t turns;
            if (++turns <= 3) printf("axrpuck buttons: dial %d\n", step);
        }
    }
    printf("axrpuck buttons: stopped, the PMIC does not answer\n");
}

}  // namespace

// kern.axrpuck_buttons, for tools/puck_glassesd, which hears of the glasses' own buttons: the ones held now, 1 home, 2 volume up, 4 volume down, 8 the top button.
static int glassesButtons SYSCTL_HANDLER_ARGS {
#pragma unused(arg1, arg2)
    int held = int(__atomic_load_n(&gGlasses, __ATOMIC_RELAXED));
    const int error = sysctl_handle_int(oidp, &held, 0, req);
    if (!error && req->newptr) {
        __atomic_store_n(&gGlasses, uint32_t(held) & (BUTTON_HOME | BUTTON_UP | BUTTON_DOWN | BUTTON_TOP), __ATOMIC_RELAXED);
        axrpuck_dp_wake();
    }
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_buttons, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0, glassesButtons, "I", "");

extern "C" void axrpuck_buttons_inject(uint32_t held) {__atomic_store_n(&gInjected, held & (BUTTON_HOME | BUTTON_UP | BUTTON_DOWN), __ATOMIC_RELAXED);}

extern "C" void axrpuck_buttons_start(void) {
    static bool started;
    if (__atomic_exchange_n(&started, true, __ATOMIC_ACQ_REL)) return;
    PE_parse_boot_argn("buttons", &gMode, sizeof gMode);
    if (!gMode) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(buttonsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck buttons: thread start failed\n");
}
