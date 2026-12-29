// SPDX-License-Identifier: BSD-2-Clause-Patent
// The puck's trackpad (boot-arg touch): Azoteq IQS9150 at I2C 0x56 on qupv3_se9_i2c (AxrpuckI2c.cpp, engine SE5), reset GPIO 49,
// ready line GPIO 50 (active low), I/O supply GPIO 51 (niobe Android DT, iqs9150@56).
//
//   touch=0  off
//   touch=1  power up and read the product number only
//   touch=2  then load the start-up settings and print touch frames
//   touch=3  (default) then publish the HID pointer (AxrpuckTouchHid.cpp) and feed it (AxrpuckTouchGesture.h); the USB console's
//            POINTER command (xnu_usb_control.py ... pointer --dx N --dy N --buttons N --count N) feeds the same device from the Mac,
//            and with --buttons 16/32/64 holds home, volume up or volume down (AxrpuckButtons.cpp); --buttons 8 is a key instead:
//            --dx its usage (page 7), --dy the modifiers' bits, --count how long it is held in steps of 8 ms
//
// Protocol (behaviour of the vendor driver iqs9150.ko; register names from the IQS9150 data sheet): 16-bit register addresses, low
// byte first. The controller opens a communication window by pulling the ready line low; a write to 0xEEEE closes it. All settings are
// in the controller's RAM and last until its next reset; it raises "show reset" (info flags bit 7) when it needs them again.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <libkern/c++/OSKext.h>
#include <libkern/c++/OSMetaClass.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckTouchGesture.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern "C" void axrpuck_hid_static_init(void) __asm__("__GLOBAL__sub_I_AxrpuckTouchHid.cpp");
extern "C" IOService *axrpuck_hid_allocate(int kind);
extern "C" int qcom_usb_debug_register_pointer(int (*handler)(uint64_t argument));

namespace {

constexpr uint8_t kDevice = 0x56;
constexpr uint16_t kProduct = 0x1000, kFrame = 0x101c, kConfig = 0x11be, kEndWindow = 0xeeee;
constexpr uint16_t kProductNumber = 0x076a;
constexpr unsigned kFrameBytes = 64, kFingers = TOUCH_FINGERS;
constexpr uint8_t kShowReset = 0x80;                 // info flags (0x1020), low byte
constexpr uint32_t kMaxX = 1440, kMaxY = 2880;

struct Setting {uint16_t reg; uint8_t count; uint8_t data[52];};
// The vendor driver's IQS9150_Init, in its order: 36 writes, 1172 bytes.
const Setting kSettings[] = {
    {0x115c, 26, {0x7b, 0x0e, 0x7d, 0x0e, 0x1e, 0x13, 0x7b, 0x0e, 0x83, 0x0e, 0x75, 0x0e, 0x83, 0x0e, 0x61, 0x0e, 0x7d,
        0x0e, 0x64, 0x0e, 0x87, 0x0e, 0x62, 0x0e, 0x8a, 0x0e}},
    {0x1176, 2, {0xff, 0xff}},
    {0x1178, 2, {0x01, 0x00}},
    {0x117a, 28, {0x21, 0x4d, 0x02, 0x61, 0x02, 0x61, 0x02, 0x63, 0x02, 0x61, 0x02, 0x61, 0x02, 0x61, 0x02, 0x5d, 0x02,
        0x5f, 0x02, 0x5f, 0x02, 0x5f, 0x02, 0x61, 0xc1, 0x68, 0x02, 0x5f}},
    {0x1196, 12, {0xc8, 0x00, 0x2c, 0x01, 0x32, 0x00, 0x32, 0x00, 0xe8, 0x03, 0x32, 0x14}},
    {0x11a2, 26, {0x0a, 0x00, 0x60, 0x00, 0x30, 0x00, 0x14, 0x00, 0x28, 0x00, 0x08, 0x00, 0x3c, 0x00, 0x08, 0x00, 0x78,
        0x00, 0xdc, 0x05, 0x03, 0x04, 0x64, 0x00, 0x10, 0x00}},
    {0x11bc, 6, {0xe0, 0x00, 0x4e, 0x37, 0x30, 0x00}},
    {0x11c2, 10, {0xff, 0x17, 0x00, 0xf1, 0x00, 0x00, 0x00, 0x00, 0xff, 0x0f}},
    {0x11cc, 8, {0x14, 0x10, 0x08, 0x08, 0x01, 0x01, 0x32, 0x32}},
    {0x11d4, 4, {0x8c, 0x08, 0xa0, 0x10}},
    {0x11d8, 10, {0x28, 0x02, 0x02, 0x28, 0x02, 0x02, 0xc5, 0x43, 0x40, 0x4b}},
    {0x11e2, 20, {0x6c, 0x19, 0x0c, 0x07, 0xa0, 0x05, 0x40, 0x0b, 0x06, 0x00, 0x7c, 0x00, 0x07, 0x80, 0x14, 0x08, 0x14,
        0x14, 0x04, 0x14}},
    {0x11f6, 32, {0x1f, 0xff, 0xff, 0x00, 0xfa, 0x00, 0x2c, 0x01, 0xa0, 0x00, 0xe8, 0x03, 0xf4, 0x01, 0xe0, 0x01, 0xe0,
        0x01, 0xd0, 0x07, 0xa0, 0x00, 0x50, 0x00, 0x50, 0x00, 0x20, 0x00, 0x64, 0x00, 0x20, 0x00}},
    {0x1218, 46, {0x15, 0x09, 0x16, 0x06, 0x13, 0x07, 0x14, 0x08, 0x0a, 0x17, 0x0b, 0x0c, 0x01, 0x0d, 0x00, 0x12, 0x05,
        0x11, 0x04, 0x10, 0x03, 0x0f, 0x02, 0x0e, 0x18, 0x20, 0x21, 0x23, 0x22, 0x2b, 0x2a, 0x24, 0x25, 0x26, 0x27, 0x28,
        0x29, 0x20, 0x1b, 0x1c, 0x1a, 0x1e, 0x1d, 0x1f, 0x00, 0x00}},
    {0x1246, 44, {0x01, 0x00, 0x00, 0x01, 0x13, 0x07, 0x14, 0x08, 0x0a, 0x17, 0x0b, 0x0c, 0x01, 0x0d, 0x00, 0x12, 0x05,
        0x11, 0x04, 0x10, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0x1272, 44, {0x01, 0x00, 0x00, 0x01, 0x13, 0x07, 0x14, 0x08, 0x0a, 0x17, 0x0b, 0x0c, 0x01, 0x0d, 0x00, 0x12, 0x05,
        0x11, 0x04, 0x10, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0x129e, 44, {}},
    {0x12ca, 44, {}},
    {0x12f6, 50, {}},
    {0x1328, 50, {}},
    {0x135a, 50, {}},
    {0x138c, 50, {}},
    {0x13be, 50, {}},
    {0x13f0, 50, {}},
    {0x1422, 50, {}},
    {0x1454, 50, {}},
    {0x1486, 50, {}},
    {0x14b8, 50, {}},
    {0x14ea, 6, {}},
    {0x14f0, 34, {}},
    {0x1512, 48, {}},
    {0x1542, 48, {}},
    {0x1572, 52, {}},
    {0x15a6, 30, {}},
    {0x15c4, 40, {}},
    {0x2000, 6, {0x01, 0x02, 0x03, 0x03, 0x1e, 0x00}},
};

// TLMM 0xf000000 + REG_BASE 0x100000, 0x1000 a pin (pinctrl-niobe.c): CFG at 0 (pull 1:0, function 5:2, drive 8:6, output enable
// 9), IN_OUT at 4 (input bit 0, output bit 1).
constexpr uint64_t kTlmmPins = 0xf100000;
constexpr unsigned kResetPin = 49, kReadyPin = 50, kSupplyPin = 51;
volatile uint8_t *gPins;   // from pin 49
uint32_t gMode = 3;

volatile uint32_t &pinReg(unsigned pin, unsigned offset) {
    return *reinterpret_cast<volatile uint32_t *>(gPins + (pin - kResetPin) * 0x1000 + offset);
}
void barrier() {__asm__ volatile("dsb sy" ::: "memory");}
void drive(unsigned pin, bool high) {
    pinReg(pin, 4) = high ? 2u : 0u;
    barrier();
    pinReg(pin, 0) = (pinReg(pin, 0) & ~0x3ffu) | (1u << 9);   // GPIO, no pull, 2 mA, output
    barrier();
}
bool ready() {return !(pinReg(kReadyPin, 4) & 1u);}
bool waitReady(unsigned milliseconds) {
    for (unsigned waited = 0; waited < milliseconds; ++waited) {
        if (ready()) return true;
        IOSleep(1);
    }
    return ready();
}
bool endWindow() {
    const uint8_t zero = 0;
    const bool ok = axrpuck_touch_i2c_write(kDevice, kEndWindow, &zero, 1) == 0;
    // The line goes high shortly after; without this wait the same window would be read twice.
    for (unsigned n = 0; ok && ready() && n < 5; ++n) IOSleep(1);
    return ok;
}

bool powerUp() {
    IODeviceMemory *memory = IODeviceMemory::withRange(kTlmmPins + kResetPin * 0x1000ull, 0x3000);
    IOMemoryMap *map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    if (!map) return false;
    gPins = reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress());
    printf("axrpuck touch: pins at start %#x/%#x %#x/%#x %#x/%#x\n", pinReg(kResetPin, 0), pinReg(kResetPin, 4), pinReg(kReadyPin, 0),
           pinReg(kReadyPin, 4), pinReg(kSupplyPin, 0), pinReg(kSupplyPin, 4));
    pinReg(kReadyPin, 0) = (pinReg(kReadyPin, 0) & ~0x3ffu) | 3u;   // GPIO, pull-up, input
    barrier();
    drive(kResetPin, false);
    drive(kSupplyPin, false);
    IOSleep(10);
    drive(kSupplyPin, true);
    IOSleep(10);
    drive(kResetPin, true);
    return true;
}

bool identify() {
    if (!waitReady(3000)) {
        printf("axrpuck touch: the ready line stayed high\n");
        return false;
    }
    uint8_t id[8] = {};
    const int got = axrpuck_touch_i2c_read(kDevice, kProduct, id, sizeof id);
    const unsigned product = id[0] | unsigned(id[1]) << 8;
    printf("axrpuck touch: product %#x version %u.%u (read %d)%s\n", product, id[2] | id[3] << 8, id[4] | id[5] << 8, got,
           product == kProductNumber ? ": IQS9150" : "");
    // After a reset a stop bit closes the window, so there is nothing to end here.
    return got == int(sizeof id) && product == kProductNumber;
}

bool configure() {
    // First window: a stop bit no longer closes the window, so the settings can go in one.
    const uint8_t config = 0x4e;
    if (!waitReady(1000) || axrpuck_touch_i2c_write(kDevice, kConfig, &config, 1)) return false;
    if (!waitReady(1000)) return false;
    for (const Setting &s : kSettings)
        if (axrpuck_touch_i2c_write(kDevice, s.reg, s.data, s.count)) {
            printf("axrpuck touch: setting %#x failed\n", s.reg);
            return false;
        }
    // From here the controller opens windows for touches only. It may have closed this one itself (a refused write); if the settings
    // did not take, the next frame carries "show reset".
    endWindow();
    return true;
}
void restart() {
    drive(kResetPin, false);
    IOSleep(10);
    drive(kResetPin, true);
}

// ---- HID ----
IOService *gPad;
touch_state gGesture;

// The class registers once, after its superclass's family (the trackpad's and the buttons' threads both come here).
bool registerClass() {
    enum {kNew, kBusy, kDone, kFailed};
    static int state = kNew;
    int expected = kNew;
    if (__atomic_compare_exchange_n(&state, &expected, kBusy, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        bool ok = !OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
        void *handle = ok ? OSMetaClass::preModLoad(g_kernel_kmod_info.name) : nullptr;
        if (handle) axrpuck_hid_static_init();
        ok = handle && !OSMetaClass::postModLoad(handle);
        __atomic_store_n(&state, ok ? kDone : kFailed, __ATOMIC_RELEASE);
    }
    while ((expected = __atomic_load_n(&state, __ATOMIC_ACQUIRE)) == kBusy) IOSleep(10);
    return expected == kDone;
}
}  // namespace

// The device hangs off IOHIDResource like any virtual HID device.
extern "C" IOService *axrpuck_hid_publish(int kind) {
    if (!registerClass()) {printf("axrpuck hid: class registration failed\n"); return nullptr;}
    OSDictionary *match = IOService::serviceMatching("IOHIDResource");
    IOService *resource = match ? IOService::waitForMatchingService(match, 5000000000ULL) : nullptr;
    OSSafeReleaseNULL(match);
    IOService *device = resource ? axrpuck_hid_allocate(kind) : nullptr;
    bool attached = false, started = false;
    if (device && device->init()) {
        attached = device->attach(resource);
        started = attached && device->start(resource);
    }
    if (!started && device) {
        if (attached) device->detach(resource);
        OSSafeReleaseNULL(device);
    }
    static const char *const names[] = {"pointer", "keys", "dial", "keyboard"};
    printf("axrpuck hid: %s %s (resource %d attached %d)\n", names[kind], started ? "published" : "failed", resource != nullptr, attached);
    OSSafeReleaseNULL(resource);
    return device;
}

namespace {
// Points a scroll goes per 100 pad counts (4 mm); boot-arg touch-scroll.
uint32_t gScrollPercent = 60;
void send(const touch_report &r) {
    static int32_t restX, restY;
    int8_t wheel = r.wheel, pan = r.pan;
    if (r.phase) {
        // The content follows the fingers: up for a positive vertical value, right for a negative horizontal one.
        const int32_t scale = int32_t(gScrollPercent << 16) / 100;
        const int rc = axrpuck_hid_scroll(gPad, -r.scrollY * scale, -r.scrollX * scale, r.phase);
        static int last = -1;
        if (rc != last) printf("axrpuck touch: scroll with phases rc %#x\n", last = rc);
        if (rc) {   // no driver found: wheel steps of 60 counts, as before
            restX += r.scrollX; restY += r.scrollY;
            wheel = int8_t(-restY / 60); pan = int8_t(restX / 60);
            restY += wheel * 60; restX -= pan * 60;
        }
    }
    uint8_t bytes[8] = {1, r.buttons, uint8_t(r.dx), uint8_t(r.dx >> 8), uint8_t(r.dy), uint8_t(r.dy >> 8), uint8_t(wheel), uint8_t(pan)};
    static uint32_t sent, failed;
    static uint8_t buttons;
    if (r.phase && r.buttons == buttons && !r.dx && !r.dy && !wheel && !pan) return;
    const int rc = axrpuck_hid_submit(gPad, bytes);
    ++(rc ? failed : sent);
    if (sent + failed == 1 || (rc && failed <= 5) || r.buttons != buttons)
        printf("axrpuck touch: HID report %u rc %#x buttons %u failed %u\n", sent + failed, rc, r.buttons, failed);
    buttons = r.buttons;
}
void step(const touch_finger *fingers) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    touch_report r;
    if (touch_step(&gGesture, uint32_t(ns / 1000000), fingers, &r)) send(r);
}
// A frame, or null for the passing of time (it ends a tap's click).
void feed(const uint8_t *frame) {
    if (!gPad) return;
    touch_finger fingers[TOUCH_FINGERS] = {};
    for (unsigned f = 0; frame && f < TOUCH_FINGERS; ++f) {
        const uint8_t *p = frame + 8 + 8 * f;
        const uint16_t x = uint16_t(p[0] | p[1] << 8), y = uint16_t(p[2] | p[3] << 8);
        fingers[f] = {x != 0xffff && x <= kMaxX && y <= kMaxY, x, y};
    }
    step(frame ? fingers : nullptr);
}
// One command from the Mac (qcom_usb_pointer_handler) waits here until this file's thread has sent its reports, 8 ms apart.
uint64_t gInjected;
int inject(uint64_t argument) {
    if (!__atomic_load_n(&gPad, __ATOMIC_ACQUIRE)) return -1;
    uint64_t expected = 0;
    return (argument & 0xff) && __atomic_compare_exchange_n(&gInjected, &expected, argument, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
// visionOS's log on the USB console (userspace/logconsole): while that program listens, every process sends it each of its lines, and that
// took over 40 % of the running time of SurfBoard's main thread while an environment was changing (v262). So it is off, unless the boot-arg logs=1 is there; buttons 0x80 from the Mac turn it
// the other way.
uint32_t gLogs = 0;
bool gSwiping;
// The keyboard for keys from the Mac. While one is attached visionOS folds its own keyboard up to a bar without keys, so it is unplugged again
// when no key came for a while.
IOService *gKeyboard;
uint64_t gKeyboardUsed;
constexpr uint64_t kKeyboardStays = 10000000000;
// One step of a key from the Mac: down with the first report, up with the last. False: ask again later, the keyboard is still being made.
bool sendKey(uint64_t argument, uint64_t ns) {
    static uint64_t ready;
    static bool down;
    gKeyboardUsed = ns;
    if (!gKeyboard) {
        gKeyboard = axrpuck_hid_publish(AXRPUCK_HID_KEYBOARD);
        ready = ns + 1500000000;    // the system's driver has to find it
        down = false;
    }
    if (!gKeyboard) return true;
    if (ns < ready) return false;
    const bool last = (argument & 0xff) <= 1;
    if (down && !last) return true;
    uint8_t bytes[8] = {1, last ? uint8_t(0) : uint8_t(argument >> 32), last ? uint8_t(0) : uint8_t(argument >> 48)};
    down = !last;
    if (const int rc = axrpuck_hid_submit(gKeyboard, bytes)) printf("axrpuck touch: key rc %#x\n", rc);
    return true;
}
void unplugKeyboard() {
    if (!gKeyboard) return;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    if (ns - gKeyboardUsed < kKeyboardStays) return;
    const bool gone = gKeyboard->terminate();
    printf("axrpuck hid: keyboard %s\n", gone ? "unplugged" : "stays, terminate refused");
    OSSafeReleaseNULL(gKeyboard);
}
void sendInjected() {
    static uint64_t last;
    static bool turned;
    const uint64_t argument = __atomic_load_n(&gInjected, __ATOMIC_ACQUIRE);
    if (!argument) return;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    if (ns - last < 8000000) return;
    last = ns;
    if (argument >> 27 & 1) {
        if (sendKey(argument, ns)) __atomic_store_n(&gInjected, (argument & 0xff) > 1 ? argument - 1 : 0, __ATOMIC_RELEASE);
        return;
    }
    axrpuck_buttons_inject(uint32_t(argument >> 28) & 7);   // buttons 0x10 home, 0x20 volume up, 0x40 volume down
    const bool turn = argument >> 31 & 1;
    if (turn && !turned) printf("axrpuck logs: %s\n", __atomic_xor_fetch(&gLogs, 1, __ATOMIC_RELAXED) ? "on" : "off");
    turned = turn;
    if (argument >> 26 & 1) {   // buttons 4: two fingers on the pad that go dx, dy counts a report and lift after the last (a swipe)
        static int32_t x, y;
        const bool first = !gSwiping;
        if (first) {x = 700; y = 1400;} else {x += int16_t(argument >> 48); y += int16_t(argument >> 32);}
        gSwiping = (argument & 0xff) > 1;
        touch_finger fingers[TOUCH_FINGERS] = {};
        for (int f = 0; gSwiping && f < 2; ++f) fingers[f] = {true, uint16_t(touch_clamp(x, 60000) + 200 * f), uint16_t(touch_clamp(y, 60000))};
        step(fingers);
        __atomic_store_n(&gInjected, gSwiping ? argument - 1 : 0, __ATOMIC_RELEASE);
        return;
    }
    const touch_report r = {uint8_t(argument >> 24 & 3), int16_t(argument >> 48), int16_t(argument >> 32), int8_t(argument >> 16), int8_t(argument >> 8), 0, 0, 0};
    send(r);
    // The low byte counts the reports left; no left means the slot is free.
    __atomic_store_n(&gInjected, (argument & 0xff) > 1 ? argument - 1 : 0, __ATOMIC_RELEASE);
}

void report(const uint8_t *frame) {
    static uint32_t lines;
    static bool wasDown;
    char line[200];
    size_t used = 0;
    unsigned down = 0;
    for (unsigned f = 0; f < kFingers; ++f) {
        const uint8_t *p = frame + 8 + 8 * f;
        const unsigned x = p[0] | p[1] << 8, y = p[2] | p[3] << 8, strength = p[4] | p[5] << 8, area = p[6] | p[7] << 8;
        if (x == 0xffff || x > kMaxX || y > kMaxY) continue;
        ++down;
        if (used < sizeof line - 40) used += size_t(snprintf(line + used, sizeof line - used, " %u:(%u,%u s%u a%u)", f, x, y, strength, area));
    }
    // The first frames, each touch's start and end, and one frame in 32 between.
    static uint32_t frames;
    if (!down && !wasDown) return;
    if (lines < 20 || (down != 0) != wasDown || !(frames++ % 32)) {
        ++lines;
        printf("axrpuck touch: %u down%s flags %#x\n", down, down ? line : "", frame[6] | frame[7] << 8);
    }
    wasDown = down != 0;
}

void touchThread(void *, wait_result_t) {
    if (!powerUp()) {
        printf("axrpuck touch: mapping failed\n");
        return;
    }
    if (!identify() || gMode < 2) return;
    unsigned failures = 0, resets = 0;
    bool configured = false;
    if (gMode >= 3) {
        __atomic_store_n(&gPad, axrpuck_hid_publish(AXRPUCK_HID_POINTER), __ATOMIC_RELEASE);
        if (gPad) printf("axrpuck touch: pointer from the USB console %s\n", qcom_usb_debug_register_pointer(inject) ? "ready" : "refused");
    }
    bool sized = false;
    while (failures < 20 && resets < 20) {
        if (gPad && !sized && (sized = axrpuck_hid_surface(gPad, kMaxX * 40, kMaxY * 40)))   // 25 counts/mm
            printf("axrpuck touch: surface %u x %u mm told\n", kMaxX / 25, kMaxY / 25);
        sendInjected();
        unplugKeyboard();
        if (!configured) {
            configured = configure();
            printf("axrpuck touch: settings %s\n", configured ? "loaded" : "failed");
            if (!configured) {++failures; restart(); IOSleep(500); continue;}
        }
        if (!ready()) {feed(nullptr); IOSleep(4); continue;}
        uint8_t frame[kFrameBytes];
        if (axrpuck_touch_i2c_read(kDevice, kFrame, frame, sizeof frame) != int(sizeof frame)) {
            ++failures;
            IOSleep(20);
            continue;
        }
        failures = 0;
        if (frame[4] & kShowReset) {   // it restarted: the settings are gone
            ++resets;
            printf("axrpuck touch: controller reset seen (flags %#x)\n", frame[4] | frame[5] << 8);
            configured = false;
            continue;
        }
        report(frame);
        feed(frame);
        endWindow();
    }
    printf("axrpuck touch: stopped after %u failures, %u resets\n", failures, resets);
}

}  // namespace

SYSCTL_UINT(_kern, OID_AUTO, axrpuck_logs, CTLFLAG_RD | CTLFLAG_LOCKED, &gLogs, 0, "");

extern "C" void axrpuck_touch_start(void) {
    static bool started;
    if (__atomic_exchange_n(&started, true, __ATOMIC_ACQ_REL)) return;
    PE_parse_boot_argn("logs", &gLogs, sizeof gLogs);
    gLogs = gLogs != 0;
    PE_parse_boot_argn("touch", &gMode, sizeof gMode);
    PE_parse_boot_argn("touch-scroll", &gScrollPercent, sizeof gScrollPercent);
    if (gScrollPercent > 1000) gScrollPercent = 1000;
    if (!gMode) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck touch: thread start failed\n");
}
