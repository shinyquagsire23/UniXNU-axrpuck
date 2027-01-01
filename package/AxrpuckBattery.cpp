// SPDX-License-Identifier: BSD-2-Clause-Patent
// The battery (boot-arg battery=0 turns it off). The audio DSP's charger firmware runs the charger and the fuel gauge; it answers questions
// about them on the channel that also carries the USB-C ports (AxrpuckAltmode.c, which passes this owner's messages on). Nothing is set
// here: only "get property" requests go out, one at a time, so charging stays what the firmware makes of it.
//
// Message layout and units as in Linux drivers/power/supply/qcom_battmgr.c (a reference only): owner 32778, type 1, opcode 0x30 (battery) or
// 0x32 (USB input), then {battery 0, property, 0}; the answer has the same opcode and {property, value, result}. Percent in 1/100, uV, uA,
// 1/100 degree C, uAh, seconds. The USB answer is about one of the two ports only: with the charger at the other one (port 1, the data port) it
// stays 0 while the battery charges, so charging counts as plugged in too.
//
// visionOS's powerd reads the battery from IOPMPowerSource services. This one carries the same keys as Apple's: CurrentCapacity of
// MaxCapacity 100 is the percentage, the AppleRaw ones are mAh.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckBattery.h"

namespace {

constexpr uint32_t kOwner = 32778, kRequest = 1, kBattery = 0x30, kUsb = 0x32;
enum : uint32_t {kStatus = 0, kHealth = 1, kPresent = 2, kPercent = 4, kSoh = 5, kVolts = 7, kAmps = 9, kTemperature = 12, kCounter = 14,
                 kCycles = 15, kDesign = 16, kFull = 17, kToFull = 19, kToEmpty = 20, kUsbOnline = 0, kUsbVolts = 1, kUsbAmps = 3};
// The Linux power_supply states the firmware reports.
enum : int32_t {kCharging = 1, kDischarging = 2, kNotCharging = 3, kFullState = 4};

struct Question {uint32_t opcode, property; bool often;};
constexpr Question kQuestions[] = {
    {kUsb, kUsbOnline, true}, {kBattery, kStatus, true}, {kBattery, kPercent, true}, {kBattery, kVolts, true}, {kBattery, kAmps, true},
    {kBattery, kTemperature, true}, {kUsb, kUsbVolts, false}, {kUsb, kUsbAmps, false}, {kBattery, kPresent, false},
    {kBattery, kHealth, false}, {kBattery, kSoh, false}, {kBattery, kCounter, false}, {kBattery, kCycles, false}, {kBattery, kDesign, false},
    {kBattery, kFull, false}, {kBattery, kToFull, false}, {kBattery, kToEmpty, false}};
constexpr unsigned kCount = sizeof kQuestions / sizeof *kQuestions, kSlowRounds = 12;
constexpr uint64_t kRoundNs = 5000000000ull, kAnswerNs = 1000000000ull;

// Written by the DSP thread, read by the publisher; each value is a word of its own and a round's end counts gRounds up.
volatile int32_t gValue[kCount];
volatile uint32_t gKnown, gRounds, gRefused, gLost;
AxrpuckAdspChannel *gChannel;
bool gUp;
unsigned gAt = kCount, gRound;
uint64_t gSentAt, gRoundAt;

uint64_t since(uint64_t then) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - then, &ns);
    return ns;
}

void ask() {
    while (gAt < kCount && gRound % kSlowRounds && !kQuestions[gAt].often) ++gAt;
    if (gAt >= kCount) {
        ++gRound;
        __atomic_fetch_add(&gRounds, 1u, __ATOMIC_RELEASE);
        return;
    }
    const uint32_t message[6] = {kOwner, kRequest, kQuestions[gAt].opcode, 0, kQuestions[gAt].property, 0};
    gSentAt = mach_absolute_time();
    if (axrpuck_adsp_send(gChannel, message, sizeof message)) gLost = gLost + 1;     // the time limit asks the next one
}

int32_t value(uint32_t opcode, uint32_t property, int32_t otherwise = 0) {
    for (unsigned i = 0; i < kCount; ++i)
        if (kQuestions[i].opcode == opcode && kQuestions[i].property == property) return gKnown >> i & 1 ? gValue[i] : otherwise;
    return otherwise;
}

}

class AxrpuckBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(AxrpuckBattery);
public:
    void take(void);
private:
    void number(const char *key, int64_t n) {
        const OSSymbol *name = OSSymbol::withCString(key);
        OSNumber *object = OSNumber::withNumber(uint64_t(n), 32);
        if (name && object) setPSProperty(name, object);
        OSSafeReleaseNULL(object);
        OSSafeReleaseNULL(name);
    }
    void flag(const char *key, bool on) {
        const OSSymbol *name = OSSymbol::withCString(key);
        if (name) setPSProperty(name, on ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(name);
    }
};
OSDefineMetaClassAndStructors(AxrpuckBattery, IOPMPowerSource)

void AxrpuckBattery::take() {
    const int32_t state = value(kBattery, kStatus), percent = (value(kBattery, kPercent) + 50) / 100;
    const bool charging = state == kCharging, full = state == kFullState, plugged = value(kUsb, kUsbOnline) || charging || full;
    const int32_t seconds = charging ? value(kBattery, kToFull, -1) : value(kBattery, kToEmpty, -1);
    setExternalConnected(plugged);
    setExternalChargeCapable(plugged);
    setBatteryInstalled(true);
    setIsCharging(charging);
    setCurrentCapacity(unsigned(percent));
    setMaxCapacity(100);
    setVoltage(unsigned(value(kBattery, kVolts) / 1000));
    setAmperage(value(kBattery, kAmps) / 1000);
    setCycleCount(unsigned(value(kBattery, kCycles)));
    setTimeRemaining(seconds > 0 && seconds < 7 * 86400 ? seconds / 60 : 65535);     // 65535: not known
    setLocation(0);
    flag("FullyCharged", full);
    flag("AppleRawExternalConnected", plugged);
    number("Temperature", value(kBattery, kTemperature));
    number("DesignCapacity", value(kBattery, kDesign) / 1000);
    number("AppleRawMaxCapacity", value(kBattery, kFull) / 1000);
    number("AppleRawCurrentCapacity", value(kBattery, kCounter) / 1000);
    updateStatus();                                                                  // tells powerd, if anything changed
}

namespace {

// What the puck takes from its battery with nothing charging it, by what it does: the one honest measure of a saving, since the firmware's
// USB current is not the whole input. It goes on counting with the cable out; the line is there when the cable is back.
struct Drain {uint64_t mW; uint32_t n;};
Drain gDrain[3][2];   // axrpuck_dp_idle(); with glasses
void drain(int32_t state) {
    static int last = -1;
    static unsigned settled;
    const int idle = axrpuck_dp_idle(), at = idle * 2 + (axrpuck_dp_posing() ? 1 : 0);
    const int32_t mV = value(kBattery, kVolts) / 1000, mA = value(kBattery, kAmps) / 1000;
    if (at != last || state != kDischarging || idle < 0 || idle > 2) {last = at; settled = 0; return;}
    if (++settled < 6 || mA >= 0 || mV <= 0) return;      // half a minute after a change the figures belong to it
    Drain &d = gDrain[idle][at & 1];
    d.mW += uint64_t(-int64_t(mA) * mV / 1000);
    ++d.n;
}
void sayDrain() {
    static const char *const kName[3] = {"in use", "at rest", "at a long rest"};
    char line[256];
    size_t used = 0;
    for (unsigned i = 0; i < 6; ++i) {
        const Drain &d = gDrain[i / 2][i & 1];
        if (d.n && used < sizeof line)
            used += size_t(snprintf(line + used, sizeof line - used, "%s %s%s %llu mW (%u s)", used ? "," : "", kName[i / 2],
                                    i & 1 ? "" : " without glasses", d.mW / d.n, d.n * 5));
    }
    if (used) printf("axrpuck battery: takes%s\n", line);
}

void publisher(void *, wait_result_t) {
    AxrpuckBattery *battery = nullptr;
    uint32_t seen = 0, said = 0;
    int32_t lastPercent = -1, lastState = -1, lastPlugged = -1;
    for (;;) {
        IOSleep(1000);
        const uint32_t rounds = __atomic_load_n(&gRounds, __ATOMIC_ACQUIRE);
        if (rounds == seen) continue;
        seen = rounds;
        const int32_t percent = value(kBattery, kPercent, -1), state = value(kBattery, kStatus, -1), plugged = value(kUsb, kUsbOnline, -1);
        drain(state);
        if (percent / 100 != lastPercent / 100 || state != lastState || plugged != lastPlugged || rounds - said >= 60) {
            said = rounds;
            lastPercent = percent; lastState = state; lastPlugged = plugged;
            printf("axrpuck battery: %d.%02d %% state %d usb %d, %d mV %d mA %d.%02d C; %d of %d mAh (new %d), %d cycles, health %d/%d; "
                   "to full %d s, to empty %d s; usb %d mV %d mA; present %d, known %#x, refused %#x, lost %u\n", percent / 100, percent % 100, state, plugged,
                   value(kBattery, kVolts) / 1000, value(kBattery, kAmps) / 1000, value(kBattery, kTemperature) / 100,
                   (value(kBattery, kTemperature) < 0 ? -1 : 1) * (value(kBattery, kTemperature) % 100), value(kBattery, kCounter) / 1000, value(kBattery, kFull) / 1000,
                   value(kBattery, kDesign) / 1000, value(kBattery, kCycles), value(kBattery, kHealth), value(kBattery, kSoh),
                   value(kBattery, kToFull, -1), value(kBattery, kToEmpty, -1), value(kUsb, kUsbVolts) / 1000, value(kUsb, kUsbAmps) / 1000,
                   value(kBattery, kPresent, -1), gKnown, gRefused, gLost);
            sayDrain();
        }
        // An empty battery would make visionOS shut down: without a believable answer there is none.
        if (percent < 50 || percent > 10000 || state < kCharging || state > kFullState || plugged < 0) continue;
        if (!battery) {
            battery = OSTypeAlloc(AxrpuckBattery);
            if (!battery || !battery->init() || !battery->attach(IOService::getPlatform())) {
                printf("axrpuck battery: the service did not start\n");
                return;
            }
            battery->setName("AppleSmartBattery");
            battery->take();
            battery->registerService();
            continue;
        }
        battery->take();
    }
}

}

extern "C" void axrpuck_battery_start(void) {
    int on = 1;
    PE_parse_boot_argn("battery", &on, sizeof on);
    if (!on) return;
    thread_t thread;
    if (kernel_thread_start(publisher, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

extern "C" void axrpuck_battery_link(AxrpuckAdspChannel *channel, int up) {
    gChannel = channel;
    gUp = up;
    gAt = kCount;
    gRoundAt = 0;
}

// DSP thread, often: the next round, or the next question after one without an answer.
extern "C" void axrpuck_battery_tick(void) {
    if (!gUp || !gChannel) return;
    if (gAt < kCount) {
        if (since(gSentAt) < kAnswerNs) return;
        gLost = gLost + 1;
        ++gAt;
        ask();
    } else if (!gRoundAt || since(gRoundAt) >= kRoundNs) {
        gRoundAt = mach_absolute_time();
        gAt = 0;
        ask();
    }
}

extern "C" void axrpuck_battery_receive(const uint8_t *data, uint32_t length) {
    uint32_t word[6];
    if (length < sizeof word) return;
    memcpy(word, data, sizeof word);
    if (gAt >= kCount || word[2] != kQuestions[gAt].opcode || word[3] != kQuestions[gAt].property) return;     // a notification, or too late
    if (word[5]) gRefused = gRefused | 1u << gAt;
    else {
        gValue[gAt] = int32_t(word[4]);
        gKnown = gKnown | 1u << gAt;
    }
    ++gAt;
    ask();
}
