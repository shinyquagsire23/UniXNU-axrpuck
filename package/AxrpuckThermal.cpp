// SPDX-License-Identifier: BSD-2-Clause-Patent
// Temperatures and the fan (boot-arg thermal; user approval 2026-12-20 for the fan's PMIC GPIOs, the MAX31760 and the temperature
// monitors). UniXNU has no thermal management: the GPU timeouts of 2026-12-20 started only after a run had warmed the puck, and
// resets of a hot puck end powered off.
//
//   thermal=0  off
//   thermal=1  read only: every TSENS sensor at start and a summary every 30 s; the fan's PMIC GPIOs and the MAX31760's
//              registers once
//   thermal=2  (default) then the fan on: pm8550ve GPIO 6 (the MAX31760's supply, maxim,pwr-en-gpio) and GPIO 7 (its driver,
//              maxim,driver-en-gpio) driven high. The MAX31760 is set up as the vendor's max31760_fan.c does (CR1 0x19, CR2 0x11 with
//              direct control, CR3 0x31 for the one fan there is); its power-on state looks for two fans and ran this one at full speed
//              with the board at 43 C. The duty (PWMR 0x50) follows the hottest sensor (AxrpuckFanCurve.h); fan-pwm=N (0-255) fixes it
//
// Sources (reference only): the niobe Android DT (tmp/android-dt/fdt.dts): tsens0-2 TM at 0xc228000/0xc229000/0xc22a000 with
// 15/13/6 sensors, the GPU zones gpuss-0..7 (trips 95/115/125 C); max31760@50 on i2c@898000 with fan-num 1; pm8550ve (SID 5)
// gpio6/gpio7 defaults "normal" function, output-low. Upstream tsens-v2.c / tsens.c (TM_Sn_STATUS 0xa0 + 4n: LAST_TEMP bits
// 11:0 signed deci-C, VALID bit 21); pinctrl-spmi-gpio.c (LV/MV GPIO: MODE_CTL 0x40 bits 1:0, DIG_VIN_CTL 0x41,
// DIG_PULL_CTL 0x42, DIG_OUT_SOURCE_CTL 0x44 bit 7 output value for the normal function, DIG_OUT_CTL 0x45, EN_CTL 0x46 bit 7);
// spmi-pmic-arb.c v7 (channel CMD 0x0, STATUS 0x8, WDATA0 0x10, RDATA0 0x18; EXT_WRITEL 0, EXT_READL 1; ownership table in
// CNFG); MAX31760 data sheet (CR1-3 0x00-0x02, PWMR 0x50, PWMV 0x51, TC1H/L 0x52/0x53, RTH/L 0x56/0x57, LTH/L 0x58/0x59, SR 0x5a).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckFanCurve.h"

extern "C" void axrpuck_gpu_say(void);     // AxrpuckGpuBoard.cpp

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

// ---- TSENS ----
constexpr uint64_t kTsensTm[3] = {0xc228000, 0xc229000, 0xc22a000};
constexpr unsigned kSensors[3] = {15, 13, 6};
constexpr uint32_t kTmStatus = 0xa0, kValid = 1u << 21;
// The GPU zones gpuss-0..7: tsens1 sensors 5..12.
constexpr unsigned kGpuController = 1, kGpuFirst = 5, kGpuLast = 12;
Window gTsens[3];

// Deci-degrees C, or INT32_MIN when the sensor's value is not valid.
int32_t sensor(unsigned controller, unsigned n) {
    const uint32_t v = rd(gTsens[controller].va + kTmStatus + 4 * n);
    if (!(v & kValid)) return INT32_MIN;
    return int32_t(v << 20) >> 20;
}
// "45.3"
void deci(char *out, size_t capacity, int32_t t) {
    if (t == INT32_MIN) {snprintf(out, capacity, "-"); return;}
    const int32_t a = t < 0 ? -t : t;
    snprintf(out, capacity, "%s%d.%d", t < 0 ? "-" : "", a / 10, a % 10);
}

// ---- SPMI (PMIC arbiter v7; thread context, own APID channels) ----
constexpr uint64_t kSpmiCore = 0xc400000, kSpmiCnfg = 0xc42d000, kSpmiObs = 0xc440000, kSpmiChn = 0xc500000;
constexpr uint32_t kObsEeStride = 0x8000, kObsApidStride = 0x20, kChnApidStride = 0x1000, kApidMap = 0x2000;
constexpr uint32_t kCmd = 0x00, kStatus = 0x08, kWdata0 = 0x10, kRdata0 = 0x18;
constexpr uint32_t kOpWrite = 0, kOpRead = 1, kEe = 0;
// pm8550ve (SID 5) GPIO 6 and 7: base 0x8800 + (n - 1) * 0x100.
constexpr uint32_t kPpidGpio[2] = {0x58d, 0x58e};
struct Gpio {Window obs, chn; int apid; uint32_t owner;};
Gpio gGpio[2];

int spmiWait(volatile uint8_t *ch) {
    for (unsigned n = 0; n < 100000; ++n) {
        const uint32_t s = rd(ch + kStatus);
        if (s & 1u) return (s & 0xeu) ? int(s) : 0;
        IODelay(1);
    }
    return -1;
}
// Status 9 is "dropped" (done + bit 3): the arbiter was busy with somebody else's command. The first read after the start got it on about
// half of the boots of 2026-12-22, and the fan stayed off. So each command is tried again a few times.
constexpr unsigned kTries = 10;
int spmiReadOnce(const Gpio &g, uint8_t address, uint8_t *value) {
    wr(g.obs.va + kCmd, (kOpRead << 27) | (uint32_t(address) << 4));
    const int rc = spmiWait(g.obs.va);
    if (!rc) *value = uint8_t(rd(g.obs.va + kRdata0));
    return rc;
}
int spmiRead(const Gpio &g, uint8_t address, uint8_t *value) {
    int rc = -1;
    for (unsigned n = 0; n < kTries && (rc = spmiReadOnce(g, address, value)); ++n) IOSleep(2);
    return rc;
}
int spmiWriteOnce(const Gpio &g, uint8_t address, uint8_t value) {
    wr(g.chn.va + kWdata0, value);
    wr(g.chn.va + kCmd, (kOpWrite << 27) | (uint32_t(address) << 4));
    return spmiWait(g.chn.va);
}
int spmiWrite(const Gpio &g, uint8_t address, uint8_t value) {
    int rc = -1;
    for (unsigned n = 0; n < kTries && (rc = spmiWriteOnce(g, address, value)); ++n) IOSleep(2);
    return rc;
}
bool spmiPrepare() {
    Window core = {}, cnfg = {};
    if (!mapWindow(core, kSpmiCore, 0x3000) || !mapWindow(cnfg, kSpmiCnfg, 0x4000)) return false;
    const uint32_t version = rd(core.va), apids = rd(core.va + 4) & 0x7ffu;
    if (version < 0x70000000u || version >= 0x80000000u || !apids || apids > 1024) {
        printf("axrpuck thermal: SPMI arbiter %#x apids %u\n", version, apids);
        return false;
    }
    for (int k = 0; k < 2; ++k) {
        gGpio[k].apid = -1;
        for (uint32_t i = 0; i < apids; ++i) {
            const uint32_t map = rd(core.va + kApidMap + 4 * i);
            if (!map || ((map >> 8) & 0xfff) != kPpidGpio[k]) continue;
            const uint32_t owner = rd(cnfg.va + 4 * i) & 7u;
            if (gGpio[k].apid < 0 || owner == kEe) {gGpio[k].apid = int(i); gGpio[k].owner = owner;}
        }
        if (gGpio[k].apid < 0) {printf("axrpuck thermal: no APID for PPID %#x\n", kPpidGpio[k]); return false;}
        if (!mapWindow(gGpio[k].obs, kSpmiObs + kObsEeStride * kEe + kObsApidStride * uint32_t(gGpio[k].apid), kObsApidStride) ||
            !mapWindow(gGpio[k].chn, kSpmiChn + kChnApidStride * uint32_t(gGpio[k].apid), kChnApidStride))
            return false;
    }
    return true;
}
// "gpio6 apid 0x.. owner 0 type 0x10/0x11 st 0x.. mode 0x.. vin 0x.. pull 0x.. src 0x.. out 0x.. en 0x.."
void gpioReport(const char *when) {
    static const uint8_t regs[] = {0x04, 0x05, 0x08, 0x40, 0x41, 0x42, 0x44, 0x45, 0x46};
    for (int k = 0; k < 2; ++k) {
        uint8_t v[sizeof regs] = {};
        int rc = 0;
        for (size_t i = 0; i < sizeof regs && !rc; ++i) rc = spmiRead(gGpio[k], regs[i], &v[i]);
        if (rc) {printf("axrpuck thermal %s: gpio%d read rc %d\n", when, 6 + k, rc); continue;}
        printf("axrpuck thermal %s: gpio%d apid %#x owner %u type %#x/%#x st %#x mode %#x vin %#x pull %#x src %#x out %#x en %#x\n",
               when, 6 + k, gGpio[k].apid, gGpio[k].owner, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]);
    }
}
// Drives the pin high with the normal function, as Android's gpio_set_value on a "normal", output pin: MODE output (0x40 = 1), source
// normal with the output bit set (0x44 = 0x80), enabled (0x46 = 0x80). Only a GPIO/LV-MV subtype the read identified.
bool gpioHigh(int k) {
    uint8_t type = 0, subtype = 0;
    if (spmiRead(gGpio[k], 0x04, &type) || spmiRead(gGpio[k], 0x05, &subtype) || type != 0x10 || subtype < 0x10 || subtype > 0x13) {
        printf("axrpuck thermal: gpio%d type %#x/%#x is not an LV/MV GPIO, not driven\n", 6 + k, type, subtype);
        return false;
    }
    if (gGpio[k].owner != kEe) {printf("axrpuck thermal: gpio%d owned by EE %u, not driven\n", 6 + k, gGpio[k].owner); return false;}
    int rc = spmiWrite(gGpio[k], 0x44, 0x80);
    if (!rc) rc = spmiWrite(gGpio[k], 0x40, 0x01);
    if (!rc) rc = spmiWrite(gGpio[k], 0x46, 0x80);
    if (rc) printf("axrpuck thermal: gpio%d write rc %d\n", 6 + k, rc);
    return rc == 0;
}

// ---- MAX31760 ----
constexpr uint8_t kFan = 0x50;
bool gFanSeen;
unsigned gFanRpm;
void fanReport(const char *when) {
    uint8_t cr[3] = {}, live[10] = {};
    const int a = axrpuck_i2c_read(kFan, 0x00, cr, 3), b = a == 3 ? axrpuck_i2c_read(kFan, 0x51, live, 10) : -9;
    if (a != 3 || b != 10) {printf("axrpuck thermal %s: max31760 read rc %d/%d\n", when, a, b); return;}
    gFanSeen = true;
    // live: PWMV 0x51, TC1H/L, TC2H/L, RTH/L, LTH/L, SR 0x5a. Tach count TC1H:TC1L; RPM = 60 * 100000 / (count * 2) for 2 pulses per revolution (data sheet).
    const unsigned count = unsigned(live[1]) << 8 | live[2];
    const unsigned rpm = count && count != 0xffff ? 3000000u / count : 0;
    gFanRpm = rpm;
    // Remote and local temperature: 11 bits, 0.125 C per LSB, two's complement (RTH:RTL, LTH:LTL).
    const int remote = int(int16_t(uint16_t(live[5]) << 8 | live[6])) / 32, local = int(int16_t(uint16_t(live[7]) << 8 | live[8])) / 32;
    printf("axrpuck thermal %s: max31760 cr %#x/%#x/%#x pwm %u/255 tach %#x (%u rpm) remote %d.%u local %d.%u sr %#x\n", when, cr[0],
           cr[1], cr[2], live[0], count, rpm, remote / 8, unsigned((remote < 0 ? -remote : remote) % 8) * 125 / 100, local / 8,
           unsigned((local < 0 ? -local : local) % 8) * 125 / 100, live[9]);
}

unsigned gMode = 2;
int gPwm = -1;

void summary() {
    char text[3][16], gpu[16];
    int32_t controllerMax[3] = {INT32_MIN, INT32_MIN, INT32_MIN}, gpuMax = INT32_MIN;
    for (unsigned c = 0; c < 3; ++c) {
        if (!gTsens[c].va) continue;
        for (unsigned n = 0; n < kSensors[c]; ++n) {
            const int32_t t = sensor(c, n);
            if (t == INT32_MIN) continue;
            if (controllerMax[c] == INT32_MIN || t > controllerMax[c]) controllerMax[c] = t;
            if (c == kGpuController && n >= kGpuFirst && n <= kGpuLast && (gpuMax == INT32_MIN || t > gpuMax)) gpuMax = t;
        }
    }
    for (unsigned c = 0; c < 3; ++c) deci(text[c], sizeof text[c], controllerMax[c]);
    deci(gpu, sizeof gpu, gpuMax);
    printf("axrpuck thermal: max C tsens0 %s tsens1 %s tsens2 %s gpu %s\n", text[0], text[1], text[2], gpu);
    axrpuck_gpu_say();
}

AxrpuckFan gCurve;
int gDuty = -1;    // what was last written, 0-255
bool gFanUp;   // both pins were driven and the controller answered
int32_t hottest() {
    int32_t most = INT32_MIN;
    for (unsigned c = 0; c < 3; ++c)
        for (unsigned n = 0; gTsens[c].va && n < kSensors[c]; ++n)
            if (sensor(c, n) > most) most = sensor(c, n);
    return most;
}
bool fanDuty() {
    const int duty = gPwm >= 0 ? gPwm : axrpuck_fan_step(&gCurve, hottest()) * 255 / 100;
    if (duty != gDuty) gDuty = axrpuck_i2c_write(kFan, 0x50, uint8_t(duty)) ? -1 : duty;
    return gDuty >= 0;
}
void fanStart() {
    const bool power = gpioHigh(0);
    IOSleep(50);
    if (power) fanReport("powered");
    bool ready = false;
    if (power && gFanSeen) {
        gDuty = -1;
        ready = fanDuty();      // the duty first: CR2 hands control over to it
        const int rc = axrpuck_i2c_write(kFan, 0x00, 0x19) | axrpuck_i2c_write(kFan, 0x02, 0x31) | axrpuck_i2c_write(kFan, 0x01, 0x11);
        ready = ready && !rc;
        printf("axrpuck thermal: fan set up, duty %d/255 rc %d\n", gDuty, rc);
    }
    const bool driver = power && gpioHigh(1);
    gFanUp = false;
    gpioReport("fan on");
    IOSleep(2000);
    gFanSeen = false;
    fanReport(driver ? "fan on" : "fan driver off");
    gFanUp = driver && ready && gFanSeen;
}

void thermalThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "thermal");
    for (unsigned c = 0; c < 3; ++c)
        if (!mapWindow(gTsens[c], kTsensTm[c], 0x1000)) printf("axrpuck thermal: tsens%u mapping failed\n", c);
    // Every sensor once: "tsens1: 45.3 46.0 ...".
    for (unsigned c = 0; c < 3; ++c) {
        if (!gTsens[c].va) continue;
        char line[256];
        size_t used = size_t(snprintf(line, sizeof line, "axrpuck thermal: tsens%u C:", c));
        for (unsigned n = 0; n < kSensors[c] && used < sizeof line; ++n) {
            char t[16];
            deci(t, sizeof t, sensor(c, n));
            used += size_t(snprintf(line + used, sizeof line - used, " %s", t));
        }
        printf("%s\n", line);
    }
    const bool spmi = spmiPrepare();
    if (spmi) gpioReport("at start");
    fanReport("at start");
    if (gMode >= 2 && spmi) fanStart();
    for (unsigned tick = 0;; ++tick) {
        summary();
        if (gFanSeen && tick % 4 == 3) fanReport("now");
        if (gMode >= 2 && spmi && (!gFanUp || (gPwm != 0 && tick % 4 == 3 && !gFanRpm))) {
            printf("axrpuck thermal: the fan does not run, starting it again\n");
            fanStart();
        }
        for (unsigned n = 0; n < 15; ++n) {
            if (gFanUp && !fanDuty()) gFanUp = false;
            IOSleep(2000);
        }
    }
}

}  // namespace

extern "C" void axrpuck_thermal_start(void) {
    static bool started;
    if (__atomic_exchange_n(&started, true, __ATOMIC_ACQ_REL)) return;
    if (!PE_parse_boot_argn("thermal", &gMode, sizeof gMode)) gMode = 2;
    if (!gMode) return;
    unsigned pwm = 0;
    if (PE_parse_boot_argn("fan-pwm", &pwm, sizeof pwm) && pwm <= 255) gPwm = int(pwm);
    thread_t thread = nullptr;
    if (kernel_thread_start(thermalThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else printf("axrpuck thermal: thread start failed\n");
}
