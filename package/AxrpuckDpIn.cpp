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
// Who wants it: kern.axrpuck_dpin (AxrpuckDpInView.h), for as long as somebody reads it, and the tests:
//   dpin-test=N    N seconds after the start on for 60 s, then off, and all of it once more after a minute
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckDpInCamera.h"
#include "AxrpuckDpInLink.h"
#include "AxrpuckDpInSound.h"
#include "AxrpuckDpInView.h"
#include "AxrpuckWireless.h"

extern "C" boolean_t IOTaskHasEntitlement(task_t task, const char *entitlement);
extern "C" void qcom_usb_debug_lanes_back(void) __attribute__((weak_import));
extern "C" void qcom_usb_debug_hid_offer(int on) __attribute__((weak_import));
extern "C" int qcom_usb_debug_hid_ready(void) __attribute__((weak_import));
extern "C" int qcom_usb_debug_mic_state(void) __attribute__((weak_import));
extern "C" void qcom_usb_debug_mic_send(const int16_t *samples, size_t count) __attribute__((weak_import));
extern "C" int qcom_usb_debug_hid_send(const void *report, size_t bytes) __attribute__((weak_import));
extern "C" void qcom_usb_debug_pad_offer(unsigned kind) __attribute__((weak_import));
extern "C" int qcom_usb_debug_pad_state(void) __attribute__((weak_import));
extern "C" int qcom_usb_debug_pad_send(const void *report, size_t bytes) __attribute__((weak_import));

namespace {
// TLMM pins of the device tree's lt7911uxc node.
constexpr unsigned kReset = 58, kInterrupt = 59, k1v1 = 60, k3v3 = 61;
constexpr unsigned kMuxHpd = 75;                       // the multiplexer's node: hpd-gpios
constexpr uint32_t kOutput = 1u << 9;                  // GPIO function, no pull, 2 mA, output
constexpr uint8_t kMux = 0x10;                         // PS8822, page 0
constexpr unsigned kAttentionMs = 400;                 // attention_delay_ms
// No question to the bridge for this long after the hot plug, unless its interrupt pin moves; Android's driver does the same. A question holds the
// bridge's processor for 0.2 s, and a Switch 2 trains the link once, 0.25 s after the hot plug: of its five tries with a finished handshake the three
// with a question then gave no picture, the two without did (v637, v638).
constexpr uint64_t kTrainMs = 5000, kOursMs = 3000;    // kOursMs: how long an empty plug may be our own reconnect

volatile uint32_t gWanted;
volatile uint64_t gAskedNs;                            // when a program last read the view
volatile uint64_t gPadNs;                              // when it last played a controller, and which
volatile uint32_t gPadKind, gConsole;                  // gConsole: a console's picture is here
constexpr uint64_t kPadNs = 3000000000ull;
IOLock *gViewLock;
IOMemoryMap *gMap, *gSoundMap;                         // the rings in one program at a time
int gMapPid;
volatile uint32_t gReport, gReports, gEmpty;           // the DSP's last report, how many there were, and whether one was of an empty plug
uint64_t gNextLook, gLastPin = 2;                      // the next question to the bridge, the interrupt pin
bool gPowered;
unsigned gFlip, gLanes;
bool gCaptures, gAskedAgain;                           // the second: the bridge was asked once more, without a picture since
constexpr uint64_t kPauseMs = 10000, kSureMs = 10000, kSureConsoleMs = 12000;     // a console talks to its dock first: 3 s
uint32_t gLatestSeen, gStill;
lt7911_picture gLast;                                  // the bridge's last report

uint64_t nowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}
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
// How far the link came, while there is no picture: the bridge's own DPCD, what Android's driver looks at 5 s after the hot plug.
void lookAtLink() {
    static uint8_t last[AXRPUCK_DPIN_LINK];
    uint8_t now[AXRPUCK_DPIN_LINK] = {};
    if (axrpuck_dpin_link(now) || !memcmp(now, last, sizeof now)) return;
    memcpy(last, now, sizeof now);
    printf("axrpuck dpin: link: rate %#x, lanes %#x, status %#x %#x, aligned %#x\n", now[0], now[1], now[2], now[3], now[4]);
}
// What the bridge says about the picture, when it is something new. As in Android's driver: a report of nothing is passed over while a source has
// the lanes, and a change of the sound alone leaves the picture alone (the bridge fell silent when its output was switched off and on for it).
void look() {
    lt7911_picture now = {};
    if (axrpuck_dpin_camera_on()) return;
    if (!gLast.width) lookAtLink();
    if (axrpuck_dpin_look(&now)) return;
    if (!lt7911_shows(&now)) return;
    const bool same = lt7911_same(&now, &gLast);
    if (same && gCaptures) {                           // nothing came since the last look: ask the bridge for its output again
        const uint32_t latest = axrpuck_dpin_latest();
        if (latest == gLatestSeen && ++gStill >= 2) {
            // When that was not enough, the receiver as well: it can start into a stream it never finds its way into (v642).
            const bool all = gAskedAgain;
            gAskedAgain = true;
            printf("axrpuck dpin: no pictures; %s again: %d\n", all ? "receiver" : "output on", all ? axrpuck_dpin_capture_start(now.clock) : axrpuck_dpin_mipi(true));
            gStill = 0;
        }
        if (latest != gLatestSeen) {gStill = 0; gAskedAgain = false;}
        gLatestSeen = latest;
    }
    if (same && now.audio_khz == gLast.audio_khz && now.audio == gLast.audio) return;
    gLast = now;
    printf("axrpuck dpin: picture %ux%u of %ux%u at %u kHz, %u.%02u Hz, format %u, event %#x; sound %u kHz, %u channels\n", now.width, now.height,
           now.htotal, now.vtotal, now.clock, now.fps100 / 100, now.fps100 % 100, now.format, now.event, now.audio_khz, now.audio);
    axrpuck_dpin_sound(now.audio_khz == 48 && now.audio == 2);
    if (same) return;
    gStill = 0;
    gCaptures = false;
    if (now.width == AXRPUCK_DPIN_WIDTH && now.height == AXRPUCK_DPIN_HEIGHT && !now.format) {
        const int rc = axrpuck_dpin_capture_start(now.clock);
        if (rc) printf("axrpuck dpin: capture: %d\n", rc);
        gCaptures = !rc;
    } else axrpuck_dpin_capture_stop();
}
void detach(bool acknowledge) {
    axrpuck_dpin_sound(false);
    axrpuck_dpin_capture_stop();
    gCaptures = false;
    gLast = {};
    muxWrite(DPIN_MUX_MODE, dpin_mux_mode(0, gFlip));
    hotPlug(false);
    if (acknowledge) axrpuck_altmode_dpin(DPIN_PAN_ACK, DPIN_PORT);
    gLanes = 0;
    power(false);
}
void report(uint32_t value) {
    const unsigned lanes = dpin_lanes(value);
    gFlip = dpin_flip(value, gFlip);
    printf("axrpuck dpin: the port says dp %#x orientation %u mux %u: %u lanes\n", value & 0xff, (value >> 8) & 0xff, value >> 16, lanes);
    if (!lanes) {
        if (gLanes) detach(true);
        else axrpuck_altmode_dpin(DPIN_PAN_ACK, DPIN_PORT);
        return;
    }
    // A Switch 2 takes four lanes first and two later. As in Android's driver the first choice stands, and the rest is only acknowledged: the two are
    // among the four, and a multiplexer turned under a source that is starting, with a second hot plug, left the console without a picture (v629).
    if (gLanes) return;
    power(true);
    muxWrite(DPIN_MUX_MODE, dpin_mux_mode(lanes, gFlip));
    gLanes = lanes;
    IOSleep(kAttentionMs);
    if (!dpin_lanes(gReport)) return;                  // gone meanwhile; another choice of lanes changes nothing, see above
    if (axrpuck_dpin_camera_on()) return;              // before the source starts, not at the first question
    gLastPin = axrpuck_pin_level(kInterrupt);
    gNextLook = nowNs() / 1000000 + kTrainMs;
    hotPlug(true);
    axrpuck_altmode_dpin(DPIN_ATTENTION, DPIN_PORT);
    printf("axrpuck dpin: hot plug raised\n");
}
[[noreturn]] void worker(void *, wait_result_t) {
    unsigned test = 0, played = 0;                    // dpin-console=1: a computer gets the controller too, for tests without a console
    (void)PE_parse_boot_argn("dpin-test", &test, sizeof test);
    (void)PE_parse_boot_argn("dpin-console", &played, sizeof played);
    uint32_t pad = 0, seen = 0, on = 0, again = 0, source = DPIN_COMPUTER, port = 0;
    uint64_t lanesBack = 0, offAt = 0, sureBy = 0, portSince = 0, nextAsk = 0, offered = 0;
    for (;;) {
        const uint64_t ms = nowNs() / 1000000;
        if (test) {
            const uint64_t s = ms / 1000;
            if ((s >= test && s < test + 60) || (s >= test + 120 && s < test + 180)) __atomic_store_n(&gAskedNs, nowNs(), __ATOMIC_RELAXED);
        }
        const uint64_t asked = __atomic_load_n(&gAskedNs, __ATOMIC_RELAXED);
        const bool somebody = asked && nowNs() - asked < 3000000000ull;
        uint32_t wanted = somebody;
        if (!wanted || gLast.width) again = 0;
        // A Mac misses the hot plug when the input comes back seconds after it went off (v624): a pause between the two, and a source that has the
        // lanes but sends nothing for 10 s is taken off and on again, three times at most.
        if (!gLanes || axrpuck_dpin_latest() || gLast.width) sureBy = 0;
        else if (!sureBy) sureBy = ms + (source || dpin_fed(port) ? kSureConsoleMs : kSureMs);
        if (on && wanted && sureBy && ms >= sureBy && again < 3) {
            printf("axrpuck dpin: lanes without a picture; again, %u\n", ++again);
            sureBy = 0;
            if (!source) wanted = 0;
            else {                                     // still a dock: only the reconnect
                axrpuck_altmode_dpin_offer(true, source, source);
                offered = ms;
                port = 0;
            }
        }
        if (!on && wanted && offAt && ms < offAt + kPauseMs) wanted = 0;
        if (wanted != on) {
            on = wanted;
            const uint32_t was = source;
            source = DPIN_COMPUTER;                    // until the port's status says otherwise
            port = 0;
            __atomic_store_n(&gWanted, on, __ATOMIC_RELEASE);          // from here on the port's reports are ours, or not
            if (!on) offAt = ms;
            lanesBack = on ? 0 : ms + 5000;            // once the port has settled as plain USB
            if (!axrpuck_wireless_windows()) {printf("axrpuck dpin: no pins\n"); break;}
            uint8_t mode = 0, hpd = 0;
            const int a = axrpuck_i2c_read(kMux, DPIN_MUX_MODE, &mode, 1), b = axrpuck_i2c_read(kMux, DPIN_MUX_HPD, &hpd, 1);
            printf("axrpuck dpin: %s; mux mode %#x (%d) hpd %#x (%d), pins %d %d %d %d\n", on ? "on" : "off", mode, a, hpd, b,
                   axrpuck_pin_level(kReset), axrpuck_pin_level(kInterrupt), axrpuck_pin_level(k1v1), axrpuck_pin_level(k3v3));
            if (on) gFlip = (mode >> 5) & 1;           // as the boot firmware left it for USB
            else if (gLanes) detach(false);
            if (qcom_usb_debug_hid_offer) qcom_usb_debug_hid_offer(int(on));     // with the reconnect that follows
            axrpuck_altmode_dpin_offer(on, source, was);
            offered = ms;
        }
        if (on && !gLast.width && ms >= nextAsk) {
            nextAsk = ms + 100;
            axrpuck_altmode_dpin_look();
        }
        if (on) {
            const uint32_t now = axrpuck_altmode_dpin_port();
            if (now != port) {port = now; portSince = ms;}
            const uint32_t next = gLast.width ? source : dpin_source(source, port, (uint32_t)(ms - portSince));
            if (next != source) {
                printf("axrpuck dpin: the port is %s\n", next ? "a console's dock now" : "a computer's display again");
                axrpuck_altmode_dpin_offer(true, next, source);
                offered = ms;
                source = next;
                port = 0;
                sureBy = 0;
            }
        }
        const uint32_t reports = __atomic_load_n(&gReports, __ATOMIC_ACQUIRE);
        if (reports != seen) {
            seen = reports;
            if (on) report(gReport);
        }
        // The cable was pulled: whoever comes next starts anew, as a computer. A Mac on a console's dock never gets its hot plug (v638).
        if (__atomic_exchange_n(&gEmpty, 0u, __ATOMIC_ACQ_REL) && on && ms >= offered + kOursMs) {
            again = 0;
            sureBy = 0;
            if (source) {
                printf("axrpuck dpin: unplugged; a computer's display again\n");
                axrpuck_altmode_dpin_offer(true, DPIN_COMPUTER, source);
                offered = ms;
                source = DPIN_COMPUTER;
                port = 0;
            }
        }
        // A console gets a controller while the app plays one, and only with its picture there: a reconnect of the lanes comes first.
        const bool console = on && gLast.width && (source || dpin_fed(port) || played);
        __atomic_store_n(&gConsole, console, __ATOMIC_RELEASE);
        const uint64_t last = __atomic_load_n(&gPadNs, __ATOMIC_ACQUIRE);
        const uint32_t kind = console && last && nowNs() - last < kPadNs ? __atomic_load_n(&gPadKind, __ATOMIC_ACQUIRE) : 0;
        if (kind != pad && qcom_usb_debug_pad_offer) {
            printf("axrpuck dpin: %s\n", kind == 1 ? "a Joy-Con for the console" : kind == 3 ? "a GameCube controller for the console" : kind ? "a Pro Controller for the console" : "no controller any more");
            qcom_usb_debug_pad_offer(pad = kind);
        }
        if (lanesBack && ms >= lanesBack && !somebody) {
            lanesBack = 0;
            if (qcom_usb_debug_lanes_back) qcom_usb_debug_lanes_back();
        }
        if (gPowered) {
            const uint64_t pin = axrpuck_pin_level(kInterrupt);
            if (pin != gLastPin) {
                printf("axrpuck dpin: interrupt pin %llu at %llu ms\n", gLastPin = pin, ms);
                gNextLook = ms + 200;
            }
            if (gLanes && ms >= gNextLook) {look(); gNextLook = ms + 3000;}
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
    if (dpin_empty(gReport)) __atomic_store_n(&gEmpty, 1u, __ATOMIC_RELEASE);
    // At once, on the DSP's thread; the bridge and the multiplexer follow, well before the hot plug.
    if (dpin_lanes(gReport)) axrpuck_altmode_dpin(DPIN_PAN_ACK, DPIN_PORT);
    __atomic_fetch_add(&gReports, 1u, __ATOMIC_RELEASE);
    return 1;
}

static int dpinView SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    if (!IOTaskHasEntitlement(current_task(), "com.unixnu.puck.dpin")) return EPERM;
    if (!gViewLock) return ENXIO;
    if (req->newptr) {
        if (req->newlen > 19) {        // sound; no other report is as long
            static struct {uint8_t kind, zero; int16_t samples[AXRPUCK_DPIN_SOUND_SAMPLES];} s;       // under the lock
            if (req->newlen > sizeof s || req->newlen % 2) return EINVAL;
            if (!qcom_usb_debug_mic_send || qcom_usb_debug_mic_state() < 1) return ENOTCONN;
            IOLockLock(gViewLock);
            int error = SYSCTL_IN(req, &s, req->newlen);
            if (!error && (s.kind != AXRPUCK_DPIN_SOUND || s.zero)) error = EINVAL;
            if (!error) qcom_usb_debug_mic_send(s.samples, req->newlen / 2 - 1);
            IOLockUnlock(gViewLock);
            return error;
        }
        uint8_t b[19];
        if (!req->newlen || req->newlen > sizeof b) return EINVAL;
        if (const int error = SYSCTL_IN(req, b, req->newlen)) return error;
        if (axrpuck_dpin_report_bytes(b[0]) != req->newlen) return EINVAL;
        if (b[0] == AXRPUCK_DPIN_PAD) {
            if (b[1] < 1 || b[1] > 3) return EINVAL;
            if (!qcom_usb_debug_pad_send || !__atomic_load_n(&gConsole, __ATOMIC_ACQUIRE)) return ENOTCONN;
            __atomic_store_n(&gPadKind, uint32_t(b[1]), __ATOMIC_RELEASE);
            __atomic_store_n(&gPadNs, nowNs(), __ATOMIC_RELEASE);
            if (qcom_usb_debug_pad_state() < 3) return 0;      // on its way; nothing of what is pressed until then
            IOLockLock(gViewLock);
            const int sent = qcom_usb_debug_pad_send(b, req->newlen);
            IOLockUnlock(gViewLock);
            return sent > 0 ? 0 : sent ? ENOTCONN : ENOBUFS;
        }
        if (!qcom_usb_debug_hid_send || !__atomic_load_n(&gWanted, __ATOMIC_ACQUIRE)) return ENOTCONN;
        IOLockLock(gViewLock);
        const int sent = qcom_usb_debug_hid_send(b, req->newlen);
        IOLockUnlock(gViewLock);
        return sent > 0 ? 0 : sent ? ENOTCONN : ENOBUFS;
    }
    if (!req->oldptr) return SYSCTL_OUT(req, nullptr, sizeof(AxrpuckDpInView));
    __atomic_store_n(&gAskedNs, nowNs(), __ATOMIC_RELAXED);
    AxrpuckDpInView v = {};
    v.magic = AXRPUCK_DPIN_MAGIC;
    v.bytes = sizeof v;
    v.latest = axrpuck_dpin_latest();
    const bool fits = gLast.width == AXRPUCK_DPIN_WIDTH && gLast.height == AXRPUCK_DPIN_HEIGHT && !gLast.format;
    v.state = !gLanes ? AXRPUCK_DPIN_OFFERED : v.latest ? AXRPUCK_DPIN_RUNS : gLast.width && !fits ? AXRPUCK_DPIN_UNFIT : AXRPUCK_DPIN_CONNECTED;
    v.width = gLast.width;
    v.height = gLast.height;
    v.fps100 = gLast.fps100;
    v.takes = __atomic_load_n(&gConsole, __ATOMIC_ACQUIRE) && qcom_usb_debug_pad_state
        ? qcom_usb_debug_pad_state() == 3 ? AXRPUCK_DPIN_HAS_PAD : AXRPUCK_DPIN_TAKES_PAD
        : qcom_usb_debug_hid_ready && qcom_usb_debug_hid_ready() ? AXRPUCK_DPIN_TAKES_HID : 0;
    if (const int mic = qcom_usb_debug_mic_state ? qcom_usb_debug_mic_state() : 0; mic > 0) v.mic = uint32_t(mic);
    v.slot_bytes = AXRPUCK_DPIN_SLOT;
    v.slots = AXRPUCK_DPIN_SLOTS;
    v.row_bytes = AXRPUCK_DPIN_WIDTH * 2;
    IOLockLock(gViewLock);
    const int pid = proc_pid(req->p);
    if (!gMap || gMapPid != pid) {                     // the last program's mapping went with it, or goes now
        if (gMap) gMap->release();
        if (gSoundMap) gSoundMap->release();
        gMap = axrpuck_dpin_map(current_task());
        IOBufferMemoryDescriptor *const sound = axrpuck_dpin_sound_ring();
        gSoundMap = sound ? sound->createMappingInTask(current_task(), 0, kIOMapAnywhere | kIOMapReadOnly) : nullptr;
        gMapPid = pid;
    }
    v.address = gMap ? gMap->getVirtualAddress() : 0;
    v.sound = gSoundMap ? gSoundMap->getVirtualAddress() : 0;
    IOLockUnlock(gViewLock);
    return SYSCTL_OUT(req, &v, sizeof v);
}
SYSCTL_PROC(_kern, OID_AUTO, axrpuck_dpin, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED, nullptr, 0, dpinView, "S", "");

extern "C" void axrpuck_dpin_start(void) {
    gViewLock = IOLockAlloc();
    axrpuck_dpin_sound_start();
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}
