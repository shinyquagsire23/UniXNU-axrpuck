// glassesd: keeps the control connection to the XREAL Aura glasses while visionOS runs on the puck, as frames_host does on Android.
//
// The glasses are a USB network interface; their control server speaks gRPC over TLS 1.3 on port 50052 of a link-local address. This
// program asks for the motion samples (which then arrive over USB, for the kernel's AxrpuckGlassesUsb.cpp), turns the panels on only
// while somebody wears the glasses, and has the glasses reproject our pictures once the kernel sends valid pose headers.
// launchd runs it in the place of mtmergeprops, a job that starts with the system, only serves Apple's touch hardware and is started
// again after a failure (visionOS's sandbox lets no other program start one). Its lines on the USB console begin with GLS.
#import <Foundation/Foundation.h>
#import <Network/Network.h>
#import <Security/Security.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <mach/mach.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <netinet/icmp6.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <spawn.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <sys/time.h>
#include "launchenv.h"
#include "camcheck.h"
#include "calibration.h"
#include "headfeed.h"
#include "lens.h"
#include "roomfeed.h"
#include "slamfeed.h"
#include "handfeed.h"
#include "root_ca.h"
#include "wire.h"

namespace {
int gConsole = -1;
__attribute__((format(printf, 1, 2))) void say(const char *format, ...) {
    char line[400] = "GLS ";
    va_list args;
    va_start(args, format);
    vsnprintf(line + 4, sizeof line - 5, format, args);
    va_end(args);
    strcat(line, "\n");
    if (gConsole < 0) gConsole = open("/dev/console", O_WRONLY | O_NOCTTY);
    if (gConsole >= 0) (void)write(gConsole, line, strlen(line));
}

// ---- finding the glasses ----
struct Link {std::string name; unsigned index; std::vector<std::string> own;};
std::vector<Link> glassesLinks() {
    std::vector<Link> links;
    struct ifaddrs *all = nullptr;
    if (getifaddrs(&all)) return links;
    for (struct ifaddrs *i = all; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_LINK) continue;
        const auto *dl = reinterpret_cast<const struct sockaddr_dl *>(i->ifa_addr);
        const auto *mac = reinterpret_cast<const uint8_t *>(LLADDR(dl));
        if (dl->sdl_alen == 6 && mac[0] == 0xfc && mac[1] == 0xd2 && mac[2] == 0xb6) links.push_back({i->ifa_name, dl->sdl_index, {}});
    }
    for (struct ifaddrs *i = all; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET6) continue;
        struct in6_addr a = reinterpret_cast<const struct sockaddr_in6 *>(i->ifa_addr)->sin6_addr;
        if (!IN6_IS_ADDR_LINKLOCAL(&a)) continue;
        a.s6_addr[2] = a.s6_addr[3] = 0;  // the kernel keeps the interface number there
        char text[INET6_ADDRSTRLEN];
        inet_ntop(AF_INET6, &a, text, sizeof text);
        for (Link &l : links) if (l.name == i->ifa_name) l.own.push_back(text);
    }
    freeifaddrs(all);
    return links;
}
// Who else answers a ping to all nodes on this link: only the glasses are there.
std::string peerOn(const Link &link) {
    const int fd = socket(AF_INET6, SOCK_DGRAM, IPPROTO_ICMPV6);
    if (fd < 0) {say("%s: no ping socket (errno %d)", link.name.c_str(), errno); return "";}
    setsockopt(fd, IPPROTO_IPV6, IPV6_BOUND_IF, &link.index, sizeof link.index);
    struct sockaddr_in6 to = {};
    to.sin6_len = sizeof to;
    to.sin6_family = AF_INET6;
    to.sin6_scope_id = link.index;
    inet_pton(AF_INET6, "ff02::1", &to.sin6_addr);
    struct icmp6_hdr echo = {};
    echo.icmp6_type = ICMP6_ECHO_REQUEST;
    std::string found;
    if (sendto(fd, &echo, sizeof echo, 0, reinterpret_cast<struct sockaddr *>(&to), sizeof to) < 0)
        say("%s: ping failed (errno %d)", link.name.c_str(), errno);
    struct pollfd wait = {fd, POLLIN, 0};
    while (found.empty() && poll(&wait, 1, 500) > 0) {
        uint8_t answer[128];
        struct sockaddr_in6 from = {};
        socklen_t size = sizeof from;
        if (recvfrom(fd, answer, sizeof answer, 0, reinterpret_cast<struct sockaddr *>(&from), &size) < 0) break;
        char text[INET6_ADDRSTRLEN];
        inet_ntop(AF_INET6, &from.sin6_addr, text, sizeof text);
        if (IN6_IS_ADDR_LINKLOCAL(&from.sin6_addr) && std::find(link.own.begin(), link.own.end(), text) == link.own.end()) found = text;
    }
    close(fd);
    return found;
}

// ---- the kernel's side (AxrpuckGlassesUsb.cpp) ----
enum : uint32_t {kSynced = 1, kPosing = 2, kTracking = 4, kSleepy = 16};
uint32_t kernelState() {
    uint32_t state = 0;
    size_t size = sizeof state;
    return sysctlbyname("kern.axrpuck_glasses", &state, &size, nullptr, 0) ? 0 : state;
}
void tellKernel(uint32_t what) {sysctlbyname("kern.axrpuck_glasses", nullptr, nullptr, &what, sizeof what);}
void keepPictureOn() {  // holds off the kernel's idle blank; it comes back by itself when this program is gone
    tellKernel(1);
}

void pressButtons(uint32_t held) {  // on the glasses: the kernel takes them for the puck's own
    if (sysctlbyname("kern.axrpuck_buttons", nullptr, nullptr, &held, sizeof held)) say("buttons not passed on (errno %d)", errno);
}

// ---- the session ----
dispatch_queue_t gQueue;
struct Session {
    nw_connection_t connection = nil;
    wire::Receiver rx;
    uint64_t nextId = 1, began = 0, unwornSince = 0;
    int64_t timeAsked = 0;
    bool open = false, over = false, worn = false, wornKnown = false, lsrKnown = false;
    int power = -1, location = -1;
    unsigned logs = 0;
    uint32_t held = 0, passed = 0;
    uint64_t tint = 0, xPress = 0;  // the level they report; counts presses, so that a hold's timer knows its own
    uint64_t brightnessLooked = 0, brightnessWritten = 0;
    double brightnessServed = 0;
    uint32_t brightness = 0;  // per cent asked for
    uint64_t sampled = 0, samplesAsked = 0;  // when a fresh motion sample was last seen, and last asked for
    unsigned askedAgain = 0;
    uint64_t renewAt = 0, renewed = 0, looked = 0;  // the subscriptions; renewed: asked and not answered yet
    double lookedAt[4] = {};
    uint64_t calibrationAsked = 0;   // which request; answered: 0 again
    bool calibrationKnown = false;
    bool brightnessRefused = false, tintKnown = false, heldLong = false, screenshot = false, asleep = false;
} *gSession;

// A new process starts clean, but not by way of launchd: it lets a program that ended soon after its start wait longer each time, and after a
// quick replug the head stood still for 45 s. So this one becomes the new one; cleanUp() there ends what this one leaves behind. (exit() is no
// way out either, it once took a minute with the trackers' threads still running.)
const char *const kProgram = "/usr/libexec/mtmergeprops";
char **gArguments;
void startAnew() {
    for (int fd = 3, last = getdtablesize(); fd < last; ++fd) {
        const int flags = fcntl(fd, F_GETFD);
        if (flags >= 0 && !(flags & FD_CLOEXEC)) fcntl(fd, F_SETFD, flags | FD_CLOEXEC);
    }
    execv(kProgram, gArguments);
    _exit(1);
}
extern "C" int proc_listchildpids(pid_t parent, void *buffer, int size);
void cleanUp() {  // the hand tracker and the installer of the process before, in single file: nothing else runs yet
    for (int round = 0; round < 25; ++round) {
        pid_t left[32] = {};
        const int count = proc_listchildpids(getpid(), left, sizeof left);
        if (count <= 0) return;
        for (int i = 0; i < count && i < 32; ++i) {
            if (left[i] <= 1) continue;
            if (round == 0) kill(left[i], SIGTERM);
            if (round == 20) kill(left[i], SIGKILL);
            waitpid(left[i], nullptr, WNOHANG);
        }
        usleep(50000);
    }
    say("a program of the process before did not end");
}

uint64_t now() {return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);}
int64_t wall() {struct timeval t; gettimeofday(&t, nullptr); return int64_t(t.tv_sec) * 1000000000 + int64_t(t.tv_usec) * 1000;}

void finish(const char *why) {
    if (gSession->over) return;
    gSession->over = true;
    say("connection over after %llu s%s: %s", (now() - gSession->began) / 1000000000, gSession->asleep ? ", asleep" : "", why);
    pressButtons(0);
    if (gSession->connection) nw_connection_cancel(gSession->connection);
    const bool brief = now() - gSession->began < 2000000000;     // not in a tight circle, should the glasses refuse at once
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (brief ? 1000 : 200) * NSEC_PER_MSEC), gQueue, ^{startAnew();});
}
void send(const wire::Bytes &data) {
    if (data.empty() || gSession->over) return;
    dispatch_data_t content = dispatch_data_create(data.data(), data.size(), gQueue, DISPATCH_DATA_DESTRUCTOR_DEFAULT);
    nw_connection_send(gSession->connection, content, NW_CONNECTION_DEFAULT_MESSAGE_CONTEXT, false, ^(nw_error_t error) {
        if (error) finish("send failed");
    });
}
void ask(uint32_t field, const wire::Bytes &body) {
    wire::Bytes fields;
    wire::message(fields, field, body);
    send(wire::request(gSession->nextId++, fields));
}
void setPower(int mode) {  // 0 on, 1 off
    if (gSession->power == mode) return;
    wire::Bytes body;
    if (mode) wire::number(body, 1, uint64_t(mode));
    ask(27, body);
    gSession->power = mode;
    say("panels %s", mode ? "off" : "on");
}
void setLocation(int location) {  // where pictures are reprojected: 1 not in the glasses, 2 in the glasses, from the pose header
    if (gSession->location == location) return;
    wire::Bytes transport, body;
    wire::number(transport, 1, uint64_t(location));
    if (location == 2) {
        wire::number(transport, 2, 1);  // the pose is in the pixels
        wire::number(transport, 3, 1);  // the full format
    }
    wire::message(body, 1, transport);
    ask(38, body);
    gSession->location = location;
    say("reprojection %s", location == 2 ? "in the glasses" : "off");
}

void stateChanged(const uint8_t *data, size_t size) {
    if (gSession->renewed) {gSession->renewed = 0; say("subscriptions renewed");}
    for (wire::Reader r(data, size); r.next();) {
        if (r.field != 2 || r.type != 2) continue;
        for (wire::Reader v(r.data, r.size); v.next();) {
            if (v.type != 2) continue;
            const uint64_t first = wire::numberIn(v.data, v.size, 1);
            if (v.field == 7) {
                if (gSession->wornKnown && gSession->worn == (first != 0)) continue;  // said again after renewing
                gSession->worn = first != 0;
                gSession->wornKnown = true;
                gSession->unwornSince = now();
                say("%s", first ? "worn" : "not worn");
#ifdef WITH_SLAM
                slamFeedWorn(first != 0);
#endif
            } else if (v.field == 4) say("brightness %llu", first);
            else if (v.field == 10) {
                gSession->tint = first;
                gSession->tintKnown = true;
                say("tint %llu", first);
            }
            else if (v.field == 14) {
                uint64_t where = 0;
                for (wire::Reader t(v.data, v.size); t.next();) if (t.field == 1 && t.type == 2) where = wire::numberIn(t.data, t.size, 1);
                gSession->lsrKnown = true;
                say("the glasses report reprojection %s", where == 2 ? "on" : where == 1 ? "off" : "unknown");
            }
        }
    }
}
void logLines(const uint8_t *data, size_t size) {  // their own warnings
    for (wire::Reader r(data, size); r.next();) {
        if (r.field != 1 || r.type != 2 || ++gSession->logs > 200) continue;
        std::string tag, text;
        for (wire::Reader e(r.data, r.size); e.next();) {
            if (e.type == 2 && e.field == 1) tag.assign(reinterpret_cast<const char *>(e.data), e.size);
            if (e.type == 2 && e.field == 4) text.assign(reinterpret_cast<const char *>(e.data), e.size);
        }
        for (char &c : text) if (c == '\n' || c == '\r') c = ' ';
        if (!text.empty()) say("log %s: %.250s", tag.c_str(), text.c_str());
        if (text.find("OnReadDone") != text.npos) gSession->renewAt = now() + 1000000000;
    }
}
// The X button: a press is the next lens tint, as under Android XR; held for four seconds, a double press of the Vision
// Pro's top button, which the glasses do not have; with home, a screenshot (wire::passedOn) and neither of these.
void topButton(int step) {  // down, up, down, up
    if (gSession->over) return;
    const uint32_t others = gSession->held & (wire::kHome | wire::kVolumeUp | wire::kVolumeDown);
    pressButtons(others | (step & 1 ? 0 : uint32_t(wire::kTop)));
    if (step < 3) dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 120 * NSEC_PER_MSEC), gQueue, ^{topButton(step + 1);});
}
void xButton(bool down) {
    Session &s = *gSession;
    if (down) {
        const uint64_t press = ++s.xPress;
        s.heldLong = s.screenshot = false;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 4 * NSEC_PER_SEC), gQueue, ^{
            if (gSession->over || gSession->xPress != press || gSession->screenshot || !(gSession->held & wire::kX)) return;
            gSession->heldLong = true;
            say("X held: double press of the top button");
            topButton(0);
        });
    } else if (!s.heldLong && !s.screenshot && s.tintKnown) {
        const uint32_t tint = wire::nextTint(s.tint);
        wire::Bytes body;
        if (tint) wire::number(body, 1, tint);
        ask(28, body);
        say("tint: %u asked for", tint);
    }
}
void inputEvents(const uint8_t *data, size_t size) {
    const uint32_t before = gSession->held;
    wire::keyEvents(data, size, gSession->held, [](uint64_t key, bool down, uint32_t button) {
        say("key %llu %s: %s", key, down ? "down" : "up", button == wire::kHome ? "home" : button == wire::kVolumeUp ? "volume up" :
            button == wire::kVolumeDown ? "volume down" : button == wire::kX ? "X" : "unknown");
    });
    if ((gSession->held ^ before) & wire::kX) xButton(gSession->held & wire::kX);
    const uint32_t passed = wire::passedOn(gSession->held, gSession->heldLong);
    if (passed & wire::kTop) {
        if (!gSession->screenshot) say("home and X: screenshot");
        gSession->screenshot = true;
    }
    if (passed != gSession->passed) pressButtons(gSession->passed = passed);
}
// The factory's calibration of these glasses: which blob it is, then the blob. Asked for when their clock is set, not to disturb that.
void calibrationOver(const char *why) {
    if (gSession->calibrationKnown) return;
    gSession->calibrationKnown = true;
    say("calibration: the built-in one, %s", why);
    calibrationIs(nullptr);
}
void askCalibration() {
    if (gSession->calibrationAsked || gSession->calibrationKnown) return;
    gSession->calibrationAsked = gSession->nextId;
    ask(22, wire::Bytes());
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 10 * NSEC_PER_SEC), gQueue, ^{calibrationOver("no answer in 10 s");});
}
void calibrationNamed(const uint8_t *data, size_t size) {
    for (wire::Reader r(data, size); r.next();) {
        if (r.field != 1 || r.type != 2) continue;
        for (wire::Reader info(r.data, r.size); info.next();) {
            if (info.field != 7 || info.type != 2) continue;
            wire::Bytes id, body;
            id.assign(info.data, info.data + info.size);
            wire::message(body, 2, id);
            gSession->calibrationAsked = gSession->nextId;
            ask(16, body);          // whole; in pieces (32) they refuse it
            return;
        }
    }
    calibrationOver("the glasses name none");
}
void calibrationHere(const uint8_t *data, size_t size) {
    if (gSession->calibrationKnown) return;
    for (wire::Reader r(data, size); r.next();) {
        if (r.field != 2 || r.type != 2) continue;
        AxrpuckCalibration c;
        std::string why;
        if (!calibrationFrom(reinterpret_cast<const char *>(r.data), r.size, c, why)) {calibrationOver(why.c_str()); return;}
        gSession->calibrationKnown = true;
        const int refused = sysctlbyname("kern.axrpuck_calibration", nullptr, nullptr, &c, sizeof c) ? errno : 0;
        static const AxrpuckCalibration builtIn = AXRPUCK_CALIBRATION_DEFAULT;
        double most = 0;        // how far these cameras are from the built-in pair's, 60 degrees off the middle
        for (int i = 0; i < 2; ++i) most = fmax(most, fabs(lens_radius(c.tracking[i].k, M_PI / 3) * c.tracking[i].fx - lens_radius(builtIn.tracking[i].k, M_PI / 3) * builtIn.tracking[i].fx));
        say("calibration: the glasses' own, %zu bytes, %.1f s after the start of the session%s; %.2f pixels from the built-in one", r.size,
            (now() - gSession->began) * 1e-9, refused ? ", the kernel refused it" : "", most);
        calibrationIs(&c);
        return;
    }
    calibrationOver("an empty answer");
}
void timeAnswer(const uint8_t *data, size_t size) {
    const int64_t received = wall();
    for (wire::Reader r(data, size); r.next();) {
        if (r.field != 2 || r.type != 2 || !gSession->timeAsked) continue;
        wire::Bytes delay, body;
        wire::number(delay, 1, uint64_t(gSession->timeAsked));
        wire::number(delay, 2, wire::numberIn(r.data, r.size, 1));
        wire::number(delay, 3, wire::numberIn(r.data, r.size, 2));
        wire::number(delay, 4, uint64_t(received));
        wire::message(body, 3, delay);
        ask(10, body);
        gSession->timeAsked = 0;
        askCalibration();
    }
}
void response(const uint8_t *data, size_t size) {
    uint64_t id = 0, status = 0;
    for (wire::Reader r(data, size); r.next();) {
        if (r.type == 0 && r.field == 1) id = r.value;
        else if (r.type == 0 && r.field == 2) status = r.value;
        else if (r.type == 2 && r.field == 8) stateChanged(r.data, r.size);
        else if (r.type == 2 && r.field == 12) timeAnswer(r.data, r.size);
        else if (r.type == 2 && r.field == 14) logLines(r.data, r.size);
        else if (r.type == 2 && r.field == 21) inputEvents(r.data, r.size);
        else if (r.type == 2 && r.field == 24) calibrationNamed(r.data, r.size);
        else if (r.type == 2 && r.field == 18) calibrationHere(r.data, r.size);
    }
    if (status > 1 && id && id == gSession->calibrationAsked) calibrationOver("the glasses refused it");
    if (status > 1) say("request %llu refused: status %llu", id, status);  // 1: done
}

// The glasses clean up after a lost connection only once the next one is there, and may drop the next one's subscriptions with it: they were
// put on and nobody was told, so the panels and the sound stayed off. So these are asked for again when that must be over.
void subscribe() {
    const wire::Bytes none;
    ask(6, none);  // state changes, and the state now
    ask(19, none);  // the buttons
}
void renew() {
    gSession->renewAt = 0;
    gSession->renewed = now();
    subscribe();
}
bool headTurned() {  // by more than 6 degrees within a second
    Session &s = *gSession;
    struct {double q[4]; uint64_t ns; double p[9];} head;
    size_t size = sizeof head;
    if (now() - s.looked < 1000000000 || sysctlbyname("kern.axrpuck_head", &head, &size, nullptr, 0) || size != sizeof head) return false;
    double same = 0;
    for (int i = 0; i < 4; ++i) same += head.q[i] * s.lookedAt[i];
    const bool first = !s.looked;
    s.looked = now();
    memcpy(s.lookedAt, head.q, sizeof head.q);
    return !first && fabs(same) < 0.9986;
}
void askSamples() {
    wire::Bytes sensors;
    for (uint64_t id : {1, 2}) {  // accelerometer and gyroscope, every 1000 us
        wire::Bytes rate, sensor;
        wire::number(rate, 1, 1000);
        wire::number(sensor, 1, id);
        wire::message(sensor, 2, rate);
        wire::message(sensors, 1, sensor);
    }
    ask(15, sensors);
    gSession->samplesAsked = now();
}
void start() {
    send(wire::opening());
    gSession->open = true;
    const wire::Bytes none;
    ask(2, none);  // protocol version: which are there, then version 1
    wire::Bytes version;
    wire::number(version, 1, 1);
    wire::number(version, 2, 1);
    ask(2, version);
    subscribe();
    gSession->renewAt = now() + 3000000000;
    wire::Bytes level;
    wire::number(level, 1, 4);  // warnings and worse
    ask(12, level);
    wire::Bytes clock, setClock;
    wire::number(clock, 1, uint64_t(wall() / 1000000));
    wire::text(clock, 2, "Etc/UTC");
    wire::message(setClock, 1, clock);
    ask(4, setClock);
    wire::Bytes sync;
    wire::message(sync, 1, none);
    gSession->timeAsked = wall();
    ask(10, sync);
    ask(36, none);  // normal power
    askSamples();
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC), gQueue, ^{askCalibration();});    // even if the time is never answered
    say("session open: motion samples asked for");
}
// Settings > Appearance > Brightness. CoreBrightness, in backboardd, writes the choice to its preferences; it has no panel of its own
// here. Applied at the start of a session and whenever it changes.
// The file follows the choice by many seconds, so the preferences' own service is asked, off gQueue because it may take its time.
// Until its answer has changed once it is not known to be live, and the file counts as well.
double brightnessFactor(id displays) {  // DisplayPreferences; 0: not there
    if (![displays isKindOfClass:NSDictionary.class]) return 0;
    for (NSString *display in displays) {
        NSDictionary *one = displays[display];
        NSDictionary *curve = [one isKindOfClass:NSDictionary.class] ? one[@"AutoBrightnessCurve"] : nil;
        NSNumber *factor = [curve isKindOfClass:NSDictionary.class] ? curve[@"UserScaleFactor"] : nil;
        if ([factor isKindOfClass:NSNumber.class]) return factor.doubleValue;
    }
    return 0;
}
double gServed = 0;        // the service's last answer; gQueue only, like the rest
bool gServedLive = false, gServedAsked = false;
void askPreferences() {
    static dispatch_queue_t queue = dispatch_queue_create("com.unixnu.puck.glassesd.preferences", DISPATCH_QUEUE_SERIAL);
    if (gServedAsked) return;
    gServedAsked = true;
    dispatch_async(queue, ^{
        const CFStringRef domain = CFSTR("com.apple.CoreBrightness"), user = CFSTR("mobile");
        CFPreferencesSynchronize(domain, user, kCFPreferencesAnyHost);
        id displays = CFBridgingRelease(CFPreferencesCopyValue(CFSTR("DisplayPreferences"), domain, user, kCFPreferencesAnyHost));
        const double factor = brightnessFactor(displays);
        dispatch_async(gQueue, ^{
            gServedAsked = false;
            if (factor <= 0 || factor == gServed) return;
            if (gServed > 0) gServedLive = true;
            else say("brightness setting: the preferences' service answers, %.1f", factor);
            gServed = factor;
        });
    });
}
double brightnessInFile() {  // 0: nothing new
    Session &s = *gSession;
    static NSString *const paths[] = {@"/var/mobile/Library/Preferences/com.apple.CoreBrightness.plist",
                                      @"/var/root/Library/Preferences/com.apple.CoreBrightness.plist"};
    for (NSString *path : paths) {
        struct stat st;
        if (stat(path.fileSystemRepresentation, &st)) {
            if (errno != ENOENT && !s.brightnessRefused) {s.brightnessRefused = true; say("brightness setting: no access (errno %d)", errno);}
            continue;
        }
        const uint64_t written = uint64_t(st.st_mtimespec.tv_sec) * 1000000000 + uint64_t(st.st_mtimespec.tv_nsec) + st.st_ino;
        if (written == s.brightnessWritten) return 0;
        s.brightnessWritten = written;
        const double factor = brightnessFactor([NSDictionary dictionaryWithContentsOfFile:path][@"DisplayPreferences"]);
        if (factor <= 0) say("brightness setting: nothing readable in %s", path.UTF8String);
        return factor;
    }
    return 0;
}
void followBrightness() {
    Session &s = *gSession;
    if (now() - s.brightnessLooked < 300000000ull) return;
    s.brightnessLooked = now();
    askPreferences();
    const bool served = gServed > 0 && gServed != s.brightnessServed;
    if (served) s.brightnessServed = gServed;
    const double factor = served ? gServed : gServedLive ? 0 : brightnessInFile();
    if (factor <= 0) return;
    const uint32_t percent = wire::brightnessOf(factor);
    if (percent == s.brightness) return;
    s.brightness = percent;
    wire::Bytes body;
    wire::number(body, 1, percent);
    ask(8, body);
    say("brightness setting %.1f from %s: %u %% asked for", factor, served ? "the service" : "the file", percent);
}
// Nobody has used anything for a quarter of an hour (dp-sleep): the glasses sleep. They leave USB and DisplayPort altogether then, and with them
// this connection, and come back when somebody puts them on, or when the kernel connects their port anew for the next use of the puck.
void followRest(bool sleepy) {
    Session &s = *gSession;
    if (!sleepy || s.asleep || !s.wornKnown || s.worn) return;
    s.asleep = true;
    wire::Bytes status;
    wire::number(status, 1, 1);
    ask(36, status);
    tellKernel(2);
    say("nobody has used the glasses for long: sleep asked for");
}
void tick() {
    Session &s = *gSession;
    if (s.over) return;
    if (!s.open) {
        if (now() - s.began > 10000000000ull) finish("no answer in 10 s");
        return;
    }
    if (s.wornKnown) {
        // Off two seconds after they were taken off: the sensor can lose somebody for a moment.
        if (s.worn) {setPower(0); keepPictureOn();}
        else if (now() - s.unwornSince > 2000000000ull) setPower(1);
    }
    if (s.renewAt && now() > s.renewAt) renew();
    // Somebody moves the glasses and they still say nobody wears them: is that so, or were we forgotten?
    else if (!s.worn && headTurned() && !s.renewed) renew();
    if (s.renewed && now() - s.renewed > 4000000000ull) {finish("the glasses do not answer about their state"); return;}
    followBrightness();
    const uint32_t all = kSynced | kPosing | kTracking, state = kernelState();
    if (s.lsrKnown) setLocation((state & all) == all ? 2 : 1);
    // The glasses clean up after a lost connection only once the next one is there, and stop the sensors with it: without samples the picture
    // is fixed to the head and goes dark. So they are asked again until some arrive.
    followRest(state & kSleepy);
    if (s.asleep) return;
    if (state & kTracking) s.sampled = now();
    else if (now() - s.sampled > 2000000000ull && now() - s.samplesAsked > (s.askedAgain < 20 ? 3000000000ull : 30000000000ull)) {
        askSamples();
        if (++s.askedAgain <= 20) say("no motion samples: asked again");
    }
}
void receive() {
    nw_connection_receive(gSession->connection, 1, 65536, ^(dispatch_data_t content, nw_content_context_t, bool complete, nw_error_t error) {
        if (gSession->over) return;
        __block wire::Bytes reply;
        __block bool alive = true;
        if (content) dispatch_data_apply(content, ^bool(dispatch_data_t, size_t, const void *bytes, size_t size) {
            alive = gSession->rx.feed(static_cast<const uint8_t *>(bytes), size, reply);
            return alive;
        });
        send(reply);
        if (!alive) finish(gSession->rx.why.c_str());
        else if (error || complete) finish(error ? "receive failed" : "closed by the glasses");
        else receive();
    });
}

bool trusted(sec_trust_t offered) {
    SecTrustRef trust = sec_trust_copy_ref(offered);
    NSData *der = [NSData dataWithBytes:kGlassesRoot length:sizeof kGlassesRoot];
    SecCertificateRef root = SecCertificateCreateWithData(nullptr, (__bridge CFDataRef)der);
    SecPolicyRef policy = SecPolicyCreateBasicX509();  // a chain to that root; their names and life span do not fit the web's rules
    CFErrorRef error = nullptr;
    const bool good = trust && root && !SecTrustSetPolicies(trust, policy) &&
        !SecTrustSetAnchorCertificates(trust, (__bridge CFArrayRef) @[(__bridge id)root]) &&
        !SecTrustSetAnchorCertificatesOnly(trust, true) && SecTrustEvaluateWithError(trust, &error);
    if (!good) say("certificate refused: %s", error ? [(__bridge NSError *)error localizedDescription].UTF8String : "no trust object");
    if (error) CFRelease(error);
    if (policy) CFRelease(policy);
    if (root) CFRelease(root);
    if (trust) CFRelease(trust);
    return good;
}
void connectTo(const std::string &address, const std::string &interface) {
    nw_parameters_t parameters = nw_parameters_create_secure_tcp(^(nw_protocol_options_t tls) {
        sec_protocol_options_t options = nw_tls_copy_sec_protocol_options(tls);
        sec_protocol_options_set_min_tls_protocol_version(options, tls_protocol_version_TLSv13);
        sec_protocol_options_set_tls_server_name(options, "localhost");
        sec_protocol_options_add_tls_application_protocol(options, "h2");
        sec_protocol_options_set_verify_block(options, ^(sec_protocol_metadata_t, sec_trust_t trust, sec_protocol_verify_complete_t done) {
            done(trusted(trust));
        }, gQueue);
    }, NW_PARAMETERS_DEFAULT_CONFIGURATION);
    nw_parameters_set_prefer_no_proxy(parameters, true);
    nw_endpoint_t endpoint = nw_endpoint_create_host((address + "%" + interface).c_str(), "50052");
    gSession = new Session;
    gSession->began = now();
    gSession->rx.response = response;
    gSession->connection = nw_connection_create(endpoint, parameters);
    nw_connection_set_queue(gSession->connection, gQueue);
    nw_connection_set_state_changed_handler(gSession->connection, ^(nw_connection_state_t state, nw_error_t error) {
        const int code = error ? nw_error_get_error_code(error) : 0, domain = error ? int(nw_error_get_error_domain(error)) : 0;
        if (state == nw_connection_state_waiting) say("waiting (error %d/%d)", domain, code);
        else if (state == nw_connection_state_failed) {say("failed (error %d/%d)", domain, code); finish("connection failed");}
        else if (state == nw_connection_state_ready) {start(); receive();}
    });
    nw_connection_start(gSession->connection);
}
}  // namespace

// One of visionOS's own preferences, for the user its interface runs as.
void prefer(CFStringRef domain, CFStringRef key, double number) {
    const CFStringRef user = CFSTR("mobile");
    NSNumber *const is = number == int(number) ? @(int(number)) : @(number);
    CFPreferencesSetValue(key, (__bridge CFNumberRef)is, domain, user, kCFPreferencesAnyHost);
    const bool kept = CFPreferencesSynchronize(domain, user, kCFPreferencesAnyHost);
    id value = CFBridgingRelease(CFPreferencesCopyValue(key, domain, user, kCFPreferencesAnyHost));
    say("preference %s: %s, %s", ((__bridge NSString *)key).UTF8String, kept ? "set" : "refused", [value description].UTF8String ?: "none");
}
#ifndef LATE_SHADERS                     // LATE=1 sh build.sh: a comparison, never for the default image
#define LATE_SHADERS 0
#endif
void setPreferences() {
    // The volume buttons turn visionOS's Crown (AxrpuckButtonSteps.h). Its dial display ignores the first 70 steps of a turn, or its first
    // second, in case the Crown was only brushed; a press is meant, and has 27. RealityNotifications reads this at every turn.
    prefer(CFSTR("com.apple.RealityNotifications"), CFSTR("DialInitialRotationThreshold"), 1);
    prefer(kCFPreferencesAnyApplication, CFSTR("DialInitialRotationThreshold"), 1);
    // As an environment closes, visionOS fades out the tint it gave the cameras' picture of the room. Without cameras backboardd uses the
    // simulator's way, which paints the tint as the background: the wearer saw a solid blue. These glasses show the room itself, behind
    // black, so the tint is multiplied by nothing. backboardd reads this once, as it starts.
    prefer(CFSTR("com.apple.RealitySimulation"), CFSTR("SimulatorTintMultiplier"), 0);
    // Windows with wide colours (Safari's) are flattened into 'b3a8' surfaces, 10 bits in two planes, a format the Adreno driver does not have:
    // the window stayed black. Without this QuartzCore keeps to 8-bit BGRA. Every process reads it once, as it starts.
    prefer(kCFPreferencesAnyApplication, CFSTR("CAEnableDeepFramebuffer"), 0);
    // WebKit draws pages with the GPU in a process of its own, which gets the old Metal driver (metal2vulkan) in a tight sandbox: every page
    // was black. This makes it draw them with the CPU. An app reads it when it makes its first web view.
    prefer(kCFPreferencesAnyApplication, CFSTR("WebKitDebugAcceleratedDrawingEnabled"), 0);
    // Depth mitigation fades what is drawn behind a real wall or table. It needs visionOS's own mesh of the room, which does not exist here;
    // twice a second it looked anyway, and every picture in a window was gone for that one frame. RealityKit reads this as backboardd starts.
    prefer(kCFPreferencesAnyApplication, CFSTR("com.apple.re.DepthMitigation.UseUserDefaultTweaking"), 1);
    prefer(kCFPreferencesAnyApplication, CFSTR("com.apple.re.DepthMitigation.Enabled"), 0);
    // Apple's shaders come ready made in an archive, ours are built when first needed, and until then RealityKit leaves out what they would draw:
    // the first finger near a keyboard made all of it vanish. So it waits for them, about 70 ms each, once.
    prefer(kCFPreferencesAnyApplication, CFSTR("com.apple.re.compilePipelinesSynchronously"), LATE_SHADERS ? 0 : 1);
    // The line above the keyboard shows dots for a password, though only the wearer sees it, and typing in the air without seeing the letters goes
    // wrong. RealityKeyboard reads this for every text field; an app's own field keeps its dots.
    prefer(CFSTR("com.apple.RealityKeyboard"), CFSTR("ShouldRedactSecureCharacters"), 0);
    prefer(kCFPreferencesAnyApplication, CFSTR("ShouldRedactSecureCharacters"), 0);
    // The hand menu's button for Control Center takes a pinch of up to 0.1 s for a tap; a longer one holds it, for the volume. Apple's trackers see
    // a pinch end sooner than ours: nearly every one was too long, and only dropped pictures made some short enough. Home has 0.4 s.
    prefer(CFSTR("com.apple.RealityHUD"), CFSTR("HandUIStatusButtonTapGestureDuration"), 0.5);
    // And a pinch whose fingers go more than 80 points, 6 cm or less, is one for the volume at once: they do when they open. Only the time counts.
    prefer(CFSTR("com.apple.RealityHUD"), CFSTR("HandUITapGestureTranslationLimit"), 99999.5);
}
// Does the keychain keep an item over a restart? wifid keeps the networks' passwords there, some of them in the system keychain. A made-up
// item is looked for, then stored if it is missing.
void keychainCheck() {
    CFStringRef *system = (CFStringRef *)dlsym(RTLD_DEFAULT, "kSecUseSystemKeychain");
    for (int kind = 0; kind < (system ? 2 : 1); ++kind) {
        NSMutableDictionary *item = [@{(id)kSecClass: (id)kSecClassGenericPassword, (id)kSecAttrService: @"org.unixnu.keychain-check",
                                       (id)kSecAttrAccount: @"check", (id)kSecAttrAccessGroup: @"org.unixnu.glasses"} mutableCopy];
        if (kind) item[(__bridge id)*system] = @YES;
        NSMutableDictionary *query = [item mutableCopy];
        query[(id)kSecReturnData] = @YES;
        CFTypeRef found = nullptr;
        const OSStatus read = SecItemCopyMatching((__bridge CFDictionaryRef)query, &found);
        const bool same = !read && [CFBridgingRelease(found) isEqual:[@"kept" dataUsingEncoding:NSUTF8StringEncoding]];
        OSStatus stored = 0;
        if (read) {
            item[(id)kSecValueData] = [@"kept" dataUsingEncoding:NSUTF8StringEncoding];
            item[(id)kSecAttrAccessible] = (id)kSecAttrAccessibleAfterFirstUnlock;
            stored = SecItemAdd((__bridge CFDictionaryRef)item, nullptr);
        }
        say("keychain check, %s: read %d%s, stored %d", kind ? "system" : "own", (int)read, same ? " (kept)" : "", (int)stored);
    }
}
// MobileGestalt keeps its answers in a file until the system's version changes. Ours is from before the device tree had a Bluetooth node:
// "bluetooth" stayed no, and Settings' switch grey. The file goes when it contradicts the device tree; visionOS then makes a new one.
void freshGestalt() {
    void *gestalt = dlopen("/usr/lib/libMobileGestalt.dylib", RTLD_LAZY), *io = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_LAZY);
    const auto answer = gestalt ? (bool (*)(CFStringRef))dlsym(gestalt, "MGGetBoolAnswer") : nullptr;
    const auto entry = io ? (mach_port_t (*)(mach_port_t, const char *))dlsym(io, "IORegistryEntryFromPath") : nullptr;
    if (!answer || !entry) {say("gestalt: no %s", answer ? "IOKit" : "MobileGestalt"); return;}
    const mach_port_t node = entry(MACH_PORT_NULL, "IODeviceTree:/arm-io/bluetooth");
    const bool known = answer(CFSTR("bluetooth"));
    if (node) mach_port_deallocate(mach_task_self(), node);
    // The same for the Wi-Fi address (/chosen mac-address-wifi0): without it wifid aborts at a join.
    const auto copy = (CFTypeRef (*)(CFStringRef, CFDictionaryRef))dlsym(gestalt, "MGCopyAnswer");
    const auto property = (CFTypeRef (*)(mach_port_t, CFStringRef, CFAllocatorRef, uint32_t))dlsym(io, "IORegistryEntryCreateCFProperty");
    const mach_port_t chosen = entry(MACH_PORT_NULL, "IODeviceTree:/chosen");
    const CFTypeRef told = chosen && property ? property(chosen, CFSTR("mac-address-wifi0"), kCFAllocatorDefault, 0) : nullptr;
    const CFTypeRef wifi = copy ? copy(CFSTR("WifiAddressData"), nullptr) : nullptr;
    const bool stale = told && !wifi;
    say("gestalt: Wi-Fi address in the device tree %s, answer %s", told ? "yes" : "no", wifi ? "yes" : "no");
    if (told) CFRelease(told);
    if (wifi) CFRelease(wifi);
    if (chosen) mach_port_deallocate(mach_task_self(), chosen);
    const char *file = "/private/var/containers/Shared/SystemGroup/systemgroup.com.apple.mobilegestaltcache/Library/Caches/com.apple.MobileGestalt.plist";
    if ((node && !known) || stale) {
        const int result = unlink(file) ? errno : 0;
        say("gestalt: lacks a radio, old answers %s", result ? strerror(result) : "deleted");
    } else say("gestalt: Bluetooth node %s, answer %s", node ? "yes" : "no", known ? "yes" : "no");
}
// ARKit takes this machine for a virtual one and tells apps that it can do nothing, unless this variable is there. With our own arkitd the
// apps are to ask that instead.
static void offerARKit() {
    const int system = launch_setenv(1, 0, "AR_TEST_ENVIRONMENT", "1"), user = launch_setenv(2, 501, "AR_TEST_ENVIRONMENT", "1");
    say("arkit for apps: system's domain %d, user's domain %d (0 = on)", system, user);
}
// The kernel lets launchd start arkitd only where the image brings our own (userspace/arkit), and that choice stays on the disk. Taken back
// once launchd has read it, for an image that knows nothing of it: Apple's arkitd would stop the whole system there.
static void closeArkit() {
    static NSString *const path = @"/private/var/db/com.apple.xpc.launchd/disabled.plist", *const label = @"com.apple.arkitd";
    NSMutableDictionary *const jobs = [NSMutableDictionary dictionaryWithContentsOfFile:path];
    if (!jobs || [jobs[label] boolValue]) return;
    jobs[label] = @YES;
    NSData *const text = [NSPropertyListSerialization dataWithPropertyList:jobs format:NSPropertyListXMLFormat_v1_0 options:0 error:nil];
    offerARKit();
    say("arkitd: on in this image, %s for the next", [text writeToFile:path options:NSDataWritingAtomic error:nil] ? "off" : "could not be turned off");
}
// apps=1: userspace/apps, which installs what the Mac sends over the cable, runs as a program of its own beside this one. It ends by
// itself when the kernel does not offer that.
static void runInstaller() {
    static const char path[] = "/usr/libexec/puck_apps";
    char arguments[1024] = {};
    size_t length = sizeof arguments - 1;
    if (sysctlbyname("kern.bootargs", arguments, &length, nullptr, 0) || !strstr(arguments, "apps=1")) return;
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{
        for (int starts = 0; starts < 20; ++starts) {
            char *const argv[] = {const_cast<char *>(path), nullptr};
            pid_t child = 0;
            int status = 0;
            const int error = posix_spawn(&child, path, nullptr, nullptr, argv, nullptr);
            say("app installer: %s", error ? strerror(error) : "started");
            if (error) return;
            while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
            say("app installer: ended, status %#x", status);
            if (!status) return;
            sleep(10);
        }
    });
}

// visionOS's malloc gives every freed block of 8 KiB or more straight back to the kernel. The head tracker needs a few hundred of those for each
// picture, 30 times a second: 30000 calls a second, each of which makes all processors drop the addresses (8.4 us a block against 0.13 without).
// malloc only looks at its settings when a program starts, so this starts once more with it (handfeed.c gives it to the hand tracker).
static void keepFreedMemory(char **arguments) {
    if (getenv("MallocAggressiveMadvise")) return;
    setenv("MallocAggressiveMadvise", "0", 1);
    execv(kProgram, arguments);
    say("malloc: could not start again with its setting: %s", strerror(errno));
}
int main(int, char **argv) {
    gArguments = argv;
    keepFreedMemory(argv);
    cleanUp();
    @autoreleasepool {
        gQueue = dispatch_queue_create("glasses", DISPATCH_QUEUE_SERIAL);
        say("started, pid %d uid %d, kernel state %#x", getpid(), getuid(), kernelState());
        pressButtons(0);  // whatever the last run left held
        closeArkit();
        runInstaller();
        dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{freshGestalt(); setPreferences(); keychainCheck();});
        headFeedStart([](const char *line) {say("%s", line);});
        camCheckStart([](const char *line) {say("%s", line);});
        roomFeedStart([](const char *line) {say("%s", line);});
#ifdef WITH_SLAM
        slamFeedStart([](const char *line) {say("%s", line);});
        handFeedStart([](const char *line) {say("%s", line);});
#endif
        std::string address, interface;
        for (unsigned round = 0; address.empty(); ++round) {
            const std::vector<Link> links = glassesLinks();
            for (const Link &l : links) {
                if (round % 30 == 1) say("%s: %zu own addresses, looking for the glasses", l.name.c_str(), l.own.size());
                if (address.empty() && !l.own.empty() && !(address = peerOn(l)).empty()) interface = l.name;
            }
            if (address.empty()) dispatch_semaphore_wait(dispatch_semaphore_create(0), dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC));
        }
        say("the glasses answer on %s", interface.c_str());
        dispatch_async(gQueue, ^{connectTo(address, interface);});
        dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, gQueue);
        dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, NSEC_PER_SEC), 100 * NSEC_PER_MSEC, 20 * NSEC_PER_MSEC);
        dispatch_source_set_event_handler(timer, ^{if (gSession) tick();});
        dispatch_resume(timer);
        dispatch_main();
    }
}
