// PuckLogConsole: the visionOS unified log, process starts/exits and crash reports on the puck's USB console (/dev/console ->
// QcomXnuUsbDebug). The kernel's console is the only channel off the device; user-space os_log lines never reach it on their own.
//
// The live stream is the one `log stream` uses (LoggingSupport, private): OSLogEventLiveStore +liveLocalStore,
// -prepareWithCompletionHandler: -> source, OSLogEventLiveStream -initWithLiveSource:, event handler, -activate. The approach and
// that call sequence follow UniXNU-pdx203's userland/OsLogConsole.mm (shinyquagsire23, BSD-2-Clause-Patent).
//
// It runs as /usr/libexec/DumpPanic: launchd starts that job (RunAtLoad, root, KeepAlive on crash) from its signed job cache, and a new
// LaunchDaemons plist would not be read. niobe-bridge-root.patch (niobe-bridge-overlays=1) bindfs-unions
// /private/var/puck/overlay/usr/libexec over /usr/libexec; the binary's CDHash is in the boot trust cache (make-ram-trust.py --cdhash).
//
// Output lines (each one console write):
//   LOG  <process>[<pid>] <e|f|n|i|d> <subsystem>:<category> <message>
//   PROC + <name>[<pid>] ppid <ppid>          a new process
//   PROC - <name>[<pid>] after <seconds>s     a process gone
//   PROC <n> running; respawned: <name> x<k> ...   every 60 s
//   CRASH <file> <exception/termination summary>
//   PLC ...                                    the forwarder's own state
//
// While the live stream is open every process sends each of its lines here, whatever the rules below keep. That slows visionOS down, so the
// kernel says whether to listen (kern.axrpuck_logs: the boot-arg logs, then the Mac); looked at every 2 s.
//
// /private/var/puck/logconsole.txt, one rule per line ('#' comments):
//   <process> <level>   forward that process from <level> up (d, i, n, e, f or 1-5); a name ending in '*' is a prefix
//   * <level>           every other process (default: e)
//   rate <n>            log lines per second before dropping (default 80)
//   proc off | crash off
#import <Foundation/Foundation.h>
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <errno.h>
#include <sys/time.h>
#include <mach/mach_time.h>
#include <dispatch/dispatch.h>
#include <unistd.h>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace {

constexpr const char *kConfig = "/private/var/puck/logconsole.txt";

struct Rule { std::string name; bool prefix; long level; };
struct Config {
    std::vector<Rule> rules;
    long defaultLevel = 4, rate = 80;
    bool proc = true, crash = true;
};

long parseLevel(const char *s) {
    switch (s[0]) {
    case 'd': return 1;
    case 'i': return 2;
    case 'n': return 3;
    case 'e': return 4;
    case 'f': return 5;
    default: {long v = strtol(s, nullptr, 10); return v >= 0 && v <= 6 ? v : 4;}
    }
}

Config loadConfig() {
    Config c;
    FILE *file = fopen(kConfig, "r");
    if (!file) {
        // visionOS bring-up defaults: the display/compositor and boot-critical daemons at notice, everything else from error.
        for (const char *name : {"backboardd", "realitycoprocessorloaderd", "driverkitd", "runningboardd", "launchd", "SpringBoard",
                                 "RealityShell*", "compositor*", "displaycompensationd"})
            c.rules.push_back({std::string(name).substr(0, strlen(name) - (name[strlen(name) - 1] == '*')),
                               name[strlen(name) - 1] == '*', 3});
        return c;
    }
    char line[256];
    while (fgets(line, sizeof line, file)) {
        char a[200] = {0}, b[32] = {0};
        if (line[0] == '#' || sscanf(line, "%199s %31s", a, b) < 1) continue;
        if (!strcmp(a, "rate")) c.rate = strtol(b, nullptr, 10);
        else if (!strcmp(a, "proc")) c.proc = strcmp(b, "off");
        else if (!strcmp(a, "crash")) c.crash = strcmp(b, "off");
        else if (!strcmp(a, "*")) c.defaultLevel = parseLevel(b);
        else {
            std::string name = a;
            bool prefix = !name.empty() && name.back() == '*';
            if (prefix) name.pop_back();
            c.rules.push_back({name, prefix, b[0] ? parseLevel(b) : 3});
        }
    }
    fclose(file);
    // The radios' daemons and Settings' pages of them, unless the file has rules for them.
    for (const char *name : {"bluetoothd", "wifid", "Preferences"}) c.rules.push_back({name, false, 3});
    return c;
}

Config gConfig;
int gConsole = -1;

void emit(const char *text) {
    if (gConsole < 0) gConsole = open("/dev/console", O_WRONLY | O_NOCTTY);
    if (gConsole >= 0) (void)write(gConsole, text, strlen(text));
}

__attribute__((format(printf, 1, 2))) void emitf(const char *format, ...) {
    char line[600];
    va_list args;
    va_start(args, format);
    vsnprintf(line, sizeof line, format, args);
    va_end(args);
    emit(line);
}

long threshold(const char *process) {
    for (const Rule &r : gConfig.rules)
        if (r.prefix ? !strncmp(process, r.name.c_str(), r.name.size()) : r.name == process) return r.level;
    return gConfig.defaultLevel;
}

// ---- unified log ----
// logType: 0x00 default (notice), 0x01 info, 0x02 debug, 0x10 error, 0x11 fault.
long levelOfType(long type) {
    switch (type) {
    case 0x02: return 1;
    case 0x01: return 2;
    case 0x10: return 4;
    case 0x11: return 5;
    default: return 3;
    }
}

id value(id object, NSString *key) {
    @try {return [object valueForKey:key];} @catch (NSException *) {return nil;}
}

time_t gSecond;
long gSent;
struct Repeat { time_t last; unsigned long suppressed; };
std::map<std::string, Repeat> gRepeats;
unsigned long gDropped, gForwarded;
id gStore, gStream;

void handle(id event) {
    NSString *process = value(event, @"process");
    const char *name = process.UTF8String ?: "?";
    const long level = levelOfType([value(event, @"logType") integerValue]);
    if (level < threshold(name)) return;
    const time_t now = time(nullptr);
    if (now != gSecond) {gSecond = now; gSent = 0;}
    NSString *message = value(event, @"composedMessage");
    // The same process repeating the same message (cfprefsd's "Couldn't open ...") is collapsed: shown once per 10 s with a count.
    std::string key = std::string(name) + "\x1f" + (message.UTF8String ? std::string(message.UTF8String).substr(0, 160) : "");
    Repeat &repeat = gRepeats[key];
    if (repeat.last && now - repeat.last < 10) {++repeat.suppressed; return;}
    const unsigned long suppressed = repeat.suppressed;
    repeat = {now, 0};
    if (gRepeats.size() > 4096) gRepeats.clear();
    if (gSent >= gConfig.rate) {++gDropped; return;}
    ++gSent;
    ++gForwarded;
    NSString *subsystem = value(event, @"subsystem"), *category = value(event, @"category");
    std::string text = message.UTF8String ?: "";
    for (char &ch : text) if (ch == '\n' || ch == '\r' || ch == '\t') ch = ' ';
    if (text.size() > 400) text.resize(400);
    char more[40] = "";
    if (suppressed) snprintf(more, sizeof more, " [+%lu same in 10s]", suppressed);
    emitf("LOG %s[%d] %c %s:%s %s%s\n", name, [value(event, @"processIdentifier") intValue], "?dinef"[level > 5 ? 0 : level],
          subsystem.UTF8String ?: "", category.UTF8String ?: "", text.c_str(), more);
}

bool startLiveStream() {
    void *support = dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW);
    Class storeClass = objc_getClass("OSLogEventLiveStore"), streamClass = objc_getClass("OSLogEventLiveStream");
    emitf("PLC LoggingSupport %s, live store %s, live stream %s\n", support ? "loaded" : (dlerror() ?: "not loaded"),
          storeClass ? "found" : "missing", streamClass ? "found" : "missing");
    if (!storeClass || !streamClass || ![storeClass respondsToSelector:@selector(liveLocalStore)]) return false;
    id store = ((id (*)(Class, SEL))objc_msgSend)(storeClass, @selector(liveLocalStore));
    if (!store) {emit("PLC liveLocalStore answered nil\n"); return false;}
    gStore = store;
    void (^prepared)(id, NSError *) = ^(id source, NSError *error) {
        if (!source) {
            emitf("PLC live source refused: %s\n", (error ? error.description : @"nil, no error").UTF8String);
            return;
        }
        id stream = ((id (*)(id, SEL, id))objc_msgSend)([streamClass alloc], @selector(initWithLiveSource:), source);
        if (!stream) {emit("PLC live stream init failed\n"); return;}
        gStream = stream;
        void (^events)(id) = ^(id event) {@autoreleasepool {handle(event);}};
        ((void (*)(id, SEL, id))objc_msgSend)(stream, @selector(setEventHandler:), events);
        // Without flags the live stream carries default (notice) and above only. 0x1 adds info, 0x2 info and debug
        // (measured with LoggingSupport on macOS 27). Asked for only when a rule wants them: logd then streams every
        // process's info/debug to this one, and the filter drops most of it here.
        long lowest = gConfig.defaultLevel;
        for (const Rule &r : gConfig.rules) lowest = std::min(lowest, r.level);
        if (lowest <= 2 && [stream respondsToSelector:@selector(setFlags:)]) {
            ((void (*)(id, SEL, unsigned long long))objc_msgSend)(stream, @selector(setFlags:), lowest <= 1 ? 0x2ull : 0x1ull);
            emitf("PLC live stream with %s messages\n", lowest <= 1 ? "info and debug" : "info");
        }
        if ([stream respondsToSelector:@selector(setInvalidationHandler:)]) {
            void (^invalid)(int, id) = ^(int reason, id) {emitf("PLC live stream invalidated (%d)\n", reason);};
            ((void (*)(id, SEL, id))objc_msgSend)(stream, @selector(setInvalidationHandler:), invalid);
        }
        ((void (*)(id, SEL))objc_msgSend)(stream, @selector(activate));
        emit("PLC live stream active\n");
    };
    ((void (*)(id, SEL, id))objc_msgSend)(store, @selector(prepareWithCompletionHandler:), prepared);
    return true;
}

bool logsWanted() {
    int wanted = 1;
    size_t size = sizeof wanted;
    return sysctlbyname("kern.axrpuck_logs", &wanted, &size, nullptr, 0) || wanted;
}
void followLogs() {  // opens or closes the stream when the kernel's word has changed
    static int listening = -1;
    const bool wanted = logsWanted();
    if (listening == wanted) return;
    listening = wanted;
    if (wanted) {
        if (!startLiveStream()) emit("PLC no live stream; processes and crash reports only\n");
        return;
    }
    if (gStream) ((void (*)(id, SEL))objc_msgSend)(gStream, @selector(invalidate));
    gStream = nil;
    emit("PLC not listening to the log\n");
}

// ---- processes (sysctl kern.proc.all; proc_listallpids answered nothing on pdx203) ----
struct Seen { std::string name; time_t since; };
std::map<int, Seen> gProcs;
std::map<std::string, unsigned> gRespawns;
std::set<std::string> gEverSeen;

std::map<int, std::pair<std::string, int>> snapshot() {
    std::map<int, std::pair<std::string, int>> out;
    int mib[3] = {CTL_KERN, KERN_PROC, KERN_PROC_ALL};
    size_t size = 0;
    if (sysctl(mib, 3, nullptr, &size, nullptr, 0) || !size) return out;
    size += size / 4;
    std::vector<uint8_t> buffer(size);
    if (sysctl(mib, 3, buffer.data(), &size, nullptr, 0)) return out;
    const auto *procs = reinterpret_cast<const struct kinfo_proc *>(buffer.data());
    for (size_t i = 0; i < size / sizeof(struct kinfo_proc); ++i) {
        const int pid = procs[i].kp_proc.p_pid;
        if (pid <= 0) continue;
        out[pid] = {procs[i].kp_proc.p_comm, procs[i].kp_eproc.e_ppid};
    }
    return out;
}

void pollProcesses(bool initial) {
    const auto now = snapshot();
    const time_t t = time(nullptr);
    if (initial) {
        std::string list;
        for (const auto &[pid, info] : now) {
            gProcs[pid] = {info.first, t};
            gEverSeen.insert(info.first);
            if (list.size() > 400) {emitf("PROC initial %s\n", list.c_str()); list.clear();}
            list += info.first + "[" + std::to_string(pid) + "] ";
        }
        if (!list.empty()) emitf("PROC initial %s\n", list.c_str());
        return;
    }
    for (auto it = gProcs.begin(); it != gProcs.end();) {
        if (!now.count(it->first)) {
            emitf("PROC - %s[%d] after %lds\n", it->second.name.c_str(), it->first, (long)(t - it->second.since));
            it = gProcs.erase(it);
        } else {
            ++it;
        }
    }
    for (const auto &[pid, info] : now) {
        if (gProcs.count(pid)) continue;
        gProcs[pid] = {info.first, t};
        if (!gEverSeen.insert(info.first).second) ++gRespawns[info.first];
        emitf("PROC + %s[%d] ppid %d\n", info.first.c_str(), pid, info.second);
    }
}

void processSummary() {
    std::string line = "PROC " + std::to_string(gProcs.size()) + " running; respawned:";
    for (const auto &[name, count] : gRespawns) if (count) line += " " + name + " x" + std::to_string(count);
    emitf("%s\nPLC forwarded %lu log lines, dropped %lu over the rate\n", line.c_str(), gForwarded, gDropped);
}

// ---- crash reports ----
std::set<std::string> gReports;

std::string field(const std::string &json, const char *key) {
    const size_t at = json.find(key);
    if (at == std::string::npos) return "";
    const size_t open = json.find('{', at);
    if (open == std::string::npos || open > at + 40) return "";
    int depth = 0;
    for (size_t i = open; i < json.size() && i < open + 400; ++i) {
        if (json[i] == '{') ++depth;
        if (json[i] == '}' && !--depth) return json.substr(open, i - open + 1);
    }
    return json.substr(open, 300);
}

void scanReports(bool initial) {
    for (const char *dir : {"/private/var/mobile/Library/Logs/CrashReporter", "/private/var/root/Library/Logs/CrashReporter",
                            "/private/var/logs/CrashReporter"}) {
        DIR *d = opendir(dir);
        if (!d) continue;
        while (struct dirent *e = readdir(d)) {
            if (e->d_name[0] == '.' || !strstr(e->d_name, ".ips")) continue;
            std::string path = std::string(dir) + "/" + e->d_name;
            if (!gReports.insert(path).second || initial) continue;
            std::string json;
            if (FILE *f = fopen(path.c_str(), "r")) {
                char chunk[4096];
                size_t n;
                while (json.size() < 65536 && (n = fread(chunk, 1, sizeof chunk, f))) json.append(chunk, n);
                fclose(f);
            }
            std::string summary = field(json, "\"exception\"") + " " + field(json, "\"termination\"");
            for (char &ch : summary) if (ch == '\n' || ch == '\r') ch = ' ';
            emitf("CRASH %s %s\n", e->d_name, summary.c_str());
        }
        closedir(d);
    }
}

}  // namespace

int main() {
    @autoreleasepool {
        gConfig = loadConfig();
        emitf("PLC started pid %d uid %d: %zu rules, others from level %ld, rate %ld/s%s%s\n", getpid(), getuid(), gConfig.rules.size(),
              gConfig.defaultLevel, gConfig.rate, gConfig.proc ? ", processes" : "", gConfig.crash ? ", crash reports" : "");
        if (gConfig.proc) pollProcesses(true);
        if (gConfig.crash) scanReports(true);
        followLogs();
        // pdx-style loop, but scheduled by the clock: xnu24 showed sleep(2) returning after about 1.6 ms (the summary, meant for
        // once a minute, came about 600 times a second). Report what sleep, nanosleep and a dispatch timeout actually do.
        auto monotonic = [] {struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000000000ll + t.tv_nsec;};
        auto wall = [] {struct timeval t; gettimeofday(&t, nullptr); return t.tv_sec * 1000000000ll + t.tv_usec * 1000ll;};
        mach_timebase_info_data_t timebase;
        mach_timebase_info(&timebase);
        auto absolute = [&] {return (long long)(mach_absolute_time() * timebase.numer / timebase.denom);};
        dispatch_semaphore_t never = dispatch_semaphore_create(0);
        for (int probe = 0; probe < 3; ++probe) {
            long long m0 = monotonic(), w0 = wall(), a0 = absolute();
            errno = 0;
            const char *how = probe == 0 ? "sleep(2)" : probe == 1 ? "nanosleep(2 s)" : "dispatch_semaphore_wait(2 s)";
            long ret;
            if (probe == 0) ret = sleep(2);
            else if (probe == 1) {struct timespec want = {2, 0}; ret = nanosleep(&want, nullptr);}
            else ret = dispatch_semaphore_wait(never, dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC));
            const int error = errno;
            emitf("PLC %s returned %ld errno %d after monotonic %lld us, wall %lld us, mach %lld us (timebase %u/%u)\n", how, ret, error,
                  (monotonic() - m0) / 1000, (wall() - w0) / 1000, (absolute() - a0) / 1000, timebase.numer, timebase.denom);
        }
        long long nextSummary = monotonic() + 60000000000ll, nextCrash = 0;
        unsigned long shortWaits = 0;
        for (;;) {
            const long long before = monotonic();
            dispatch_semaphore_wait(never, dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC));
            if (monotonic() - before < 1000000000ll) {
                if (++shortWaits % 1000 == 1) emitf("PLC short wait #%lu (%lld us); spinning guard: usleep\n", shortWaits,
                                                    (monotonic() - before) / 1000);
                usleep(200000);
            }
            @autoreleasepool {
                const long long now = monotonic();
                followLogs();
                if (gConfig.proc) pollProcesses(false);
                if (gConfig.crash && now >= nextCrash) {scanReports(false); nextCrash = now + 6000000000ll;}
                if (now >= nextSummary) {processSummary(); nextSummary = now + 60000000000ll;}
            }
        }
    }
}
