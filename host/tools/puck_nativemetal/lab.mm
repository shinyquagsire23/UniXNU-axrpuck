// nm-lab: the GPU driver tests in one program for the puck. It runs in the place of the glasses' service (mtmergeprops), because launchd's
// services may neither start programs nor make pipes there. What the tests print goes to the console as "NMT <line> <text>", and all of it a
// second time at the end, because the log loses lines. A crash names its signal; the last "step" line names the place.
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <mach/mach.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/sysctl.h>
#include <sys/time.h>
#include <unistd.h>
#include <mutex>
#include <string>
#include <vector>

int first_submit_main();
int steps_main(int, char **);
int gpubench_main(int, char **);

static int gConsole = -1;
static std::mutex gLock;
static std::string gLine;
static std::vector<std::string> gSaid;

static void put(const std::string &text) {
    if (gConsole < 0) gConsole = open("/dev/console", O_WRONLY | O_NOCTTY);
    if (gConsole >= 0) (void)write(gConsole, text.data(), text.size());
    usleep(4000);
}

static int collect(void *, const char *text, int size) {
    std::lock_guard<std::mutex> guard(gLock);
    for (int i = 0; i < size; ++i) {
        if (text[i] != '\n') {gLine += text[i]; continue;}
        gSaid.push_back("NMT " + std::to_string(gSaid.size()) + " " + gLine.substr(0, 400) + "\n");
        gLine.clear();
        put(gSaid.back());
    }
    return size;
}

// Where it crashed: the program counter and the callers, as image + offset (atos -o IMAGE -l 0 OFFSET, or llvm-symbolizer on the unstripped file).
static void crashed(int signal, siginfo_t *info, void *context) {
    char text[256];
    const auto say = [&](int n) {(void)write(gConsole, text, n); usleep(4000);};
    const auto &state = static_cast<ucontext_t *>(context)->uc_mcontext->__ss;
    const auto place = [&](const char *what, uintptr_t pc) {
        Dl_info at = {};
        dladdr(reinterpret_cast<void *>(pc), &at);
        say(snprintf(text, sizeof text, "NMT 9999 %s %s + %#lx\n", what, at.dli_fname ? at.dli_fname : "?", long(pc - uintptr_t(at.dli_fbase))));
    };
    const auto plain = [](uintptr_t p) {return p & 0x7fffffffffull;};   // without the pointer's signature
    say(snprintf(text, sizeof text, "NMT 9999 crashed, signal %d code %d at address %#lx, x0-x3 %#llx %#llx %#llx %#llx\n", signal, info->si_code,
                 uintptr_t(info->si_addr), state.__x[0], state.__x[1], state.__x[2], state.__x[3]));
    for (int again = 0; again < 2; ++again) {
        place("pc", plain(uintptr_t(arm_thread_state64_get_pc(state))));
        place("lr", plain(uintptr_t(arm_thread_state64_get_lr(state))));
        uintptr_t frame = plain(uintptr_t(arm_thread_state64_get_fp(state)));
        for (int i = 0; i < 14 && frame && !(frame & 7); ++i) {
            uintptr_t next[2] = {0, 0};
            vm_size_t got = 0;
            if (vm_read_overwrite(mach_task_self(), frame, sizeof next, vm_address_t(next), &got)) break;
            place("from", plain(next[1]));
            frame = plain(next[0]);
        }
    }
    say(snprintf(text, sizeof text, "NMT all done\n"));
    for (;;) pause();  // launchd would start the service again
}

static double uptime() {
    struct timeval boot, now;
    size_t size = sizeof boot;
    int name[] = {CTL_KERN, KERN_BOOTTIME};
    if (sysctl(name, 2, &boot, &size, nullptr, 0)) return 1000;
    gettimeofday(&now, nullptr);
    return now.tv_sec - boot.tv_sec;
}

static void *tests(void *) {
    char plugin[] = "/System/Library/Extensions/NativeAdrenoMetal.bundle/NativeAdrenoMetalV2";
    // After the compositor's start, which is busy enough by itself.
    for (int i = 0; i < 900 && uptime() < 60; ++i) usleep(100000);
    printf("start, %.0f s after boot, pid %d uid %d\n", uptime(), getpid(), getuid());
    setenv("NATIVE_ADRENO_METAL_FORCE_PUBLISH", "1", 1);
    setenv("NATIVE_METAL_DISABLE_UBWC", "1", 1);
    setenv("NATIVE_METAL_DISABLE_DISK_CACHE", "1", 1);
    printf("== first submit\n");
    int bad = first_submit_main();
    printf("== first submit: exit %d\n", bad);
    if (!bad) {
        char name[] = "/usr/libexec/nm-lab", *args[] = {name, plugin, nullptr};
        bad = steps_main(2, args);
        printf("== steps: exit %d\n", bad);
    }
    if (bad != 3) {
        setenv("NM_GPUBENCH_PLUGIN", plugin, 1);
        setenv("NM_GPUBENCH_METALLIB", "/usr/libexec/gpubench.metallib", 1);
        const char *words[] = {"nm-gpubench", "--iters", "10", "--warmup", "2", "--json", "/dev/null", nullptr};
        printf("== gpubench: exit %d\n", gpubench_main(7, const_cast<char **>(words)));
    }
    fflush(stdout);
    for (const std::string &line : gSaid) put(line);
    put("NMT all done\n");
    return nullptr;
}

int main() {
    char args[2048] = "";   // boot-arg nm-lab=0: no tests, while a process of visionOS tries the driver
    size_t size = sizeof args - 1;
    if (!sysctlbyname("kern.bootargs", args, &size, nullptr, 0) && strstr(args, "nm-lab=0")) {
        put("NMT lab off\n");
        for (;;) pause();
    }
    put("NMT lab started\n");
    stdout = funopen(nullptr, nullptr, collect, nullptr, nullptr);
    stderr = stdout;
    setvbuf(stdout, nullptr, _IOLBF, 1024);
    for (int s : {SIGSEGV, SIGBUS, SIGABRT, SIGILL, SIGTRAP, SIGFPE, SIGSYS}) {
        struct sigaction act = {};
        act.sa_sigaction = crashed;
        act.sa_flags = SA_SIGINFO;
        sigaction(s, &act, nullptr);
    }
    pthread_attr_t attr;  // the shader compiler needs a deep stack
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 16 << 20);
    pthread_t thread;
    const int error = pthread_create(&thread, &attr, tests, nullptr);
    if (error) put("NMT no thread, error " + std::to_string(error) + "\nNMT all done\n");
    for (;;) pause();
}
