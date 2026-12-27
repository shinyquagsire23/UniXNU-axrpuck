// Loaded into installd (build.sh): with the boot argument apps=1 it reports that code signing is not enforced, which is Apple's own
// switch for test systems. installd then takes apps with an ad-hoc signature. Which code may run stays the kernel's decision: only what is in
// its trust cache does, and the installer (installer.m) adds an app's code hashes there.
#include <objc/runtime.h>
#include <stdbool.h>
#include <string.h>
#include <sys/sysctl.h>
#include <syslog.h>

static bool notEnforced(id self, SEL name) {
    (void)self; (void)name;
    return true;
}

__attribute__((constructor)) static void start(void) {
    char arguments[1024] = " ";
    size_t length = sizeof arguments - 2;
    if (sysctlbyname("kern.bootargs", arguments + 1, &length, NULL, 0)) return;
    arguments[sizeof arguments - 2] = 0;
    strlcat(arguments, " ", sizeof arguments);
    if (!strstr(arguments, " apps=1 ")) return;
    Class configuration = objc_getClass("MIDaemonConfiguration");
    Method method = configuration ? class_getInstanceMethod(configuration, sel_registerName("codeSigningEnforcementIsDisabled")) : NULL;
    if (method) method_setImplementation(method, (IMP)notEnforced);
    syslog(LOG_NOTICE, "puck_apps: installd %s ad-hoc signatures", method ? "accepts" : "has no switch for");
}
