/*
 * puck_port_reset: issue an Apple ACE ('Gaid') reset on one USB-C port, so a device on it sees a full
 * detach/re-attach. Used to unwedge the puck's USB link after a probe resets the puck without Linux
 * tearing the port down.
 *
 * Intended to be installed setuid root, so it does exactly one thing:
 *   - the only input is a port RID (a small integer); no other arguments, no environment, no shell
 *   - the only controller command it can send is 'Gaid'
 *   - it refuses ports with nothing connected
 *
 *   sudo chown root:wheel puck_port_reset && sudo chmod 4755 puck_port_reset
 *   ./puck_port_reset 0
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unistd.h>
#include "AppleHPMLib.h"

#define REG_DATA1 0x09
#define REG_POWER_STATUS 0x3f

static int open_port(io_service_t svc, IOCFPlugInInterface ***plugin, AppleHPMLib ***dev)
{
    SInt32 score;
    if (IOCreatePlugInInterfaceForService(svc, kAppleHPMLibType, kIOCFPlugInInterfaceID, plugin, &score))
        return -1;
    if ((**plugin)->QueryInterface(*plugin, CFUUIDGetUUIDBytes(kAppleHPMLibInterface), (LPVOID *)dev) != S_OK) {
        IODestroyPlugInInterface(*plugin);
        return -1;
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 2 || !argv[1][0] || strlen(argv[1]) > 2 || strspn(argv[1], "0123456789") != strlen(argv[1])) {
        fprintf(stderr, "usage: %s <port RID 0-15>\n", argv[0]);
        return 2;
    }
    const int want = atoi(argv[1]);
    if (want > 15)
        return 2;

    io_iterator_t it = 0;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("AppleHPM"), &it))
        return 1;
    int rc = 1;
    bool found = false;
    io_service_t svc;
    while (!found && (svc = IOIteratorNext(it))) {
        int32_t rid = -1;
        CFNumberRef n = (CFNumberRef)IORegistryEntryCreateCFProperty(svc, CFSTR("RID"), kCFAllocatorDefault, 0);
        if (n) {
            CFNumberGetValue(n, kCFNumberSInt32Type, &rid);
            CFRelease(n);
        }
        IOCFPlugInInterface **plugin = nullptr;
        AppleHPMLib **dev = nullptr;
        if (rid == want && open_port(svc, &plugin, &dev) == 0) {
            found = true;
            char st[64] = {0};
            uint64_t rlen = 0;
            if ((*dev)->Read(dev, 0, REG_POWER_STATUS, st, sizeof(st), 0, &rlen) || !(st[0] & 1)) {
                fprintf(stderr, "RID %d: nothing connected (or status unreadable); not resetting\n", want);
            } else {
                IOReturn r = (*dev)->Command(dev, 0, 'Gaid', 0);
                printf("RID %d: Gaid -> %s (0x%08x)\n", want, r ? "failed" : "ok", r);
                rc = r ? 1 : 0;
            }
            IODestroyPlugInInterface(plugin);
        }
        IOObjectRelease(svc);
    }
    IOObjectRelease(it);
    if (!found)
        fprintf(stderr, "RID %d: no usable AppleHPM port%s\n", want, geteuid() ? " (needs root / setuid)" : "");
    return rc;
}
