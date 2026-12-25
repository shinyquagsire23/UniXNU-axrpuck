// The first process of the Wi-Fi supplicant (wpa_supplicant with Ath12kWifi's backend; scripts/build-wifi-supplicant.sh).
// launchd starts it as the job com.apple.wifiFirmwareLoader, a loader for Broadcom chips this board does not have, when the kernel publishes the
// service that job waits for (package/AxrpuckWlan.cpp, wifi=6). The job passes no arguments, so they are here. This process only starts the
// supplicant and starts it again when it ends (the kernel control closes, for example when the driver starts over).
// SPDX-License-Identifier: BSD-3-Clause
#include <errno.h>
#include <spawn.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <syslog.h>
#include <unistd.h>

#define CONFIG "/usr/libexec/unixnu-wifi.conf"

int wpa_supplicant_main(int argc, char *argv[]);
extern char **environ;

int main(int argc, char *argv[])
{
    if (argc > 1 && !strcmp(argv[1], "run")) {
        // -qq: errors only. The lines below that level name networks and access points.
        char *arguments[] = {argv[0], "-Dsheng", "-ien0", "-c" CONFIG, "-qq", "-s", NULL};
        return wpa_supplicant_main(6, arguments);
    }
    openlog("unixnu-wifi", LOG_PID, LOG_DAEMON);
    for (unsigned wait = 1;; wait = wait < 30 ? wait * 2 : 30) {
        char *arguments[] = {argv[0], "run", NULL};
        pid_t child = 0;
        int status = 0;
        const int error = posix_spawn(&child, argv[0], NULL, NULL, arguments, environ);
        if (error) {
            syslog(LOG_ERR, "supplicant not started: %d", error);
        } else {
            syslog(LOG_NOTICE, "supplicant started");
            while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
            syslog(LOG_ERR, "supplicant ended: status %#x", status);
        }
        sleep(wait);
    }
}
