// SPDX-License-Identifier: BSD-2-Clause-Patent
// The puck's Wi-Fi network interface: AxrpuckWlan.cpp (the IOKit side) for AxrpuckWifiNet.cpp (the Apple80211 requests and the frames).
#pragma once
#include <net/kpi_interface.h>
#include <sys/kpi_mbuf.h>

struct AxrpuckWlanHandlers {
    int (*output)(mbuf_t);                         // takes the frame; the result is a Darwin errno
    int (*request)(unsigned long cmd, void *req);  // SIOCGA80211 and SIOCSA80211, on the calling process
};
// Registers the classes and publishes controller and interface; false with a printed reason. Once.
extern "C" bool axrpuck_wlan_start(const uint8_t mac[6], const AxrpuckWlanHandlers *handlers);
extern "C" ifnet_t axrpuck_wlan_ifnet(void);       // null until configd named the interface
extern "C" void axrpuck_wlan_link(bool up);
extern "C" void axrpuck_wlan_speed(uint64_t bitsPerSecond);
// Makes launchd start the supplicant (the service its borrowed job waits for).
extern "C" bool axrpuck_wlan_want_supplicant(void);

// AxrpuckWifiNet.cpp: called once by the driver's thread when the station exists.
extern "C" bool axrpuck_wifi_net_start(const uint8_t mac[6]);
extern "C" void axrpuck_wifi_wake(void);           // AxrpuckWifi.cpp: the driver's thread runs now
