// The wearer's hands: starts the hand program out of the installed app (userspace/hands), gives it the tracking cameras' pictures and puts
// what it finds where visionOS's simulated hands are fed from. Does nothing while that app is not installed.
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void handFeedStart(void (*say)(const char *line));
void handFeedPicture(uint64_t ns, const uint8_t *left, const uint8_t *right);       // copies when the program is free, else drops it
#ifndef __cplusplus     // the packet is C
#include "../../xr/VPhoneVisionOSXRPacket.h"
#include "../../xr/AxrpuckOrigins.h"
// For the thread that writes the poses: keeps where the head was (q: x y z w, p: metres), and fills in the packet's hands.
// page: of the poses, for the knuckles (may be NULL).
void handFeedHead(uint64_t ns, const double q[4], const double p[3], vphone_openxr_pose_packet_t *packet, void *page);
// Where visionOS put the apps' spaces; out stays as it was before the first. For the same thread.
void handFeedOrigins(uint64_t now, axrpuck_origin_t out[AXRPUCK_ORIGINS]);
#endif
#ifdef __cplusplus
}
#endif
