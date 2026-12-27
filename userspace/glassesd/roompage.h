// AxrpuckRoom.h's part of the shared page for roomfeed.mm: that header is C with _Atomic, which C++17 does not have.
#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define ROOM_WANTED "org.unixnu.puck.room"
void roomPageReset(void *page);
void roomPageCamera(void *page);         // before the first offer; waits until the calibration is known
void roomPageOffer(void *page, int offered);
int roomPageOffered(const void *page);
#ifdef __cplusplus
}
#endif
