#include "roompage.h"
#include "calibration.h"
#include "../../xr/AxrpuckRoom.h"
_Static_assert(sizeof ROOM_WANTED == sizeof AXRPUCK_ROOM_WANTED, "the two headers");
static axrpuck_room_t *at(void *page) {return (axrpuck_room_t *)((char *)page + AXRPUCK_ROOM_AT);}
void roomPageReset(void *page) {
    memset(at(page), 0, sizeof(axrpuck_room_t));
    atomic_thread_fence(memory_order_seq_cst);
    at(page)->magic = AXRPUCK_ROOM_MAGIC;
}
void roomPageCamera(void *page) {
    struct AxrpuckCalibration glasses;
    calibrationGet(&glasses, 60);
    axrpuck_room_camera_of(&glasses, &at(page)->camera);
}
void roomPageOffer(void *page, int offered) {atomic_store(&at(page)->offered, offered != 0);}
int roomPageOffered(const void *page) {return (int)atomic_load(&((const axrpuck_room_t *)((const char *)page + AXRPUCK_ROOM_AT))->offered);}
