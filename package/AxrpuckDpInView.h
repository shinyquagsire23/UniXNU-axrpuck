/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* kern.axrpuck_dpin: what the DisplayPort input's app (userspace/dpin) reads for every picture. The input is on while somebody asks, and goes off
 * three seconds after the last question: an app that is closed, stopped or crashed needs to do nothing. The caller needs the entitlement
 * com.unixnu.puck.dpin: the pictures are another computer's screen. A uint32_t written with the question says what is on the other end: 0 a computer,
 * 1 a Switch, 2 a Switch 2 (the port then acts as its dock and feeds it); a change reconnects the port. Shared with Swift; plain C. */
#ifndef AXRPUCK_DPIN_VIEW_H
#define AXRPUCK_DPIN_VIEW_H
#include <stdint.h>
enum {AXRPUCK_DPIN_MAGIC = 0x31495044};                /* "DPI1" */
enum {
    AXRPUCK_DPIN_OFFERED = 1,                          /* the port offers the input; nobody sends */
    AXRPUCK_DPIN_CONNECTED = 2,                        /* a source has DisplayPort lanes, but there is no picture yet */
    AXRPUCK_DPIN_RUNS = 3,                             /* pictures arrive */
    AXRPUCK_DPIN_UNFIT = 4,                            /* the source sends a kind of picture that this driver does not take */
};
struct AxrpuckDpInView {
    uint32_t magic, bytes;                             /* of this structure */
    uint32_t state;
    uint32_t width, height, fps100;                    /* what the source sends */
    uint32_t latest;                                   /* number of the last whole picture << 2 | its place; 0: none */
    uint32_t slot_bytes, slots, row_bytes;             /* the ring: U Y V Y, video range or full as the source sends it */
    uint64_t address;                                  /* of the ring in the caller's memory, for reading; 0: none yet */
};
#endif
