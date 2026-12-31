/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* kern.axrpuck_dpin: what the DisplayPort input's app (userspace/dpin) reads for every picture. The input is on while somebody asks, and goes off
 * three seconds after the last question: an app that is closed, stopped or crashed needs to do nothing. The caller needs the entitlement
 * com.unixnu.puck.dpin: the pictures are another computer's screen. Shared with Swift; plain C.
 *
 * Writing to it is the way back: one report of a mouse or keyboard (AXRPUCK_DPIN_…, below), which the machine at the other end of the cable gets
 * over the same port's USB 2 lines. ENOTCONN: it has not taken them; ENOBUFS: too many at once, try again with the next picture. */
#ifndef AXRPUCK_DPIN_VIEW_H
#define AXRPUCK_DPIN_VIEW_H
#include <stdint.h>
enum {AXRPUCK_DPIN_MAGIC = 0x32495044};                /* "DPI2" */
/* A report's first byte and its length. 1: buttons (1 left, 2 right, 4 middle), x and y from 0 to 32767 (16 bits each), wheel, sideways wheel
 * (signed bytes). 2: modifiers, 0, up to six keys, as USB counts them. 3: a console's controller: its kind (1 the right Joy-Con 2, 2 the Pro
 * Controller 2, 3 the GameCube controller), three bytes of buttons, left x and y, right x and y (0 to 4095, 16 bits each), how far the mouse moved (16 bits, signed), and the
 * GameCube controller's triggers (0 to 255);
 * the bits are in drivers/QcomXnuUsbDebug/usb/Pad2.h. The port is that controller for as long as these reports come, one every second at least. */
enum {AXRPUCK_DPIN_POINT = 1, AXRPUCK_DPIN_KEYS = 2, AXRPUCK_DPIN_PAD = 3};
/* 4: sound of a microphone: a byte 0, then 48 kHz samples of one channel (16 bits each, 1 to AXRPUCK_DPIN_SOUND_SAMPLES of them). It is what the other
 * machine records from a USB microphone, 20 ms later or more; silence when nothing comes. ENOTCONN: there is no such microphone at the other end. */
enum {AXRPUCK_DPIN_SOUND = 4, AXRPUCK_DPIN_SOUND_SAMPLES = 960};
enum {AXRPUCK_DPIN_TAKES_HID = 1, AXRPUCK_DPIN_TAKES_PAD = 2, AXRPUCK_DPIN_HAS_PAD = 3};
static inline uint32_t axrpuck_dpin_report_bytes(uint32_t report) {
    return report == AXRPUCK_DPIN_POINT ? 8 : report == AXRPUCK_DPIN_KEYS ? 9 : report == AXRPUCK_DPIN_PAD ? 19 : 0;
}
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
    uint64_t sound;                                    /* the same for its sound (AxrpuckAudioRing.h); 0: none, or none yet */
    uint32_t takes, mic;                               /* takes: 1 the source has taken the mouse and the keyboard, 2 it is a console, which would
                                                        * take a controller, 3 it has one and reads it. Not there up to v639.
                                                        * mic: 1 the other machine has our microphone, 2 it records; 0 up to v677 */
};
enum {AXRPUCK_DPIN_VIEW_OLD = 56};                     /* bytes, up to v639 */
#endif
