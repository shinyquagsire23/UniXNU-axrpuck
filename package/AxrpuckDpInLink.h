/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The DisplayPort input's USB-C side as plain functions (AxrpuckDpIn.cpp; scripts/check-dpin-host.py). Facts from Android's lontium-lt7911uxc.ko,
 * usbmux_ps8822.ko and ucsi_glink.ko (GPL, read for facts only). */
#ifndef AXRPUCK_DPIN_LINK_H
#define AXRPUCK_DPIN_LINK_H
#include <stdint.h>

/* UCSI vendor commands, connector 2 (the data port): bits 7:0 the command, 22:16 the connector, 24 on. */
#define DPIN_UCSI_ENABLE 0xf4u
#define DPIN_UCSI_RECONNECT 0xf5u
#define DPIN_CONNECTOR 2u
/* What the port's alternate mode owner is told: an idle report is acknowledged for port | 0x80, everything else is about port 1 itself. */
#define DPIN_PAN_ACK 0x11u
#define DPIN_ATTENTION 0x13u

/* The DSP's report: DP byte | orientation << 8 | mux << 16. Bit 5 of the DP byte says that it is about the input. */
static inline uint32_t dpin_report(uint8_t dp, uint8_t orientation, uint8_t mux) {return dp | (uint32_t)orientation << 8 | (uint32_t)mux << 16;}
static inline int dpin_is_input(uint8_t dp) {return (dp >> 5) & 1;}
/* DisplayPort lanes of the pin assignment (1 A, 2 B, 3 C, 4 D, 5 E, 6 F); 0: none, the source left. */
static inline unsigned dpin_lanes(uint32_t report) {
    switch (report & 0x1f) {
    case 1: case 3: case 5: return 4;
    case 2: case 4: case 6: return 2;
    default: return 0;
    }
}
/* The plug's orientation; anything but 0 and 1 means none, and the last one stays. */
static inline unsigned dpin_flip(uint32_t report, unsigned last) {
    const unsigned o = (report >> 8) & 0xff;
    return o < 2 ? o : last;
}
/* PS8822: mode register 0x01 and hot plug register 0x02. */
#define DPIN_MUX_MODE 0x01u
#define DPIN_MUX_HPD 0x02u
static inline uint8_t dpin_mux_mode(unsigned lanes, unsigned flip) {
    return (uint8_t)((lanes == 4 ? 0x80u : lanes == 2 ? 0xc0u : 0x40u) | (flip ? 0x20u : 0));
}
static inline uint8_t dpin_mux_hpd(int high) {return high ? 0xc0 : 0x80;}
#endif
