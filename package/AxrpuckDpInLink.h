/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The DisplayPort input's USB-C side as plain functions (AxrpuckDpIn.cpp; scripts/check-dpin-host.py). Facts from Android's lontium-lt7911uxc.ko,
 * usbmux_ps8822.ko and ucsi_glink.ko (GPL, read for facts only). */
#ifndef AXRPUCK_DPIN_LINK_H
#define AXRPUCK_DPIN_LINK_H
#include <stdint.h>

/* UCSI vendor commands, connector 2 (the data port): bits 7:0 the command, 22:16 the connector, 24 on. */
#define DPIN_UCSI_SOURCEONLY 0xf3u
#define DPIN_UCSI_ENABLE 0xf4u
#define DPIN_UCSI_RECONNECT 0xf5u
#define DPIN_CONNECTOR 2u
/* What is on the other end. A game console sends no picture unless the port introduces itself as its maker's dock and answers its messages.
 * The DSP's firmware has all of that: by itself only for a console that attaches as the power source, and for sure with SOURCEONLY, bits 26:25 of
 * which say which dock (1: 15 V, 2: 5 V). The puck then feeds the console. */
enum {DPIN_COMPUTER = 0, DPIN_SWITCH1 = 1, DPIN_SWITCH2 = 2};
/* Commands to send, as one word: the state (on, which source) and what is still to do. In this order, and the reconnect last. */
#define DPIN_ON 1u
#define DPIN_SEND_SOURCE 2u
#define DPIN_SEND_OFFER 4u
#define DPIN_SEND_RECONNECT 8u
#define DPIN_SEND_ANY (DPIN_SEND_SOURCE | DPIN_SEND_OFFER | DPIN_SEND_RECONNECT)
static inline uint32_t dpin_commands(int on, unsigned source, unsigned last) {
    if (!on) source = DPIN_COMPUTER;
    return (on ? DPIN_ON : 0u) | ((source || last) ? DPIN_SEND_SOURCE : 0u) | source << 4 | DPIN_SEND_OFFER | DPIN_SEND_RECONNECT;
}
/* The next one: returns its bit, and the command's bytes 0 and 3. */
static inline uint32_t dpin_command(uint32_t word, uint8_t *command, uint8_t *argument) {
    const uint8_t on = (uint8_t)(word & DPIN_ON), source = (uint8_t)((word >> 4) & 3u);
    if (word & DPIN_SEND_SOURCE) {*command = DPIN_UCSI_SOURCEONLY; *argument = source ? (uint8_t)(1u | (unsigned)source << 1) : 0; return DPIN_SEND_SOURCE;}
    if (word & DPIN_SEND_OFFER) {*command = DPIN_UCSI_ENABLE; *argument = on; return DPIN_SEND_OFFER;}
    if (word & DPIN_SEND_RECONNECT) {*command = DPIN_UCSI_RECONNECT; *argument = 0; return DPIN_SEND_RECONNECT;}
    return 0;
}
/* Which of the two it is, from the port's status (UCSI connector status, bits 31:16; bit 16 here: known). A computer feeds the puck. A host that
 * lets the puck feed it is a console or another handheld, and those take a dock for a display as well. `ms`: how long the status has been so.
 * The DSP knows a Switch 2 by itself when that attaches as a power source, which it tries within a second, and becomes its dock: the picture is
 * there 2 s later. A reconnect in the middle of that costs the console its picture (v632), so the dock is only asked for after 8 s without one.
 * An empty port is a computer's again; the port is empty for a moment at each reconnect. */
#define DPIN_PORT_KNOWN 0x10000u
#define DPIN_DOCK_MS 8000u
static inline int dpin_fed(uint32_t port) {
    return port & DPIN_PORT_KNOWN && port & 8u && (port & 7u) == 3 && port & 16u && ((port >> 13) & 7u) == 1;
}
static inline unsigned dpin_source(unsigned source, uint32_t port, uint32_t ms) {
    if (!(port & DPIN_PORT_KNOWN)) return source;
    if (!(port & 8u)) return ms >= 5000 ? DPIN_COMPUTER : source;
    return source == DPIN_COMPUTER && dpin_fed(port) && ms >= DPIN_DOCK_MS ? DPIN_SWITCH2 : source;
}
/* The port manager's own log (its channel PMIC_LOGS_ADSP_APPS, owner 32778): request 0x18 hands over its newest text, lines of "0x<time>:<text>".
 * The same channel also takes requests that set what is logged (0x19) and that read and write the PMICs' registers (owner 32783): never sent.
 * This takes the next line about the input out of a reply: its text and length, or 0 at the end. A line that is not newer than *last is old. */
#define DPIN_LOG_OWNER 32778u
#define DPIN_LOG_READ 0x18u
#define DPIN_LOG_BYTES 0x2000u
static inline uint32_t dpin_log_line(const char **at, const char *end, uint64_t *last, const char **text) {
    static const char tags[3][8] = {"[DPFIX]", "VDM:", "PAN "};
    while (*at < end && **at) {
        const char *p = *at, *found = 0;
        uint64_t time = 0;
        if (end - p > 2 && p[0] == '0' && (p[1] == 'x' || p[1] == 'X'))
            for (p += 2; p < end; ++p) {
                const char c = *p;
                const uint32_t digit = c >= '0' && c <= '9' ? (uint32_t)(c - '0') : c >= 'a' && c <= 'f' ? (uint32_t)(c - 'a') + 10u :
                                       c >= 'A' && c <= 'F' ? (uint32_t)(c - 'A') + 10u : 16u;
                if (digit > 15) break;
                time = time << 4 | digit;
            }
        for (; p < end && *p && *p != '\n' && *p != '\r'; ++p) {
            for (uint32_t t = 0; t < 3 && !found; ++t) {
                uint32_t i = 0;
                while (tags[t][i] && p + i < end && p[i] == tags[t][i]) ++i;
                if (!tags[t][i]) found = p;
            }
        }
        *at = p < end && *p ? p + 1 : p;
        if (!found || (time && time <= *last)) continue;
        if (time) *last = time;
        *text = found;
        return (uint32_t)(p - found);
    }
    return 0;
}
/* What the port's alternate mode owner is told, each with the port's number. The DSP sends no further report until the last one is acknowledged
 * or about 30 s have passed, and refuses a number over 3: port | 0x80, sent up to v631, is only Linux's own name for the client. With it the
 * second choice of a Switch 2, two lanes, was reported when the console had long given up. */
#define DPIN_PORT 1u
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
/* A report of an empty plug: no lanes and no orientation. Our own reconnects give the same one, so the caller asks when the last of those was. */
static inline int dpin_empty(uint32_t report) {return !dpin_lanes(report) && ((report >> 8) & 0xff) > 1;}
/* PS8822: mode register 0x01 and hot plug register 0x02. */
#define DPIN_MUX_MODE 0x01u
#define DPIN_MUX_HPD 0x02u
static inline uint8_t dpin_mux_mode(unsigned lanes, unsigned flip) {
    return (uint8_t)((lanes == 4 ? 0x80u : lanes == 2 ? 0xc0u : 0x40u) | (flip ? 0x20u : 0));
}
static inline uint8_t dpin_mux_hpd(int high) {return high ? 0xc0 : 0x80;}
#endif
