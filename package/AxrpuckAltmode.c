/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The USB-C alternate mode client of the audio DSP's PMIC GLINK service (channel "PMIC_RTR_ADSP_APPS"). The USB-C port manager runs
 * in the DSP's charger_pd protection domain. It negotiates DisplayPort alternate mode with the sink by itself. The application
 * processor asks for notifications once (ALTMODE_PAN_EN) and acknowledges each one (ALTMODE_PAN_ACK with the port). Every
 * notification carries the port, the plug orientation, the mux state (USB only, DP 4 lanes, USB + DP) and, for the DisplayPort SVID,
 * the pin assignment, HPD level and HPD IRQ. The redriver orientation, the PHY mode and the DP controller's hot plug all follow from
 * that.
 *
 * The message layout is that of Linux drivers/soc/qcom/pmic_glink_altmode.c (a reference only): a 12-byte header {owner, type,
 * opcode}, owner 32780 (USBC_PAN), type 1 (request/response). A request is USBC_CMD_WRITE_REQ (0x15) {cmd, arg, reserved}, and the DSP
 * answers with the same opcode. A notification is USBC_NOTIFY_IND (0x16) with the SVID in opcode bits 31:16 and a 32-byte body: port,
 * orientation, mux, reserved, vid (le16), svid (le16), 8 bytes of extended data (DP: pin_assignment bits 5:0, hpd_state bit 6,
 * hpd_irq bit 7), reserved. Older firmware sends USBC_SC8180X_NOTIFY_IND (0x13) with one packed word instead.
 *
 * Everything runs in the DSP thread's callbacks (AxrpuckAdsp.cpp): the state is recorded and any answer is queued with
 * axrpuck_adsp_send, so nothing here waits. axrpuck_altmode_report prints what changed (console printf reaches the USB log). */
#include <stddef.h>
#include <stdint.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckBattery.h"
#include "AxrpuckDpInLink.h"

extern int printf(const char *, ...);
extern uint64_t mach_absolute_time(void);
extern void absolutetime_to_nanoseconds(uint64_t, uint64_t *);
extern void nanoseconds_to_absolutetime(uint64_t, uint64_t *);
extern int PE_parse_boot_argn(const char *, void *, int);

#define OWNER_USBC_PAN 32780u
#define TYPE_REQ_RESP 1u
#define USBC_SC8180X_NOTIFY_IND 0x13u
#define USBC_CMD_WRITE_REQ 0x15u
#define USBC_NOTIFY_IND 0x16u
#define ALTMODE_PAN_EN 0x10u
#define ALTMODE_PAN_ACK 0x11u
#define DP_SVID 0xff01u

/* The UCSI client (boot-arg ucsi=1) on the same channel: Linux drivers/usb/typec/ucsi/ucsi_glink.c (a reference only). The DSP is the
 * UCSI PPM; we play a minimal OPM. A write carries the 48-byte UCSI data structure (VERSION 0, CCI 4, CONTROL 8, MESSAGE_IN 16,
 * MESSAGE_OUT 32) plus a reserved word, a read request is the bare header and its answer the structure plus a return code, and
 * the PPM signals with UC_UCSI_USBC_NOTIFY_IND {cci, receiver, reserved}. Android's port 0 (the DP-out port) went USB-attach, then
 * DP alternate mode, only with its UCSI stack running; without one the DSP attached the sink and reported nothing. */
#define OWNER_UC 32779u
#define UC_READ_BUF_REQ 0x11u
#define UC_WRITE_BUF_REQ 0x12u
#define UC_NOTIFY_IND 0x13u
#define UCSI_PPM_RESET 0x01u
#define UCSI_CONNECTOR_RESET 0x03u
#define UCSI_ACK_CC_CI 0x04u
#define UCSI_SET_NOTIFICATION_ENABLE 0x05u
#define UCSI_GET_CONNECTOR_STATUS 0x12u
#define CCI_RESET_COMPLETE (1u << 27)
#define CCI_BUSY (1u << 28)
#define CCI_ACK_COMPLETE (1u << 29)
#define CCI_ERROR (1u << 30)
#define CCI_COMMAND_COMPLETE (1u << 31)
#define UCSI_GET_CAPABILITY 0x06u
/* The OPM's script, Linux ucsi_init's order: each step is a command, answered by the PPM's write ack; then we read the CCI
 * (READ_BUF) until the step's completion bit, and acknowledge a command completion with ACK_CC_CI before the next step. */
enum {UC_OFF, UC_COMMAND, UC_ACK, UC_IDLE};
static int gUcsi, gUcState, gUcStep, gUcReads;
static uint8_t gUcCommand, gUcArg;
/* The DisplayPort input (AxrpuckDpIn.cpp) on connector 2: dpin_commands(). */
static volatile uint32_t gUcLook;                                       /* that port's status is wanted, change or not */
static volatile uint32_t gUcDpIn, gUcPort;                               /* and that port's status: dpin_source() */
static uint32_t gUcPending, gUcNotifies, gUcChanged;                     /* connectors: status to read; change not acknowledged */
static volatile uint32_t gUcResetPort0;                                 /* axrpuck_port0_reset asked for it */
static uint64_t gUcReadAt;                                              /* a paced CCI read is due then (0: none) */
static int gUcVersionShown;

/* [0] channel ups, [1] messages in, [2] messages of other owners, [3] write acks, [4] notifications, [5] PAN_EN sent, [6] PAN_ACK
 * sent, [7] sends refused, [8] last port, [9] orientation, [10] mux, [11] svid, [12] DP byte (pin | hpd << 6 | irq << 7),
 * [13] the last 0x13 word, [14] the last other owner, [15] its opcode */
volatile int32_t native_altmode_stats[16];
/* the last notification's bytes in hex */
char native_altmode_text[72];

static AxrpuckAdspChannel *gChannel;
static int gUp, gEnabled, gChanged;
static uint64_t gEnableSentAt;
/* Boot-arg altmode-delay=N: send the first ALTMODE_PAN_EN N seconds after the channel comes up (-1: never). Both adsp=2 boots lost
 * the data port's USB link right after the DSP acknowledged PAN_EN; the delay separates the DSP's start from the enable. */
static int32_t gDelaySeconds;
static uint64_t gUpAt, gBeatAt;
static int32_t gReported[16];

static uint32_t le32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static void put32(uint8_t *p, uint32_t v) {p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);}

static void request(uint32_t cmd, uint32_t arg)
{
    uint8_t m[24] = {0};
    put32(m + 0, OWNER_USBC_PAN);
    put32(m + 4, TYPE_REQ_RESP);
    put32(m + 8, USBC_CMD_WRITE_REQ);
    put32(m + 12, cmd);
    put32(m + 16, arg);
    if (axrpuck_adsp_send(gChannel, m, sizeof m)) {native_altmode_stats[7]++; return;}
    if (cmd == ALTMODE_PAN_EN) {native_altmode_stats[5]++; gEnableSentAt = mach_absolute_time();}
    else native_altmode_stats[6]++;
}

static void ucsi_send(const uint8_t control[8])
{
    uint8_t m[12 + 48 + 4] = {0};
    put32(m + 0, OWNER_UC);
    put32(m + 4, TYPE_REQ_RESP);
    put32(m + 8, UC_WRITE_BUF_REQ);
    for (unsigned i = 0; i < 8; ++i) m[12 + 8 + i] = control[i];
    if (axrpuck_adsp_send(gChannel, m, sizeof m)) printf("axrpuck ucsi: command %#x refused by the queue\n", control[0]);
}
static void ucsi_command(uint8_t command, uint8_t b2, uint8_t b3)
{
    const uint8_t control[8] = {command, 0, b2, b3, 0, 0, 0, 0};
    ucsi_send(control);
}
static void ucsi_read(void)
{
    uint8_t m[12] = {0};
    put32(m + 0, OWNER_UC);
    put32(m + 4, TYPE_REQ_RESP);
    put32(m + 8, UC_READ_BUF_REQ);
    (void)axrpuck_adsp_send(gChannel, m, sizeof m);
}
static void ucsi_issue(uint8_t command, uint8_t arg)
{
    gUcCommand = command;
    gUcArg = arg;
    gUcReads = 0;
    gUcState = UC_COMMAND;
    if (command == UCSI_SET_NOTIFICATION_ENABLE) ucsi_command(command, 0xe7, 0xdb);  /* Linux UCSI_ENABLE_NTFY_ALL, bits 31:16 */
    else ucsi_command(command, arg, 0);
}
/* The next command once the PPM is idle: the init script, then a connector status for each connector change. */
static void ucsi_next(void)
{
    if (gUcState != UC_IDLE) return;
    if (gUcStep >= 3 && __atomic_exchange_n(&gUcResetPort0, 0u, __ATOMIC_ACQ_REL)) {
        /* Connector 1 is port 0, the display port. Never connector 2: that is the debug cable. Bit 23: a hard reset, as Linux's
         * ucsi_reset_connector asks for one. */
        printf("axrpuck ucsi: resetting the display port's connector\n");
        ucsi_issue(UCSI_CONNECTOR_RESET, 0x80u | 1u);
        return;
    }
    if (gUcStep >= 3) {
        uint8_t command = 0, argument = 0;
        const uint32_t sent = dpin_command(__atomic_load_n(&gUcDpIn, __ATOMIC_ACQUIRE), &command, &argument);
        if (sent) {
            __atomic_fetch_and(&gUcDpIn, ~sent, __ATOMIC_ACQ_REL);
            gUcCommand = command;
            gUcArg = DPIN_CONNECTOR;
            gUcReads = 0;
            gUcState = UC_COMMAND;
            printf("axrpuck ucsi: DisplayPort input: %s %#x\n", sent == DPIN_SEND_SOURCE ? "source only" : sent == DPIN_SEND_OFFER ? "offer" : "reconnect",
                   argument);
            ucsi_command(gUcCommand, DPIN_CONNECTOR, argument);
            return;
        }
    }
    if (gUcStep >= 3 && __atomic_exchange_n(&gUcLook, 0u, __ATOMIC_ACQ_REL)) gUcPending |= 1u << DPIN_CONNECTOR;
    switch (gUcStep++) {
    case 0: ucsi_issue(UCSI_SET_NOTIFICATION_ENABLE, 0); return;
    case 1: ucsi_issue(UCSI_GET_CAPABILITY, 0); return;
    case 2: gUcPending |= 6u; break;                                    /* both connectors' status once */
    default: gUcStep = 3; break;
    }
    for (unsigned c = 1; c < 32; ++c) {
        if (!(gUcPending & (1u << c))) continue;
        gUcPending &= ~(1u << c);
        ucsi_issue(UCSI_GET_CONNECTOR_STATUS, (uint8_t)c);
        return;
    }
}
/* A CCI from a read (with the data structure) or from a notification. */
static void ucsi_cci(uint32_t cci, const uint8_t *structure)
{
    const uint32_t connector = (cci >> 1) & 0x7fu;
    if (connector && connector < 32) {gUcPending |= 1u << connector; gUcChanged |= 1u << connector;}
    if (gUcState == UC_COMMAND && (cci & CCI_RESET_COMPLETE) && gUcCommand == UCSI_PPM_RESET) {
        printf("axrpuck ucsi: reset complete\n");
        gUcState = UC_IDLE;
    } else if (gUcState == UC_COMMAND && (cci & (CCI_COMMAND_COMPLETE | CCI_ERROR)) && gUcCommand != UCSI_PPM_RESET) {
        static const char digits[] = "0123456789abcdef";
        char hex[2 * 16 + 1] = "";
        /* The data port while the input is on: its status, for which a notification is not enough. */
        const int port = gUcCommand == UCSI_GET_CONNECTOR_STATUS && gUcArg == DPIN_CONNECTOR && (gUcDpIn & DPIN_ON) && !(cci & CCI_ERROR);
        if (port && !structure) {ucsi_read(); return;}
        if (port) {
            const uint8_t *in = structure + 16;
            const unsigned flags = (unsigned)(in[2] | in[3] << 8);
            __atomic_store_n(&gUcPort, flags | DPIN_PORT_KNOWN, __ATOMIC_RELEASE);
            static uint32_t shown[2];
            const uint32_t change = (uint32_t)(in[0] | in[1] << 8), request = le32(in + 4);
            if (change || shown[0] != flags || shown[1] != request)
                printf("axrpuck ucsi: data port: change %#x, %s, power %s mode %u, partner flags %#x type %u, request %#x\n", (unsigned)change,
                       flags & 8 ? "connected" : "free", flags & 16 ? "out" : "in", flags & 7, (flags >> 5) & 0xff, flags >> 13, request);
            shown[0] = flags;
            shown[1] = request;
        }
        if (structure) {
            for (unsigned i = 0; i < 16; ++i) {
                hex[2 * i] = digits[structure[16 + i] >> 4];
                hex[2 * i + 1] = digits[structure[16 + i] & 15];
            }
            hex[32] = 0;
        }
        if (gUcNotifies < 64 || (cci & CCI_ERROR) || gUcCommand == UCSI_CONNECTOR_RESET || gUcCommand >= DPIN_UCSI_SOURCEONLY)
            printf("axrpuck ucsi: command %#x/%u cci %#x%s message_in %s\n", gUcCommand, gUcArg, cci, cci & CCI_ERROR ? " ERROR" : "", hex);
        if ((cci & CCI_ERROR) && gUcCommand == DPIN_UCSI_ENABLE) __atomic_fetch_and(&gUcDpIn, ~DPIN_SEND_RECONNECT, __ATOMIC_ACQ_REL);
        gUcState = UC_ACK;
        gUcReads = 0;
        /* Command complete, and the connector's change once its status has been read. */
        const uint32_t read = gUcCommand == UCSI_GET_CONNECTOR_STATUS ? gUcChanged & (1u << (gUcArg & 31u)) : 0;
        gUcChanged &= ~read;
        gUcPending &= ~read;
        ucsi_command(UCSI_ACK_CC_CI, read ? 0x3 : 0x2, 0);
        return;
    } else if (gUcState == UC_ACK && (cci & CCI_ACK_COMPLETE)) {
        gUcState = UC_IDLE;
    } else if (!structure) {
        if (gUcNotifies < 64) printf("axrpuck ucsi: notify cci %#x state %d\n", cci, gUcState);
        if (gUcState == UC_COMMAND || gUcState == UC_ACK) ucsi_read();
        return;
    } else if (gUcState == UC_COMMAND || gUcState == UC_ACK) {
        /* Not complete yet: read again in 20 ms, for up to 5 s (Linux ucsi_reset_ppm). */
        if (++gUcReads < 250) {
            uint64_t delay = 0;
            nanoseconds_to_absolutetime(20000000ull, &delay);
            gUcReadAt = mach_absolute_time() + delay;
        }
        else printf("axrpuck ucsi: command %#x gave up, cci %#x state %d\n", gUcCommand, cci, gUcState);
        return;
    }
    ucsi_next();
}
static void ucsi_receive(const uint8_t *data, uint32_t length, uint32_t opcode)
{
    if (opcode == UC_NOTIFY_IND && length >= 16) {
        gUcNotifies++;
        ucsi_cci(le32(data + 12), NULL);
    } else if (opcode == UC_READ_BUF_REQ && length >= 12 + 48) {
        if (!gUcVersionShown) {
            gUcVersionShown = 1;
            printf("axrpuck ucsi: PPM version %#x, first cci %#x, return %#x\n", (unsigned)(data[12] | data[13] << 8),
                   le32(data + 12 + 4), length >= 12 + 48 + 4 ? le32(data + 12 + 48) : 0xffffffffu);
        }
        ucsi_cci(le32(data + 12 + 4), data + 12);
    } else if (opcode == UC_WRITE_BUF_REQ) {
        if (length >= 16 && le32(data + 12)) printf("axrpuck ucsi: write answered %#x\n", le32(data + 12));
        if (gUcState == UC_COMMAND || gUcState == UC_ACK) ucsi_read();
    } else {
        printf("axrpuck ucsi: opcode %#x length %u\n", opcode, length);
    }
}

static void hexdump(const uint8_t *data, uint32_t length)
{
    static const char digits[] = "0123456789abcdef";
    unsigned at = 0;
    for (uint32_t i = 0; i < length && at + 3 < sizeof native_altmode_text; ++i) {
        native_altmode_text[at++] = digits[data[i] >> 4];
        native_altmode_text[at++] = digits[data[i] & 15];
    }
    native_altmode_text[at] = 0;
}

static void state(void *context, int up)
{
    (void)context;
    gUp = up;
    gEnabled = 0;
    if (up) {
        native_altmode_stats[0]++;
        gUpAt = gBeatAt = mach_absolute_time();
        if (!gDelaySeconds) request(ALTMODE_PAN_EN, 0);
        if (gUcsi) {
            gUcStep = 0;
            gUcPending = 0;
            ucsi_issue(UCSI_PPM_RESET, 0);
            printf("axrpuck ucsi: PPM_RESET sent\n");
        }
    } else gUcState = UC_OFF;
    axrpuck_battery_link(gChannel, up);
    gChanged = 1;
}

/* Any thread: a message about the input to the port manager (DPIN_PAN_ACK, DPIN_ATTENTION); the offer and the reconnect after it. */
void axrpuck_altmode_dpin(uint32_t command, uint32_t port) {if (gUp) request(command, port);}
void axrpuck_altmode_dpin_offer(int on, unsigned source, unsigned last) {
    __atomic_store_n(&gUcPort, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gUcDpIn, dpin_commands(on, source, last), __ATOMIC_RELEASE);
}
uint32_t axrpuck_altmode_dpin_port(void) {return __atomic_load_n(&gUcPort, __ATOMIC_ACQUIRE);}

/* The port manager's log, only read and only while the input waits for a picture. */
static AxrpuckAdspChannel *gLogChannel;
static volatile uint32_t gLogUp, gLogAsked;
static uint64_t gLogLast;
static uint32_t gLogReplies;
static void log_state(void *context, int up) {(void)context; gLogAsked = 0; gLogUp = (uint32_t)up; printf("axrpuck port log: channel %s\n", up ? "up" : "down");}
static void log_receive(void *context, const uint8_t *data, uint32_t length)
{
    (void)context;
    gLogAsked = 0;
    if (length <= 12 || le32(data) != DPIN_LOG_OWNER || le32(data + 8) != DPIN_LOG_READ) return;
    const char *at = (const char *)data + 12, *const end = (const char *)data + length, *text = NULL;
    if (gLogReplies++ == 0) printf("axrpuck port log: first reply, %u bytes, %s\n", length, *at ? "with text" : "empty");
    for (uint32_t n; (n = dpin_log_line(&at, end, &gLogLast, &text));) {
        char line[128];
        uint32_t i = 0;
        for (; i < n && i + 1 < sizeof line; ++i) line[i] = text[i] >= ' ' && text[i] < 127 ? text[i] : '.';
        line[i] = 0;
        printf("axrpuck port log: %llu %s\n", gLogLast, line);
    }
}
void axrpuck_altmode_dpin_look(void)
{
    static uint32_t calls;
    if (++calls % 10 == 0) __atomic_store_n(&gUcLook, 1u, __ATOMIC_RELEASE);
    if (!gLogUp || (gLogAsked && ++gLogAsked < 50)) return;
    uint8_t m[16] = {0};
    put32(m + 0, DPIN_LOG_OWNER);
    put32(m + 4, TYPE_REQ_RESP);
    put32(m + 8, DPIN_LOG_READ);
    put32(m + 12, DPIN_LOG_BYTES);
    gLogAsked = !axrpuck_adsp_send(gLogChannel, m, sizeof m);
}

void axrpuck_port0_reset(void) {__atomic_store_n(&gUcResetPort0, 1u, __ATOMIC_RELEASE);}

volatile int32_t axrpuck_dp_state = -1;
volatile uint32_t axrpuck_dp_events;
volatile uint32_t axrpuck_dp_drops;

static void receive(void *context, const uint8_t *data, uint32_t length)
{
    (void)context;
    native_altmode_stats[1]++;
    if (length < 12) return;
    const uint32_t owner = le32(data), opcode = le32(data + 8);
    if (owner == OWNER_UC && gUcsi) {
        ucsi_receive(data, length, opcode);
        return;
    }
    if (owner == AXRPUCK_BATTERY_OWNER) {
        axrpuck_battery_receive(data, length);
        return;
    }
    if (owner != OWNER_USBC_PAN) {
        native_altmode_stats[2]++;
        native_altmode_stats[14] = (int32_t)owner;
        native_altmode_stats[15] = (int32_t)opcode;
        return;
    }
    switch (opcode & 0xff) {
    case USBC_CMD_WRITE_REQ:
        native_altmode_stats[3]++;
        gEnabled = 1;
        break;
    case USBC_NOTIFY_IND:
        native_altmode_stats[4]++;
        hexdump(data + 12, length - 12);
        if (length >= 32) {
            native_altmode_stats[8] = data[12];
            native_altmode_stats[9] = data[13];
            native_altmode_stats[10] = data[14];
            native_altmode_stats[11] = (int32_t)(opcode >> 16);
            native_altmode_stats[12] = (opcode >> 16) == DP_SVID ? data[20] : -1;
            /* A DP-in transaction (the DP receiver bridge on the other port; the charger firmware sets bit 5 of the DP byte) is
             * acknowledged for port | 0x80, Linux altmode-glink.c DP_IN_CLIENT_INDEX. Acknowledging the bare port left the DSP
             * reporting nothing more, not even the DP-out port's own attach. */
            if (data[12] != 1 || (opcode >> 16) != DP_SVID || !axrpuck_dpin_report(data[20], data[13], data[14]))
                request(ALTMODE_PAN_ACK, (uint32_t)data[12] | ((data[20] >> 5) & 1u ? 0x80u : 0u));
            /* The DP-out port: AxrpuckDp.cpp follows it (HPD, pin assignment, orientation). */
            if (data[12] == 0 && (opcode >> 16) == DP_SVID && !((data[20] >> 5) & 1u)) {
                axrpuck_dp_state = (int32_t)((uint32_t)data[20] | (uint32_t)data[13] << 8 | (uint32_t)data[14] << 16);
                if (!(data[20] & 0x40u)) axrpuck_dp_drops++;
                axrpuck_dp_events++;
                uint64_t ns = 0;
                absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
                printf("axrpuck altmode: port 0 dp %#x, event %u, drops %u, at %llu ms\n", data[20], axrpuck_dp_events, axrpuck_dp_drops,
                       ns / 1000000ull);
            }
        }
        break;
    case USBC_SC8180X_NOTIFY_IND:
        native_altmode_stats[4]++;
        hexdump(data + 12, length - 12);
        if (length >= 16) {
            const uint32_t word = le32(data + 12);
            native_altmode_stats[13] = (int32_t)word;
            request(ALTMODE_PAN_ACK, word & 0xff);
        }
        break;
    default:
        native_altmode_stats[14] = (int32_t)owner;
        native_altmode_stats[15] = (int32_t)opcode;
        break;
    }
    gChanged = 1;
}

void axrpuck_altmode_start(void)
{
    static const AxrpuckAdspClient client = {state, receive};
    native_altmode_stats[8] = native_altmode_stats[9] = native_altmode_stats[10] = native_altmode_stats[12] = -1;
    if (!PE_parse_boot_argn("altmode-delay", &gDelaySeconds, sizeof gDelaySeconds)) gDelaySeconds = 0;
    if (!PE_parse_boot_argn("ucsi", &gUcsi, sizeof gUcsi)) gUcsi = 0;
    if (gDelaySeconds) printf("axrpuck altmode: PAN_EN %s%d s after channel up\n", gDelaySeconds < 0 ? "never; " : "", gDelaySeconds);
    gChannel = axrpuck_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 4, 0, &client, NULL);
    static const AxrpuckAdspClient logs = {log_state, log_receive};
    if (gUcsi) gLogChannel = axrpuck_adsp_channel("PMIC_LOGS_ADSP_APPS", 12 + DPIN_LOG_BYTES + 52, 2, 0, &logs, NULL);
    axrpuck_battery_start();
    printf("axrpuck altmode: channel %s\n", gChannel ? "registered" : "refused");
}

void axrpuck_altmode_report(void)
{
    axrpuck_battery_tick();
    if (gUcReadAt && mach_absolute_time() >= gUcReadAt) {
        gUcReadAt = 0;
        ucsi_read();
    }
    /* A connector change reported while idle: its status is read and acknowledged here, at most once a second (the PPM reports nothing
     * more about a change nobody acknowledged). A reset of the display port goes the same way. */
    if (gUp && gUcsi && gUcState == UC_IDLE && gUcStep >= 2 && (gUcPending || gUcLook || __atomic_load_n(&gUcResetPort0, __ATOMIC_ACQUIRE) ||
        (__atomic_load_n(&gUcDpIn, __ATOMIC_ACQUIRE) & DPIN_SEND_ANY))) {
        static uint64_t last;
        uint64_t since = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - last, &since);
        if (since >= 1000000000ull) {
            last = mach_absolute_time();
            ucsi_next();
        }
    }
    /* The charger domain may come up after the channel: ask again every 5 s until the DSP answers the enable (Linux waits for the
     * domain's service-registry "up" instead). */
    if (gUp && !gEnableSentAt && gDelaySeconds) {
        uint64_t ns = 0, beat = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - gUpAt, &ns);
        absolutetime_to_nanoseconds(mach_absolute_time() - gBeatAt, &beat);
        if (gDelaySeconds > 0 && ns >= (uint64_t)gDelaySeconds * 1000000000ull) {
            printf("axrpuck altmode: sending PAN_EN %llu ms after channel up\n", ns / 1000000ull);
            request(ALTMODE_PAN_EN, 0);
        } else if (beat >= 10000000000ull) {
            gBeatAt = mach_absolute_time();
            printf("axrpuck altmode: holding PAN_EN, DSP up %llu s\n", ns / 1000000000ull);
        }
    }
    if (gUp && !gEnabled && gEnableSentAt) {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time() - gEnableSentAt, &ns);
        if (ns > 5000000000ull && native_altmode_stats[5] < 24) request(ALTMODE_PAN_EN, 0);
    }
    if (!gChanged) return;
    gChanged = 0;
    int same = 1;
    for (unsigned i = 0; i < 16; ++i) same &= gReported[i] == native_altmode_stats[i];
    if (same) return;
    volatile int32_t *s = native_altmode_stats;
    printf("axrpuck altmode: up %d enabled %d in %d other %d (owner %d op %#x) acks %d notify %d en %d ack %d refused %d; port %d "
           "orientation %d mux %d svid %#x dp %#x word %#x [%s]\n",
           gUp, gEnabled, s[1], s[2], s[14], (unsigned)s[15], s[3], s[4], s[5], s[6], s[7], s[8], s[9], s[10], (unsigned)s[11],
           (unsigned)s[12], (unsigned)s[13], native_altmode_text);
    for (unsigned i = 0; i < 16; ++i) gReported[i] = native_altmode_stats[i];
}
