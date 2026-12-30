#!/usr/bin/env python3
"""Host checks of the DisplayPort input: the USB-C rules (package/AxrpuckDpInLink.h), and the camera block's power-up and I2C controller
(package/NiobeCamera.h) against a register model that refuses what the hardware would not forgive."""
import subprocess
import tempfile
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
TEST = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "AxrpuckDpInLink.h"
#include "NiobeCamera.h"
#include "NiobeCameraReceiver.h"
/* The model: a clock controller that answers only with its bus clocks on, roots that need their source running, branches that need the power
 * domain, and an I2C bus with one bridge at 0x43. */
static uint32_t gcc[0x30000 / 4], cc[0x20000 / 4], cci[0x1000 / 4];
static unsigned bad, writes, loaded[2]; static uint32_t queue[2][8];
static uint8_t regs[256], pointer, answer[16]; static unsigned have, at; static int absent, dead_pll;
static int pll(uint32_t base) {return cc[base / 4] >> 31 && cc[base / 4] & 1;}
static uint32_t phy[0x2000 / 4], lite[0x4000 / 4]; static int stuck;
static uint32_t rd(void *x, unsigned w, uint32_t o) {
    (void)x;
    if (w >= NIOBE_CAM_PHY && !(cc[NC_CSIPHY0 / 4] & cc[NC_LITE_AHB / 4] & 1)) {bad++; return 0;}
    if (w == NIOBE_CAM_PHY) return phy[o / 4];
    if (w == NIOBE_CAM_LITE) return lite[o / 4];
    if (w == NIOBE_CAM_GCC) return gcc[o / 4];
    if (!(gcc[NC_GCC_AHB / 4] & gcc[NC_GCC_XO / 4] & 1)) {bad++; return 0;}
    if (w == NIOBE_CAM_CC) return cc[o / 4];
    if (cc[NC_CCI0 / 4] != 1) bad++;                                   /* the controller without its clock hangs the bus */
    if (o == NC_CCI_DATA) {uint32_t v = 0; for (unsigned i = 0; i < 4; ++i) v |= (uint32_t)(at < have ? answer[at++] : 0) << 8 * i; return v;}
    if (o == NC_CCI_LEVEL) return (have + 3) / 4;
    if (o == NC_CCI_Q0 + 4) return loaded[0];
    if (o == NC_CCI_Q1 + 4) return loaded[1];
    return cci[o / 4];
}
static void run(unsigned q) {
    const uint8_t *b = (const uint8_t *)&queue[q][1];
    const unsigned n = b[0] >> 4;
    if (absent || (queue[q][0] >> 4) != 0x43) {cci[NC_CCI_IRQ / 4] |= 1u << (27 + q); loaded[q] = 0; return;}
    if (q) {
        if ((b[0] & 15) != 10) bad++;
        answer[0] = 0x87; for (unsigned i = 0; i < n; ++i) answer[1 + i] = regs[(uint8_t)(pointer + i)];
        have = n + 1; at = 0; cci[NC_CCI_IRQ / 4] |= 1;
    } else {
        if ((b[0] & 15) != 9 || queue[0][loaded[0] - 1] != 0x108) bad++;
        pointer = b[1]; if (n == 2) regs[b[1]] = b[2];
        cci[NC_CCI_IRQ / 4] |= 1u << 4;
    }
    loaded[q] = 0;
}
static void wr(void *x, unsigned w, uint32_t o, uint32_t v) {
    (void)x; writes++;
    if (w >= NIOBE_CAM_PHY && !(cc[NC_CSIPHY0 / 4] & cc[NC_LITE_AHB / 4] & 1)) {bad++; return;}
    if (w == NIOBE_CAM_PHY) {if (o < 0x1000 && phy[NR_PHY_RESET / 4] != 1) bad++; phy[o / 4] = v; return;}      /* lanes only in reset */
    if (w == NIOBE_CAM_LITE) {
        if (o == NR_CSID_RST && !stuck) lite[NR_CSID_TOP / 4] |= 1;
        for (uint32_t g = 0; g < 4; ++g) {static const uint32_t s[] = {NR_CSID_TOP, NR_CSID_DONE, NR_CSID_RX, NR_CSID_RDI0}; if (o == s[g] + 8) {lite[s[g] / 4] &= ~v; return;}}
        lite[o / 4] = v; return;
    }
    if (w == NIOBE_CAM_GCC) {gcc[o / 4] = v; return;}
    if (!(gcc[NC_GCC_AHB / 4] & gcc[NC_GCC_XO / 4] & 1)) {bad++; return;}
    if (w == NIOBE_CAM_CC) {
        cc[o / 4] = v;
        if (o == NC_TITAN_GDSC) cc[o / 4 + 1] = v & 1 ? 1u << 15 : 1u << 16;
        for (uint32_t p = NC_PLL0; p <= NC_PLL5; p += NC_PLL5)
            if (o == p + NC_PLL_OPMODE && v == 1 && !dead_pll) {
                if (cc[(p + NC_PLL_L) / 4] != 0x4444003e || cc[(p + NC_PLL_ALPHA) / 4] != 0x8000 || !(cc[p / 4] & 4)) bad++;
                cc[p / 4] |= 1u << 31;
            }
        static const uint32_t roots[] = {NC_SLOW_AHB_RCG, NC_FAST_AHB_RCG, NC_CPHY_RX_RCG, NC_CCI0_RCG, NC_AXI_RT_RCG, NC_LITE_RCG, NC_LITE_CSID_RCG, NC_PHYTIMER_RCG};
        for (unsigned i = 0; i < 8; ++i) if (o == roots[i] && v & 1) {
            const uint32_t s = cc[o / 4 + 1] >> 8 & 7;
            if (!pll(s == 5 ? NC_PLL5 : NC_PLL0) || !(v & 2)) bad++;
            cc[o / 4] &= ~1u;
        }
        for (unsigned i = 0; i < NIOBE_CAMERA_BRANCHES; ++i)
            if (o == kNiobeCameraBranches[i] && v & 1 && !(cc[NC_TITAN_GDSC / 4 + 1] & 1u << 16)) bad++;
        return;
    }
    if (cc[NC_CCI0 / 4] != 1) bad++;
    if (o == NC_CCI_RESET) {cci[NC_CCI_IRQ / 4] |= 1u << 24; loaded[0] = loaded[1] = 0;}
    else if (o == NC_CCI_IRQ_CLEAR) cci[NC_CCI_IRQ / 4] &= ~v;
    else if (o == NC_CCI_Q0 + 0x10) queue[0][loaded[0]++] = v;
    else if (o == NC_CCI_Q1 + 0x10) queue[1][loaded[1]++] = v;
    else if (o == NC_CCI_START) run(v >> 1);
    else if (o != NC_CCI_IRQ_GLOBAL) cci[o / 4] = v;
}
static void wait(void *x, unsigned us) {(void)x; (void)us;}
static void camera(void) {
    const struct niobe_camera_io io = {0, rd, wr, wait};
    struct niobe_camera c = {&io, false, 0, 0, 0};
    cc[NC_TITAN_GDSC / 4] = 1;
    assert(niobe_camera_on(&c) && c.on && !bad && !c.refused);
    assert(cc[NC_CCI0_RCG / 4 + 1] == 0x21f && cc[NC_LITE_RCG / 4 + 1] == 0x505 && cc[NC_LITE_CSID_RCG / 4 + 1] == 0x105);
    const unsigned before = writes;
    assert(niobe_camera_on(&c) && writes == before);                   /* once */
    assert(niobe_cci_init(&c) && cci[NC_CCI_SCL / 4] == 0x260038);
    /* 1920x1080 at 60 Hz: 148500 kHz of 2200x1125 */
    static const uint8_t info[17] = {1, 0x02, 0x44, 0x14, 0x08, 0x98, 0x04, 0x65, 0x07, 0x80, 0x04, 0x38, 0, 48, 0, 0, 0}, format[3] = {9, 0, 2};
    memcpy(regs + LT7911_INFO, info, 17); memcpy(regs + LT7911_FORMAT, format, 3);
    uint8_t got[17], kind[3]; struct lt7911_picture p;
    assert(!niobe_cci_read(&c, 0x43, 0x84, got, 12) && !niobe_cci_read(&c, 0x43, 0x90, got + 12, 5) && !niobe_cci_read(&c, 0x43, 0xa0, kind, 3));
    assert(!memcmp(got, info, 17) && !memcmp(kind, format, 3));
    lt7911_parse(got, kind, &p);
    assert(p.width == 1920 && p.height == 1080 && p.htotal == 2200 && p.vtotal == 1125 && p.fps100 == 6000 && p.audio_khz == 48 && p.audio == 2 && !p.format);
    const uint8_t two[2] = {0xb0, 1};
    assert(!niobe_cci_write(&c, 0x43, two, 2) && regs[0xb0] == 1);
    assert(niobe_cci_read(&c, 0x43, 0, got, 13) == NC_CCI_LENGTH);
    assert(niobe_cci_write(&c, 0x44, two, 2) & 1u << 27);              /* nobody there */
    assert(!niobe_cci_read(&c, 0x43, 0xa0, kind, 3) && !bad && !c.refused);
    struct lt7911_picture q = p; q.clock -= 2; q.audio_khz = 48; q.event = 3; assert(lt7911_shows(&p) && lt7911_same(&p, &q));
    q.clock += 2000; assert(!lt7911_same(&p, &q)); q = p; q.format = 1; assert(!lt7911_same(&p, &q));
    q = p; q.width = q.height = 0; assert(!lt7911_shows(&q));
    memset(&p, 0, sizeof p); uint8_t none[17] = {0};
    lt7911_parse(none, none, &p); assert(!p.fps100 && !lt7911_shows(&p));
    /* The receiver: 1920x1080 at 72 Hz, the bridge's 178.2 MHz of 16 bits over four lanes. */
    assert(niobe_receiver_settle(712800) == 31 && !niobe_receiver_start(&c, 0x10000080, 4147200, 712800) && !niobe_receiver_start(&c, 0x10000000, 0, 1) && !niobe_receiver_start(&c, 0x110000000, 4147200, 712800));
    assert(niobe_receiver_start(&c, 0x10000000, 4147200, 712800) && !bad && !c.refused);
    assert(phy[NR_PHY_RESET / 4] == 2 && phy[NR_PHY_LANES / 4] == 0xd5 && phy[0xe00 / 4] == 0x80 && phy[0xc00 / 4] == 0x8e && phy[0x408 / 4] == 31 && !phy[0x40c / 4]);
    assert(lite[NR_WM / 4] == 0x10001 && lite[NR_WM_ADDRESS / 4] == 0x10000000 && lite[NR_WM_FRAME / 4] == 4147200 && lite[NR_RDI_CFG0 / 4] == 0x801ef000);
    assert(lite[NR_CSID_RX_CFG0 / 4] == 0x132103 && lite[NR_RDI_CTRL / 4] == 1);
    lite[NR_CSID_DONE / 4] = 2; lite[NR_CSID_RDI0 / 4] = NR_RDI_UPDATED;
    struct niobe_receiver_events e = niobe_receiver_poll(&c);
    assert(e.done == 2 && e.path == NR_RDI_UPDATED && !lite[NR_CSID_DONE / 4]);
    e = niobe_receiver_poll(&c); assert(!e.done && !e.path && !e.rx);
    niobe_receiver_target(&c, 0x10400000); assert(lite[NR_WM_ADDRESS / 4] == 0x10400000 && lite[NR_CSID_UPDATE / 4] == 0x100010);
    niobe_receiver_stop(&c); assert(!lite[NR_WM / 4] && !lite[NR_RDI_CTRL / 4] && phy[NR_PHY_RESET / 4] == 1 && !bad && !c.refused);
    stuck = 1; lite[NR_CSID_TOP / 4] = 0; assert(!niobe_receiver_start(&c, 0x10000000, 4147200, 712800) && !strcmp(c.step, "receiver reset"));
    assert(!niobe_receiver_known(NIOBE_CAM_LITE, 0x1738) && !niobe_receiver_known(NIOBE_CAM_PHY, 0x40) && !niobe_receiver_known(NIOBE_CAM_PHY, 0x200) && !niobe_receiver_known(NIOBE_CAM_PHY, 0x1200));
    /* A PLL that does not lock: says which, and touches nothing behind it. */
    memset(gcc, 0, sizeof gcc); memset(cc, 0, sizeof cc); dead_pll = 1;
    struct niobe_camera d = {&io, false, 0, 0, 0};
    assert(!niobe_camera_on(&d) && !d.on && !strcmp(d.step, "PLL lock") && !cc[NC_CCI0 / 4] && !bad);
    assert(!niobe_camera_known(NIOBE_CAM_CC, 0x8) && !niobe_camera_known(NIOBE_CAM_CC, 0x1000) && !niobe_camera_known(NIOBE_CAM_CC, 0x5040));
    assert(!niobe_camera_known(NIOBE_CAM_CCI, 0x200) && !niobe_camera_known(NIOBE_CAM_GCC, 0) && !niobe_camera_known(7, 0));
}
int main(void) {
    /* The port's idle report, as logged on this board: 01 00 01 00 00 00 01 ff 20 00. */
    const uint32_t idle = dpin_report(0x20, 0, 1);
    assert(dpin_is_input(0x20) && !dpin_lanes(idle));
    assert(dpin_empty(dpin_report(0x20, 2, 0)) && !dpin_empty(dpin_report(0x20, 0, 1)) && !dpin_empty(dpin_report(0x23, 2, 2)));   /* v638's log */
    assert(!dpin_is_input(0x44));                                   /* the glasses' port */
    assert(dpin_lanes(dpin_report(0x23, 1, 2)) == 4 && dpin_lanes(dpin_report(0x65, 0, 2)) == 4);   /* C, E */
    assert(dpin_lanes(dpin_report(0x24, 0, 3)) == 2 && dpin_lanes(dpin_report(0xe4, 0, 3)) == 2);   /* D, with and without hot plug bits */
    assert(dpin_flip(dpin_report(0x23, 1, 2), 0) == 1 && dpin_flip(dpin_report(0x20, 2, 0), 1) == 1);
    assert(dpin_mux_mode(0, 0) == 0x40 && dpin_mux_mode(0, 1) == 0x60);
    assert(dpin_mux_mode(4, 0) == 0x80 && dpin_mux_mode(2, 1) == 0xe0);
    assert(dpin_mux_hpd(0) == 0x80 && dpin_mux_hpd(1) == 0xc0);
    /* The commands: a computer's port is never told about docks, a console's is, first, and is told again when the input goes. */
    static const struct {int on; unsigned source, last; uint8_t want[8];} orders[] = {
        {1, DPIN_COMPUTER, DPIN_COMPUTER, {0xf4, 1, 0xf5, 0}}, {0, DPIN_COMPUTER, DPIN_COMPUTER, {0xf4, 0, 0xf5, 0}},
        {1, DPIN_SWITCH2, DPIN_COMPUTER, {0xf3, 5, 0xf4, 1, 0xf5, 0}}, {1, DPIN_SWITCH1, DPIN_COMPUTER, {0xf3, 3, 0xf4, 1, 0xf5, 0}},
        {1, DPIN_COMPUTER, DPIN_SWITCH2, {0xf3, 0, 0xf4, 1, 0xf5, 0}}, {0, DPIN_COMPUTER, DPIN_SWITCH2, {0xf3, 0, 0xf4, 0, 0xf5, 0}},
        {0, DPIN_SWITCH2, DPIN_SWITCH2, {0xf3, 0, 0xf4, 0, 0xf5, 0}}};
    for (unsigned i = 0; i < sizeof orders / sizeof *orders; ++i) {
        uint32_t word = dpin_commands(orders[i].on, orders[i].source, orders[i].last), bit; uint8_t got[8] = {0}; unsigned n = 0;
        while ((bit = dpin_command(word, got + n, got + n + 1))) {word &= ~bit; n += 2; assert(n <= 6);}
        assert(!memcmp(got, orders[i].want, 8) && !(word & DPIN_SEND_ANY) && (word & DPIN_ON) == (uint32_t)orders[i].on);
    }
    /* Who it is, by what the port said on 2026-12-29: the Mac feeds the puck, the console lets itself be fed. */
    const uint32_t known = DPIN_PORT_KNOWN, mac = known | 1u << 13 | 1u << 5 | 8 | 3, console = mac | 16, plain = known | 1u << 5 | 8 | 4;
    assert(dpin_source(DPIN_COMPUTER, mac, 99999) == DPIN_COMPUTER && dpin_source(DPIN_COMPUTER, plain | 16, 99999) == DPIN_COMPUTER);
    assert(dpin_source(DPIN_COMPUTER, console, 7999) == DPIN_COMPUTER && dpin_source(DPIN_COMPUTER, console, 8000) == DPIN_SWITCH2);
    assert(dpin_fed(console) && !dpin_fed(mac) && !dpin_fed(plain | 16) && !dpin_fed(console & ~known) && !dpin_fed(console & ~8u));
    assert(dpin_source(DPIN_SWITCH2, console, 99999) == DPIN_SWITCH2 && dpin_source(DPIN_SWITCH2, known, 4000) == DPIN_SWITCH2);
    assert(dpin_source(DPIN_SWITCH2, known, 5000) == DPIN_COMPUTER && dpin_source(DPIN_SWITCH2, 0, 99999) == DPIN_SWITCH2);
    /* The port manager's log: only lines about the input, each once. */
    static const char text[] = "0x0000000000000010:Info: f: battery 5\n0x00000000000000A1:Info: pe_x: [DPFIX] one=1\r\n0xa0:[DPFIX] old\n0xb0:Info: g: VDM:DP: x\n0xb2:PAN cut";
    const char *at = text, *line = 0; uint64_t last = 0;
    assert(dpin_log_line(&at, text + sizeof text, &last, &line) == 13 && !memcmp(line, "[DPFIX] one=1", 13) && last == 0xa1);
    assert(dpin_log_line(&at, text + sizeof text, &last, &line) == 9 && !memcmp(line, "VDM:DP: x", 9) && last == 0xb0);
    assert(dpin_log_line(&at, text + sizeof text, &last, &line) == 7 && !memcmp(line, "PAN cut", 7) && last == 0xb2);
    assert(!dpin_log_line(&at, text + sizeof text, &last, &line));
    at = text;
    assert(!dpin_log_line(&at, text + sizeof text, &last, &line));
    /* What the DSP takes: a port's number, no flag. */
    assert(DPIN_PORT == 1 && DPIN_PAN_ACK == 0x11 && DPIN_ATTENTION == 0x13);
    camera();
    puts("check-dpin-host: ok");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as folder:
    source = Path(folder) / 'dpin.c'
    source.write_text(TEST)
    subprocess.run(['clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', f'-I{DEVICE / "package"}', str(source), '-o',
                    str(Path(folder) / 'dpin')], check=True)
    subprocess.run([str(Path(folder) / 'dpin')], check=True)
