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
/* The model: a clock controller that answers only with its bus clocks on, roots that need their source running, branches that need the power
 * domain, and an I2C bus with one bridge at 0x43. */
static uint32_t gcc[0x30000 / 4], cc[0x20000 / 4], cci[0x1000 / 4];
static unsigned bad, writes, loaded[2]; static uint32_t queue[2][8];
static uint8_t regs[256], pointer, answer[16]; static unsigned have, at; static int absent, dead_pll;
static int pll(uint32_t base) {return cc[base / 4] >> 31 && cc[base / 4] & 1;}
static uint32_t rd(void *x, unsigned w, uint32_t o) {
    (void)x;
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
    memset(&p, 0, sizeof p); uint8_t none[17] = {0};
    lt7911_parse(none, none, &p); assert(!p.fps100);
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
    assert(!dpin_is_input(0x44));                                   /* the glasses' port */
    assert(dpin_lanes(dpin_report(0x23, 1, 2)) == 4 && dpin_lanes(dpin_report(0x65, 0, 2)) == 4);   /* C, E */
    assert(dpin_lanes(dpin_report(0x24, 0, 3)) == 2 && dpin_lanes(dpin_report(0xe4, 0, 3)) == 2);   /* D, with and without hot plug bits */
    assert(dpin_flip(dpin_report(0x23, 1, 2), 0) == 1 && dpin_flip(dpin_report(0x20, 2, 0), 1) == 1);
    assert(dpin_mux_mode(0, 0) == 0x40 && dpin_mux_mode(0, 1) == 0x60);
    assert(dpin_mux_mode(4, 0) == 0x80 && dpin_mux_mode(2, 1) == 0xe0);
    assert(dpin_mux_hpd(0) == 0x80 && dpin_mux_hpd(1) == 0xc0);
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
