/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The Switch 2 controller without hardware (usb/Pad2.h), against what the author's controllers and console said to each other. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usb/Pad2.h"

static size_t bytes(const char *hex, uint8_t *out)
{
    size_t n = 0;
    unsigned v;
    int used;
    while (sscanf(hex, " %2x%n", &v, &used) == 1) { out[n++] = (uint8_t)v; hex += used; }
    return n;
}
static void ask(struct pad2 *p, const char *question, const char *answer)
{
    uint8_t q[64], a[96];
    const size_t n = bytes(question, q), m = bytes(answer, a);
    pad2_question(p, q, n);
    if (p->reply_bytes != m || memcmp(p->reply, a, m)) {
        printf("%s\n wanted %s\n got   ", question, answer);
        for (unsigned i = 0; i < p->reply_bytes; i++) printf(" %02x", p->reply[i]);
        printf("\n");
        assert(0);
    }
}
int main(void)
{
    static struct pad2 p;
    uint8_t key[16], text[16], out[16], want[16], r[PAD2_BYTES], s[8], reply[64], in[PAD2_INPUT_BYTES], kind;
    size_t n;
    /* FIPS 197, appendix B */
    bytes("2b7e151628aed2a6abf7158809cf4f3c", key); bytes("3243f6a8885a308d313198a2e0370734", text); bytes("3925841d02dc09fbdc118597196a0b32", want);
    pad2_aes(key, text, out);
    assert(!memcmp(out, want, 16));

    pad2_begin(&p, PAD2_JOYCON_R);
    assert(!p.started);
    ask(&p, "03 91 00 0d 00 08 00 00 01 00 11 22 33 44 55 66", "03 01 00 0d 00 f8 00 00 01 00 00 00");
    assert(p.started);
    ask(&p, "07 91 00 01 00 00 00 00", "07 01 00 01 00 f8 00 00 00");
    ask(&p, "16 91 00 01 00 00 00 00", "16 01 00 01 00 f8 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00");
    ask(&p, "15 91 00 01 00 0e 00 00 00 02 11 22 33 44 55 66 10 22 33 44 55 66", "15 01 00 01 00 f8 00 00 01 04 01 11 4e 58 55 e2 9a");
    /* two pairings with made-up numbers, the answers from openssl (recorded ones agree with it, but hold real keys) */
    ask(&p, "15 91 00 04 00 11 00 00 00 10 11 12 13 14 15 16 17 18 19 1a 1b 1c 1d 1e 1f", "15 01 00 04 00 f8 00 00 01 5c f6 ee 79 2c df 05 e1 ba 2b 63 25 c4 1a 5f 10");
    ask(&p, "15 91 00 02 00 11 00 00 00 a0 a1 a2 a3 a4 a5 a6 a7 a8 a9 aa ab ac ad ae af", "15 01 00 02 00 f8 00 00 01 d8 48 d5 0b b7 e7 29 3d 2e f0 09 91 bf 3d 85 89");
    ask(&p, "15 91 00 04 00 11 00 00 00 0b 30 55 7a 9f c4 e9 0e 33 58 7d a2 c7 ec 11 36", "15 01 00 04 00 f8 00 00 01 5c f6 ee 79 2c df 05 e1 ba 2b 63 25 c4 1a 5f 10");
    ask(&p, "15 91 00 02 00 11 00 00 00 05 60 bb 16 71 cc 27 82 dd 38 93 ee 49 a4 ff 5a", "15 01 00 02 00 f8 00 00 01 11 06 04 8d 63 5a 82 a6 7a 7f c5 d1 c6 e7 30 50");
    ask(&p, "15 91 00 03 00 01 00 00 00", "15 01 00 03 00 f8 00 00 01");
    ask(&p, "09 91 00 07 00 08 00 00 00 00 00 00 00 00 00 00", "09 01 00 07 00 f8 00 00");
    ask(&p, "0c 91 00 02 00 04 00 00 37 00 00 00", "0c 01 00 02 00 f8 00 00 00 00 00 00");
    ask(&p, "02 91 00 04 00 08 00 00 10 7e 00 00 40 30 01 00", "02 01 00 04 00 f8 00 00 10 00 00 00 40 30 01 00 00 00 c8 41 00 00 00 00 00 00 00 00 00 00 00 00");
    ask(&p, "02 91 00 04 00 08 00 00 20 7e 00 00 60 30 01 00", "02 01 00 04 00 f8 00 00 20 00 00 00 60 30 01 00 55 09 00 00 ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff ff");
    ask(&p, "11 91 00 03 00 00 00 00", "11 01 00 03 00 f8 00 00 01 c0 03 00 00 e7 d0 1c 3b 79 22 a0 3a 0a e8 9c 42 58 a0 0b 42 0a e8 9c 41 58 a0 0b 41");
    ask(&p, "10 91 00 01 00 00 00 00", "10 01 00 01 00 f8 00 00 02 09 00 01 0c 00 00 00 ff ff ff ff");
    ask(&p, "01 91 00 0c 00 00 00 00", "01 01 00 0c 00 f8 00 00 61 12 50 10");
    assert(p.unknown == 0);

    /* the longest answer; a memory read never goes beyond it */
    bytes("02 91 00 04 00 08 00 00", r); bytes("ff 7e 00 00 80 30 01 00", r + 8);
    pad2_question(&p, r, 16);
    assert(p.reply_bytes == PAD2_REPLY_MAX && p.reply[8] == 64 && p.reply[16] == 2);
    /* the middle and the travel of the stick, as the console unpacks them */
    assert((p.reply[16 + 0x28] | (p.reply[16 + 0x29] & 15) << 8) == 0x800 && (p.reply[16 + 0x29] >> 4 | p.reply[16 + 0x2a] << 4) == 0x800);
    assert((p.reply[16 + 0x2b] | (p.reply[16 + 0x2c] & 15) << 8) == 0x600 && (p.reply[16 + 0x2c] >> 4 | p.reply[16 + 0x2d] << 4) == 0x600);

    /* the mouse only once it is asked for, all of it, however much it is */
    memset(in, 0, sizeof in);
    in[0] = 3; in[1] = PAD2_JOYCON_R; in[2] = 0x12; in[4] = 0x41;
    in[9] = 0x00; in[10] = 0x08; in[11] = 0xff; in[12] = 0x0f;
    in[13] = 0xf0; in[14] = 0x7f; in[15] = 0xfe; in[16] = 0xff;
    assert(!pad2_take(&p.in, in, &kind) && kind == PAD2_JOYCON_R);
    pad2_input_report(&p, 4, r);
    assert(r[0] == 8 && r[1] == 4 && r[2] == 0x23 && r[3] == 0x12 && r[4] == 0x41 && r[9] == 0x30 && r[14] == 0xff && !r[10] && !r[11]);
    assert((r[6] | (r[7] & 15) << 8) == 0x800 && (r[7] >> 4 | r[8] << 4) == 0xfff);
    ask(&p, "0c 91 00 04 00 04 00 00 37 00 00 00", "0c 01 00 04 00 f8 00 00 00 00 00 00");
    pad2_take(&p.in, in, &kind); pad2_take(&p.in, in, &kind);
    pad2_input_report(&p, 4, r);
    /* on its rail: the pose with the largest part third, as in a recording of a real one in use as a mouse */
    assert(r[16] == 30 && r[20] == 0x0c && r[21] == 3 && r[17] == 3 && r[18] == 0x30 && !r[19] && !r[47]);
    assert(r[9] == 0x38 && r[14] == 0x17 && r[10] == 0xff && r[11] == 0x7f && r[12] == 0xfc && r[13] == 0xff);
    pad2_input_report(&p, 4, r);
    assert((r[10] | r[11] << 8) == 0x7fe1 && !r[12] && !r[13]);
    /* the clock keeps time: 1000 ms are 800 ticks. 8 s after the last movement and button it lies flat, without the mouse */
    { unsigned at = p.tick; for (unsigned i = 0; i < 250; i++) pad2_input_report(&p, 4, r); assert(((p.tick - at) & 0xfff) == 800); }
    p.in.buttons[0] = p.in.buttons[2] = 0;
    for (unsigned i = 0; i < 1999; i++) pad2_input_report(&p, 4, r);
    assert(r[14] == 0x17 && r[21] == 3);
    pad2_input_report(&p, 4, r); assert(r[14] == 0xff && r[21] == 0 && r[16] == 30);
    in[1] = 4;
    assert(pad2_take(&p.in, in, &kind) < 0);

    /* a question over two packets is answered once; noise not at all */
    memset(r, 0, sizeof r); bytes("02 91 00 05 00 48 00 00", r);
    pad2_question(&p, r, 64); assert(p.reply_bytes == 8);
    memset(r, 0x91, sizeof r);
    pad2_question(&p, r, 16); assert(!p.reply_bytes);
    pad2_question(&p, r, 5); assert(!p.reply_bytes);
    ask(&p, "11 91 00 01 00 00 00 00", "11 01 00 01 00 f8 00 00 01 00 00 00");
    ask(&p, "0b 91 00 07 00 04 00 00 00 00 00 00", "0b 01 00 07 00 f8 00 00");
    ask(&p, "13 91 00 03 00 00 00 00", "13 01 00 03 00 f8 00 00 01 00 00 00 6a 6a 00 00");
    assert(!p.unknown);
    ask(&p, "7f 91 00 01 00 00 00 00", "7f 01 00 01 00 f8 00 00");
    ask(&p, "0d 91 00 01 00 00 00 00", "0d 04 00 01 00 f8 00 00");         /* no new firmware, please */
    assert(p.unknown == 2 && p.asked[24] == 0x0d && p.asked[25] == 1);

    pad2_begin(&p, PAD2_PRO);
    ask(&p, "10 91 00 01 00 00 00 00", "10 01 00 01 00 f8 00 00 02 09 00 02 0c 00 00 00 00 09 00 00");
    ask(&p, "18 91 00 01 00 00 00 00", "18 01 00 01 00 f8 00 00 00 00 40 f0 00 00 60 00");
    p.in.buttons[0] = 0xff; p.in.buttons[1] = 0x81; p.in.buttons[2] = 0xff; p.in.stick[1] = 0xabc;
    pad2_input_report(&p, 5, r);
    assert(r[0] == 9 && r[3] == 0xff && r[4] == 0x81 && r[5] == 0x1f && r[6] == 0 && r[7] == 0xc8 && r[8] == 0xab && r[12] == 0x30 && !r[13]);

    /* the GameCube controller: its triggers at rest as its memory says, and all the way */
    pad2_begin(&p, PAD2_GC);
    ask(&p, "10 91 00 01 00 00 00 00", "10 01 00 01 00 f8 00 00 02 09 00 03 0c 00 00 00 ff ff ff ff");
    ask(&p, "02 91 00 04 00 08 00 00 02 7e 00 00 40 31 01 00", "02 01 00 04 00 f8 00 00 02 00 00 00 40 31 01 00 1e 1e");
    ask(&p, "02 91 00 04 00 08 00 00 10 7e 00 00 d6 30 01 00", "02 01 00 04 00 f8 00 00 10 00 00 00 d6 30 01 00 ff ff ff 18 83 31 18 83 31 5f f4 45 5f f4 45 0a");
    ask(&p, "03 91 00 0a 00 04 00 00 0a 00 00 00", "03 01 00 0a 00 f8 00 00");
    assert(!p.unknown && p.report == 10);
    memset(in, 0, sizeof in); in[0] = 3; in[1] = PAD2_GC; in[2] = 0x20; in[18] = 0xff;
    assert(!pad2_take(&p.in, in, &kind) && kind == PAD2_GC);
    pad2_input_report(&p, 4, r);
    assert(r[0] == 10 && r[3] == 0x20 && r[13] == 0x1e && r[14] == 0xe9 && !r[15]);
    bytes("c002000000001000", s);
    assert(pad2_setup(PAD2_GC, s, reply, &n) && n == 16 && reply[10] == 0x13);

    /* endpoint 0 */
    bytes("c003000000004000", s);
    assert(pad2_setup(PAD2_JOYCON_R, s, reply, &n) && n == 64 && reply[0] == 1 && reply[18] == 0x7e && reply[20] == 0x66 && reply[25] == 0x32);
    bytes("c002000000001000", s);
    assert(pad2_setup(PAD2_PRO, s, reply, &n) && n == 16 && reply[0] == 2 && reply[10] == 0x12);
    bytes("4004760200000000", s);
    assert(pad2_setup(PAD2_PRO, s, reply, &n) && !n);
    bytes("8006000100001200", s);
    assert(!pad2_setup(PAD2_PRO, s, reply, &n));
    for (unsigned k = 1; k <= 4; k++) {
        const uint8_t *d = pad2_descriptor(k, 2, 0, reply, &n), *h;
        size_t at = 0, m;
        assert(n == (k == PAD2_PRO ? 252u : 64u) && d[2] == n && d[4] == (k == PAD2_PRO ? 5 : 2));
        while (at < n) { assert(d[at]); at += d[at]; }
        assert(at == n);
        h = pad2_hid_report(k == PAD2_PRO_MUTE ? PAD2_PRO : k, &m);
        assert(d[9 + 9 + 7] == m && h[0] == 5 && h[m - 1] == 0xc0);
        for (unsigned i = 0; i <= 6; i++) assert(pad2_descriptor(k, 3, i, reply, &n) && n >= 4 && n <= 64);
        assert(!pad2_descriptor(k, 3, 7, reply, &n) && !pad2_descriptor(k, 6, 0, reply, &n));
    }
    puts("PASS: Switch 2 controller: questions, pairing, reports");
    return 0;
}
