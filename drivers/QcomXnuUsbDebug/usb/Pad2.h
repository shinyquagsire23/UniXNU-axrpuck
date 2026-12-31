/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* A Switch 2 controller as a USB device: descriptors, answers and reports, without any hardware. For a console whose picture this device shows,
 * played from here. One device, no hub: either the right Joy-Con 2, whose optical sensor makes it a mouse, or the Pro Controller 2.
 *
 * Interface 0 is HID (EP1 IN and OUT, 64 bytes), interface 1 a pair of bulk endpoints (EP2) on which the console asks and the controller answers:
 * 8 bytes of header (command, 0x91 for a question or 1 for an answer, 0 for USB, subcommand, 0, length or 0xf8, 0, 0) and the data.
 * The answers are those of the author's own controllers, recorded between them and a console
 * (https://gist.github.com/shinyquagsire23/66f006b46c56216acbaac6c1e2279b64); names and layouts agree with
 * https://github.com/ndeadly/switch2_controller_research. Serial numbers, addresses and calibration are made up: sticks from 0x200 to 0xe00 around
 * 0x800, no drift. No vibration and no NFC, and of the motion only two poses at rest: the console takes a Joy-Con for a mouse only
 * while it lies on its rail.
 *
 * The two motion samples in pad2_motion() are from libjoycon2 (https://github.com/bmmund/libjoycon2), under the MIT License:
 * Copyright (c) 2026 Braden Mund
 * Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions: The above copyright notice
 * and this permission notice shall be included in all copies or substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF
 * ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO
 * EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE. */
#ifndef PAD2_H
#define PAD2_H
#include <stddef.h>
#include <stdint.h>

enum { PAD2_NONE = 0, PAD2_JOYCON_R = 1, PAD2_PRO = 2, PAD2_GC = 3, PAD2_PRO_MUTE = 4 /* for pad2_descriptor: the Pro Controller without its sound */ };
enum { PAD2_BYTES = 64, PAD2_REPLY_MAX = 80, PAD2_INPUT_BYTES = 19 };
/* What the player does. buttons as in the controllers' own reports, right half, left half, middle:
 *   0: B 1, A 2, Y 4, X 8, R 0x10, ZR 0x20, Plus 0x40, right stick 0x80
 *   1: Down 1, Right 2, Left 4, Up 8, L 0x10, ZL 0x20, Minus 0x40, left stick 0x80
 *   2: Home 1, Capture 2, GR 4, GL 8, C 0x10; SR 0x40 and SL 0x80 of the Joy-Con
 * The GameCube controller's L and R are the clicks at the end of its triggers, its Z is ZR.
 * sticks: left x, y, right x, y, 0 to 4095, up and right are more. The Joy-Con has only the right half. dx, dy: counts of the mouse since last time.
 * trigger: left, right, 0 to 255, of the GameCube controller. */
#define PAD2_TRIGGER 0x1eu                                              /* a trigger let go; 0xe9 is all the way */
#define PAD2_REST 8000u                                                 /* ms */
struct pad2_input { uint8_t buttons[3], trigger[2]; uint16_t stick[4]; int32_t dx, dy; };
struct pad2 {
    uint8_t headset;                                                    /* 0 none; bits: 1 there, 2 a microphone, 4 ears */
    uint8_t kind, started, features, report, counter, swallow, reply_bytes;
    uint8_t key[16], reply[PAD2_REPLY_MAX], asked[26]; /* asked: how the last question began, and the last unknown one, for a log */
    uint8_t tick_left;                                                  /* of the motion's clock, 0.25 ms */
    uint16_t tick, rest;
    uint32_t questions, unknown, reports;
    struct pad2_input in;
};

/* Room for kernel code is short, and nothing here is hot. */
#if defined(__clang__)
#define PAD2_FN static __attribute__((unused, noinline, minsize))
#else
#define PAD2_FN static inline
#endif
PAD2_FN void pad2_copy(void *to, const void *from, size_t n)
{
    volatile uint8_t *t = to;
    const uint8_t *f = from;
    while (n--) *t++ = *f++;
}
PAD2_FN void pad2_fill(void *to, uint8_t v, size_t n) { volatile uint8_t *t = to; while (n--) *t++ = v; }

#define PAD2_REPORT_HEAD(id) \
    5, 1, 9, 5, 0xa1, 1, 0x85, 5, 5, 0xff, 9, 1, 0x15, 0, 0x26, 0xff, 0, 0x95, 0x3f, 0x75, 8, 0x81, 2, 0x85, id, 9, 1, 0x95, 2, 0x81, 2
#define PAD2_REPORT_TAIL(rest, out) \
    0xc0, 5, 0xff, 9, 2, 0x26, 0xff, 0, 0x95, rest, 0x75, 8, 0x81, 2, 0x85, out, 9, 1, 0x95, 0x3f, 0x91, 2, 0xc0
static const uint8_t pad2_hid_joycon[] = {
    PAD2_REPORT_HEAD(8), 5, 9, 0x19, 1, 0x29, 16, 0x25, 1, 0x95, 16, 0x75, 1, 0x81, 2, 5, 0xff, 9, 1, 0x26, 0xff, 0, 0x95, 1, 0x75, 8, 0x81, 2,
    5, 1, 9, 1, 0xa1, 0, 9, 0x30, 9, 0x31, 0x26, 0xff, 0x0f, 0x95, 2, 0x75, 12, 0x81, 2, PAD2_REPORT_TAIL(0x37, 1)};
static const uint8_t pad2_hid_pro[] = {
    PAD2_REPORT_HEAD(9), 5, 9, 0x19, 1, 0x29, 21, 0x25, 1, 0x95, 21, 0x75, 1, 0x81, 2, 0x95, 1, 0x75, 3, 0x81, 3,
    5, 1, 9, 1, 0xa1, 0, 9, 0x30, 9, 0x31, 9, 0x33, 9, 0x35, 0x26, 0xff, 0x0f, 0x95, 4, 0x75, 12, 0x81, 2, PAD2_REPORT_TAIL(0x34, 2)};
static const uint8_t pad2_hid_gc[] = {
    PAD2_REPORT_HEAD(10), 5, 9, 0x19, 1, 0x29, 21, 0x25, 1, 0x95, 21, 0x75, 1, 0x81, 2, 0x95, 1, 0x75, 3, 0x81, 3,
    5, 1, 9, 1, 0xa1, 0, 9, 0x30, 9, 0x31, 9, 0x33, 9, 0x35, 0x26, 0xff, 0x0f, 0x95, 4, 0x75, 12, 0x81, 2, PAD2_REPORT_TAIL(0x34, 3)};
#define PAD2_CONFIG(report) { \
    9, 2, 64, 0, 2, 1, 4, 0x40 | 0x80, 250, \
    9, 4, 0, 0, 2, 3, 0, 0, 5, \
    9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(report), 0, \
    7, 5, 0x81, 3, 64, 0, 4, 7, 5, 0x01, 3, 64, 0, 4, \
    9, 4, 1, 0, 2, 0xff, 0, 0, 6, \
    7, 5, 0x02, 2, 64, 0, 0, 7, 5, 0x82, 2, 64, 0, 0}
static const uint8_t pad2_config_joycon[] = PAD2_CONFIG(pad2_hid_joycon), pad2_config_pro[] = PAD2_CONFIG(pad2_hid_pro), pad2_config_gc[] = PAD2_CONFIG(pad2_hid_gc);
_Static_assert(sizeof(pad2_config_joycon) == 64, "configuration length");
_Static_assert(sizeof(pad2_hid_joycon) < 256 && sizeof(pad2_hid_pro) < 256, "report descriptor lengths");
/* The Pro Controller's socket for a headset: USB Audio 1.0, interfaces 2 to 4, both ways 48 kHz, 16 bit, two channels, though the microphone is one. */
#define PAD2_STREAM(interface, terminal, endpoint) \
    9, 4, interface, 0, 0, 1, 2, 0, 0, 9, 4, interface, 1, 1, 1, 2, 0, 0, \
    7, 0x24, 1, terminal, 0, 1, 0, 11, 0x24, 2, 1, 2, 2, 16, 1, 0x80, 0xbb, 0, \
    7, 5, endpoint, 0x0d, 192, 0, 1, 7, 0x25, 1, 0, 0, 0, 0
static const uint8_t pad2_config_pro_sound[] = {
    9, 2, 252, 0, 5, 1, 4, 0x40 | 0x80, 250,
    9, 4, 0, 0, 2, 3, 0, 0, 5,
    9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(pad2_hid_pro), 0,
    7, 5, 0x81, 3, 64, 0, 4, 7, 5, 0x01, 3, 64, 0, 4,
    9, 4, 1, 0, 2, 0xff, 0, 0, 6,
    7, 5, 0x02, 2, 64, 0, 0, 7, 5, 0x82, 2, 64, 0, 0,
    8, 0x0b, 2, 3, 1, 1, 0, 0,
    9, 4, 2, 0, 0, 1, 1, 0, 0,
    10, 0x24, 1, 0, 1, 71, 0, 2, 3, 4,
    12, 0x24, 2, 1, 1, 1, 0, 2, 3, 0, 0, 0, 10, 0x24, 6, 2, 1, 1, 3, 0, 0, 0, 9, 0x24, 3, 3, 2, 3, 0, 2, 0,
    12, 0x24, 2, 4, 1, 2, 0, 1, 0, 0, 0, 0, 9, 0x24, 6, 5, 4, 1, 3, 0, 0, 9, 0x24, 3, 6, 1, 1, 0, 5, 0,
    PAD2_STREAM(3, 1, 0x03), PAD2_STREAM(4, 6, 0x83)};
_Static_assert(sizeof(pad2_config_pro_sound) == 252, "configuration length");
#define PAD2_DEVICE(product) {18, 1, 0, 2, 0xef, 2, 1, 64, 0x7e, 5, product, 0x20, 0, 1, 1, 2, 3, 1}
static const uint8_t pad2_device_joycon[] = PAD2_DEVICE(0x66), pad2_device_pro[] = PAD2_DEVICE(0x69), pad2_device_gc[] = PAD2_DEVICE(0x73);

/* Standard descriptors. scratch takes a string (64 bytes). */
PAD2_FN const uint8_t *pad2_descriptor(unsigned kind, unsigned type, unsigned index, uint8_t scratch[64], size_t *n)
{
    static const char *const text[] = {0, "Nintendo", 0, "00", "Config_0", "If_Hid", 0};
    static const uint8_t language[] = {4, 3, 9, 4};
    const char *s;
    size_t i;
    *n = 0;
    if (type == 2 && !index && kind == PAD2_PRO) { *n = 252; return pad2_config_pro_sound; }
    if (kind == PAD2_PRO_MUTE) kind = PAD2_PRO;
    if (type == 1 && !index) { *n = 18; return kind == PAD2_GC ? pad2_device_gc : kind == PAD2_PRO ? pad2_device_pro : pad2_device_joycon; }
    if (type == 2 && !index) { *n = 64; return kind == PAD2_GC ? pad2_config_gc : kind == PAD2_PRO ? pad2_config_pro : pad2_config_joycon; }
    if (type != 3 || index > 6) return 0;
    if (!index) { *n = 4; return language; }
    s = index == 2 || index == 6 ? kind == PAD2_GC ? "Nintendo GameCube Controller" : kind == PAD2_PRO ? "Switch 2 Pro Controller" : "Joy-Con 2 (R)" : text[index];
    for (i = 0; s[i] && i < 31; i++) { scratch[2 + 2 * i] = (uint8_t)s[i]; scratch[3 + 2 * i] = 0; }
    scratch[0] = (uint8_t)(2 + 2 * i); scratch[1] = 3;
    *n = scratch[0];
    return scratch;
}
PAD2_FN const uint8_t *pad2_hid_report(unsigned kind, size_t *n)
{
    if (kind == PAD2_GC) { *n = sizeof(pad2_hid_gc); return pad2_hid_gc; }
    *n = kind == PAD2_PRO ? sizeof(pad2_hid_pro) : sizeof(pad2_hid_joycon);
    return kind == PAD2_PRO ? pad2_hid_pro : pad2_hid_joycon;
}

/* The address by which a console knows a controller, last byte first: a made-up, locally administered one, and a different one for each kind. */
PAD2_FN void pad2_address(unsigned kind, uint8_t out[6])
{
    static const uint8_t a[6] = {0x10, 0x4e, 0x58, 0x55, 0xe2, 0x9a};
    pad2_copy(out, a, 6);
    out[0] = (uint8_t)(out[0] + kind);
}
/* The controller's memory, as far as a console reads it: factory data, the rest is empty (0xff). */
PAD2_FN uint8_t pad2_memory(unsigned kind, uint32_t at)
{
    static const uint8_t head[] = {1, 0, 'H', 'P', 'K', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 0, 0, 0x7e, 5};
    static const uint8_t look_joycon[] = {0x66, 0x20, 1, 8, 2, 0x32, 0x32, 0x32, 0xaa, 0xaa, 0xaa, 0xff, 0x8c, 0x5f, 0x32, 0x32, 0x32};
    static const uint8_t look_pro[] = {0x69, 0x20, 1, 6, 1, 0x23, 0x23, 0x23, 0xa0, 0xa0, 0xa0, 0xe6, 0xe6, 0xe6, 0x32, 0x32, 0x32};
    static const uint8_t look_gc[] = {0x73, 0x20, 1, 4, 1};
    static const uint8_t stick_gc[] = {
        0xff, 0x47, 0x79, 0x94, 0xb8, 0x86, 0x6b, 0xa0, 0x00, 0x0a, 0xa0, 0x00, 0x0a, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0xff, 0xff, 0xff, 0xff, 0xff, 0xbe, 0xe3, 0x3b, 0xbe, 0xe3, 0x3b, 0x06, 0x65, 0x50, 0x06, 0x65, 0x50, 0x0a, 0xff, 0xff};
    static const uint8_t c_stick_gc[] = {0x18, 0x83, 0x31, 0x18, 0x83, 0x31, 0x5f, 0xf4, 0x45, 0x5f, 0xf4, 0x45};    /* where it differs */
    static const uint8_t triggers[] = {PAD2_TRIGGER, PAD2_TRIGGER};     /* let go */
    static const uint8_t motion1[] = {0, 0, 0xc8, 0x41, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};                      /* 25 degrees, no drift */
    static const uint8_t motion2[] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0a, 0xe8, 0x1c, 0x41};    /* 9.8 upwards */
    static const uint8_t stick_joycon[] = {
        0x02, 0xac, 0xca, 0xaa, 0x53, 0x35, 0x55, 0x93, 0x30, 0x09, 0x93, 0x30, 0x09, 0xd2, 0x20, 0x0d, 0xd2, 0x20, 0x0d, 0xcc,
        0xac, 0xd9, 0xcc, 0xac, 0xd9, 0xd4, 0x42, 0x2d, 0xd4, 0x42, 0x2d, 0x8f, 0xf4, 0x48, 0x8f, 0xf4, 0x48, 0x0f, 0xff, 0xff};
    static const uint8_t stick_pro[] = {
        0x01, 0xad, 0xd9, 0x9a, 0x55, 0x56, 0x65, 0xa0, 0x00, 0x0a, 0xa0, 0x00, 0x0a, 0xe2, 0x20, 0x0e, 0xe2, 0x20, 0x0e, 0x9a,
        0xad, 0xd9, 0x9a, 0xad, 0xd9, 0x0a, 0xa5, 0x50, 0x0a, 0xa5, 0x50, 0x2f, 0xf6, 0x62, 0x2f, 0xf6, 0x62, 0x0a, 0xff, 0xff};
    static const uint8_t travel[] = {0x00, 0x08, 0x80, 0x00, 0x06, 0x60, 0x00, 0x06, 0x60};     /* middle 0x800, 0x600 each way */
    static const uint8_t felt[] = {0x55, 9, 0, 0};
    const int gc = kind == PAD2_GC, pro = kind == PAD2_PRO;
#define PAD2_AT(from, data) if (at >= (from) && at < (from) + sizeof(data)) return (data)[at - (from)]
    PAD2_AT(0x13000u, head);
    if (gc) {
        PAD2_AT(0x13014u, look_gc); PAD2_AT(0x13080u, stick_gc); PAD2_AT(0x130d9u, c_stick_gc); PAD2_AT(0x130c0u, stick_gc);
        PAD2_AT(0x130e8u, travel); PAD2_AT(0x13140u, triggers);
    } else if (pro) { PAD2_AT(0x13014u, look_pro); } else { PAD2_AT(0x13014u, look_joycon); }
    PAD2_AT(0x13040u, motion1);
    if (!pro && !gc) { PAD2_AT(0x13060u, felt); }
    if (pro) { PAD2_AT(0x13080u, stick_pro); PAD2_AT(0x130c0u, stick_pro); PAD2_AT(0x130e8u, travel); }
    else if (!gc) { PAD2_AT(0x13080u, stick_joycon); }
    PAD2_AT(0x130a8u, travel);
    PAD2_AT(0x13100u, motion2);
#undef PAD2_AT
    return 0xff;
}
/* Requests on endpoint 0 that no other device knows. s: the setup packet. Returns 1 with the answer (or none, *n 0), 0: not one of these. */
PAD2_FN int pad2_setup(unsigned kind, const uint8_t s[8], uint8_t out[64], size_t *n)
{
    static const uint8_t version[2][10] = {{2, 9, 0, 0, 0, 0, 0x0c, 0, 0, 0}, {2, 9, 0, 0, 0, 0, 0x0c, 0, 9, 0}};    /* as in pad2_question */
    unsigned i;
    *n = 0;
    if (s[0] == 0x40 && s[1] == 4 && !s[6] && !s[7]) return 1;
    if (s[0] == 0xc0 && s[1] == 3) {
        for (i = 0; i < 64; i++) out[i] = pad2_memory(kind, 0x13000u + i);
        *n = 64; return 1;
    }
    if (s[0] == 0xc0 && s[1] == 2) {
        pad2_copy(out, version[kind == PAD2_PRO], 10);
        pad2_address(kind, out + 10);
        *n = 16; return 1;
    }
    return 0;
}

/* AES-128, one block, for the answer to the console's check of the shared key. */
PAD2_FN uint8_t pad2_times2(uint8_t x) { return (uint8_t)(x << 1 ^ (x >> 7) * 0x1b); }
PAD2_FN uint8_t pad2_times(uint8_t a, uint8_t b)
{
    uint8_t r = 0;
    for (; b; b >>= 1, a = pad2_times2(a)) if (b & 1) r ^= a;
    return r;
}
PAD2_FN uint8_t pad2_sbox(uint8_t x)
{
    uint8_t y = 1, z = x, r;
    unsigned e;
    for (e = 254; e; e >>= 1, z = pad2_times(z, z)) if (e & 1) y = pad2_times(y, z);
    if (!x) y = 0;
    r = y;
    for (e = 1; e < 5; e++) r ^= (uint8_t)(y << e | y >> (8 - e));
    return r ^ 0x63;
}
PAD2_FN void pad2_aes(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    uint8_t k[16], s[16], t[16], constant = 1;
    unsigned i, c, round;
    for (i = 0; i < 16; i++) { k[i] = key[i]; s[i] = in[i] ^ key[i]; }
    for (round = 1; round <= 10; round++) {
        for (i = 0; i < 16; i++) t[i] = pad2_sbox(s[(i + 4 * (i & 3)) & 15]);
        for (c = 0; c < 16; c += 4) {
            const uint8_t all = t[c] ^ t[c + 1] ^ t[c + 2] ^ t[c + 3], first = t[c];
            if (round < 10) for (i = 0; i < 4; i++) s[c + i] = t[c + i] ^ all ^ pad2_times2(t[c + i] ^ (i < 3 ? t[c + i + 1] : first));
            else for (i = 0; i < 4; i++) s[c + i] = t[c + i];
        }
        k[0] ^= pad2_sbox(k[13]) ^ constant; k[1] ^= pad2_sbox(k[14]); k[2] ^= pad2_sbox(k[15]); k[3] ^= pad2_sbox(k[12]);
        for (i = 4; i < 16; i++) k[i] ^= k[i - 4];
        constant = pad2_times2(constant);
        for (i = 0; i < 16; i++) s[i] ^= k[i];
    }
    for (i = 0; i < 16; i++) out[i] = s[i];
}

/* A packet of the console's on EP2. The answer is in p->reply, p->reply_bytes long; 0: none. */
PAD2_FN void pad2_question(struct pad2 *p, const uint8_t *q, size_t n)
{
    static const uint8_t half[16] = {0x5c, 0xf6, 0xee, 0x79, 0x2c, 0xdf, 0x05, 0xe1, 0xba, 0x2b, 0x63, 0x25, 0xc4, 0x1a, 0x5f, 0x10};
    /* 2.9.0, sound 0.9.0: above all known ones (1.0.22 to 2.1.4; 2.0.17 with 0.2.2). With 1.0.22 and 2.0.17 a console on 23.6.0 asked for an update. */
    static const uint8_t firmware[2][12] = {{2, 9, 0, 1, 0x0c, 0, 0, 0, 0xff, 0xff, 0xff, 0xff}, {2, 9, 0, 2, 0x0c, 0, 0, 0, 0, 9, 0, 0}};
    static const uint8_t sensor[2][29] = {
        {1, 0xc0, 3, 0, 0, 0xe7, 0xd0, 0x1c, 0x3b, 0x79, 0x22, 0xa0, 0x3a, 0x0a, 0xe8, 0x9c, 0x42, 0x58, 0xa0, 0x0b, 0x42, 0x0a, 0xe8, 0x9c, 0x41, 0x58, 0xa0, 0x0b, 0x41},
        {1, 0x20, 3, 0, 0, 0x0a, 0xe8, 0x1c, 0x3b, 0x79, 0x7d, 0x8b, 0x3a, 0x0a, 0xe8, 0x9c, 0x42, 0x58, 0xa0, 0x0b, 0x42, 0x0a, 0xe8, 0x9c, 0x41, 0x58, 0xa0, 0x0b, 0x41}};
    static const uint8_t grip[] = {1, 0, 'H', 'P', 'K', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', '0', 0, 0, 0x7e, 5, 0x68, 0x20, 1, 3, 1};
    static const uint8_t nfc[4] = {0x61, 0x12, 0x50, 0x10}, sound[8] = {0, 0, 0x40, 0xf0, 0, 0, 0x60, 0};
    static const uint8_t battery[3][4] = {{0xa5, 0x0e, 0, 0}, {0x34, 0, 0x83, 0}, {0x11, 0, 0, 0}};     /* its voltage, charging, unknown */
    const int pro = p->kind == PAD2_PRO, own = p->kind == PAD2_GC ? 10 : pro ? 9 : 8;
    uint8_t *const a = p->reply, *const d = a + 8;
    const uint8_t *const arg = q + 8;
    unsigned what, args, i, more = 0;
    p->reply_bytes = 0;
    if (p->swallow) { p->swallow = (uint8_t)(n < 64 || p->swallow <= n ? 0 : p->swallow - n); return; }        /* the rest of a long one */
    if (n < 8 || q[1] != 0x91) return;
    args = q[5];
    if (args > n - 8) { if (n == 64) p->swallow = (uint8_t)(args - (n - 8)); args = (unsigned)n - 8; }
    p->questions++;
    pad2_fill(p->asked, 0, 24);
    pad2_copy(p->asked, q, n < 24 ? n : 24);
    pad2_fill(a, 0, PAD2_REPLY_MAX);
    a[0] = q[0]; a[1] = 1; a[3] = q[3]; a[5] = 0xf8;
    what = (unsigned)q[0] << 8 | q[3];
    switch (what) {
    case 0x010c: pad2_copy(d, nfc, more = 4); break;
    case 0x0204:                                                        /* read memory: length, 0x7e, 0, 0, address */
        if (args < 8) break;
        more = arg[0] > 64 ? 64 : arg[0];
        d[0] = (uint8_t)more; pad2_copy(d + 4, arg + 4, 4);
        for (i = 0; i < more; i++) d[8 + i] = pad2_memory(p->kind, ((uint32_t)arg[6] << 16 | (uint32_t)arg[5] << 8 | arg[4]) + i);
        more += 8; break;
    case 0x030d: d[0] = 1; more = 4; p->started = 1; break;             /* reports begin */
    case 0x0303: more = 4; p->started = 1; break;
    case 0x030a: if (args && (arg[0] == 5 || arg[0] == own)) p->report = arg[0]; break;
    case 0x0701: more = 1; break;
    case 0x0801:                                                        /* the charging grip it is in: a Joy-Con has no plug of its own */
        more = 36; pad2_fill(d + 4, 0xff, 32); pad2_copy(d + 4, grip, sizeof grip); break;
    case 0x0c01:
        if (args) {
            d[4] = arg[0] & 1 ? 7 : 0; d[5] = arg[0] & 2 ? 7 : 0; d[6] = arg[0] & 4 ? pro ? 1 : 3 : 0;
            d[7] = arg[0] & 0x80 ? pro ? 1 : 3 : 0; d[8] = arg[0] & 0x10 ? pro ? 1 : 3 : 0; d[9] = arg[0] & 0x20 ? 3 : 0;
        }
        more = 12; break;
    case 0x0c04: if (args) p->features |= arg[0]; more = 4; break;
    case 0x0c05: if (args) p->features &= (uint8_t)~arg[0]; more = 4; break;
    case 0x0c03: p->features = 0; more = 4; break;
    case 0x0c02: case 0x0c06: more = 4; break;
    case 0x1001: pad2_copy(d, firmware[pro], more = 12); if (own == 10) d[3] = 3; break;
    case 0x0b03: case 0x0b04: pad2_copy(d, battery[q[3] - 3], more = 4); break;
    case 0x0b06: pad2_copy(d, battery[2], more = 4); break;
    case 0x1101: case 0x1301: d[0] = 1; more = 4; break;
    case 0x1302: d[0] = 1; d[4] = d[6] = 0xc3; d[5] = d[7] = 9; more = 8; break;        /* the mouse's sensor */
    case 0x1303: d[0] = 1; d[4] = d[5] = 0x6a; more = 8; break;
    case 0x1803: d[0] = args ? arg[0] : 7; more = 1; break;
    case 0x1103: pad2_copy(d, sensor[own != 8], more = 29); break;
    case 0x1501: d[0] = 1; d[1] = 4; d[2] = 1; pad2_address(p->kind, d + 3); more = 9; break;
    case 0x1504:                                                        /* the shared key: the two halves, exclusive or */
        if (args < 17) break;
        for (i = 0; i < 16; i++) p->key[15 - i] = arg[1 + i] ^ half[i];
        d[0] = 1; pad2_copy(d + 1, half, 16); more = 17; break;
    case 0x1502: {                                                      /* the console's check: its number, last byte first, encrypted; the answer first byte first */
        uint8_t x[16], y[16];
        if (args < 17) break;
        for (i = 0; i < 16; i++) x[15 - i] = arg[1 + i];
        pad2_aes(p->key, x, y);
        d[0] = 1;
        for (i = 0; i < 16; i++) d[1 + i] = y[i];
        more = 17; break;
    }
    case 0x1503: d[0] = 1; more = 1; break;
    case 0x1601: more = 24; break;
    case 0x1801: pad2_copy(d, sound, more = 8); break;
    case 0x0202: case 0x0205: case 0x0307: case 0x0308: case 0x0309: case 0x030c: case 0x0802: case 0x0907: case 0x0a02: case 0x0a08:
    case 0x0b07: case 0x1402: break;
    default:                                                            /* taken note of, no data */
        p->unknown++;
        p->asked[24] = q[0]; p->asked[25] = q[3];
        if (q[0] == 0x0d) a[1] = 4;                                     /* new firmware: refused, there is nothing to write it to */
        break;
    }
    p->reply_bytes = (uint8_t)(8 + more);
}

PAD2_FN int32_t pad2_sum(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); } /* wraps: nothing here may trap */
/* From the app (AxrpuckDpInView.h): kind, three bytes of buttons, four sticks and the mouse, low bytes first. The mouse adds up until it is sent. */
PAD2_FN int pad2_take(struct pad2_input *in, const uint8_t b[PAD2_INPUT_BYTES], uint8_t *kind)
{
    unsigned i;
    if (b[1] > PAD2_GC) return -1;
    *kind = b[1];
    for (i = 0; i < 3; i++) in->buttons[i] = b[2 + i];
    for (i = 0; i < 4; i++) in->stick[i] = (uint16_t)((b[5 + 2 * i] | b[6 + 2 * i] << 8) & 0xfff);
    in->trigger[0] = b[17]; in->trigger[1] = b[18];
    in->dx = pad2_sum(in->dx, (int16_t)(b[13] | b[14] << 8));
    in->dy = pad2_sum(in->dy, (int16_t)(b[15] | b[16] << 8));
    return 0;
}
PAD2_FN int32_t pad2_some(int32_t *left)
{
    const int32_t v = *left > 32767 ? 32767 : *left < -32768 ? -32768 : *left;
    *left = (int32_t)((uint32_t)*left - (uint32_t)v);
    return v;
}
/* The motion part of a Joy-Con's report: when (1.25 ms a tick, 12 bits, and how many since the last), the kind of sample, and one at rest. */
PAD2_FN void pad2_motion(struct pad2 *p, unsigned ms, int mouse, uint8_t *m)
{
    static const uint8_t pose[2][26] = {
        {0x00, 0x22, 0x61, 0xfe, 0x01, 0x10, 0xd2, 0x1b, 0x01, 0x55, 0x74, 0x80, 0x68, 0x2b, 0x77, 0x06, 0x70, 0x8f, 0xa0, 0xf3, 0x60, 0xef, 0x3f, 0x08, 0xe0, 0x03},  /* flat */
        {0x03, 0x14, 0x99, 0xa1, 0x00, 0x82, 0xf3, 0xd2, 0x01, 0xe5, 0x22, 0x6f, 0x10, 0xb8, 0xbe, 0x0f, 0x8e, 0xc8, 0x99, 0xfe, 0x9c, 0xf8, 0x56, 0xff, 0x00, 0x04}}; /* on its rail */
    unsigned quarters = (ms > 40 ? 40 : ms) * 4 + p->tick_left, ticks = quarters / 5;
    p->tick_left = (uint8_t)(quarters % 5);
    if (!ticks) { ticks = 1; p->tick_left = 0; }
    p->tick = (uint16_t)((p->tick + ticks) & 0xfff);
    m[0] = 30;
    m[1] = (uint8_t)p->tick; m[2] = (uint8_t)(p->tick >> 8 | (ticks & 15) << 4); m[3] = (uint8_t)(ticks >> 4);
    m[4] = 0x0c;
    pad2_copy(m + 5, pose[mouse != 0], 26);
}
/* The next input report. ms: since the last one, for the counter. */
PAD2_FN void pad2_input_report(struct pad2 *p, unsigned ms, uint8_t r[PAD2_BYTES])
{
    const uint8_t *const b = p->in.buttons;
    const uint16_t *const s = p->in.stick;
    const uint8_t valid = p->features & 0x20 ? 0x38 : 0x30;
    const int mouse = p->features & 0x10;
    int32_t dx = pad2_some(&p->in.dx), dy = pad2_some(&p->in.dy);
    pad2_fill(r, 0, PAD2_BYTES);
    p->counter = (uint8_t)(p->counter + (ms ? ms : 1));
    p->reports++;
    r[0] = p->kind == PAD2_GC ? 10 : p->kind == PAD2_PRO ? 9 : 8;
    r[1] = p->counter;
    r[2] = 0x23;                                                        /* on power, charging, nearly full */
#define PAD2_STICK(at, x, y) r[at] = (uint8_t)(x), r[(at) + 1] = (uint8_t)((x) >> 8 | (y) << 4), r[(at) + 2] = (uint8_t)((y) >> 4)
    r[3] = b[0];
    if (p->kind != PAD2_JOYCON_R) {
        r[4] = b[1]; r[5] = b[2] & 0x1f;
        PAD2_STICK(6, s[0], s[1]);
        PAD2_STICK(9, s[2], s[3]);
        r[12] = valid;
        if (p->headset && p->kind == PAD2_PRO) r[14] = (uint8_t)(p->headset | (p->reports & 1u) << 3);
        if (p->kind == PAD2_GC)
            for (unsigned i = 0; i < 2; i++) r[13 + i] = (uint8_t)(PAD2_TRIGGER + p->in.trigger[i] * (0xe9u - PAD2_TRIGGER) / 255);
        return;
    }
    r[4] = b[2] & 0xd1;
    r[5] = 7;
    PAD2_STICK(6, s[2], s[3]);
#undef PAD2_STICK
    r[9] = valid;
    r[14] = 0xff;                                                       /* how far the surface is: lifted */
    /* On its rail from the first movement to PAD2_REST after the last movement or button: between two strokes the console must not leave the mouse. */
    if (dx || dy) p->rest = PAD2_REST;
    else if (p->rest && (b[0] | b[2])) p->rest = PAD2_REST;
    else p->rest = (uint16_t)(p->rest > ms ? p->rest - ms : 0);
    if (mouse && p->rest) {
        r[10] = (uint8_t)dx; r[11] = (uint8_t)(dx >> 8); r[12] = (uint8_t)dy; r[13] = (uint8_t)(dy >> 8);
        r[14] = 0x17;
    }
    if (p->features & 0x14) pad2_motion(p, ms, r[14] != 0xff, r + 16);
}
PAD2_FN void pad2_begin(struct pad2 *p, unsigned kind)
{
    pad2_fill(p, 0, sizeof *p);
    p->kind = (uint8_t)kind;
    p->report = kind == PAD2_GC ? 10 : kind == PAD2_PRO ? 9 : 8;
    p->in.stick[0] = p->in.stick[1] = p->in.stick[2] = p->in.stick[3] = 0x800;
}
#endif
