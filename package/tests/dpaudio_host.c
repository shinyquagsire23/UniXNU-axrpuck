// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the DisplayPort sound's pure parts: GPR codec, graph manager commands, controller registers, sound ring.
// The packet checks follow UniXNU-sheng's package/tests/{gpr,audioreach}_host.c.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../AxrpuckAudioReach.h"
#include "../AxrpuckAudioRing.h"
#include "../AxrpuckDpAudioRegs.h"
#include "../AxrpuckGpr.h"

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);} ++checks;} while (0)
static uint32_t le32(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;}
static uint32_t le16(const uint8_t *p) {return (uint32_t)p[0] | (uint32_t)p[1] << 8;}

static void gpr(void)
{
    uint8_t b[GPR_MAX_PACKET];
    GprPacket p = {.dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS, .src_port = 1, .dst_port = 1, .token = 0x1234,
                   .opcode = GPR_OP_APM_GET_SPF_STATE}, d;
    const uint8_t expected[24] = {0x60, 0x18, 0, 0, 0x02, 0x03, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0x34, 0x12, 0, 0, 0x21, 0x10, 0x00, 0x01};
    CHECK(gpr_encode(b, sizeof b, &p, NULL, 0) == 24 && !memcmp(b, expected, 24));
    const uint32_t words[3] = {7, 8, 9};
    CHECK(gpr_encode(b, sizeof b, &p, words, 12) == 36);
    CHECK(gpr_decode(b, 512, &d) == GprOk && d.payload_bytes == 12 && le32(d.payload + 8) == 9 && d.token == 0x1234);
    CHECK(gpr_decode(b, 23, &d) == GprShort && gpr_decode(b, 35, &d) == GprBadSize);
    b[0] = 0x61; CHECK(gpr_decode(b, 36, &d) == GprBadVersion);
    b[0] = 0x50; CHECK(gpr_decode(b, 36, &d) == GprBadHeader);
    b[0] = 0x60; b[1] = 0x10; CHECK(gpr_decode(b, 36, &d) == GprBadSize);
    CHECK(gpr_encode(b, 35, &p, words, 12) == 0 && gpr_encode(b, sizeof b, &p, b, GPR_MAX_PACKET - 23) == 0);
}

/* The parameter blocks of an APM command: each 8-byte sized and inside the payload. */
static unsigned blocks(const uint8_t *pkt, uint32_t n, uint32_t *iid, uint32_t *id, uint32_t *offset, unsigned max)
{
    GprPacket p;
    CHECK(gpr_decode(pkt, n, &p) == GprOk && p.size == n);
    CHECK(p.payload_bytes >= 16 && le32(p.payload + 12) == p.payload_bytes - 16);
    unsigned count = 0;
    for (uint32_t at = 16; at < p.payload_bytes; ) {
        CHECK(at + 16 <= p.payload_bytes && count < max);
        const uint32_t size = le32(p.payload + at + 8);
        CHECK(size % 8 == 0 && at + 16 + size <= p.payload_bytes && le32(p.payload + at + 12) == 0);
        iid[count] = le32(p.payload + at); id[count] = le32(p.payload + at + 4); offset[count] = 24 + at + 16;
        ++count; at += 16 + size;
    }
    return count;
}

static void graphs(void)
{
    uint8_t b[GPR_MAX_PACKET];
    uint32_t iid[8], id[8], off[8];
    const ArFormat stereo = {48000, 16, 2};
    GprPacket p;

    /* The device graph: one DisplayPort sink, one input, no output. */
    uint32_t n = ar_open_dp_device(b, sizeof b, 0x2001, 7);
    CHECK(n && gpr_decode(b, n, &p) == GprOk && p.opcode == AR_OP_GRAPH_OPEN && p.dst_port == AR_APM_IID && p.src_port == 0x2001 && p.token == 7);
    CHECK(blocks(b, n, iid, id, off, 8) == 5);
    CHECK(id[0] == 0x08001001 && id[1] == 0x08001000 && id[2] == 0x08001002 && id[3] == 0x08001003 && id[4] == 0x08001004);
    CHECK(le32(b + off[0] + 4) == AR_SG_DP && le32(b + off[1] + 24) == 0x0B001001 && le32(b + off[1] + 60) == 2);
    CHECK(le32(b + off[2] + 16) == 0x07001069 && le32(b + off[2] + 20) == AR_IID_DP_SINK);
    CHECK(le32(b + off[3] + 20) == 1 && le32(b + off[3] + 24) == 0 && le32(b + off[4]) == 0);

    /* Its configuration, as the sink's parameter checks want it: 12 bytes each, 48 kHz 16-bit fixed point, factor 1. */
    n = ar_config_dp_device(b, sizeof b, 1, 9, &stereo, 0, 1);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 3);
    for (int i = 0; i < 3; ++i) CHECK(iid[i] == AR_IID_DP_SINK);
    CHECK(id[0] == 0x08001154 && le32(b + off[0] - 8) >= 12 && le32(b + off[0]) == 0 && le32(b + off[0] + 4) == 0 && le32(b + off[0] + 8) == 1);
    CHECK(id[1] == 0x08001017 && le32(b + off[1]) == 48000 && le16(b + off[1] + 4) == 16 && le16(b + off[1] + 6) == 2 && le32(b + off[1] + 8) == 1);
    CHECK(id[2] == 0x08001018 && le32(b + off[2]) == 1);

    /* The stream graph ends in the device graph. */
    n = ar_open_playback_stream(b, sizeof b, 1, 8);
    CHECK(n && n <= GPR_MAX_PACKET && blocks(b, n, iid, id, off, 8) == 5);
    CHECK(le32(b + off[2] + 12) == 3 && le32(b + off[2] + 16) == AR_MOD_WR_SHMEM && le32(b + off[2] + 32) == AR_MOD_PCM_CNV);
    CHECK(le32(b + off[4]) == 3 && le32(b + off[4] + 36) == AR_IID_PLAY_CNV && le32(b + off[4] + 40) == 1 &&
          le32(b + off[4] + 44) == AR_IID_DP_SINK && le32(b + off[4] + 48) == 2);
    n = ar_config_playback_stream(b, sizeof b, 1, 10, &stereo);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 2 && iid[0] == AR_IID_PLAY_DEC && iid[1] == AR_IID_PLAY_CNV);
    CHECK(le16(b + off[0] + 22) == 1 && le16(b + off[1] + 22) == 3 && b[off[1] + 28] == 1 && b[off[1] + 29] == 2);
    n = ar_config_playback_shmem(b, sizeof b, 1, 11, &stereo);
    CHECK(n && gpr_decode(b, n, &p) == GprOk && p.dst_port == AR_IID_PLAY_SHMEM && blocks(b, n, iid, id, off, 8) == 1 && id[0] == 0x0800100C);

    n = ar_graph_command(b, sizeof b, 1, 12, AR_OP_GRAPH_START, AR_SG_PLAY);
    CHECK(n == 64 && blocks(b, n, iid, id, off, 8) == 1 && id[0] == 0x08001005 && le32(b + off[0] + 4) == AR_SG_PLAY);
    n = ar_map(b, sizeof b, 1, 13, 0x110000000ull, 16384);
    CHECK(n == 60 && le16(b + 24) == 3 && le16(b + 26) == 1 && le32(b + 28) == 0 && le32(b + 32) == 0x10000000 && le32(b + 36) == 1 && le32(b + 40) == 16384);
    n = ar_write(b, sizeof b, 1, 14, 0x110000800ull, 0x55, 1920);
    CHECK(n == 68 && gpr_decode(b, n, &p) == GprOk && p.dst_port == AR_IID_PLAY_SHMEM && le32(b + 24) == 0x10000800 && le32(b + 28) == 1 &&
          le32(b + 32) == 0x55 && le32(b + 36) == 1920);
    n = ar_prm_vote(b, sizeof b, 7, 22, AR_HW_LPASS, 1);
    CHECK(n == 60 && le32(b + 8) == 7 && le32(b + 12) == 2 && le32(b + 36) == 20 && le32(b + 44) == 0x08001032 && le32(b + 48) == 4 && le32(b + 56) == 1);
    CHECK(ar_open_playback_stream(b, 100, 1, 1) == 0);

    GprPacket r = {.dst_domain = GPR_DOMAIN_APPS, .src_domain = GPR_DOMAIN_ADSP, .src_port = 1, .dst_port = 1, .token = 5, .opcode = GPR_OP_BASIC_RESULT};
    uint32_t words[8] = {AR_OP_GRAPH_OPEN, 3};
    ArAnswer a;
    n = gpr_encode(b, sizeof b, &r, words, 8);
    CHECK(ar_parse(b, n, &a) == ArBasicResult && a.result_opcode == AR_OP_GRAPH_OPEN && a.status == 3 && a.token == 5);
    r.opcode = AR_OP_MEM_MAP_DONE; words[0] = 0x1234;
    n = gpr_encode(b, sizeof b, &r, words, 4);
    CHECK(ar_parse(b, n, &a) == ArMapped && a.handle == 0x1234 && a.status == 0);
    r.opcode = AR_OP_WRITE_DONE; words[0] = 0x10000800; words[1] = 1; words[2] = 0x55; words[3] = 0;
    n = gpr_encode(b, sizeof b, &r, words, 32);
    CHECK(ar_parse(b, n, &a) == ArWriteDone && a.address == 0x110000800ull && a.handle == 0x55);
    r.opcode = GPR_OP_APM_SPF_STATE; words[0] = 1;
    n = gpr_encode(b, sizeof b, &r, words, 4);
    CHECK(ar_parse(b, n, &a) == ArFrameworkState && a.status == 1 && ar_parse(b, 10, &a) == ArBad);
}

static uint32_t regs[0x200], writes;
static uint32_t regRead(void *c, uint32_t o) {(void)c; CHECK(o < sizeof regs && !(o & 3)); return regs[o / 4];}
static void regWrite(void *c, uint32_t o, uint32_t v) {(void)c; CHECK(o < sizeof regs && !(o & 3)); regs[o / 4] = v; writes++;}
static void controller(void)
{
    const DpaIo io = {regRead, regWrite, NULL};
    /* Android's live registers after a two-channel setup at HBR2 (tmp/dp-recipe/android-live/dp_link.txt). */
    static const uint32_t live[][2] = {{0x210, 0x80004120}, {0x228, 0x140066}, {0x22c, 0x1b820004}, {0x230, 0x67010000}, {0x234, 0x33443517},
        {0x240, 0xce020000}, {0x244, 0x67010000}, {0x278, 0xd8050000}, {0x27c, 0x4b0f}, {0x290, 0x71060000}, {0x294, 0x4b0f},
        {0x2a8, 0x84840000}, {0x2ac, 0x3344d71b}};
    CHECK(dpa_setup(&io, 2, 0x0b) == -1 && dpa_setup(&io, 0, 0x0a) == -1 && dpa_setup(&io, 9, 0x0a) == -1 && writes == 0);
    regs[0x200 / 4] = 0xc0; regs[0x228 / 4] = 0x40000; regs[0x22c / 4] = 0x1b820007;
    CHECK(dpa_setup(&io, 2, 0x14) == 0);
    for (unsigned i = 0; i < sizeof live / sizeof *live; ++i) CHECK(regs[live[i][0] / 4] == live[i][1]);
    CHECK(regs[0x200 / 4] == 0xc0);
    /* The other half of a header register stays, and stale headers are replaced. */
    regs[0x240 / 4] = 0xffff1234;
    CHECK(dpa_setup(&io, 2, 0x0a) == 0 && regs[0x240 / 4] == 0xce021234 && regs[0x210 / 4] == 0x80004110);
    dpa_enable(&io, 1); CHECK(regs[0x200 / 4] == 0xc1);
    dpa_enable(&io, 0); CHECK(regs[0x200 / 4] == 0xc0);
}

/* A writer of a 500 Hz sine in blocks of 522 frames (as audiomxd's), ppm faster than the reader, for some seconds. */
static uint8_t memory[AX_RING_BYTES] __attribute__((aligned(16)));
static double run(AxRing *ring, AxRingReader *r, double ppm, unsigned seconds, unsigned *silent)
{
    static float block[522 * 2];
    double due = 0, worst = 0;
    uint64_t n = 0;
    int16_t out[960], last = 0;
    int started = 0;
    *silent = 0;
    for (unsigned period = 0; period < seconds * 100; ++period) {
        for (due += 480 * (1 + ppm / 1e6); due >= 522; due -= 522) {
            for (unsigned i = 0; i < 522; ++i, ++n) block[2 * i] = block[2 * i + 1] = 0.5f * (float)sin(2 * M_PI * 500 * (double)n / 48000);
            axRingWrite(ring, block, 522);
        }
        const int sound = axRingTake(r, ring, axRingSamples(ring), out);
        if (!sound) {++*silent; started = 0; continue;}
        for (unsigned i = 0; i < 480; ++i) {
            CHECK(out[2 * i] == out[2 * i + 1]);
            if (started) worst = fmax(worst, fabs((double)out[2 * i] - last));
            last = out[2 * i];
            started = 1;
        }
    }
    return worst;
}
static void ring(void)
{
    AxRing *r = (AxRing *)(void *)memory;
    unsigned silent;
    /* The largest step of the sine itself is 16383 * 2 pi 500 / 48000 = 1072. No drift, 300 ppm either way: no click, no gap. */
    const double drifts[] = {0, 300, -300};
    for (unsigned i = 0; i < 3; ++i) {
        AxRingReader reader = {0};
        memset(memory, 0, sizeof memory);
        const double step = run(r, &reader, drifts[i], 120, &silent);
        CHECK(step < 1085);
        CHECK(silent <= 5 && reader.starts == 1 && reader.dry == 0 && reader.jumps == 0);
        CHECK(drifts[i] == 0 || reader.slewed > 0);
        CHECK(abs(reader.average / 256 - (int)AX_RING_TARGET) < 320);
    }
    /* The writer stops: the rest is played, then silence, and it starts again after a pause. */
    AxRingReader reader = {0};
    memset(memory, 0, sizeof memory);
    run(r, &reader, 0, 1, &silent);
    int16_t out[960];
    unsigned played = 0;
    while (axRingTake(&reader, r, axRingSamples(r), out)) CHECK(++played < 10);
    CHECK(played >= 3 && reader.dry == 1 && !reader.playing && out[0] == 0 && out[959] == 0);
    run(r, &reader, 0, 1, &silent);
    CHECK(reader.starts == 2 && reader.playing && silent <= 5);
    /* A writer that ran on without a reader, and one that went back: silence, then a fresh start. */
    r->written += 3 * AX_RING_FRAMES;
    CHECK(!axRingTake(&reader, r, axRingSamples(r), out) && reader.jumps == 1);
    r->written = 5;
    CHECK(!axRingTake(&reader, r, axRingSamples(r), out) && reader.at == 5);
    /* Conversion limits. */
    memset(memory, 0, sizeof memory);
    const float edge[8] = {1, -1, 2, -2, NAN, 0.5f, 0, -0.5f};
    axRingWrite(r, edge, 4);
    const int16_t *s = axRingSamples(r);
    CHECK(s[0] == 32767 && s[1] == -32767 && s[2] == 32767 && s[3] == -32767 && s[4] == 0 && s[5] == 16383 && s[7] == -16383 && r->written == 4);
}

/* The DisplayPort input's sound: the recording graph, its settings, a buffer asked for and one that came back. */
static void capture(void)
{
    uint8_t b[GPR_MAX_PACKET];
    uint32_t iid[8], id[8], off[8];
    const ArFormat f = {48000, 16, 2};
    GprPacket p;
    ArAnswer a;
    uint32_t n = ar_open_i2s_device(b, sizeof b, 0x2002, 1);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 5 && le32(b + off[2] + 16) == 0x0700100B && le32(b + off[2] + 20) == AR_IID_I2S_SOURCE);
    n = ar_config_i2s_device(b, sizeof b, 0x2002, 2, &f, AR_LPAIF_VA, 0, 2, 0);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 8 && id[7] == 0x08001A7F && le32(b + off[7]) == 3 && iid[0] == AR_IID_I2S_SOURCE && id[0] == 0x08001019 && id[1] == 0x08001017 && id[2] == 0x08001018);
    CHECK(le32(b + off[0]) == 3 && le32(b + off[0] + 4) == 0 && le32(b + off[0] + 8) == 2);      /* line 2, word select from outside */
    n = ar_open_capture_stream(b, sizeof b, 0x2002, 3);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 5 && le32(b + off[4]) == 3 && le32(b + off[4] + 4) == AR_IID_I2S_SOURCE &&
          le32(b + off[4] + 12) == AR_IID_CAP_CNV && le32(b + off[4] + 44) == AR_IID_CAP_SHMEM);
    n = ar_config_capture_stream(b, sizeof b, 0x2002, 4, &f);
    CHECK(n && blocks(b, n, iid, id, off, 8) == 2 && iid[0] == AR_IID_CAP_CNV && iid[1] == AR_IID_CAP_ENC);
    n = ar_read(b, sizeof b, 0x2002, 5, 0x110004800ull, 7, 1920);
    CHECK(n == 56 && gpr_decode(b, n, &p) == GprOk && p.dst_port == AR_IID_CAP_SHMEM && p.opcode == 0x0400100B && le32(b + 24) == 0x10004800 &&
          le32(b + 28) == 1 && le32(b + 32) == 7 && le32(b + 36) == 1920);
    n = ar_prm_clock(b, sizeof b, 0x2002, 6, AR_CLK_VA_I2S_OUTSIDE, 1536000);
    CHECK(n == 76 && le32(b + 44) == 0x0800102C && le32(b + 48) == 20 && le32(b + 56) == 1 && le32(b + 60) == 0x109 && le32(b + 64) == 1536000);
    n = ar_prm_clock(b, sizeof b, 0x2002, 6, AR_CLK_VA_I2S_OUTSIDE, 0);
    CHECK(n == 64 && le32(b + 20) == AR_OP_PRM_RELEASE && le32(b + 48) == 8);
    const uint32_t done[14] = {0, 0x10004800, 1, 7, 1920};            /* as long as the DSP sends it, with time stamp and metadata */
    const GprPacket q = {.dst_domain = GPR_DOMAIN_APPS, .src_domain = GPR_DOMAIN_ADSP, .src_port = AR_IID_CAP_SHMEM, .dst_port = 0x2002, .token = 5,
                         .opcode = AR_OP_READ_DONE};
    n = gpr_encode(b, sizeof b, &q, (const uint8_t *)done, sizeof done);
    CHECK(n == 80 && n <= AR_ANSWER_BYTES && ar_parse(b, 64, &a) == ArBad && ar_parse(b, n, &a) == ArReadDone && !a.status && a.address == 0x110004800ull && a.bytes == 1920 && a.token == 5);
    CHECK(ar_open_capture_stream(b, 100, 1, 1) == 0);
}

int main(void)
{
    gpr();
    graphs();
    capture();
    controller();
    ring();
    printf("PASS dpaudio: %u checks\n", checks);
    return 0;
}
