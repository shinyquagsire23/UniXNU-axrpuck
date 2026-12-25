/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host checks of what the wireless glue computes (AxrpuckWcn.h) and of the generated PCIe tables; run by scripts/check-wireless-host.py. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../AxrpuckPcieTables.h"
#include "../AxrpuckWcn.h"

static int checks;
#define CHECK(x) do {++checks; if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);}} while (0)

static void pins(void) {
    CHECK(axrpuck_pin_cfg(AXRPUCK_PULL_NONE, 1, 2, false) == 0x004);
    CHECK(axrpuck_pin_cfg(AXRPUCK_PULL_UP, 0, 16, true) == 0x3c3);
    CHECK(axrpuck_pin_cfg(AXRPUCK_PULL_DOWN, 0, 2, true) == 0x201);
    for (unsigned p = 0; p < 4; ++p) for (unsigned f = 0; f < 16; ++f) for (unsigned ma = 2; ma <= 16; ma += 2)
        CHECK(!(axrpuck_pin_cfg(p, f, ma, true) & ~AXRPUCK_PIN_CFG_MASK));
}

static void crm(void) {
    /* 5 states, 2 channels, 3 clock domains, 1 client; 6 nodes */
    struct axrpuck_crm c = axrpuck_crm_parse(5u | 2u << 4 | 3u << 8 | 1u << 16, 6u << 26, 1);
    CHECK(axrpuck_crm_known(&c));
    CHECK(!axrpuck_crm_known(&(struct axrpuck_crm){5, 2, 3, 6, 1, false}));
    CHECK(!axrpuck_crm_known(&(struct axrpuck_crm){4, 2, 3, 6, 1, true}));
    CHECK(!axrpuck_crm_known(&(struct axrpuck_crm){5, 2, 3, 17, 1, true}));
    CHECK(!axrpuck_crm_known(&(struct axrpuck_crm){0, 0, 0, 0, 0, true}));   /* registers that read as zero */
    CHECK(!axrpuck_crm_known(&(struct axrpuck_crm){15, 15, 15, 31, 15, true}));
    /* No two votes of a client share a register, and none leaves its 0x200 + 0x800 */
    for (unsigned vcds = 1; vcds <= 4; ++vcds) for (unsigned nodes = 6; nodes <= 16; ++nodes) {
        c.vcds = vcds; c.nodes = nodes;
        static uint8_t used[0x1000];
        memset(used, 0, sizeof used);
        for (unsigned ch = 0; ch < 2; ++ch) for (unsigned s = 0; s < 5; ++s) {
            for (unsigned v = 0; v < vcds; ++v) {const uint32_t r = axrpuck_crm_perf(&c, 0, ch, s, v); CHECK(r >= 0x200 && r < 0xb00 && !used[r]); used[r] = 1;}
            for (unsigned n = 0; n < nodes; ++n) {const uint32_t r = axrpuck_crm_bw(&c, 0, ch, s, n); CHECK(r >= 0x200 && r < 0xb00 && !used[r]); used[r] = 1;}
        }
    }
    CHECK(axrpuck_crm_free_channel(0) == 0 && axrpuck_crm_free_channel(1) == 1 && axrpuck_crm_free_channel(2) == 0 && axrpuck_crm_free_channel(4) == -1);
    CHECK(axrpuck_bcm_word(0, 1) == 0x60000001 && axrpuck_bcm_word(1, 0) == 0x60004000);
    CHECK(axrpuck_bcm_scale(500, 4, 16, 1000000) == 1);        /* never rounds a vote down to nothing */
    CHECK(axrpuck_bcm_scale(16000000, 4, 4, 1000) == 0x3fff);  /* and never beyond the field */
    CHECK(axrpuck_bcm_scale(800, 32, 32, 1000) == 800);
    CHECK(axrpuck_bcm_scale(800, 32, 0, 1000) == 1);
}

static void streams(void) {
    CHECK(axrpuck_sid_hash(0) == 0 && axrpuck_sid_hash(0x100) != 0);
    CHECK(axrpuck_sid_hash(0x100) == 0x15);                    /* by hand: 01 -> 07, 07 -> 15 */
    CHECK(axrpuck_sid_entry(0x100, 1) == 0x01000100);
}

static uint64_t walk(const struct axrpuck_dma_window *w, uint32_t address) {   /* as the SMMU does, with bus addresses back to the test's memory */
    const uint64_t l1 = w->tables[address >> 30];
    if ((l1 & 3) != 3) return 0;
    const uint64_t *l2 = w->tables + ((l1 & 0xfffffffff000ull) - w->tables_pa) / 8;
    const uint64_t e = l2[address >> 21 & 511];
    if ((e & 3) != 3) return 0;
    const uint64_t *l3 = w->tables + ((e & 0xfffffffff000ull) - w->tables_pa) / 8;
    const uint64_t p = l3[address >> 12 & 511];
    return (p & 3) == 3 ? (p & 0xfffffff000ull) | (address & 4095) : 0;
}
static void window(uint32_t base, uint32_t bytes) {
    CHECK(axrpuck_dma_window_ok(base, bytes));
    const size_t size = axrpuck_dma_table_bytes(bytes);
    struct axrpuck_dma_window w = {calloc(1, size), 0x8c0000000ull, base, bytes};
    CHECK(w.tables && axrpuck_dma_init(&w));
    for (uint32_t at = 0; at < bytes; at += 4096) CHECK(axrpuck_dma_map(&w, at, 0x900000000ull + 8192ull * (at >> 12)));
    for (uint32_t at = 0; at < bytes; at += 4096) CHECK(walk(&w, base + at + 12) == 0x900000000ull + 8192ull * (at >> 12) + 12);
    CHECK(!walk(&w, base - 4096) && !walk(&w, base + bytes));
    CHECK(!axrpuck_dma_map(&w, bytes, 0x1000) && !axrpuck_dma_map(&w, 0, 0) && !axrpuck_dma_map(&w, 0, 1ull << 40) && !axrpuck_dma_map(&w, 1, 0x1000));
    free(w.tables);
}
static void dma(void) {
    window(0x98000000, 96u << 20);     /* Wi-Fi */
    window(0x40000000, 2u << 20);      /* Bluetooth */
    CHECK(!axrpuck_dma_window_ok(0x98001000, 2u << 20) && !axrpuck_dma_window_ok(0x3fe00000, 4u << 20) && !axrpuck_dma_window_ok(0x40000000, 0));
}

static void arena(void) {
    enum {CAP = 64, LIVE = 40};
    struct axrpuck_block blocks[CAP];
    struct axrpuck_arena a;
    const uint32_t total = 8u << 20;
    axrpuck_arena_init(&a, blocks, CAP, 4096, total);
    uint32_t at[LIVE] = {0}, size[LIVE] = {0}, seed = 1;
    for (unsigned round = 0; round < 200000; ++round) {
        seed = seed * 1103515245u + 12345u;
        const unsigned i = (seed >> 16) % LIVE;
        if (at[i]) {CHECK(axrpuck_arena_free(&a, at[i])); at[i] = 0;}
        else {
            size[i] = 1 + (seed >> 8) % ((seed & 0x80) ? 300000 : 3000);
            at[i] = axrpuck_arena_alloc(&a, size[i]);
            if (at[i]) CHECK(at[i] >= 4096 && at[i] + size[i] <= total && !(at[i] & 63) && (size[i] <= 4032 || !(at[i] & 4095)));
        }
        uint32_t next = 4096, used = 0;   /* the blocks cover the memory without a gap, and no two free ones touch */
        for (unsigned b = 0; b < a.count; ++b) {
            CHECK(blocks[b].offset == next && blocks[b].size && (!b || blocks[b].used || blocks[b - 1].used));
            next += blocks[b].size;
            if (blocks[b].used) used += blocks[b].size;
        }
        CHECK(next == total && used == a.used && a.count <= CAP);
    }
    for (unsigned i = 0; i < LIVE; ++i) if (at[i]) CHECK(axrpuck_arena_free(&a, at[i]));
    CHECK(a.count == 1 && !a.used && a.peak);
    CHECK(!axrpuck_arena_free(&a, 4096) && !axrpuck_arena_alloc(&a, 0) && !axrpuck_arena_alloc(&a, total));
    const uint32_t big = axrpuck_arena_alloc(&a, 600000);
    CHECK(big && !(big & 0xfffff));   /* aligned to the next power of two */
}

static void endpoint(void) {
    CHECK(axrpuck_bar_place(0xffe00004, 0x60300000, 0x1d00000) == 0x60400000);   /* 2 MiB, 64-bit */
    CHECK(axrpuck_bar_place(0xfff00000, 0x60300000, 0x1d00000) == 0x60300000);
    CHECK(!axrpuck_bar_place(0xfc000004, 0x60300000, 0x1d00000));                /* 64 MiB does not fit */
    CHECK(!axrpuck_bar_place(0, 0x60300000, 0x1d00000) && !axrpuck_bar_place(0xffffff01, 0x60300000, 0x1d00000));
}

static void files(void) {
    CHECK(!strcmp(axrpuck_wifi_file("ath12k/WCN7850/hw2.0/amss.bin"), "amss.bin") && axrpuck_wifi_file("regdb.bin") && axrpuck_wifi_file("board.bin"));
    CHECK(!axrpuck_wifi_file("ath12k/WCN7850/hw2.0/board-2.bin"));
    CHECK(!axrpuck_wifi_file("amss.bin2") && !axrpuck_wifi_file("") && !axrpuck_wifi_file("ath12k/"));
    CHECK(!strcmp(axrpuck_bt_file("qca/hmtbtfw20.tlv"), "hmtbtfw20.tlv") && axrpuck_bt_file("qca/hmtnv20.b8f"));
    CHECK(!axrpuck_bt_file("qca/hmt..") && !axrpuck_bt_file("qca/hpbtfw21.tlv") && !axrpuck_bt_file("hmt") && !axrpuck_bt_file("qca/hmtNV.bin"));
    CHECK(!axrpuck_bt_file("hmt0123456789012345678901234567890"));
}

static void uart(void) {
    static const uint32_t bauds[] = {115200, 3000000, 3200000, 4000000};
    for (unsigned i = 0; i < 4; ++i) {
        const struct axrpuck_uart_rate *r = axrpuck_uart_rate(bauds[i]);
        CHECK(r && (uint64_t)300000000 * r->m == (uint64_t)r->hz * r->n);            /* exactly the rate the divider pair makes */
        const uint32_t d = axrpuck_uart_divider(r), actual = r->hz / 16u / d;
        CHECK(d && d < 4096 && (actual > r->baud ? actual - r->baud : r->baud - actual) * 100 <= r->baud);
    }
    CHECK(!axrpuck_uart_rate(9600));
}

static void version(void) {
    /* noise, a command status, then the answer with a WCN7850's ROM version 2.0 */
    const uint8_t in[] = {0xfd, 0x04, 0x0f, 0x04, 0x00, 0x01, 0x00, 0xfc, 0x04, 0xff, 0x0e, 0x00, 0x19, 0x20, 0, 0, 0, 0x34, 0x12, 0x00, 0x02, 0x00, 0x02, 0x17, 0x40};
    /* what this puck's controller sent (2026-12-24): the completion of the command itself */
    const uint8_t own[] = {0x04, 0x0e, 0x12, 0x01, 0x00, 0xfc, 0x00, 0x19, 0x0c, 0x19, 0, 0, 0, 0xfb, 0x43, 0x00, 0x02, 0x00, 0x02, 0x17, 0x40};
    struct axrpuck_bt_version v;
    CHECK(axrpuck_bt_version_find(own, sizeof own, &v) == sizeof own);
    CHECK(v.product == 0x19 && v.patch == 0x43fb && v.rom == 0x200 && v.soc == 0x40170200);
    CHECK(axrpuck_bt_version_find(in, sizeof in, &v) == sizeof in);
    CHECK(v.product == 0x20 && v.patch == 0x1234 && v.rom == 0x200 && v.soc == 0x40170200);
    const struct {const uint8_t *p; size_t n;} answers[] = {{in, sizeof in}, {own, sizeof own}};
    for (size_t k = 0; k < 2; ++k) for (size_t n = 0; n < answers[k].n; ++n) {   /* cut anywhere: no answer, and no read past the end */
        uint8_t *cut = malloc(n ? n : 1);
        memcpy(cut, answers[k].p, n);
        CHECK(!axrpuck_bt_version_find(cut, n, &v));
        free(cut);
    }
}

static void addresses(void) {
    const uint8_t id[8] = {1, 2, 3, 4, 5, 6, 7, 8}, zero[8] = {0};
    uint8_t a[6], b[6];
    CHECK(axrpuck_radio_address(id, 8, "wlan", a) && axrpuck_radio_address(id, 8, "bluetooth", b) && memcmp(a, b, 6));
    CHECK((a[0] & 3) == 2 && (b[0] & 3) == 2 && !axrpuck_radio_address(zero, 8, "wlan", a));
    char line[] = "peer 02:aB:cd:ef:01:23, reg 12:34 end 0:1";
    axrpuck_hide_addresses(line);
    CHECK(!strcmp(line, "peer --:--:--:--:--:--, reg 12:34 end 0:1"));
}

static void tables(void) {
    CHECK(kAxrpuckPciePhy[0].reg == 0x240 && kAxrpuckPciePhy[0].value == 3);        /* power first, start last */
    CHECK(kAxrpuckPciePhy[113].reg == 0x200 && !kAxrpuckPciePhy[113].value && kAxrpuckPciePhy[114].reg == 0x244 && kAxrpuckPciePhy[114].value == 3);
    for (unsigned i = 0; i < 115; ++i) CHECK(kAxrpuckPciePhy[i].reg < 0x2000 && !(kAxrpuckPciePhy[i].reg & 3));
    CHECK(kAxrpuckPcieSm[12] == 0x100 && kAxrpuckPcieSmBranch[0] < 13 * 4);
}

int main(void) {
    pins(); crm(); streams(); dma(); arena(); endpoint(); files(); uart(); version(); addresses(); tables();
    printf("PASS: %d wireless checks\n", checks);
    return 0;
}
