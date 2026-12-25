/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The puck's WCN7850 radio chip (Qualcomm "kiwi_v2", hw2.0): what its power, PCIe and UART glue computes, without touching hardware,
 * so that scripts/check-wireless-host.py can test it on the Mac. Every address and value names its niobe source; WIFI_BLUETOOTH.md has
 * the table with lines. "DT" is the live Android device tree. */
#ifndef AXRPUCK_WCN_H
#define AXRPUCK_WCN_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---- Rails (DT cnss-kiwi and bt_kiwi, qcom,vdd-*-config; the larger of the two radios' minimum) ----
 * All six are shared with other parts of the board, so there is no "off" here: the votes only ever ask for power, and end with a reset.
 * mode 0: send none. The DT gives S1B, S5D and S6D no modes, and S2B's are left as the boot firmware set them. */
struct axrpuck_wcn_rail {const char *cmd_db; const char *use; uint16_t mv; uint8_t mode;};
#define AXRPUCK_WCN_RAILS 6
static const struct axrpuck_wcn_rail kAxrpuckWcnRails[AXRPUCK_WCN_RAILS] = {   /* cnss2's order */
    {"ldob3", "vdd-wlan-io12 / bt-vdd12-io", 1200, 7},
    {"smpd5", "vdd-wlan", 852, 0},
    {"smpd6", "vdd-wlan-aon / bt-vdd-aon", 976, 0},
    {"ldob7", "vdd-wlan-dig / bt-vdd18-aon", 1800, 7},
    {"smpb1", "vdd-wlan-rfa1 / bt-vdd-rfa2", 1864, 0},
    {"smpb2", "vdd-wlan-rfa2 / bt-vdd-rfa1", 1350, 0},
};

/* ---- Pins (TLMM 0xf100000, 0x1000 a pin; pinctrl-niobe.c: pull 1:0, function 5:2, drive 8:6 in 2 mA steps, output enable 9) ---- */
enum {
    AXRPUCK_PIN_PERST = 0, AXRPUCK_PIN_WAKE = 1, AXRPUCK_PIN_WLAN_EN = 31, AXRPUCK_PIN_SW_CTRL = 32, AXRPUCK_PIN_BT_EN = 33,
    AXRPUCK_PIN_BT_CTS = 44, AXRPUCK_PIN_BT_RTS = 45, AXRPUCK_PIN_BT_TX = 46, AXRPUCK_PIN_BT_RX = 47, AXRPUCK_PIN_CLKREQ = 126,
};
enum {AXRPUCK_PULL_NONE = 0, AXRPUCK_PULL_DOWN = 1, AXRPUCK_PULL_UP = 3};
#define AXRPUCK_PIN_CFG_MASK 0x3ffu
static inline uint32_t axrpuck_pin_cfg(unsigned pull, unsigned function, unsigned milliamp, bool output) {
    return (pull & 3u) | (function & 15u) << 2 | ((milliamp / 2u - 1u) & 7u) << 6 | (output ? 1u << 9 : 0u);
}

/* ---- PCIe resource manager (CRM, 0x1d01000; crm.c) and the state it is asked for (pci-msm.c) ----
 * Hardware votes sit in two channels: the free one is written and then switched to. Power states 0 and 1 are the link in use. */
enum {AXRPUCK_CRM_D3COLD = 0, AXRPUCK_CRM_GEN1 = 2, AXRPUCK_CRM_GEN2 = 3, AXRPUCK_CRM_GEN3 = 4};
struct axrpuck_crm {unsigned states, channels, vcds, nodes, hw_drvs; bool enabled;};
static inline struct axrpuck_crm axrpuck_crm_parse(uint32_t cfg1, uint32_t cfg2, uint32_t enable) {
    struct axrpuck_crm c = {cfg1 & 15u, (cfg1 >> 4) & 15u, (cfg1 >> 8) & 15u, (cfg2 >> 26) & 31u, (cfg1 >> 16) & 15u, enable != 0};
    return c;
}
/* What this driver was written against: five states (DT qcom,crm-pwr-states), two channels, three root complexes, room for the BCM list. */
static inline bool axrpuck_crm_known(const struct axrpuck_crm *c) {
    return c->enabled && c->states == 5 && c->channels == 2 && c->vcds >= 1 && c->vcds <= 4 && c->nodes >= 6 && c->nodes <= 16 && c->hw_drvs >= 1;
}
static inline uint32_t axrpuck_crm_perf(const struct axrpuck_crm *c, unsigned drv, unsigned ch, unsigned state, unsigned vcd) {
    static const uint16_t at[5] = {0x0, 0x40, 0x80, 0x600, 0x640};
    return 0x200u + drv * 0x200u + at[state] + (ch * c->vcds + vcd) * 4u;
}
static inline uint32_t axrpuck_crm_bw(const struct axrpuck_crm *c, unsigned drv, unsigned ch, unsigned state, unsigned node) {
    static const uint16_t at[5] = {0xc0, 0x140, 0x680, 0x700, 0x780};
    return 0x200u + drv * 0x200u + at[state] + (ch * c->nodes + node) * 4u;
}
static inline uint32_t axrpuck_crm_busy(unsigned drv) {return 0x1000u + 4u * drv;}
static inline uint32_t axrpuck_crm_update(unsigned drv) {return 0x1020u + 4u * drv;}
/* The channel to write: the one CHN_UPDATE does not name, or 0 before the first switch; -1 when it names neither. */
static inline int axrpuck_crm_free_channel(uint32_t update) {
    if (!update) return 0;
    return update & 1u ? 1 : update & 2u ? 0 : -1;
}
/* A BCM command: commit, valid, x (average) and y (peak). kBps scaled as bcm-voter.c does; a vote never rounds down to nothing. */
static inline uint32_t axrpuck_bcm_word(uint32_t x, uint32_t y) {return 1u << 30 | 1u << 29 | (x & 0x3fffu) << 14 | (y & 0x3fffu);}
static inline uint32_t axrpuck_bcm_scale(uint32_t kbps, uint32_t aux_width, uint32_t node_width, uint32_t unit) {
    if (!node_width || !unit) return 1;
    const uint64_t v = (uint64_t)kbps * aux_width / node_width * 1000u / unit;
    return v == 0 ? 1u : v > 0x3fffu ? 0x3fffu : (uint32_t)v;
}
/* The nodes of the PCIe CRM's bandwidth voter in their order there (niobe.c, voter pcie_crm_hw_0). width * channels of the node each BCM
 * carries on the way from PCIe 0 to memory; mask: an on/off BCM; neither: not on that way, a zero vote. */
struct axrpuck_pcie_bcm {const char *cmd_db; uint8_t width, channels; uint8_t mask;};
#define AXRPUCK_PCIE_BCMS 6
static const struct axrpuck_pcie_bcm kAxrpuckPcieBcms[AXRPUCK_PCIE_BCMS] = {
    {"MC0", 4, 4, 0}, {"SH0", 16, 4, 0}, {"SH1", 0, 0, 1}, {"SN4", 32, 1, 0}, {"IP0", 0, 0, 0}, {"ACV", 0, 0, 1}};
enum {AXRPUCK_PCIE_AVG_KBPS = 500, AXRPUCK_PCIE_PEAK_KBPS = 800};   /* pci-msm.c, before the link comes up */

/* ---- Requester ID to stream ID (pci-msm.c msm_pcie_config_sid): a table indexed by CRC-8 (x^8+x^2+x+1) of the big-endian BDF ---- */
static inline uint8_t axrpuck_sid_hash(uint16_t bdf) {
    uint8_t crc = 0;
    const uint8_t bytes[2] = {(uint8_t)(bdf >> 8), (uint8_t)bdf};
    for (unsigned i = 0; i < 2; ++i) {
        crc ^= bytes[i];
        for (unsigned b = 0; b < 8; ++b) crc = (uint8_t)(crc & 0x80 ? (crc << 1) ^ 0x07 : crc << 1);
    }
    return crc;
}
static inline uint32_t axrpuck_sid_entry(uint16_t bdf, uint8_t stream) {return (uint32_t)bdf << 16 | (uint32_t)stream << 8;}

/* ---- A private stage 1 domain: 4 KiB pages in one GiB of 32-bit bus addresses (T0SZ 32, so the walk starts at level 1) ----
 * Pages of table memory: level 1, level 2, then one level 3 table for each 2 MiB from the window's first one. */
#define AXRPUCK_DMA_T0SZ 32u
#define AXRPUCK_DMA_PAGE 0x0060000000000f43ull   /* XN, nG, AF, inner shareable, read and write, MAIR 0 (write-back) */
struct axrpuck_dma_window {uint64_t *tables; uint64_t tables_pa; uint32_t base; uint32_t bytes;};
static inline size_t axrpuck_dma_table_bytes(uint32_t bytes) {return (2u + (size_t)(bytes >> 21)) * 4096u;}
static inline bool axrpuck_dma_window_ok(uint32_t base, uint32_t bytes) {
    return bytes && !(base & 0x1fffffu) && !(bytes & 0x1fffffu) && bytes <= 0x40000000u &&
           (base >> 30) == (uint32_t)(((uint64_t)base + bytes - 1) >> 30) && (uint64_t)base + bytes <= 0x100000000ull;
}
static inline bool axrpuck_dma_init(const struct axrpuck_dma_window *w) {   /* table memory zeroed by the caller */
    if (!axrpuck_dma_window_ok(w->base, w->bytes) || (w->tables_pa & 4095u)) return false;
    w->tables[w->base >> 30] = (w->tables_pa + 4096u) | 3u;
    for (uint32_t i = 0; i < w->bytes >> 21; ++i)
        w->tables[512u + ((w->base >> 21) & 511u) + i] = (w->tables_pa + (2u + (uint64_t)i) * 4096u) | 3u;
    return true;
}
static inline bool axrpuck_dma_map(const struct axrpuck_dma_window *w, uint32_t offset, uint64_t pa) {
    if (offset >= w->bytes || (offset & 4095u) || (pa & 4095u) || !pa || pa >> 40) return false;
    w->tables[1024u + (offset >> 12)] = pa | AXRPUCK_DMA_PAGE;
    return true;
}

/* ---- The DMA memory's allocator: offsets only, the block list belongs to the caller ----
 * Buffers are aligned to their size rounded up to a power of two (what UniXNU-sheng's WifiProbe.cpp found the chip's boot loader needs). */
struct axrpuck_block {uint32_t offset, size, used;};
struct axrpuck_arena {struct axrpuck_block *blocks; unsigned count, capacity; uint32_t used, peak, failures;};
static inline void axrpuck_arena_init(struct axrpuck_arena *a, struct axrpuck_block *blocks, unsigned capacity, uint32_t first, uint32_t bytes) {
    a->blocks = blocks; a->capacity = capacity; a->count = 1; a->used = a->peak = a->failures = 0;
    blocks[0].offset = first; blocks[0].size = bytes - first; blocks[0].used = 0;
}
static inline void axrpuck_arena_open(struct axrpuck_arena *a, unsigned at) {   /* room for one block at `at` */
    for (unsigned i = a->count; i > at; --i) a->blocks[i] = a->blocks[i - 1];
    ++a->count;
}
static inline void axrpuck_arena_close(struct axrpuck_arena *a, unsigned at) {
    --a->count;
    for (unsigned i = at; i < a->count; ++i) a->blocks[i] = a->blocks[i + 1];
}
static inline uint32_t axrpuck_arena_alloc(struct axrpuck_arena *a, size_t want) {   /* the offset, or 0 (offset 0 is never handed out) */
    if (!want || want > 0x20000000u) {++a->failures; return 0;}
    uint32_t n = ((uint32_t)want + 63u) & ~63u, align = 64;
    if (n >= 4096) {
        n = (n + 4095u) & ~4095u;
        for (align = 4096; align < n;) align <<= 1;
    }
    for (unsigned i = 0; i < a->count; ++i) {
        const struct axrpuck_block b = a->blocks[i];
        if (b.used) continue;
        const uint32_t start = (b.offset + align - 1) & ~(align - 1), pad = start - b.offset;
        if (start < b.offset || b.size < pad || b.size - pad < n) continue;
        const uint32_t tail = b.size - pad - n;
        if (a->count + (pad != 0) + (tail != 0) > a->capacity) break;
        if (pad) {
            axrpuck_arena_open(a, i);
            a->blocks[i].size = pad;
            ++i;
        }
        if (tail) {
            axrpuck_arena_open(a, i);
            a->blocks[i + 1].offset = start + n;
            a->blocks[i + 1].size = tail;
        }
        a->blocks[i].offset = start; a->blocks[i].size = n; a->blocks[i].used = 1;
        a->used += n;
        if (a->used > a->peak) a->peak = a->used;
        return start;
    }
    ++a->failures;
    return 0;
}
static inline bool axrpuck_arena_free(struct axrpuck_arena *a, uint32_t offset) {
    for (unsigned i = 0; i < a->count; ++i) {
        if (a->blocks[i].offset != offset || !a->blocks[i].used) continue;
        a->used -= a->blocks[i].size;
        a->blocks[i].used = 0;
        if (i + 1 < a->count && !a->blocks[i + 1].used) {a->blocks[i].size += a->blocks[i + 1].size; axrpuck_arena_close(a, i + 1);}
        if (i && !a->blocks[i - 1].used) {a->blocks[i - 1].size += a->blocks[i].size; axrpuck_arena_close(a, i);}
        return true;
    }
    return false;
}

/* ---- The endpoint ---- */
#define AXRPUCK_WCN_PCI_ID 0x110717cbu   /* DT qcom,wlan supported-ids 0x1107; vendor 0x17cb */
/* Where a BAR of this size goes in the memory window; 0 when it does not fit. */
static inline uint32_t axrpuck_bar_place(uint32_t mask, uint32_t window, uint32_t window_bytes) {
    const uint32_t bits = mask & ~15u, size = ~bits + 1u;
    if (!bits || (mask & 1u) || (size & (size - 1u))) return 0;
    const uint64_t at = ((uint64_t)window + size - 1u) & ~((uint64_t)size - 1u);
    return at + size <= (uint64_t)window + window_bytes ? (uint32_t)at : 0;
}

/* ---- Firmware files ----
 * Only names listed here are read. board-2.bin, the collection of other makers' board files, is refused on purpose: the transmit power
 * limits must be this puck's own (board.bin made from its bdwlan file), so without that file the radio does not start. */
static inline const char *axrpuck_wifi_file(const char *path) {
    static const char *const names[] = {"amss.bin", "m3.bin", "board.bin", "regdb.bin"};
    const char *base = path;
    for (const char *c = path; *c; ++c) if (*c == '/') base = c + 1;
    for (unsigned i = 0; i < 4; ++i) {
        const char *a = names[i], *b = base;
        while (*a && *a == *b) {++a; ++b;}
        if (!*a && !*b) return names[i];
    }
    return NULL;
}
/* Bluetooth: Hamilton 2.0 patch (.tlv) and NVM (.bin or .bXX by board id), as btqca.c names them: "qca/hmtbtfw20.tlv", "qca/hmtnv20.b..". */
static inline const char *axrpuck_bt_file(const char *path) {
    const char *base = path;
    for (const char *c = path; *c; ++c) if (*c == '/') base = c + 1;
    static const char prefix[] = "hmt";
    for (unsigned i = 0; i < 3; ++i) if (base[i] != prefix[i]) return NULL;
    unsigned n = 0;
    for (; base[n]; ++n) {
        const char c = base[n];
        if (n >= 31 || !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.')) return NULL;
        if (c == '.' && base[n + 1] == '.') return NULL;
    }
    return n > 3 ? base : NULL;
}

/* ---- Bluetooth's UART: QUP 3 serial engine 2 (DT hsuart0, 0xc88000) ----
 * Its clock from GPLL0's 300 MHz half (gcc-niobe.c, the rates of gcc_qupv3_wrap3_s2_clk_src); sixteen clocks a bit. */
struct axrpuck_uart_rate {uint32_t baud, hz; uint16_t m, n;};
static inline const struct axrpuck_uart_rate *axrpuck_uart_rate(uint32_t baud) {
    static const struct axrpuck_uart_rate rates[] = {
        {115200, 7372800, 384, 15625}, {3000000, 48000000, 4, 25}, {3200000, 51200000, 64, 375}, {4000000, 64000000, 16, 75}};
    for (unsigned i = 0; i < 4; ++i) if (rates[i].baud == baud) return &rates[i];
    return NULL;
}
static inline uint32_t axrpuck_uart_divider(const struct axrpuck_uart_rate *r) {return r->hz / (r->baud * 16u);}

/* The controller's version: vendor command 0xfc00 with 0x19. The answer is a vendor event 0xff {0, 0x19, VERSION} or, from this puck's
 * controller, the command's own completion 0x0e {1, 0x00, 0xfc, 0, 0x19, 12, VERSION}; VERSION is product, patch, ROM, SoC. */
static const uint8_t kAxrpuckBtVersion[5] = {0x01, 0x00, 0xfc, 0x01, 0x19};
struct axrpuck_bt_version {uint32_t product, soc; uint16_t patch, rom;};
/* Looks for the answer anywhere in what the UART received (noise and other events may come first): the bytes up to its end, or 0. */
static inline size_t axrpuck_bt_version_find(const uint8_t *p, size_t n, struct axrpuck_bt_version *v) {
    for (size_t i = 0; i + 17 <= n; ++i) {
        const uint8_t *e = p + i, *d;
        if (e[0] != 0x04) continue;
        if (e[1] == 0xff && e[2] >= 14 && e[3] == 0x00 && e[4] == 0x19) d = e + 5;
        else if (i + 21 <= n && e[1] == 0x0e && e[2] >= 18 && e[4] == 0x00 && e[5] == 0xfc && e[6] == 0x00 && e[7] == 0x19 && e[8] == 12) d = e + 9;
        else continue;
        v->product = (uint32_t)d[0] | (uint32_t)d[1] << 8 | (uint32_t)d[2] << 16 | (uint32_t)d[3] << 24;
        v->patch = (uint16_t)(d[4] | d[5] << 8);
        v->rom = (uint16_t)(d[6] | d[7] << 8);
        v->soc = (uint32_t)d[8] | (uint32_t)d[9] << 8 | (uint32_t)d[10] << 16 | (uint32_t)d[11] << 24;
        return i + 3u + e[2];
    }
    return 0;
}

/* A stable, locally administered unicast address for a radio whose firmware reports none, from this board's chip identity (FNV-1a, as
 * UniXNU-sheng makes it). Never printed. */
static inline bool axrpuck_radio_address(const uint8_t *id, size_t n, const char *radio, uint8_t out[6]) {
    uint64_t h = 0xcbf29ce484222325ull;
    uint8_t any = 0;
    for (const char *c = radio; *c; ++c) h = (h ^ (uint8_t)*c) * 0x100000001b3ull;
    for (size_t i = 0; i < n; ++i) {any |= id[i]; h = (h ^ id[i]) * 0x100000001b3ull;}
    if (!any) return false;
    for (unsigned i = 0; i < 6; ++i) out[i] = (uint8_t)(h >> (8 * i));
    out[0] = (uint8_t)((out[0] & 0xfe) | 2);
    return true;
}
/* Blanks hardware addresses (xx:xx:xx:xx:xx:xx) in a line for the log. */
static inline void axrpuck_hide_addresses(char *line) {
    for (char *p = line; *p; ++p) {
        unsigned n = 0;
        for (; n < 17 && p[n]; ++n) {
            const char c = p[n];
            const bool hex = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
            if (n % 3 == 2 ? c != ':' : !hex) break;
        }
        if (n < 17) continue;
        for (n = 0; n < 17; ++n) if (n % 3 != 2) p[n] = '-';
        p += 16;
    }
}
#endif
