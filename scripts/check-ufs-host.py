#!/usr/bin/env python3
"""Host checks of the storage driver.

1. The register addresses against the puck's live device tree and the vendor's gcc-niobe.c (skipped with a notice when a file is absent).
2. When the controller may be read.
3. The requests: those that exist pass, writes and the flush only with an area open and into that one, by the last check before the doorbell, everything else does not: each other opcode, data going out, encryption,
   another unit, every single changed bit, blocks outside the partition table, rawdump, testparti and
   the last 64 GiB of userdata. Data's place there, its markers and its place on the Mac's disk.
   The packed system partition: its header, its map and which reads of the disk it may answer.
4. The partition table check, on a made-up table and on the puck's own (--table, skipped when absent).
5. scripts/storage/area.cpp, which releases the area from Android: only when the filesystem ends before it.
6. The driver writes to the controller in one place only, and it opens an area for writes only after looking at it.
"""
import argparse
import re
import struct
import subprocess
import tempfile
import zlib
from pathlib import Path

DEVICE = Path(__file__).resolve().parents[1]
WORKSPACE = DEVICE.parents[1]
TEST = r'''
#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include "NiobeUfs.h"
using namespace niobe_ufs;
static_assert(readable(0x80000000, 1, 0), "on");
static_assert(!readable(0x7fffffff, 1, 0) && !readable(0x80000000, 0x80000000, 0) && !readable(0x80000000, 1, 1), "off");
static_assert(adoptable(1, 0x10f, 0x400, 0, 0), "as found on 2026-12-27");
static_assert(!adoptable(0, 0x10f, 0, 0, 0) && !adoptable(1, 0x10d, 0, 0, 0) && !adoptable(1, 0x10f, 0x10000, 0, 0) && !adoptable(1, 0x10f, 0, 1, 0) &&
              !adoptable(1, 0x10f, 0, 0, 1), "not idle");
static_assert(asleep(0x17, 0) && !asleep(0x17, 1) && !asleep(0x18, 0) && !asleep(0x16, 0) && !asleep(0, 0) && !asleep(1, 0), "wakes only what sleeps");
static_assert(wokeWell(0x10f) && !wokeWell(0x40f) && !wokeWell(0x00f) && !wokeWell(0x10e), "woken");
static_assert(!writable(kLinkCommand) && !writable(kHce), "not through put()");
static_assert(mayRead(0, 6) && !mayRead(0, 7) && !mayRead(6, 1) && !mayRead(5, 2) && !mayRead(0, 0), "table");
static_assert(!mayRead(4219431, 1) && !mayRead(4219431, 2) && mayRead(4219432, 256) && !mayRead(4219432, 257) && mayRead(8544552, 256) && !mayRead(8544553, 256),
              "rawdump; a read across its end into testparti is refused");
static_assert(mayWrite(kWritten, 9069096, 256) && mayWrite(kWritten, 9085479, 1) && !mayWrite(kWritten, 9069095, 1) && !mayWrite(kWritten, 9069095, 2) && !mayWrite(kWritten, 9085479, 2) && !mayWrite(kWritten, 9085480, 1) &&
              !mayWrite(kWritten, 9069096, 257) && !mayWrite(kWritten, 9069096, 0) && !mayWrite(kWritten, 0, 1) && !mayWrite(kWritten, 4219432, 1) && !mayWrite(kWritten, 9593384, 1), "64 MiB, nothing else");
static_assert(mayRead(9593128, 256) && !mayRead(9593129, 256) && !mayRead(9593384, 1) && !mayRead(kUnitBlocks - 1, 1) && !mayRead(~0u, 1) && !mayRead(~0u, 256), "testparti");
static unsigned failed;
#define CHECK(x) do {if (!(x)) {printf("failed line %d: %s\n", __LINE__, #x); ++failed;}} while (0)

static uint8_t list[1024], command[2048];
static uint32_t make(Ask a, uint32_t lba = 0, uint32_t blocks = 0) {memset(list, 0, sizeof list); memset(command, 0, sizeof command); return build(list, command, a, lba, blocks);}
static void requests() {
    CHECK(make(Ask::Ping) == 0 && harmless(list, command));
    CHECK(make(Ask::PowerMode) == 0 && harmless(list, command));
    CHECK(make(Ask::Ready) == 0 && harmless(list, command));
    CHECK(make(Ask::Capacity) == 8 && harmless(list, command) && le32(command + kPointersAt + 12) == 7);
    CHECK(make(Ask::Read, 4219432, 256) == 1u << 20 && harmless(list, command) && le32(list + 28) == (8u | 256u << 16));
    CHECK(command[16] == 0x28 && be32(command + 18) == 4219432 && command[23] == 1 && command[24] == 0);
    CHECK(make(Ask::Read, 0, 6) == 24576 && harmless(list, command));
    CHECK(make(Ask::Read, 9593384, 1) == ~0u && make(Ask::Read, 0, 257) == ~0u && make(Ask(9)) == ~0u);
    CHECK(make(Ask::Wake) == 0 && harmless(list, command) && command[2] == 0xd0 && command[16] == 0x1b && command[20] == 0x10);
    for (unsigned v = 0; v < 256; ++v) {                                                     // active only: not sleep, power-down, start or stop
        make(Ask::Wake); command[20] = uint8_t(v); CHECK(harmless(list, command) == (v == 0x10));
        make(Ask::Wake); command[2] = uint8_t(v); CHECK(harmless(list, command) == (v == 0xd0));
        make(Ask::Wake); command[16] = uint8_t(v); CHECK(harmless(list, command) == (v == 0x1b));
        make(Ask::Read, 4219432, 1); command[2] = uint8_t(v); CHECK(harmless(list, command) == (v == 0));
    }
    // Any other opcode, with or without data, and any other direction.
    for (unsigned op = 0; op < 256; ++op) {
        make(Ask::Ready); command[16] = uint8_t(op); CHECK(harmless(list, command) == (op == 0));
        make(Ask::Capacity); command[16] = uint8_t(op); CHECK(harmless(list, command) == (op == 0x25));
        make(Ask::Read, 4219432, 1); command[16] = uint8_t(op); CHECK(harmless(list, command) == (op == 0x28));
        make(Ask::PowerMode); command[12] = uint8_t(op); CHECK(harmless(list, command) == (op == 3));
        make(Ask::PowerMode); command[5] = uint8_t(op); CHECK(harmless(list, command) == (op == 1));
        make(Ask::Ping); command[0] = uint8_t(op); CHECK(harmless(list, command) == (op == 0 || op == 1));   // 1: TEST UNIT READY
    }
    for (uint32_t lba : {0u, 1u, 2u, 4219432u, 8544808u, 9069095u, 9085480u, 9593384u, kUnitBlocks - 1, ~0u}) CHECK(make(Ask::Write, lba, 1) == ~0u && make(Ask::WriteBack, lba, 1) == ~0u);
    CHECK(make(Ask::Write, 9069096, 256) == 1u << 20 && harmless(list, command, &kWritten) && !harmless(list, command));
    CHECK(command[1] == 0x20 && command[17] == 8 && le32(list) == 0x12000000);
    for (unsigned op = 0; op < 256; ++op) {make(Ask::Write, 9069096, 1); command[16] = uint8_t(op); CHECK(harmless(list, command, &kWritten) == (op == 0x2a) && !harmless(list, command));}
    for (Ask a : {Ask::Ping, Ask::PowerMode, Ask::Ready, Ask::Capacity, Ask::Wake}) {make(a); CHECK(harmless(list, command, &kWritten)); le32(list, 0x12000000); CHECK(!harmless(list, command, &kWritten));}
    make(Ask::Read, 9069096, 1); command[16] = 0x2a; CHECK(!harmless(list, command, &kWritten)); le32(list, 0x12000000); CHECK(!harmless(list, command, &kWritten));
    for (unsigned bit = 0; bit < 8 * (32 + kPointersAt + 16); ++bit) {                         // a write with one bit changed: refused, or still inside the area
        if (bit / 8 >= 8 && bit / 8 < 12) continue;
        make(Ask::Write, 9069104, 8);
        if (bit < 256) list[bit / 8] ^= uint8_t(1u << bit % 8); else command[(bit - 256) / 8] ^= uint8_t(1u << bit % 8);
        CHECK(!harmless(list, command));
        if (harmless(list, command, &kWritten)) CHECK(command[16] == 0x2a && mayWrite(kWritten, be32(command + 18), uint32_t(command[23]) << 8 | command[24]) && be32(command + 12) == 8 * kBlock);
    }
    // Every single changed bit of every request: refused, or still one of the five with blocks that may be read.
    struct {Ask a; uint32_t lba, blocks; unsigned passes;} all[] = {{Ask::Ping, 0, 0, 0}, {Ask::PowerMode, 0, 0, 0}, {Ask::Ready, 0, 0, 0}, {Ask::Capacity, 0, 0, 0}, {Ask::Wake, 0, 0, 0}, {Ask::Read, 8544808, 8, 0}};
    for (auto &r : all) for (unsigned bit = 0; bit < 8 * (32 + 2048); ++bit) {
        if (bit / 8 >= 8 && bit / 8 < 12) continue;                                          // the result field, overwritten by the controller
        make(r.a, r.lba, r.blocks);
        if (bit < 256) list[bit / 8] ^= uint8_t(1u << bit % 8); else command[(bit - 256) / 8] ^= uint8_t(1u << bit % 8);
        if ((bit - 256) / 8 >= kPointersAt + 16 * (le32(list + 28) & 0xffff) && bit >= 256) continue;   // behind the last data pointer: not looked at by anyone
        if (!harmless(list, command)) continue;
        ++r.passes;
        const uint32_t lba = be32(command + 18), blocks = uint32_t(command[23]) << 8 | command[24];
        if (command[0] == 1 && command[16] == 0x28) CHECK(mayRead(lba, blocks) && be32(command + 12) == blocks * kBlock);
        else CHECK(command[0] == 0 || (command[0] == 1 && !command[16] && le32(list) == 1u << 28));
    }
    CHECK(!all[1].passes && !all[3].passes && !all[4].passes);
}
// Data's own area: the last 64 GiB of userdata, nothing before or behind, and each area only when it is the one that is open.
static void area() {
    CHECK(kArea.first == 104996859 && kArea.first + kArea.blocks == 121774075);
    for (Ask a : {Ask::Write, Ask::WriteBack}) {
        CHECK(make(a, 104996859, 256) == 1u << 20 && harmless(list, command, &kArea) && !harmless(list, command, &kWritten) && !harmless(list, command));
        CHECK(command[17] == (a == Ask::Write ? 8 : 0));
        CHECK(make(a, 121774074, 1) == kBlock && harmless(list, command, &kArea));
        CHECK(make(a, 9069096, 1) == kBlock && harmless(list, command, &kWritten) && !harmless(list, command, &kArea));
        for (uint32_t lba : {104996858u, 121774075u, 9593384u, 100000000u, 0u, 6u}) CHECK(make(a, lba, 1) == ~0u);
        CHECK(make(a, 104996858, 2) == ~0u && make(a, 121774074, 2) == ~0u && make(a, 104996859, 257) == ~0u && make(a, 104996859, 0) == ~0u);
        for (unsigned bit = 0; bit < 8 * (32 + kPointersAt + 16); ++bit) {
            if (bit / 8 >= 8 && bit / 8 < 12) continue;
            make(a, 104996864, 8);
            if (bit < 256) list[bit / 8] ^= uint8_t(1u << bit % 8); else command[(bit - 256) / 8] ^= uint8_t(1u << bit % 8);
            CHECK(!harmless(list, command) && !harmless(list, command, &kWritten));
            if (harmless(list, command, &kArea)) CHECK(command[16] == 0x2a && be32(command + 18) >= 104996859 && be32(command + 18) + 8 <= 121774075 && be32(command + 12) == 8 * kBlock && command[24] == 8);
        }
    }
    const Extent all = {"all", 0, kUnitBlocks};                                              // a wrong area does not open more
    make(Ask::Write, 104996859, 1);
    for (uint32_t lba : {0u, 5u, 4219432u, 9593384u, 104996858u, 121774075u}) {be32(command + 18, lba); CHECK(!harmless(list, command, &all));}
    CHECK(mayRead(104996859, 256) && mayRead(121774074, 1) && !mayRead(104996858, 1) && !mayRead(104996858, 2) && !mayRead(121774074, 2) && !mayRead(121774075, 1));
    CHECK(make(Ask::Flush) == 0 && !harmless(list, command) && harmless(list, command, &kArea));
    for (unsigned at = 17; at < 32; ++at) {make(Ask::Flush); command[at] = 1; CHECK(!harmless(list, command, &kArea));}
    // Data's place on the Mac's disk, the markers and the Mac's table.
    const Disk &small = kDisks[0], &whole = kDisks[1];
    CHECK(small.touchesData(34850815, 2) && !small.touchesData(34850815, 1) && small.touchesData(34850816 + 33554431, 8) && !small.touchesData(34850816 + 33554432, 8) && !small.touchesData(2048, 34848768));
    CHECK(whole.touchesData(34850816 + 33554432, 8) && whole.touchesData(34850816 + 134209535, 8) && !whole.touchesData(34850816 + 134209536, 8) && !whole.touchesData(34850815, 1));
    static uint8_t m[kBlock], t[34 * 512];
    makePermit(m); CHECK(isPermit(m) && !isMarker(m, m, small) && !isMarker(m, m, whole));
    for (unsigned bit = 0; bit < 8 * 80; ++bit) {m[bit / 8] ^= uint8_t(1u << bit % 8); CHECK(!isPermit(m)); m[bit / 8] ^= uint8_t(1u << bit % 8);}
    for (uint32_t at : {kMarkers[0], kMarkers[1], small.recordAt(), whole.recordAt(), kExtents[0].first}) CHECK(inside(kWritten, elsewhere(at), 256));
    uint8_t guid[16] = {1, 2, 3}, other[16] = {1, 2, 4};
    const uint8_t *g;
    memcpy(t + 512, "EFI PART", 8); t[512 + 72] = 2; t[512 + 84] = 128; le32(t + 1152 + 32, 34850816);
    CHECK(small.sectors() == 68407296 && small.recordAt() == 109191168 && whole.sectors() == 169062400 && whole.recordAt() == 121773056);
    for (const Disk &d : kDisks) {
        const Disk &not_ = &d == &small ? whole : small;
        makeMarker(m, guid, d); CHECK(isMarker(m, guid, d) && !isMarker(m, other, d) && !isMarker(m, guid, not_));       // a marker fits one size only
        for (unsigned bit = 0; bit < 8 * 80; ++bit) {m[bit / 8] ^= uint8_t(1u << bit % 8); CHECK(!isMarker(m, guid, d)); m[bit / 8] ^= uint8_t(1u << bit % 8);}
        le32(t + 1152 + 40, uint32_t(34850816 + d.dataSectors() - 1));
        CHECK(hostData(t, &g) == &d && g == t + 1152 + 16); t[1152 + 40] ^= 8; CHECK(!hostData(t, &g)); t[1152 + 40] ^= 8; t[1152 + 32] ^= 8; CHECK(!hostData(t, &g)); t[1152 + 32] ^= 8;
        // Every sector of the disk has one place: head, system, Data or tail. The record.
        const uint64_t end = d.sectors();
        for (uint64_t at : {uint64_t(0), uint64_t(1), uint64_t(2047), uint64_t(2048), uint64_t(34850815), uint64_t(34850816), end - 2049, end - 2048, end - 1, end, ~uint64_t(0)}) {
            uint32_t block;
            CHECK(within(d.head(), at, 1) + inSystem(at, 1, &block) + within(d.data(), at, 1) + within(d.tail(), at, 1) == (at < end));
            CHECK(within(d.data(), at, 1) == d.touchesData(at, 1) || at == ~uint64_t(0));
        }
        CHECK(!within(d.head(), 2047, 2) && !within(d.tail(), end - 2049, 2) && !within(d.tail(), end - 1, 2) && !within(d.head(), 0, 0) && !d.head().writes && !d.tail().writes);
        for (const Region &e : {d.head(), d.tail()}) CHECK(mayWrite(kArea, e.first, 256) && e.first >= kDataFirst + d.blocks + 1 && e.first + 256 <= kMarkers[1]);
        CHECK(mayWrite(kArea, d.data().first, 256) && mayWrite(kArea, d.data().first + d.blocks - 256, 256));
        Record in;
        makeRecord(m, {1, 2, 3}, d); CHECK(readRecord(m, &in, d) && in.head == 1 && in.tail == 2 && in.system == 3 && !readRecord(m, &in, not_));
        for (unsigned bit = 0; bit < 8 * 60; ++bit) {m[bit / 8] ^= uint8_t(1u << bit % 8); CHECK(!readRecord(m, &in, d)); m[bit / 8] ^= uint8_t(1u << bit % 8);}
        memset(m, 0, sizeof m); CHECK(!readRecord(m, &in, d));
    }
    const uint64_t w[] = {1, 2, 3}, v[] = {1, 3, 2}; CHECK(mix(1, w, 3) != mix(1, v, 3) && mix(mix(1, w, 1), w + 1, 2) == mix(1, w, 3));
}
static void answers() {
    make(Ask::Read, 0, 6);
    uint8_t *a = command + kResponseAt;
    CHECK(judge(list, command) == 1);
    list[8] = 0; CHECK(judge(list, command) == 2);
    a[0] = 0x21; CHECK(judge(list, command) == 0);
    a[7] = 2; CHECK(judge(list, command) == 0x102); a[7] = 0;
    be32(a + 12, 512); CHECK(judge(list, command) == 5); be32(a + 12, 0);
    a[3] = 1; CHECK(judge(list, command) == 3);
}
static uint8_t table[6 * 4096];
static void seal() {le32(table + 4096 + 88, crc32(table + 8192, 32 * 128)); le32(table + 4096 + 16, crc32(table + 4096, 92, true));}
static void entry(unsigned i, const char *name, uint64_t first, uint64_t last) {
    uint8_t *e = table + 8192 + 128 * i;
    memset(e, 0, 128); e[0] = 1; le32(e + 32, uint32_t(first)); le32(e + 40, uint32_t(last));
    for (unsigned n = 0; name[n]; ++n) e[56 + 2 * n] = uint8_t(name[n]);
}
static void made() {
    uint8_t *h = table + 4096;
    memcpy(h, "EFI PART", 8); le32(h + 12, 92); h[24] = 1; le32(h + 32, kUnitBlocks - 1); h[72] = 2; h[80] = 32; h[84] = 128;
    entry(0, "metadata", 4203048, 4219431); entry(1, "rawdump", 4219432, 8544807); entry(2, "testparti", 8544808, 9593383); entry(3, "userdata", 9593384, 121774074);
    seal(); CHECK(checkTable(table) == 0);
    CHECK(crc32(reinterpret_cast<const uint8_t *>("123456789"), 9) == 0xcbf43926);
    table[8192 + 200] ^= 1; CHECK(checkTable(table) == 4); table[8192 + 200] ^= 1;
    h[40] ^= 1; CHECK(checkTable(table) == 2); h[40] ^= 1;
    entry(2, "testparti", 8544808, 9593382); seal(); CHECK(checkTable(table) == 5);
    entry(2, "testpart", 8544808, 9593383); seal(); CHECK(checkTable(table) == 6);
    entry(2, "testparti2", 9593384, 9593384); seal(); CHECK(checkTable(table) == 7);
    entry(2, "testparti", 8544808, 9593383); entry(3, "userdata", 9593383, 121774074); seal(); CHECK(checkTable(table) == 6);
    entry(3, "userdata", 9593384, 121774073); seal(); CHECK(checkTable(table) == 5);
    entry(3, "userdata", 9593384, 121774074); entry(4, "new", 121774000, 121774074); seal(); CHECK(checkTable(table) == 6);
}
static void packed() {
    static uint8_t h[kBlock];
    static uint32_t map[kSystemPieces];
    memcpy(h, "UNXSPRS1", 8); le32(h + 8, 1); le32(h + 12, 1u << 20); le32(h + 16, uint32_t(kSystemBytes)); le32(h + 20, uint32_t(kSystemBytes >> 32));
    le32(h + 24, kSystemPieces); le32(h + 28, 16272); le32(h + 32, kBlock); le32(h + 40, 1u << 20);
    Packed p;
    CHECK(readPacked(h, &p) && p.stored == 16272 && p.dataBlock == 256);
    for (unsigned at : {0u, 8u, 13u, 16u, 24u, 33u}) {h[at] ^= 1; CHECK(!readPacked(h, &p)); h[at] ^= 1;}
    le32(h + 28, 17016); CHECK(!readPacked(h, &p));                                          // would not fit into rawdump
    le32(h + 28, 16272); CHECK(readPacked(h, &p));
    uint32_t block, run;
    CHECK(inSystem(2048, 8, &block) && block == 0 && inSystem(2056, 256, &block) && block == 1);
    CHECK(inSystem(2049, 8, &block) && block == 0 && inSystem(2055, 2, &block) && block == 0 && inSystem(2048, 7, &block));
    CHECK(!inSystem(2047, 8, &block) && !inSystem(2048, 0, &block) && !inSystem(0, 8, &block));
    CHECK(inSystem(2048 + 34848768 - 8, 8, &block) && !inSystem(2048 + 34848768 - 8, 16, &block) && !inSystem(2048 + 34848768, 8, &block) && !inSystem(~0ull - 7, 8, &block));
    CHECK(touchesSystem(2047, 2) && !touchesSystem(2047, 1) && touchesSystem(2048 + 34848767, 1) && !touchesSystem(2048 + 34848768, 8));
    map[0] = 5; map[1] = kHole; map[2] = 16272;
    CHECK(place(p, map, 3, &run) == kExtents[0].first + 256 + 5 * 256 + 3 && run == 253);
    CHECK(place(p, map, 256, &run) == kHole && run == 256 && place(p, map, 512, &run) == 0 && place(p, map, kSystemPieces * 256, &run) == 0);
}
// The real packed file against the image it was made from: 4000 places, through the same functions as the driver.
static void real(const char *file, const char *image) {
    FILE *f = fopen(file, "rb"), *g = fopen(image, "rb");
    static uint8_t h[(1 + kMapBlocks) * kBlock], a[kBlock], b[kBlock], zero[kBlock];
    Packed p = {};
    CHECK(f && g && fread(h, 1, sizeof h, f) == sizeof h && readPacked(h, &p));
    if (failed) return;
    static uint32_t map[kSystemPieces];
    memcpy(map, h + kBlock, sizeof map);
    unsigned holes = 0;
    for (uint32_t i = 0; i < 4000; ++i) {
        const uint32_t block = uint32_t(patternWord(i, 0) % (kSystemBytes / kBlock));
        uint32_t run;
        const uint32_t at = place(p, map, block, &run);
        CHECK(at == kHole || mayRead(at, run < 256 ? run : 256));
        CHECK(!fseeko(g, off_t(block) * kBlock, SEEK_SET) && fread(b, 1, kBlock, g) == kBlock);
        if (at == kHole) {++holes; CHECK(!memcmp(b, zero, kBlock)); continue;}
        CHECK(!fseeko(f, off_t(at - kExtents[0].first) * kBlock, SEEK_SET) && fread(a, 1, kBlock, f) == kBlock && !memcmp(a, b, kBlock));
    }
    printf("packed %u\n", holes);
    fclose(f); fclose(g);
}
int main(int argc, char **argv) {
    if (argc > 4) {real(argv[3], argv[4]); return failed != 0;}
    if (argc > 2) {                                                                          // the pattern, to compare with what Android reads
        FILE *f = fopen(argv[2], "wb");
        for (uint32_t b = 0; f && b < kWritten.blocks; ++b) for (uint32_t w = 0; w < 512; ++w) {const uint64_t v = patternWord(kWritten.first + b, w); fwrite(&v, 8, 1, f);}
        return !f || fclose(f);
    }
    requests(); area(); answers(); made(); packed();
    if (argc > 1) {
        FILE *f = fopen(argv[1], "rb");
        CHECK(f && fread(table, 1, sizeof table, f) == sizeof table && checkTable(table) == 0);
        printf("crc %x\n", crc32(table, sizeof table));
        if (f) fclose(f);
    }
    if (failed) return 1;
    printf("host %llx %x\nphy %llx\ngdsc %llx\nstream %x\n", (unsigned long long)kHost, kHostBytes, (unsigned long long)kPhyGdsc,
           (unsigned long long)kGccUfs + kHostGdsc, kStream);
    printf("bcr %llx\n", (unsigned long long)kGccUfs + kReset - 0x100000);
    for (const Branch &b : kBranches) printf("clock %s %llx\n", b.name, (unsigned long long)kGccUfs + b.at - 0x100000);
    uint32_t last = 0;
    for (const Branch &r : kHostRegisters) {if (r.at + 4 > 0x304 || r.at % 4 || (r.at && r.at <= last)) return 1; last = r.at;}
    uint32_t open = 0;
    for (uint32_t at = 0; at < kHostBytes; at += 4) open += writable(at);
    printf("writable %u\n", open);
}
'''
CLOCKS = {'axi': 'gcc_ufs_phy_axi_clk', 'ahb': 'gcc_ufs_phy_ahb_clk', 'tx0': 'gcc_ufs_phy_tx_symbol_0_clk', 'rx0': 'gcc_ufs_phy_rx_symbol_0_clk',
          'unipro': 'gcc_ufs_phy_unipro_core_clk', 'ice': 'gcc_ufs_phy_ice_core_clk', 'aux': 'gcc_ufs_phy_phy_aux_clk',
          'rx1': 'gcc_ufs_phy_rx_symbol_1_clk', 'aggre': 'gcc_aggre_ufs_phy_axi_clk'}


def fail(message):
    raise SystemExit('check-ufs-host: ' + message)


def check_area(work):
    """scripts/storage/area.cpp on made-up files: it releases only what the filesystem has left, and only once."""
    program, raw, plain = work / 'area', work / 'raw', work / 'plain'
    subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-DAREA_TEST', '-fsanitize=address,undefined', str(DEVICE / 'scripts/storage/area.cpp'), '-o', str(program)], check=True)
    whole, area = 112180691, 95403475
    places = [area, whole - 1]

    def filesystem(blocks, flags=0, damaged=False):
        body = bytearray(1025 * 4096)
        for copy in (0, 4096):
            at = copy + 1024
            body[at:at + 4] = struct.pack('<I', 0xf2f52010)
            body[at + 36:at + 44] = struct.pack('<Q', blocks - (damaged and copy > 0))
            body[at + 76:at + 80] = struct.pack('<I', 512)
        for number, value in ((512, 0), (1024, flags)):                                      # the second checkpoint is the newer one
            body[number * 4096:number * 4096 + 8] = struct.pack('<Q', number)
            body[number * 4096 + 132:number * 4096 + 136] = struct.pack('<I', value)
        plain.write_bytes(body)

    def put(*blocks):
        with raw.open('wb') as f:                                                            # sparse
            f.truncate(whole * 4096)
            for place, body in zip(places, blocks):
                f.seek(place * 4096)
                f.write(body)

    def held():
        with raw.open('rb') as f:
            return [(f.seek(place * 4096), f.read(8))[1] for place in places]

    def run(what, works, holds):
        ran = subprocess.run([str(program), what, str(raw), str(plain)], capture_output=True, text=True)
        if (ran.returncode == 0) != works or held() != [holds, holds]:
            fail(f'area {what}: {ran.returncode} {held()} {ran.stdout}{ran.stderr}')

    noise, nothing, free, data = b'\x5a' * 8, bytes(8), b'AXRPFREE', b'AXRPDATA'
    for blocks, flags, damaged in ((whole, 0, False), (area + 1, 0, False), (area, 0x10, False), (area, 0, True)):
        filesystem(blocks, flags, damaged)
        put(noise, noise)
        run('release', False, noise)                                                         # not smaller, one block too long, not checked yet, damaged
    filesystem(whole)
    put(data, data)
    run('clear', False, data)                                                                # grown again: whatever lies there is Android's
    filesystem(area)
    put(noise, noise)
    run('look', True, noise)
    run('erase', False, noise)
    run('clear', True, noise)
    run('release', True, free)
    run('release', True, free)
    run('clear', True, nothing)
    put(data, data)
    run('release', False, data)
    run('look', True, data)

    # grow: a made-up change of five blocks, two of them behind the old Data, where anything may lie
    small, large, start, guid = 4194304, 16776192, 104996864, bytes(range(16))
    first = 9593384                                                                          # userdata's place on the disk

    def marker(blocks):
        body = bytearray(4096)
        body[:32] = struct.pack('<8sIIIIII', data, 1, 104996859, 16777216, start, blocks, 0)[:32]
        body[32:48] = guid
        body[64:68] = struct.pack('<I', zlib.crc32(bytes(body[:64])))
        return bytes(body)

    was = {start: b'a' * 4096, start + 7: b'b' * 4096, start + small - 1: b'c' * 4096, start + small: b'd' * 4096, start + large + 767: b'e' * 4096}
    comes = {at: bytes([at % 251]) * 4096 for at in was}
    change = work / 'change'

    def write_change(cut=0, spoil=None):
        body = struct.pack('<8sIIII', b'AXRPGROW', 1, len(was), small, large) + guid
        for at in sorted(was):
            body += struct.pack('<IIII', at, zlib.crc32(was[at]), zlib.crc32(comes[at]), at < start + small) + comes[at]
        if spoil is not None:
            body = body[:spoil] + bytes([body[spoil] ^ 1]) + body[spoil + 1:]
        change.write_bytes(body[:len(body) - cut])

    def disk(marks, blocks):
        put(*marks)
        with raw.open('r+b') as f:
            for at, body in blocks.items():
                f.seek((at - first) * 4096)
                f.write(body)

    def there(places_):
        with raw.open('rb') as f:
            return {at: (f.seek((at - first) * 4096), f.read(4096))[1] for at in places_}

    def grow(works, marks, blocks):
        ran = subprocess.run([str(program), 'grow', str(raw), str(plain), str(change)], capture_output=True, text=True)
        if (ran.returncode == 0) != works or there(was) != blocks or list(there([start - 5, 121774074]).values()) != marks:
            fail(f'area grow: {ran.returncode} {ran.stdout}{ran.stderr}')

    before, after, empty = marker(small), marker(large), bytes(4096)
    write_change()
    disk([before] * 2, was)
    grow(True, [after] * 2, comes)
    grow(True, [after] * 2, comes)                                                           # a second time: nothing to do
    half = dict(was)
    half[start] = comes[start]
    for marks in ([empty] * 2, [after, empty], [empty, before]):                             # interrupted: the same again
        disk(marks, half)
        grow(True, [after] * 2, comes)
    changed = dict(was)
    changed[start + 7] = b'x' * 4096                                                         # visionOS ran since: nothing is written, the markers stay
    disk([before] * 2, changed)
    grow(False, [before] * 2, changed)
    behind = dict(was)
    behind[start + small] = b'y' * 4096
    disk([before] * 2, behind)
    grow(True, [after] * 2, comes)
    for cut, spoil in ((1, None), (4096, None), (0, 60), (0, 40), (0, 20), (0, 0)):          # too short, damaged
        write_change(cut, spoil)
        disk([before] * 2, was)
        grow(False, [before] * 2, was)
    write_change()
    disk([noise * 512, before], was)
    grow(False, [noise * 512, before], was)
    filesystem(area + 1)
    disk([before] * 2, was)
    grow(False, [before] * 2, was)                                                           # Android's filesystem reaches into it
    filesystem(area)
    run('clear', True, nothing)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dts', type=Path, default=WORKSPACE / 'captures/dt/android-live.dts')
    parser.add_argument('--gcc', type=Path, default=WORKSPACE / 'tmp/iris/ref/niobe-kernel/drivers/clk/qcom/gcc-niobe.c')
    parser.add_argument('--table', type=Path, help="the first six blocks of the puck's sda; its serial numbers stay out of Git")
    parser.add_argument('--packed', type=Path, nargs=2, metavar=('PACKED', 'IMAGE'), help='only compare a packed system with its image')
    parser.add_argument('--pattern', type=Path, help='only write the 64 MiB of the write test into this file')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as work:
        source, program = Path(work) / 'test.cpp', Path(work) / 'test'
        source.write_text(TEST)
        subprocess.run(['clang++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined', '-g', '-I', str(DEVICE / 'package'), str(source), '-o', str(program)], check=True)
        if args.packed:
            ran = subprocess.run([str(program), '-', '-', *map(str, args.packed)], capture_output=True, text=True)
            if ran.returncode:
                fail(ran.stdout + ran.stderr)
            print('check-ufs-host: the packed system is the image, 4000 places,', ran.stdout.split()[1], 'in holes')
            return
        if args.pattern:
            subprocess.run([str(program), '-', str(args.pattern)], check=True)
            return
        check_area(Path(work))
        ran = subprocess.run([str(program)] + ([str(args.table)] if args.table else []), capture_output=True, text=True)
        if ran.returncode:
            fail(ran.stdout + ran.stderr)
        lines = [line.split() for line in ran.stdout.splitlines()]
    values = {line[0]: line[1:] for line in lines if line[0] != 'clock'}
    clocks = {line[1]: line[2] for line in lines if line[0] == 'clock'}
    if args.dts.is_file():
        text = args.dts.read_text(errors='replace')
        node = text[text.index('ufshc@1d84000 {'):]
        node = node[:node.index('qos0')]
        if f'reg = <0x{values["host"][0]} 0x{values["host"][1]} ' not in node or f'iommus = <0x72 0x{values["stream"][0]} 0x00>' not in node:
            fail('the controller or its stream differs from the device tree')
        for key, label in (('gdsc', 'gcc_ufs_phy_gdsc'), ('phy', 'gcc_ufs_mem_phy_gdsc')):
            if f'{label}: qcom,gdsc@{values[key][0]} ' not in text:
                fail(f'{label} is not at {values[key][0]}')
    else:
        print('check-ufs-host: no device tree, addresses not compared')
    if args.gcc.is_file():
        text = args.gcc.read_text()
        for name, vendor in CLOCKS.items():
            body = re.search(r'struct clk_branch ' + vendor + r' = \{(.*?)\n\};', text, re.S).group(1)
            if int(re.search(r'\.enable_reg = (0x[0-9a-f]+)', body).group(1), 16) != int(clocks[name], 16) or 'enable_mask = BIT(0)' not in body:
                fail(f'{vendor} is not at {clocks[name]}')
        if set(CLOCKS) != set(clocks) or f'[GCC_UFS_PHY_BCR] = {{ 0x{values["bcr"][0]} }}' not in text:
            fail('the clock list or the reset differs from gcc-niobe.c')
    else:
        print('check-ufs-host: no gcc-niobe.c, clocks not compared')
    if values['writable'] != ['6']:
        fail('six registers may be written')
    if 'crc' in values:
        print('check-ufs-host: the table is the known one, crc 0x' + values['crc'][0])
    code = re.sub(r'//[^\n]*|/\*.*?\*/', '', (DEVICE / 'package/AxrpuckUfs.cpp').read_text(), flags=re.S)
    for bad in (r'IOBlockStorage', r'IOMedia', r'registerService', r'kIOMapAnywhere \| kIOMapInhibitCache\)', r'reinterpret_cast<volatile', r'axrpuck_gcc_vote', r'axrpuck_rpmh'):
        if re.search(bad, code):
            fail(f'not in this driver: {bad}')
    wake = code[code.index('bool wakeLink()'):code.index('bool takeOver()')]
    if len(re.findall(r'\.wr\(', code)) != 5 or 'if (writable(at)) gHost.wr(at, value);' not in code or \
            re.findall(r'\.wr\(([^;]*)\);', wake) != ['kLinkArg2 - 4, 0', 'kLinkArg2, 0', 'kLinkArg2 + 4, 0', 'kLinkCommand, kLinkWake'] or \
            wake.index('!asleep(') > wake.index('.wr('):
        fail('registers are written in put() and, behind asleep(), in wakeLink() only')
    if code.count('put(kDoorbell') != 1 or code.index('!harmless(list, command, gOut)') > code.index('put(kDoorbell'):
        fail('one doorbell, behind harmless()')
    test, data = code[code.index('void writeTest()'):], code[code.index('bool prepareData('):]
    if re.findall(r'gOut = ([^;]*);', code) != ['&kWritten', 'nullptr', '&kArea', 'there ? &kArea : nullptr', 'nullptr', '&kArea'] or test.index('if (wrong)') > test.index('gOut = &kWritten') or \
            not data.index('markersThere(guid, *disk)') < data.index('!copy') < data.index('!released()') < data.index('gOut = &kArea'):
        fail('writes are let through in writeTest() and prepareData() only, after a look at the area')
    alone = code[code.index('qcom_usb_block_local_alone(void)'):]
    if alone.index('!wholeDisk(kDisks[1]) && !wholeDisk(kDisks[0])') > alone.index('gOut = &kArea') or '!markersThere(guid, disk)' not in code[code.index('bool wholeDisk('):code.index('bool gBegun')]:
        fail('without a Mac, writes are let through only when the whole disk is there')
    print('check-ufs-host: ok')


if __name__ == '__main__':
    main()
