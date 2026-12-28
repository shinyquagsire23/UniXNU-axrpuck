// SPDX-License-Identifier: BSD-2-Clause-Patent
// area look|release|clear|grow FILE, on the puck in Android, as root: the 64 GiB of userdata behind the end of Android's smaller filesystem (SHRINK.md).
//   look     says whether the filesystem ends before the area and what the area holds. Writes nothing
//   release  allows UniXNU to copy visionOS's Data there (ufs=6): two blocks, one at each end. Only when the filesystem ends before the area, was checked since it was
//            made smaller, and there is no Data yet
//   clear    takes back a release and Data's markers: UniXNU leaves the area alone from then on. visionOS's Data is lost with it. Before a factory reset
//   grow     writes the blocks that grow.py found changed when it made a copy of Data larger on the Mac. Only when each block still is what it was in that copy (or
//            what it is to be: after an interruption, the same again). The markers go first and come back last, so that no image uses a half-written Data
// The places are those of package/NiobeUfs.h, which the kernel is built with.
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>
#include "../../package/NiobeUfs.h"
using namespace niobe_ufs;
#ifndef O_DIRECT
#define O_DIRECT 0
#endif

alignas(4096) static uint8_t block[2 * kBlock];
static int stop(const char *why) {fprintf(stderr, "STOP: %s (%s)\n", why, strerror(errno)); return 1;}
static bool get(int fd, uint64_t at, uint32_t blocks = 1) {return pread(fd, block, blocks * kBlock, off_t(at * kBlock)) == ssize_t(blocks * kBlock);}

// The file of grow.py: "AXRPGROW", 1, the number of blocks, Data's size in blocks before and after, the partition's GUID; then for each block its place on the disk,
// checksums of what was there and of what comes, and the 4096 bytes. The first checksum counts only with a 1 in the last word: behind the old Data anything may lie.
struct Piece {uint32_t at, was, is, known; uint8_t data[kBlock];};
static int grow(int raw, const char *path) {
    alignas(4096) static uint8_t now[kBlock], out[kBlock];
    static uint8_t head[40];
    static Piece piece;
    FILE *f = fopen(path, "rb");
    if (!f || fread(head, sizeof head, 1, f) != 1 || memcmp(head, "AXRPGROW", 8) || le32(head + 8) != 1) return stop("not a file of grow.py");
    const uint32_t count = le32(head + 12);
    const uint8_t *const guid = head + 24;
    const Disk *before = nullptr, *after = nullptr;
    for (const Disk &d : kDisks) {if (d.blocks == le32(head + 16)) before = &d; if (d.blocks == le32(head + 20)) after = &d;}
    if (!before || !after || before->blocks >= after->blocks) return stop("other sizes than this program knows");
    const auto read = [&](uint32_t at) {return pread(raw, now, kBlock, off_t(at - kUserdata.first) * kBlock) == ssize_t(kBlock);};
    const auto write = [&](uint32_t at, const uint8_t *data) {
        memcpy(out, data, kBlock);
        return mayWrite(kArea, at, 1) && pwrite(raw, out, kBlock, off_t(at - kUserdata.first) * kBlock) == ssize_t(kBlock);
    };
    unsigned old = 0, none = 0, done = 0;
    for (const uint32_t at : kMarkers) {
        if (!read(at)) return stop("the area is not to be read");
        old += isMarker(now, guid, *before);
        done += isMarker(now, guid, *after);
        bool zero = true;
        for (const uint8_t b : now) zero = zero && !b;
        none += zero;
    }
    if (done == 2) {puts("Data has this size already: nothing is written"); return 0;}
    if (old + none + done != 2) return stop("the markers are not those of this Data: nothing is written");
    for (int pass = 0; pass < 3; ++pass) {              // 0 looks at everything, 1 writes, 2 reads back
        if (pass == 1) {
            memset(piece.data, 0, kBlock);
            for (const uint32_t at : kMarkers) if (!write(at, piece.data)) return stop("a marker is not written");
            if (fsync(raw)) return stop("fsync");
        }
        fseek(f, sizeof head, SEEK_SET);
        for (uint32_t i = 0, last = 0; i < count; ++i) {
            if (fread(&piece, sizeof piece, 1, f) != 1) return stop("the file is too short");
            if (piece.at <= last || piece.at <= kMarkers[0] || piece.at >= kMarkers[1] || !mayWrite(kArea, piece.at, 1) || crc32(piece.data, kBlock) != piece.is) return stop("the file is damaged");
            last = piece.at;
            if (pass == 1) {if (!write(piece.at, piece.data)) return stop("a block is not written"); continue;}
            if (!read(piece.at)) return stop("a block is not to be read");
            const uint32_t there = crc32(now, kBlock);
            if (there != piece.is && (pass || (piece.known && there != piece.was))) {
                fprintf(stderr, "block %u\n", piece.at);
                return stop(pass ? "what was written does not come back: do the same again" : "Data has changed since the copy was made: nothing is written");
            }
        }
        if (!pass && fgetc(f) != EOF) return stop("the file is too long");
        if (pass && fsync(raw)) return stop("fsync");
    }
    makeMarker(piece.data, guid, *after);
    for (const uint32_t at : kMarkers) if (!write(at, piece.data) || fsync(raw) || !read(at) || !isMarker(now, guid, *after)) return stop("a marker is not written: do the same again");
    printf("grown: %u blocks written and read back, Data has %u blocks now\n", count, after->blocks);
    return 0;
}

// `raw`: the partition userdata as it is on the disk. `plain`: the same behind Android's encryption, where the filesystem can be read.
int area(int raw, int plain, const char *what, const char *file) {
    if (!get(plain, 0, 2) || memcmp(block + 1024, block + kBlock + 1024, kBlock - 1024) || le32(block + 1024) != 0xf2f52010) return stop("no f2fs with two equal superblocks");
    const uint64_t ends = le64(block + 1024 + 36), from = kArea.first - kUserdata.first;
    const uint32_t cp = le32(block + 1024 + 76);
    if (!get(plain, cp)) return stop("the checkpoint is not to be read");
    uint64_t version = le64(block);
    uint32_t flags = le32(block + 132);
    if (!get(plain, cp + 512)) return stop("the checkpoint is not to be read");
    if (le64(block) > version) flags = le32(block + 132);
    printf("the filesystem has %llu blocks, the area begins at %llu: %s\n", (unsigned long long)ends, (unsigned long long)from, ends <= from ? "free" : "ANDROID'S OWN DATA");
    unsigned free = 0, data = 0;
    for (const uint32_t at : kMarkers) {
        if (!get(raw, at - kUserdata.first)) return stop("the area is not to be read");
        if (isPermit(block)) ++free;
        if (!memcmp(block, "AXRPDATA", 8)) ++data;
    }
    printf("it holds: %s\n", data == 2 ? "visionOS's Data" : free == 2 ? "a release, no Data yet" : data || free ? "half a marker" : "nothing of ours");
    if (!strcmp(what, "look")) return 0;
    if (ends > from) return stop("the filesystem reaches into the area: nothing is written");
    if (!strcmp(what, "grow")) return flags & 0x10 ? stop("the filesystem still waits for its check: restart Android first") : grow(raw, file);
    const bool release = !strcmp(what, "release");
    if (!release && strcmp(what, "clear")) return stop("look, release, clear or grow FILE");
    if (release && data) return stop("there is Data already: nothing is written");
    if (release && (flags & 0x10)) return stop("the filesystem still waits for its check: restart Android first");
    if (!release && !data && !free) {puts("nothing to clear"); return 0;}
    alignas(4096) static uint8_t want[kBlock];
    if (release) makePermit(want);
    for (const uint32_t at : kMarkers) {
        if (!mayWrite(kArea, at, 1) || pwrite(raw, want, kBlock, off_t(at - kUserdata.first) * kBlock) != ssize_t(kBlock) || fsync(raw)) return stop("not written");
        if (!get(raw, at - kUserdata.first) || memcmp(block, want, kBlock)) return stop("what was written does not come back");
    }
    puts(release ? "released: an image with ufs=6 may copy Data there" : "cleared: UniXNU leaves the area alone");
    return 0;
}

#ifdef AREA_TEST
int main(int n, char **v) {const int raw = open(v[2], O_RDWR), plain = open(v[3], O_RDONLY); return raw < 0 || plain < 0 ? 2 : area(raw, plain, v[1], n > 4 ? v[4] : "");}
#else
#include <linux/fs.h>
static unsigned long long number(const char *path) {FILE *f = fopen(path, "r"); unsigned long long n = 0; if (f) {if (fscanf(f, "%llu", &n) != 1) n = 0; fclose(f);} return n;}
int main(int n, char **v) {
    if (n != (n > 1 && !strcmp(v[1], "grow") ? 3 : 2)) {fprintf(stderr, "area look|release|clear|grow FILE\n"); return 2;}
    char part[256], path[320], source[256] = "", line[1024];
    if (!realpath("/dev/block/by-name/userdata", part)) return stop("no userdata");
    const char *name = strrchr(part, '/') + 1;
    snprintf(path, sizeof path, "/sys/class/block/%s/start", name);
    const unsigned long long first = number(path) / 8;
    snprintf(path, sizeof path, "/sys/class/block/%s/size", name);
    if (first != kUserdata.first || number(path) / 8 != kUserdata.blocks) return stop("userdata lies elsewhere than on this puck: not for this device");
    FILE *mounts = fopen("/proc/mounts", "r");
    while (mounts && fgets(line, sizeof line, mounts)) {
        char from[256], on[256], type[32];
        if (sscanf(line, "%255s %255s %31s", from, on, type) == 3 && !strcmp(on, "/data") && !strcmp(type, "f2fs") && !realpath(from, source)) return stop("/data's device");
    }
    if (mounts) fclose(mounts);
    // The mounted device must be userdata itself behind the encryption: the only thing below it.
    snprintf(path, sizeof path, "/sys/class/block/%s/slaves/%s", source[0] ? strrchr(source, '/') + 1 : "?", name);
    struct stat st, data, dev;
    if (stat(path, &st)) return stop("/data is not on userdata");
    const int raw = open(part, (strcmp(v[1], "look") ? O_RDWR : O_RDONLY) | O_DIRECT | O_CLOEXEC), plain = open(source, O_RDONLY | O_DIRECT | O_CLOEXEC);
    uint64_t bytes = 0;
    if (raw < 0 || plain < 0 || stat("/data", &data) || fstat(plain, &dev) || data.st_dev != dev.st_rdev) return stop("the devices cannot be opened");
    if (ioctl(plain, BLKGETSIZE64, &bytes) || bytes != uint64_t(kUserdata.blocks) * kBlock) return stop("the encrypted device has another size");
    return area(raw, plain, v[1], v[n - 1]);
}
#endif
