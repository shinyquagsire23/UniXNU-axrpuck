// SPDX-License-Identifier: BSD-2-Clause-Patent
// shrink DIR DEVICE OLD_BLOCKS CUT_BLOCKS [write]: makes the f2fs mounted at DIR smaller by CUT_BLOCKS (4096 bytes each), through the kernel's own resize call, and
// has it checked and repaired at the next start. The partition table is not touched. Without `write` it only checks. See SHRINK.md for why the check is needed.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/fs.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/statfs.h>
#include <unistd.h>

enum {kBlock = 4096, kSegment = 512};
static int stop(const char *why) {fprintf(stderr, "STOP: %s (%s)\n", why, strerror(errno)); return 1;}
static uint32_t le32(const uint8_t *p) {return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;}
static uint64_t le64(const uint8_t *p) {return le32(p) | (uint64_t)le32(p + 4) << 32;}

// Both superblocks, past the page cache; the filesystem's size in blocks, or 0.
static uint64_t size(int dev, uint32_t *checkpoint) {
    static uint8_t s[2 * kBlock] __attribute__((aligned(kBlock)));
    if (pread(dev, s, sizeof s, 0) != sizeof s) return 0;
    const uint8_t *a = s + 1024, *b = s + kBlock + 1024;
    if (memcmp(a, b, kBlock - 1024) || le32(a) != 0xf2f52010 || le32(a + 16) != 12 || le32(a + 20) != 9 || le32(a + 24) != 1 || le32(a + 28) != 1) return 0;
    *checkpoint = le32(a + 76);                                                              // cp_blkaddr
    return le64(a + 36);
}
// The flags of the newer of the two checkpoints.
static uint32_t flags(int dev, uint32_t at) {
    static uint8_t c[2][kBlock] __attribute__((aligned(kBlock)));
    if (pread(dev, c[0], kBlock, (off_t)at * kBlock) != kBlock || pread(dev, c[1], kBlock, (off_t)(at + kSegment) * kBlock) != kBlock) return 0;
    return le32(c[le64(c[1]) > le64(c[0])] + 132);
}

int main(int n, char **v) {
    if (n < 5 || n > 6 || (n == 6 && strcmp(v[5], "write"))) {fprintf(stderr, "shrink DIR DEVICE OLD_BLOCKS CUT_BLOCKS [write]\n"); return 2;}
    const uint64_t old = strtoull(v[3], 0, 10), cut = strtoull(v[4], 0, 10);
    uint64_t bytes = 0, request = (old - cut) / kSegment * kSegment;
    uint32_t cp = 0, how = 4;                                                                // F2FS_GOING_DOWN_NEED_FSCK
    struct stat d, m;
    struct statfs fs;
    const int dir = open(v[1], O_RDONLY | O_DIRECTORY), dev = open(v[2], O_RDONLY | O_DIRECT);
    if (dir < 0 || dev < 0 || fstat(dir, &m) || fstat(dev, &d) || !S_ISBLK(d.st_mode) || m.st_dev != d.st_rdev) return stop("DIR is not the mounted DEVICE");
    if (!cut || cut % kSegment || cut >= old / 2) return stop("cut whole segments of 512 blocks, less than half");
    if (ioctl(dev, BLKGETSIZE64, &bytes) || bytes / kBlock != old || size(dev, &cp) != old) return stop("not the size it should have");
    if (fstatfs(dir, &fs) || fs.f_type != 0xf2f52010 || fs.f_bavail < cut + cut / 4) return stop("not enough room");
    if (flags(dev, cp) & 0x10) return stop("it already waits for a check: restart first");
    printf("%s: %llu blocks, %llu free; new size %llu, checkpoint flags %#x\n", v[1], (unsigned long long)old, (unsigned long long)fs.f_bavail, (unsigned long long)(old - cut), flags(dev, cp));
    if (n == 5) {puts("only looked"); return 0;}
    if (syncfs(dir) || ioctl(dir, _IOW(0xf5, 16, uint64_t), &request)) return stop("the resize was refused; nothing is lost, the size is the old one");
    const int marked = ioctl(dir, _IOR('X', 125, uint32_t), &how);
    syncfs(dir);
    const uint64_t now = size(dev, &cp);
    const uint32_t f = flags(dev, cp);
    printf("size %llu, checkpoint flags %#x\n", (unsigned long long)now, f);
    if (now != old - cut) return stop("ANOTHER SIZE THAN ASKED FOR: do not restart, look first");
    if (marked || !(f & 0x10)) return stop("NOT MARKED FOR A CHECK: do not restart, look first");
    puts("smaller, and marked for a check: restart now");
    return 0;
}
