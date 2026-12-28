/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The puck's internal storage controller: addresses and what may be asked of it. scripts/check-ufs-host.py tests this file as the kernel builds it.
 *
 * Sources: the live device tree (ufshc@1d84000, ufsphy_mem@1d80000, gdsc@177004, gdsc@19e000, iommus 0x60), the vendor's gcc-niobe.c for the clock
 * branches (the bus clock is at 0x770e8 here, not at the SM8550's 0x770e4), JEDEC UFSHCI for the controller's registers. */
#ifndef NIOBE_UFS_H
#define NIOBE_UFS_H
#include <stdint.h>
namespace niobe_ufs {
constexpr uint64_t kHost = 0x1d84000, kGccUfs = 0x177000, kPhyGdsc = 0x19e000;
constexpr uint32_t kHostBytes = 0x3000, kGccUfsBytes = 0x1000, kPhyGdscBytes = 0x1000;
constexpr uint16_t kStream = 0x60;

// Offsets in kGccUfs.
constexpr uint32_t kReset = 0x000, kHostGdsc = 0x004;
struct Branch {const char *name; uint32_t at;};
constexpr Branch kBranches[] = {
    {"axi", 0x018}, {"ahb", 0x024}, {"tx0", 0x028}, {"rx0", 0x02c}, {"unipro", 0x068}, {"ice", 0x074}, {"aux", 0x0b0}, {"rx1", 0x0cc}, {"aggre", 0x0e8},
};
constexpr uint32_t kAhb = 0x024, kEnable = 1, kPowerOn = 1u << 31;

// The controller may be read only when it has power, is out of reset and its register clock is on: a read without them ends in a bus error.
constexpr bool readable(uint32_t hostGdsc, uint32_t ahb, uint32_t reset) {return (hostGdsc & kPowerOn) && (ahb & kEnable) && !(reset & 1);}

// UFSHCI registers that are read. None of them changes anything by being read.
constexpr Branch kHostRegisters[] = {
    {"cap", 0x00}, {"mcqcap", 0x04}, {"version", 0x08}, {"ahit", 0x18}, {"is", 0x20}, {"ie", 0x24}, {"hcs", 0x30}, {"hce", 0x34}, {"list", 0x50}, {"list-hi", 0x54},
    {"doorbell", 0x58}, {"run", 0x60}, {"tm-list", 0x70}, {"tm-list-hi", 0x74}, {"tm-doorbell", 0x78}, {"tm-run", 0x80},
    {"link-command", 0x90}, {"link-arg1", 0x94}, {"link-arg2", 0x98}, {"link-arg3", 0x9c}, {"queue-mode", 0x300},
};

// ---- What may be written to the controller: its interrupt status and mask, the request list's address, run/stop and doorbell. Not the enable (0x34),
// nor anything of the PHY, the clocks or the power: those stay as the boot firmware left them. One link command is allowed, see below.
constexpr uint32_t kIs = 0x20, kIe = 0x24, kHcs = 0x30, kHce = 0x34, kList = 0x50, kListHi = 0x54, kDoorbell = 0x58, kRun = 0x60, kTmDoorbell = 0x78;
constexpr bool writable(uint32_t at) {return at == kIs || at == kIe || at == kList || at == kListHi || at == kDoorbell || at == kRun;}
// The boot firmware may hand the link over in hibernate, where a request waits for ever. The command register keeps the last link command: only when that
// was "enter hibernate" (0x17) and it succeeded is "leave hibernate" (0x18) sent, as Linux does after each idle time. It reaches no stored data.
constexpr uint32_t kLinkCommand = 0x90, kLinkArg2 = 0x98, kLinkSleep = 0x17, kLinkWake = 0x18, kIsAwake = 1u << 5, kIsLinkDone = 1u << 10;
constexpr bool asleep(uint32_t command, uint32_t arg2) {return (command & 0xff) == kLinkSleep && !(arg2 & 0xff);}
constexpr bool wokeWell(uint32_t hcs) {return (hcs >> 8 & 7) == 1 && (hcs & 0xf) == 0xf;}   // power mode change: done, local
constexpr uint32_t kHcsReady = 0xf;             // device present, both lists ready, link commands ready
constexpr uint32_t kIsFatal = 0x00071804;       // errors of the link, device, protocol, controller, bus and encryption (UE DFES UTPES HCFES SBFES CEFES)
constexpr uint32_t kIsLinkError = 1u << 2;       // UE alone, with a good answer: the link has repeated a damaged frame
constexpr bool adoptable(uint32_t hce, uint32_t hcs, uint32_t is, uint32_t doorbell, uint32_t tmDoorbell) {
    return (hce & 1) && (hcs & kHcsReady) == kHcsReady && !(is & kIsFatal) && !doorbell && !tmDoorbell;
}

// ---- The storage: logical unit 0 in 4096-byte blocks. Only these blocks are ever asked for; the partitions are also looked up in the table by name.
constexpr uint32_t kBlock = 4096, kUnitBlocks = 121774080, kMostBlocks = 256;
struct Extent {const char *name; uint32_t first, blocks;};
constexpr Extent kTable = {"partition table", 0, 6};
constexpr Extent kExtents[] = {{"rawdump", 4219432, 4325376}, {"testparti", 8544808, 1048576}};
constexpr Extent kUserdata = {"userdata", 9593384, 112180691};                               // Android's; only its place is compared
// The last 64 GiB of userdata, behind the end of Android's filesystem (made smaller on 2026-12-27: 95403475 blocks). Nothing but this driver uses them.
constexpr Extent kArea = {"ours in userdata", 9593384 + 95403475, 16777216};
constexpr bool inside(const Extent &e, uint32_t lba, uint32_t blocks) {return blocks && lba >= e.first && blocks <= e.blocks && lba - e.first <= e.blocks - blocks;}
constexpr bool mayRead(uint32_t lba, uint32_t blocks) {
    return blocks <= kMostBlocks && (inside(kTable, lba, blocks) || inside(kExtents[0], lba, blocks) || inside(kExtents[1], lba, blocks) || inside(kArea, lba, blocks));
}
static_assert(inside(kUserdata, kArea.first, kArea.blocks) && kArea.first + kArea.blocks == kUserdata.first + kUserdata.blocks, "the end of userdata");

// The only blocks that are ever written (the user's yes of 2026-12-27 for each): 64 MiB in the middle of testparti with the pattern below (ufs=3), and
// kArea (ufs=5 and 6). One of them at a time: `out` says which.
constexpr Extent kWritten = {"write test", 8544808 + 524288, 16384};
constexpr bool mayWrite(const Extent &out, uint32_t lba, uint32_t blocks) {
    return blocks <= kMostBlocks && inside(out, lba, blocks) && ((inside(kWritten, lba, blocks) && inside(kExtents[1], lba, blocks)) || inside(kArea, lba, blocks));
}
// The pattern: 512 words a block, each from its own place on the disk, so that a block in a wrong place or an old one is seen (splitmix64).
constexpr uint64_t patternWord(uint32_t lba, uint32_t word) {
    uint64_t z = ((uint64_t(lba) << 9 | word) + 1) * 0x9e3779b97f4a7c15ull;
    z = (z ^ z >> 30) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ z >> 27) * 0x94d049bb133111ebull;
    return z ^ z >> 31;
}

// ---- Requests. One at a time, in slot 0. The memory the controller sees: the list, the command (request, response, one data pointer per 128 KiB), the data.
constexpr uint32_t kBus = 0x40000000, kMemory = 2u << 20, kCommandAt = 0x1000, kResponseAt = 512, kPointersAt = 1024, kCommandBytes = 2048, kDataAt = 0x100000;
constexpr uint32_t kPiece = 128u << 10, kResponseBytes = 512;
// Wake: the boot firmware leaves the storage chip in power-down (0x33), where it answers but does not read. START STOP UNIT with the condition "active" to
// the device unit, as Linux sends it (ufshcd_set_dev_pwr_mode): the present power state only, no stored data and no setting; gone with a reset.
constexpr uint8_t kDeviceUnit = 0xd0;
constexpr uint32_t kActive = 0x11, kPowerDown = 0x33;
// Write is with FUA: done means on the medium. WriteBack may stay in the chip's cache until Flush (SYNCHRONIZE CACHE, the whole unit).
enum class Ask : uint8_t {Ping, PowerMode, Ready, Capacity, Read, Wake, Write, WriteBack, Flush};

inline void be32(uint8_t *at, uint32_t v) {at[0] = uint8_t(v >> 24); at[1] = uint8_t(v >> 16); at[2] = uint8_t(v >> 8); at[3] = uint8_t(v);}
inline uint32_t be32(const uint8_t *at) {return uint32_t(at[0]) << 24 | uint32_t(at[1]) << 16 | uint32_t(at[2]) << 8 | at[3];}
inline void le32(uint8_t *at, uint32_t v) {at[0] = uint8_t(v); at[1] = uint8_t(v >> 8); at[2] = uint8_t(v >> 16); at[3] = uint8_t(v >> 24);}
inline uint32_t le32(const uint8_t *at) {return uint32_t(at[3]) << 24 | uint32_t(at[2]) << 16 | uint32_t(at[1]) << 8 | at[0];}
inline uint64_t le64(const uint8_t *at) {return uint64_t(le32(at + 4)) << 32 | le32(at);}

// Writes the request into zeroed list and command memory; the bytes the answer brings, or ~0 when it may not be asked.
inline uint32_t build(uint8_t *list, uint8_t *command, Ask ask, uint32_t lba, uint32_t blocks) {
    uint32_t bytes = 0;
    switch (ask) {
        case Ask::Ping: break;                                                               // NOP OUT
        case Ask::PowerMode: command[0] = 0x16; command[5] = 0x01; command[12] = 0x03; command[13] = 0x02; break;   // read attribute bCurrentPowerMode
        case Ask::Ready: command[0] = 0x01; break;                                           // TEST UNIT READY: an all-zero command block
        case Ask::Capacity: command[0] = 0x01; command[16] = 0x25; bytes = 8; break;
        case Ask::Read:
            if (!mayRead(lba, blocks)) return ~0u;
            command[0] = 0x01; command[16] = 0x28; be32(command + 18, lba); command[23] = uint8_t(blocks >> 8); command[24] = uint8_t(blocks);
            bytes = blocks * kBlock;
            break;
        case Ask::Write:
        case Ask::WriteBack:
            if (!mayWrite(kWritten, lba, blocks) && !mayWrite(kArea, lba, blocks)) return ~0u;
            command[0] = 0x01; command[16] = 0x2a; command[17] = ask == Ask::Write ? 0x08 : 0; be32(command + 18, lba); command[23] = uint8_t(blocks >> 8); command[24] = uint8_t(blocks);
            bytes = blocks * kBlock;
            break;
        case Ask::Flush: command[0] = 0x01; command[16] = 0x35; break;
        case Ask::Wake: command[0] = 0x01; command[2] = kDeviceUnit; command[16] = 0x1b; command[20] = 0x10; break;
        default: return ~0u;
    }
    const bool out = ask == Ask::Write || ask == Ask::WriteBack;
    if (bytes) {command[1] = out ? 0x20 : 0x40; be32(command + 12, bytes);}
    uint32_t pointers = 0;
    for (uint32_t at = 0; at < bytes; at += kPiece, ++pointers) {
        uint8_t *p = command + kPointersAt + 16 * pointers;
        le32(p, kBus + kDataAt + at);
        le32(p + 12, (bytes - at < kPiece ? bytes - at : kPiece) - 1);
    }
    le32(list, 1u << 28 | (bytes ? out ? 1u : 2u : 0u) << 25);
    le32(list + 8, 0xf);                                                                     // no result yet
    le32(list + 16, kBus + kCommandAt);
    le32(list + 24, kResponseBytes / 4 | (kResponseAt / 4) << 16);
    le32(list + 28, pointers | (kPointersAt / 4) << 16);
    return bytes;
}

// Reads the finished bytes again, not knowing what was meant: true only for one of the requests above. Data goes out only with `area`, for a write
// into it; without it a write and a flush are refused like any unknown request.
inline bool harmless(const uint8_t *list, const uint8_t *command, const Extent *area = nullptr) {
    const uint32_t word = le32(list), pointers = le32(list + 28) & 0xffff;
    const bool in = word == (1u << 28 | 2u << 25);
    const bool out = area && word == (1u << 28 | 1u << 25);
    if (!in && !out && word != 1u << 28) return false;                                       // nothing else, no encryption
    if (out != (command[0] == 0x01 && command[16] == 0x2a)) return false;
    if (le32(list + 4) || le32(list + 12) || le32(list + 16) != kBus + kCommandAt || le32(list + 20) || le32(list + 24) != (kResponseBytes / 4 | (kResponseAt / 4) << 16) ||
        le32(list + 28) >> 16 != kPointersAt / 4 || (in || out) != (pointers != 0) || pointers > kMostBlocks * kBlock / kPiece) return false;
    if (command[2] != (command[0] == 0x01 && command[16] == 0x1b ? kDeviceUnit : 0) || command[3] || command[4] || command[1] != (in ? 0x40 : out ? 0x20 : 0)) return false;   // unit 0 (the device unit for the wake), tag 0
    const uint32_t bytes = be32(command + 12);
    uint32_t zeroFrom = 12;
    if (command[0] == 0x00) {
        if (in || command[5]) return false;
    } else if (command[0] == 0x16) {
        if (in || command[5] != 0x01 || command[12] != 0x03 || command[13] != 0x02) return false;
        zeroFrom = 14;
    } else if (command[0] == 0x01) {
        if (command[5]) return false;
        const uint32_t lba = be32(command + 18), blocks = uint32_t(command[23]) << 8 | command[24];
        if (command[16] == 0x00) {if (in || bytes) return false; zeroFrom = 16;}
        else if (command[16] == 0x1b) {if (in || bytes || command[17] || command[18] || command[19] || command[20] != 0x10) return false; zeroFrom = 21;}
        else if (command[16] == 0x25) {if (!in || bytes != 8) return false; zeroFrom = 17;}
        else if (command[16] == 0x28) {if (!in || command[17] || command[22] || !mayRead(lba, blocks) || bytes != blocks * kBlock) return false; zeroFrom = 25;}
        else if (command[16] == 0x35) {if (!area || in || out || bytes) return false; zeroFrom = 17;}
        else if (command[16] == 0x2a) {if (!out || (command[17] && command[17] != 0x08) || command[22] || !mayWrite(*area, lba, blocks) || bytes != blocks * kBlock) return false; zeroFrom = 25;}
        else return false;
    } else return false;
    for (uint32_t i = 6; i < 12; ++i) if (command[i]) return false;
    for (uint32_t i = zeroFrom; i < kPointersAt; ++i) if (command[i]) return false;
    uint32_t total = 0;
    for (uint32_t i = 0; i < pointers; ++i) {
        const uint8_t *p = command + kPointersAt + 16 * i;
        const uint32_t piece = le32(p + 12) + 1;
        if (le32(p) != kBus + kDataAt + total || le32(p + 4) || le32(p + 8) || !piece || piece > kPiece) return false;
        total += piece;
    }
    return total == (in || out ? bytes : 0);
}

// 0 when the answer belongs to the request and says it worked; else where it differs. A failed SCSI command gives 0x100 | status.
inline uint32_t judge(const uint8_t *list, const uint8_t *command) {
    const uint8_t *answer = command + kResponseAt;
    if (le32(list + 8) & 0xff) return 1;
    if (answer[0] != (command[0] | 0x20)) return 2;                                          // 0x20, 0x36, 0x21
    if (answer[2] != command[2] || answer[3]) return 3;
    if (answer[6]) return 4;
    if (command[0] == 0x01 && answer[7]) return 0x100u | answer[7];
    if (command[0] == 0x01 && ((answer[1] & 0x60) || be32(answer + 12))) return 5;           // more or fewer bytes than asked for
    if (command[0] == 0x16 && (answer[12] != 0x03 || answer[13] != 0x02)) return 6;
    return 0;
}

// ---- visionOS's system partition, packed into rawdump by tools/puck_rootimg/pack_sparse.py of the workspace ("UNXSPRS1": a header, a map of 1 MiB pieces,
// the pieces that are not all zero). On the host's disk it lies at sector 2048. Both are checked against the host before a read is answered from here.
constexpr uint64_t kSystemSector = 2048, kSystemBytes = 17842569216ull;
constexpr uint32_t kSystemPieces = 17016, kPieceBlocks = 256, kHole = ~0u, kMapBlocks = (kSystemPieces * 4 + kBlock - 1) / kBlock;
struct Packed {uint32_t stored, dataBlock;};
// The header's own fields; its checksums (SHA-256 of bytes 0 to 0x70 at 0x70, of the map at 0x50) are the caller's to compare.
inline bool readPacked(const uint8_t *h, Packed *p) {
    static const char magic[] = "UNXSPRS1";
    for (unsigned i = 0; i < 8; ++i) if (h[i] != uint8_t(magic[i])) return false;
    const uint32_t stored = le32(h + 28);
    const uint64_t data = le64(h + 40);
    if (le32(h + 8) != 1 || le32(h + 12) != kPieceBlocks * kBlock || le64(h + 16) != kSystemBytes || le32(h + 24) != kSystemPieces || le64(h + 32) != kBlock) return false;
    if (!stored || stored > kSystemPieces || data % kBlock || data < uint64_t(1 + kMapBlocks) * kBlock || data > uint64_t(16) << 20) return false;
    *p = {stored, uint32_t(data / kBlock)};
    return uint64_t(p->dataBlock) + uint64_t(stored) * kPieceBlocks <= kExtents[0].blocks;
}
// Whether a read of the disk lies in the system partition; *block is the first block it touches, counted from the partition's start.
constexpr bool inSystem(uint64_t sector, uint64_t count, uint32_t *block) {
    if (sector < kSystemSector || !count || count > kSystemBytes / 512 || sector - kSystemSector > kSystemBytes / 512 - count) return false;
    *block = uint32_t((sector - kSystemSector) / 8);
    return true;
}
constexpr bool touchesSystem(uint64_t sector, uint64_t count) {return sector < kSystemSector + kSystemBytes / 512 && sector + count > kSystemSector;}
// Where block `block` of the system lies: a block of the disk, kHole for zeros, 0 when the map is wrong. *run: how many follow it in the same piece.
inline uint32_t place(const Packed &p, const uint32_t *map, uint32_t block, uint32_t *run) {
    *run = kPieceBlocks - block % kPieceBlocks;
    if (block / kPieceBlocks >= kSystemPieces) return 0;
    const uint32_t at = map[block / kPieceBlocks];
    if (at == kHole) return kHole;
    return at < p.stored ? kExtents[0].first + p.dataBlock + at * kPieceBlocks + block % kPieceBlocks : 0;
}

// ---- visionOS's Data partition in kArea, block for block from kDataFirst on. A marker in the first and in the last block of kArea says that it is there and
// complete. Android formats or discards the area only with a factory reset, and then the markers are gone. Its own superblock says nothing here: Android encrypts it.
constexpr uint64_t kDataSector = 34850816;       // on the host's disk
constexpr uint32_t kDataFirst = 104996864, kMarkers[] = {kArea.first, kArea.first + kArea.blocks - 1};
constexpr uint32_t kEdgeSectors = 2048, kEdgeBlocks = kEdgeSectors / 8;
struct Region {uint64_t sector, sectors; uint32_t first; bool writes;};
constexpr bool within(const Region &r, uint64_t sector, uint64_t count) {return count && sector >= r.sector && count <= r.sectors && sector - r.sector <= r.sectors - count;}
// The disk by the size of its Data: 16 GiB as it is copied from the host, or all of the area (scripts/storage/grow.py). The markers, the record and the partition table
// all say which, and must agree.
// Behind Data: a record, and the disk's first and last MiB, so that no host is needed (Record, below).
struct Disk {
    uint32_t blocks;
    constexpr uint64_t dataSectors() const {return uint64_t(blocks) * 8;}
    constexpr uint64_t sectors() const {return kDataSector + dataSectors() + kEdgeSectors;}
    constexpr uint32_t recordAt() const {return kDataFirst + blocks;}
    constexpr Region data() const {return {kDataSector, dataSectors(), kDataFirst, true};}
    constexpr Region head() const {return {0, kEdgeSectors, recordAt() + 256, false};}
    constexpr Region tail() const {return {sectors() - kEdgeSectors, kEdgeSectors, recordAt() + 512, false};}
    constexpr bool touchesData(uint64_t sector, uint64_t count) const {return sector < kDataSector + dataSectors() && sector + count > kDataSector;}
    constexpr bool fits() const {return blocks % kPieceBlocks == 0 && tail().first + kEdgeBlocks <= kMarkers[1];}
};
constexpr Disk kDisks[] = {{4194304}, {16776192}};
static_assert(kDataFirst % kPieceBlocks == 0 && kDataFirst > kMarkers[0] && kDisks[0].fits() && kDisks[1].fits(), "Data and what is behind it between the markers");
static_assert(kSystemSector == kEdgeSectors && kSystemSector + kSystemBytes / 512 == kDataSector, "head, system, Data, tail");
// Before Data is first copied there (ufs=6), both places hold this instead: written from Android by scripts/storage/area.cpp, which has seen that the filesystem ends
// before the area. On a puck whose filesystem still fills its partition the area is Android's live data, and only Android can tell the two apart.
inline uint32_t crc32(const uint8_t *data, uint32_t bytes, bool header = false);
inline void makePermit(uint8_t *b) {
    static const char magic[] = "AXRPFREE";
    for (uint32_t i = 0; i < kBlock; ++i) b[i] = 0;
    for (unsigned i = 0; i < 8; ++i) b[i] = uint8_t(magic[i]);
    le32(b + 8, 1); le32(b + 12, kArea.first); le32(b + 16, kArea.blocks); le32(b + 20, kUserdata.first); le32(b + 24, kUserdata.blocks);
    le32(b + 64, crc32(b, 64));
}
inline bool isPermit(const uint8_t *b) {
    static uint8_t want[kBlock];                                                             // one caller, before the disk exists
    makePermit(want);
    for (uint32_t i = 0; i < kBlock; ++i) if (b[i] != want[i]) return false;
    return true;
}
// ufs=7, a rehearsal: this puck as one without any of it. What says that something is there is looked for in the write test's area, which holds a pattern
// and so looks like Android's encrypted data.
constexpr uint32_t elsewhere(uint32_t lba) {return kWritten.first + lba % (kWritten.blocks - kMostBlocks);}

// The rest of the disk, so that no host is needed: its first and its last MiB (the partition table twice), behind Data, and a record with the checksums of both and
// of samples of the packed system. Written once, from the host's disk, when the system and Data here are good; the record last.
struct Record {uint64_t head, tail, system;};
inline void le64(uint8_t *at, uint64_t v) {le32(at, uint32_t(v)); le32(at + 4, uint32_t(v >> 32));}
inline void makeRecord(uint8_t *b, const Record &r, const Disk &disk) {
    static const char magic[] = "AXRPDISK";
    for (uint32_t i = 0; i < kBlock; ++i) b[i] = 0;
    for (unsigned i = 0; i < 8; ++i) b[i] = uint8_t(magic[i]);
    le32(b + 8, 1); le32(b + 12, disk.head().first); le64(b + 16, disk.sectors()); le64(b + 24, r.head); le64(b + 32, r.tail); le64(b + 40, r.system);
    le32(b + 48, crc32(b, 48));
}
inline bool readRecord(const uint8_t *b, Record *r, const Disk &disk) {
    static uint8_t want[kBlock];                                                             // one caller, before the disk exists
    *r = {le64(b + 24), le64(b + 32), le64(b + 40)};
    makeRecord(want, *r, disk);
    for (uint32_t i = 0; i < kBlock; ++i) if (b[i] != want[i]) return false;
    return true;
}
// `guid`: the partition's own on the disk.
inline void makeMarker(uint8_t *b, const uint8_t *guid, const Disk &disk) {
    static const char magic[] = "AXRPDATA";
    for (uint32_t i = 0; i < kBlock; ++i) b[i] = 0;
    for (unsigned i = 0; i < 8; ++i) b[i] = uint8_t(magic[i]);
    le32(b + 8, 1); le32(b + 12, kArea.first); le32(b + 16, kArea.blocks); le32(b + 20, kDataFirst); le32(b + 24, disk.blocks);
    for (unsigned i = 0; i < 16; ++i) b[32 + i] = guid[i];
    le32(b + 64, crc32(b, 64));
}
inline bool isMarker(const uint8_t *b, const uint8_t *guid, const Disk &disk) {
    static uint8_t want[kBlock];                                                             // one caller, before the disk exists
    makeMarker(want, guid, disk);
    for (uint32_t i = 0; i < kBlock; ++i) if (b[i] != want[i]) return false;
    return true;
}
// The second entry of a disk's table (sectors 0 to 33): the disk whose Data lies there, or null. *guid points into it.
inline const Disk *hostData(const uint8_t *sectors, const uint8_t **guid) {
    const uint8_t *h = sectors + 512, *e = sectors + 1024 + 128;
    *guid = e + 16;
    if (le32(h) != 0x20494645 || le32(h + 4) != 0x54524150 || le64(h + 72) != 2 || le32(h + 84) != 128 || le64(e + 32) != kDataSector) return nullptr;
    for (const Disk &d : kDisks) if (le64(e + 40) == kDataSector + d.dataSectors() - 1) return &d;
    return nullptr;
}
// A sum over 8-byte words that depends on their order; for comparing what was written with what comes back.
inline uint64_t mix(uint64_t h, const uint64_t *w, uint32_t words) {
    for (uint32_t i = 0; i < words; ++i) {h = (h ^ w[i]) * 0x9e3779b97f4a7c15ull; h ^= h >> 29;}
    return h;
}

// ---- The partition table, blocks 0 to 5 as read.
inline uint32_t crc32(const uint8_t *data, uint32_t bytes, bool header) {   // a header's own checksum counts as zero
    uint32_t crc = ~0u;
    for (uint32_t i = 0; i < bytes; ++i) {
        crc ^= header && i >= 16 && i < 20 ? 0u : data[i];
        for (unsigned bit = 0; bit < 8; ++bit) crc = crc >> 1 ^ (0xedb88320u & (0u - (crc & 1)));
    }
    return ~crc;
}
// 0 when both checksums are right and rawdump, testparti and userdata lie exactly where they are expected; else what is wrong.
inline unsigned checkTable(const uint8_t *table) {
    const uint8_t *h = table + kBlock;
    const uint32_t size = le32(h + 12), count = le32(h + 80);
    if (le32(h) != 0x20494645 || le32(h + 4) != 0x54524150 || size < 92 || size > kBlock) return 1;
    if (crc32(h, size, true) != le32(h + 16)) return 2;
    if (le64(h + 24) != 1 || le64(h + 32) != kUnitBlocks - 1 || le64(h + 72) != 2 || le32(h + 84) != 128 || !count || count > 128) return 3;
    if (crc32(table + 2 * kBlock, count * 128) != le32(h + 88)) return 4;
    const Extent known[] = {kExtents[0], kExtents[1], kUserdata};
    for (const Extent &e : known) {
        unsigned found = 0;
        for (uint32_t i = 0; i < count; ++i) {
            const uint8_t *entry = table + 2 * kBlock + 128 * i;
            const uint64_t first = le64(entry + 32), last = le64(entry + 40);
            unsigned n = 0;
            while (e.name[n] && entry[56 + 2 * n] == uint8_t(e.name[n]) && !entry[57 + 2 * n]) ++n;
            const bool named = !e.name[n] && !entry[56 + 2 * n] && !entry[57 + 2 * n];
            if (named && (first != e.first || last != uint64_t(e.first) + e.blocks - 1)) return 5;
            if (named) ++found;
            else if (first && first < uint64_t(e.first) + e.blocks && last >= e.first) return 6;     // somebody else's blocks in ours
        }
        if (found != 1) return 7;
    }
    return 0;
}
}  // namespace niobe_ufs
#endif
