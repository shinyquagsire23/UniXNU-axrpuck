/* SPDX-License-Identifier: MIT
 * UXBK: the block bridge carried by the debug link's vendor bulk interface (interface 2, EP 0x83 IN / 0x03 OUT).
 *
 * The puck (USB device) initiates every exchange; the Mac (USB host) only answers. One exchange:
 *   device -> host, bulk IN : request header (32 bytes) [+ WRITE data, count * 512 bytes]
 *   host -> device, bulk OUT: response header (32 bytes) [+ READ data, count * 512 bytes | INFO body, 64 bytes]
 * Every message is 32 + n*512 or 32 + 64 bytes long, never a multiple of the 64, 512 or 1024-byte packet size, so it always
 * ends with a short packet and neither side needs a zero-length packet.
 *
 * All integers are little endian. Sector size is fixed at 512 bytes (lba and count are in 512-byte sectors); the
 * image size must be a multiple of 512. One exchange moves at most UXBK_MAX_TRANSFER bytes (128 KiB).
 *
 * Tags: the device numbers requests; a retry reuses the tag. The host answers every request it receives, so a
 * response whose tag is not the one in flight is stale (a late answer to an abandoned attempt) and is dropped.
 * READ/WRITE/FLUSH/INFO are idempotent, so a duplicate request costs time, never data.
 *
 * FRAME carries a picture of the display to the host, in pieces, next to the disk traffic. flags = the frame's id (chosen by whoever asked
 * for it), lba = sector offset in the frame | width << 32 | height << 48, count = sectors of this piece. The frame is packed RGB888,
 * width * height * 3 bytes, padded with zeros to a whole sector. The device sends it only to a host whose INFO has UXBK_INFO_FRAMES.
 *
 * PACKAGE reads the file the host has waiting for the device (an app to install), like READ: flags = the file's id, lba and count in its
 * sectors, the last one padded with zeros. Id 0 with lba 0 and count 1 asks what is waiting: struct uxbk_package below, all zeros for
 * nothing. EINVAL: another id, or past the end. REPORT tells the host how it went: flags = the id, lba = enum uxbk_report, one sector of
 * UTF-8 text. No INFO flag goes with them (an older device refuses flags it does not know): a host without them does not answer.
 *
 * Shared by the kernel adapter (C++), the host-side unit tests (C) and mirrored in tools/puck_usbdisk/uxbk.py.
 * Freestanding: no libc, no OS headers.
 */
#ifndef UXBK_PROTOCOL_H
#define UXBK_PROTOCOL_H
#include <stdint.h>

#define UXBK_MAGIC 0x4b425855u /* "UXBK" */
#define UXBK_VERSION 1u
#define UXBK_HEADER_BYTES 32u
#define UXBK_SECTOR_BYTES 512u
#define UXBK_MAX_TRANSFER (128u * 1024u)
#define UXBK_MAX_SECTORS (UXBK_MAX_TRANSFER / UXBK_SECTOR_BYTES)
#define UXBK_INFO_BYTES 64u
/* Largest message either way, and the OUT buffer size the device arms (whole packets at every speed: 1024 bytes at SuperSpeed). */
#define UXBK_MESSAGE_BYTES (UXBK_HEADER_BYTES + UXBK_MAX_TRANSFER)
#define UXBK_OUT_ARM_BYTES ((UXBK_MESSAGE_BYTES + 1023u) & ~1023u)

enum uxbk_op { UXBK_OP_INFO = 1, UXBK_OP_READ = 2, UXBK_OP_WRITE = 3, UXBK_OP_FLUSH = 4, UXBK_OP_FRAME = 5,
               UXBK_OP_PACKAGE = 6, UXBK_OP_REPORT = 7 };
enum uxbk_report { UXBK_REPORT_PROGRESS = 0, UXBK_REPORT_DONE = 1, UXBK_REPORT_FAILED = 2 };
/* Request flags. FUA: the host makes the WRITE durable (fsync of the backing/overlay file) before answering. */
#define UXBK_FLAG_FUA 1u
/* Response status: 0 or a positive POSIX errno value. */
enum uxbk_status { UXBK_OK = 0, UXBK_EIO = 5, UXBK_EINVAL = 22, UXBK_ENOSPC = 28, UXBK_EROFS = 30 };
/* INFO flags. */
#define UXBK_INFO_READ_ONLY 1u
#define UXBK_INFO_OVERLAY 2u
#define UXBK_INFO_FRAMES 4u /* the host takes FRAME requests */

/* Wire layouts (documentation; the codec below never casts, so host endianness/alignment do not matter).
 * request : u32 magic, u16 version, u16 op, u32 tag, u32 flags, u64 lba, u32 count, u32 reserved(0)
 * response: u32 magic, u16 version, u16 op, u32 tag, u32 status, u32 count, u32 payload_bytes, u64 cookie
 *           cookie = image_id[0..7] as a little-endian u64, in every response including INFO. The device checks it
 *           on every data response, so a host restarted with a different image file can never receive a WRITE
 *           meant for the old one: the device refuses that host until reboot.
 * package : char magic[8] "UXPACK01", u32 id, u32 reserved(0), u64 bytes, u8 sha256[32] (of the file), char name[128]; zeros to 512
 * info    : u64 bytes, u32 sector_bytes(512), u32 flags, u32 max_transfer, u32 version, u8 image_id[16], char label[24]
 */
struct uxbk_info {
    uint64_t bytes;
    uint32_t sector_bytes, flags, max_transfer, version;
    uint8_t image_id[16];
    char label[25]; /* NUL-terminated copy */
};

enum uxbk_check {
    UXBK_CHECK_OK = 0,       /* the answer to the request in flight; *status says how it went */
    UXBK_CHECK_STALE = 1,    /* well formed, other tag: drop it and keep waiting */
    UXBK_CHECK_MALFORMED = 2, /* not a UXBK response or inconsistent with the request: drop it and retry */
    UXBK_CHECK_WRONG_IMAGE = 3 /* our tag, but another image's cookie: stop talking to this host */
};

static inline void uxbk_put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void uxbk_put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static inline void uxbk_put64(uint8_t *p, uint64_t v) { uxbk_put32(p, (uint32_t)v); uxbk_put32(p + 4, (uint32_t)(v >> 32)); }
static inline uint32_t uxbk_get16(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); }
static inline uint32_t uxbk_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint64_t uxbk_get64(const uint8_t *p) { return (uint64_t)uxbk_get32(p) | ((uint64_t)uxbk_get32(p + 4) << 32); }

/* Bytes of data that follow the request header on the wire (WRITE, FRAME and REPORT). */
static inline uint32_t uxbk_request_payload(uint32_t op, uint32_t count)
{
    return op == UXBK_OP_WRITE || op == UXBK_OP_FRAME || op == UXBK_OP_REPORT ? count * UXBK_SECTOR_BYTES : 0u;
}
/* Bytes of data the response to a successful request carries. */
static inline uint32_t uxbk_response_payload(uint32_t op, uint32_t count)
{
    return op == UXBK_OP_READ || op == UXBK_OP_PACKAGE ? count * UXBK_SECTOR_BYTES : op == UXBK_OP_INFO ? UXBK_INFO_BYTES : 0u;
}
/* The lba field of a FRAME request. */
static inline uint64_t uxbk_frame_lba(uint32_t width, uint32_t height, uint32_t sector)
{
    return (uint64_t)sector | ((uint64_t)(width & 0xffffu) << 32) | ((uint64_t)(height & 0xffffu) << 48);
}
/* Writes the 32-byte header; returns the full request length (header + WRITE data), or 0 for an invalid request. */
static inline uint32_t uxbk_request_encode(uint8_t *out, uint32_t op, uint32_t tag, uint32_t flags,
                                           uint64_t lba, uint32_t count)
{
    unsigned i;
    if (op < UXBK_OP_INFO || op > UXBK_OP_REPORT || count > UXBK_MAX_SECTORS ||
        (op != UXBK_OP_INFO && op != UXBK_OP_FLUSH && !count) || (op == UXBK_OP_REPORT && count != 1 && lba <= UXBK_REPORT_FAILED) ||
        ((op == UXBK_OP_INFO || op == UXBK_OP_FLUSH) && (count || lba))) return 0;
    for (i = 0; i < UXBK_HEADER_BYTES; i++) out[i] = 0;
    uxbk_put32(out, UXBK_MAGIC); uxbk_put16(out + 4, UXBK_VERSION); uxbk_put16(out + 6, op);
    uxbk_put32(out + 8, tag); uxbk_put32(out + 12, flags); uxbk_put64(out + 16, lba); uxbk_put32(out + 24, count);
    return UXBK_HEADER_BYTES + uxbk_request_payload(op, count);
}
/* Validates a received response against the request in flight (op/tag/count). length is the whole transfer.
 * check_cookie: compare the response's cookie with cookie (every op but the first INFO). */
static inline enum uxbk_check uxbk_response_check(const uint8_t *in, uint32_t length, uint32_t op, uint32_t tag,
                                                  uint32_t count, uint64_t cookie, int check_cookie,
                                                  uint32_t *status)
{
    uint32_t got_status, got_count, payload;
    if (length < UXBK_HEADER_BYTES || uxbk_get32(in) != UXBK_MAGIC || uxbk_get16(in + 4) != UXBK_VERSION)
        return UXBK_CHECK_MALFORMED;
    if (uxbk_get32(in + 8) != tag) return UXBK_CHECK_STALE;
    if (check_cookie && uxbk_get64(in + 24) != cookie) return UXBK_CHECK_WRONG_IMAGE;
    got_status = uxbk_get32(in + 12); got_count = uxbk_get32(in + 16); payload = uxbk_get32(in + 20);
    if (uxbk_get16(in + 6) != op || length != UXBK_HEADER_BYTES + payload) return UXBK_CHECK_MALFORMED;
    if (got_status != UXBK_OK) {
        if (payload || got_status > 255u) return UXBK_CHECK_MALFORMED;
    } else if (got_count != count || payload != uxbk_response_payload(op, count)) return UXBK_CHECK_MALFORMED;
    *status = got_status;
    return UXBK_CHECK_OK;
}
/* The response cookie a host serving this image sends. */
static inline uint64_t uxbk_info_cookie(const struct uxbk_info *info) { return uxbk_get64(info->image_id); }
/* Decodes and validates the 64-byte INFO body. Returns 1 when usable. */
static inline int uxbk_info_decode(const uint8_t *body, struct uxbk_info *info)
{
    unsigned i;
    info->bytes = uxbk_get64(body); info->sector_bytes = uxbk_get32(body + 8); info->flags = uxbk_get32(body + 12);
    info->max_transfer = uxbk_get32(body + 16); info->version = uxbk_get32(body + 20);
    for (i = 0; i < 16; i++) info->image_id[i] = body[24 + i];
    for (i = 0; i < 24; i++) {
        char c = (char)body[40 + i];
        info->label[i] = (c >= 32 && c < 127) ? c : 0;
        if (!body[40 + i]) break;
    }
    for (; i < 25; i++) info->label[i] = 0;
    return info->sector_bytes == UXBK_SECTOR_BYTES && info->bytes && !(info->bytes % UXBK_SECTOR_BYTES) &&
           info->version == UXBK_VERSION && info->max_transfer >= 4096u && !(info->max_transfer % UXBK_SECTOR_BYTES) &&
           !(info->flags & ~(UXBK_INFO_READ_ONLY | UXBK_INFO_OVERLAY | UXBK_INFO_FRAMES));
}
#endif
