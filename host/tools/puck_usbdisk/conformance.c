/* SPDX-License-Identifier: MIT
 * Cross-language check: the kernel's own UxbkProtocol.h codec, driven by test_uxbk.py against uxbk.py.
 *   conformance encode OP TAG FLAGS LBA COUNT      -> "<length> <hex header>"
 *   conformance check OP TAG COUNT COOKIE CHECK    stdin: response hex -> "<uxbk_check> <status>"
 *   conformance info                               stdin: 64-byte body hex -> "<ok> <bytes> <flags> <max> <cookie> <label>"
 */
#include "UxbkProtocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static size_t read_hex(uint8_t *out, size_t capacity)
{
    size_t n = 0;
    unsigned value;
    while (n < capacity && scanf("%2x", &value) == 1) out[n++] = (uint8_t)value;
    return n;
}
int main(int argc, char **argv)
{
    static uint8_t buf[UXBK_HEADER_BYTES + UXBK_MAX_TRANSFER + 1024];
    if (argc == 7 && !strcmp(argv[1], "encode")) {
        uint32_t length = uxbk_request_encode(buf, (uint32_t)strtoul(argv[2], 0, 0), (uint32_t)strtoul(argv[3], 0, 0),
                                              (uint32_t)strtoul(argv[4], 0, 0), strtoull(argv[5], 0, 0),
                                              (uint32_t)strtoul(argv[6], 0, 0));
        printf("%u ", length);
        for (unsigned i = 0; length && i < UXBK_HEADER_BYTES; i++) printf("%02x", buf[i]);
        printf("\n");
        return 0;
    }
    if (argc == 7 && !strcmp(argv[1], "check")) {
        uint32_t status = 0xffffffffu;
        size_t n = read_hex(buf, sizeof(buf));
        enum uxbk_check c = uxbk_response_check(buf, (uint32_t)n, (uint32_t)strtoul(argv[2], 0, 0),
                                                (uint32_t)strtoul(argv[3], 0, 0), (uint32_t)strtoul(argv[4], 0, 0),
                                                strtoull(argv[5], 0, 16), atoi(argv[6]), &status);
        printf("%d %u\n", (int)c, c == UXBK_CHECK_OK ? status : 0xffffffffu);
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "info")) {
        struct uxbk_info info;
        if (read_hex(buf, UXBK_INFO_BYTES) != UXBK_INFO_BYTES) return 2;
        int ok = uxbk_info_decode(buf, &info);
        printf("%d %llu %u %u %016llx %s\n", ok, (unsigned long long)info.bytes, info.flags, info.max_transfer,
               (unsigned long long)uxbk_info_cookie(&info), info.label);
        return 0;
    }
    fprintf(stderr, "usage: see source\n");
    return 2;
}
