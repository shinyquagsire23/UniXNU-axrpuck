// The file userspace/apps/install.py sends to the puck: this head, count code hashes of 20 bytes, zeros up to `app`, and the .ipa. All
// little endian. Checked by tests/package_test.c against install.py.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum {kPackageHash = 20, kPackageMostHashes = 4096, kPackagePath = 1024};
struct PackageHead {
    char magic[8];         // "UXAPP001"
    uint32_t action;       // 1 install; without an .ipa: 2 remove, 3 open, 4 close; 5 a program of our own in place of the .ipa,
                           // 6 abort a program, 7 take a screenshot and send it, 8 send the newest picture or recording,
                           // 9 start a screen recording, 10 stop it and send it, 11 pass on all log lines of a program,
                           // 12 "on" or "off": the room behind screenshots and recordings, 13 open a web page in Safari,
                           // 14 put a file ("new", or "replace" for one that may be there already), 15 send a file, 16 list a folder:
                           // for these three the path follows the head, zeros up to kPackagePath bytes, and `app` is where the file starts
    uint32_t count;
    uint64_t app, bytes;   // where the .ipa starts, and its length
    char identifier[128];  // the bundle's; for 13 the https address in URL-safe base64 without padding
};

// Whether a file of `size` bytes that starts with *head is whole.
static inline bool packageValid(const struct PackageHead *head, uint64_t size) {
    if (size < sizeof *head || memcmp(head->magic, "UXAPP001", 8) || head->count > kPackageMostHashes) return false;
    const uint64_t hashes = sizeof *head + (uint64_t)head->count * kPackageHash;
    if (!memchr(head->identifier, 0, sizeof head->identifier) || !head->identifier[0]) return false;
    for (const char *c = head->identifier; *c; c++)  // it becomes part of a path
        if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || *c == '-' || *c == '_' || (*c == '.' && c[1] != '.' && c != head->identifier))) return false;
    if (hashes > size) return false;
    if (head->action >= 14 && head->action <= 16) {
        const uint64_t path = sizeof *head + kPackagePath;
        if (head->count || size < path) return false;
        if (head->action != 14) return !head->bytes && size == path;
        return head->bytes && head->app >= path && head->app <= size && head->bytes == size - head->app;
    }
    if ((head->action >= 2 && head->action <= 4) || (head->action >= 6 && head->action <= 13)) return !head->bytes;
    return (head->action == 1 || head->action == 5) && head->count && head->bytes && head->app >= hashes && head->app <= size && head->bytes == size - head->app;
}
