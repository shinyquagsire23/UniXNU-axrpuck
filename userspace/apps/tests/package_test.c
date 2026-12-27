// Reads a package made by install.py the way installer.m does: package_test FILE -> "action count app bytes identifier", or "invalid".
#include <stdio.h>
#include "../package.h"

int main(int argc, char **argv) {
    struct PackageHead head = {0};
    FILE *in = argc == 2 ? fopen(argv[1], "rb") : NULL;
    if (!in) return 2;
    const size_t got = fread(&head, 1, sizeof head, in);
    fseek(in, 0, SEEK_END);
    const uint64_t size = (uint64_t)ftell(in);
    fclose(in);
    if (got < sizeof head || !packageValid(&head, size)) return puts("invalid"), 0;
    printf("%u %u %llu %llu %s\n", head.action, head.count, (unsigned long long)head.app, (unsigned long long)head.bytes, head.identifier);
    return 0;
}
