// mkmetallib IN.metal OUT.metallib [ARGS]: compile Metal source on the Mac with MTLCompiler.framework (request 13), without the Metal Toolchain.
// The request's layout is NativeMetal's (nm_v2_mtlcompiler_codegen, BSD-2-Clause-Patent). ARGS default to safe math; the result is marked as the Mac's.
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <pthread.h>
#include <vector>

typedef void (^Reply)(int32_t status, const void *reply, size_t length, const char *why);
static NSData *gSource;
static const char *gArgs = "--driver-mode=metal -x metal -std=metal3.2 -fmetal-math-mode=safe -fmetal-math-fp32-functions=precise";
static const char *gOut;
static int gFailed = 1;

static void *work(void *) {
    void *lib = dlopen("/System/Library/PrivateFrameworks/MTLCompiler.framework/MTLCompiler", RTLD_NOW);
    if (!lib) {
        NSString *versions = @"/System/Library/PrivateFrameworks/MTLCompiler.framework/Versions";
        for (NSString *v in [[NSFileManager.defaultManager contentsOfDirectoryAtPath:versions error:nil] sortedArrayUsingSelector:@selector(compare:)].reverseObjectEnumerator)
            if ((lib = dlopen([NSString stringWithFormat:@"%@/%@/MTLCompiler", versions, v].UTF8String, RTLD_NOW))) break;
    }
    auto create = lib ? (void *(*)(const char *))dlsym(lib, "MTLCodeGenServiceCreate") : nullptr;
    auto build = lib ? (void (*)(void *, void *, uint32_t, const void *, size_t, Reply))dlsym(lib, "MTLCodeGenServiceBuildRequest") : nullptr;
    void *service = create ? create("mkmetallib") : nullptr;
    if (!service || !build) {fprintf(stderr, "mkmetallib: no compiler (%s)\n", dlerror()); return nullptr;}
    const uint64_t source = (gSource.length + 1 + 3) & ~3ull, options = strlen(gArgs) + 1;
    std::vector<uint8_t> request(16 + source + options);
    memcpy(&request[0], &source, 8);
    memcpy(&request[8], &options, 8);
    memcpy(&request[16], gSource.bytes, gSource.length);
    memcpy(&request[16 + source], gArgs, options);
    build(service, nullptr, 13, request.data(), request.size(), ^(int32_t status, const void *reply, size_t length, const char *why) {
        uint32_t header = 0, warning = 0;
        if (reply && length >= 16) {memcpy(&header, (const char *)reply + 8, 4); memcpy(&warning, (const char *)reply + 12, 4);}
        if (status || !reply || length < 16 || uint64_t(header) + warning + 4 > length) {
            fprintf(stderr, "mkmetallib: status %d: %s\n", status, why ? why : "no reason");
            return;
        }
        if (warning) fprintf(stderr, "%.*s\n", int(warning), (const char *)reply + header);
        NSData *data = [NSData dataWithBytes:(const char *)reply + header + warning length:length - header - warning];
        gFailed = memcmp(data.bytes, "MTLB", 4) || ![data writeToFile:@(gOut) atomically:YES];
        if (!gFailed) printf("%s: %lu bytes\n", gOut, (unsigned long)data.length);
    });
    return nullptr;
}

int main(int argc, char **argv) {
    if (argc < 3) {fprintf(stderr, "usage: mkmetallib IN.metal OUT.metallib [ARGS]\n"); return 2;}
    gSource = [NSData dataWithContentsOfFile:@(argv[1])];
    gOut = argv[2];
    if (argc > 3) gArgs = argv[3];
    if (!gSource) {fprintf(stderr, "mkmetallib: cannot read %s\n", argv[1]); return 2;}
    pthread_attr_t attr;  // the front end needs a deep stack
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 16 << 20);
    pthread_t thread;
    pthread_create(&thread, &attr, work, nullptr);
    pthread_join(thread, nullptr);
    return gFailed;
}
