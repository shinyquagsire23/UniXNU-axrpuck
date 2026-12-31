// puck_apps: installs the apps the Mac sends over the debug link (install.py). glassesd starts it when the kernel was booted with apps=1.
//
// Every two seconds it asks the kernel what the Mac has waiting (kern.axrpuck_apps_file). A new file is read and compared with its SHA-256, its code
// hashes go to the kernel's trust cache and to kKept, and the .ipa goes to visionOS's own installer. What came of it goes back over the same
// link. The kernel forgets the hashes at every restart: they are given to it again from kKept when this program starts. Only root can
// write there, and only what came over the cable is put there. Nothing here uses a network.
#import <CommonCrypto/CommonDigest.h>
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach/mach_time.h>
#include <math.h>
#include <objc/message.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include "package.h"

enum {kSector = 512, kPiece = 256, kProgress = 0, kDone = 1, kFailed = 2, kFilePiece = 3, kFileBytes = 508};
static NSString *const kKept = @"/private/var/db/com.unixnu.puck.apps";
static NSString *const kPhotos = @"/private/var/mobile/Media/DCIM";
static NSString *const kShared = @"/private/var/mobile/Containers/Shared/AppGroup";
static NSString *const kStaging = @"/private/var/mobile/Media/PublicStaging";

// InstallCoordination.framework and MobileInstallation.framework, used as mobile_installation_proxy does (the service Xcode talks to).
// LaunchServices' own installApplication: answers "not implemented" on visionOS.
@interface MIInstallOptions : NSObject
- (instancetype)initWithLegacyOptionsDictionary:(NSDictionary *)options;
@end
@interface IXAppInstallCoordinator : NSObject
+ (void)installApplication:(NSURL *)app consumeSource:(BOOL)consume options:(MIInstallOptions *)options
       legacyProgressBlock:(void (^)(NSDictionary *))progress completion:(void (^)(NSString *path, NSError *error))completion;
+ (BOOL)uninstallAppWithBundleID:(NSString *)identifier options:(id)options disposition:(unsigned long long *)disposition error:(NSError **)error
             legacyProgressBlock:(void (^)(NSDictionary *))progress;
@end

// FrontBoardServices, as the Home View opens an app.
@interface FBSSystemService : NSObject
+ (instancetype)sharedService;
- (void)openApplication:(NSString *)identifier options:(NSDictionary *)options withResult:(void (^)(NSError *error))result;
@end

struct Waiting {
    char magic[8];
    uint32_t id, reserved;
    uint64_t bytes;
    uint8_t sha256[32];
    char name[128];
};

static void say(NSString *text) {
    static int console = -1;
    if (console < 0) console = open("/dev/console", O_WRONLY | O_NOCTTY);
    if (console >= 0) dprintf(console, "puck_apps: %s\n", text.UTF8String);
}

static int readSectors(uint32_t number, uint64_t at, uint32_t count, void *to) {
    struct {uint32_t id, count; uint64_t lba;} ask = {number, count, at};
    size_t length = (size_t)count * kSector;
    return sysctlbyname("kern.axrpuck_apps_file", to, &length, &ask, sizeof ask) ? errno : length == (size_t)count * kSector ? 0 : EIO;
}

static void report(uint32_t number, uint32_t state, NSString *text) {
    struct {uint32_t id, state; char text[kSector];} message = {number, state, {0}};
    strlcpy(message.text, text.UTF8String ?: "", kSector - 1);
    say(text);
    for (int attempt = 0; attempt < 5; attempt++) {
        if (!sysctlbyname("kern.axrpuck_apps_report", NULL, NULL, &message, sizeof message - kSector + strlen(message.text))) return;
        sleep(1);
    }
    say(@"the Mac did not take that");
}

static int trust(NSData *hashes) {
    for (NSUInteger at = 0; at < hashes.length; at += 512 * kPackageHash) {
        const NSUInteger length = MIN(hashes.length - at, (NSUInteger)512 * kPackageHash);
        if (sysctlbyname("kern.axrpuck_apps_trust", NULL, NULL, (char *)hashes.bytes + at, length)) return errno;
    }
    return 0;
}

static void trustKept(void) {
    NSFileManager *files = NSFileManager.defaultManager;
    NSMutableOrderedSet<NSData *> *all = [NSMutableOrderedSet orderedSet];
    unsigned apps = 0;
    for (NSString *name in [files contentsOfDirectoryAtPath:kKept error:nil]) {
        NSData *hashes = [NSData dataWithContentsOfFile:[kKept stringByAppendingPathComponent:name]];
        if (!hashes.length || hashes.length % kPackageHash) continue;
        apps++;
        for (NSUInteger at = 0; at < hashes.length; at += kPackageHash) [all addObject:[hashes subdataWithRange:NSMakeRange(at, kPackageHash)]];
    }
    NSMutableData *joined = [NSMutableData data];
    for (NSData *hash in all) [joined appendData:hash];
    const int error = joined.length ? trust(joined) : 0;
    say([NSString stringWithFormat:@"%u installed apps, %lu code hashes: %s", apps, (unsigned long)all.count, error ? strerror(error) : "trusted"]);
}

static Class coordinator(void) {
    dlopen("/System/Library/PrivateFrameworks/MobileInstallation.framework/MobileInstallation", RTLD_NOW);
    dlopen("/System/Library/PrivateFrameworks/InstallCoordination.framework/InstallCoordination", RTLD_NOW);
    return NSClassFromString(@"IXAppInstallCoordinator");
}

// visionOS waits with an update for as long as the app's window is in use, and nobody asks the wearer to close it. So the app ends first, as
// Xcode has it. Only what launchd started from this app's own bundle: its other programs belong to whoever started them.
extern int proc_listallpids(void *buffer, int size);
extern int proc_pidpath(int pid, void *buffer, uint32_t size);
// Apple's own are in an Applications folder of the system or a cryptex. Returns how many ended; those that did not count in *left.
static unsigned closeApp(NSString *identifier, unsigned *left) {
    unsigned ended = 0;
    static pid_t pids[8192];
    const int count = proc_listallpids(pids, sizeof pids);
    for (int i = 0; i < count; ++i) @autoreleasepool {
        char path[4096];
        struct kinfo_proc about;
        size_t size = sizeof about;
        if (pids[i] < 2 || proc_pidpath(pids[i], path, sizeof path) <= 0) continue;
        NSString *bundle = [@(path) stringByDeletingLastPathComponent];
        const bool installed = [bundle hasPrefix:@"/private/var/containers/Bundle/Application/"];
        if (![bundle hasSuffix:@".app"] || (!installed && ![[bundle stringByDeletingLastPathComponent] hasSuffix:@"/Applications"])) continue;
        if (sysctl((int[]){CTL_KERN, KERN_PROC, KERN_PROC_PID, pids[i]}, 4, &about, &size, NULL, 0) || !size || about.kp_eproc.e_ppid != 1) continue;
        NSDictionary *info = [NSDictionary dictionaryWithContentsOfFile:[bundle stringByAppendingPathComponent:@"Info.plist"]];
        if (![info[@"CFBundleIdentifier"] isEqual:identifier]) continue;
        const bool refused = kill(pids[i], SIGKILL);
        say([NSString stringWithFormat:@"%@ is open (%d): closing it%s", identifier, pids[i], refused ? ", refused" : ""]);
        bool there = true;   // Safari with a film needs over 2 s
        for (int waited = 0; !refused && waited < 1000 && (there = !kill(pids[i], 0)); ++waited) usleep(10000);
        if (there) ++*left;
        else ++ended;
    }
    return ended;
}

// Both return nil, or why visionOS refused.
static NSError *installApp(NSString *path, NSString *identifier) {
    Class worker = coordinator();
    if (!worker) return [NSError errorWithDomain:@"puck_apps: no IXAppInstallCoordinator" code:1 userInfo:nil];
    MIInstallOptions *options = [[NSClassFromString(@"MIInstallOptions") alloc]
        initWithLegacyOptionsDictionary:@{@"CFBundleIdentifier": identifier, @"AllowInstallLocalProvisioned": @YES}];
    dispatch_semaphore_t done = dispatch_semaphore_create(0);
    __block NSError *reason = nil;
    __block NSString *phase = nil;
    [worker installApplication:[NSURL fileURLWithPath:path] consumeSource:YES options:options legacyProgressBlock:^(NSDictionary *info) {
        NSString *status = [info[@"Status"] description];
        if (status && ![status isEqualToString:phase]) say([NSString stringWithFormat:@"%@: %@", identifier, phase = status]);
    } completion:^(NSString *place, NSError *error) {
        reason = error;
        if (!error) say([NSString stringWithFormat:@"%@ is at %@", identifier, place]);
        dispatch_semaphore_signal(done);
    }];
    if (dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, 170 * NSEC_PER_SEC)))
        return [NSError errorWithDomain:@"puck_apps: no answer within 170 s" code:2 userInfo:nil];
    return reason;
}

static NSError *removeApp(NSString *identifier) {
    NSError *reason = nil;
    unsigned long long disposition = 0;
    if ([coordinator() uninstallAppWithBundleID:identifier options:nil disposition:&disposition error:&reason legacyProgressBlock:nil]) return nil;
    return reason ?: [NSError errorWithDomain:@"puck_apps: not removed" code:3 userInfo:nil];
}

static NSError *openWith(NSString *identifier, NSDictionary *options) {
    dlopen("/System/Library/PrivateFrameworks/FrontBoardServices.framework/FrontBoardServices", RTLD_NOW);
    FBSSystemService *service = [NSClassFromString(@"FBSSystemService") sharedService];
    if (!service) return [NSError errorWithDomain:@"puck_apps: no FBSSystemService" code:4 userInfo:nil];
    dispatch_semaphore_t done = dispatch_semaphore_create(0);
    __block NSError *reason = nil;
    [service openApplication:identifier options:options withResult:^(NSError *error) {
        reason = error;
        dispatch_semaphore_signal(done);
    }];
    if (dispatch_semaphore_wait(done, dispatch_time(DISPATCH_TIME_NOW, 30 * NSEC_PER_SEC)))
        return [NSError errorWithDomain:@"puck_apps: no answer within 30 s" code:5 userInfo:nil];
    return reason;
}
// The https address in `text` (package.h, action 13), or nil.
static NSURL *webAddress(NSString *text) {
    NSString *plain = [[text stringByReplacingOccurrencesOfString:@"-" withString:@"+"] stringByReplacingOccurrencesOfString:@"_" withString:@"/"];
    plain = [plain stringByPaddingToLength:(plain.length + 3) / 4 * 4 withString:@"=" startingAtIndex:0];
    NSData *const bytes = [[NSData alloc] initWithBase64EncodedString:plain options:0];
    NSString *const address = bytes ? [[NSString alloc] initWithData:bytes encoding:NSUTF8StringEncoding] : nil;
    NSURL *const url = address ? [NSURL URLWithString:address] : nil;
    return [url.scheme.lowercaseString isEqualToString:@"https"] && url.host.length ? url : nil;
}

static NSError *openApp(NSString *identifier) {return openWith(identifier, @{@"__UnlockDevice": @YES});}
static bool runs(const char *program) {
    static pid_t pids[8192];
    const int count = proc_listallpids(pids, sizeof pids);
    char path[4096];
    for (int i = 0; i < count && i < 8192; ++i) {
        const char *name = proc_pidpath(pids[i], path, sizeof path) > 0 ? strrchr(path, '/') : NULL;
        if (name && !strcmp(name + 1, program)) return true;
    }
    return false;
}
// visionOS starts the Control Center's program when it is first opened. Here that is too late: its controls stayed away, in every boot, until it
// was closed and opened again. So it starts behind the scenes, a while after the program that shows it. In some boots that is still too busy a
// time, and visionOS ends it after ten seconds (0x8BADF00D): then once more. False: not yet.
static bool warmControlCenter(void) {
    static int seen, starts, alive;
    if (!runs("RealityHUD") || ++seen < 10) return false;
    if (runs("RealityControlCenter")) return ++alive >= 20;
    alive = 0;
    if (starts == 3) return true;
    if (seen % 10) return false;
    starts++;
    NSError *const error = openWith(@"com.apple.RealityControlCenter", @{@"__ActivateSuspended": @YES});
    say([NSString stringWithFormat:@"Control Center started early: %@", error ? error.localizedDescription : @"yes"]);
    return false;
}

// Says what the battery is like for visionOS's programs (the status bar asks the same way) whenever that changes.
static void sayBattery(void) {
    static CFTypeRef (*info)(void);
    static CFArrayRef (*list)(CFTypeRef);
    static NSString *last;
    if (!info) {
        void *const kit = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW);
        info = kit ? dlsym(kit, "IOPSCopyPowerSourcesInfo") : NULL;
        list = kit ? dlsym(kit, "IOPSCopyPowerSourcesList") : NULL;
        if (!info || !list) return;
    }
    static CFDictionaryRef (*describeSource)(CFTypeRef, CFTypeRef);
    if (!describeSource) describeSource = dlsym(RTLD_DEFAULT, "IOPSGetPowerSourceDescription");
    id const all = CFBridgingRelease(info());
    NSArray *const sources = all ? CFBridgingRelease(list((__bridge CFTypeRef)all)) : nil;
    NSMutableString *const text = [NSMutableString stringWithFormat:@"visionOS sees %lu batteries", (unsigned long)sources.count];
    for (id source in sources) {
        NSDictionary *const d = describeSource ? (__bridge NSDictionary *)describeSource((__bridge CFTypeRef)all, (__bridge CFTypeRef)source) : nil;
        [text appendFormat:@"; %@ of %@, charging %@, charged %@, %@", d[@"Current Capacity"], d[@"Max Capacity"], d[@"Is Charging"], d[@"Is Charged"],
                           d[@"Power Source State"]];
    }
    if (![text isEqualToString:last]) say(text);
    last = [text copy];
}

// Reads the waiting file into `path`. Returns nil, or what went wrong.
static NSString *fetch(const struct Waiting *waiting, NSString *path) {
    const int file = open(path.fileSystemRepresentation, O_RDWR | O_CREAT | O_TRUNC, 0600);
    if (file < 0) return [NSString stringWithFormat:@"cannot write %@: %s", path, strerror(errno)];
    NSMutableData *piece = [NSMutableData dataWithLength:kPiece * kSector];
    CC_SHA256_CTX sum;
    CC_SHA256_Init(&sum);
    const uint64_t sectors = (waiting->bytes + kSector - 1) / kSector;
    NSString *wrong = nil;
    int told = 0;
    time_t when = time(NULL);
    for (uint64_t at = 0; at < sectors && !wrong;) @autoreleasepool {
        const uint32_t count = (uint32_t)MIN(sectors - at, (uint64_t)kPiece);
        int error = 0;
        for (int attempt = 0; attempt < 10 && (error = readSectors(waiting->id, at, count, piece.mutableBytes)) && error != EINVAL; attempt++) sleep(1);
        const size_t bytes = (size_t)MIN((uint64_t)count * kSector, waiting->bytes - at * kSector);
        if (error == EINVAL) wrong = @"the Mac took the file back";
        else if (error) wrong = [NSString stringWithFormat:@"the link failed: %s", strerror(error)];
        else if (write(file, piece.bytes, bytes) != (ssize_t)bytes) wrong = [NSString stringWithFormat:@"cannot write %@: %s", path, strerror(errno)];
        CC_SHA256_Update(&sum, piece.bytes, (CC_LONG)bytes);
        at += count;
        const int percent = (int)(at * 100 / sectors);
        // Also after a while without news: the Mac gives up after three minutes, and a game's disc over USB 2 takes longer.
        if (!wrong && percent < 100 && (percent >= told + 20 || time(NULL) - when >= 30)) {
            when = time(NULL);
            report(waiting->id, kProgress, [NSString stringWithFormat:@"%d %% received", told = percent]);
        }
    }
    close(file);
    uint8_t digest[CC_SHA256_DIGEST_LENGTH];
    CC_SHA256_Final(digest, &sum);
    if (!wrong && memcmp(digest, waiting->sha256, sizeof digest)) wrong = @"the file arrived damaged";
    return wrong;
}

// For development: one of the image's own programs (tools/*/out/tools), until the next start brings the image's again.
extern int vfs_purge(void);        // libsystem_kernel: empties the file system's caches
static NSString *replaceTool(NSString *name, NSFileHandle *in, const struct PackageHead *head) {
    NSString *path = [@"/private/var/ngpu/tools" stringByAppendingPathComponent:name], *fresh = [path stringByAppendingString:@".new"];
    if (![NSFileManager.defaultManager fileExistsAtPath:path]) return [name stringByAppendingString:@" is not one of the image's programs"];
    [in seekToFileOffset:head->app];
    NSData *data = [in readDataOfLength:(NSUInteger)head->bytes];
    if (data.length != head->bytes || ![data writeToFile:fresh atomically:NO] || chmod(fresh.fileSystemRepresentation, 0755) ||
        rename(fresh.fileSystemRepresentation, path.fileSystemRepresentation)) return [@"cannot write " stringByAppendingString:path];
    // The system runs it through an overlay mount, which would go on giving out the old file for a while.
    if (vfs_purge()) say([NSString stringWithFormat:@"the file caches were not emptied: %s", strerror(errno)]);
    // Twice: launchd starts it again at once, while the caches still hold the old file that was running.
    for (int round = 0; round < 2; ++round) {
        static pid_t pids[8192];
        const int count = proc_listallpids(pids, sizeof pids);
        for (int i = 0; i < count; ++i) {
            char at[4096];
            if (pids[i] < 2 || pids[i] == getpid() || proc_pidpath(pids[i], at, sizeof at) <= 0 || !strstr(at, "/libexec/") || strcmp(strrchr(at, '/') + 1, name.UTF8String)) continue;
            say([NSString stringWithFormat:@"%@ (%d) ends for the new one", name, pids[i]]);
            kill(pids[i], SIGKILL);
            for (int waited = 0; waited < 100 && !kill(pids[i], 0); ++waited) usleep(10000);
        }
        (void)vfs_purge();
        if (!round) sleep(2);
    }
    return nil;
}

// visionOS's screenshot: the Crown and the top button together, as glassesd passes them on from the glasses.
static NSString *pressForScreenshot(void) {
    uint32_t held = 1 | 8;
    if (sysctlbyname("kern.axrpuck_buttons", NULL, NULL, &held, sizeof held)) return [NSString stringWithFormat:@"the kernel did not take the buttons: %s", strerror(errno)];
    usleep(150000);
    held = 0;
    sysctlbyname("kern.axrpuck_buttons", NULL, NULL, &held, sizeof held);
    return nil;
}

// The files of the photo library by when they were last written. After a start the clock can be behind older pictures for a while, so what
// is new is told by name, not by time.
static NSDictionary<NSString *, NSDate *> *photos(void) {
    NSFileManager *files = NSFileManager.defaultManager;
    NSMutableDictionary<NSString *, NSDate *> *found = [NSMutableDictionary dictionary];
    for (NSString *name in [files enumeratorAtPath:kPhotos]) {
        NSString *path = [kPhotos stringByAppendingPathComponent:name];
        NSDictionary *facts = [files attributesOfItemAtPath:path error:nil];
        if ([facts.fileType isEqual:NSFileTypeRegular] && facts.fileSize && ![name.lastPathComponent hasPrefix:@"."]) found[path] = facts.fileModificationDate;
    }
    return found;
}

static NSString *newestPhoto(NSUInteger before) {      // before: how many newer ones to pass over
    NSArray<NSString *> *all = [photos() keysSortedByValueUsingSelector:@selector(compare:)];
    return before < all.count ? all[all.count - 1 - before] : nil;
}

// Sends a file to the Mac in pieces; its last line names it (as `name`), its length and its SHA-256.
static NSString *sendFileAs(uint32_t number, NSString *path, NSString *name) {
    NSData *data = [NSData dataWithContentsOfFile:path options:NSDataReadingMappedIfSafe error:nil];
    if (!data.length || data.length / kFileBytes > UINT32_MAX - 4) return [@"cannot read " stringByAppendingString:path];
    // Each write waits for the Mac's answer, 360 KB/s with one piece each. An older kernel or disk server takes no more than one.
    enum {kTogether = 64};
    struct __attribute__((packed)) Message {uint32_t id, piece; uint16_t length; uint8_t bytes[kFileBytes * kTogether];};
    struct Message *const message = malloc(sizeof *message);
    if (!message) return @"no memory";
    size_t most = sizeof message->bytes;
    int error = 0;
    for (uint64_t at = 0; at < data.length && !error; at += message->length) {
        for (int attempt = 0; attempt < 6; attempt++) {
            message->id = number;
            message->piece = (uint32_t)(kFilePiece + at / kFileBytes);
            message->length = (uint16_t)MIN((uint64_t)most, data.length - at);
            memcpy(message->bytes, (const uint8_t *)data.bytes + at, message->length);
            error = sysctlbyname("kern.axrpuck_apps_report", NULL, NULL, message, sizeof *message - sizeof message->bytes + message->length) ? errno : 0;
            if (!error) break;
            if (error == EINVAL && most > kFileBytes) most = kFileBytes;
            else sleep(1);
        }
    }
    free(message);
    if (error) return [NSString stringWithFormat:@"the Mac did not take the file: %s", strerror(error)];
    CC_SHA256_CTX sum;
    CC_SHA256_Init(&sum);
    for (uint64_t at = 0; at < data.length; at += 1 << 20) CC_SHA256_Update(&sum, (const uint8_t *)data.bytes + at, (CC_LONG)MIN((uint64_t)1 << 20, data.length - at));
    uint8_t digest[CC_SHA256_DIGEST_LENGTH];
    CC_SHA256_Final(digest, &sum);
    NSMutableString *text = [NSMutableString stringWithFormat:@"file %@ %llu ", name, (unsigned long long)data.length];
    for (int i = 0; i < CC_SHA256_DIGEST_LENGTH; i++) [text appendFormat:@"%02x", digest[i]];
    report(number, kDone, text);
    return nil;
}

static NSString *sendFile(uint32_t number, NSString *path) {return sendFileAs(number, path, path.lastPathComponent);}

// Makes the folders that are missing, the user's own as those around them.
static bool makeFolder(NSString *path) {
    struct stat about;
    if (!stat(path.fileSystemRepresentation, &about)) return S_ISDIR(about.st_mode);
    NSString *const above = path.stringByDeletingLastPathComponent;
    if (!makeFolder(above) || stat(above.fileSystemRepresentation, &about) || mkdir(path.fileSystemRepresentation, 0755)) return false;
    return !chown(path.fileSystemRepresentation, about.st_uid, about.st_gid);
}

// What LaunchServices knows about an app.
static id proxy(NSString *identifier) {
    dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
    return ((id (*)(id, SEL, id))objc_msgSend)(NSClassFromString(@"LSApplicationProxy"), NSSelectorFromString(@"applicationProxyForIdentifier:"), identifier);
}

// The folder "Downloads" that the Files app shows under "On My Apple Vision Pro": in the group container of its local storage.
static NSString *downloads(void) {
    static NSString *found;
    if (found) return found;
    id const app = proxy(@"com.apple.DocumentsApp");
    // Containers have made-up names, and several file providers have such a folder: LaunchServices knows which one the Files app's group has.
    NSDictionary<NSString *, NSURL *> *const groups = app ? ((id (*)(id, SEL))objc_msgSend)(app, NSSelectorFromString(@"groupContainerURLs")) : nil;
    NSString *const storage = [groups[@"group.com.apple.FileProvider.LocalStorage"].path stringByAppendingPathComponent:@"File Provider Storage"];
    say([NSString stringWithFormat:@"Files keeps its own in %@", storage ?: groups.allKeys]);
    if (storage && [NSFileManager.defaultManager fileExistsAtPath:storage]) found = [storage stringByAppendingPathComponent:@"Downloads"];
    return found;
}

// The file or folder a path from the Mac means: a full one, or one in Downloads. Only on the volume of the user's data.
static NSString *place(const char *text, NSString **wrong) {
    NSString *path = memchr(text, 0, kPackagePath) ? @(text) : nil;
    if (!path) {*wrong = @"not a path"; return nil;}
    if ([path hasPrefix:@"app:"]) {     // app:BUNDLE_ID/Documents/..., in what belongs to an installed app
        NSArray<NSString *> *const parts = [path substringFromIndex:4].pathComponents;
        id const app = parts.count ? proxy(parts[0]) : nil;
        NSURL *const home = app ? ((id (*)(id, SEL))objc_msgSend)(app, NSSelectorFromString(@"dataContainerURL")) : nil;
        if (!home.path.length) {*wrong = @"no such app is installed"; return nil;}
        path = home.path;
        for (NSUInteger i = 1; i < parts.count; ++i) path = [path stringByAppendingPathComponent:parts[i]];
    }
    if (!path.isAbsolutePath) {
        NSString *const folder = downloads();
        if (!folder) {*wrong = @"visionOS has no Downloads folder yet: open Files once"; return nil;}
        makeFolder(folder);         // visionOS makes it with the first download
        path = path.length ? [folder stringByAppendingPathComponent:path] : folder;
    }
    if ([path hasPrefix:@"/var/"]) path = [@"/private" stringByAppendingString:path];
    if ([path.pathComponents containsObject:@".."] || ![path hasPrefix:@"/private/var/"]) {*wrong = @"only places in Downloads or below /private/var"; return nil;}
    return path;
}

// Moves what came behind the head to its place, under another name until it is whole. From its end, and what is moved is cut off the received file:
// so a game's disc needs its room only once.
static NSString *putFile(NSString *path, NSString *received, const struct PackageHead *head, bool replace) {
    struct stat about;
    if (!lstat(path.fileSystemRepresentation, &about) && (!replace || !S_ISREG(about.st_mode)))
        return S_ISREG(about.st_mode) ? @"there is a file with that name already (--replace)" : @"there is something else with that name";
    NSString *const folder = path.stringByDeletingLastPathComponent;
    if (!makeFolder(folder) || stat(folder.fileSystemRepresentation, &about)) return [@"no such folder: " stringByAppendingString:folder];
    NSString *const partial = [folder stringByAppendingPathComponent:[NSString stringWithFormat:@".puck-%08x", arc4random()]];
    const int out = open(partial.fileSystemRepresentation, O_WRONLY | O_CREAT | O_EXCL, 0644);
    if (out < 0) return [NSString stringWithFormat:@"cannot write there: %s", strerror(errno)];
    enum {kTogether = 8 << 20};
    const int in = open(received.fileSystemRepresentation, O_RDWR);
    uint8_t *const piece = malloc(kTogether);
    int error = in < 0 ? errno : piece ? 0 : ENOMEM;
    for (uint64_t left = head->bytes; left && !error;) {
        const size_t length = (size_t)(left % kTogether ?: kTogether);
        left -= length;
        errno = 0;
        if (pread(in, piece, length, (off_t)(head->app + left)) != (ssize_t)length || pwrite(out, piece, length, (off_t)left) != (ssize_t)length ||
            ftruncate(in, (off_t)(head->app + left))) error = errno ?: EIO;
    }
    free(piece);
    if (in >= 0) close(in);
    if (!error && (fchown(out, about.st_uid, about.st_gid) || fchmod(out, 0644))) error = errno;
    close(out);
    if (!error && rename(partial.fileSystemRepresentation, path.fileSystemRepresentation)) error = errno;
    if (error) unlink(partial.fileSystemRepresentation);
    return error ? [NSString stringWithFormat:@"cannot write it: %s", strerror(error)] : nil;
}

// One line for each thing in a folder: its size, or "folder", and its name.
static NSString *listFolder(uint32_t number, NSString *path) {
    NSFileManager *const files = NSFileManager.defaultManager;
    NSError *error = nil;
    NSArray<NSString *> *const names = [files contentsOfDirectoryAtPath:path error:&error];
    if (!names) return [NSString stringWithFormat:@"cannot list it: %@", error.localizedDescription];
    unsigned shown = 0;
    for (NSString *name in [names sortedArrayUsingSelector:@selector(localizedStandardCompare:)]) {
        if ([name hasPrefix:@"."]) continue;
        NSDictionary *const facts = [files attributesOfItemAtPath:[path stringByAppendingPathComponent:name] error:nil];
        report(number, kProgress, [facts.fileType isEqual:NSFileTypeDirectory] ? [NSString stringWithFormat:@"%10s  %@/", "folder", name] :
               [NSString stringWithFormat:@"%10llu  %@", facts.fileSize, name]);
        shown++;
    }
    report(number, kDone, [NSString stringWithFormat:@"%u in %@", shown, path.lastPathComponent]);
    return nil;
}

// A screenshot, and its file to the Mac once visionOS has saved it.
// Waits for a file that was not in Photos before, until it stops growing, and sends it.
static NSString *sendNew(uint32_t number, NSDictionary<NSString *, NSDate *> *before, int seconds) {
    unsigned long long size = 0;
    for (int i = 0; i < seconds * 2; i++) {
        usleep(500000);
        NSMutableDictionary<NSString *, NSDate *> *now = [photos() mutableCopy];
        [now removeObjectsForKeys:before.allKeys];
        NSString *path = [now keysSortedByValueUsingSelector:@selector(compare:)].lastObject;
        const unsigned long long bytes = path ? [NSFileManager.defaultManager attributesOfItemAtPath:path error:nil].fileSize : 0;
        if (bytes && bytes == size) return sendFile(number, path);
        size = bytes;
    }
    return [NSString stringWithFormat:@"nothing new in Photos within %d s", seconds];
}

static NSString *takeScreenshot(uint32_t number) {
    NSDictionary *before = photos();
    NSString *wrong = pressForScreenshot();
    if (wrong) return wrong;
    report(number, kProgress, @"buttons pressed");
    return sendNew(number, before, 30);
}

// How many pictures a second a screen recording has. royad works it out from the display's rate, with the ticks of a second in 32 bits:
// 12 * 10^9 / 625 does not fit with this board's timebase (Apple's 3 * 10^9 / 125 does), and it records 8.5 instead of 30. Said here
// instead: every second or third picture of the display, so that they are evenly apart, and at most 40, which royad has time for.
static bool sayRecordingRate(void) {
    struct {uint64_t start, length, early;} refresh;   // the length in 1/65536 of a tick
    size_t size = sizeof refresh;
    mach_timebase_info_data_t base;
    if (sysctlbyname("kern.axrpuck_refresh", &refresh, &size, NULL, 0) || size != sizeof refresh || !refresh.length || mach_timebase_info(&base)) return false;
    const double display = 1e9 * base.denom / base.numer * 65536 / refresh.length;
    const double rate = round(display / ceil(display / 40.5));
    CFPreferencesSetValue(CFSTR("DefaultVideoFPS"), (__bridge CFNumberRef)@(rate), CFSTR("com.apple.royad"), CFSTR("mobile"), kCFPreferencesAnyHost);
    const bool kept = CFPreferencesSynchronize(CFSTR("com.apple.royad"), CFSTR("mobile"), kCFPreferencesAnyHost);
    say([NSString stringWithFormat:@"screen recordings: %.0f of the display's %.1f pictures a second%s", rate, display, kept ? "" : ", not kept"]);
    return true;
}

// What the button of the Control Center asks for, without the app that RPScreenRecorder looks for a window of. replayd wants the entitlement com.apple.private.replay-kit.
static NSString *record(uint32_t number, BOOL start) {
    static id recorder;
    if (!recorder && dlopen("/System/Library/Frameworks/ReplayKit.framework/ReplayKit", RTLD_NOW))
        recorder = ((id (*)(id, SEL))objc_msgSend)(NSClassFromString(@"RPDaemonProxy"), NSSelectorFromString(@"daemonProxy"));
    if (!recorder) return @"no screen recorder";
    NSDictionary *before = photos();
    __block NSError *reason = nil;
    __block _Atomic(BOOL) answered = NO;
    void (^done)(NSError *) = ^(NSError *error) {reason = error; answered = YES;};
    if (start) ((void (*)(id, SEL, id, CGSize, BOOL, BOOL, BOOL, id))objc_msgSend)(recorder, NSSelectorFromString(
        @"startSystemRecordingWithContextID:windowSize:microphoneEnabled:cameraEnabled:mixedRealityCameraEnabled:withHandler:"), @"puck", (CGSize){1920, 1080}, NO, NO, NO, done);
    else ((void (*)(id, SEL, id, id))objc_msgSend)(recorder, NSSelectorFromString(@"stopSystemRecordingWithSessionInfo:handler:"), nil, done);
    for (int i = 0; i < 250 && !answered; i++) CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.1, false);
    if (!answered) return @"no answer from the screen recorder";
    if (reason) return [NSString stringWithFormat:@"the screen recorder says %@ %ld: %@", reason.domain, (long)reason.code, reason.localizedDescription];
    if (!start) return sendNew(number, before, 60);
    report(number, kDone, @"recording");
    return nil;
}

// For development: ends a program of the system with an abort, for which the kernel prints where each of its threads was (niobe stacks).
static NSString *abortProgram(NSString *name) {
    static pid_t pids[8192];
    const int count = proc_listallpids(pids, sizeof pids);
    int ended = 0;
    for (int i = 0; i < count; ++i) {
        char at[4096];
        if (pids[i] < 2 || pids[i] == getpid() || proc_pidpath(pids[i], at, sizeof at) <= 0 || strcmp(strrchr(at, '/') + 1, name.UTF8String)) continue;
        const int error = kill(pids[i], SIGABRT) ? errno : 0;
        say([NSString stringWithFormat:@"%@ (%d) aborted: %s", name, pids[i], error ? strerror(error) : "yes"]);
        ended += !error;
    }
    return ended ? nil : [name stringByAppendingString:@" does not run"];
}

// For development: from now on all of a program's log lines go to the Mac, not only its errors (userspace/logconsole reads its rules at its start).
// NAME.debug: its debug lines too; NAME.off: only its errors again.
static NSString *passLogs(NSString *name) {
    NSString *path = @"/private/var/puck/logconsole.txt", *level = name.pathExtension;
    const BOOL debug = [level isEqualToString:@"debug"], off = [level isEqualToString:@"off"];
    if (debug || off) name = name.stringByDeletingPathExtension;
    NSString *rules = [NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:nil];
    if (!rules) return [@"cannot read " stringByAppendingString:path];
    NSMutableArray<NSString *> *lines = [NSMutableArray array];
    for (NSString *line in [rules componentsSeparatedByString:@"\n"])
        if (![line hasPrefix:[name stringByAppendingString:@" "]]) [lines addObject:line];
    if (!off) [lines insertObject:[name stringByAppendingString:debug ? @" d" : @" i"] atIndex:0];
    NSString *now = [lines componentsJoinedByString:@"\n"];
    if (![now isEqualToString:rules] && ![now writeToFile:path atomically:YES encoding:NSUTF8StringEncoding error:nil]) return [@"cannot write " stringByAppendingString:path];
    return abortProgram(@"DumpPanic");
}

static NSString *describe(NSError *error) {
    NSMutableArray<NSString *> *parts = [NSMutableArray array];
    for (NSError *e = error; e && parts.count < 4; e = e.userInfo[NSUnderlyingErrorKey]) {
        NSString *text = e.userInfo[@"LegacyErrorString"] ?: e.localizedDescription;
        [parts addObject:[NSString stringWithFormat:@"%@ %ld: %@", e.domain, (long)e.code, text]];
    }
    return parts.count ? [parts componentsJoinedByString:@" <- "] : @"no reason given";
}

static void handle(const struct Waiting *waiting) {
    NSFileManager *files = NSFileManager.defaultManager;
    NSString *received = [kKept stringByAppendingPathComponent:@"received.tmp"];
    NSString *app = [kStaging stringByAppendingPathComponent:[NSString stringWithFormat:@"puck-%08x.ipa", waiting->id]];
    NSString *wrong = fetch(waiting, received);
    struct PackageHead head = {0};
    NSMutableData *hashes = nil;
    NSFileHandle *in = wrong ? nil : [NSFileHandle fileHandleForReadingAtPath:received];
    if (in) {
        NSData *start = [in readDataOfLength:sizeof head];
        if (start.length == sizeof head) memcpy(&head, start.bytes, sizeof head);
        if (!packageValid(&head, waiting->bytes)) wrong = @"not a package this version understands";
        else hashes = [[in readDataOfLength:head.count * kPackageHash] mutableCopy];
    } else if (!wrong) wrong = @"cannot read the received file";
    NSString *identifier = wrong ? nil : @(head.identifier);
    if (!wrong && head.action == 2) {
        NSError *reason = removeApp(identifier);
        if (reason) wrong = [@"visionOS did not remove it: " stringByAppendingString:describe(reason)];
        else {
            [files removeItemAtPath:[kKept stringByAppendingPathComponent:identifier] error:nil];
            report(waiting->id, kDone, [identifier stringByAppendingString:@" removed"]);
        }
    } else if (!wrong && head.action == 3) {
        NSError *reason = openApp(identifier);
        if (reason) wrong = [@"visionOS did not open it: " stringByAppendingString:describe(reason)];
        else report(waiting->id, kDone, [identifier stringByAppendingString:@" opened"]);
    } else if (!wrong && head.action == 13) {
        NSURL *const url = webAddress(identifier);
        NSError *const reason = url ? openWith(@"com.apple.mobilesafari", @{@"__UnlockDevice": @YES, @"__PayloadURL": url}) : nil;
        if (!url) wrong = @"not an https address";
        else if (reason) wrong = [@"visionOS did not open it: " stringByAppendingString:describe(reason)];
        else report(waiting->id, kDone, @"the page is opened in Safari");
    } else if (!wrong && head.action == 4) {
        unsigned left = 0;
        const unsigned ended = closeApp(identifier, &left);
        if (left) wrong = @"it did not end";
        else report(waiting->id, kDone, [identifier stringByAppendingString:ended ? @" closed" : @" was not open"]);
    } else if (!wrong && head.action == 6) {
        wrong = abortProgram(identifier);
        if (!wrong) report(waiting->id, kDone, [identifier stringByAppendingString:@" aborted, its stacks are in the log"]);
    } else if (!wrong && head.action == 11) {
        wrong = passLogs(identifier);
        if (!wrong) report(waiting->id, kDone, [identifier hasSuffix:@".off"] ? @"only errors again" : [@"with the log on, it has all lines of " stringByAppendingString:identifier]);
    } else if (!wrong && head.action == 12) {      // userspace/glassesd/roomfeed.mm looks for this file
        NSString *const off = @"/private/var/puck/noroom";
        const bool show = [identifier isEqualToString:@"on"];
        if (show) [files removeItemAtPath:off error:nil];
        else [files createFileAtPath:off contents:NSData.data attributes:nil];
        if ([files fileExistsAtPath:off] == show) wrong = @"cannot change it";
        else report(waiting->id, kDone, show ? @"screenshots and recordings show the room" : @"screenshots and recordings leave the room out");
    } else if (!wrong && head.action == 7) {
        wrong = takeScreenshot(waiting->id);
    } else if (!wrong && head.action == 8) {
        NSString *wanted = newestPhoto([identifier hasPrefix:@"newest."] ? (NSUInteger)MAX([identifier substringFromIndex:7].integerValue, 0) : 0);
        wrong = wanted ? sendFile(waiting->id, wanted) : @"Photos has no such picture or recording";
    } else if (!wrong && (head.action == 9 || head.action == 10)) {
        wrong = record(waiting->id, head.action == 9);
    } else if (!wrong && head.action >= 14) {
        NSMutableData *const text = [[in readDataOfLength:kPackagePath] mutableCopy];
        text.length = kPackagePath;
        NSString *const path = place(text.bytes, &wrong);
        if (!wrong && head.action == 14) {
            wrong = putFile(path, received, &head, [identifier isEqualToString:@"replace"]);
            if (!wrong) report(waiting->id, kDone, [NSString stringWithFormat:@"%@ is in %@", path.lastPathComponent, path.stringByDeletingLastPathComponent.lastPathComponent]);
        } else if (!wrong && head.action == 15) {
            BOOL folder = NO;
            if (![files fileExistsAtPath:path isDirectory:&folder]) wrong = @"there is no such file";
            else wrong = folder ? @"that is a folder: name a file in it" : sendFileAs(waiting->id, path, @"pulled");
        } else if (!wrong) wrong = listFolder(waiting->id, path);
    } else if (!wrong && head.action == 5) {
        const int error = trust(hashes);
        wrong = error ? [NSString stringWithFormat:@"the kernel refused the code hashes: %s", strerror(error)] : replaceTool(identifier, in, &head);
        if (!wrong) report(waiting->id, kDone, [identifier stringByAppendingString:@" replaced until the next start"]);
        if (!wrong && !strcmp(head.identifier, getprogname())) {   // its own file stays in use, and in the caches, for as long as it runs
            char *const again[] = {(char *)getprogname(), NULL};
            execv([@"/private/var/ngpu/tools" stringByAppendingPathComponent:identifier].fileSystemRepresentation, again);
            say([NSString stringWithFormat:@"goes on as the old one: %s", strerror(errno)]);
        }
    } else if (!wrong) {
        [files createDirectoryAtPath:kStaging withIntermediateDirectories:YES attributes:nil error:nil];
        const int out = open(app.fileSystemRepresentation, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        [in seekToFileOffset:head.app];
        for (uint64_t left = out < 0 ? 0 : head.bytes; left && !wrong;) @autoreleasepool {
            NSData *data = [in readDataOfLength:(NSUInteger)MIN(left, (uint64_t)1 << 20)];
            if (!data.length || write(out, data.bytes, data.length) != (ssize_t)data.length) wrong = @"cannot copy the app";
            left -= data.length;
        }
        if (out < 0) wrong = [NSString stringWithFormat:@"cannot write %@: %s", app, strerror(errno)];
        else close(out);
        [files removeItemAtPath:received error:nil];
        const int error = wrong ? 0 : trust(hashes);
        if (error) wrong = [NSString stringWithFormat:@"the kernel refused the code hashes: %s", strerror(error)];
        if (!wrong) {
            NSString *kept = [kKept stringByAppendingPathComponent:identifier];
            NSData *before = [NSData dataWithContentsOfFile:kept];
            [hashes writeToFile:kept atomically:YES];
            report(waiting->id, kProgress, [NSString stringWithFormat:@"received, %u code hashes trusted, installing", head.count]);
            closeApp(identifier, &(unsigned){0});
            NSError *reason = installApp(app, identifier);
            if (reason) {
                if (before) [before writeToFile:kept atomically:YES];
                else [files removeItemAtPath:kept error:nil];
                wrong = [@"visionOS refused it: " stringByAppendingString:describe(reason)];
            } else report(waiting->id, kDone, [identifier stringByAppendingString:@" installed"]);
        }
    }
    [files removeItemAtPath:received error:nil];
    [files removeItemAtPath:app error:nil];
    if (wrong) report(waiting->id, kFailed, wrong);
}

// glassesd starts one more when it was restarted itself: that one waits here until the first is gone.
static void beAlone(void) {
    NSFileManager *files = NSFileManager.defaultManager;
    [files createDirectoryAtPath:kKept withIntermediateDirectories:YES attributes:@{NSFilePosixPermissions: @0700} error:nil];
    const int lock = open([kKept stringByAppendingPathComponent:@".lock"].fileSystemRepresentation, O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    while (lock >= 0 && flock(lock, LOCK_EX) && errno == EINTR) {}
    [files removeItemAtPath:[kKept stringByAppendingPathComponent:@"received.tmp"] error:nil];
}

// visionOS has no clock that runs while the puck is off: without a network its date is a guess, nine days old on 2026-12-30, and the pictures
// taken then are far back in Photos. The PMIC has a counter of seconds (kern.axrpuck_rtc) that nobody sets. What the date is ahead of it stays
// the same, so it is kept in a file; visionOS learns the date from the network, and from then on every start has it.
static void keepClock(void) {
    static NSString *const kFile = @"/private/var/puck/clock-offset";
    static int64_t kept;
    static bool read, none;
    static bool corrected;
    uint64_t counter = 0;
    size_t size = sizeof counter;
    if (none) return;
    if (sysctlbyname("kern.axrpuck_rtc", &counter, &size, NULL, 0) || size != sizeof counter || !counter) {
        none = clock_gettime_nsec_np(CLOCK_UPTIME_RAW) > 120000000000ull;     // the kernel reads it early in the start, or never
        return;
    }
    if (!read) kept = [NSString stringWithContentsOfFile:kFile encoding:NSUTF8StringEncoding error:nil].longLongValue;
    struct timeval now;
    gettimeofday(&now, NULL);
    const int64_t offset = (int64_t)now.tv_sec - (int64_t)counter, off = offset - kept;
    if (!read) say([NSString stringWithFormat:@"clock: %@", !kept ? @"no date kept yet" : [NSString stringWithFormat:@"the date is off by %lld s", off]]);
    read = true;
    corrected |= off >= -2;         // right already: nothing to correct in this run
    if (kept && off < -2 && !corrected) {       // behind at the start: visionOS guessed. Once only: whoever sets it after that knows better (the network)
        const struct timeval right = {(time_t)(kept + (int64_t)counter), 0};
        corrected = true;
        say([NSString stringWithFormat:@"clock: set forward by %lld s, counter %llu%s", -off, counter, settimeofday(&right, NULL) ? ", refused" : ""]);
    } else if (off < -2 || off > 2) {
        kept = offset;
        [NSFileManager.defaultManager createDirectoryAtPath:kFile.stringByDeletingLastPathComponent withIntermediateDirectories:YES attributes:nil error:nil];
        const bool good = [[NSString stringWithFormat:@"%lld\n", offset] writeToFile:kFile atomically:YES encoding:NSUTF8StringEncoding error:nil];
        say([NSString stringWithFormat:@"clock: the date is kept, counter %llu%s", counter, good ? "" : ", not in a file"]);
    }
}

int main(void) {
    @autoreleasepool {
        beAlone();
        say(@"built " __DATE__ " " __TIME__);
        trustKept();
        uint32_t last = 0;
        bool answered = true;
        bool rateSaid = false, warm = false;
        for (;;) @autoreleasepool {
            if (!rateSaid) rateSaid = sayRecordingRate();
            if (!warm) warm = warmControlCenter();
            sayBattery();
            keepClock();
            union {struct Waiting file; uint8_t sector[kSector];} waiting = {0};
            const int error = readSectors(0, 0, 1, &waiting);
            if (error == ENOTSUP || error == EPERM || error == ENOENT) {
                say([NSString stringWithFormat:@"not available: %s", strerror(error)]);
                return 0;
            }
            if (!error != answered) say(error ? [NSString stringWithFormat:@"the Mac offers no apps: %s", strerror(error)] : @"the Mac offers apps");
            answered = !error;
            waiting.file.name[sizeof waiting.file.name - 1] = 0;
            if (!error && !memcmp(waiting.file.magic, "UXPACK01", 8) && waiting.file.id && waiting.file.id != last) {
                last = waiting.file.id;
                report(last, kProgress, [NSString stringWithFormat:@"%@: %llu bytes", @(waiting.file.name) ?: @"?", waiting.file.bytes]);
                handle(&waiting.file);
            }
            // ENOTCONN: the kernel knows of no Mac and says so at once; the rounds have other work. Any other error: a Mac without this does not answer, and
            // the disk waits half a second for each question.
            sleep(error && error != ENOTCONN ? 30 : 2);
        }
    }
}
