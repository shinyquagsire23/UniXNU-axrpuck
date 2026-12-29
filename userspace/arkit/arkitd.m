// Stands in for Apple's arkitd, which needs a camera processor this board lacks: gives apps the hands glassesd found (handspace.h) and
// the place of the head (headspace.h). Apple's own ARKitDaemon.framework does the talking (connections, permission, the shared-memory channel);
// this is its owner and the source of its data. For every other ARKit service there is a Nobody, who takes the connection and knows nothing: a client whose connection is refused
// takes that for a restart of arkitd and tries again at once, forever, and one left without an answer waits.
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "answer.h"
#include "arhand.h"
#include "handspace.h"
#include "headspace.h"

extern id objc_loadWeakRetained(void *place) __attribute__((ns_returns_retained));

static void say(NSString *text) {
    static int console = -1;
    if (console < 0) console = open("/dev/console", O_WRONLY | O_NOCTTY);
    if (console >= 0) dprintf(console, "arkitd: %s\n", text.UTF8String);
}

// ARKitFoundation's setters, so that the message's layout stays Apple's business. Hand 0 is the right one, 1 the left (ar_hand_chirality).
static size_t (*messageSize)(void);
static void *(*uncorrected)(void *message), *(*corrected)(void *message), *(*handOf)(void *hands, long type), *(*fingerOf)(void *hand, long finger);
static void (*setTimes)(void *message, double seconds), (*setNumber)(void *message, uint64_t number), (*setValid)(void *hands, long type, bool valid);
static void (*setDevice)(void *hands, const simd_float4x4 *worldFromDevice), (*setWrist)(void *hand, const simd_float4x4 *deviceFromWrist);
static void (*setSide)(void *hand, long type), (*setIdentifier)(void *hand, uint64_t identifier), (*setPalm)(void *hand, const float place[3]);
static void (*setWristSure)(void *hand, float sure), (*setHealth)(void *hand, float health), (*setArmSure)(void *hand, long joint, float sure);
static void (*setArm)(void *hand, int joint, const simd_float4x4 *parentFromJoint), (*setJoint)(void *finger, int joint, const simd_float4x4 *parentFromJoint);
static void (*setJointSure)(void *finger, int joint, float sure);
static void *(*reserve)(id channel, uint32_t type, size_t size, size_t align);
static void (*commit)(id channel, void *message);
static bool (*closed)(id channel), (*receive)(id channel, uint32_t patience, void **message, size_t *size, uint32_t *type);

static bool findFunctions(void) {
    const struct {void *place; const char *name;} all[] = {
        {&messageSize, "ARHandsMessageSize"}, {&uncorrected, "ARHandsMessageGetUncorrectedData"}, {&corrected, "ARHandsMessageGetCorrectedData"},
        {&handOf, "ARHandsGetHandByTypeNoCheck"}, {&fingerOf, "ARHandGetFingerByType"}, {&setTimes, "ARHandsMessageSetAllTimestamps"},
        {&setNumber, "ARHandsMessageSetMessageId"}, {&setValid, "ARHandsSetHandValidByType"}, {&setDevice, "ARHandsSetDeviceToWorldTransform"},
        {&setWrist, "ARHandSetWristTransform"}, {&setSide, "ARHandSetChirality"}, {&setIdentifier, "ARHandSetIdentifier"}, {&setPalm, "ARHandSetPalmCenter"},
        {&setWristSure, "ARHandSetWristConfidence"}, {&setHealth, "ARHandSetTrackingHealthScore"}, {&setArmSure, "ARHandSetForearmConfidenceByType"},
        {&setArm, "ARHandSetForearmJointTransformByType"}, {&setJoint, "ARFingerSetJointTransformByIndex"}, {&setJointSure, "ARFingerSetJointConfidenceByIndex"},
        {&reserve, "channel_reserve_aligned_message"}, {&commit, "channel_commit_message"},
        {&closed, "channel_rt_poll_closed"}, {&receive, "channel_rt_receive_message"},
    };
    bool good = true;
    for (size_t i = 0; i < sizeof all / sizeof *all; ++i) {
        void *const found = dlsym(RTLD_DEFAULT, all[i].name);
        *(void **)all[i].place = found;
        if (!found) {say([NSString stringWithFormat:@"no %s", all[i].name]); good = false;}
    }
    return good;
}
static void fillMessage(void *message, const struct HandSpaceData *data, uint64_t number) {
    memset(message, 0, messageSize());
    setTimes(message, (double)data->ns * 1e-9);
    setNumber(message, number);
    for (int copy = 0; copy < 2; ++copy) {
        void *const hands = copy ? corrected(message) : uncorrected(message);
        setDevice(hands, &matrix_identity_float4x4);        // the joints are in the room already
        for (long type = 0; type < 2; ++type) {
            const struct Hand *const from = &data->hand[type ? 0 : 1];
            void *const to = handOf(hands, type);
            setSide(to, type);
            setValid(hands, type, from->tracked);
            if (!from->tracked) continue;
            struct ArHand hand;
            ar_hand(from, !type, &hand);
            const float palm[3] = {hand.palm.x, hand.palm.y, hand.palm.z};
            setIdentifier(to, (uint64_t)type + 1);
            setWrist(to, &hand.wrist);
            setWristSure(to, 1);
            setHealth(to, 1);
            setPalm(to, palm);
            for (int j = 0; j < 2; ++j) {setArm(to, j, &hand.forearm[j]); setArmSure(to, j, 1);}
            for (int f = 0; f < 5; ++f) for (int j = 0; j < (f ? 5 : 4); ++j) {
                setJoint(fingerOf(to, f), j, &hand.finger[f][j]);
                setJointSure(fingerOf(to, f), j, 1);
            }
        }
    }
}

@interface NSObject (ARDaemonService)
+ (NSString *)serviceName;
+ (Class)remoteServiceClass;                // the app's side, which knows the interface
+ (NSXPCInterface *)daemonServiceInterface;
+ (NSXPCInterface *)remoteServiceInterface;
+ (NSXPCInterface *)controlInterface;
- (instancetype)initWithConnection:(NSXPCConnection *)connection;
- (void)setDataSource:(id)source;
- (void)setDelegate:(id)delegate;
- (long long)setDataAccessAllowed:(BOOL)allowed;
- (void)setClientProcessForTaskState:(id)update withCompletionHandler:(void (^)(void))done;   // an ARProcessMonitorStateUpdate
- (instancetype)initWithARProcessTaskState:(long long)state;
- (instancetype)initWithAnchorID:(NSUUID *)anchor anchorTransform:(simd_float4x4)place;   // an ARWorldOrigin
- (void)setDaemonWorldOrigin:(id)origin completion:(void (^)(void))done;
- (int)clientProcessIdentifier;
- (unsigned long long)authorizationStatus;
- (NSString *)clientProcessName;
- (id)clientService;                        // the app's side
- (void)serviceConfiguredWithError:(NSError *)error;
- (BOOL)requiresChannelSetup;
- (BOOL)requiresDispatchChannelSetup;
- (void)beginRTChannelCreation;
- (void)beginDispatchChannelCreation;
@end

@interface Nobody : NSObject
@end
@implementation Nobody {NSString *_name; Protocol *_protocol; NSMutableSet *_told;}
- (instancetype)initWithName:(NSString *)name protocol:(Protocol *)protocol {
    if ((self = [super init])) {_name = name; _protocol = protocol; _told = [NSMutableSet new];}
    return self;
}
- (void)startService:(void (^)(BOOL))reply {
    NSXPCConnection *const connection = NSXPCConnection.currentConnection;
    if (reply) reply(NO);
    if (connection.remoteObjectInterface) [connection.remoteObjectProxy serviceConfiguredWithError:absent()];      // or its callers wait for a timeout
}
- (void)serviceIsSupportedWithReplyVerbose:(void (^)(BOOL, NSError *))reply {
    if (reply) reply(NO, absent());
}
- (NSMethodSignature *)methodSignatureForSelector:(SEL)selector {
    NSMethodSignature *const known = [super methodSignatureForSelector:selector];
    if (known) return known;
    for (int needed = 1; needed >= 0; --needed) {
        const struct objc_method_description m = protocol_getMethodDescription(_protocol, selector, needed, YES);
        if (m.types) return [NSMethodSignature signatureWithObjCTypes:m.types];
    }
    return [NSMethodSignature signatureWithObjCTypes:"v@:"];
}
// Whoever asked may wait for the answer (backboardd does, at its start): zero for every value, and an error where there is room for one.
- (void)forwardInvocation:(NSInvocation *)call {
    NSString *const what = NSStringFromSelector(call.selector);
    const bool replied = answer(call);
    @synchronized (self) {if (_told.count > 20 || [_told containsObject:what]) return; [_told addObject:what];}
    say([NSString stringWithFormat:@"%@ was asked to %@%s", _name, what, replied ? ", answered" : ""]);
}
@end

// Between a connection and Apple's service: tells once what is asked of it.
@interface Watch : NSProxy
@end
@implementation Watch {id _service; NSString *_name; NSMutableSet *_told; Class _base;}
// base: the service only does what this class above it can do. What it has of its own needs an algorithm that is not here, and would leave whoever
// asks without an answer: it is answered like a Nobody does. Nil for a service that can do everything.
- (instancetype)initWithService:(id)service name:(NSString *)name only:(Class)base {
    _service = service; _name = name; _told = [NSMutableSet new]; _base = base;
    return self;
}
- (NSMethodSignature *)methodSignatureForSelector:(SEL)selector {return [_service methodSignatureForSelector:selector];}
- (BOOL)respondsToSelector:(SEL)selector {return [_service respondsToSelector:selector];}
- (void)forwardInvocation:(NSInvocation *)call {
    NSString *const what = NSStringFromSelector(call.selector);
    bool told;
    @synchronized (_told) {told = [_told containsObject:what]; [_told addObject:what];}
    const bool can = !_base || class_getInstanceMethod(_base, call.selector);
    if (!told) say([NSString stringWithFormat:@"%@ is asked to %@%s", _name, what, can ? "" : ", which nobody can here"]);
    if (can) [call invokeWithTarget:_service];
    else answer(call);
}
@end

// What tccd answers to a question for the wearer's permission, and why: Apple's class keeps the reason to itself.
extern int csops(pid_t pid, unsigned int what, void *data, size_t size);
static id (*askTCC)(id self, SEL selector, CFStringRef service, id credential);
static uint64_t (*recordRight)(id record), (*recordReason)(id record);
static id askTCCAloud(id self, SEL selector, CFStringRef service, id credential) {
    id const record = askTCC(self, selector, service, credential);
    say([NSString stringWithFormat:@"%@ for %@: right %llu, reason %llu%s", service, [self clientProcessName],
         record && recordRight ? recordRight(record) : 99, record && recordReason ? recordReason(record) : 99, record ? "" : ", no record"]);
    return record;
}
static void listenToTCC(void) {
    const Method m = class_getInstanceMethod(NSClassFromString(@"ARAuthorizationDaemonService"), NSSelectorFromString(@"requestTCCAuthorizationForService:withCredential:"));
    recordRight = (uint64_t (*)(id))dlsym(RTLD_DEFAULT, "tcc_authorization_record_get_authorization_right");
    recordReason = (uint64_t (*)(id))dlsym(RTLD_DEFAULT, "tcc_authorization_record_get_authorization_reason");
    if (m) askTCC = (id (*)(id, SEL, CFStringRef, id))method_setImplementation(m, (IMP)askTCCAloud);
}

// The service's own writers to its app (struct ARRTWriter in ARHandTrackingDaemonService's _data): the hands as measured and the hands moved on, both
// for an app that asks where they are now, and the fifth, whose channel wakes the app for its anchor updates.
struct Writer {void *channel, *dispatchChannel; _Atomic bool authorized, dataAllowed; uint64_t size; uint32_t type;};
enum {kFirstWriter = 24, kMeasured = 0, kMoved = 1, kUpdates = 4};
static_assert(sizeof(struct Writer) == 40, "ARRTWriter");

// Where the head is. An app's WorldTrackingProvider asks Apple's prediction service, through a channel of its own and waiting for the answer
// (ARCPredictorGetPoseWithOutputs); the service's thread calls this for each question, and Apple's version asks a predictor that computes in the
// camera processor. NO ends the thread: the channel is closed. _predictorAuth: permission, in front, data allowed.
static struct HeadSpace *_Atomic theHead;           // never unmapped: these threads read it at any time
static _Atomic uint64_t asked, known;
static Ivar askingChannel, askingRight;
static BOOL answerWhereTheHeadIs(id self, SEL selector) {
    (void)selector;
    id const channel = object_getIvar(self, askingChannel);
    if (!channel || closed(channel)) return NO;
    void *question = NULL;
    size_t size = 0;
    uint32_t type = 0;
    if (!receive(channel, UINT32_MAX /* for ever */, &question, &size, &type) || type != HEAD_ASKED || size != sizeof(double)) return YES;
    double seconds;
    memcpy(&seconds, question, sizeof seconds);
    const _Atomic bool *const right = (const _Atomic bool *)((const char *)(__bridge void *)self + ivar_getOffset(askingRight));
    struct HeadAnswer *const slot = reserve(channel, HEAD_ANSWERED, sizeof *slot, 8);
    if (!slot) return YES;
    struct HeadAnswer a;                            // the slot may be aligned to 8 only
    head_answer(theHead, seconds, clock_gettime_nsec_np(CLOCK_UPTIME_RAW), right[0] && right[1] && right[2], &a);
    memcpy(slot, &a, sizeof a);
    commit(channel, slot);
    ++asked;
    known += a.status == HEAD_TRACKED;
    return YES;
}
static bool answerForTheHead(void) {
    const Class c = NSClassFromString(@"ARPredictorDaemonService");
    const Method m = c ? class_getInstanceMethod(c, NSSelectorFromString(@"_receiveMessage")) : NULL;
    askingChannel = c ? class_getInstanceVariable(c, "_query_channel") : NULL;
    askingRight = c ? class_getInstanceVariable(c, "_predictorAuth") : NULL;
    if (!m || !askingChannel || !askingRight || !reserve || !commit || !closed || !receive || !NSClassFromString(@"ARWorldTrackingDaemonService")) return false;
    method_setImplementation(m, (IMP)answerWhereTheHeadIs);
    return true;
}
// The newest memory of glassesd's: a glassesd started anew has a new file.
static void findTheHead(void) {
    static dispatch_once_t once;
    static NSObject *lock;
    dispatch_once(&once, ^{lock = [NSObject new];});
    @synchronized (lock) {
        static ino_t have;
        static uint64_t last;
        static bool told;
        const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
        if (last && now - last < NSEC_PER_SEC) return;
        last = now;
        const int file = open(HEADSPACE_PATH, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
        struct stat st;
        const bool there = file >= 0 && !fstat(file, &st) && st.st_size >= (off_t)sizeof(struct HeadSpace);
        if (!there && !told) {told = true; say([NSString stringWithFormat:@"no memory of the head's yet: %s", file < 0 ? strerror(errno) : "too small"]);}
        if (there && (!theHead || st.st_ino != have)) {
            struct HeadSpace *const memory = mmap(NULL, sizeof *memory, PROT_READ, MAP_SHARED, file, 0);
            if (memory != MAP_FAILED && memory->magic == HEADSPACE_MAGIC && memory->size == sizeof *memory) {
                theHead = memory;
                have = st.st_ino;
                say(@"the head's memory is there");
            } else if (memory != MAP_FAILED) munmap(memory, sizeof *memory);
        }
        if (file >= 0) close(file);
    }
}

@interface Services : NSObject <NSXPCListenerDelegate>
@end
static const char kReady;         // set on a service that has its first place
static const char kSerial;        // the number of the place that it has

@implementation Services {
    NSMutableArray<NSXPCListener *> *_listeners;
    NSMutableDictionary<NSValue *, NSString *> *_names;
    NSMutableSet *_running;                 // every service with a connection
    NSMutableArray *_hands;                 // those that want hands
    NSMutableArray *_placed;                // those, and the ones that want the head: each app is told where its own space is
    NSMutableDictionary<NSString *, Class> *_kinds;
    unsigned _nobodies;
    ptrdiff_t _writers;
    struct HandSpace *_space;
    uint64_t _number, _sent[2], _last;
    int _quiet;
    bool _told, _head;
    void *_message;
    dispatch_source_t _tick;
}
- (void)start {
    _listeners = [NSMutableArray new]; _names = [NSMutableDictionary new]; _running = [NSMutableSet new]; _hands = [NSMutableArray new]; _placed = [NSMutableArray new]; _kinds = [NSMutableDictionary new];
    const bool framework = dlopen("/System/Library/PrivateFrameworks/ARKitDaemon.framework/ARKitDaemon", RTLD_NOW) != NULL;
    const Class hands = NSClassFromString(@"ARHandTrackingDaemonService");
    const Ivar data = hands ? class_getInstanceVariable(hands, "_data") : NULL;
    if (!framework || !data || !findFunctions()) say([NSString stringWithFormat:@"no hands: framework %d, service %d", framework, data != NULL]);
    else {
        _writers = ivar_getOffset(data) + kFirstWriter;
        _message = calloc(1, messageSize());
    }
    _head = framework && answerForTheHead();
    listenToTCC();
    unsigned total = 0;
    Class *const classes = objc_copyClassList(&total);
    const Class base = NSClassFromString(@"ARDaemonService"), control = NSClassFromString(@"ARBaseDaemonControl");
    for (unsigned i = 0; base && i < total; ++i) {
        Class above = class_getSuperclass(classes[i]);
        while (above && above != base && above != control) above = class_getSuperclass(above);
        NSString *const name = above ? [classes[i] serviceName] : nil;
        if (name) _kinds[name] = classes[i];
    }
    free(classes);
    NSDictionary *const job = [NSDictionary dictionaryWithContentsOfFile:@"/System/Library/LaunchDaemons/com.apple.arkitd.plist"];
    for (NSString *name in job[@"MachServices"]) {
        // Marked unavailable for apps only.
        NSXPCListener *const listener = ((NSXPCListener *(*)(id, SEL, NSString *))objc_msgSend)([NSXPCListener alloc], sel_registerName("initWithMachServiceName:"), name);
        listener.delegate = self;
        _names[[NSValue valueWithNonretainedObject:listener]] = name;
        [_listeners addObject:listener];
    }
    for (NSXPCListener *listener in _listeners) [listener resume];
    say([NSString stringWithFormat:@"started, built " __TIME__ ", pid %d uid %d, %lu services (%lu known), hands %s, head %s", getpid(), getuid(), (unsigned long)_listeners.count, (unsigned long)_kinds.count, _message ? "yes" : "no", _head ? "yes" : "no"]);
    if (!_message && !_head) return;
    _tick = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, DISPATCH_TIMER_STRICT, dispatch_get_global_queue(QOS_CLASS_USER_INTERACTIVE, 0));
    dispatch_source_set_timer(_tick, DISPATCH_TIME_NOW, NSEC_PER_SEC / 90, NSEC_PER_MSEC);
    dispatch_source_set_event_handler(_tick, ^{@autoreleasepool {[self tick];}});
    dispatch_resume(_tick);
}
- (BOOL)listener:(NSXPCListener *)listener shouldAcceptNewConnection:(NSXPCConnection *)connection {
    NSString *const name = _names[[NSValue valueWithNonretainedObject:listener]], *const last = name.pathExtension;
    const Class kind = _kinds[name];
    uint32_t flags = 0;
    csops(connection.processIdentifier, 0, &flags, sizeof flags);
    const bool system = flags & 0x4000000;
    // The head only for apps. visionOS's own programs know it from the simulated headset and ask this service for other things (backboardd: where
    // it may put apps' spaces, travel mode), which nobody here can do; to them it stays absent, as before.
    const bool world = [last isEqual:@"worldTracking"], head = _head && !system && (world || [last isEqual:@"prediction"]);
    const bool real = head || (_message && ([last isEqual:@"handTracking"] || [last isEqual:@"authorization"]));
    id const service = real ? [[kind alloc] initWithConnection:connection] : nil;
    if (!service) {
        NSXPCInterface *const interface = [kind respondsToSelector:@selector(controlInterface)] ? [kind controlInterface] :
                                          [kind respondsToSelector:@selector(remoteServiceClass)] ? [[kind remoteServiceClass] daemonServiceInterface] : nil;
        const unsigned count = ++_nobodies;
        if (count < 60 || count % 1000 == 0) say([NSString stringWithFormat:@"nobody for %@, asked by pid %d (%u)%s", last, connection.processIdentifier, count, interface ? "" : ", no interface"]);
        if (!interface) return NO;
        connection.exportedInterface = interface;
        if ([kind respondsToSelector:@selector(remoteServiceClass)]) connection.remoteObjectInterface = [[kind remoteServiceClass] remoteServiceInterface];
        connection.exportedObject = [[Nobody alloc] initWithName:last protocol:interface.protocol];
        [connection resume];
        return YES;
    }
    if (kind == NSClassFromString(@"ARHandTrackingDaemonService")) for (int i = 0; i <= kUpdates; i += i == kMoved ? kUpdates - kMoved : 1) {
        const struct Writer *const w = [self writer:i of:service];
        if (w->size != messageSize()) {say([NSString stringWithFormat:@"writer %d has size %llu, not %zu", i, w->size, messageSize()]); return NO;}
    }
    [service setDataSource:self];
    [service setDelegate:self];
    @synchronized (self) {[_running addObject:service];}
    say([NSString stringWithFormat:@"%@ for %@ (pid %d%s), permission %llu", last, [service clientProcessName], connection.processIdentifier,
         system ? ", part of the system" : "", [service respondsToSelector:@selector(authorizationStatus)] ? [service authorizationStatus] : 99]);
    connection.exportedObject = [[Watch alloc] initWithService:service name:[NSString stringWithFormat:@"%@ %d", last, connection.processIdentifier]
                                                              only:world ? NSClassFromString(@"ARDaemonService") : Nil];
    [connection resume];
    return YES;
}
- (struct Writer *)writer:(int)index of:(id)service {return (struct Writer *)((char *)(__bridge void *)service + _writers) + index;}

// Where each app's space is, and every 10 s how the questions went.
- (void)tickHead:(NSArray *)services {
    findTheHead();
    const struct HeadSpace *const head = theHead;
    axrpuck_origin_t origin[AXRPUCK_ORIGINS];
    if (head && axrpuck_origins_read(&head->origins, origin)) [self placeAll:services from:origin];
    static uint64_t last;
    const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    if (now - last < 10 * NSEC_PER_SEC || !asked) return;
    last = now;
    struct HeadSample h;
    const bool there = head && headspace_at(head, now, now, &h);
    const uint64_t all = atomic_exchange(&asked, 0), good = atomic_exchange(&known, 0);
    say([NSString stringWithFormat:@"the head was asked for %llu times, known %llu times; %@", all, good,
         there ? [NSString stringWithFormat:@"now at %.2f %.2f %.2f", h.p[0], h.p[1], h.p[2]] : @"now unknown"]);
}

// Ninety times a second, as on Apple's hardware: glassesd has moved the hands on to this moment.
- (void)tick {
    NSArray *services, *placed;
    @synchronized (self) {services = _hands.count ? _hands.copy : nil; placed = _placed.count ? _placed.copy : nil;}
    if (!placed) return;
    if (_head) [self tickHead:placed];
    if (!services) return;
    const uint64_t now = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    if (!_space && now - _last > NSEC_PER_SEC) {
        _last = now;
        const int file = open(HANDSPACE_PATH, O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
        void *const memory = file < 0 ? MAP_FAILED : mmap(NULL, sizeof *_space, PROT_READ, MAP_SHARED, file, 0);
        const int error = errno;
        if (file >= 0) close(file);
        if (memory == MAP_FAILED) {
            if (!_told) {_told = true; say([NSString stringWithFormat:@"the hands' memory cannot be %s: %s", file < 0 ? "opened" : "mapped", strerror(error)]);}
            return;
        }
        if (((struct HandSpace *)memory)->magic == HANDSPACE_MAGIC && ((struct HandSpace *)memory)->size == sizeof *_space) {_space = memory; say(@"the hands' memory is there");}
        else munmap(memory, sizeof *_space);
    }
    struct HandSpaceData data = {0};
    if (!_space || !handspace_read(_space, &data)) return;
    if ((int64_t)(now - data.ns) > (int64_t)NSEC_PER_SEC && now - _last > NSEC_PER_SEC) {   // a glassesd started anew has a new file
        munmap(_space, sizeof *_space);
        _space = NULL;
        _last = 0;
        return;
    }
    if (!theHead) [self placeAll:services from:data.origin];        // a glassesd from before it told the head's place
    if ((int64_t)(now - data.ns) > 100 * (int64_t)NSEC_PER_MSEC) {data.ns = now; data.hand[0].tracked = data.hand[1].tracked = 0;}
    _quiet = data.hand[0].tracked || data.hand[1].tracked ? 0 : _quiet + 1;
    if (_quiet > 10 && _quiet % 90) return;                 // "no hands" now and then, for whoever comes later
    fillMessage(_message, &data, ++_number);
    for (id service in services) for (int i = 0; i <= kUpdates; i += i == kMoved ? kUpdates - kMoved : 1) {
        struct Writer *const w = [self writer:i of:service];
        if (!w->authorized || !w->dataAllowed) continue;
        id const channel = objc_loadWeakRetained(i == kUpdates ? &w->dispatchChannel : &w->channel);
        void *const slot = channel ? reserve(channel, w->type, w->size, 8) : NULL;
        if (!slot) continue;                                // the app has not read the last ones, or does not read these at all
        memcpy(slot, _message, w->size);
        commit(channel, slot);
        ++_sent[i == kUpdates];
    }
    if (now - _last < 10 * NSEC_PER_SEC) return;
    _last = now;
    const struct Writer *const a = [self writer:kMeasured of:services.lastObject], *const b = [self writer:kUpdates of:services.lastObject];
    say([NSString stringWithFormat:@"%lu apps, messages %llu for \"now\", %llu as updates, hands %d %d; last app: permission %d %d, access %d %d", (unsigned long)services.count, _sent[0], _sent[1],
         data.hand[0].tracked, data.hand[1].tracked, a->authorized, b->authorized, a->dataAllowed, b->dataAllowed]);
    _sent[0] = _sent[1] = 0;
}

// Where an app's own space begins: at the wearer's feet when it opened, told by backboardd (xr/AxrpuckOrigin.h) in the
// joints' space. Before that, the zero of visionOS's world on the floor: the head starts there at the simulated headset's height.
static const float kStanding = 1.6f;
- (void)place:(id)service from:(const axrpuck_origin_t *)origin {
    simd_float4x4 place = matrix_identity_float4x4;
    if (origin) memcpy(&place, origin->place, sizeof place);
    else place.columns[3].y = -kStanding;
    [service setDaemonWorldOrigin:[[NSClassFromString(@"ARWorldOrigin") alloc] initWithAnchorID:nil anchorTransform:place] completion:^{}];
    if (origin) say([NSString stringWithFormat:@"the space of %@ is at %.2f %.2f %.2f", [service clientProcessName], place.columns[3].x, place.columns[3].y, place.columns[3].z]);
}
// The first one: where backboardd has already put the app's space, or a guess. An app may put things down where its first answer says it is.
- (void)placeFirst:(id)service {
    findTheHead();
    const struct HeadSpace *const head = theHead;
    axrpuck_origin_t origin[AXRPUCK_ORIGINS];
    const int pid = [service clientProcessIdentifier];
    if (head && axrpuck_origins_read(&head->origins, origin)) for (int i = 0; i < AXRPUCK_ORIGINS; ++i) {
        if (!origin[i].serial || origin[i].pid != pid) continue;
        objc_setAssociatedObject(service, &kSerial, @(origin[i].serial), OBJC_ASSOCIATION_RETAIN);
        [self place:service from:&origin[i]];
        return;
    }
    [self place:service from:NULL];
}
// The newest place for each service, when there is a new one.
- (void)placeAll:(NSArray *)services from:(const axrpuck_origin_t *)origins {
    for (id service in services) {
        const int pid = [service clientProcessIdentifier];
        for (int i = 0; i < AXRPUCK_ORIGINS; ++i) {
            if (!origins[i].serial || origins[i].pid != pid) continue;
            if ([objc_getAssociatedObject(service, &kSerial) unsignedIntValue] == origins[i].serial) break;
            if (!objc_getAssociatedObject(service, &kReady)) break;     // it gets its first place when it starts, below
            objc_setAssociatedObject(service, &kSerial, @(origins[i].serial), OBJC_ASSOCIATION_RETAIN);
            [self place:service from:&origins[i]];
            break;
        }
    }
}

// ARDaemonServiceDataSource
- (BOOL)serviceIsSupportedVerbose:(id)service error:(NSError **)error {(void)service; if (error) *error = nil; return YES;}
- (long long)numberOfActiveConnectionsForService:(id)service {
    long long count = 0;
    @synchronized (self) {for (id one in _running) count += [one class] == [service class];}
    return count;
}
- (id)service:(id)service peerServiceOfType:(Class)type {(void)service; (void)type; return nil;}
// ARDaemonServiceDelegate
- (void)serviceDidStart:(id)service {
    const bool hands = [service class] == NSClassFromString(@"ARHandTrackingDaemonService");
    // Only the ones for apps get here for the other two.
    const bool head = [service class] == NSClassFromString(@"ARPredictorDaemonService") || [service class] == NSClassFromString(@"ARWorldTrackingDaemonService");
    @synchronized (self) {
        if (hands && ![_hands containsObject:service]) [_hands addObject:service];
        if ((hands || head) && ![_placed containsObject:service]) [_placed addObject:service];
    }
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        [[service clientService] serviceConfiguredWithError:nil];   // only now is it running for the app
        if ([service requiresChannelSetup]) [service beginRTChannelCreation];
        if ([service requiresDispatchChannelSetup]) [service beginDispatchChannelCreation];
        // Apple's daemon withdraws the data from apps in the background; here an app has it while it runs.
        // An app gets data when it runs in front (state 3; 4 is the background), we allow it, and it knows where its origin is in the room. In this order: to an app that
        // is not allowed data the origin is not even sent (ARDaemonService sendMessageToClient:droppedMessage:).
        // The prediction service opens its channel at the second of these.
        if (hands || head) {
            [service setClientProcessForTaskState:[[NSClassFromString(@"ARProcessMonitorStateUpdate") alloc] initWithARProcessTaskState:3]
                            withCompletionHandler:^{}];
            [service setDataAccessAllowed:YES];
            [self placeFirst:service];
            objc_setAssociatedObject(service, &kReady, @YES, OBJC_ASSOCIATION_RETAIN);
        }
        if (hands || head) say([NSString stringWithFormat:@"%@ started %@, permission %llu", [service clientProcessName], [[service class] serviceName].pathExtension, [service authorizationStatus]]);
    });
}
- (void)ended:(id)service {@synchronized (self) {[_running removeObject:service]; [_hands removeObject:service]; [_placed removeObject:service];}}
- (void)serviceDidInvalidate:(id)service {[self ended:service];}
- (void)serviceDidInterrupt:(id)service {[self ended:service];}
- (void)serviceNeedsAlgorithmUpdate:(id)service withCompletionHandler:(void (^)(id))done {(void)service; if (done) done(nil);}
- (void)acquireUXMAssertion:(unsigned char)which {(void)which;}
- (void)releaseUXMAssertion:(unsigned char)which {(void)which;}
- (void)service:(id)service didUpdateAuthorizationType:(id)type forBundle:(id)bundle authorizationStatus:(unsigned long long)status {
    (void)service;
    say([NSString stringWithFormat:@"permission %@ of %@: %llu", type, bundle, status]);
}
- (void)service:(id)service setWorldOriginAnchorID:(id)anchor anchorOffset:(simd_float4x4)offset forProcessID:(int)pid
        withWorldOriginCompletionHandler:(void (^)(id))origin withCompletionHandler:(void (^)(id))done {
    (void)service; (void)anchor; (void)offset; (void)pid;
    if (origin) origin(nil);
    if (done) done(nil);
}
- (void)service:(id)service didUpdateWorldOrigins:(id)origins withCompletionHandler:(void (^)(id))done {(void)service; (void)origins; if (done) done(nil);}
@end

int main(void) {
    @autoreleasepool {
        static Services *services;
        services = [Services new];
        [services start];
    }
    dispatch_main();
}
