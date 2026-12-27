// The answer to a question nobody can answer: over a real connection, because that is where the block comes from.
#import <Foundation/Foundation.h>
#import <objc/runtime.h>
#include "../answer.h"
@protocol Asked
- (void)travelWithReply:(void (^)(BOOL))reply;
- (void)check:(NSString *)what withReply:(void (^)(BOOL, NSError *))reply;
- (void)numbersWithReply:(void (^)(double, NSArray *, int))reply;
@end
@interface Nobody : NSObject
@end
@implementation Nobody
- (NSMethodSignature *)methodSignatureForSelector:(SEL)s {
    const struct objc_method_description m = protocol_getMethodDescription(@protocol(Asked), s, YES, YES);
    return m.types ? [NSMethodSignature signatureWithObjCTypes:m.types] : [super methodSignatureForSelector:s];
}
- (void)forwardInvocation:(NSInvocation *)call {if (!answer(call)) abort();}
@end
@interface Door : NSObject <NSXPCListenerDelegate>
@end
@implementation Door
- (BOOL)listener:(NSXPCListener *)l shouldAcceptNewConnection:(NSXPCConnection *)c {
    c.exportedInterface = [NSXPCInterface interfaceWithProtocol:@protocol(Asked)];
    c.exportedObject = [Nobody new];
    [c resume];
    return YES;
}
@end
int main(void) {
    @autoreleasepool {
        alarm(10);      // an answer that does not come
        NSXPCListener *const listener = [NSXPCListener anonymousListener];
        Door *const door = [Door new];
        listener.delegate = door;
        [listener resume];
        NSXPCConnection *const c = [[NSXPCConnection alloc] initWithListenerEndpoint:listener.endpoint];
        c.remoteObjectInterface = [NSXPCInterface interfaceWithProtocol:@protocol(Asked)];
        [c resume];
        __block int good = 0;
        id<Asked> const it = [c synchronousRemoteObjectProxyWithErrorHandler:^(NSError *e) {NSLog(@"%@", e); abort();}];
        [it travelWithReply:^(BOOL on) {good += !on;}];
        [it check:@"x" withReply:^(BOOL yes, NSError *e) {good += !yes && e.code == 100;}];
        [it numbersWithReply:^(double d, NSArray *a, int i) {good += d == 0 && !a && !i;}];
        puts(good == 3 ? "answers: ok" : "answers: WRONG");
        return good != 3;
    }
}
