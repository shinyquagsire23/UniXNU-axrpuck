// An answer to a question over NSXPC that nobody here can answer: zero for every value, an error where there is room for one.
#pragma once
#import <Foundation/Foundation.h>

static NSError *absent(void) {
    return [NSError errorWithDomain:@"com.apple.arkit" code:100 userInfo:@{NSLocalizedDescriptionKey: @"not on this device"}];
}

extern const char *_Block_signature(void *block);
static bool answer(NSInvocation *call) {
    const NSUInteger last = call.methodSignature.numberOfArguments - 1;
    if (last < 2 || strncmp([call.methodSignature getArgumentTypeAtIndex:last], "@?", 2)) return false;
    __unsafe_unretained id block = nil;
    [call getArgument:&block atIndex:last];
    const char *const types = block ? _Block_signature((__bridge void *)block) : NULL;
    if (!types) return false;
    NSInvocation *const reply = [NSInvocation invocationWithMethodSignature:[NSMethodSignature signatureWithObjCTypes:types]];
    NSError *const error = absent();
    for (NSUInteger i = 1; i < reply.methodSignature.numberOfArguments; ++i) {
        const char *const type = [reply.methodSignature getArgumentTypeAtIndex:i];
        NSUInteger size = 0;
        NSGetSizeAndAlignment(type, &size, NULL);
        NSMutableData *const zero = [NSMutableData dataWithLength:MAX(size, sizeof(void *))];
        if (!strcmp(type, "@\"NSError\"")) [reply setArgument:(void *)&error atIndex:i];
        else [reply setArgument:zero.mutableBytes atIndex:i];
    }
    [reply invokeWithTarget:block];
    return true;
}
