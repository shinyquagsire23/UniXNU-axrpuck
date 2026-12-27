// An environment variable for everything launchd starts from now on in a domain (type 1, handle 0: the system's; type 2, handle uid: a user's,
// where the apps are), asked for the way `launchctl setenv` does it as root (its request 3/0x333,
// read from launchctl of the same release; visionOS has no launchctl). Gone after a reset.
#pragma once
#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <xpc/xpc.h>

#ifdef __cplusplus
extern "C" {
#endif
struct LaunchOnce {long once; void *ptr;};
extern struct LaunchOnce _os_alloc_once_table[];        // [1] is libxpc's own data
extern int _xpc_pipe_interface_routine(xpc_object_t pipe, uint64_t interface, xpc_object_t request, xpc_object_t *reply, uint64_t flags);
#ifdef __cplusplus
}
#endif

// 0, or why launchd did not take it.
static int launch_setenv(uint64_t type, uint64_t handle, const char *name, const char *value) {
    const uint8_t *const own = (const uint8_t *)_os_alloc_once_table[1].ptr;
    if (!own) return ENXIO;
    xpc_object_t pipe = NULL;
#if __has_feature(objc_arc)
    pipe = (__bridge xpc_object_t)*(void *const *)(own + 0x18);
#else
    memcpy(&pipe, own + 0x18, sizeof pipe);
#endif
    if (!pipe || strcmp(xpc_type_get_name(xpc_get_type(pipe)), "pipe")) return EPIPE;
    xpc_object_t request = xpc_dictionary_create(NULL, NULL, 0), variables = xpc_dictionary_create(NULL, NULL, 0), reply = NULL;
    xpc_dictionary_set_string(variables, name, value);
    xpc_dictionary_set_value(request, "envvars", variables);
    xpc_dictionary_set_uint64(request, "type", type);
    xpc_dictionary_set_uint64(request, "handle", handle);
    xpc_dictionary_set_uint64(request, "subsystem", 3);
    xpc_dictionary_set_uint64(request, "routine", 0x333);
    int error = _xpc_pipe_interface_routine(pipe, 0, request, &reply, own[0x58] ? 2 : 6);
    if (!error && reply) error = (int)xpc_dictionary_get_int64(reply, "error");
#if !__has_feature(objc_arc)
    xpc_release(request);
    xpc_release(variables);
    if (reply) xpc_release(reply);
#endif
    return error;
}
