#pragma once
#ifdef __cplusplus
extern "C"
#endif
void slamFeedStart(void (*say)(const char *line));  // does nothing without boot-arg slam=1
#ifdef __cplusplus
extern "C"
#endif
void slamFeedWorn(int worn);  // put on or taken off
