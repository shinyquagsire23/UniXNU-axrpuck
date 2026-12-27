#pragma once
#ifdef __cplusplus
extern "C"
#endif
void camCheckStart(void (*say)(const char *line));  // does nothing without boot-arg cam-check=1
