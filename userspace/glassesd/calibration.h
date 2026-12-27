// The glasses' own calibration: where glassesd keeps it for its trackers, and (C++) how the factory's file is read.
#pragma once
#include <stddef.h>
#include "../../package/AxrpuckCalibration.h"
#ifdef __cplusplus
extern "C" {
#endif
// Once, for good: the glasses' values, or the built-in ones (null) when they could not be had.
void calibrationIs(const struct AxrpuckCalibration *c);
// Waits for that, at most this long; then the built-in ones. 1: the glasses' own.
int calibrationGet(struct AxrpuckCalibration *out, int seconds);
#ifdef __cplusplus
}
#include <string>
// text: an OpenPX DeviceProfile as protobuf text, 890 KB, most of it the displays' tables. False: `why` says what is missing or cannot be.
bool calibrationFrom(const char *text, size_t size, AxrpuckCalibration &out, std::string &why);
#endif
