// SPDX-License-Identifier: MIT
// A board that holds a copy of part of the host's disk can answer reads of it (iokit/QcomUsbBlock.cpp has weak defaults: none does). The disk stays the
// host's: writes go there, and a read the board gives back is asked of the host as if nothing had happened.
#ifndef QCOM_USB_BLOCK_LOCAL_H
#define QCOM_USB_BLOCK_LOCAL_H
#include <stdint.h>
class IOMemoryDescriptor;
struct qcom_usb_block_local {   // one read; the board may use `next` while it has it
  qcom_usb_block_local *next;
  IOMemoryDescriptor *buffer;
  uint64_t block, count;        // sectors of 512 bytes on the host's disk
};
extern "C" {
// Before the disk is published, on the bridge's thread. `host` reads up to 256 sectors from the host (true: done), to compare the copy; valid during the
// call only. True: the board will answer.
bool qcom_usb_block_local_start(bool (*host)(uint64_t block, uint32_t count, void *out));
// True: taken, and qcom_usb_block_local_done follows from another thread. Must not wait.
bool qcom_usb_block_local_take(qcom_usb_block_local *read);
// A write to these sectors goes to the host now: a copy that has them is out of date.
void qcom_usb_block_local_written(uint64_t block, uint64_t count);
// The board's answer: good, or false for "ask the host".
void qcom_usb_block_local_done(qcom_usb_block_local *read, bool good);
}
#endif
