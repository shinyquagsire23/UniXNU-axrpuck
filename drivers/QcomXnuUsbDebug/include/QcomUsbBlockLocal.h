// SPDX-License-Identifier: MIT
// A board can answer for part of the host's disk (iokit/QcomUsbBlock.cpp has weak defaults: none does): from a copy, where the host stays the master and is
// asked whatever the board gives back, or as the only place where that part is up to date, where a failure is a failure.
#ifndef QCOM_USB_BLOCK_LOCAL_H
#define QCOM_USB_BLOCK_LOCAL_H
#include <stdint.h>
class IOMemoryDescriptor;
enum : uint32_t {kQcomUsbBlockLocalRead, kQcomUsbBlockLocalWrite, kQcomUsbBlockLocalFlush};
enum : uint32_t {kQcomUsbBlockLocalGood, kQcomUsbBlockLocalAskHost, kQcomUsbBlockLocalFailed};
struct qcom_usb_block_local {   // one request; the board may use `next` while it has it
  qcom_usb_block_local *next;
  IOMemoryDescriptor *buffer;
  uint64_t block, count;        // sectors of 512 bytes on the host's disk; none for a flush
  uint32_t what;                // kQcomUsbBlockLocalRead, Write or Flush
  bool through;                 // a write that must be on the medium when it is done
};
extern "C" {
// Before the disk is published, on the bridge's thread. `host` reads up to 256 sectors from the host (true: done), to compare the copy; valid during the
// call only. True: the board will answer.
bool qcom_usb_block_local_start(bool (*host)(uint64_t block, uint32_t count, void *out));
// True: taken, and qcom_usb_block_local_done follows from another thread. Must not wait.
bool qcom_usb_block_local_take(qcom_usb_block_local *request);
// A write to these sectors goes to the host now: a copy that has them is out of date.
void qcom_usb_block_local_written(uint64_t block, uint64_t count);
// The board's answer: Good, AskHost or Failed.
void qcom_usb_block_local_done(qcom_usb_block_local *request, uint32_t how);
}
#endif
