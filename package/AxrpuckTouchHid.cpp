// SPDX-License-Identifier: BSD-2-Clause-Patent
// The trackpad's HID device for visionOS (boot-arg touch=3): a relative pointer with two buttons, wheel and pan. visionOS has no
// service filter for touchpad finger collections of unknown vendors, so AxrpuckTouchGesture.h turns the touches into pointer reports.
// Built by scripts/axrpuck_hid.py against the public IOHIDFamily headers and bound to the collection's own IOHIDDevice; the pattern is
// UniXNU-sheng's KeyboardCover.cpp.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>

namespace {
const uint8_t kDescriptor[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x01, 0xa1, 0x00,                          // mouse, report 1, pointer
    0x05, 0x09, 0x19, 0x01, 0x29, 0x02, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02,  // two buttons
    0x95, 0x06, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0x80, 0x26, 0xff, 0x7f, 0x75, 0x10, 0x95, 0x02, 0x81, 0x06,  // X, Y
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,                          // wheel
    0x05, 0x0c, 0x0a, 0x38, 0x02, 0x81, 0x06,                                                       // AC pan
    0xc0, 0xc0,
};
constexpr uint32_t kReportBytes = 8;
}  // namespace

class AxrpuckTouchpad : public IOHIDDevice {
    OSDeclareDefaultStructors(AxrpuckTouchpad)
    IOWorkLoop *inputLoop = nullptr;
    IOCommandGate *gate = nullptr;
    IOBufferMemoryDescriptor *inputReport = nullptr;
    bool gateAdded = false, stopping = false;

    static IOReturn submitAction(OSObject *owner, void *bytes, void *, void *, void *) {
        AxrpuckTouchpad *self = OSDynamicCast(AxrpuckTouchpad, owner);
        if (!self || self->stopping || !self->inputReport) return kIOReturnNotReady;
        self->inputReport->setLength(kReportBytes);
        return self->inputReport->writeBytes(0, bytes, kReportBytes) == kReportBytes
            ? self->handleReport(self->inputReport, kIOHIDReportTypeInput, 0) : kIOReturnNoSpace;
    }

public:
    IOReturn submit(uint8_t *bytes) {return gate ? gate->runAction(&AxrpuckTouchpad::submitAction, bytes) : kIOReturnNotReady;}

    IOWorkLoop *getWorkLoop() const override {return inputLoop;}
    OSString *newTransportString() const override {return OSString::withCString("I2C");}
    OSString *newProductString() const override {return OSString::withCString("Puck Trackpad");}
    OSNumber *newVendorIDNumber() const override {return OSNumber::withNumber(0x1209, 32);}    // pid.codes, as the USB gadget's
    OSNumber *newProductIDNumber() const override {return OSNumber::withNumber(0x9150, 32);}
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if (!out) return kIOReturnBadArgument;
        *out = IOBufferMemoryDescriptor::withBytes(kDescriptor, sizeof kDescriptor, kIODirectionNone);
        return *out ? kIOReturnSuccess : kIOReturnNoMemory;
    }
    bool start(IOService *provider) override {
        inputLoop = IOWorkLoop::workLoop();
        if (!inputLoop) return false;
        gate = IOCommandGate::commandGate(this);
        if (!gate || inputLoop->addEventSource(gate) != kIOReturnSuccess) return false;
        gateAdded = true;
        inputReport = IOBufferMemoryDescriptor::withCapacity(kReportBytes, kIODirectionNone);
        if (!inputReport) return false;
        // The generic HID event personality; 25 counts/mm = 635 per inch, 16.16 fixed point.
        if (!setProperty("HIDDefaultBehavior", true) || !setProperty("HIDPointerResolution", 635ull << 16, 32)) return false;
        return IOHIDDevice::start(provider);
    }
    void stop(IOService *provider) override {
        if (gateAdded) gate->runAction([](OSObject *owner, void *, void *, void *, void *) -> IOReturn {
            static_cast<AxrpuckTouchpad *>(owner)->stopping = true;
            return kIOReturnSuccess;
        });
        IOHIDDevice::stop(provider);
    }
    void free() override {
        if (gateAdded) inputLoop->removeEventSource(gate);
        OSSafeReleaseNULL(inputReport);
        OSSafeReleaseNULL(gate);
        OSSafeReleaseNULL(inputLoop);
        IOHIDDevice::free();
    }
};
OSDefineMetaClassAndStructors(AxrpuckTouchpad, IOHIDDevice)

extern "C" IOService *axrpuck_touchpad_allocate(void) {return new AxrpuckTouchpad;}
extern "C" int axrpuck_touchpad_submit(IOService *device, uint8_t *report) {
    AxrpuckTouchpad *touchpad = OSDynamicCast(AxrpuckTouchpad, device);
    return touchpad ? touchpad->submit(report) : kIOReturnBadArgument;
}
