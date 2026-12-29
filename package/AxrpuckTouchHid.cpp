// SPDX-License-Identifier: BSD-2-Clause-Patent
// The puck's HID devices for visionOS, one class with four descriptors (AxrpuckAdsp.h AXRPUCK_HID_*):
//   pointer  the trackpad (boot-arg touch=3): a relative pointer with two buttons, wheel and pan. visionOS has no service filter for
//            touchpad finger collections of unknown vendors, so AxrpuckTouchGesture.h turns the touches into pointer reports.
//   keys     home as consumer Menu, the volume pair, and the top button as consumer Power (AxrpuckButtons.cpp)
//   dial     the Digital Crown's turn: a wheel in a built-in device of usage page 0xff0b, usage 1, which SurfBoard matches
//   keyboard keys from the Mac, for tests (AxrpuckTouch.cpp); published with the first one and gone again ten seconds after the
//            last, for visionOS folds its own keyboard up while another is there
// Built by scripts/axrpuck_hid.py against the public IOHIDFamily headers and bound to the collection's own IOHIDDevice; the pattern is
// UniXNU-sheng's KeyboardCover.cpp.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCommandGate.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include "AxrpuckAdsp.h"
#include "AxrpuckTouchGesture.h"

// The system's driver on the trackpad (an IOHIDEventService) sends its wheel without a phase, so nothing that scrolls ever had a speed.
// dispatchScrollWheelEventWithFixed is the call that driver makes; its options carry a phase. The public sources lack a header of the
// real class, so this declares only that method, in the slot (212) where all 74 classes of the collection have it; the names give the
// call its pointer authentication. scripts/axrpuck_hid.py checks both in the compiled code. Never defined or created here.
#define PAD8(n) virtual void pad##n##0(); virtual void pad##n##1(); virtual void pad##n##2(); virtual void pad##n##3(); \
                virtual void pad##n##4(); virtual void pad##n##5(); virtual void pad##n##6(); virtual void pad##n##7();
class IOHIDEventService : public IOService {
public:
    PAD8(0) PAD8(1) PAD8(2) PAD8(3) PAD8(4) virtual void pad50(); virtual void pad51(); virtual void pad52(); virtual void pad53();   // 168 + 44
    virtual void dispatchScrollWheelEventWithFixed(AbsoluteTime, IOFixed vertical, IOFixed horizontal, IOFixed, IOOptionBits options);
};
constexpr IOOptionBits kNoAcceleration = 1;   // kHIDDispatchOptionScrollNoAcceleration; a phase is shifted by 4 (kHIDDispatchOptionPhase*)

namespace {
const uint8_t kPointer[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x01, 0x09, 0x01, 0xa1, 0x00,                          // mouse, report 1, pointer
    0x05, 0x09, 0x19, 0x01, 0x29, 0x02, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02,  // two buttons
    0x95, 0x06, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0x80, 0x26, 0xff, 0x7f, 0x75, 0x10, 0x95, 0x02, 0x81, 0x06,  // X, Y
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,                          // wheel
    0x05, 0x0c, 0x0a, 0x38, 0x02, 0x81, 0x06,                                                       // AC pan
    0xc0, 0xc0,
};
const uint8_t kKeys[] = {
    0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x01,                                                  // consumer control, report 1
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x04, 0x09, 0x40, 0x09, 0xe9, 0x09, 0xea, 0x09, 0x30, 0x81, 0x02,  // Menu, volume up, down, Power
    0x95, 0x04, 0x81, 0x03, 0xc0,
};
const uint8_t kDial[] = {
    0x06, 0x0b, 0xff, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x01,                                            // 0xff0b/1, report 1
    // No IOHIDEventDriver personality takes page 0xff0b. The usage pairs of a device also list its physical collections, and the
    // general personality takes any usage of page 0x10 (Unicode), which nothing in visionOS looks for: the wheel sits in one.
    0x05, 0x10, 0x09, 0x01, 0xa1, 0x00,
    0x05, 0x01, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06, 0xc0, 0xc0,  // wheel
};
const uint8_t kKeyboard[] = {
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x85, 0x01,                                                  // keyboard, report 1
    0x05, 0x07, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,  // the eight modifiers
    0x19, 0x00, 0x29, 0xdd, 0x15, 0x00, 0x26, 0xdd, 0x00, 0x75, 0x08, 0x95, 0x01, 0x81, 0x00, 0xc0,  // one key
};
struct Kind {const uint8_t *descriptor; uint32_t descriptorBytes, reportBytes; const char *transport, *product; uint32_t productId; bool builtIn;};
const Kind kKinds[] = {
    {kPointer, sizeof kPointer, 8, "I2C", "Puck Trackpad", 0x9150, false},
    {kKeys, sizeof kKeys, 2, "SPMI", "Puck Buttons", 0x9151, true},
    {kDial, sizeof kDial, 2, "SPMI", "Puck Dial", 0x9152, true},
    {kKeyboard, sizeof kKeyboard, 3, "USB", "Puck Keyboard", 0x9153, false},
};
IOHIDEventService *findEventService(IOService *from, unsigned depth) {   // retained
    IOHIDEventService *found = nullptr;
    OSIterator *clients = from->getClientIterator();
    while (OSObject *next = clients && !found ? clients->getNextObject() : nullptr) {
        IOService *client = OSDynamicCast(IOService, next);
        if (!client) continue;
        if (client->metaCast("IOHIDEventService")) {found = static_cast<IOHIDEventService *>(client); found->retain();}
        else if (depth) found = findEventService(client, depth - 1);
    }
    OSSafeReleaseNULL(clients);
    return found;
}
}  // namespace

class AxrpuckHidDevice : public IOHIDDevice {
    OSDeclareDefaultStructors(AxrpuckHidDevice)
    IOWorkLoop *inputLoop = nullptr;
    IOCommandGate *gate = nullptr;
    IOBufferMemoryDescriptor *inputReport = nullptr;
    IOHIDEventService *scroller = nullptr;   // the driver on this device, from the first phase of a scroll to the last
    bool gateAdded = false, stopping = false;
    const Kind *kind = kKinds;

    static IOReturn submitAction(OSObject *owner, void *bytes, void *, void *, void *) {
        AxrpuckHidDevice *self = OSDynamicCast(AxrpuckHidDevice, owner);
        if (!self || self->stopping || !self->inputReport) return kIOReturnNotReady;
        const uint32_t count = self->kind->reportBytes;
        self->inputReport->setLength(count);
        return self->inputReport->writeBytes(0, bytes, count) == count
            ? self->handleReport(self->inputReport, kIOHIDReportTypeInput, 0) : kIOReturnNoSpace;
    }

    static IOReturn scrollAction(OSObject *owner, void *vertical, void *horizontal, void *phase, void *) {
        AxrpuckHidDevice *self = OSDynamicCast(AxrpuckHidDevice, owner);
        if (!self || self->stopping) return kIOReturnNotReady;
        const uint32_t bits = uint32_t(uintptr_t(phase));
        if (!self->scroller) self->scroller = findEventService(self, 3);
        if (!self->scroller) return kIOReturnNoDevice;
        self->scroller->dispatchScrollWheelEventWithFixed(mach_absolute_time(), IOFixed(intptr_t(vertical)), IOFixed(intptr_t(horizontal)), 0,
                                                          kNoAcceleration | bits << 4);
        if (bits & (TOUCH_PHASE_ENDED | TOUCH_PHASE_CANCELLED)) OSSafeReleaseNULL(self->scroller);
        return kIOReturnSuccess;
    }

public:
    void setKind(int which) {kind = &kKinds[which];}   // before init
    IOReturn submit(uint8_t *bytes) {return gate ? gate->runAction(&AxrpuckHidDevice::submitAction, bytes) : kIOReturnNotReady;}
    IOReturn scroll(IOFixed vertical, IOFixed horizontal, uint32_t phase) {
        return gate ? gate->runAction(&AxrpuckHidDevice::scrollAction, reinterpret_cast<void *>(intptr_t(vertical)),
                                      reinterpret_cast<void *>(intptr_t(horizontal)), reinterpret_cast<void *>(uintptr_t(phase))) : kIOReturnNotReady;
    }

    IOWorkLoop *getWorkLoop() const override {return inputLoop;}
    OSString *newTransportString() const override {return OSString::withCString(kind->transport);}
    OSString *newProductString() const override {return OSString::withCString(kind->product);}
    OSNumber *newVendorIDNumber() const override {return OSNumber::withNumber(0x1209, 32);}    // pid.codes, as the USB gadget's
    OSNumber *newProductIDNumber() const override {return OSNumber::withNumber(kind->productId, 32);}
    IOReturn newReportDescriptor(IOMemoryDescriptor **out) const override {
        if (!out) return kIOReturnBadArgument;
        *out = IOBufferMemoryDescriptor::withBytes(kind->descriptor, kind->descriptorBytes, kIODirectionNone);
        return *out ? kIOReturnSuccess : kIOReturnNoMemory;
    }
    bool start(IOService *provider) override {
        inputLoop = IOWorkLoop::workLoop();
        if (!inputLoop) return false;
        gate = IOCommandGate::commandGate(this);
        if (!gate || inputLoop->addEventSource(gate) != kIOReturnSuccess) return false;
        gateAdded = true;
        inputReport = IOBufferMemoryDescriptor::withCapacity(kind->reportBytes, kIODirectionNone);
        if (!inputReport) return false;
        // The generic HID event personality; 25 counts/mm = 635 per inch, 16.16 fixed point.
        if (!setProperty("HIDDefaultBehavior", true)) return false;
        if (kind == kKinds && !setProperty("HIDPointerResolution", 635ull << 16, 32)) return false;
        if (kind->builtIn && !setProperty("Built-In", true)) return false;
        return IOHIDDevice::start(provider);
    }
    void stop(IOService *provider) override {
        if (gateAdded) gate->runAction([](OSObject *owner, void *, void *, void *, void *) -> IOReturn {
            static_cast<AxrpuckHidDevice *>(owner)->stopping = true;
            return kIOReturnSuccess;
        });
        IOHIDDevice::stop(provider);
    }
    void free() override {
        if (gateAdded) inputLoop->removeEventSource(gate);
        OSSafeReleaseNULL(scroller);
        OSSafeReleaseNULL(inputReport);
        OSSafeReleaseNULL(gate);
        OSSafeReleaseNULL(inputLoop);
        IOHIDDevice::free();
    }
};
OSDefineMetaClassAndStructors(AxrpuckHidDevice, IOHIDDevice)

extern "C" IOService *axrpuck_hid_allocate(int kind) {
    AxrpuckHidDevice *device = kind >= 0 && kind < int(sizeof kKinds / sizeof *kKinds) ? new AxrpuckHidDevice : nullptr;
    if (device) device->setKind(kind);
    return device;
}
extern "C" int axrpuck_hid_submit(IOService *service, uint8_t *report) {
    AxrpuckHidDevice *device = OSDynamicCast(AxrpuckHidDevice, service);
    axrpuck_dp_wake();
    return device ? device->submit(report) : kIOReturnBadArgument;
}
// Tells the system's driver on the pointer device the size of its touch surface in micrometers. backboardd copies it into every scroll event,
// and UIKit takes scrolls of a pointer without one for a wheel's: their speed is zero, so nothing glides and no page turns. False until
// that driver is there.
extern "C" bool axrpuck_hid_surface(IOService *service, uint32_t width, uint32_t height) {
    IOHIDEventService *driver = service ? findEventService(service, 3) : nullptr;
    if (!driver) return false;
    OSDictionary *size = OSDictionary::withCapacity(2);
    OSNumber *w = OSNumber::withNumber((uint64_t(width) << 16) / 1000, 32), *h = OSNumber::withNumber((uint64_t(height) << 16) / 1000, 32);
    const bool set = size && w && h && size->setObject("Width", w) && size->setObject("Height", h) && driver->setProperty("SurfaceDimensions", size);
    OSSafeReleaseNULL(h);
    OSSafeReleaseNULL(w);
    OSSafeReleaseNULL(size);
    driver->release();
    return set;
}
// A scroll of the pointer device in 16.16 points with its phase (AxrpuckTouchGesture.h).
extern "C" int axrpuck_hid_scroll(IOService *service, int32_t vertical, int32_t horizontal, uint32_t phase) {
    AxrpuckHidDevice *device = OSDynamicCast(AxrpuckHidDevice, service);
    axrpuck_dp_wake();
    return device ? device->scroll(vertical, horizontal, phase) : kIOReturnBadArgument;
}
