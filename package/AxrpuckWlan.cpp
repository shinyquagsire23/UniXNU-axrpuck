// SPDX-License-Identifier: BSD-2-Clause-Patent
// The puck's Wi-Fi interface (boot argument wifi=6): an IOEthernetController and an IOEthernetInterface below it, of the collection's own
// IONetworkingFamily, which also carries the USB Ethernet adapter. configd names both kinds the same way, so Wi-Fi takes the next free en<n>
// (en1 beside an adapter that holds en0). visionOS finds it without its name: wifid takes every interface in the dynamic store whose IOKit
// service has IO80211InterfaceRole = Infrastructure, and IO80211.framework every one whose SIOCGIFMEDIA answer is an IEEE 802.11 medium.
//
// After UniXNU-sheng's package/ShengEthernet.cpp (the UniXNU contributors), without AWDL and its user client: visionOS 27.2.1's framework
// falls back to ioctls on the interface when IOServiceOpen fails (Apple80211BindToInterfaceWithService).
//
// Built by scripts/axrpuck_net.py against Apple's published IONetworkingFamily-188 headers; every vtable entry is checked against the
// collection's class (net-ether-24A446.json). What the family does not export as a virtual method is not called.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/network/IOEthernetController.h>
#include <IOKit/network/IOEthernetInterface.h>
#include <IOKit/network/IONetworkMedium.h>
#include <libkern/c++/OSMetaClass.h>
#include <sys/errno.h>
#include "AxrpuckWlan.h"

#define SIOCSA80211 0x802869c8UL   // _IOW('i', 200, struct apple80211req)
#define SIOCGA80211 0xc02869c9UL   // _IOWR('i', 201, struct apple80211req)

static_assert(sizeof(IOEthernetController) == AXRPUCK_ETHERNET_CONTROLLER_SIZE, "IOEthernetController as the collection has it");
static_assert(sizeof(IOEthernetInterface) == AXRPUCK_ETHERNET_INTERFACE_SIZE, "IOEthernetInterface as the collection has it");

extern kmod_info_t g_kernel_kmod_info;
extern "C" kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern "C" void axrpuck_wlan_static_init(void) __asm__("__GLOBAL__sub_I_AxrpuckWlan.cpp");

static AxrpuckWlanHandlers gHandlers;
static volatile bool gLinkUp;

// The collection has this method, but as an unnamed function: this is the published source's, and scripts/axrpuck_net.py checks that the
// field lies where the collection's attachToDataLinkLayer reads it.
bool IONetworkInterface::setInterfaceSubType(uint32_t subType) {
    if (_backingIfnet) return false;
    _reserved->subType = subType;
    return true;
}

class AxrpuckWlanInterface : public IOEthernetInterface {
    OSDeclareDefaultStructors(AxrpuckWlanInterface)
public:
    SInt32 performCommand(IONetworkController *controller, unsigned long cmd, void *arg0, void *arg1) override {
        if (cmd != SIOCSA80211 && cmd != SIOCGA80211) return IOEthernetInterface::performCommand(controller, cmd, arg0, arg1);
        return gHandlers.request && arg1 ? gHandlers.request(cmd, arg1) : ENXIO;
    }
    // Type 0 is the wireless framework's connection: none, so it uses ioctls.
    IOReturn newUserClient(task_t owner, void *security, UInt32 type, IOUserClient **handler) override {
        if (type) return IOEthernetInterface::newUserClient(owner, security, type, handler);
        return kIOReturnUnsupported;
    }
    IOReturn attachToDataLinkLayer(IOOptionBits options, void *parameter) override {
        if (!setInterfaceSubType(IFNET_SUBFAMILY_WIFI)) printf("axrpuck wlan: the interface type was not set\n");
        const IOReturn result = IOEthernetInterface::attachToDataLinkLayer(options, parameter);
        if (result == kIOReturnSuccess) {
            char name[16];
            snprintf(name, sizeof name, "%s%u", getNamePrefix(), getUnitNumber());
            setProperty("IOInterfaceName", name);   // the framework looks the service up by this property
            printf("axrpuck wlan: configd named the interface %s\n", name);
        }
        return result;
    }
};
OSDefineMetaClassAndStructors(AxrpuckWlanInterface, IOEthernetInterface)

class AxrpuckWlanController : public IOEthernetController {
    OSDeclareDefaultStructors(AxrpuckWlanController)
    IONetworkInterface *interface = nullptr;
    IONetworkMedium *medium = nullptr;
    uint64_t speed = 1000ull * 1000 * 1000;
    bool enabled = false;
public:
    uint8_t address[6] = {};
    // The family's start would wait for IOBSD otherwise.
    UInt32 getFeatures() const override {return kIONetworkFeatureNoBSDWait;}
    IONetworkInterface *createInterface() override {
        AxrpuckWlanInterface *made = OSTypeAlloc(AxrpuckWlanInterface);
        if (made && !made->init(this)) OSSafeReleaseNULL(made);
        return made;
    }
    IOReturn getHardwareAddress(IOEthernetAddress *out) override {
        if (!out) return kIOReturnBadArgument;
        memcpy(out->bytes, address, sizeof address);
        return kIOReturnSuccess;
    }
    IOReturn enable(IONetworkInterface *) override {enabled = true; link(); return kIOReturnSuccess;}
    IOReturn disable(IONetworkInterface *) override {
        enabled = false;
        setLinkStatus(kIONetworkLinkValid, nullptr);
        return kIOReturnSuccess;
    }
    // Without an output queue the interface hands this value to the stack as an errno.
    UInt32 outputPacket(mbuf_t packet, void *) override {
        if (gHandlers.output) return static_cast<UInt32>(gHandlers.output(packet));
        freePacket(packet);
        return ENOBUFS;
    }
    IOReturn setPromiscuousMode(bool) override {return kIOReturnSuccess;}
    IOReturn setMulticastMode(bool) override {return kIOReturnSuccess;}
    IOReturn setMulticastList(IOEthernetAddress *, UInt32) override {return kIOReturnSuccess;}
    void link() {
        if (!enabled) return;
        if (gLinkUp) setLinkStatus(kIONetworkLinkValid | kIONetworkLinkActive, medium, speed);
        else setLinkStatus(kIONetworkLinkValid, nullptr);
    }
    void setSpeed(uint64_t bps) {
        const uint64_t next = bps > 1000ull * 1000 * 1000 ? bps : 1000ull * 1000 * 1000;
        if (next == speed) return;
        speed = next;
        if (gLinkUp) link();
    }
    ifnet_t ifnet() const {return interface ? interface->getIfnet() : nullptr;}
    bool start(IOService *provider) override {
        if (!IOEthernetController::start(provider)) return false;
        // IONetworkMedium::medium and addMedium, which are not exported, by the object's own methods.
        OSObject *object = OSMetaClass::allocClassWithName("IONetworkMedium");
        medium = static_cast<IONetworkMedium *>(object);
        OSDictionary *media = OSDictionary::withCapacity(1);
        // An IEEE 802.11 medium, selected even without a link: it is how the framework tells the interface.
        const bool ok = medium && media && medium->init(IOMediumType(kIOMediumIEEE80211Auto), speed, 0, 0, nullptr) &&
            media->setObject(medium->getName(), medium) && publishMediumDictionary(media) && setSelectedMedium(medium);
        OSSafeReleaseNULL(media);
        if (!ok) return false;
        setProperty("built-in", true);
        setProperty("IOBuiltin", true);
        setProperty("IOClassNameOverride", "IO80211Controller");
        if (!attachInterface(&interface, false)) return false;
        interface->setProperty("IOBuiltin", true);
        interface->setProperty("IO80211InterfaceRole", "Infrastructure");
        interface->registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(AxrpuckWlanController, IOEthernetController)

static AxrpuckWlanController *gController;

static const char *startController(const uint8_t mac[6]) {
    // The family has no personality here; loading it registers the parent classes first.
    const kern_return_t loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IONetworkingFamily");
    if (loaded != kOSReturnSuccess && loaded != kOSKextReturnStartStopError) return "family not loaded";
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return "preModLoad";
    axrpuck_wlan_static_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) return "postModLoad";
    AxrpuckWlanController *controller = OSTypeAlloc(AxrpuckWlanController);
    IOService *parent = IOService::getResourceService();
    if (!controller || !controller->init(nullptr)) return "no controller";
    memcpy(controller->address, mac, sizeof controller->address);
    if (!controller->attach(parent)) return "attach";
    if (!controller->start(parent)) {controller->detach(parent); return "start";}
    gController = controller;   // kept
    controller->registerService();
    return nullptr;
}

extern "C" bool axrpuck_wlan_start(const uint8_t mac[6], const AxrpuckWlanHandlers *handlers) {
    if (gController) return false;
    gHandlers = *handlers;
    const char *problem = startController(mac);
    printf("axrpuck wlan: %s%s\n", problem ? "not started: " : "controller and interface registered", problem ? problem : "");
    return !problem;
}
extern "C" ifnet_t axrpuck_wlan_ifnet(void) {return gController ? gController->ifnet() : nullptr;}
extern "C" void axrpuck_wlan_link(bool up) {
    gLinkUp = up;
    if (gController) gController->link();
}
extern "C" void axrpuck_wlan_speed(uint64_t bps) {if (gController) gController->setSpeed(bps);}

// launchd's job com.apple.wifiFirmwareLoader starts when a service of this name appears: Apple's Wi-Fi chip driver publishes it. That chip
// is not here, and the add-on's tools directory puts the supplicant in the job's place (tools/wifi-supplicant).
extern "C" bool axrpuck_wlan_want_supplicant(void) {
    IOService *service = OSTypeAlloc(IOService);
    if (!service || !service->init() || !service->attach(IOService::getResourceService())) {OSSafeReleaseNULL(service); return false;}
    service->setName("AppleBCMWLANCoreFirmwareLoader");
    service->registerService();
    return true;   // kept
}
