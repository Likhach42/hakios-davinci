/*
 * DarwinWLAN: the registry entries by which Darwin finds the Wi-Fi interface.
 *
 * en0 is made with the BSD interface KPI (bsd/dev/board/net/net.c) and has no IOKit object behind
 * it of its own; Darwin looks for two, as IO80211Family would have made them:
 *
 *   - wifid's device is whatever service has the property IO80211InterfaceRole =
 *     "Infrastructure", and IO80211.framework binds to an interface through a service whose
 *     IOInterfaceName is the interface's name. The service has no user client, on purpose:
 *     the framework's attempt to open one fails, it says "Falling back to IOCTL path", and
 *     from then on every request is an ioctl on a socket, which bsd/dev/board/net/apple80211.c
 *     answers.
 *   - SystemConfiguration (SCNetworkInterfaceCopyAll) lists the network interfaces it finds as
 *     objects of the class IONetworkInterface, and calls one a Wi-Fi interface when its parent
 *     is of the class IO80211Controller; type, unit, name and built-in-ness are properties of
 *     the interface, the hardware address one of the controller. configd makes a network
 *     service (DHCP and the rest) for an interface it has listed, and only an interface with a
 *     service can be the one the system routes through -- which wifid waits for after a join
 *     ("failed to become routable interface") before Settings ticks the network.
 *
 *   - MobileGestalt, which lsd asks for the Wi-Fi address of every bundle it registers, looks the
 *     address up as the property local-mac-address of the device tree's "wlan" node, as a phone
 *     has it; without that it waits, up to 5 s every time, for a service of the class
 *     IONetworkController under that node. With neither, each such question cost 5 s, and a
 *     LaunchServices database rebuilt in full (a first boot on an empty data volume) takes hours,
 *     SpringBoard waiting. (Found by the ios-sapphire port, patches 0157 and 0158, which carries
 *     this file on: github.com/Angelpro09xd/ios-sapphire, APSL 2.0.)
 *
 * So: a controller of the class IO80211Controller -- an IOEthernetController and so an
 * IONetworkController, as in IO80211Family -- under the "wlan" node (the platform when there is
 * none), the radio's address on that node as local-mac-address, and below the controller one
 * object that is both, an IONetworkInterface with wifid's properties. The classes are ours, named
 * as IO80211Family and IONetworkingFamily name theirs; none has anything but properties.
 */

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/libkern.h>
#include <kern/clock.h>
#include <sys/board/services.h>

extern "C" void DarwinWLANStart(const char * interface, const uint8_t * address);
extern "C" void DarwinWLANAwdlStart(const char * interface, const uint8_t * address);
class IO80211Controller;
static IO80211Controller *gDarwinController;
static uint8_t gDarwinAwdlMAC[6];
static bool gDarwinAwdlPending;
static bool gDarwinAwdlPublished;

class IONetworkController : public IOService
{
	OSDeclareDefaultStructors(IONetworkController);
};

OSDefineMetaClassAndStructors(IONetworkController, IOService);

class IOEthernetController : public IONetworkController
{
	OSDeclareDefaultStructors(IOEthernetController);
};

OSDefineMetaClassAndStructors(IOEthernetController, IONetworkController);

class IO80211Controller : public IOEthernetController
{
	OSDeclareDefaultStructors(IO80211Controller);
};

OSDefineMetaClassAndStructors(IO80211Controller, IOEthernetController);

class IONetworkInterface : public IOService
{
	OSDeclareDefaultStructors(IONetworkInterface);
};

OSDefineMetaClassAndStructors(IONetworkInterface, IOService);

class DarwinWLAN : public IONetworkInterface
{
	OSDeclareDefaultStructors(DarwinWLAN);

public:
	virtual IOReturn newUserClient(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties,
	    IOUserClient ** handler) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(DarwinWLAN, IONetworkInterface);

class IO80211P2PInterface : public IONetworkInterface
{
	OSDeclareDefaultStructors(IO80211P2PInterface);
};

OSDefineMetaClassAndStructors(IO80211P2PInterface, IONetworkInterface);

struct DarwinAwdlEvent {
	uint32_t marker;
	uint16_t flags, sequence;
	uint64_t seconds, microseconds;
	uint16_t length, padding;
	uint32_t code;
	char name[16];
};

struct DarwinAwdlAction {
	uint8_t source[6], bssid[6];
	uint32_t version, channel, channelFlags;
	uint32_t flags, dwell, lifetime, token, rate;
	int32_t rssi;
	uint32_t macTime, reserved;
	uint64_t tsf;
	int32_t hasChain, chain;
};

class DarwinAwdlClient : public IOUserClient
{
	OSDeclareDefaultStructors(DarwinAwdlClient);
	enum { capacity = 65536 };
	IOBufferMemoryDescriptor *ring;
	IOBufferMemoryDescriptor *state;
	OSAsyncReference64 notify;
	uint32_t writeOffset;
	uint16_t sequence;
	bool listening;
	DarwinAwdlClient *next;
	void halt();
	IOReturn initialize();
public:
	virtual bool initWithTask(task_t, void *, UInt32, OSDictionary *) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t, IOExternalMethodArguments *, IOExternalMethodDispatch *,
	    OSObject *, void *) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientMemoryForType(UInt32, IOOptionBits *, IOMemoryDescriptor **) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose() APPLE_KEXT_OVERRIDE;
	virtual void free() APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(DarwinAwdlClient, IOUserClient);
static IOLock *gDarwinAwdlEventLock;
static DarwinAwdlClient *gDarwinAwdlListeners;

bool
DarwinAwdlClient::initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties)
{
	if (type || !IOUserClient::initWithTask(task, security, type, properties)) {
		return false;
	}
	return setProperty(kIOUserClientEntitlementsKey, "com.apple.wifi_awdl.event_monitor") &&
	       setProperty(kIOUserClientDefaultLockingSetPropertiesKey, true) &&
	       setProperty(kIOUserClientDefaultLockingKey, true) &&
	       setProperty(kIOUserClientDefaultLockingSingleThreadExternalMethodKey, true);
}

IOReturn
DarwinAwdlClient::initialize()
{
	const IOOptionBits options = (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryKernelUserShared;

	if (listening) {
		return kIOReturnBusy;
	}
	if (ring == NULL) {
		ring = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, options, capacity, page_size);
	}
	if (state == NULL) {
		state = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, options, page_size, page_size);
	}
	if (ring == NULL || state == NULL) {
		return kIOReturnNoMemory;
	}
	bzero(ring->getBytesNoCopy(), capacity);
	bzero(state->getBytesNoCopy(), page_size);
	writeOffset = sequence = 0;
	return kIOReturnSuccess;
}

void
DarwinAwdlClient::halt()
{
	if (gDarwinAwdlEventLock == NULL) {
		return;
	}
	IOLockLock(gDarwinAwdlEventLock);
	if (listening) {
		DarwinAwdlClient **p = &gDarwinAwdlListeners;
		while (*p != NULL && *p != this) {
			p = &(*p)->next;
		}
		if (*p == this) {
			*p = next;
		}
		listening = false;
		next = NULL;
		releaseAsyncReference64(notify);
		bzero(notify, sizeof(notify));
	}
	IOLockUnlock(gDarwinAwdlEventLock);
}

IOReturn
DarwinAwdlClient::clientClose()
{
	halt();
	terminate();
	return kIOReturnSuccess;
}

void
DarwinAwdlClient::free()
{
	halt();
	OSSafeReleaseNULL(state);
	OSSafeReleaseNULL(ring);
	IOUserClient::free();
}

IOReturn
DarwinAwdlClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory)
{
	if (ring == NULL || state == NULL || (type != 1 && type != 2)) {
		return kIOReturnBadArgument;
	}
	*options = type == 1 ? kIOMapReadOnly : 0;
	*memory = type == 1 ? ring : state;
	(*memory)->retain();
	return kIOReturnSuccess;
}

IOReturn
DarwinAwdlClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
    OSObject *, void *)
{
	switch (selector) {
	case 0: {
		uint32_t command = 0, request = 0;
		IOMemoryDescriptor *input = args->structureInputDescriptor;
		if (input == NULL || input->getLength() != 0x3c30 || input->prepare() != kIOReturnSuccess) {
			return kIOReturnBadArgument;
		}
		bool read = input->readBytes(0, &command, 4) == 4 && input->readBytes(0x3c18, &request, 4) == 4;
		input->complete();
		if (!read || command != 0xc02869c9 || request != 43) {
			return kIOReturnUnsupported;
		}
		static const char version[] = "hakios: ath10k for the WCN3998";
		if (args->structureOutput == NULL || args->structureOutputSize < sizeof(version)) {
			return kIOReturnNoSpace;
		}
		memcpy(args->structureOutput, version, sizeof(version));
		args->structureOutputSize = sizeof(version);
		return kIOReturnSuccess;
	}
	case 1:
	case 5:
	case 7:
		if (args->structureOutput == NULL || args->structureOutputSize == 0) {
			return kIOReturnBadArgument;
		}
		*(uint8_t *)args->structureOutput = selector == 5;
		args->structureOutputSize = 1;
		return kIOReturnSuccess;
	case 2:
		if (state == NULL || ring == NULL || args->asyncWakePort == MACH_PORT_NULL || args->asyncReference == NULL ||
		    args->asyncReferenceCount < 3 || args->asyncReferenceCount > kOSAsyncRef64Count) {
			return kIOReturnBadArgument;
		}
		halt();
		IOLockLock(gDarwinAwdlEventLock);
		memcpy(notify, args->asyncReference, args->asyncReferenceCount * sizeof(notify[0]));
		next = gDarwinAwdlListeners;
		gDarwinAwdlListeners = this;
		listening = true;
		IOLockUnlock(gDarwinAwdlEventLock);
		IOLog("DarwinWLAN: awdl0 event listener registered\n");
		return kIOReturnSuccess;
	case 3:
		return initialize();
	case 4:
		halt();
		return kIOReturnSuccess;
	default:
		return kIOReturnUnsupported;
	}
}


/* There is none (see the top); that somebody asked shows that the service was found. */
IOReturn
DarwinWLAN::newUserClient(task_t owningTask, void * securityID, UInt32 type, OSDictionary * properties, IOUserClient ** handler)
{
	static unsigned said;

	if (said++ < 8) {
		IOLog("DarwinWLAN: a user client of type %u is asked for: there is none\n", (unsigned) type);
	}
	return kIOReturnUnsupported;
}

/* attach, start, register: the service, or NULL */
static IOService *
publish(IOService * service, IOService * provider, const char * name)
{
	if (service == NULL || !service->attach(provider)) {
		OSSafeReleaseNULL(service);
		return NULL;
	}
	service->setName(name);
	if (!service->start(provider)) {
		service->detach(provider);
		service->release();
		return NULL;
	}
	service->registerService();
	return service;
}

/* Once, when the interface of a radio exists. */
void
DarwinWLANStart(const char * interface, const uint8_t * address)
{
	static bool started;

	/*
	 * (net.c calls this for every wireless link it attaches: a second -- a re-attach -- made a second controller under the
	 * same "wlan" node, both interfaces marked primary. The first one stands for the radio.)
	 */
	if (OSCompareAndSwap8(0, 1, (volatile UInt8 *) &started) == false) {
		IOLog("DarwinWLAN: %s: the radio's services are there already\n", interface);
		return;
	}
	IOService * platform = IOService::getPlatform();
	OSDictionary * match = IOService::nameMatching("wlan");
	IOService * node = match != NULL ? IOService::copyMatchingService(match) : NULL;   /* the device tree's */
	IO80211Controller * controller = OSTypeAlloc(IO80211Controller);
	DarwinWLAN * wlan = OSTypeAlloc(DarwinWLAN);
	OSData * mac;
	OSNumber * number;
	unsigned long long unit = 0;

	if (platform == NULL || controller == NULL || wlan == NULL || !controller->init() || !wlan->init()) {
		OSSafeReleaseNULL(controller);
		OSSafeReleaseNULL(wlan);
		OSSafeReleaseNULL(node);
		OSSafeReleaseNULL(match);
		IOLog("DarwinWLAN: cannot create the services\n");
		started = 0;                    /* (nothing made: the next attach tries again) */
		return;
	}
	if ((mac = OSData::withBytes(address, 6)) != NULL) {
		controller->setProperty("IOMACAddress", mac);
		if (node != NULL) {
			node->setProperty("local-mac-address", mac);     /* where MobileGestalt reads it first */
		}
		mac->release();
	}
	controller->setProperty("IOBuiltin", true);
	OSSafeReleaseNULL(match);
	controller = (IO80211Controller *) publish(controller, node != NULL ? node : platform, "DarwinWLANController");
	gDarwinController = controller;
	controller->retain();
	OSSafeReleaseNULL(node);
	if (controller == NULL) {
		wlan->release();
		IOLog("DarwinWLAN: the controller did not start\n");
		started = 0;                    /* (no controller under the node: the next attach tries again) */
		return;
	}

	wlan->setProperty("IOInterfaceName", interface);
	wlan->setProperty("BSD Name", interface);
	wlan->setProperty("IOInterfaceNamePrefix", "en");
	if ((number = OSNumber::withNumber(6ULL, 32)) != NULL) {        /* IFT_ETHER */
		wlan->setProperty("IOInterfaceType", number);
		number->release();
	}
	/* (the whole number after "en": en10's unit is 10, not 1) */
	for (const char * digit = interface + 2; *digit >= '0' && *digit <= '9'; digit++) {
		unit = unit * 10 + (unsigned long long) (*digit - '0');
	}
	if ((number = OSNumber::withNumber(unit, 32)) != NULL) {
		wlan->setProperty("IOInterfaceUnit", number);
		number->release();
	}
	wlan->setProperty("IOBuiltin", true);
	wlan->setProperty("IOPrimaryInterface", true);
	wlan->setProperty("IO80211InterfaceRole", "Infrastructure");
	if (publish(wlan, controller, "DarwinWLAN") == NULL) {
		IOLog("DarwinWLAN: the service did not start\n");
	} else {
		wlan->release();
	}
	controller->release();
	if (gDarwinAwdlPending) {
		gDarwinAwdlPending = false;
		DarwinWLANAwdlStart("awdl0", gDarwinAwdlMAC);
	}
}
/* Publish awdl0 as an AirLink virtual interface under the same IO80211Controller. */
extern "C" void
DarwinWLANAwdlStart(const char * interface, const uint8_t * address)
{
	IO80211P2PInterface *peer;
	OSData * mac;

	if (interface == NULL || address == NULL || strcmp(interface, "awdl0") != 0) {
		return;
	}
	if (gDarwinController == NULL) {
		memcpy(gDarwinAwdlMAC, address, 6);
		gDarwinAwdlPending = true;
		return;
	}
	if (gDarwinAwdlPublished) {
		return;
	}
	if (gDarwinAwdlEventLock == NULL) {
		gDarwinAwdlEventLock = IOLockAlloc();
	}
	peer = OSTypeAlloc(IO80211P2PInterface);
	if (peer == NULL || !peer->init()) {
		OSSafeReleaseNULL(peer);
		return;
	}
	peer->setProperty("IOInterfaceName", interface);
	peer->setProperty("BSD Name", interface);
	peer->setProperty("IOInterfaceNamePrefix", "awdl");
	peer->setProperty("IOInterfaceUnit", 0ULL, 32);
	peer->setProperty("IOInterfaceType", 6ULL, 32);
	peer->setProperty("IOBuiltin", true);
	peer->setProperty("IO80211VirtualInterfaceRole", "AirLink");
	peer->setProperty("IOUserClientClass", "DarwinAwdlClient");
	if ((mac = OSData::withBytes(address, 6)) != NULL) {
		peer->setProperty("IOMACAddress", mac);
		mac->release();
	}
	if (publish(peer, gDarwinController, "DarwinAWDL") != NULL) {
		gDarwinAwdlPublished = true;
	}
	peer->release();
}
