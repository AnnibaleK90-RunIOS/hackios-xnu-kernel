/*
 * Minimal AppleSPUHIDDevice provider for the virtual orientation service.
 *
 * The iOS userland IOHIDEventSystem creates virtual HID services, but those
 * services only have a HID event-system ID. CLSPUHIDDriverInterface resolves
 * that ID through IORegistryEntryIDMatching and then asks
 * IOCreatePlugInInterfaceForService for AppleSPULib. This provider supplies
 * that IOService and the user-client channel; it does not try to implement a
 * hardware SPU.
 */
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOPlatformExpert.h>
#include <sys/errno.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>

extern "C" uint64_t gAnnibaleSPUVirtualID;

uint64_t gAnnibaleSPUVirtualID;
static class AppleSPUHIDDevice *gAnnibaleSPU;
static IOService *gAnnibaleSPUProxies[16];
static IOService *gAnnibaleSPUProxyParents[16];
static uint32_t gAnnibaleSPUProxyCount;
static uint32_t gAnnibaleSPUOpenCount;
static const UInt32 kAnnibaleSPUFastPathType = 2;
static const UInt32 kAnnibaleSPUFastPathLegacyType = 'HIDF';

static inline bool
isFastPathClientType(UInt32 type)
{
	return type == kAnnibaleSPUFastPathType || type == kAnnibaleSPUFastPathLegacyType;
}

class AnnibaleSPUHIDNode;

static void
setNumberProperty(IOService *service, const char *key, uint64_t value)
{
	OSNumber *number = OSNumber::withNumber(value, 32);
	if (number != nullptr) {
		service->setProperty(key, number);
		number->release();
	}
}

class AppleSPUHIDDeviceUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleSPUHIDDeviceUserClient);

	IOBufferMemoryDescriptor *fQueue;
	UInt32 fClientType;

public:
	bool initWithTask(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties) APPLE_KEXT_OVERRIDE;
	void free(void) APPLE_KEXT_OVERRIDE;
	IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	IOService *getService(void) APPLE_KEXT_OVERRIDE;
	IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options,
	    IOMemoryDescriptor **memory) APPLE_KEXT_OVERRIDE;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
	    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
	IOReturn fastPathCall(uint32_t selector, IOExternalMethodArguments *arguments);
};

OSDefineMetaClassAndStructors(AppleSPUHIDDeviceUserClient, IOUserClient);

/* IOHIDFamily owns these classes on a stock kernel. Its device driver,
 * CoreMotion and the FastPath probe check the "IOHIDDevice" and
 * "IOHIDEventService" class identities before opening the plug-ins. */
class IOHIDEventService : public IOService
{
	OSDeclareDefaultStructors(IOHIDEventService);
};

OSDefineMetaClassAndStructors(IOHIDEventService, IOService);

class IOHIDDevice : public IOHIDEventService
{
	OSDeclareDefaultStructors(IOHIDDevice);
};

OSDefineMetaClassAndStructors(IOHIDDevice, IOHIDEventService);

bool
AppleSPUHIDDeviceUserClient::initWithTask(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties)
{
	if (type != 'ashd' && !isFastPathClientType(type)) {
		return false;
	}
	if (!IOUserClient::initWithTask(owningTask, securityID, type, properties)) {
		return false;
	}
	fClientType = type;
	if (isFastPathClientType(type)) {
		setNumberProperty(this, "UsagePercent", 100);
		setNumberProperty(this, "QueueSize", 0x4000);
	}
	fQueue = IOBufferMemoryDescriptor::withOptions(
	    kIOMemoryKernelUserShared | kIODirectionInOut, 0x4000);
	if (fQueue != nullptr) {
		memset(fQueue->getBytesNoCopy(), 0, 0x4000);
		if (type == 'ashd') {
			uint8_t *bytes = (uint8_t *)fQueue->getBytesNoCopy();
			/* SPUDataQueue header the AppleSPULib attach path expects. */
			*(uint32_t *)(bytes + 0x00) = 0x4000 - 0xC0;
			*(uint32_t *)(bytes + 0x04) = 0x00070006;
		}
	}
	return fQueue != nullptr;
}

void
AppleSPUHIDDeviceUserClient::free(void)
{
	if (fQueue != nullptr) {
		fQueue->release();
		fQueue = nullptr;
	}
	IOUserClient::free();
}

IOReturn
AppleSPUHIDDeviceUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

IOService *
AppleSPUHIDDeviceUserClient::getService(void)
{
	if (isFastPathClientType(fClientType)) {
		return this;
	}
	return IOUserClient::getService();
}

IOReturn
AppleSPUHIDDeviceUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options,
    IOMemoryDescriptor **memory)
{
	if (type != 0 || fQueue == nullptr || memory == nullptr) {
		return kIOReturnUnsupported;
	}
	fQueue->retain();
	*memory = fQueue;
	if (options != nullptr) {
		*options = 0;
	}
	return kIOReturnSuccess;
}

IOReturn
AppleSPUHIDDeviceUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
	(void)dispatch;
	(void)target;
	(void)reference;
	if (arguments == nullptr) {
		return kIOReturnUnsupported;
	}
	if (isFastPathClientType(fClientType)) {
		return fastPathCall(selector, arguments);
	}
	if (selector > 6) {
		return kIOReturnUnsupported;
	}
	arguments->scalarOutputCount = 0;
	if ((selector == 0 || selector == 6) && arguments->structureOutput != nullptr) {
		uint32_t output_size = arguments->structureOutputSize;
		memset(arguments->structureOutput, 0, output_size);
		arguments->structureOutputSize = output_size;
	} else {
		arguments->structureOutputSize = 0;
	}
	arguments->structureOutputDescriptorSize = 0;
	return kIOReturnSuccess;
}

class AnnibaleSPUHIDNode : public IOHIDDevice
{
	OSDeclareDefaultStructors(AnnibaleSPUHIDNode);

	IOLock *fEventLock;
	uint8_t fEvent[256];
	uint32_t fEventLength;

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	void free(void) APPLE_KEXT_OVERRIDE;
	IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
	    OSDictionary *properties, IOUserClient **handler) APPLE_KEXT_OVERRIDE;
	void storeEvent(const void *data, uint32_t length);
	uint32_t takeEvent(void *destination, uint32_t capacity);
};

OSDefineMetaClassAndStructors(AnnibaleSPUHIDNode, IOHIDDevice);

IOReturn
AppleSPUHIDDeviceUserClient::fastPathCall(uint32_t selector, IOExternalMethodArguments *arguments)
{
	uint32_t scalar_output_capacity = arguments->scalarOutputCount;
	IOByteCount structure_output_size = arguments->structureOutputSize;
	arguments->scalarOutputCount = 0;
	arguments->structureOutputSize = 0;
	switch (selector) {
	case 0: {
		/* Open: the FastPath class passes the map policy as an input struct. */
		if (arguments->structureOutput != nullptr) {
			memset(arguments->structureOutput, 0, structure_output_size);
			arguments->structureOutputSize = structure_output_size;
		}
		return kIOReturnSuccess;
	}
	case 1:
		/* Scalar request used by the FastPath client to report its state. */
		if (arguments->scalarOutput != nullptr && scalar_output_capacity > 0) {
			arguments->scalarOutput[0] = 0;
			arguments->scalarOutputCount = 1;
		}
		return kIOReturnSuccess;
	case 2: {
		/* CopyEvent: the event length and serialized IOHIDEvent go into the
		 * shared buffer the client mapped as memory type 0. */
		AnnibaleSPUHIDNode *node = (AnnibaleSPUHIDNode *)getProvider();
		uint8_t *bytes = fQueue != nullptr ? (uint8_t *)fQueue->getBytesNoCopy() : nullptr;
		if (node == nullptr || bytes == nullptr) {
			return kIOReturnNotReady;
		}
		uint32_t copied = node->takeEvent(bytes + 4, 0x4000 - 4);
		*(uint32_t *)bytes = copied;
		return kIOReturnSuccess;
	}
	default:
		return kIOReturnUnsupported;
	}
}

class AppleSPUHIDDevice : public AnnibaleSPUHIDNode
{
	OSDeclareDefaultStructors(AppleSPUHIDDevice);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSPUHIDDevice, AnnibaleSPUHIDNode);

class AppleSPUHIDDriver : public AnnibaleSPUHIDNode
{
	OSDeclareDefaultStructors(AppleSPUHIDDriver);
};

OSDefineMetaClassAndStructors(AppleSPUHIDDriver, AnnibaleSPUHIDNode);

class AppleSPUHIDService : public AnnibaleSPUHIDNode
{
	OSDeclareDefaultStructors(AppleSPUHIDService);
};

OSDefineMetaClassAndStructors(AppleSPUHIDService, AnnibaleSPUHIDNode);

class AppleSPUTimesync : public IOService
{
	OSDeclareDefaultStructors(AppleSPUTimesync);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSPUTimesync, IOService);

class AppleSPU : public IOService
{
	OSDeclareDefaultStructors(AppleSPU);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSPU, IOService);

bool
AppleSPUTimesync::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	OSDictionary *timesync = OSDictionary::withCapacity(4);
	OSNumber *spu = OSNumber::withNumber((uint64_t)0, 64);
	OSNumber *ap = OSNumber::withNumber((uint64_t)0, 64);
	OSNumber *ap_cont = OSNumber::withNumber((uint64_t)0, 64);
	OSNumber *calendar = OSNumber::withNumber((uint64_t)0, 64);
	if (timesync != nullptr) {
		if (spu != nullptr) {
			timesync->setObject("spu", spu);
		}
		if (ap != nullptr) {
			timesync->setObject("ap", ap);
		}
		if (ap_cont != nullptr) {
			timesync->setObject("ap-cont", ap_cont);
		}
		if (calendar != nullptr) {
			timesync->setObject("calendar", calendar);
		}
		setProperty("timesync", timesync);
		timesync->release();
	}
	if (spu != nullptr) spu->release();
	if (ap != nullptr) ap->release();
	if (ap_cont != nullptr) ap_cont->release();
	if (calendar != nullptr) calendar->release();
	registerService(kIOServiceSynchronous);
	return true;
}

bool
AppleSPU::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setNumberProperty(this, "slaveAlignment", 0x40);
	registerService(kIOServiceSynchronous);
	return true;
}

static void
setSPUProviderProperties(IOService *service)
{
	service->setProperty("Built-In", kOSBooleanTrue);
	service->setProperty("Transport", "SPU");
	service->setProperty("HIDServiceSupport", kOSBooleanTrue);
	setNumberProperty(service, "UsagePercent", 100);
	setNumberProperty(service, "QueueSize", 0x4000);
	setNumberProperty(service, "PrimaryUsagePage", 0x20);
	setNumberProperty(service, "PrimaryUsage", 0x8a);
	service->setProperty("IOUserClientClass", "AppleSPUHIDDeviceUserClient");

	OSDictionary *plugins = OSDictionary::withCapacity(3);
	/* The bundle executable is a small shim that loads the cache image. */
	OSString *path = OSString::withCString("/annibale/lib/AppleSPULib.plugin");
	OSString *hidpath = OSString::withCString(
	    "/System/Library/Extensions/IOHIDFamily.kext/PlugIns/IOHIDLib.plugin");
	if (plugins != nullptr && path != nullptr && hidpath != nullptr) {
		plugins->setObject("3BC5CC87-845E-48AB-A9C2-9436001BA68A", path);
		plugins->setObject("7ACF5332-1A35-4893-87CB-BA64E1887FAE", path);
		plugins->setObject("0B842ADD-C395-4352-95F6-6585EB515623", hidpath);
		service->setProperty("IOCFPlugInTypes", plugins);
	}
	if (path != nullptr) path->release();
	if (hidpath != nullptr) hidpath->release();
	if (plugins != nullptr) plugins->release();
}

bool
AnnibaleSPUHIDNode::start(IOService *provider)
{
	if (fEventLock == nullptr) {
		fEventLock = IOLockAlloc();
	}
	if (fEventLock == nullptr) {
		return false;
	}
	setSPUProviderProperties(this);
	return IOService::start(provider);
}

void
AnnibaleSPUHIDNode::free(void)
{
	if (fEventLock != nullptr) {
		IOLockFree(fEventLock);
		fEventLock = nullptr;
	}
	IOService::free();
}

void
AnnibaleSPUHIDNode::storeEvent(const void *data, uint32_t length)
{
	if (fEventLock == nullptr || data == nullptr || length == 0) {
		return;
	}
	if (length > sizeof(fEvent)) {
		length = sizeof(fEvent);
	}
	IOLockLock(fEventLock);
	memcpy(fEvent, data, length);
	fEventLength = length;
	IOLockUnlock(fEventLock);
}

uint32_t
AnnibaleSPUHIDNode::takeEvent(void *destination, uint32_t capacity)
{
	uint32_t length = 0;
	if (fEventLock == nullptr || destination == nullptr) {
		return 0;
	}
	IOLockLock(fEventLock);
	length = fEventLength;
	if (length > capacity) {
		length = capacity;
	}
	if (length > 0) {
		memcpy(destination, fEvent, length);
	}
	fEventLength = 0;
	IOLockUnlock(fEventLock);
	return length;
}

bool
AppleSPUHIDDevice::start(IOService *provider)
{
	setName("AppleSPUHIDDevice");
	if (!AnnibaleSPUHIDNode::start(provider)) {
		return false;
	}
	registerService(kIOServiceSynchronous);
	/* Publish the plugin table again after the registry name and ID are set:
	 * existing IOKit clients can populate their service cache before start(). */
	setSPUProviderProperties(this);
	return true;
}

IOReturn
AnnibaleSPUHIDNode::newUserClient(task_t owningTask, void *securityID, UInt32 type,
    OSDictionary *properties, IOUserClient **handler)
{
	if (handler == nullptr || (type != 'ashd' && !isFastPathClientType(type))) {
		return kIOReturnUnsupported;
	}
	gAnnibaleSPUOpenCount++;
	if (gAnnibaleSPU != nullptr) {
		setNumberProperty(gAnnibaleSPU, "AnnibaleOpenCount", gAnnibaleSPUOpenCount);
	}
	AppleSPUHIDDeviceUserClient *client = OSTypeAlloc(AppleSPUHIDDeviceUserClient);
	if (client == nullptr || !client->initWithTask(owningTask, securityID, type, properties) ||
	    !client->attach(this) || !client->start(this)) {
		OSSafeReleaseNULL(client);
		return kIOReturnError;
	}
	*handler = client;
	return kIOReturnSuccess;
}

static bool
createVirtualServiceChain(uint64_t value)
{
	if (value == 0 || gAnnibaleSPU == nullptr) {
		return false;
	}
	for (uint32_t i = 0; i < gAnnibaleSPUProxyCount; i++) {
		if (gAnnibaleSPUProxies[i] != nullptr &&
		    gAnnibaleSPUProxies[i]->getRegistryEntryID() == value) {
			return true;
		}
	}
	if (gAnnibaleSPUProxyCount >= sizeof(gAnnibaleSPUProxies) / sizeof(gAnnibaleSPUProxies[0])) {
		return false;
	}

	AppleSPUHIDService *service = OSTypeAlloc(AppleSPUHIDService);
	AppleSPUHIDDriver *driver = OSTypeAlloc(AppleSPUHIDDriver);
	if (driver == nullptr || service == nullptr) {
		OSSafeReleaseNULL(driver);
		OSSafeReleaseNULL(service);
		return false;
	}
	if (!driver->init() || !service->init()) {
		OSSafeReleaseNULL(service);
		OSSafeReleaseNULL(driver);
		return false;
	}
	service->setName("AppleSPUHIDService");
	service->setProperty("Built-In", kOSBooleanTrue);
	service->setProperty("Transport", "SPU");
	driver->setName("AppleSPUHIDDriver");
	driver->setProperty("Built-In", kOSBooleanTrue);
	driver->setProperty("Transport", "SPU");
	setNumberProperty(driver, "PrimaryUsagePage", 0x20);
	setNumberProperty(driver, "PrimaryUsage", 0x8a);
	bool attached = service->attach(gAnnibaleSPU) &&
	    service->start(gAnnibaleSPU) &&
	    driver->attach(service) && driver->start(service);
	if (!attached) {
		if (driver->getProvider() != nullptr) {
			driver->detach(service);
		}
		if (service->getProvider() != nullptr) {
			service->detach(gAnnibaleSPU);
		}
		OSSafeReleaseNULL(service);
		OSSafeReleaseNULL(driver);
		return false;
	}
	driver->setRegistryEntryID(value);
	driver->registerService(kIOServiceAsynchronous);
	gAnnibaleSPUProxies[gAnnibaleSPUProxyCount] = driver;
	gAnnibaleSPUProxyParents[gAnnibaleSPUProxyCount] = service;
	gAnnibaleSPUProxyCount++;
	return true;
}

extern "C" bool
AnnibaleSPUStart(void)
{
	if (gAnnibaleSPU != nullptr) {
		return true;
	}
	IOPlatformExpert *platform = IOService::getPlatform();
	if (platform == nullptr) {
		return false;
	}
	AppleSPUHIDDevice *service = OSTypeAlloc(AppleSPUHIDDevice);
	if (service == nullptr || !service->init() || !service->attach(platform) ||
	    !service->start(platform)) {
		OSSafeReleaseNULL(service);
		return false;
	}
	gAnnibaleSPU = service;
	AppleSPUTimesync *timesync = OSTypeAlloc(AppleSPUTimesync);
	if (timesync != nullptr && (!timesync->init() || !timesync->attach(platform) ||
	    !timesync->start(platform))) {
		OSSafeReleaseNULL(timesync);
	} else if (timesync != nullptr) {
		timesync->release();
	}
	AppleSPU *spu = OSTypeAlloc(AppleSPU);
	if (spu != nullptr && (!spu->init() || !spu->attach(platform) || !spu->start(platform))) {
		OSSafeReleaseNULL(spu);
	} else if (spu != nullptr) {
		spu->release();
	}
	return true;
}

extern "C" int
annibale_spu_set_virtual_id(uint64_t value)
{
	gAnnibaleSPUVirtualID = value;
	if (gAnnibaleSPU == nullptr) {
		return ENXIO;
	}
	return createVirtualServiceChain(value) ? 0 : ENOMEM;
}

extern "C" int
annibale_spu_post_event(uint64_t registry_id, const void *data, uint32_t length)
{
	if (registry_id == 0 || data == nullptr || length == 0) {
		return EINVAL;
	}
	for (uint32_t i = 0; i < gAnnibaleSPUProxyCount; i++) {
		IOService *node = gAnnibaleSPUProxies[i];
		if (node != nullptr && node->getRegistryEntryID() == registry_id) {
			((AnnibaleSPUHIDNode *)node)->storeEvent(data, length);
			return 0;
		}
	}
	return ENOENT;
}
