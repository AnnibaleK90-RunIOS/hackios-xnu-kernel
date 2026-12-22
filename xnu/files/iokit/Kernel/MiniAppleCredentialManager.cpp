/*
 * MiniAppleCredentialManager: IOKit AppleCredentialManager service and
 * user client implementing ACMLib's selector-0 'DRCS' v2 serialized command
 * channel for LocalAuthenticationCore and coreauthd.
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <sys/systm.h>
#include <sys/proc.h>

#include "MiniDrivers.h"
#include "MiniAppleCredentialManagerCore.h"

extern "C" void read_random(void * buffer, unsigned int numBytes);

#define kACMMaxWireBytes 16384u

static IOLock *        gACMLock;
static MiniACMState *  gACMState;
static uint64_t        gACMUnknownLogged[4];

static bool
acmHasPasscode(void * ctx __unused)
{
	return MiniAppleKeyStoreHasPasscode();
}

static bool
acmVerifyPasscode(void * ctx __unused, const uint8_t * secret, size_t len)
{
	return MiniAppleKeyStoreVerifyPasscode(secret, len);
}

static void
acmFillRandom(void * ctx __unused, uint8_t * buf, size_t len)
{
	read_random(buf, (unsigned int)len);
}

static void
acmLogUnknown(void * ctx __unused, uint8_t cmd_id, uint32_t sub_code, size_t in_len)
{
	if (!(gACMUnknownLogged[cmd_id / 64] & (1ULL << (cmd_id % 64)))) {
		char procname[32] = "?";

		gACMUnknownLogged[cmd_id / 64] |= 1ULL << (cmd_id % 64);
		proc_selfname(procname, sizeof(procname));
		IOLog("MiniAppleCredentialManager: %s[%d] unhandled cmd=%u sub=0x%x in_len=%zu\n",
		    procname, proc_selfpid(), cmd_id, sub_code, in_len);
	}
}

static const MiniACMCallbacks gACMCallbacks = {
	.has_passcode = acmHasPasscode,
	.verify_passcode = acmVerifyPasscode,
	.fill_random = acmFillRandom,
	.log_unknown = acmLogUnknown,
};

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

class AppleCredentialManager : public IOService
{
	OSDeclareDefaultStructors(AppleCredentialManager);

public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleCredentialManager, IOService);

bool
AppleCredentialManager::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setProperty(kIOUserClientClassKey, "AppleCredentialManagerUserClient");
	setName("AppleCredentialManager");
	registerService();
	return true;
}

class AppleCredentialManagerUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleCredentialManagerUserClient);

	static IOReturn readInput(IOExternalMethodArguments * args,
	    uint8_t * stackBuf, size_t stackCap,
	    const uint8_t ** outPtr, uint8_t ** outHeap, size_t * outLen);
	static IOReturn writeOutput(IOExternalMethodArguments * args,
	    const uint8_t * bytes, size_t length);

public:
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleCredentialManagerUserClient, IOUserClient);

IOReturn
AppleCredentialManagerUserClient::clientClose(void)
{
	if (!isInactive()) {
		terminate();
	}
	return kIOReturnSuccess;
}

IOReturn
AppleCredentialManagerUserClient::readInput(IOExternalMethodArguments * args,
    uint8_t * stackBuf, size_t stackCap,
    const uint8_t ** outPtr, uint8_t ** outHeap, size_t * outLen)
{
	*outPtr = NULL;
	*outHeap = NULL;
	*outLen = 0;

	if (args->structureInputDescriptor != NULL) {
		IOMemoryDescriptor * desc = args->structureInputDescriptor;
		size_t len = (size_t)desc->getLength();
		if (len == 0 || len > kACMMaxWireBytes) {
			return (IOReturn)kACMStatusInvalidParam;
		}
		uint8_t * dst = stackBuf;
		if (len > stackCap) {
			dst = (uint8_t *)IOMallocData(len);
			if (dst == NULL) {
				return (IOReturn)kACMStatusNoMem;
			}
			*outHeap = dst;
			*outLen = len;
		}
		IOReturn ret = desc->prepare();
		if (ret != kIOReturnSuccess) {
			return (IOReturn)kACMStatusCommError;
		}
		desc->readBytes(0, dst, len);
		desc->complete();
		*outPtr = dst;
		*outLen = len;
		return kIOReturnSuccess;
	}

	if (args->structureInput == NULL || args->structureInputSize == 0 ||
	    args->structureInputSize > kACMMaxWireBytes) {
		return (IOReturn)kACMStatusInvalidParam;
	}
	*outPtr = (const uint8_t *)args->structureInput;
	*outLen = args->structureInputSize;
	return kIOReturnSuccess;
}

IOReturn
AppleCredentialManagerUserClient::writeOutput(IOExternalMethodArguments * args,
    const uint8_t * bytes, size_t length)
{
	if (args->structureOutputDescriptor != NULL) {
		IOMemoryDescriptor * desc = args->structureOutputDescriptor;
		if (desc->getLength() < length) {
			return (IOReturn)kACMStatusBufferTooSmall;
		}
		if (length > 0) {
			IOReturn ret = desc->prepare();
			if (ret != kIOReturnSuccess) {
				return (IOReturn)kACMStatusCommError;
			}
			desc->writeBytes(0, bytes, length);
			desc->complete();
		}
		args->structureOutputDescriptorSize = (uint32_t)length;
		return kIOReturnSuccess;
	}
	if (args->structureOutput == NULL) {
		if (length == 0) {
			args->structureOutputSize = 0;
			return kIOReturnSuccess;
		}
		return (IOReturn)kACMStatusBufferTooSmall;
	}
	if (args->structureOutputSize < length) {
		return (IOReturn)kACMStatusBufferTooSmall;
	}
	if (length > 0) {
		memcpy(args->structureOutput, bytes, length);
	}
	args->structureOutputSize = (uint32_t)length;
	return kIOReturnSuccess;
}

IOReturn
AppleCredentialManagerUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch __unused, OSObject * target __unused, void * reference __unused)
{
	if (selector != 0 || args == NULL) {
		return kIOReturnUnsupported;
	}
	if (gACMLock == NULL || gACMState == NULL) {
		return (IOReturn)kACMStatusCommError;
	}

	uint8_t inStack[512];
	const uint8_t * inPtr = NULL;
	uint8_t * inHeap = NULL;
	size_t inLen = 0;

	IOReturn ioRet = readInput(args, inStack, sizeof(inStack), &inPtr, &inHeap, &inLen);
	if (ioRet != kIOReturnSuccess) {
		if (inHeap != NULL) {
			mini_acm_zero(inHeap, inLen);
			IOFreeData(inHeap, inLen);
		}
		return ioRet;
	}

	size_t outCap = 0;
	if (args->structureOutputDescriptor != NULL) {
		outCap = (size_t)args->structureOutputDescriptor->getLength();
	} else if (args->structureOutput != NULL) {
		outCap = args->structureOutputSize;
	}
	if (outCap > kACMMaxWireBytes) {
		outCap = kACMMaxWireBytes;
	}

	uint8_t outStack[512];
	uint8_t * outBuf = NULL;
	uint8_t * outHeap = NULL;
	size_t outAllocLen = 0;
	if (outCap > 0) {
		if (outCap <= sizeof(outStack)) {
			outBuf = outStack;
		} else {
			outHeap = (uint8_t *)IOMallocData(outCap);
			if (outHeap == NULL) {
				if (inHeap != NULL) {
					mini_acm_zero(inHeap, inLen);
					IOFreeData(inHeap, inLen);
				}
				return (IOReturn)kACMStatusNoMem;
			}
			outBuf = outHeap;
			outAllocLen = outCap;
		}
	}

	size_t outLen = outCap;
	IOLockLock(gACMLock);
	int32_t status = mini_acm_dispatch(gACMState, &gACMCallbacks, NULL,
	    inPtr, inLen, outBuf, &outLen);
	IOLockUnlock(gACMLock);

	IOReturn finalRet = (IOReturn)status;
	if (status == kACMStatusSuccess) {
		IOReturn wr = writeOutput(args, outBuf, outLen);
		if (wr != kIOReturnSuccess) {
			finalRet = wr;
		}
	}

	if (inHeap != NULL) {
		mini_acm_zero(inHeap, inLen);
		IOFreeData(inHeap, inLen);
	}
	if (outHeap != NULL) {
		mini_acm_zero(outHeap, outAllocLen);
		IOFreeData(outHeap, outAllocLen);
	}
	mini_acm_zero(inStack, sizeof(inStack));
	mini_acm_zero(outStack, sizeof(outStack));
	return finalRet;
}

/* * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * */

bool
MiniAppleCredentialManagerLookupPassphrase(const uint8_t handle[16],
    uint32_t purpose, uint8_t * outBuf, size_t * ioLen)
{
	if (gACMLock == NULL || gACMState == NULL) {
		return false;
	}
	IOLockLock(gACMLock);
	bool ok = mini_acm_lookup_passphrase(gACMState, handle, purpose, outBuf, ioLen);
	IOLockUnlock(gACMLock);
	return ok;
}

bool
MiniAppleCredentialManagerStashPassphrase(const uint8_t handle[16],
    uint32_t purpose, const uint8_t * secret, size_t len)
{
	if (gACMLock == NULL || gACMState == NULL) {
		return false;
	}
	IOLockLock(gACMLock);
	bool ok = mini_acm_stash_passphrase(gACMState, handle, purpose, secret, len);
	IOLockUnlock(gACMLock);
	return ok;
}

void
MiniAppleCredentialManagerStart(void)
{
	if (gACMLock == NULL) {
		gACMLock = IOLockAlloc();
	}
	if (gACMState == NULL) {
		gACMState = (MiniACMState *)IOMallocData(sizeof(MiniACMState));
		if (gACMState != NULL) {
			mini_acm_init(gACMState);
		}
	}
	if (gACMLock == NULL || gACMState == NULL) {
		IOLog("MiniAppleCredentialManager: failed to allocate state\n");
		return;
	}

	IOService * resources = IOService::getResourceService();
	AppleCredentialManager * acm = OSTypeAlloc(AppleCredentialManager);

	if (resources == NULL || acm == NULL || !acm->init() || !acm->attach(resources)) {
		OSSafeReleaseNULL(acm);
		IOLog("MiniAppleCredentialManager: cannot create the service\n");
		return;
	}
	if (!acm->start(resources)) {
		acm->detach(resources);
	}
	acm->release();
}
