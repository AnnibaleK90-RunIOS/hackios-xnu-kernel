/*
 * The services and user clients of AnnibaleBaseband.cpp, which includes this file after its queues and helpers.
 * Selectors and argument shapes: bsd/dev/annibale/annibale_bb_board.h.
 */

/* ------------------------------------------------------------------ AppleBasebandPCIInterface: one per channel */

class AppleBasebandPCIInterface : public IOService
{
	OSDeclareDefaultStructors(AppleBasebandPCIInterface);
	uint32_t fChannel;
public:
	bool setup(uint32_t channel);
	uint32_t channel() const { return fChannel; }
	/* IOABPClass::start_nl puts ABPInterfaceProtocol straight into the IOServiceMatching dictionary. IOService does not compare a
	 * key it does not know; the service does, or every client would get whichever channel matched first. */
	virtual bool matchPropertyTable(OSDictionary *table, SInt32 *score) APPLE_KEXT_OVERRIDE;
	virtual bool matchPropertyTable(OSDictionary *table) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleBasebandPCIInterface, IOService);

bool
AppleBasebandPCIInterface::setup(uint32_t channel)
{
	fChannel = channel;
	return setProperty(BBB_PROTOCOL_KEY, bbb_channels[channel].name) &&
	       setProperty(kIOUserClientClassKey, "AppleBasebandPCIUserClient");
}

bool
AppleBasebandPCIInterface::matchPropertyTable(OSDictionary *table, SInt32 *score)
{
	return IOService::matchPropertyTable(table, score) && compareProperty(table, BBB_PROTOCOL_KEY);
}

bool
AppleBasebandPCIInterface::matchPropertyTable(OSDictionary *table)
{
	return IOService::matchPropertyTable(table) && compareProperty(table, BBB_PROTOCOL_KEY);
}

class AppleBasebandPCIUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleBasebandPCIUserClient);
	task_t fTask;
	uint32_t fChannel;
	uint64_t fReadEpoch;               /* cancels this connection's reads while another opener remains */
	bool fOpen;                        /* this client holds the channel open (bb_lock) */
public:
	virtual bool initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties) APPLE_KEXT_OVERRIDE;
	virtual bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
	    OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
private:
	void cancelReads(bool close);
	IOReturn write(IOExternalMethodArguments *args);
	IOReturn read(IOExternalMethodArguments *args);
	IOReturn readRegister(IOExternalMethodArguments *args);
};
OSDefineMetaClassAndStructors(AppleBasebandPCIUserClient, IOUserClient);

bool
AppleBasebandPCIUserClient::initWithTask(task_t task, void *security, UInt32 type, OSDictionary *properties)
{
	fTask = task;
	return IOUserClient::initWithTask(task, security, type, properties);
}

bool
AppleBasebandPCIUserClient::start(IOService *provider)
{
	AppleBasebandPCIInterface *interface = OSDynamicCast(AppleBasebandPCIInterface, provider);

	if (interface == NULL || !IOUserClient::start(provider)) {
		return false;
	}
	fChannel = interface->channel();
	fReadEpoch = 0;
	fOpen = false;
	return true;
}

void
AppleBasebandPCIUserClient::cancelReads(bool close)
{
	bb_channel *ch = &bb_ch[fChannel];
	bb_read ended[BB_READS];
	bool last = false;

	IOLockLock(bb_lock);
	fReadEpoch++;
	if (close && fOpen) {
		fOpen = false;
		if (--ch->openers == 0) {
			ch->read_epoch++;
			last = true;
		}
	}
	uint32_t n = bb_detach_reads(ch, last ? NULL : this, ended);
	if (close) {
		bb_owner_closed(fChannel, this);
	}
	IOLockWakeup(bb_lock, ch, false);
	IOLockUnlock(bb_lock);
	for (uint32_t i = 0; i < n; i++) {
		bb_finish_read(&ended[i], kIOReturnAborted, NULL, 0);
	}
}

IOReturn
AppleBasebandPCIUserClient::clientClose(void)
{
	cancelReads(true);
	terminate();
	return kIOReturnSuccess;
}

IOReturn
AppleBasebandPCIUserClient::write(IOExternalMethodArguments *args)
{
	uint8_t *copy;
	uint32_t len = 0;

	if (bb_is_async(args)) {
		if (args->scalarInputCount < 2) {
			return kIOReturnBadArgument;
		}
		len = (uint32_t)args->scalarInput[1];
		copy = bb_copy_in(fTask, args->scalarInput[0], len);
	} else {
		copy = bb_copy_struct(args, &len);
	}
	if (copy == NULL) {
		return kIOReturnBadArgument;
	}
	IOLockLock(bb_lock);
	bool completed = bb_host_write(fChannel, copy, len, this);
	IOLockUnlock(bb_lock);
	if (completed) {
		bb_sahara_stage_complete();
	}
	IOFreeData(copy, len);
	if (bb_is_async(args)) {
		bb_reply(args, kIOReturnSuccess, 1, len);
	}
	return kIOReturnSuccess;
}

IOReturn
AppleBasebandPCIUserClient::read(IOExternalMethodArguments *args)
{
	bb_channel *ch = &bb_ch[fChannel];

	IOLockLock(bb_lock);
	/*
	 * The stock read path (0xFFFFFE000875EE3C) checks whether the channel is open
	 * and the client is live. It does not require the reader to be the opener.
	 */
	if (ch->openers == 0) {
		if (ch->rd_notopen++ < 8u) {
			IOLog("annibale-bb: %s read rejected: channel not open\n", bbb_channels[fChannel].name);
		}
		IOLockUnlock(bb_lock);
		return kIOReturnNotOpen;
	}
	/* Close or abort can run while a read sleeps or prepares user memory. */
	const uint64_t epoch = ch->read_epoch;
	const uint64_t clientEpoch = fReadEpoch;

	if (bb_is_async(args)) {
		IOLockUnlock(bb_lock);
		bb_read r;

		if (args->scalarInputCount < 2 || args->scalarInput[1] == 0 || args->scalarInput[1] > BB_FRAME_MAX) {
			IOLockLock(bb_lock);
			ch->rd_badarg++;
			IOLockUnlock(bb_lock);
			return kIOReturnBadArgument;
		}
		memset(&r, 0, sizeof(r));
		bb_copy_reference(r.reference, args);
		r.len = (uint32_t)args->scalarInput[1];
		r.owner = this;
		r.memory = IOMemoryDescriptor::withAddressRange(args->scalarInput[0], r.len, kIODirectionIn, fTask);
		if (r.memory == NULL || r.memory->prepare() != kIOReturnSuccess) {
			OSSafeReleaseNULL(r.memory);
			IOLockLock(bb_lock);
			ch->rd_vm++;
			IOLockUnlock(bb_lock);
			return kIOReturnVMError;
		}
		IOLockLock(bb_lock);
		IOReturn result = kIOReturnSuccess;
		if (ch->read_epoch != epoch || fReadEpoch != clientEpoch) {
			result = kIOReturnAborted;
			ch->rd_aborted++;
		} else if (ch->reads_waiting == BB_READS) {
			result = kIOReturnNoResources;
			ch->rd_nores++;
		} else {
			ch->reads[ch->reads_waiting++] = r;
			ch->reads_posted++;
			if (ch->count != 0) {
				thread_call_enter(bb_complete_call);
			}
		}
		IOLockUnlock(bb_lock);
		if (result != kIOReturnSuccess) {
			r.memory->complete();
			r.memory->release();
		}
		return result;
	}
	uint64_t deadline = 0;
	int waited = THREAD_AWAKENED;

	if (fChannel == BBB_SAHARA) {
		ch->sync_reads++;
	}
	clock_interval_to_deadline(BB_SYNC_READ_SECONDS, kSecondScale, &deadline);
	while (ch->read_epoch == epoch && fReadEpoch == clientEpoch && !bb_frame_ready(fChannel, this) && waited == THREAD_AWAKENED) {
		waited = IOLockSleepDeadline(bb_lock, ch, deadline, THREAD_INTERRUPTIBLE);
	}
	if (ch->read_epoch != epoch || fReadEpoch != clientEpoch) {
		IOLockUnlock(bb_lock);
		return kIOReturnAborted;
	}
	bb_frame frame = bb_take_frame(fChannel, this);
	IOLockUnlock(bb_lock);
	if (frame.data == NULL) {
		return waited == THREAD_TIMED_OUT ? kIOReturnTimeout : kIOReturnAborted;
	}
	IOReturn result = bb_copy_out(args, frame.data, frame.len);
	IOFreeData(frame.data, frame.len);
	if (result == kIOReturnSuccess && fChannel == BBB_SAHARA) {
		IOLockLock(bb_lock);
		ch->reads_completed++;
		IOLockUnlock(bb_lock);
	}
	return result;
}

/* IOABPClass::readRegister: one scalar, the register, and a structure output of the size asked for. */
IOReturn
AppleBasebandPCIUserClient::readRegister(IOExternalMethodArguments *args)
{
	uint32_t reg, size;
	uint8_t data[0x100];

	if (args->scalarInputCount < 1) {
		return kIOReturnBadArgument;
	}
	reg = (uint32_t)args->scalarInput[0];
	size = args->structureOutputDescriptor != NULL ? (uint32_t)args->structureOutputDescriptor->getLength() :
	    args->structureOutputSize;
	if (size == 0 || size > sizeof(data)) {
		return kIOReturnBadArgument;
	}
	bbb_read_register(reg, data, size);
	IOLockLock(bb_lock);
	if (reg < 32 && !(bb_registers_seen & (1u << reg))) {
		bb_registers_seen |= 1u << reg;
		IOLog("annibale-bb: %s register %u read, %u bytes\n", bbb_channels[fChannel].name, reg, size);
	}
	IOLockUnlock(bb_lock);
	return bb_copy_out(args, data, size);
}

IOReturn
AppleBasebandPCIUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
    OSObject *target, void *reference)
{
	(void)dispatch;
	(void)target;
	(void)reference;
	if (args == NULL) {
		return kIOReturnBadArgument;
	}
	switch (selector) {
	case BBB_IF_OPEN: {
		bb_channel *ch = &bb_ch[fChannel];

		IOLockLock(bb_lock);
		/* Only the first opener of a fresh exchange queues a new Hello. */
		if (!fOpen) {
			fOpen = true;
			if (ch->openers++ == 0 && fChannel == BBB_SAHARA) {
				bb_sahara_open(fChannel);
			}
			if (ch->openers > ch->peak_openers) {
				ch->peak_openers = ch->openers;
			}
			if (ch->opens++ == 0) {
				IOLog("annibale-bb: %s opened\n", bbb_channels[fChannel].name);
			}
		}
		IOLockUnlock(bb_lock);
		return kIOReturnSuccess;
	}
	case BBB_IF_CLOSE:
		cancelReads(true);
		return kIOReturnSuccess;
	case BBB_IF_WRITE:
		return write(args);
	case BBB_IF_READ:
		return read(args);
	case BBB_IF_SEND_IMAGE: {
		/* BHI image push: the modem already runs its own firmware, so the image is taken and dropped. */
		uint64_t len = args->scalarInputCount > 1 ? args->scalarInput[1] : 0;

		IOLockLock(bb_lock);
		bb_images++;
		IOLockUnlock(bb_lock);
		IOLog("annibale-bb: %s sendImage %llu bytes taken and dropped\n", bbb_channels[fChannel].name, len);
		if (fChannel == BBB_PBL) {
			bb_enter_sbl();   /* first-stage push complete: PBL->SBL, publish sahara */
		}
		for (uint32_t i = 0; i < args->scalarOutputCount; i++) {
			args->scalarOutput[i] = 0;
		}
		if (bb_is_async(args)) {
			bb_reply(args, kIOReturnSuccess, 2, len, 0);
		}
		return kIOReturnSuccess;
	}
	case BBB_IF_READ_REGISTER:
		return readRegister(args);
	case BBB_IF_ABORT_CHANNEL:
		cancelReads(false);
		if (bb_is_async(args)) {
			bb_reply(args, kIOReturnSuccess, 0);
		}
		return kIOReturnSuccess;
	case BBB_IF_START_CHANNEL:
		IOLockLock(bb_lock);
		bb_ch[fChannel].start_calls++;
		IOLockUnlock(bb_lock);
		if (bb_is_async(args)) {
			IOReturn result = bb_reply(args, kIOReturnSuccess, 0);
			if (result != kIOReturnSuccess) {
				/* MIG releases the request's wake-port right on error. */
				IOLockLock(bb_lock);
				bb_ch[fChannel].start_errors++;
				IOLockUnlock(bb_lock);
				return result;
			}
			releaseAsyncReference64(args->asyncReference);
		}
		return kIOReturnSuccess;
	case BBB_IF_UNMAP_MEMORY:
	case BBB_IF_DEREGISTER_TIME_EVENT:
		if (bb_is_async(args)) {
			bb_reply(args, kIOReturnSuccess, 0);
		}
		return kIOReturnSuccess;
	case BBB_IF_REGISTER_TIME_EVENT:         /* no time event is ever sent: there is no PCIe time base */
		return kIOReturnSuccess;
	default:                                /* time sync, map memory: nothing on this modem reads shared host memory */
		IOLog("annibale-bb: %s selector %u unsupported\n", bbb_channels[fChannel].name, selector);
		return kIOReturnUnsupported;
	}
}

/* ------------------------------------------------------------------ AppleBasebandPCIControl */

class AppleBasebandPCIControl : public IOService
{
	OSDeclareDefaultStructors(AppleBasebandPCIControl);
};
OSDefineMetaClassAndStructors(AppleBasebandPCIControl, IOService);

class AppleBasebandPCIControlUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleBasebandPCIControlUserClient);
	OSAsyncReference64 fLogs;
	bool fLogsPending;
public:
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
	    OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
private:
	void endLogs(void);
};
OSDefineMetaClassAndStructors(AppleBasebandPCIControlUserClient, IOUserClient);

/* There are no modem logs on this path: a read waits until the client closes. */
void
AppleBasebandPCIControlUserClient::endLogs(void)
{
	io_user_reference_t none[1] = { 0 };

	if (fLogsPending) {
		fLogsPending = false;
		AnnibaleBBAsync::send(fLogs, kIOReturnAborted, none, 1);
	}
}

IOReturn
AppleBasebandPCIControlUserClient::clientClose(void)
{
	endLogs();
	terminate();
	return kIOReturnSuccess;
}

IOReturn
AppleBasebandPCIControlUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference)
{
	(void)dispatch;
	(void)target;
	(void)reference;
	if (args == NULL) {
		return kIOReturnBadArgument;
	}
	switch (selector) {
	case BBB_CTL_OPEN:
	case BBB_CTL_LOGGER_TUNE:
		return kIOReturnSuccess;
	case BBB_CTL_CLOSE:
		endLogs();
		return kIOReturnSuccess;
	case BBB_CTL_READ_LOGS:
		if (!bb_is_async(args) || fLogsPending) {
			return kIOReturnBadArgument;
		}
		bb_copy_reference(fLogs, args);
		fLogsPending = true;
		return kIOReturnSuccess;
	default:
		IOLog("annibale-bb: AppleBasebandPCIControl selector %u unsupported\n", selector);
		return kIOReturnUnsupported;
	}
}

/* ------------------------------------------------------------------ AppleBaseband: the board lines */

class AppleBaseband : public IOService
{
	OSDeclareDefaultStructors(AppleBaseband);
};
OSDefineMetaClassAndStructors(AppleBaseband, IOService);

class AppleBasebandUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleBasebandUserClient);
public:
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
	    OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleBasebandUserClient, IOUserClient);

IOReturn
AppleBasebandUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

IOReturn
AppleBasebandUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
    OSObject *target, void *reference)
{
	uint64_t out[4] = { 0 };
	uint32_t nout;
	int result;

	(void)dispatch;
	(void)target;
	(void)reference;
	if (args == NULL) {
		return kIOReturnBadArgument;
	}
	nout = args->scalarOutputCount < 4 ? args->scalarOutputCount : 4;
	if (selector == BBB_SEL_SELF_IDENTIFY && args->structureInput != NULL && args->structureInputSize != 0) {
		char name[64];
		uint32_t len = args->structureInputSize < sizeof(name) - 1 ? args->structureInputSize : (uint32_t)sizeof(name) - 1;

		memcpy(name, args->structureInput, len);
		name[len] = 0;
		IOLog("annibale-bb: AppleBaseband client \"%s\"\n", name);
	}
	IOLockLock(bb_lock);
	result = bbb_control_call(&bb_board, selector, args->scalarInput, args->scalarInputCount, out, &nout);
	IOLockUnlock(bb_lock);
	if (result == BBB_OK && (selector == BBB_SEL_RESET || selector == BBB_SEL_POWERCYCLE ||
	    (selector == BBB_SEL_POWER && args->scalarInputCount > 0 && args->scalarInput[0] != 0))) {
		IOLockLock(bb_lock);
		bb_appender.pdp_blocked_mask = 0;
		IOLockUnlock(bb_lock);
	}
	if (result != BBB_OK) {
		IOLog("annibale-bb: AppleBaseband selector %u (%u in, %u out) -> 0x%x\n", selector, args->scalarInputCount,
		    args->scalarOutputCount, result);
	}
	for (uint32_t i = 0; i < nout; i++) {
		args->scalarOutput[i] = out[i];
	}
	args->scalarOutputCount = nout;
	return result;
}

/* ------------------------------------------------------------------ the data plane's services (M3) */

/* The 21 AppleIPAppender selectors keep plain state (AnnibaleBaseband.cpp); pdp_blocked_mask is the one field
 * the data plane consumes, through annibale_bb_pdp_is_blocked() in annibale_ipa.c. */
class AppleIPAppender : public IOService
{
	OSDeclareDefaultStructors(AppleIPAppender);
};
OSDefineMetaClassAndStructors(AppleIPAppender, IOService);

class AppleIPAppenderUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleIPAppenderUserClient);
public:
	virtual IOReturn clientClose(void) APPLE_KEXT_OVERRIDE;
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
	    OSObject *target, void *reference) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(AppleIPAppenderUserClient, IOUserClient);

IOReturn
AppleIPAppenderUserClient::clientClose(void)
{
	terminate();
	return kIOReturnSuccess;
}

/* appender-impl-begin */
static bool
bb_appender_is_async(const IOExternalMethodArguments *args)
{
	return args != NULL && args->asyncWakePort != MACH_PORT_NULL && args->asyncReference != NULL;
}

static void
bb_appender_copy_async_ref(OSAsyncReference64 dst, const IOExternalMethodArguments *args)
{
	uint32_t n;

	memset(dst, 0, sizeof(OSAsyncReference64));
	if (args == NULL || args->asyncReference == NULL) {
		return;
	}
	n = args->asyncReferenceCount;
	if (n > kOSAsyncRef64Count) {
		n = kOSAsyncRef64Count;
	}
	memcpy(dst, args->asyncReference, sizeof(io_user_reference_t) * n);
}

static IOReturn
bb_appender_zero_struct_out(IOExternalMethodArguments *args)
{
	if (args->structureOutputDescriptor != NULL) {
		IOMemoryDescriptor *mem = args->structureOutputDescriptor;
		uint64_t raw_len = mem->getLength();
		uint8_t *zero;
		uint32_t len;
		IOReturn ret;

		if (raw_len > BB_FRAME_MAX) {
			return kIOReturnBadArgument;
		}
		len = (uint32_t)raw_len;
		zero = len != 0 ? (uint8_t *)IOMallocData(len) : NULL;
		if (zero == NULL && len != 0) {
			return kIOReturnNoMemory;
		}
		if (len != 0) {
			memset(zero, 0, len);
		}
		ret = bb_copy_out(args, zero, len);
		if (len != 0) {
			IOFreeData(zero, len);
		}
		return ret;
	}
	if (args->structureOutput != NULL && args->structureOutputSize > 0) {
		memset(args->structureOutput, 0, args->structureOutputSize);
	}
	return kIOReturnSuccess;
}

static IOReturn
bb_appender_zero_mixed_out(IOExternalMethodArguments *args)
{
	IOReturn ret = bb_appender_zero_struct_out(args);
	uint32_t i;

	if (ret != kIOReturnSuccess) {
		return ret;
	}
	for (i = 0; i < args->scalarOutputCount; i++) {
		args->scalarOutput[i] = 0;
	}
	if (args->structureOutputDescriptor != NULL) {
		args->structureOutputDescriptorSize = 0;
	}
	return kIOReturnSuccess;
}

IOReturn
AppleIPAppenderUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *dispatch,
    OSObject *target, void *reference)
{
	(void)dispatch;
	(void)target;
	(void)reference;
	if (args == NULL) {
		return kIOReturnBadArgument;
	}
	switch (selector) {
	case 0: { /* addFlow(trafficClass, flowId), struct in with scalar fallback */
		uint32_t tc = 0, fid = 0;

		if (args->structureInput != NULL && args->structureInputSize >= 8) {
			const uint32_t *p = (const uint32_t *)args->structureInput;

			tc = p[0];
			fid = p[1];
		} else if (args->scalarInputCount >= 2) {
			tc = (uint32_t)args->scalarInput[0];
			fid = (uint32_t)args->scalarInput[1];
		}
		IOLockLock(bb_lock);
		if (tc < BB_APPENDER_MAX_FLOWS) {
			bb_appender.flow_ids[tc] = fid;
		}
		IOLockUnlock(bb_lock);
		return kIOReturnSuccess;
	}
	case 1: { /* removeFlow(trafficClass), scalar */
		uint32_t tc = args->scalarInputCount >= 1 ? (uint32_t)args->scalarInput[0] : 0;

		IOLockLock(bb_lock);
		if (tc < BB_APPENDER_MAX_FLOWS) {
			bb_appender.flow_ids[tc] = 0;
		}
		IOLockUnlock(bb_lock);
		return kIOReturnSuccess;
	}
	case 2: { /* getFlow(trafficClass, outFlowId), scalar */
		uint32_t tc = args->scalarInputCount >= 1 ? (uint32_t)args->scalarInput[0] : 0;
		uint32_t fid = 0;

		IOLockLock(bb_lock);
		if (tc < BB_APPENDER_MAX_FLOWS) {
			fid = bb_appender.flow_ids[tc];
		}
		IOLockUnlock(bb_lock);
		if (args->scalarOutputCount >= 1) {
			args->scalarOutput[0] = fid;
			args->scalarOutputCount = 1;
		}
		return kIOReturnSuccess;
	}
	case 3: { /* enable(enable, outEnabled), scalar */
		bool en = args->scalarInputCount >= 1 && args->scalarInput[0] != 0;

		IOLockLock(bb_lock);
		bb_appender.enabled = en;
		IOLockUnlock(bb_lock);
		if (args->scalarOutputCount >= 1) {
			args->scalarOutput[0] = en ? 1 : 0;
			args->scalarOutputCount = 1;
		}
		return kIOReturnSuccess;
	}
	case 4: { /* setDormancyInterval(interval, param), struct */
		uint32_t iv = 0, pm = 0;

		if (args->structureInput != NULL && args->structureInputSize >= 8) {
			const uint32_t *p = (const uint32_t *)args->structureInput;

			iv = p[0];
			pm = p[1];
		}
		IOLockLock(bb_lock);
		bb_appender.dormancy_interval = iv;
		bb_appender.dormancy_param = pm;
		IOLockUnlock(bb_lock);
		return kIOReturnSuccess;
	}
	case 5: /* getDormancyTime(out), scalar */
		if (args->scalarOutputCount >= 1) {
			args->scalarOutput[0] = 0;
			args->scalarOutputCount = 1;
		}
		return kIOReturnSuccess;
	case 6: /* getTimeAdjustment(timespec), struct out */
		return bb_appender_zero_struct_out(args);
	case 7: { /* getStatus(status), struct out zeroed, byte 0 is enabled */
		IOReturn ret = bb_appender_zero_struct_out(args);
		bool en;

		if (ret != kIOReturnSuccess) {
			return ret;
		}
		IOLockLock(bb_lock);
		en = bb_appender.enabled;
		IOLockUnlock(bb_lock);
		if (args->structureOutput != NULL && args->structureOutputSize >= 1) {
			((uint8_t *)args->structureOutput)[0] = en ? 1 : 0;
		}
		return kIOReturnSuccess;
	}
	case 8: /* setLinkQualityMetric(lqm), scalar */
		if (args->scalarInputCount >= 1) {
			IOLockLock(bb_lock);
			bb_appender.link_quality = (int32_t)args->scalarInput[0];
			IOLockUnlock(bb_lock);
		}
		return kIOReturnSuccess;
	case 9:  /* restartDormancyCheck() */
	case 11: /* reportLinkThroughput(throughput) */
		return kIOReturnSuccess;
	case 10: /* copyWakeBuffer(buf, cap, outLen, outTs), mixed: empty */
	case 12: /* getOpenPortsExt(..., outCount), mixed: empty */
	case 18: /* getKeepaliveOffloadFrames(..., outCount), mixed: empty */
		return bb_appender_zero_mixed_out(args);
	case 13: /* enableLowPowerPDPThrottle(bool), scalar */
		IOLockLock(bb_lock);
		bb_appender.lp_throttle_en = args->scalarInputCount >= 1 && args->scalarInput[0] != 0;
		IOLockUnlock(bb_lock);
		return kIOReturnSuccess;
	case 14: /* activateLowPowerPDPThrottle(bool), scalar */
		IOLockLock(bb_lock);
		bb_appender.lp_throttle_act = args->scalarInputCount >= 1 && args->scalarInput[0] != 0;
		IOLockUnlock(bb_lock);
		return kIOReturnSuccess;
	case 15: /* getNumLowPowerPDPThrottleStats(stats), struct out */
	case 19: /* notifyDedicatedBearer(in, out), struct out */
		return bb_appender_zero_struct_out(args);
	case 16: { /* blockPDPTraffic(pdpIdx, block), scalar */
		static uint32_t unblock_seen;
		uint32_t idx, prev_mask, new_mask;
		bool block;

		if (args->scalarInputCount < 2 || args->scalarInput[0] >= BB_APPENDER_MAX_PDP_UNITS) {
			return kIOReturnBadArgument;
		}
		idx = (uint32_t)args->scalarInput[0];
		block = args->scalarInput[1] != 0;
		IOLockLock(bb_lock);
		prev_mask = bb_appender.pdp_blocked_mask;
		if (block) {
			bb_appender.pdp_blocked_mask |= (1u << idx);
		} else {
			bb_appender.pdp_blocked_mask &= ~(1u << idx);
		}
		new_mask = bb_appender.pdp_blocked_mask;
		IOLockUnlock(bb_lock);
		if (!block && new_mask == 0 && new_mask != prev_mask &&
		    __atomic_fetch_add(&unblock_seen, 1u, __ATOMIC_RELAXED) < 2) {
			IOLog("annibale-bb: AppleIPAppender blockPDPTraffic pdp=%u mask=0x%x\n", idx, new_mask);
		}
		return kIOReturnSuccess;
	}
	case 17: /* enableMetadataTrailer(bool, outEnabled), scalar: always off */
		if (args->scalarOutputCount >= 1) {
			args->scalarOutput[0] = 0;
			args->scalarOutputCount = 1;
		}
		return kIOReturnSuccess;
	case 20: /* registerFilterRuleCallBack(...), async scalar: save the reference, never push */
		if (bb_appender_is_async(args)) {
			IOLockLock(bb_lock);
			bb_appender_copy_async_ref(bb_appender.filter_cb_ref, args);
			bb_appender.filter_cb_set = true;
			IOLockUnlock(bb_lock);
		}
		return kIOReturnSuccess;
	default: {
		static uint32_t seen;

		if (selector < 32 && !(__atomic_fetch_or(&seen, 1u << selector, __ATOMIC_RELAXED) & (1u << selector))) {
			IOLog("annibale-bb: AppleIPAppender selector %u (scalars %u/%u, struct %u/%u) unsupported\n", selector,
			    args->scalarInputCount, args->scalarOutputCount, args->structureInputSize, args->structureOutputSize);
		}
		return kIOReturnUnsupported;
	}
	}
}
/* appender-impl-end */

bool
annibale_bb_pdp_is_blocked(uint32_t pdp_idx)
{
	bool blocked;

	if (bb_lock == NULL || pdp_idx >= BB_APPENDER_MAX_PDP_UNITS) {
		return false;
	}
	IOLockLock(bb_lock);
	blocked = (bb_appender.pdp_blocked_mask & (1u << pdp_idx)) != 0;
	IOLockUnlock(bb_lock);
	return blocked;
}

/* libPCITransport's PDP listener matches the base class; ApplePDPHelper picks its variant by the leaf (the MAV one). */
class AppleBasebandPCIPDPManagerBase : public IOService
{
	OSDeclareDefaultStructors(AppleBasebandPCIPDPManagerBase);
};
OSDefineMetaClassAndStructors(AppleBasebandPCIPDPManagerBase, IOService);

class AppleBasebandPCIPDPManager : public AppleBasebandPCIPDPManagerBase
{
	OSDeclareDefaultStructors(AppleBasebandPCIPDPManager);
};
OSDefineMetaClassAndStructors(AppleBasebandPCIPDPManager, AppleBasebandPCIPDPManagerBase);

class AppleBasebandPCIMAVPDPManager : public AppleBasebandPCIPDPManager
{
	OSDeclareDefaultStructors(AppleBasebandPCIMAVPDPManager);
};
OSDefineMetaClassAndStructors(AppleBasebandPCIMAVPDPManager, AppleBasebandPCIPDPManager);

/* ------------------------------------------------------------------ publication */

/*
 * Simulated exec stage. Stock createSetupInterfaces(execEnv) publishes sahara only at SBL (execenv=1); the bridge holds the sahara
 * interface unregistered until the first-stage BHI image push advances PBL->SBL, then registers it so IOABPClass matches it at the
 * right stage instead of during PBL. bootstage is the IOABPControlClass exec window (getLastKnownBootStage reads the property).
 * Source: docs/analysis/2026-11-30-ro-baseband-pci-kernel.md §6/§11; annibale_bb_sahara.h bbs_exec_stage.
 */
static AppleBasebandPCIInterface *bb_sahara_if;   /* held at boot, registered at SBL */
static IOService *bb_control_svc;                /* bootstage property window */
static uint32_t bb_exec_stage;                   /* bbs_exec_stage: PBL at boot */

static void
bb_bootstage_prop(uint32_t stage)
{
	OSNumber *n;

	if (bb_control_svc == NULL) {
		return;
	}
	n = OSNumber::withNumber((unsigned long long)stage, 32);
	if (n != NULL) {
		bb_control_svc->setProperty("bootstage", n);
		n->release();
	}
}

/* First-stage BHI image push completed: advance PBL->SBL and register the held sahara interface (bb_lock not held across register). */
static void
bb_enter_sbl(void)
{
	AppleBasebandPCIInterface *ifp = NULL;

	IOLockLock(bb_lock);
	if (bb_exec_stage < (uint32_t)BBS_EXEC_SBL && bb_sahara_if != NULL) {
		bb_exec_stage = bbs_stage_on_image(bb_exec_stage);
		ifp = bb_sahara_if;
		bb_sahara_if = NULL;
	}
	IOLockUnlock(bb_lock);
	if (ifp != NULL) {
		bb_bootstage_prop(bb_exec_stage);
		ifp->registerService();
		ifp->release();
		IOLog("annibale-bb: SBL entered (bootstage %u), sahara interface published\n", bb_exec_stage);
	}
}

/* Image transfer completed: advance SBL->AMSS (the qmux interfaces are already published). */
static void
bb_sahara_stage_complete(void)
{
	uint32_t next;

	IOLockLock(bb_lock);
	next = bbs_stage_on_complete(bb_exec_stage);
	if (next != bb_exec_stage) {
		bb_exec_stage = next;
	} else {
		next = 0;
	}
	IOLockUnlock(bb_lock);
	if (next != 0) {
		bb_bootstage_prop(next);
		IOLog("annibale-bb: AMSS entered (bootstage %u)\n", next);
	}
}

static bool
bb_publish(IOService *service, IOService *provider, const char *user_client, IOService **keep = NULL)
{
	if (service == NULL || !service->init()) {
		OSSafeReleaseNULL(service);
		return false;
	}
	if ((user_client != NULL && !service->setProperty(kIOUserClientClassKey, user_client)) || !service->attach(provider)) {
		service->release();
		return false;
	}
	if (!service->start(provider)) {
		service->detach(provider);
		service->release();
		return false;
	}
	service->registerService();
	if (keep != NULL) {
		*keep = service;                    /* caller keeps a reference (bootstage window) */
	} else {
		service->release();                 /* the registry holds it */
	}
	return true;
}

/*
 * The device tree's "baseband" node, whose properties are in bbb_dt_baseband (annibale_bb_board.h). MobileGestalt answers
 * HasBaseband by looking for a node of exactly that name in the IODeviceTree plane (libMobileGestalt 0x1b22b2ffc,
 * -[MGIOKitHelper deviceTreeNodeIsPresent:withExactName:withNodeClass:] at 0x1b22b34a8: IORegistryCreateIterator over
 * "IODeviceTree", IORegistryEntryGetName compared exactly). libTelephonyUtil (0x1aaf130c4) reads HasBaseband first; when it is
 * false and the device is neither an iPad nor a Watch it logs "Detected an unsupported non-baseband device", and CommCenter's
 * BasebandModeManager settles on kNoBaseband without ever opening the PCIe services. launchd chooses between
 * com.apple.CommCenter (_LimitLoadToDeviceTree baseband) and com.apple.CommCenter-noncellular (_LimitLoadFromDeviceTree) by
 * the same node: when it loads a job it asks io_device_tree_entry_exists_with_name (MIG 2887, IODTFindMatchingEntries by
 * name; launchd 0x100045310), and it does not ask again later.
 *
 * So the node must be there before process 1 starts. annibale_modem_init() calls annibale_bb_start() from bsd_init, ahead of
 * bsd_utaskbootstrap(); MobileGestalt may keep its answer in a cache file, which init removes at each boot before launchd runs
 * (userland/src/boot/init_mount.inc in hackios-xnu-userland). The node is built the way IODeviceTreeAlloc builds one: an
 * IOService whose properties are OSData, named by its "name" property, attached in the IODeviceTree plane, held by the
 * registry alone.
 */
static void
bb_device_tree_node(void)
{
	IORegistryEntry *root = IORegistryEntry::fromPath("/", gIODTPlane);
	IORegistryEntry *existing;
	IOService *node = NULL;
	bool ok = false;

	if (root == NULL) {
		IOLog("annibale-bb: no device tree root; no baseband node\n");
		return;
	}
	existing = IORegistryEntry::fromPath("/" BBB_DT_NODE, gIODTPlane);
	if (existing != NULL) {
		existing->release();
		root->release();
		return;
	}
	node = OSTypeAlloc(IOService);
	if (node != NULL && node->init()) {
		node->setName(BBB_DT_NODE);
		ok = true;
		for (unsigned i = 0; ok && i < BBB_DT_PROPERTY_COUNT; i++) {
			ok = node->setProperty(bbb_dt_baseband[i].name, const_cast<void *>(bbb_dt_baseband[i].value),
			    bbb_dt_baseband[i].length);
		}
		ok = ok && node->attachToParent(root, gIODTPlane);
	}
	IOLog("annibale-bb: device tree node /" BBB_DT_NODE " %s\n", ok ? "made" : "NOT made");
	OSSafeReleaseNULL(node);
	root->release();
}

void
annibale_bb_start(void)
{
	IOService *provider = IOService::getPlatform();
	uint32_t enabled = 0, no_wds = 0, sim_activation = 0, made = 0, wanted = 4u + BBB_CHANNEL_COUNT;

	if (!PE_parse_boot_argn("bb", &enabled, sizeof(enabled)) || enabled == 0 || bb_published || provider == NULL) {
		return;
	}
	bb_lock = IOLockAlloc();
	bb_complete_call = thread_call_allocate(bb_complete, NULL);
	if (bb_lock == NULL || bb_complete_call == NULL) {
		IOLog("annibale-bb: no lock or thread call; not started\n");
		return;
	}
	bbq_init(&bb_qmux, bb_find_server, NULL);
	bb_qmux.find_loc = bb_find_loc;
	PE_parse_boot_argn("modem_no_wds", &no_wds, sizeof(no_wds));
	bb_qmux.no_wds = no_wds == 1;
	PE_parse_boot_argn("bb_sim_activation", &sim_activation, sizeof(sim_activation));
	PE_parse_boot_argn("modem_nas_usage", &bb_usage_arg, sizeof(bb_usage_arg));
	PE_parse_boot_argn("bb_wds_selftest", &bb_wds_selftest_arg, sizeof(bb_wds_selftest_arg));
	PE_parse_boot_argn("bb_radio_diag", &bb_radio_diag_arg, sizeof(bb_radio_diag_arg));
	PE_parse_boot_argn("bb_dsd_early", &bb_dsd_early_arg, sizeof(bb_dsd_early_arg));
	PE_parse_boot_argn("bb_wds_attach", &bb_wds_attach_arg, sizeof(bb_wds_attach_arg));
	bb_act.extended = sim_activation == 1;
	bbb_control_init(&bb_board);
	bbs_init(&bb_sahara);
	bb_exec_stage = BBS_EXEC_PBL;
	made += bb_publish(OSTypeAlloc(AppleBaseband), provider, "AppleBasebandUserClient");
	made += bb_publish(OSTypeAlloc(AppleBasebandPCIControl), provider, "AppleBasebandPCIControlUserClient", &bb_control_svc);
	bb_bootstage_prop(bb_exec_stage);
	for (uint32_t c = 0; c < BBB_CHANNEL_COUNT; c++) {
		AppleBasebandPCIInterface *interface = OSTypeAlloc(AppleBasebandPCIInterface);
		if (interface != NULL && interface->init() && interface->setup(c) && interface->attach(provider)) {
			if (interface->start(provider)) {
				if (c == BBB_SAHARA) {
					bb_sahara_if = interface;   /* hold unregistered until SBL; counted so the node is made at boot */
					interface = NULL;
				} else {
					interface->registerService();
				}
				made++;
			} else {
				interface->detach(provider);
			}
		}
		OSSafeReleaseNULL(interface);
	}
	made += bb_publish(OSTypeAlloc(AppleBasebandPCIMAVPDPManager), provider, NULL);
	made += bb_publish(OSTypeAlloc(AppleIPAppender), provider, "AppleIPAppenderUserClient");
	bb_published = 1;
	IOLog("annibale-bb: %u of %u services published (AppleBaseband, AppleBasebandPCIControl, %u channels, PDP manager, "
	    "AppleIPAppender)\n", made, wanted, (unsigned)BBB_CHANNEL_COUNT);
	/* the node sends CommCenter down the cellular path, which needs every one of these services */
	if (made == wanted) {
		bb_device_tree_node();
	} else {
		IOLog("annibale-bb: services missing; no device tree node /" BBB_DT_NODE "\n");
	}
}
