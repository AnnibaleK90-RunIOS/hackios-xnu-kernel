/*
 * The IOKit side of Apple's PCIe baseband (MAV25 on iPhone18,3, iOS 26.6.2 23G90) as CommCenter's baseband manager and
 * BBUpdater use it, answered for a modem that lives in this SoC and runs before iOS starts. Portable: no kernel headers.
 * iokit/Kernel/AnnibaleBaseband.cpp and tools/tests/test-annibale-bb-bridge.py include it.
 *
 * Sources (23G90 dyld shared cache):
 *   - libPCITransport: the channel table {id, name} at 0x2ae7119c8.
 *   - libIOABP: IOABPClass matches IOServiceMatching("AppleBasebandPCIInterface") plus ABPInterfaceProtocol = <name>, opens it
 *     with IOServiceOpen type 0; IOABPControlClass matches "AppleBasebandPCIControl" and reads its "bootstage" and
 *     "logSnapshotBufferSize" properties. Selectors and scalar counts below are the IOConnectCall* sites of those classes.
 *   - libTelephonyBasebandDynamic: _TelephonyBasebandControllerCallMethod (0x2a382e9a0) is IOConnectCallScalarMethod on the
 *     service matched as "AppleBaseband"; the selectors are its call sites.
 *   - libBBUpdaterDynamic: BBUEUR25Loader (vtable 0x28237c568) reads BHI register 4 (the OEM PK hash) into 0x60 bytes and
 *     compares its first 0x30 with the 48 zero bytes its constructor (0x20e12b348) leaves at this+0x45. Equal is logged as
 *     "Detect as unfused BB", and an unfused radio may load unpersonalized images. It then reads register 3 (MSM HW id, 0x18
 *     bytes) and register 0 (serial number, 4 bytes) (0x20e0af9ec).
 */
#ifndef ANNIBALE_BB_BOARD_H
#define ANNIBALE_BB_BOARD_H

#include <stdint.h>

#define BBB_INTERFACE_CLASS     "AppleBasebandPCIInterface"
#define BBB_CONTROL_CLASS       "AppleBasebandPCIControl"
#define BBB_BASEBAND_CLASS      "AppleBaseband"
#define BBB_PROTOCOL_KEY        "ABPInterfaceProtocol"

struct bbb_channel {
	uint32_t id;
	const char *name;
};

/* libPCITransport's table; the index into it is the channel number used by the kernel glue. */
static const struct bbb_channel bbb_channels[] = {
	{ 0, "pbl" }, { 1, "sahara" }, { 2, "diag" }, { 3, "refs" }, { 4, "qmux1" }, { 5, "qmux2" }, { 6, "rom" },
	{ 7, "boot" }, { 8, "ari" }, { 9, "trace" }, { 10, "at" }, { 11, "dpl" }, { 12, "mediactl" }, { 13, "vcom" },
	{ 14, "gnss" }, { 15, "qdss" }, { 17, "virtual_timesync" }, { 20, "boot_logger" },
};
#define BBB_CHANNEL_COUNT       (sizeof(bbb_channels) / sizeof(bbb_channels[0]))
enum { BBB_PBL = 0, BBB_SAHARA = 1, BBB_QMUX1 = 4, BBB_QMUX2 = 5 };

static inline int
bbb_channel_index(const char *name)
{
	for (unsigned i = 0; i < BBB_CHANNEL_COUNT; i++) {
		const char *a = bbb_channels[i].name, *b = name;
		while (*a && *a == *b) {
			a++;
			b++;
		}
		if (!*a && !*b) {
			return (int)i;
		}
	}
	return -1;
}

/* AppleBasebandPCIInterface user client (libIOABP IOABPClass) */
enum {
	BBB_IF_OPEN = 0,                /* 1 scalar */
	BBB_IF_CLOSE = 1,
	BBB_IF_WRITE = 2,               /* sync: 2 scalars (0, 0) and the data as structure input; async: address, length */
	BBB_IF_READ = 3,                /* sync: 2 scalars and a structure output; async: address, length */
	BBB_IF_SEND_IMAGE = 4,          /* 2 scalars: address, length (async completes with 2 arguments) */
	BBB_IF_READ_REGISTER = 5,       /* 1 scalar, the register; structure output of the size asked for */
	BBB_IF_ABORT_CHANNEL = 6,       /* async, 1 scalar: direction */
	BBB_IF_START_CHANNEL = 7,       /* async, 1 scalar: direction */
	BBB_IF_TIME_SYNC = 8,           /* async, 3 scalars */
	BBB_IF_MAP_MEMORY = 9,          /* async, 3 scalars: region, address, length */
	BBB_IF_UNMAP_MEMORY = 10,       /* async, 1 scalar */
	BBB_IF_REGISTER_TIME_EVENT = 11,
	BBB_IF_DEREGISTER_TIME_EVENT = 12,
};

/* AppleBasebandPCIControl user client (libIOABP IOABPControlClass) */
enum {
	BBB_CTL_OPEN = 0,               /* 1 scalar */
	BBB_CTL_CLOSE = 1,
	BBB_CTL_READ_LOGS = 2,          /* async, 3 scalars */
	BBB_CTL_LOGGER_TUNE = 3,        /* 4 scalars */
};

/* BHI registers (libIOABP getABPBHIRegistersString: SerialNum, SBLAntiRollover, NumSeg, MSMHwId, OEMPkHash) */
enum { BBB_BHI_SERIAL = 0, BBB_BHI_SBL_ANTIROLLBACK = 1, BBB_BHI_NUM_SEG = 2, BBB_BHI_MSM_HW_ID = 3, BBB_BHI_OEM_PK_HASH = 4 };

#define BBB_MAV25_CHIP_ID       0x001f30e1u     /* com.apple.EmbeddedSoftwareRestore.Baseband.ChipId, Mav25.Release.bbfw */
/* Not the modem's: no identifier of this device leaves the kernel. BBUpdater only needs a non-zero serial number. */
#define BBB_SERIAL              0x4b393030u

/*
 * Register `reg` as BHI would give it. The PK hash reads as zero, which BBUEUR25Loader takes for an unfused radio. The MSM HW
 * id carries the chip id in its second word, the layout BBUpdater's Mav16 loader used; that MAV25 reads it from the same word
 * is checked on the device by BBUpdater's "CHIPID=0x%x" line. Every other register reads as zero.
 */
static inline void
bbb_read_register(uint32_t reg, uint8_t *out, uint32_t size)
{
	__builtin_memset(out, 0, size);
	if (reg == BBB_BHI_SERIAL && size >= 4u) {
		for (unsigned i = 0; i < 4; i++) {
			out[i] = (uint8_t)(BBB_SERIAL >> (8 * i));
		}
	} else if (reg == BBB_BHI_MSM_HW_ID && size >= 8u) {
		for (unsigned i = 0; i < 4; i++) {
			out[4 + i] = (uint8_t)(BBB_MAV25_CHIP_ID >> (8 * i));
		}
	}
}

/*
 * AppleBaseband user client: the board lines of a separate modem chip (reset, power, PMU EXTON, mux, VBUS, coredump GPIO,
 * SPMI) on Apple's boards. Here the modem is started by annibale_modem.c before iOS runs, so power, reset and line requests
 * are accepted and counted without touching it, and the read-back lines report a modem out of reset and powered. Manager
 * state, baseband state, properties and the CPMS budget policy are values ABM writes and reads back itself; they are kept.
 * Selectors with no line behind them (SPMI, PMU trace, debug command) answer unsupported.
 *
 * Selector 15 is how a client names itself: _TelephonyBasebandControllerOpen_sync (libTelephonyBasebandDynamic 0x2a382db90)
 * calls it with no scalars and a 64-byte structure input, "<program>: TelephonyBaseband", right after IOServiceOpen; a
 * failure there is only logged ("Failed to self-identify with AppleBaseband"). It is accepted.
 */
#define BBB_OK                  0
#define BBB_BAD_ARGUMENT        ((int)0xe00002c2)       /* kIOReturnBadArgument */
#define BBB_UNSUPPORTED         ((int)0xe00002c7)       /* kIOReturnUnsupported */
#define BBB_PROPERTIES          16u

enum {
	BBB_SEL_RESET = 0, BBB_SEL_POWER = 1, BBB_SEL_MUX = 2, BBB_SEL_GET_RESET = 3, BBB_SEL_POWERCYCLE = 6, BBB_SEL_VBUS = 8,
	BBB_SEL_GET_PMU_EXTON = 11, BBB_SEL_SELF_IDENTIFY = 15, BBB_SEL_GET_RESET_REQUEST = 18, BBB_SEL_COREDUMP_GPIO = 19, BBB_SEL_PMU_TRACE = 20,
	BBB_SEL_SET_MANAGER_STATE = 22, BBB_SEL_GET_MANAGER_STATE = 23, BBB_SEL_GET_BASEBAND_STATE = 26,
	BBB_SEL_SET_BASEBAND_STATE = 27, BBB_SEL_GET_PROPERTY = 28, BBB_SEL_SET_PROPERTY = 29, BBB_SEL_DEBUG_COMMAND = 31,
	BBB_SEL_CLEAR_FREQ_LIST = 32, BBB_SEL_RESET_SPMI = 35, BBB_SEL_GET_COREDUMP_READY = 42, BBB_SEL_CRASH_VIA_SPMI = 43,
	BBB_SEL_SET_BUDGET_POLICY = 49, BBB_SEL_GET_BUDGET_POLICY = 50,
};

struct bbb_control {
	uint64_t manager_state, baseband_state, budget_policy;
	uint64_t property_key[BBB_PROPERTIES], property_value[BBB_PROPERTIES];
	uint32_t properties;
	uint8_t powered, mux, vbus, coredump_gpio;
	uint32_t resets, calls, unsupported, last_unsupported;
	uint64_t unsupported_seen;              /* bit n: selector n (< 64) was answered unsupported */
};

static inline void
bbb_control_init(struct bbb_control *s)
{
	__builtin_memset(s, 0, sizeof(*s));
	s->powered = 1;
}

/* One call: `nin` scalars in, up to `*nout` scalars out (set to the count written). */
static inline int
bbb_control_call(struct bbb_control *s, uint32_t selector, const uint64_t *in, uint32_t nin, uint64_t *out, uint32_t *nout)
{
	uint32_t room = *nout;

	*nout = 0;
	s->calls++;
/*
 * `nin` and `room` are unsigned, so a literal 0 on either side would fold the comparison to
 * "always false" under -Werror=type-limits. Stage the needs in variables first.
 */
#define BBB_NEED(i, o) do { \
	uint32_t bbb_need_in = (uint32_t)(i), bbb_need_out = (uint32_t)(o); \
	if (bbb_need_in > nin || bbb_need_out > room) return BBB_BAD_ARGUMENT; \
} while (0)
#define BBB_OUT(v) (out[(*nout)++] = (uint64_t)(v))
	switch (selector) {
	case BBB_SEL_RESET:
		BBB_NEED(1, 0);
		s->resets++;
		return BBB_OK;
	case BBB_SEL_POWERCYCLE:
		s->resets++;
		s->powered = 1;
		return BBB_OK;
	case BBB_SEL_POWER:
		BBB_NEED(1, 0);
		s->powered = in[0] != 0;
		return BBB_OK;
	case BBB_SEL_MUX:
		BBB_NEED(1, 0);
		s->mux = in[0] != 0;
		return BBB_OK;
	case BBB_SEL_VBUS:
		BBB_NEED(1, 0);
		s->vbus = in[0] != 0;
		return BBB_OK;
	case BBB_SEL_COREDUMP_GPIO:
		BBB_NEED(1, 0);
		s->coredump_gpio = in[0] != 0;
		return BBB_OK;
	case BBB_SEL_CLEAR_FREQ_LIST:
		BBB_NEED(1, 0);
		return BBB_OK;
	case BBB_SEL_SELF_IDENTIFY:
		return BBB_OK;
	case BBB_SEL_GET_RESET:                 /* not held in reset */
	case BBB_SEL_GET_RESET_REQUEST:
	case BBB_SEL_GET_COREDUMP_READY:
		BBB_NEED(0, 1);
		BBB_OUT(0);
		return BBB_OK;
	case BBB_SEL_GET_PMU_EXTON:
		BBB_NEED(0, 1);
		BBB_OUT(s->powered);
		return BBB_OK;
	case BBB_SEL_SET_MANAGER_STATE:
		BBB_NEED(1, 0);
		s->manager_state = in[0];
		return BBB_OK;
	case BBB_SEL_GET_MANAGER_STATE:
		BBB_NEED(0, 1);
		BBB_OUT(s->manager_state);
		return BBB_OK;
	case BBB_SEL_SET_BASEBAND_STATE:
		BBB_NEED(1, 0);
		s->baseband_state = in[0];
		return BBB_OK;
	case BBB_SEL_GET_BASEBAND_STATE:
		BBB_NEED(0, 1);
		BBB_OUT(s->baseband_state);
		return BBB_OK;
	case BBB_SEL_SET_BUDGET_POLICY:
		BBB_NEED(1, 0);
		s->budget_policy = in[0];
		return BBB_OK;
	case BBB_SEL_GET_BUDGET_POLICY:
		BBB_NEED(0, 1);
		BBB_OUT(s->budget_policy);
		return BBB_OK;
	case BBB_SEL_SET_PROPERTY:
		BBB_NEED(2, 0);
		for (uint32_t i = 0; i < s->properties; i++) {
			if (s->property_key[i] == in[0]) {
				s->property_value[i] = in[1];
				return BBB_OK;
			}
		}
		if (s->properties == BBB_PROPERTIES) {
			return BBB_BAD_ARGUMENT;
		}
		s->property_key[s->properties] = in[0];
		s->property_value[s->properties++] = in[1];
		return BBB_OK;
	case BBB_SEL_GET_PROPERTY:
		BBB_NEED(1, 1);
		for (uint32_t i = 0; i < s->properties; i++) {
			if (s->property_key[i] == in[0]) {
				BBB_OUT(s->property_value[i]);
				return BBB_OK;
			}
		}
		BBB_OUT(0);
		return BBB_OK;
	default:
		s->unsupported++;
		s->last_unsupported = selector;
		if (selector < 64) {
			s->unsupported_seen |= 1ull << selector;
		}
		return BBB_UNSUPPORTED;
	}
#undef BBB_NEED
#undef BBB_OUT
}

/*
 * The device tree's /baseband node (made by annibale_bb_start()). Its properties are those of /baseband in the iPhone18,3
 * device tree (DeviceTree.v57ap of 23G90) that describe the modem without naming other nodes: the function-* GPIO and SPMI
 * lines, interrupts and phandles of Apple's board are left out, and so is supports-cpms-via-spmi, since there is no SPMI path
 * to this modem. Values are the device tree's bytes: strings with their terminating zero, cells as little-endian words.
 */
#define BBB_DT_NODE             "baseband"

struct bbb_dt_property {
	const char *name;
	const void *value;
	uint32_t length;
};

static const uint8_t bbb_dt_class[4] = { 3, 0, 0, 0 };
static const uint8_t bbb_dt_imeisv[4] = { 10, 0, 0, 0 };
static const struct bbb_dt_property bbb_dt_baseband[] = {
	{ "name", BBB_DT_NODE, sizeof(BBB_DT_NODE) },
	{ "device_type", "baseband", sizeof("baseband") },
	{ "compatible", "baseband,n41", sizeof("baseband,n41") },
	{ "class", bbb_dt_class, sizeof(bbb_dt_class) },
	{ "imeisv", bbb_dt_imeisv, sizeof(bbb_dt_imeisv) },
};
#define BBB_DT_PROPERTY_COUNT   (sizeof(bbb_dt_baseband) / sizeof(bbb_dt_baseband[0]))

#endif /* ANNIBALE_BB_BOARD_H */
