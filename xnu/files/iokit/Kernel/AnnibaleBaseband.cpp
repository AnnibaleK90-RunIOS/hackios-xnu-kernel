/*
 * AnnibaleBaseband: the IOKit services of Apple's PCIe baseband (AppleBaseband, AppleBasebandPCIControl, one
 * AppleBasebandPCIInterface per channel, the PDP manager and AppleIPAppender) for CommCenter's baseband manager and BBUpdater,
 * over the MPSS that annibale_modem.c starts in this SoC.
 *
 * What each part answers, with its source in iOS 26.6.2 (23G90): bsd/dev/annibale/annibale_bb_board.h (channels, selectors,
 * BHI registers, the board lines) and bsd/dev/annibale/annibale_bb_qmux.h (QMUX on qmux1/qmux2 to QMI over QRTR). The design
 * and its open questions: docs/analysis/2026-11-29-baseband-commcenter.md in the top-level repository.
 *
 * bb=1 publishes the bridge. modem=3 also starts the physical MPSS worker.
 *
 * Threads. User threads (ABM's) only copy data and queue: answers to the host go to a channel's frame queue, requests for the
 * modem to the transmit queue. The modem's worker thread (annibale_modem.c) owns QRTR: it calls annibale_bb_poll() each cycle,
 * which opens and closes the clients' QRTR ports and the shared ports of bbq_mux_service(), puts the bridge's transaction into
 * a request for a shared port and sends what is queued, and the router hands it the modem's messages through bb_qrtr_receive()
 * and bb_qrtr_mux_receive(). One IOLock covers the bridge, the queues and the counters; user memory is copied outside it, and
 * asynchronous reads complete on a thread call.
 *
 * The general QMI trace reports headers and selected protocol fields. Radio diagnostics report only signal values and call state.
 */
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <libkern/c++/OSString.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>

extern "C" {
#include "../../bsd/sys/annibale_qrtr.h"
void annibale_bb_start(void);
void annibale_bb_poll(void);
int annibale_bb_pending(void);
void annibale_bb_modem_reset(void);
void annibale_bb_report(void);
int annibale_bb_sahara_status(char *text, unsigned size);
bool annibale_bb_pdp_is_blocked(uint32_t pdp_idx);
bool annibale_ipa_data_ready(void);
}

#include "../../bsd/dev/annibale/annibale_bb_board.h"
#include "../../bsd/dev/annibale/annibale_bb_qmux.h"
#include "../../bsd/dev/annibale/annibale_bb_activation.h"
#include "../../bsd/dev/annibale/annibale_bb_sahara.h"

#define BB_FRAME_MAX            65536u  /* one read or write: a QMUX frame is at most 65536 bytes */
/* Frames waiting for ABM on one channel. At start-up some fifty clients register and their indications arrive faster than
 * ABM reads; a dropped frame is a lost answer, so the queue is deep. */
#define BB_QUEUE                1024u
#define BB_READS                8u      /* asynchronous reads waiting, per channel */
#define BB_TX                   128u    /* QMI requests waiting for the worker thread */
#define BB_TX_TRIES             40u     /* worker cycles a request may wait for a GLINK intent (25 ms each) */
#define BB_SYNC_READ_SECONDS    30u

namespace {
struct bb_frame {
	uint32_t len;
	uint8_t *data;
	int modem_slot;
	uint64_t generation;
	void *owner;                       /* non-NULL: readable only by this user client */
};
struct bb_read {
	OSAsyncReference64 reference;
	IOMemoryDescriptor *memory;
	uint32_t len;
	void *owner;                       /* the user client that posted it, for cancel on its close */
};
struct bb_channel {
	bb_frame frames[BB_QUEUE];
	uint32_t head, count;
	bb_read reads[BB_READS];
	uint32_t reads_waiting;
	uint64_t read_epoch;
	uint32_t openers;                  /* clients holding the channel open; stock shares it across pci_client and pci_bh */
	uint32_t peak_openers, sync_reads, reads_completed, start_errors;
	uint32_t opens, frames_in, frames_out, dropped, bytes_in, bytes_out;
	uint32_t reads_posted, rd_notopen, rd_badarg, rd_nores, rd_vm, rd_aborted, start_calls;
};
struct bb_tx {
	uint32_t slot, node, port, len, tries;
	uint8_t cid, service;
	int8_t mux;
	uint64_t generation;
	uint8_t *data;
};
}

static IOLock *bb_lock;
static thread_call_t bb_complete_call;
static int bb_published;
static struct bbq_bridge bb_qmux;
static struct bbb_control bb_board;
static struct bbs_dev bb_sahara;                             /* the sahara device side, one channel */
static void bb_sahara_stage_complete(void);                  /* SBL->AMSS when the image transfer completes */
static void bb_enter_sbl(void);                              /* PBL->SBL on the first BHI image push, publish sahara */
static bb_channel bb_ch[BBB_CHANNEL_COUNT];
static bb_tx bb_txq[BB_TX];
static uint32_t bb_tx_head, bb_tx_count, bb_tx_dropped, bb_polls;
static struct annibale_qrtr_port *bb_port[BBQ_MAX_CLIENTS];    /* the worker thread's alone */
static struct annibale_qrtr_port *bb_mux_port[BBQ_MUX_SERVICES]; /* shared ports, the worker thread's too */
static uint8_t bb_out[BB_FRAME_MAX];                           /* answers built under bb_lock */
static uint32_t bb_bsp_answers, bb_bsp_last, bb_private_unsupported;
static uint32_t bb_mux_kept;                                    /* NAS Register Indications rewritten, for the log */
static uint32_t bb_private_seen[64], bb_private_count, bb_trace_lines, bb_images, bb_registers_seen;

/* appender-state-begin */
/*
 * AppleIPAppender state (AnnibaleBasebandClients.inc). Plain storage for the setters; the only field with a
 * consumer is pdp_blocked_mask, read by the BSD IPA path through annibale_bb_pdp_is_blocked().
 */
#define BB_APPENDER_MAX_FLOWS       16u
#define BB_APPENDER_MAX_PDP_UNITS   8u

struct bb_appender_state {
	bool enabled;
	bool lp_throttle_en;
	bool lp_throttle_act;
	int32_t link_quality;
	uint32_t dormancy_interval;
	uint32_t dormancy_param;
	uint32_t flow_ids[BB_APPENDER_MAX_FLOWS];
	uint32_t pdp_blocked_mask;
	bool filter_cb_set;
	OSAsyncReference64 filter_cb_ref;
};

static struct bb_appender_state bb_appender;
/* appender-state-end */

#define BB_TRACE_BUDGET         4000u

/* ------------------------------------------------------------------ logging (bb_lock held) */

/*
 * The last BB_RECENT messages whatever the trace budget, printed when the MPSS stops: what the modem was asked and told in the
 * seconds before an assert, long after the budget is spent (P13 9.22.4).
 */
#define BB_RECENT               128u
static struct bb_recent {
	uint64_t at;
	char dir;
	uint8_t service, type, cid;
	uint16_t message, txn, len;
} bb_recent[BB_RECENT];
static uint32_t bb_recent_next;
/* For the status: modem stops seen, and the last DMS operating mode CommCenter asked for (4 resets the modem) and how often. */
static uint32_t bb_mpss_stops, bb_dms_sets, bb_refused;
static int bb_dms_mode = -1;
static uint32_t bb_radio_diag_arg;

static void
bb_recent_dump(void)
{
	uint64_t now = mach_absolute_time(), ns = 0;

	for (uint32_t i = 0; i < BB_RECENT; i++) {
		const struct bb_recent *e = &bb_recent[(bb_recent_next + i) % BB_RECENT];
		if (e->at == 0) {
			continue;
		}
		absolutetime_to_nanoseconds(now - e->at, &ns);
		IOLog("annibale-bb: before the stop: -%llu ms %c svc 0x%x cid %u type %u msg 0x%x txn %u len %u\n",
		    (unsigned long long)(ns / 1000000u), e->dir, e->service, e->cid, e->type, e->message, e->txn, e->len);
	}
	memset(bb_recent, 0, sizeof(bb_recent));
}

#include "AnnibaleBasebandRadio.inc"

/* The header of one QMI message: service, type, message, transaction, length, and the QMI error of a response. */
static void
bb_trace(const char *dir, uint32_t channel, uint32_t service, uint32_t cid, const uint8_t *sdu, uint32_t n)
{
	uint32_t error = 0, vlen = 0;
	const uint8_t *v;

	if (service == 0 || n < BBQ_SDU_HDR) {
		return;
	}
	bb_recent[bb_recent_next] = { mach_absolute_time(), dir[0] == 'h' ? 'h' : dir[5] == '-' ? 't' : 'm', (uint8_t)service, sdu[0],
		                      (uint8_t)cid, (uint16_t)bbq_rd16(sdu + 3), (uint16_t)bbq_rd16(sdu + 1), (uint16_t)n };
	bb_recent_next = (bb_recent_next + 1) % BB_RECENT;
	if (bb_radio_diag_arg == 1u && strcmp(dir, "modem") == 0) {
		bb_radio_diag(channel, service, cid, sdu, n);
	}
	/*
	 * Whole, whatever the budget: CommCenter's NAS Set System Selection Preference (0x33) and UIM Change Provisioning Session
	 * (0x38) with the modem's answers, the requests that decide registration after a card refresh (P13 9.22.5).
	 */
	static uint32_t dumps;
	uint32_t msg = bbq_rd16(sdu + 3);
	if (((service == 0x03u && msg == 0x33u) || (service == 0x0bu && msg == 0x38u)) && strcmp(dir, "modem-tx") != 0 && dumps++ < 48u) {
		char hex[3 * 40 + 1];
		uint32_t k;
		for (k = 0; k < n - BBQ_SDU_HDR && k < 40u; k++) {
			snprintf(hex + 3 * k, 4, " %02x", sdu[BBQ_SDU_HDR + k]);
		}
		hex[3 * k] = 0;
		IOLog("annibale-bb: %s svc 0x%x msg 0x%x cid %u type %u txn %u:%s\n", dir, service, msg, cid, sdu[0], bbq_rd16(sdu + 1), hex);
	}
	if (service == 0x02u && dir[0] == 'h' && sdu[0] == BBQ_REQUEST && bbq_rd16(sdu + 3) == 0x2eu &&
	    (v = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, 0x01, &vlen)) != NULL && vlen >= 1u) {
		bb_dms_mode = v[0];
		bb_dms_sets++;
	}
	if (bb_trace_lines >= BB_TRACE_BUDGET) {
		return;
	}
	bb_trace_lines++;
	if (sdu[0] == BBQ_RESPONSE && (v = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, 0x02, &vlen)) != NULL && vlen == 4u) {
		error = bbq_rd16(v + 2);
	}
	/* `mode`: the DMS operating mode, set (0x2e) and get (0x2d) in TLV 0x01, the event report (0x01) in TLV 0x14. */
	int mode = -1;
	uint32_t message = bbq_rd16(sdu + 3);
	if (service == 0x02u && (message == 0x2eu || message == 0x2du || (message == 0x01u && sdu[0] == BBQ_INDICATION)) &&
	    (v = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, message == 0x01u ? 0x14 : 0x01, &vlen)) != NULL && vlen >= 1u) {
		mode = v[0];
	}
	/* NAS Set System Selection Preference (0x33): the RAT mask of TLV 0x11 (bit 4 LTE, bit 6 NR5G). */
	if (service == 0x03u && message == 0x33u && sdu[0] == BBQ_REQUEST &&
	    (v = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, 0x11, &vlen)) != NULL && vlen >= 2u) {
		mode = (int)bbq_rd16(v);
	}
	IOLog("annibale-bb: qmi %s ch %u svc 0x%x cid %u type %u msg 0x%x txn %u len %u err 0x%x mode %d\n", dir, channel, service,
	    cid, sdu[0], message, bbq_rd16(sdu + 1), n, error, mode);
}

/* ------------------------------------------------------------------ frame queues (bb_lock held) */

static void
bb_push(uint32_t channel, const uint8_t *data, uint32_t len, int modem_slot = -1, void *owner = NULL)
{
	bb_channel *c = &bb_ch[channel];
	uint8_t *copy = len != 0 && len <= BB_FRAME_MAX ? static_cast<uint8_t *>(IOMallocData(len)) : NULL;

	if (copy == NULL || c->count == BB_QUEUE) {
		if (copy != NULL) {
			IOFreeData(copy, len);
		}
		if (c->dropped++ < 32u) {
			IOLog("annibale-bb: %s: frame for the host dropped (%s, %u queued, %u bytes)\n", bbb_channels[channel].name,
			    copy != NULL ? "queue full" : "no memory", c->count, len);
		}
		return;
	}
	memcpy(copy, data, len);
	uint64_t generation = modem_slot >= 0 ? bb_qmux.client[modem_slot].generation : 0;
	c->frames[(c->head + c->count++) % BB_QUEUE] = { len, copy, modem_slot, generation, owner };
	c->frames_out++;
	c->bytes_out += len;
	IOLockWakeup(bb_lock, c, false);
	if (c->reads_waiting != 0) {
		thread_call_enter(bb_complete_call);
	}
}

static bb_frame
bb_pop(uint32_t channel)
{
	bb_channel *c = &bb_ch[channel];
	bb_frame f{};

	if (c->count != 0) {
		f = c->frames[c->head];
		c->head = (c->head + 1) % BB_QUEUE;
		c->count--;
	}
	return f;
}

static bool
bb_frame_current(const bb_frame &f)
{
	return f.modem_slot < 0 || bbq_queued_client_current(&bb_qmux, (unsigned)f.modem_slot, f.generation);
}

static bool
bb_frame_matches(const bb_frame &f, void *owner)
{
	return f.owner == NULL || f.owner == owner;
}

static bool
bb_frame_ready(uint32_t channel, void *owner = NULL)
{
	bb_channel *c = &bb_ch[channel];

	for (uint32_t i = 0; i < c->count;) {
		bb_frame &f = c->frames[(c->head + i) % BB_QUEUE];
		if (!bb_frame_current(f)) {
			IOFreeData(f.data, f.len);
			for (uint32_t j = i + 1; j < c->count; j++) {
				c->frames[(c->head + j - 1u) % BB_QUEUE] = c->frames[(c->head + j) % BB_QUEUE];
			}
			c->count--;
			c->frames[(c->head + c->count) % BB_QUEUE] = {};
			c->dropped++;
			continue;
		}
		if (bb_frame_matches(f, owner)) {
			return true;
		}
		i++;
	}
	return false;
}

static bb_frame
bb_take_frame(uint32_t channel, void *owner)
{
	bb_channel *c = &bb_ch[channel];
	bb_frame f{};

	for (uint32_t i = 0; i < c->count;) {
		uint32_t at = (c->head + i) % BB_QUEUE;
		if (!bb_frame_current(c->frames[at])) {
			IOFreeData(c->frames[at].data, c->frames[at].len);
			for (uint32_t j = i + 1; j < c->count; j++) {
				c->frames[(c->head + j - 1u) % BB_QUEUE] = c->frames[(c->head + j) % BB_QUEUE];
			}
			c->count--;
			c->frames[(c->head + c->count) % BB_QUEUE] = {};
			c->dropped++;
			continue;
		}
		if (!bb_frame_matches(c->frames[at], owner)) {
			i++;
			continue;
		}
		f = c->frames[at];
		for (uint32_t j = i + 1; j < c->count; j++) {
			c->frames[(c->head + j - 1u) % BB_QUEUE] = c->frames[(c->head + j) % BB_QUEUE];
		}
		c->count--;
		c->frames[(c->head + c->count) % BB_QUEUE] = {};
		return f;
	}
	return f;
}

static uint32_t
bb_qmux_channel(uint32_t qmux)
{
	return qmux == 0 ? BBB_QMUX1 : BBB_QMUX2;
}

/* ------------------------------------------------------------------ QMUX from the host (bb_lock held) */

static uint64_t
bb_find_server(void *context, uint32_t service, uint32_t *node, uint32_t *port)
{
	(void)context;
	return annibale_qrtr_mpss_server_find(service, node, port);
}

static uint64_t
bb_find_loc(void *context, uint32_t service, uint32_t *node, uint32_t *port)
{
	(void)context;
	return service == BBQ_SERVICE_LOC ? annibale_qrtr_mpss_server_find(service, node, port) : 0u;
}

static void
bb_queue_tx(const struct bbq_result &r, const uint8_t *sdu)
{
	uint8_t *copy = static_cast<uint8_t *>(IOMallocData(r.len));

	if (copy == NULL || bb_tx_count == BB_TX) {
		if (copy != NULL) {
			IOFreeData(copy, r.len);
		}
		bb_tx_dropped++;
		return;
	}
	memcpy(copy, sdu, r.len);
	bb_txq[(bb_tx_head + bb_tx_count++) % BB_TX] = {
		(uint32_t)r.slot, r.node, r.port, r.len, 0, r.cid, r.service,
		(int8_t)bbq_mux_client_index(&bb_qmux.client[r.slot]), bb_qmux.client[r.slot].generation, copy,
	};
}

#include "AnnibaleBasebandPolicy.inc"
#include "AnnibaleBasebandPds.inc"

/* Apple's other private messages: each (service, message) is logged once and answered unsupported. */
static void
bb_private(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu)
{
	uint32_t key = (uint32_t)r.service << 16 | r.message, n;
	bool seen = false;

	if (bb_bsp(channel, r, sdu)) {
		return;
	}
	/* Apple private AUDIO (0xe1) NotifyIpVersion (0x0038): AVCRTPStackController treats non-zero as RTPManager::stackError. */
	if (r.service == 0xe1u && r.message == 0x0038u) {
		n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), r.message, r.service, r.cid, 0u, NULL, 0, bb_out, sizeof(bb_out));
		if (n != 0) {
			bb_push(channel, bb_out, n);
		}
		return;
	}
	bb_private_unsupported++;
	for (uint32_t i = 0; i < bb_private_count && !seen; i++) {
		seen = bb_private_seen[i] == key;
	}
	if (!seen) {
		if (bb_private_count < 64u) {
			bb_private_seen[bb_private_count++] = key;
		}
		IOLog("annibale-bb: private service 0x%x message 0x%x (%u bytes) answered not supported\n", r.service, r.message, r.len);
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), r.message, r.service, r.cid, BBQ_ERR_NOT_SUPPORTED, NULL, 0,
	    bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
}

static void
bb_host_qmux(uint32_t channel, const uint8_t *data, uint32_t len, void *owner = NULL)
{
	uint32_t qmux = channel == BBB_QMUX1 ? 0u : 1u;
	struct bbq_result r;

	if (len >= BBQ_HDR && data[4] == 0 && data[0] == BBQ_IF_TYPE && bbq_rd16(data + 1) + 1u == len &&
	    len >= BBQ_HDR + BBQ_CTL_HDR && data[BBQ_HDR] == BBQ_REQUEST && bbq_rd16(data + BBQ_HDR + 2) == BBQ_CTL_RELEASE_CLIENT_ID) {
		uint32_t vl = 0;
		const uint8_t *v = bbq_tlv(data + BBQ_HDR + BBQ_CTL_HDR, bbq_rd16(data + BBQ_HDR + 4), 0x01, &vl);
		if (v != NULL && vl >= 2u) {
			int slot = bbq_find_client(&bb_qmux, qmux, v[0], v[1]);
			if (slot >= 0 && bb_qmux.client[slot].pds_proxy && bb_qmux.client[slot].owner != (uint64_t)(uintptr_t)owner) {
				bb_qmux.dropped++;
				return;
			}
		}
	}
	r = bbq_host(&bb_qmux, qmux, data, len, bb_out, sizeof(bb_out));

	if (len >= BBQ_HDR) {
		bb_trace("host", qmux + 1u, data[4], data[5], data + BBQ_HDR, len - BBQ_HDR);
	}
	switch (r.action) {
	case BBQ_REPLY:
		if (data[4] == 0 && r.slot >= 0 && r.slot < (int)BBQ_MAX_CLIENTS && bb_qmux.client[r.slot].pds_proxy) {
			bb_qmux.client[r.slot].owner = (uint64_t)(uintptr_t)owner;
			bb_qmux.client[r.slot].pds_service = 1;
		}
		if (data[4] == 0 && bb_trace_lines < BB_TRACE_BUDGET) {
			bb_trace_lines++;
			IOLog("annibale-bb: ctl ch %u msg 0x%x service 0x%x cid %u slot %d\n", qmux + 1u, r.message, r.service, r.cid, r.slot);
		}
		if (data[4] != 0 && bb_refused++ < 64u) {
			IOLog("annibale-bb: svc 0x%x msg 0x%x from cid %u answered locally\n", r.service, r.message, r.cid);
		}
		bb_push(channel, bb_out, r.len, -1, owner);
		break;
	case BBQ_FORWARD:
		if (bb_pdc_local(channel, r, data + BBQ_HDR) || bb_coex_local(channel, r, data + BBQ_HDR) ||
		    bb_nas_sub_local(channel, r, data + BBQ_HDR)) {
			break;
		}
		bb_sim_request(qmux, r, data + BBQ_HDR);
		bb_queue_tx(r, (r.rewritten ? bb_out : data) + BBQ_HDR);
		break;
	case BBQ_PRIVATE:
		bb_private(channel, r, data + BBQ_HDR);
		break;
	case BBQ_PDS:
		if (bb_pds_request(channel, r, data + BBQ_HDR, (uint64_t)(uintptr_t)owner) == BB_PDS_REJECT) {
			bb_qmux.dropped++;
		}
		break;
	case BBQ_DROP:
		break;
	}
}

/* The sahara device side: on the first open of an exchange, reset and queue Hello; the host's first posted read completes with it (bb_lock held). */
static void
bb_sahara_open(uint32_t channel)
{
	if (channel != BBB_SAHARA) {
		return;
	}
	/* BBUpdater can reopen after abandoning a transfer with a reply still queued. */
	while (bb_ch[channel].count != 0) {
		bb_frame stale = bb_pop(channel);
		IOFreeData(stale.data, stale.len);
	}
	bbs_init(&bb_sahara);
	uint32_t n = bbs_hello(bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
		bb_sahara.state = BBS_WAIT_HELLO_RESP;
	}
}

/* One write from the host on a channel, after its bytes were copied in. */
static bool
bb_host_write(uint32_t channel, const uint8_t *data, uint32_t len, void *owner)
{
	bb_channel *c = &bb_ch[channel];
	bool completed = false;

	c->frames_in++;
	c->bytes_in += len;
	if (channel == BBB_QMUX1 || channel == BBB_QMUX2) {
		bb_host_qmux(channel, data, len, owner);
		return false;
	}
	if (channel == BBB_SAHARA) {
		enum bbs_state previous = bb_sahara.state;
		struct bbs_result r = bbs_host_write(&bb_sahara, data, len, bb_out, sizeof(bb_out));
		if (r.action == BBS_SEND) {
			bb_push(channel, bb_out, r.len);
		}
		completed = previous != BBS_COMPLETE && bb_sahara.state == BBS_COMPLETE;
	}
	/* The other channels have no device side yet. SAHARA packets start with command and length words; their first writes are logged. */
	if (c->frames_in <= 16u) {
		IOLog("annibale-bb: %s write %u: %u bytes, words 0x%x 0x%x\n", bbb_channels[channel].name, c->frames_in, len,
		    len >= 4 ? (uint32_t)(data[0] | data[1] << 8 | data[2] << 16 | (uint32_t)data[3] << 24) : 0u,
		    len >= 8 ? (uint32_t)(data[4] | data[5] << 8 | data[6] << 16 | (uint32_t)data[7] << 24) : 0u);
	}
	return completed;
}

/* The user client that owns a local service is going away (bb_lock held). */
static void
bb_owner_closed(uint32_t channel, void *owner)
{
	bb_channel *c = &bb_ch[channel];

	for (uint32_t i = 0; i < c->count;) {
		uint32_t at = (c->head + i) % BB_QUEUE;
		if (c->frames[at].owner != owner) {
			i++;
			continue;
		}
		IOFreeData(c->frames[at].data, c->frames[at].len);
		for (uint32_t j = i + 1; j < c->count; j++) {
			c->frames[(c->head + j - 1u) % BB_QUEUE] = c->frames[(c->head + j) % BB_QUEUE];
		}
		c->count--;
		c->frames[(c->head + c->count) % BB_QUEUE] = {};
	}
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		struct bbq_client *client = &bb_qmux.client[i];
		if (client->state == BBQ_OPEN && client->pds_proxy && client->channel == channel &&
		    client->owner == (uint64_t)(uintptr_t)owner) {
			bbq_release(&bb_qmux, i);
		}
	}
}

static int bb_wds_format_status(void);
static void bb_wds_reconcile(const struct bbq_result *r, const uint8_t *sdu, uint32_t n);
static void bb_wds_modem_reset(void);

/* ------------------------------------------------------------------ the modem side (the worker thread) */

static void bb_wds_format_step(void);

static void
bb_qrtr_receive(void *context, uint32_t node, uint32_t port, const void *data, size_t length)
{
	unsigned slot = (unsigned)((uintptr_t)context - 1u);
	const uint8_t *sdu = static_cast<const uint8_t *>(data);
	struct bbq_result r;

	if (length > BB_FRAME_MAX - BBQ_HDR || bb_lock == NULL) {
		return;
	}
	IOLockLock(bb_lock);
	r = bbq_modem(&bb_qmux, slot, node, port, sdu, (uint32_t)length, bb_out, sizeof(bb_out));
	if (r.action == BBQ_REPLY && length >= BBQ_SDU_HDR && sdu[0] == BBQ_RESPONSE && bb_pending_answered(r.slot, bbq_rd16(sdu + 1))) {
		r.action = BBQ_DROP;
	}
	if (r.action == BBQ_REPLY) {
		if (bb_wds_selftest_arg && r.service == BBQ_SERVICE_WDS && sdu[0] == BBQ_RESPONSE &&
		    bbq_rd16(sdu + 3) == BBQ_WDS_START_NETWORK) {
			uint32_t result = 0, error = 0;
			int valid = bbq_wds_result(sdu, (uint32_t)length, &result, &error);
			IOLog("annibale-bb: WDS Start reply cid=%u txn=%u valid=%d result=%u error=%u events=%#x\n",
			    r.cid, bbq_rd16(sdu + 1), valid, result, error, r.wds_event);
		}
		bb_trace("modem", r.channel + 1u, r.service, r.cid, sdu, (uint32_t)length);
		bb_push(bb_qmux_channel(r.channel), bb_out, r.len, r.slot);
		bb_sim_answer(r, sdu, (uint32_t)length);
	}
	IOLockUnlock(bb_lock);
	if (r.wds_event != 0) {
		bb_wds_reconcile(&r, sdu, (uint32_t)length);
	}
}

/*
 * A message on the shared port of table entry `context` - 1: a response for the client that asked, an indication for all.
 * An indication is traced once, under its first client: one line per copy would spend the trace budget some 19 times faster.
 */
static void
bb_qrtr_mux_receive(void *context, uint32_t node, uint32_t port, const void *data, size_t length)
{
	unsigned m = (unsigned)((uintptr_t)context - 1u);
	const uint8_t *sdu = static_cast<const uint8_t *>(data);

	if (length > BB_FRAME_MAX - BBQ_HDR || bb_lock == NULL) {
		return;
	}
	IOLockLock(bb_lock);
	for (unsigned next = 0, copies = 0;; copies++) {
		struct bbq_result r = bbq_mux_modem(&bb_qmux, m, node, port, sdu, (uint32_t)length, &next, bb_out, sizeof(bb_out));
		if (r.action != BBQ_REPLY) {
			break;
		}
		if (bb_out[BBQ_HDR] == BBQ_RESPONSE && bb_pending_answered(r.slot, bbq_rd16(bb_out + BBQ_HDR + 1))) {
			continue;
		}
		if (copies == 0) {
			bb_trace("modem", r.channel + 1u, r.service, r.cid, bb_out + BBQ_HDR, r.len - BBQ_HDR);
			if (r.service == BBQ_SERVICE_NAS) {
				bb_nas_serving(bbq_mux_sub(m), r.slot, sdu, (uint32_t)length);
			}
		}
		bb_push(bb_qmux_channel(r.channel), bb_out, r.len, r.slot);
	}
	IOLockUnlock(bb_lock);
}

/* Clients whose server has gone are revoked (bb_lock held). */
static void
bb_check_servers(void)
{
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		const struct bbq_client *c = &bb_qmux.client[i];
		struct bbq_result r = bbq_revoke_stale(&bb_qmux, i, bb_out, sizeof(bb_out));
		if (r.action == BBQ_REPLY) {
			IOLog("annibale-bb: client %u revoked after service 0x%x at %u:%u changed\n",
			    r.cid, c->service, c->node, c->port);
			bb_push(bb_qmux_channel(r.channel), bb_out, r.len);
		}
	}
}

int
annibale_bb_pending(void)
{
	int pending;

	if (!bb_published) {
		return 0;
	}
	IOLockLock(bb_lock);
	pending = bb_tx_count != 0 || bbq_next_closing(&bb_qmux) >= 0;
	IOLockUnlock(bb_lock);
	return pending;
}

void
annibale_bb_poll(void)
{
	if (!bb_published) {
		return;
	}
	/* Released clients: their ports are closed (the router sends DEL_CLIENT), then the slot is free. */
	for (;;) {
		struct annibale_qrtr_port *port;
		int slot;

		IOLockLock(bb_lock);
		slot = bbq_next_closing(&bb_qmux);
		port = slot >= 0 ? bb_port[slot] : NULL;
		if (slot >= 0) {
			bb_port[slot] = NULL;
		}
		IOLockUnlock(bb_lock);
		if (slot < 0) {
			break;
		}
		if (port != NULL) {
			annibale_qrtr.close(port);
		}
		IOLockLock(bb_lock);
		bbq_slot_free(&bb_qmux, (unsigned)slot);
		IOLockUnlock(bb_lock);
	}
	/* Shared ports: closed once their service has no open client, or after the MPSS restarted; the next request opens one. */
	for (unsigned m = 0; m < BBQ_MUX_SERVICES; m++) {
		struct annibale_qrtr_port *port = NULL;

		IOLockLock(bb_lock);
		if (bb_mux_port[m] == NULL || bbq_mux_idle(&bb_qmux, m)) {
			port = bb_mux_port[m];
			bb_mux_port[m] = NULL;
			bbq_mux_closed(&bb_qmux, m);
		}
		IOLockUnlock(bb_lock);
		if (port != NULL) {
			annibale_qrtr.close(port);
		}
	}
	/* Requests for the modem, in order; one that the link cannot take now waits at the head for the next cycle. */
	for (;;) {
		struct annibale_qrtr_port *port = NULL;
		struct bb_pending *pending = NULL;
		uint32_t txn = 0, mux_txn = 0;
		int error, mux;
		bool live;
		bb_tx tx;

		IOLockLock(bb_lock);
		if (bb_tx_count == 0) {
			IOLockUnlock(bb_lock);
			break;
		}
		tx = bb_txq[bb_tx_head];
		live = bbq_queued_client_current(&bb_qmux, tx.slot, tx.generation);
		mux = tx.mux;
		port = !live ? NULL : mux >= 0 ? bb_mux_port[mux] : bb_port[tx.slot];
		IOLockUnlock(bb_lock);
		if (live && port == NULL) {
			port = mux >= 0 ? annibale_qrtr.open(bb_qrtr_mux_receive, NULL, (void *)(uintptr_t)(mux + 1)) :
			    annibale_qrtr.open(bb_qrtr_receive, NULL, (void *)(uintptr_t)(tx.slot + 1u));
			IOLockLock(bb_lock);
			if (mux >= 0) {
				bb_mux_port[mux] = port;
			} else {
				bb_port[tx.slot] = port;
			}
			IOLockUnlock(bb_lock);
		}
		if (live && port != NULL && tx.service == BBQ_SERVICE_WDS &&
		    bbq_rd16(tx.data + 3) == BBQ_WDS_BIND_MUX) {
			IOLockLock(bb_lock);
			int status = bb_wds_format_status();
			if (status == EINPROGRESS) {
				IOLockUnlock(bb_lock);
				break;
			}
			if (status != 0 && bbq_queued_client_current(&bb_qmux, tx.slot, tx.generation)) {
				struct bbq_client *c = &bb_qmux.client[tx.slot];
				uint32_t txn = bbq_rd16(tx.data + 1);
				if (c->wds_bind_txn == txn) {
					c->wds_bind_pending = 0;
				}
				uint32_t n = bbq_service_message(BBQ_RESPONSE, txn, BBQ_WDS_BIND_MUX, tx.service,
				    tx.cid, BBQ_ERR_INTERNAL, NULL, 0, bb_out, sizeof(bb_out));
				if (n) {
					bb_push(bb_qmux_channel(c->channel), bb_out, n, tx.slot);
				}
				IOLog("annibale-bb: local Bind failure cid=%u txn=%u: format not verified\n", tx.cid, txn);
			}
			live = status == 0 && bbq_queued_client_current(&bb_qmux, tx.slot, tx.generation);
			IOLockUnlock(bb_lock);
		}
		if (live && port != NULL && tx.service == BBQ_SERVICE_WDS &&
		    bbq_rd16(tx.data + 3) == BBQ_WDS_START_NETWORK && !annibale_ipa_data_ready()) {
			IOLockLock(bb_lock);
			if (bbq_queued_client_current(&bb_qmux, tx.slot, tx.generation)) {
				struct bbq_client *c = &bb_qmux.client[tx.slot];
				uint32_t start_txn = bbq_rd16(tx.data + 1);
				if (c->wds_start_txn == start_txn) {
					c->wds_start_pending = 0;
				}
				uint32_t n = bbq_service_message(BBQ_RESPONSE, start_txn, BBQ_WDS_START_NETWORK, tx.service,
				    tx.cid, BBQ_ERR_INTERNAL, NULL, 0, bb_out, sizeof(bb_out));
				if (n) {
					bb_push(bb_qmux_channel(c->channel), bb_out, n, tx.slot);
				}
				IOLog("annibale-bb: local Start failure cid=%u txn=%u: IPA not ready\n", tx.cid, start_txn);
			}
			live = false;
			IOLockUnlock(bb_lock);
		}
		if (live && port != NULL) {
			IOLockLock(bb_lock);
			if (bb_wds_selftest_arg && tx.service == BBQ_SERVICE_WDS && bbq_rd16(tx.data + 3) == BBQ_WDS_START_NETWORK) {
				uint32_t len = 0;
				const uint8_t *profile = bbq_tlv(tx.data + BBQ_SDU_HDR, tx.len - BBQ_SDU_HDR, 0x31, &len);
				IOLog("annibale-bb: WDS Start request cid=%u txn=%u mux=%u profile=%u known=%u reg=%u ps=%u rat=%u\n",
				    tx.cid, bbq_rd16(tx.data + 1), bb_qmux.client[tx.slot].wds_mux_id,
				    profile && len == 1 ? profile[0] : 0, bb_serving[0].known, bb_serving[0].reg,
				    bb_serving[0].ps, bb_serving[0].rat);
			}
			pending = bb_pending_add(tx);
			IOLockUnlock(bb_lock);
		}
		if (live && port != NULL && mux >= 0) {
			/* The bridge's transaction goes out in place of the client's, which is put back after the send. */
			txn = bbq_rd16(tx.data + 1);
			IOLockLock(bb_lock);
			mux_txn = bbq_mux_track_port(&bb_qmux, (unsigned)mux, tx.slot, tx.generation, txn);
			IOLockUnlock(bb_lock);
			live = mux_txn != 0;
			if (live) {
				bbq_wr16(tx.data + 1, mux_txn);
				uint32_t kept = bbq_mux_keep_indications(tx.service, tx.data, tx.len);
				if (kept != 0 && bb_mux_kept++ < 16u) {
					IOLog("annibale-bb: NAS Register Indications from cid %u: %u kept on for the shared port\n", tx.cid, kept);
				}
			}
		}
		error = !live ? 0 : port == NULL ? ENOSPC : annibale_qrtr.send(port, tx.node, tx.port, tx.data, tx.len);
		IOLockLock(bb_lock);
		if (mux_txn != 0) {
			bbq_wr16(tx.data + 1, txn);
			if (error != 0) {
				bbq_mux_untrack(&bb_qmux, (unsigned)mux, mux_txn);
			}
		}
		if (pending != NULL && (error != 0 || !live)) {
			pending->generation = 0;
		}
		if (error != 0 && error != ENOSPC && ++bb_txq[bb_tx_head].tries < BB_TX_TRIES) {
			IOLockUnlock(bb_lock);
			break;
		}
		if (error != 0) {
			bb_tx_dropped++;
			IOLog("annibale-bb: request svc 0x%x for %u:%u not sent (error %d)\n", tx.service, tx.node, tx.port, error);
		} else if (live) {
			bb_trace("modem-tx", bb_qmux.client[tx.slot].channel + 1u, tx.service, tx.cid, tx.data, tx.len);
		}
		bb_tx_head = (bb_tx_head + 1) % BB_TX;
		bb_tx_count--;
		IOLockUnlock(bb_lock);
		IOFreeData(tx.data, tx.len);
	}
	bb_usage_poll();
	IOLockLock(bb_lock);
	if ((++bb_polls & 7u) == 0) {
		bb_check_servers();
	}
	bb_pending_expire();
	IOLockUnlock(bb_lock);
	bb_wds_format_step();
	bb_pds_reconcile_modem();
}

/* The MPSS has stopped or restarted: every client is released and ABM is told with CTL Sync on both channels. */
void
annibale_bb_modem_reset(void)
{
	uint32_t n;

	if (!bb_published) {
		return;
	}
	IOLockLock(bb_lock);
	/* CommCenter registers again after the Sync; the card's ICCID and IMSI are kept. */
	bb_act.registered = false;
	memset(bb_sim_reads, 0, sizeof(bb_sim_reads));
	memset(bb_pending, 0, sizeof(bb_pending));
	memset(bb_serving, 0, sizeof(bb_serving));
	bb_appender.pdp_blocked_mask = 0;
	for (unsigned sub = 0; sub < BBQ_NAS_SUBS; sub++) {
		bb_usage[sub].want = false;
		bb_usage[sub].close = true;
	}
	bb_mpss_stops++;
	bb_recent_dump();
	n = bbq_restart(&bb_qmux, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(BBB_QMUX1, bb_out, n);
		bb_push(BBB_QMUX2, bb_out, n);
	}
	IOLockUnlock(bb_lock);
	bb_wds_modem_reset();
	IOLog("annibale-bb: modem restarted, QMUX clients released\n");
}

void
annibale_bb_report(void)
{
	uint32_t clients = 0;

	if (!bb_published) {
		return;
	}
	IOLockLock(bb_lock);
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		clients += bb_qmux.client[i].state == BBQ_OPEN;
	}
	IOLog("annibale-bb: %u clients, dropped %u/%u, ctl accepted %u (last 0x%x), private %u, board calls %u (%u unsupported, last %u, "
	    "selectors 0x%llx), images %u\n", clients, bb_qmux.dropped, bb_tx_dropped, bb_qmux.ctl_accepted, bb_qmux.last_ctl,
	    bb_qmux.private_requests, bb_board.calls, bb_board.unsupported, bb_board.last_unsupported,
	    (unsigned long long)bb_board.unsupported_seen, bb_images);
	for (unsigned c = 0; c < BBB_CHANNEL_COUNT; c++) {
		const bb_channel *ch = &bb_ch[c];
		if (ch->opens != 0) {
			IOLog("annibale-bb: %s: opens %u, openers %u, in %u/%u B, out %u/%u B, dropped %u, queued %u, reads %u\n", bbb_channels[c].name,
			    ch->opens, ch->openers, ch->frames_in, ch->bytes_in, ch->frames_out, ch->bytes_out, ch->dropped, ch->count, ch->reads_waiting);
			IOLog("annibale-bb: %s: read posted %u, rej notopen %u badarg %u nores %u vm %u aborted %u, start %u\n", bbb_channels[c].name,
			    ch->reads_posted, ch->rd_notopen, ch->rd_badarg, ch->rd_nores, ch->rd_vm, ch->rd_aborted, ch->start_calls);
		}
	}
	for (unsigned m = 0; m < BBQ_MUX_SERVICES; m++) {
		const struct bbq_mux *x = &bb_qmux.mux[m];
		clients = 0;
		for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
			clients += bb_qmux.client[i].state == BBQ_OPEN && bbq_mux_client_index(&bb_qmux.client[i]) == (int)m;
		}
		IOLog("annibale-bb: shared port svc 0x%x sub %u %s: %u clients, in flight %u, answered %u, indications %u, dropped %u, "
		    "given up %u\n", bbq_mux_service(m), bbq_mux_sub(m), bb_mux_port[m] != NULL ? "open" : "closed", clients, x->waiting,
		    x->answered, x->indications, x->dropped, x->evicted);
	}
	IOLockUnlock(bb_lock);
}

/* ------------------------------------------------------------------ asynchronous completions */

/* IOUserClient::sendAsyncResult64 is a protected static; the user client classes forward to it through this one. */
class AnnibaleBBAsync : public IOUserClient
{
	OSDeclareDefaultStructors(AnnibaleBBAsync);
public:
	static IOReturn
	send(OSAsyncReference64 reference, IOReturn result, io_user_reference_t *args, UInt32 count)
	{
		return sendAsyncResult64(reference, result, args, count);
	}
};
OSDefineMetaClassAndStructors(AnnibaleBBAsync, IOUserClient);

static void
bb_copy_reference(OSAsyncReference64 to, const IOExternalMethodArguments *args)
{
	uint32_t n = args->asyncReferenceCount < kOSAsyncRef64Count ? args->asyncReferenceCount : kOSAsyncRef64Count;

	memset(to, 0, sizeof(OSAsyncReference64));
	memcpy(to, args->asyncReference, n * sizeof(io_user_reference_t));
}

static bool
bb_is_async(const IOExternalMethodArguments *args)
{
	return args->asyncWakePort != MACH_PORT_NULL && args->asyncReference != NULL;
}

static IOReturn
bb_reply(const IOExternalMethodArguments *args, IOReturn result, uint32_t count, uint64_t a = 0, uint64_t b = 0)
{
	io_user_reference_t values[2] = { a, b };
	OSAsyncReference64 reference;

	bb_copy_reference(reference, args);
	return AnnibaleBBAsync::send(reference, result, values, count);
}

static bool
bb_finish_read(bb_read *read, IOReturn result, const uint8_t *data, uint32_t len)
{
	io_user_reference_t args[1] = { 0 };

	if (data != NULL && read->memory != NULL) {
		uint32_t n = len < read->len ? len : read->len;
		args[0] = read->memory->writeBytes(0, data, n);
		if (len > read->len) {
			result = kIOReturnOverrun;
		}
	}
	if (read->memory != NULL) {
		read->memory->complete();
		read->memory->release();
		read->memory = NULL;
	}
	IOReturn sent = AnnibaleBBAsync::send(read->reference, result, args, 1);
	/* The accepted read still owns the wake-port right after sending its completion. */
	IOUserClient::releaseAsyncReference64(read->reference);
	return sent == kIOReturnSuccess && result == kIOReturnSuccess && args[0] == len;
}

static void
bb_complete(thread_call_param_t, thread_call_param_t)
{
	for (;;) {
		bb_read read;
		bb_frame frame{};
		bb_channel *channel = NULL;

		IOLockLock(bb_lock);
		for (uint32_t c = 0; c < BBB_CHANNEL_COUNT; c++) {
			bb_channel *ch = &bb_ch[c];
			if (ch->reads_waiting == 0) {
				continue;
			}
			for (uint32_t r = 0; r < ch->reads_waiting; r++) {
				if (!bb_frame_ready(c, ch->reads[r].owner)) {
					continue;
				}
				read = ch->reads[r];
				memmove(&ch->reads[r], &ch->reads[r + 1], (ch->reads_waiting - r - 1) * sizeof(ch->reads[0]));
				ch->reads_waiting--;
				frame = bb_take_frame(c, read.owner);
				channel = ch;
				break;
			}
			if (channel != NULL) {
				break;
			}
		}
		IOLockUnlock(bb_lock);
		if (channel == NULL) {
			return;
		}
		if (bb_finish_read(&read, kIOReturnSuccess, frame.data, frame.len) && channel == &bb_ch[BBB_SAHARA]) {
			IOLockLock(bb_lock);
			channel->reads_completed++;
			IOLockUnlock(bb_lock);
		}
		IOFreeData(frame.data, frame.len);
	}
}

/* Detach the waiting reads owned by uc (every read when uc is NULL) into ended; bb_lock held. */
static uint32_t
bb_detach_reads(bb_channel *ch, void *uc, bb_read *ended)
{
	uint32_t n = 0;

	for (uint32_t i = 0; i < ch->reads_waiting;) {
		if (uc == NULL || ch->reads[i].owner == uc) {
			ended[n++] = ch->reads[i];
			memmove(&ch->reads[i], &ch->reads[i + 1], (ch->reads_waiting - i - 1) * sizeof(ch->reads[0]));
			ch->reads_waiting--;
		} else {
			i++;
		}
	}
	return n;
}

/* ------------------------------------------------------------------ user memory */

static uint8_t *
bb_copy_in(task_t task, mach_vm_address_t address, uint32_t len)
{
	IOMemoryDescriptor *memory;
	uint8_t *copy;
	bool ok;

	if (len == 0 || len > BB_FRAME_MAX) {
		return NULL;
	}
	memory = IOMemoryDescriptor::withAddressRange(address, len, kIODirectionOut, task);
	copy = static_cast<uint8_t *>(IOMallocData(len));
	ok = memory != NULL && copy != NULL && memory->prepare() == kIOReturnSuccess;
	if (ok) {
		ok = memory->readBytes(0, copy, len) == len;
		memory->complete();
	}
	OSSafeReleaseNULL(memory);
	if (!ok && copy != NULL) {
		IOFreeData(copy, len);
		copy = NULL;
	}
	return copy;
}

/* The bytes of a synchronous write: inline structure input, or a descriptor for a large one. */
static uint8_t *
bb_copy_struct(const IOExternalMethodArguments *args, uint32_t *len)
{
	uint8_t *copy = NULL;

	*len = 0;
	if (args->structureInputDescriptor != NULL) {
		IOMemoryDescriptor *memory = args->structureInputDescriptor;
		bool ok;

		*len = (uint32_t)memory->getLength();
		copy = *len != 0 && *len <= BB_FRAME_MAX ? static_cast<uint8_t *>(IOMallocData(*len)) : NULL;
		ok = copy != NULL && memory->prepare() == kIOReturnSuccess;
		if (ok) {
			ok = memory->readBytes(0, copy, *len) == *len;
			memory->complete();
		}
		if (!ok && copy != NULL) {
			IOFreeData(copy, *len);
			copy = NULL;
		}
	} else if (args->structureInput != NULL && args->structureInputSize != 0 && args->structureInputSize <= BB_FRAME_MAX) {
		*len = args->structureInputSize;
		copy = static_cast<uint8_t *>(IOMallocData(*len));
		if (copy != NULL) {
			memcpy(copy, args->structureInput, *len);
		}
	}
	return copy;
}

/* `data` into the caller's structure output; kIOReturnOverrun when it held less. */
static IOReturn
bb_copy_out(IOExternalMethodArguments *args, const uint8_t *data, uint32_t len)
{
	if (args->structureOutputDescriptor != NULL) {
		IOMemoryDescriptor *memory = args->structureOutputDescriptor;
		uint32_t room = (uint32_t)memory->getLength(), n = len < room ? len : room;

		if (memory->prepare() != kIOReturnSuccess) {
			return kIOReturnVMError;
		}
		memory->writeBytes(0, data, n);
		memory->complete();
		args->structureOutputDescriptorSize = n;
		return len > room ? kIOReturnOverrun : kIOReturnSuccess;
	}
	if (args->structureOutput != NULL) {
		uint32_t n = len < args->structureOutputSize ? len : args->structureOutputSize;

		memcpy(args->structureOutput, data, n);
		args->structureOutputSize = n;
		return len > n ? kIOReturnOverrun : kIOReturnSuccess;
	}
	return kIOReturnBadArgument;
}

#include "AnnibaleBasebandClients.inc"
#include "AnnibaleBasebandWds.inc"

int
annibale_bb_sahara_status(char *text, unsigned size)
{
	if (!bb_published) {
		return -1;
	}
	IOLockLock(bb_lock);
	const bb_channel *ch = &bb_ch[BBB_SAHARA];
	uint32_t mux_dropped = 0, mux_evicted = 0;
	for (unsigned m = 0; m < BBQ_MUX_SERVICES; m++) {
		mux_dropped += bb_qmux.mux[m].dropped;
		mux_evicted += bb_qmux.mux[m].evicted;
	}
	int n = snprintf(text, size, "stage=%u state=%u opens=%u openers=%u peak_openers=%u "
	    "starts=%u start_errors=%u async_reads=%u sync_reads=%u completed=%u waiting=%u "
	    "queued=%u rx_frames=%u rx_bytes=%u tx_frames=%u tx_bytes=%u dropped=%u read_errors=%u "
	    "private=%u bsp_answers=%u bsp_last=0x%x unsupported=%u mux_dropped=%u mux_evicted=%u "
	    "nas_reg=%d nas_radio=%u nas2_reg=%d nas2_radio=%u nas_changes=%u usage_requests=%u answered_here=%u mpss_stops=%u dms_mode=%d dms_sets=%u",
	    bb_exec_stage, (unsigned)bb_sahara.state, ch->opens, ch->openers, ch->peak_openers,
	    ch->start_calls, ch->start_errors, ch->reads_posted, ch->sync_reads, ch->reads_completed, ch->reads_waiting,
	    ch->count, ch->frames_in, ch->bytes_in, ch->frames_out, ch->bytes_out, ch->dropped,
	    ch->rd_notopen + ch->rd_badarg + ch->rd_nores + ch->rd_vm + ch->rd_aborted,
	    bb_qmux.private_requests, bb_bsp_answers, bb_bsp_last, bb_private_unsupported, mux_dropped, mux_evicted,
	    bb_serving[0].known ? (int)bb_serving[0].reg : -1, bb_serving[0].rat,
	    bb_serving[1].known ? (int)bb_serving[1].reg : -1, bb_serving[1].rat, bb_serving_changes, bb_usage_requests,
	    bb_answered_here, bb_mpss_stops, bb_dms_mode, bb_dms_sets);
	IOLockUnlock(bb_lock);
	return n;
}
