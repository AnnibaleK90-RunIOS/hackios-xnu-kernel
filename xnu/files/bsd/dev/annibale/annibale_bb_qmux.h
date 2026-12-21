/*
 * QMUX on the qmux1 and qmux2 channels of Apple's PCIe baseband interface, carried to the MPSS's QMI services over QRTR.
 * Portable: no kernel headers and no allocation. iokit/Kernel/AnnibaleBaseband.cpp and the host test
 * tools/tests/test-annibale-bb-bridge.py include it.
 *
 * CommCenter's baseband manager (libBasebandManager, QMITransportService) speaks QMUX to what it takes for a Qualcomm modem on
 * PCIe. The frame is the standard one:
 *   byte 0     I/F type, 1
 *   bytes 1-2  length, little endian, counted from byte 1 to the end of the frame
 *   byte 3     control flags: 0x00 from the host, 0x80 from the modem
 *   byte 4     service type; byte 5 client id
 *   then the SDU.
 * For CTL (service 0) the SDU header is flags (0 request, 1 response, 2 indication), an 8-bit transaction, message id and TLV
 * length. For every other service it is flags (0 request, 2 response, 4 indication), a 16-bit transaction, message id and TLV
 * length: the header QMI has on QRTR. A request goes to the modem as the frame minus its six bytes, and a modem message comes
 * back with six bytes put in front.
 *
 * QRTR has no client ids; a QMI service tells its clients apart by (node, port). A QMUX client therefore gets a QRTR port of its
 * own. Releasing the client closes that port, and the router's DEL_CLIENT makes the service drop the client's state.
 *
 * Shared ports. The clients of a service in bbq_mux_service() share one QRTR port instead, across both channels: the MPSS's NAS
 * takes 10 clients and answers every request of the 11th with CLIENT_IDS_EXHAUSTED, and CommCenter opens about 19. A request
 * leaves the shared port with a transaction of the bridge's own; the response gets the client's transaction back and goes to
 * that client alone. An indication goes to every open client of the service, each under its own client id, the way CommCenter's
 * QMI transport takes a broadcast indication ("Broadcast IND for QMI client") from Apple's modem. CTL still gives every client
 * an id of its own. The modem keeps one client state for the shared port, so what one client sets holds for all of them: an
 * indication one client registers (NAS Register Indications, Set Event Report) reaches the others too, and CommCenter hands it
 * to the handlers of the client id it came under. An indication one client turned off would be off for every client of the
 * port, so the bridge never turns one off there (bbq_mux_keep_indications()). The port is closed when the service has no open
 * client left, and after the MPSS restarts.
 *
 * CTL is answered here. iOS 26's QMI parser (libQMIParserDynamic) knows GetClientId, ReleaseClientId, RevokeClientId
 * (indication), SetDataFormat, Sync, SetPowerSaveMode and ConfigPowerSaveMode(Ext). The power-save requests configure which
 * indications a sleeping host wants; the MPSS here does not sleep behind a PCIe link, so they are answered with success and
 * counted.
 *
 * Apple's private services (0xe1 AUDIO to 0xea, numbers from libQMIParserDynamic's service-name table) do not exist on this
 * modem. Their clients get an id like any other; their requests come back to the caller as BBQ_PRIVATE.
 */
#ifndef ANNIBALE_BB_QMUX_H
#define ANNIBALE_BB_QMUX_H

#include <stdint.h>

#ifdef __cplusplus
#define BBQ_NULL nullptr
#else
#define BBQ_NULL ((void *)0)
#endif

#define BBQ_IF_TYPE             0x01u
#define BBQ_HDR                 6u      /* I/F type, length (2), control flags, service, client id */
#define BBQ_FLAG_MODEM          0x80u
#define BBQ_CTL_HDR             6u      /* flags, transaction (1), message (2), TLV length (2) */
#define BBQ_SDU_HDR             7u      /* flags, transaction (2), message (2), TLV length (2) */
#define BBQ_CTL_RESPONSE        0x01u
#define BBQ_CTL_INDICATION      0x02u
#define BBQ_REQUEST             0x00u
#define BBQ_RESPONSE            0x02u
#define BBQ_INDICATION          0x04u

#define BBQ_CTL_GET_CLIENT_ID   0x0022u
#define BBQ_CTL_RELEASE_CLIENT_ID 0x0023u
#define BBQ_CTL_REVOKE_CLIENT_ID 0x0024u
#define BBQ_CTL_SET_DATA_FORMAT 0x0026u
#define BBQ_CTL_SYNC            0x0027u
#define BBQ_SERVICE_WDS         0x01u
#define BBQ_SERVICE_PDS         0x06u
#define BBQ_SERVICE_NAS         0x03u
#define BBQ_SERVICE_QOS         0x04u
#define BBQ_SERVICE_LOC         0x10u
#define BBQ_QOS_BIND_DATA_PORT  0x002bu
#define BBQ_WDS_STOP_NETWORK    0x0021u
#define BBQ_WDS_GET_STATUS      0x0022u
#define BBQ_WDS_GET_SETTINGS    0x002du
#define BBQ_WDS_GET_AUTOCONNECT 0x0034u
#define BBQ_WDS_ATTACH_APN      0x00c8u /* CommCenter's AttachAPN driver: the carrier bundle's 3GPP attach APN */
#define BBQ_WDS_START_NETWORK   0x0020u
#define BBQ_WDS_SET_IP_FAMILY   0x004du
#define BBQ_WDS_BIND_MUX        0x00a2u
#define BBQ_WDS_ERR_INVALID_OPERATION 0x0046u /* mux outside the supported PDP range */
#define BBQ_WDS_DELETE_ALL_PROFILES 0x00cdu /* Apple extension: bridge answers NOT_SUPPORTED so CC enables profile creation without waiting for an indication */
#define BBQ_WDS_PDP_MAX         4u
#define BBQ_SERVICE_UIM         0x0bu
#define BBQ_UIM_CHANGE_PROVISIONING_SESSION 0x0038u
#define BBQ_UIM_SWITCH_SLOT     0x0046u
#define BBQ_SERVICE_DSD         0x2au
#define BBQ_DSD_SWITCH_DDS      0x004eu
#define BBQ_SERVICE_WDA         0x1au
#define BBQ_SERVICE_DPM         0x2fu
#define BBQ_DPM_OPEN_PORT       0x0020u
#define BBQ_WDA_GET_DATA_FORMAT 0x0021u
#define BBQ_WDA_TXN             1u
/* The embedded endpoint as the device confirms it (task-9 A1c GetDataFormat result=0 at 4:1, llp=RAW_IP). */
#define BBQ_WDA_EP_EMBEDDED     4u
#define BBQ_WDA_IFACE_EMBEDDED  1u

/* QMI protocol errors (libqmi qmi-errors.h) */
#define BBQ_ERR_MALFORMED       0x0001u
#define BBQ_ERR_INTERNAL        0x0003u
#define BBQ_ERR_CLIENT_IDS_EXHAUSTED 0x0005u
#define BBQ_ERR_INVALID_CLIENT_ID 0x0007u
#define BBQ_ERR_MISSING_ARGUMENT 0x0011u
#define BBQ_ERR_INVALID_SERVICE_TYPE 0x001fu
#define BBQ_ERR_NOT_SUPPORTED   0x005eu

#define BBQ_CHANNELS            2u      /* 0: qmux1, 1: qmux2 */
#define BBQ_MAX_CLIENTS         128u    /* CommCenter on 23G90 opens 82 over both channels */
#define BBQ_NAS_SUBS            2u      /* 0: primary subscription, 1: secondary subscription */
#define BBQ_MUX_SERVICES        BBQ_NAS_SUBS    /* entries of bbq_mux_service(): one shared NAS port per subscription */
/* Requests in flight on one shared port. One poll can send the whole transmit queue (128 requests) before a response is read. */
#define BBQ_MUX_PENDING         128u

static inline int
bbq_private_service(uint32_t service)
{
	return service >= 0xe1u && service <= 0xeau;
}

/* Shared-port services by table index (NAS primary/secondary); WDS 0x01 and QOS 0x04 stay per client (own PDP/QoS context each). */
static inline uint32_t
bbq_mux_service(unsigned m)
{
	static const uint8_t services[BBQ_MUX_SERVICES] = {
		BBQ_SERVICE_NAS,        /* NAS sub 0 (primary) */
		BBQ_SERVICE_NAS,        /* NAS sub 1 (secondary) */
	};
	return m < BBQ_MUX_SERVICES ? services[m] : 0u;
}

/* The subscription index (0 primary, 1 secondary) of shared port `m`. */
static inline uint32_t
bbq_mux_sub(unsigned m)
{
	return m < BBQ_MUX_SERVICES ? m : 0u;
}

/* First table index of `service` (non-negative if its clients share ports by subscription), or -1 if they have ports of their own. */
static inline int
bbq_mux_index(uint32_t service)
{
	for (unsigned m = 0; m < BBQ_MUX_SERVICES; m++) {
		if (bbq_mux_service(m) == service) {
			return (int)m;
		}
	}
	return -1;
}

/* A request in flight on a shared port: the bridge's transaction and the client's it stands for. */
struct bbq_mux_request {
	uint64_t generation;                    /* the client's when it was sent; 0: the entry is free */
	uint32_t order;                         /* the sending order, to find the oldest */
	uint16_t txn, client_txn;
	uint8_t slot;
};

struct bbq_mux {
	struct bbq_mux_request request[BBQ_MUX_PENDING];
	uint32_t waiting, order;
	uint16_t next_txn;
	uint8_t reopen;                         /* the MPSS restarted: the port open now takes no more requests */
	uint32_t answered, indications;
	uint32_t dropped;                       /* responses to no request in flight: unknown, given up, or the client gone */
	uint32_t evicted;                       /* requests given up while in flight: the table was full, or the port closed */
};

enum bbq_state { BBQ_FREE = 0, BBQ_OPEN, BBQ_CLOSING };

struct bbq_client {
	uint8_t state, channel, service, cid;
	uint8_t private_service, nas_sub;
	uint8_t pds_proxy;
	uint8_t pds_service, pds_force_off, pds_auto, pds_mode, pds_timeout;
	uint32_t pds_events, pds_interval_ms, pds_accuracy;
	uint32_t node, port;
	uint64_t generation, server_generation, owner;
	/* WDS session tracking for this client's PDN (task-9 step 2, NX qmux state model). Zeroed at alloc. */
	uint8_t wds_mux_id, wds_pending_mux, wds_ip_ver, wds_pending_ip_ver, wds_up, wds_start_ip_ver;
	uint8_t wds_bind_pending, wds_ipfam_pending, wds_start_pending, wds_stop_pending, wds_runtime_pending;
	uint16_t wds_bind_txn, wds_ipfam_txn, wds_start_txn, wds_stop_txn, wds_runtime_txn;
	uint32_t wds_pkt_handle;
};

/* The shared-port table index for `c`, or -1 if `c` has a QRTR port of its own. */
static inline int
bbq_mux_client_index(const struct bbq_client *c)
{
	if (c == BBQ_NULL || bbq_mux_index(c->service) < 0) {
		return -1;
	}
	return c->nas_sub < BBQ_NAS_SUBS ? (int)c->nas_sub : 0;
}

/* The generation and node:port of the selected server, or zero if absent. */
typedef uint64_t (*bbq_find_server_t)(void *context, uint32_t service, uint32_t *node, uint32_t *port);

struct bbq_bridge {
	struct bbq_client client[BBQ_MAX_CLIENTS];
	struct bbq_mux mux[BBQ_MUX_SERVICES];
	uint8_t last_cid[BBQ_CHANNELS][256];
	bbq_find_server_t find_server;
	bbq_find_server_t find_loc;
	void *context;
	uint64_t next_generation;
	uint32_t dropped, ctl_accepted, private_requests, last_ctl;
	uint8_t no_wds;
};

enum bbq_action {
	BBQ_DROP,       /* nothing to send; counted in `dropped` */
	BBQ_REPLY,      /* `out` holds `len` bytes: one QMUX frame for `channel` */
	BBQ_FORWARD,    /* SDU at offset BBQ_HDR in the input frame, or `out` when rewritten */
	BBQ_PRIVATE,    /* a request of `len` bytes at frame + BBQ_HDR to a private service */
	BBQ_PDS,        /* a request of `len` bytes at frame + BBQ_HDR to the PDS-to-LOC proxy */
};

struct bbq_result {
	enum bbq_action action;
	uint32_t len, node, port;
	int slot;                               /* the client concerned, -1 if none */
	uint8_t channel, service, cid;
	uint16_t message;
	uint8_t rewritten;
	/* WDS reconciliation outcome for the caller (0 unless bbq_modem matched a tracked WDS request). */
	uint32_t wds_event;
	uint8_t wds_mux, wds_ip_ver;            /* mux/ip_ver snapshot for the event (mux 0: the default PDN) */
};

enum bbq_wds_event {
	BBQ_WDS_EVT_NONE = 0, BBQ_WDS_EVT_BIND_OK = 1u << 0, BBQ_WDS_EVT_BIND_FAIL = 1u << 1,
	BBQ_WDS_EVT_START_OK = 1u << 2, BBQ_WDS_EVT_START_FAIL = 1u << 3, BBQ_WDS_EVT_STOP_OK = 1u << 4,
	BBQ_WDS_EVT_IPFAM_OK = 1u << 5, BBQ_WDS_EVT_RUNTIME_OK = 1u << 6, BBQ_WDS_EVT_DOWN = 1u << 7
};

static inline uint32_t bbq_rd16(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8; }
static inline void bbq_wr16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline uint32_t bbq_rd32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static inline void bbq_wr32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static inline void
bbq_init(struct bbq_bridge *b, bbq_find_server_t find_server, void *context)
{
	__builtin_memset(b, 0, sizeof(*b));
	b->find_server = find_server;
	b->context = context;
}

static inline struct bbq_result
bbq_result_none(uint32_t channel)
{
	struct bbq_result r;
	__builtin_memset(&r, 0, sizeof(r));
	r.action = BBQ_DROP;
	r.slot = -1;
	r.channel = (uint8_t)channel;
	return r;
}

/* The TLV `type` in a TLV area: its value and length, or 0 (also when the area does not parse). */
static inline const uint8_t *
bbq_tlv(const uint8_t *p, uint32_t n, uint32_t type, uint32_t *len)
{
	while (n >= 3u) {
		uint32_t l = bbq_rd16(p + 1);
		if (3u + l > n) {
			return BBQ_NULL;
		}
		if (p[0] == type) {
			*len = l;
			return p + 3;
		}
		p += 3u + l;
		n -= 3u + l;
	}
	return BBQ_NULL;
}

static inline uint32_t
bbq_frame_header(uint8_t *out, uint32_t sdu_len, uint32_t service, uint32_t cid)
{
	out[0] = BBQ_IF_TYPE;
	bbq_wr16(out + 1, BBQ_HDR - 1u + sdu_len);
	out[3] = BBQ_FLAG_MODEM;
	out[4] = (uint8_t)service;
	out[5] = (uint8_t)cid;
	return BBQ_HDR;
}

static inline uint32_t
bbq_tlv_result(uint8_t *p, uint32_t error)
{
	p[0] = 0x02;
	bbq_wr16(p + 1, 4);
	bbq_wr16(p + 3, error ? 1u : 0u);
	bbq_wr16(p + 5, error);
	return 7;
}
static inline uint32_t
bbq_wda_encode_get_format(uint8_t *out, uint32_t room, uint32_t ep_type, uint32_t iface_id, uint32_t txn)
{
	if (room < BBQ_SDU_HDR + 11u) {
		return 0;
	}
	out[0] = BBQ_REQUEST;
	bbq_wr16(out + 1, txn);
	bbq_wr16(out + 3, BBQ_WDA_GET_DATA_FORMAT);
	bbq_wr16(out + 5, 11u);
	out[7] = 0x10;
	bbq_wr16(out + 8, 8u);
	bbq_wr32(out + 10, ep_type);
	bbq_wr32(out + 14, iface_id);
	return BBQ_SDU_HDR + 11u;
}

#include "annibale_bb_wds.h"

/* A CTL message: response (result, then TLV `type` of `n` bytes if `value`) or indication (TLV only). 0 if it does not fit. */
static inline uint32_t
bbq_ctl_message(uint8_t *out, uint32_t room, uint32_t flags, uint32_t txn, uint32_t id, uint32_t error,
    uint32_t type, const uint8_t *value, uint32_t n)
{
	uint32_t tlvs = (flags == BBQ_CTL_RESPONSE ? 7u : 0u) + (value ? 3u + n : 0u);
	uint32_t total = BBQ_HDR + BBQ_CTL_HDR + tlvs;
	uint8_t *s, *t;

	if (total > room) {
		return 0;
	}
	bbq_frame_header(out, BBQ_CTL_HDR + tlvs, 0, 0);
	s = out + BBQ_HDR;
	s[0] = (uint8_t)flags;
	s[1] = (uint8_t)txn;
	bbq_wr16(s + 2, id);
	bbq_wr16(s + 4, tlvs);
	t = s + BBQ_CTL_HDR;
	if (flags == BBQ_CTL_RESPONSE) {
		t += bbq_tlv_result(t, error);
	}
	if (value) {
		t[0] = (uint8_t)type;
		bbq_wr16(t + 1, n);
		for (uint32_t i = 0; i < n; i++) {
			t[3 + i] = value[i];
		}
	}
	return total;
}

/* A service message generated by the bridge, with a result TLV for responses only. */
static inline uint32_t
bbq_service_message(uint32_t type, uint32_t txn, uint32_t message, uint32_t service, uint32_t cid, uint32_t error,
    const uint8_t *tlvs, uint32_t tlv_len, uint8_t *out, uint32_t room)
{
	uint32_t body = (type == BBQ_RESPONSE ? 7u : 0u) + tlv_len;
	uint32_t total = BBQ_HDR + BBQ_SDU_HDR + body;
	uint8_t *s, *t;

	if (total > room || total > 0xffffu) {
		return 0;
	}
	bbq_frame_header(out, BBQ_SDU_HDR + body, service, cid);
	s = out + BBQ_HDR;
	s[0] = (uint8_t)type;
	bbq_wr16(s + 1, txn);
	bbq_wr16(s + 3, message);
	bbq_wr16(s + 5, body);
	t = s + BBQ_SDU_HDR;
	if (type == BBQ_RESPONSE) {
		t += bbq_tlv_result(t, error);
	}
	for (uint32_t i = 0; i < tlv_len; i++) {
		t[i] = tlvs[i];
	}
	return total;
}

static inline int
bbq_find_client(const struct bbq_bridge *b, uint32_t channel, uint32_t service, uint32_t cid)
{
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		const struct bbq_client *c = &b->client[i];
		if (c->state != BBQ_FREE && c->channel == channel && c->service == service && c->cid == cid) {
			return (int)i;
		}
	}
	return -1;
}

/* Client ids 1..254 per channel and service, the next after the last given (0 is CTL's, 255 broadcast). -1 if none is free. */
static inline int
bbq_alloc_client(struct bbq_bridge *b, uint32_t channel, uint32_t service, uint32_t node, uint32_t port,
    uint64_t server_generation)
{
	int slot = -1;
	uint32_t cid = b->last_cid[channel][service];

	for (unsigned i = 0; i < BBQ_MAX_CLIENTS && slot < 0; i++) {
		if (b->client[i].state == BBQ_FREE) {
			slot = (int)i;
		}
	}
	if (slot < 0) {
		return -1;
	}
	for (unsigned tries = 0; tries < 254u; tries++) {
		cid = cid % 254u + 1u;
		if (bbq_find_client(b, channel, service, cid) < 0) {
			struct bbq_client *c = &b->client[slot];
			b->last_cid[channel][service] = (uint8_t)cid;
			__builtin_memset(c, 0, sizeof(*c));
			c->state = BBQ_OPEN;
			c->channel = (uint8_t)channel;
			c->service = (uint8_t)service;
			c->cid = (uint8_t)cid;
			c->private_service = (uint8_t)bbq_private_service(service);
			c->node = node;
			c->port = port;
			c->generation = ++b->next_generation;
			c->server_generation = server_generation;
			return slot;
		}
	}
	return -1;
}

/* The requests client `slot` has in flight on any shared port are forgotten: their late responses are dropped. */
static inline void
bbq_mux_forget(struct bbq_bridge *b, unsigned slot)
{
	if (bbq_mux_index(b->client[slot].service) < 0) {
		return;
	}
	for (unsigned m = 0; m < BBQ_MUX_SERVICES; m++) {
		struct bbq_mux *x = &b->mux[m];
		for (unsigned i = 0; x->waiting != 0 && i < BBQ_MUX_PENDING; i++) {
			if (x->request[i].generation != 0 && x->request[i].slot == slot) {
				x->request[i].generation = 0;
				x->waiting--;
			}
		}
	}
}

/* A private client is gone at once; a modem client waits in BBQ_CLOSING until its port is closed. */
static inline void
bbq_release(struct bbq_bridge *b, unsigned slot)
{
	struct bbq_client *c = &b->client[slot];
	bbq_mux_forget(b, slot);
	c->state = c->private_service || c->pds_proxy ? BBQ_FREE : BBQ_CLOSING;
}

/* The next client whose QRTR port has to be closed, or -1. The caller closes the port, then calls bbq_slot_free(). */
static inline int
bbq_next_closing(const struct bbq_bridge *b)
{
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		if (b->client[i].state == BBQ_CLOSING) {
			return (int)i;
		}
	}
	return -1;
}

static inline void
bbq_slot_free(struct bbq_bridge *b, unsigned slot)
{
	if (slot < BBQ_MAX_CLIENTS) {
		__builtin_memset(&b->client[slot], 0, sizeof(b->client[slot]));
	}
}

static inline struct bbq_result
bbq_ctl(struct bbq_bridge *b, uint32_t channel, const uint8_t *s, uint32_t n, uint8_t *out, uint32_t room)
{
	struct bbq_result r = bbq_result_none(channel);
	uint32_t txn = s[1], id = bbq_rd16(s + 2), tlen = bbq_rd16(s + 4), vlen = 0;
	const uint8_t *tlvs = s + BBQ_CTL_HDR, *v;

	r.message = (uint16_t)id;
	if (s[0] != BBQ_REQUEST || BBQ_CTL_HDR + tlen > n) {
		b->dropped++;
		return r;
	}
	switch (id) {
	case BBQ_CTL_GET_CLIENT_ID: {
		uint32_t service, node = 0, port = 0;
		uint64_t generation = 0;
		int proxy = 0;
		uint8_t info[2];
		int slot;

		v = bbq_tlv(tlvs, tlen, 0x01, &vlen);
		if (!v || vlen < 1u) {
			r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, BBQ_ERR_MISSING_ARGUMENT, 0, BBQ_NULL, 0);
			break;
		}
		service = v[0];
		r.service = (uint8_t)service;
		if (service == BBQ_SERVICE_PDS && b->find_server != BBQ_NULL &&
		    (generation = b->find_server(b->context, service, &node, &port)) != 0) {
			proxy = 0;
		} else if (service == BBQ_SERVICE_PDS && b->find_loc != BBQ_NULL &&
		    (generation = b->find_loc(b->context, BBQ_SERVICE_LOC, &node, &port)) != 0) {
			proxy = 1;
		} else if (service == 0 || (!bbq_private_service(service) &&
		    (b->find_server == BBQ_NULL || (generation = b->find_server(b->context, service, &node, &port)) == 0))) {
			r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, BBQ_ERR_INVALID_SERVICE_TYPE, 0, BBQ_NULL, 0);
			break;
		}
		slot = bbq_alloc_client(b, channel, service, node, port, generation);
		if (slot < 0) {
			r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, BBQ_ERR_CLIENT_IDS_EXHAUSTED, 0, BBQ_NULL, 0);
			break;
		}
		b->client[slot].pds_proxy = (uint8_t)proxy;
		info[0] = (uint8_t)service;
		info[1] = b->client[slot].cid;
		r.slot = slot;
		r.cid = info[1];
		r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, 0, 0x01, info, 2);
		if (!r.len) {
			bbq_slot_free(b, (unsigned)slot);
			r.slot = -1;
		}
		break;
	}
	case BBQ_CTL_RELEASE_CLIENT_ID: {
		int slot;

		v = bbq_tlv(tlvs, tlen, 0x01, &vlen);
		if (!v || vlen < 2u) {
			r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, BBQ_ERR_MISSING_ARGUMENT, 0, BBQ_NULL, 0);
			break;
		}
		slot = bbq_find_client(b, channel, v[0], v[1]);
		if (slot < 0 || b->client[slot].state != BBQ_OPEN) {
			r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, BBQ_ERR_INVALID_CLIENT_ID, 0, BBQ_NULL, 0);
			break;
		}
		r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, 0, 0x01, v, 2);
		if (r.len) {
			bbq_release(b, (unsigned)slot);
			r.slot = slot;
			r.service = v[0];
			r.cid = v[1];
		}
		break;
	}
	case BBQ_CTL_SYNC:
		r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, 0, 0, BBQ_NULL, 0);
		for (unsigned i = 0; r.len && i < BBQ_MAX_CLIENTS; i++) {
			if (b->client[i].state == BBQ_OPEN && b->client[i].channel == channel) {
				bbq_release(b, i);
			}
		}
		break;
	case BBQ_CTL_SET_DATA_FORMAT:
		/* The link-layer protocol TLV (0x10) is echoed; data never passes through QMUX on this modem. */
		v = bbq_tlv(tlvs, tlen, 0x10, &vlen);
		r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, 0, 0x10, v && vlen == 2u ? v : BBQ_NULL, 2);
		b->ctl_accepted++;
		b->last_ctl = id;
		break;
	default:
		r.len = bbq_ctl_message(out, room, BBQ_CTL_RESPONSE, txn, id, 0, 0, BBQ_NULL, 0);
		b->ctl_accepted++;
		b->last_ctl = id;
		break;
	}
	if (r.len) {
		r.action = BBQ_REPLY;
	} else {
		b->dropped++;
	}
	return r;
}

/* One write from the host on QMUX channel `channel` (one frame per write). */
static inline struct bbq_result
bbq_host(struct bbq_bridge *b, uint32_t channel, const uint8_t *f, uint32_t n, uint8_t *out, uint32_t room)
{
	struct bbq_result r = bbq_result_none(channel);
	const uint8_t *s = f + BBQ_HDR;
	uint32_t service, cid;
	int slot;

	if (channel >= BBQ_CHANNELS || n < BBQ_HDR + BBQ_CTL_HDR || f[0] != BBQ_IF_TYPE || bbq_rd16(f + 1) + 1u != n ||
	    f[3] != 0) {
		b->dropped++;
		return r;
	}
	service = f[4];
	cid = f[5];
	if (service == 0) {
		return bbq_ctl(b, channel, s, n - BBQ_HDR, out, room);
	}
	slot = bbq_find_client(b, channel, service, cid);
	if (slot < 0 || b->client[slot].state != BBQ_OPEN || n < BBQ_HDR + BBQ_SDU_HDR ||
	    BBQ_SDU_HDR + bbq_rd16(s + 5) != n - BBQ_HDR || s[0] != BBQ_REQUEST) {
		b->dropped++;
		return r;
	}
	r.slot = slot;
	r.service = (uint8_t)service;
	r.cid = (uint8_t)cid;
	r.message = (uint16_t)bbq_rd16(s + 3);
	r.len = n - BBQ_HDR;
	if (service == BBQ_SERVICE_WDS && r.message == BBQ_WDS_DELETE_ALL_PROFILES) {
		r.len = bbq_service_message(BBQ_RESPONSE, bbq_rd16(s + 1), r.message, service, cid, BBQ_ERR_NOT_SUPPORTED, BBQ_NULL, 0, out, room);
		if (r.len) {
			r.action = BBQ_REPLY;
		} else {
			b->dropped++;
		}
		return r;
	}
	if (b->no_wds &&
	    ((service == BBQ_SERVICE_WDS &&
	    r.message != BBQ_WDS_STOP_NETWORK && r.message != BBQ_WDS_GET_STATUS &&
	    r.message != BBQ_WDS_GET_SETTINGS && r.message != BBQ_WDS_GET_AUTOCONNECT) ||
	    (service == BBQ_SERVICE_UIM &&
	    (r.message == BBQ_UIM_CHANGE_PROVISIONING_SESSION || r.message == BBQ_UIM_SWITCH_SLOT)) ||
	    (service == BBQ_SERVICE_DSD && r.message == BBQ_DSD_SWITCH_DDS))) {
		/* Attach APN is taken without being sent (P13): refusing makes CC reset the baseband via DMS opmode 4. */
		r.len = bbq_service_message(BBQ_RESPONSE, bbq_rd16(s + 1), r.message, service, cid,
		    service == BBQ_SERVICE_WDS && r.message == BBQ_WDS_ATTACH_APN ? 0u : BBQ_ERR_NOT_SUPPORTED, BBQ_NULL, 0, out, room);
		if (r.len) {
			r.action = BBQ_REPLY;
		} else {
			b->dropped++;
		}
		return r;
	}
	if (b->client[slot].private_service) {
		b->private_requests++;
		r.action = BBQ_PRIVATE;
		return r;
	}
	if (b->client[slot].pds_proxy) {
		r.action = BBQ_PDS;
		return r;
	}
	if (service == BBQ_SERVICE_WDS) {
		/* Only the data endpoint needs translation. The profile belongs to CommCenter. */
		struct bbq_client *c = &b->client[slot];
		const uint8_t *tlvs = s + BBQ_SDU_HDR;
		uint32_t tlen = bbq_rd16(s + 5), vlen = 0;
		const uint8_t *v;
		if (r.message == BBQ_WDS_BIND_MUX || r.message == 0x0089u) {
			uint32_t mux = 0, new_len;
			const uint8_t *mv = bbq_tlv(tlvs, tlen, 0x11, &vlen);

			if (mv != BBQ_NULL) {
				mux = vlen >= 4u ? bbq_rd32(mv) : vlen >= 1u ? mv[0] : 0;
			}
			if (r.message == BBQ_WDS_BIND_MUX && (mux < 1u || mux > BBQ_WDS_PDP_MAX)) {
				r.len = bbq_service_message(BBQ_RESPONSE, bbq_rd16(s + 1), r.message, service, cid,
				    BBQ_WDS_ERR_INVALID_OPERATION, BBQ_NULL, 0, out, room);
				if (r.len) {
					r.action = BBQ_REPLY;
				} else {
					b->dropped++;
				}
				return r;
			}
			new_len = bbq_wds_rebuild_bind(f, n, r.message == BBQ_WDS_BIND_MUX, out, room);
			if (new_len == 0) {
				b->dropped++;
				return r;
			}
			r.rewritten = 1;
			r.len = new_len;
			if (r.message == BBQ_WDS_BIND_MUX) {
				c->wds_pending_mux = (uint8_t)mux;
				c->wds_bind_txn = (uint16_t)bbq_rd16(s + 1);
				c->wds_bind_pending = 1;
			}
		} else switch (r.message) {
		case BBQ_WDS_SET_IP_FAMILY:
			v = bbq_tlv(tlvs, tlen, 0x01, &vlen);
			if (v != BBQ_NULL && vlen >= 1u && (v[0] == 4u || v[0] == 6u)) {
				c->wds_pending_ip_ver = v[0];
				c->wds_ipfam_txn = (uint16_t)bbq_rd16(s + 1);
				c->wds_ipfam_pending = 1;
			}
			break;
		case BBQ_WDS_START_NETWORK:
			v = bbq_tlv(tlvs, tlen, 0x19, &vlen);
			c->wds_start_ip_ver = v && vlen == 1 && (v[0] == 4 || v[0] == 6) ? v[0] : 0;
			c->wds_start_pending = 1;
			c->wds_start_txn = (uint16_t)bbq_rd16(s + 1);
			break;
		case BBQ_WDS_STOP_NETWORK:
			c->wds_stop_pending = 1;
			c->wds_stop_txn = (uint16_t)bbq_rd16(s + 1);
			break;
		case BBQ_WDS_GET_SETTINGS:
			c->wds_runtime_pending = 1;
			c->wds_runtime_txn = (uint16_t)bbq_rd16(s + 1);
			break;
		default:
			break;
		}
	}
	if (service == BBQ_SERVICE_QOS && r.message == BBQ_QOS_BIND_DATA_PORT) {
		const uint8_t *tlvs = s + BBQ_SDU_HDR;
		uint32_t tlen = bbq_rd16(s + 5), vlen = 0;

		if (bbq_tlv(tlvs, tlen, 0x11, &vlen) != BBQ_NULL) {
			uint32_t new_len = bbq_wds_rebuild_bind(f, n, 1u, out, room);
			if (new_len == 0) {
				b->dropped++;
				return r;
			}
			r.rewritten = 1;
			r.len = new_len;
		}
	}
	if (service == BBQ_SERVICE_WDA && r.message == 0x0020u) {
		if (n > room) {
			b->dropped++;
			return r;
		}
		uint8_t *frame = out;
		__builtin_memcpy(frame, f, n);
		s = frame + BBQ_HDR;
		r.rewritten = 1;
		uint32_t tlen = bbq_rd16(s + 5), removed = 0, vlen = 0;
		const uint8_t *v;

		static const struct {
			uint8_t type;
			uint32_t value;
		} norm[] = { { 0x11, 2u }, { 0x12, 5u }, { 0x13, 5u }, { 0x15, 32u }, { 0x16, 2048u }, { 0x1b, 1u }, { 0x1c, 2048u } };
		for (unsigned k = 0; k < sizeof(norm) / sizeof(norm[0]); k++) {
			v = bbq_tlv(s + BBQ_SDU_HDR, tlen, norm[k].type, &vlen);
			if (v != BBQ_NULL && vlen >= 4u) {
				bbq_wr32((uint8_t *)v, norm[k].value);
			}
		}
		v = bbq_tlv(s + BBQ_SDU_HDR, tlen, 0x17, &vlen);
		if (v != BBQ_NULL && vlen >= 8u) {
			bbq_wr32((uint8_t *)v, BBQ_WDA_EP_EMBEDDED);
			bbq_wr32((uint8_t *)v + 4, BBQ_WDA_IFACE_EMBEDDED);
		}
		for (unsigned iter = 0; iter < 4u; iter++) {
			uint32_t off;

			v = bbq_tlv(s + BBQ_SDU_HDR, tlen, 0x10, &vlen);
			if (v == BBQ_NULL) {
				break;
			}
			off = (uint32_t)(v - (s + BBQ_SDU_HDR)) - 3u;
			__builtin_memmove(frame + BBQ_HDR + BBQ_SDU_HDR + off,
			    frame + BBQ_HDR + BBQ_SDU_HDR + off + 3u + vlen, tlen - off - 3u - vlen);
			tlen -= 3u + vlen;
			removed += 3u + vlen;
		}
		if (removed != 0) {
			bbq_wr16((uint8_t *)s + 5, tlen);
			bbq_wr16(frame + 1, n - 1u - removed);
			r.len -= removed;
		}
	}
	r.action = BBQ_FORWARD;
	r.node = b->client[slot].node;
	r.port = b->client[slot].port;
	return r;
}

static inline int
bbq_client_current(const struct bbq_bridge *b, const struct bbq_client *c)
{
	uint32_t node, port;
	if (c->state == BBQ_OPEN && c->pds_proxy) {
		if (c->private_service || c->server_generation == 0 || b->find_server == BBQ_NULL || b->find_loc == BBQ_NULL ||
		    b->find_server(b->context, BBQ_SERVICE_PDS, &node, &port) != 0) {
			return 0;
		}
		return b->find_loc(b->context, BBQ_SERVICE_LOC, &node, &port) == c->server_generation &&
		    node == c->node && port == c->port;
	}
	return c->state == BBQ_OPEN && !c->private_service && c->server_generation != 0 && b->find_server != BBQ_NULL &&
	    b->find_server(b->context, c->service, &node, &port) == c->server_generation &&
	    node == c->node && port == c->port;
}

static inline int
bbq_queued_client_current(const struct bbq_bridge *b, unsigned slot, uint64_t generation)
{
	return slot < BBQ_MAX_CLIENTS && b->client[slot].generation == generation &&
	    bbq_client_current(b, &b->client[slot]);
}

/* ------------------------------------------------------------------ shared ports (see the file comment) */

static inline struct bbq_mux_request *
bbq_mux_find(struct bbq_mux *x, uint32_t txn)
{
	for (unsigned i = 0; x->waiting != 0 && i < BBQ_MUX_PENDING; i++) {
		if (x->request[i].generation != 0 && x->request[i].txn == txn) {
			return &x->request[i];
		}
	}
	return BBQ_NULL;
}

/*
 * A request of client `slot`, queued while the client had `generation`, leaves on shared port `m`. Returns the transaction it
 * carries there instead of `client_txn`: 1 to 65535 and none in flight. Returns 0 if the client has gone or `m` does not match
 * its service. With every entry in flight, the oldest request is given up and counted in `evicted`.
 */
static inline uint32_t
bbq_mux_track_port(struct bbq_bridge *b, unsigned m, unsigned slot, uint64_t generation, uint32_t client_txn)
{
	struct bbq_mux_request *q = BBQ_NULL, *oldest;
	struct bbq_mux *x;

	if (!bbq_queued_client_current(b, slot, generation) || m >= BBQ_MUX_SERVICES ||
	    bbq_mux_service(m) != b->client[slot].service) {
		return 0;
	}
	x = &b->mux[m];
	oldest = &x->request[0];
	for (unsigned i = 0; i < BBQ_MUX_PENDING && q == BBQ_NULL; i++) {
		if (x->request[i].generation == 0) {
			q = &x->request[i];
		} else if (x->order - x->request[i].order > x->order - oldest->order) {
			oldest = &x->request[i];
		}
	}
	if (q == BBQ_NULL) {
		q = oldest;
		q->generation = 0;
		x->waiting--;
		x->evicted++;
	}
	do {
		x->next_txn = (uint16_t)(x->next_txn % 0xffffu + 1u);
	} while (bbq_mux_find(x, x->next_txn) != BBQ_NULL);
	q->generation = generation;
	q->order = ++x->order;
	q->txn = x->next_txn;
	q->client_txn = (uint16_t)client_txn;
	q->slot = (uint8_t)slot;
	x->waiting++;
	return q->txn;
}

static inline uint32_t
bbq_mux_track(struct bbq_bridge *b, unsigned slot, uint64_t generation, uint32_t client_txn)
{
	int m = slot < BBQ_MAX_CLIENTS ? bbq_mux_client_index(&b->client[slot]) : -1;
	return m >= 0 ? bbq_mux_track_port(b, (unsigned)m, slot, generation, client_txn) : 0u;
}

/* NAS indications register leaving a shared port: CC clients turn off indications others wait for (0x24/0x4e/0x51 never
 * arrived on device), so each 0 is made a 1. Returns how many were changed. */
#define BBQ_NAS_REGISTER_INDICATIONS    0x0003u

static inline uint32_t
bbq_mux_keep_indications(uint32_t service, uint8_t *sdu, uint32_t n)
{
	uint32_t kept = 0, off = BBQ_SDU_HDR, end;

	if (service != 0x03u || n < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST || bbq_rd16(sdu + 3) != BBQ_NAS_REGISTER_INDICATIONS ||
	    (end = BBQ_SDU_HDR + bbq_rd16(sdu + 5)) > n) {
		return 0;
	}
	while (off + 3u <= end && off + 3u + bbq_rd16(sdu + off + 1) <= end) {
		uint32_t len = bbq_rd16(sdu + off + 1);
		if (len == 1u && sdu[off + 3] == 0) {
			sdu[off + 3] = 1;
			kept++;
		}
		off += 3u + len;
	}
	return kept;
}

/* A request that did not leave: its entry is free again. */
static inline void
bbq_mux_untrack(struct bbq_bridge *b, unsigned m, uint32_t txn)
{
	struct bbq_mux_request *q = m < BBQ_MUX_SERVICES ? bbq_mux_find(&b->mux[m], txn) : BBQ_NULL;

	if (q != BBQ_NULL) {
		q->generation = 0;
		b->mux[m].waiting--;
	}
}

/*
 * A QMI message from (node, port) on the shared port of table entry `m`, framed for one client per call: call with *next 0,
 * and again while the result is BBQ_REPLY. A response goes to the client whose request it answers, with that client's
 * transaction back in place, or is dropped and counted in the entry's `dropped`. An indication goes to every open client of the
 * service, under each one's client id and channel.
 */
static inline struct bbq_result
bbq_mux_modem(struct bbq_bridge *b, unsigned m, uint32_t node, uint32_t port, const uint8_t *sdu, uint32_t n,
    unsigned *next, uint8_t *out, uint32_t room)
{
	struct bbq_result r = bbq_result_none(0);
	const struct bbq_client *c = BBQ_NULL;
	unsigned first = *next, i;
	uint32_t txn;

	*next = BBQ_MAX_CLIENTS;
	if (m >= BBQ_MUX_SERVICES || first >= BBQ_MAX_CLIENTS) {
		return r;
	}
	if (n < BBQ_SDU_HDR || BBQ_SDU_HDR + bbq_rd16(sdu + 5) != n || (sdu[0] != BBQ_RESPONSE && sdu[0] != BBQ_INDICATION) ||
	    BBQ_HDR + n > room || BBQ_HDR + n > 0xffffu) {
		b->dropped++;
		return r;
	}
	txn = bbq_rd16(sdu + 1);
	if (sdu[0] == BBQ_RESPONSE) {
		struct bbq_mux_request *q = bbq_mux_find(&b->mux[m], txn);

		if (q != BBQ_NULL) {
			c = &b->client[q->slot];
			if (c->generation != q->generation || c->node != node || c->port != port || !bbq_client_current(b, c)) {
				c = BBQ_NULL;
			}
			txn = q->client_txn;
			q->generation = 0;
			b->mux[m].waiting--;
		}
		if (c == BBQ_NULL) {
			b->mux[m].dropped++;
			return r;
		}
		b->mux[m].answered++;
	} else {
		for (i = first; i < BBQ_MAX_CLIENTS && c == BBQ_NULL; i++) {
			const struct bbq_client *k = &b->client[i];
			if (k->state == BBQ_OPEN && bbq_mux_client_index(k) == (int)m && k->node == node && k->port == port &&
			    bbq_client_current(b, k)) {
				c = k;
			}
		}
		if (c == BBQ_NULL) {
			b->dropped += first == 0;       /* an indication no client takes */
			return r;
		}
		*next = i;
		b->mux[m].indications += first == 0;
	}
	bbq_frame_header(out, n, c->service, c->cid);
	for (i = 0; i < n; i++) {
		out[BBQ_HDR + i] = sdu[i];
	}
	bbq_wr16(out + BBQ_HDR + 1, txn);
	r.action = BBQ_REPLY;
	r.len = BBQ_HDR + n;
	r.slot = (int)(c - b->client);
	r.channel = c->channel;
	r.service = c->service;
	r.cid = c->cid;
	r.message = (uint16_t)bbq_rd16(sdu + 3);
	return r;
}

/* Whether the shared port of `m` has to be closed: it has no open client or in-flight request, or the MPSS restarted since it opened. */
static inline int
bbq_mux_idle(const struct bbq_bridge *b, unsigned m)
{
	if (m >= BBQ_MUX_SERVICES || b->mux[m].reopen) {
		return 1;
	}
	if (b->mux[m].waiting != 0) {
		return 0;
	}
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		if (b->client[i].state == BBQ_OPEN && bbq_mux_client_index(&b->client[i]) == (int)m) {
			return 0;
		}
	}
	return 1;
}

/* The caller holds no shared port for `m`: nothing is in flight; the next request opens a port. */
static inline void
bbq_mux_closed(struct bbq_bridge *b, unsigned m)
{
	struct bbq_mux *x = m < BBQ_MUX_SERVICES ? &b->mux[m] : BBQ_NULL;

	if (x == BBQ_NULL) {
		return;
	}
	x->reopen = 0;
	for (unsigned i = 0; x->waiting != 0 && i < BBQ_MUX_PENDING; i++) {
		if (x->request[i].generation != 0) {
			x->request[i].generation = 0;
			x->waiting--;
			x->evicted++;
		}
	}
}

/* A QMI message from (node, port) to the port of client `slot`: the QMUX frame for the host, or BBQ_DROP. */
static inline struct bbq_result
bbq_modem(struct bbq_bridge *b, unsigned slot, uint32_t node, uint32_t port, const uint8_t *sdu, uint32_t n,
    uint8_t *out, uint32_t room)
{
	struct bbq_result r = bbq_result_none(0);
	struct bbq_client *c = slot < BBQ_MAX_CLIENTS ? &b->client[slot] : BBQ_NULL;

	if (!c || c->node != node || c->port != port || n < BBQ_SDU_HDR ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) != n || (sdu[0] != BBQ_RESPONSE && sdu[0] != BBQ_INDICATION) ||
	    BBQ_HDR + n > room || BBQ_HDR + n > 0xffffu || !bbq_client_current(b, c)) {
		b->dropped++;
		return r;
	}
	if (c->service == BBQ_SERVICE_WDS && sdu[0] == BBQ_RESPONSE) {
		/* Reconcile tracked WDS requests (task-9 step 2); the response still goes to the client unchanged. */
		uint32_t result = 0, error = 0, txn = bbq_rd16(sdu + 1), msg = bbq_rd16(sdu + 3);
		int have_result = bbq_wds_result(sdu, n, &result, &error);

		r.wds_mux = c->wds_mux_id;
		r.wds_ip_ver = c->wds_ip_ver;
		if (have_result && msg == BBQ_WDS_BIND_MUX && c->wds_bind_pending && txn == c->wds_bind_txn) {
			c->wds_bind_pending = 0;
			if (result == 0) {
				c->wds_mux_id = c->wds_pending_mux;
				r.wds_mux = c->wds_mux_id;
				r.wds_event |= BBQ_WDS_EVT_BIND_OK;
			} else {
				r.wds_mux = c->wds_pending_mux ? c->wds_pending_mux : c->wds_mux_id;
				r.wds_event |= BBQ_WDS_EVT_BIND_FAIL;
			}
		} else if (have_result && msg == BBQ_WDS_START_NETWORK && c->wds_start_pending && txn == c->wds_start_txn) {
			uint32_t vlen = 0;
			const uint8_t *v = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, 0x01, &vlen);
			uint32_t handle = v && vlen == 4 ? bbq_rd32(v) : 0;
			c->wds_start_pending = 0;
			if (result == 0 && handle != 0) {
				c->wds_pkt_handle = handle;
				if (c->wds_start_ip_ver) {
					c->wds_ip_ver = c->wds_start_ip_ver;
					r.wds_ip_ver = c->wds_ip_ver;
				}
				c->wds_up = 1;
				r.wds_event |= BBQ_WDS_EVT_START_OK;
			} else {
				/* A rejected request says nothing about a previously established session. */
				r.wds_event |= BBQ_WDS_EVT_START_FAIL;
			}
		} else if (have_result && msg == BBQ_WDS_STOP_NETWORK && c->wds_stop_pending && txn == c->wds_stop_txn && result == 0) {
			c->wds_start_pending = c->wds_stop_pending = c->wds_runtime_pending = 0;
			r.wds_event |= BBQ_WDS_EVT_STOP_OK;
			if (c->wds_up) {
				r.wds_event |= BBQ_WDS_EVT_DOWN;
			}
			/* Keep wds_mux_id: WDS_BIND_MUX_DATA_PORT persists for the WDS client lifetime until release. */
			c->wds_up = 0;
			c->wds_pkt_handle = 0;
		} else if (have_result && msg == BBQ_WDS_SET_IP_FAMILY && c->wds_ipfam_pending &&
		    txn == c->wds_ipfam_txn) {
			c->wds_ipfam_pending = 0;
			if (result == 0) {
				c->wds_ip_ver = c->wds_pending_ip_ver;
				r.wds_ip_ver = c->wds_ip_ver;
				r.wds_event |= BBQ_WDS_EVT_IPFAM_OK;
			}
		} else if (have_result && msg == BBQ_WDS_GET_SETTINGS && c->wds_runtime_pending && txn == c->wds_runtime_txn) {
			c->wds_runtime_pending = 0;
			if (result == 0 && c->wds_up) {
				r.wds_event |= BBQ_WDS_EVT_RUNTIME_OK;
			}
		}
	}
	bbq_frame_header(out, n, c->service, c->cid);
	for (uint32_t i = 0; i < n; i++) {
		out[BBQ_HDR + i] = sdu[i];
	}
	r.action = BBQ_REPLY;
	r.len = BBQ_HDR + n;
	r.slot = (int)slot;
	r.channel = c->channel;
	r.service = c->service;
	r.cid = c->cid;
	r.message = (uint16_t)bbq_rd16(sdu + 3);
	return r;
}

/* Revoke a client whose selected server changed, even if the new server uses the same port. */
static inline struct bbq_result
bbq_revoke_stale(struct bbq_bridge *b, unsigned slot, uint8_t *out, uint32_t room)
{
	struct bbq_result r = bbq_result_none(0);
	struct bbq_client *c = &b->client[slot];
	uint8_t info[2] = { c->service, c->cid };

	if (c->state != BBQ_OPEN || c->private_service || bbq_client_current(b, c)) {
		return r;
	}
	r.len = bbq_ctl_message(out, room, BBQ_CTL_INDICATION, 0, BBQ_CTL_REVOKE_CLIENT_ID, 0, 0x01, info, 2);
	if (!r.len) {
		return r;
	}
	r.action = BBQ_REPLY;
	r.slot = (int)slot;
	r.channel = c->channel;
	r.service = c->service;
	r.cid = c->cid;
	r.message = BBQ_CTL_REVOKE_CLIENT_ID;
	bbq_release(b, slot);
	return r;
}

/*
 * The CTL Sync indication a modem sends when its QMUX restarts: every client of every channel is released first, and the
 * shared ports open now take no more requests.
 */
static inline uint32_t
bbq_restart(struct bbq_bridge *b, uint8_t *out, uint32_t room)
{
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		if (b->client[i].state == BBQ_OPEN) {
			bbq_release(b, i);
		}
	}
	for (unsigned m = 0; m < BBQ_MUX_SERVICES; m++) {
		b->mux[m].reopen = 1;
	}
	return bbq_ctl_message(out, room, BBQ_CTL_INDICATION, 0, BBQ_CTL_SYNC, 0, 0, BBQ_NULL, 0);
}

#endif /* ANNIBALE_BB_QMUX_H */
