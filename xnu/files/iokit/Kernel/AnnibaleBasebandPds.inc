/*
 * PDS (service 6) is another vendor's interface to the MPSS LOC service (service 16).  The
 * host-visible client id and framing stay intact; the control messages below update a
 * per-client request, and the modem worker reconciles those requests into one LOC session.
 */

#include "../../bsd/dev/annibale/annibale_bb_pds_wire.h"

enum bb_pds_action {
	BB_PDS_REJECT = 0,
	BB_PDS_ACCEPT = 1,
};

static uint32_t bb_pds_requests, bb_pds_unknown, bb_pds_malformed, bb_pds_last;
static uint32_t bb_pds_published, bb_pds_dropped;

static bool
bb_pds_known(uint32_t message)
{
	switch (message) {
	case 0x0000u:
	case 0x0001u:
	case 0x0020u:
	case 0x0021u:
	case 0x002au:
	case 0x0031u:
	case 0x0049u:
	case 0x007eu:
	case 0x5557u:
	case 0x5558u:
		return true;
	default:
		return false;
	}
}

static bool
bb_pds_tlvs_valid(const uint8_t *p, uint32_t n)
{
	uint32_t off = 0;

	while (off < n) {
		uint32_t len;
		if (n - off < 3u) {
			return false;
		}
		len = bbq_rd16(p + off + 1);
		if (len > n - off - 3u) {
			return false;
		}
		off += 3u + len;
	}
	return true;
}

static void
bb_pds_trace(const struct bbq_result &r, const uint8_t *sdu)
{
	char tags[112], values[48];
	uint32_t enabled = 0;
	uint32_t tlen = bbq_rd16(sdu + 5), off = 0, used = 0, vlen = 0;
	const uint8_t *v;

	tags[0] = values[0] = '\0';
	while (off < tlen && used + 10u < sizeof(tags)) {
		uint32_t len = bbq_rd16(sdu + BBQ_SDU_HDR + off + 1);
		int n = snprintf(tags + used, sizeof(tags) - used, "%s%02x/%u", used ? "," : "", sdu[BBQ_SDU_HDR + off], len);
		if (n <= 0 || used + (uint32_t)n >= sizeof(tags)) {
			break;
		}
		used += (uint32_t)n;
		off += 3u + len;
	}
	v = bbq_tlv(sdu + BBQ_SDU_HDR, tlen, 0x01u, &vlen);
	if (v != NULL && vlen == 1u && (r.message == 0x0021u || r.message == 0x0031u || r.message == 0x0049u ||
	    r.message == 0x5557u || r.message == 0x5558u)) {
		snprintf(values, sizeof(values), " state=%u", v[0]);
	} else if (v != NULL && vlen == 10u && r.message == 0x002au) {
		snprintf(values, sizeof(values), " mode=%u timeout=%u interval=%u accuracy=%u", v[0], v[1], bbq_rd32(v + 2), bbq_rd32(v + 6));
	} else if (r.message == 0x0001u) {
		for (uint32_t i = 0; i < tlen;) {
			uint32_t len = bbq_rd16(sdu + BBQ_SDU_HDR + i + 1);
			if (i + 3u + len > tlen) {
				break;
			}
			if (len == 1u && sdu[BBQ_SDU_HDR + i] >= 0x10u && sdu[BBQ_SDU_HDR + i] <= 0x24u &&
			    sdu[BBQ_SDU_HDR + i + 3u] != 0) {
				enabled |= 1u << (sdu[BBQ_SDU_HDR + i] - 0x10u);
			}
			i += 3u + len;
		}
		snprintf(values, sizeof(values), " events=%06x", enabled);
	}
	if (bb_pds_requests++ < 128u) {
		IOLog("annibale-bb: PDS ch %u cid %u txn %u msg 0x%x len %u tags %s%s%s\n", r.channel + 1u, r.cid,
		    bbq_rd16(sdu + 1), r.message, tlen, tags[0] ? tags : "-", values, bb_pds_known(r.message) ? "" : " unknown");
	}
}

static uint32_t
bb_pds_apply(struct bbq_client *c, uint32_t message, const uint8_t *tlvs, uint32_t tlen)
{
	uint32_t vlen = 0;
	const uint8_t *v;

	switch (message) {
	case 0x0000u:
		c->pds_service = 1;
		c->pds_force_off = 0;
		c->pds_auto = 0;
		c->pds_mode = c->pds_timeout = 0;
		c->pds_events = 0;
		c->pds_interval_ms = c->pds_accuracy = 0;
		return 0;
	case 0x0001u: {
		uint32_t off = 0;
		while (off < tlen) {
			uint32_t len = bbq_rd16(tlvs + off + 1);
			if (len != 1u) {
				return BBQ_ERR_MALFORMED;
			}
			if (tlvs[off] >= 0x10u && tlvs[off] <= 0x24u) {
				uint32_t bit = 1u << (tlvs[off] - 0x10u);
				if (tlvs[off + 3]) {
					c->pds_events |= bit;
				} else {
					c->pds_events &= ~bit;
				}
			}
			off += 4u;
		}
		return 0;
	}
	case 0x0021u:
		v = bbq_tlv(tlvs, tlen, 0x01u, &vlen);
		if (v == NULL || vlen != 1u) {
			return BBQ_ERR_MISSING_ARGUMENT;
		}
		c->pds_service = v[0] != 0;
		if (c->pds_service) {
			c->pds_force_off = 0;
		}
		return 0;
	case 0x002au: {
		uint32_t seconds;
		uint64_t ms;
		v = bbq_tlv(tlvs, tlen, 0x01u, &vlen);
		if (v == NULL || vlen != 10u) {
			return BBQ_ERR_MISSING_ARGUMENT;
		}
		if (v[0] != 0) {
			return BBQ_ERR_NOT_SUPPORTED;
		}
		seconds = bbq_rd32(v + 2);
		ms = (uint64_t)seconds * 1000u;
		if (seconds == 0 || ms > 3600000u) {
			return BBQ_ERR_MISSING_ARGUMENT;
		}
		c->pds_mode = v[0];
		c->pds_timeout = v[1];
		c->pds_interval_ms = (uint32_t)ms;
		c->pds_accuracy = bbq_rd32(v + 6);
		return 0;
	}
	case 0x0031u:
		v = bbq_tlv(tlvs, tlen, 0x01u, &vlen);
		if (v == NULL || vlen != 1u) {
			return BBQ_ERR_MISSING_ARGUMENT;
		}
		c->pds_auto = v[0] != 0;
		return 0;
	case 0x0049u:
		v = bbq_tlv(tlvs, tlen, 0x01u, &vlen);
		if (v == NULL || vlen != 1u) {
			return BBQ_ERR_MISSING_ARGUMENT;
		}
		c->pds_force_off = v[0] != 0;
		return 0;
	default:
		return 0;
	}
}

static bool
bb_pds_active(const struct bbq_client *c)
{
	return c->state == BBQ_OPEN && c->pds_proxy && c->pds_service && !c->pds_force_off && c->pds_auto &&
	    c->pds_interval_ms != 0;
}

/*
 * The bridge holds bb_lock here.  Replies carry the external service and client id; none of the
 * internal LOC identifiers enter the host frame.
 */
static enum bb_pds_action
bb_pds_request(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu, uint64_t owner)
{
	struct bbq_client *c = r.slot >= 0 && r.slot < (int)BBQ_MAX_CLIENTS ? &bb_qmux.client[r.slot] : NULL;
	const uint8_t *tlvs = sdu + BBQ_SDU_HDR;
	uint32_t tlen = bbq_rd16(sdu + 5), n, extra_len = 0, error = 0;
	uint8_t extra[5];

	if (c == NULL || c->state != BBQ_OPEN || !c->pds_proxy || c->owner != owner) {
		bb_pds_requests++;
		return BB_PDS_REJECT;
	}
	if (!bb_pds_tlvs_valid(tlvs, tlen)) {
		bb_pds_malformed++;
		error = BBQ_ERR_MALFORMED;
	} else {
		bb_pds_trace(r, sdu);
		error = bb_pds_apply(c, r.message, tlvs, tlen);
	}
	if (!bb_pds_known(r.message)) {
		bb_pds_unknown++;
	}
	bb_pds_last = r.message;
	if (error == 0 && r.message == 0x0020u) {
		extra[0] = 0x01u;
		bbq_wr16(extra + 1, 2);
		extra[3] = c->pds_service;
		extra[4] = bb_pds_active(c) ? 2 : 1;
		extra_len = 5;
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), r.message, BBQ_SERVICE_PDS, r.cid, error,
	    extra_len ? extra : BBQ_NULL, extra_len, bb_out, sizeof(bb_out));
	if (n == 0) {
		return BB_PDS_REJECT;
	}
	bb_push(channel, bb_out, n, r.slot, (void *)(uintptr_t)owner);
	return BB_PDS_ACCEPT;
}

/* Called after annibale_bb_poll releases bb_lock; the modem worker is the only caller. */
static void
bb_pds_reconcile_modem(void)
{
	uint32_t interval = 0;
	int active = 0;

	IOLockLock(bb_lock);
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		const struct bbq_client *c = &bb_qmux.client[i];
		if (bb_pds_active(c)) {
			active = 1;
			if (interval == 0 || c->pds_interval_ms < interval) {
				interval = c->pds_interval_ms;
			}
		}
	}
	IOLockUnlock(bb_lock);
	annibale_pds_set_wanted(active, interval ? interval : 1000u);
}

/*
 * The LOC indication has already been validated and converted outside bb_lock.  This function
 * only encodes fixed-width integers/floats and queues one complete indication per client.
 */
extern "C" void
annibale_bb_pds_publish(const struct bb_pds_fix *fix)
{
	uint8_t pos[105], tlvs[112];
	uint32_t unsubscribed = 0, stale = 0, queued = 0;

	if (bb_pds_encode_position(fix, pos) == 0) {
		return;
	}
	tlvs[0] = 0x12u;
	bbq_wr16(tlvs + 1, 1);
	tlvs[3] = 0;
	tlvs[4] = 0x13u;
	bbq_wr16(tlvs + 5, 105);
	__builtin_memcpy(tlvs + 7, pos, sizeof(pos));

	IOLockLock(bb_lock);
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		const struct bbq_client *c = &bb_qmux.client[i];
		uint32_t n;
		if (!bb_pds_active(c) || (c->pds_events & (1u << (0x12u - 0x10u))) == 0 ||
		    !bbq_client_current(&bb_qmux, c)) {
			bb_pds_dropped++;
			if (!bb_pds_active(c)) {
				continue;
			}
			if ((c->pds_events & (1u << (0x12u - 0x10u))) == 0) {
				unsubscribed++;
			} else {
				stale++;
			}
			continue;
		}
		n = bbq_service_message(BBQ_INDICATION, 0, 0x0001u, BBQ_SERVICE_PDS, c->cid, 0, tlvs, sizeof(tlvs),
		    bb_out, sizeof(bb_out));
		if (n != 0) {
			bb_push(bb_qmux_channel(c->channel), bb_out, n, (int)i, (void *)(uintptr_t)c->owner);
			bb_pds_published++;
			queued++;
		}
	}
	IOLockUnlock(bb_lock);
	if (fix->seq == 1u || (fix->seq % 60u) == 0u) {
		IOLog("annibale-bb: PDS indication seq=%u queued=%u unsubscribed=%u stale=%u\n",
		    fix->seq, queued, unsubscribed, stale);
	}
}

static uint8_t *
bb_pds_put_tlv(uint8_t *p, uint8_t tag, uint16_t len)
{
	p[0] = tag;
	bbq_wr16(p + 1, len);
	return p + 3;
}

static uint32_t
bb_pds_build_measurement_tlvs(uint8_t system, uint32_t signal_type, uint32_t clock_ms,
    const struct bb_pds_measurement *measurements, uint32_t count, uint8_t *p)
{
	uint8_t *start = p, *v;
	uint64_t full_clock = clock_ms;

	v = bb_pds_put_tlv(p, 0x01u, 1);
	v[0] = 1;
	p = v + 1;
	v = bb_pds_put_tlv(p, 0x02u, 1);
	v[0] = 1;
	p = v + 1;
	v = bb_pds_put_tlv(p, 0x03u, 1);
	v[0] = system;
	p = v + 1;

	v = bb_pds_put_tlv(p, 0x10u, 14);
	bbq_wr32(v, clock_ms);
	v[4] = 1;
	bbq_wr32(v + 5, (uint32_t)full_clock);
	bbq_wr32(v + 9, (uint32_t)(full_clock >> 32));
	v[13] = 0;
	p = v + 14;
	v = bb_pds_put_tlv(p, 0x15u, 4);
	bbq_wr32(v, 0);
	p = v + 4;
	v = bb_pds_put_tlv(p, 0x1eu, 4);
	bbq_wr32(v, signal_type);
	p = v + 4;
	v = bb_pds_put_tlv(p, 0x1du, (uint16_t)(1u + 101u * count));
	v[0] = (uint8_t)count;
	p = v + 1;
	for (uint32_t i = 0; i < count; i++) {
		p += bb_pds_encode_measurement(&measurements[i], p);
	}
	return (uint32_t)(p - start);
}

extern "C" void
annibale_bb_pds_publish_measurements(uint8_t system, uint32_t signal_type, uint32_t clock_ms,
    const struct bb_pds_measurement *measurements, uint32_t count)
{
	uint8_t tlvs[1712];
	static uint32_t published, dropped;

	if (measurements == NULL || count == 0) {
		return;
	}
	if (count > 16u) {
		count = 16u;
	}
	uint32_t length = bb_pds_build_measurement_tlvs(system, signal_type, clock_ms, measurements, count, tlvs);
	uint32_t queued = 0;

	IOLockLock(bb_lock);
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		const struct bbq_client *c = &bb_qmux.client[i];
		uint32_t n;
		if (!bb_pds_active(c) || !bbq_client_current(&bb_qmux, c)) {
			continue;
		}
		n = bbq_service_message(BBQ_INDICATION, 0, 0x0091u, BBQ_SERVICE_PDS, c->cid, 0, tlvs, length,
		    bb_out, sizeof(bb_out));
		if (n != 0) {
			bb_push(bb_qmux_channel(c->channel), bb_out, n, (int)i, (void *)(uintptr_t)c->owner);
			published++;
			queued++;
		}
	}
	IOLockUnlock(bb_lock);
	if (queued == 0) {
		dropped++;
	}
	if (((published + dropped) & 63u) == 0u) {
		IOLog("annibale-bb: PDS measurement indications queued=%u dropped=%u\n", published, dropped);
	}
}
