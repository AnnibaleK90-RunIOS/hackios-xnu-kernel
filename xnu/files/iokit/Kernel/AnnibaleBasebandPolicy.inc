/*
 * What the baseband bridge decides on its own, included by AnnibaleBaseband.cpp before the host side: the requests it answers
 * itself (PDC configuration, Apple's COEX extensions, NAS subscriptions on the shared port), the requests the modem leaves
 * unanswered, and the NAS usage preference after each registration. bb_lock is held
 * except in the *_poll functions. tools/tests/test-annibale-bb-mux.py runs them against a fake QRTR router.
 */

/* DSDS diagnostics, one entry per NAS subscription (kern.annibale.bb_dsds). */
struct bb_dsds_diag {
	uint32_t bind_seen, bind_forwarded, bind_local, bind_ok, bind_fail, route_mismatch;
	uint32_t serving_ind, serving_rsp, serving_changes, sig_ind;
	uint8_t first_cid;
	int bind_err, reg, cs, ps, rat, mcc, mnc;
	bool serving_known;
	char plmn[24];
	uint8_t raw[24];
	uint8_t raw_len;
	uint8_t sig_raw[32];
	uint8_t sig_len;
	uint8_t sig4f_raw[32];
	uint8_t sig4f_len;
	uint32_t sig4f_cnt;
	uint32_t sig_copies;
	uint32_t sig_cid_mask;
	uint32_t sys_ind_cnt, sys_rsp_cnt;
	uint8_t sys_ind_nr, sys_ind_endc, sys_ind_dcnr, sys_ind_mask;
	uint8_t sys_rsp_nr, sys_rsp_endc, sys_rsp_dcnr, sys_rsp_mask;
};
static struct bb_dsds_diag bb_dsds[BBQ_MUX_SERVICES];
static uint32_t bb_uim_msg_counts[256];     /* host UIM requests by message id low byte */
static uint32_t bb_uim_ind_counts[256];     /* modem UIM indications by message id low byte */
static uint32_t bb_uim_ident_updates;      /* activation indications re-sent for a changed card identity */
static uint32_t bb_uim_ind_ident_updates;  /* identity updates taken from a UIM 0x0032 card-status indication */
static uint8_t bb_uim_last32_tlv14[24];    /* last UIM 0x0032 TLV 0x14 (card records with ICCIDs) */
static uint8_t bb_uim_last32_tlv14_len;

/* UIM card status snooped from CommCenter's Get Card Status (0x002f) responses. */
struct bb_uim_app_info {
	uint8_t valid, type, state, aid_len;
	uint8_t aid[32];
};
struct bb_uim_slot_info {
	uint8_t card_state, apps;
	struct bb_uim_app_info usim;
};
struct bb_uim_info {
	uint32_t responses;
	uint8_t known, nslots;
	uint16_t gwp, gws, g1xp, g1xs;
	struct bb_uim_slot_info slot[2];
};
static struct bb_uim_info bb_uim_info;
static uint32_t bb_uim_rd_cnt[16];          /* UIM Read Transparent requests by Session Type */
static uint16_t bb_uim_rd_file[16];         /* last file id read on each Session Type */

static void
bb_uim_note_read(const uint8_t *sdu, uint32_t n)
{
	uint32_t vlen = 0, flen = 0;
	const uint8_t *sv, *fv;
	uint32_t st, file;

	if (n < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST || bbq_rd16(sdu + 3) != 0x20u || bbq_rd16(sdu + 5) + BBQ_SDU_HDR > n) {
		return;
	}
	sv = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x01, &vlen);
	fv = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x02, &flen);
	if (sv == BBQ_NULL || vlen < 1u) {
		return;
	}
	st = sv[0] < 16u ? sv[0] : 15u;
	file = fv != BBQ_NULL && flen >= 2u ? bbq_rd16(fv) : 0;
	bb_uim_rd_cnt[st]++;
	bb_uim_rd_file[st] = (uint16_t)file;
}

/* The packed card/application records of legacy and extended UIM status (same layout as annibale_modem_uim_layout.inc). */
struct bb_uim_layout {
	const uint8_t *gw, *one_x, *cards;
	uint8_t ngw, n1x, ncards;
	uint16_t cards_len;
};

static bool
bb_uim_layout_parse(const uint8_t *v, uint16_t n, bool extended, struct bb_uim_layout *out)
{
	struct bb_uim_layout l = {};
	size_t off = 0;

	if (v == NULL || n < (extended ? 3u : 9u)) {
		return false;
	}
	if (extended) {
		l.ngw = v[off++];
		if (l.ngw > 5 || 2u * l.ngw >= n - off) {
			return false;
		}
		l.gw = v + off;
		off += 2u * l.ngw;
		l.n1x = v[off++];
		if (l.n1x > 5 || 2u * l.n1x >= n - off) {
			return false;
		}
		l.one_x = v + off;
		off += 2u * l.n1x;
	} else {
		l.gw = v;
		l.one_x = v + 2;
		l.ngw = l.n1x = 2;
		off = 8;
	}
	l.ncards = v[off++];
	if (l.ncards > (extended ? 5 : 2)) {
		return false;
	}
	l.cards = v + off;
	l.cards_len = (uint16_t)(n - off);
	for (unsigned s = 0; s < l.ncards; s++) {
		if (n - off < 6 || v[off + 5] > (extended ? 20 : 8)) {
			return false;
		}
		unsigned apps = v[off + 5];

		off += 6;
		for (unsigned a = 0; a < apps; a++) {
			if (n - off < 14 || v[off + 6] > 32 || n - off < 14u + v[off + 6]) {
				return false;
			}
			off += 14u + v[off + 6];
		}
	}
	if (off != n) {
		return false;
	}
	*out = l;
	return true;
}

static uint16_t
bb_uim_sess_index(const uint8_t *v, unsigned count, unsigned role, bool extended)
{
	if (role >= count) {
		return 0xffffu;
	}
	v += (extended ? 2u : 4u) * role;
	return (uint16_t)(v[0] | ((uint16_t)v[1] << 8));
}

static void
bb_uim_parse_card_status(const uint8_t *sdu, uint32_t n)
{
	struct bb_uim_layout legacy, ext;
	const struct bb_uim_layout *layout = BBQ_NULL;
	uint32_t vlen = 0, extlen = 0;
	const uint8_t *v, *ev;
	bool ext_ok;

	if (n < BBQ_SDU_HDR || sdu[0] != BBQ_RESPONSE || bbq_rd16(sdu + 3) != 0x002fu || bbq_qmi_error(sdu, n) != 0) {
		return;
	}
	bb_uim_info.responses++;
	v = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, 0x10, &vlen);
	ev = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, 0x13, &extlen);
	ext_ok = ev != BBQ_NULL && bb_uim_layout_parse(ev, (uint16_t)extlen, true, &ext);
	if (ext_ok) {
		layout = &ext;
	} else if (v != BBQ_NULL && bb_uim_layout_parse(v, (uint16_t)vlen, false, &legacy)) {
		layout = &legacy;
	}
	if (layout == BBQ_NULL) {
		return;
	}
	bb_uim_info.known = 1;
	bb_uim_info.gwp = bb_uim_sess_index(layout->gw, layout->ngw, 0, ext_ok);
	bb_uim_info.gws = bb_uim_sess_index(layout->gw, layout->ngw, 1, ext_ok);
	bb_uim_info.g1xp = bb_uim_sess_index(layout->one_x, layout->n1x, 0, ext_ok);
	bb_uim_info.g1xs = bb_uim_sess_index(layout->one_x, layout->n1x, 1, ext_ok);
	bb_uim_info.nslots = layout->ncards > 2 ? 2 : layout->ncards;
	const uint8_t *p = layout->cards;
	uint32_t left = layout->cards_len;

	for (unsigned s = 0; s < layout->ncards && s < 2; s++) {
		if (left < 6u) {
			break;
		}
		uint8_t apps = p[5];

		bb_uim_info.slot[s].card_state = p[0];
		bb_uim_info.slot[s].apps = apps;
		p += 6u;
		left -= 6u;
		for (unsigned a = 0; a < apps; a++) {
			if (left < 14u) {
				break;
			}
			uint8_t type = p[0], state = p[1], alen = p[6];

			if (left < 14u + alen) {
				break;
			}
			if ((type == 1u || type == 2u) && (!bb_uim_info.slot[s].usim.valid || type == 2u)) {
				struct bb_uim_app_info *u = &bb_uim_info.slot[s].usim;
				uint8_t take = alen > 32u ? 32u : alen;

				u->valid = 1;
				u->type = type;
				u->state = state;
				u->aid_len = take;
				memcpy(u->aid, p + 7, take);
			}
			p += 14u + alen;
			left -= 14u + alen;
		}
	}
}

/*
 * The per-slot ICCIDs in the Get Card Status (0x002f) response's vendor TLV 0x17 and in the UIM Card Status Change
 * indication (0x0032) TLV 0x14. This is the path CommCenter uses after a restart or card swap instead of UIM Read Transparent,
 * so without it the BSP activation indication would carry the card that was in the slot at boot and the subscription would
 * stay inactive. A changed ICCID invalidates that slot's stored IMSI; the next EF_IMSI read fills it in and sends another
 * activation indication. The TLV holds a count byte followed by one record per slot: ICCID length + ICCID (EF_BCD order), a
 * variable length + opaque per-card data, then a status byte. Slot one and slot two are the first and second records, so a
 * removed slot's record is still consumed. Holds bb_lock.
 */
static bool
bb_uim_card_status_identities(const uint8_t *sdu, uint32_t n, uint8_t tlv_type)
{
	uint32_t tlen = 0;
	const uint8_t *t = bbq_tlv(sdu + BBQ_SDU_HDR, n - BBQ_SDU_HDR, tlv_type, &tlen);
	uint8_t count;
	uint32_t p = 1u;
	bool changed = false;

	if (t == BBQ_NULL || tlen < 1u) {
		return false;
	}
	count = t[0];
	for (uint8_t slot = 0; slot < count && slot < 2u && p < tlen; slot++) {
		uint8_t ilen = t[p++];

		if (p + ilen > tlen) {
			break;
		}
		if (ilen == BBA_ICCID_BYTES) {
			uint8_t iccid[BBA_ICCID_BYTES];

			if (bba_iccid_from_ef(t + p, ilen, iccid) &&
			    (!bb_act.iccid_known[slot] || memcmp(bb_act.iccid[slot], iccid, BBA_ICCID_BYTES) != 0)) {
				memcpy(bb_act.iccid[slot], iccid, BBA_ICCID_BYTES);
				bb_act.iccid_known[slot] = true;
				bb_act.imsi_known[slot] = false;
				changed = true;
			}
		}
		p += ilen;
		if (p >= tlen) {
			break;
		}
		{
			uint8_t vlen = t[p++];

			if (p + vlen > tlen) {
				break;
			}
			p += vlen;
		}
		if (p < tlen) {
			p++;
		}
	}
	if (changed) {
		bb_uim_ident_updates++;
	}
	return changed;
}

/*
 * PDC (0x24) requests that change the modem's active configuration: Set Selected Config 0x23, Delete Config 0x25 and Activate
 * Config 0x27. Once the carrier bundle is set up CommCenter sends Activate Config; on this modem it restarts the subscription,
 * the GW session is lost (UIM answers NOT_PROVISIONED) and the modem leaves the network. Apple's carrier configuration does not
 * apply to this modem (P13: its built-in configuration stays), so these are answered here: success, and the indication of the
 * same id with result 0 (TLV 0x02) and the request's token (TLV 0x10), as libqmi's qmi-service-pdc defines them.
 */
static bool
bb_pdc_local(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu)
{
	static uint32_t logged;
	uint8_t status[3 + 2 + 3 + 4];
	uint32_t vlen = 0, st, n, message = r.len >= BBQ_SDU_HDR ? bbq_rd16(sdu + 3) : 0;
	const uint8_t *token;
	const uint8_t ok[2] = { 0, 0 };

	if (r.service != 0x24u || r.len < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST || BBQ_SDU_HDR + bbq_rd16(sdu + 5) > r.len ||
	    (message != 0x23u && message != 0x25u && message != 0x27u)) {
		return false;
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid, 0, NULL, 0, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	st = bb_tlv(status, 0x02, ok, 2);
	token = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x10, &vlen);
	if (token != NULL && vlen == 4u) {
		st += bb_tlv(status + st, 0x10, token, 4);
	}
	n = bbq_service_message(BBQ_INDICATION, 0, message, r.service, r.cid, 0, status, st, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	if (logged++ < 16u) {
		IOLog("annibale-bb: PDC message 0x%x from cid %u answered here, not sent to the modem\n", message, r.cid);
	}
	return true;
}

/*
 * Apple's coexistence extensions of COEX (0x22): Set Tx Antenna Map 0x4b, Set CC1 0x4d, Set CC2 0x4e, the transparent message 0x55
 * and Set Client Antenna Blocking Extended 0x58. They configure the coexistence of Apple's modem with Apple's Wi-Fi and Bluetooth
 * chips; this MPSS answers them NOT_SUPPORTED (0x55 now and then not at all). CommCenter's coex module then fails its push and
 * resets the baseband with DMS Set Operating Mode 4, which this modem does not come back from without a restart (P13 9.22.5), so
 * they are answered here: success, no TLV beyond the result.
 */
static bool
bb_coex_local(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu)
{
	static uint32_t logged;
	uint32_t n, message = r.len >= BBQ_SDU_HDR ? bbq_rd16(sdu + 3) : 0;

	if (r.service != 0x22u || r.len < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST ||
	    (message != 0x4bu && message != 0x4du && message != 0x4eu && message != 0x55u && message != 0x58u)) {
		return false;
	}
	n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid, 0, NULL, 0, bb_out, sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	if (logged++ < 16u) {
		IOLog("annibale-bb: COEX message 0x%x from cid %u answered here, not sent to the modem\n", message, r.cid);
	}
	return true;
}

/*
 * NAS subscriptions on the shared ports. Each of CommCenter's NAS clients binds itself to a subscription (Bind Subscription 0x45, TLV
 * 0x01: 0 primary, 1 secondary) and sets that subscription's preferences (0x33). The bridge gives each subscription its own shared
 * QRTR port (bbq_mux_index_sub), so each card keeps a modem client of its own: the first client binding a subscription forwards the
 * bind on that subscription's port, and later binds to the same subscription are acknowledged here. The modem's serving-system
 * indications then reach only the clients of the subscription they belong to.
 *
 * Preferences (0x33) that carry only Apple's TLVs (0xa0 and up) are taken here: this modem does not know them and ignores them.
 * Mixed or standard preferences have Apple's TLVs stripped and go on to the subscription's own port.
 */
/* Whether a request has TLVs and all of them are Apple's. */
static bool
bb_apple_tlvs_only(const uint8_t *tlvs, uint32_t n)
{
	uint32_t i = 0;

	while (n - i >= 3u) {
		uint32_t len = (uint32_t)tlvs[i + 1] | (uint32_t)tlvs[i + 2] << 8;
		if (tlvs[i] < 0xa0u || len > n - i - 3u) {
			return false;
		}
		i += 3u + len;
	}
	return n != 0 && i == n;
}

/*
 * Copy a NAS 0x33 SDU into `out` without Apple's extension TLVs (0xa0 and up).
 * In round daily-k36b a mixed 0x33 (standard TLV 0x31 + Apple TLV 0xa0) stalled the shared NAS port.
 * Returns the rewritten SDU length when at least one Apple TLV was removed and at least one standard
 * TLV remains; returns 0 otherwise (nothing to strip, Apple-only, malformed, or out of room).
 */
static uint32_t
bb_nas_strip_apple_tlvs(const uint8_t *sdu, uint32_t n, uint8_t *out, uint32_t room, uint32_t *stripped_out)
{
	if (n < BBQ_SDU_HDR || room < BBQ_SDU_HDR) {
		return 0;
	}
	uint32_t tlen = bbq_rd16(sdu + 5);
	if (BBQ_SDU_HDR + tlen != n) {
		return 0;
	}
	const uint8_t *tlvs = sdu + BBQ_SDU_HDR;
	uint32_t off = 0, kept = 0, stripped = 0;
	while (tlen - off >= 3u) {
		uint32_t len = bbq_rd16(tlvs + off + 1);
		if (len > tlen - off - 3u) {
			return 0;
		}
		if (tlvs[off] >= 0xa0u) {
			stripped++;
		} else {
			kept += 3u + len;
		}
		off += 3u + len;
	}
	if (off != tlen || stripped == 0 || kept == 0 || BBQ_SDU_HDR + kept > room) {
		return 0;
	}
	memcpy(out, sdu, BBQ_SDU_HDR);
	uint32_t w = BBQ_SDU_HDR;
	for (off = 0; off < tlen;) {
		uint32_t len = bbq_rd16(tlvs + off + 1);
		if (tlvs[off] < 0xa0u) {
			memcpy(out + w, tlvs + off, 3u + len);
			w += 3u + len;
		}
		off += 3u + len;
	}
	bbq_wr16(out + 5, kept);
	if (stripped_out != NULL) {
		*stripped_out = stripped;
	}
	return w;
}

static bool
bb_nas_sub_local(uint32_t channel, struct bbq_result &r, const uint8_t *sdu)
{
	static uint32_t logged, logged_apple, logged_strip;
	uint32_t vlen = 0, message = r.len >= BBQ_SDU_HDR ? bbq_rd16(sdu + 3) : 0;
	const uint8_t *v;

	if (r.service != 0x03u || r.slot < 0 || r.len < BBQ_SDU_HDR || sdu[0] != BBQ_REQUEST ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) > r.len) {
		return false;
	}
	if (message == 0x45u) {
		if ((v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x01, &vlen)) == NULL || vlen < 1u) {
			return false;
		}
		uint8_t sub = v[0];
		if (sub >= BBQ_MUX_SERVICES) {
			uint32_t n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid,
			    BBQ_ERR_NOT_SUPPORTED, NULL, 0, bb_out, sizeof(bb_out));
			if (n != 0) {
				bb_push(channel, bb_out, n);
			}
			return true;
		}
		if (bb_dsds[sub].bind_seen++ == 0u) {
			bb_dsds[sub].first_cid = (uint8_t)r.cid;
		}
		bb_qmux.client[r.slot].subscription = sub;
		r.subscription = sub;
		if (bb_qmux.mux[sub].bound) {
			/* This subscription's shared port is already bound: acknowledge without a second bind. */
			uint32_t n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid, 0, NULL, 0,
			    bb_out, sizeof(bb_out));
			if (n != 0) {
				bb_push(channel, bb_out, n);
			}
			bb_dsds[sub].bind_local++;
			if (logged++ < 16u) {
				IOLog("annibale-bb: NAS Bind Subscription %u of cid %u answered here (port already bound)\n", sub,
				    r.cid);
			}
			return true;
		}
		/* The first client binding this subscription sends its Bind Subscription on the shared port of that subscription,
		 * so the modem binds that port to the requested subscription. */
		bb_dsds[sub].bind_forwarded++;
		return false;
	}
	if (message != 0x33u) {
		return false;
	}
	if (!bb_apple_tlvs_only(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5))) {
		uint32_t stripped = 0;
		if (r.rewritten) {
			/* bbq_host already stripped the Apple TLVs of this request. */
			return false;
		}
		uint32_t new_len = bb_nas_strip_apple_tlvs(sdu, r.len, bb_out + BBQ_HDR,
		    (uint32_t)(sizeof(bb_out) - BBQ_HDR), &stripped);
		if (new_len != 0) {
			r.len = new_len;
			r.rewritten = 1;
			if (logged_strip++ < 16u) {
				IOLog("annibale-bb: NAS preferences of cid %u: stripped %u Apple TLV(s)\n", r.cid, stripped);
			}
		}
		return false;
	}
	uint32_t n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), message, r.service, r.cid, 0, NULL, 0, bb_out,
	    sizeof(bb_out));
	if (n != 0) {
		bb_push(channel, bb_out, n);
	}
	if (logged_apple++ < 16u) {
		IOLog("annibale-bb: NAS preferences of cid %u with Apple's TLVs only (first 0x%x) answered here\n", r.cid,
		    sdu[BBQ_SDU_HDR]);
	}
	return true;
}

/*
 * Requests the modem has not answered. CommCenter gives a QMI request 25 seconds and then resets the baseband ("Reset requested
 * ...: ATCS_TIMEOUT on message for svc=34 client=1 (txid=9 msgid=0x55)"). The MPSS answers most of COEX's Apple message 0x55
 * NOT_SUPPORTED but leaves some unanswered, and on 2026-12-08 that reset the baseband about every 20 seconds (P13 9.22.4). A
 * request still unanswered after BB_ANSWER_SECONDS is answered here NOT_SUPPORTED; its answer, if it comes later, is dropped.
 * Indications and the requests answered here (CTL, Apple's private services, PDC) are not tracked. Under bb_lock.
 */
#define BB_PENDING              128u
#define BB_ANSWER_SECONDS       20u
#define BB_LATE_SECONDS         120u    /* how long an answered-here entry waits for the late answer it drops */

static struct bb_pending {
	uint64_t generation;                    /* the client's when the request left; 0: the entry is free */
	uint64_t due;                           /* answer it here (or, once answered here, forget it) at this time */
	uint32_t slot;
	uint16_t txn, message;
	uint8_t service, cid;
	bool answered;
} bb_pending[BB_PENDING];
static uint32_t bb_answered_here;

/*
 * A request is about to leave for the modem: tracked until answered, from before the send so that an answer cannot overtake it.
 * With every entry in use, the one due first is given up. NULL for what is not a request.
 */
static struct bb_pending *
bb_pending_add(const bb_tx &tx)
{
	struct bb_pending *e = &bb_pending[0];

	if (tx.len < BBQ_SDU_HDR || tx.data[0] != BBQ_REQUEST) {
		return NULL;
	}
	for (unsigned i = 0; i < BB_PENDING; i++) {
		if (bb_pending[i].generation == 0) {
			e = &bb_pending[i];
			break;
		}
		if (bb_pending[i].due < e->due) {
			e = &bb_pending[i];
		}
	}
	clock_interval_to_deadline(BB_ANSWER_SECONDS, kSecondScale, &e->due);
	e->generation = tx.generation;
	e->slot = tx.slot;
	e->txn = (uint16_t)bbq_rd16(tx.data + 1);
	e->message = (uint16_t)bbq_rd16(tx.data + 3);
	e->service = tx.service;
	e->cid = tx.cid;
	e->answered = false;
	return e;
}

/* The modem answered client `slot`'s transaction `txn`: true if that request was answered here already, so this answer goes. */
static bool
bb_pending_answered(int slot, uint32_t txn)
{
	for (unsigned i = 0; slot >= 0 && i < BB_PENDING; i++) {
		struct bb_pending *e = &bb_pending[i];
		if (e->generation != 0 && e->slot == (uint32_t)slot && e->txn == txn &&
		    e->generation == bb_qmux.client[slot].generation) {
			bool late = e->answered;
			e->generation = 0;
			return late;
		}
	}
	return false;
}

static void
bb_pending_expire(void)
{
	uint64_t now = mach_absolute_time();

	for (unsigned i = 0; i < BB_PENDING; i++) {
		struct bb_pending *e = &bb_pending[i];
		uint32_t n;

		if (e->generation == 0 || now < e->due) {
			continue;
		}
		if (e->answered || !bbq_queued_client_current(&bb_qmux, e->slot, e->generation)) {
			e->generation = 0;
			continue;
		}
		n = bbq_service_message(BBQ_RESPONSE, e->txn, e->message, e->service, e->cid, BBQ_ERR_NOT_SUPPORTED, NULL, 0, bb_out,
		    sizeof(bb_out));
		if (n != 0) {
			bb_push(bb_qmux_channel(bb_qmux.client[e->slot].channel), bb_out, n, (int)e->slot);
		}
		if (bb_answered_here++ < 32u) {
			IOLog("annibale-bb: svc 0x%x msg 0x%x txn %u of cid %u unanswered by the modem for %u s; answered not supported\n",
			    e->service, e->message, e->txn, e->cid, BB_ANSWER_SECONDS);
		}
		e->answered = true;
		clock_interval_to_deadline(BB_LATE_SECONDS, kSecondScale, &e->due);
	}
}

/*
 * NAS serving system (indication 0x24, TLV 0x01: registration state, CS and PS attach, selected network, radio interfaces), logged
 * when it changes. With modem_nas_usage=2 each registration is followed by NAS Set System Selection Preference: usage preference 2
 * (data centric) until the modem power cycles, as the standalone driver does (P13 开机自动激活). A voice-centric modem without IMS
 * voice leaves 5G about 90 seconds after registering; with CommCenter attached that move ends in the MPSS assert of P13 9.22.4.
 * Activating the subscription loads the voice-centric setting again, hence after every registration.
 *
 * The request leaves on a QRTR port of its own, a NAS client the modem sees apart from CommCenter's shared one, like the standalone
 * driver's: sent on the shared port, the modem stopped answering CommCenter's NAS requests after it (round k24, P13 9.22.5).
 */
static uint32_t bb_usage_arg, bb_serving_changes, bb_usage_requests, bb_wds_selftest_arg;
static uint32_t bb_dsd_early_arg;
static struct {
	bool known;
	uint8_t reg, cs, ps, rat;
} bb_serving;
static struct {
	bool want, close, sent, bound;          /* bb_lock: request to send, port to close (MPSS stopped), pref sent, port bound */
	uint32_t node, port;                    /* the NAS server */
} bb_usage[BBQ_MUX_SERVICES];
static struct annibale_qrtr_port *bb_usage_port[BBQ_MUX_SERVICES];    /* the worker thread's only */

static void
bb_nas_serving(int slot, const uint8_t *sdu, uint32_t n)
{
	uint32_t vlen = 0;
	const uint8_t *v;
	uint8_t sub;

	if (slot < 0 || n < BBQ_SDU_HDR || sdu[0] != BBQ_INDICATION || bbq_rd16(sdu + 3) != 0x24u ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) > n || (v = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x01, &vlen)) == NULL || vlen < 5u) {
		return;
	}
	sub = bb_qmux.client[slot].subscription;
	if (sub >= BBQ_MUX_SERVICES) {
		sub = 0;
	}
	uint8_t rat = vlen > 5u && v[4] != 0 ? v[5] : 0;
	int mcc = -1, mnc = -1;
	uint32_t plen = 0;
	const uint8_t *p = bbq_tlv(sdu + BBQ_SDU_HDR, bbq_rd16(sdu + 5), 0x12, &plen);
	if (p != NULL && plen >= 4u) {
		mcc = (int)bbq_rd16(p);
		mnc = (int)bbq_rd16(p + 2);
		if (plen >= 5u) {
			uint32_t dlen = p[4];

			if (dlen > 23u) {
				dlen = 23u;
			}
			if (dlen > plen - 5u) {
				dlen = plen - 5u;
			}
			memcpy(bb_dsds[sub].plmn, p + 5, dlen);
			bb_dsds[sub].plmn[dlen] = 0;
		}
		{
			uint32_t tlen = bbq_rd16(sdu + 5), take = tlen < sizeof(bb_dsds[sub].raw) ? tlen : (uint32_t)sizeof(bb_dsds[sub].raw);

			memcpy(bb_dsds[sub].raw, sdu + BBQ_SDU_HDR, take);
			bb_dsds[sub].raw_len = (uint8_t)take;
		}
	}
	bb_dsds[sub].serving_ind++;
	if (!bb_dsds[sub].serving_known || v[0] != bb_dsds[sub].reg || v[1] != bb_dsds[sub].cs || v[2] != bb_dsds[sub].ps ||
	    rat != bb_dsds[sub].rat || mcc != bb_dsds[sub].mcc || mnc != bb_dsds[sub].mnc) {
		if (mcc >= 0 || mnc >= 0) {
			bb_dsds[sub].mcc = mcc;
			bb_dsds[sub].mnc = mnc;
		}
		IOLog("annibale-bb: NAS serving system sub %u: registration %u, CS %u, PS %u, radio %u, mcc %d, mnc %d\n",
		    sub, v[0], v[1], v[2], rat, bb_dsds[sub].mcc, bb_dsds[sub].mnc);
		bb_dsds[sub].serving_changes++;
		bb_dsds[sub].serving_known = true;
		bb_dsds[sub].reg = v[0];
		bb_dsds[sub].cs = v[1];
		bb_dsds[sub].ps = v[2];
		bb_dsds[sub].rat = rat;
		if (sub == 0) {
			bb_serving_changes++;
			bb_serving.known = true;
			bb_serving.reg = v[0];
			bb_serving.cs = v[1];
			bb_serving.ps = v[2];
			bb_serving.rat = rat;
		}
	}
	if (v[0] != 1u) {
		bb_usage[sub].sent = false;
		return;
	}
	if (bb_usage_arg != 2u || bb_usage[sub].sent) {
		return;
	}
	bb_usage[sub].sent = true;
	bb_usage[sub].want = true;
	bb_usage[sub].node = bb_qmux.client[slot].node;
	bb_usage[sub].port = bb_qmux.client[slot].port;
}

/* The worker thread: the usage preference on a port of its own, bound to the subscription first. */
static void
bb_usage_send_33(unsigned sub)
{
	/* Change Duration 0 (until power cycle), Usage Preference 2 */
	static const uint8_t req[] = { BBQ_REQUEST, 1, 0, 0x33, 0, 11, 0, 0x17, 1, 0, 0, 0x21, 4, 0, 2, 0, 0, 0 };
	int error;

	if (bb_usage_port[sub] == NULL) {
		return;
	}
	error = annibale_qrtr.send(bb_usage_port[sub], bb_usage[sub].node, bb_usage[sub].port, req, sizeof(req));
	bb_usage_requests += error == 0;
	IOLog("annibale-bb: NAS usage preference data centric until the modem power cycles: sent to %u:%u (sub %u), error %d\n",
	    bb_usage[sub].node, bb_usage[sub].port, sub, error);
}

static void
bb_qrtr_usage_receive(void *context, uint32_t node, uint32_t port, const void *data, size_t length)
{
	unsigned sub = (unsigned)((uintptr_t)context - 1u);
	const uint8_t *sdu = static_cast<const uint8_t *>(data);

	(void)node;
	(void)port;
	if (sub >= BBQ_MUX_SERVICES || length < BBQ_SDU_HDR || sdu[0] != BBQ_RESPONSE ||
	    BBQ_SDU_HDR + bbq_rd16(sdu + 5) > length) {
		return;
	}
	uint32_t msg = bbq_rd16(sdu + 3);
	if (msg == 0x45u) {
		if (bbq_qmi_error(sdu, (uint32_t)length) == 0) {
			bb_usage[sub].bound = true;
			bb_usage_send_33(sub);
		} else {
			bb_usage[sub].sent = false;
		}
		return;
	}
	if (msg != 0x33u) {
		return;
	}
	IOLog("annibale-bb: NAS usage preference answer: error %u\n", bbq_qmi_error(sdu, (uint32_t)length));
}

/* The worker thread, bb_lock not held: the usage request out, on the port of its own. */
static void
bb_usage_poll(void)
{
	for (unsigned sub = 0; sub < BBQ_MUX_SERVICES; sub++) {
		bool want, close;
		uint32_t node, to;

		IOLockLock(bb_lock);
		want = bb_usage[sub].want;
		close = bb_usage[sub].close;
		bb_usage[sub].want = bb_usage[sub].close = false;
		node = bb_usage[sub].node;
		to = bb_usage[sub].port;
		IOLockUnlock(bb_lock);
		if (close && bb_usage_port[sub] != NULL) {
			annibale_qrtr.close(bb_usage_port[sub]);
			bb_usage_port[sub] = NULL;
			bb_usage[sub].bound = false;
		}
		if (!want) {
			continue;
		}
		if (bb_usage_port[sub] == NULL) {
			bb_usage_port[sub] = annibale_qrtr.open(bb_qrtr_usage_receive, NULL,
			    (void *)(uintptr_t)(sub + 1));
		}
		if (bb_usage_port[sub] == NULL) {
			continue;
		}
		if (sub != 0 && !bb_usage[sub].bound) {
			uint8_t req[BBQ_SDU_HDR + 4] = { BBQ_REQUEST, 1, 0, 0x45, 0, 4, 0, 0x01, 1, 0, 0 };
			req[10] = (uint8_t)sub;
			if (annibale_qrtr.send(bb_usage_port[sub], node, to, req, (uint32_t)sizeof(req)) != 0) {
				bb_usage[sub].sent = false;
			}
		} else {
			bb_usage_send_33(sub);
		}
	}
}

/* ---------------------------------------------------------- NAS 0x004B SetDualStandbyPref: both subscriptions active */

static struct {
	bool done, in_flight;
	uint32_t attempts, err;
	uint16_t txn;
	uint64_t due;
} bb_dualsim;
static struct annibale_qrtr_port *bb_dualsim_port;    /* the worker thread's only */

static void
bb_qrtr_dualsim_receive(void *context, uint32_t node, uint32_t port, const void *data, size_t length)
{
	const uint8_t *sdu = static_cast<const uint8_t *>(data);

	(void)context;
	(void)node;
	(void)port;
	if (length < BBQ_SDU_HDR || bb_lock == NULL) {
		return;
	}
	IOLockLock(bb_lock);
	if (sdu[0] == BBQ_RESPONSE && bbq_rd16(sdu + 3) == 0x004Bu && bbq_rd16(sdu + 1) == bb_dualsim.txn) {
		uint32_t err = bbq_qmi_error(sdu, (uint32_t)length);

		bb_dualsim.in_flight = false;
		bb_dualsim.err = err;
		if (err == 0) {
			bb_dualsim.done = true;
			IOLog("annibale-bb: NAS SetDualStandbyPref ActiveSubs=0x3 accepted after %u attempt(s)\n", bb_dualsim.attempts);
		} else {
			IOLog("annibale-bb: NAS SetDualStandbyPref ActiveSubs=0x3 failed (error %u), attempt %u\n", err,
			    bb_dualsim.attempts);
			clock_interval_to_deadline(2, kSecondScale, &bb_dualsim.due);
		}
	}
	IOLockUnlock(bb_lock);
}

/* Both cards present, the primary NAS port bound and its serving system known: tell the modem both subscriptions are active.
 * iOS 23G90 does not send 0x004B itself while the physical second slot is enabled (NX wave6); without it the SM8750 MPSS
 * keeps subscription 1 on the primary's network. TLV 0x14 must be an 8-byte little-endian uint64 (QMI_ERR_MALFORMED_MSG otherwise). */
static void
bb_dualsim_poll(void)
{
	bool send = false;
	uint32_t node = 0, to = 0;
	uint16_t txn = 0;
	uint8_t sdu[18];
	int error;

	IOLockLock(bb_lock);
	if (bb_dualsim.in_flight && mach_absolute_time() >= bb_dualsim.due) {
		bb_dualsim.in_flight = false;
	}
	if (!bb_dualsim.done && !bb_dualsim.in_flight && bb_dualsim.attempts < 8u) {
		if (mach_absolute_time() >= bb_dualsim.due && bb_qmux.mux[0].bound && bb_uim_info.known &&
		    bb_uim_info.nslots >= 2 && bb_uim_info.slot[0].usim.valid && bb_uim_info.slot[1].usim.valid) {
			bb_dualsim.txn = (uint16_t)(bb_dualsim.txn == 0xffffu ? 1u : bb_dualsim.txn + 1u);
			txn = bb_dualsim.txn;
			bb_dualsim.in_flight = true;
			bb_dualsim.attempts++;
			clock_interval_to_deadline(5, kSecondScale, &bb_dualsim.due);
			send = true;
		}
	}
	IOLockUnlock(bb_lock);
	if (!send) {
		return;
	}
	if (bb_dualsim_port == NULL) {
		bb_dualsim_port = annibale_qrtr.open(bb_qrtr_dualsim_receive, NULL, NULL);
		if (bb_dualsim_port == NULL) {
			IOLockLock(bb_lock);
			bb_dualsim.in_flight = false;
			bb_dualsim.attempts--;
			IOLockUnlock(bb_lock);
			return;
		}
	}
	if (annibale_qrtr_mpss_server_find(0x03u, &node, &to) == 0) {
		IOLockLock(bb_lock);
		bb_dualsim.in_flight = false;
		bb_dualsim.attempts--;
		clock_interval_to_deadline(1, kSecondScale, &bb_dualsim.due);
		IOLockUnlock(bb_lock);
		return;
	}
	memset(sdu, 0, sizeof(sdu));
	sdu[0] = BBQ_REQUEST;
	bbq_wr16(sdu + 1, txn);
	bbq_wr16(sdu + 3, 0x004Bu);
	bbq_wr16(sdu + 5, 11u);
	sdu[7] = 0x14;
	bbq_wr16(sdu + 8, 8u);
	sdu[10] = 0x03;
	error = annibale_qrtr.send(bb_dualsim_port, node, to, sdu, (uint32_t)sizeof(sdu));
	IOLockLock(bb_lock);
	if (error != 0) {
		bb_dualsim.in_flight = false;
		bb_dualsim.attempts--;
		clock_interval_to_deadline(1, kSecondScale, &bb_dualsim.due);
	}
	IOLockUnlock(bb_lock);
	if (error == 0) {
		IOLog("annibale-bb: NAS SetDualStandbyPref ActiveSubs=0x3 sent to %u:%u\n", node, to);
	}
}


/* ---------------------------------------------------------- early DSD DDS switch: point the modem's default data subscription at the wanted SIM before attach */
static struct {
	bool done, in_flight;
	uint32_t attempts, err;
	uint16_t txn;
	uint64_t due;
} bb_dsd_early;
static struct annibale_qrtr_port *bb_dsd_early_port;
static uint32_t bb_wds_attach_arg;
static bool bb_wds_attach_ready;

static void
bb_qrtr_dsd_early_receive(void *context, uint32_t node, uint32_t port, const void *data, size_t length)
{
	const uint8_t *sdu = static_cast<const uint8_t *>(data);

	(void)context;
	(void)node;
	(void)port;
	if (length < BBQ_SDU_HDR || bb_lock == NULL) {
		return;
	}
	IOLockLock(bb_lock);
	if (sdu[0] == BBQ_RESPONSE && bbq_rd16(sdu + 3) == 0x004eu && bbq_rd16(sdu + 1) == bb_dsd_early.txn) {
		uint32_t err = bbq_qmi_error(sdu, (uint32_t)length);

		bb_dsd_early.in_flight = false;
		bb_dsd_early.err = err;
		if (err == 0) {
			bb_dsd_early.done = true;
			IOLog("annibale-bb: DSD early switch DDS=%u accepted after %u attempt(s)\n",
			    bb_dsd_early_arg - 1u, bb_dsd_early.attempts);
		} else {
			IOLog("annibale-bb: DSD early switch DDS=%u failed (error %u), attempt %u\n",
			    bb_dsd_early_arg - 1u, err, bb_dsd_early.attempts);
			clock_interval_to_deadline(1, kSecondScale, &bb_dsd_early.due);
		}
	}
	IOLockUnlock(bb_lock);
}

static void
bb_dsd_early_poll(void)
{
	bool send = false;
	uint32_t node = 0, to = 0;
	uint16_t txn = 0;
	uint8_t sdu[21];
	int error;

	if (bb_dsd_early_arg < 1u || bb_dsd_early_arg > 2u) {
		return;
	}
	if (bb_wds_attach_arg == 2u && !bb_wds_attach_ready) {
		return;
	}
	IOLockLock(bb_lock);
	if (bb_dsd_early.in_flight && mach_absolute_time() >= bb_dsd_early.due) {
		bb_dsd_early.in_flight = false;
	}
	if (!bb_dsd_early.done && !bb_dsd_early.in_flight && bb_dsd_early.attempts < 30u &&
	    mach_absolute_time() >= bb_dsd_early.due) {
		bb_dsd_early.txn = (uint16_t)(bb_dsd_early.txn == 0xffffu ? 1u : bb_dsd_early.txn + 1u);
		txn = bb_dsd_early.txn;
		bb_dsd_early.in_flight = true;
		bb_dsd_early.attempts++;
		clock_interval_to_deadline(3, kSecondScale, &bb_dsd_early.due);
		send = true;
	}
	IOLockUnlock(bb_lock);
	if (!send) {
		return;
	}
	if (bb_dsd_early_port == NULL) {
		bb_dsd_early_port = annibale_qrtr.open(bb_qrtr_dsd_early_receive, NULL, NULL);
		if (bb_dsd_early_port == NULL) {
			IOLockLock(bb_lock);
			bb_dsd_early.in_flight = false;
			bb_dsd_early.attempts--;
			clock_interval_to_deadline(1, kSecondScale, &bb_dsd_early.due);
			IOLockUnlock(bb_lock);
			return;
		}
	}
	if (annibale_qrtr_mpss_server_find(0x2au, &node, &to) == 0) {
		IOLockLock(bb_lock);
		bb_dsd_early.in_flight = false;
		bb_dsd_early.attempts--;
		clock_interval_to_deadline(1, kSecondScale, &bb_dsd_early.due);
		IOLockUnlock(bb_lock);
		return;
	}
	memset(sdu, 0, sizeof(sdu));
	sdu[0] = BBQ_REQUEST;
	bbq_wr16(sdu + 1, txn);
	bbq_wr16(sdu + 3, 0x004eu);
	bbq_wr16(sdu + 5, 14u);
	sdu[7] = 0x01;
	bbq_wr16(sdu + 8, 4u);
	bbq_wr32(sdu + 10, bb_dsd_early_arg - 1u);
	sdu[14] = 0x10;
	bbq_wr16(sdu + 15, 4u);
	bbq_wr32(sdu + 17, 0u);
	error = annibale_qrtr.send(bb_dsd_early_port, node, to, sdu, (uint32_t)sizeof(sdu));
	IOLockLock(bb_lock);
	if (error != 0) {
		bb_dsd_early.in_flight = false;
		bb_dsd_early.attempts--;
		clock_interval_to_deadline(1, kSecondScale, &bb_dsd_early.due);
	}
	IOLockUnlock(bb_lock);
	if (error == 0) {
		IOLog("annibale-bb: DSD early switch DDS=%u sent to %u:%u\n", bb_dsd_early_arg - 1u, node, to);
	}
}

/* Apple's other private messages: each (service, message) is logged once and answered unsupported. */
static void
bb_private(uint32_t channel, const struct bbq_result &r, const uint8_t *sdu)
{
	uint32_t key = (uint32_t)r.service << 16 | r.message, n;
	bool seen = false;

	if (bb_bsp(channel, r, sdu)) {
		return;
	}
	/*
	 * Apple private AUDIO (0xe1): NotifyIpVersion 0x0038 (AVCRTPStackController treats non-zero as RTPManager::stackError) and
	 * the voice control requests CommCenter sends on the AP media stack path: SendCallEvent 0x0033, CodecChangeCbRegister
	 * 0x0034, SetVoiceMute 0x003b, SetSourceGain 0x0023, GetVocoderType 0x002f (NX Q3 AUDIO set). Success with no TLV; the
	 * rest of AUDIO and all other private services (including MS 0x52 and MAVIMS beyond 0x0001) answer NOT_SUPPORTED.
	 */
	if (r.service == 0xe1u &&
	    (r.message == 0x0038u || r.message == 0x0033u || r.message == 0x0034u || r.message == 0x003bu ||
	     r.message == 0x0023u || r.message == 0x002fu)) {
		n = bbq_service_message(BBQ_RESPONSE, bbq_rd16(sdu + 1), r.message, r.service, r.cid, 0u, NULL, 0, bb_out, sizeof(bb_out));
		if (n != 0) {
			bb_push(channel, bb_out, n);
		}
		return;
	}
	/* MAVIMS (0xe6) SendSipPacketInfo 0x0001 is acknowledged; the service is otherwise not supported. */
	if (r.service == 0xe6u && r.message == 0x0001u) {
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

/* ---------------------------------------------------------- WDS Set Attach APN for the second subscription */
extern "C" void annibale_bb_synth_attach_connected(uint32_t slot, uint32_t cid, uint8_t ip_ver);
extern "C" void annibale_bb_synth_attach_0c6(uint32_t slot, uint32_t cid);
static uint32_t bb_wds_attach_seen_0c6;
static struct {
	bool started, bind_in_flight, bind_done, mux_in_flight, mux_done, set_in_flight, set_done, seen_0c6, synth_done;
	bool start_sent, start_in_flight, start_done, host_attach_sent, host_start_queued, host_start_sent, host_start_ok;
	uint32_t bind_attempts, mux_attempts, set_attempts, bind_err, mux_err, set_err, start_err, host_start_cid, host_start_err;
	uint16_t next_txn, bind_txn, mux_txn, set_txn, start_txn;
	uint64_t start_due, bind_due, bind_deadline, mux_due, mux_deadline, set_due, set_deadline, synth_due, ready_due, host_start_due;
} bb_wds_attach;
static struct annibale_qrtr_port *bb_wds_attach_port;

static void
bb_qrtr_wds_attach_receive(void *context, uint32_t node, uint32_t port, const void *data, size_t length)
{
	const uint8_t *sdu = static_cast<const uint8_t *>(data);
	uint32_t msg, err;
	uint16_t txn;

	(void)context;
	(void)node;
	(void)port;
	if (length < BBQ_SDU_HDR || bb_lock == NULL) {
		return;
	}
	msg = bbq_rd16(sdu + 3);
	txn = bbq_rd16(sdu + 1);
	err = bbq_qmi_error(sdu, (uint32_t)length);
	IOLockLock(bb_lock);
	if (sdu[0] == BBQ_RESPONSE && msg == 0x00afu && txn == bb_wds_attach.bind_txn) {
		bb_wds_attach.bind_in_flight = false;
		bb_wds_attach.bind_err = err;
		if (err == 0) {
			bb_wds_attach.bind_done = true;
			IOLog("annibale-bb: WDS attach bind sub2 accepted txn=%u\n", txn);
		} else {
			clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.bind_due);
			IOLog("annibale-bb: WDS attach bind sub2 failed error=%u txn=%u\n", err, txn);
		}
	} else if (sdu[0] == BBQ_RESPONSE && msg == 0x00a2u && txn == bb_wds_attach.mux_txn) {
		bb_wds_attach.mux_in_flight = false;
		bb_wds_attach.mux_err = err;
		if (err == 0) {
			bb_wds_attach.mux_done = true;
			clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.set_due);
			IOLog("annibale-bb: WDS attach bind mux 4 sub2 accepted txn=%u\n", txn);
		} else if (err == 48u) {
			bb_wds_attach.mux_done = true;
			clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.set_due);
			IOLog("annibale-bb: WDS attach bind mux unsupported error=48, skipping\n");
		} else {
			clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.mux_due);
			IOLog("annibale-bb: WDS attach bind mux sub2 failed error=%u txn=%u\n", err, txn);
		}
	} else if (sdu[0] == BBQ_RESPONSE && msg == 0x00c8u && txn == bb_wds_attach.set_txn) {
		bb_wds_attach.set_in_flight = false;
		bb_wds_attach.set_err = err;
		if (err == 0) {
			bb_wds_attach.set_done = true;
			clock_interval_to_deadline(10, kSecondScale, &bb_wds_attach.ready_due);
			IOLog("annibale-bb: WDS 0x00c8 attach APN 3gnet sub2 accepted txn=%u\n", txn);
		} else {
			clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.set_due);
			IOLog("annibale-bb: WDS 0x00c8 attach APN sub2 failed error=%u txn=%u\n", err, txn);
		}
	} else if (sdu[0] == BBQ_RESPONSE && msg == 0x0020u && (txn & 0x8000u)) {
		uint32_t hcid = (uint32_t)((txn >> 4) & 0x0fu);
		bb_wds_attach.host_start_err = err;
		bb_wds_attach.host_start_cid = hcid;
		if (err == 0) {
			bb_wds_attach.host_start_ok = true;
			IOLog("annibale-bb: WDS 0x0020 host start cid=%u accepted txn=%u\n", hcid, txn);
		} else {
			IOLog("annibale-bb: WDS 0x0020 host start cid=%u failed error=%u txn=%u\n", hcid, err, txn);
		}
	} else if (sdu[0] == BBQ_RESPONSE && msg == 0x0020u && txn == bb_wds_attach.start_txn) {
		bb_wds_attach.start_in_flight = false;
		bb_wds_attach.start_err = err;
		if (err == 0) {
			bb_wds_attach.start_done = true;
			clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.synth_due);
			IOLog("annibale-bb: WDS 0x0020 start sub2 accepted txn=%u\n", txn);
		} else {
			IOLog("annibale-bb: WDS 0x0020 start sub2 failed error=%u txn=%u\n", err, txn);
		}
	} else if (sdu[0] == BBQ_INDICATION && msg == 0x00c6u) {
		bb_wds_attach.seen_0c6 = true;
		bb_wds_attach_seen_0c6++;
		IOLog("annibale-bb: WDS 0x00c6 attach APN params indication on sub2 port len=%u\n", (unsigned)length);
	}
	IOLockUnlock(bb_lock);
}

static bool
bb_wds_attach_host_send_all(const uint8_t *base_sdu, uint32_t len, uint16_t seq)
{
	struct bbq_result r;
	int sent = 0;

	IOLockLock(bb_lock);
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		const struct bbq_client *c = &bb_qmux.client[i];
		if (c->state == BBQ_OPEN && c->service == BBQ_SERVICE_WDS && c->subscription == 1u) {
			uint8_t sdu[64];
			uint16_t t = (uint16_t)(0x8000u | ((uint32_t)c->cid << 4) | (seq & 0x0fu));
			if (len > sizeof(sdu)) {
				continue;
			}
			memcpy(sdu, base_sdu, len);
			bbq_wr16(sdu + 1, t);
			memset(&r, 0, sizeof(r));
			r.slot = (int)i;
			r.node = c->node;
			r.port = c->port;
			r.len = len;
			r.channel = c->channel;
			r.service = c->service;
			r.cid = c->cid;
			r.subscription = c->subscription;
			bb_queue_tx(r, sdu);
			sent++;
			IOLog("annibale-bb: WDS host start queued slot=%d cid=%u sub=%u txn=%u\n",
			    (int)i, c->cid, c->subscription, t);
		}
	}
	IOLockUnlock(bb_lock);
	return sent > 0;
}

static void
bb_wds_attach_poll(void)
{
	bool send_bind = false, send_mux = false, send_set = false, send_start = false, send_host = false, send_host_attach = false;
	uint16_t txn = 0, set_type = 0;
	uint32_t node = 0, to = 0;
	uint64_t now;
	int error;
	int synth_slot = -1;
	uint8_t synth_cid = 0;

	if (bb_wds_attach_arg < 1u || bb_wds_attach_arg > 2u) {
		return;
	}
	IOLockLock(bb_lock);
	if (!bb_wds_attach.started &&
	    ((bb_wds_attach_arg == 2u && bb_dsds[1].ps == 1u) ||
	     (bb_wds_attach_arg == 1u && bb_dsds[0].ps == 1u && bb_dsds[1].ps == 1u))) {
		bb_wds_attach.started = true;
		clock_interval_to_deadline(bb_wds_attach_arg == 2u ? 1 : 5, kSecondScale, &bb_wds_attach.start_due);
		bb_wds_attach.bind_due = bb_wds_attach.start_due;
	}
	now = mach_absolute_time();
	if (bb_wds_attach.set_done && !bb_wds_attach_ready && now >= bb_wds_attach.ready_due) {
		bb_wds_attach_ready = true;
	}
	if (bb_wds_attach_ready && !bb_wds_attach.start_sent && !bb_wds_attach.start_in_flight && now >= bb_wds_attach.ready_due) {
		if (++bb_wds_attach.next_txn == 0) bb_wds_attach.next_txn = 1;
		bb_wds_attach.start_txn = bb_wds_attach.next_txn;
		bb_wds_attach.start_sent = true;
		bb_wds_attach.start_in_flight = true;
		clock_interval_to_deadline(3, kSecondScale, &bb_wds_attach.start_due);
		send_start = true;
		txn = bb_wds_attach.start_txn;
	}
	if (bb_wds_attach.start_sent && !bb_wds_attach.host_attach_sent && bb_wds_attach.start_err != 0) {
		bb_wds_attach.host_attach_sent = true;
		clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.host_start_due);
		send_host_attach = true;
	} else if (bb_wds_attach.host_attach_sent && !bb_wds_attach.host_start_queued && now >= bb_wds_attach.host_start_due) {
		bb_wds_attach.host_start_queued = true;
		send_host = true;
	}
	if (bb_wds_attach_ready && !bb_wds_attach.synth_done &&
	    (bb_wds_attach.host_start_sent || bb_wds_attach.start_done) && now >= bb_wds_attach.synth_due) {
		int best = -1;
		uint8_t best_cid = 0;
		for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
			const struct bbq_client *c = &bb_qmux.client[i];
			if (c->state == BBQ_OPEN && c->service == BBQ_SERVICE_WDS && c->subscription == 1u &&
			    (best < 0 || c->cid > best_cid)) {
				best = (int)i;
				best_cid = c->cid;
			}
		}
		if (best >= 0) {
			bb_wds_attach.synth_done = true;
			synth_slot = best;
			synth_cid = best_cid;
		}
	}
	if (bb_wds_attach.bind_in_flight && now >= bb_wds_attach.bind_deadline) {
		bb_wds_attach.bind_in_flight = false;
		clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.bind_due);
	}
	if (bb_wds_attach.mux_in_flight && now >= bb_wds_attach.mux_deadline) {
		bb_wds_attach.mux_in_flight = false;
		clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.mux_due);
	}
	if (bb_wds_attach.set_in_flight && now >= bb_wds_attach.set_deadline) {
		bb_wds_attach.set_in_flight = false;
		clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.set_due);
	}
	if (bb_wds_attach.started && !bb_wds_attach.bind_done && !bb_wds_attach.bind_in_flight &&
	    bb_wds_attach.bind_attempts < 12u && now >= bb_wds_attach.bind_due) {
		if (++bb_wds_attach.next_txn == 0) {
			bb_wds_attach.next_txn = 1;
		}
		bb_wds_attach.bind_txn = bb_wds_attach.next_txn;
		bb_wds_attach.bind_in_flight = true;
		bb_wds_attach.bind_attempts++;
		clock_interval_to_deadline(3, kSecondScale, &bb_wds_attach.bind_deadline);
		send_bind = true;
		txn = bb_wds_attach.bind_txn;
	} else if (bb_wds_attach.bind_done && !bb_wds_attach.mux_done && !bb_wds_attach.mux_in_flight &&
	    bb_wds_attach.mux_attempts < 12u && now >= bb_wds_attach.mux_due) {
		if (++bb_wds_attach.next_txn == 0) {
			bb_wds_attach.next_txn = 1;
		}
		bb_wds_attach.mux_txn = bb_wds_attach.next_txn;
		bb_wds_attach.mux_in_flight = true;
		bb_wds_attach.mux_attempts++;
		clock_interval_to_deadline(3, kSecondScale, &bb_wds_attach.mux_deadline);
		send_mux = true;
		txn = bb_wds_attach.mux_txn;
	} else if (bb_wds_attach.mux_done && !bb_wds_attach.set_done && !bb_wds_attach.set_in_flight &&
	    bb_wds_attach.set_attempts < 48u && now >= bb_wds_attach.set_due) {
		if (++bb_wds_attach.next_txn == 0) {
			bb_wds_attach.next_txn = 1;
		}
		bb_wds_attach.set_txn = bb_wds_attach.next_txn;
		bb_wds_attach.set_in_flight = true;
		bb_wds_attach.set_attempts++;
		clock_interval_to_deadline(3, kSecondScale, &bb_wds_attach.set_deadline);
		send_set = true;
		txn = bb_wds_attach.set_txn;
	} else if (bb_wds_attach_ready && !bb_wds_attach.start_sent && !bb_wds_attach.start_in_flight && now >= bb_wds_attach.start_due) {
		if (++bb_wds_attach.next_txn == 0) bb_wds_attach.next_txn = 1;
		bb_wds_attach.start_txn = bb_wds_attach.next_txn;
		bb_wds_attach.start_sent = true;
		bb_wds_attach.start_in_flight = true;
		clock_interval_to_deadline(3, kSecondScale, &bb_wds_attach.start_due);
		send_start = true;
		txn = bb_wds_attach.start_txn;
	}
	IOLockUnlock(bb_lock);
	if (synth_slot >= 0) {
		annibale_bb_synth_attach_0c6((uint32_t)synth_slot, synth_cid);
		/* Both families: the IPv6 WDS context ignores a connected indication tagged IPv4. */
		annibale_bb_synth_attach_connected((uint32_t)synth_slot, synth_cid, 4u);
		annibale_bb_synth_attach_connected((uint32_t)synth_slot, synth_cid, 6u);
	}
	if (!send_bind && !send_mux && !send_set && !send_start && !send_host && !send_host_attach) {
		return;
	}
	if (send_host_attach) {
		static const uint8_t host_attach_sdu[56] = {
			0x00, 0x00, 0x00, 0xc8, 0x00, 0x31, 0x00,
			0x11, 0x01, 0x00, 0x03,
			0x41, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x48, 0x01, 0x00, 0x00,
			0xdd, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x14, 0x05, 0x00, 0x33, 0x67, 0x6e, 0x65, 0x74,
			0x1f, 0x01, 0x00, 0x00,
			0x90, 0x01, 0x00, 0x00,
			0x91, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00
		};
		if (bb_wds_attach_host_send_all(host_attach_sdu, sizeof(host_attach_sdu), 1u)) {
			IOLog("annibale-bb: WDS 0x00c8 attach APN host sent sub2\n");
		}
		return;
	}
	if (send_host) {
		/* Private WDS client rejected Start Network; retry on the host WDS client. */
		uint8_t host_start_sdu[34] = {
			0x00, 0x00, 0x00, 0x20, 0x00, 0x1b, 0x00,
			0x31, 0x01, 0x00, 0x00,
			0x35, 0x01, 0x00, 0x01,
			0x3e, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x14, 0x05, 0x00, 0x33, 0x67, 0x6e, 0x65, 0x74
		};
		if (bb_wds_attach_host_send_all(host_start_sdu, sizeof(host_start_sdu), 2u)) {
			IOLockLock(bb_lock);
			bb_wds_attach.host_start_sent = true;
			clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.synth_due);
			IOLockUnlock(bb_lock);
			IOLog("annibale-bb: WDS 0x0020 start host retry sent sub2\n");
		}
		return;
	}
	if (bb_wds_attach_port == NULL) {
		bb_wds_attach_port = annibale_qrtr.open(bb_qrtr_wds_attach_receive, NULL, NULL);
		if (bb_wds_attach_port == NULL) {
			IOLockLock(bb_lock);
			if (send_bind) bb_wds_attach.bind_in_flight = false; else if (send_set) bb_wds_attach.set_in_flight = false; else bb_wds_attach.start_in_flight = false;
			IOLockUnlock(bb_lock);
			return;
		}
	}
	if (annibale_qrtr_mpss_server_find(0x01u, &node, &to) == 0) {
		IOLockLock(bb_lock);
		if (send_bind) {
			bb_wds_attach.bind_in_flight = false;
			clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.bind_due);
		} else if (send_mux) {
			bb_wds_attach.mux_in_flight = false;
			clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.mux_due);
		} else if (send_set) {
			bb_wds_attach.set_in_flight = false;
			clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.set_due);
		} else {
			bb_wds_attach.start_sent = false;
			bb_wds_attach.start_in_flight = false;
			clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.start_due);
		}
		IOLockUnlock(bb_lock);
		return;
	}
	{
		static const uint8_t mux_sdu[11] = {
			0x00, 0x00, 0x00, 0xa2, 0x00, 0x04, 0x00,
			0x11, 0x01, 0x00, 0x04
		};
		static const uint8_t bind_sdu[21] = {
			0x00, 0x00, 0x00, 0xaf, 0x00, 0x0e, 0x00,
			0x01, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00,
			0x10, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00
		};
		/* WDS 0x00c8 Set Attach APN Parameters, matching CommCenter's AttachAPN driver:
		 * IP family 3, APN 3gnet, profile 7, as seen in ccoslog12. */
		static const uint8_t start_sdu[26] = {
			0x00, 0x00, 0x00, 0x20, 0x00, 0x13, 0x00,
			0x31, 0x01, 0x00, 0x06,
			0x35, 0x01, 0x00, 0x01,
			0x3e, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
		};
		static const uint8_t attach_sdu[56] = {
			0x00, 0x00, 0x00, 0xc8, 0x00, 0x31, 0x00,
			0x11, 0x01, 0x00, 0x03,
			0x41, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x48, 0x01, 0x00, 0x00,
			0xdd, 0x08, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x14, 0x05, 0x00, 0x33, 0x67, 0x6e, 0x65, 0x74,
			0x1f, 0x01, 0x00, 0x00,
			0x90, 0x01, 0x00, 0x00,
			0x91, 0x04, 0x00, 0x01, 0x00, 0x00, 0x00
		};
		uint8_t sdu[57];
		uint32_t len;

		if (send_mux) {
			memcpy(sdu, mux_sdu, sizeof(mux_sdu));
			len = sizeof(mux_sdu);
			set_type = 0x00a2;
		} else if (send_bind) {
			memcpy(sdu, bind_sdu, sizeof(bind_sdu));
			len = sizeof(bind_sdu);
		} else if (send_set) {
			memcpy(sdu, attach_sdu, sizeof(attach_sdu));
			len = sizeof(attach_sdu);
			set_type = 0x0000;
		} else {
			memcpy(sdu, start_sdu, sizeof(start_sdu));
			len = sizeof(start_sdu);
			set_type = 0x0020;
		}
		bbq_wr16(sdu + 1, txn);
		error = annibale_qrtr.send(bb_wds_attach_port, node, to, sdu, len);
		if (error != 0) {
			IOLockLock(bb_lock);
			if (send_bind) {
				bb_wds_attach.bind_in_flight = false;
				clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.bind_due);
			} else if (send_mux) {
				bb_wds_attach.mux_in_flight = false;
				clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.mux_due);
			} else if (send_set) {
				bb_wds_attach.set_in_flight = false;
				clock_interval_to_deadline(1, kSecondScale, &bb_wds_attach.set_due);
			} else {
				bb_wds_attach.start_sent = false;
				bb_wds_attach.start_in_flight = false;
				clock_interval_to_deadline(2, kSecondScale, &bb_wds_attach.start_due);
			}
			IOLockUnlock(bb_lock);
		} else {
			IOLog("annibale-bb: WDS attach %s sent sub2 txn=%u type=0x%04x to %u:%u\n",
			    send_mux ? "0x00a2 mux4" : (send_bind ? "bind" : (send_set ? "0x00c8 3gnet" : "0x0020 start")), txn, set_type, node, to);
			if (send_set) {
				IOLockLock(bb_lock);
				bb_wds_attach.set_done = true;
				bb_wds_attach.set_in_flight = false;
				clock_interval_to_deadline(10, kSecondScale, &bb_wds_attach.ready_due);
				IOLockUnlock(bb_lock);
			}
		}
	}
}
