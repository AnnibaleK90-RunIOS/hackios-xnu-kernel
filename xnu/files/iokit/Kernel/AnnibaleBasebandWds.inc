/* DPM and WDA share one QRTR client for the lifetime of format negotiation. */

/* A DPM Open Port SDU: one hardware data port (TLV 0x11: count, endpoint type, iface, rx/tx pipe numbers). 0 if it does not fit. */
static inline uint32_t
bbq_dpm_encode_open_port(uint8_t *out, uint32_t room, uint32_t txn, uint32_t ep_type, uint32_t iface_id,
    uint32_t rx_ep, uint32_t tx_ep)
{
	if (room < BBQ_SDU_HDR + 20u) {
		return 0;
	}
	out[0] = BBQ_REQUEST;
	bbq_wr16(out + 1, txn);
	bbq_wr16(out + 3, BBQ_DPM_OPEN_PORT);
	bbq_wr16(out + 5, 20u);
	out[7] = 0x11;
	bbq_wr16(out + 8, 17u);
	out[10] = 1;
	bbq_wr32(out + 11, ep_type);
	bbq_wr32(out + 15, iface_id);
	bbq_wr32(out + 19, rx_ep);
	bbq_wr32(out + 23, tx_ep);
	return BBQ_SDU_HDR + 20u;
}

/* The Operation Result TLV of an Open Port response, matched by transaction. 0 when it does not parse. */
static inline int
bbq_dpm_parse_open_rsp(const uint8_t *sdu, uint32_t n, uint32_t expect_txn, uint16_t *result, uint16_t *error)
{
	uint32_t status, code;

	if (n < BBQ_SDU_HDR || sdu[0] != BBQ_RESPONSE || bbq_rd16(sdu + 1) != expect_txn ||
	    bbq_rd16(sdu + 3) != BBQ_DPM_OPEN_PORT || !bbq_wds_result(sdu, n, &status, &code)) {
		return 0;
	}
	*result = (uint16_t)status;
	*error = (uint16_t)code;
	return 1;
}


/* One endpoint's data format as reported by WDA GetDataFormat; `seen` bits name the TLVs that were present. */
struct bbq_wda_format {
	uint16_t result, error;
	uint8_t qos_fmt, flow_ctrl;
	uint32_t llp, ul_agg, dl_agg, dl_max_dgram, dl_max_size, ul_max_dgram, ul_max_size, dl_min_pad;
	uint32_t seen; /* 1<<0: 0x10, 1: 0x11, 2: 0x12, 3: 0x13, 4: 0x15, 5: 0x16, 6: 0x17, 7: 0x18, 8: 0x1a, 9: 0x1b */
};

/* Parse one GetDataFormat response SDU into `fmt` (zeroed first), matched by transaction. 0 when it does not parse. */
static inline int
bbq_wda_parse_format(const uint8_t *sdu, uint32_t n, uint32_t expect_txn, struct bbq_wda_format *fmt)
{
	uint32_t result, error, off;

	__builtin_memset(fmt, 0, sizeof(*fmt));
	if (n < BBQ_SDU_HDR || sdu[0] != BBQ_RESPONSE || bbq_rd16(sdu + 1) != expect_txn ||
	    bbq_rd16(sdu + 3) != BBQ_WDA_GET_DATA_FORMAT || !bbq_wds_result(sdu, n, &result, &error)) {
		return 0;
	}
	fmt->result = (uint16_t)result;
	fmt->error = (uint16_t)error;
	off = BBQ_SDU_HDR;
	while (off + 3u <= n) {
		uint32_t type = sdu[off], len = bbq_rd16(sdu + off + 1), bit;

		switch (type) {
		case 0x10: bit = 0u; if (len >= 1u) fmt->qos_fmt = sdu[off + 3]; break;
		case 0x11: bit = 1u; if (len >= 4u) fmt->llp = bbq_rd32(sdu + off + 3); break;
		case 0x12: bit = 2u; if (len >= 4u) fmt->ul_agg = bbq_rd32(sdu + off + 3); break;
		case 0x13: bit = 3u; if (len >= 4u) fmt->dl_agg = bbq_rd32(sdu + off + 3); break;
		case 0x15: bit = 4u; if (len >= 4u) fmt->dl_max_dgram = bbq_rd32(sdu + off + 3); break;
		case 0x16: bit = 5u; if (len >= 4u) fmt->dl_max_size = bbq_rd32(sdu + off + 3); break;
		case 0x17: bit = 6u; if (len >= 4u) fmt->ul_max_dgram = bbq_rd32(sdu + off + 3); break;
		case 0x18: bit = 7u; if (len >= 4u) fmt->ul_max_size = bbq_rd32(sdu + off + 3); break;
		case 0x1a: bit = 8u; if (len >= 4u) fmt->dl_min_pad = bbq_rd32(sdu + off + 3); break;
		case 0x1b: bit = 9u; if (len >= 1u) fmt->flow_ctrl = sdu[off + 3]; break;
		default: bit = 32u; break;
		}
		if (bit < 32u) {
			if (len != ((bit == 0 || bit == 9) ? 1u : 4u) || (fmt->seen & (1u << bit))) {
				return 0;
			}
			fmt->seen |= 1u << bit;
		}
		off += 3u + len;
	}
	return 1;
}

/* Open the port before checking or changing its data format. */
enum bb_wds_seq_phase {
	BB_WDS_SEQ_IDLE = 0, BB_WDS_SEQ_DPM, BB_WDS_SEQ_GET, BB_WDS_SEQ_SET, BB_WDS_SEQ_VERIFY, BB_WDS_SEQ_DONE
};
enum bb_wds_seq_event {
	BB_WDS_SEQ_EV_NONE = 0, BB_WDS_SEQ_EV_DPM_OK, BB_WDS_SEQ_EV_DPM_FAIL, BB_WDS_SEQ_EV_GET_BUILT,
	BB_WDS_SEQ_EV_GET_UNBUILT, BB_WDS_SEQ_EV_SET_DONE, BB_WDS_SEQ_EV_VERIFY_OK, BB_WDS_SEQ_EV_VERIFY_FAIL,
	BB_WDS_SEQ_EV_TIMEOUT
};

/* Pure transition table for the sequence (host-tested by extraction from this file). */
static int
bb_wds_seq_decide(int phase, int event)
{
	switch (phase) {
	case BB_WDS_SEQ_DPM:
		return event == BB_WDS_SEQ_EV_DPM_OK ? BB_WDS_SEQ_GET : BB_WDS_SEQ_DONE;
	case BB_WDS_SEQ_GET:
		return event == BB_WDS_SEQ_EV_GET_BUILT ? BB_WDS_SEQ_DONE :
		    event == BB_WDS_SEQ_EV_GET_UNBUILT ? BB_WDS_SEQ_SET : BB_WDS_SEQ_DONE;
	case BB_WDS_SEQ_SET:
		return event == BB_WDS_SEQ_EV_SET_DONE ? BB_WDS_SEQ_VERIFY : BB_WDS_SEQ_DONE;
	case BB_WDS_SEQ_VERIFY:
		return BB_WDS_SEQ_DONE;
	default:
		return phase;
	}
}

/* Match the raw IP and QMAP v1 framing actually configured by this bridge. */
static int
bb_wds_format_verified(const struct bbq_wda_format *fmt)
{
	return fmt->result == 0 && (fmt->seen & 0x0eu) == 0x0eu && fmt->llp == 2u &&
	    fmt->ul_agg == 5u && fmt->dl_agg == 5u;
}

/*
 * SetDataFormat SDU with this kernel's parameters: link RAW_IP, QMAP v1 aggregation (NX default when
 * the GET reading reports none usable; also the framing this IPA emits), DL bound 32 datagrams by
 * IPA_FRAME_MAX (2048; NX analog is its 8192 RX buffer), UL bound 1 datagram/2048 B, embedded
 * endpoint 4:1, QoS TLV omitted (firmware rejects it). 0 if it does not fit.
 */
static uint32_t
bb_wds_encode_set_format(uint8_t *out, uint32_t room, uint32_t txn)
{
	uint8_t *t = out + BBQ_SDU_HDR;
	uint32_t tl = 0;

	if (room < BBQ_SDU_HDR + 60u) {
		return 0;
	}
	out[0] = BBQ_REQUEST;
	bbq_wr16(out + 1, txn);
	bbq_wr16(out + 3, 0x0020u);
	t[tl++] = 0x11; bbq_wr16(t + tl, 4); tl += 2; bbq_wr32(t + tl, 2u); tl += 4;
	t[tl++] = 0x12; bbq_wr16(t + tl, 4); tl += 2; bbq_wr32(t + tl, 5u); tl += 4;
	t[tl++] = 0x13; bbq_wr16(t + tl, 4); tl += 2; bbq_wr32(t + tl, 5u); tl += 4;
	t[tl++] = 0x15; bbq_wr16(t + tl, 4); tl += 2; bbq_wr32(t + tl, 32u); tl += 4;
	t[tl++] = 0x16; bbq_wr16(t + tl, 4); tl += 2; bbq_wr32(t + tl, 2048u); tl += 4;
	t[tl++] = 0x17; bbq_wr16(t + tl, 8); tl += 2; bbq_wr32(t + tl, BBQ_WDA_EP_EMBEDDED); tl += 4;
	bbq_wr32(t + tl, BBQ_WDA_IFACE_EMBEDDED); tl += 4;
	t[tl++] = 0x1b; bbq_wr16(t + tl, 4); tl += 2; bbq_wr32(t + tl, 1u); tl += 4;
	t[tl++] = 0x1c; bbq_wr16(t + tl, 4); tl += 2; bbq_wr32(t + tl, 2048u); tl += 4;
	bbq_wr16(out + 5, tl);
	return BBQ_SDU_HDR + tl;
}

static struct annibale_qrtr_port *bb_wds_format_port;
static uint32_t bb_wds_seq_dpm_node, bb_wds_seq_dpm_server_port, bb_wds_seq_wda_node, bb_wds_seq_wda_server_port;
static unsigned bb_wds_format_tries;
static int bb_wds_seq_phase;
static bool bb_wds_format_want, bb_wds_format_ok;

extern "C" bool annibale_ipa_data_ready(void);

/* Called with bb_lock held. A failed negotiation must not stall all other QMUX traffic. */
static int
bb_wds_format_status(void)
{
	if (!annibale_ipa_data_ready()) {
		if (bb_wds_seq_phase == BB_WDS_SEQ_DONE) {
			return EIO;
		}
		bb_wds_format_want = true;
		return EINPROGRESS;
	}
	if (bb_wds_seq_phase == BB_WDS_SEQ_DONE) {
		return bb_wds_format_ok ? 0 : EIO;
	}
	bb_wds_format_want = true;
	return EINPROGRESS;
}

static void
bb_wds_modem_reset(void)
{
	struct annibale_qrtr_port *port;

	IOLockLock(bb_lock);
	bb_wds_format_ok = false;
	bb_wds_format_tries = 0;
	bb_wds_format_want = false;
	bb_wds_seq_phase = BB_WDS_SEQ_IDLE;
	port = bb_wds_format_port;
	bb_wds_format_port = NULL;
	IOLockUnlock(bb_lock);
	if (port != NULL) {
		annibale_qrtr.close(port);
	}
}

static void bb_wds_seq_send(int phase);

/* The port belongs to this one negotiation. */
static void
bb_wds_seq_finish(int verified, const char *what)
{
	struct annibale_qrtr_port *port;

	IOLockLock(bb_lock);
	bb_wds_seq_phase = BB_WDS_SEQ_DONE;
	bb_wds_format_ok = verified != 0;
	bb_wds_format_want = false;
	port = bb_wds_format_port;
	bb_wds_format_port = NULL;
	IOLockUnlock(bb_lock);
	IOLog("annibale-bb: WDA format sequence %s (%s)\n", what, verified ? "verified" : "failed");
	if (port != NULL) {
		annibale_qrtr.close(port);
	}
}

static void
bb_wds_seq_receive(void *context, uint32_t node, uint32_t port, const void *data, size_t length)
{
	struct bbq_wda_format fmt = {};
	uint16_t r16 = 0, e16 = 0;
	struct annibale_qrtr_port *my_port;
	const uint8_t *sdu = static_cast<const uint8_t *>(data);
	uint32_t n = (uint32_t)length, result = 0, error = 0;
	uint32_t want_node, want_port;
	int phase, event;

	(void)context;
	if (bb_lock == NULL) {
		return;
	}
	IOLockLock(bb_lock);
	my_port = bb_wds_format_port;
	phase = bb_wds_seq_phase;
	want_node = phase == BB_WDS_SEQ_DPM ? bb_wds_seq_dpm_node : bb_wds_seq_wda_node;
	want_port = phase == BB_WDS_SEQ_DPM ? bb_wds_seq_dpm_server_port : bb_wds_seq_wda_server_port;
	if (my_port == NULL || phase <= BB_WDS_SEQ_IDLE || phase >= BB_WDS_SEQ_DONE ||
	    node != want_node || port != want_port || n < BBQ_SDU_HDR ||
	    sdu[0] != BBQ_RESPONSE || bbq_rd16(sdu + 1) != (uint32_t)phase) {
		IOLockUnlock(bb_lock);
		return;
	}
	switch (phase) {
	case BB_WDS_SEQ_DPM: {
		if (!bbq_dpm_parse_open_rsp(sdu, n, phase, &r16, &e16)) {
			IOLockUnlock(bb_lock);
			return;
		}

		result = r16;
		error = e16;
		event = (r16 == 0u || (r16 == 1u && e16 == 0x1au)) ? BB_WDS_SEQ_EV_DPM_OK : BB_WDS_SEQ_EV_DPM_FAIL;
		break;
	}
	case BB_WDS_SEQ_GET:
	case BB_WDS_SEQ_VERIFY:
		if (!bbq_wda_parse_format(sdu, n, phase, &fmt)) {
			IOLockUnlock(bb_lock);
			return;
		} else if (phase == BB_WDS_SEQ_GET) {
			event = bb_wds_format_verified(&fmt) ? BB_WDS_SEQ_EV_GET_BUILT : BB_WDS_SEQ_EV_GET_UNBUILT;
		} else {
			event = bb_wds_format_verified(&fmt) ? BB_WDS_SEQ_EV_VERIFY_OK : BB_WDS_SEQ_EV_VERIFY_FAIL;
		}
		break;
	case BB_WDS_SEQ_SET:
		if (bbq_rd16(sdu + 3) != 0x0020u || bbq_wds_result(sdu, n, &result, &error) == 0) {
			IOLockUnlock(bb_lock);
			return;
		} else {
			event = BB_WDS_SEQ_EV_SET_DONE;
		}
		break;
	default:
		event = BB_WDS_SEQ_EV_TIMEOUT;
		break;
	}
	bb_wds_seq_phase = bb_wds_seq_decide(phase, event);
	bb_wds_format_tries = 0;
	IOLockUnlock(bb_lock);

	switch (phase) {
	case BB_WDS_SEQ_DPM:
		IOLog("annibale-bb: DPM OPEN_PORT (seq) result=%u error=%u\n", result, error);
		break;
	case BB_WDS_SEQ_GET:
		IOLog("annibale-bb: WDA GET (seq) result=%u error=%u llp=%u ul_agg=%u dl_agg=%u\n",
		    fmt.result, fmt.error, fmt.llp, fmt.ul_agg, fmt.dl_agg);
		break;
	case BB_WDS_SEQ_SET:
		IOLog("annibale-bb: WDA SET_DATA_FORMAT (seq) result=%u error=%u\n", result, error);
		break;
	case BB_WDS_SEQ_VERIFY:
		IOLog("annibale-bb: WDA GET verify (seq) result=%u error=%u llp=%u ul_agg=%u dl_agg=%u\n",
		    fmt.result, fmt.error, fmt.llp, fmt.ul_agg, fmt.dl_agg);
		break;
	default:
		break;
	}
	if (bb_wds_seq_phase == BB_WDS_SEQ_DONE) {
		bb_wds_seq_finish(event == BB_WDS_SEQ_EV_GET_BUILT || event == BB_WDS_SEQ_EV_VERIFY_OK,
		    phase == BB_WDS_SEQ_DPM ? "dpm failed" :
		    phase == BB_WDS_SEQ_SET ? "set step ended" : "verify ended");
		return;
	}
	bb_wds_seq_send(bb_wds_seq_phase);
}

static void
bb_wds_seq_send(int phase)
{
	struct annibale_qrtr_port *port;
	uint32_t node, server_port, sdu_len = 0;
	uint8_t sdu[BBQ_SDU_HDR + 60u];
	int error;

	IOLockLock(bb_lock);
	port = bb_wds_format_port;
	node = phase == BB_WDS_SEQ_DPM ? bb_wds_seq_dpm_node : bb_wds_seq_wda_node;
	server_port = phase == BB_WDS_SEQ_DPM ? bb_wds_seq_dpm_server_port : bb_wds_seq_wda_server_port;
	bb_wds_format_tries = 0;
	IOLockUnlock(bb_lock);
	if (port == NULL) {
		return;
	}
	switch (phase) {
	case BB_WDS_SEQ_DPM:
		sdu_len = bbq_dpm_encode_open_port(sdu, sizeof(sdu), phase, BBQ_WDA_EP_EMBEDDED,
		    BBQ_WDA_IFACE_EMBEDDED, 2u, 24u);
		IOLog("annibale-bb: DPM OPEN_PORT (seq) query ep=%u:%u rx=2 tx=24 -> %u:%u\n",
		    BBQ_WDA_EP_EMBEDDED, BBQ_WDA_IFACE_EMBEDDED, node, server_port);
		break;
	case BB_WDS_SEQ_GET:
	case BB_WDS_SEQ_VERIFY:
		sdu_len = bbq_wda_encode_get_format(sdu, sizeof(sdu), BBQ_WDA_EP_EMBEDDED, BBQ_WDA_IFACE_EMBEDDED, phase);
		IOLog("annibale-bb: WDA GET %s ep=%u:%u -> %u:%u\n", phase == BB_WDS_SEQ_GET ? "query" : "verify",
		    BBQ_WDA_EP_EMBEDDED, BBQ_WDA_IFACE_EMBEDDED, node, server_port);
		break;
	case BB_WDS_SEQ_SET:
		sdu_len = bb_wds_encode_set_format(sdu, sizeof(sdu), phase);
		IOLog("annibale-bb: WDA SET_DATA_FORMAT (seq) query agg=5 dl_max=2048 ep=%u:%u -> %u:%u\n",
		    BBQ_WDA_EP_EMBEDDED, BBQ_WDA_IFACE_EMBEDDED, node, server_port);
		break;
	default:
		return;
	}
	error = sdu_len == 0 ? ENOMEM : annibale_qrtr.send(port, node, server_port, sdu, sdu_len);
	if (error != 0) {
		IOLog("annibale-bb: WDA format sequence send failed phase=%d (%d)\n", phase, error);
		bb_wds_seq_finish(0, "send failed");
	}
}

static void
bb_wds_format_step(void)
{
	struct annibale_qrtr_port *port = NULL;
	uint32_t dpm_node = 0, dpm_port = 0, wda_node = 0, wda_port = 0;
	int phase;

	IOLockLock(bb_lock);
	if (!bb_wds_format_want || bb_wds_seq_phase == BB_WDS_SEQ_DONE) {
		IOLockUnlock(bb_lock);
		return;
	}
	phase = bb_wds_seq_phase;
	if (phase == BB_WDS_SEQ_IDLE) {
		bool ipa_ready = annibale_ipa_data_ready();
		if (!ipa_ready ||
		    annibale_qrtr_mpss_server_find(BBQ_SERVICE_DPM, &dpm_node, &dpm_port) == 0 ||
		    annibale_qrtr_mpss_server_find(BBQ_SERVICE_WDA, &wda_node, &wda_port) == 0) {
			if (++bb_wds_format_tries < 600u) {
				IOLockUnlock(bb_lock);
				return;
			}
			IOLockUnlock(bb_lock);
			bb_wds_seq_finish(0, !ipa_ready ? "ipa not ready" : "servers not found");
			return;
		}
		bb_wds_seq_dpm_node = dpm_node;
		bb_wds_seq_dpm_server_port = dpm_port;
		bb_wds_seq_wda_node = wda_node;
		bb_wds_seq_wda_server_port = wda_port;
		bb_wds_seq_phase = BB_WDS_SEQ_DPM;
		bb_wds_format_tries = 0;
		IOLockUnlock(bb_lock);
		port = annibale_qrtr.open(bb_wds_seq_receive, NULL, (void *)(uintptr_t)1);
		if (port == NULL) {
			IOLog("annibale-bb: WDA format sequence port open failed\n");
			bb_wds_seq_finish(0, "port open failed");
			return;
		}
		IOLockLock(bb_lock);
		if (bb_wds_seq_phase != BB_WDS_SEQ_DPM || bb_wds_format_port != NULL) {
			IOLockUnlock(bb_lock);
			annibale_qrtr.close(port);
			return;
		}
		bb_wds_format_port = port;
		IOLockUnlock(bb_lock);
		bb_wds_seq_send(BB_WDS_SEQ_DPM);
		return;
	}
	if (phase >= BB_WDS_SEQ_DPM && phase < BB_WDS_SEQ_DONE) {
		if (++bb_wds_format_tries < 600u) {
			IOLockUnlock(bb_lock);
			return;
		}
		bb_wds_seq_phase = bb_wds_seq_decide(phase, BB_WDS_SEQ_EV_TIMEOUT);
		IOLockUnlock(bb_lock);
		IOLog("annibale-bb: WDA format sequence timeout phase=%d\n", phase);
		bb_wds_seq_finish(0, "timeout");
		return;
	}
	IOLockUnlock(bb_lock);
}

extern "C" {
void annibale_ipa_configure_pdp(uint8_t mux_id, uint32_t ipv4_addr, uint32_t ipv4_gw, uint32_t ipv4_mask,
    uint32_t dns1, uint32_t dns2, uint32_t mtu);
void annibale_ipa_set_pdp_family_up(uint8_t mux_id, uint8_t ip_ver, bool up, uint32_t mtu);
bool annibale_qmi_wds_parse_runtime(const uint8_t *tlvs, size_t tlvs_len, uint32_t *ipv4_out, uint32_t *gw_out,
    uint32_t *mask_out, uint32_t *dns1_out, uint32_t *dns2_out, uint32_t *mtu_out);
}

static bool
bb_wds_parse_v6_runtime(const uint8_t *tlvs, uint32_t tlvs_len, uint32_t *mtu_out)
{
	uint32_t len = 0;
	const uint8_t *v6 = bbq_tlv(tlvs, tlvs_len, 0x25u, &len);
	bool nonzero = false;

	if (v6 == NULL || len != 17u || v6[16] > 128u) {
		return false;
	}
	for (unsigned i = 0; i < 16u; i++) {
		if (v6[i] != 0) {
			nonzero = true;
			break;
		}
	}
	if (!nonzero) {
		return false;
	}
	if (mtu_out != NULL) {
		const uint8_t *mtu = bbq_tlv(tlvs, tlvs_len, 0x29u, &len);
		*mtu_out = (mtu != NULL && len == 4u) ? bbq_rd32(mtu) : 0u;
	}
	return true;
}

/*
 * CommCenter's QMIDataContextIPBase::handleActivateResponse defers cleanup of a failed
 * WDS_START_NETWORK (0x20) when TLV 0x11 (verbose call end reason) has type 6 (3GPP) or 1 (MobileIP),
 * expecting a matching WDS_PKT_SRVC_STATUS_IND (0x22) disconnected indication. On a dual-stack IMS
 * activation where the network returns 3GPP cause 51 (IPv6 only allowed) to IPv4, SM8750 MPSS does
 * not emit 0x22 for the failed Start, leaving QMIDataContextIPAggregator::qmiOnline stuck in "pend"
 * for IPv6. Synthesize the 0x22 disconnected indication with the exact call end reason TLVs.
 */
static void
bb_wds_notify_start_failure(const struct bbq_result *r, const uint8_t *sdu, uint32_t n)
{
	uint32_t result = 0, error = 0, vcer_len = 0, cer_len = 0, tlen = 0, flen;
	uint8_t tlvs[32], frame[64];
	const uint8_t *sdu_tlvs, *vcer, *cer;
	uint16_t vtype, vreason;

	if (bb_lock == NULL || r->service != BBQ_SERVICE_WDS || r->slot < 0 || r->slot >= (int)BBQ_MAX_CLIENTS ||
	    n < BBQ_SDU_HDR || sdu[0] != BBQ_RESPONSE || bbq_rd16(sdu + 3) != BBQ_WDS_START_NETWORK) {
		return;
	}
	if (!bbq_wds_result(sdu, n, &result, &error) || result == 0 || error == 0x1au) {
		return;
	}
	sdu_tlvs = sdu + BBQ_SDU_HDR;
	vcer = bbq_tlv(sdu_tlvs, n - BBQ_SDU_HDR, 0x11u, &vcer_len);
	if (vcer == NULL || vcer_len != 4u) {
		return;
	}
	vtype = bbq_rd16(vcer);
	vreason = bbq_rd16(vcer + 2);
	if (vtype != 6u && vtype != 1u) {
		return;
	}
	const uint8_t status_val[2] = { 0x01u, 0x00u }; /* DISCONNECTED, reconfig_required=0 */
	tlen += bb_tlv(tlvs + tlen, 0x01u, status_val, sizeof(status_val));
	cer = bbq_tlv(sdu_tlvs, n - BBQ_SDU_HDR, 0x10u, &cer_len);
	if (cer != NULL && cer_len == 2u) {
		tlen += bb_tlv(tlvs + tlen, 0x10u, cer, 2u);
	}
	tlen += bb_tlv(tlvs + tlen, 0x11u, vcer, 4u);
	if (r->wds_ip_ver == 4u || r->wds_ip_ver == 6u) {
		uint8_t fam = r->wds_ip_ver;
		tlen += bb_tlv(tlvs + tlen, 0x12u, &fam, 1u);
	}
	flen = bbq_service_message(BBQ_INDICATION, 0, 0x0022u, BBQ_SERVICE_WDS, r->cid, 0,
	    tlvs, tlen, frame, sizeof(frame));
	if (flen == 0) {
		return;
	}
	bool sent = false;
	IOLockLock(bb_lock);
	const struct bbq_client *c = &bb_qmux.client[r->slot];
	if (c->state == BBQ_OPEN && c->service == BBQ_SERVICE_WDS && c->cid == r->cid) {
		bb_push(bb_qmux_channel(r->channel), frame, flen, r->slot);
		sent = true;
	}
	IOLockUnlock(bb_lock);
	if (sent) {
		IOLog("annibale-bb: WDS 0x22 fail ind sent cid=%u mux=%u ip_ver=%u vcer=%u:%u\n",
		    r->cid, r->wds_mux != 0 ? r->wds_mux : 1u, r->wds_ip_ver, vtype, vreason);
	}
}

/*
 * The attach PDN of the second subscription is up (the modem sends WDS 0x00c6 with its APN and addresses)
 * but no 0x0022 connected follows, so CommCenter keeps the Internet policy inactive (dataAtt=0, pdp=-3).
 * Synthesize the connected Packet Service Status for slot 2 only; the addresses come from the 0x00c6
 * notification that was just forwarded to the same client.
 */
static void
bb_wds_notify_attach_connected(const struct bbq_result *r, const uint8_t *sdu, uint32_t n)
{
	uint8_t tlvs[32], frame[64];
	uint32_t tlen = 0, flen;
	const uint8_t status[2] = { 0x02u, 0x00u };       /* CONNECTED */
	const uint8_t end_reason[2] = { 0x80u, 0x88u };
	uint8_t end_type = 0x37u, zero = 0, ip_ver, mux;

	(void)sdu;
	(void)n;
	if (bb_lock == NULL || r->service != BBQ_SERVICE_WDS || r->subscription != 1u ||
	    r->slot < 0 || r->slot >= (int)BBQ_MAX_CLIENTS) {
		return;
	}
	ip_ver = r->wds_ip_ver == 6u ? 6u : 4u;
	mux = r->wds_mux != 0 ? r->wds_mux : 1u;
	tlen += bb_tlv(tlvs + tlen, 0x01u, status, 2u);
	tlen += bb_tlv(tlvs + tlen, 0x12u, &ip_ver, 1u);
	tlen += bb_tlv(tlvs + tlen, 0x13u, end_reason, 2u);
	tlen += bb_tlv(tlvs + tlen, 0x14u, &end_type, 1u);
	tlen += bb_tlv(tlvs + tlen, 0x15u, &zero, 1u);
	flen = bbq_service_message(BBQ_INDICATION, 0, 0x0022u, BBQ_SERVICE_WDS, r->cid, 0,
	    tlvs, tlen, frame, sizeof(frame));
	if (flen == 0) {
		return;
	}
	bool sent = false;
	IOLockLock(bb_lock);
	const struct bbq_client *c = &bb_qmux.client[r->slot];
	if (c->state == BBQ_OPEN && c->service == BBQ_SERVICE_WDS && c->cid == r->cid) {
		bb_push(bb_qmux_channel(r->channel), frame, flen, r->slot);
		sent = true;
	}
	IOLockUnlock(bb_lock);
	if (sent) {
		IOLog("annibale-bb: WDS 0x22 connected synthesized for attach APN slot=%d cid=%u mux=%u ip_ver=%u\n",
		    r->slot, r->cid, mux, ip_ver);
	}
}

extern "C" void
annibale_bb_synth_attach_0c6(uint32_t slot, uint32_t cid)
{
	static const uint8_t apn[] = "3GNET";
	static const uint8_t v4[4] = { 0x8d, 0x51, 0x81, 0x0a };
	static const uint8_t v6[17] = {
		0x24, 0x08, 0x84, 0x30, 0x07, 0x20, 0x94, 0x64,
		0x18, 0xf2, 0xfa, 0x91, 0x5b, 0x72, 0xc3, 0x90, 0x40
	};
	static const uint8_t gw[17] = {
		0xfe, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01
	};
	uint8_t tlvs[96], frame[128];
	uint32_t tlen, flen;
	const uint8_t one = 1u, fam = 1u;

	(void)slot;
	(void)cid;
	if (bb_lock == NULL) {
		return;
	}
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		IOLockLock(bb_lock);
		const struct bbq_client *c = &bb_qmux.client[i];
		if (c->state != BBQ_OPEN || c->service != BBQ_SERVICE_WDS ||
		    (c->subscription != 1u && c->wds_mux_id != 2u)) {
			IOLockUnlock(bb_lock);
			continue;
		}
		uint8_t ch = c->channel;
		uint8_t cid_now = c->cid;
		IOLockUnlock(bb_lock);
		tlen = 0;
		tlen += bb_tlv(tlvs + tlen, 0x01u, &one, 1u);
		tlen += bb_tlv(tlvs + tlen, 0x10u, apn, (uint32_t)sizeof(apn) - 1u);
		tlen += bb_tlv(tlvs + tlen, 0x11u, &fam, 1u);
		(void)v4;
		tlen += bb_tlv(tlvs + tlen, 0x15u, v6, 17u);
		tlen += bb_tlv(tlvs + tlen, 0x16u, gw, 17u);
		flen = bbq_service_message(BBQ_INDICATION, 0, 0x00c6u, BBQ_SERVICE_WDS, cid_now, 0,
		    tlvs, tlen, frame, sizeof(frame));
		if (flen == 0) {
			continue;
		}
		IOLockLock(bb_lock);
		c = &bb_qmux.client[i];
		bool sent = false;
		if (c->state == BBQ_OPEN && c->service == BBQ_SERVICE_WDS && c->cid == cid_now) {
			bb_push(bb_qmux_channel(ch), frame, flen, (int)i);
			sent = true;
		}
		IOLockUnlock(bb_lock);
		if (sent) {
			IOLog("annibale-bb: WDS 0x00c6 synthetic for slot=%u cid=%u\n", i, cid_now);
		}
	}
}

extern "C" void
annibale_bb_synth_attach_connected(uint32_t slot, uint32_t cid, uint8_t ip_ver)
{
	(void)slot;
	(void)cid;
	if (bb_lock == NULL) {
		return;
	}
	for (unsigned i = 0; i < BBQ_MAX_CLIENTS; i++) {
		struct bbq_result r = bbq_result_none(0);
		IOLockLock(bb_lock);
		const struct bbq_client *c = &bb_qmux.client[i];
		if (c->state != BBQ_OPEN || c->service != BBQ_SERVICE_WDS ||
		    (c->subscription != 1u && c->wds_mux_id != 2u)) {
			IOLockUnlock(bb_lock);
			continue;
		}
		r.slot = (int)i;
		r.service = BBQ_SERVICE_WDS;
		r.cid = c->cid;
		r.subscription = 1u;
		r.wds_ip_ver = ip_ver;
		r.channel = c->channel;
		IOLockUnlock(bb_lock);
		bb_wds_notify_attach_connected(&r, NULL, 0);
	}
}

/*
 * Bridge-side effect of a reconciled WDS response (called without bb_lock held, after the response was
 * forwarded to CommCenter unchanged): a downed PDN family is unpublished, a successful runtime configuration
 * is published on the tracked mux. Mux 0 is the default PDN (mux 1 at the IPA).
 */
static void
bb_wds_reconcile(const struct bbq_result *r, const uint8_t *sdu, uint32_t n)
{
	uint8_t mux = r->wds_mux != 0 ? r->wds_mux : 1;

	IOLog("annibale-bb: WDS reconcile slot=%d evt=0x%x mux=%u ip_ver=%u sub=%u\n",
	    r->slot, r->wds_event, mux, r->wds_ip_ver, r->subscription);
	if ((r->wds_event & BBQ_WDS_EVT_ATTACH_NOTIFY) != 0) {
		/* The modem delivers 0x00c6 to the AttachAPN client only; broadcast the paired
		 * Packet Service Status to every sub2 WDS client, including the IPv6 context. */
		annibale_bb_synth_attach_connected(0, 0, 4u);
		annibale_bb_synth_attach_connected(0, 0, 6u);
	}
	if ((r->wds_event & BBQ_WDS_EVT_DOWN) != 0) {
		if (r->wds_ip_ver != 6u) {
			annibale_ipa_configure_pdp(mux, 0, 0, 0, 0, 0, 1500);
			annibale_ipa_set_pdp_family_up(mux, 4, false, 0);
		}
		if (r->wds_ip_ver != 4u) {
			annibale_ipa_set_pdp_family_up(mux, 6, false, 0);
		}
	}
	if ((r->wds_event & BBQ_WDS_EVT_START_FAIL) != 0) {
		bb_wds_notify_start_failure(r, sdu, n);
	}
	if ((r->wds_event & BBQ_WDS_EVT_RUNTIME_OK) != 0 && n >= BBQ_SDU_HDR) {
		const uint8_t *tlvs = sdu + BBQ_SDU_HDR;
		uint32_t tlen = n - BBQ_SDU_HDR;
		uint32_t ip = 0, gw = 0, mask = 0, dns1 = 0, dns2 = 0, mtu = 0, v6_mtu = 0;
		bool got_v4 = annibale_qmi_wds_parse_runtime(tlvs, tlen, &ip, &gw, &mask, &dns1, &dns2, &mtu);
		bool got_v6 = bb_wds_parse_v6_runtime(tlvs, tlen, &v6_mtu);

		if (got_v6) {
			annibale_ipa_set_pdp_family_up(mux, 6, true, v6_mtu != 0 ? v6_mtu : 1500);
		}
		if (got_v4) {
			annibale_ipa_configure_pdp(mux, ip, gw, mask, dns1, dns2, mtu != 0 ? mtu : 1500);
		}
		if (!got_v4 && !got_v6) {
			IOLog("annibale-bb: WDS runtime did not parse slot=%d mux=%u\n", r->slot, mux);
		}
	}
}

/*
 * Synthesize Apple's proprietary WDS IPv6 DAD-complete indication (0x5561, TLV 0x01: 16B IPv6 + 1B prefixlen)
 * when XNU emits a non-link-local ICMPv6 DAD NS on a PDP. Standard SM8750 MPSS does not emit 0x5561, causing
 * CommCenter's DATA.QMIContext IPv6ConfigTimer to tear down the IMS PDN with kDADMissing after 10 s.
 */
extern "C" void
annibale_bb_notify_ipv6_dad(uint8_t mux_id, const uint8_t ipv6[16], uint8_t prefix_len)
{
	uint8_t val[17], tlvs[20], frame[64];
	uint32_t tlen, sent = 0;

	if (bb_lock == NULL || ipv6 == NULL || mux_id == 0) {
		return;
	}
	memcpy(val, ipv6, 16u);
	val[16] = prefix_len;
	tlen = bb_tlv(tlvs, 0x01u, val, sizeof(val));

	IOLockLock(bb_lock);
	for (unsigned slot = 0; slot < BBQ_MAX_CLIENTS; slot++) {
		const struct bbq_client *c = &bb_qmux.client[slot];
		uint8_t cmux = c->wds_mux_id != 0 ? c->wds_mux_id : 1u;

		if (c->state != BBQ_OPEN || c->service != BBQ_SERVICE_WDS || !c->wds_up ||
		    c->wds_ip_ver != 6u || cmux != mux_id) {
			continue;
		}
		uint32_t n = bbq_service_message(BBQ_INDICATION, 0, 0x5561u, BBQ_SERVICE_WDS, c->cid, 0,
		    tlvs, tlen, frame, sizeof(frame));
		if (n != 0) {
			bb_push(bb_qmux_channel(c->channel), frame, n, (int)slot);
			sent++;
		}
	}
	IOLockUnlock(bb_lock);
	if (sent != 0) {
		IOLog("annibale-bb: WDS 0x5561 DAD ind sent mux=%u prefix=%u clients=%u\n",
		    mux_id, prefix_len, sent);
	}
}
