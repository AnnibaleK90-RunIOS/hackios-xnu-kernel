/*
 * Multi-slot QMI_UIM (0x0b) decoder for GET_CARD_STATUS (0x002f), STATUS_CHANGE_IND (0x0032),
 * GET_SLOTS_STATUS (0x0047), and SLOT_STATUS_CHANGE_IND (0x0048).
 *
 * Included by annibale_modem_svc.inc. Never logs ICCID/IMSI bytes (AGENTS.md §3).
 */
#ifndef _ANNIBALE_MODEM_UIM_INC_
#define _ANNIBALE_MODEM_UIM_INC_

static uint32_t modem_uim_extended_arg;
static uint16_t modem_uim_status_txn;

enum modem_wds_refresh {
	WDS_REFRESH_NONE, WDS_REFRESH_UIM, WDS_REFRESH_NAS,
};
static enum modem_wds_refresh wds_refresh;

enum modem_uim_rx_result {
	UIM_RX_NONE, UIM_RX_REQUERY, UIM_RX_READY_REPLY, UIM_RX_NOT_READY,
};

#include "annibale_modem_uim_layout.inc"

#define UIM_MAX_PHYSICAL_SLOTS 5u

struct uim_app_diag {
	bool found;
	uint8_t type, state, perso, pin1, upin, replaces;
};

static void
modem_uim_report_app(const char *role, const char *index_state, uint16_t index,
    const struct uim_app_diag *app)
{
	if (!app->found) {
		printf("annibale-modem: QMI UIM %s index=%s\n", role, index_state);
		return;
	}
	uint8_t effective = app->replaces == 0 ? app->pin1 : app->replaces == 1 ? app->upin : 0;
	/* PIN state is independent of the application's current initialization phase. */
	const char *pin_class;
	switch (effective) {
	case 1: pin_class = "unverified"; break;
	case 2: pin_class = "verified"; break;
	case 3: pin_class = "disabled"; break;
	case 4: pin_class = "blocked"; break;
	case 5: pin_class = "permanent-block"; break;
	default: pin_class = "unknown"; break;
	}
	printf("annibale-modem: QMI UIM %s index=%s slot=%u app=%u type=%u app_st=%u perso=%u "
	    "pin1=%u upin=%u upin_replaces=%u effective_pin=%s\n", role, index_state,
	    index >> 8, index & 0xffu, app->type, app->state, app->perso, app->pin1, app->upin,
	    app->replaces, pin_class);
}

static void
modem_uim_parse_card_slots(const uint8_t *cv, uint16_t clen, size_t off, uint8_t num_slots,
    uint16_t primary, uint16_t secondary, uint32_t *sim_state_out)
{
	uint32_t best_sim = 0;
	uint8_t rep_card = 0, rep_err = 0;
	bool have_slot = false;
	uint16_t candidate = 0;
	struct uim_app_diag primary_app = {0}, secondary_app = {0}, candidate_app = {0};
	unsigned candidates = 0;

	for (uint8_t s = 0; s < num_slots; s++) {
		if (off + 6u > clen) {
			return;
		}
		uint8_t card = cv[off + 0u];
		uint8_t upin = cv[off + 1u];
		uint8_t uim_err = cv[off + 4u];
		uint8_t apps = cv[off + 5u];
		uint8_t best_app_st = 0;
		off += 6u;

		for (uint8_t a = 0; a < apps; a++) {
			if (off + 7u > clen) {
				return;
			}
			uint8_t ast = cv[off + 1u];
			uint8_t aid_len = cv[off + 6u];
			if ((size_t)14u + aid_len > (size_t)clen - off) {
				return;
			}
			if (card == 1u && (cv[off] == 1u || cv[off] == 2u)) {
				uint16_t index = ((uint16_t)s << 8) | a;
				struct uim_app_diag app = {
					.found = true, .type = cv[off], .state = ast, .perso = cv[off + 2u],
					.pin1 = cv[off + 8u + aid_len], .upin = upin, .replaces = cv[off + 7u + aid_len],
				};
				if (index == primary) {
					primary_app = app;
				}
				if (index == secondary) {
					secondary_app = app;
				}
				if (++candidates == 1u) {
					candidate = index;
					candidate_app = app;
				}
			}
			if (ast == 7u || best_app_st == 0u) {
				best_app_st = ast;
			}
			off += (size_t)14u + aid_len;
		}
		uint32_t slot_sim = (card == 1u) ? (best_app_st == 7u ? 2u : 1u) : 0u;
		if (!have_slot || slot_sim > best_sim) {
			have_slot = true;
			best_sim = slot_sim;
			rep_card = card;
			rep_err = uim_err;
		}
		printf("annibale-modem: QMI UIM slots=%u slot%u=(card=%u upin=%u err=%u apps=%u app_st=%u) sim=%u (subscriber_id=***)\n",
		    num_slots, s, card, upin, uim_err, apps, best_app_st, slot_sim);
	}
	if (off == clen) {
		modem_loc_diag.uim_card = rep_card;
		modem_loc_diag.uim_err = rep_err;
		modem_loc_diag.gwp = primary;
		modem_loc_diag.gws = secondary;
		modem_loc_diag.gw_known = 1;
		*sim_state_out = best_sim;
		modem_uim_report_app("gw_primary", primary == 0xffffu ? "unassigned" : primary_app.found ? "valid" : "invalid",
		    primary, &primary_app);
		modem_uim_report_app("gw_secondary", secondary == 0xffffu ? "unassigned" : secondary_app.found ? "valid" : "invalid",
		    secondary, &secondary_app);
		if (!primary_app.found && !secondary_app.found && candidates == 1u) {
			const char *state = (primary == 0xffffu && secondary == 0xffffu) ? "unassigned" : "unselected";
			modem_uim_report_app("gw_candidate", state, candidate, &candidate_app);
		}
	}
}

static bool
modem_uim_parse_phys_slots(const uint8_t *sv, uint16_t slen, uint8_t *physical_map, uint8_t *present_count)
{
	if (sv == NULL || slen < 1u) {
		return false;
	}
	uint8_t num_slots = sv[0];
	size_t off = 1u;
	unsigned active_logical = 0;
	uint8_t present = 0;
	if (physical_map != NULL && num_slots > UIM_MAX_PHYSICAL_SLOTS) {
		return false;
	}

	for (uint8_t s = 0; s < num_slots; s++) {
		if (off + 10u > slen) {
			return false;
		}
		uint32_t card_st, slot_st;
		memcpy(&card_st, sv + off, sizeof(card_st));
		memcpy(&slot_st, sv + off + sizeof(card_st), sizeof(slot_st));
		if (card_st != 1u && card_st != 2u) {
			present = UINT8_MAX;
		} else if (card_st == 2u && present != UINT8_MAX) {
			present++;
		}
		uint8_t logical = sv[off + 8u];
		uint8_t iccid_len = sv[off + 9u];
		off += 10u;
		if (iccid_len > (size_t)slen - off) {
			return false;
		}
		off += iccid_len;
		if (physical_map == NULL) {
			printf("annibale-modem: QMI UIM phys_slot%u=(card=%u active=%u logical=%u)\n", s, card_st, slot_st, logical);
		} else if (slot_st == 1u) {
			if (logical == 0 || logical > UIM_MAX_PHYSICAL_SLOTS || (active_logical & (1u << logical)) != 0) {
				return false;
			}
			active_logical |= 1u << logical;
			physical_map[logical - 1u] = card_st == 2u ? (uint8_t)(s + 1u) : 0;
		} else if (slot_st != 0u) {
			return false;
		}
	}
	if (present_count != NULL) {
		*present_count = present;
	}
	return off == slen;
}

/* Validate the physical indication before letting it supersede a card response. */
static bool
modem_uim_phys_indication_tlvs(const uint8_t *tlvs, uint16_t len)
{
	bool seen = false;
	while (len >= 3u) {
		uint16_t n = tlvs[1] | ((uint16_t)tlvs[2] << 8);
		if (n > len - 3u || (tlvs[0] == 0x10u && seen)) {
			return false;
		}
		seen |= tlvs[0] == 0x10u;
		len -= 3u + n;
		tlvs += 3u + n;
	}
	return len == 0 && seen;
}

static void
modem_uim_report_slot_flags(uint16_t msg_id, const char *name, const uint8_t *val, uint16_t len,
    uint8_t max_slots, const char *zero, const char *one)
{
	if (val == NULL || len == 0u || val[0] > max_slots || len != 1u + val[0]) {
		printf("annibale-modem: QMI UIM aux msg=0x%x %s=%s len=%u\n", msg_id, name,
		    val == NULL ? "absent" : "malformed", len);
		return;
	}
	if (val[0] == 0u) {
		printf("annibale-modem: QMI UIM aux msg=0x%x %s=empty\n", msg_id, name);
	}
	for (uint8_t slot = 0; slot < val[0]; slot++) {
		uint8_t flag = val[1u + slot];
		printf("annibale-modem: QMI UIM aux msg=0x%x %s slot=%u state=%s\n", msg_id, name, slot,
		    flag == 0u ? zero : flag == 1u ? one : "invalid-value");
	}
}

static bool
modem_uim_report_card_aux(uint16_t msg_id, bool indication, const uint8_t *tlvs, uint16_t tlv_len,
    const uint8_t *legacy, uint16_t legacy_len)
{
	/* Check framing and recognized singleton TLVs before reporting auxiliary state. */
	uint8_t seen = 0;
	size_t off = 0;
	while (off + 3u <= tlv_len) {
		uint8_t type = tlvs[off];
		uint16_t len = tlvs[off + 1u] | ((uint16_t)tlvs[off + 2u] << 8);
		if (len > tlv_len - off - 3u) {
			break;
		}
		/* Both IDL layouts use a contiguous range for known optional TLVs. */
		uint8_t bit = 0;
		if (type >= 0x10u && type <= (indication ? 0x12u : 0x15u)) {
			bit = 1u << (type - 0x10u);
		} else if (!indication && type == 0x02u) {
			if (modem_uim_extended_arg == 1 && len != 4u) {
				return false;
			}
			bit = 1u << 6;
		}
		if ((seen & bit) != 0u) {
			printf("annibale-modem: QMI UIM aux msg=0x%x tlv_stream=duplicate type=0x%x\n", msg_id, type);
			return false;
		}
		seen |= bit;
		off += 3u + len;
	}
	if (off != tlv_len) {
		printf("annibale-modem: QMI UIM aux msg=0x%x tlv_stream=malformed\n", msg_id);
		return false;
	}

	uint16_t extended_len = 0, validity_len = 0, busy_len = 0;
	/* The legacy Qualcomm UIM IDL assigns different optional TLV IDs to responses and indications. */
	const uint8_t *extended = annibale_qmi_find_tlv(tlvs, tlv_len, indication ? 0x12u : 0x13u, &extended_len);
	const uint8_t *validity = annibale_qmi_find_tlv(tlvs, tlv_len, indication ? 0x11u : 0x12u, &validity_len);
	printf("annibale-modem: QMI UIM aux msg=0x%x idl=legacy card_status=%s len=%u extended=%s len=%u\n",
	    msg_id, legacy == NULL ? "absent" : "present", legacy_len,
	    extended == NULL ? "absent" : "present", extended_len);
	modem_uim_report_slot_flags(msg_id, "card_validity", validity, validity_len, modem_uim_extended_arg == 1 ? 5u : 2u, "unknown", "valid");
	if (!indication) {
		const uint8_t *busy = annibale_qmi_find_tlv(tlvs, tlv_len, 0x15u, &busy_len);
		modem_uim_report_slot_flags(msg_id, "sim_busy", busy, busy_len, 5u, "not-busy", "busy");
	}
	return true;
}

/* Validate singleton status fields and an exact successful QMI result before observing a reply. */
static bool
modem_uim_status_tlvs(const uint8_t *tlvs, uint16_t len, bool response)
{
	unsigned seen = 0;
	while (len >= 3u) {
		unsigned tag = tlvs[0];
		unsigned size = tlvs[1] | ((unsigned)tlvs[2] << 8);
		if (size > len - 3u) {
			return false;
		}
		unsigned bit = tag >= 0x10u && tag <= 0x15u ? 1u << (tag - 0x10u) : 0;
		if (response && tag == 0x02u) {
			bit = 1u << 6;
			if (size != 4u || tlvs[3] || tlvs[4] || tlvs[5] || tlvs[6]) {
				return false;
			}
		}
		if (seen & bit) {
			return false;
		}
		seen |= bit;
		len -= 3u + size;
		tlvs += 3u + size;
	}
	return len == 0 && (!response || (seen & (1u << 6)) != 0);
}

static inline bool
modem_uim_valid_card_status(const uint8_t *tlvs, uint16_t len, bool indication)
{
	if (!modem_uim_status_tlvs(tlvs, len, !indication)) {
		return false;
	}
	uint16_t legacy_len, extended_len;
	const uint8_t *legacy_tlv = annibale_qmi_find_tlv(tlvs, len, 0x10u, &legacy_len);
	const uint8_t *extended_tlv = annibale_qmi_find_tlv(tlvs, len, indication ? 0x12u : 0x13u, &extended_len);
	struct uim_card_layout legacy, extended;
	bool legacy_ok = modem_uim_card_layout(legacy_tlv, legacy_len, false, &legacy);
	if (indication) {
		/* Only a legacy indication can publish card state through modem_uim_handle_rx(). */
		return legacy_ok && (extended_tlv == NULL || (modem_uim_extended_arg != 1 &&
		       modem_uim_card_layout(extended_tlv, extended_len, true, &extended) &&
		       modem_uim_layout_agrees(&legacy, &extended)));
	}
	if (extended_tlv == NULL) {
		return legacy_ok;
	}
	return modem_uim_card_layout(extended_tlv, extended_len, true, &extended) &&
	       (legacy_tlv == NULL || (legacy_ok && modem_uim_layout_agrees(&legacy, &extended)));
}

static enum modem_uim_rx_result
modem_uim_handle_rx(uint8_t qmi_flags, uint16_t msg_id, const uint8_t *tlvs, uint16_t tlv_len,
    uint32_t *sim_state_out, uint16_t txn, bool current_endpoint)
{
	uint16_t res = 0, err = 0, vlen = 0;

	bool physical = msg_id == 0x0047u || msg_id == 0x0048u;
	bool indication = msg_id == 0x0032u || msg_id == 0x0048u;
	if (!physical && msg_id != 0x002fu && !indication) {
		return UIM_RX_NONE;
	}
	if (qmi_flags != (indication ? 0x04u : 0x02u)) {
		return UIM_RX_NONE;
	}
	bool diagnostic = modem_uim_extended_arg == 1;
	if (diagnostic && !current_endpoint) {
		return UIM_RX_NONE;
	}
	bool matched = current_endpoint && !physical && !indication &&
	    modem_uim_status_txn != 0 && modem_uim_status_txn == txn;
	if (diagnostic && !physical && !indication && !matched) {
		return UIM_RX_NONE;
	}
	if (matched) {
		modem_uim_status_txn = 0;
	}
	if (!indication && (!svc_qmi_read_result(tlvs, tlv_len, &res, &err) || res != 0)) {
		printf("annibale-modem: QMI UIM status query 0x%x failed res=%u err=%u\n", msg_id, res, err);
		return UIM_RX_NONE;
	}
	const uint8_t *status = annibale_qmi_find_tlv(tlvs, tlv_len, 0x10u, &vlen);
	if (physical) {
		if (diagnostic && indication && !modem_uim_phys_indication_tlvs(tlvs, tlv_len)) {
			return UIM_RX_NONE;
		}
		bool parsed = modem_uim_parse_phys_slots(status, vlen, NULL, NULL);
		if (diagnostic && indication && parsed) {
			modem_uim_status_txn = 0;
		}
		return parsed && indication ? UIM_RX_REQUERY : UIM_RX_NONE;
	}
	bool well_formed = modem_uim_report_card_aux(msg_id, indication, tlvs, tlv_len, status, vlen);
	uint32_t previous_sim = *sim_state_out;
	uint32_t sampled_sim = UINT32_MAX;
	if (!diagnostic) {
		if (status != NULL && vlen >= 9u) {
			modem_uim_parse_card_slots(status, vlen, 9, status[8], status[0] | ((uint16_t)status[1] << 8),
			    status[4] | ((uint16_t)status[5] << 8), &sampled_sim);
		}
		if (sampled_sim != UINT32_MAX) {
			*sim_state_out = sampled_sim;
		}
	} else if (well_formed) {
		uint16_t ext_len;
		const uint8_t *ext = annibale_qmi_find_tlv(tlvs, tlv_len, indication ? 0x12u : 0x13u, &ext_len);
		struct uim_card_layout legacy, extended;
		bool legacy_ok = modem_uim_card_layout(status, vlen, false, &legacy);
		if (ext != NULL && (indication || !modem_uim_card_layout(ext, ext_len, true, &extended) ||
		    (status != NULL && (!legacy_ok || !modem_uim_layout_agrees(&legacy, &extended))))) {
			printf("annibale-modem: QMI UIM extended status rejected\n");
			return UIM_RX_NONE;
		}
		if (ext != NULL || legacy_ok) {
			const struct uim_card_layout *layout = ext != NULL ? &extended : &legacy;
			if (indication) {
				modem_uim_status_txn = 0;
			}
			if (ext != NULL) {
				printf("annibale-modem: QMI UIM extended status gw_roles=%u 1x_roles=%u\n", layout->ngw, layout->n1x);
			}
			modem_uim_parse_card_slots(layout->cards, layout->cards_len, 0, layout->ncards,
			    modem_uim_session_index(layout->gw, layout->ngw, 0, ext != NULL),
			    modem_uim_session_index(layout->gw, layout->ngw, 1, ext != NULL), &sampled_sim);
			if (ext == NULL && sampled_sim != UINT32_MAX) {
				*sim_state_out = sampled_sim;
			}
		}
	}
	if (well_formed && matched && err == 0 && sampled_sim == 2) {
		return UIM_RX_READY_REPLY;
	}
	if (well_formed && current_endpoint && indication && sampled_sim == 2 &&
	    wds_refresh == WDS_REFRESH_UIM && modem_uim_status_txn == 0) {
		return UIM_RX_REQUERY;
	}
	if (well_formed && current_endpoint && (matched || indication) && sampled_sim < 2 &&
	    (previous_sim == 2 || wds_refresh != WDS_REFRESH_NONE)) {
		if (indication) {
			modem_uim_status_txn = 0;
		}
		return UIM_RX_NOT_READY;
	}
	return UIM_RX_NONE;
}

#endif /* _ANNIBALE_MODEM_UIM_INC_ */
