/* PDS-to-LOC adapter state.  All fields are protected by modem_lock. */

#include "annibale_bb_pds.h"

#define PDS_LOC_SET_MODE    0x004au
#define PDS_LOC_START       0x0022u
#define PDS_LOC_STOP        0x0023u
#define PDS_LOC_POSITION    0x0024u
#define PDS_LOC_GNSS_MEAS   0x0086u
#define PDS_LOC_SET_MEAS    0x0088u
#define PDS_LOC_SESSION_ID  1u

static int pds_want_active;
static uint32_t pds_want_interval_ms = 1000u;
static int pds_mode_confirmed, pds_started;
static int pds_meas_configured;
static uint16_t pds_mode_txn, pds_start_txn, pds_stop_txn, pds_meas_txn;
static uint64_t pds_mode_deadline, pds_start_deadline, pds_stop_deadline, pds_meas_deadline;
static struct bb_pds_fix pds_fix_ring[4];
static uint32_t pds_fix_head, pds_fix_tail;
static uint32_t pds_fix_events, pds_fix_bad, pds_fix_published;
static uint32_t pds_fix_bad_core, pds_fix_bad_status, pds_fix_bad_pos, pds_fix_bad_time;
static uint32_t pds_meas_events, pds_meas_bad;
static uint32_t pds_meas_unsupported;
static uint32_t pds_meas_epoch_meas, pds_meas_epoch_signal;
static uint16_t pds_meas_epoch_top[4];
static uint8_t pds_meas_epoch_total, pds_meas_epoch_last;
struct pds_meas_batch {
	uint8_t system, count;
	uint32_t signal_type, clock_ms;
	struct bb_pds_measurement measurements[24];
};
static struct pds_meas_batch pds_meas_ring[4];
static uint32_t pds_meas_head, pds_meas_tail;

static bool
pds_f32_finite(uint32_t bits)
{
	return (bits & 0x7f800000u) != 0x7f800000u;
}

static bool
pds_f64_finite(uint64_t bits)
{
	return (bits & 0x7ff0000000000000ull) != 0x7ff0000000000000ull;
}

static uint32_t
pds_rd32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint16_t
pds_rd16(const uint8_t *p)
{
	return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static bool
pds_take_tlv(const uint8_t *tlvs, uint16_t tlen, uint8_t type, uint32_t need, const uint8_t **value)
{
	uint16_t len = 0;
	const uint8_t *v = annibale_qmi_find_tlv(tlvs, tlen, type, &len);
	if (v == NULL || len != need) {
		return false;
	}
	*value = v;
	return true;
}

static bool
pds_fix_from_loc(const uint8_t *tlvs, uint16_t tlen, struct bb_pds_fix *fix)
{
	uint16_t len = 0;
	const uint8_t *v;
	uint32_t status, tech, bits32;
	uint64_t bits64, utc;
	uint8_t sid, leap = 18, hconf;
	float hunc, time_unc;
	double lat, lon;
	int has_utc = 0, has_time_unc = 0, has_gpstime = 0;
	uint16_t gps_week = 0;
	uint32_t gps_tow = 0;

	memset(fix, 0, sizeof(*fix));
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x01u, &len);
	if (v == NULL || len != 4u) {
		pds_fix_bad_core++;
		return false;
	}
	memcpy(&status, v, 4);
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x02u, &len);
	if (v == NULL || len != 1u) {
		pds_fix_bad_core++;
		return false;
	}
	sid = v[0];
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x23u, &len);
	if (v == NULL || len != 4u) {
		pds_fix_bad_core++;
		return false;
	}
	memcpy(&tech, v, 4);
	if (status != 0 || sid != PDS_LOC_SESSION_ID || (tech & 1u) == 0) {
		pds_fix_bad_status++;
		return false;
	}
	if (!pds_take_tlv(tlvs, tlen, 0x10u, 8, &v)) {
		pds_fix_bad_pos++;
		return false;
	}
	memcpy(&bits64, v, 8);
	if (!pds_f64_finite(bits64)) {
		pds_fix_bad_pos++;
		return false;
	}
	memcpy(&lat, &bits64, 8);
	if (!pds_take_tlv(tlvs, tlen, 0x11u, 8, &v)) {
		pds_fix_bad_pos++;
		return false;
	}
	memcpy(&bits64, v, 8);
	if (!pds_f64_finite(bits64)) {
		pds_fix_bad_pos++;
		return false;
	}
	memcpy(&lon, &bits64, 8);
	if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0) {
		pds_fix_bad_pos++;
		return false;
	}
	if (!pds_take_tlv(tlvs, tlen, 0x12u, 4, &v)) {
		pds_fix_bad_pos++;
		return false;
	}
	memcpy(&bits32, v, 4);
	if (!pds_f32_finite(bits32)) {
		pds_fix_bad_pos++;
		return false;
	}
	memcpy(&hunc, &bits32, 4);
	if (!(hunc > 0.0f)) {
		pds_fix_bad_pos++;
		return false;
	}
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x26u, &len);
	if (v != NULL && len == 1u) {
		leap = v[0];
		fix->present |= BB_PDS_FIX_LEAP;
		fix->leap_seconds = leap;
	}
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x25u, &len);
	if (v != NULL && len == 8u) {
		memcpy(&utc, v, 8);
		has_utc = utc != 0;
	}
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x27u, &len);
	if (v != NULL && len == 6u) {
		gps_week = (uint16_t)(v[0] | (uint16_t)v[1] << 8);
		gps_tow = pds_rd32(v + 2);
		has_gpstime = gps_week != 0 && gps_tow < 604800000u;
	}
	if (!has_utc && has_gpstime) {
		utc = 315964800000ull + (uint64_t)gps_week * 604800000ull + gps_tow - (uint64_t)leap * 1000ull;
		has_utc = 1;
	}
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x28u, &len);
	if (v != NULL && len == 4u) {
		memcpy(&bits32, v, 4);
		if (pds_f32_finite(bits32)) {
			memcpy(&time_unc, &bits32, 4);
			if (time_unc >= 0.0f && time_unc < 4294967295.0f) {
				uint32_t whole = (uint32_t)time_unc;
				if ((float)whole < time_unc) {
					whole++;
				}
				fix->time_uncertainty_ms_u32 = whole;
				has_time_unc = 1;
			}
		}
	}
	if (!has_utc) {
		pds_fix_bad_time++;
		return false;
	}
	fix->present |= BB_PDS_FIX_UTC | BB_PDS_FIX_LATLON | BB_PDS_FIX_H_UNC | BB_PDS_FIX_MODE;
	if (has_time_unc) {
		fix->present |= BB_PDS_FIX_TIME_UNC;
	}
	fix->utc_ms = utc;
	fix->latitude = lat;
	fix->longitude = lon;
	fix->horizontal_uncertainty = hunc;
	fix->mode = 0;

#define PDS_OPTIONAL_F32(tag, field, bit, positive) do { \
	v = annibale_qmi_find_tlv(tlvs, tlen, (tag), &len); \
	if (v != NULL && len == 4u) { \
		memcpy(&bits32, v, 4); \
		if (pds_f32_finite(bits32)) { \
			memcpy(&(field), &bits32, 4); \
			if (!(positive) || (field) > 0.0f) fix->present |= (bit); \
		} \
	} \
} while (0)
	PDS_OPTIONAL_F32(0x1au, fix->ellipsoid_altitude, BB_PDS_FIX_H_ALT, 0);
	PDS_OPTIONAL_F32(0x1bu, fix->msl_altitude, BB_PDS_FIX_MSL_ALT, 0);
	PDS_OPTIONAL_F32(0x18u, fix->horizontal_speed, BB_PDS_FIX_H_SPEED, 0);
	PDS_OPTIONAL_F32(0x1fu, fix->vertical_speed, BB_PDS_FIX_V_SPEED, 0);
	PDS_OPTIONAL_F32(0x20u, fix->heading, BB_PDS_FIX_HEADING, 0);
	PDS_OPTIONAL_F32(0x19u, fix->horizontal_speed_uncertainty, BB_PDS_FIX_HVEL_UNC, 1);
	PDS_OPTIONAL_F32(0x1cu, fix->vertical_uncertainty, BB_PDS_FIX_V_UNC, 1);
#undef PDS_OPTIONAL_F32
	if ((fix->present & BB_PDS_FIX_HEADING) && !(fix->heading >= 0.0f && fix->heading < 360.0f)) {
		fix->present &= ~BB_PDS_FIX_HEADING;
	}
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x16u, &len);
	if (v != NULL && len == 1u) {
		hconf = v[0];
		fix->present |= BB_PDS_FIX_H_CONF;
		fix->horizontal_confidence = hconf;
	}
	v = annibale_qmi_find_tlv(tlvs, tlen, 0x24u, &len);
	if (v != NULL && len == 12u) {
		float dop[3];
		memcpy(dop, v, 12);
		memcpy(&bits32, v, 4);
		if (pds_f32_finite(bits32)) {
			memcpy(&bits32, v + 4, 4);
			if (pds_f32_finite(bits32)) {
				memcpy(&bits32, v + 8, 4);
				if (pds_f32_finite(bits32)) {
					fix->pdop = dop[0];
					fix->hdop = dop[1];
					fix->vdop = dop[2];
					fix->present |= BB_PDS_FIX_DOP;
				}
			}
		}
	}
	return true;
}

static int
pds_meas_scan(const uint8_t *tlvs, uint16_t tlen, uint8_t type, uint16_t top[4], uint32_t *signal)
{
	uint16_t len = 0;
	const uint8_t *v = annibale_qmi_find_tlv(tlvs, tlen, type, &len);

	if (v == NULL || len < 1u) {
		return -1;
	}
	if ((uint32_t)(1u + 90u * v[0]) != len) {
		return -2;
	}
	for (uint32_t i = 0; i < v[0]; i++) {
		const uint8_t *m = v + 1u + 90u * i;
		uint16_t cn0 = pds_rd16(m + 27u);
		if (cn0 == 0) {
			continue;
		}
		(*signal)++;
		for (unsigned k = 0; k < 4u; k++) {
			if (cn0 > top[k]) {
				for (unsigned j = 3u; j > k; j--) {
					top[j] = top[j - 1u];
				}
				top[k] = cn0;
				break;
			}
		}
	}
	return v[0];
}

static bool
pds_meas_convert(const uint8_t *tlvs, uint16_t tlen)
{
	uint16_t lsys = 0, lsig = 0, lrec = 0;
	const uint8_t *vsys = annibale_qmi_find_tlv(tlvs, tlen, 0x03u, &lsys);
	const uint8_t *vsig = annibale_qmi_find_tlv(tlvs, tlen, 0x1eu, &lsig);
	const uint8_t *vrec = annibale_qmi_find_tlv(tlvs, tlen, 0x1bu, &lrec);
	uint32_t loc_system, signal_mask;
	uint8_t system, signal_type;
	struct pds_meas_batch batch;

	if (vsys == NULL || lsys != 4u || vsig == NULL || lsig != 8u) {
		pds_meas_unsupported++;
		return false;
	}
	loc_system = pds_rd32(vsys);
	signal_mask = pds_rd32(vsig);
	if (loc_system == 1u && signal_mask == 0x1u) {
		system = 1u;
		signal_type = 1u;
	} else if (loc_system == 6u && signal_mask == 0x200u) {
		system = 4u;
		signal_type = 10u;
	} else {
		pds_meas_unsupported++;
		return false;
	}
	if (lrec < 1u || vrec == NULL || (uint32_t)lrec != 1u + 90u * vrec[0]) {
		pds_meas_bad++;
		return false;
	}
	memset(&batch, 0, sizeof(batch));
	batch.system = system;
	batch.signal_type = signal_type;
	for (uint32_t i = 0; i < vrec[0] && batch.count < 24u; i++) {
		const uint8_t *record = vrec + 1u + 90u * i;
		struct bb_pds_measurement *m = &batch.measurements[batch.count];
		uint16_t cn0 = pds_rd16(record + 27u);
		uint32_t time_ms = pds_rd32(record + 35u);
		uint32_t status = pds_rd32(record + 19u);
		uint32_t bits;

		if (pds_rd16(record) == 0 || cn0 == 0 || time_ms >= 604800000u) {
			continue;
		}
		m->svid = pds_rd16(record);
		m->cn0 = cn0;
		m->sv_time_ms = time_ms;
		m->health = record[9];
		m->glo_frequency = record[2];
		memcpy(&bits, record + 39u, 4);
		if (pds_f32_finite(bits)) memcpy(&m->sv_time_sub_ms, &bits, 4);
		memcpy(&bits, record + 43u, 4);
		if (pds_f32_finite(bits)) memcpy(&m->sv_time_unc_ms, &bits, 4);
		if ((status & 0x10u) != 0 && (status & 0x400u) == 0) {
			uint32_t dbits;
			memcpy(&dbits, record + 47u, 4);
			if (pds_f32_finite(dbits)) {
				memcpy(&m->doppler, &dbits, 4);
				memcpy(&dbits, record + 51u, 4);
				if (pds_f32_finite(dbits)) {
					memcpy(&m->doppler_unc, &dbits, 4);
					m->flags |= BB_PDS_MEAS_CP_VALID;
				}
			}
		}
		m->flags |= BB_PDS_MEAS_CN0_VALID;
		if (batch.clock_ms == 0) {
			batch.clock_ms = time_ms ? time_ms : 1u;
		}
		batch.count++;
	}
	if (batch.count == 0) {
		return false;
	}
	if (pds_meas_head - pds_meas_tail >= sizeof(pds_meas_ring) / sizeof(pds_meas_ring[0])) {
		pds_meas_bad++;
		return false;
	}
	pds_meas_ring[pds_meas_head++ % 4u] = batch;
	return true;
}

static void
pds_meas_diag(const uint8_t *tlvs, uint16_t tlen)
{
	uint16_t lseq = 0, ltotal = 0, lsys = 0, lsig = 0;
	const uint8_t *vseq = annibale_qmi_find_tlv(tlvs, tlen, 0x01u, &lseq);
	const uint8_t *vtotal = annibale_qmi_find_tlv(tlvs, tlen, 0x02u, &ltotal);
	const uint8_t *vsys = annibale_qmi_find_tlv(tlvs, tlen, 0x03u, &lsys);
	const uint8_t *vsig = annibale_qmi_find_tlv(tlvs, tlen, 0x1eu, &lsig);
	unsigned seq = vseq != NULL && lseq == 1u ? vseq[0] : 0u;
	unsigned total = vtotal != NULL && ltotal == 1u ? vtotal[0] : 0u;
	uint32_t sys = vsys != NULL && lsys == 4u ? pds_rd32(vsys) : 0u;
	uint32_t signal = 0;
	int base = -1, add = -1;
	uint64_t sig = 0;
	char tags[160];
	uint16_t off = 0;
	uint32_t used = 0;

	if (vsig != NULL && lsig == 8u) {
		sig = (uint64_t)pds_rd32(vsig) | (uint64_t)pds_rd32(vsig + 4) << 32;
	}
	tags[0] = '\0';
	while (off + 3u <= tlen && used + 10u < sizeof(tags)) {
		uint16_t len = pds_rd16(tlvs + off + 1);
		if (len > tlen - off - 3u) {
			break;
		}
		int n = snprintf(tags + used, sizeof(tags) - used, "%s%02x/%u", used ? "," : "", tlvs[off], len);
		if (n <= 0 || used + (uint32_t)n >= sizeof(tags)) {
			break;
		}
		used += (uint32_t)n;
		off = (uint16_t)(off + 3u + len);
	}
	if (seq == 0 || total == 0) {
		pds_meas_bad++;
	}
	modem_loc_diag.gnss_seq++;
	if (seq != 0 && total != 0) {
		if (seq == 1 || total != pds_meas_epoch_total ||
		    (pds_meas_epoch_last != 0 && seq <= pds_meas_epoch_last)) {
			pds_meas_epoch_total = (uint8_t)total;
			pds_meas_epoch_last = 0;
			pds_meas_epoch_meas = 0;
			pds_meas_epoch_signal = 0;
			memset(pds_meas_epoch_top, 0, sizeof(pds_meas_epoch_top));
		}
		base = pds_meas_scan(tlvs, tlen, 0x1bu, pds_meas_epoch_top, &signal);
		add = pds_meas_scan(tlvs, tlen, 0x2eu, pds_meas_epoch_top, &signal);
		if (base == -2 || add == -2) {
			pds_meas_bad++;
		}
		if (base > 0) {
			pds_meas_epoch_meas += (uint32_t)base;
		}
		if (add > 0) {
			pds_meas_epoch_meas += (uint32_t)add;
		}
		pds_meas_epoch_signal += signal;
		if (seq > pds_meas_epoch_last) {
			pds_meas_epoch_last = (uint8_t)seq;
		}
		if (seq == total) {
			modem_loc_diag.gnss_meas = pds_meas_epoch_meas > 255u ? 255u : (uint8_t)pds_meas_epoch_meas;
			modem_loc_diag.gnss_signal = pds_meas_epoch_signal > 255u ? 255u : (uint8_t)pds_meas_epoch_signal;
			modem_loc_diag.gnss_cn0_max = pds_meas_epoch_top[0];
			uint32_t sum = pds_meas_epoch_top[0] + pds_meas_epoch_top[1] +
			    pds_meas_epoch_top[2] + pds_meas_epoch_top[3];
			uint32_t count = pds_meas_epoch_signal < 4u ? pds_meas_epoch_signal : 4u;
			modem_loc_diag.gnss_cn0_top4 = count ? (uint16_t)(sum / count) : 0u;
		}
	}
	if (pds_meas_events <= 32u || seq <= 1u) {
		printf("annibale-modem: PDS LOC meas seq=%u total=%u sys=%u base=%d add=%d sig=%#llx cn0_max=%u cn0_top4=%u tags=%s\n",
		    seq, total, sys, base, add, (unsigned long long)sig, pds_meas_epoch_top[0],
		    modem_loc_diag.gnss_cn0_top4, tags);
	}
}

static void
annibale_pds_loc_rx(uint8_t flags, uint16_t txn, uint16_t msg, const uint8_t *tlvs, uint16_t tlen)
{
	if (flags == 0x02u) {
		uint16_t result = 0, error = 0;
		if (!svc_qmi_read_result(tlvs, tlen, &result, &error)) {
			return;
		}
		if (msg == PDS_LOC_SET_MODE && pds_mode_txn != 0 && txn == pds_mode_txn) {
			pds_mode_txn = 0;
			pds_mode_deadline = 0;
			if (result == 0) {
				pds_mode_confirmed = 1;
			}
			printf("annibale-modem: PDS LOC mode result=%u err=%u\n", result, error);
		} else if (msg == PDS_LOC_START && pds_start_txn != 0 && txn == pds_start_txn) {
			pds_start_txn = 0;
			pds_start_deadline = 0;
			if (result == 0) {
				pds_started = 1;
			}
			printf("annibale-modem: PDS LOC start result=%u err=%u\n", result, error);
		} else if (msg == PDS_LOC_STOP && pds_stop_txn != 0 && txn == pds_stop_txn) {
			pds_stop_txn = 0;
			pds_stop_deadline = 0;
			if (result == 0) {
				pds_started = 0;
			}
			printf("annibale-modem: PDS LOC stop result=%u err=%u\n", result, error);
		} else if (msg == PDS_LOC_SET_MEAS && pds_meas_txn != 0 && txn == pds_meas_txn) {
			pds_meas_txn = 0;
			pds_meas_deadline = 0;
			if (result == 0) {
				pds_meas_configured = 1;
			}
			printf("annibale-modem: PDS LOC measurement config result=%u err=%u\n", result, error);
		}
		return;
	}
	if (flags == 0x04u && msg == PDS_LOC_POSITION) {
		struct bb_pds_fix fix;
		pds_fix_events++;
		if (!pds_fix_from_loc(tlvs, tlen, &fix)) {
			pds_fix_bad++;
			return;
		}
		if (pds_fix_head - pds_fix_tail >= sizeof(pds_fix_ring) / sizeof(pds_fix_ring[0])) {
			pds_fix_bad++;
			return;
		}
		fix.seq = pds_fix_head + 1u;
		pds_fix_ring[pds_fix_head % 4u] = fix;
		pds_fix_head++;
	}
	if (flags == 0x04u && msg == PDS_LOC_GNSS_MEAS) {
		pds_meas_events++;
		pds_meas_diag(tlvs, tlen);
		pds_meas_convert(tlvs, tlen);
	}
}

static void
annibale_loc_slot_rx(bool current, uint8_t flags, uint16_t txn, uint16_t msg, const uint8_t *tlvs, uint16_t tlen)
{
	bool rev_done = false, retry_min = false;

	if (current) {
		annibale_pds_loc_rx(flags, txn, msg, tlvs, tlen);
	}
	modem_loc_handle_rx(flags, txn, msg, tlvs, tlen, &rev_done, &loc_reg_ok, &retry_min);
	if (rev_done) {
		loc_rev_done = true;
	}
	if (loc_rev_done && !loc_reg_sent) {
		static const uint8_t loc_reg_tlvs[] = { 0x01, 0x08, 0x00, 0x87, 0x01, 0x00, 0x01, 0, 0, 0, 0,
			0x10, 0x04, 0x00, 'g', 'p', 's', 0, 0x11, 0x04, 0x00, 0x01, 0, 0, 0 };
		loc_reg_sent = true;
		if (modem_qmi_send(SLOT_LOC, QMI_LOC_REG_EVENTS, loc_reg_tlvs, sizeof(loc_reg_tlvs)) == 0) {
			printf("annibale-modem: QMI LOC REG_EVENTS mask=0x1000187\n");
		}
	}
	if (retry_min && !loc_min_retried) {
		static const uint8_t min_tlvs[] = { 0x01, 0x08, 0x00, 0x01, 0, 0, 0, 0, 0, 0, 0,
			0x10, 0x04, 0x00, 'g', 'p', 's', 0, 0x11, 0x04, 0x00, 0x01, 0, 0, 0 };
		loc_min_retried = true;
		if (modem_qmi_send(SLOT_LOC, QMI_LOC_REG_EVENTS, min_tlvs, sizeof(min_tlvs)) == 0) {
			printf("annibale-modem: QMI LOC fallback REG_EVENTS mask=0x01\n");
		}
	}
}

void
annibale_pds_set_wanted(int active, uint32_t interval_ms)
{
	lck_mtx_lock(&modem_lock);
	pds_want_active = active != 0;
	if (interval_ms != 0) {
		pds_want_interval_ms = interval_ms;
	}
	lck_mtx_unlock(&modem_lock);
}

/*
 * Runs after annibale_bb_poll on the modem worker, with no lock held.  One control request is
 * outstanding on LOC at a time; position indications are copied out under modem_lock and queued
 * to the bridge after releasing it.
 */
static void
annibale_pds_worker_step(void)
{
	struct bb_pds_fix fixes[4];
	struct pds_meas_batch measurement;
	unsigned nfix = 0;
	bool have_measurement = false;

	lck_mtx_lock(&modem_lock);
	if (!loc_reg_ok) {
		pds_mode_confirmed = pds_started = 0;
		pds_meas_configured = 0;
		pds_mode_txn = pds_start_txn = pds_stop_txn = pds_meas_txn = 0;
		pds_mode_deadline = pds_start_deadline = pds_stop_deadline = pds_meas_deadline = 0;
		pds_fix_head = pds_fix_tail = 0;
		modem_loc_diag.gnss_meas = modem_loc_diag.gnss_signal = modem_loc_diag.gnss_used = 0;
		modem_loc_diag.gnss_cn0_max = modem_loc_diag.gnss_cn0_top4 = 0;
		pds_meas_epoch_total = pds_meas_epoch_last = 0;
		pds_meas_epoch_meas = pds_meas_epoch_signal = 0;
		memset(pds_meas_epoch_top, 0, sizeof(pds_meas_epoch_top));
		pds_meas_head = pds_meas_tail = 0;
	}
	if (qmi_slots[SLOT_LOC].online && loc_reg_ok) {
		uint64_t now = mach_absolute_time();
		if (pds_mode_txn != 0 && now >= pds_mode_deadline) {
			pds_mode_txn = pds_mode_deadline = 0;
			printf("annibale-modem: PDS LOC mode timeout\n");
		}
		if (pds_start_txn != 0 && now >= pds_start_deadline) {
			pds_start_txn = pds_start_deadline = 0;
			printf("annibale-modem: PDS LOC start timeout\n");
		}
		if (pds_stop_txn != 0 && now >= pds_stop_deadline) {
			pds_stop_txn = pds_stop_deadline = 0;
			printf("annibale-modem: PDS LOC stop timeout\n");
		}
		if (pds_meas_txn != 0 && now >= pds_meas_deadline) {
			pds_meas_txn = pds_meas_deadline = 0;
			printf("annibale-modem: PDS LOC measurement config timeout\n");
		}
		if (!pds_meas_configured && pds_meas_txn == 0) {
			static const uint8_t meas_tlvs[] = { 0x10, 0x08, 0x00, 0x1f, 0, 0, 0, 0, 0, 0, 0 };
			if (modem_qmi_send_ex(SLOT_LOC, PDS_LOC_SET_MEAS, meas_tlvs, sizeof(meas_tlvs), &pds_meas_txn) != 0) {
				pds_meas_txn = 0;
			} else {
				clock_interval_to_deadline(5u, NSEC_PER_SEC, &pds_meas_deadline);
			}
		}
		if (pds_want_active) {
			if (!pds_mode_confirmed && pds_mode_txn == 0) {
				static const uint8_t mode_tlvs[] = { 0x01, 0x04, 0x00, 0x04, 0, 0, 0 };
				if (modem_qmi_send_ex(SLOT_LOC, PDS_LOC_SET_MODE, mode_tlvs, sizeof(mode_tlvs), &pds_mode_txn) != 0) {
					pds_mode_txn = 0;
				} else {
					clock_interval_to_deadline(5u, NSEC_PER_SEC, &pds_mode_deadline);
				}
			} else if (pds_mode_confirmed && !pds_started && pds_start_txn == 0) {
				uint8_t start_tlvs[] = { 0x01, 0x01, 0x00, PDS_LOC_SESSION_ID,
					0x10, 0x04, 0x00, 0x01, 0, 0, 0, 0x12, 0x04, 0x00, 0x01, 0, 0, 0,
					0x13, 0x04, 0x00, 0, 0, 0, 0 };
				start_tlvs[21] = (uint8_t)pds_want_interval_ms;
				start_tlvs[22] = (uint8_t)(pds_want_interval_ms >> 8);
				start_tlvs[23] = (uint8_t)(pds_want_interval_ms >> 16);
				start_tlvs[24] = (uint8_t)(pds_want_interval_ms >> 24);
				if (modem_qmi_send_ex(SLOT_LOC, PDS_LOC_START, start_tlvs, sizeof(start_tlvs), &pds_start_txn) != 0) {
					pds_start_txn = 0;
				} else {
					clock_interval_to_deadline(5u, NSEC_PER_SEC, &pds_start_deadline);
				}
			} else if (pds_start_txn == 0 && pds_started && pds_want_interval_ms != 0) {
				/* The first implementation keeps the LOC subscription active until stop. */
			}
		} else if (pds_started && pds_stop_txn == 0) {
			static const uint8_t stop_tlvs[] = { 0x01, 0x01, 0x00, PDS_LOC_SESSION_ID };
			if (modem_qmi_send_ex(SLOT_LOC, PDS_LOC_STOP, stop_tlvs, sizeof(stop_tlvs), &pds_stop_txn) != 0) {
				pds_stop_txn = 0;
			} else {
				clock_interval_to_deadline(5u, NSEC_PER_SEC, &pds_stop_deadline);
			}
		}
	}
	while (pds_fix_tail != pds_fix_head && nfix < 4u) {
		fixes[nfix++] = pds_fix_ring[pds_fix_tail % 4u];
		pds_fix_tail++;
	}
	if (pds_meas_tail != pds_meas_head) {
		measurement = pds_meas_ring[pds_meas_tail % 4u];
		pds_meas_tail++;
		have_measurement = true;
	}
	lck_mtx_unlock(&modem_lock);
	for (unsigned i = 0; i < nfix; i++) {
		annibale_bb_pds_publish(&fixes[i]);
		pds_fix_published++;
	}
	if (have_measurement) {
		uint32_t first = measurement.count > 16u ? 16u : measurement.count;
		annibale_bb_pds_publish_measurements(measurement.system, measurement.signal_type,
		    measurement.clock_ms, measurement.measurements, first);
		if (measurement.count > first) {
			annibale_bb_pds_publish_measurements(measurement.system, measurement.signal_type,
			    measurement.clock_ms, measurement.measurements + first, measurement.count - first);
		}
	}
	static uint32_t pds_fix_diag_events;
	if (pds_fix_events != pds_fix_diag_events &&
	    (pds_fix_events <= 5u || (pds_fix_events % 60u) == 0u)) {
		pds_fix_diag_events = pds_fix_events;
		printf("annibale-modem: PDS LOC diag events=%u bad=%u core=%u status=%u pos=%u time=%u published=%u\n",
		    pds_fix_events, pds_fix_bad, pds_fix_bad_core, pds_fix_bad_status, pds_fix_bad_pos,
		    pds_fix_bad_time, pds_fix_published);
	}
}
