#ifndef ANNIBALE_BB_PDS_WIRE_H
#define ANNIBALE_BB_PDS_WIRE_H

#include "annibale_bb_pds.h"

static inline void
bb_pds_wire_wr16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static inline void
bb_pds_wire_wr32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static inline void
bb_pds_wire_wr64(uint8_t *p, uint64_t v)
{
	bb_pds_wire_wr32(p, (uint32_t)v);
	bb_pds_wire_wr32(p + 4, (uint32_t)(v >> 32));
}

static inline uint32_t
bb_pds_wire_float_bits(float value)
{
	uint32_t bits;
	__builtin_memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static inline void
bb_pds_wire_wrf(uint8_t *p, float value)
{
	bb_pds_wire_wr32(p, bb_pds_wire_float_bits(value));
}

static inline void
bb_pds_wire_wrd(uint8_t *p, double value)
{
	uint64_t bits;
	__builtin_memcpy(&bits, &value, sizeof(bits));
	bb_pds_wire_wr64(p, bits);
}

static inline uint32_t
bb_pds_encode_position(const struct bb_pds_fix *fix, uint8_t *pos)
{
	uint32_t valid = 0;

	if (fix == NULL || pos == NULL || (fix->present & BB_PDS_FIX_LATLON) == 0) {
		return 0;
	}
	__builtin_memset(pos, 0, 105);
	if (fix->present & BB_PDS_FIX_UTC) {
		valid |= 1u << 1;
		bb_pds_wire_wr64(pos + 0x0f, fix->utc_ms);
	}
	if (fix->present & BB_PDS_FIX_LEAP) {
		valid |= 1u << 2;
		pos[0x0e] = fix->leap_seconds;
	}
	if (fix->present & BB_PDS_FIX_TIME_UNC) {
		valid |= 1u << 3;
		bb_pds_wire_wr32(pos + 0x17, fix->time_uncertainty_ms_u32);
	}
	valid |= (1u << 4) | (1u << 5);
	bb_pds_wire_wrd(pos + 0x1b, fix->latitude);
	bb_pds_wire_wrd(pos + 0x23, fix->longitude);
	if (fix->present & BB_PDS_FIX_H_ALT) {
		valid |= 1u << 6;
		bb_pds_wire_wrf(pos + 0x2b, fix->ellipsoid_altitude);
	}
	if (fix->present & BB_PDS_FIX_MSL_ALT) {
		valid |= 1u << 7;
		bb_pds_wire_wrf(pos + 0x2f, fix->msl_altitude);
	}
	if (fix->present & BB_PDS_FIX_H_SPEED) {
		valid |= 1u << 8;
		bb_pds_wire_wrf(pos + 0x33, fix->horizontal_speed);
	}
	if (fix->present & BB_PDS_FIX_V_SPEED) {
		valid |= 1u << 9;
		bb_pds_wire_wrf(pos + 0x37, fix->vertical_speed);
	}
	if (fix->present & BB_PDS_FIX_HEADING) {
		valid |= 1u << 10;
		bb_pds_wire_wrf(pos + 0x3b, fix->heading);
	}
	if (fix->present & BB_PDS_FIX_H_UNC) {
		valid |= 1u << 11;
		bb_pds_wire_wrf(pos + 0x3f, fix->horizontal_uncertainty);
	}
	if (fix->present & BB_PDS_FIX_V_UNC) {
		valid |= 1u << 15;
		bb_pds_wire_wrf(pos + 0x4f, fix->vertical_uncertainty);
	}
	if (fix->present & BB_PDS_FIX_HVEL_UNC) {
		valid |= 1u << 16;
		bb_pds_wire_wrf(pos + 0x53, fix->horizontal_speed_uncertainty);
	}
	if (fix->present & BB_PDS_FIX_H_CONF) {
		valid |= 1u << 18;
		pos[0x5b] = fix->horizontal_confidence;
	}
	if (fix->present & BB_PDS_FIX_DOP) {
		valid |= (1u << 19) | (1u << 20) | (1u << 21);
		bb_pds_wire_wrf(pos + 0x5c, fix->pdop);
		bb_pds_wire_wrf(pos + 0x60, fix->hdop);
		bb_pds_wire_wrf(pos + 0x64, fix->vdop);
	}
	if (fix->present & BB_PDS_FIX_MODE) {
		valid |= 1u << 22;
		pos[0x68] = fix->mode;
	}
	bb_pds_wire_wr32(pos, valid);
	return valid;
}

static inline uint32_t
bb_pds_encode_measurement(const struct bb_pds_measurement *measurement, uint8_t *record)
{
	uint32_t valid = 1u << 10;
	uint64_t status = 1ull << 27;

	if (measurement == NULL || record == NULL || measurement->svid == 0 || measurement->cn0 == 0) {
		return 0;
	}
	__builtin_memset(record, 0, 101);
	if ((measurement->flags & BB_PDS_MEAS_FINE_SPEED) != 0 &&
	    (measurement->flags & BB_PDS_MEAS_FINE_SPEED_UNC) != 0) {
		valid |= (1u << 2) | (1u << 3);
		status |= 1u << 5;
	}
	if (measurement->glo_frequency != 0) {
		valid |= 1u;
	}
	bb_pds_wire_wr16(record, measurement->svid);
	bb_pds_wire_wr64(record + 2, valid);
	record[10] = measurement->glo_frequency;
	record[11] = measurement->health;
	bb_pds_wire_wr16(record + 17, measurement->cn0);
	record[21] = 1;
	bb_pds_wire_wr16(record + 22, 1);
	bb_pds_wire_wr32(record + 24, measurement->sv_time_ms);
	bb_pds_wire_wrf(record + 28, measurement->sv_time_sub_ms);
	bb_pds_wire_wrf(record + 32, measurement->sv_time_unc_ms);
	if ((measurement->flags & BB_PDS_MEAS_CP_VALID) != 0) {
		bb_pds_wire_wrf(record + 36, measurement->doppler);
		bb_pds_wire_wrf(record + 40, measurement->doppler_unc);
		status |= 1u << 4;
	}
	bb_pds_wire_wr64(record + 44, status);
	return 101;
}

#endif
