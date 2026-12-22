#ifndef ANNIBALE_BB_PDS_H
#define ANNIBALE_BB_PDS_H

#include <stdint.h>

#define BB_PDS_FIX_UTC       (1u << 0)
#define BB_PDS_FIX_LEAP      (1u << 1)
#define BB_PDS_FIX_TIME_UNC  (1u << 2)
#define BB_PDS_FIX_LATLON    (1u << 3)
#define BB_PDS_FIX_H_ALT     (1u << 4)
#define BB_PDS_FIX_MSL_ALT   (1u << 5)
#define BB_PDS_FIX_H_SPEED   (1u << 6)
#define BB_PDS_FIX_V_SPEED   (1u << 7)
#define BB_PDS_FIX_HEADING   (1u << 8)
#define BB_PDS_FIX_H_UNC     (1u << 9)
#define BB_PDS_FIX_V_UNC     (1u << 10)
#define BB_PDS_FIX_HVEL_UNC  (1u << 11)
#define BB_PDS_FIX_H_CONF    (1u << 12)
#define BB_PDS_FIX_DOP       (1u << 13)
#define BB_PDS_FIX_MODE      (1u << 14)

struct bb_pds_fix {
	uint32_t present;
	uint32_t seq;
	uint32_t time_uncertainty_ms_u32;
	uint64_t utc_ms;
	double latitude, longitude;
	float time_uncertainty_ms;
	float horizontal_uncertainty;
	float ellipsoid_altitude, msl_altitude;
	float horizontal_speed, vertical_speed, heading;
	float horizontal_speed_uncertainty, vertical_uncertainty;
	float pdop, hdop, vdop;
	uint8_t leap_seconds, horizontal_confidence, mode;
};

#define BB_PDS_MEAS_CP_VALID         (1u << 0)
#define BB_PDS_MEAS_CN0_VALID        (1u << 1)
#define BB_PDS_MEAS_FINE_SPEED       (1u << 2)
#define BB_PDS_MEAS_FINE_SPEED_UNC   (1u << 3)

struct bb_pds_measurement {
	uint16_t svid;
	uint16_t cn0;
	uint32_t sv_time_ms;
	uint32_t flags;
	float sv_time_sub_ms;
	float sv_time_unc_ms;
	float doppler;
	float doppler_unc;
	uint8_t glo_frequency;
	uint8_t health;
};

#ifdef __cplusplus
extern "C" {
#endif
void annibale_pds_set_wanted(int active, uint32_t interval_ms);
void annibale_bb_pds_publish(const struct bb_pds_fix *fix);
void annibale_bb_pds_publish_measurements(uint8_t system, uint32_t signal_type, uint32_t clock_ms,
    const struct bb_pds_measurement *measurements, uint32_t count);
#ifdef __cplusplus
}
#endif

#endif
