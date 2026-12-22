#ifndef _SYS_ANNIBALE_SENSORS_H_
#define _SYS_ANNIBALE_SENSORS_H_

#include <sys/ioccom.h>
#include <sys/types.h>
#include <stdint.h>

#define ANNIBALE_SENSORS_DEVICE          "/dev/annibale-sensors"

/* Apple Vendor HID usage page (0xFF00) usages for ALS and Proximity */
#define HID_PAGE_APPLE_VENDOR           0xff00
#define HID_USAGE_APPLE_ALS             0x0004
#define HID_USAGE_APPLE_PROXIMITY       0x0008

/* Sensor sample source flags. Publication contract with input26-service: the ALS HID service
 * is registered, and the auto-brightness control loop with it fed, only while at least one of
 * HW_I2C, ADSP_SSC or INJECTED is set; the compile-time placeholder carries DEFAULT alone and
 * never reaches the system. INJECTED is asserted only by writes that carry ALS data (the als_lux
 * boot-arg, the kern.annibale.als_lux sysctl, lux or plain-number writes and whole-sample writes
 * to /dev/annibale-sensors); proximity-only writes must not assert it, or the placeholder
 * als_lux would become publishable. */
#define ANNIBALE_SENSOR_SRC_DEFAULT      (1u << 0)
#define ANNIBALE_SENSOR_SRC_HW_I2C       (1u << 1)
#define ANNIBALE_SENSOR_SRC_ADSP_SSC     (1u << 2)
#define ANNIBALE_SENSOR_SRC_INJECTED     (1u << 3)
#define ANNIBALE_SENSOR_SRC_FRONT_OK     (1u << 4)
#define ANNIBALE_SENSOR_SRC_BACK_OK      (1u << 5)

/* K90 (annibale, SM8750) factory calibration defaults from persist/sensors */
#define ANNIBALE_GLS6151_I2C_ADDR       0x31
#define ANNIBALE_GLS6151_IRQ_GPIO       163
#define ANNIBALE_GLS6151_PROX_OFFSET    585
#define ANNIBALE_GLS6151_PROX_NEAR      1041
#define ANNIBALE_GLS6151_PROX_FAR       747

#define ANNIBALE_STK6A2X_I2C_ADDR       0x47
#define ANNIBALE_STK6A2X_IRQ_GPIO       35

struct annibale_sensor_sample {
	uint64_t timestamp;             /* mach_absolute_time() of latest update */
	uint32_t als_lux;               /* calibrated ambient light illuminance in lux */
	uint32_t clear_raw;             /* front ALS clear channel raw count */
	uint32_t ir_raw;                /* front ALS IR channel raw count */
	uint32_t prox_raw;              /* proximity raw ADC count (crosstalk baseline = 585) */
	uint16_t prox_distance_mm;      /* estimated distance in mm (0 = near, 50 = far) */
	uint8_t  prox_near;             /* 1 = near (detected), 0 = far */
	uint8_t  source_flags;          /* ANNIBALE_SENSOR_SRC_* bitmask */
};

struct annibale_sensors_state {
	struct annibale_sensor_sample sample;
	uint32_t back_als_lux;          /* rear ALS (stk6a2x) illuminance in lux */
	uint32_t prox_crosstalk;        /* proximity crosstalk baseline offset (default 585) */
	uint32_t prox_near_thresh;      /* proximity near threshold (default 1041) */
	uint32_t prox_far_thresh;       /* proximity far threshold (default 747) */
	uint32_t als_scale_milli;       /* ALS calibration multiplier in milli-units (1000 = 1.0x) */
	uint32_t front_irq_gpio;        /* TLMM GPIO 163 pin state */
	uint32_t back_irq_gpio;         /* TLMM GPIO 35 pin state */
	uint32_t poll_count;            /* cumulative sensor poll/update count */
};

#define ANNIBALE_SENSORS_GET_STATE       _IOR('S', 1, struct annibale_sensors_state)
#define ANNIBALE_SENSORS_SET_STATE       _IOW('S', 2, struct annibale_sensor_sample)
#define ANNIBALE_SENSORS_CALIBRATE       _IOWR('S', 3, struct annibale_sensors_state)

/* Opt-in diagnostic; EAGAIN until a fresh SSC sample is available. */
struct annibale_accel_snapshot_v1 {
	uint64_t received_at;           /* AP mach_absolute_time(), not the SSC sample clock */
	uint64_t ssc_status;            /* raw SSC status; missing protobuf field decodes as 0 */
	uint32_t sequence;              /* accepted finite SSC samples since boot, modulo 2^32 */
	int32_t sensor_xyz_milli[3];    /* SSC axes: mm/s² for acceleration, mrad/s for angular velocity */
};
#define ANNIBALE_SENSORS_GET_ACCEL_V1    _IOR('S', 4, struct annibale_accel_snapshot_v1)

typedef struct annibale_accel_snapshot_v1 annibale_motion_snapshot_v1;
#define ANNIBALE_SENSORS_GET_GYRO_V1     _IOR('S', 5, annibale_motion_snapshot_v1)
#define ANNIBALE_SENSORS_GET_MAG_V1      _IOR('S', 7, annibale_motion_snapshot_v1)

/* Per-channel AP receive times are zero until that channel has a valid sample. */
struct annibale_environment_snapshot_v1 {
	struct annibale_sensor_sample sample;
	uint64_t als_received_at;
	uint64_t prox_received_at;
};
#define ANNIBALE_SENSORS_GET_ENVIRONMENT_V1 _IOR('S', 6, struct annibale_environment_snapshot_v1)

struct annibale_environment_edge_v1 {
	uint64_t received_at;
	uint32_t sequence;
	uint32_t near;
};

#define ANNIBALE_ENV_VALID_FRONT_ALS   (1u << 0)
#define ANNIBALE_ENV_VALID_FRONT_IR    (1u << 1)
#define ANNIBALE_ENV_VALID_BACK_RAW    (1u << 2)

struct annibale_environment_snapshot_v2 {
	struct annibale_environment_snapshot_v1 front;
	uint64_t generation;
	uint64_t back_received_at;
	uint32_t back_als_lux;
	uint32_t back_raw;
	uint32_t valid;
	uint32_t edge_count;
	struct annibale_environment_edge_v1 edges[4];
};
#define ANNIBALE_SENSORS_GET_ENVIRONMENT_V2 _IOR('S', 9, struct annibale_environment_snapshot_v2)

/* Each timestamp belongs to this sample. The SSC clock has not been aligned to Mach time. */
struct annibale_motion_snapshot_v2 {
	annibale_motion_snapshot_v1 sample;
	uint64_t ssc_ticks;
	uint64_t flags;
};
#define ANNIBALE_MOTION_HAS_SSC_TICKS  (1ULL << 0)
#define ANNIBALE_SENSORS_GET_ACCEL_V2  _IOR('S', 4, struct annibale_motion_snapshot_v2)
#define ANNIBALE_SENSORS_GET_GYRO_V2   _IOR('S', 5, struct annibale_motion_snapshot_v2)
#define ANNIBALE_SENSORS_GET_MAG_V2    _IOR('S', 8, struct annibale_motion_snapshot_v2)

/* The userland HID event system gives each virtual service a registry ID.
 * CLSPUHIDDriverInterface resolves that ID through IORegistryEntryIDMatching. */
#define ANNIBALE_SENSORS_SET_SPU_ID    _IOW('S', 10, uint64_t)

/* Serialized IOHIDEvent for the FastPath user client of a virtual SPU service. */
struct annibale_spu_event {
	uint64_t registry_id;
	uint32_t length;
	uint8_t data[256];
};
#define ANNIBALE_SENSORS_SPU_EVENT     _IOW('S', 11, struct annibale_spu_event)

#ifdef KERNEL
#ifdef __cplusplus
extern "C" {
#endif
void annibale_sensors_init(void);
void annibale_sensors_report(uint32_t als_lux, uint32_t clear_raw, uint32_t ir_raw,
    uint32_t prox_raw, uint8_t prox_near, uint8_t source_flags);
int annibale_sensors_accel_xyz(int32_t xyz[3], uint64_t * received_at);
int annibale_sensors_mag_xyz(int32_t xyz[3], uint64_t * received_at);
int annibale_spu_post_event(uint64_t registry_id, const void *data, uint32_t length);
#ifdef __cplusplus
}
#endif
#endif

#endif /* _SYS_ANNIBALE_SENSORS_H_ */
