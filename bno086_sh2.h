/* SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0 */
/*
 * Copyright 2015-2022 CEVA, Inc.
 * Copyright 2026 Nova Dynamics LLC.
 *
 * Derived from sh2/sh2.h, sh2/sh2_hal.h and sh2/sh2_err.h in the
 * CEVA SH-2 reference library.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License and
 * any applicable agreements you may have with CEVA, Inc.
 * You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Kernel-internal SH-2 protocol API for the BNO086 driver.
 *
 * This is the trimmed-down, kernel-typed replacement for the vendor
 * sh2/sh2.h, sh2/sh2_hal.h and sh2/sh2_err.h headers. It exposes only
 * the surface area that bno086_core.c actually needs:
 *
 *   - Sensor configuration / sensor event / product-id / async-event
 *     types used by the data path.
 *   - The handful of sh2_*() entry points called from bno086_core.c
 *     (open/close/service/setSensorCallback/setSensorConfig/getProdIds/
 *      getCalConfig/setCalConfig/saveDcdNow/clearDcdAndReset/
 *      setReorientationQ14).
 *
 * FRS (flash record store) read/write, metadata, error counts, tare,
 * oscillator type, IZRO, wheel-encoder, DFU, and float-quaternion
 * APIs from the vendor library are intentionally not declared here.
 */

#ifndef _BNO086_SH2_H_
#define _BNO086_SH2_H_

#include <linux/types.h>

struct bno086_data;

/* ------------------------------------------------------------------ */
/* SHTP transfer / payload size limits.                               */
/* ------------------------------------------------------------------ */

#define SH2_HAL_MAX_TRANSFER_OUT	128
#define SH2_HAL_MAX_PAYLOAD_OUT		128
#define SH2_HAL_MAX_TRANSFER_IN		1024
#define SH2_HAL_MAX_PAYLOAD_IN		1024

/* ------------------------------------------------------------------ */
/* Error codes (matches vendor sh2_err.h numerically).                */
/* ------------------------------------------------------------------ */

#define SH2_OK			(0)
#define SH2_ERR			(-1)
#define SH2_ERR_BAD_PARAM	(-2)
#define SH2_ERR_OP_IN_PROGRESS	(-3)
#define SH2_ERR_IO		(-4)
#define SH2_ERR_HUB		(-5)
#define SH2_ERR_TIMEOUT		(-6)

/* ------------------------------------------------------------------ */
/* Sensor identifiers (subset used by bno086_reports[]).              */
/* ------------------------------------------------------------------ */

enum sh2_SensorId_e {
	SH2_RAW_ACCELEROMETER             = 0x14,
	SH2_ACCELEROMETER                 = 0x01,
	SH2_LINEAR_ACCELERATION           = 0x04,
	SH2_GRAVITY                       = 0x06,
	SH2_RAW_GYROSCOPE                 = 0x15,
	SH2_GYROSCOPE_CALIBRATED          = 0x02,
	SH2_GYROSCOPE_UNCALIBRATED        = 0x07,
	SH2_RAW_MAGNETOMETER              = 0x16,
	SH2_MAGNETIC_FIELD_CALIBRATED     = 0x03,
	SH2_MAGNETIC_FIELD_UNCALIBRATED   = 0x0f,
	SH2_ROTATION_VECTOR               = 0x05,
	SH2_GAME_ROTATION_VECTOR          = 0x08,
	SH2_GEOMAGNETIC_ROTATION_VECTOR   = 0x09,
	SH2_PRESSURE                      = 0x0a,
	SH2_AMBIENT_LIGHT                 = 0x0b,
	SH2_HUMIDITY                      = 0x0c,
	SH2_PROXIMITY                     = 0x0d,
	SH2_TEMPERATURE                   = 0x0e,
	SH2_RESERVED                      = 0x17,
	SH2_TAP_DETECTOR                  = 0x10,
	SH2_STEP_DETECTOR                 = 0x18,
	SH2_STEP_COUNTER                  = 0x11,
	SH2_SIGNIFICANT_MOTION            = 0x12,
	SH2_STABILITY_CLASSIFIER          = 0x13,
	SH2_SHAKE_DETECTOR                = 0x19,
	SH2_FLIP_DETECTOR                 = 0x1a,
	SH2_PICKUP_DETECTOR               = 0x1b,
	SH2_STABILITY_DETECTOR            = 0x1c,
	SH2_PERSONAL_ACTIVITY_CLASSIFIER  = 0x1e,
	SH2_SLEEP_DETECTOR                = 0x1f,
	SH2_TILT_DETECTOR                 = 0x20,
	SH2_POCKET_DETECTOR               = 0x21,
	SH2_CIRCLE_DETECTOR               = 0x22,
	SH2_HEART_RATE_MONITOR            = 0x23,
	SH2_ARVR_STABILIZED_RV            = 0x28,
	SH2_ARVR_STABILIZED_GRV           = 0x29,
	SH2_GYRO_INTEGRATED_RV            = 0x2A,
	SH2_IZRO_MOTION_REQUEST           = 0x2B,
	SH2_RAW_OPTICAL_FLOW              = 0x2C,
	SH2_DEAD_RECKONING_POSE           = 0x2D,
	SH2_WHEEL_ENCODER                 = 0x2E,
	SH2_MAX_SENSOR_ID                 = 0x2E,
};
typedef u8 sh2_SensorId_t;

/* ------------------------------------------------------------------ */
/* Sensor configuration / event records.                              */
/* ------------------------------------------------------------------ */

typedef struct sh2_SensorConfig {
	bool	changeSensitivityEnabled;
	bool	changeSensitivityRelative;
	bool	wakeupEnabled;
	bool	alwaysOnEnabled;
	bool	sniffEnabled;
	u16	changeSensitivity;
	u32	reportInterval_us;
	u32	batchInterval_us;
	u32	sensorSpecific;
} sh2_SensorConfig_t;

#define SH2_MAX_SENSOR_EVENT_LEN	60
typedef struct sh2_SensorEvent {
	u64	timestamp_uS;
	s64	delay_uS;
	u8	len;
	u8	reportId;
	u8	report[SH2_MAX_SENSOR_EVENT_LEN];
} sh2_SensorEvent_t;

typedef void (sh2_SensorCallback_t)(void *cookie, sh2_SensorEvent_t *pEvent);

/* ------------------------------------------------------------------ */
/* Product-id record (returned by sh2_getProdIds).                    */
/* ------------------------------------------------------------------ */

typedef struct sh2_ProductId_s {
	u8	resetCause;
	u8	swVersionMajor;
	u8	swVersionMinor;
	u32	swPartNumber;
	u32	swBuildNumber;
	u16	swVersionPatch;
	u8	reserved0;
	u8	reserved1;
} sh2_ProductId_t;

#define SH2_MAX_PROD_ID_ENTRIES	5
typedef struct sh2_ProductIds_s {
	sh2_ProductId_t entry[SH2_MAX_PROD_ID_ENTRIES];
	u8 numEntries;
} sh2_ProductIds_t;

/* ------------------------------------------------------------------ */
/* Async-event delivery (reset / SHTP error / get-feature response).  */
/* ------------------------------------------------------------------ */

enum sh2_AsyncEventId_e {
	SH2_RESET,
	SH2_SHTP_EVENT,
	SH2_GET_FEATURE_RESP,
};
typedef enum sh2_AsyncEventId_e sh2_AsyncEventId_t;

enum sh2_ShtpEvent_e {
	SH2_SHTP_TX_DISCARD          = 0,
	SH2_SHTP_SHORT_FRAGMENT      = 1,
	SH2_SHTP_TOO_LARGE_PAYLOADS  = 2,
	SH2_SHTP_BAD_RX_CHAN         = 3,
	SH2_SHTP_BAD_TX_CHAN         = 4,
	SH2_SHTP_BAD_FRAGMENT        = 5,
	SH2_SHTP_BAD_SN              = 6,
	SH2_SHTP_INTERRUPTED_PAYLOAD = 7,
};
typedef u8 sh2_ShtpEvent_t;

typedef struct sh2_SensorConfigResp_e {
	sh2_SensorId_t sensorId;
	sh2_SensorConfig_t sensorConfig;
} sh2_SensorConfigResp_t;

typedef struct sh2_AsyncEvent {
	u32 eventId;
	union {
		sh2_ShtpEvent_t shtpEvent;
		sh2_SensorConfigResp_t sh2SensorConfigResp;
	};
} sh2_AsyncEvent_t;

typedef void (sh2_EventCallback_t)(void *cookie, sh2_AsyncEvent_t *pEvent);

/* ------------------------------------------------------------------ */
/* Calibration enable bitmask (passed to sh2_set/getCalConfig).       */
/* ------------------------------------------------------------------ */

#define SH2_CAL_ACCEL		(0x01)
#define SH2_CAL_GYRO		(0x02)
#define SH2_CAL_MAG		(0x04)
#define SH2_CAL_PLANAR		(0x08)
#define SH2_CAL_ON_TABLE	(0x10)

/* Bits 5..6 select zero-gyro control mode. */
#define SH2_CAL_ZERO_GYRO_CONTROL_MASK				(0x60)
#define SH2_CAL_ZERO_GYRO_CONTROL_ON_TABLE_DETECT		(0 << 5)
#define SH2_CAL_ZERO_GYRO_CONTROL_NEVER				(1 << 5)
#define SH2_CAL_ZERO_GYRO_CONTROL_ON_TABLE_CLASS		(2 << 5)
#define SH2_CAL_ZERO_GYRO_CONTROL_ON_TABLE_CLASS_OR_LONG_TERM_STABLE	(3 << 5)

/* ------------------------------------------------------------------ */
/* Public entry points.                                               */
/* ------------------------------------------------------------------ */

int  sh2_open(struct bno086_data *bno,
	      sh2_EventCallback_t *eventCallback, void *eventCookie);
void sh2_close(void);
void sh2_service(void);
int  sh2_setSensorCallback(sh2_SensorCallback_t *callback, void *cookie);
int  sh2_getProdIds(sh2_ProductIds_t *prodIds);
int  sh2_setSensorConfig(sh2_SensorId_t sensorId,
			 const sh2_SensorConfig_t *pConfig);
int  sh2_setCalConfig(u8 sensors);
int  sh2_getCalConfig(u8 *pSensors);
int  sh2_saveDcdNow(void);
int  sh2_clearDcdAndReset(void);

/* Fixed-point reorientation entry point (kernel build cannot use the
 * vendor's float-taking sh2_setReorientation()). Quaternion in Q14.
 */
int  sh2_setReorientationQ14(s16 x, s16 y, s16 z, s16 w);

#endif /* _BNO086_SH2_H_ */
