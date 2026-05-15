/* SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0 */
/*
 * Copyright 2015-2022 CEVA, Inc.
 * Copyright 2026 Nova Dynamics LLC.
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

#include "bno086_sh2.h"
#include "bno086_shtp.h"
#include "bno086_hal.h"		/* for bno086_get_time_us() */

#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/time.h>

#if __has_include(<linux/unaligned.h>)
#include <linux/unaligned.h>
#else
#include <asm/unaligned.h>
#endif

/*
 * Default per-op timeout used when a sh2_Op_t leaves timeout_us == 0.
 * The vendor code interprets 0 as "wait forever", which is unsafe in
 * the kernel; cap it at 1 s so a wedged sensor hub fails the op
 * instead of hanging the caller.
 */
#define SH2_DEFAULT_OP_TIMEOUT_US (1000000)

// ------------------------------------------------------------------------
// Private type definitions

#define CHAN_EXECUTABLE_DEVICE    (1)
#define CHAN_SENSORHUB_CONTROL    (2)
#define CHAN_SENSORHUB_INPUT      (3)
#define CHAN_SENSORHUB_INPUT_WAKE (4)
#define CHAN_SENSORHUB_INPUT_GIRV (5)

// executable/device channel responses
#define EXECUTABLE_DEVICE_CMD_RESET (1)
#define EXECUTABLE_DEVICE_CMD_ON    (2)
#define EXECUTABLE_DEVICE_CMD_SLEEP (3)

// executable/device channel responses
#define EXECUTABLE_DEVICE_RESP_RESET_COMPLETE (1)

// Tags for sensorhub app advertisements.
#define TAG_SH2_VERSION (0x80)
#define TAG_SH2_REPORT_LENGTHS (0x81)

// Max length of sensorhub version string.
#define MAX_VER_LEN (16)

// Max number of report ids supported
#define SH2_MAX_REPORT_IDS (64)

/* Kernel build: always GCC. */
#define PACKED_STRUCT struct __packed

#define ADVERT_TIMEOUT_US (200000)

// Command and Subcommand values
#define SH2_CMD_ERRORS                 1
#define SH2_CMD_COUNTS                 2
#define     SH2_COUNTS_GET_COUNTS          0
#define     SH2_COUNTS_CLEAR_COUNTS        1
#define SH2_CMD_TARE                   3
#define     SH2_TARE_TARE_NOW              0
#define     SH2_TARE_PERSIST_TARE          1
#define     SH2_TARE_SET_REORIENTATION     2
#define SH2_CMD_INITIALIZE             4
#define     SH2_INIT_SYSTEM                1
#define     SH2_INIT_UNSOLICITED           0x80
// #define SH2_CMD_FRS                    5 /* Depreciated */
#define SH2_CMD_DCD                    6
#define SH2_CMD_ME_CAL                 7
#define SH2_CMD_DCD_SAVE               9
#define SH2_CMD_GET_OSC_TYPE           0x0A
#define SH2_CMD_CLEAR_DCD_AND_RESET    0x0B
#define SH2_CMD_CAL                    0x0C
#define     SH2_CAL_START                   0
#define     SH2_CAL_FINISH                  1
#define SH2_CMD_BOOTLOADER             0x0D     /* SH-2 Reference Manual 6.4.12 */
#define     SH2_BL_MODE_REQ                 0
#define     SH2_BL_STATUS_REQ               1
#define SH2_CMD_INTERACTIVE_ZRO        0x0E     /* SH-2 Reference Manual 6.4.13 */
#define SH2_CMD_WHEEL_REQ              0x0F
#define SH2_CMD_DR_CAL_SAVE            0x10

// SENSORHUB_COMMAND_REQ
#define SENSORHUB_COMMAND_REQ        (0xF2)
#define COMMAND_PARAMS (9)
typedef PACKED_STRUCT {
    u8 reportId;
    u8 seq;
    u8 command;
    u8 p[COMMAND_PARAMS];
} CommandReq_t;

// SENSORHUB_COMMAND_RESP
#define SENSORHUB_COMMAND_RESP       (0xF1)
#define RESPONSE_VALUES (11)
typedef PACKED_STRUCT {
    u8 reportId;
    u8 seq;
    u8 command;
    u8 commandSeq;
    u8 respSeq;
    u8 r[RESPONSE_VALUES];
} CommandResp_t;

// SENSORHUB_PROD_ID_REQ
#define SENSORHUB_PROD_ID_REQ        (0xF9)
typedef PACKED_STRUCT {
    u8 reportId;  
    u8 reserved;
} ProdIdReq_t;

// SENSORHUB_PROD_ID_RESP
#define SENSORHUB_PROD_ID_RESP       (0xF8)
typedef PACKED_STRUCT {
    u8 reportId;
    u8 resetCause;
    u8 swVerMajor;
    u8 swVerMinor;
    u32 swPartNumber;
    u32 swBuildNumber;
    u16 swVerPatch;
    u8 reserved0;
    u8 reserved1;
} ProdIdResp_t;

// Report definitions
// Bit fields for Feature Report flags
#define FEAT_CHANGE_SENSITIVITY_MODE_BIT   0
#define FEAT_CHANGE_SENSITIVITY_ENABLE_BIT 1
#define FEAT_WAKEUP_ENABLE_BIT             2
#define FEAT_ALWAYS_ON_ENABLE_BIT          3
#define FEAT_SNIFF_ENABLE_BIT              4
#define FEAT_CHANGE_SENSITIVITY_RELATIVE   (1 << FEAT_CHANGE_SENSITIVITY_MODE_BIT)
#define FEAT_CHANGE_SENSITIVITY_ABSOLUTE   (0 << FEAT_CHANGE_SENSITIVITY_MODE_BIT)
#define FEAT_CHANGE_SENSITIVITY_ENABLED    (1 << FEAT_CHANGE_SENSITIVITY_ENABLE_BIT)
#define FEAT_CHANGE_SENSITIVITY_DISABLED   (0 << FEAT_CHANGE_SENSITIVITY_ENABLE_BIT)
#define FEAT_WAKE_ENABLED                  (1 << FEAT_WAKEUP_ENABLE_BIT)
#define FEAT_WAKE_DISABLED                 (0 << FEAT_WAKEUP_ENABLE_BIT)
#define FEAT_ALWAYS_ON_ENABLED             (1 << FEAT_ALWAYS_ON_ENABLE_BIT)
#define FEAT_ALWAYS_ON_DISABLED            (0 << FEAT_ALWAYS_ON_ENABLE_BIT)
#define FEAT_SNIFF_ENABLED                 (1 << FEAT_SNIFF_ENABLE_BIT)
#define FEAT_SNIFF_DISABLED                (0 << FEAT_SNIFF_ENABLE_BIT)


// GET_FEATURE_REQ
#define SENSORHUB_GET_FEATURE_REQ    (0xFE)
typedef PACKED_STRUCT{
    u8 reportId;
    u8 featureReportId;
} GetFeatureReq_t;

// SENSORHUB_GET_FEATURE_RESP
#define SENSORHUB_GET_FEATURE_RESP   (0xFC)
typedef PACKED_STRUCT{
    u8 reportId;
    u8 featureReportId;      // sensor id
    u8 flags;                // FEAT_... values
    u16 changeSensitivity;
    u32 reportInterval_uS;
    u32 batchInterval_uS;
    u32 sensorSpecific;
} GetFeatureResp_t;


typedef struct sh2_s sh2_t;

typedef int (sh2_OpStart_t)(sh2_t *pSh2);
typedef void (sh2_OpRx_t)(sh2_t *pSh2, const u8 *payload, u16 len);
typedef void (sh2_OpReset_t)(sh2_t *pSh2);

typedef struct sh2_Op_s {
    u32 timeout_us;
    sh2_OpStart_t *start;
    sh2_OpRx_t *rx;
    sh2_OpReset_t *onReset;
} sh2_Op_t;

// Parameters and state information for the operation in progress
typedef union {
    struct {
        CommandReq_t req;
    } sendCmd;
    struct {
        sh2_ProductIds_t *pProdIds;
        u8 nextEntry;
        u8 expectedEntries;
    } getProdIds;
    struct {
        sh2_SensorConfig_t *pConfig;
        sh2_SensorId_t sensorId;
    } getSensorConfig;
    struct {
        const sh2_SensorConfig_t *pConfig;
        sh2_SensorId_t sensorId;
    } setSensorConfig;
    struct {
        u8 sensors;
    } calConfig;
    struct {
        u8 *pSensors;
    } getCalConfig;
} sh2_OpData_t;

struct sh2_s {
    // Pointer to the bno086 device (used by SHTP transport calls).
    struct bno086_data *bno;

    // associated SHTP instance
    void *pShtp;
    
    volatile bool resetComplete;
    char version[MAX_VER_LEN+1];

    // Multi-step operation support
    const sh2_Op_t *pOp;
    int opStatus;
    sh2_OpData_t opData;
    u8 lastCmdId;
    u8 cmdSeq;
    u8 nextCmdSeq;
    
    // Event callback and it's cookie
    sh2_EventCallback_t *eventCallback;
    void * eventCookie;

    // Sensor callback and it's cookie
    sh2_SensorCallback_t *sensorCallback;
    void * sensorCookie;

    // Stats
    u32 execBadPayload;
    u32 emptyPayloads;
    u32 unknownReportIds;

};

#define SENSORHUB_BASE_TIMESTAMP_REF (0xFB)
typedef PACKED_STRUCT {
    u8 reportId;
    s32 timebase;
} BaseTimestampRef_t;

#define SENSORHUB_TIMESTAMP_REBASE   (0xFA)
typedef PACKED_STRUCT {
    u8 reportId;
    s32 timebase;
} TimestampRebase_t;

// SENSORHUB_FORCE_SENSOR_FLUSH
#define SENSORHUB_FORCE_SENSOR_FLUSH (0xF0)
typedef PACKED_STRUCT {
    u8 reportId;
    u8 sensorId;
} ForceFlushReq_t;

// SENSORHUB_FLUSH_COMPLETED    
#define SENSORHUB_FLUSH_COMPLETED    (0xEF)
typedef PACKED_STRUCT {
    u8 reportId;
    u8 sensorId;
} ForceFlushResp_t;

typedef struct sh2_ReportLen_s {
    u8 id;
    u8 len;
} sh2_ReportLen_t;

// ------------------------------------------------------------------------
// Private data

// SH2 state
sh2_t _sh2;

// SH2 Async Event Message
static sh2_AsyncEvent_t sh2AsyncEvent;

// Lengths of reports by report id.
static const sh2_ReportLen_t sh2ReportLens[] = {
    // Sensor reports
    {.id = SH2_ACCELEROMETER,                .len = 10},  
    {.id = SH2_GYROSCOPE_CALIBRATED,         .len = 10},
    {.id = SH2_MAGNETIC_FIELD_CALIBRATED,    .len = 10},
    {.id = SH2_LINEAR_ACCELERATION,          .len = 10},
    {.id = SH2_ROTATION_VECTOR,              .len = 14},
    {.id = SH2_GRAVITY,                      .len = 10},
    {.id = SH2_GYROSCOPE_UNCALIBRATED,       .len = 16},
    {.id = SH2_GAME_ROTATION_VECTOR,         .len = 12},
    {.id = SH2_GEOMAGNETIC_ROTATION_VECTOR,  .len = 14},
    {.id = SH2_PRESSURE,                     .len =  8},
    {.id = SH2_AMBIENT_LIGHT,                .len =  8},
    {.id = SH2_HUMIDITY,                     .len =  6},
    {.id = SH2_PROXIMITY,                    .len =  6},
    {.id = SH2_TEMPERATURE,                  .len =  6},
    {.id = SH2_MAGNETIC_FIELD_UNCALIBRATED,  .len = 16},
    {.id = SH2_TAP_DETECTOR,                 .len =  5},
    {.id = SH2_STEP_COUNTER,                 .len = 12},
    {.id = SH2_SIGNIFICANT_MOTION,           .len =  6},
    {.id = SH2_STABILITY_CLASSIFIER,         .len =  6},
    {.id = SH2_RAW_ACCELEROMETER,            .len = 16},
    {.id = SH2_RAW_GYROSCOPE,                .len = 16},
    {.id = SH2_RAW_MAGNETOMETER,             .len = 16},
    {.id = SH2_STEP_DETECTOR,                .len =  8},
    {.id = SH2_SHAKE_DETECTOR,               .len =  6},
    {.id = SH2_FLIP_DETECTOR,                .len =  6},
    {.id = SH2_PICKUP_DETECTOR,              .len =  8},
    {.id = SH2_STABILITY_DETECTOR,           .len =  6},
    {.id = SH2_PERSONAL_ACTIVITY_CLASSIFIER, .len = 16},
    {.id = SH2_SLEEP_DETECTOR,               .len =  6},
    {.id = SH2_TILT_DETECTOR,                .len =  6},
    {.id = SH2_POCKET_DETECTOR,              .len =  6},
    {.id = SH2_CIRCLE_DETECTOR,              .len =  6},
    {.id = SH2_HEART_RATE_MONITOR,           .len =  6},
    {.id = SH2_ARVR_STABILIZED_RV,           .len = 14},
    {.id = SH2_ARVR_STABILIZED_GRV,          .len = 12},
    {.id = SH2_GYRO_INTEGRATED_RV,           .len = 14},
    {.id = SH2_IZRO_MOTION_REQUEST,          .len =  6},
    {.id = SH2_RAW_OPTICAL_FLOW,             .len = 24},
    {.id = SH2_DEAD_RECKONING_POSE,          .len = 60},
    {.id = SH2_WHEEL_ENCODER,                .len = 12},

    // Other response types
    {.id = SENSORHUB_FLUSH_COMPLETED,        .len =  2},
    {.id = SENSORHUB_COMMAND_RESP,           .len = 16},
    {.id = SENSORHUB_PROD_ID_RESP,           .len = 16},
    {.id = SENSORHUB_TIMESTAMP_REBASE,       .len =  5},
    {.id = SENSORHUB_BASE_TIMESTAMP_REF,     .len =  5},
    {.id = SENSORHUB_GET_FEATURE_RESP,       .len = 17},
};

// ------------------------------------------------------------------------
// Private functions

// SH-2 transaction phases
static int opStart(sh2_t *pSh2, const sh2_Op_t *pOp)
{
    int rc;

    // return error if another operation already in progress
    if (pSh2->pOp) return SH2_ERR_OP_IN_PROGRESS;

    // Establish this operation as the new operation in progress
    pSh2->pOp = pOp;
    pSh2->opStatus = SH2_OK;
    rc = pOp->start(pSh2);  // Call start method
    if (rc != SH2_OK) {
        // Unregister this operation
        pSh2->opStatus = rc;
        pSh2->pOp = 0;
    }

    return rc;
}

static void opRx(sh2_t *pSh2, const u8 *payload, u16 len)
{ 
    if ((pSh2->pOp != 0) &&                      // An operation is in progress
        (pSh2->pOp->rx != 0)) {                  // and it has an rx method
        pSh2->pOp->rx(pSh2, payload, len);  // Call receive method
    }
}

static int opCompleted(sh2_t *pSh2, int status)
{
    // Record status
    pSh2->opStatus = status;

    // Signal that op is done.
    pSh2->pOp = 0;

    return SH2_OK;
}

static void opOnReset(sh2_t *pSh2)
{
    if (pSh2->pOp != 0) {
        if (pSh2->pOp->onReset != 0) {
            // This operation has its own reset handler so use it.
            pSh2->pOp->onReset(pSh2);
        }
        else {
            // No reset handler : abort the operation with SH2_ERR code
            opCompleted(pSh2, SH2_ERR);
        }
    }
}

static u8 getReportLen(u8 reportId)
{
    unsigned n;

    for (n = 0; n < ARRAY_SIZE(sh2ReportLens); n++) {
        if (sh2ReportLens[n].id == reportId) {
            return sh2ReportLens[n].len;
        }
    }

    return 0;
}

static void sensorhubControlHdlr(void *cookie, u8 *payload, u16 len, u32 timestamp)
{
    sh2_t *pSh2 = (sh2_t *)cookie;
    u16 cursor = 0;
    u32 count = 0;
    CommandResp_t *pResp = 0;
    u8 reportId;
    u8 reportLen;

    (void)timestamp;  /* unused. */

    if (len == 0) {
        pSh2->emptyPayloads++;
        return;
    }

    while (cursor < len) {
        /* Get next report id */
        count++;
        reportId = payload[cursor];

        /* Determine report length */
        reportLen = getReportLen(reportId);
        if (reportLen == 0) {
            // An unrecognized report id
            pSh2->unknownReportIds++;
            return;
        }
        if ((u32)cursor + reportLen > len) {
            pSh2->execBadPayload++;
            return;
        }
        else {
            // Check for unsolicited initialize response
            if (reportId == SENSORHUB_COMMAND_RESP) {
                pResp = (CommandResp_t *)(payload+cursor);
                if ((pResp->command == (SH2_CMD_INITIALIZE | SH2_INIT_UNSOLICITED)) &&
                    (pResp->r[1] == SH2_INIT_SYSTEM)) {
                    // This is an unsolicited INIT message.
                    // Ignore this.  EXECUTABLE_DEVICE_RESP_RESET_COMPLETE makes it redundant.
                }

            } // Check for Get Feature Response
            else if (reportId == SENSORHUB_GET_FEATURE_RESP) {
                if (pSh2->eventCallback) {
                    GetFeatureResp_t * pGetFeatureResp;
                    pGetFeatureResp = (GetFeatureResp_t *)(payload + cursor);

                    sh2AsyncEvent.eventId = SH2_GET_FEATURE_RESP;
                    sh2AsyncEvent.sh2SensorConfigResp.sensorId = pGetFeatureResp->featureReportId;
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.changeSensitivityEnabled =
                        ((pGetFeatureResp->flags & FEAT_CHANGE_SENSITIVITY_ENABLED) != 0);
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.changeSensitivityRelative =
                        ((pGetFeatureResp->flags & FEAT_CHANGE_SENSITIVITY_RELATIVE) != 0);
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.wakeupEnabled =
                        ((pGetFeatureResp->flags & FEAT_WAKE_ENABLED) != 0);
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.alwaysOnEnabled =
                        ((pGetFeatureResp->flags & FEAT_ALWAYS_ON_ENABLED) != 0);
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.changeSensitivity =
                        pGetFeatureResp->changeSensitivity;
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.reportInterval_us =
                        pGetFeatureResp->reportInterval_uS;
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.batchInterval_us =
                        pGetFeatureResp->batchInterval_uS;
                    sh2AsyncEvent.sh2SensorConfigResp.sensorConfig.sensorSpecific =
                        pGetFeatureResp->sensorSpecific;

                    pSh2->eventCallback(pSh2->eventCookie, &sh2AsyncEvent);
                }
            }

            // Hand off to operation in progress, if any
            opRx(pSh2, payload+cursor, reportLen);
            cursor += reportLen;
        }
    }
}


static int opProcess(sh2_t *pSh2, const sh2_Op_t *pOp)
{
    u32 timeout_us;
    u32 start_us;
    u32 now_us;
    int status;

    start_us = bno086_get_time_us();

    status = opStart(pSh2, pOp);
    if (status != SH2_OK) {
        return status;
    }

    /* Never wait forever; cap unbounded ops at 1 second. */
    timeout_us = pOp->timeout_us ? pOp->timeout_us : USEC_PER_SEC;

    now_us = start_us;
    // While op not complete and not timed out.
    while ((pSh2->pOp != 0) &&
           ((now_us - start_us) < timeout_us)) {

        if (pSh2->pShtp == 0) {
            // Was SH2 interface closed unexpectedly?
            pSh2->opStatus = SH2_ERR;
            break;
        }

        // Service SHTP to drain whatever the IRQ thread queued.
        shtp_service(pSh2->pShtp);

        // Sleep until the IRQ thread queues another frame, capping
        // the wait so the timeout / op-completion checks still run.
        bno086_transport_wait_rx(pSh2->bno, 1000);

        now_us = bno086_get_time_us();
    }

    if (pSh2->pOp != 0) {
        // Operation has timed out.  Clean up.
        pSh2->pOp = 0;
        pSh2->opStatus = SH2_ERR_TIMEOUT;
    }

    return pSh2->opStatus;
}

// Produce 64-bit microsecond timestamp for a sensor event
static u64 touSTimestamp(u32 hostInt, s32 referenceDelta, u16 delay)
{
    static u32 lastHostInt = 0;
    static u32 rollovers = 0;
    u64 timestamp;

    // Count times hostInt timestamps rolled over to produce upper bits
    if (hostInt < lastHostInt) {
        rollovers++;
    }
    lastHostInt = hostInt;
    
    timestamp = ((u64)rollovers << 32);
    timestamp += hostInt + (referenceDelta + delay) * 100;

    return timestamp;
}

static void sensorhubInputHdlr(sh2_t *pSh2, u8 *payload, u16 len, u32 timestamp)
{
    sh2_SensorEvent_t event;
    u16 cursor = 0;

    s32 referenceDelta = 0;

    while (cursor < len) {
        // Get next report id
        u8 reportId = payload[cursor];

        // Determine report length
        u8 reportLen = getReportLen(reportId);
        if (reportLen == 0) {
            // An unrecognized report id
            pSh2->unknownReportIds++;
            return;
        }
        if ((u32)cursor + reportLen > len) {
            pSh2->execBadPayload++;
            return;
        }
        else {
            if (reportId == SENSORHUB_BASE_TIMESTAMP_REF) {
                const BaseTimestampRef_t *rpt = (const BaseTimestampRef_t *)(payload+cursor);
                
                // store base timestamp reference
                referenceDelta = -rpt->timebase;
            }
            else if (reportId == SENSORHUB_TIMESTAMP_REBASE) {
                const TimestampRebase_t *rpt = (const TimestampRebase_t *)(payload+cursor);

                referenceDelta += rpt->timebase;
            }
            else if (reportId == SENSORHUB_FLUSH_COMPLETED) {
                // Route this as if it arrived on command channel.
                opRx(pSh2, payload+cursor, reportLen);
            }
            else {
                // Sensor event.  Call callback
                u8 *pReport = payload+cursor;
                u16 delay = ((pReport[2] & 0xFC) << 6) + pReport[3];
                event.timestamp_uS = touSTimestamp(timestamp, referenceDelta, delay);
                event.delay_uS = (referenceDelta + delay) * 100;
                event.reportId = reportId;
                memcpy(event.report, pReport, reportLen);
                event.len = reportLen;
                if (pSh2->sensorCallback != 0) {
                    pSh2->sensorCallback(pSh2->sensorCookie, &event);
                }
            }
            
            // Move to next report in the payload
            cursor += reportLen;
        }
    }
}

static void sensorhubInputNormalHdlr(void *cookie, u8 *payload, u16 len, u32 timestamp)
{
    sh2_t *pSh2 = (sh2_t *)cookie;

    sensorhubInputHdlr(pSh2, payload, len, timestamp);
}

static void sensorhubInputWakeHdlr(void *cookie, u8 *payload, u16 len, u32 timestamp)
{
    sh2_t *pSh2 = (sh2_t *)cookie;
    
    sensorhubInputHdlr(pSh2, payload, len, timestamp);
}

static void sensorhubInputGyroRvHdlr(void *cookie, u8 *payload, u16 len, u32 timestamp)
{
    sh2_t *pSh2 = (sh2_t *)cookie;
    sh2_SensorEvent_t event;
    u16 cursor = 0;

    u8 reportId = SH2_GYRO_INTEGRATED_RV;
    u8 reportLen = getReportLen(reportId);

    while (cursor < len) {
        if ((u32)cursor + reportLen > len) {
            pSh2->execBadPayload++;
            return;
        }
        event.timestamp_uS = timestamp;
        event.reportId = reportId;
        memcpy(event.report, payload+cursor, reportLen);
        event.len = reportLen;

        if (pSh2->sensorCallback != 0) {
            pSh2->sensorCallback(pSh2->sensorCookie, &event);
        }

        cursor += reportLen;
    }
}

static void executableDeviceHdlr(void *cookie, u8 *payload, u16 len, u32 timestamp)
{
    sh2_t *pSh2 = (sh2_t *)cookie;

    (void)timestamp;  /* unused */

    /* Discard if length is bad */
    if (len != 1) {
        pSh2->execBadPayload++;
        return;
    }
    
    switch (payload[0]) {
        case EXECUTABLE_DEVICE_RESP_RESET_COMPLETE:
            // reset process is now done.
            pSh2->resetComplete = true;
            
            // Send reset event to SH2 operation processor.
            // Some commands may handle themselves.  Most will be aborted with SH2_ERR.
            opOnReset(pSh2);

            // Notify client that reset is complete.
            sh2AsyncEvent.eventId = SH2_RESET;
            if (pSh2->eventCallback) {
                pSh2->eventCallback(pSh2->eventCookie, &sh2AsyncEvent);
            }
            break;
        default:
            pSh2->execBadPayload++;
            break;
    }
}

static int sendCtrl(sh2_t *pSh2, const u8 *data, u16 len)
{
    return shtp_send(pSh2->pShtp, CHAN_SENSORHUB_CONTROL, data, len);
}

// ------------------------------------------------------------------------
// Get Product ID support

// Get Product ID Op handler
static int getProdIdStart(sh2_t *pSh2)
{
    int rc = SH2_OK;
    ProdIdReq_t req;
    
    pSh2->opData.getProdIds.nextEntry = 0;
    pSh2->opData.getProdIds.expectedEntries = 4;  // Most products supply 4 product ids.
                                                // When the first arrives, we'll know if
                                                // we need to adjust this.
    
    // Set up request to issue
    memset(&req, 0, sizeof(req));
    req.reportId = SENSORHUB_PROD_ID_REQ;
    rc = sendCtrl(pSh2, (u8 *)&req, sizeof(req));

    return rc;
}

static void getProdIdRx(sh2_t *pSh2, const u8 *payload, u16 len)
{
    ProdIdResp_t *resp = (ProdIdResp_t *)payload;
    sh2_ProductIds_t *pProdIds;

    (void)len;  /* unused */

    /* skip this if it isn't the product id response. */
    if (resp->reportId != SENSORHUB_PROD_ID_RESP) return;

    /* Store this product id, if we can */
    pProdIds = pSh2->opData.getProdIds.pProdIds;

    if (pProdIds) {
        /* Store the product id response */
        if (pSh2->opData.getProdIds.nextEntry < pSh2->opData.getProdIds.expectedEntries) {
            sh2_ProductId_t *pProdId = &pProdIds->entry[pSh2->opData.getProdIds.nextEntry];
            
            pProdId->resetCause = resp->resetCause;
            pProdId->swVersionMajor = resp->swVerMajor;
            pProdId->swVersionMinor = resp->swVerMinor;
            pProdId->swPartNumber = resp->swPartNumber;
            pProdId->swBuildNumber = resp->swBuildNumber;
            pProdId->swVersionPatch = resp->swVerPatch;
            pProdId->reserved0 = resp->reserved0;
            pProdId->reserved1 = resp->reserved1;

            if ((pProdId->swPartNumber == 10004095) ||
                (pProdId->swPartNumber == 10004818) ||
                (pProdId->swPartNumber == 10005028)) {
                // FSP200 has 5 product id entries
                pSh2->opData.getProdIds.expectedEntries = 5;
            }


            pSh2->opData.getProdIds.nextEntry++;
        }
    }

    // Complete this operation if there is no storage for more product ids
    if ((pSh2->opData.getProdIds.pProdIds == 0) ||
        (pSh2->opData.getProdIds.nextEntry >= pSh2->opData.getProdIds.expectedEntries)) {
        
        pSh2->opData.getProdIds.pProdIds->numEntries = pSh2->opData.getProdIds.nextEntry;
        opCompleted(pSh2, SH2_OK);
    }

    return;
}

const sh2_Op_t getProdIdOp = {
    .start = getProdIdStart,
    .rx = getProdIdRx,
};

// ------------------------------------------------------------------------
// Set Sensor Config


// ------------------------------------------------------------------------
// Set Sensor Config

// SENSORHUB_SET_FEATURE_CMD
#define SENSORHUB_SET_FEATURE_CMD    (0xFD)
typedef PACKED_STRUCT {
    u8 reportId;             // 0xFD
    u8 featureReportId;      // sensor id
    u8 flags;                // FEAT_... values
    u16 changeSensitivity;
    u32 reportInterval_uS;
    u32 batchInterval_uS;
    u32 sensorSpecific;
} SetFeatureReport_t;

static int setSensorConfigStart(sh2_t *pSh2)
{
    SetFeatureReport_t req;
    u8 flags = 0;
    int rc;
    sh2_SensorConfig_t *pConfig = pSh2->opData.getSensorConfig.pConfig;
    
    if (pConfig->changeSensitivityEnabled)  flags |= FEAT_CHANGE_SENSITIVITY_ENABLED;
    if (pConfig->changeSensitivityRelative) flags |= FEAT_CHANGE_SENSITIVITY_RELATIVE;
    if (pConfig->wakeupEnabled)             flags |= FEAT_WAKE_ENABLED;
    if (pConfig->alwaysOnEnabled)           flags |= FEAT_ALWAYS_ON_ENABLED;
    if (pConfig->sniffEnabled)              flags |= FEAT_SNIFF_ENABLED;

    memset(&req, 0, sizeof(req));
    req.reportId = SENSORHUB_SET_FEATURE_CMD;
    req.featureReportId = pSh2->opData.setSensorConfig.sensorId;
    req.flags = flags;
    req.changeSensitivity = pConfig->changeSensitivity;
    req.reportInterval_uS = pConfig->reportInterval_us;
    req.batchInterval_uS = pConfig->batchInterval_us;
    req.sensorSpecific = pConfig->sensorSpecific;

    rc = sendCtrl(pSh2, (u8 *)&req, sizeof(req));
    opCompleted(pSh2, rc);

    return rc;
}

const sh2_Op_t setSensorConfigOp = {
    .start = setSensorConfigStart,
};

// ------------------------------------------------------------------------
// Get FRS.  Removed: FRS support is intentionally not exposed to the
// kernel driver. See bno086_sh2.h for the supported entry points.

// ------------------------------------------------------------------------
// Support for sending commands

static int sendCmd(sh2_t *pSh2, u8 cmd, u8 p[COMMAND_PARAMS])
{
    int rc = SH2_OK;
    CommandReq_t req;
    int n;

    /* Clear request structure */
    memset(&req, 0, sizeof(req));

    /* Create a command sequence number for this command */
    pSh2->lastCmdId = cmd;
    pSh2->cmdSeq = pSh2->nextCmdSeq++;

    /* set up request to issue */
    req.reportId = SENSORHUB_COMMAND_REQ;
    req.seq = pSh2->cmdSeq;
    req.command = cmd;
    for (n = 0; n < COMMAND_PARAMS; n++) {
        req.p[n] = p[n];
    }
    rc = sendCtrl(pSh2, (u8 *)&req, sizeof(req));
    
    return rc;
}

// Send a command with 0 parameters
static int sendCmd0(sh2_t *pSh2, u8 cmd)
{
    u8 p[COMMAND_PARAMS];

    memset(p, 0, COMMAND_PARAMS);

    return sendCmd(pSh2, cmd, p);
}


static bool wrongResponse(sh2_t *pSh2, CommandResp_t *resp)
{
    if (resp->reportId != SENSORHUB_COMMAND_RESP) return true;
    if (resp->command != pSh2->lastCmdId) return true;
    if (resp->commandSeq != pSh2->cmdSeq) return true;

    return false;
}

// ------------------------------------------------------------------------
// Get Errors


// ------------------------------------------------------------------------
// Get Counts


// ------------------------------------------------------------------------
// Generic Send Command

static int sendCmdStart(sh2_t *pSh2)
{
    int status = sendCmd(pSh2, pSh2->opData.sendCmd.req.command,
                     pSh2->opData.sendCmd.req.p);

    opCompleted(pSh2, status);

    return status;
}

const sh2_Op_t sendCmdOp = {
    .start = sendCmdStart,
};

// ------------------------------------------------------------------------
// Reinit


// ------------------------------------------------------------------------
// Save DCD Now

static int saveDcdNowStart(sh2_t *pSh2)
{
    int status = sendCmd0(pSh2, SH2_CMD_DCD);

    return status;
}

static void saveDcdNowRx(sh2_t *pSh2, const u8 *payload, u16 len)
{
    CommandResp_t *resp = (CommandResp_t *)payload;
    int status = SH2_OK;

    (void)len; /* unused */

    /* Ignore message if it doesn't pertain to this operation */
    if (wrongResponse(pSh2, resp)) return;

    /* Get return status */
    if (resp->r[0] != 0) {
        status = SH2_ERR_HUB;
    }

    opCompleted(pSh2, status);
}

const sh2_Op_t saveDcdNowOp = {
    .start = saveDcdNowStart,
    .rx = saveDcdNowRx,
};

// ------------------------------------------------------------------------
// Get Osc Type


// ------------------------------------------------------------------------
// Set Cal Config

static int setCalConfigStart(sh2_t *pSh2)
{
    u8 p[COMMAND_PARAMS];

    // Clear p.  (Importantly, set subcommand in p[3] to 0, CONFIGURE)
    memset(p, 0, COMMAND_PARAMS);
    
    // Which cal processes to enable/disable
    p[0] = (pSh2->opData.calConfig.sensors & SH2_CAL_ACCEL) ? 1 : 0; // accel cal
    p[1] = (pSh2->opData.calConfig.sensors & SH2_CAL_GYRO)  ? 1 : 0; // gyro cal
    p[2] = (pSh2->opData.calConfig.sensors & SH2_CAL_MAG)   ? 1 : 0; // mag cal
    p[4] = (pSh2->opData.calConfig.sensors & SH2_CAL_PLANAR) ? 1 : 0; // planar cal
    p[5] = (pSh2->opData.calConfig.sensors & SH2_CAL_ON_TABLE) ? 1 : 0; // on-table cal

    p[6] = (pSh2->opData.calConfig.sensors & SH2_CAL_ZERO_GYRO_CONTROL_MASK) >> 5;
    
    return sendCmd(pSh2, SH2_CMD_ME_CAL, p);
}

static void setCalConfigRx(sh2_t *pSh2, const u8 *payload, u16 len)
{
    CommandResp_t *resp = (CommandResp_t *)payload;
    int status = SH2_OK;

    (void)len; /* unused */

    /* Ignore message if it doesn't pertain to this operation */
    if (wrongResponse(pSh2, resp)) return;

    /* Read out data */
    if (resp->r[0] != 0) {
        status = SH2_ERR_HUB;
    }

    /* Complete this operation */
    opCompleted(pSh2, status);
}

const sh2_Op_t setCalConfigOp = {
    .start = setCalConfigStart,
    .rx = setCalConfigRx,
};

// ------------------------------------------------------------------------
// Get Cal Config

static int getCalConfigStart(sh2_t *pSh2)
{
    u8 p[COMMAND_PARAMS];

    // Clear p.  (Importantly, set subcommand in p[3] to 0, CONFIGURE)
    memset(p, 0, COMMAND_PARAMS);
    
    // Subcommand: Get ME Calibration
    p[3] = 0x01;
    
    return sendCmd(pSh2, SH2_CMD_ME_CAL, p);
}

static void getCalConfigRx(sh2_t *pSh2, const u8 *payload, u16 len)
{
    CommandResp_t *resp = (CommandResp_t *)payload;
    int status = SH2_OK;
    u8 sensors;

    (void)len; /* unused */

    /* Ignore message if it doesn't pertain to this operation */
    if (wrongResponse(pSh2, resp)) return;

    /* Read out data */
    if (resp->r[0] != 0) {
        status = SH2_ERR_HUB;
    }
    else {
        /* Unload results into pSensors */
        sensors = 0;
        if (resp->r[1]) sensors |= SH2_CAL_ACCEL;
        if (resp->r[2]) sensors |= SH2_CAL_GYRO;
        if (resp->r[3]) sensors |= SH2_CAL_MAG;
        if (resp->r[4]) sensors |= SH2_CAL_PLANAR;
        *(pSh2->opData.getCalConfig.pSensors) = sensors;
    }
    
    // Complete this operation
    opCompleted(pSh2, status);
}


const sh2_Op_t getCalConfigOp = {
    .start = getCalConfigStart,
    .rx = getCalConfigRx,
};

// ------------------------------------------------------------------------
// Force Flush


// ------------------------------------------------------------------------
// Clear DCD And Reset

static int clearDcdAndResetStart(sh2_t *pSh2)
{
    int status;

    pSh2->resetComplete = false;
    status = sendCmd0(pSh2, SH2_CMD_CLEAR_DCD_AND_RESET);

    return status;
}

static void clearDcdAndResetOnReset(sh2_t *pSh2)
{
    // When reset is detected, this op is complete.
    opCompleted(pSh2, SH2_OK);
}

const sh2_Op_t clearDcdAndResetOp = {
    .start = clearDcdAndResetStart,
    .onReset = clearDcdAndResetOnReset,
};

// ------------------------------------------------------------------------
// Start Cal



// ------------------------------------------------------------------------
// SHTP Event Callback

static void shtpEventCallback(void *cookie, shtp_Event_t shtpEvent) {
    sh2_t *pSh2 = &_sh2;

    (void)cookie; /* unused */

    sh2AsyncEvent.eventId = SH2_SHTP_EVENT;
    sh2AsyncEvent.shtpEvent = shtpEvent;
    if (pSh2->eventCallback) {
        pSh2->eventCallback(pSh2->eventCookie, &sh2AsyncEvent);
    }
}

// ------------------------------------------------------------------------
// Public functions

/**
 * @brief Open a session with a sensor hub.
 *
 * This function should be called before others in this API.
 * An instance of an SH2 HAL should be passed in.
 * This call will result in the open() function of the HAL being called.
 *
 * As part of the initialization process, a callback function is registered that will
 * be invoked when the device generates certain events.  (See sh2_AsyncEventId)
 *
 * @param bno Pointer to the bno086 device, used by the SHTP transport.
 * @param  eventCallback Will be called when events, such as reset complete, occur.
 * @param  eventCookie Will be passed to eventCallback.
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_open(struct bno086_data *bno,
             sh2_EventCallback_t *eventCallback, void *eventCookie)
{
    sh2_t *pSh2 = &_sh2;

    // Validate parameters
    if (bno == NULL) return SH2_ERR_BAD_PARAM;

    // Clear everything in sh2 structure.
    memset(pSh2, 0, sizeof(sh2_t));

    // will go true after reset response from SH.
    pSh2->resetComplete = false;

    // Store reference to bno for future use.
    pSh2->bno = bno;
    pSh2->eventCallback = eventCallback;
    pSh2->eventCookie = eventCookie;
    pSh2->sensorCallback = 0;
    pSh2->sensorCookie = 0;

    // Open SHTP layer
    pSh2->pShtp = shtp_open(pSh2->bno);
    if (pSh2->pShtp == 0) {
        // Error opening SHTP
        return SH2_ERR;
    }

    // Register SHTP event callback
    shtp_setEventCallback(pSh2->pShtp, shtpEventCallback, pSh2);

    // Register with SHTP
    // Register SH2 handlers
    shtp_listenChan(pSh2->pShtp, CHAN_SENSORHUB_CONTROL, sensorhubControlHdlr, pSh2);
    shtp_listenChan(pSh2->pShtp, CHAN_SENSORHUB_INPUT, sensorhubInputNormalHdlr, pSh2);
    shtp_listenChan(pSh2->pShtp, CHAN_SENSORHUB_INPUT_WAKE, sensorhubInputWakeHdlr, pSh2);
    shtp_listenChan(pSh2->pShtp, CHAN_SENSORHUB_INPUT_GIRV, sensorhubInputGyroRvHdlr, pSh2);

    // Register EXECUTABLE handlers
    shtp_listenChan(pSh2->pShtp, CHAN_EXECUTABLE_DEVICE, executableDeviceHdlr, pSh2);

    /*
     * Wait for reset notifications to arrive.
     * The client can't talk to the sensor hub until that happens.
     */
    {
    u32 start_us = bno086_get_time_us();
    u32 now_us = start_us;
    while (((now_us - start_us) < ADVERT_TIMEOUT_US) &&
           (!pSh2->resetComplete))
    {
        shtp_service(pSh2->pShtp);
        bno086_transport_wait_rx(pSh2->bno, 1000);

        now_us = bno086_get_time_us();
    }
    }

    /* No errors. */
    return SH2_OK;
}

/**
 * @brief Close a session with a sensor hub.
 *
 * This should be called at the end of a sensor hub session.
 * The underlying SHTP instance will be closed and the transport
 * will be released.
 */
void sh2_close(void)
{
    sh2_t *pSh2 = &_sh2;
    
    if (pSh2->pShtp != 0) {
        shtp_close(pSh2->pShtp);
    }

    // Clear everything in sh2 structure.
    memset(pSh2, 0, sizeof(sh2_t));
}

/**
 * @brief Service the SH2 device, reading any data that is available and dispatching callbacks.
 *
 * This function should be called periodically by the host system to service an open sensor hub.
 */
void sh2_service(void)
{
    sh2_t *pSh2 = &_sh2;

    if (pSh2->pShtp != 0) {
        shtp_service(pSh2->pShtp);
    }
}

/**
 * @brief Register a function to receive sensor events.
 *
 * @param  callback A function that will be called each time a sensor event is received.
 * @param  cookie  A value that will be passed to the sensor callback function.
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_setSensorCallback(sh2_SensorCallback_t *callback, void *cookie)
{
    sh2_t *pSh2 = &_sh2;
    
    pSh2->sensorCallback = callback;
    pSh2->sensorCookie = cookie;

    return SH2_OK;
}

/**
 * @brief Get Product ID information from Sensorhub.
 *
 * @param  prodIds Pointer to structure that will receive results.
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_getProdIds(sh2_ProductIds_t *prodIds)
{
    sh2_t *pSh2 = &_sh2;
    
    if (pSh2->pShtp == 0) {
        return SH2_ERR;  // sh2 API isn't open
    }

    // clear opData
    memset(&pSh2->opData, 0, sizeof(sh2_OpData_t));
    
    pSh2->opData.getProdIds.pProdIds = prodIds;

    return opProcess(pSh2, &getProdIdOp);
}

/**
 * @brief Set sensor configuration. (e.g enable a sensor at a particular rate.)
 *
 * @param  sensorId Which sensor to configure.
 * @param  pConfig Pointer to structure holding sensor configuration.
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_setSensorConfig(sh2_SensorId_t sensorId, const sh2_SensorConfig_t *pConfig)
{
    sh2_t *pSh2 = &_sh2;
    
    if (pSh2->pShtp == 0) {
        return SH2_ERR;  // sh2 API isn't open
    }
 
    // clear opData
    memset(&pSh2->opData, 0, sizeof(sh2_OpData_t));
    
    // Set up operation
    pSh2->opData.setSensorConfig.sensorId = sensorId;
    pSh2->opData.setSensorConfig.pConfig = pConfig;

    return opProcess(pSh2, &setSensorConfigOp);
}

/**
 * @brief Set the current run-time sensor reorientation using Q14 components.
 *
 * Fixed-point variant of sh2_setReorientation() that takes the quaternion
 * components as raw Q14 signed 16-bit integers (the SH-2 wire format),
 * avoiding any floating-point conversion. Identity is (0, 0, 0, 16384);
 * pass all-zero to clear the tare.
 *
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_setReorientationQ14(s16 x, s16 y, s16 z, s16 w)
{
    sh2_t *pSh2 = &_sh2;
    u8 *p;

    if (pSh2->pShtp == 0) {
        return SH2_ERR;  // sh2 API isn't open
    }

    memset(&pSh2->opData, 0, sizeof(sh2_OpData_t));

    pSh2->opData.sendCmd.req.command = SH2_CMD_TARE;
    pSh2->opData.sendCmd.req.p[0] = SH2_TARE_SET_REORIENTATION;

    p = pSh2->opData.sendCmd.req.p;
    put_unaligned_le16((u16)x, &p[1]);
    put_unaligned_le16((u16)y, &p[3]);
    put_unaligned_le16((u16)z, &p[5]);
    put_unaligned_le16((u16)w, &p[7]);

    return opProcess(pSh2, &sendCmdOp);
}

/**
 * @brief Save Dynamic Calibration Data to flash.
 *
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_saveDcdNow(void)
{
    sh2_t *pSh2 = &_sh2;

    if (pSh2->pShtp == 0) {
        return SH2_ERR;  // sh2 API isn't open
    }

    return opProcess(pSh2, &saveDcdNowOp);
}

/**
 * @brief Enable/Disable dynamic calibration for certain sensors
 *
 * @param  sensors Bit mask to configure which sensors are affected.
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_setCalConfig(u8 sensors)
{
    sh2_t *pSh2 = &_sh2;

    if (pSh2->pShtp == 0) {
        return SH2_ERR;  // sh2 API isn't open
    }

    pSh2->opData.calConfig.sensors = sensors;

    return opProcess(pSh2, &setCalConfigOp);
}

/**
 * @brief Get dynamic calibration configuration settings.
 *
 * @param  pSensors pointer to Bit mask, set on return.
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_getCalConfig(u8 *pSensors)
{
    sh2_t *pSh2 = &_sh2;

    if (pSh2->pShtp == 0) {
        return SH2_ERR;  // sh2 API isn't open
    }

    pSh2->opData.getCalConfig.pSensors = pSensors;

    return opProcess(pSh2, &getCalConfigOp);
}

/**
 * @brief Command clear DCD in RAM, then reset sensor hub.
 *
 * @return SH2_OK (0), on success.  Negative value from sh2_err.h on error.
 */
int sh2_clearDcdAndReset(void)
{
    sh2_t *pSh2 = &_sh2;

    if (pSh2->pShtp == 0) {
        return SH2_ERR;  // sh2 API isn't open
    }

    return opProcess(pSh2, &clearDcdAndResetOp);
}

