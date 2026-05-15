/* SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0 */
/*
 * Copyright 2015-21 CEVA, Inc.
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

/*
 * Sensor Hub Transport Protocol (SHTP) API
 */

#include "bno086_shtp.h"
#include "bno086_sh2.h"		/* for SH2_OK / SH2_ERR_* */
#include "bno086_hal.h"		/* for bno086_transport_* */

#include <linux/delay.h>
#include <linux/kernel.h>	/* for min() */
#include <linux/sched.h>
#include <linux/string.h>

#define SHTP_TX_RETRY_LIMIT 100

// ------------------------------------------------------------------------
// Private types

#define SHTP_INSTANCES (1)  // Number of SHTP devices supported
#define SHTP_MAX_CHANS (8)  // Max channels per SHTP device
#define SHTP_HDR_LEN (4)

typedef struct shtp_Channel_s {
    u8 nextOutSeq;
    u8 nextInSeq;
    shtp_Callback_t *callback;
    void *cookie;
} shtp_Channel_t;

// Per-instance data for SHTP
typedef struct shtp_s {
    // Associated bno086 device.
    // If NULL, this indicates the SHTP instance is available for new opens.
    struct bno086_data *bno;

    // Asynchronous Event callback and it's cookie
    shtp_EventCallback_t *eventCallback;
    void * eventCookie;

    // Transmit support
    u8 outTransfer[SH2_HAL_MAX_TRANSFER_OUT];

    // Receive support
    u16 inRemaining;
    u8  inChan;
    u8  inPayload[SH2_HAL_MAX_PAYLOAD_IN];
    u16 inCursor;
    u32 inTimestamp;
    u8 inTransfer[SH2_HAL_MAX_TRANSFER_IN];

    // SHTP Channels
    shtp_Channel_t      chan[SHTP_MAX_CHANS];

    // Stats
    u32 rxBadChan;
    u32 rxShortFragments;
    u32 rxTooLargePayloads;
    u32 rxInterruptedPayloads;
    
    u32 badTxChan;
    u32 txDiscards;
    u32 txTooLargePayloads;

} shtp_t;


// ------------------------------------------------------------------------
// Private data

static shtp_t instances[SHTP_INSTANCES];

static bool shtp_initialized = false;

// ------------------------------------------------------------------------
// Private functions

static void shtp_init(void)
{
    int n;

    /* Clear bno pointer in every instance.  This marks them as unallocated. */
    for (n = 0; n < SHTP_INSTANCES; n++) {
        instances[n].bno = NULL;
    }

    /* Set the initialized flag so this doesn't happen again. */
    shtp_initialized = true;
}

static shtp_t *getInstance(void)
{
    int n;

    for (n = 0; n < SHTP_INSTANCES; n++) {
        if (instances[n].bno == NULL) {
            /* This instance is free */
            return &instances[n];
        }
    }

    /* Can't give an instance, none are free */
    return 0;
}

// Send a cargo as a sequence of transports
static int txProcess(shtp_t *pShtp, u8 chan, const u8* pData, u32 len)
{
    int status = SH2_OK;
    
    bool continuation = false;
    u16 cursor = 0;
    u16 remaining;
    u16 transferLen;  // length of transfer, minus the header
    u16 lenField;

    cursor = 0;
    remaining = len;
    while (remaining > 0) {
        // How much data (not header) can we send in next transfer
        transferLen = min_t(u16, remaining,
                    SH2_HAL_MAX_TRANSFER_OUT - SHTP_HDR_LEN);
        
        // Length field will be transferLen + SHTP_HDR_LEN
        lenField = transferLen + SHTP_HDR_LEN;

        // Put the header in the out buffer
        pShtp->outTransfer[0] = lenField & 0xFF;
        pShtp->outTransfer[1] = (lenField >> 8) & 0x7F;
        if (continuation) {
            pShtp->outTransfer[1] |= 0x80;
        }
        pShtp->outTransfer[2] = chan;
        pShtp->outTransfer[3] = pShtp->chan[chan].nextOutSeq++;

        // Stage one tranfer in the out buffer
        memcpy(pShtp->outTransfer+SHTP_HDR_LEN, pData+cursor, transferLen);
        remaining -= transferLen;
        cursor += transferLen;

        // Transmit (try repeatedly while transport write returns 0)
        status = bno086_transport_write(pShtp->bno, pShtp->outTransfer, lenField);
        {
            int retries = 0;
            while (status == 0)
            {
                if (++retries > SHTP_TX_RETRY_LIMIT) {
                    pShtp->txDiscards++;
                    return SH2_ERR_IO;
                }
                shtp_service(pShtp);
                usleep_range(50, 200);
                cond_resched();

                status = bno086_transport_write(pShtp->bno, pShtp->outTransfer, lenField);
            }
        }
        
        if (status < 0)
        {
            // Error, throw away this cargo
            pShtp->txDiscards++;
            return status;
        }

        // For the rest of this transmission, packets are continuations.
        continuation = true;
    }

    return SH2_OK;
}

static void rxAssemble(shtp_t *pShtp, u8 *in, u16 len, u32 t_us)
{
    u16 payloadLen;
    bool continuation;
    u8 chan = 0;
    u8 seq = 0;

    // discard invalid short fragments
    if (len < SHTP_HDR_LEN) {
        pShtp->rxShortFragments++;
        if (pShtp->eventCallback) {
            pShtp->eventCallback(pShtp->eventCookie, SHTP_SHORT_FRAGMENT);
        }
        return;
    }
    
    // Interpret header fields
    payloadLen = (in[0] + (in[1] << 8)) & (~0x8000);
    continuation = ((in[1] & 0x80) != 0);
    chan = in[2];
    seq = in[3];

    if (seq != pShtp->chan[chan].nextInSeq){
        if (pShtp->eventCallback) {
            pShtp->eventCallback(pShtp->eventCookie,
                                 SHTP_BAD_SN);
        }
    }
    
    if (payloadLen < SHTP_HDR_LEN) {
        pShtp->rxShortFragments++;
        if (pShtp->eventCallback) {
            pShtp->eventCallback(pShtp->eventCookie, SHTP_SHORT_FRAGMENT);
        }
        return;
    }
        
    if (chan >= SHTP_MAX_CHANS) {
        // Invalid channel id.
        pShtp->rxBadChan++;

        if (pShtp->eventCallback) {
            pShtp->eventCallback(pShtp->eventCookie, SHTP_BAD_RX_CHAN);
        }
        return;
    }

    // Discard earlier assembly in progress if the received data doesn't match it.
    if (pShtp->inRemaining) {
        // Check this against previously received data.
        if (!continuation ||
            (chan != pShtp->inChan) ||
            (seq != pShtp->chan[chan].nextInSeq) ||
            (payloadLen-SHTP_HDR_LEN != pShtp->inRemaining)) {
            
            if (pShtp->eventCallback) {
                pShtp->eventCallback(pShtp->eventCookie,
                                     SHTP_BAD_FRAGMENT);
            }
            
            // This fragment doesn't fit with previous one, discard earlier data
            pShtp->inRemaining = 0;

            pShtp->rxInterruptedPayloads++;
            if (pShtp->eventCallback) {
                pShtp->eventCallback(pShtp->eventCookie, SHTP_INTERRUPTED_PAYLOAD);
            }
        }
    }
    
    // Remember next sequence number we expect for this channel.
    pShtp->chan[chan].nextInSeq = seq + 1;

    if (pShtp->inRemaining == 0) {
        if (payloadLen > sizeof(pShtp->inPayload)) {
            // Error: This payload won't fit! Discard it.
            pShtp->rxTooLargePayloads++;
            
            if (pShtp->eventCallback) {
                pShtp->eventCallback(pShtp->eventCookie, SHTP_TOO_LARGE_PAYLOADS);
            }

            return;
        }

        // This represents a new payload

        // Store timestamp
        pShtp->inTimestamp = t_us;

        // Start a new assembly.
        pShtp->inCursor = 0;
        pShtp->inChan = chan;
    }

    // Append the new fragment to the payload under construction.
    if (len > payloadLen) {
        // Only use the valid portion of the transfer
        len = payloadLen;
    }
    memcpy(pShtp->inPayload + pShtp->inCursor, in+SHTP_HDR_LEN, len-SHTP_HDR_LEN);
    pShtp->inCursor += len-SHTP_HDR_LEN;
    pShtp->inRemaining = payloadLen - len;

    // If whole payload received, deliver it to channel listener.
    if (pShtp->inRemaining == 0) {

        // Call callback if there is one.
        if (pShtp->chan[chan].callback != 0) {
            pShtp->chan[chan].callback(pShtp->chan[chan].cookie,
                                       pShtp->inPayload, pShtp->inCursor,
                                       pShtp->inTimestamp);
        }
    }
}

// ------------------------------------------------------------------------
// Public functions

// Takes bno086 device pointer, returns shtp ID for use in future calls.
// Transport will be opened by this call.
void *shtp_open(struct bno086_data *bno)
{
    shtp_t *pShtp;
    int status;

    if (!shtp_initialized) {
        /* Perform one-time module initialization */
        shtp_init();
    }

    /* Validate params */
    if (bno == NULL) {
        /* Error */
        return 0;
    }

    /* Find an available instance for this open */
    pShtp = getInstance();
    if (pShtp == 0) {
        /* No instances available, return error */
        return 0;
    }

    /* Clear the SHTP instance as a shortcut to initializing all fields */
    memset(pShtp, 0, sizeof(shtp_t));

    /* Open transport */
    status = bno086_transport_open(bno);
    if (status != SH2_OK) {
        return 0;
    }

    /* Store reference to the bno086 device */
    pShtp->bno = bno;

    return pShtp;
}

// Releases resources associated with this SHTP instance.
void shtp_close(void *pInstance)
{
    shtp_t *pShtp = (shtp_t *)pInstance;

    bno086_transport_close(pShtp->bno);

    // Deallocate the SHTP instance.
    // (Setting bno to NULL marks it as free.)
    pShtp->bno = NULL;
}

// Register the pointer of the callback function for reporting asynchronous events
void shtp_setEventCallback(void *pInstance, 
                           shtp_EventCallback_t * eventCallback, 
                           void *eventCookie) {
    shtp_t *pShtp = (shtp_t *)pInstance;

    pShtp->eventCallback = eventCallback;
    pShtp->eventCookie = eventCookie;
}

// Register a listener for an SHTP channel
int shtp_listenChan(void *pInstance,
                    u8 channel,
                    shtp_Callback_t *callback, void * cookie)
{
    shtp_t *pShtp = (shtp_t *)pInstance;
    
    // Balk if channel is invalid
    if ((channel == 0) || (channel >= SHTP_MAX_CHANS)) {
        return SH2_ERR_BAD_PARAM;
    }

    pShtp->chan[channel].callback = callback;
    pShtp->chan[channel].cookie = cookie;

    return SH2_OK;
}

// Send an SHTP payload on a particular channel
int shtp_send(void *pInstance,
              u8 channel,
              const u8 *payload, u16 len)
{
    shtp_t *pShtp = (shtp_t *)pInstance;
    
    if (len > SH2_HAL_MAX_PAYLOAD_OUT) {
        pShtp->txTooLargePayloads++;
        return SH2_ERR_BAD_PARAM;
    }
    if (channel >= SHTP_MAX_CHANS) {
        pShtp->badTxChan++;
        return SH2_ERR_BAD_PARAM;
    }

    return txProcess(pShtp, channel, payload, len);
}

// Check for received data and process it.
void shtp_service(void *pInstance)
{
    shtp_t *pShtp = (shtp_t *)pInstance;
    u32 t_us = 0;
    
    int len = bno086_transport_read(pShtp->bno, pShtp->inTransfer, sizeof(pShtp->inTransfer), &t_us);
    if (len > 0) {
        rxAssemble(pShtp, pShtp->inTransfer, len, t_us);
    }
}
