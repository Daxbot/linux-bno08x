/* SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0 */
/*
 * Copyright 2015-2021 CEVA, Inc.
 * Copyright 2026 Nova Dynamics LLC.
 *
 * Derived from sh2/shtp.h in the CEVA SH-2 reference library.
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
 * Kernel-internal SHTP framing/transport API for the BNO086 driver.
 *
 * Replaces the vendor sh2/shtp.h. Consumed only by bno086_sh2.c (the
 * SH-2 protocol layer); not exposed to bno086_core.c.
 */

#ifndef _BNO086_SHTP_H_
#define _BNO086_SHTP_H_

#include <linux/types.h>

#include "bno086_sh2.h"		/* for SH2_HAL_MAX_* and struct bno086_data fwd-decl */

typedef enum shtp_Event_e {
	SHTP_SHORT_FRAGMENT      = 1,
	SHTP_TOO_LARGE_PAYLOADS  = 2,
	SHTP_BAD_RX_CHAN         = 3,
	SHTP_BAD_TX_CHAN         = 4,
	SHTP_BAD_FRAGMENT        = 5,
	SHTP_BAD_SN              = 6,
	SHTP_INTERRUPTED_PAYLOAD = 7,
} shtp_Event_t;

typedef void shtp_Callback_t(void *cookie, u8 *payload, u16 len, u32 timestamp);
typedef void shtp_EventCallback_t(void *cookie, shtp_Event_t shtpEvent);

void *shtp_open(struct bno086_data *bno);
void  shtp_close(void *pShtp);
void  shtp_setEventCallback(void *pInstance,
			    shtp_EventCallback_t *eventCallback,
			    void *eventCookie);
int   shtp_listenChan(void *pShtp, u8 channel,
		      shtp_Callback_t *callback, void *cookie);
int   shtp_send(void *pShtp, u8 channel, const u8 *payload, u16 len);
void  shtp_service(void *pShtp);

#endif /* _BNO086_SHTP_H_ */
