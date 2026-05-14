/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Kernel transport API for the BNO086 SH-2 / SHTP layers.
 *
 * The SH-2 protocol engine (bno086_sh2.c) and SHTP framing layer
 * (bno086_shtp.c) call straight into the functions declared here -
 * there is no longer a function-pointer vtable. The implementations
 * live in bno086_hal.c and operate on the per-device state in
 * struct bno086_data (i2c bus + reset gpio + rx kfifo).
 */

#ifndef _BNO086_HAL_H_
#define _BNO086_HAL_H_

#include <linux/types.h>

struct bno086_data;

int  bno086_transport_open(struct bno086_data *bno);
void bno086_transport_close(struct bno086_data *bno);
int  bno086_transport_read(struct bno086_data *bno, u8 *buf,
			   unsigned int len, u32 *t_us);
int  bno086_transport_write(struct bno086_data *bno, const u8 *buf,
			    unsigned int len);

/*
 * Sleep until the rx fifo becomes non-empty or until timeout_us
 * elapses. Returns true if rx data is available, false on timeout.
 * Used by the SH-2 / SHTP layers to yield while waiting on the device
 * instead of busy-polling.
 */
bool bno086_transport_wait_rx(struct bno086_data *bno, u32 timeout_us);

u32  bno086_get_time_us(void);

#endif /* _BNO086_HAL_H_ */
