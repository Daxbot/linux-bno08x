/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CEVA BNO086 IMU driver - private definitions.
 */

#ifndef _BNO086_H_
#define _BNO086_H_

#include <linux/i2c.h>
#include <linux/kfifo.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "bno086_sh2.h"

#define BNO086_NAME		"bno086"

/*
 * RX path: the threaded IRQ handler reads complete SHTP transfers from
 * the device and pushes them into this kfifo as fixed-size records.
 * The SH-2 service workqueue drains the fifo via the HAL .read()
 * callback.
 */
#define BNO086_RX_FIFO_DEPTH	16

/*
 * Multi-report scaffolding. Each entry in the bno086_reports[] table
 * (defined in bno086_core.c) gets a fixed slot in the per-report state
 * arrays below and a contiguous slice of the scan cache.
 *
 * Phase B reports (one row per BNO sensor):
 *   GRV (4) RV (4) GEO_RV (4) ACCEL (3) LIN_ACCEL (3) RAW_ACCEL (3)
 *   GYRO (3) RAW_GYRO (3) MAG (3) RAW_MAG (3) GRAVITY (3) = 11 reports,
 *   36 16-bit components total.
 */
#define BNO086_NUM_REPORTS		11
#define BNO086_SCAN_NCOMPONENTS		36

struct bno086_rx_record {
	u32	t_us;
	u16	len;
	u8	buf[SH2_HAL_MAX_TRANSFER_IN];
};

struct gpio_desc;
struct iio_dev;

/**
 * struct bno086_data - per-device driver state.
 *
 * Lives inside iio_priv() of the parent IIO device.
 */
struct bno086_data {
	struct i2c_client	*client;
	struct device		*dev;
	struct iio_dev		*indio;

	struct gpio_desc	*reset_gpio;
	struct gpio_desc	*irq_gpio;
	int			irq;
	bool			irq_requested;

	/* Serializes I2C transfers (write side; IRQ thread also takes it). */
	struct mutex		bus_lock;

	/*
	 * Serializes calls into the CEVA SH-2 library. The library keeps
	 * static state and is not reentrant, so every entry point
	 * (sh2_service, sh2_setSensorConfig, sh2_open, ...) must be
	 * called under this lock.
	 */
	struct mutex		sh2_lock;

	/* Set true once sh2_open() succeeds. */
	bool			sh2_open;

	/* RX fifo: IRQ thread producer, service work consumer. */
	DECLARE_KFIFO(rx_fifo, struct bno086_rx_record, BNO086_RX_FIFO_DEPTH);
	spinlock_t		rx_lock;
	wait_queue_head_t	rx_wq;

	/* Drives sh2_service() in process context. */
	struct workqueue_struct	*svc_wq;
	struct work_struct	svc_work;

	/*
	 * One-shot init: runs sh2_open() + sh2_setSensorCallback() out of
	 * the probe path (which would otherwise busy-poll the SH-2 stack
	 * while holding the device probe thread). svc_wq is reused.
	 */
	struct work_struct	init_work;

	/* Polling fallback when no IRQ available. */
	bool			use_polling;
	struct delayed_work	poll_work;
	u32			idle_poll_ms;
	int			poll_interval_ms;
	int			last_samp_freq_hz;
	struct mutex		cfg_lock;

	/* Cached most-recent decoded sample(s).
	 *
	 * Each report owns a contiguous slice of scan.v[] starting at its
	 * cache_offset (see bno086_reports[] in bno086_core.c). Decoders
	 * write their slice under scan_lock and then push the entire
	 * scan buffer with iio_push_to_buffers_with_timestamp(). Channels
	 * that haven't been updated yet keep their previously decoded
	 * value (or zero at init), so consumers see whatever the latest
	 * value of each enabled scan element is.
	 *
	 * Layout matches the union of all bno086_channels[] scan_types
	 * (4x s32 today; vector reports add 3x s32 each in Phase B).
	 */
	struct {
		s32	v[BNO086_SCAN_NCOMPONENTS];
	} scan;
	struct mutex		scan_lock;	/* sysfs read side */
	u8			last_accuracy[BNO086_NUM_REPORTS];

	/* Per-report streaming config (indexed by table position). */
	u32			report_interval_us[BNO086_NUM_REPORTS];
	u32			streaming_mask;	/* bit i set if report i is streaming */
};

#endif /* _BNO086_H_ */
