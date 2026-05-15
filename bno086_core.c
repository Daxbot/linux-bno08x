/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CEVA BNO086 9-axis IMU driver (I2C) - IIO Game Rotation Vector.
 *
 * The BNO086 talks SHTP (Sensor Hub Transport Protocol) over I2C. The
 * SH-2 protocol engine and SHTP framing layer live in the local
 * bno086_sh2.c / bno086_shtp.c translation units (originally derived
 * from CEVA's reference library, since pruned and kernel-ified). A
 * thin Linux HAL adapter in bno086_hal.c plugs the SH-2 stack into
 * an I2C transport via a kfifo:
 *
 *   I2C INT (level-low)
 *        |
 *        v
 *   threaded IRQ  ---> read SHTP header (4B) over I2C
 *                      read full transfer (header + payload) if len>0
 *                      timestamp = ktime_get_boottime / 1000
 *                      kfifo_in(rx_fifo, record)
 *                      queue_work(svc_wq, svc_work)
 *
 *   svc_work     ---> while kfifo non-empty: sh2_service()
 *                      ^- ends up calling our hal->read which pops one
 *                         record from rx_fifo and copies it out.
 *
 *   sh2 sensor cb -->  decode SH2_GAME_ROTATION_VECTOR (4 x s16 Q14)
 *                      cache into bno->scan; if buffer enabled,
 *                      iio_push_to_buffers_with_timestamp().
 *
 * Why decouple? sh2_service() expects hal->read() to be non-blocking;
 * doing I2C inside it would either block the workqueue (bad) or violate
 * the contract (worse). Keeping I2C strictly in the IRQ thread also
 * means the only thing the workqueue does is in-memory parsing.
 *
 * --------------------------------------------------------------------
 * NOTES FOR FUTURE MAINTAINERS
 * --------------------------------------------------------------------
 *
 * Adding a new sensor report:
 *   1. Pick its sh2_SensorId_e value from bno086_sh2.h.
 *   2. Bump BNO086_NUM_REPORTS and BNO086_SCAN_NCOMPONENTS in bno086.h
 *      so the per-report state arrays and scan cache grow.
 *   3. Append an iio_chan_spec to bno086_channels[]. Bump its
 *      scan_index. For vector reports use the modified-channel +
 *      IIO_CHAN_SOFT_TIMESTAMP idiom (see hid-sensor-rotation.c in
 *      drivers/iio/orientation for the canonical pattern).
 *   4. Append a row to bno086_reports[] with the matching sh2_id,
 *      cache_offset (next free slot in scan.v[]), scan_index, and
 *      raw flag.
 *      The generic decoder bno086_decode_report() handles the rest;
 *      offsets and Q-points come from the SH-2 Reference Manual and
 *      Adafruit_CircuitPython_BNO08x's _parse_sensor_report_data().
 *   5. Add the SCALE return for the new channel in bno086_read_raw().
 *      The dispatch already routes by chan->scan_index; only the
 *      per-type Q-point arithmetic needs a new branch.
 *   6. Reports become enable-on-demand via scan_elements/in_*_en;
 *      bno086_buffer_postenable() walks active_scan_mask and calls
 *      bno086_set_feature() for every newly enabled report. No
 *      per-report enable hook is required.
 *
 * Floating point:
 *   The kernel build runs with -mno-sse, so we cannot use float/double
 *   in any code path. The CEVA library has only two FPU users:
 *     - sh2_setReorientation() (uses toQ14(double))
 *     - sh2_SensorValue.c / euler.c (Q-point -> float decoders)
 *   Both are gated out (BNO086_NO_FPU is set in the Makefile and
 *   sh2.c is patched with #ifndef BNO086_NO_FPU around toQ14 and
 *   sh2_setReorientation). We expose raw Q-point integers via IIO
 *   and let userspace apply the scale. For reorientation specifically,
 *   sh2.c also exports sh2_setReorientationQ14(), a fixed-point entry
 *   point that takes the four quaternion components as Q14 int16s and
 *   is always built; the IIO sysfs attribute reorientation_quaternion
 *   wires that up. If you need the float-taking sh2_setReorientation()
 *   from kernel space you have three options: userspace decode
 *   (preferred), bracket the call with kernel_fpu_begin/end and
 *   rebuild that TU with -msse2, or rewrite toQ14 in fixed point.
 *
 * Single-instance limitation:
 *   The bundled SHTP layer (bno086_shtp.c) keeps a static instances[1]
 *   table, so only one BNO086 can bind in a given kernel. A second
 *   probe will fail at sh2_open() with -EIO. Lifting this requires
 *   rewriting bno086_shtp.c (and bno086_sh2.c) to take per-device
 *   context pointers; see /memories/repo/sh2-singleton-handoff.md.
 *
 * Debugging tips:
 *   - dynamic_debug: echo 'module bno086 +p' > /sys/kernel/debug/dynamic_debug/control
 *   - SH-2 async events are routed through bno086_event_cb(); reset
 *     and SHTP errors are logged there.
 *   - Buffer flow: cat /sys/bus/iio/devices/iio:deviceN/buffer/length
 *     and watermark; bno086_rx_record overflows are counted in dmesg.
 *
 * Out of scope (intentional):
 *   - DFU firmware update.
 *   - Suspend/resume, runtime PM.
 *   - Step counter / activity / shake / stability classifier reports
 *     (no clean IIO mapping, or out per project decision).
 *   - Tare/calibration sysfs.
 *   - FRS read/write.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/version.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/types.h>

#include "bno086.h"
#include "bno086_hal.h"
#include "bno086_sh2.h"

enum bno086_ext_info_id {
	BNO086_EXT_CAL_ACCURACY = 1,
};

/* Default sample rate at probe: 20 Hz (matches Adafruit's default). */
#define BNO086_DEFAULT_INTERVAL_US	(50 * 1000)
#define BNO086_MIN_INTERVAL_US		(1 * 1000)	/* 1 kHz cap */
#define BNO086_MAX_INTERVAL_US		(1 * 1000 * 1000) /* 1 Hz floor */
#define BNO086_DEFAULT_IDLE_POLL_MS	20
#define BNO086_MIN_IDLE_POLL_MS		1
#define BNO086_MAX_IDLE_POLL_MS		1000

/* ------------------------------------------------------------------ */
/* IRQ thread + service workqueue                                     */
/* ------------------------------------------------------------------ */

static int bno086_read_shtp(struct bno086_data *bno,
			    struct bno086_rx_record *rec)
{
	u8 hdr[4];
	int ret;
	u16 raw, len;

	mutex_lock(&bno->bus_lock);
	ret = i2c_master_recv(bno->client, hdr, sizeof(hdr));
	mutex_unlock(&bno->bus_lock);
	if (ret < 0)
		return ret;
	if (ret != sizeof(hdr))
		return -EIO;

	raw = (u16)hdr[0] | ((u16)hdr[1] << 8);
	len = raw & 0x7FFF;

	/* len==0: no data pending. len==0x7FFF: error indicator. */
	if (len == 0 || len == 0x7FFF)
		return 0;

	if (len > sizeof(rec->buf)) {
		dev_warn_ratelimited(bno->dev,
				     "SHTP frame too large: %u bytes\n", len);
		return -EMSGSIZE;
	}

	/*
	 * The BNO086 re-sends the 4-byte header in the read-payload
	 * transaction, so the SHTP layer expects the full transfer
	 * starting at the header. (See Adafruit i2c.py _read_packet.)
	 */
	mutex_lock(&bno->bus_lock);
	ret = i2c_master_recv(bno->client, rec->buf, len);
	mutex_unlock(&bno->bus_lock);
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EIO;

	rec->len  = len;
	rec->t_us = (u32)div_u64(ktime_get_boottime_ns(), 1000);
	return 1;
}

static irqreturn_t bno086_irq_thread(int irq, void *data)
{
	struct bno086_data *bno = data;
	struct bno086_rx_record *rec;
	unsigned long flags;
	int ret;

	rec = kmalloc(sizeof(*rec), GFP_KERNEL);
	if (!rec)
		return IRQ_HANDLED;

	ret = bno086_read_shtp(bno, rec);
	if (ret <= 0) {
		kfree(rec);
		return IRQ_HANDLED;
	}

	spin_lock_irqsave(&bno->rx_lock, flags);
	if (kfifo_is_full(&bno->rx_fifo)) {
		spin_unlock_irqrestore(&bno->rx_lock, flags);
		dev_warn_ratelimited(bno->dev, "rx fifo full, dropping frame\n");
		kfree(rec);
		return IRQ_HANDLED;
	}
	kfifo_in(&bno->rx_fifo, rec, 1);
	spin_unlock_irqrestore(&bno->rx_lock, flags);
	kfree(rec);

	wake_up(&bno->rx_wq);
	if (bno->svc_wq)
		queue_work(bno->svc_wq, &bno->svc_work);

	return IRQ_HANDLED;
}

static void bno086_svc_work(struct work_struct *w)
{
	struct bno086_data *bno = container_of(w, struct bno086_data, svc_work);
	int guard = 64;	/* bound on iterations per scheduling slice */

	mutex_lock(&bno->sh2_lock);
	while (guard-- > 0) {
		if (kfifo_is_empty(&bno->rx_fifo))
			break;
		sh2_service();
	}
	mutex_unlock(&bno->sh2_lock);

	/* If more arrived during decode, reschedule. */
	if (!kfifo_is_empty(&bno->rx_fifo))
		queue_work(bno->svc_wq, &bno->svc_work);
}

/**
 * bno086_get_poll_interval_ms() - Calculate polling interval from sample frequency.
 *
 * Derives polling interval from configured report interval without speedup,
 * so polling never runs faster than requested sampling frequency.
 */
static int bno086_get_poll_interval_ms(struct bno086_data *bno)
{
	u32 us = U32_MAX;
	int i;

	/*
	 * Pick the fastest enabled report so polling never lags behind
	 * any active sensor. With BNO086_NUM_REPORTS=1 this collapses to
	 * the GRV interval; in Phase B it picks min(interval) across the
	 * streaming set.
	 */
	mutex_lock(&bno->cfg_lock);
	for (i = 0; i < BNO086_NUM_REPORTS; i++) {
		if (bno->streaming_mask & BIT(i))
			us = min(us, bno->report_interval_us[i]);
	}
	mutex_unlock(&bno->cfg_lock);
	if (us == 0 || us == U32_MAX)
		return bno->idle_poll_ms;

	return max_t(int, BNO086_MIN_IDLE_POLL_MS, us / 1000);
}

/**
 * bno086_poll_work() - Polling fallback when no IRQ available.
 *
 * Reads SHTP data via I2C and feeds it into the same rx_fifo as the IRQ
 * handler would. This allows graceful fallback when no interrupt GPIO is
 * present.
 */
static void bno086_poll_work(struct work_struct *w)
{
	struct bno086_data *bno = container_of(w, struct bno086_data,
					       poll_work.work);
	struct bno086_rx_record *rec;
	unsigned long flags;
	int ret;

	rec = kmalloc(sizeof(*rec), GFP_KERNEL);
	if (!rec)
		goto reschedule;

	ret = bno086_read_shtp(bno, rec);
	if (ret <= 0) {
		kfree(rec);
		goto reschedule;
	}

	spin_lock_irqsave(&bno->rx_lock, flags);
	if (kfifo_is_full(&bno->rx_fifo)) {
		spin_unlock_irqrestore(&bno->rx_lock, flags);
		dev_warn_ratelimited(bno->dev, "rx fifo full, dropping frame\n");
		kfree(rec);
		goto reschedule;
	}
	kfifo_in(&bno->rx_fifo, rec, 1);
	spin_unlock_irqrestore(&bno->rx_lock, flags);
	kfree(rec);

	wake_up(&bno->rx_wq);
	if (bno->svc_wq)
		queue_work(bno->svc_wq, &bno->svc_work);

reschedule:
	/* Reschedule with current polling interval. */
	if (bno->use_polling && bno->svc_wq) {
		int interval_ms = bno086_get_poll_interval_ms(bno);
		queue_delayed_work(bno->svc_wq, &bno->poll_work,
				   msecs_to_jiffies(interval_ms));
	}
}

/* ------------------------------------------------------------------ */
/* SH-2 callbacks                                                     */
/* ------------------------------------------------------------------ */

static void bno086_event_cb(void *cookie, sh2_AsyncEvent_t *ev)
{
	struct bno086_data *bno = cookie;

	switch (ev->eventId) {
	case SH2_RESET:
		dev_info(bno->dev, "sh2: device reset\n");
		break;
	case SH2_SHTP_EVENT:
		dev_dbg_ratelimited(bno->dev, "sh2: SHTP event %u\n",
				     ev->shtpEvent);
		break;
	case SH2_GET_FEATURE_RESP:
		dev_dbg(bno->dev, "sh2: feature resp sensor=0x%02x\n",
			ev->sh2SensorConfigResp.sensorId);
		break;
	default:
		dev_dbg(bno->dev, "sh2: async event %u\n", ev->eventId);
		break;
	}
}

/* ------------------------------------------------------------------ */
/* Report descriptor table                                            */
/* ------------------------------------------------------------------ */

/*
 * Each row binds an SH-2 sensor report to its decoder layout, its slice
 * of the scan cache, and the IIO scan_index of the channel that
 * publishes it. To add a new report:
 *   1. Bump BNO086_NUM_REPORTS / BNO086_SCAN_NCOMPONENTS in bno086.h.
 *   2. Append an iio_chan_spec to bno086_channels[] (see file bottom
 *      comment) and bump its scan_index.
 *   3. Append a row here, in the same order as the channel.
 *
 * The sh2_id, num_components, cache_offset and scan_index fields are
 * the contract between bno086_decode_report(), bno086_set_feature(),
 * bno086_buffer_postenable() and bno086_read_raw() - keep them
 * consistent with bno086_channels[].
 */
struct bno086_report {
	const char	*name;
	u8		sh2_id;
	u8		num_components;	/* 16-bit values per report payload */
	u8		cache_offset;	/* index into bno086_data.scan.v[] */
	u8		scan_index_base;/* first IIO scan_index this report owns */
	u8		num_channels;	/* contiguous scan_indexes (1 for repeat>1) */
	u8		q_shift;	/* SCALE = 1 / (1 << q_shift); 0 => 1 (raw) */
	bool		raw;		/* true: u16 components; false: s16 */
};

enum {
	BNO086_REPORT_GRV = 0,
	BNO086_REPORT_RV,
	BNO086_REPORT_GEO_RV,
	BNO086_REPORT_ACCEL,
	BNO086_REPORT_LIN_ACCEL,
	BNO086_REPORT_RAW_ACCEL,
	BNO086_REPORT_GYRO,
	BNO086_REPORT_RAW_GYRO,
	BNO086_REPORT_MAG,
	BNO086_REPORT_RAW_MAG,
	BNO086_REPORT_GRAVITY,
};

static const struct bno086_report bno086_reports[BNO086_NUM_REPORTS] = {
	[BNO086_REPORT_GRV] = {
		.name = "game_rotation_vector",
		.sh2_id = SH2_GAME_ROTATION_VECTOR,
		.num_components = 4, .cache_offset = 0,
		.scan_index_base = 0, .num_channels = 1,
		.q_shift = 14, .raw = false,
	},
	[BNO086_REPORT_RV] = {
		.name = "rotation_vector",
		.sh2_id = SH2_ROTATION_VECTOR,
		.num_components = 4, .cache_offset = 4,
		.scan_index_base = 1, .num_channels = 1,
		.q_shift = 14, .raw = false,
	},
	[BNO086_REPORT_GEO_RV] = {
		.name = "geomagnetic_rotation_vector",
		.sh2_id = SH2_GEOMAGNETIC_ROTATION_VECTOR,
		.num_components = 4, .cache_offset = 8,
		.scan_index_base = 2, .num_channels = 1,
		.q_shift = 12, .raw = false,
	},
	[BNO086_REPORT_ACCEL] = {
		.name = "accelerometer",
		.sh2_id = SH2_ACCELEROMETER,
		.num_components = 3, .cache_offset = 12,
		.scan_index_base = 3, .num_channels = 3,
		.q_shift = 8, .raw = false,
	},
	[BNO086_REPORT_LIN_ACCEL] = {
		.name = "linear_acceleration",
		.sh2_id = SH2_LINEAR_ACCELERATION,
		.num_components = 3, .cache_offset = 15,
		.scan_index_base = 6, .num_channels = 3,
		.q_shift = 8, .raw = false,
	},
	[BNO086_REPORT_RAW_ACCEL] = {
		.name = "raw_accelerometer",
		.sh2_id = SH2_RAW_ACCELEROMETER,
		.num_components = 3, .cache_offset = 18,
		.scan_index_base = 9, .num_channels = 3,
		.q_shift = 0, .raw = true,
	},
	[BNO086_REPORT_GYRO] = {
		.name = "gyroscope",
		.sh2_id = SH2_GYROSCOPE_CALIBRATED,
		.num_components = 3, .cache_offset = 21,
		.scan_index_base = 12, .num_channels = 3,
		.q_shift = 9, .raw = false,
	},
	[BNO086_REPORT_RAW_GYRO] = {
		.name = "raw_gyroscope",
		.sh2_id = SH2_RAW_GYROSCOPE,
		.num_components = 3, .cache_offset = 24,
		.scan_index_base = 15, .num_channels = 3,
		.q_shift = 0, .raw = true,
	},
	[BNO086_REPORT_MAG] = {
		.name = "magnetometer",
		.sh2_id = SH2_MAGNETIC_FIELD_CALIBRATED,
		.num_components = 3, .cache_offset = 27,
		.scan_index_base = 18, .num_channels = 3,
		.q_shift = 4, .raw = false,
	},
	[BNO086_REPORT_RAW_MAG] = {
		.name = "raw_magnetometer",
		.sh2_id = SH2_RAW_MAGNETOMETER,
		.num_components = 3, .cache_offset = 30,
		.scan_index_base = 21, .num_channels = 3,
		.q_shift = 0, .raw = true,
	},
	[BNO086_REPORT_GRAVITY] = {
		.name = "gravity",
		.sh2_id = SH2_GRAVITY,
		.num_components = 3, .cache_offset = 33,
		.scan_index_base = 24, .num_channels = 3,
		.q_shift = 8, .raw = false,
	},
};

static int bno086_report_for_sh2(u8 sh2_id)
{
	int i;

	for (i = 0; i < BNO086_NUM_REPORTS; i++)
		if (bno086_reports[i].sh2_id == sh2_id)
			return i;
	return -1;
}

static int bno086_report_for_scan_index(u8 scan_index)
{
	int i;

	for (i = 0; i < BNO086_NUM_REPORTS; i++) {
		const struct bno086_report *r = &bno086_reports[i];

		if (scan_index >= r->scan_index_base &&
		    scan_index < r->scan_index_base + r->num_channels)
			return i;
	}
	return -1;
}

/* ------------------------------------------------------------------ */
/* Generic report decoder + sensor callback                           */
/* ------------------------------------------------------------------ */

static void bno086_decode_report(struct bno086_data *bno, int idx,
				 const sh2_SensorEvent_t *e)
{
	const struct bno086_report *r = &bno086_reports[idx];
	const u8 *p;
	s64 timestamp_ns;
	u8 i;

	/*
	 * Sensor reports start with a 4-byte header (report_id, sequence,
	 * status, delay_lsb) followed by num_components little-endian
	 * 16-bit values. Calibrated reports use signed Q-point ints; the
	 * raw_* group uses unsigned LSB counts.
	 */
	if (e->len < (unsigned)(4 + 2 * r->num_components))
		return;

	mutex_lock(&bno->scan_lock);
	for (i = 0; i < r->num_components; i++) {
		p = &e->report[4 + 2 * i];
		bno->scan.v[r->cache_offset + i] = r->raw
			? (s32)((u16)p[0] | ((u16)p[1] << 8))
			: (s32)(s16)((u16)p[0] | ((u16)p[1] << 8));
	}
	bno->last_accuracy[idx] = e->report[2] & 0x03;
	timestamp_ns = ktime_get_boottime_ns();
	dev_dbg_ratelimited(bno->dev,
			    "%s push n=%u offs=%u ts=%lld report_len=%u scan_bytes=%u\n",
			    r->name, r->num_components, r->cache_offset,
			    timestamp_ns, e->len, bno->indio->scan_bytes);
	if (iio_buffer_enabled(bno->indio)) {
		/*
		 * iio_push_to_buffers_with_timestamp() expects the source
		 * buffer to be laid out in scan_index order matching
		 * active_scan_mask, NOT our fixed cache layout. Repack into
		 * a scratch buffer.
		 *
		 * Worst case: 27 s32 vector components + 8B timestamp +
		 * alignment slack -> 128 bytes is plenty.
		 */
		s32 scratch[BNO086_SCAN_NCOMPONENTS + 2] __aligned(8);
		struct iio_dev *indio = bno->indio;
		const unsigned long *mask = indio->active_scan_mask;
		unsigned int out_words = 0;
		int b;

		memset(scratch, 0, sizeof(scratch));
		if (mask) {
			for_each_set_bit(b, mask, indio->masklength) {
				const struct bno086_report *rr;
				int ridx;

				ridx = bno086_report_for_scan_index(b);
				if (ridx < 0)
					continue; /* timestamp slot */
				rr = &bno086_reports[ridx];

				if (rr->num_channels == 1) {
					/*
					 * Single iio_chan_spec covering all
					 * components (e.g. quaternion with
					 * repeat=4). Copy the whole slice
					 * once.
					 */
					memcpy(&scratch[out_words],
					       &bno->scan.v[rr->cache_offset],
					       rr->num_components *
					       sizeof(s32));
					out_words += rr->num_components;
				} else {
					/* Vector axis: one s32 per scan_index. */
					u8 axis = b - rr->scan_index_base;

					scratch[out_words++] =
						bno->scan.v[rr->cache_offset +
							    axis];
				}
			}
		}
		iio_push_to_buffers_with_timestamp(indio, scratch,
						   timestamp_ns);
	}
	mutex_unlock(&bno->scan_lock);
}

static void bno086_sensor_cb(void *cookie, sh2_SensorEvent_t *e)
{
	struct bno086_data *bno = cookie;
	int idx = bno086_report_for_sh2(e->reportId);

	if (idx < 0) {
		dev_dbg(bno->dev, "unhandled sensor report 0x%02x len=%u\n",
			e->reportId, e->len);
		return;
	}
	bno086_decode_report(bno, idx, e);
}

/* ------------------------------------------------------------------ */
/* IIO interface                                                      */
/* ------------------------------------------------------------------ */

static u32 bno086_get_report_interval_us(struct bno086_data *bno, int idx)
{
	u32 interval_us;

	mutex_lock(&bno->cfg_lock);
	interval_us = bno->report_interval_us[idx];
	mutex_unlock(&bno->cfg_lock);

	return interval_us;
}

/*
 * Configure (or stop, when interval_us == 0) one report on the SH-2
 * hub. Used by the buffer enable/disable hooks and by per-channel
 * SAMP_FREQ writes.
 */
static int bno086_set_feature(struct bno086_data *bno, int idx,
			      u32 interval_us)
{
	const struct bno086_report *r = &bno086_reports[idx];
	sh2_SensorConfig_t cfg = {0};
	int rc;

	cfg.reportInterval_us = interval_us;

	mutex_lock(&bno->sh2_lock);
	if (!bno->sh2_open) {
		/*
		 * Init work hasn't completed (or sh2_open failed). The IIO
		 * device is registered before init finishes so userspace can
		 * see the device, but we refuse stream changes until SHTP is
		 * actually up. Userspace should retry.
		 */
		mutex_unlock(&bno->sh2_lock);
		return -EAGAIN;
	}
	rc = sh2_setSensorConfig(r->sh2_id, &cfg);
	mutex_unlock(&bno->sh2_lock);
	if (rc != SH2_OK) {
		dev_err(bno->dev,
			"sh2_setSensorConfig(%s, %u us) failed: %d\n",
			r->name, interval_us, rc);
		return -EIO;
	}
	return 0;
}

static ssize_t bno086_read_ext_info(struct iio_dev *indio_dev,
				    uintptr_t private,
				    const struct iio_chan_spec *chan,
				    char *buf)
{
	struct bno086_data *bno = iio_priv(indio_dev);
	int idx;

	if (private != BNO086_EXT_CAL_ACCURACY)
		return -EINVAL;

	idx = bno086_report_for_scan_index(chan->scan_index);
	if (idx < 0)
		return -EINVAL;

	return sysfs_emit(buf, "%u\n", READ_ONCE(bno->last_accuracy[idx]));
}

static const struct iio_chan_spec_ext_info bno086_cal_accuracy_ext_info[] = {
	{
		.name = "calibration_accuracy",
		.shared = IIO_SEPARATE,
		.read = bno086_read_ext_info,
		.private = BNO086_EXT_CAL_ACCURACY,
	},
	{ }
};

#define BNO086_INFO_VEC \
	(BIT(IIO_CHAN_INFO_RAW) | BIT(IIO_CHAN_INFO_SCALE) | \
	 BIT(IIO_CHAN_INFO_SAMP_FREQ))

#define BNO086_QUAT_CHAN(_chan_idx, _indexed, _sidx, _ext) { \
	.type = IIO_ROT, \
	.modified = 1, \
	.channel2 = IIO_MOD_QUATERNION, \
	.indexed = (_indexed), \
	.channel = (_chan_idx), \
	.ext_info = (_ext), \
	.info_mask_separate = BNO086_INFO_VEC, \
	.scan_index = (_sidx), \
	.scan_type = { \
		.sign = 's', .realbits = 16, .storagebits = 32, \
		.repeat = 4, .endianness = IIO_LE, \
	}, \
}

#define BNO086_VEC_AXIS(_type, _ch_idx, _indexed, _mod, _sidx, _sign) { \
	.type = (_type), \
	.modified = 1, \
	.channel2 = IIO_MOD_##_mod, \
	.indexed = (_indexed), \
	.channel = (_ch_idx), \
	.info_mask_separate = BNO086_INFO_VEC, \
	.scan_index = (_sidx), \
	.scan_type = { \
		.sign = (_sign), .realbits = 16, .storagebits = 32, \
		.endianness = IIO_LE, \
	}, \
}

#define BNO086_VEC_AXIS_EXT(_type, _ch_idx, _indexed, _mod, _sidx, _sign, _ext) { \
	.type = (_type), \
	.modified = 1, \
	.channel2 = IIO_MOD_##_mod, \
	.indexed = (_indexed), \
	.channel = (_ch_idx), \
	.ext_info = (_ext), \
	.info_mask_separate = BNO086_INFO_VEC, \
	.scan_index = (_sidx), \
	.scan_type = { \
		.sign = (_sign), .realbits = 16, .storagebits = 32, \
		.endianness = IIO_LE, \
	}, \
}

#define BNO086_VEC3(_type, _ch_idx, _indexed, _sidx_base, _sign) \
	BNO086_VEC_AXIS(_type, _ch_idx, _indexed, X, (_sidx_base) + 0, _sign), \
	BNO086_VEC_AXIS(_type, _ch_idx, _indexed, Y, (_sidx_base) + 1, _sign), \
	BNO086_VEC_AXIS(_type, _ch_idx, _indexed, Z, (_sidx_base) + 2, _sign)

#define BNO086_VEC3_CAL(_type, _ch_idx, _indexed, _sidx_base, _sign) \
	BNO086_VEC_AXIS_EXT(_type, _ch_idx, _indexed, X, (_sidx_base) + 0, _sign, bno086_cal_accuracy_ext_info), \
	BNO086_VEC_AXIS_EXT(_type, _ch_idx, _indexed, Y, (_sidx_base) + 1, _sign, bno086_cal_accuracy_ext_info), \
	BNO086_VEC_AXIS_EXT(_type, _ch_idx, _indexed, Z, (_sidx_base) + 2, _sign, bno086_cal_accuracy_ext_info)

/*
 * Channel order MUST match bno086_reports[] entry order so the scan_index
 * <-> report mapping in bno086_report_for_scan_index() is consistent. The
 * soft-timestamp must be the highest scan_index (kernel convention).
 */
static const struct iio_chan_spec bno086_channels[] = {
	/* Quaternion family: GRV (rot0), RV (rot1), Geomagnetic RV (rot2). */
	BNO086_QUAT_CHAN(0, 1, 0, NULL),
	BNO086_QUAT_CHAN(1, 1, 1, NULL),
	BNO086_QUAT_CHAN(2, 1, 2, NULL),

	/* Accel family (calibrated, linear, raw). */
	BNO086_VEC3_CAL(IIO_ACCEL,    0, 0, 3,  's'),
	BNO086_VEC3(IIO_ACCEL,    1, 1, 6,  's'),
	BNO086_VEC3(IIO_ACCEL,    2, 1, 9,  'u'),

	/* Gyro family (calibrated, raw). */
	BNO086_VEC3_CAL(IIO_ANGL_VEL, 0, 0, 12, 's'),
	BNO086_VEC3(IIO_ANGL_VEL, 1, 1, 15, 'u'),

	/* Magnetometer family (calibrated, raw). */
	BNO086_VEC3_CAL(IIO_MAGN,     0, 0, 18, 's'),
	BNO086_VEC3(IIO_MAGN,     1, 1, 21, 'u'),

	/* Gravity (single instance). */
	BNO086_VEC3(IIO_GRAVITY,  0, 0, 24, 's'),

	IIO_CHAN_SOFT_TIMESTAMP(27),
};

static int bno086_read_raw(struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan,
			   int *val, int *val2, long mask)
{
	struct bno086_data *bno = iio_priv(indio_dev);
	const struct bno086_report *r;
	int idx;

	idx = bno086_report_for_scan_index(chan->scan_index);
	if (idx < 0)
		return -EINVAL;
	r = &bno086_reports[idx];

	switch (mask) {
	case IIO_CHAN_INFO_RAW: {
		/*
		 * For vector channels (num_channels == num_components) the
		 * scan_index offset selects the axis. For repeat>1 channels
		 * (num_channels == 1) we always return the first cached
		 * component as an "is it alive" probe.
		 */
		u8 axis_off = chan->scan_index - r->scan_index_base;
		u8 slot = (r->num_channels > 1) ? axis_off : 0;

		mutex_lock(&bno->scan_lock);
		*val = bno->scan.v[r->cache_offset + slot];
		mutex_unlock(&bno->scan_lock);
		return IIO_VAL_INT;
	}

	case IIO_CHAN_INFO_SCALE:
		/*
		 * SCALE = 1 / (1 << q_shift). q_shift==0 (raw_*) returns
		 * 1/1 -> userspace gets unscaled LSBs.
		 */
		*val  = 1;
		*val2 = (r->q_shift == 0) ? 1 : (1 << r->q_shift);
		return IIO_VAL_FRACTIONAL;

	case IIO_CHAN_INFO_SAMP_FREQ: {
		u32 interval_us = bno086_get_report_interval_us(bno, idx);

		if (interval_us == 0) {
			*val  = 0;
			*val2 = 0;
		} else {
			u32 hz_micro = (u32)div_u64(1000000000ULL,
						    interval_us);
			*val  = hz_micro / 1000;
			*val2 = (hz_micro % 1000) * 1000;
		}
		return IIO_VAL_INT_PLUS_MICRO;
	}
	}

	return -EINVAL;
}

static int bno086_write_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int val, int val2, long mask)
{
	struct bno086_data *bno = iio_priv(indio_dev);
	u64 hz_micro;
	u32 interval_us;
	bool streaming;
	int idx;
	int rc;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	idx = bno086_report_for_scan_index(chan->scan_index);
	if (idx < 0)
		return -EINVAL;

	hz_micro = (u64)val * 1000000ULL + (u64)val2;
	if (hz_micro == 0)
		return -EINVAL;

	interval_us = (u32)div_u64(1000000000000ULL, hz_micro);
	interval_us = clamp_t(u32, interval_us,
			      BNO086_MIN_INTERVAL_US,
			      BNO086_MAX_INTERVAL_US);

	mutex_lock(&bno->cfg_lock);
	bno->report_interval_us[idx] = interval_us;
	streaming = !!(bno->streaming_mask & BIT(idx));
	mutex_unlock(&bno->cfg_lock);

	if (streaming) {
		rc = bno086_set_feature(bno, idx, interval_us);
		if (rc)
			return rc;
	}

	/* If polling is active, reschedule with new interval. */
	if (bno->use_polling) {
		int interval_ms = bno086_get_poll_interval_ms(bno);
		if (interval_ms != bno->poll_interval_ms) {
			bno->poll_interval_ms = interval_ms;
			cancel_delayed_work_sync(&bno->poll_work);
			queue_delayed_work(bno->svc_wq, &bno->poll_work,
					   msecs_to_jiffies(interval_ms));
		}
	}

	return 0;
}

/* ------------------------------------------------------------------ */
/* Device-wide calibration sysfs (auto-cal mask, save DCD, reset DCD) */
/* ------------------------------------------------------------------ */

#define BNO086_CAL_MASK	(SH2_CAL_ACCEL | SH2_CAL_GYRO | SH2_CAL_MAG | \
			 SH2_CAL_PLANAR | SH2_CAL_ON_TABLE)

static ssize_t bno086_calibration_auto_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct bno086_data *bno = iio_priv(indio_dev);
	u8 sensors = 0;
	int rc;

	mutex_lock(&bno->sh2_lock);
	if (!bno->sh2_open) {
		mutex_unlock(&bno->sh2_lock);
		return -EAGAIN;
	}
	rc = sh2_getCalConfig(&sensors);
	mutex_unlock(&bno->sh2_lock);
	if (rc != SH2_OK) {
		dev_err(bno->dev, "sh2_getCalConfig failed: %d\n", rc);
		return -EIO;
	}
	return sysfs_emit(buf, "0x%02x\n", sensors);
}

static ssize_t bno086_calibration_auto_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct bno086_data *bno = iio_priv(indio_dev);
	u8 sensors;
	int rc;

	rc = kstrtou8(buf, 0, &sensors);
	if (rc)
		return rc;
	if (sensors & ~BNO086_CAL_MASK)
		return -EINVAL;

	mutex_lock(&bno->sh2_lock);
	if (!bno->sh2_open) {
		mutex_unlock(&bno->sh2_lock);
		return -EAGAIN;
	}
	rc = sh2_setCalConfig(sensors);
	mutex_unlock(&bno->sh2_lock);
	if (rc != SH2_OK) {
		dev_err(bno->dev, "sh2_setCalConfig(0x%02x) failed: %d\n",
			sensors, rc);
		return -EIO;
	}
	return len;
}

static IIO_DEVICE_ATTR(calibration_auto, 0644,
		       bno086_calibration_auto_show,
		       bno086_calibration_auto_store, 0);

static ssize_t bno086_calibration_save_store(struct device *dev,
					     struct device_attribute *attr,
					     const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct bno086_data *bno = iio_priv(indio_dev);
	bool trigger;
	int rc;

	rc = kstrtobool(buf, &trigger);
	if (rc)
		return rc;
	if (!trigger)
		return len;

	mutex_lock(&bno->sh2_lock);
	if (!bno->sh2_open) {
		mutex_unlock(&bno->sh2_lock);
		return -EAGAIN;
	}
	rc = sh2_saveDcdNow();
	mutex_unlock(&bno->sh2_lock);
	if (rc != SH2_OK) {
		dev_err(bno->dev, "sh2_saveDcdNow failed: %d\n", rc);
		return -EIO;
	}
	return len;
}

static IIO_DEVICE_ATTR(calibration_save, 0200, NULL,
		       bno086_calibration_save_store, 0);

static ssize_t bno086_calibration_reset_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct bno086_data *bno = iio_priv(indio_dev);
	u32 streaming;
	bool trigger;
	int rc;
	int i;

	rc = kstrtobool(buf, &trigger);
	if (rc)
		return rc;
	if (!trigger)
		return len;

	mutex_lock(&bno->sh2_lock);
	if (!bno->sh2_open) {
		mutex_unlock(&bno->sh2_lock);
		return -EAGAIN;
	}
	rc = sh2_clearDcdAndReset();
	mutex_unlock(&bno->sh2_lock);
	if (rc != SH2_OK) {
		dev_err(bno->dev, "sh2_clearDcdAndReset failed: %d\n", rc);
		return -EIO;
	}

	/*
	 * The chip reset clears any active sensor feature configurations.
	 * Re-apply whatever was streaming so a userspace consumer doing
	 * an in-flight buffer read does not silently lose data.
	 */
	mutex_lock(&bno->cfg_lock);
	streaming = bno->streaming_mask;
	mutex_unlock(&bno->cfg_lock);

	for (i = 0; i < BNO086_NUM_REPORTS; i++) {
		u32 interval_us;

		if (!(streaming & BIT(i)))
			continue;
		interval_us = bno086_get_report_interval_us(bno, i);
		rc = bno086_set_feature(bno, i, interval_us);
		if (rc)
			dev_warn(bno->dev,
				 "post-reset re-arm of %s failed: %d\n",
				 bno086_reports[i].name, rc);
	}

	return len;
}

static IIO_DEVICE_ATTR(calibration_reset, 0200, NULL,
		       bno086_calibration_reset_store, 0);

static ssize_t bno086_reorientation_quaternion_store(struct device *dev,
						     struct device_attribute *attr,
						     const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct bno086_data *bno = iio_priv(indio_dev);
	int q[4];
	int n;
	int rc;
	int i;

	/*
	 * Accept four space-separated Q14 signed integers (x y z w),
	 * matching the SH-2 SET_REORIENTATION wire format byte-for-byte.
	 * Identity is "0 0 0 16384"; all-zero clears the tare. Userspace
	 * is responsible for the float -> Q14 conversion (multiply by
	 * 16384, round, clamp to s16) so this driver stays FPU-free.
	 */
	n = sscanf(buf, "%d %d %d %d", &q[0], &q[1], &q[2], &q[3]);
	if (n != 4)
		return -EINVAL;
	for (i = 0; i < 4; i++) {
		if (q[i] < S16_MIN || q[i] > S16_MAX)
			return -EINVAL;
	}

	mutex_lock(&bno->sh2_lock);
	if (!bno->sh2_open) {
		mutex_unlock(&bno->sh2_lock);
		return -EAGAIN;
	}
	rc = sh2_setReorientationQ14((s16)q[0], (s16)q[1],
				     (s16)q[2], (s16)q[3]);
	mutex_unlock(&bno->sh2_lock);
	if (rc != SH2_OK) {
		dev_err(bno->dev,
			"sh2_setReorientationQ14(%d %d %d %d) failed: %d\n",
			q[0], q[1], q[2], q[3], rc);
		return -EIO;
	}
	return len;
}

static IIO_DEVICE_ATTR(reorientation_quaternion, 0200, NULL,
		       bno086_reorientation_quaternion_store, 0);

static struct attribute *bno086_attributes[] = {
	&iio_dev_attr_calibration_auto.dev_attr.attr,
	&iio_dev_attr_calibration_save.dev_attr.attr,
	&iio_dev_attr_calibration_reset.dev_attr.attr,
	&iio_dev_attr_reorientation_quaternion.dev_attr.attr,
	NULL,
};

static const struct attribute_group bno086_attribute_group = {
	.attrs = bno086_attributes,
};

static const struct iio_info bno086_iio_info = {
	.read_raw  = bno086_read_raw,
	.write_raw = bno086_write_raw,
	.attrs     = &bno086_attribute_group,
};

static int bno086_buffer_postenable(struct iio_dev *indio_dev)
{
	struct bno086_data *bno = iio_priv(indio_dev);
	const unsigned long *scan_mask = indio_dev->active_scan_mask;
	int rc;
	int i;

	/*
	 * Walk every report in the table and enable those whose IIO
	 * scan_index appears in the active scan mask. Reports not in the
	 * mask stay off (interval=0). This means scan_elements/in_*_en
	 * directly controls which SH-2 features the hub streams.
	 */
	for (i = 0; i < BNO086_NUM_REPORTS; i++) {
		const struct bno086_report *r = &bno086_reports[i];
		u32 interval_us;
		u8 ci;
		bool any;

		any = false;
		for (ci = 0; ci < r->num_channels; ci++) {
			if (test_bit(r->scan_index_base + ci, scan_mask)) {
				any = true;
				break;
			}
		}
		if (!any)
			continue;

		interval_us = bno086_get_report_interval_us(bno, i);
		rc = bno086_set_feature(bno, i, interval_us);
		if (rc)
			goto fail;
		mutex_lock(&bno->cfg_lock);
		bno->streaming_mask |= BIT(i);
		mutex_unlock(&bno->cfg_lock);
	}

	/* Start polling if no IRQ is available (polling is needed for producer-driven buffer). */
	if (bno->use_polling && !bno->irq_requested) {
		int interval_ms = bno086_get_poll_interval_ms(bno);
		queue_delayed_work(bno->svc_wq, &bno->poll_work,
				   msecs_to_jiffies(interval_ms));
		dev_info(bno->dev, "buffer enable: polling started with %d ms interval\n", interval_ms);
	}

	dev_info(bno->dev, "buffer enable: scan_bytes=%u payload=%zu streaming_mask=0x%x\n",
		 bno->indio->scan_bytes, sizeof(bno->scan), bno->streaming_mask);
	return 0;

fail:
	/* Roll back any reports we already brought up. */
	while (--i >= 0) {
		if (!(bno->streaming_mask & BIT(i)))
			continue;
		bno086_set_feature(bno, i, 0);
		mutex_lock(&bno->cfg_lock);
		bno->streaming_mask &= ~BIT(i);
		mutex_unlock(&bno->cfg_lock);
	}
	return rc;
}

static int bno086_buffer_predisable(struct iio_dev *indio_dev)
{
	struct bno086_data *bno = iio_priv(indio_dev);
	int i;

	for (i = 0; i < BNO086_NUM_REPORTS; i++) {
		if (!(bno->streaming_mask & BIT(i)))
			continue;
		bno086_set_feature(bno, i, 0);
	}
	mutex_lock(&bno->cfg_lock);
	bno->streaming_mask = 0;
	mutex_unlock(&bno->cfg_lock);

	/* Stop polling if no IRQ is available (polling only needed while buffer is active). */
	if (bno->use_polling && !bno->irq_requested) {
		cancel_delayed_work_sync(&bno->poll_work);
		dev_info(bno->dev, "buffer disable: polling stopped\n");
	}

	return 0;
}

static const struct iio_buffer_setup_ops bno086_buffer_ops = {
	.postenable  = bno086_buffer_postenable,
	.predisable  = bno086_buffer_predisable,
};

/* ------------------------------------------------------------------ */
/* Probe / remove                                                     */
/* ------------------------------------------------------------------ */

static int bno086_resolve_irq(struct bno086_data *bno)
{
	struct device *dev = bno->dev;

	if (bno->client->irq > 0) {
		bno->irq = bno->client->irq;
		return 0;
	}

	bno->irq_gpio = devm_gpiod_get_optional(dev, "interrupt", GPIOD_IN);
	if (IS_ERR(bno->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(bno->irq_gpio),
				     "failed to get interrupt-gpios\n");

	if (!bno->irq_gpio) {
		bno->irq = 0;
		return 0;
	}

	bno->irq = gpiod_to_irq(bno->irq_gpio);
	if (bno->irq < 0)
		return dev_err_probe(dev, bno->irq,
				     "failed to map interrupt GPIO to IRQ\n");
	return 0;
}

static void bno086_teardown(void *data)
{
	struct bno086_data *bno = data;

	/*
	 * Order matters here:
	 *   1. Make sure the deferred init isn't still trying to bring
	 *      SHTP up (it grabs sh2_lock and calls sh2_open).
	 *   2. Ensure buffer is disabled (which will stop polling if no IRQ).
	 *   3. Free the IRQ if requested.
	 *   4. Drain any svc_work the IRQ/polling already scheduled.
	 *   5. Close SH-2 and destroy the workqueue.
	 */
	cancel_work_sync(&bno->init_work);

	/* Cancel any in-flight polling work as safety net (should be idle after buffer disable). */
	if (bno->use_polling)
		cancel_delayed_work_sync(&bno->poll_work);

	if (bno->irq_requested) {
		free_irq(bno->irq, bno);
		bno->irq_requested = false;
	}

	if (bno->svc_wq)
		cancel_work_sync(&bno->svc_work);

	if (bno->sh2_open) {
		mutex_lock(&bno->sh2_lock);
		sh2_close();
		bno->sh2_open = false;
		mutex_unlock(&bno->sh2_lock);
	}
	if (bno->svc_wq) {
		destroy_workqueue(bno->svc_wq);
		bno->svc_wq = NULL;
	}
	if (bno->reset_gpio)
		gpiod_set_value_cansleep(bno->reset_gpio, 1);
}

static int bno086_log_prodids(struct bno086_data *bno)
{
	sh2_ProductIds_t ids = {0};
	int rc, i;

	mutex_lock(&bno->sh2_lock);
	rc = sh2_getProdIds(&ids);
	mutex_unlock(&bno->sh2_lock);
	if (rc != SH2_OK) {
		dev_warn(bno->dev, "sh2_getProdIds failed: %d\n", rc);
		return -EIO;
	}

	for (i = 0; i < ids.numEntries; i++) {
		const sh2_ProductId_t *e = &ids.entry[i];
		dev_info(bno->dev,
			 "sh2 prod[%d]: sw v%u.%u.%u part=%u build=%u reset=%u\n",
			 i, e->swVersionMajor, e->swVersionMinor,
			 e->swVersionPatch, e->swPartNumber,
			 e->swBuildNumber, e->resetCause);
	}
	return 0;
}

/*
 * Deferred SH-2 bring-up.
 *
 * sh2_open() polls SHTP for up to 200 ms waiting for the boot-time reset
 * advert, and sh2_getProdIds() polls again for the response. Doing that
 * synchronously inside i2c probe() would block driver registration (and
 * with it the rest of device-tree probing) for the duration. We push the
 * whole sequence into a workqueue so probe() returns immediately; the
 * IIO device is registered in the not-yet-ready state and stream-config
 * entry points return -EAGAIN until init completes.
 */
static void bno086_init_work(struct work_struct *w)
{
	struct bno086_data *bno = container_of(w, struct bno086_data,
					       init_work);
	int rc;

	/*
	 * In the no-IRQ build, bno086_poll_work() is the only producer
	 * for the rx_fifo, and the SH-2 control channel needs that fifo
	 * for every command that waits on a response (sh2_open's boot
	 * advert handshake, getProdId, getFrs, getCalConfig, ...). Kick
	 * polling now so it is alive for sh2_open() and for any sysfs
	 * control op issued before an IIO buffer is enabled. The worker
	 * self-reschedules on the report interval (20 ms fallback when
	 * nothing is streaming), and queue_delayed_work() is a no-op if
	 * already pending so the buffer-enable path stays correct.
	 */
	if (bno->use_polling && !bno->irq_requested) {
		int interval_ms = bno086_get_poll_interval_ms(bno);

		bno->poll_interval_ms = interval_ms;
		queue_delayed_work(bno->svc_wq, &bno->poll_work,
				   msecs_to_jiffies(interval_ms));
	}

	mutex_lock(&bno->sh2_lock);
	rc = sh2_open(bno, bno086_event_cb, bno);
	if (rc != SH2_OK) {
		mutex_unlock(&bno->sh2_lock);
		dev_err(bno->dev, "sh2_open failed: %d\n", rc);
		return;
	}
	rc = sh2_setSensorCallback(bno086_sensor_cb, bno);
	if (rc != SH2_OK) {
		sh2_close();
		mutex_unlock(&bno->sh2_lock);
		dev_err(bno->dev, "sh2_setSensorCallback failed: %d\n", rc);
		return;
	}
	bno->sh2_open = true;
	mutex_unlock(&bno->sh2_lock);

	bno086_log_prodids(bno);	/* non-fatal */
	dev_info(bno->dev, "sh2 init complete\n");
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 3, 0)
static int bno086_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
#else
static int bno086_probe(struct i2c_client *client)
#endif
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct bno086_data *bno;
	int ret;

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 3, 0)
	(void)id;
#endif

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*bno));
	if (!indio_dev)
		return -ENOMEM;

	bno = iio_priv(indio_dev);
	bno->client = client;
	bno->dev    = dev;
	bno->indio  = indio_dev;
	{
		int i;
		for (i = 0; i < BNO086_NUM_REPORTS; i++)
			bno->report_interval_us[i] = BNO086_DEFAULT_INTERVAL_US;
	}
	bno->streaming_mask = 0;

	mutex_init(&bno->bus_lock);
	mutex_init(&bno->sh2_lock);
	mutex_init(&bno->scan_lock);
	spin_lock_init(&bno->rx_lock);
	init_waitqueue_head(&bno->rx_wq);
	INIT_KFIFO(bno->rx_fifo);
	INIT_WORK(&bno->svc_work, bno086_svc_work);
	INIT_WORK(&bno->init_work, bno086_init_work);
	INIT_DELAYED_WORK(&bno->poll_work, bno086_poll_work);
	bno->use_polling = false;
	bno->idle_poll_ms = BNO086_DEFAULT_IDLE_POLL_MS;
	bno->poll_interval_ms = 20;
	bno->last_samp_freq_hz = 0;
	mutex_init(&bno->cfg_lock);

	i2c_set_clientdata(client, bno);

	bno->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(bno->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(bno->reset_gpio),
				     "failed to get reset-gpios\n");

	ret = bno086_resolve_irq(bno);
	if (ret)
		return ret;

	{
		u32 idle_poll_ms;

		ret = device_property_read_u32(dev, "idle_poll_ms", &idle_poll_ms);
		if (!ret) {
			u32 clamped = clamp_val(idle_poll_ms,
						 BNO086_MIN_IDLE_POLL_MS,
						 BNO086_MAX_IDLE_POLL_MS);

			if (clamped != idle_poll_ms)
				dev_warn(dev,
					 "idle_poll_ms=%u out of range [%u..%u], clamping to %u\n",
					 idle_poll_ms,
					 BNO086_MIN_IDLE_POLL_MS,
					 BNO086_MAX_IDLE_POLL_MS,
					 clamped);
			bno->idle_poll_ms = clamped;
		} else if (ret != -EINVAL && ret != -ENODATA && ret != -ENOENT) {
			dev_warn(dev,
				 "failed to read idle_poll_ms (%d), using default %u ms\n",
				 ret, bno->idle_poll_ms);
		}
	}

	if (bno->irq <= 0) {
		dev_info(dev, "no IRQ available, will use polling fallback\n");
		bno->use_polling = true;
	}

	bno->svc_wq = alloc_ordered_workqueue("bno086-svc", 0);
	if (!bno->svc_wq)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, bno086_teardown, bno);
	if (ret)
		return ret;

	/*
	 * Hold the device in reset until bno086_transport_open() releases
	 * it. This ensures the boot-time SHTP advert lands AFTER our IRQ
	 * thread is armed (or polling is started), so sh2_open()'s polling
	 * loop is guaranteed to see it.
	 */
	if (bno->reset_gpio)
		gpiod_set_value_cansleep(bno->reset_gpio, 1);

	/* Only request IRQ if one is available. */
	if (bno->irq > 0) {
		ret = request_threaded_irq(bno->irq, NULL, bno086_irq_thread,
					   IRQF_TRIGGER_LOW | IRQF_ONESHOT,
					   dev_name(dev), bno);
		if (ret)
			return dev_err_probe(dev, ret, "request_threaded_irq failed\n");
		bno->irq_requested = true;
	}
	/* Polling will be started by bno086_buffer_postenable() when/if buffer is enabled. */

	/*
	 * Kick off SH-2 bring-up out of line. The work runs sh2_open()
	 * (which busy-polls SHTP for up to ~200 ms waiting for the boot
	 * advert), sh2_setSensorCallback(), and a best-effort prodId
	 * dump. Until it completes bno->sh2_open is false and stream
	 * config returns -EAGAIN.
	 */
	queue_work(bno->svc_wq, &bno->init_work);

	indio_dev->name = BNO086_NAME;
	indio_dev->info = &bno086_iio_info;
	indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
	indio_dev->channels = bno086_channels;
	indio_dev->num_channels = ARRAY_SIZE(bno086_channels);

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 15, 0)
	{
		struct iio_buffer *buffer;

		buffer = devm_iio_kfifo_allocate(dev);
		if (!buffer)
			return -ENOMEM;

		iio_device_attach_buffer(indio_dev, buffer);
		indio_dev->setup_ops = &bno086_buffer_ops;
		ret = 0;
	}
#elif LINUX_VERSION_CODE < KERNEL_VERSION(6, 0, 0)
	ret = devm_iio_kfifo_buffer_setup(dev, indio_dev, INDIO_BUFFER_SOFTWARE,
					   &bno086_buffer_ops);
#else
	ret = devm_iio_kfifo_buffer_setup(dev, indio_dev, &bno086_buffer_ops);
#endif

	if (ret)
		return dev_err_probe(dev, ret, "iio kfifo setup failed\n");

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "iio register failed\n");

	dev_info(dev, "probed at 0x%02x irq=%d reset_gpio=%s (sh2 init deferred)\n",
		 client->addr, bno->irq, bno->reset_gpio ? "yes" : "no");
	return 0;
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 3, 0)
static int bno086_remove(struct i2c_client *client)
#else
static void bno086_remove(struct i2c_client *client)
#endif
{
	struct bno086_data *bno = i2c_get_clientdata(client);

	/*
	 * Ask the hub to stop streaming before we tear down. Failure is
	 * non-fatal: the devm cleanup chain will sh2_close() and reset
	 * the chip regardless.
	 */
	if (bno && bno->sh2_open && bno->streaming_mask) {
		int i;
		for (i = 0; i < BNO086_NUM_REPORTS; i++)
			if (bno->streaming_mask & BIT(i))
				bno086_set_feature(bno, i, 0);
	}

	dev_info(&client->dev, "removed\n");

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 3, 0)
	return 0;
#else
	return;
#endif
}


static const struct i2c_device_id bno086_i2c_ids[] = {
	{ BNO086_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bno086_i2c_ids);

static const struct of_device_id bno086_of_match[] = {
	{ .compatible = "ceva,bno086" },
	{ .compatible = "ceva,bno085" },
	{ }
};
MODULE_DEVICE_TABLE(of, bno086_of_match);

static struct i2c_driver bno086_driver = {
	.driver = {
		.name		= BNO086_NAME,
		.of_match_table	= bno086_of_match,
	},
	.probe		= bno086_probe,
	.remove		= bno086_remove,
	.id_table	= bno086_i2c_ids,
};
module_i2c_driver(bno086_driver);

MODULE_AUTHOR("Wilkins White <ww@novadynamics.com>");
MODULE_DESCRIPTION("CEVA BNO086 IMU driver");
MODULE_LICENSE("GPL v2");
MODULE_VERSION("1.0.0");
