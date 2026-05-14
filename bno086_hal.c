/* SPDX-License-Identifier: GPL-2.0-only */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/kfifo.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/ratelimit.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wait.h>

#include "bno086.h"
#include "bno086_hal.h"

/*
 * Reset pulse timings. The BNO086 datasheet specifies a minimum NRST
 * low time of 10 us; we use 10 ms as a safe round number, then wait
 * 100 ms for the boot ROM to bring up SHTP.
 */
#define BNO086_RESET_HOLD_US		(10 * 1000)
#define BNO086_RESET_BOOT_MS		(100)

static int bno086_hw_reset(struct bno086_data *bno)
{
	if (!bno->reset_gpio)
		return 0;

	/* gpiod_set_value() respects the DT-declared active level. */
	gpiod_set_value_cansleep(bno->reset_gpio, 1);
	usleep_range(BNO086_RESET_HOLD_US, BNO086_RESET_HOLD_US + 1000);
	gpiod_set_value_cansleep(bno->reset_gpio, 0);
	msleep(BNO086_RESET_BOOT_MS);

	dev_dbg(bno->dev, "hw reset complete\n");
	return 0;
}

int bno086_transport_open(struct bno086_data *bno)
{
	/*
	 * IRQ has already been requested by probe; reset the chip now so
	 * the boot-time SHTP advert is captured by the IRQ thread and
	 * delivered through the rx_fifo into sh2_open()'s polling loop.
	 */
	kfifo_reset(&bno->rx_fifo);
	return bno086_hw_reset(bno);
}

void bno086_transport_close(struct bno086_data *bno)
{
	if (bno->reset_gpio)
		gpiod_set_value_cansleep(bno->reset_gpio, 1);
}

int bno086_transport_read(struct bno086_data *bno, u8 *buf,
			  unsigned int len, u32 *t_us)
{
	struct bno086_rx_record *rec;
	unsigned long flags;
	int n = 0;

	rec = kmalloc(sizeof(*rec), GFP_ATOMIC);
	if (!rec)
		return 0;

	spin_lock_irqsave(&bno->rx_lock, flags);
	if (!kfifo_is_empty(&bno->rx_fifo))
		n = kfifo_out(&bno->rx_fifo, rec, 1);
	spin_unlock_irqrestore(&bno->rx_lock, flags);

	if (n != 1) {
		kfree(rec);
		return 0;
	}

	if (rec->len > len) {
		dev_warn_ratelimited(bno->dev,
				     "dropping oversize SHTP frame (%u > %u)\n",
				     rec->len, len);
		kfree(rec);
		return 0;
	}

	memcpy(buf, rec->buf, rec->len);
	if (t_us)
		*t_us = rec->t_us;
	n = rec->len;
	kfree(rec);
	return n;
}

int bno086_transport_write(struct bno086_data *bno, const u8 *buf,
			   unsigned int len)
{
	int ret;

	if (len == 0)
		return 0;

	mutex_lock(&bno->bus_lock);
	ret = i2c_master_send(bno->client, buf, len);
	mutex_unlock(&bno->bus_lock);

	if (ret == (int)len)
		return ret;

	if (ret == -EAGAIN || ret == -EBUSY || ret == -ENXIO)
		return 0;	/* contract: 0 means "try again later" */

	dev_err_ratelimited(bno->dev, "i2c write failed: %d\n", ret);
	return 0;
}

u32 bno086_get_time_us(void)
{
	return (u32)div_u64(ktime_get_boottime_ns(), 1000);
}

bool bno086_transport_wait_rx(struct bno086_data *bno, u32 timeout_us)
{
	unsigned long timeout_j;
	long rc;

	if (!kfifo_is_empty(&bno->rx_fifo))
		return true;

	timeout_j = usecs_to_jiffies(timeout_us);
	if (timeout_j == 0)
		timeout_j = 1;

	rc = wait_event_interruptible_timeout(bno->rx_wq,
		!kfifo_is_empty(&bno->rx_fifo), timeout_j);
	return rc > 0;
}
