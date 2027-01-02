// SPDX-License-Identifier: GPL-2.0
/*
 * Broadcom BCM47765 GNSS receiver on SPI
 *
 * The wire format is taken from Google's driver for the Pixel phones:
 * Copyright 2015 Broadcom Corporation
 *
 * This only carries bytes. User space loads the firmware and speaks the
 * proprietary protocol on top.
 *
 * Every transfer starts with a header of three bytes in each direction, a
 * command or a status and the length of the payload. The receiver answers with
 * the amount of data it has, also during a write. Its status tells how much it
 * can still take. The receiver sleeps when it can, so the host has to raise
 * mcu-req and wait for mcu-resp before it uses the bus. host-req is high while
 * the receiver has data.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/device-id/of.h>
#include <linux/device-id/spi.h>
#include <linux/err.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* Full duplex, with a length of two bytes */
#define BCM_CMD_WRITE		0x50
#define BCM_CMD_READ		0x70

#define BCM_STATUS_COUNT	GENMASK(2, 0)
#define BCM_STATUS_SIZE		GENMASK(4, 3)
#define BCM_STATUS_ERROR	BIT(6)

#define BCM_HDR_LEN		3
#define BCM_FRAME_LEN		SZ_8K

/* Receive buffer of the receiver after it was started */
#define BCM_INITIAL_SPACE	6144

#define BCM_WAKE_TRIES		5
#define BCM_WAKE_POLL_US	1000
#define BCM_WAKE_TIMEOUT_US	(20 * USEC_PER_MSEC)
#define BCM_SLEEP_TIMEOUT_US	(10 * USEC_PER_MSEC)
#define BCM_HOLD_MS		10

#define BCM_WRITE_TIMEOUT	msecs_to_jiffies(1000)

/* Give writers and close a chance if the receiver never runs out of data */
#define BCM_FRAMES_PER_IRQ	16
#define BCM_MAX_BACKOFF_MS	256

/* Google leaves both delays to user space, so these are on the safe side */
#define BCM_STANDBY_MS		20
#define BCM_BOOT_MS		100

static const char * const bcm_supply_names[] = { "core", "rf", "aux" };

static const unsigned int bcm_block_size[] = { 32, 256, SZ_2K, SZ_16K };

/**
 * struct bcm_gnss - Broadcom GNSS receiver on SPI
 * @spi:	SPI device.
 * @gdev:	GNSS device.
 * @enable:	Takes the receiver out of standby.
 * @host_req:	High while the receiver has data, which is also the interrupt.
 * @mcu_req:	Keeps the receiver awake.
 * @mcu_resp:	High while the receiver is awake.
 * @requested:	@mcu_req is high.
 * @sleep_work:	Lets the receiver sleep some time after the last transfer.
 * @irq:	Interrupt of @host_req.
 * @active:	The device is open.
 * @backoff_ms:	Last pause after a failed read, only used by the IRQ thread.
 * @rx_failed:	The failure was logged, and no read was good since then.
 * @lock:	Serializes the use of the bus, @mcu_req, @requested, @space and the
 *		buffers.
 * @space:	Bytes that the receiver can take.
 * @max_payload: Most bytes in a frame, without the header.
 * @tx_buf:	Frame to the receiver.
 * @rx_buf:	Frame from the receiver.
 */
struct bcm_gnss {
	struct spi_device *spi;
	struct gnss_device *gdev;

	struct gpio_desc *enable;
	struct gpio_desc *host_req;
	struct gpio_desc *mcu_req;
	struct gpio_desc *mcu_resp;
	bool requested;
	struct delayed_work sleep_work;
	int irq;

	bool active;
	unsigned int backoff_ms;
	bool rx_failed;

	struct mutex lock; /* bus, mcu_req, space and buffers */
	unsigned int space;
	unsigned int max_payload;
	u8 *tx_buf;
	u8 *rx_buf;
};

static void bcm_allow_sleep(struct bcm_gnss *bcm)
{
	gpiod_set_value_cansleep(bcm->mcu_req, 0);
	bcm->requested = false;
}

static void bcm_sleep_work(struct work_struct *work)
{
	struct bcm_gnss *bcm = container_of(to_delayed_work(work),
					    struct bcm_gnss, sleep_work);

	guard(mutex)(&bcm->lock);

	bcm_allow_sleep(bcm);
}

/*
 * The core splits a large write into many small ones. Keep the receiver awake
 * in between, or it could fall asleep during the next one.
 */
static void bcm_release(struct bcm_gnss *bcm)
{
	schedule_delayed_work(&bcm->sleep_work, msecs_to_jiffies(BCM_HOLD_MS));
}

static int bcm_wake(struct bcm_gnss *bcm)
{
	int resp, ret, i;

	/* If it runs already, it waits for the lock and does no harm later */
	cancel_delayed_work(&bcm->sleep_work);

	/* The receiver can miss an edge, so repeat it */
	for (i = 0; i < BCM_WAKE_TRIES; i++) {
		/*
		 * After mcu-req went low, mcu-resp can still be high for a time
		 * that is not documented. Do not take that for the answer to
		 * the new request. It is no error if it stays high, as the
		 * receiver may have a reason of its own to be awake.
		 */
		if (!bcm->requested)
			read_poll_timeout(gpiod_get_value_cansleep, resp,
					  resp <= 0, BCM_WAKE_POLL_US,
					  BCM_SLEEP_TIMEOUT_US, false,
					  bcm->mcu_resp);

		ret = gpiod_set_value_cansleep(bcm->mcu_req, 1);
		if (ret) {
			bcm_allow_sleep(bcm);
			return ret;
		}
		bcm->requested = true;

		ret = read_poll_timeout(gpiod_get_value_cansleep, resp, resp,
					BCM_WAKE_POLL_US, BCM_WAKE_TIMEOUT_US,
					false, bcm->mcu_resp);
		if (!ret && resp > 0)
			return 0;

		bcm_allow_sleep(bcm);
		if (resp < 0)
			return resp;

		fsleep(BCM_WAKE_POLL_US);
	}

	return -ETIMEDOUT;
}

/*
 * Transfer a header and @len bytes of payload.
 *
 * Return: the amount of data the receiver has, which can be more than @len, or
 * a negative error code.
 */
static int bcm_transfer(struct bcm_gnss *bcm, u8 cmd, unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = bcm->tx_buf,
		.rx_buf = bcm->rx_buf,
		.len = BCM_HDR_LEN + len,
	};
	u8 status;
	int ret;

	bcm->tx_buf[0] = cmd;
	put_unaligned_le16(cmd == BCM_CMD_WRITE ? len : 0, &bcm->tx_buf[1]);

	ret = spi_sync_transfer(bcm->spi, &xfer, 1);
	if (ret)
		return ret;

	/* Nothing drives the bus */
	if (!memchr_inv(bcm->rx_buf, 0xff, BCM_HDR_LEN))
		return -EIO;

	status = bcm->rx_buf[0];
	if (status & BCM_STATUS_ERROR)
		dev_dbg_ratelimited(&bcm->spi->dev, "error in status %#04x\n",
				    status);

	bcm->space = FIELD_GET(BCM_STATUS_COUNT, status) *
		     bcm_block_size[FIELD_GET(BCM_STATUS_SIZE, status)];

	return get_unaligned_le16(&bcm->rx_buf[1]);
}

/*
 * User space loses the framing if the FIFO is full. The core does not tell how
 * much room there is, or the driver could leave the rest in the receiver.
 */
static void bcm_deliver(struct bcm_gnss *bcm, unsigned int len)
{
	unsigned int inserted;

	if (!len)
		return;

	inserted = gnss_insert_raw(bcm->gdev, bcm->rx_buf + BCM_HDR_LEN, len);
	if (inserted < len)
		dev_warn_ratelimited(&bcm->spi->dev,
				     "RX FIFO full, dropped %u of %u bytes\n",
				     len - inserted, len);
}

/* Return: the number of bytes, 0 if there were none, or an error code */
static int bcm_read_frame(struct bcm_gnss *bcm)
{
	int len, ret;

	/* A header alone tells the length and leaves the data where it is */
	ret = bcm_transfer(bcm, BCM_CMD_READ, 0);
	if (ret <= 0)
		return ret;

	len = min_t(unsigned int, ret, bcm->max_payload);
	memset(bcm->tx_buf + BCM_HDR_LEN, 0, len);

	ret = bcm_transfer(bcm, BCM_CMD_READ, len);
	if (ret < 0)
		return ret;

	len = min(ret, len);
	bcm_deliver(bcm, len);

	return len;
}

/* Return: the number of bytes the receiver took, or an error code */
static int bcm_write_frame(struct bcm_gnss *bcm, const u8 *buf, size_t count,
			   unsigned long deadline)
{
	unsigned int len;
	int ret;

	/*
	 * The status is from before the last write, and the receiver has gone
	 * on since. Read to update it, which also makes room for its answers.
	 */
	if (bcm->space < count) {
		for (;;) {
			ret = bcm_read_frame(bcm);
			if (ret < 0)
				return ret;
			if (bcm->space)
				break;
			if (time_after(jiffies, deadline))
				return -ETIMEDOUT;
			fsleep(1000);
		}
	}

	len = min3(count, bcm->space, bcm->max_payload);
	memcpy(bcm->tx_buf + BCM_HDR_LEN, buf, len);

	ret = bcm_transfer(bcm, BCM_CMD_WRITE, len);
	if (ret < 0)
		return ret;

	bcm->space -= min(bcm->space, len);
	bcm_deliver(bcm, min_t(unsigned int, ret, len));

	return len;
}

static int bcm_receive(struct bcm_gnss *bcm)
{
	int ret, i;

	guard(mutex)(&bcm->lock);

	ret = bcm_wake(bcm);
	if (ret)
		return ret;

	for (i = 0; i < BCM_FRAMES_PER_IRQ; i++) {
		ret = gpiod_get_value_cansleep(bcm->host_req);
		if (ret <= 0)
			break;

		ret = bcm_read_frame(bcm);
		if (ret < 0)
			break;
		if (!ret) {
			/* The line may need a moment to drop after a read */
			if (!i)
				ret = -ENODATA;
			break;
		}
	}

	bcm_release(bcm);

	return min(ret, 0);
}

static irqreturn_t bcm_irq_thread(int irq, void *data)
{
	struct bcm_gnss *bcm = data;
	int ret;

	ret = bcm_receive(bcm);
	if (!ret) {
		bcm->backoff_ms = 0;
		bcm->rx_failed = false;
		return IRQ_HANDLED;
	}

	/* Once is enough if the receiver hangs, as this goes on until close */
	if (ret != -ENODATA && !bcm->rx_failed) {
		dev_warn_ratelimited(&bcm->spi->dev, "RX failed: %d\n", ret);
		bcm->rx_failed = true;
	}

	/*
	 * The line may still be high, and then the interrupt comes again right
	 * away. Keep it enabled, or a receiver that recovers would stay silent,
	 * but do not let it take all the time of a CPU.
	 */
	bcm->backoff_ms = clamp(bcm->backoff_ms * 2, 1, BCM_MAX_BACKOFF_MS);
	msleep(bcm->backoff_ms);

	return IRQ_HANDLED;
}

static int bcm_open(struct gnss_device *gdev)
{
	struct bcm_gnss *bcm = gnss_get_drvdata(gdev);
	int ret;

	ret = gpiod_set_value_cansleep(bcm->enable, 1);
	if (ret)
		return ret;

	msleep(BCM_BOOT_MS);

	bcm->space = BCM_INITIAL_SPACE;
	bcm->backoff_ms = 0;
	bcm->rx_failed = false;
	bcm->active = true;
	enable_irq(bcm->irq);

	return 0;
}

static void bcm_close(struct gnss_device *gdev)
{
	struct bcm_gnss *bcm = gnss_get_drvdata(gdev);

	/* This also waits for the thread */
	disable_irq(bcm->irq);
	bcm->active = false;
	flush_delayed_work(&bcm->sleep_work);

	/* The BCM4773 loses its firmware here, so expect the same */
	if (gpiod_set_value_cansleep(bcm->enable, 0))
		dev_err(&bcm->spi->dev, "failed to enter standby\n");

	/* The next open can follow right away */
	msleep(BCM_STANDBY_MS);
}

static int bcm_write_raw(struct gnss_device *gdev, const unsigned char *buf,
			 size_t count)
{
	struct bcm_gnss *bcm = gnss_get_drvdata(gdev);
	unsigned long deadline;
	size_t written = 0;
	int ret;

	guard(mutex)(&bcm->lock);

	ret = bcm_wake(bcm);
	if (ret)
		return ret;

	deadline = jiffies + BCM_WRITE_TIMEOUT;
	while (written < count) {
		ret = bcm_write_frame(bcm, buf + written, count - written,
				      deadline);
		if (ret < 0)
			break;
		written += ret;
	}

	bcm_release(bcm);

	return written ?: ret;
}

static const struct gnss_operations bcm_gnss_ops = {
	.open = bcm_open,
	.close = bcm_close,
	.write_raw = bcm_write_raw,
};

static int bcm_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gnss_device *gdev;
	struct bcm_gnss *bcm;
	unsigned long trigger;
	int ret;

	if (spi->controller->flags & (SPI_CONTROLLER_HALF_DUPLEX |
				      SPI_CONTROLLER_NO_RX |
				      SPI_CONTROLLER_NO_TX) ||
	    spi->mode & (SPI_3WIRE | SPI_NO_RX | SPI_NO_TX))
		return dev_err_probe(dev, -EINVAL,
				     "SPI has to be full duplex\n");

	bcm = devm_kzalloc_obj(dev, *bcm);
	if (!bcm)
		return -ENOMEM;

	bcm->spi = spi;
	spi_set_drvdata(spi, bcm);
	bcm->max_payload = min(BCM_FRAME_LEN, spi_max_transfer_size(spi)) -
			   BCM_HDR_LEN;

	INIT_DELAYED_WORK(&bcm->sleep_work, bcm_sleep_work);

	ret = devm_mutex_init(dev, &bcm->lock);
	if (ret)
		return ret;

	bcm->tx_buf = devm_kzalloc(dev, BCM_FRAME_LEN, GFP_KERNEL);
	bcm->rx_buf = devm_kzalloc(dev, BCM_FRAME_LEN, GFP_KERNEL);
	if (!bcm->tx_buf || !bcm->rx_buf)
		return -ENOMEM;

	/* In standby until somebody opens the device */
	bcm->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(bcm->enable))
		return dev_err_probe(dev, PTR_ERR(bcm->enable),
				     "failed to get enable GPIO\n");

	bcm->mcu_req = devm_gpiod_get(dev, "mcu-req", GPIOD_OUT_LOW);
	if (IS_ERR(bcm->mcu_req))
		return dev_err_probe(dev, PTR_ERR(bcm->mcu_req),
				     "failed to get mcu-req GPIO\n");

	bcm->mcu_resp = devm_gpiod_get(dev, "mcu-resp", GPIOD_IN);
	if (IS_ERR(bcm->mcu_resp))
		return dev_err_probe(dev, PTR_ERR(bcm->mcu_resp),
				     "failed to get mcu-resp GPIO\n");

	bcm->host_req = devm_gpiod_get(dev, "host-req", GPIOD_IN);
	if (IS_ERR(bcm->host_req))
		return dev_err_probe(dev, PTR_ERR(bcm->host_req),
				     "failed to get host-req GPIO\n");

	bcm->irq = gpiod_to_irq(bcm->host_req);
	if (bcm->irq < 0)
		return dev_err_probe(dev, bcm->irq, "no IRQ for host-req\n");

	/* The vendor never turns these off, so that is not tested */
	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(bcm_supply_names),
					     bcm_supply_names);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	/*
	 * This is not a wakeup source, as the receiver reports several times
	 * per second while it runs.
	 */
	trigger = gpiod_is_active_low(bcm->host_req) ? IRQF_TRIGGER_LOW :
						       IRQF_TRIGGER_HIGH;
	ret = devm_request_threaded_irq(dev, bcm->irq, NULL, bcm_irq_thread,
					trigger | IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"gnss-bcm-spi", bcm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	/* A single frame can be larger than the default FIFO */
	gdev = gnss_allocate_device_with_fifo(dev, SZ_32K);
	if (!gdev)
		return -ENOMEM;

	gdev->type = GNSS_TYPE_BCM;
	gdev->ops = &bcm_gnss_ops;
	gnss_set_drvdata(gdev, bcm);
	bcm->gdev = gdev;

	ret = gnss_register_device(gdev);
	if (ret) {
		gnss_put_device(gdev);
		return ret;
	}

	return 0;
}

static void bcm_remove(struct spi_device *spi)
{
	struct bcm_gnss *bcm = spi_get_drvdata(spi);

	/* This also closes the device */
	gnss_deregister_device(bcm->gdev);
	gnss_put_device(bcm->gdev);
}

/*
 * Standby makes the related BCM4773 lose its firmware, so stay out of it. A
 * receiver that is tracking then goes on and draws power, and data is lost once
 * its buffer is full. User space should stop it or close the device before.
 */
static int bcm_suspend(struct device *dev)
{
	struct bcm_gnss *bcm = dev_get_drvdata(dev);

	if (bcm->active) {
		disable_irq(bcm->irq);
		flush_delayed_work(&bcm->sleep_work);
	}

	return 0;
}

static int bcm_resume(struct device *dev)
{
	struct bcm_gnss *bcm = dev_get_drvdata(dev);

	if (bcm->active)
		enable_irq(bcm->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bcm_pm_ops, bcm_suspend, bcm_resume);

static const struct of_device_id bcm_of_match[] = {
	{ .compatible = "brcm,bcm47765" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm_of_match);

static const struct spi_device_id bcm_spi_id[] = {
	{ .name = "bcm47765" },
	{ }
};
MODULE_DEVICE_TABLE(spi, bcm_spi_id);

static struct spi_driver bcm_driver = {
	.driver = {
		.name = "gnss-bcm-spi",
		.of_match_table = bcm_of_match,
		.pm = pm_sleep_ptr(&bcm_pm_ops),
	},
	.probe = bcm_probe,
	.remove = bcm_remove,
	.id_table = bcm_spi_id,
};
module_spi_driver(bcm_driver);

MODULE_DESCRIPTION("Broadcom BCM47765 GNSS receiver SPI driver");
MODULE_LICENSE("GPL");
