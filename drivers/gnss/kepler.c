// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung KEPLER GNSS receiver
 *
 * Copyright (C) 2022 Samsung Electronics Co., Ltd.
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 *
 * The receiver is on an SPI bus with a GPIO in each direction. gnss2ap is high
 * while the receiver has data or is ready for some. For a read, the host only
 * pulses ap2gnss before the transfer. For a write, it holds ap2gnss until the
 * end, but repeats the edge while it waits for gnss2ap. A write right after a
 * read does not have to wait. The protocol is proprietary.
 */

#include <linux/array_size.h>
#include <linux/atomic.h>
#include <linux/cache.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device-id/of.h>
#include <linux/device-id/spi.h>
#include <linux/device.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#define KEPLER_RX_CHUNK		64
#define KEPLER_RX_BUF_SIZE	SZ_2K
#define KEPLER_FRAME_ALIGN	4

#define KEPLER_READY_TIMEOUT	msecs_to_jiffies(5000)
#define KEPLER_READY_POLL	msecs_to_jiffies(20)
#define KEPLER_WRITE_TIMEOUT	(2 * KEPLER_READY_TIMEOUT)

#define KEPLER_PULSE_US		100
#define KEPLER_WAKE_PULSE_US	(10 * USEC_PER_MSEC)
#define KEPLER_SUPPLY_SETTLE_MS	10
#define KEPLER_WAKE_MS		500

/* The core supply has to be the first one */
static const char * const kepler_supply_names[] = { "core", "rf", "aux" };

/**
 * struct kepler_gnss - Samsung KEPLER GNSS receiver
 * @spi:		SPI device.
 * @gdev:		GNSS device.
 * @gnss2ap:		GPIO of the receiver, which is also the interrupt.
 * @ap2gnss:		GPIO of the host.
 * @reset:		Reset that also loads the firmware.
 * @no_answer:		The receiver has to be reset when it is opened again.
 * @irq:		Interrupt of @gnss2ap.
 * @ready:		Completed when the receiver is ready for a write.
 * @wait_ready:		The next ready interrupt belongs to the writer.
 * @tx_pending:		A writer needs the bus.
 * @rx_handover:	The writer can use the current handshake.
 * @rx_active:		A read uses the bus.
 * @bus_lock:		Serializes SPI transfers and handshake handover.
 * @tx_done:		Wait queue for the reader to regain the bus.
 * @irq_lock:		Protects IRQ state, @wait_ready, @host_ready and @wake.
 * @running:		The interrupt may be enabled.
 * @irq_on:		The interrupt is enabled.
 * @host_ready:		Number of users of @ap2gnss.
 * @resume:		@running has to be set after a system sleep.
 * @wake:		The next interrupt only wakes the system up.
 * @ws:			Wake event for the start of a write.
 * @rx_buf:		Buffer for reads.
 */
struct kepler_gnss {
	struct spi_device *spi;
	struct gnss_device *gdev;

	struct gpio_desc *gnss2ap;
	struct gpio_desc *ap2gnss;
	struct reset_control *reset;
	bool no_answer;
	int irq;

	struct completion ready;
	bool wait_ready;
	atomic_t tx_pending;
	bool rx_handover;
	atomic_t rx_active;
	struct mutex bus_lock; /* SPI transfers and handover */
	wait_queue_head_t tx_done;

	spinlock_t irq_lock; /* IRQ state, write handshake and host GPIO */
	bool running;
	bool irq_on;
	unsigned int host_ready;

	bool resume;
	bool wake;
	struct wakeup_source *ws;

	u8 rx_buf[KEPLER_RX_BUF_SIZE] __aligned(ARCH_DMA_MINALIGN);
};

static void kepler_irq_enable(struct kepler_gnss *kp)
{
	unsigned long flags;

	spin_lock_irqsave(&kp->irq_lock, flags);
	if ((kp->running || kp->wake) && !kp->irq_on) {
		enable_irq(kp->irq);
		kp->irq_on = true;
	}
	spin_unlock_irqrestore(&kp->irq_lock, flags);
}

static void kepler_irq_disable(struct kepler_gnss *kp)
{
	unsigned long flags;

	spin_lock_irqsave(&kp->irq_lock, flags);
	if (kp->irq_on) {
		disable_irq_nosync(kp->irq);
		kp->irq_on = false;
	}
	spin_unlock_irqrestore(&kp->irq_lock, flags);
}

static void kepler_start(struct kepler_gnss *kp)
{
	spin_lock_irq(&kp->irq_lock);
	WRITE_ONCE(kp->running, true);
	spin_unlock_irq(&kp->irq_lock);

	kepler_irq_enable(kp);
}

/* The thread enables the interrupt when it is done, so clear @running first */
static void kepler_stop(struct kepler_gnss *kp)
{
	spin_lock_irq(&kp->irq_lock);
	WRITE_ONCE(kp->running, false);
	spin_unlock_irq(&kp->irq_lock);

	kepler_irq_disable(kp);
	synchronize_irq(kp->irq);
	kp->rx_handover = false;
}

/* Count the users, or a read would release the line during a write */
static int kepler_host_ready_get(struct kepler_gnss *kp)
{
	int ret;

	guard(spinlock_irqsave)(&kp->irq_lock);
	if (!kp->host_ready) {
		ret = gpiod_set_value(kp->ap2gnss, 1);
		if (ret)
			return ret;
	}
	kp->host_ready++;

	return 0;
}

static void kepler_host_ready_put(struct kepler_gnss *kp)
{
	guard(spinlock_irqsave)(&kp->irq_lock);
	if (!--kp->host_ready && gpiod_set_value(kp->ap2gnss, 0))
		dev_err_ratelimited(&kp->spi->dev,
				    "failed to release host line\n");
}

/*
 * A receiver that sleeps misses most edges, so this has to be repeated often.
 * Only do this for the last user of the line.
 */
static int kepler_host_ready_repulse(struct kepler_gnss *kp)
{
	int ret;

	scoped_guard(spinlock_irqsave, &kp->irq_lock) {
		if (kp->host_ready != 1)
			return 0;
		ret = gpiod_set_value(kp->ap2gnss, 0);
		if (ret)
			return ret;
	}

	fsleep(KEPLER_WAKE_PULSE_US);

	guard(spinlock_irqsave)(&kp->irq_lock);
	return gpiod_set_value(kp->ap2gnss, 1);
}

/* User space loses the framing if the FIFO is full */
static void kepler_rx_deliver(struct kepler_gnss *kp, const void *buf,
			      unsigned int len)
{
	unsigned int inserted;

	inserted = gnss_insert_raw(kp->gdev, buf, len);
	if (inserted < len)
		dev_warn_ratelimited(&kp->spi->dev,
				     "RX FIFO full, dropped %u of %u bytes\n",
				     len - inserted, len);
}

static irqreturn_t kepler_irq_hard(int irq, void *data)
{
	struct kepler_gnss *kp = data;

	/* The line stays asserted until the data is read. */
	kepler_irq_disable(kp);

	guard(spinlock)(&kp->irq_lock);
	if (kp->wake) {
		kp->wake = false;
		pm_wakeup_dev_event(&kp->spi->dev, KEPLER_WAKE_MS, true);
		return IRQ_HANDLED;
	}

	if (kp->wait_ready && gpiod_get_value(kp->gnss2ap) > 0) {
		kp->wait_ready = false;
		complete(&kp->ready);
		return IRQ_HANDLED;
	}

	if (atomic_read(&kp->rx_active))
		return IRQ_HANDLED;

	return IRQ_WAKE_THREAD;
}

static void kepler_arm_ready(struct kepler_gnss *kp)
{
	scoped_guard(spinlock_irq, &kp->irq_lock) {
		reinit_completion(&kp->ready);
		kp->wait_ready = true;
	}
	kepler_irq_enable(kp);
}

/* The read path can consume the interrupt, so also poll the line */
static int kepler_wait_ready(struct kepler_gnss *kp)
{
	unsigned long deadline = jiffies + KEPLER_READY_TIMEOUT;
	int ret;

	for (;;) {
		ret = gpiod_get_value(kp->gnss2ap);
		if (ret)
			return ret < 0 ? ret : 0;

		if (wait_for_completion_timeout(&kp->ready, KEPLER_READY_POLL))
			return 0;

		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;

		ret = kepler_host_ready_repulse(kp);
		if (ret)
			return ret;

		/* The receiver may not be ready any more after the pulse */
		kepler_arm_ready(kp);
	}
}

static void kepler_wait_writers(struct kepler_gnss *kp)
{
	if (!wait_event_timeout(kp->tx_done, !atomic_read(&kp->tx_pending),
				KEPLER_WRITE_TIMEOUT))
		dev_warn_ratelimited(&kp->spi->dev,
				     "writes kept the bus for too long\n");
}

static irqreturn_t kepler_irq_thread(int irq, void *data)
{
	struct kepler_gnss *kp = data;
	unsigned int filled = 0;
	int ret = 0;

	mutex_lock(&kp->bus_lock);
	atomic_set(&kp->rx_active, 1);

	while (READ_ONCE(kp->running)) {
		ret = gpiod_get_value(kp->gnss2ap);
		if (ret <= 0)
			break;

		if (!filled) {
			ret = kepler_host_ready_get(kp);
			if (ret)
				break;
			udelay(KEPLER_PULSE_US);
			kepler_host_ready_put(kp);
		}

		ret = spi_read(kp->spi, kp->rx_buf + filled, KEPLER_RX_CHUNK);
		if (ret)
			break;
		filled += KEPLER_RX_CHUNK;

		if (filled < KEPLER_RX_BUF_SIZE &&
		    !atomic_read(&kp->tx_pending))
			continue;

		kepler_rx_deliver(kp, kp->rx_buf, filled);
		filled = 0;

		/*
		 * The receiver takes a write right after it has sent data, also
		 * if gnss2ap is already low again
		 */
		if (atomic_read(&kp->tx_pending)) {
			kp->rx_handover = true;
			atomic_set(&kp->rx_active, 0);
			mutex_unlock(&kp->bus_lock);

			kepler_wait_writers(kp);

			mutex_lock(&kp->bus_lock);
			kp->rx_handover = false;
			atomic_set(&kp->rx_active, 1);
		} else {
			break;
		}
	}

	if (ret < 0) {
		dev_err_ratelimited(&kp->spi->dev, "RX failed: %d\n", ret);
		msleep(20);
	}

	if (filled)
		kepler_rx_deliver(kp, kp->rx_buf, filled);

	atomic_set(&kp->rx_active, 0);
	mutex_unlock(&kp->bus_lock);

	kepler_irq_enable(kp);

	return IRQ_HANDLED;
}

static int kepler_open(struct gnss_device *gdev)
{
	struct kepler_gnss *kp = gnss_get_drvdata(gdev);
	int ret;

	/* A receiver that runs keeps its satellite data */
	if (READ_ONCE(kp->no_answer))
		ret = reset_control_reset(kp->reset);
	else
		ret = reset_control_deassert(kp->reset);
	if (ret)
		return ret;

	WRITE_ONCE(kp->no_answer, false);
	kepler_start(kp);

	return 0;
}

static void kepler_close(struct gnss_device *gdev)
{
	struct kepler_gnss *kp = gnss_get_drvdata(gdev);

	kepler_stop(kp);
}

static int kepler_transfer(struct kepler_gnss *kp, const void *tx, void *rx,
			   unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
	};
	int ret;

	lockdep_assert_held(&kp->bus_lock);

	if (kp->rx_handover) {
		kp->rx_handover = false;
	} else {
		kepler_arm_ready(kp);

		ret = kepler_wait_ready(kp);
		scoped_guard(spinlock_irq, &kp->irq_lock)
			kp->wait_ready = false;
		if (ret == -ETIMEDOUT)
			WRITE_ONCE(kp->no_answer, true);
		if (ret)
			return ret;
	}

	ret = spi_sync_transfer(kp->spi, &xfer, 1);
	if (ret)
		return ret;

	WRITE_ONCE(kp->no_answer, false);
	kepler_rx_deliver(kp, rx, len);

	return 0;
}

/* The receiver sends as much as it gets, which the reader has to expect */
static int kepler_write_raw(struct gnss_device *gdev,
			    const unsigned char *buf, size_t count)
{
	struct kepler_gnss *kp = gnss_get_drvdata(gdev);
	unsigned int len = round_up(count, KEPLER_FRAME_ALIGN);
	int ret;

	/* Not every controller can tell the status */
	ret = reset_control_status(kp->reset);
	if (ret < 0 && ret != -ENOTSUPP)
		return ret;
	if (ret > 0)
		return -EIO;

	void *tx __free(kfree) = kzalloc(len, GFP_KERNEL);
	if (!tx)
		return -ENOMEM;

	void *rx __free(kfree) = kzalloc(len, GFP_KERNEL);
	if (!rx)
		return -ENOMEM;

	memcpy(tx, buf, count);

	/* This event can expire before the ready timeout. */
	__pm_wakeup_event(kp->ws, KEPLER_WAKE_MS);

	ret = kepler_host_ready_get(kp);
	if (ret)
		return ret;

	atomic_set(&kp->tx_pending, 1);
	mutex_lock(&kp->bus_lock);
	ret = kepler_transfer(kp, tx, rx, len);
	kepler_host_ready_put(kp);
	atomic_set(&kp->tx_pending, 0);
	mutex_unlock(&kp->bus_lock);
	wake_up(&kp->tx_done);
	kepler_irq_enable(kp);

	return ret ?: count;
}

static const struct gnss_operations kepler_gnss_ops = {
	.open = kepler_open,
	.close = kepler_close,
	.write_raw = kepler_write_raw,
};

static void kepler_clear_wakeup(void *dev)
{
	device_init_wakeup(dev, false);
}

/*
 * The handle of the reset does not work any more once its provider is unbound,
 * so unbind with it. The modem registers the reset early in its probe, which
 * can still fail then.
 */
static int kepler_link_provider(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "resets", 0);
	if (!np)
		return -EINVAL;

	struct device *provider __free(put_device) =
		get_dev_from_fwnode(of_fwnode_handle(np));
	if (!provider || !device_is_bound(provider))
		return -EPROBE_DEFER;

	if (!device_link_add(dev, provider, DL_FLAG_AUTOPROBE_CONSUMER))
		return -EINVAL;

	return 0;
}

static int kepler_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gnss_device *gdev;
	struct kepler_gnss *kp;
	unsigned long trigger;
	int ret;

	if (spi->controller->flags & (SPI_CONTROLLER_HALF_DUPLEX |
				      SPI_CONTROLLER_NO_RX |
				      SPI_CONTROLLER_NO_TX) ||
	    spi->mode & (SPI_3WIRE | SPI_NO_RX | SPI_NO_TX))
		return dev_err_probe(dev, -EINVAL,
				     "SPI has to be full duplex\n");

	ret = kepler_link_provider(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to link to the modem\n");

	kp = devm_kzalloc_obj(dev, *kp);
	if (!kp)
		return -ENOMEM;

	kp->spi = spi;
	spin_lock_init(&kp->irq_lock);
	mutex_init(&kp->bus_lock);
	init_waitqueue_head(&kp->tx_done);
	init_completion(&kp->ready);

	ret = devm_regulator_bulk_get_enable(dev,
					     ARRAY_SIZE(kepler_supply_names),
					     kepler_supply_names);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	msleep(KEPLER_SUPPLY_SETTLE_MS);

	kp->gnss2ap = devm_gpiod_get(dev, "gnss2ap", GPIOD_IN);
	if (IS_ERR(kp->gnss2ap))
		return dev_err_probe(dev, PTR_ERR(kp->gnss2ap),
				     "failed to get gnss2ap GPIO\n");

	kp->ap2gnss = devm_gpiod_get(dev, "ap2gnss", GPIOD_OUT_LOW);
	if (IS_ERR(kp->ap2gnss))
		return dev_err_probe(dev, PTR_ERR(kp->ap2gnss),
				     "failed to get ap2gnss GPIO\n");

	if (gpiod_cansleep(kp->gnss2ap) || gpiod_cansleep(kp->ap2gnss))
		return dev_err_probe(dev, -EINVAL,
				     "GPIOs must support atomic access\n");

	kp->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(kp->reset))
		return dev_err_probe(dev, PTR_ERR(kp->reset),
				     "failed to get reset\n");

	kp->irq = gpiod_to_irq(kp->gnss2ap);
	if (kp->irq < 0)
		return dev_err_probe(dev, kp->irq, "no IRQ for gnss2ap\n");

	kp->ws = wakeup_source_register(dev, "gnss-kepler");
	if (IS_ENABLED(CONFIG_PM_SLEEP) && !kp->ws)
		return -ENOMEM;

	trigger = gpiod_is_active_low(kp->gnss2ap) ? IRQF_TRIGGER_LOW :
						     IRQF_TRIGGER_HIGH;
	ret = devm_request_threaded_irq(dev, kp->irq, kepler_irq_hard,
					kepler_irq_thread,
					trigger | IRQF_NO_AUTOEN,
					"gnss-kepler", kp);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto err_ws;
	}

	/* Each position would wake the system up, so user space enables this */
	if (!device_can_wakeup(dev)) {
		device_set_wakeup_capable(dev, true);
		ret = devm_add_action_or_reset(dev, kepler_clear_wakeup, dev);
		if (ret)
			goto err_ws;
	}

	ret = devm_pm_set_wake_irq(dev, kp->irq);
	if (ret) {
		dev_err_probe(dev, ret, "failed to set the wake IRQ\n");
		goto err_ws;
	}

	gdev = gnss_allocate_device_with_fifo(dev, SZ_32K);
	if (!gdev) {
		ret = -ENOMEM;
		goto err_ws;
	}

	gdev->type = GNSS_TYPE_KEPLER;
	gdev->ops = &kepler_gnss_ops;
	gnss_set_drvdata(gdev, kp);
	kp->gdev = gdev;
	spi_set_drvdata(spi, kp);

	/* An early resume would also resume the modem, before it can answer */
	dev_pm_set_driver_flags(dev, DPM_FLAG_MAY_SKIP_RESUME);

	ret = gnss_register_device(gdev);
	if (ret)
		goto err_put;

	return 0;

err_put:
	gnss_put_device(gdev);
err_ws:
	wakeup_source_unregister(kp->ws);

	return ret;
}

static void kepler_remove(struct spi_device *spi)
{
	struct kepler_gnss *kp = spi_get_drvdata(spi);
	int ret;

	gnss_deregister_device(kp->gdev);

	/* The supplies may go off now, and with them the firmware */
	ret = reset_control_assert(kp->reset);
	if (ret)
		dev_warn(&spi->dev, "failed to assert reset: %d\n", ret);

	gnss_put_device(kp->gdev);
	wakeup_source_unregister(kp->ws);
}

static int kepler_suspend(struct device *dev)
{
	struct kepler_gnss *kp = dev_get_drvdata(dev);

	kp->resume = kp->running;
	kepler_stop(kp);

	/* A masked interrupt may not wake the system up */
	if (kp->resume && device_may_wakeup(dev)) {
		scoped_guard(spinlock_irq, &kp->irq_lock)
			kp->wake = true;
		kepler_irq_enable(kp);
	}

	return 0;
}

static int kepler_resume(struct device *dev)
{
	struct kepler_gnss *kp = dev_get_drvdata(dev);

	scoped_guard(spinlock_irq, &kp->irq_lock)
		kp->wake = false;

	if (kp->resume)
		kepler_start(kp);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(kepler_pm_ops, kepler_suspend, kepler_resume);

static const struct of_device_id kepler_of_match[] = {
	{ .compatible = "samsung,kepler" },
	{ }
};
MODULE_DEVICE_TABLE(of, kepler_of_match);

static const struct spi_device_id kepler_spi_id[] = {
	{ .name = "kepler" },
	{ }
};
MODULE_DEVICE_TABLE(spi, kepler_spi_id);

static struct spi_driver kepler_driver = {
	.driver = {
		.name = "gnss-kepler",
		.of_match_table = kepler_of_match,
		.pm = pm_sleep_ptr(&kepler_pm_ops),
	},
	.probe = kepler_probe,
	.remove = kepler_remove,
	.id_table = kepler_spi_id,
};
module_spi_driver(kepler_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_AUTHOR("Luka Gejak <luka.gejak@linux.dev>");
MODULE_DESCRIPTION("Samsung KEPLER GNSS receiver driver");
MODULE_LICENSE("GPL");
