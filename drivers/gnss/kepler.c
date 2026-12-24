// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung "KEPLER" GNSS receiver driver.
 *
 * The receiver is a companion to the Exynos CP (baseband) found on Google
 * Tensor boards.  Its firmware is staged into CP shared memory and booted by
 * the modem, but the runtime host link is an independent SPI bus with a
 * two-wire handshake:
 *
 *   gnss2ap  device -> host, level-high while the receiver has data to move
 *                      or (during a host-initiated write) once it is ready to
 *                      accept the transfer.  This line is the interrupt source.
 *   ap2gnss  host -> device, asserted by the host to signal "ready".
 *
 * Frames are moved in fixed 64-byte SPI bursts.  The transport is proprietary
 * (Samsung "BETP"); this driver is only the pipe -- it hands the raw byte
 * stream to the GNSS core and lets user space frame it.
 *
 * Both lines are levels, not pulses, and both paths need the same two of them,
 * so the handshake only works if three rules hold:
 *
 *   - ap2gnss is asserted while *either* path wants the bus, and deasserted
 *     only once neither does.  It is reference counted for that reason: the RX
 *     burst pulses it, and a pulse that lands while a write is waiting for its
 *     ready signal would strand the writer until its timeout.
 *   - only one path clocks the bus at a time (bus_lock), and the RX path lets
 *     a waiting writer in at a delivery boundary, so the byte stream the core
 *     sees stays in order.
 *   - the write path treats gnss2ap as the level it is.  The interrupt is the
 *     fast path, but a level that was already high when the line was sampled,
 *     or whose interrupt the RX path consumed, has to be seen anyway -- so the
 *     ready wait polls as a backstop instead of trusting the edge.
 *
 * The receiver has its own supplies -- a core rail and two RF rails -- and
 * nothing else on the board switches them.  They are held for the life of the
 * driver: the firmware is staged into CP shared memory and booted by the modem
 * during CP bring-up, so dropping the core rail discards a program nothing on
 * the AP side can put back, and the receiver answers nothing until the next CP
 * boot.  The vendor stack never switches these rails either.
 *
 * Ported from the Google/Samsung out-of-tree gnssif_spi driver.
 *
 * Copyright (C) 2022 Samsung Electronics Co., Ltd.
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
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

#define KEPLER_RX_CHUNK		64		/* one SPI RX burst */
#define KEPLER_RX_FRAME_MAX	SZ_2K		/* deliver accumulated RX at this */
#define KEPLER_TX_MAX		SZ_4K
#define KEPLER_RDY_TIMEOUT_MS	5000
/*
 * How often the ready wait re-reads gnss2ap while it waits.  The interrupt
 * normally arrives first; this only bounds how long an interrupt that never
 * comes -- because the line was already asserted, or because another path
 * consumed it -- costs us.
 */
#define KEPLER_RDY_POLL_MS	20
/* How long a waiting write gives the receiver before raising host-ready again */
#define KEPLER_RDY_REPULSE_MS	500
#define KEPLER_WAKE_MS		500

/*
 * The link is a plain byte stream. The vendor stack clocks it as 32-bit words
 * and then has the controller swap bytes and half-words within each word, which
 * is just a byte reversal that undoes the word being shifted out MSB first.
 * Eight-bit words with no swapping put the same bytes on the wire in the same
 * order, and need nothing beyond a stock SPI controller.
 */
#define KEPLER_BITS_PER_WORD	8

/* Frames are a whole number of 32-bit words even though the words are not. */
#define KEPLER_FRAME_ALIGN	4

/*
 * Core first: the RF rails are specified to come up no earlier than the core,
 * and regulator_bulk_enable() walks the array in order.
 */
static const char * const kepler_supply_names[] = { "core", "rf", "aux" };

#define KEPLER_NUM_SUPPLIES	ARRAY_SIZE(kepler_supply_names)

/*
 * No vendor figure to copy -- the out-of-tree driver never touched these rails
 * -- so this is a conservative settle before the first burst is clocked.
 */
#define KEPLER_SUPPLY_SETTLE_MS	10

struct kepler_gnss {
	struct spi_device	*spi;
	struct gnss_device	*gdev;

	struct gpio_desc	*gnss2ap;	/* device->host, IRQ source */
	struct gpio_desc	*ap2gnss;	/* host->device */
	struct reset_control	*reset;		/* loads the firmware too */
	bool			no_answer;	/* reset it on the next open */
	int			irq;

	struct completion	ready;
	atomic_t		wait_ready;	/* a write is waiting for the ready edge */
	atomic_t		tx_pending;	/* writers wanting or holding the bus */
	atomic_t		rx_handover;	/* RX gave the bus up mid-burst */
	atomic_t		rx_active;

	/* One owner of the SPI link at a time, RX burst or write. */
	struct mutex		bus_lock;
	/* Woken when tx_pending drops, so the RX path can take the bus back. */
	wait_queue_head_t	tx_done;

	/*
	 * The gnss2ap line is level-triggered: the hard handler masks it and the
	 * RX thread (or the write path) unmasks it once the burst is drained.
	 * These come from several contexts, so guard the enable/disable state.
	 * host_ready counts the paths currently asserting ap2gnss.
	 */
	spinlock_t		irq_lock;
	bool			irq_on;
	bool			irq_on_suspend;
	unsigned int		host_ready;

	struct wakeup_source	*ws;

	u8			rx_buf[KEPLER_RX_FRAME_MAX] __aligned(4);
};

static void kepler_irq_enable(struct kepler_gnss *kp)
{
	unsigned long flags;

	spin_lock_irqsave(&kp->irq_lock, flags);
	if (!kp->irq_on) {
		enable_irq(kp->irq);
		kp->irq_on = true;
	}
	spin_unlock_irqrestore(&kp->irq_lock, flags);
}

/* Safe to call from the hard IRQ handler. */
static void kepler_irq_disable_nosync(struct kepler_gnss *kp)
{
	unsigned long flags;

	spin_lock_irqsave(&kp->irq_lock, flags);
	if (kp->irq_on) {
		disable_irq_nosync(kp->irq);
		kp->irq_on = false;
	}
	spin_unlock_irqrestore(&kp->irq_lock, flags);
}

static void kepler_irq_disable_sync(struct kepler_gnss *kp)
{
	bool was_on;

	spin_lock_irq(&kp->irq_lock);
	was_on = kp->irq_on;
	kp->irq_on = false;
	spin_unlock_irq(&kp->irq_lock);

	if (was_on)
		disable_irq(kp->irq);
}

/*
 * Assert ap2gnss and keep it asserted until every path that asked has let go.
 * Without the count, the RX burst's 100 us pulse would deassert the line under
 * a write that is still waiting to be told the receiver is ready, and that
 * write can then only end in its timeout.
 */
static void kepler_host_ready_get(struct kepler_gnss *kp)
{
	unsigned long flags;

	spin_lock_irqsave(&kp->irq_lock, flags);
	if (!kp->host_ready++)
		gpiod_set_value(kp->ap2gnss, 1);
	spin_unlock_irqrestore(&kp->irq_lock, flags);
}

static void kepler_host_ready_put(struct kepler_gnss *kp)
{
	unsigned long flags;

	spin_lock_irqsave(&kp->irq_lock, flags);
	if (WARN_ON(!kp->host_ready))
		goto out;
	if (!--kp->host_ready)
		gpiod_set_value(kp->ap2gnss, 0);
out:
	spin_unlock_irqrestore(&kp->irq_lock, flags);
}

/*
 * Raise host-ready again, for a write whose rising edge the receiver did not
 * answer: one waking up from a low-power state can miss it and then wait for
 * an edge that the held line never makes. Only for a writer that is the
 * line's sole holder, so that no one else's assertion is cut short.
 */
static void kepler_host_ready_repulse(struct kepler_gnss *kp)
{
	unsigned long flags;
	bool pulse;

	spin_lock_irqsave(&kp->irq_lock, flags);
	pulse = kp->host_ready == 1;
	if (pulse)
		gpiod_set_value(kp->ap2gnss, 0);
	spin_unlock_irqrestore(&kp->irq_lock, flags);
	if (!pulse)
		return;

	usleep_range(100, 200);
	spin_lock_irqsave(&kp->irq_lock, flags);
	if (kp->host_ready)
		gpiod_set_value(kp->ap2gnss, 1);
	spin_unlock_irqrestore(&kp->irq_lock, flags);
}

/*
 * The core's read FIFO is finite and kfifo_in() takes what fits, so a short
 * insert is a hole in the middle of a BETP frame -- which user space can only
 * meet by losing the stream's framing.  Say so rather than dropping it
 * quietly.
 */
static void kepler_rx_deliver(struct kepler_gnss *kp, const void *buf,
			      unsigned int len)
{
	int inserted = gnss_insert_raw(kp->gdev, buf, len);
	unsigned int dropped = inserted < 0 ? len : len - inserted;

	if (dropped)
		dev_warn_ratelimited(&kp->spi->dev,
				     "read FIFO full, dropped %u of %u bytes\n",
				     dropped, len);
}

static int kepler_spi_recv(struct kepler_gnss *kp, void *rx, unsigned int len)
{
	struct spi_transfer xfer = {
		.rx_buf		= rx,
		.len		= len,
		.bits_per_word	= KEPLER_BITS_PER_WORD,
	};

	return spi_sync_transfer(kp->spi, &xfer, 1);
}

static int kepler_spi_xfer(struct kepler_gnss *kp, const void *tx, void *rx,
			   unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf		= tx,
		.rx_buf		= rx,
		.len		= len,
		.bits_per_word	= KEPLER_BITS_PER_WORD,
	};

	return spi_sync_transfer(kp->spi, &xfer, 1);
}

static irqreturn_t kepler_irq_hard(int irq, void *data)
{
	struct kepler_gnss *kp = data;

	/* Mask the level line; RX thread / write path re-arms it. */
	kepler_irq_disable_nosync(kp);

	if (atomic_read(&kp->wait_ready)) {
		atomic_set(&kp->wait_ready, 0);
		complete_all(&kp->ready);
		return IRQ_HANDLED;
	}

	if (atomic_read(&kp->rx_active))
		return IRQ_HANDLED;

	return IRQ_WAKE_THREAD;
}

/*
 * Wait for the receiver to say it is ready for the transfer the caller is about
 * to clock.  gnss2ap is a level, so the interrupt is an optimisation and not
 * the signal: it is masked and unmasked from three contexts, and the RX path's
 * handler consumes it, so a wait that only ever slept on the completion loses
 * the handshake every time one of those lands first.  Poll the line as well.
 */
static int kepler_wait_ready(struct kepler_gnss *kp)
{
	unsigned long deadline = jiffies +
				 msecs_to_jiffies(KEPLER_RDY_TIMEOUT_MS);
	unsigned long repulse = jiffies + msecs_to_jiffies(KEPLER_RDY_REPULSE_MS);

	for (;;) {
		/*
		 * The line first, so a receiver that is already asserting it
		 * costs nothing: a level that was high before ap2gnss went up
		 * raises no edge for the handler to report.
		 */
		if (gpiod_get_value(kp->gnss2ap))
			return 0;

		if (wait_for_completion_timeout(&kp->ready,
						msecs_to_jiffies(KEPLER_RDY_POLL_MS)))
			return 0;

		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;

		/* Re-arm in case the line was masked and left that way. */
		kepler_irq_enable(kp);

		if (time_after_eq(jiffies, repulse)) {
			kepler_host_ready_repulse(kp);
			repulse = jiffies + msecs_to_jiffies(KEPLER_RDY_REPULSE_MS);
		}
	}
}

static irqreturn_t kepler_irq_thread(int irq, void *data)
{
	struct kepler_gnss *kp = data;
	unsigned int filled = 0;
	int ret;

	mutex_lock(&kp->bus_lock);
	atomic_set(&kp->rx_active, 1);

	do {
		if (filled == 0) {
			/* Tell the receiver the host is ready to take a burst. */
			kepler_host_ready_get(kp);
			udelay(100);
			kepler_host_ready_put(kp);
		}

		ret = kepler_spi_recv(kp, kp->rx_buf + filled, KEPLER_RX_CHUNK);
		if (ret) {
			dev_err_ratelimited(&kp->spi->dev, "RX failed: %d\n", ret);
			break;
		}
		filled += KEPLER_RX_CHUNK;

		if (filled < KEPLER_RX_FRAME_MAX &&
		    !atomic_read(&kp->tx_pending))
			continue;

		kepler_rx_deliver(kp, kp->rx_buf, filled);
		filled = 0;

		/*
		 * A write wants the bus.  Hand it over here, at a delivery
		 * boundary: everything clocked so far is already in the FIFO,
		 * so the bytes the write clocks in follow it in order.  Then
		 * stay off the bus until the writer is done rather than racing
		 * it for the mutex, or a receiver with a steady stream to
		 * deliver would starve every write.
		 */
		if (atomic_read(&kp->tx_pending)) {
			/*
			 * Mid-burst the receiver is already in a transfer and
			 * takes the write full duplex; it raises no new ready
			 * edge for it, so tell the writer not to wait for one.
			 */
			atomic_set(&kp->rx_handover, 1);
			atomic_set(&kp->rx_active, 0);
			mutex_unlock(&kp->bus_lock);
			/*
			 * Bounded, so that a write path which somehow never
			 * gets to drop tx_pending costs one stalled burst
			 * rather than the receiver's whole stream.  A write
			 * cannot legitimately take longer than its own ready
			 * timeout plus one transfer.
			 */
			if (!wait_event_timeout(kp->tx_done,
						!atomic_read(&kp->tx_pending),
						msecs_to_jiffies(2 * KEPLER_RDY_TIMEOUT_MS)))
				dev_warn_ratelimited(&kp->spi->dev,
						     "write has not released the bus\n");
			mutex_lock(&kp->bus_lock);
			atomic_set(&kp->rx_active, 1);
		}
	} while (gpiod_get_value(kp->gnss2ap));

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

	/*
	 * This does nothing if the receiver already runs, so that it keeps what
	 * it knows about the satellites.
	 */
	if (READ_ONCE(kp->no_answer))
		ret = reset_control_reset(kp->reset);
	else
		ret = reset_control_deassert(kp->reset);
	if (ret)
		return ret;

	WRITE_ONCE(kp->no_answer, false);

	kepler_irq_enable(kp);

	return 0;
}

static void kepler_close(struct gnss_device *gdev)
{
	struct kepler_gnss *kp = gnss_get_drvdata(gdev);

	kepler_irq_disable_sync(kp);
}

static int kepler_write_raw(struct gnss_device *gdev,
			    const unsigned char *buf, size_t count)
{
	struct kepler_gnss *kp = gnss_get_drvdata(gdev);
	unsigned int len;
	void *tx, *rx;
	int ret;

	count = min_t(size_t, count, KEPLER_TX_MAX);
	len = round_up(count, KEPLER_FRAME_ALIGN);

	tx = kzalloc(len, GFP_KERNEL);
	rx = kzalloc(len, GFP_KERNEL);
	if (!tx || !rx) {
		ret = -ENOMEM;
		goto out_free;
	}
	memcpy(tx, buf, count);

	__pm_wakeup_event(kp->ws, KEPLER_WAKE_MS);

	/*
	 * Claim the host-ready line and announce the write before asking for the
	 * bus: the line has to be up for the receiver to answer at all, and
	 * tx_pending is what makes an RX burst already in progress stop at its
	 * next delivery boundary instead of draining to the end.
	 */
	atomic_inc(&kp->tx_pending);
	kepler_host_ready_get(kp);

	mutex_lock(&kp->bus_lock);

	if (atomic_xchg(&kp->rx_handover, 0)) {
		ret = 0;
	} else {
		reinit_completion(&kp->ready);
		atomic_set(&kp->wait_ready, 1);
		kepler_irq_enable(kp);

		ret = kepler_wait_ready(kp);
		atomic_set(&kp->wait_ready, 0);
	}
	if (ret) {
		WRITE_ONCE(kp->no_answer, true);
		dev_err_ratelimited(&kp->spi->dev,
				    "timed out waiting for GNSS ready (ready %d, host-ready %d x%u, irq %s, rx %d, writes %d)\n",
				    gpiod_get_value(kp->gnss2ap), gpiod_get_value(kp->ap2gnss),
				    kp->host_ready, kp->irq_on ? "on" : "off",
				    atomic_read(&kp->rx_active), atomic_read(&kp->tx_pending));
		goto out_unlock;
	}

	ret = kepler_spi_xfer(kp, tx, rx, len);
	if (ret) {
		dev_err(&kp->spi->dev, "TX failed: %d\n", ret);
		goto out_unlock;
	}

	/* Bytes clocked out during the write are an inbound frame. */
	kepler_rx_deliver(kp, rx, len);
	ret = count;

out_unlock:
	mutex_unlock(&kp->bus_lock);
	kepler_host_ready_put(kp);
	if (atomic_dec_and_test(&kp->tx_pending))
		wake_up(&kp->tx_done);
	kepler_irq_enable(kp);
out_free:
	kfree(tx);
	kfree(rx);

	return ret;
}

static const struct gnss_operations kepler_gnss_ops = {
	.open		= kepler_open,
	.close		= kepler_close,
	.write_raw	= kepler_write_raw,
};

static int kepler_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct kepler_gnss *kp;
	struct gnss_device *gdev;
	int ret;

	kp = devm_kzalloc(dev, sizeof(*kp), GFP_KERNEL);
	if (!kp)
		return -ENOMEM;

	kp->spi = spi;
	spin_lock_init(&kp->irq_lock);
	mutex_init(&kp->bus_lock);
	init_waitqueue_head(&kp->tx_done);
	init_completion(&kp->ready);
	atomic_set(&kp->wait_ready, 0);
	atomic_set(&kp->tx_pending, 0);
	atomic_set(&kp->rx_active, 0);

	spi->bits_per_word = KEPLER_BITS_PER_WORD;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup failed\n");

	ret = devm_regulator_bulk_get_enable(dev, KEPLER_NUM_SUPPLIES,
					     kepler_supply_names);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	msleep(KEPLER_SUPPLY_SETTLE_MS);

	kp->gnss2ap = devm_gpiod_get(dev, "gnss2ap", GPIOD_IN);
	if (IS_ERR(kp->gnss2ap))
		return dev_err_probe(dev, PTR_ERR(kp->gnss2ap),
				     "failed to get gnss2ap gpio\n");

	kp->ap2gnss = devm_gpiod_get(dev, "ap2gnss", GPIOD_OUT_LOW);
	if (IS_ERR(kp->ap2gnss))
		return dev_err_probe(dev, PTR_ERR(kp->ap2gnss),
				     "failed to get ap2gnss gpio\n");

	kp->reset = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(kp->reset))
		return dev_err_probe(dev, PTR_ERR(kp->reset),
				     "failed to get reset\n");

	kp->irq = gpiod_to_irq(kp->gnss2ap);
	if (kp->irq < 0)
		return dev_err_probe(dev, kp->irq, "no IRQ for gnss2ap\n");

	kp->ws = wakeup_source_register(dev, "gnss-kepler");
	if (!kp->ws)
		return -ENOMEM;

	/* Start masked; kepler_open() arms it when user space opens the port. */
	ret = devm_request_threaded_irq(dev, kp->irq, kepler_irq_hard,
					kepler_irq_thread,
					IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
					"gnss-kepler", kp);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto err_ws;
	}

	/*
	 * The receiver raises gnss2ap whenever it has something to say, and
	 * once a session runs that is every fix, whether or not anyone reads
	 * it.  Armed as a wakeup for the driver's lifetime, as this used to be,
	 * a level arriving during any system suspend aborted it, so the phone
	 * could not sleep at all with GNSS running.  Hand the line to the PM
	 * core as this device's wake IRQ instead -- armed only around a
	 * suspend, and only if wakeup is enabled -- and leave wakeup off by
	 * default: the receiver holds its data until it is asked for it, and a
	 * position update is not a reason to wake the phone.  Write "enabled"
	 * to power/wakeup to have it do so anyway.
	 */
	device_set_wakeup_capable(dev, true);
	ret = devm_pm_set_wake_irq(dev, kp->irq);
	if (ret) {
		dev_err_probe(dev, ret, "failed to set the wake IRQ\n");
		goto err_ws;
	}

	gdev = gnss_allocate_device(dev);
	if (!gdev) {
		ret = -ENOMEM;
		goto err_ws;
	}
	gdev->ops = &kepler_gnss_ops;
	gdev->type = GNSS_TYPE_NMEA;	/* nominal: BETP transport is proprietary */
	gnss_set_drvdata(gdev, kp);
	kp->gdev = gdev;
	spi_set_drvdata(spi, kp);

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

	kepler_irq_disable_sync(kp);
	gnss_deregister_device(kp->gdev);
	/* No path can be asserting it now that the chardev is gone. */
	gpiod_set_value(kp->ap2gnss, 0);
	gnss_put_device(kp->gdev);
	wakeup_source_unregister(kp->ws);
}

static int kepler_suspend(struct device *dev)
{
	struct kepler_gnss *kp = dev_get_drvdata(dev);

	kp->irq_on_suspend = kp->irq_on;
	kepler_irq_disable_nosync(kp);

	return 0;
}

static int kepler_resume(struct device *dev)
{
	struct kepler_gnss *kp = dev_get_drvdata(dev);

	if (kp->irq_on_suspend)
		kepler_irq_enable(kp);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(kepler_pm_ops, kepler_suspend, kepler_resume);

static const struct of_device_id kepler_of_match[] = {
	{ .compatible = "samsung,kepler" },
	{ }
};
MODULE_DEVICE_TABLE(of, kepler_of_match);

static const struct spi_device_id kepler_spi_id[] = {
	{ "kepler" },
	{ }
};
MODULE_DEVICE_TABLE(spi, kepler_spi_id);

static struct spi_driver kepler_driver = {
	.driver = {
		.name		= "gnss-kepler",
		.of_match_table	= kepler_of_match,
		.pm		= pm_sleep_ptr(&kepler_pm_ops),
	},
	.probe		= kepler_probe,
	.remove		= kepler_remove,
	.id_table	= kepler_spi_id,
};
module_spi_driver(kepler_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Samsung KEPLER SPI GNSS receiver driver");
MODULE_LICENSE("GPL");
