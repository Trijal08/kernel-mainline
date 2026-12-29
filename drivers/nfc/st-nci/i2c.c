// SPDX-License-Identifier: GPL-2.0-only
/*
 * I2C Link Layer for ST NCI NFC controller familly based Driver
 * Copyright (C) 2014-2015 STMicroelectronics SAS. All rights reserved.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/i2c.h>
#include <linux/clk.h>
#include <linux/gpio/consumer.h>
#include <linux/acpi.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/nfc.h>
#include <linux/of.h>
#include <net/nfc/nci_core.h>

#include "st-nci.h"

#define DRIVER_DESC "NCI NFC driver for ST_NCI"

/* ndlc header */
#define ST_NCI_FRAME_HEADROOM 1
#define ST_NCI_FRAME_TAILROOM 0

#define ST_NCI_I2C_MIN_SIZE 4   /* PCB(1) + NCI Packet header(3) */
#define ST_NCI_I2C_MAX_SIZE 250 /* req 4.2.1 */

#define ST_NCI_DRIVER_NAME "st_nci"
#define ST_NCI_I2C_DRIVER_NAME "st_nci_i2c"

/*
 * The ST54L is an NCI-2.0 part that speaks raw NCI over I2C rather than the
 * NDLC link layer the ST21NFCB family uses.  Selecting it also enables the
 * ST54L reset and init quirks (see st_nci_i2c_enable() and st_nci_init()).
 */
struct st_nci_i2c_of_data {
	bool raw_nci;
};

struct st_nci_i2c_phy {
	struct i2c_client *i2c_dev;
	struct llt_ndlc *ndlc;

	/*
	 * Serialises enable and disable: they run from the NCI core and from
	 * the interrupt thread (a frame arriving after power-down), and the
	 * interrupt depth and clock count must stay balanced whatever the order.
	 */
	struct mutex power_lock;
	bool irq_active;
	bool clk_enabled;
	/* The NFC device has to be up again after hibernation */
	bool reopen;
	bool raw_nci;

	struct gpio_desc *gpiod_reset;

	/*
	 * Optional RF reference clock.  On the ST54L the controller cannot
	 * energise its RF field without it: digital NCI works but every RF
	 * discovery cycle fails with CORE_GENERIC_ERROR 0xe6.  How the clock
	 * is gated is a platform detail hidden behind the clock provider.
	 */
	struct clk *rf_clk;

	struct st_nci_se_status se_status;
};

static int st_nci_i2c_enable(void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;
	int r;

	guard(mutex)(&phy->power_lock);

	/* Enable the RF reference clock, if the platform gates one */
	if (!phy->clk_enabled) {
		r = clk_prepare_enable(phy->rf_clk);
		if (r)
			return r;
		phy->clk_enabled = true;
	}

	if (phy->raw_nci) {
		/*
		 * The ST54L powers up in "Quick boot" mode; a single reset
		 * pulse leaves it there and it never answers NCI.  A double
		 * reset pulse (low 20ms / high 10ms / low 20ms / high) exits
		 * Quick boot into full NFC mode.
		 */
		gpiod_set_value(phy->gpiod_reset, 0);
		msleep(20);
		gpiod_set_value(phy->gpiod_reset, 1);
		usleep_range(10000, 11000);
		gpiod_set_value(phy->gpiod_reset, 0);
		msleep(20);
		gpiod_set_value(phy->gpiod_reset, 1);
		usleep_range(80000, 85000);
	} else {
		gpiod_set_value(phy->gpiod_reset, 0);
		usleep_range(10000, 15000);
		gpiod_set_value(phy->gpiod_reset, 1);
		usleep_range(80000, 85000);
	}

	if (!phy->irq_active) {
		enable_irq(phy->i2c_dev->irq);
		phy->irq_active = true;
	}

	return 0;
}

static void __st_nci_i2c_disable_locked(struct st_nci_i2c_phy *phy,
					bool from_irq)
{
	lockdep_assert_held(&phy->power_lock);

	if (phy->irq_active) {
		/*
		 * Wait out a read still in flight, so it cannot overlap the
		 * next reset -- except from the interrupt's own thread, which
		 * cannot wait for itself.
		 */
		if (from_irq)
			disable_irq_nosync(phy->i2c_dev->irq);
		else
			disable_irq(phy->i2c_dev->irq);
		phy->irq_active = false;
	}

	if (phy->clk_enabled) {
		clk_disable_unprepare(phy->rf_clk);
		phy->clk_enabled = false;
	}
}

static void st_nci_i2c_disable(void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;

	guard(mutex)(&phy->power_lock);
	__st_nci_i2c_disable_locked(phy, false);
}

/*
 * Writing a frame must not return the number of written bytes.
 * It must return either zero for success, or <0 for error.
 * In addition, it must not alter the skb
 */
static int st_nci_i2c_write(void *phy_id, struct sk_buff *skb)
{
	int r;
	struct st_nci_i2c_phy *phy = phy_id;
	struct i2c_client *client = phy->i2c_dev;

	if (phy->ndlc->hard_fault != 0)
		return phy->ndlc->hard_fault;

	r = i2c_master_send(client, skb->data, skb->len);
	if (r < 0) {  /* Retry, chip was in standby */
		usleep_range(1000, 4000);
		r = i2c_master_send(client, skb->data, skb->len);
	}

	if (r >= 0) {
		if (r != skb->len)
			r = -EREMOTEIO;
		else
			r = 0;
	}

	return r;
}

/*
 * Reads an ndlc frame and returns it in a newly allocated sk_buff.
 * returns:
 * 0 : if received frame is complete
 * -EREMOTEIO : i2c read error (fatal)
 * -EBADMSG : frame was incorrect and discarded
 * -ENOMEM : cannot allocate skb, frame dropped
 */
static int st_nci_i2c_read(struct st_nci_i2c_phy *phy,
				 struct sk_buff **skb)
{
	int r;
	u8 len;
	u8 buf[ST_NCI_I2C_MAX_SIZE];
	struct i2c_client *client = phy->i2c_dev;

	if (phy->ndlc->raw_nci) {
		int idle;

		/*
		 * Raw NCI (ST54L): 3-byte NCI header (MT/GID, OID, PLEN) with
		 * a 1-byte payload length at offset 2, no PCB byte.  The chip
		 * may prefix the header with 0x7e idle bytes; skip them.
		 */
		r = i2c_master_recv(client, buf, 3);
		if (r < 0) {  /* Retry, chip was in standby */
			usleep_range(1000, 4000);
			r = i2c_master_recv(client, buf, 3);
		}
		if (r != 3)
			return -EREMOTEIO;

		for (idle = 0; idle < 3 && buf[idle] == 0x7e; idle++)
			;
		if (idle == 3)		/* all idle: no frame to deliver */
			return -EBADMSG;
		if (idle > 0) {
			memmove(buf, buf + idle, 3 - idle);
			r = i2c_master_recv(client, buf + 3 - idle, idle);
			if (r != idle)
				return -EREMOTEIO;
		}

		len = buf[2];
		if (len > ST_NCI_I2C_MAX_SIZE - 3) {
			nfc_err(&client->dev, "invalid frame len\n");
			return -EBADMSG;
		}

		*skb = alloc_skb(3 + len, GFP_KERNEL);
		if (*skb == NULL)
			return -ENOMEM;

		skb_put_data(*skb, buf, 3);
		if (!len)
			return 0;

		r = i2c_master_recv(client, buf, len);
		if (r != len) {
			kfree_skb(*skb);
			return -EREMOTEIO;
		}
		skb_put_data(*skb, buf, len);
		return 0;
	}

	r = i2c_master_recv(client, buf, ST_NCI_I2C_MIN_SIZE);
	if (r < 0) {  /* Retry, chip was in standby */
		usleep_range(1000, 4000);
		r = i2c_master_recv(client, buf, ST_NCI_I2C_MIN_SIZE);
	}

	if (r != ST_NCI_I2C_MIN_SIZE)
		return -EREMOTEIO;

	len = be16_to_cpu(*(__be16 *) (buf + 2));
	if (len > ST_NCI_I2C_MAX_SIZE) {
		nfc_err(&client->dev, "invalid frame len\n");
		return -EBADMSG;
	}

	*skb = alloc_skb(ST_NCI_I2C_MIN_SIZE + len, GFP_KERNEL);
	if (*skb == NULL)
		return -ENOMEM;

	skb_reserve(*skb, ST_NCI_I2C_MIN_SIZE);
	skb_put(*skb, ST_NCI_I2C_MIN_SIZE);
	memcpy((*skb)->data, buf, ST_NCI_I2C_MIN_SIZE);

	if (!len)
		return 0;

	r = i2c_master_recv(client, buf, len);
	if (r != len) {
		kfree_skb(*skb);
		return -EREMOTEIO;
	}

	skb_put(*skb, len);
	memcpy((*skb)->data + ST_NCI_I2C_MIN_SIZE, buf, len);

	return 0;
}

/*
 * Reads an ndlc frame from the chip.
 *
 * On ST_NCI, IRQ goes in idle state when read starts.
 */
static irqreturn_t st_nci_irq_thread_fn(int irq, void *phy_id)
{
	struct st_nci_i2c_phy *phy = phy_id;
	struct sk_buff *skb = NULL;
	int r;

	if (!phy || !phy->ndlc || irq != phy->i2c_dev->irq) {
		WARN_ON_ONCE(1);
		return IRQ_NONE;
	}

	if (phy->ndlc->hard_fault)
		return IRQ_HANDLED;

	if (!phy->ndlc->powered) {
		/*
		 * A frame after power-down.  If the lock is taken, a disable
		 * is already under way and will mask this interrupt before it
		 * waits for this thread, so there is nothing left to do.
		 */
		if (mutex_trylock(&phy->power_lock)) {
			__st_nci_i2c_disable_locked(phy, true);
			mutex_unlock(&phy->power_lock);
		}
		return IRQ_HANDLED;
	}

	r = st_nci_i2c_read(phy, &skb);
	if (r == -EREMOTEIO || r == -ENOMEM || r == -EBADMSG)
		return IRQ_HANDLED;

	ndlc_recv(phy->ndlc, skb);

	return IRQ_HANDLED;
}

static const struct nfc_phy_ops i2c_phy_ops = {
	.write = st_nci_i2c_write,
	.enable = st_nci_i2c_enable,
	.disable = st_nci_i2c_disable,
};

static const struct acpi_gpio_params reset_gpios = { 1, 0, false };

static const struct acpi_gpio_mapping acpi_st_nci_gpios[] = {
	{ "reset-gpios", &reset_gpios, 1 },
	{},
};

static int st_nci_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct st_nci_i2c_of_data *of_data;
	struct st_nci_i2c_phy *phy;
	int r;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		nfc_err(&client->dev, "Need I2C_FUNC_I2C\n");
		return -ENODEV;
	}

	phy = devm_kzalloc_obj(dev, struct st_nci_i2c_phy);
	if (!phy)
		return -ENOMEM;

	r = devm_mutex_init(dev, &phy->power_lock);
	if (r)
		return r;

	phy->i2c_dev = client;

	i2c_set_clientdata(client, phy);

	r = devm_acpi_dev_add_driver_gpios(dev, acpi_st_nci_gpios);
	if (r)
		dev_dbg(dev, "Unable to add GPIO mapping table\n");

	/* Get RESET GPIO */
	phy->gpiod_reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(phy->gpiod_reset)) {
		nfc_err(dev, "Unable to get RESET GPIO\n");
		return -ENODEV;
	}

	/* Optional RF reference clock (gated by the platform on the ST54L). */
	phy->rf_clk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(phy->rf_clk))
		return dev_err_probe(dev, PTR_ERR(phy->rf_clk),
				     "Unable to get RF clock\n");

	of_data = device_get_match_data(dev);
	phy->raw_nci = of_data && of_data->raw_nci;

	phy->se_status.is_ese_present =
				device_property_read_bool(dev, "ese-present");
	phy->se_status.is_uicc_present =
				device_property_read_bool(dev, "uicc-present");

	r = ndlc_probe(phy, &i2c_phy_ops, &client->dev,
			ST_NCI_FRAME_HEADROOM, ST_NCI_FRAME_TAILROOM,
			&phy->ndlc, &phy->se_status, phy->raw_nci);
	if (r < 0) {
		nfc_err(&client->dev, "Unable to register ndlc layer\n");
		return r;
	}

	phy->irq_active = true;
	r = devm_request_threaded_irq(&client->dev, client->irq, NULL,
				st_nci_irq_thread_fn,
				IRQF_ONESHOT,
				ST_NCI_DRIVER_NAME, phy);
	if (r < 0)
		nfc_err(&client->dev, "Unable to register IRQ handler\n");

	return r;
}

static void st_nci_i2c_remove(struct i2c_client *client)
{
	struct st_nci_i2c_phy *phy = i2c_get_clientdata(client);

	ndlc_remove(phy->ndlc);
}

static int st_nci_i2c_freeze(struct device *dev)
{
	struct st_nci_i2c_phy *phy = dev_get_drvdata(dev);
	struct nfc_dev *nfc_dev = phy->ndlc->ndev->nfc_dev;

	guard(device)(&nfc_dev->dev);

	phy->reopen = nfc_dev->dev_up;
	if (phy->reopen)
		nfc_dev->ops->dev_down(nfc_dev);

	return 0;
}

static int st_nci_i2c_thaw(struct device *dev)
{
	struct st_nci_i2c_phy *phy = dev_get_drvdata(dev);
	struct nfc_dev *nfc_dev = phy->ndlc->ndev->nfc_dev;
	int ret;

	if (!phy->reopen)
		return 0;

	scoped_guard(device, &nfc_dev->dev) {
		ret = nfc_dev->ops->dev_up(nfc_dev);
		nfc_dev->dev_up = !ret;
	}

	/* The controller has no targets and does not poll any more */
	if (nfc_dev->active_target)
		nfc_target_lost(nfc_dev, nfc_dev->active_target->idx);
	if (nfc_dev->polling)
		nfc_driver_failure(nfc_dev, -EIO);

	return ret;
}

static const struct dev_pm_ops st_nci_i2c_pm_ops = {
	.freeze = pm_sleep_ptr(st_nci_i2c_freeze),
	.thaw = pm_sleep_ptr(st_nci_i2c_thaw),
	.poweroff = pm_sleep_ptr(st_nci_i2c_freeze),
	.restore = pm_sleep_ptr(st_nci_i2c_thaw),
};

static const struct i2c_device_id st_nci_i2c_id_table[] = {
	{ .name = ST_NCI_DRIVER_NAME },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st_nci_i2c_id_table);

static const struct acpi_device_id st_nci_i2c_acpi_match[] = {
	{ .id = "SMO2101" },
	{ .id = "SMO2102" },
	{ }
};
MODULE_DEVICE_TABLE(acpi, st_nci_i2c_acpi_match);

static const struct st_nci_i2c_of_data st_nci_i2c_ndlc = { .raw_nci = false };
static const struct st_nci_i2c_of_data st_nci_i2c_st54l = { .raw_nci = true };

static const struct of_device_id of_st_nci_i2c_match[] = {
	{ .compatible = "st,st21nfcb-i2c", .data = &st_nci_i2c_ndlc },
	{ .compatible = "st,st21nfcb_i2c", .data = &st_nci_i2c_ndlc },
	{ .compatible = "st,st21nfcc-i2c", .data = &st_nci_i2c_ndlc },
	{ .compatible = "st,st54l-i2c",    .data = &st_nci_i2c_st54l },
	{ }
};
MODULE_DEVICE_TABLE(of, of_st_nci_i2c_match);

static struct i2c_driver st_nci_i2c_driver = {
	.driver = {
		.pm = pm_ptr(&st_nci_i2c_pm_ops),
		.name = ST_NCI_I2C_DRIVER_NAME,
		.of_match_table = of_match_ptr(of_st_nci_i2c_match),
		.acpi_match_table = ACPI_PTR(st_nci_i2c_acpi_match),
	},
	.probe = st_nci_i2c_probe,
	.id_table = st_nci_i2c_id_table,
	.remove = st_nci_i2c_remove,
};
module_i2c_driver(st_nci_i2c_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION(DRIVER_DESC);
