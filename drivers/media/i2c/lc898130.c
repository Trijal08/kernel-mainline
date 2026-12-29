// SPDX-License-Identifier: GPL-2.0
/*
 * onsemi LC898130 optical image stabilisation driver
 *
 * The LC898130 runs the OIS of a camera module from its own program: it
 * reads the module's gyro and hall sensors and servos the lens on its
 * actuator supply. It needs nothing from the host but power and a command
 * to stabilise.
 *
 * The camera sensor driver powers the module, and with it the controller's
 * analogue supply. Follow that supply: when it comes up, power the actuator,
 * wait for the controller and start stabilisation; when it goes down, power
 * the actuator off again. Until the actuator is powered the lens rests
 * wherever it falls; once it is, the servo holds it centred.
 */

#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define LC898130_REG_OIS_ENABLE		0xf012
#define LC898130_REG_OIS_MODE		0xf01c
#define LC898130_REG_STATUS		0xf100

/* The program answers within milliseconds of its supplies coming up */
#define LC898130_READY_POLL_US		1000
#define LC898130_READY_TIMEOUT_US	100000

/* Let a supply that toggles settle before following it */
#define LC898130_SETTLE_MS		20

struct lc898130 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *avdd;
	struct regulator *iovdd;
	struct regulator *vm;
	struct notifier_block nb;
	struct delayed_work work;
	/* Serialises following the supply against removal */
	struct mutex lock;
	bool running;
	atomic_t lost_power;
};

static int lc898130_wait_ready(struct lc898130 *ois)
{
	unsigned int status;
	int ret;

	/* Reads fail until the program runs; then it reports busy until idle */
	return read_poll_timeout(regmap_read, ret, !ret && !status,
				 LC898130_READY_POLL_US,
				 LC898130_READY_TIMEOUT_US, false,
				 ois->regmap, LC898130_REG_STATUS, &status);
}

static int lc898130_start(struct lc898130 *ois)
{
	int ret;

	ret = regulator_enable(ois->iovdd);
	if (ret)
		return ret;

	ret = regulator_enable(ois->vm);
	if (ret)
		goto err_iovdd;

	ret = lc898130_wait_ready(ois);
	if (ret)
		goto err_vm;

	ret = regmap_write(ois->regmap, LC898130_REG_OIS_ENABLE, 1);
	if (ret)
		goto err_vm;

	ret = lc898130_wait_ready(ois);
	if (ret)
		goto err_vm;

	ret = regmap_write(ois->regmap, LC898130_REG_OIS_MODE, 1);
	if (ret)
		goto err_vm;

	return 0;

err_vm:
	regulator_disable(ois->vm);
err_iovdd:
	regulator_disable(ois->iovdd);
	return ret;
}

static void lc898130_stop(struct lc898130 *ois)
{
	regulator_disable(ois->vm);
	regulator_disable(ois->iovdd);
}

static void lc898130_follow(struct work_struct *work)
{
	struct lc898130 *ois = container_of(to_delayed_work(work),
					    struct lc898130, work);
	bool powered;
	int ret;

	guard(mutex)(&ois->lock);

	/* It may be back already, but the controller has forgotten everything */
	if (atomic_xchg(&ois->lost_power, 0) && ois->running) {
		lc898130_stop(ois);
		ois->running = false;
	}

	powered = regulator_is_enabled(ois->avdd) > 0;

	if (powered == ois->running)
		return;

	if (!powered) {
		lc898130_stop(ois);
		ois->running = false;
		return;
	}

	ret = lc898130_start(ois);
	if (ret) {
		dev_err(ois->dev, "failed to start stabilisation: %d\n", ret);
		return;
	}

	ois->running = true;
}

static int lc898130_notify(struct notifier_block *nb, unsigned long event,
			   void *data)
{
	struct lc898130 *ois = container_of(nb, struct lc898130, nb);

	if (event & REGULATOR_EVENT_DISABLE)
		atomic_set(&ois->lost_power, 1);

	if (event & (REGULATOR_EVENT_ENABLE | REGULATOR_EVENT_DISABLE))
		mod_delayed_work(system_freezable_wq, &ois->work,
				 msecs_to_jiffies(LC898130_SETTLE_MS));

	return NOTIFY_OK;
}

/*
 * The work is frozen when the sensor turns the module off for system sleep, so
 * let go of the other supplies here.  The work starts it again afterwards.
 */
static int lc898130_suspend_late(struct device *dev)
{
	struct lc898130 *ois = dev_get_drvdata(dev);

	guard(mutex)(&ois->lock);

	if (ois->running && regulator_is_enabled(ois->avdd) <= 0) {
		lc898130_stop(ois);
		ois->running = false;
	}

	return 0;
}

static const struct dev_pm_ops lc898130_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(lc898130_suspend_late, NULL)
};

static const struct regmap_config lc898130_regmap_config = {
	.reg_bits = 16,
	.val_bits = 32,
	.max_register = 0xffff,
};

static int lc898130_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898130 *ois;
	int ret;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;

	ois->dev = dev;
	i2c_set_clientdata(client, ois);

	ret = devm_mutex_init(dev, &ois->lock);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&ois->work, lc898130_follow);

	ois->regmap = devm_regmap_init_i2c(client, &lc898130_regmap_config);
	if (IS_ERR(ois->regmap))
		return dev_err_probe(dev, PTR_ERR(ois->regmap),
				     "failed to init regmap\n");

	ois->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ois->avdd))
		return dev_err_probe(dev, PTR_ERR(ois->avdd),
				     "failed to get avdd supply\n");

	ois->iovdd = devm_regulator_get(dev, "iovdd");
	if (IS_ERR(ois->iovdd))
		return dev_err_probe(dev, PTR_ERR(ois->iovdd),
				     "failed to get iovdd supply\n");

	ois->vm = devm_regulator_get(dev, "vm");
	if (IS_ERR(ois->vm))
		return dev_err_probe(dev, PTR_ERR(ois->vm),
				     "failed to get vm supply\n");

	ois->nb.notifier_call = lc898130_notify;
	ret = devm_regulator_register_notifier(ois->avdd, &ois->nb);
	if (ret)
		return dev_err_probe(dev, ret, "failed to follow avdd\n");

	/* The module may be powered already */
	mod_delayed_work(system_freezable_wq, &ois->work, 0);

	return 0;
}

static void lc898130_remove(struct i2c_client *client)
{
	struct lc898130 *ois = i2c_get_clientdata(client);

	devm_regulator_unregister_notifier(ois->avdd, &ois->nb);
	cancel_delayed_work_sync(&ois->work);

	guard(mutex)(&ois->lock);
	if (ois->running)
		lc898130_stop(ois);
}

static const struct of_device_id lc898130_of_table[] = {
	{ .compatible = "onnn,lc898130" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lc898130_of_table);

static struct i2c_driver lc898130_i2c_driver = {
	.driver = {
		.name = "lc898130",
		.of_match_table = lc898130_of_table,
		.pm = pm_sleep_ptr(&lc898130_pm_ops),
	},
	.probe = lc898130_probe,
	.remove = lc898130_remove,
};
module_i2c_driver(lc898130_i2c_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("onsemi LC898130 optical image stabilisation driver");
MODULE_LICENSE("GPL");
