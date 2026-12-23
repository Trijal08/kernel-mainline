// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Electro-Mechanics SEM1215SA lens focus driver
 *
 * The SEM1215SA is an OIS and autofocus controller for folded camera modules,
 * running its own firmware. This driver exposes the autofocus half: the lens
 * moves to a 14-bit target position, which the controller servos to.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define SEM1215_REG_STATUS		0x0001	/* read raw: polled while it wakes */
#define SEM1215_STATUS_IDLE		1
#define SEM1215_REG_STANDBY		0x0014	/* written raw: retried while it boots */
#define SEM1215_STANDBY_OFF		0
#define SEM1215_REG_AF_CTRL		CCI_REG8(0x0200)
#define SEM1215_AF_CTRL_ON		BIT(0)
#define SEM1215_REG_AF_TARGET		CCI_REG16_LE(0x0204)

#define SEM1215_POS_MAX			16383

/* The firmware answers on I2C a few milliseconds after reset */
#define SEM1215_BOOT_POLL_US		1000
#define SEM1215_BOOT_TIMEOUT_US		50000
/* It then takes this long to leave standby, and may refuse accesses meanwhile */
#define SEM1215_WAKE_US			10000

static const char * const sem1215_supply_names[] = {
	"vio",
	"vdd",
	"vm",
};

struct sem1215 {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sem1215_supply_names)];
};

static inline struct sem1215 *to_sem1215(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sem1215, sd);
}

static int sem1215_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sem1215 *sem = container_of(ctrl->handler, struct sem1215, ctrls);

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	return cci_write(sem->regmap, SEM1215_REG_AF_TARGET, ctrl->val, NULL);
}

static const struct v4l2_ctrl_ops sem1215_ctrl_ops = {
	.s_ctrl = sem1215_set_ctrl,
};

static int sem1215_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int sem1215_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops sem1215_internal_ops = {
	.open = sem1215_open,
	.close = sem1215_close,
};

static const struct v4l2_subdev_ops sem1215_ops = { };

static int sem1215_power_off(struct device *dev)
{
	struct sem1215 *sem = to_sem1215(dev_get_drvdata(dev));

	cci_write(sem->regmap, SEM1215_REG_AF_CTRL, 0, NULL);
	gpiod_set_value_cansleep(sem->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(sem->supplies), sem->supplies);

	return 0;
}

static int sem1215_power_on(struct device *dev)
{
	struct sem1215 *sem = to_sem1215(dev_get_drvdata(dev));
	unsigned int status = 0;
	int ret, err;

	ret = regulator_bulk_enable(ARRAY_SIZE(sem->supplies), sem->supplies);
	if (ret)
		return ret;

	fsleep(1000);
	gpiod_set_value_cansleep(sem->reset_gpio, 0);

	/*
	 * Go through the regmap rather than the CCI helpers, which log every
	 * failure: until its firmware is up the controller does not answer.
	 */
	ret = read_poll_timeout(regmap_write, err, !err, SEM1215_BOOT_POLL_US,
				SEM1215_BOOT_TIMEOUT_US, false, sem->regmap,
				SEM1215_REG_STANDBY, SEM1215_STANDBY_OFF);
	if (ret) {
		dev_err(dev, "no answer after reset: %d\n", err);
		goto err_off;
	}

	fsleep(SEM1215_WAKE_US);
	ret = read_poll_timeout(regmap_read, err,
				!err && status == SEM1215_STATUS_IDLE,
				SEM1215_BOOT_POLL_US, SEM1215_BOOT_TIMEOUT_US,
				false, sem->regmap, SEM1215_REG_STATUS,
				&status);
	if (ret) {
		dev_err(dev, "stuck in standby: %d\n", err);
		goto err_off;
	}

	ret = cci_write(sem->regmap, SEM1215_REG_AF_CTRL, SEM1215_AF_CTRL_ON,
			NULL);
	if (ret)
		goto err_off;

	ret = __v4l2_ctrl_handler_setup(&sem->ctrls);
	if (ret)
		goto err_off;

	return 0;

err_off:
	gpiod_set_value_cansleep(sem->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(sem->supplies), sem->supplies);
	return ret;
}

static int sem1215_init_controls(struct sem1215 *sem)
{
	struct v4l2_ctrl_handler *hdl = &sem->ctrls;

	v4l2_ctrl_handler_init(hdl, 1);
	v4l2_ctrl_new_std(hdl, &sem1215_ctrl_ops, V4L2_CID_FOCUS_ABSOLUTE,
			  0, SEM1215_POS_MAX, 1, 0);
	if (hdl->error)
		return hdl->error;

	sem->sd.ctrl_handler = hdl;

	return 0;
}

static int sem1215_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sem1215 *sem;
	unsigned int i;
	int ret;

	sem = devm_kzalloc_obj(dev, *sem);
	if (!sem)
		return -ENOMEM;

	sem->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sem->regmap))
		return dev_err_probe(dev, PTR_ERR(sem->regmap),
				     "failed to initialize CCI\n");

	sem->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sem->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sem->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(sem1215_supply_names); i++)
		sem->supplies[i].supply = sem1215_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sem->supplies),
				      sem->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	v4l2_i2c_subdev_init(&sem->sd, client, &sem1215_ops);
	sem->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sem->sd.internal_ops = &sem1215_internal_ops;
	sem->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = sem1215_init_controls(sem);
	if (ret)
		goto err_cleanup;

	ret = media_entity_pads_init(&sem->sd.entity, 0, NULL);
	if (ret)
		goto err_cleanup;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&sem->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
err_cleanup:
	v4l2_ctrl_handler_free(&sem->ctrls);
	media_entity_cleanup(&sem->sd.entity);

	return ret;
}

static void sem1215_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sem1215 *sem = to_sem1215(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&sem->ctrls);
	media_entity_cleanup(&sd->entity);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sem1215_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sem1215_pm_ops, sem1215_power_off,
				 sem1215_power_on, NULL);

static const struct of_device_id sem1215_of_match[] = {
	{ .compatible = "samsung,sem1215sa" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sem1215_of_match);

static struct i2c_driver sem1215_i2c_driver = {
	.driver = {
		.name = "sem1215",
		.pm = pm_ptr(&sem1215_pm_ops),
		.of_match_table = sem1215_of_match,
	},
	.probe = sem1215_probe,
	.remove = sem1215_remove,
};
module_i2c_driver(sem1215_i2c_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Samsung Electro-Mechanics SEM1215SA lens focus driver");
MODULE_LICENSE("GPL");
