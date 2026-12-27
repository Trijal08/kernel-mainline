// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300 and 5400 power sequencing driver
 *
 * Copyright (C) 2026 Trijal Saha
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pwrseq/provider.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset-controller.h>
#include <linux/spmi.h>
#include <linux/time.h>

#define CLKBUF_WRITE_TRIES	3
#define CLKBUF_SETTLE_US	200
#define CLKBUF_RESET_MS		50

#define MODEM_OFF_MS		30
#define PMIC_OFF_MS		50
#define POWER_ON_STEP_US	(10 * USEC_PER_MSEC)
#define BOOT_ROM_MS		200

struct pwrseq_s5300_pdata {
	const struct reg_sequence *clkbuf_on_seq;
	size_t clkbuf_on_num_regs;
};

struct pwrseq_s5300_ctx {
	const struct pwrseq_s5300_pdata *pdata;
	struct pwrseq_device *pwrseq;
	struct reset_controller_dev rcdev;
	struct device_node *of_node;
	struct regulator *vsys;
	struct gpio_desc *power_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *warm_reset_gpio;
	struct gpio_desc *pmic_reset_gpio;
	struct gpio_desc *dump_gpio;
	struct regmap *clkbuf;
	bool powered;
};

static const struct regmap_config pwrseq_s5300_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x29a,
};

/* Leaves the low power mode of the clock buffer */
static const struct reg_sequence pwrseq_s5400_clkbuf_on_seq[] = {
	REG_SEQ0(0x211, 0x47),
	REG_SEQ0(0x236, 0x0e),
	REG_SEQ0(0x215, 0x7f),
	REG_SEQ0(0x20e, 0x00),
};

/* The low power mode, as the clock buffer always runs from the battery */
static const struct reg_sequence pwrseq_s5300_clkbuf_off_seq[] = {
	REG_SEQ(0x215, 0x0f, USEC_PER_SEC),
	REG_SEQ0(0x20e, 0x04),
	REG_SEQ0(0x240, 0x10),
};

static const struct pwrseq_s5300_pdata pwrseq_s5300_of_data = { };

static const struct pwrseq_s5300_pdata pwrseq_s5400_of_data = {
	.clkbuf_on_seq = pwrseq_s5400_clkbuf_on_seq,
	.clkbuf_on_num_regs = ARRAY_SIZE(pwrseq_s5400_clkbuf_on_seq),
};

static int pwrseq_s5300_clkbuf_write(struct regmap *clkbuf,
				     const struct reg_sequence *reg)
{
	unsigned int tries = CLKBUF_WRITE_TRIES;
	unsigned int val;
	int ret;

	do {
		ret = regmap_write(clkbuf, reg->reg, reg->def);
		if (!ret)
			ret = regmap_read(clkbuf, reg->reg, &val);
		if (!ret && val != reg->def)
			ret = -EIO;
	} while (ret && --tries);

	return ret;
}

/*
 * The running modem uses the bus itself, so only call this while it is in
 * reset. The modem may work even if this fails, so go on in that case.
 */
static void pwrseq_s5300_clkbuf_write_seq(struct pwrseq_s5300_ctx *ctx,
					  const struct reg_sequence *seq,
					  size_t num_regs)
{
	size_t i;
	int ret;

	for (i = 0; i < num_regs; i++) {
		ret = pwrseq_s5300_clkbuf_write(ctx->clkbuf, &seq[i]);
		if (ret)
			dev_warn(regmap_get_device(ctx->clkbuf),
				 "Failed to write register %#x: %d\n",
				 seq[i].reg, ret);

		fsleep(seq[i].delay_us);
	}
}

static void pwrseq_s5300_power_off(struct pwrseq_s5300_ctx *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->warm_reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->power_gpio, 0);
	msleep(MODEM_OFF_MS);
	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
	msleep(PMIC_OFF_MS);
	ctx->powered = false;
}

/* Off and on, as the modem may still be running from before a reboot */
static void pwrseq_s5300_power_cycle(struct pwrseq_s5300_ctx *ctx)
{
	const struct pwrseq_s5300_pdata *pdata = ctx->pdata;

	pwrseq_s5300_power_off(ctx);

	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	fsleep(POWER_ON_STEP_US);
	gpiod_set_value_cansleep(ctx->power_gpio, 1);
	fsleep(POWER_ON_STEP_US);
	pwrseq_s5300_clkbuf_write_seq(ctx, pdata->clkbuf_on_seq,
				      pdata->clkbuf_on_num_regs);
	fsleep(CLKBUF_SETTLE_US);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	fsleep(POWER_ON_STEP_US);
	gpiod_set_value_cansleep(ctx->warm_reset_gpio, 0);
	ctx->powered = true;

	/* The boot ROM needs this long to bring its PCIe link up */
	msleep(BOOT_ROM_MS);
}

static int pwrseq_s5300_vsys_enable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_s5300_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	return regulator_enable(ctx->vsys);
}

static int pwrseq_s5300_vsys_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_s5300_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	return regulator_disable(ctx->vsys);
}

static const struct pwrseq_unit_data pwrseq_s5300_vsys_unit_data = {
	.name = "regulator-enable",
	.enable = pwrseq_s5300_vsys_enable,
	.disable = pwrseq_s5300_vsys_disable,
};

static const struct pwrseq_unit_data *pwrseq_s5300_unit_deps[] = {
	&pwrseq_s5300_vsys_unit_data,
	NULL
};

static int pwrseq_s5300_pcie_enable(struct pwrseq_device *pwrseq)
{
	pwrseq_s5300_power_cycle(pwrseq_device_get_drvdata(pwrseq));

	return 0;
}

static int pwrseq_s5300_pcie_disable(struct pwrseq_device *pwrseq)
{
	pwrseq_s5300_power_off(pwrseq_device_get_drvdata(pwrseq));

	return 0;
}

static const struct pwrseq_unit_data pwrseq_s5300_pcie_unit_data = {
	.name = "pcie-enable",
	.deps = pwrseq_s5300_unit_deps,
	.enable = pwrseq_s5300_pcie_enable,
	.disable = pwrseq_s5300_pcie_disable,
};

static const struct pwrseq_target_data pwrseq_s5300_pcie_target_data = {
	.name = "pcie",
	.unit = &pwrseq_s5300_pcie_unit_data,
};

static const struct pwrseq_target_data *pwrseq_s5300_targets[] = {
	&pwrseq_s5300_pcie_target_data,
	NULL
};

static int pwrseq_s5300_match(struct pwrseq_device *pwrseq, struct device *dev)
{
	struct pwrseq_s5300_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);
	struct device_node *remote __free(device_node) =
		of_graph_get_remote_node(ctx->of_node, -1, -1);

	if (!remote || remote != dev_of_node(dev))
		return PWRSEQ_NO_MATCH;

	return PWRSEQ_MATCH_OK;
}

static int pwrseq_s5300_reset(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	pwrseq_s5300_power_cycle(container_of(rcdev, struct pwrseq_s5300_ctx,
					      rcdev));

	return 0;
}

static int pwrseq_s5300_reset_xlate(struct reset_controller_dev *rcdev,
				    const struct of_phandle_args *reset_spec)
{
	return 0;
}

static const struct reset_control_ops pwrseq_s5300_reset_ops = {
	.reset = pwrseq_s5300_reset,
};

static void pwrseq_s5300_put_regmap(void *data)
{
	struct device *dev = regmap_get_device(data);

	regmap_exit(data);
	put_device(dev);
}

static struct regmap *pwrseq_s5300_get_regmap(struct device *dev,
					      const char *name)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, name, 0);
	struct spmi_device *sdev;
	struct device_link *link;
	struct regmap *regmap;
	int ret;

	if (!np)
		return ERR_PTR(-EINVAL);

	sdev = spmi_find_device_by_of_node(np);
	if (!sdev)
		return ERR_PTR(-EPROBE_DEFER);

	regmap = regmap_init_spmi_ext(sdev, &pwrseq_s5300_regmap_config);
	if (IS_ERR(regmap)) {
		put_device(&sdev->dev);
		return regmap;
	}

	ret = devm_add_action_or_reset(dev, pwrseq_s5300_put_regmap, regmap);
	if (ret)
		return ERR_PTR(ret);

	/* The device has no driver of its own, so depend on that of the bus */
	link = device_link_add(dev, sdev->ctrl->dev.parent,
			       DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!link)
		return ERR_PTR(-EINVAL);

	return regmap;
}

static int pwrseq_s5300_get_gpio(struct device *dev, const char *name,
				 enum gpiod_flags flags,
				 struct gpio_desc **gpio)
{
	*gpio = devm_gpiod_get(dev, name, flags);
	if (IS_ERR(*gpio))
		return dev_err_probe(dev, PTR_ERR(*gpio),
				     "Failed to get the %s GPIO\n", name);

	return 0;
}

static int pwrseq_s5300_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwrseq_s5300_ctx *ctx;
	struct pwrseq_config config;
	int ret;

	ctx = devm_kzalloc_obj(dev, *ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->of_node = dev->of_node;

	ctx->pdata = of_device_get_match_data(dev);
	if (!ctx->pdata)
		return -ENODEV;

	ctx->clkbuf = pwrseq_s5300_get_regmap(dev, "samsung,clock-buffer");
	if (IS_ERR(ctx->clkbuf))
		return dev_err_probe(dev, PTR_ERR(ctx->clkbuf),
				     "Failed to get clock buffer\n");

	ctx->vsys = devm_regulator_get(dev, "vsys");
	if (IS_ERR(ctx->vsys))
		return dev_err_probe(dev, PTR_ERR(ctx->vsys),
				     "Failed to get VSYS\n");

	ret = pwrseq_s5300_get_gpio(dev, "reset", GPIOD_OUT_HIGH,
				    &ctx->reset_gpio);
	if (ret)
		return ret;

	ret = pwrseq_s5300_get_gpio(dev, "warm-reset", GPIOD_OUT_HIGH,
				    &ctx->warm_reset_gpio);
	if (ret)
		return ret;

	ret = pwrseq_s5300_get_gpio(dev, "enable", GPIOD_OUT_LOW,
				    &ctx->power_gpio);
	if (ret)
		return ret;

	ret = pwrseq_s5300_get_gpio(dev, "pmic-reset", GPIOD_OUT_LOW,
				    &ctx->pmic_reset_gpio);
	if (ret)
		return ret;

	/* Never used, but the modem crashes while it boots if this floats */
	ret = pwrseq_s5300_get_gpio(dev, "dump", GPIOD_OUT_LOW,
				    &ctx->dump_gpio);
	if (ret)
		return ret;

	ctx->rcdev.ops = &pwrseq_s5300_reset_ops;
	ctx->rcdev.owner = THIS_MODULE;
	ctx->rcdev.dev = dev;
	ctx->rcdev.of_node = dev->of_node;
	ctx->rcdev.of_xlate = pwrseq_s5300_reset_xlate;
	ctx->rcdev.nr_resets = 1;

	ret = devm_reset_controller_register(dev, &ctx->rcdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register the reset\n");

	memset(&config, 0, sizeof(config));

	config.parent = dev;
	config.owner = THIS_MODULE;
	config.drvdata = ctx;
	config.match = pwrseq_s5300_match;
	config.targets = pwrseq_s5300_targets;

	ctx->pwrseq = devm_pwrseq_device_register(dev, &config);
	if (IS_ERR(ctx->pwrseq))
		return dev_err_probe(dev, PTR_ERR(ctx->pwrseq),
				     "Failed to register power sequencer\n");

	platform_set_drvdata(pdev, ctx);

	return 0;
}

static void pwrseq_s5300_shutdown(struct platform_device *pdev)
{
	struct pwrseq_s5300_ctx *ctx = platform_get_drvdata(pdev);
	const struct reg_sequence *seq = pwrseq_s5300_clkbuf_off_seq;

	if (!ctx->powered)
		return;

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(CLKBUF_RESET_MS);
	pwrseq_s5300_clkbuf_write_seq(ctx, seq,
				      ARRAY_SIZE(pwrseq_s5300_clkbuf_off_seq));
	pwrseq_s5300_power_off(ctx);
}

static const struct of_device_id pwrseq_s5300_of_match[] = {
	{ .compatible = "samsung,s5300-pmu", .data = &pwrseq_s5300_of_data },
	{ .compatible = "samsung,s5400-pmu", .data = &pwrseq_s5400_of_data },
	{ }
};
MODULE_DEVICE_TABLE(of, pwrseq_s5300_of_match);

static struct platform_driver pwrseq_s5300_driver = {
	.driver = {
		.name = "pwrseq-samsung-s5300",
		.of_match_table = pwrseq_s5300_of_match,
	},
	.probe = pwrseq_s5300_probe,
	.shutdown = pwrseq_s5300_shutdown,
};
module_platform_driver(pwrseq_s5300_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Samsung Exynos Modem power sequencing driver");
MODULE_LICENSE("GPL");
