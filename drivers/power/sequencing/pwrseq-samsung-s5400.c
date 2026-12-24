// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5400 power sequencing driver
 *
 * Copyright (c) 2026 Trijal Saha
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

struct pwrseq_s5400_ctx {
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
};

static const struct regmap_config pwrseq_s5400_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
};

/* Keep the reference clock running when the modem sleeps */
static const struct reg_sequence pwrseq_s5400_clkbuf_seq[] = {
	{ .reg = 0x211, .def = 0x47 },
	{ .reg = 0x236, .def = 0x0e },
	{ .reg = 0x215, .def = 0x7f },
	{ .reg = 0x20e, .def = 0x00 },
};

static int pwrseq_s5400_clkbuf_init(struct pwrseq_s5400_ctx *ctx)
{
	return regmap_multi_reg_write(ctx->clkbuf, pwrseq_s5400_clkbuf_seq,
				      ARRAY_SIZE(pwrseq_s5400_clkbuf_seq));
}

static void pwrseq_s5400_power_off(struct pwrseq_s5400_ctx *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->warm_reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->power_gpio, 0);
	msleep(30);
	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
	msleep(50);
}

/* Off and on, as the modem may still be running from before a reboot */
static int pwrseq_s5400_power_cycle(struct pwrseq_s5400_ctx *ctx)
{
	int ret;

	pwrseq_s5400_power_off(ctx);

	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	fsleep(10 * USEC_PER_MSEC);
	gpiod_set_value_cansleep(ctx->power_gpio, 1);
	fsleep(10 * USEC_PER_MSEC);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	fsleep(10 * USEC_PER_MSEC);
	ret = pwrseq_s5400_clkbuf_init(ctx);
	if (ret) {
		/* Not with its power on and half of its resets released */
		pwrseq_s5400_power_off(ctx);
		return ret;
	}
	gpiod_set_value_cansleep(ctx->warm_reset_gpio, 0);

	/* The boot ROM needs this long to bring its PCIe link up */
	msleep(200);

	return 0;
}

static int pwrseq_s5400_vsys_enable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_s5400_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	return regulator_enable(ctx->vsys);
}

static int pwrseq_s5400_vsys_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_s5400_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);

	return regulator_disable(ctx->vsys);
}

static const struct pwrseq_unit_data pwrseq_s5400_vsys_unit_data = {
	.name = "regulator-enable",
	.enable = pwrseq_s5400_vsys_enable,
	.disable = pwrseq_s5400_vsys_disable,
};

static const struct pwrseq_unit_data *pwrseq_s5400_unit_deps[] = {
	&pwrseq_s5400_vsys_unit_data,
	NULL
};

static int pwrseq_s5400_pcie_enable(struct pwrseq_device *pwrseq)
{
	return pwrseq_s5400_power_cycle(pwrseq_device_get_drvdata(pwrseq));
}

static int pwrseq_s5400_pcie_disable(struct pwrseq_device *pwrseq)
{
	pwrseq_s5400_power_off(pwrseq_device_get_drvdata(pwrseq));

	return 0;
}

static const struct pwrseq_unit_data pwrseq_s5400_pcie_unit_data = {
	.name = "pcie-enable",
	.deps = pwrseq_s5400_unit_deps,
	.enable = pwrseq_s5400_pcie_enable,
	.disable = pwrseq_s5400_pcie_disable,
};

static const struct pwrseq_target_data pwrseq_s5400_pcie_target_data = {
	.name = "pcie",
	.unit = &pwrseq_s5400_pcie_unit_data,
};

static const struct pwrseq_target_data *pwrseq_s5400_targets[] = {
	&pwrseq_s5400_pcie_target_data,
	NULL
};

static int pwrseq_s5400_match(struct pwrseq_device *pwrseq, struct device *dev)
{
	struct pwrseq_s5400_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);
	struct device_node *remote __free(device_node) =
		of_graph_get_remote_node(ctx->of_node, -1, -1);

	if (!remote || remote != dev_of_node(dev))
		return PWRSEQ_NO_MATCH;

	return PWRSEQ_MATCH_OK;
}

static int pwrseq_s5400_reset(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	return pwrseq_s5400_power_cycle(container_of(rcdev,
						     struct pwrseq_s5400_ctx,
						     rcdev));
}

static int pwrseq_s5400_reset_xlate(struct reset_controller_dev *rcdev,
				    const struct of_phandle_args *reset_spec)
{
	return 0;
}

static const struct reset_control_ops pwrseq_s5400_reset_ops = {
	.reset = pwrseq_s5400_reset,
};

static struct regmap *pwrseq_s5400_get_regmap(struct device *dev,
					      const char *name)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, name, 0);
	struct spmi_device *sdev;
	struct regmap *regmap;

	if (!np)
		return ERR_PTR(-EINVAL);

	sdev = spmi_find_device_by_of_node(np);
	if (!sdev)
		return ERR_PTR(-EPROBE_DEFER);

	regmap = devm_regmap_init_spmi_ext(sdev, &pwrseq_s5400_regmap_config);
	put_device(&sdev->dev);

	return regmap;
}

static int pwrseq_s5400_get_gpio(struct device *dev, const char *name,
				 enum gpiod_flags flags,
				 struct gpio_desc **gpio)
{
	*gpio = devm_gpiod_get(dev, name, flags);
	if (IS_ERR(*gpio))
		return dev_err_probe(dev, PTR_ERR(*gpio),
				     "Failed to get the %s GPIO\n", name);

	return 0;
}

static int pwrseq_s5400_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwrseq_s5400_ctx *ctx;
	struct pwrseq_config config;
	int ret;

	ctx = devm_kzalloc_obj(dev, *ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->of_node = dev->of_node;

	ctx->clkbuf = pwrseq_s5400_get_regmap(dev, "samsung,clock-buffer");
	if (IS_ERR(ctx->clkbuf))
		return dev_err_probe(dev, PTR_ERR(ctx->clkbuf),
				     "Failed to get the clock buffer\n");

	ctx->vsys = devm_regulator_get(dev, "vsys");
	if (IS_ERR(ctx->vsys))
		return dev_err_probe(dev, PTR_ERR(ctx->vsys),
				     "Failed to get VSYS\n");

	ret = pwrseq_s5400_get_gpio(dev, "reset", GPIOD_OUT_HIGH,
				    &ctx->reset_gpio);
	if (ret)
		return ret;

	ret = pwrseq_s5400_get_gpio(dev, "warm-reset", GPIOD_OUT_HIGH,
				    &ctx->warm_reset_gpio);
	if (ret)
		return ret;

	ret = pwrseq_s5400_get_gpio(dev, "enable", GPIOD_OUT_LOW,
				    &ctx->power_gpio);
	if (ret)
		return ret;

	ret = pwrseq_s5400_get_gpio(dev, "pmic-reset", GPIOD_OUT_LOW,
				    &ctx->pmic_reset_gpio);
	if (ret)
		return ret;

	/* Never used, but the modem crashes while it boots if this floats */
	ret = pwrseq_s5400_get_gpio(dev, "dump", GPIOD_OUT_LOW,
				    &ctx->dump_gpio);
	if (ret)
		return ret;

	ctx->rcdev.ops = &pwrseq_s5400_reset_ops;
	ctx->rcdev.owner = THIS_MODULE;
	ctx->rcdev.dev = dev;
	ctx->rcdev.of_node = dev->of_node;
	ctx->rcdev.of_xlate = pwrseq_s5400_reset_xlate;
	ctx->rcdev.nr_resets = 1;

	ret = devm_reset_controller_register(dev, &ctx->rcdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register the reset\n");

	memset(&config, 0, sizeof(config));

	config.parent = dev;
	config.owner = THIS_MODULE;
	config.drvdata = ctx;
	config.match = pwrseq_s5400_match;
	config.targets = pwrseq_s5400_targets;

	ctx->pwrseq = devm_pwrseq_device_register(dev, &config);
	if (IS_ERR(ctx->pwrseq))
		return dev_err_probe(dev, PTR_ERR(ctx->pwrseq),
				     "Failed to register the power sequencer\n");

	return 0;
}

static const struct of_device_id pwrseq_s5400_of_match[] = {
	{ .compatible = "samsung,s5400-pmu" },
	{ }
};
MODULE_DEVICE_TABLE(of, pwrseq_s5400_of_match);

static struct platform_driver pwrseq_s5400_driver = {
	.driver = {
		.name = "pwrseq-samsung-s5400",
		.of_match_table = pwrseq_s5400_of_match,
	},
	.probe = pwrseq_s5400_probe,
};
module_platform_driver(pwrseq_s5400_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Samsung Exynos Modem 5400 power sequencing driver");
MODULE_LICENSE("GPL");
