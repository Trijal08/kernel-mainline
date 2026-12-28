// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300 and 5400 power sequencing driver
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pwrseq/provider.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset-controller.h>
#include <linux/spmi.h>
#include <linux/time.h>

/* The first transfer fails while the modem is off */
#define CLKBUF_WRITE_TRIES	3
#define CLKBUF_SETTLE_US	200
#define CLKBUF_RESET_MS		50

#define MODEM_OFF_MS		30
#define PMIC_OFF_MS		50
#define POWER_ON_STEP_US	(10 * USEC_PER_MSEC)
#define BOOT_ROM_MS		200
#define WARM_RESET_STEP_US	(5 * USEC_PER_MSEC)
#define WARM_RESET_MS		20

/* Resets of the controller, see the binding */
#define PWRSEQ_S5300_RESET_POWER	0
#define PWRSEQ_S5300_RESET_DUMP		1
#define PWRSEQ_S5300_NUM_RESETS		2

struct pwrseq_s5300_pdata {
	const struct reg_sequence *clkbuf_on_seq;
	size_t clkbuf_on_num_regs;
};

struct pwrseq_s5300_ctx {
	const struct pwrseq_s5300_pdata *pdata;
	struct reset_controller_dev rcdev;
	struct device_node *of_node;
	struct regulator *vsys;
	struct gpio_desc *power_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *warm_reset_gpio;
	struct gpio_desc *pmic_reset_gpio;
	struct gpio_desc *dump_gpio;
	struct regmap *clkbuf;
	/* Protects the signals and enabled */
	struct mutex lock;
	bool enabled;
};

static bool pwrseq_s5300_precious(struct device *dev, unsigned int reg)
{
	/* The modem owns the bus once it leaves reset. */
	return true;
}

static const struct regmap_config pwrseq_s5300_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.precious_reg = pwrseq_s5300_precious,
	.max_register = 0x29a,
};

/*
 * Leaves the low power mode of the clock buffer. The names of the registers are
 * not known. The vendor only does this for the modem 5400.
 */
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
 * reset. The modem may work without some of the settings, so go on after an
 * error. The one for the last register is returned, as the host may still
 * drive the bus after it.
 */
static int pwrseq_s5300_clkbuf_write_seq(struct pwrseq_s5300_ctx *ctx,
					 const char *phase,
					 const struct reg_sequence *seq,
					 size_t num_regs)
{
	int ret = 0;
	size_t i;

	if (!ctx->clkbuf)
		return 0;

	for (i = 0; i < num_regs; i++) {
		ret = pwrseq_s5300_clkbuf_write(ctx->clkbuf, &seq[i]);
		if (ret)
			dev_warn(regmap_get_device(ctx->clkbuf),
				 "Failed to set register %#x during %s: %d\n",
				 seq[i].reg, phase, ret);

		fsleep(seq[i].delay_us);
	}

	return ret;
}

static int pwrseq_s5300_power_off(struct pwrseq_s5300_ctx *ctx)
{
	int ret, err;

	ret = gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	err = gpiod_set_value_cansleep(ctx->dump_gpio, 0);
	ret = ret ?: err;
	err = gpiod_set_value_cansleep(ctx->warm_reset_gpio, 1);
	ret = ret ?: err;
	err = gpiod_set_value_cansleep(ctx->power_gpio, 0);
	ret = ret ?: err;
	msleep(MODEM_OFF_MS);
	err = gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	msleep(PMIC_OFF_MS);

	return ret ?: err;
}

static int pwrseq_s5300_power_cycle(struct pwrseq_s5300_ctx *ctx)
{
	const struct pwrseq_s5300_pdata *pdata = ctx->pdata;
	int ret, err;

	ret = pwrseq_s5300_power_off(ctx);
	if (ret)
		return ret;

	ret = gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
	if (ret)
		goto power_off;
	fsleep(POWER_ON_STEP_US);
	ret = gpiod_set_value_cansleep(ctx->power_gpio, 1);
	if (ret)
		goto power_off;
	fsleep(POWER_ON_STEP_US);
	ret = pwrseq_s5300_clkbuf_write_seq(ctx, "power up",
					    pdata->clkbuf_on_seq,
					    pdata->clkbuf_on_num_regs);
	if (ret)
		goto power_off;
	fsleep(CLKBUF_SETTLE_US);
	ret = gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	if (ret)
		goto power_off;
	fsleep(POWER_ON_STEP_US);
	ret = gpiod_set_value_cansleep(ctx->warm_reset_gpio, 0);
	if (ret)
		goto power_off;
	msleep(BOOT_ROM_MS);

	return 0;

power_off:
	err = pwrseq_s5300_power_off(ctx);
	if (err)
		dev_warn(ctx->rcdev.dev, "Failed to power off: %d\n", err);

	return ret;
}

/*
 * The memory survives this, so the bootloader can tell why the modem crashed.
 * PM_WRST_N goes low before CP_WRST_N is released and stays low until the next
 * power cycle, as in the vendor's sequence.
 */
static int pwrseq_s5300_dump_reset(struct pwrseq_s5300_ctx *ctx)
{
	int ret;

	ret = gpiod_set_value_cansleep(ctx->dump_gpio, 1);
	if (ret)
		return ret;
	ret = gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
	if (ret)
		return ret;
	fsleep(WARM_RESET_STEP_US);

	ret = gpiod_set_value_cansleep(ctx->warm_reset_gpio, 1);
	if (ret)
		return ret;
	msleep(WARM_RESET_MS);

	ret = gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	if (ret)
		return ret;
	fsleep(WARM_RESET_STEP_US);

	ret = gpiod_set_value_cansleep(ctx->warm_reset_gpio, 0);
	if (ret)
		return ret;
	msleep(BOOT_ROM_MS);

	return 0;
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
	struct pwrseq_s5300_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);
	int ret;

	guard(mutex)(&ctx->lock);

	ret = pwrseq_s5300_power_cycle(ctx);
	if (ret)
		return ret;

	ctx->enabled = true;

	return 0;
}

static int pwrseq_s5300_pcie_disable(struct pwrseq_device *pwrseq)
{
	struct pwrseq_s5300_ctx *ctx = pwrseq_device_get_drvdata(pwrseq);
	int ret;

	guard(mutex)(&ctx->lock);

	ctx->enabled = false;

	/*
	 * With an error the core would take the modem for powered on and skip
	 * the next power cycle, which is what gets it back to a known state.
	 */
	ret = pwrseq_s5300_power_off(ctx);
	if (ret)
		dev_warn(ctx->rcdev.dev, "Failed to power off: %d\n", ret);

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
	struct pwrseq_s5300_ctx *ctx =
		container_of(rcdev, struct pwrseq_s5300_ctx, rcdev);

	guard(mutex)(&ctx->lock);

	/* Do not turn the modem on again after its slot has been removed */
	if (!ctx->enabled)
		return -ENODEV;

	switch (id) {
	case PWRSEQ_S5300_RESET_POWER:
		return pwrseq_s5300_power_cycle(ctx);
	case PWRSEQ_S5300_RESET_DUMP:
		return pwrseq_s5300_dump_reset(ctx);
	default:
		return -EINVAL;
	}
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

/* Returns NULL if the board has no access to the clock buffer */
static struct regmap *pwrseq_s5300_get_regmap(struct device *dev,
					      const char *name)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, name, 0);
	struct spmi_device *sdev;
	struct device_link *link;
	struct regmap *regmap;
	int ret;

	if (!of_property_present(dev->of_node, name))
		return NULL;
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

	/* The bus driver may still be probing, but it is functional then */
	if (READ_ONCE(link->status) != DL_STATE_CONSUMER_PROBE)
		return ERR_PTR(-EPROBE_DEFER);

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
	struct pwrseq_config config = { };
	struct pwrseq_device *pwrseq;
	int ret;

	ctx = devm_kzalloc_obj(dev, *ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->of_node = dev->of_node;

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->pdata = of_device_get_match_data(dev);
	if (!ctx->pdata)
		return -ENODEV;

	ctx->clkbuf = pwrseq_s5300_get_regmap(dev, "samsung,clock-buffer");
	if (IS_ERR(ctx->clkbuf))
		return dev_err_probe(dev, PTR_ERR(ctx->clkbuf),
				     "Failed to get clock buffer\n");
	if (!ctx->clkbuf && ctx->pdata->clkbuf_on_num_regs)
		return dev_err_probe(dev, -EINVAL, "Missing clock buffer\n");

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

	ret = pwrseq_s5300_get_gpio(dev, "pmic-reset", GPIOD_OUT_HIGH,
				    &ctx->pmic_reset_gpio);
	if (ret)
		return ret;

	/* The modem crashes while it boots if this floats */
	ret = pwrseq_s5300_get_gpio(dev, "dump", GPIOD_OUT_LOW,
				    &ctx->dump_gpio);
	if (ret)
		return ret;

	ctx->rcdev.ops = &pwrseq_s5300_reset_ops;
	ctx->rcdev.owner = THIS_MODULE;
	ctx->rcdev.dev = dev;
	ctx->rcdev.of_node = dev->of_node;
	ctx->rcdev.nr_resets = PWRSEQ_S5300_NUM_RESETS;
	ctx->rcdev.can_sleep = true;

	ret = devm_reset_controller_register(dev, &ctx->rcdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register the reset\n");

	config.parent = dev;
	config.owner = THIS_MODULE;
	config.drvdata = ctx;
	config.match = pwrseq_s5300_match;
	config.targets = pwrseq_s5300_targets;

	pwrseq = devm_pwrseq_device_register(dev, &config);
	if (IS_ERR(pwrseq))
		return dev_err_probe(dev, PTR_ERR(pwrseq),
				     "Failed to register power sequencer\n");

	platform_set_drvdata(pdev, ctx);

	return 0;
}

static void pwrseq_s5300_shutdown(struct platform_device *pdev)
{
	struct pwrseq_s5300_ctx *ctx = platform_get_drvdata(pdev);
	const struct reg_sequence *seq = pwrseq_s5300_clkbuf_off_seq;
	size_t num_regs = ARRAY_SIZE(pwrseq_s5300_clkbuf_off_seq);
	int ret;

	guard(mutex)(&ctx->lock);

	ret = gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	if (ret) {
		dev_warn(&pdev->dev, "Failed to assert reset: %d\n", ret);
	} else if (system_state != SYSTEM_RESTART) {
		msleep(CLKBUF_RESET_MS);
		pwrseq_s5300_clkbuf_write_seq(ctx, "shutdown", seq, num_regs);
	}

	ret = pwrseq_s5300_power_off(ctx);
	if (ret)
		dev_warn(&pdev->dev, "Failed to power off: %d\n", ret);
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
MODULE_AUTHOR("Luka Gejak <luka.gejak@linux.dev>");
MODULE_DESCRIPTION("Samsung Exynos Modem power sequencing driver");
MODULE_LICENSE("GPL");
