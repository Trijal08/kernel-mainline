// SPDX-License-Identifier: GPL-2.0
/*
 * TI TUSB2E11 1-port eUSB2 to USB 2.0 repeater
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define TUSB2E11_UART_PORT1		0x50
#define TUSB2E11_UART_USE_BIT1		BIT(3)
#define TUSB2E11_UART_EN_BY_REG		BIT(1)

#define TUSB2E11_GLOBAL_CONFIG		0xb2
#define TUSB2E11_DISABLE_P1		BIT(6)

#define TUSB2E11_MAX_REG		0xf5

#define TUSB2E11_MAX_TUNE		16

#define TUSB2E11_READY_US		3000

static const char * const tusb2e11_supplies[] = {
	"vdd1v8", "vdd3v3",
};

struct tusb2e11 {
	struct regulator_bulk_data supplies[ARRAY_SIZE(tusb2e11_supplies)];
	struct gpio_desc *reset_gpio;
	struct regmap *regmap;
	struct reg_sequence tune[TUSB2E11_MAX_TUNE];
	int num_tune;
};

static const struct regmap_config tusb2e11_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = TUSB2E11_MAX_REG,
};

static int tusb2e11_init(struct phy *phy)
{
	struct tusb2e11 *tusb = phy_get_drvdata(phy);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(tusb->supplies), tusb->supplies);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(tusb->reset_gpio, 0);
	fsleep(TUSB2E11_READY_US);

	ret = regmap_multi_reg_write(tusb->regmap, tusb->tune, tusb->num_tune);
	if (ret)
		goto err_disable;

	/* The GPIO0 pin selects UART mode after a reset, use the register */
	ret = regmap_write(tusb->regmap, TUSB2E11_UART_PORT1,
			   TUSB2E11_UART_USE_BIT1 | TUSB2E11_UART_EN_BY_REG);
	if (ret)
		goto err_disable;

	ret = regmap_clear_bits(tusb->regmap, TUSB2E11_GLOBAL_CONFIG,
				TUSB2E11_DISABLE_P1);
	if (ret)
		goto err_disable;

	return 0;

err_disable:
	gpiod_set_value_cansleep(tusb->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(tusb->supplies), tusb->supplies);

	return ret;
}

static int tusb2e11_exit(struct phy *phy)
{
	struct tusb2e11 *tusb = phy_get_drvdata(phy);
	int ret;

	ret = regmap_set_bits(tusb->regmap, TUSB2E11_GLOBAL_CONFIG,
			      TUSB2E11_DISABLE_P1);
	if (ret)
		dev_warn(&phy->dev, "failed to disable the port: %d\n", ret);

	gpiod_set_value_cansleep(tusb->reset_gpio, 1);

	return regulator_bulk_disable(ARRAY_SIZE(tusb->supplies),
				      tusb->supplies);
}

static const struct phy_ops tusb2e11_ops = {
	.init		= tusb2e11_init,
	.exit		= tusb2e11_exit,
	.owner		= THIS_MODULE,
};

static int tusb2e11_parse_tune(struct device *dev, struct tusb2e11 *tusb)
{
	u32 val[TUSB2E11_MAX_TUNE * 2];
	int count, i, ret;

	count = device_property_count_u32(dev, "ti,tune-param");
	if (count <= 0)
		return 0;

	if (count % 2 || count > ARRAY_SIZE(val))
		return -EINVAL;

	ret = device_property_read_u32_array(dev, "ti,tune-param", val, count);
	if (ret)
		return ret;

	for (i = 0; i < count / 2; i++) {
		if (val[i * 2] > TUSB2E11_MAX_REG || val[i * 2 + 1] > U8_MAX)
			return -EINVAL;

		tusb->tune[i].reg = val[i * 2];
		tusb->tune[i].def = val[i * 2 + 1];
	}
	tusb->num_tune = count / 2;

	return 0;
}

static int tusb2e11_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct phy_provider *phy_provider;
	struct tusb2e11 *tusb;
	struct phy *phy;
	int ret;

	tusb = devm_kzalloc(dev, sizeof(*tusb), GFP_KERNEL);
	if (!tusb)
		return -ENOMEM;

	tusb->regmap = devm_regmap_init_i2c(client, &tusb2e11_regmap_config);
	if (IS_ERR(tusb->regmap))
		return dev_err_probe(dev, PTR_ERR(tusb->regmap),
				     "failed to init regmap\n");

	tusb->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(tusb->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(tusb->reset_gpio),
				     "failed to get the reset GPIO\n");

	regulator_bulk_set_supply_names(tusb->supplies, tusb2e11_supplies,
					ARRAY_SIZE(tusb2e11_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(tusb->supplies),
				      tusb->supplies);
	if (ret)
		return ret;

	ret = tusb2e11_parse_tune(dev, tusb);
	if (ret)
		return dev_err_probe(dev, ret, "invalid ti,tune-param\n");

	phy = devm_phy_create(dev, NULL, &tusb2e11_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy),
				     "failed to create PHY\n");

	phy_set_drvdata(phy, tusb);

	phy_provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(phy_provider);
}

static const struct of_device_id tusb2e11_of_match[] = {
	{ .compatible = "ti,tusb2e11" },
	{ }
};
MODULE_DEVICE_TABLE(of, tusb2e11_of_match);

static struct i2c_driver tusb2e11_driver = {
	.probe = tusb2e11_probe,
	.driver = {
		.name = "tusb2e11",
		.of_match_table = tusb2e11_of_match,
	},
};
module_i2c_driver(tusb2e11_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("TI TUSB2E11 eUSB2 repeater driver");
MODULE_LICENSE("GPL");
