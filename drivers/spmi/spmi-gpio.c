// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPMI bus on GPIOs
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device-id/of.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/spmi.h>
#include <linux/types.h>

/* Per phase of the clock */
#define SPMI_GPIO_DELAY_US	10

#define SPMI_GPIO_CMD_BITS	12
#define SPMI_GPIO_DATA_BITS	8

#define SPMI_GPIO_ARB_HOLD_PHASES	5
#define SPMI_GPIO_ARB_INPUT_CLOCKS	4

struct spmi_gpio {
	struct mutex		lock;	/* one transfer at a time */
	struct gpio_desc	*sclk;
	struct gpio_desc	*sdata;
	int			error;
};

/* Remember the first error of a transfer */
static void spmi_gpio_check(struct spmi_gpio *bus, int ret)
{
	if (ret < 0 && !bus->error)
		bus->error = ret;
}

static void spmi_gpio_clk(struct spmi_gpio *bus, bool value)
{
	spmi_gpio_check(bus, gpiod_set_value_cansleep(bus->sclk, value));
}

static void spmi_gpio_data(struct spmi_gpio *bus, bool value)
{
	spmi_gpio_check(bus, gpiod_set_value_cansleep(bus->sdata, value));
}

static bool spmi_gpio_sample(struct spmi_gpio *bus)
{
	int ret = gpiod_get_value_cansleep(bus->sdata);

	spmi_gpio_check(bus, ret);
	return ret > 0;
}

static void spmi_gpio_delay(void)
{
	udelay(SPMI_GPIO_DELAY_US);
}

static bool spmi_gpio_parity_bit(u32 data)
{
	return !(hweight32(data) & 1);
}

static void spmi_gpio_send(struct spmi_gpio *bus, u32 data, u32 num_bits)
{
	unsigned int mask = BIT(num_bits);

	spmi_gpio_clk(bus, 0);
	while (mask >>= 1) {
		spmi_gpio_clk(bus, 1);
		spmi_gpio_data(bus, !!(data & mask));
		spmi_gpio_delay();
		spmi_gpio_clk(bus, 0);
		spmi_gpio_delay();
	}
}

static void spmi_gpio_send_frame(struct spmi_gpio *bus, u32 data, u8 num_bits)
{
	spmi_gpio_send(bus, data << 1 | spmi_gpio_parity_bit(data),
		       num_bits + 1);
}

static void spmi_gpio_send_cmd_frame(struct spmi_gpio *bus, u8 sid, u8 cmd)
{
	spmi_gpio_send_frame(bus, (sid & 0xf) << 8 | cmd, SPMI_GPIO_CMD_BITS);
}

/* Returns false if the parity is wrong */
static bool spmi_gpio_recv_frame(struct spmi_gpio *bus, u8 *payload)
{
	u32 num_bits = SPMI_GPIO_DATA_BITS + 1;
	u32 data = 0;
	bool parity;

	spmi_gpio_clk(bus, 0);
	while (num_bits--) {
		spmi_gpio_clk(bus, 1);
		data <<= 1;
		data |= spmi_gpio_sample(bus);
		spmi_gpio_delay();
		spmi_gpio_clk(bus, 0);
		spmi_gpio_delay();
	}

	parity = data & 0x1;
	data >>= 1;
	*payload = data;

	return parity == spmi_gpio_parity_bit(data);
}

/* Sequence start condition */
static void spmi_gpio_ssc(struct spmi_gpio *bus)
{
	spmi_gpio_check(bus, gpiod_direction_output(bus->sdata, 0));
	spmi_gpio_clk(bus, 0);
	spmi_gpio_data(bus, 1);
	spmi_gpio_delay();
	spmi_gpio_data(bus, 0);
	spmi_gpio_delay();
}

static void spmi_gpio_bus_park(struct spmi_gpio *bus)
{
	spmi_gpio_clk(bus, 1);
	spmi_gpio_data(bus, 0);
	spmi_gpio_delay();
	spmi_gpio_check(bus, gpiod_direction_input(bus->sdata));
	spmi_gpio_clk(bus, 0);
	spmi_gpio_delay();
}

/* The slave parks the bus after it has driven it, so leave SDATA released */
static void spmi_gpio_slave_park(struct spmi_gpio *bus)
{
	spmi_gpio_clk(bus, 1);
	spmi_gpio_delay();
	spmi_gpio_clk(bus, 0);
	spmi_gpio_delay();
}

/* Returns true if the slave acknowledged */
static bool spmi_gpio_recv_ack(struct spmi_gpio *bus)
{
	bool bit;

	spmi_gpio_bus_park(bus);
	spmi_gpio_clk(bus, 1);
	spmi_gpio_delay();
	spmi_gpio_clk(bus, 0);
	bit = spmi_gpio_sample(bus);
	spmi_gpio_delay();
	spmi_gpio_slave_park(bus);

	return bit;
}

static void spmi_gpio_arbitrate(struct spmi_gpio *bus)
{
	int i;

	udelay(2 * SPMI_GPIO_DELAY_US);

	spmi_gpio_data(bus, 1);
	for (i = 0; i < SPMI_GPIO_ARB_HOLD_PHASES; i++)
		spmi_gpio_delay();

	spmi_gpio_clk(bus, 1);
	spmi_gpio_delay();
	spmi_gpio_clk(bus, 0);
	spmi_gpio_delay();

	spmi_gpio_clk(bus, 1);
	spmi_gpio_data(bus, 0);
	spmi_gpio_delay();
	spmi_gpio_clk(bus, 0);
	spmi_gpio_delay();

	spmi_gpio_clk(bus, 1);
	spmi_gpio_data(bus, 1);
	spmi_gpio_delay();
	spmi_gpio_clk(bus, 0);
	spmi_gpio_delay();

	/* Release SDATA for the priority level. */
	spmi_gpio_clk(bus, 1);
	spmi_gpio_data(bus, 0);
	spmi_gpio_check(bus, gpiod_direction_input(bus->sdata));
	spmi_gpio_delay();
	spmi_gpio_clk(bus, 0);
	spmi_gpio_delay();

	for (i = 0; i < SPMI_GPIO_ARB_INPUT_CLOCKS; i++) {
		spmi_gpio_clk(bus, 1);
		spmi_gpio_delay();
		spmi_gpio_clk(bus, 0);
		spmi_gpio_delay();
	}

	spmi_gpio_clk(bus, 1);
	spmi_gpio_check(bus, gpiod_direction_output(bus->sdata, 1));
	spmi_gpio_delay();
	spmi_gpio_clk(bus, 0);
	spmi_gpio_delay();

	spmi_gpio_data(bus, 0);
}

static void spmi_gpio_bus_claim(struct spmi_gpio *bus)
{
	spmi_gpio_check(bus, gpiod_direction_output(bus->sclk, 0));
	spmi_gpio_check(bus, gpiod_direction_output(bus->sdata, 0));
}

static void spmi_gpio_bus_release(struct spmi_gpio *bus)
{
	spmi_gpio_check(bus, gpiod_direction_input(bus->sclk));
	spmi_gpio_check(bus, gpiod_direction_input(bus->sdata));
}

/* Sends everything before the data, the SPMI core has checked the length */
static int spmi_gpio_start(struct spmi_gpio *bus, u8 opcode, u8 sid, u16 addr,
			   size_t len)
{
	u8 cmd;

	switch (opcode) {
	case SPMI_CMD_READ:
	case SPMI_CMD_WRITE:
		cmd = opcode | addr;
		break;
	case SPMI_CMD_EXT_READ:
	case SPMI_CMD_EXT_WRITE:
	case SPMI_CMD_EXT_READL:
	case SPMI_CMD_EXT_WRITEL:
		cmd = opcode | (len - 1);
		break;
	default:
		return -EOPNOTSUPP;
	}

	/* Go on after an error from here on, so that both lines are released */
	bus->error = 0;
	spmi_gpio_bus_claim(bus);
	if (bus->error) {
		spmi_gpio_bus_release(bus);
		return bus->error;
	}

	spmi_gpio_arbitrate(bus);
	spmi_gpio_ssc(bus);
	spmi_gpio_send_cmd_frame(bus, sid, cmd);

	if (opcode == SPMI_CMD_EXT_READL || opcode == SPMI_CMD_EXT_WRITEL)
		spmi_gpio_send_frame(bus, addr >> 8, SPMI_GPIO_DATA_BITS);
	if (opcode != SPMI_CMD_READ && opcode != SPMI_CMD_WRITE)
		spmi_gpio_send_frame(bus, addr & 0xff, SPMI_GPIO_DATA_BITS);

	return 0;
}

static int spmi_gpio_write_cmd(struct spmi_controller *ctrl, u8 opcode,
			       u8 sid, u16 addr, const u8 *buf, size_t len)
{
	struct spmi_gpio *bus = spmi_controller_get_drvdata(ctrl);
	size_t i;
	bool ack;
	int ret;

	guard(mutex)(&bus->lock);

	ret = spmi_gpio_start(bus, opcode, sid, addr, len);
	if (ret)
		return ret;

	for (i = 0; i < len; i++)
		spmi_gpio_send_frame(bus, buf[i], SPMI_GPIO_DATA_BITS);
	ack = spmi_gpio_recv_ack(bus);
	spmi_gpio_bus_release(bus);

	return bus->error ?: (ack ? 0 : -EIO);
}

static int spmi_gpio_read_cmd(struct spmi_controller *ctrl, u8 opcode, u8 sid,
			      u16 addr, u8 *buf, size_t len)
{
	struct spmi_gpio *bus = spmi_controller_get_drvdata(ctrl);
	size_t i;
	int ret;

	guard(mutex)(&bus->lock);

	ret = spmi_gpio_start(bus, opcode, sid, addr, len);
	if (ret)
		return ret;

	/* The slave sends all of the data, even after a parity error */
	spmi_gpio_bus_park(bus);
	for (i = 0; i < len; i++) {
		if (!spmi_gpio_recv_frame(bus, &buf[i]))
			ret = -EIO;
	}
	spmi_gpio_slave_park(bus);
	spmi_gpio_bus_release(bus);

	return bus->error ?: ret;
}

static int spmi_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spmi_controller *ctrl;
	struct spmi_gpio *bus;
	int ret;

	ctrl = devm_spmi_controller_alloc(dev, sizeof(*bus));
	if (IS_ERR(ctrl))
		return PTR_ERR(ctrl);

	bus = spmi_controller_get_drvdata(ctrl);

	ret = devm_mutex_init(dev, &bus->lock);
	if (ret)
		return ret;

	/* The lines are only driven during a transfer */
	bus->sclk = devm_gpiod_get(dev, "sclk", GPIOD_IN);
	if (IS_ERR(bus->sclk))
		return dev_err_probe(dev, PTR_ERR(bus->sclk), "no sclk GPIO\n");

	bus->sdata = devm_gpiod_get(dev, "sdata", GPIOD_IN);
	if (IS_ERR(bus->sdata))
		return dev_err_probe(dev, PTR_ERR(bus->sdata),
				     "no sdata GPIO\n");

	ctrl->read_cmd = spmi_gpio_read_cmd;
	ctrl->write_cmd = spmi_gpio_write_cmd;

	return devm_spmi_controller_add(dev, ctrl);
}

static const struct of_device_id spmi_gpio_of_match[] = {
	{ .compatible = "spmi-gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, spmi_gpio_of_match);

static struct platform_driver spmi_gpio_driver = {
	.probe = spmi_gpio_probe,
	.driver = {
		.name = "spmi-gpio",
		.of_match_table = spmi_gpio_of_match,
	},
};
module_platform_driver(spmi_gpio_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_AUTHOR("Luka Gejak <luka.gejak@linux.dev>");
MODULE_DESCRIPTION("SPMI bus on GPIOs");
MODULE_LICENSE("GPL");
