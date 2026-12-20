// SPDX-License-Identifier: GPL-2.0-only
/*
 * The bus rates the firmware of Google's coprocessors asks for
 *
 * The firmware knows the bandwidth the work it runs needs and asks the host
 * for minimum interconnect (INT) and memory (MIF) rates, in a request on its
 * kernel control interface; below them work runs at a fraction of its speed.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/devfreq.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/units.h>

#include "gcip.h"

/* The request's value: minimum INT and MIF rates in MHz, or all ones for no change */
#define RKCI_PM_QOS_INT			GENMASK(31, 16)
#define RKCI_PM_QOS_MIF			GENMASK(15, 0)

static void gcip_bus_fini(void *data)
{
	struct gcip_bus *bus = data;

	dev_pm_qos_remove_request(&bus->mif_req);
}

/**
 * gcip_bus_init() - find what a device votes on: its "int" clock and "devfreq" bus
 * @dev: the device
 * @bus: its votes
 *
 * Either may be missing; the device then does without that vote.
 *
 * Return: 0 on success, or a negative errno.
 */
int gcip_bus_init(struct device *dev, struct gcip_bus *bus)
{
	struct devfreq *mif;
	int ret;

	bus->int_clk = devm_clk_get_optional_enabled(dev, "int");
	if (IS_ERR(bus->int_clk))
		return PTR_ERR(bus->int_clk);
	bus->int_idle = clk_get_rate(bus->int_clk);

	mif = devfreq_get_devfreq_by_phandle(dev, "devfreq", 0);
	if (IS_ERR(mif))
		return PTR_ERR(mif) == -EPROBE_DEFER ? -EPROBE_DEFER : 0;

	ret = dev_pm_qos_add_request(mif->dev.parent, &bus->mif_req, DEV_PM_QOS_MIN_FREQUENCY,
				     PM_QOS_MIN_FREQUENCY_DEFAULT_VALUE);
	if (ret < 0)
		return ret;
	bus->mif = mif;

	return devm_add_action_or_reset(dev, gcip_bus_fini, bus);
}
EXPORT_SYMBOL_GPL(gcip_bus_init);

/**
 * gcip_bus_set() - vote for minimum bus rates
 * @bus: the device's votes
 * @int_khz: minimum interconnect rate, or 0 for none
 * @mif_khz: minimum memory rate, or 0 for none
 */
void gcip_bus_set(struct gcip_bus *bus, s32 int_khz, s32 mif_khz)
{
	if (bus->int_clk) {
		clk_set_min_rate(bus->int_clk, (unsigned long)int_khz * HZ_PER_KHZ);
		/* A lower minimum does not lower the rate by itself */
		if (!int_khz)
			clk_set_rate(bus->int_clk, bus->int_idle);
	}
	if (bus->mif)
		dev_pm_qos_update_request(&bus->mif_req,
					  mif_khz ?: PM_QOS_MIN_FREQUENCY_DEFAULT_VALUE);
}
EXPORT_SYMBOL_GPL(gcip_bus_set);

/**
 * gcip_bus_rkci() - vote for what the firmware asked for in a GCIP_RKCI_PM_QOS_BTS
 * @bus: the device's votes
 * @value: the request's value
 */
void gcip_bus_rkci(struct gcip_bus *bus, u32 value)
{
	if (value != U32_MAX)
		gcip_bus_set(bus, FIELD_GET(RKCI_PM_QOS_INT, value) * 1000,
			     FIELD_GET(RKCI_PM_QOS_MIF, value) * 1000);
}
EXPORT_SYMBOL_GPL(gcip_bus_rkci);
