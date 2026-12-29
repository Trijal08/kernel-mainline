// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google AOC - starting the core through the GSA hardware manager.
 *
 * The GSA authenticates the AOC image over its mailbox, but only its hardware
 * manager, a Trusty application, programs the AOC's secure SysMMU context and
 * releases the core from reset; the mailbox has no command for it.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/err.h>
#include <linux/soc/samsung/exynos-gsa.h>

#include "aoc-boot.h"

/* The hardware manager's AOC state commands (the vendor's enum gsa_aoc_cmd) */
#define AOC_GET_STATE		0
#define AOC_START		1
#define AOC_SHUTDOWN		4

/* The states they return (the vendor's enum gsa_aoc_state) */
#define AOC_STATE_INACTIVE	0
#define AOC_STATE_LOADED	1

static void *aoc_trusty_attach(struct device *dev)
{
	return devm_gsa_hwmgr_get(dev, GSA_HWMGR_AOC);
}

static int aoc_trusty_get_state(void *priv)
{
	return gsa_hwmgr_state(priv, AOC_GET_STATE);
}

static int aoc_trusty_start(void *priv)
{
	return gsa_hwmgr_state(priv, AOC_START);
}

static int aoc_trusty_stop(void *priv)
{
	int state;

	state = gsa_hwmgr_state(priv, AOC_GET_STATE);
	if (state < 0 || state == AOC_STATE_INACTIVE)
		return state;

	if (state != AOC_STATE_LOADED) {
		state = gsa_hwmgr_state(priv, AOC_SHUTDOWN);
		if (state < 0)
			return state;
		if (state != AOC_STATE_LOADED)
			return -EIO;
	}

	return gsa_hwmgr_unload(priv);
}

const struct aoc_boot_backend aoc_boot_trusty = {
	.name		= "Trusty",
	.attach		= aoc_trusty_attach,
	.get_state	= aoc_trusty_get_state,
	.start		= aoc_trusty_start,
	.stop		= aoc_trusty_stop,
};
