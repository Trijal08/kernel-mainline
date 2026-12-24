// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos SoC series PCIe PHY driver
 *
 * Phy provider for PCIe controller on Exynos SoC series
 *
 * Copyright (C) 2017-2020 Samsung Electronics Co., Ltd.
 * Jaehoon Chung <jh80.chung@samsung.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>

#define PCIE_PHY_OFFSET(x)		((x) * 0x4)

/* Sysreg FSYS register offsets and bits for Exynos5433 */
#define PCIE_EXYNOS5433_PHY_MAC_RESET		0x0208
#define PCIE_MAC_RESET_MASK			0xFF
#define PCIE_MAC_RESET				BIT(4)
#define PCIE_EXYNOS5433_PHY_L1SUB_CM_CON	0x1010
#define PCIE_REFCLK_GATING_EN			BIT(0)
#define PCIE_EXYNOS5433_PHY_COMMON_RESET	0x1020
#define PCIE_PHY_RESET				BIT(0)
#define PCIE_EXYNOS5433_PHY_GLOBAL_RESET	0x1040
#define PCIE_GLOBAL_RESET			BIT(0)
#define PCIE_REFCLK				BIT(1)
#define PCIE_REFCLK_MASK			0x16
#define PCIE_APP_REQ_EXIT_L1_MODE		BIT(5)

/* PMU PCIE PHY isolation control */
#define EXYNOS5433_PMU_PCIE_PHY_OFFSET		0x730

struct exynos_pcie_phy;

struct exynos_pcie_phy_drvdata {
	const struct phy_ops *ops;
	/*
	 * Newer (Tensor/gs301) PHYs expose several register banks by name
	 * (phy/pcs/soc/udbg) and take the PHY isolation control from the PMU
	 * syscon; the Exynos5433 PHY has a single bank plus an FSYS sysreg.
	 */
	bool multi_region;
};

/* For Exynos pcie phy */
struct exynos_pcie_phy {
	const struct exynos_pcie_phy_drvdata *drvdata;
	void __iomem *base;		/* "phy" bank */
	void __iomem *pcs_base;		/* "pcs" bank (gs301) */
	void __iomem *soc_base;		/* "soc" bank (gs301) */
	void __iomem *udbg_base;	/* "udbg" bank (gs301) */
	struct regmap *pmureg;
	struct regmap *fsysreg;		/* Exynos5433 only */
	u32 pmu_offset;			/* PHY control register (gs301) */
	u32 num_lanes;
};

static void exynos_pcie_phy_writel(void __iomem *base, u32 val, u32 offset)
{
	writel(val, base + offset);
}

/* Exynos5433 specific functions */
static int exynos5433_pcie_phy_init(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	regmap_update_bits(ep->pmureg, EXYNOS5433_PMU_PCIE_PHY_OFFSET,
			   BIT(0), 1);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_GLOBAL_RESET,
			   PCIE_APP_REQ_EXIT_L1_MODE, 0);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_L1SUB_CM_CON,
			   PCIE_REFCLK_GATING_EN, 0);

	regmap_update_bits(ep->fsysreg,	PCIE_EXYNOS5433_PHY_COMMON_RESET,
			   PCIE_PHY_RESET, 1);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_MAC_RESET,
			   PCIE_MAC_RESET, 0);

	/* PHY refclk 24MHz */
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_GLOBAL_RESET,
			   PCIE_REFCLK_MASK, PCIE_REFCLK);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_GLOBAL_RESET,
			   PCIE_GLOBAL_RESET, 0);


	exynos_pcie_phy_writel(ep->base, 0x11, PCIE_PHY_OFFSET(0x3));

	/* band gap reference on */
	exynos_pcie_phy_writel(ep->base, 0, PCIE_PHY_OFFSET(0x20));
	exynos_pcie_phy_writel(ep->base, 0, PCIE_PHY_OFFSET(0x4b));

	/* jitter tuning */
	exynos_pcie_phy_writel(ep->base, 0x34, PCIE_PHY_OFFSET(0x4));
	exynos_pcie_phy_writel(ep->base, 0x02, PCIE_PHY_OFFSET(0x7));
	exynos_pcie_phy_writel(ep->base, 0x41, PCIE_PHY_OFFSET(0x21));
	exynos_pcie_phy_writel(ep->base, 0x7F, PCIE_PHY_OFFSET(0x14));
	exynos_pcie_phy_writel(ep->base, 0xC0, PCIE_PHY_OFFSET(0x15));
	exynos_pcie_phy_writel(ep->base, 0x61, PCIE_PHY_OFFSET(0x36));

	/* D0 uninit.. */
	exynos_pcie_phy_writel(ep->base, 0x44, PCIE_PHY_OFFSET(0x3D));

	/* 24MHz */
	exynos_pcie_phy_writel(ep->base, 0x94, PCIE_PHY_OFFSET(0x8));
	exynos_pcie_phy_writel(ep->base, 0xA7, PCIE_PHY_OFFSET(0x9));
	exynos_pcie_phy_writel(ep->base, 0x93, PCIE_PHY_OFFSET(0xA));
	exynos_pcie_phy_writel(ep->base, 0x6B, PCIE_PHY_OFFSET(0xC));
	exynos_pcie_phy_writel(ep->base, 0xA5, PCIE_PHY_OFFSET(0xF));
	exynos_pcie_phy_writel(ep->base, 0x34, PCIE_PHY_OFFSET(0x16));
	exynos_pcie_phy_writel(ep->base, 0xA3, PCIE_PHY_OFFSET(0x17));
	exynos_pcie_phy_writel(ep->base, 0xA7, PCIE_PHY_OFFSET(0x1A));
	exynos_pcie_phy_writel(ep->base, 0x71, PCIE_PHY_OFFSET(0x23));
	exynos_pcie_phy_writel(ep->base, 0x4C, PCIE_PHY_OFFSET(0x24));

	exynos_pcie_phy_writel(ep->base, 0x0E, PCIE_PHY_OFFSET(0x26));
	exynos_pcie_phy_writel(ep->base, 0x14, PCIE_PHY_OFFSET(0x7));
	exynos_pcie_phy_writel(ep->base, 0x48, PCIE_PHY_OFFSET(0x43));
	exynos_pcie_phy_writel(ep->base, 0x44, PCIE_PHY_OFFSET(0x44));
	exynos_pcie_phy_writel(ep->base, 0x03, PCIE_PHY_OFFSET(0x45));
	exynos_pcie_phy_writel(ep->base, 0xA7, PCIE_PHY_OFFSET(0x48));
	exynos_pcie_phy_writel(ep->base, 0x13, PCIE_PHY_OFFSET(0x54));
	exynos_pcie_phy_writel(ep->base, 0x04, PCIE_PHY_OFFSET(0x31));
	exynos_pcie_phy_writel(ep->base, 0, PCIE_PHY_OFFSET(0x32));

	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_COMMON_RESET,
			   PCIE_PHY_RESET, 0);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_MAC_RESET,
			   PCIE_MAC_RESET_MASK, PCIE_MAC_RESET);
	return 0;
}

static int exynos5433_pcie_phy_exit(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_L1SUB_CM_CON,
			   PCIE_REFCLK_GATING_EN, PCIE_REFCLK_GATING_EN);
	regmap_update_bits(ep->pmureg, EXYNOS5433_PMU_PCIE_PHY_OFFSET,
			   BIT(0), 0);
	return 0;
}

static const struct phy_ops exynos5433_phy_ops = {
	.init		= exynos5433_pcie_phy_init,
	.exit		= exynos5433_pcie_phy_exit,
	.owner		= THIS_MODULE,
};

static const struct exynos_pcie_phy_drvdata exynos5433_pcie_phy_drvdata = {
	.ops		= &exynos5433_phy_ops,
	.multi_region	= false,
};

/*
 * PCIe PHY of the Google Tensor (gs301) SoCs. Its configuration has to be
 * written while the controller holds the PHY in reset, so the controller does
 * its reset sequence around phy_power_on().
 */
#define GS301_PMU_PHY_ENABLE		BIT(0)
#define GS301_PMU_PHY_WAKE		BIT(10)

/* "phy" registers, the ones from 0x1000 on are per lane */
#define GS301_PHY_INPUT_CLK		0x032c
#define   GS301_PHY_INPUT_CLK_UNGATE	GENMASK(1, 0)
#define GS301_PHY_PLL			0x0a80
#define   GS301_PHY_PLL_LOCKED		BIT(0)
#define GS301_PHY_OC			0x140c
#define   GS301_PHY_OC_DONE		BIT(7)
#define GS301_PHY_CDR			0x15c0
#define   GS301_PHY_CDR_LOCKED		BIT(4)
#define GS301_PHY_LANE_SIZE		0x1000

/* "udbg" registers, one and two lane PHYs have different external PLLs */
#define GS301_UDBG_PLL_X1		0xc700
#define   GS301_UDBG_PLL_X1_ENABLE	BIT(0)
#define   GS301_UDBG_PLL_RESET_OVERRIDE	BIT(1)
#define GS301_UDBG_PLL_X2_STATUS		0xc704
#define   GS301_UDBG_PLL_X2_LOCKED	BIT(3)
#define GS301_UDBG_PLL_X2		0xc710
#define   GS301_UDBG_PLL_X2_DISABLE	BIT(1)
#define   GS301_UDBG_PLL_X2_L2_GATING	GENMASK(9, 8)
#define GS301_UDBG_PLL_X1_STATUS		0xc734
#define   GS301_UDBG_PLL_X1_LOCKED	BIT(2)
#define GS301_UDBG_POWER_GATING		0xc800
#define   GS301_UDBG_POWER_GATING_STATE	GENMASK(6, 5)

/* "soc" registers */
#define GS301_SOC_CLK			0x4000
#define   GS301_SOC_CLK_PHY		0x15
#define   GS301_SOC_CLK_SW_MASK		GENMASK(1, 0)	/* 0: oscillator */
#define GS301_SOC_REFCLK			0x4004
#define   GS301_SOC_REFCLK_ENABLE	GENMASK(1, 0)
#define   GS301_SOC_REFCLK_TCXO		BIT(2)
#define   GS301_SOC_REFCLK_EXT_PLL	GENMASK(5, 4)

struct gs301_phy_reg {
	u32 off;
	u32 val;
};

/* Common part of the PMA */
static const struct gs301_phy_reg gs301_pma_common[] = {
	{ 0x0000, 0x88 }, { 0x001C, 0x66 }, { 0x01F4, 0x00 }, { 0x0514, 0x59 },
	{ 0x051C, 0x11 }, { 0x062C, 0x0E }, { 0x0644, 0x22 }, { 0x0688, 0x03 },
	{ 0x06D4, 0x28 }, { 0x0788, 0x64 }, { 0x078C, 0x64 }, { 0x0790, 0x50 },
	{ 0x0794, 0x50 }, { 0x0944, 0x05 }, { 0x0948, 0x05 }, { 0x094C, 0x05 },
	{ 0x0950, 0x05 },
	/* 38.4 MHz reference clock from the external PLL */
	{ 0x0590, 0x02 }, { 0x07F8, 0xB0 }, { 0x0730, 0x08 },
	/* 7.68 us of delay in L1.2 */
	{ 0x0344, 0xC0 },
	/* no dependency on CLKREQ# in L1.2 */
	{ 0x0040, 0x04 }, { 0x0204, 0x03 }, { 0x02D4, 0x1F }, { 0x0358, 0x10 },
	/* ERIO on */
	{ 0x0018, 0x01 },
	/* lane common */
	{ 0x0514, 0x5B }, { 0x0608, 0x0C }, { 0x060C, 0x0F }, { 0x0610, 0x0F },
	{ 0x0614, 0x0F }, { 0x0618, 0x0F }, { 0x0510, 0x80 }, { 0x0688, 0x03 },
	{ 0x0644, 0x23 }, { 0x0624, 0x11 },
	/* PLL margin for ERIO (Gen1 & Gen2) */
	{ 0x0630, 0x0F }, { 0x06D0, 0x53 },
};

/* Each lane of the PMA */
static const struct gs301_phy_reg gs301_pma_lane[] = {
	{ 0x1140, 0x04 }, { 0x1144, 0x04 }, { 0x1148, 0x04 }, { 0x114C, 0x02 },
	{ 0x1150, 0x00 }, { 0x1154, 0x00 }, { 0x1158, 0x00 }, { 0x115C, 0x00 },
	{ 0x12CC, 0x1C }, { 0x12DC, 0x6C }, { 0x130C, 0x29 }, { 0x13B4, 0x2F },
	{ 0x1A64, 0x05 }, { 0x1A68, 0x05 }, { 0x1A84, 0x05 }, { 0x1A88, 0x05 },
	{ 0x1A98, 0x00 }, { 0x1A9C, 0x00 }, { 0x1AA8, 0x07 }, { 0x1AB8, 0x00 },
	{ 0x1ABC, 0x00 }, { 0x1AF8, 0x90 }, { 0x1B34, 0x03 }, { 0x1BB0, 0x03 },
	{ 0x1BB4, 0x03 }, { 0x1BC0, 0x06 }, { 0x1BC4, 0x06 }, { 0x1BE8, 0x01 },
	{ 0x1BF8, 0x04 }, { 0x1C98, 0x00 }, { 0x1CA4, 0x81 },
};

/* The one lane PHY, for a link that goes into the L1 substates */
static const struct gs301_phy_reg gs301_pma_x1[] = {
	{ 0x1B20, 0x02 }, { 0x1340, 0x23 }, { 0x002C, 0x3C },
};

static const struct gs301_phy_reg gs301_pcs[] = {
	{ 0x190, 0x100B0604 }, { 0x154, 0x000700D5 }, { 0x100, 0x16400000 },
	{ 0x104, 0x08600000 }, { 0x114, 0x18500000 }, { 0x124, 0x60700000 },
	{ 0x174, 0x00000007 }, { 0x178, 0x00000100 },
};

static const struct gs301_phy_reg gs301_pcs_x1[] = {
	{ 0x17C, 0x00000700 }, { 0x110, 0x01600202 },
};

static const struct gs301_phy_reg gs301_pcs_x2[] = {
	{ 0x17C, 0x00000010 },
};

static void gs301_phy_write_table(void __iomem *base,
				 const struct gs301_phy_reg *tbl, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		writel(tbl[i].val, base + tbl[i].off);
}

static void gs301_phy_update_bits(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static int gs301_phy_wait(void __iomem *reg, u32 mask)
{
	u32 val;

	return readl_poll_timeout(reg, val, val & mask, 10, 100000);
}

static int gs301_pcie_phy_init(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	return regmap_set_bits(ep->pmureg, ep->pmu_offset,
			       GS301_PMU_PHY_ENABLE | GS301_PMU_PHY_WAKE);
}

static int gs301_pcie_phy_exit(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	return regmap_clear_bits(ep->pmureg, ep->pmu_offset,
				 GS301_PMU_PHY_ENABLE);
}

/* Start the clocks, which the controller needs for its part of the reset */
static int gs301_pcie_phy_reset(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);
	void __iomem *udbg = ep->udbg_base;
	int ret;

	writel(GS301_SOC_CLK_PHY, ep->soc_base + GS301_SOC_CLK);
	writel(GS301_PHY_INPUT_CLK_UNGATE, ep->base + GS301_PHY_INPUT_CLK);

	if (ep->num_lanes > 1)
		gs301_phy_update_bits(udbg + GS301_UDBG_PLL_X2,
				     GS301_UDBG_PLL_X2_DISABLE, 0);
	else
		gs301_phy_update_bits(udbg + GS301_UDBG_PLL_X1, 0,
				     GS301_UDBG_PLL_X1_ENABLE);
	gs301_phy_update_bits(udbg + GS301_UDBG_PLL_X1,
			     GS301_UDBG_PLL_RESET_OVERRIDE, 0);

	if (ep->num_lanes > 1)
		ret = gs301_phy_wait(udbg + GS301_UDBG_PLL_X2_STATUS,
				    GS301_UDBG_PLL_X2_LOCKED);
	else
		ret = gs301_phy_wait(udbg + GS301_UDBG_PLL_X1_STATUS,
				    GS301_UDBG_PLL_X1_LOCKED);
	if (ret) {
		dev_err(&phy->dev, "external PLL did not lock\n");
		return ret;
	}

	gs301_phy_update_bits(ep->soc_base + GS301_SOC_REFCLK,
			     GS301_SOC_REFCLK_TCXO,
			     GS301_SOC_REFCLK_EXT_PLL | GS301_SOC_REFCLK_ENABLE);

	return 0;
}

static int gs301_pcie_phy_power_on(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);
	u32 lane;

	gs301_phy_write_table(ep->base, gs301_pma_common,
			     ARRAY_SIZE(gs301_pma_common));
	for (lane = 0; lane < ep->num_lanes; lane++)
		gs301_phy_write_table(ep->base + lane * GS301_PHY_LANE_SIZE,
				     gs301_pma_lane, ARRAY_SIZE(gs301_pma_lane));
	gs301_phy_write_table(ep->pcs_base, gs301_pcs, ARRAY_SIZE(gs301_pcs));

	if (ep->num_lanes > 1) {
		gs301_phy_write_table(ep->pcs_base, gs301_pcs_x2,
				     ARRAY_SIZE(gs301_pcs_x2));
	} else {
		gs301_phy_write_table(ep->base, gs301_pma_x1,
				     ARRAY_SIZE(gs301_pma_x1));
		gs301_phy_update_bits(ep->base + 0x1350, 0, BIT(0));
		gs301_phy_write_table(ep->pcs_base, gs301_pcs_x1,
				     ARRAY_SIZE(gs301_pcs_x1));
	}

	return 0;
}

/* Wait for the calibration, once the controller has ended the reset */
static int gs301_pcie_phy_calibrate(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);
	void __iomem *base = ep->base;
	u32 lane;
	int ret;

	ret = gs301_phy_wait(base + GS301_PHY_PLL, GS301_PHY_PLL_LOCKED);
	for (lane = 0; !ret && lane < ep->num_lanes; lane++) {
		ret = gs301_phy_wait(base + GS301_PHY_CDR, GS301_PHY_CDR_LOCKED);
		if (!ret)
			ret = gs301_phy_wait(base + GS301_PHY_OC,
					    GS301_PHY_OC_DONE);
		base += GS301_PHY_LANE_SIZE;
	}
	if (ret) {
		dev_err(&phy->dev, "calibration did not finish\n");
		return ret;
	}

	/* An endpoint may run from the reference clock while the link is off */
	if (ep->num_lanes > 1) {
		gs301_phy_update_bits(ep->udbg_base + GS301_UDBG_PLL_X2,
				     GS301_UDBG_PLL_X2_L2_GATING, 0);
		gs301_phy_update_bits(ep->udbg_base + GS301_UDBG_POWER_GATING,
				     GS301_UDBG_POWER_GATING_STATE, 0);
	}

	writel(0, ep->base + GS301_PHY_INPUT_CLK);

	return 0;
}

/*
 * The clock of the PHY stops without a link, and accesses to the controller
 * hang then. Run it from the oscillator.
 */
static int gs301_pcie_phy_power_off(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	gs301_phy_update_bits(ep->soc_base + GS301_SOC_CLK,
			     GS301_SOC_CLK_SW_MASK, 0);

	return 0;
}

static const struct phy_ops gs301_phy_ops = {
	.init		= gs301_pcie_phy_init,
	.exit		= gs301_pcie_phy_exit,
	.reset		= gs301_pcie_phy_reset,
	.power_on	= gs301_pcie_phy_power_on,
	.calibrate	= gs301_pcie_phy_calibrate,
	.power_off	= gs301_pcie_phy_power_off,
	.owner		= THIS_MODULE,
};

static const struct exynos_pcie_phy_drvdata gs301_pcie_phy_drvdata = {
	.ops		= &gs301_phy_ops,
	.multi_region	= true,
};

static const struct of_device_id exynos_pcie_phy_match[] = {
	{
		.compatible = "samsung,exynos5433-pcie-phy",
		.data = &exynos5433_pcie_phy_drvdata,
	},
	{
		.compatible = "google,gs301-pcie-phy",
		.data = &gs301_pcie_phy_drvdata,
	},
	{},
};

static int exynos_pcie_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_pcie_phy *exynos_phy;
	struct phy *generic_phy;
	struct phy_provider *phy_provider;
	struct clk_bulk_data *clks;
	int ret;

	exynos_phy = devm_kzalloc_obj(dev, *exynos_phy);
	if (!exynos_phy)
		return -ENOMEM;

	exynos_phy->drvdata = of_device_get_match_data(dev);
	if (!exynos_phy->drvdata)
		return -EINVAL;

	exynos_phy->pmureg = syscon_regmap_lookup_by_phandle(dev->of_node,
							"samsung,pmu-syscon");
	if (IS_ERR(exynos_phy->pmureg))
		return dev_err_probe(dev, PTR_ERR(exynos_phy->pmureg),
				     "PMU regmap lookup failed\n");

	if (exynos_phy->drvdata->multi_region) {
		exynos_phy->base =
			devm_platform_ioremap_resource_byname(pdev, "phy");
		if (IS_ERR(exynos_phy->base))
			return PTR_ERR(exynos_phy->base);

		exynos_phy->pcs_base =
			devm_platform_ioremap_resource_byname(pdev, "pcs");
		if (IS_ERR(exynos_phy->pcs_base))
			return PTR_ERR(exynos_phy->pcs_base);

		exynos_phy->soc_base =
			devm_platform_ioremap_resource_byname(pdev, "soc");
		if (IS_ERR(exynos_phy->soc_base))
			return PTR_ERR(exynos_phy->soc_base);

		exynos_phy->udbg_base =
			devm_platform_ioremap_resource_byname(pdev, "udbg");
		if (IS_ERR(exynos_phy->udbg_base))
			return PTR_ERR(exynos_phy->udbg_base);

		if (of_property_read_u32(dev->of_node, "samsung,pmu-offset",
					 &exynos_phy->pmu_offset))
			return dev_err_probe(dev, -EINVAL,
					     "missing samsung,pmu-offset\n");

		ret = devm_clk_bulk_get_all_enabled(dev, &clks);
		if (ret < 0)
			return dev_err_probe(dev, ret, "failed to get clocks\n");

		exynos_phy->num_lanes = 1;
		of_property_read_u32(dev->of_node, "num-lanes",
				     &exynos_phy->num_lanes);
	} else {
		exynos_phy->base = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(exynos_phy->base))
			return PTR_ERR(exynos_phy->base);

		exynos_phy->fsysreg = syscon_regmap_lookup_by_phandle(
				dev->of_node, "samsung,fsys-sysreg");
		if (IS_ERR(exynos_phy->fsysreg))
			return dev_err_probe(dev, PTR_ERR(exynos_phy->fsysreg),
					     "FSYS sysreg regmap lookup failed\n");
	}

	generic_phy = devm_phy_create(dev, dev->of_node, exynos_phy->drvdata->ops);
	if (IS_ERR(generic_phy)) {
		dev_err(dev, "failed to create PHY\n");
		return PTR_ERR(generic_phy);
	}

	phy_set_drvdata(generic_phy, exynos_phy);
	phy_provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(phy_provider);
}

static struct platform_driver exynos_pcie_phy_driver = {
	.probe	= exynos_pcie_phy_probe,
	.driver = {
		.of_match_table	= exynos_pcie_phy_match,
		.name		= "exynos_pcie_phy",
		.suppress_bind_attrs = true,
	}
};
builtin_platform_driver(exynos_pcie_phy_driver);
