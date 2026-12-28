// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos and Google Tensor SoC series PCIe PHY driver
 *
 * Copyright (C) 2017-2020 Samsung Electronics Co., Ltd.
 * Jaehoon Chung <jh80.chung@samsung.com>
 */

#include <linux/clk.h>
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

/* For Exynos pcie phy */
struct exynos_pcie_phy {
	void __iomem *base;
	void __iomem *pcs_base;
	void __iomem *soc_base;
	void __iomem *udbg_base;
	struct regmap *pmureg;
	struct regmap *fsysreg;
	u32 pmu_offset;
	u32 num_lanes;
	const char *failed_step;
};

struct exynos_pcie_phy_drvdata {
	const struct phy_ops *ops;
	int (*get_resources)(struct platform_device *pdev,
			     struct exynos_pcie_phy *ep);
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

static int exynos5433_pcie_phy_get_resources(struct platform_device *pdev,
					     struct exynos_pcie_phy *ep)
{
	struct device *dev = &pdev->dev;

	ep->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ep->base))
		return PTR_ERR(ep->base);

	ep->fsysreg = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "samsung,fsys-sysreg");
	if (IS_ERR(ep->fsysreg))
		return dev_err_probe(dev, PTR_ERR(ep->fsysreg),
				     "failed to get FSYS sysreg\n");

	return 0;
}

static const struct exynos_pcie_phy_drvdata exynos5433_pcie_phy_drvdata = {
	.ops		= &exynos5433_phy_ops,
	.get_resources	= exynos5433_pcie_phy_get_resources,
};

#define GS301_PMU_PHY_ENABLE		BIT(0)
#define GS301_PMU_PHY_WAKE		BIT(10)

#define GS301_PHY_INPUT_CLK		0x032c
#define   GS301_PHY_INPUT_CLK_UNGATE	GENMASK(1, 0)
#define GS301_PHY_PLL			0x0a80
#define   GS301_PHY_PLL_LOCKED		BIT(0)
#define GS301_PHY_X1_CTRL		0x1350
#define   GS301_PHY_X1_CTRL_ENABLE	BIT(0)
#define GS301_PHY_OC			0x140c
#define   GS301_PHY_OC_DONE		BIT(7)
#define GS301_PHY_CDR			0x15c0
#define   GS301_PHY_CDR_LOCKED		BIT(4)
#define GS301_PHY_LANE_SIZE		0x1000

#define GS301_UDBG_PLL_CTRL		0xc700	/* reset is for X1 and X2 */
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
#define   GS301_UDBG_POWER_GATING_X1	0x421

#define GS301_SOC_CLK			0x4000
#define   GS301_SOC_CLK_PHY		0x15
#define   GS301_SOC_CLK_SW_MASK		GENMASK(1, 0)	/* 0: oscillator */
#define GS301_SOC_REFCLK			0x4004
#define   GS301_SOC_REFCLK_TCXO		BIT(2)
#define   GS301_SOC_REFCLK_EXT_PLL	GENMASK(5, 4)

struct gs301_phy_reg {
	u32 off;
	u32 val;
};

/* In the order of the vendor driver, which writes some registers twice */
static const struct gs301_phy_reg gs301_pma_common[] = {
	{ 0x0000, 0x88 },
	{ 0x001c, 0x66 },
	{ 0x01f4, 0x00 },
	{ 0x0514, 0x59 },
	{ 0x051c, 0x11 },
	{ 0x062c, 0x0e },
	{ 0x0644, 0x22 },
	{ 0x0688, 0x03 },
	{ 0x06d4, 0x28 },
	{ 0x0788, 0x64 },
	{ 0x078c, 0x64 },
	{ 0x0790, 0x50 },
	{ 0x0794, 0x50 },
	{ 0x0944, 0x05 },
	{ 0x0948, 0x05 },
	{ 0x094c, 0x05 },
	{ 0x0950, 0x05 },
	{ 0x0590, 0x02 },
	{ 0x07f8, 0xb0 },
	{ 0x0730, 0x08 },
	{ 0x0344, 0xc0 },
	{ 0x0040, 0x04 },
	{ 0x0204, 0x03 },
	{ 0x02d4, 0x1f },
	{ 0x0358, 0x10 },
	{ 0x0018, 0x01 },
	{ 0x0514, 0x5b },
	{ 0x0608, 0x0c },
	{ 0x060c, 0x0f },
	{ 0x0610, 0x0f },
	{ 0x0614, 0x0f },
	{ 0x0618, 0x0f },
	{ 0x0510, 0x80 },
	{ 0x0688, 0x03 },
	{ 0x0644, 0x23 },
	{ 0x0624, 0x11 },
	{ 0x0630, 0x0f },
	{ 0x06d0, 0x53 },
};

static const struct gs301_phy_reg gs301_pma_lane[] = {
	{ 0x1140, 0x04 },
	{ 0x1144, 0x04 },
	{ 0x1148, 0x04 },
	{ 0x114c, 0x02 },
	{ 0x1150, 0x00 },
	{ 0x1154, 0x00 },
	{ 0x1158, 0x00 },
	{ 0x115c, 0x00 },
	{ 0x12cc, 0x1c },
	{ 0x12dc, 0x6c },
	{ 0x130c, 0x29 },
	{ 0x13b4, 0x2f },
	{ 0x1a64, 0x05 },
	{ 0x1a68, 0x05 },
	{ 0x1a84, 0x05 },
	{ 0x1a88, 0x05 },
	{ 0x1a98, 0x00 },
	{ 0x1a9c, 0x00 },
	{ 0x1aa8, 0x07 },
	{ 0x1ab8, 0x00 },
	{ 0x1abc, 0x00 },
	{ 0x1af8, 0x90 },
	{ 0x1b34, 0x03 },
	{ 0x1bb0, 0x03 },
	{ 0x1bb4, 0x03 },
	{ 0x1bc0, 0x06 },
	{ 0x1bc4, 0x06 },
	{ 0x1be8, 0x01 },
	{ 0x1bf8, 0x04 },
	{ 0x1c98, 0x00 },
	{ 0x1ca4, 0x81 },
};

static const struct gs301_phy_reg gs301_pma_x2[] = {
	{ 0x0510, 0x81 },
};

/* The x1 PHY connects to a Broadcom Wi-Fi chip, whose L1SS exit needs this */
static const struct gs301_phy_reg gs301_pma_x1[] = {
	{ 0x1b20, 0x02 },
	{ 0x1340, 0x23 },
	{ 0x002c, 0x3c },
};

static const struct gs301_phy_reg gs301_pcs[] = {
	{ 0x190, 0x100b0604 },
	{ 0x154, 0x000700d5 },
	{ 0x100, 0x16400000 },
	{ 0x104, 0x08600000 },
	{ 0x114, 0x18500000 },
	{ 0x124, 0x60700000 },
	{ 0x174, 0x00000007 },
	{ 0x178, 0x00000100 },
};

static const struct gs301_phy_reg gs301_pcs_x1[] = {
	{ 0x17c, 0x00000700 },
	{ 0x110, 0x01600202 },
};

static const struct gs301_phy_reg gs301_pcs_x2[] = {
	{ 0x17c, 0x00000010 },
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
	writel((readl(reg) & ~mask) | (val & mask), reg);
}

/* The controller tries again, so do not report the same failure each time */
static int gs301_phy_wait(struct phy *phy, void __iomem *reg, u32 mask,
			 const char *name)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);
	u32 val;
	int ret;

	ret = readl_poll_timeout(reg, val, val & mask, 10, 100000);
	if (ret && ep->failed_step != name) {
		dev_err(&phy->dev, "%s timed out\n", name);
		ep->failed_step = name;
	}

	return ret;
}

static int gs301_pcie_phy_init(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	return regmap_set_bits(ep->pmureg, ep->pmu_offset,
			       GS301_PMU_PHY_ENABLE | GS301_PMU_PHY_WAKE);
}

/* The wake bit stays set, the vendor driver does not clear it either */
static int gs301_pcie_phy_exit(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	return regmap_clear_bits(ep->pmureg, ep->pmu_offset,
				 GS301_PMU_PHY_ENABLE);
}

/* The controller's registers run from this clock too */
static void gs301_phy_select_osc(struct exynos_pcie_phy *ep)
{
	gs301_phy_update_bits(ep->soc_base + GS301_SOC_CLK,
			     GS301_SOC_CLK_SW_MASK, 0);
}

/* Start clocks for the controller's reset sequence */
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
		gs301_phy_update_bits(udbg + GS301_UDBG_PLL_CTRL,
				     GS301_UDBG_PLL_X1_ENABLE,
				     GS301_UDBG_PLL_X1_ENABLE);
	gs301_phy_update_bits(udbg + GS301_UDBG_PLL_CTRL,
			     GS301_UDBG_PLL_RESET_OVERRIDE, 0);

	if (ep->num_lanes > 1)
		ret = gs301_phy_wait(phy, udbg + GS301_UDBG_PLL_X2_STATUS,
				    GS301_UDBG_PLL_X2_LOCKED, "external PLL");
	else
		ret = gs301_phy_wait(phy, udbg + GS301_UDBG_PLL_X1_STATUS,
				    GS301_UDBG_PLL_X1_LOCKED, "external PLL");
	if (ret)
		goto err_clocks;

	gs301_phy_update_bits(ep->soc_base + GS301_SOC_REFCLK,
			     GS301_SOC_REFCLK_TCXO, 0);
	gs301_phy_update_bits(ep->soc_base + GS301_SOC_REFCLK,
			     GS301_SOC_REFCLK_EXT_PLL,
			     GS301_SOC_REFCLK_EXT_PLL);

	return 0;

err_clocks:
	if (ep->num_lanes > 1)
		gs301_phy_update_bits(udbg + GS301_UDBG_PLL_X2,
				     GS301_UDBG_PLL_X2_DISABLE,
				     GS301_UDBG_PLL_X2_DISABLE);
	else
		gs301_phy_update_bits(udbg + GS301_UDBG_PLL_CTRL,
				     GS301_UDBG_PLL_X1_ENABLE, 0);
	writel(0, ep->base + GS301_PHY_INPUT_CLK);
	gs301_phy_select_osc(ep);

	return ret;
}

/* Called while the controller holds the PHY in reset */
static int gs301_pcie_phy_power_on(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);
	u32 lane;

	if (ep->num_lanes > 1)
		gs301_phy_write_table(ep->base, gs301_pma_x2,
				     ARRAY_SIZE(gs301_pma_x2));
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
		gs301_phy_update_bits(ep->base + GS301_PHY_X1_CTRL,
				     GS301_PHY_X1_CTRL_ENABLE,
				     GS301_PHY_X1_CTRL_ENABLE);
		gs301_phy_write_table(ep->pcs_base, gs301_pcs_x1,
				     ARRAY_SIZE(gs301_pcs_x1));
	}

	return 0;
}

static int gs301_pcie_phy_calibrate(struct phy *phy)
{
	static const char * const oc_names[] = {
		"offset calibration of lane 0",
		"offset calibration of lane 1",
	};
	static const char * const cdr_names[] = {
		"clock recovery of lane 0",
		"clock recovery of lane 1",
	};
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);
	void __iomem *base = ep->base;
	u32 lane;
	int ret;

	ret = gs301_phy_wait(phy, base + GS301_PHY_PLL, GS301_PHY_PLL_LOCKED,
			    "PLL");
	if (ret)
		goto out;

	for (lane = 0; lane < ep->num_lanes; lane++) {
		ret = gs301_phy_wait(phy, base + GS301_PHY_CDR,
				    GS301_PHY_CDR_LOCKED, cdr_names[lane]);
		if (ret)
			goto out;

		ret = gs301_phy_wait(phy, base + GS301_PHY_OC, GS301_PHY_OC_DONE,
				    oc_names[lane]);
		if (ret)
			goto out;

		base += GS301_PHY_LANE_SIZE;
	}
	ep->failed_step = NULL;

	if (ep->num_lanes > 1) {
		gs301_phy_update_bits(ep->udbg_base + GS301_UDBG_PLL_X2,
				     GS301_UDBG_PLL_X2_L2_GATING,
				     GS301_UDBG_PLL_X2_L2_GATING);
		gs301_phy_update_bits(ep->udbg_base + GS301_UDBG_POWER_GATING,
				     GS301_UDBG_POWER_GATING_STATE, 0);
	} else {
		writel(GS301_UDBG_POWER_GATING_X1,
		       ep->udbg_base + GS301_UDBG_POWER_GATING);
	}

out:
	writel(0, ep->base + GS301_PHY_INPUT_CLK);

	return ret;
}

/* PHY clock stops without link; run it from the oscillator */
static int gs301_pcie_phy_power_off(struct phy *phy)
{
	gs301_phy_select_osc(phy_get_drvdata(phy));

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

static int gs301_pcie_phy_get_resources(struct platform_device *pdev,
				       struct exynos_pcie_phy *ep)
{
	struct device *dev = &pdev->dev;
	struct clk_bulk_data *clks;
	int ret;

	ep->base = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(ep->base))
		return PTR_ERR(ep->base);

	ep->pcs_base = devm_platform_ioremap_resource_byname(pdev, "pcs");
	if (IS_ERR(ep->pcs_base))
		return PTR_ERR(ep->pcs_base);

	ep->soc_base = devm_platform_ioremap_resource_byname(pdev, "soc");
	if (IS_ERR(ep->soc_base))
		return PTR_ERR(ep->soc_base);

	ep->udbg_base = devm_platform_ioremap_resource_byname(pdev, "udbg");
	if (IS_ERR(ep->udbg_base))
		return PTR_ERR(ep->udbg_base);

	ret = of_property_read_u32(dev->of_node, "samsung,pmu-offset",
				   &ep->pmu_offset);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read samsung,pmu-offset\n");

	ret = of_property_read_u32(dev->of_node, "num-lanes", &ep->num_lanes);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read num-lanes\n");
	if (ep->num_lanes != 1 && ep->num_lanes != 2)
		return dev_err_probe(dev, -EINVAL, "invalid num-lanes %u\n",
				     ep->num_lanes);

	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "failed to get or enable clocks\n");

	return 0;
}

static const struct exynos_pcie_phy_drvdata gs301_pcie_phy_drvdata = {
	.ops		= &gs301_phy_ops,
	.get_resources	= gs301_pcie_phy_get_resources,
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
	const struct exynos_pcie_phy_drvdata *drvdata;
	struct device *dev = &pdev->dev;
	struct exynos_pcie_phy *exynos_phy;
	struct phy *generic_phy;
	struct phy_provider *phy_provider;
	int ret;

	exynos_phy = devm_kzalloc_obj(dev, *exynos_phy);
	if (!exynos_phy)
		return -ENOMEM;

	drvdata = of_device_get_match_data(dev);
	if (!drvdata)
		return -EINVAL;

	exynos_phy->pmureg = syscon_regmap_lookup_by_phandle(dev->of_node,
							"samsung,pmu-syscon");
	if (IS_ERR(exynos_phy->pmureg))
		return dev_err_probe(dev, PTR_ERR(exynos_phy->pmureg),
				     "PMU regmap lookup failed\n");

	ret = drvdata->get_resources(pdev, exynos_phy);
	if (ret)
		return ret;

	generic_phy = devm_phy_create(dev, dev->of_node, drvdata->ops);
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
