// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for Samsung Exynos SoCs
 *
 * Copyright (C) 2013-2020 Samsung Electronics Co., Ltd.
 *		https://www.samsung.com
 *
 * Author: Jingoo Han <jg1.han@samsung.com>
 *	   Jaehoon Chung <jh80.chung@samsung.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pci-pwrctrl.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/phy/phy.h>
#include <linux/regulator/consumer.h>
#include <linux/module.h>

#include "pcie-designware.h"

#define to_exynos_pcie(x)	dev_get_drvdata((x)->dev)

/* PCIe ELBI registers */
#define PCIE_IRQ_PULSE			0x000
#define IRQ_INTA_ASSERT			BIT(0)
#define IRQ_INTB_ASSERT			BIT(2)
#define IRQ_INTC_ASSERT			BIT(4)
#define IRQ_INTD_ASSERT			BIT(6)
#define PCIE_IRQ_LEVEL			0x004
#define PCIE_IRQ_SPECIAL		0x008
#define PCIE_IRQ_EN_PULSE		0x00c
#define PCIE_IRQ_EN_LEVEL		0x010
#define PCIE_IRQ_EN_SPECIAL		0x014
#define PCIE_SW_WAKE			0x018
#define PCIE_BUS_EN			BIT(1)
#define PCIE_CORE_RESET			0x01c
#define PCIE_CORE_RESET_ENABLE		BIT(0)
#define PCIE_STICKY_RESET		0x020
#define PCIE_NONSTICKY_RESET		0x024
#define PCIE_APP_INIT_RESET		0x028
#define PCIE_APP_LTSSM_ENABLE		0x02c
#define PCIE_ELBI_RDLH_LINKUP		0x074
#define PCIE_ELBI_XMLH_LINKUP		BIT(4)
#define PCIE_ELBI_LTSSM_ENABLE		0x1
#define PCIE_ELBI_SLV_AWMISC		0x11c
#define PCIE_ELBI_SLV_ARMISC		0x120
#define PCIE_ELBI_SLV_DBI_ENABLE	BIT(21)

/* ELBI registers of the Google Tensor (gs301) controller */
#define GS301_PCIE_IRQ0			0x0000
#define   GS301_PCIE_IRQ0_PM_TO_ACK	BIT(29)
#define GS301_PCIE_IRQ2			0x0008
#define   GS301_PCIE_IRQ2_MSI_RISING	BIT(17)
#define GS301_PCIE_IRQ0_EN		0x0010
#define GS301_PCIE_IRQ1_EN		0x0014
#define GS301_PCIE_IRQ2_EN		0x0018
#define GS301_PCIE_APP_LTSSM_ENABLE	0x0054
#define GS301_PCIE_APP_REQ_EXIT_L1	0x006c
#define GS301_PCIE_APP_XFER_PENDING	0x0074
#define GS301_PCIE_DEVICE_TYPE		0x0080
#define   GS301_PCIE_DEVICE_TYPE_RC	0x4
#define GS301_PCIE_XMIT_PME_TURNOFF	0x0118
#define GS301_PCIE_LTSSM_STATE		0x02c8
#define   GS301_PCIE_LTSSM_STATE_MASK	GENMASK(5, 0)
#define GS301_PCIE_LINKDOWN_RST_CTRL	0x03a0
#define   GS301_PCIE_LINKDOWN_RST_MANUAL	BIT(1)
#define GS301_PCIE_SOFT_RESET		0x03a4	/* all bits are active low */
#define   GS301_PCIE_SOFT_RESET_PWR	BIT(1)
#define   GS301_PCIE_SOFT_RESET_NON_STICKY BIT(3)
#define   GS301_PCIE_SOFT_RESET_MASK	GENMASK(3, 0)
#define GS301_PCIE_QCH_SEL		0x03a8
#define   GS301_PCIE_QCH_CLOCK_GATING	GENMASK(11, 0)
#define GS301_PCIE_L1_EXIT_CTRL		0x03bc
#define   GS301_PCIE_L1_EXIT_AUTO	BIT(0)
#define   GS301_PCIE_L1_REQ_NAK_MASTER	BIT(4)
#define GS301_PCIE_SLV_PEND_SEL_NAK	0x03d8
#define GS301_PCIE_MSTR_PEND_SEL_NAK	0x0474
#define GS301_PCIE_DBI_L1_EXIT_DISABLE	0x1078
#define GS301_PCIE_PMA_RST_PCS		0x1400
#define GS301_PCIE_PMA_RST_PHY		0x1404
#define GS301_PCIE_PMA_RST_CMN		0x1408

/* DBI registers of the Google Tensor (gs301) controller */
#define GS301_PCIE_AUX_CLK_FREQ		0xb40
#define   GS301_PCIE_AUX_CLK_FREQ_MHZ	26

/* The endpoint has the reference clock again this long after CLKREQ# */
#define GS301_PCIE_T_POWER_ON_US		200

#define GS301_PCIE_PERST_WAIT_US		20000	/* PERST# high to training */
#define GS301_PCIE_POLL_US		10
#define GS301_PCIE_L2_TIMEOUT_US		20000
#define GS301_PCIE_LINK_TIMEOUT_US	100000
#define GS301_PCIE_SPEED_CHANGE_US	3000
#define GS301_PCIE_LINK_ATTEMPTS		10

struct exynos_pcie;

struct exynos_pcie_drvdata {
	const struct dw_pcie_ops	*dw_pcie_ops;
	const struct dw_pcie_host_ops	*host_ops;
	irq_handler_t			irq_handler;
	int (*init)(struct exynos_pcie *ep);
	void (*exit)(struct exynos_pcie *ep);
	int (*suspend)(struct exynos_pcie *ep);
	int (*resume)(struct exynos_pcie *ep);
};

struct exynos_pcie {
	struct dw_pcie			pci;
	const struct exynos_pcie_drvdata *drvdata;
	struct clk_bulk_data		*clks;
	int				num_clks;
	struct phy			*phy;
	struct regulator_bulk_data	supplies[2];	/* exynos5433 */
	/* gs301 */
	struct gpio_desc		*perst;
	bool				link_off;	/* and PERST# is asserted */
	bool				in_reset;	/* registers can't be accessed */
	bool				resume_link;	/* suspend took the link down */
	bool				runtime_pm;	/* used by the endpoint */
};

static void exynos_pcie_writel(void __iomem *base, u32 val, u32 reg)
{
	writel(val, base + reg);
}

static u32 exynos_pcie_readl(void __iomem *base, u32 reg)
{
	return readl(base + reg);
}

static void exynos_pcie_sideband_dbi_w_mode(struct exynos_pcie *ep, bool on)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_SLV_AWMISC);
	if (on)
		val |= PCIE_ELBI_SLV_DBI_ENABLE;
	else
		val &= ~PCIE_ELBI_SLV_DBI_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_ELBI_SLV_AWMISC);
}

static void exynos_pcie_sideband_dbi_r_mode(struct exynos_pcie *ep, bool on)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_SLV_ARMISC);
	if (on)
		val |= PCIE_ELBI_SLV_DBI_ENABLE;
	else
		val &= ~PCIE_ELBI_SLV_DBI_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_ELBI_SLV_ARMISC);
}

static void exynos_pcie_assert_core_reset(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_CORE_RESET);
	val &= ~PCIE_CORE_RESET_ENABLE;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_CORE_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_STICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_NONSTICKY_RESET);
}

static void exynos_pcie_deassert_core_reset(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_CORE_RESET);
	val |= PCIE_CORE_RESET_ENABLE;

	exynos_pcie_writel(pci->elbi_base, val, PCIE_CORE_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_STICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_NONSTICKY_RESET);
	exynos_pcie_writel(pci->elbi_base, 1, PCIE_APP_INIT_RESET);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_APP_INIT_RESET);
}

static int exynos_pcie_start_link(struct dw_pcie *pci)
{
	u32 val;

	val = exynos_pcie_readl(pci->elbi_base, PCIE_SW_WAKE);
	val &= ~PCIE_BUS_EN;
	exynos_pcie_writel(pci->elbi_base, val, PCIE_SW_WAKE);

	/* assert LTSSM enable */
	exynos_pcie_writel(pci->elbi_base, PCIE_ELBI_LTSSM_ENABLE,
			  PCIE_APP_LTSSM_ENABLE);
	return 0;
}

static void exynos_pcie_clear_irq_pulse(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;

	u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_IRQ_PULSE);

	exynos_pcie_writel(pci->elbi_base, val, PCIE_IRQ_PULSE);
}

static irqreturn_t exynos_pcie_irq_handler(int irq, void *arg)
{
	struct exynos_pcie *ep = arg;

	exynos_pcie_clear_irq_pulse(ep);
	return IRQ_HANDLED;
}

static void exynos_pcie_enable_irq_pulse(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;

	u32 val = IRQ_INTA_ASSERT | IRQ_INTB_ASSERT |
		  IRQ_INTC_ASSERT | IRQ_INTD_ASSERT;

	exynos_pcie_writel(pci->elbi_base, val, PCIE_IRQ_EN_PULSE);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_IRQ_EN_LEVEL);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_IRQ_EN_SPECIAL);
}

static u32 exynos_pcie_read_dbi(struct dw_pcie *pci, void __iomem *base,
				u32 reg, size_t size)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	u32 val;

	exynos_pcie_sideband_dbi_r_mode(ep, true);
	dw_pcie_read(base + reg, size, &val);
	exynos_pcie_sideband_dbi_r_mode(ep, false);
	return val;
}

static void exynos_pcie_write_dbi(struct dw_pcie *pci, void __iomem *base,
				  u32 reg, size_t size, u32 val)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	exynos_pcie_sideband_dbi_w_mode(ep, true);
	dw_pcie_write(base + reg, size, val);
	exynos_pcie_sideband_dbi_w_mode(ep, false);
}

static int exynos_pcie_rd_own_conf(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 *val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	*val = dw_pcie_read_dbi(pci, where, size);
	return PCIBIOS_SUCCESSFUL;
}

static int exynos_pcie_wr_own_conf(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 val)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	dw_pcie_write_dbi(pci, where, size, val);
	return PCIBIOS_SUCCESSFUL;
}

static struct pci_ops exynos_pci_ops = {
	.read = exynos_pcie_rd_own_conf,
	.write = exynos_pcie_wr_own_conf,
};

static bool exynos_pcie_link_up(struct dw_pcie *pci)
{
	u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_ELBI_RDLH_LINKUP);

	return val & PCIE_ELBI_XMLH_LINKUP;
}

static int exynos_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	pp->bridge->ops = &exynos_pci_ops;

	exynos_pcie_assert_core_reset(ep);

	phy_init(ep->phy);
	phy_power_on(ep->phy);

	exynos_pcie_deassert_core_reset(ep);
	exynos_pcie_enable_irq_pulse(ep);

	return 0;
}

static void exynos_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct exynos_pcie *ep = to_exynos_pcie(to_dw_pcie_from_pp(pp));

	exynos_pcie_assert_core_reset(ep);
	phy_power_off(ep->phy);
	phy_exit(ep->phy);
}

static const struct dw_pcie_host_ops exynos_pcie_host_ops = {
	.init = exynos_pcie_host_init,
	.deinit = exynos_pcie_host_deinit,
};

static int exynos_add_pcie_port(struct exynos_pcie *ep,
				       struct platform_device *pdev)
{
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	struct device *dev = &pdev->dev;
	int ret;

	pp->irq = platform_get_irq(pdev, 0);
	if (pp->irq < 0)
		return pp->irq;

	ret = devm_request_irq(dev, pp->irq, ep->drvdata->irq_handler,
			       IRQF_SHARED, "exynos-pcie", ep);
	if (ret) {
		dev_err(dev, "failed to request irq\n");
		return ret;
	}

	pp->ops = ep->drvdata->host_ops;
	pp->msi_irq[0] = -ENODEV;

	ret = dw_pcie_host_init(pp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize host\n");

	return 0;
}

static const struct dw_pcie_ops dw_pcie_ops = {
	.read_dbi = exynos_pcie_read_dbi,
	.write_dbi = exynos_pcie_write_dbi,
	.link_up = exynos_pcie_link_up,
	.start_link = exynos_pcie_start_link,
};

static int exynos5433_pcie_init(struct exynos_pcie *ep)
{
	int ret;

	ep->supplies[0].supply = "vdd18";
	ep->supplies[1].supply = "vdd10";
	ret = devm_regulator_bulk_get(ep->pci.dev, ARRAY_SIZE(ep->supplies),
				      ep->supplies);
	if (ret)
		return ret;

	return regulator_bulk_enable(ARRAY_SIZE(ep->supplies), ep->supplies);
}

static void exynos5433_pcie_exit(struct exynos_pcie *ep)
{
	regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);
}

static int exynos5433_pcie_suspend(struct exynos_pcie *ep)
{
	exynos_pcie_host_deinit(&ep->pci.pp);
	regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);

	return 0;
}

static int exynos5433_pcie_resume(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ep->supplies), ep->supplies);
	if (ret)
		return ret;

	/* exynos_pcie_host_init controls ep->phy */
	exynos_pcie_host_init(pp);
	dw_pcie_setup_rc(pp);
	exynos_pcie_start_link(pci);
	return dw_pcie_wait_for_link(pci);
}

static const struct exynos_pcie_drvdata exynos5433_pcie_drvdata = {
	.dw_pcie_ops	= &dw_pcie_ops,
	.host_ops	= &exynos_pcie_host_ops,
	.irq_handler	= exynos_pcie_irq_handler,
	.init		= exynos5433_pcie_init,
	.exit		= exynos5433_pcie_exit,
	.suspend	= exynos5433_pcie_suspend,
	.resume		= exynos5433_pcie_resume,
};

static irqreturn_t gs301_pcie_irq_handler(int irq, void *arg)
{
	struct exynos_pcie *ep = arg;
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	u32 val, ctrl, off;

	if (READ_ONCE(ep->in_reset))
		return IRQ_NONE;

	val = readl(pci->elbi_base + GS301_PCIE_IRQ2);
	if (!val)
		return IRQ_NONE;

	writel(val, pci->elbi_base + GS301_PCIE_IRQ2);
	if (!(val & GS301_PCIE_IRQ2_MSI_RISING))
		return IRQ_HANDLED;

	dw_handle_msi_irq(pp);

	/*
	 * The interrupt latches the rising edge of the MSI receiver's output,
	 * which stays high if another MSI came in meanwhile. Mask and unmask
	 * the vectors to get a new edge for that one.
	 */
	for (ctrl = 0; ctrl < pp->num_vectors / MAX_MSI_IRQS_PER_CTRL; ctrl++) {
		off = ctrl * MSI_REG_CTRL_BLOCK_SIZE;
		dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK + off, ~0);
		dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK + off,
				   pp->irq_mask[ctrl]);
	}

	return IRQ_HANDLED;
}

static enum dw_pcie_ltssm gs301_pcie_get_ltssm(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	/* The registers may not be clocked while the PHY is off */
	if (ep->link_off)
		return DW_PCIE_LTSSM_DETECT_QUIET;

	return FIELD_GET(GS301_PCIE_LTSSM_STATE_MASK,
			 readl(pci->elbi_base + GS301_PCIE_LTSSM_STATE));
}

static bool gs301_pcie_link_up(struct dw_pcie *pci)
{
	enum dw_pcie_ltssm ltssm = gs301_pcie_get_ltssm(pci);

	/* An access brings an idle link back from L1 through Recovery */
	return ltssm >= DW_PCIE_LTSSM_RCVRY_LOCK &&
	       ltssm <= DW_PCIE_LTSSM_L1_IDLE;
}

static int gs301_pcie_start_link(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	u32 val;
	u16 l1ss;

	gpiod_set_value_cansleep(ep->perst, 0);
	fsleep(GS301_PCIE_PERST_WAIT_US);

	/* The PHY trains to 8 GT/s without equalization */
	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi(pci, GEN3_CTRL,
			   GEN3_CTRL_GEN3_EQ_DISABLE |
			   GEN3_CTRL_RXEQ_RGRDLESS_RXTS);
	dw_pcie_writel_dbi(pci, GS301_PCIE_AUX_CLK_FREQ,
			   GS301_PCIE_AUX_CLK_FREQ_MHZ);

	if (pci->l1ss_support) {
		l1ss = dw_pcie_find_ext_capability(pci, PCI_EXT_CAP_ID_L1SS);
		val = dw_pcie_readl_dbi(pci, l1ss + PCI_L1SS_CAP);
		FIELD_MODIFY(PCI_L1SS_CAP_P_PWR_ON_SCALE, &val, 1);
		FIELD_MODIFY(PCI_L1SS_CAP_P_PWR_ON_VALUE, &val,
			     GS301_PCIE_T_POWER_ON_US / 10);
		dw_pcie_writel_dbi(pci, l1ss + PCI_L1SS_CAP, val);
	}
	dw_pcie_dbi_ro_wr_dis(pci);

	/*
	 * Stay in L0 for as long as the controller can wait. With the default
	 * the link enters L1 between the bursts of a transfer, which costs
	 * throughput.
	 */
	dw_pcie_writel_dbi(pci, PORT_AFAC,
			   dw_pcie_readl_dbi(pci, PORT_AFAC) |
			   PORT_AFAC_L1_ELM);

	writel(1, pci->elbi_base + GS301_PCIE_APP_LTSSM_ENABLE);
	WRITE_ONCE(ep->in_reset, false);

	return 0;
}

static void gs301_pcie_stop_link(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	if (!ep->link_off)
		writel(0, pci->elbi_base + GS301_PCIE_APP_LTSSM_ENABLE);
}

static const struct dw_pcie_ops gs301_dw_pcie_ops = {
	.link_up = gs301_pcie_link_up,
	.get_ltssm = gs301_pcie_get_ltssm,
	.start_link = gs301_pcie_start_link,
	.stop_link = gs301_pcie_stop_link,
};

/* Clear @bits, which are active low, and set them again */
static void gs301_pcie_soft_reset(struct exynos_pcie *ep, u32 bits)
{
	void __iomem *reg = ep->pci.elbi_base + GS301_PCIE_SOFT_RESET;

	writel(GS301_PCIE_SOFT_RESET_MASK & ~bits, reg);
	fsleep(1000);
	writel(GS301_PCIE_SOFT_RESET_MASK, reg);
	usleep_range(10, 20);
}

/* The root port stays visible to others while an endpoint resets the link */
static void __iomem *gs301_pcie_own_conf_map_bus(struct pci_bus *bus,
						unsigned int devfn, int where)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp((struct dw_pcie_rp *)bus->sysdata);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	if (READ_ONCE(ep->in_reset))
		return NULL;

	return dw_pcie_own_conf_map_bus(bus, devfn, where);
}

static struct pci_ops gs301_pci_ops = {
	.map_bus = gs301_pcie_own_conf_map_bus,
	.read = pci_generic_config_read,
	.write = pci_generic_config_write,
};

/* Bring the PHY and the controller up from reset */
static int gs301_pcie_core_init(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;
	u32 val;
	int ret;

	WRITE_ONCE(ep->in_reset, true);

	/* The PHY has to have its input clock before the resets below */
	ret = phy_reset(ep->phy);
	if (ret)
		return ret;

	writel(GS301_PCIE_DEVICE_TYPE_RC, elbi + GS301_PCIE_DEVICE_TYPE);
	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_PWR);

	/* The PHY takes its configuration while it is in reset */
	writel(1, elbi + GS301_PCIE_PMA_RST_PHY);
	writel(1, elbi + GS301_PCIE_PMA_RST_CMN);
	writel(1, elbi + GS301_PCIE_PMA_RST_PCS);
	writel(0, elbi + GS301_PCIE_PMA_RST_PHY);
	writel(0, elbi + GS301_PCIE_PMA_RST_CMN);
	writel(0, elbi + GS301_PCIE_PMA_RST_PCS);
	writel(1, elbi + GS301_PCIE_SLV_PEND_SEL_NAK);

	ret = phy_power_on(ep->phy);
	if (ret)
		return ret;

	ep->link_off = false;

	writel(1, elbi + GS301_PCIE_PMA_RST_PHY);
	usleep_range(10, 20);
	writel(1, elbi + GS301_PCIE_PMA_RST_CMN);
	writel(1, elbi + GS301_PCIE_PMA_RST_PCS);

	ret = phy_calibrate(ep->phy);
	if (ret)
		return ret;

	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_PWR);
	writel(GS301_PCIE_DEVICE_TYPE_RC, elbi + GS301_PCIE_DEVICE_TYPE);
	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_NON_STICKY);

	/* Leave L1 for pending transfers, and always until host_init is over */
	writel(1, elbi + GS301_PCIE_DBI_L1_EXIT_DISABLE);
	val = readl(elbi + GS301_PCIE_L1_EXIT_CTRL);
	val |= GS301_PCIE_L1_EXIT_AUTO | GS301_PCIE_L1_REQ_NAK_MASTER;
	writel(val, elbi + GS301_PCIE_L1_EXIT_CTRL);
	writel(1, elbi + GS301_PCIE_APP_XFER_PENDING);

	writel(GS301_PCIE_LINKDOWN_RST_MANUAL,
	       elbi + GS301_PCIE_LINKDOWN_RST_CTRL);
	val = readl(elbi + GS301_PCIE_QCH_SEL);
	writel(val & ~GS301_PCIE_QCH_CLOCK_GATING, elbi + GS301_PCIE_QCH_SEL);
	writel(1, elbi + GS301_PCIE_MSTR_PEND_SEL_NAK);

	/* All the MSIs arrive on the controller's one interrupt */
	writel(0, elbi + GS301_PCIE_IRQ0_EN);
	writel(0, elbi + GS301_PCIE_IRQ1_EN);
	writel(GS301_PCIE_IRQ2_MSI_RISING, elbi + GS301_PCIE_IRQ2_EN);

	return 0;
}

/* The reference clock keeps running until phy_exit() */
static void gs301_pcie_core_off(struct exynos_pcie *ep)
{
	if (ep->link_off)
		return;

	WRITE_ONCE(ep->in_reset, true);
	gpiod_set_value_cansleep(ep->perst, 1);
	/* This also moves the registers to a clock that keeps running */
	phy_power_off(ep->phy);
	writel(0, ep->pci.elbi_base + GS301_PCIE_APP_LTSSM_ENABLE);
	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_PWR);
	ep->link_off = true;
	WRITE_ONCE(ep->in_reset, false);
}

static void gs301_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);

	/* Let the link stay in L1 */
	writel(0, pci->elbi_base + GS301_PCIE_APP_XFER_PENDING);
}

/* Ask the endpoint to get ready for the loss of the link, and wait for L2 */
static void gs301_pcie_enter_l2(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	void __iomem *elbi = pci->elbi_base;
	enum dw_pcie_ltssm ltssm;
	u32 val;

	if (!dw_pcie_link_up(pci))
		return;

	writel(readl(elbi + GS301_PCIE_IRQ0), elbi + GS301_PCIE_IRQ0);

	/* The message can only be sent in L0 */
	writel(1, elbi + GS301_PCIE_APP_REQ_EXIT_L1);
	val = readl(elbi + GS301_PCIE_L1_EXIT_CTRL);
	val &= ~GS301_PCIE_L1_EXIT_AUTO;
	writel(val, elbi + GS301_PCIE_L1_EXIT_CTRL);

	writel(1, elbi + GS301_PCIE_XMIT_PME_TURNOFF);
	if (readl_poll_timeout(elbi + GS301_PCIE_IRQ0, val,
			       val & GS301_PCIE_IRQ0_PM_TO_ACK,
			       GS301_PCIE_POLL_US, GS301_PCIE_L2_TIMEOUT_US))
		dev_dbg(pci->dev, "PME_Turn_Off was not acknowledged\n");
	usleep_range(10, 20);
	writel(0, elbi + GS301_PCIE_XMIT_PME_TURNOFF);

	if (read_poll_timeout(gs301_pcie_get_ltssm, ltssm,
			      ltssm == DW_PCIE_LTSSM_L2_IDLE,
			      GS301_PCIE_POLL_US, GS301_PCIE_L2_TIMEOUT_US,
			      false, pci))
		dev_dbg(pci->dev, "link did not enter L2: %s\n",
			dw_pcie_ltssm_status_string(ltssm));
}

static void gs301_pcie_link_off(struct exynos_pcie *ep)
{
	gs301_pcie_enter_l2(ep);
	gs301_pcie_core_off(ep);
}

static int gs301_pcie_link_on(struct exynos_pcie *ep, int attempts)
{
	struct dw_pcie *pci = &ep->pci;
	u8 cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 sta = 0;
	int ret, i;
	bool up;

	/* A link that does not train, or not to full speed, needs all of this */
	for (i = 0; i < attempts; i++) {
		gs301_pcie_link_off(ep);

		ret = gs301_pcie_core_init(ep);
		if (ret)
			continue;

		ret = dw_pcie_setup_rc(&pci->pp);
		if (ret)
			break;

		gs301_pcie_start_link(pci);
		ret = read_poll_timeout(dw_pcie_link_up, up, up,
					GS301_PCIE_POLL_US,
					GS301_PCIE_LINK_TIMEOUT_US, false, pci);
		if (ret)
			continue;

		fsleep(GS301_PCIE_SPEED_CHANGE_US);
		sta = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKSTA);
		if (FIELD_GET(PCI_EXP_LNKSTA_CLS, sta) >= pci->max_link_speed)
			break;
	}
	dev_dbg(pci->dev, "link up returned %d, %d retries, status %#x\n",
		ret, i, sta);

	if (ret) {
		gs301_pcie_link_off(ep);
		return ret;
	}

	gs301_pcie_host_post_init(&pci->pp);

	return 0;
}

static int gs301_pcie_reset_root_port(struct pci_host_bridge *bridge,
				     struct pci_dev *pdev)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp((struct dw_pcie_rp *)bridge->sysdata);

	return gs301_pcie_link_on(to_exynos_pcie(pci), GS301_PCIE_LINK_ATTEMPTS);
}

static int gs301_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	int ret;

	pp->bridge->ops = &gs301_pci_ops;
	pp->bridge->reset_root_port = gs301_pcie_reset_root_port;

	/* The L1 substates need CLKREQ# */
	pci->l1ss_support = of_property_read_bool(pci->dev->of_node,
						  "supports-clkreq");

	ret = pci_pwrctrl_create_devices(pci->dev);
	if (ret)
		return ret;

	ret = pci_pwrctrl_power_on_devices(pci->dev);
	if (ret)
		goto err_destroy;

	ret = phy_init(ep->phy);
	if (ret)
		goto err_power_off;

	ret = gs301_pcie_core_init(ep);
	if (ret)
		goto err_phy_exit;

	return 0;

err_phy_exit:
	gs301_pcie_core_off(ep);
	phy_exit(ep->phy);
err_power_off:
	pci_pwrctrl_power_off_devices(pci->dev);
err_destroy:
	if (ret != -EPROBE_DEFER)
		pci_pwrctrl_destroy_devices(pci->dev);
	return ret;
}

static void gs301_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	gs301_pcie_core_off(ep);
	phy_exit(ep->phy);
	pci_pwrctrl_power_off_devices(pci->dev);
	pci_pwrctrl_destroy_devices(pci->dev);
}

static int gs301_pcie_msi_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct resource res;
	int ret;

	ret = dw_pcie_msi_host_init(pp);
	if (ret)
		return ret;

	/* This is the integrated MSI receiver all the same */
	pp->use_imsi_rx = true;

	/*
	 * Some endpoints write more than MSIs to the page the MSI address is
	 * in, so that page has to be memory then.
	 */
	if (!of_reserved_mem_region_to_resource(pci->dev->of_node, 0, &res))
		pp->msi_data = res.start;

	return 0;
}

static const struct dw_pcie_host_ops gs301_pcie_host_ops = {
	.init = gs301_pcie_host_init,
	.deinit = gs301_pcie_host_deinit,
	.post_init = gs301_pcie_host_post_init,
	.msi_init = gs301_pcie_msi_init,
};

static int gs301_pcie_init(struct exynos_pcie *ep)
{
	struct device *dev = ep->pci.dev;
	int ret;

	ep->link_off = true;
	ep->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ep->perst))
		return dev_err_probe(dev, PTR_ERR(ep->perst),
				     "failed to get the PERST# GPIO\n");

	/* The root port and what is behind it keep this active */
	ret = devm_pm_runtime_set_active_enabled(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable runtime PM\n");

	return 0;
}

static int gs301_pcie_suspend(struct exynos_pcie *ep)
{
	/* A controller that is already off stays so until runtime PM needs it */
	ep->resume_link = !ep->link_off;
	gs301_pcie_link_off(ep);

	return phy_exit(ep->phy);
}

static int gs301_pcie_resume(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	int ret;

	/* The PHY does not work after the sleep without this */
	ret = phy_init(ep->phy);
	if (ret)
		return ret;

	if (!ep->resume_link)
		return 0;

	/*
	 * With runtime PM, the endpoint may need a signal of its driver before
	 * it answers. The driver can reset the bus to get the link then.
	 */
	if (ep->runtime_pm) {
		gs301_pcie_link_on(ep, 1);
		return 0;
	}

	if (!gs301_pcie_link_on(ep, GS301_PCIE_LINK_ATTEMPTS))
		return 0;

	/*
	 * An endpoint can be out of reach after a long sleep, although it was
	 * powered all the time. Start over with everything off, its driver
	 * has to load the firmware again then.
	 */
	dev_warn(pci->dev, "link did not come back, power cycling it\n");
	phy_exit(ep->phy);
	pci_pwrctrl_power_off_devices(pci->dev);
	clk_bulk_disable_unprepare(ep->num_clks, ep->clks);

	ret = clk_bulk_prepare_enable(ep->num_clks, ep->clks);
	if (ret)
		return ret;

	ret = pci_pwrctrl_power_on_devices(pci->dev);
	if (ret)
		return ret;

	ret = phy_init(ep->phy);
	if (ret)
		return ret;

	return gs301_pcie_link_on(ep, GS301_PCIE_LINK_ATTEMPTS);
}

static const struct exynos_pcie_drvdata gs301_pcie_drvdata = {
	.dw_pcie_ops	= &gs301_dw_pcie_ops,
	.host_ops	= &gs301_pcie_host_ops,
	.irq_handler	= gs301_pcie_irq_handler,
	.init		= gs301_pcie_init,
	.suspend	= gs301_pcie_suspend,
	.resume		= gs301_pcie_resume,
};

static int exynos_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_pcie *ep;
	struct device_node *np = dev->of_node;
	int ret;

	ep = devm_kzalloc_obj(dev, *ep);
	if (!ep)
		return -ENOMEM;

	ep->drvdata = of_device_get_match_data(dev);
	ep->pci.dev = dev;
	ep->pci.ops = ep->drvdata->dw_pcie_ops;

	ep->phy = devm_of_phy_get(dev, np, NULL);
	if (IS_ERR(ep->phy))
		return PTR_ERR(ep->phy);

	ret = devm_clk_bulk_get_all_enabled(dev, &ep->clks);
	if (ret < 0)
		return ret;
	ep->num_clks = ret;

	platform_set_drvdata(pdev, ep);

	/* Stay active until the devices on the bus are known */
	pm_runtime_get_noresume(dev);

	ret = ep->drvdata->init(ep);
	if (ret)
		goto err_put;

	ret = exynos_add_pcie_port(ep, pdev);
	if (ret < 0)
		goto fail_probe;

	pm_runtime_put(dev);

	return 0;

fail_probe:
	if (ep->drvdata->exit)
		ep->drvdata->exit(ep);
err_put:
	pm_runtime_put_noidle(dev);

	return ret;
}

static void exynos_pcie_remove(struct platform_device *pdev)
{
	struct exynos_pcie *ep = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&ep->pci.pp);
	if (ep->drvdata->exit)
		ep->drvdata->exit(ep);
}

static int exynos_pcie_suspend_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	return ep->drvdata->suspend(ep);
}

static int exynos_pcie_resume_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	return ep->drvdata->resume(ep);
}

/*
 * Everything below the root port is suspended, so take the link down. Runtime PM
 * is only enabled for gs301.
 */
static int gs301_pcie_runtime_suspend(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	gs301_pcie_link_off(ep);
	ep->runtime_pm = true;

	return 0;
}

static int gs301_pcie_runtime_resume(struct device *dev)
{
	return gs301_pcie_link_on(dev_get_drvdata(dev), GS301_PCIE_LINK_ATTEMPTS);
}

/*
 * The BARs of the root port have no function, but accesses to their addresses
 * would not reach the devices behind it.
 */
static void gs301_pcie_fixup_bars(struct pci_dev *dev)
{
	int i;

	if (pci_pcie_type(dev) != PCI_EXP_TYPE_ROOT_PORT)
		return;

	for (i = 0; i < 2; i++)
		memset(pci_resource_n(dev, i), 0, sizeof(struct resource));
}
DECLARE_PCI_FIXUP_HEADER(PCI_VENDOR_ID_SAMSUNG, 0xa5a5, gs301_pcie_fixup_bars);

static const struct dev_pm_ops exynos_pcie_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(exynos_pcie_suspend_noirq,
				  exynos_pcie_resume_noirq)
	RUNTIME_PM_OPS(gs301_pcie_runtime_suspend, gs301_pcie_runtime_resume,
		       NULL)
};

static const struct of_device_id exynos_pcie_of_match[] = {
	{
		.compatible = "samsung,exynos5433-pcie",
		.data = &exynos5433_pcie_drvdata,
	},
	{
		.compatible = "google,gs301-pcie",
		.data = &gs301_pcie_drvdata,
	},
	{ },
};

static struct platform_driver exynos_pcie_driver = {
	.probe		= exynos_pcie_probe,
	.remove		= exynos_pcie_remove,
	.driver = {
		.name	= "exynos-pcie",
		.of_match_table = exynos_pcie_of_match,
		.pm		= pm_ptr(&exynos_pcie_pm_ops),
	},
};
module_platform_driver(exynos_pcie_driver);
MODULE_DESCRIPTION("Samsung Exynos PCIe host controller driver");
MODULE_LICENSE("GPL v2");
MODULE_DEVICE_TABLE(of, exynos_pcie_of_match);
