// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for Samsung Exynos and Google Tensor SoCs
 *
 * Copyright (C) 2013-2020 Samsung Electronics Co., Ltd.
 *		https://www.samsung.com
 *
 * Author: Jingoo Han <jg1.han@samsung.com>
 *	   Jaehoon Chung <jh80.chung@samsung.com>
 */

#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pci-pwrctrl.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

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
#define   GS301_PCIE_PMA_RST_ASSERT	0
#define   GS301_PCIE_PMA_RST_RELEASE	1

/*
 * DBI registers. The vendor driver sets the auxiliary clock to 26 MHz. Its real
 * frequency was not measured.
 */
#define GS301_PCIE_AUX_CLK_FREQ		0xb40
#define   GS301_PCIE_AUX_CLK_FREQ_MHZ	26

/* Advertised time for the endpoint to wait after CLKREQ#, from the vendor */
#define GS301_PCIE_T_POWER_ON_US		200

/* The times and the number of attempts are from the vendor driver */
#define GS301_PCIE_PERST_WAIT_US		(20 * USEC_PER_MSEC)
#define GS301_PCIE_SOFT_RESET_US		USEC_PER_MSEC
#define GS301_PCIE_SPEED_CHANGE_US	(3 * USEC_PER_MSEC)
#define GS301_PCIE_L2_TIMEOUT_US		(20 * USEC_PER_MSEC)
#define GS301_PCIE_LINK_ATTEMPTS		10
#define GS301_PCIE_POLL_US		10

/* To poll for the link. A Modem 5400 takes over 50 ms after a crash */
#define GS301_PCIE_LINK_TIMEOUT_US	(100 * USEC_PER_MSEC)

struct exynos_pcie;

struct exynos_pcie_drvdata {
	const struct dw_pcie_ops	*dw_pcie_ops;
	const struct dw_pcie_host_ops	*host_ops;
	irq_handler_t			irq_handler;
	unsigned long			irq_flags;
	int (*get_resources)(struct exynos_pcie *ep);
	void (*put_resources)(struct exynos_pcie *ep);
	int (*suspend)(struct exynos_pcie *ep);
	int (*resume)(struct exynos_pcie *ep);
	int (*freeze)(struct exynos_pcie *ep);
	int (*thaw)(struct exynos_pcie *ep);
	int (*restore)(struct exynos_pcie *ep);
};

struct exynos_pcie {
	struct dw_pcie			pci;
	const struct exynos_pcie_drvdata *drvdata;
	struct clk_bulk_data		*clks;
	int				num_clks;
	bool				clks_on;
	struct phy			*phy;
	struct regulator_bulk_data	supplies[2];	/* exynos5433 */
	struct gpio_desc		*perst;
	bool				core_off;	/* set while in_reset */
	bool				in_reset;	/* under pp.lock */
	bool				irq_ready;
	bool				phy_ready;
	bool				devices_on;
	bool				resume_core;
	bool				device_has_reset;
	int				link_speed;	/* best one so far */
};

static void exynos_pcie_writel(void __iomem *base, u32 val, u32 reg)
{
	writel(val, base + reg);
}

static u32 exynos_pcie_readl(void __iomem *base, u32 reg)
{
	return readl(base + reg);
}

static int exynos_pcie_enable_clks(struct exynos_pcie *ep)
{
	int ret;

	if (ep->clks_on)
		return 0;

	ret = clk_bulk_prepare_enable(ep->num_clks, ep->clks);
	if (ret)
		return ret;
	ep->clks_on = true;

	return 0;
}

static void exynos_pcie_disable_clks(void *data)
{
	struct exynos_pcie *ep = data;

	if (!ep->clks_on)
		return;

	clk_bulk_disable_unprepare(ep->num_clks, ep->clks);
	ep->clks_on = false;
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

static irqreturn_t exynos5433_pcie_irq_handler(int irq, void *arg)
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

/* Called once the registers are mapped, so that they outlive the handler */
static int exynos_pcie_request_irq(struct exynos_pcie *ep)
{
	struct device *dev = ep->pci.dev;
	int ret;

	ret = devm_request_irq(dev, ep->pci.pp.irq, ep->drvdata->irq_handler,
			       ep->drvdata->irq_flags, "exynos-pcie", ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");

	return 0;
}

static void exynos5433_pcie_core_init(struct exynos_pcie *ep)
{
	exynos_pcie_assert_core_reset(ep);

	phy_init(ep->phy);
	phy_power_on(ep->phy);

	exynos_pcie_deassert_core_reset(ep);
	exynos_pcie_enable_irq_pulse(ep);
}

static int exynos5433_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct exynos_pcie *ep = to_exynos_pcie(to_dw_pcie_from_pp(pp));
	int ret;

	pp->bridge->ops = &exynos_pci_ops;

	ret = exynos_pcie_request_irq(ep);
	if (ret)
		return ret;

	exynos5433_pcie_core_init(ep);

	return 0;
}

static void exynos5433_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct exynos_pcie *ep = to_exynos_pcie(to_dw_pcie_from_pp(pp));

	exynos_pcie_assert_core_reset(ep);
	phy_power_off(ep->phy);
	phy_exit(ep->phy);
}

static const struct dw_pcie_host_ops exynos5433_pcie_host_ops = {
	.init = exynos5433_pcie_host_init,
	.deinit = exynos5433_pcie_host_deinit,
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

	pp->ops = ep->drvdata->host_ops;
	pp->msi_irq[0] = -ENODEV;

	ret = dw_pcie_host_init(pp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize host\n");

	return 0;
}

static const struct dw_pcie_ops exynos5433_dw_pcie_ops = {
	.read_dbi = exynos_pcie_read_dbi,
	.write_dbi = exynos_pcie_write_dbi,
	.link_up = exynos_pcie_link_up,
	.start_link = exynos_pcie_start_link,
};

static int exynos5433_pcie_get_resources(struct exynos_pcie *ep)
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

static void exynos5433_pcie_put_resources(struct exynos_pcie *ep)
{
	regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);
}

static int exynos5433_pcie_suspend(struct exynos_pcie *ep)
{
	exynos5433_pcie_host_deinit(&ep->pci.pp);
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

	/* exynos5433_pcie_core_init() controls ep->phy */
	exynos5433_pcie_core_init(ep);
	dw_pcie_setup_rc(pp);
	exynos_pcie_start_link(pci);
	return dw_pcie_wait_for_link(pci);
}

static const struct exynos_pcie_drvdata exynos5433_pcie_drvdata = {
	.dw_pcie_ops	= &exynos5433_dw_pcie_ops,
	.host_ops	= &exynos5433_pcie_host_ops,
	.irq_handler	= exynos5433_pcie_irq_handler,
	.irq_flags	= IRQF_SHARED,
	.get_resources	= exynos5433_pcie_get_resources,
	.put_resources	= exynos5433_pcie_put_resources,
	.suspend	= pm_sleep_ptr(exynos5433_pcie_suspend),
	.resume		= pm_sleep_ptr(exynos5433_pcie_resume),
	.freeze		= pm_sleep_ptr(exynos5433_pcie_suspend),
	.thaw		= pm_sleep_ptr(exynos5433_pcie_resume),
	.restore	= pm_sleep_ptr(exynos5433_pcie_resume),
};

static irqreturn_t gs301_pcie_irq_handler(int irq, void *arg)
{
	struct exynos_pcie *ep = arg;
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	u32 val, ctrl, off;

	if (!READ_ONCE(ep->irq_ready))
		return IRQ_NONE;

	val = readl(pci->elbi_base + GS301_PCIE_IRQ2);
	if (!val)
		return IRQ_NONE;

	writel(val, pci->elbi_base + GS301_PCIE_IRQ2);
	if (!(val & GS301_PCIE_IRQ2_MSI_RISING))
		return IRQ_HANDLED;

	dw_handle_msi_irq(pp);

	/* MSI edge is latched; mask and unmask for a new edge */
	guard(raw_spinlock_irqsave)(&pp->lock);
	for (ctrl = 0; ctrl < pp->num_vectors / MAX_MSI_IRQS_PER_CTRL; ctrl++) {
		off = ctrl * MSI_REG_CTRL_BLOCK_SIZE;
		dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK + off, ~0);
		dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK + off,
				   pp->irq_mask[ctrl]);
	}

	return IRQ_HANDLED;
}

/* Returns once the handler does not use the registers any more */
static void gs301_pcie_irq_off(struct exynos_pcie *ep)
{
	writel(0, ep->pci.elbi_base + GS301_PCIE_IRQ2_EN);
	WRITE_ONCE(ep->irq_ready, false);
	synchronize_irq(ep->pci.pp.irq);
}

static void gs301_pcie_set_in_reset(struct exynos_pcie *ep, bool in_reset)
{
	guard(raw_spinlock_irqsave)(&ep->pci.pp.lock);
	WRITE_ONCE(ep->in_reset, in_reset);
}

/* MSIs can be masked at any time, dw_pcie_msi_init() writes the mask again */
static void gs301_pcie_write_dbi(struct dw_pcie *pci, void __iomem *base,
				u32 reg, size_t size, u32 val)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	if (!READ_ONCE(ep->in_reset))
		dw_pcie_write(base + reg, size, val);
}

static enum dw_pcie_ltssm gs301_pcie_get_ltssm(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	guard(raw_spinlock_irqsave)(&pci->pp.lock);

	/* The state is not clocked while the PHY is off */
	if (ep->in_reset || ep->core_off)
		return DW_PCIE_LTSSM_DETECT_QUIET;

	return FIELD_GET(GS301_PCIE_LTSSM_STATE_MASK,
			 readl(pci->elbi_base + GS301_PCIE_LTSSM_STATE));
}

static int gs301_pcie_wait_l0(struct dw_pcie *pci, unsigned long timeout_us)
{
	enum dw_pcie_ltssm ltssm;

	return read_poll_timeout(gs301_pcie_get_ltssm, ltssm,
				 ltssm == DW_PCIE_LTSSM_L0, GS301_PCIE_POLL_US,
				 timeout_us, false, pci);
}

static bool gs301_pcie_link_up(struct dw_pcie *pci)
{
	enum dw_pcie_ltssm ltssm = gs301_pcie_get_ltssm(pci);

	/* Access brings link from L1 through Recovery */
	return ltssm >= DW_PCIE_LTSSM_RCVRY_LOCK &&
	       ltssm <= DW_PCIE_LTSSM_L1_IDLE;
}

static int gs301_pcie_start_link(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	int ret;

	ret = gpiod_set_value_cansleep(ep->perst, 0);
	if (ret)
		return ret;
	fsleep(GS301_PCIE_PERST_WAIT_US);

	/* The vendor driver does not use equalization on either port */
	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi(pci, GEN3_CTRL,
			   GEN3_CTRL_GEN3_EQ_DISABLE |
			   GEN3_CTRL_RXEQ_RGRDLESS_RXTS);
	dw_pcie_writel_dbi(pci, GS301_PCIE_AUX_CLK_FREQ,
			   GS301_PCIE_AUX_CLK_FREQ_MHZ);
	dw_pcie_dbi_ro_wr_dis(pci);

	if (IS_ENABLED(CONFIG_PCIEASPM) && pci->l1ss_support)
		dw_pcie_program_t_power_on(pci, GS301_PCIE_T_POWER_ON_US);

	/* A short time in L0 before L1 costs throughput, so use the longest */
	dw_pcie_writel_dbi(pci, PORT_AFAC,
			   dw_pcie_readl_dbi(pci, PORT_AFAC) |
			   PORT_AFAC_L1_ELM);

	/* Without MSIs there is nothing to handle */
	if (pci->pp.use_imsi_rx) {
		WRITE_ONCE(ep->irq_ready, true);
		writel(GS301_PCIE_IRQ2_MSI_RISING,
		       pci->elbi_base + GS301_PCIE_IRQ2_EN);
	}

	writel(1, pci->elbi_base + GS301_PCIE_APP_LTSSM_ENABLE);

	return 0;
}

static void gs301_pcie_stop_link(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	if (ep->core_off)
		return;

	gs301_pcie_irq_off(ep);
	writel(0, pci->elbi_base + GS301_PCIE_APP_LTSSM_ENABLE);
}

static const struct dw_pcie_ops gs301_dw_pcie_ops = {
	.write_dbi = gs301_pcie_write_dbi,
	.link_up = gs301_pcie_link_up,
	.get_ltssm = gs301_pcie_get_ltssm,
	.start_link = gs301_pcie_start_link,
	.stop_link = gs301_pcie_stop_link,
};

static void gs301_pcie_soft_reset(struct exynos_pcie *ep, u32 bits)
{
	void __iomem *reg = ep->pci.elbi_base + GS301_PCIE_SOFT_RESET;

	writel(GS301_PCIE_SOFT_RESET_MASK & ~bits, reg);
	fsleep(GS301_PCIE_SOFT_RESET_US);
	writel(GS301_PCIE_SOFT_RESET_MASK, reg);
	usleep_range(10, 20);
}

/* Own config is unavailable while the controller is in reset */
static void __iomem *gs301_pcie_own_conf_map_bus(struct pci_bus *bus,
						unsigned int devfn, int where)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bus->sysdata);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	if (ep->in_reset)
		return NULL;

	return dw_pcie_own_conf_map_bus(bus, devfn, where);
}

/* The BARs of the root port have no function, but report a size */
static bool gs301_pcie_is_bar(unsigned int devfn, int where)
{
	return !PCI_SLOT(devfn) && where >= PCI_BASE_ADDRESS_0 &&
	       where < PCI_BASE_ADDRESS_2;
}

static int gs301_pcie_rd_own_conf(struct pci_bus *bus, unsigned int devfn,
				 int where, int size, u32 *val)
{
	struct dw_pcie_rp *pp = bus->sysdata;

	if (gs301_pcie_is_bar(devfn, where)) {
		*val = 0;
		return PCIBIOS_SUCCESSFUL;
	}

	guard(raw_spinlock_irqsave)(&pp->lock);
	return pci_generic_config_read(bus, devfn, where, size, val);
}

static int gs301_pcie_wr_own_conf(struct pci_bus *bus, unsigned int devfn,
				 int where, int size, u32 val)
{
	struct dw_pcie_rp *pp = bus->sysdata;

	if (gs301_pcie_is_bar(devfn, where))
		return PCIBIOS_SUCCESSFUL;

	guard(raw_spinlock_irqsave)(&pp->lock);
	return pci_generic_config_write(bus, devfn, where, size, val);
}

static struct pci_ops gs301_pci_ops = {
	.map_bus = gs301_pcie_own_conf_map_bus,
	.read = gs301_pcie_rd_own_conf,
	.write = gs301_pcie_wr_own_conf,
};

static int gs301_pcie_phy_init(struct exynos_pcie *ep)
{
	int ret;

	if (ep->phy_ready)
		return 0;

	ret = phy_init(ep->phy);
	if (ret)
		return ret;
	ep->phy_ready = true;

	return 0;
}

static int gs301_pcie_phy_exit(struct exynos_pcie *ep)
{
	int ret;

	if (!ep->phy_ready)
		return 0;

	ret = phy_exit(ep->phy);
	if (ret)
		return ret;
	ep->phy_ready = false;

	return 0;
}

static int gs301_pcie_devices_on(struct exynos_pcie *ep)
{
	int ret;

	if (ep->devices_on)
		return 0;

	ret = pci_pwrctrl_power_on_devices(ep->pci.dev);
	if (ret)
		return ret;
	ep->devices_on = true;

	return 0;
}

static void gs301_pcie_devices_off(struct exynos_pcie *ep)
{
	if (!ep->devices_on)
		return;

	pci_pwrctrl_power_off_devices(ep->pci.dev);
	ep->devices_on = false;
}

static int gs301_pcie_core_init(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;
	u32 val;
	int ret;

	gs301_pcie_set_in_reset(ep, true);

	/* PHY needs input clock before its resets */
	ret = phy_reset(ep->phy);
	if (ret)
		goto err_leave_reset;

	writel(GS301_PCIE_DEVICE_TYPE_RC, elbi + GS301_PCIE_DEVICE_TYPE);
	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_PWR);

	/* Configure the PHY while it is in reset */
	writel(GS301_PCIE_PMA_RST_RELEASE, elbi + GS301_PCIE_PMA_RST_PHY);
	writel(GS301_PCIE_PMA_RST_RELEASE, elbi + GS301_PCIE_PMA_RST_CMN);
	writel(GS301_PCIE_PMA_RST_RELEASE, elbi + GS301_PCIE_PMA_RST_PCS);
	writel(GS301_PCIE_PMA_RST_ASSERT, elbi + GS301_PCIE_PMA_RST_PHY);
	writel(GS301_PCIE_PMA_RST_ASSERT, elbi + GS301_PCIE_PMA_RST_CMN);
	writel(GS301_PCIE_PMA_RST_ASSERT, elbi + GS301_PCIE_PMA_RST_PCS);
	writel(1, elbi + GS301_PCIE_SLV_PEND_SEL_NAK);

	ret = phy_power_on(ep->phy);
	if (ret)
		goto err_leave_reset;

	ep->core_off = false;

	writel(GS301_PCIE_PMA_RST_RELEASE, elbi + GS301_PCIE_PMA_RST_PHY);
	usleep_range(10, 20);
	writel(GS301_PCIE_PMA_RST_RELEASE, elbi + GS301_PCIE_PMA_RST_CMN);
	writel(GS301_PCIE_PMA_RST_RELEASE, elbi + GS301_PCIE_PMA_RST_PCS);

	ret = phy_calibrate(ep->phy);
	if (ret)
		return ret;

	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_PWR);
	writel(GS301_PCIE_DEVICE_TYPE_RC, elbi + GS301_PCIE_DEVICE_TYPE);
	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_NON_STICKY);

	/* Leave L1 for pending transfers and init */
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

	/* INTx is not supported, so root port services get no interrupts */
	writel(0, elbi + GS301_PCIE_IRQ0_EN);
	writel(0, elbi + GS301_PCIE_IRQ1_EN);
	writel(0, elbi + GS301_PCIE_IRQ2_EN);
	gs301_pcie_set_in_reset(ep, false);

	return 0;

err_leave_reset:
	gs301_pcie_set_in_reset(ep, false);

	return ret;
}

static void gs301_pcie_core_reset(struct exynos_pcie *ep)
{
	gs301_pcie_set_in_reset(ep, true);
	gpiod_set_value_cansleep(ep->perst, 1);

	/* Move registers to a running clock */
	phy_power_off(ep->phy);
	writel(0, ep->pci.elbi_base + GS301_PCIE_APP_LTSSM_ENABLE);
	gs301_pcie_soft_reset(ep, GS301_PCIE_SOFT_RESET_PWR);
	ep->core_off = true;
	gs301_pcie_set_in_reset(ep, false);
}

static void gs301_pcie_core_off(struct exynos_pcie *ep)
{
	if (ep->core_off)
		return;

	gs301_pcie_irq_off(ep);
	gs301_pcie_core_reset(ep);
}

static void gs301_pcie_clear_xfer_pending(struct dw_pcie *pci)
{
	writel(0, pci->elbi_base + GS301_PCIE_APP_XFER_PENDING);
}

static void gs301_pcie_enter_l2(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;
	struct dw_pcie *pci = &ep->pci;
	enum dw_pcie_ltssm ltssm;
	u32 val;

	if (!dw_pcie_link_up(pci))
		return;

	writel(readl(elbi + GS301_PCIE_IRQ0), elbi + GS301_PCIE_IRQ0);

	writel(1, elbi + GS301_PCIE_APP_REQ_EXIT_L1);
	val = readl(elbi + GS301_PCIE_L1_EXIT_CTRL);
	val &= ~GS301_PCIE_L1_EXIT_AUTO;
	writel(val, elbi + GS301_PCIE_L1_EXIT_CTRL);

	/* PME_Turn_Off is skipped if the link does not reach L0 */
	if (gs301_pcie_wait_l0(pci, GS301_PCIE_L2_TIMEOUT_US)) {
		dev_dbg(pci->dev, "link did not return to L0\n");
		return;
	}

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

/* Returns the speed of the link */
static int gs301_pcie_read_speed(struct dw_pcie *pci)
{
	int speed;
	u16 sta;
	u8 cap;

	cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	if (!cap)
		return -ENODEV;

	sta = dw_pcie_readw_dbi(pci, cap + PCI_EXP_LNKSTA);
	speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, sta);
	if (PCI_POSSIBLE_ERROR(sta) || !speed)
		return -ENOLINK;

	return speed;
}

/* Returns the speed of the link or an error, -ENOLINK if it does not come up */
static int gs301_pcie_train_link(struct dw_pcie *pci)
{
	ktime_t deadline;
	s64 left;
	int ret;

	ret = gs301_pcie_start_link(pci);
	if (ret)
		return ret;

	deadline = ktime_add_us(ktime_get(), GS301_PCIE_LINK_TIMEOUT_US);
	if (gs301_pcie_wait_l0(pci, GS301_PCIE_LINK_TIMEOUT_US))
		return -ENOLINK;

	/* The link comes up at 2.5 GT/s first, then changes the speed */
	fsleep(GS301_PCIE_SPEED_CHANGE_US);
	left = max(ktime_us_delta(deadline, ktime_get()), GS301_PCIE_POLL_US);
	if (gs301_pcie_wait_l0(pci, left))
		return -ENOLINK;

	return gs301_pcie_read_speed(pci);
}

static int gs301_pcie_link_on(struct exynos_pcie *ep, int attempts)
{
	struct dw_pcie *pci = &ep->pci;
	bool retry_speed = true;
	int ret, i;

	/* The clocks and the devices can be off after a failed power cycle */
	ret = exynos_pcie_enable_clks(ep);
	if (ret)
		return ret;

	ret = gs301_pcie_devices_on(ep);
	if (ret)
		return ret;

	ret = gs301_pcie_phy_init(ep);
	if (ret)
		return ret;

	for (i = 1; i <= attempts; i++) {
		gs301_pcie_link_off(ep);

		ret = gs301_pcie_core_init(ep);
		if (!ret)
			ret = dw_pcie_setup_rc(&pci->pp);
		if (!ret)
			ret = gs301_pcie_train_link(pci);

		if (ret < 0) {
			dev_dbg(pci->dev, "attempt %d: error %d\n", i, ret);
			continue;
		}

		dev_dbg(pci->dev, "attempt %d: speed %d\n", i, ret);

		/*
		 * Give up a slower link once to try for the best speed. If that
		 * fails, any speed is fine in the attempts that are left.
		 */
		if (ret >= ep->link_speed || !retry_speed)
			break;
		retry_speed = false;
	}

	if (ret < 0) {
		gs301_pcie_link_off(ep);
		return ret;
	}

	ep->link_speed = max(ep->link_speed, ret);
	gs301_pcie_clear_xfer_pending(pci);

	return 0;
}

static int gs301_pcie_reset_root_port(struct pci_host_bridge *bridge,
				     struct pci_dev *pdev)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(bridge->sysdata);
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	int ret;

	/*
	 * PERST# alone does not reset every device, so also cut the power if
	 * the slot has a supply of its own.
	 */
	if (of_property_present(pdev->dev.of_node, "vpcie3v3-supply")) {
		gs301_pcie_link_off(ep);
		pci_pwrctrl_power_off_devices(pci->dev);
		ret = pci_pwrctrl_power_on_devices(pci->dev);
		if (ret)
			return ret;
	}

	return gs301_pcie_link_on(ep, GS301_PCIE_LINK_ATTEMPTS);
}

/* The driver of a device with a reset also has to get the link back */
static bool gs301_pcie_device_has_reset(struct device_node *np)
{
	for_each_available_child_of_node_scoped(np, port)
		for_each_available_child_of_node_scoped(port, child)
			if (of_property_present(child, "resets"))
				return true;

	return false;
}

static int gs301_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	int ret;

	pp->bridge->ops = &gs301_pci_ops;
	pp->bridge->reset_root_port = gs301_pcie_reset_root_port;

	pci->l1ss_support = of_property_read_bool(pci->dev->of_node,
						  "supports-clkreq");
	ep->device_has_reset = gs301_pcie_device_has_reset(pci->dev->of_node);

	ret = pci_pwrctrl_create_devices(pci->dev);
	if (ret)
		return ret;

	ret = gs301_pcie_devices_on(ep);
	if (ret)
		goto err_destroy;

	ret = gs301_pcie_phy_init(ep);
	if (ret)
		goto err_power_off;

	ret = gs301_pcie_core_init(ep);
	if (ret)
		goto err_phy_exit;

	ret = exynos_pcie_request_irq(ep);
	if (ret)
		goto err_phy_exit;

	return 0;

err_phy_exit:
	gs301_pcie_core_off(ep);
	if (gs301_pcie_phy_exit(ep))
		dev_warn(pci->dev, "failed to turn the PHY off\n");
err_power_off:
	gs301_pcie_devices_off(ep);
err_destroy:
	if (ret != -EPROBE_DEFER)
		pci_pwrctrl_destroy_devices(pci->dev);
	return ret;
}

static void gs301_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	ep->link_speed = max(gs301_pcie_read_speed(pci), 0);
	gs301_pcie_clear_xfer_pending(pci);
}

static void gs301_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	gs301_pcie_core_off(ep);
	if (gs301_pcie_phy_exit(ep))
		dev_warn(pci->dev, "failed to turn the PHY off\n");
	gs301_pcie_devices_off(ep);
	pci_pwrctrl_destroy_devices(pci->dev);
}

static int gs301_pcie_msi_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct device_node *np = pci->dev->of_node;
	bool reserved = of_property_present(np, "memory-region");
	struct resource res;
	int ret;

	if (reserved) {
		ret = of_reserved_mem_region_to_resource(np, 0, &res);
		if (ret)
			return dev_err_probe(pci->dev, ret,
					     "failed to get the MSI memory\n");
	}

	ret = dw_pcie_msi_host_init(pp);
	if (ret)
		return ret;

	pp->use_imsi_rx = true;

	/* Some endpoints write other data next to their MSI address */
	if (reserved)
		pp->msi_data = res.start;

	return 0;
}

static const struct dw_pcie_host_ops gs301_pcie_host_ops = {
	.init = gs301_pcie_host_init,
	.deinit = gs301_pcie_host_deinit,
	.post_init = gs301_pcie_host_post_init,
	.msi_init = gs301_pcie_msi_init,
};

static int gs301_pcie_get_resources(struct exynos_pcie *ep)
{
	struct device *dev = ep->pci.dev;
	int ret;

	ep->core_off = true;
	ep->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ep->perst))
		return dev_err_probe(dev, PTR_ERR(ep->perst),
				     "failed to get the PERST# GPIO\n");

	ret = devm_pm_runtime_set_active_enabled(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable runtime PM\n");

	return 0;
}

static int gs301_pcie_max_delay(struct pci_dev *pdev, void *data)
{
	unsigned int *delay = data;

	if (!pci_is_root_bus(pdev->bus))
		*delay = max(*delay, pdev->d3cold_delay);

	return 0;
}

/* The PCI core only waits for the devices after a bus reset or D3cold */
static int gs301_pcie_resume_link(struct exynos_pcie *ep, int attempts)
{
	unsigned int delay = 0;
	int ret;

	ret = gs301_pcie_link_on(ep, attempts);
	if (ret)
		return ret;

	pci_walk_bus(ep->pci.pp.bridge->bus, gs301_pcie_max_delay, &delay);
	if (delay)
		msleep(delay);

	return 0;
}

static int gs301_pcie_restore(struct exynos_pcie *ep)
{
	int ret;

	if (!ep->device_has_reset)
		return gs301_pcie_resume_link(ep, GS301_PCIE_LINK_ATTEMPTS);

	/* The device may need a signal from its driver first */
	ret = gs301_pcie_resume_link(ep, 1);

	return ret == -ENOLINK ? 0 : ret;
}

static int gs301_pcie_power_cycle(struct exynos_pcie *ep)
{
	struct device *dev = ep->pci.dev;
	int clk_ret;
	int ret;

	ret = gs301_pcie_phy_exit(ep);
	if (ret)
		return ret;

	gs301_pcie_devices_off(ep);
	gs301_pcie_set_in_reset(ep, true);
	exynos_pcie_disable_clks(ep);

	/* Power the devices in any case, the next start tries what has failed */
	clk_ret = exynos_pcie_enable_clks(ep);
	if (!clk_ret)
		gs301_pcie_set_in_reset(ep, false);

	ret = gs301_pcie_devices_on(ep);
	if (ret)
		dev_err(dev, "failed to power on the devices: %d\n", ret);
	if (clk_ret || ret)
		return clk_ret ?: ret;

	return gs301_pcie_resume_link(ep, GS301_PCIE_LINK_ATTEMPTS);
}

static int gs301_pcie_suspend(struct exynos_pcie *ep)
{
	int ret;

	/* After an error, the core can be off although the host is in use */
	ep->resume_core = !pm_runtime_status_suspended(ep->pci.dev);
	gs301_pcie_link_off(ep);

	ret = gs301_pcie_phy_exit(ep);
	if (!ret)
		return 0;

	/* There is no resume after an error */
	if (ep->resume_core && gs301_pcie_restore(ep))
		dev_err(ep->pci.dev, "failed to restore the link\n");

	return ret;
}

static int gs301_pcie_resume(struct exynos_pcie *ep)
{
	int ret;

	/* The PHY loses its state in the sleep, also if the core was off */
	ret = gs301_pcie_phy_init(ep);
	if (ret)
		return ret;

	if (!ep->resume_core)
		return 0;

	ret = gs301_pcie_restore(ep);
	if (!ret || ep->device_has_reset)
		return ret;

	dev_warn(ep->pci.dev, "failed to start the link: %d, power cycling\n",
		 ret);

	return gs301_pcie_power_cycle(ep);
}

/*
 * The flags in @ep are from the image, and it is not known how the other kernel
 * has left the hardware. So write the clock gates and the isolation of the PHY
 * again before the first access to other registers.
 */
static int gs301_pcie_hibernation_restore(struct exynos_pcie *ep)
{
	int ret;

	WRITE_ONCE(ep->irq_ready, false);
	ep->resume_core = !pm_runtime_status_suspended(ep->pci.dev);

	exynos_pcie_disable_clks(ep);
	ret = exynos_pcie_enable_clks(ep);
	if (ret)
		return ret;

	ret = gs301_pcie_phy_exit(ep);
	if (ret)
		return ret;
	ret = gs301_pcie_phy_init(ep);
	if (ret)
		return ret;

	if (!ep->core_off)
		gs301_pcie_core_reset(ep);

	return gs301_pcie_resume(ep);
}

static const struct exynos_pcie_drvdata gs301_pcie_drvdata = {
	.dw_pcie_ops	= &gs301_dw_pcie_ops,
	.host_ops	= &gs301_pcie_host_ops,
	.irq_handler	= gs301_pcie_irq_handler,
	.irq_flags	= IRQF_SHARED | IRQF_NO_THREAD,
	.get_resources	= gs301_pcie_get_resources,
	.suspend	= pm_sleep_ptr(gs301_pcie_suspend),
	.resume		= pm_sleep_ptr(gs301_pcie_resume),
	.restore	= pm_sleep_ptr(gs301_pcie_hibernation_restore),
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

	ret = devm_clk_bulk_get_all(dev, &ep->clks);
	if (ret < 0)
		return ret;
	ep->num_clks = ret;

	ret = exynos_pcie_enable_clks(ep);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, exynos_pcie_disable_clks, ep);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, ep);

	/* Hold active until bus devices are known */
	pm_runtime_get_noresume(dev);

	ret = ep->drvdata->get_resources(ep);
	if (ret)
		goto err_put;

	ret = exynos_add_pcie_port(ep, pdev);
	if (ret < 0)
		goto fail_probe;

	pm_runtime_put(dev);

	return 0;

fail_probe:
	if (ep->drvdata->put_resources)
		ep->drvdata->put_resources(ep);
err_put:
	pm_runtime_put_noidle(dev);

	return ret;
}

static void exynos_pcie_remove(struct platform_device *pdev)
{
	struct exynos_pcie *ep = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&ep->pci.pp);
	if (ep->drvdata->put_resources)
		ep->drvdata->put_resources(ep);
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

static int exynos_pcie_freeze_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	if (!ep->drvdata->freeze)
		return 0;

	return ep->drvdata->freeze(ep);
}

static int exynos_pcie_thaw_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	if (!ep->drvdata->thaw)
		return 0;

	return ep->drvdata->thaw(ep);
}

static int exynos_pcie_restore_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	return ep->drvdata->restore(ep);
}

static int gs301_pcie_runtime_suspend(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	gs301_pcie_link_off(ep);

	return 0;
}

static int gs301_pcie_runtime_resume(struct device *dev)
{
	return gs301_pcie_resume_link(dev_get_drvdata(dev),
				     GS301_PCIE_LINK_ATTEMPTS);
}

static const struct dev_pm_ops exynos_pcie_pm_ops = {
	.suspend_noirq = pm_sleep_ptr(exynos_pcie_suspend_noirq),
	.resume_noirq = pm_sleep_ptr(exynos_pcie_resume_noirq),
	.freeze_noirq = pm_sleep_ptr(exynos_pcie_freeze_noirq),
	.thaw_noirq = pm_sleep_ptr(exynos_pcie_thaw_noirq),
	.poweroff_noirq = pm_sleep_ptr(exynos_pcie_suspend_noirq),
	.restore_noirq = pm_sleep_ptr(exynos_pcie_restore_noirq),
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
MODULE_DESCRIPTION("Samsung Exynos and Google Tensor PCIe host controller");
MODULE_LICENSE("GPL v2");
MODULE_DEVICE_TABLE(of, exynos_pcie_of_match);
