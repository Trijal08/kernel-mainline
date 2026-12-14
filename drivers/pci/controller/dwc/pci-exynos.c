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

#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos-cp-power.h>
#include <linux/module.h>

#include <dt-bindings/reset/google,zuma-pcie.h>
#include <linux/pcie-zumapro.h>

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
/*
 * The Zuma/GS-family ELBI lays out a second IRQ bank ("IRQ2") that carries
 * the integrated MSI-receive summary. Its enable register sits at 0x018,
 * which on the older exynos5433 map is PCIE_SW_WAKE - so these must only be
 * used on the zuma path.
 */
#define PCIE_ZUMA_IRQ2			0x008
#define PCIE_ZUMA_IRQ2_EN		0x018
#define PCIE_ZUMA_IRQ2_MSI		BIT(17)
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

/* ELBI registers for the Google Tensor (zuma/zumapro) controller */
#define PCIE_ZUMA_DEVICE_TYPE		0x0080
#define   PCIE_ZUMA_DEVICE_TYPE_RC	0x4
#define PCIE_ZUMA_SOFT_PWR_RESET	0x03a4
#define   SOFT_RESET_ALL		0xf
#define   SOFT_RESET_PWR_PULSE		0xd	/* SOFT_RESET_ALL with PWR bit low */
#define   SOFT_PWR_RESET		BIT(1)	/* active-low: 1 released, 0 asserted */
#define   SOFT_NON_STICKY_RESET		BIT(3)	/* active-low, as above */
#define PCIE_ZUMA_PMA_RST_PCS		0x1400
#define PCIE_ZUMA_PMA_RST_PHY		0x1404
#define PCIE_ZUMA_PMA_RST_CMN		0x1408
#define PCIE_ZUMA_SLV_PEND_SEL_NAK	0x03d8
#define PCIE_ZUMA_APP_REQ_EXIT_L1	0x03bc
#define   APP_REQ_EXIT_L1_MODE		BIT(0)
#define   L1_REQ_NAK_CTRL_MASTER	BIT(4)
#define PCIE_ZUMA_LINKDOWN_RST_CTRL	0x03a0
#define   LINKDOWN_RST_MANUAL		BIT(1)
#define PCIE_ZUMA_APP_XFER_PENDING	0x0074
#define PCIE_ZUMA_QCH_SEL		0x03a8
#define   CLOCK_GATING_PMU_MASK		(0xf << 8)
#define   CLOCK_GATING_APB_MASK		(0xf << 4)
#define   CLOCK_GATING_AXI_MASK		(0xf << 0)
#define PCIE_ZUMA_MSTR_PEND_SEL_NAK	0x0474
#define   NACK_ENABLE			BIT(0)
#define PCIE_ZUMA_DBI_L1_EXIT_DISABLE	0x1078
#define   DBI_L1_EXIT_DISABLE		BIT(0)
#define PCIE_ZUMA_APP_LTSSM_ENABLE	0x0054
#define   LTSSM_ENABLE			BIT(0)
#define PCIE_ZUMA_RDLH_LINKUP		0x02c8
/*
 * The state field mirrors SMLH_LTSSM_STATE, so the values are the DWC ones --
 * see enum dw_pcie_ltssm, which this driver uses rather than redefining them.
 */
#define   LTSSM_STATE_MASK		0x3f
/* Orderly-L2 power-down handshake (modem runtime PM; downstream poweroff_pcie) */
#define PCIE_APP_REQ_EXIT_L1		0x006c	/* L1-exit request trigger */
#define PCIE_XMIT_PME_TURNOFF		0x0118
#define   IRQ_RADM_PM_TO_ACK		BIT(29)	/* PM_Turn_Off_Ack in PCIE_IRQ_PULSE */
#define PCIE_L2_ENTER_WAIT_US		20000
#define PCIE_L2_ENTER_WAIT_STEP_US	10
/* Runtime relink retrains from L2 -- the first attempt can fail; retry with a
 * full re-config each time (downstream establish_link retries the same way). */
#define PCIE_MODEM_RELINK_RETRIES	10
#define PCIE_LINK_WAIT_US		50000
#define PCIE_LINK_WAIT_STEP_US		10
#define PCIE_PERST_DELAY_US		20000
/* WL_REG_ON low/high hold times for an endpoint power cycle (downstream dhd) */
#define PCIE_WLAN_OFF_MS		100
#define PCIE_WLAN_ON_MS			200
#define PCIE_GEN3_RELATED		0x890	/* DBI: GEN3 EQ control */
#define   GEN3_EQ_OFF			0x12000	/* skip Gen3 EQ phases 2/3 */
/* PMU PCIE_PHY control bit set during link bring-up */
#define PCIE_ZUMA_PMU_PHY_CTRL		BIT(10)
/*
 * NOTE on the retired "TCXO always-on" theory for the Wi-Fi L1.2 exit wedge:
 * the PMU 0x3C10 (mask 0x40C) + HSI2-CMU 0x14400800 BIT(28) writes come from
 * the gs101/gs201 driver (downstream dwc-whi/pcie-exynos-rc.c), where they are
 * plain ioremap+writel -- those SFRs are NS-writable on whitechapel.  The
 * zuma-family downstream RC (dwc/pcie-exynos-rc.c + zuma-rc-cal) never touches
 * either register; its L1.2 refclk survival is handled in the PHY cal instead
 * (external-PLL refclk + the "no relation of CLKREQ @L1.2" PMA writes, both
 * already ported to phy-exynos-pcie.c).  On zumapro the stock EL3 declines
 * every SMC form for 0x3C10/0x14400800 (plain WRITE, atomic set-bits alias,
 * and PRIV_REG RMW option 2 all return -22), which is consistent: no zuma
 * downstream code path ever needs them.  Do not resurrect this experiment.
 */
/*
 * Auxiliary-clock frequency: the DWC core converts the spec'd absolute L1.2
 * substate times (TPowerOn, T_L1.2, TCommon) into aux-clock cycles using this
 * value, so it MUST match the real aux clock or L1.2 exit mis-times and the
 * PHY is not ready on wake (link parks in recovery, EP reads back 00:.. MAC).
 * Downstream (the pristine config) programs 26MHz unconditionally for every
 * channel -- match it exactly.  24MHz here made the WiFi L1.2 exit wedge.
 */
#define PCIE_AUX_CLK_FREQ_OFF		0xb40
#define PCIE_AUX_CLK_FREQ_24MHZ		0x18
#define PCIE_AUX_CLK_FREQ_26MHZ		0x1a

struct exynos_pcie;

struct exynos_pcie_drvdata {
	const struct dw_pcie_ops	*dw_pcie_ops;
	const struct dw_pcie_host_ops	*host_ops;
	/* Tensor (zuma) controllers drive the link via GPIO PERST + PMU */
	bool				zuma;
};

struct exynos_pcie {
	struct dw_pcie			pci;
	const struct exynos_pcie_drvdata *drvdata;
	struct clk_bulk_data		*clks;
	int				num_clks;
	struct phy			*phy;
	struct regulator_bulk_data	supplies[2];
	/* zuma only */
	struct regmap			*pmureg;
	struct gpio_desc		*perst_gpio;
	struct gpio_desc		*wlan_gpio;
	u32				pmu_offset;
	u32				perst_delay_us;
	/*
	 * Modem (CH0) CP power/reset sequencing lives in the CP power driver
	 * (exynos-cp-power); the RC keeps only AP2CP_WAKEUP, the runtime PCIe
	 * link-request signal it drives outside reset.
	 */
	struct gpio_desc		*cp_wakeup;
	struct exynos_cp_power		*cp_power;
	/* link/baseband reset lines offered to the hosted endpoint */
	struct reset_controller_dev	rcdev;
	/* modem runtime-relink state (downstream establish_link) */
	bool				cp_phy_off;	/* PHY left powered off by link_down */
	bool				dump_relink;	/* relink at x1 for the minidump agent (vs x2 for MAIN) */
	bool				msi_saved;
	u32				saved_msi_enable;
	u32				saved_msi_mask;
	u32				saved_msi_addr_lo;
	u32				saved_msi_addr_hi;
	/* Wi-Fi (BCM4390) L1SS arm state + SW L1-exit serialization -- the
	 * downstream pair l1ss_ctrl_id_state / pcie_l1_exit_lock collapsed to
	 * one lock (enable/disable/l1_exit never nest). */
	spinlock_t			wifi_l1ss_lock;
	bool				wifi_l1ss_armed;
	/* wifi runtime-relink state (mirrors cp_phy_off for CH1) */
	bool				wifi_phy_off;
	/* system sleep took the Wi-Fi link down and resume must relink it */
	bool				sleep_relink;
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

	/*
	 * On zuma the controller multiplexes the integrated-MSI receive
	 * summary into this single line via the IRQ2 bank. There is no
	 * separate "msi" interrupt, so the DWC core never registers a chained
	 * MSI handler (pp->msi_irq[0] is forced to -ENODEV); demux it here.
	 */
	if (ep->drvdata->zuma) {
		struct dw_pcie *pci = &ep->pci;
		struct dw_pcie_rp *pp = &pci->pp;
		u32 val2 = exynos_pcie_readl(pci->elbi_base, PCIE_ZUMA_IRQ2);

		if (val2)
			exynos_pcie_writel(pci->elbi_base, val2, PCIE_ZUMA_IRQ2);
		if (IS_ENABLED(CONFIG_PCI_MSI) && (val2 & PCIE_ZUMA_IRQ2_MSI)) {
			int ctrl, num_ctrls;

			dw_handle_msi_irq(pp);

			/*
			 * The elbi MSI summary (IRQ2 bit17) latches on the
			 * rising edge of the integrated-MSI receiver output.
			 * A new MSI whose status bit gets set while a previous
			 * one is still pending produces no fresh rising edge
			 * and would be lost. Toggle the per-vector mask to
			 * force the receiver output low then high again,
			 * regenerating the edge for any still-pending MSI.
			 */
			num_ctrls = pp->num_vectors / MAX_MSI_IRQS_PER_CTRL;
			for (ctrl = 0; ctrl < num_ctrls; ctrl++) {
				u32 off = ctrl * MSI_REG_CTRL_BLOCK_SIZE;

				dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK + off,
						   0xffffffff);
				dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK + off,
						   pp->irq_mask[ctrl]);
			}
		}
		return IRQ_HANDLED;
	}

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

/*
 * Undo what host_init() brought up.  The core calls this from
 * dw_pcie_host_init()'s error path, from dw_pcie_host_deinit() and from
 * dw_pcie_suspend_noirq(), which between them are every place this driver
 * used to repeat the sequence by hand.
 */
static void exynos_pcie_host_exit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	exynos_pcie_assert_core_reset(ep);
	phy_power_off(ep->phy);
	phy_exit(ep->phy);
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

static const struct dw_pcie_host_ops exynos_pcie_host_ops = {
	.init = exynos_pcie_host_init,
	.deinit = exynos_pcie_host_exit,
};

/* Google Tensor (zuma/zumapro) controller -------------------------------- */

/*
 * The PMA reset bits live in the ELBI bank, so the controller (not the PHY)
 * owns them and brackets the PHY callbacks: assert before phy_init(), release
 * before phy_power_on() (which then waits for the PLL/CDR locks).
 */
static void exynos_zuma_assert_pma_reset(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;

	/* device type = root complex */
	exynos_pcie_writel(elbi, PCIE_ZUMA_DEVICE_TYPE_RC, PCIE_ZUMA_DEVICE_TYPE);

	/* soft power reset */
	exynos_pcie_writel(elbi, 0xf, PCIE_ZUMA_SOFT_PWR_RESET);
	exynos_pcie_writel(elbi, 0xd, PCIE_ZUMA_SOFT_PWR_RESET);
	udelay(10);
	exynos_pcie_writel(elbi, 0xf, PCIE_ZUMA_SOFT_PWR_RESET);
	udelay(10);

	/* pulse the PMA reset */
	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_PMA_RST_PHY);
	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_PMA_RST_CMN);
	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_PMA_RST_PCS);
	exynos_pcie_writel(elbi, 0, PCIE_ZUMA_PMA_RST_PHY);
	exynos_pcie_writel(elbi, 0, PCIE_ZUMA_PMA_RST_CMN);
	exynos_pcie_writel(elbi, 0, PCIE_ZUMA_PMA_RST_PCS);

	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_SLV_PEND_SEL_NAK);
}

static void exynos_zuma_release_pma_reset(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;

	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_PMA_RST_PHY);
	udelay(10);
	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_PMA_RST_CMN);
	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_PMA_RST_PCS);
}

static int exynos_zuma_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	pp->bridge->ops = &exynos_pci_ops;

	exynos_pcie_assert_core_reset(ep);

	/* power the endpoint (e.g. Wi-Fi WLAN_EN / REG_ON) */
	gpiod_set_value_cansleep(ep->wlan_gpio, 1);

	/* enable the PCIE_PHY control in the PMU */
	regmap_update_bits(ep->pmureg, ep->pmu_offset,
			   PCIE_ZUMA_PMU_PHY_CTRL, PCIE_ZUMA_PMU_PHY_CTRL);

	/*
	 * Vendor ordering: bring up the PHY input clock + reference PLL first,
	 * then issue the ELBI soft-power/PMA reset, then program the PHY.
	 */
	phy_reset(ep->phy);
	exynos_zuma_assert_pma_reset(ep);
	phy_init(ep->phy);
	exynos_zuma_release_pma_reset(ep);
	phy_power_on(ep->phy);

	exynos_pcie_deassert_core_reset(ep);
	exynos_pcie_enable_irq_pulse(ep);

	/*
	 * Route the integrated-MSI receive summary onto the controller IRQ.
	 * The endpoint (e.g. the BCM4390 Wi-Fi) signals all msgbuf completions
	 * via MSI; without this the host never sees the interrupt and every
	 * ioctl to the dongle times out.
	 */
	if (IS_ENABLED(CONFIG_PCI_MSI)) {
		u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_ZUMA_IRQ2_EN);

		val |= PCIE_ZUMA_IRQ2_MSI;
		exynos_pcie_writel(pci->elbi_base, val, PCIE_ZUMA_IRQ2_EN);
	}

	return 0;
}

static void exynos_zuma_pcie_gen3(struct dw_pcie *pci);
/* defined next to the link bounce it exposes */
static int exynos_zuma_pcie_add_reset_controller(struct exynos_pcie *ep);
static bool exynos_zuma_pcie_link_up(struct dw_pcie *pci);

static int exynos_zuma_pcie_start_link(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);
	void __iomem *elbi = pci->elbi_base;
	u8 exp_cap;
	u32 val;
	u16 sta;
	int i;

	/* deassert PERST to the endpoint and let it come up */
	gpiod_set_value_cansleep(ep->perst_gpio, 1);
	usleep_range(ep->perst_delay_us, ep->perst_delay_us + 2000);

	/* keep the link out of L1 during training */
	val = exynos_pcie_readl(elbi, PCIE_ZUMA_APP_REQ_EXIT_L1);
	val |= APP_REQ_EXIT_L1_MODE | L1_REQ_NAK_CTRL_MASTER;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_APP_REQ_EXIT_L1);

	exynos_pcie_writel(elbi, LINKDOWN_RST_MANUAL, PCIE_ZUMA_LINKDOWN_RST_CTRL);
	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_APP_XFER_PENDING);

	/* do not clock-gate the link while training */
	val = exynos_pcie_readl(elbi, PCIE_ZUMA_QCH_SEL);
	val &= ~(CLOCK_GATING_PMU_MASK | CLOCK_GATING_APB_MASK |
		 CLOCK_GATING_AXI_MASK);
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_QCH_SEL);

	exynos_pcie_writel(elbi, NACK_ENABLE, PCIE_ZUMA_MSTR_PEND_SEL_NAK);
	exynos_pcie_writel(elbi, DBI_L1_EXIT_DISABLE,
			   PCIE_ZUMA_DBI_L1_EXIT_DISABLE);

	/*
	 * Auxiliary-clock frequency.  This register ONLY feeds the L1.2
	 * entry/exit aux-clock cycle counters (T_POWER_ON etc.); it does NOT
	 * affect Detect/Polling/L0 link training, so an earlier "24MHz fixes
	 * detection" note was mistaken.  Program 26MHz to match downstream (the
	 * pristine config) exactly: with a too-low value the L1.2 exit timers
	 * fire early, the WiFi PHY is not ready on wake, the link parks in
	 * recovery and the endpoint reads back a 00:.. MAC.  26MHz is also the
	 * strictly safer direction (longer T_POWER_ON = more PHY settling margin
	 * even if the real aux clock is the 24.576MHz oscclk).
	 */
	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi(pci, PCIE_AUX_CLK_FREQ_OFF, PCIE_AUX_CLK_FREQ_26MHZ);

	/*
	 * Do not advertise ASPM L1 on this link. Reliable L1 exit on the
	 * Synopsys PHY requires a CLKREQ#/LTR handshake that the endpoint
	 * driver is expected to negotiate once the device is fully up; until
	 * then the link cannot reliably leave L1 and config-space accesses
	 * time out. Clear the root port's advertised L1 support so the PCI
	 * core never enables ASPM L1 on this link.
	 */
	exp_cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	val = dw_pcie_readl_dbi(pci, exp_cap + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPM_L1;
	if (!ep->cp_power)
		/* Wi-Fi: advertise Gen3 in LNKCAP so the link may upshift */
		val = (val & ~PCI_EXP_LNKCAP_SLS) | PCI_EXP_LNKCAP_SLS_8_0GB;
	dw_pcie_writel_dbi(pci, exp_cap + PCI_EXP_LNKCAP, val);
	if (!ep->cp_power)
		/* this PHY trains Gen3 without EQ phases 2/3 */
		dw_pcie_writel_dbi(pci, PCIE_GEN3_RELATED, GEN3_EQ_OFF);
	dw_pcie_dbi_ro_wr_dis(pci);

	if (!ep->cp_power) {
		/*
		 * Wi-Fi: target Gen3 and arm the directed speed change *before*
		 * LTSSM enable, so the link upshifts to Gen3 during initial
		 * training on a freshly-calibrated PHY (the vendor's
		 * converge-at-target scheme, which stock uses). The previous
		 * code let the link settle at Gen1 L0 and then live-retrained to
		 * Gen3; converging at the target during initial training is the
		 * cleaner match to the vendor bring-up. (Note: the BCM4390 5GHz
		 * PHY FATAL, THREADX trap pc 2b4f58, was once suspected to be
		 * Gen3 marginality but was later root-caused to the idle-5GHz
		 * VCO recal and fixed in brcmfmac by leaving mpc/PM at the
		 * firmware self-preinit default -- it is not a link-speed issue.)
		 */
		u16 tls = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKCTL2);

		tls = (tls & ~PCI_EXP_LNKCTL2_TLS) | PCI_EXP_LNKCTL2_TLS_8_0GT;
		dw_pcie_writew_dbi(pci, exp_cap + PCI_EXP_LNKCTL2, tls);

		val = dw_pcie_readl_dbi(pci, LINK_WIDTH_SPEED_CTRL);
		val |= SPEED_CHANGE;
		dw_pcie_writel_dbi(pci, LINK_WIDTH_SPEED_CTRL, val);
	}

	/* assert LTSSM enable */
	exynos_pcie_writel(elbi, LTSSM_ENABLE, PCIE_ZUMA_APP_LTSSM_ENABLE);

	/*
	 * Wi-Fi armed a directed speed change to Gen3 above, so the link
	 * upshifts during initial training. Wait for L0, let the speed change
	 * settle, and report where it landed. (The modem channel defers its
	 * upshift until the CP bootloader has run.)
	 */
	if (!ep->cp_power) {
		for (i = 0; i < 100; i++) {
			if (exynos_zuma_pcie_link_up(pci))
				break;
			usleep_range(1000, 2000);
		}
		if (exynos_zuma_pcie_link_up(pci)) {
			usleep_range(3000, 3500);
			sta = dw_pcie_readw_dbi(pci, exp_cap + PCI_EXP_LNKSTA);
			dev_info(pci->dev, "Wi-Fi link trained: %s (LNKSTA %#x)\n",
				 (sta & PCI_EXP_LNKSTA_CLS) ==
					 PCI_EXP_LNKSTA_CLS_8_0GB ?
					 "Gen3" : "sub-Gen3", sta);
		}
	}

	return 0;
}

/*
 * The DWC core reads the LTSSM state out of PCIE_PORT_DEBUG0 by default, which
 * is a DBI register and so goes through the sideband access this controller
 * needs; the ELBI mirror is both cheaper and the one the vendor code trusts.
 * Reporting it here is what lets dw_pcie_suspend_noirq() wait for L2.
 */
static enum dw_pcie_ltssm exynos_zuma_pcie_get_ltssm(struct dw_pcie *pci)
{
	u32 val = exynos_pcie_readl(pci->elbi_base, PCIE_ZUMA_RDLH_LINKUP);

	return (enum dw_pcie_ltssm)(val & LTSSM_STATE_MASK);
}

static bool exynos_zuma_pcie_link_up(struct dw_pcie *pci)
{
	struct exynos_pcie *ep = to_exynos_pcie(pci);

	/*
	 * A parked link has its PHY isolated, and the first ELBI access after
	 * that stalls the interconnect rather than faulting.  The DWC core
	 * asks this before every endpoint config access (the system-sleep
	 * resume of the endpoint, pci_device_is_present() from its driver),
	 * so answer from the park bookkeeping instead of the hardware.
	 */
	if (ep->cp_phy_off || ep->wifi_phy_off)
		return false;

	return exynos_zuma_pcie_get_ltssm(pci) == DW_PCIE_LTSSM_L0;
}

static void exynos_zuma_pcie_stop_link(struct dw_pcie *pci)
{
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_ZUMA_APP_LTSSM_ENABLE);
}

/*
 * Broadcast PME_Turn_Off and wait for the ack, mirroring the vendor
 * exynos_pcie_rc_send_pme_turn_off().  The DWC core's generic version sends the
 * message through an outbound ATU window, which this controller does not set
 * up; it has a dedicated ELBI trigger instead.
 *
 * Only run while the link is really up.  The endpoint still drives CLKREQ# in
 * that window so the ELBI access is safe, and an orderly L2 entry is what lets
 * an endpoint keep state across the power-down -- the modem's bootloader keeps
 * its inbound doorbell decode armed through an L2 park but not through a
 * surprise PERST at L1.  Proceed on a timeout, as downstream does, but say so.
 *
 * The core waits for L2 afterwards, via dw_pcie_ops.get_ltssm.
 */
static void exynos_zuma_pcie_pme_turn_off(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	void __iomem *elbi = pci->elbi_base;
	enum dw_pcie_ltssm ltssm;
	u32 val;
	int ret;

	ltssm = exynos_zuma_pcie_get_ltssm(pci);
	if (ltssm < DW_PCIE_LTSSM_RCVRY_LOCK || ltssm > DW_PCIE_LTSSM_L1_IDLE) {
		dev_dbg(pci->dev, "link not up (ltssm %#x); no PME_Turn_Off\n",
			ltssm);
		return;
	}

	/* PCIE_IRQ_PULSE is write-1-to-clear; drop any stale PM_TO_ACK. */
	val = exynos_pcie_readl(elbi, PCIE_IRQ_PULSE);
	exynos_pcie_writel(elbi, val, PCIE_IRQ_PULSE);

	/* Bring the link out of L1 and keep it out, so the message gets sent. */
	exynos_pcie_writel(elbi, 1, PCIE_APP_REQ_EXIT_L1);
	val = exynos_pcie_readl(elbi, PCIE_ZUMA_APP_REQ_EXIT_L1);
	val &= ~APP_REQ_EXIT_L1_MODE;
	val |= L1_REQ_NAK_CTRL_MASTER;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_APP_REQ_EXIT_L1);

	exynos_pcie_writel(elbi, 1, PCIE_XMIT_PME_TURNOFF);
	ret = readl_poll_timeout(elbi + PCIE_IRQ_PULSE, val,
				 val & IRQ_RADM_PM_TO_ACK,
				 PCIE_L2_ENTER_WAIT_STEP_US,
				 PCIE_L2_ENTER_WAIT_US);
	if (ret)
		dev_warn(pci->dev, "no PM_TO_ACK (irq %#x)\n", val);
	udelay(10);
	exynos_pcie_writel(elbi, 0, PCIE_XMIT_PME_TURNOFF);
}

/*
 * APP_XFER_PENDING is a standing L1-exit request to the core.  The vendor
 * drops it once enumeration and the ATU are done; left set, an armed ASPM L1
 * thrashes L1 -> Recovery -> L0 every few tens of microseconds.
 */
static void exynos_zuma_pcie_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);

	exynos_pcie_writel(pci->elbi_base, 0, PCIE_ZUMA_APP_XFER_PENDING);
}

static const struct dw_pcie_host_ops exynos_zuma_pcie_host_ops = {
	.init = exynos_zuma_pcie_host_init,
	.post_init = exynos_zuma_pcie_post_init,
	.deinit = exynos_pcie_host_exit,
	.pme_turn_off = exynos_zuma_pcie_pme_turn_off,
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

	ret = devm_request_irq(dev, pp->irq, exynos_pcie_irq_handler,
			       IRQF_SHARED, "exynos-pcie", ep);
	if (ret) {
		dev_err(dev, "failed to request irq\n");
		return ret;
	}

	pp->ops = ep->drvdata->host_ops;
	pp->msi_irq[0] = -ENODEV;

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "failed to initialize host\n");
		return ret;
	}

	return 0;
}

static const struct dw_pcie_ops dw_pcie_ops = {
	.read_dbi = exynos_pcie_read_dbi,
	.write_dbi = exynos_pcie_write_dbi,
	.link_up = exynos_pcie_link_up,
	.start_link = exynos_pcie_start_link,
};

static const struct dw_pcie_ops exynos_zuma_dw_pcie_ops = {
	.read_dbi = exynos_pcie_read_dbi,
	.write_dbi = exynos_pcie_write_dbi,
	.link_up = exynos_zuma_pcie_link_up,
	.get_ltssm = exynos_zuma_pcie_get_ltssm,
	.start_link = exynos_zuma_pcie_start_link,
	.stop_link = exynos_zuma_pcie_stop_link,
};

static const struct exynos_pcie_drvdata exynos5433_pcie_drvdata = {
	.dw_pcie_ops	= &dw_pcie_ops,
	.host_ops	= &exynos_pcie_host_ops,
	.zuma		= false,
};

static const struct exynos_pcie_drvdata zuma_pcie_drvdata = {
	.dw_pcie_ops	= &exynos_zuma_dw_pcie_ops,
	.host_ops	= &exynos_zuma_pcie_host_ops,
	.zuma		= true,
};

static int exynos_pcie_cp_get_gpios(struct exynos_pcie *ep)
{
	struct device *dev = ep->pci.dev;

	/*
	 * The CP power/reset sequencer (rail GPIOs + CP PMIC/S5910 over SPMI) is
	 * a separate device.  A non-modem RC (e.g. WiFi CH1) has no
	 * google,cp-power phandle and skips all of this.
	 */
	ep->cp_power = exynos_cp_power_get(dev);
	if (IS_ERR(ep->cp_power)) {
		int ret = PTR_ERR(ep->cp_power);

		ep->cp_power = NULL;
		if (ret == -ENOENT)
			return 0;	/* not a modem RC */
		return dev_err_probe(dev, ret, "CP power sequencer\n");
	}

	/*
	 * AP2CP_WAKEUP stays with the RC: it is the runtime PCIe link-request
	 * signal (driven high to wake a parked CP), used by the link PM path and
	 * not just at reset.  Request it as an output (start low = not requested)
	 * or every gpiod_set_value() on it is a silent no-op.
	 */
	ep->cp_wakeup = devm_gpiod_get(dev, "google,cp-wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(ep->cp_wakeup))
		return dev_err_probe(dev, PTR_ERR(ep->cp_wakeup), "cp-wakeup\n");

	/* Warm-reset the CP into its boot ROM before link training. */
	return exynos_cp_power_warm_reset(ep->cp_power, false);
}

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
	if (!ep->drvdata)
		return -EINVAL;

	ep->pci.dev = dev;
	ep->pci.ops = ep->drvdata->dw_pcie_ops;
	spin_lock_init(&ep->wifi_l1ss_lock);

	ep->phy = devm_of_phy_get(dev, np, NULL);
	if (IS_ERR(ep->phy))
		return PTR_ERR(ep->phy);

	ret = devm_clk_bulk_get_all_enabled(dev, &ep->clks);
	if (ret < 0)
		return ret;
	ep->num_clks = ret;

	if (ep->drvdata->zuma) {
		ep->pmureg = syscon_regmap_lookup_by_phandle(np,
							"samsung,pmu-syscon");
		if (IS_ERR(ep->pmureg))
			return dev_err_probe(dev, PTR_ERR(ep->pmureg),
					     "PMU regmap lookup failed\n");

		if (of_property_read_u32(np, "samsung,pmu-offset",
					 &ep->pmu_offset))
			return dev_err_probe(dev, -EINVAL,
					     "missing samsung,pmu-offset\n");

		ep->perst_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
		if (IS_ERR(ep->perst_gpio))
			return dev_err_probe(dev, PTR_ERR(ep->perst_gpio),
					     "failed to get PERST GPIO\n");

		ep->wlan_gpio = devm_gpiod_get_optional(dev, "wlan-reg-on",
							GPIOD_OUT_LOW);
		if (IS_ERR(ep->wlan_gpio))
			return dev_err_probe(dev, PTR_ERR(ep->wlan_gpio),
					     "failed to get WLAN GPIO\n");

		ep->perst_delay_us = 15000;
		of_property_read_u32(np, "samsung,perst-delay-us",
				     &ep->perst_delay_us);
	} else {
		ep->supplies[0].supply = "vdd18";
		ep->supplies[1].supply = "vdd10";
		ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ep->supplies),
					      ep->supplies);
		if (ret)
			return ret;

		ret = regulator_bulk_enable(ARRAY_SIZE(ep->supplies),
					    ep->supplies);
		if (ret)
			return ret;
	}

	platform_set_drvdata(pdev, ep);

	/* Cold-power the modem CP (no-op for a non-modem RC) before training. */
	ret = exynos_pcie_cp_get_gpios(ep);
	if (ret < 0)
		goto fail_probe;

	/*
	 * Before the host comes up, because that is when the endpoint is
	 * enumerated and its driver binds -- and that driver asks for these
	 * lines in its probe.  Publishing them afterwards would make every
	 * boot take the deferred-probe path.  Nothing can act on a line before
	 * then: the only consumer is an endpoint that does not exist yet.
	 */
	if (ep->drvdata->zuma) {
		ret = exynos_zuma_pcie_add_reset_controller(ep);
		if (ret < 0)
			goto fail_probe;
	}

	ret = exynos_add_pcie_port(ep, pdev);
	if (ret < 0)
		goto fail_probe;

	return 0;

fail_probe:
	/*
	 * Nothing to undo for the PHY: it is only brought up from host_init(),
	 * and dw_pcie_host_init() runs the matching deinit on every path that
	 * got that far.
	 */
	if (!ep->drvdata->zuma)
		regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);

	return ret;
}

static void exynos_pcie_remove(struct platform_device *pdev)
{
	struct exynos_pcie *ep = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&ep->pci.pp);
	if (!ep->drvdata->zuma)
		regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);
}

/*
 * exynos5433 cannot use the DWC suspend path: it has neither a PME_Turn_Off
 * trigger of its own nor the outbound message window the core's generic
 * broadcast needs, so dw_pcie_suspend_noirq() would fail it with -ENOSPC.
 * Park it the way it has always been parked instead -- the endpoint takes a
 * surprise power-down, which is what it got before as well.
 */
static int exynos5433_pcie_suspend_noirq(struct exynos_pcie *ep)
{
	exynos_pcie_host_exit(&ep->pci.pp);
	regulator_bulk_disable(ARRAY_SIZE(ep->supplies), ep->supplies);

	return 0;
}

static int exynos5433_pcie_resume_noirq(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ep->supplies), ep->supplies);
	if (ret)
		return ret;

	/* the host_init callback controls ep->phy */
	pp->ops->init(pp);
	dw_pcie_setup_rc(pp);
	pci->ops->start_link(pci);

	return dw_pcie_wait_for_link(pci);
}

/*
 * Zuma system sleep goes through the same park/relink pairs the runtime link
 * power management uses, not through dw_pcie_suspend/resume_noirq().
 *
 * The generic pair tears the host down and, on resume, re-runs host_init and
 * link training.  Neither endpoint here can take that:
 *
 *  - The modem link is usually already parked by the modem driver when the
 *    system suspends (PHY isolated, PERST asserted, CP not driving CLKREQ#).
 *    Re-running host_init then touches ELBI on a gated PHY clock and stalls
 *    the interconnect, which is a silent hang in resume_noirq.  Downstream
 *    leaves the CP link entirely to the modem driver: park it here if it is
 *    still up, and on resume leave it parked.  The modem driver re-checks
 *    the link after resume and relinks when the CP raises CP2AP_WAKEUP,
 *    exactly as it does for a runtime park.
 *
 *  - The Wi-Fi endpoint keeps WL_REG_ON (and so its firmware) across the
 *    sleep, but leaves L2 only through PERST, which the generic path never
 *    pulses: resume found it "present but not active" and brcmfmac could
 *    not bring it back to D0.  zumapro_pcie_wifi_link_down()/_up() are the
 *    downstream rc_poweroff()/rc_poweron() pair, PERST included.
 *
 * A controller whose link was not up at suspend is left alone both ways.
 */
static int exynos_zuma_pcie_link_park(struct exynos_pcie *ep);

/*
 * Bring the Wi-Fi link back the way unbind + bind would, without removing the
 * devices behind it: take the host down as remove() does (core reset, PHY
 * powered off and exited, its clocks gated, the endpoint unpowered), then run
 * probe's bring-up (host_init, setup_rc, start_link).  After a real
 * suspend-to-RAM the lighter relink cannot train the link at all, even with
 * the endpoint power-cycled, while this sequence brings it back -- found by
 * re-binding the controller on a phone stuck in that state.
 */
static int exynos_zuma_pcie_wifi_cold_relink(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	int ret;

	gpiod_set_value_cansleep(ep->perst_gpio, 0);
	gpiod_set_value_cansleep(ep->wlan_gpio, 0);
	exynos_pcie_host_exit(pp);
	clk_bulk_disable_unprepare(ep->num_clks, ep->clks);
	msleep(PCIE_WLAN_OFF_MS);

	ret = clk_bulk_prepare_enable(ep->num_clks, ep->clks);
	if (ret)
		return ret;
	ep->wifi_phy_off = false;

	ret = exynos_zuma_pcie_host_init(pp);	/* raises WL_REG_ON */
	if (ret)
		return ret;
	dw_pcie_setup_rc(pp);

	/* setup_rc reset the MSI receiver; link_down() saved it. */
	if (ep->msi_saved) {
		dw_pcie_writel_dbi(pci, PCIE_MSI_ADDR_LO, ep->saved_msi_addr_lo);
		dw_pcie_writel_dbi(pci, PCIE_MSI_ADDR_HI, ep->saved_msi_addr_hi);
		dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_ENABLE,
				   ep->saved_msi_enable);
		dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK, ep->saved_msi_mask);
	}

	msleep(PCIE_WLAN_ON_MS);
	ret = exynos_zuma_pcie_start_link(pci);
	if (ret)
		return ret;
	ret = dw_pcie_wait_for_link(pci);
	if (ret)
		return ret;

	exynos_zuma_pcie_post_init(pp);
	return 0;
}

static int exynos_zuma_pcie_suspend_noirq(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	enum dw_pcie_ltssm ltssm;

	ep->sleep_relink = false;

	if (ep->cp_power) {
		if (!ep->cp_phy_off)
			exynos_zuma_pcie_link_park(ep);
		return 0;
	}

	if (ep->wifi_phy_off)
		return 0;

	/*
	 * Not dw_pcie_link_up(): that asks for L0, and an idle Wi-Fi link sits
	 * in ASPM L1.  Missing it here left the link up while the controller's
	 * power domain went down underneath it, and the endpoint came back
	 * inaccessible.  Anything from Recovery through L1 is a trained link.
	 */
	ltssm = exynos_zuma_pcie_get_ltssm(pci);
	if (ltssm < DW_PCIE_LTSSM_RCVRY_LOCK || ltssm > DW_PCIE_LTSSM_L1_IDLE)
		return 0;

	ep->sleep_relink = true;
	return zumapro_pcie_wifi_link_down(pci->dev);
}

static int exynos_zuma_pcie_resume_noirq(struct exynos_pcie *ep)
{
	int ret;

	if (!ep->sleep_relink)
		return 0;

	ep->sleep_relink = false;
	ret = zumapro_pcie_wifi_link_up(ep->pci.dev);

	/*
	 * A short sleep leaves the endpoint where we parked it, and the relink
	 * above is all it needs.  After a real suspend-to-RAM it does not
	 * train at all (the LTSSM stops in Polling) although WL_REG_ON is held
	 * through the sleep, while the full bring-up at probe always does.
	 * Fall back to that.  The endpoint's firmware is gone afterwards, and
	 * brcmfmac reloads it from its resume callback.
	 */
	if (ret && ep->wlan_gpio) {
		dev_warn(ep->pci.dev,
			 "link did not come back after sleep (%d), bringing it up from scratch\n",
			 ret);
		ret = exynos_zuma_pcie_wifi_cold_relink(ep);
	}
	if (ret)
		dev_err(ep->pci.dev, "link did not come back after sleep: %d\n",
			ret);

	/* An endpoint that stays away is its driver's to handle, not resume's. */
	return 0;
}

static int exynos_pcie_suspend_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	if (!ep->drvdata->zuma)
		return exynos5433_pcie_suspend_noirq(ep);

	return exynos_zuma_pcie_suspend_noirq(ep);
}

static int exynos_pcie_resume_noirq(struct device *dev)
{
	struct exynos_pcie *ep = dev_get_drvdata(dev);

	if (!ep->drvdata->zuma)
		return exynos5433_pcie_resume_noirq(ep);

	return exynos_zuma_pcie_resume_noirq(ep);
}

static const struct dev_pm_ops exynos_pcie_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(exynos_pcie_suspend_noirq,
				  exynos_pcie_resume_noirq)
};

static const struct of_device_id exynos_pcie_of_match[] = {
	{
		.compatible = "samsung,exynos5433-pcie",
		.data = &exynos5433_pcie_drvdata,
	},
	{
		.compatible = "google,zuma-pcie",
		.data = &zuma_pcie_drvdata,
	},
	{ },
};

/*
 * Bring-up hooks for the Exynos Modem 5300 boot driver (see
 * <linux/pcie-zumapro.h>). The modem's mask ROM needs its MSI target moved
 * into the CP's carveout and a mid-boot link bounce; both are RC-internal
 * operations the WWAN driver reaches through the RC's DT phandle.
 */
static struct exynos_pcie *zumapro_pcie_from_dev(struct device *rc_dev)
{
	if (!rc_dev->driver ||
	    rc_dev->driver->of_match_table != exynos_pcie_of_match)
		return NULL;

	return dev_get_drvdata(rc_dev);
}

int zumapro_pcie_set_msi_target(struct device *rc_dev, phys_addr_t target)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);

	if (!ep)
		return -ENODEV;

	ep->pci.pp.msi_data = target;
	dw_pcie_writel_dbi(&ep->pci, PCIE_MSI_ADDR_LO, lower_32_bits(target));
	dw_pcie_writel_dbi(&ep->pci, PCIE_MSI_ADDR_HI, upper_32_bits(target));

	dev_dbg(rc_dev, "MSI target moved to %pap\n", &target);
	return 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_set_msi_target);

/*
 * Reserve the first @count MSI vectors on this root complex so the next
 * endpoint allocation lands above them.  The s5300 CP signals the AP on MSI
 * message-data base 4 (m1n1 trace of a working downstream boot: EP data 4,
 * INIT_START and every MAIN-phase interrupt on bit 4).  The generic DWC MSI
 * domain otherwise hands out the lowest free region (base 0); reserving
 * vectors 0-3 makes the modem's four-vector request land at base 4 with MME=2
 * -- the width the mask ROM tolerates (requesting eight to reach bit 4 sets
 * MME=3 and aborts the PBL download at boot_stage 0x1ff).  Must run before the
 * endpoint's MSI vectors are allocated.
 */
int zumapro_pcie_reserve_msi_base(struct device *rc_dev, unsigned int count)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);

	if (!ep)
		return -ENODEV;
	if (!count || count > ep->pci.pp.num_vectors)
		return -EINVAL;

	bitmap_set(ep->pci.pp.msi_irq_in_use, 0, count);
	dev_info(rc_dev,
		 "reserved MSI vectors 0-%u so the modem lands at base %u\n",
		 count - 1, count);
	return 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_reserve_msi_base);

/*
 * Controller soft-reset pulse used per runtime-relink attempt (downstream
 * establish_link / controller_reset_pulse).  A bare PERST retrain out of the
 * orderly-L2 park parks the LTSSM in Polling; pulsing SOFT_PWR_RESET then
 * SOFT_NON_STICKY_RESET (both active-low) re-arms the MAC so training completes.
 */
static void exynos_zuma_controller_reset_pulse(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;
	u32 val;

	val = exynos_pcie_readl(elbi, PCIE_ZUMA_SOFT_PWR_RESET);
	val &= ~SOFT_PWR_RESET;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_SOFT_PWR_RESET);
	mdelay(1);
	val |= SOFT_PWR_RESET;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_SOFT_PWR_RESET);

	exynos_pcie_writel(elbi, PCIE_ZUMA_DEVICE_TYPE_RC, PCIE_ZUMA_DEVICE_TYPE);

	val = exynos_pcie_readl(elbi, PCIE_ZUMA_SOFT_PWR_RESET);
	val |= SOFT_NON_STICKY_RESET;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_SOFT_PWR_RESET);
	usleep_range(10, 12);
	val &= ~SOFT_NON_STICKY_RESET;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_SOFT_PWR_RESET);
	mdelay(1);
	val |= SOFT_NON_STICKY_RESET;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_SOFT_PWR_RESET);
}

/* ELBI runtime-relink config (downstream config_elbi): L1-exit disable, L1 mode
 * + master NAK, manual link-down reset, transfer-pending fence, Q-channel clock
 * ungated, and master-port NAK. */
static void exynos_zuma_config_elbi(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;
	u32 val;

	exynos_pcie_writel(elbi, DBI_L1_EXIT_DISABLE, PCIE_ZUMA_DBI_L1_EXIT_DISABLE);

	val = exynos_pcie_readl(elbi, PCIE_ZUMA_APP_REQ_EXIT_L1);
	val |= APP_REQ_EXIT_L1_MODE | L1_REQ_NAK_CTRL_MASTER;
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_APP_REQ_EXIT_L1);

	exynos_pcie_writel(elbi, LINKDOWN_RST_MANUAL, PCIE_ZUMA_LINKDOWN_RST_CTRL);
	exynos_pcie_writel(elbi, 1, PCIE_ZUMA_APP_XFER_PENDING);

	val = exynos_pcie_readl(elbi, PCIE_ZUMA_QCH_SEL);
	val &= ~(CLOCK_GATING_PMU_MASK | CLOCK_GATING_APB_MASK |
		 CLOCK_GATING_AXI_MASK);
	exynos_pcie_writel(elbi, val, PCIE_ZUMA_QCH_SEL);

	exynos_pcie_writel(elbi, NACK_ENABLE, PCIE_ZUMA_MSTR_PEND_SEL_NAK);
}

/* Wait for the retrained modem link to reach an up state (Recovery..L1_IDLE),
 * downstream wait_link_up -- broader than link_up()'s strict L0 so an L1-parked
 * link (the CP idles fast) still counts as trained. */
static int exynos_zuma_modem_wait_link(struct exynos_pcie *ep)
{
	u32 state;

	return readl_poll_timeout(ep->pci.elbi_base + PCIE_ZUMA_RDLH_LINKUP,
				  state,
				  (state & LTSSM_STATE_MASK) >=
				  DW_PCIE_LTSSM_RCVRY_LOCK &&
				  (state & LTSSM_STATE_MASK) <=
				  DW_PCIE_LTSSM_L1_IDLE,
				  PCIE_LINK_WAIT_STEP_US, PCIE_LINK_WAIT_US);
}

static int exynos_zuma_pcie_link_park(struct exynos_pcie *ep)
{
	void __iomem *elbi = ep->pci.elbi_base;
	u32 val;
	int ret;

	/*
	 * Keep the CP's PCIe refclk alive across the bounce: the PMA lanes are
	 * power-cycled (so the link retrains), but the PHY is NOT isolated, so the
	 * external PLL that clocks the discrete CP keeps running.  Without this the
	 * CP loses its reference clock during the relink and the retrain parks in
	 * Polling (ltssm 0x3).  Cleared in modem_link_up() once the link is back.
	 */
	exynos_pcie_phy_keep_refclk(ep->phy, true);

	/*
	 * Re-establishing the CP link needs a full PHY re-cal (a light bounce
	 * leaves the LTSSM stuck at PRE_DETECT_QUIET).  Park the link the way the
	 * downstream establish_link teardown does: drop AP2CP_WAKEUP (tell the CP
	 * the AP intends the link down), take the link orderly to L2, snapshot the
	 * integrated-MSI receiver (the controller reset zeroes it), assert PERST,
	 * switch the PHY sub-block clock to the safe OSC, then soft-reset the
	 * controller and power the PHY off.  link_up() reverses each step per
	 * retrain attempt.
	 */
	gpiod_set_value_cansleep(ep->cp_wakeup, 0);
	usleep_range(5000, 6000);

	/*
	 * Orderly L2 power-down BEFORE PERST, or MAIN does not survive the
	 * relink: at runtime the CP keeps its inbound doorbell decode armed
	 * through an L2 park but not through a surprise PERST at L1.  The wait
	 * for L2_IDLE is what dw_pcie_suspend_noirq() does after the same call.
	 */
	exynos_zuma_pcie_pme_turn_off(&ep->pci.pp);
	ret = readl_poll_timeout(elbi + PCIE_ZUMA_RDLH_LINKUP, val,
				 (val & LTSSM_STATE_MASK) ==
				 DW_PCIE_LTSSM_L2_IDLE,
				 PCIE_L2_ENTER_WAIT_STEP_US,
				 PCIE_L2_ENTER_WAIT_US);
	if (ret)
		dev_info(ep->pci.dev,
			 "link_down: did NOT reach L2_IDLE (ltssm %#x)\n",
			 val & LTSSM_STATE_MASK);
	else
		dev_dbg(ep->pci.dev, "link_down: reached L2_IDLE\n");

	/*
	 * Snapshot the integrated-MSI receiver before the controller reset zeroes
	 * it.  SOFT_RESET clears the MSI enable/mask/target registers, and
	 * dw_pcie_setup_rc() on the relink does not re-arm the RC's own receiver,
	 * so without this the CP's post-relink MSI (message 4 = INIT_START) is
	 * silently dropped.  link_up() restores it after setup_rc.
	 */
	ep->saved_msi_addr_lo = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_ADDR_LO);
	ep->saved_msi_addr_hi = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_ADDR_HI);
	ep->saved_msi_enable = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_INTR0_ENABLE);
	ep->saved_msi_mask = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_INTR0_MASK);
	ep->msi_saved = true;

	gpiod_set_value_cansleep(ep->perst_gpio, 0);	/* assert PERST */

	/*
	 * With the link down the CP stops driving CLKREQ#, so the external-PLL
	 * PHY clock is gated -- an ELBI access on it would stall the interconnect.
	 * Switch the PHY sub-block clock to the safe OSC before the soft reset.
	 */
	exynos_pcie_phy_safe_clk(ep->phy, true);

	dw_pcie_stop_link(&ep->pci);

	/*
	 * Controller soft reset (downstream link_down): pulse SOFT_RESET with the
	 * power bit low, then assert all.  Clears the half-dead MAC state so the
	 * next link_up re-config trains cleanly.
	 */
	exynos_pcie_writel(elbi, SOFT_RESET_PWR_PULSE, PCIE_ZUMA_SOFT_PWR_RESET);
	udelay(20);
	exynos_pcie_writel(elbi, SOFT_RESET_ALL, PCIE_ZUMA_SOFT_PWR_RESET);

	/*
	 * Power the PHY down (isolate) but keep it INIT'd -- link_up() cycles only
	 * the PHY power + PMA reset per retrain attempt, matching the downstream
	 * establish_link path, and re-running phy_init() each attempt would leak
	 * the init refcount across the repeated runtime relinks.  phy_power_off()
	 * isolates the PHY (PMU bit0=0), which would hang the first ELBI access;
	 * link_up() un-isolates with phy_reset() before it touches the controller.
	 */
	phy_power_off(ep->phy);
	ep->cp_phy_off = true;
	usleep_range(1000, 2000);
	return 0;
}

/*
 * The CP mask ROM links CH0 at Gen1; its second-stage bootloader runs the link
 * at Gen3, and the vendor poweron_pcie() retrains to max speed after the boot
 * bounce.  Direct a Gen3 speed change so the CP endpoint sees the full-speed
 * link it expects post-bounce (its doorbell stays dead on the Gen1 relink).
 */
static void exynos_zuma_pcie_gen3(struct dw_pcie *pci)
{
	u8 exp = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 reg16 = 0;
	u32 reg;
	int i;

	dw_pcie_dbi_ro_wr_en(pci);
	/* This PHY trains Gen3 without EQ phases 2/3; the modem relink path sets
	 * this too, but the Wi-Fi upshift comes straight here, so set it now. */
	dw_pcie_writel_dbi(pci, PCIE_GEN3_RELATED, GEN3_EQ_OFF);
	reg = dw_pcie_readl_dbi(pci, exp + PCI_EXP_LNKCAP);
	reg = (reg & ~PCI_EXP_LNKCAP_SLS) | PCI_EXP_LNKCAP_SLS_8_0GB;
	dw_pcie_writel_dbi(pci, exp + PCI_EXP_LNKCAP, reg);
	dw_pcie_dbi_ro_wr_dis(pci);

	reg16 = dw_pcie_readw_dbi(pci, exp + PCI_EXP_LNKCTL2);
	reg16 = (reg16 & ~PCI_EXP_LNKCTL2_TLS) | PCI_EXP_LNKCTL2_TLS_8_0GT;
	dw_pcie_writew_dbi(pci, exp + PCI_EXP_LNKCTL2, reg16);

	reg = dw_pcie_readl_dbi(pci, LINK_WIDTH_SPEED_CTRL);
	reg |= SPEED_CHANGE;
	dw_pcie_writel_dbi(pci, LINK_WIDTH_SPEED_CTRL, reg);

	reg16 = dw_pcie_readw_dbi(pci, exp + PCI_EXP_LNKCTL);
	reg16 |= PCI_EXP_LNKCTL_RL;			/* retrain link */
	dw_pcie_writew_dbi(pci, exp + PCI_EXP_LNKCTL, reg16);

	for (i = 0; i < 100; i++) {
		reg16 = dw_pcie_readw_dbi(pci, exp + PCI_EXP_LNKSTA);
		if ((reg16 & PCI_EXP_LNKSTA_CLS) == PCI_EXP_LNKSTA_CLS_8_0GB)
			break;
		usleep_range(1000, 2000);
	}
	dev_info(pci->dev, "link speed after retrain: %s (LNKSTA %#x)\n",
		 (reg16 & PCI_EXP_LNKSTA_CLS) == PCI_EXP_LNKSTA_CLS_8_0GB ?
			"Gen3" : "not Gen3", reg16);
}

static int exynos_zuma_pcie_link_retrain(struct exynos_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	int ret = -ETIMEDOUT, try;

	/* AP2CP_WAKEUP high: the CP gates its link participation on it. */
	gpiod_set_value_cansleep(ep->cp_wakeup, 1);

	/*
	 * Normal-boot post-bootloader CP endpoint negotiates Gen3 x2, so re-link
	 * at x2/Gen3 -- dw_pcie_setup_rc() arms the directed speed change, so
	 * training completes at Gen1 and upshifts.  The minidump agent (dump_relink)
	 * endpoint is Gen3 x1 -- CONFIRMED on device 2026-08-29 by reading EP
	 * config space at boot_stage DONE (LNKSTA 0x1013 -> CLS 3 NLW 1), so relink
	 * at x1 to match it.  NB the x1/x2 choice is NOT what blocks the dump
	 * relink: at x1 (matching the EP) it still parks in Polling (ltssm 0x3),
	 * because the post-PBL minidump EP does not drive its PHY for retraining
	 * after a link_down even though it raises CP2AP_WAKEUP -- a CP-firmware
	 * state, not an RC/geometry fault (the same link_up trains the normal-boot
	 * and dump-reset bounces).
	 */
	pci->num_lanes = ep->dump_relink ? 1 : 2;
	pci->max_link_speed = 3;

	/*
	 * Runtime relink retrain loop, ported wholesale from the downstream
	 * establish_link path (steffan-modem): retraining out of the orderly-L2
	 * park parks the LTSSM in Polling on the first PERST cycle, and a bare
	 * retry wedges the half-dead core, so re-run the FULL re-config -- PHY
	 * power cycle + PMA re-config + controller soft-reset pulse + ELBI
	 * re-config + PERST cycle + RC re-setup + Gen3-EQ-off -- on EVERY attempt.
	 *
	 * Crucially the PMA reset wipes the PHY's PMA/PCS configuration, which
	 * this driver programs in the PHY .init op (zuma_pcie_phy_init), so the
	 * tables MUST be re-written between the assert and release of the PMA
	 * reset -- exactly the cold host_init order (phy_reset, assert_pma,
	 * phy_init, release_pma, phy_power_on).  phy_init() is refcounted and
	 * would no-op on the second call, so drop the init count first with
	 * phy_exit(); the exit/init pair nets to zero across the bounce (the
	 * downstream PHY instead carries these table writes in its power_on, which
	 * its power_off/on cycle re-runs -- same effect, different split).  Without
	 * the re-write the PMA comes up unconfigured and the link parks in Polling.
	 *
	 * link_down() left the PHY powered off + PERST asserted, so the first pass
	 * skips the extra phy_power_off().
	 */
	for (try = 0; try < PCIE_MODEM_RELINK_RETRIES; try++) {
		gpiod_set_value_cansleep(ep->perst_gpio, 0);	/* assert PERST */
		usleep_range(1000, 2000);

		/*
		 * link_down() already parked the clock safe and powered the PHY
		 * off (cp_phy_off), so the first pass skips it; a retry re-enters
		 * with the PHY powered, so park + power it off before re-cal.
		 */
		if (!ep->cp_phy_off) {
			exynos_pcie_phy_safe_clk(ep->phy, true);
			phy_power_off(ep->phy);
		}
		ep->cp_phy_off = false;

		phy_exit(ep->phy);		/* drop init count so phy_init re-runs */
		phy_reset(ep->phy);		/* un-isolate PHY (PMU), re-lock clk */

		/* PMU PCIE_PHY/WAKE control (bit10) so the CP's PHY re-enables. */
		regmap_update_bits(ep->pmureg, ep->pmu_offset,
				   PCIE_ZUMA_PMU_PHY_CTRL, PCIE_ZUMA_PMU_PHY_CTRL);

		exynos_zuma_assert_pma_reset(ep);
		phy_init(ep->phy);		/* re-write PMA/PCS config tables */
		exynos_zuma_release_pma_reset(ep);
		ret = phy_power_on(ep->phy);
		if (ret)
			return ret;
		phy_calibrate(ep->phy);

		exynos_zuma_controller_reset_pulse(ep);
		exynos_zuma_config_elbi(ep);

		gpiod_set_value_cansleep(ep->perst_gpio, 1);	/* deassert PERST */
		usleep_range(PCIE_PERST_DELAY_US, PCIE_PERST_DELAY_US + 2000);

		dw_pcie_setup_rc(&pci->pp);

		/*
		 * Restore the integrated-MSI receiver the controller reset zeroed
		 * (link_down snapshot); setup_rc does not re-arm the RC's own
		 * enable/mask/target, so the CP's post-relink MSI would otherwise
		 * be dropped.
		 */
		if (ep->msi_saved) {
			dw_pcie_writel_dbi(pci, PCIE_MSI_ADDR_LO,
					   ep->saved_msi_addr_lo);
			dw_pcie_writel_dbi(pci, PCIE_MSI_ADDR_HI,
					   ep->saved_msi_addr_hi);
			dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_ENABLE,
					   ep->saved_msi_enable);
			dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK,
					   ep->saved_msi_mask);
		}

		/* setup_rc reset the RC's integrated-MSI summary routing; re-arm it
		 * so the CP's post-link MSI (INIT_START etc.) still reaches us. */
		if (IS_ENABLED(CONFIG_PCI_MSI)) {
			u32 v = exynos_pcie_readl(pci->elbi_base,
						  PCIE_ZUMA_IRQ2_EN);

			exynos_pcie_writel(pci->elbi_base, v | PCIE_ZUMA_IRQ2_MSI,
					   PCIE_ZUMA_IRQ2_EN);
		}

		/* Gen3 EQ off + aux-clk 26MHz: the controller soft-reset wiped
		 * both.  0xb40 clocks the L1SS substate timers -- with it stale
		 * every armed link wedges its L1.2 exit in RCVRY_LOCK (the
		 * known 24-vs-26MHz wedge; the boot-path write in start_link
		 * does not survive the relink).  Downstream programs 26MHz
		 * unconditionally on every channel, so both relink loops get it. */
		dw_pcie_dbi_ro_wr_en(pci);
		dw_pcie_writel_dbi(pci, PCIE_GEN3_RELATED, GEN3_EQ_OFF);
		dw_pcie_writel_dbi(pci, PCIE_AUX_CLK_FREQ_OFF,
				   PCIE_AUX_CLK_FREQ_26MHZ);
		dw_pcie_dbi_ro_wr_dis(pci);

		exynos_pcie_writel(pci->elbi_base, LTSSM_ENABLE,
				   PCIE_ZUMA_APP_LTSSM_ENABLE);
		usleep_range(1000, 1500);

		ret = exynos_zuma_modem_wait_link(ep);
		if (!ret) {
			u8 exp = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
			u16 lnksta;

			/*
			 * Let the directed speed change settle, then confirm
			 * Gen3: the post-PBL CP gates its IPC start on a Gen3 x2
			 * link.  A retrain out of the orderly-L2 park can train
			 * but stick below Gen3, so redo the full re-config
			 * (downstream establish_link retries the whole sequence).
			 */
			usleep_range(2800, 3000);
			lnksta = dw_pcie_readw_dbi(pci, exp + PCI_EXP_LNKSTA);
			if ((lnksta & PCI_EXP_LNKSTA_CLS) !=
			    PCI_EXP_LNKSTA_CLS_8_0GB &&
			    try < PCIE_MODEM_RELINK_RETRIES - 1) {
				dev_warn(pci->dev,
					 "modem relink below Gen3 (LNKSTA %#x), retrying\n",
					 lnksta);
				ret = -EAGAIN;
				continue;
			}
			dev_dbg(pci->dev, "modem link up (LNKSTA %#x)\n", lnksta);
			ret = 0;
			break;
		}
		dev_warn(pci->dev,
			 "modem relink attempt %d/%d failed (%d, ltssm %#x)\n",
			 try + 1, PCIE_MODEM_RELINK_RETRIES, ret,
			 exynos_pcie_readl(pci->elbi_base, PCIE_ZUMA_RDLH_LINKUP) &
			 LTSSM_STATE_MASK);
	}

	if (ret) {
		/*
		 * Every attempt failed: stop holding the refclk, park the PHY
		 * clock on the safe OSC so the RC stays touchable.
		 */
		exynos_pcie_phy_keep_refclk(ep->phy, false);
		exynos_pcie_phy_safe_clk(ep->phy, true);
		return ret;
	}

	/* Link back: drop the refclk hold and the transfer-pending fence. */
	exynos_pcie_phy_keep_refclk(ep->phy, false);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_ZUMA_APP_XFER_PENDING);
	return 0;
}

/*
 * L1SS substate mask applied to BOTH the RC 0x19c and EP 0x248 enable fields
 * at arm time.  { bit0 PCI-PM-L1.2, bit1 PCI-PM-L1.1, bit2 ASPM-L1.2,
 * bit3 ASPM-L1.1 }.  0xf = downstream parity; runtime-writable
 * (pci_exynos.wifi_l1ss_mask), takes effect at the next WLAN off/on arm.
 *
 * DEFAULT 0 (LTR-only) -- two independently-proven blockers remain before
 * 0xf can be the default (Aug 8 2026 on-device session, all via live
 * register experiments over ssh):
 *  1. The RC/PHY never re-asserts CLKREQ# for an L1.x-substate exit, and the
 *     EP's refclk buffer is hardware-gated by the PHYSICAL line level, so
 *     every refclk-gated substate exit dies (LTSSM RCVRY_LOCK 0xd stuck, or
 *     link drop to CONFIG 0x5).  PROVEN by forcing the gph3-1 pad to
 *     GPIO-output-low: with CLKREQ# electrically asserted, armed-0xf L1.2
 *     park/exit/re-park works flawlessly (EP BAR reads + PME teardowns
 *     reach L2_IDLE).  The MAC drives the pad push-pull (a pull-down cannot
 *     override) and pad-as-GPIO blinds the MAC's CLKREQ sensing (posted
 *     doorbell writes then get eaten by the SLV-NAK path), so the pad hack
 *     is not shippable as-is; the MAC-side assert-enable remains unfound
 *     (ruled out live: 0xC700 bit8, 0xC800 bits[6:5], PMA 0x32C, the
 *     SAMSUNG_WIFI always-on quartet + PCS 0x8=0x3D, pwrdn_clear values --
 *     all cold-boot defaults already match; ext-PLL stays LOCKED through
 *     the park, 0xC734 bit2).
 *  2. Even with the link exit fixed (pad forced), dhd_open still times out
 *     ~5s after the arm: the BCM4390 firmware appears to engage its
 *     deep-sleep (DS) protocol once L1SS+LTR are armed, and mainline dhd's
 *     DS/device-wake handling is part of the unrestored defaults (task
 *     #21).  With mask=0 dhd_open succeeds 100%.
 */
static uint wifi_l1ss_mask = 0x0;
module_param(wifi_l1ss_mask, uint, 0644);
MODULE_PARM_DESC(wifi_l1ss_mask,
		 "BCM4390 L1SS substate enable mask (bit0 PM-L1.2, bit1 PM-L1.1, bit2 ASPM-L1.2, bit3 ASPM-L1.1)");

/* Sample the LTSSM a few times to tell a stuck state from a cycling one. */
static void zumapro_pcie_ltssm_samples(struct exynos_pcie *ep, const char *tag)
{
	void __iomem *elbi = ep->pci.elbi_base;
	u32 s[5];
	int i;

	for (i = 0; i < 5; i++) {
		s[i] = exynos_pcie_readl(elbi, PCIE_ZUMA_RDLH_LINKUP) &
		       LTSSM_STATE_MASK;
		udelay(10);
	}
	dev_err(ep->pci.dev, "%s: ltssm samples %#x %#x %#x %#x %#x\n",
		tag, s[0], s[1], s[2], s[3], s[4]);
}

/*
 * Wi-Fi (BCM4390) runtime link down/up -- the real (downstream-shaped) pair,
 * replacing the earlier passive/no-op stubs.  Downstream dhd routes BOTH the
 * D3 system-suspend path and the WLAN power-off path through
 * exynos_pcie_pm_suspend() -> rc_poweroff(): orderly PME_Turn_Off to L2, PERST
 * asserted, LTSSM stopped, controller soft-reset, PHY powered down -- and
 * rebuilds everything in rc_poweron() on the way back.  WL_REG_ON (not PERST)
 * is what keeps the BCM4390's firmware alive, so the teardown is safe in both
 * paths.
 *
 * WHY the passive design had to go: it left the RC live and armed while WBRC
 * yanked WL_REG_ON.  Unarmed (LTR-only) that degrades to Detect and the LTSSM
 * re-trains on its own -- the bring-up behavior the old comment relied on.
 * With ASPM L1/L1.2 armed (task #20) the power yank drops the link from L1,
 * and with LINKDOWN_RST_MANUAL set this controller does NOT self-recover from
 * a link-down event (the recovery IRQ is task #19): the RC stays poisoned and
 * every later WBRC cycle fails in ~200ms until reboot (observed Aug 6).  The
 * old "poking LTSSM mid-Detect parks the link" observation was about a LIGHT
 * bounce; the modem relink loop below-ported here re-runs the FULL PHY re-cal
 * per attempt, which is exactly what makes driving the LTSSM safe.
 *
 * These operate on the Wi-Fi RC instance selected by rc_dev; ELBI stays
 * reachable regardless of link state.
 */
int zumapro_pcie_wifi_link_up(struct device *rc_dev)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);
	struct dw_pcie *pci;
	int ret = -ETIMEDOUT, try;
	u32 val;

	if (!ep)
		return -ENODEV;
	pci = &ep->pci;

	/*
	 * Fast path (downstream rc_poweron's STATE_LINK_UP short-circuit): the
	 * link is already trained -- the boot-time link at first WLAN-on, or a
	 * WBRC cycle the LTSSM already re-detected.  Preserves the proven
	 * bring-up flow untouched.
	 */
	/* Only read the LTSSM while the PHY is not parked (see link_up()). */
	if (!ep->wifi_phy_off) {
		val = exynos_pcie_readl(pci->elbi_base, PCIE_ZUMA_RDLH_LINKUP) &
		      LTSSM_STATE_MASK;
		if (val >= DW_PCIE_LTSSM_RCVRY_LOCK &&
		    val <= DW_PCIE_LTSSM_L1_IDLE)
			return 0;
	}

	/*
	 * Full relink, the modem establish_link loop with Wi-Fi parameters (x1;
	 * no Gen3 gate -- the BCM4390's boot state doesn't hold IPC hostage to
	 * link speed the way the CP does).  See the modem loop's comment for
	 * why every attempt re-runs the complete PHY re-cal: a light retry
	 * parks the LTSSM in Polling/PRE_DETECT_QUIET.
	 */
	for (try = 0; try < PCIE_MODEM_RELINK_RETRIES; try++) {
		gpiod_set_value_cansleep(ep->perst_gpio, 0);
		usleep_range(1000, 2000);

		/* link_down() already parked the clock + PHY on the first pass. */
		if (!ep->wifi_phy_off) {
			exynos_pcie_phy_safe_clk(ep->phy, true);
			phy_power_off(ep->phy);
		}
		ep->wifi_phy_off = false;

		phy_exit(ep->phy);	/* drop init count so phy_init re-runs */
		phy_reset(ep->phy);	/* un-isolate PHY (PMU), re-lock clk */

		regmap_update_bits(ep->pmureg, ep->pmu_offset,
				   PCIE_ZUMA_PMU_PHY_CTRL,
				   PCIE_ZUMA_PMU_PHY_CTRL);

		exynos_zuma_assert_pma_reset(ep);
		phy_init(ep->phy);	/* re-write PMA/PCS config tables */
		exynos_zuma_release_pma_reset(ep);
		ret = phy_power_on(ep->phy);
		if (ret)
			return ret;
		phy_calibrate(ep->phy);

		exynos_zuma_controller_reset_pulse(ep);
		exynos_zuma_config_elbi(ep);

		gpiod_set_value_cansleep(ep->perst_gpio, 1);
		usleep_range(PCIE_PERST_DELAY_US, PCIE_PERST_DELAY_US + 2000);

		dw_pcie_setup_rc(&pci->pp);

		/* Restore the integrated-MSI receiver the controller reset
		 * zeroed (link_down snapshot); setup_rc does not re-arm it. */
		if (ep->msi_saved) {
			dw_pcie_writel_dbi(pci, PCIE_MSI_ADDR_LO,
					   ep->saved_msi_addr_lo);
			dw_pcie_writel_dbi(pci, PCIE_MSI_ADDR_HI,
					   ep->saved_msi_addr_hi);
			dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_ENABLE,
					   ep->saved_msi_enable);
			dw_pcie_writel_dbi(pci, PCIE_MSI_INTR0_MASK,
					   ep->saved_msi_mask);
		}

		/* setup_rc reset the RC's integrated-MSI summary routing. */
		if (IS_ENABLED(CONFIG_PCI_MSI)) {
			u32 v = exynos_pcie_readl(pci->elbi_base,
						  PCIE_ZUMA_IRQ2_EN);

			exynos_pcie_writel(pci->elbi_base, v | PCIE_ZUMA_IRQ2_MSI,
					   PCIE_ZUMA_IRQ2_EN);
		}

		/* Gen3 EQ off + aux-clk 26MHz: the controller soft-reset wiped
		 * both.  0xb40 clocks the L1SS substate timers -- with it stale
		 * every armed link wedges its L1.2 exit in RCVRY_LOCK (the
		 * known 24-vs-26MHz wedge; the boot-path write in start_link
		 * does not survive the relink).  Downstream programs 26MHz
		 * unconditionally on every channel, so both relink loops get it. */
		dw_pcie_dbi_ro_wr_en(pci);
		dw_pcie_writel_dbi(pci, PCIE_GEN3_RELATED, GEN3_EQ_OFF);
		dw_pcie_writel_dbi(pci, PCIE_AUX_CLK_FREQ_OFF,
				   PCIE_AUX_CLK_FREQ_26MHZ);
		dw_pcie_dbi_ro_wr_dis(pci);

		exynos_pcie_writel(pci->elbi_base, LTSSM_ENABLE,
				   PCIE_ZUMA_APP_LTSSM_ENABLE);
		usleep_range(1000, 1500);

		ret = exynos_zuma_modem_wait_link(ep);
		if (!ret)
			break;
		dev_warn(pci->dev,
			 "wifi relink attempt %d/%d failed (%d, ltssm %#x)\n",
			 try + 1, PCIE_MODEM_RELINK_RETRIES, ret,
			 exynos_pcie_readl(pci->elbi_base,
					   PCIE_ZUMA_RDLH_LINKUP) &
			 LTSSM_STATE_MASK);
	}

	if (ret) {
		/* Park the PHY clock on the safe OSC so the RC stays touchable. */
		exynos_pcie_phy_safe_clk(ep->phy, true);
		return ret;
	}

	/* Upshift the fresh Gen1 link to Gen3 (logs the final speed). */
	exynos_zuma_pcie_gen3(pci);
	exynos_pcie_writel(pci->elbi_base, 0, PCIE_ZUMA_APP_XFER_PENDING);
	return 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_wifi_link_up);

int zumapro_pcie_wifi_link_down(struct device *rc_dev)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);
	void __iomem *elbi;
	unsigned long flags;
	u32 val, mode;
	int ret;

	if (!ep)
		return -ENODEV;
	if (ep->wifi_phy_off)		/* already torn down -- idempotent */
		return 0;
	elbi = ep->pci.elbi_base;

	/*
	 * Bookkeeping disarm: the soft reset below wipes the RC-side L1SS arm
	 * state and dhd re-arms only after the next firmware download (its
	 * JIRA SWWLAN-139454 rule), so the armed flag must drop with the link.
	 */
	spin_lock_irqsave(&ep->wifi_l1ss_lock, flags);
	ep->wifi_l1ss_armed = false;
	spin_unlock_irqrestore(&ep->wifi_l1ss_lock, flags);

	/*
	 * Orderly L2 power-down BEFORE PERST (downstream
	 * exynos_pcie_rc_send_pme_turn_off): only while the link is up; ELBI
	 * access is safe -- the EP still drives CLKREQ#.  Proceed on timeout
	 * (like downstream) but log the reached state.
	 */
	val = exynos_pcie_readl(elbi, PCIE_ZUMA_RDLH_LINKUP) & LTSSM_STATE_MASK;
	dev_info(ep->pci.dev, "wifi link_down: entry ltssm %#x\n", val);
	if (val >= DW_PCIE_LTSSM_RCVRY_LOCK && val <= DW_PCIE_LTSSM_L1_IDLE) {
		/* PCIE_IRQ_PULSE is write-1-to-clear; clear stale PM_TO_ACK. */
		val = exynos_pcie_readl(elbi, PCIE_IRQ_PULSE);
		exynos_pcie_writel(elbi, val, PCIE_IRQ_PULSE);

		exynos_pcie_writel(elbi, 1, PCIE_APP_REQ_EXIT_L1);
		mode = exynos_pcie_readl(elbi, PCIE_ZUMA_APP_REQ_EXIT_L1);
		mode &= ~APP_REQ_EXIT_L1_MODE;
		mode |= L1_REQ_NAK_CTRL_MASTER;
		exynos_pcie_writel(elbi, mode, PCIE_ZUMA_APP_REQ_EXIT_L1);

		exynos_pcie_writel(elbi, 1, PCIE_XMIT_PME_TURNOFF);
		ret = readl_poll_timeout(elbi + PCIE_IRQ_PULSE, val,
					 val & IRQ_RADM_PM_TO_ACK,
					 PCIE_L2_ENTER_WAIT_STEP_US,
					 PCIE_L2_ENTER_WAIT_US);
		if (ret)
			dev_warn(ep->pci.dev,
				 "no PM_TO_ACK from BCM4390 (irq %#x)\n", val);
		udelay(10);
		exynos_pcie_writel(elbi, 0, PCIE_XMIT_PME_TURNOFF);

		ret = readl_poll_timeout(elbi + PCIE_ZUMA_RDLH_LINKUP, val,
					 (val & LTSSM_STATE_MASK) ==
					 DW_PCIE_LTSSM_L2_IDLE,
					 PCIE_L2_ENTER_WAIT_STEP_US,
					 PCIE_L2_ENTER_WAIT_US);
		if (ret) {
			dev_info(ep->pci.dev,
				 "wifi link_down: did NOT reach L2_IDLE (ltssm %#x)\n",
				 val & LTSSM_STATE_MASK);
			zumapro_pcie_ltssm_samples(ep, "wifi link_down");
		} else {
			dev_info(ep->pci.dev, "wifi link_down: reached L2_IDLE\n");
		}
	}

	/* Snapshot the integrated-MSI receiver before the reset zeroes it. */
	ep->saved_msi_addr_lo = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_ADDR_LO);
	ep->saved_msi_addr_hi = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_ADDR_HI);
	ep->saved_msi_enable = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_INTR0_ENABLE);
	ep->saved_msi_mask = dw_pcie_readl_dbi(&ep->pci, PCIE_MSI_INTR0_MASK);
	ep->msi_saved = true;

	gpiod_set_value_cansleep(ep->perst_gpio, 0);	/* assert PERST */

	/*
	 * With the link down the EP stops driving CLKREQ#, so the external-PLL
	 * PHY clock gates -- an ELBI access on it would stall the interconnect.
	 * Switch the PHY sub-block clock to the safe OSC before the soft reset.
	 */
	exynos_pcie_phy_safe_clk(ep->phy, true);

	dw_pcie_stop_link(&ep->pci);

	/* Controller soft reset: clears the (possibly armed/half-dead) MAC
	 * state so the next link_up re-config trains cleanly. */
	exynos_pcie_writel(elbi, SOFT_RESET_PWR_PULSE, PCIE_ZUMA_SOFT_PWR_RESET);
	udelay(20);
	exynos_pcie_writel(elbi, SOFT_RESET_ALL, PCIE_ZUMA_SOFT_PWR_RESET);

	/* Power the PHY down (isolate) but keep it INIT'd; link_up() cycles
	 * PHY power + PMA reset per attempt (see the modem pair). */
	phy_power_off(ep->phy);
	ep->wifi_phy_off = true;
	usleep_range(1000, 2000);
	return 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_wifi_link_down);

int zumapro_pcie_wifi_link_status(struct device *rc_dev)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);

	if (!ep)
		return 0;
	return exynos_zuma_pcie_link_up(&ep->pci) ? 1 : 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_wifi_link_status);

/*
 * Wi-Fi (BCM4390) PCIe L1SS + LTR + L1.2 enable -- a faithful port of the
 * downstream RC driver's exynos_pcie_rc_set_l1ss() EP_BCM_WIFI branch from the
 * ZUMA driver (google-modules .../dwc/pcie-exynos-rc.c), NOT the gs101/gs201
 * one (.../dwc-whi/), which an earlier attempt ported by mistake.  The two
 * differ in exactly one value: TPowerOn, 130us (whi) vs 200us (zuma), written
 * to BOTH the RC and EP L1SS_CONTROL2.  TPowerOn is the time the link partner
 * budgets for the PHY/refclk to return on L1.2 exit; the earlier 130us arm
 * wedged the link on first exit (LTSSM parked in RCVRY_LOCK, EP reads 00:..)
 * -- consistent with resuming against a PHY that wasn't ready -- and also
 * predated the zuma PHY-cal L1.2 pieces now in phy-exynos-pcie.c (ext-PLL
 * refclk, CLKREQ-decoupled L1.2 PMA config, 7.68us L1.2 delay) and the 26MHz
 * aux-clk fix.  Parity note: downstream komodo does NO software L1-exit before
 * MMIO (DHD_PCIE_L1_EXIT_DURING_IO is defined in no downstream Makefile and
 * dhd_plat_l1_exit has zero callers) -- armed L1.2 must exit in hardware.
 * mainline pci-exynos trains the link with ASPM-L1 cleared; this function IS
 * the post-enumeration negotiation that turns it on.  Without it the BCM4390
 * firmware never sees LTR active and wedges its TX path under sustained load.
 * Run AFTER the endpoint is enumerated + firmware is up (dhd calls it via
 * dhd_plat_l1ss_ctrl).  RC config = DBI; EP config = domain:01:00.0 config space.
 */
/* RC-side (DBI) L1SS registers + values (pcie-exynos-common.h) */
#define PCIE_LINK_L1SS_CONTROL		0x19c
#define PCIE_LINK_L1SS_CONTROL2		0x1a0
#define PCIE_L1_SUBSTATES_OFF		0xb44
#define PCIE_L1_SUB_VAL			0xea
#define PORT_LINK_TCOMMON_32US		(0x20 << 8)
#define PORT_LINK_L12_LTR_THRESHOLD	(0x40a0 << 16)
/* L1SS enable bitfield [3:0] = { bit0 PCI-PM-L1.2, bit1 PCI-PM-L1.1,
 * bit2 ASPM-L1.2, bit3 ASPM-L1.1 }; downstream arms all four. */
#define PORT_LINK_L1SS_ENABLE		(0xf << 0)
/* zuma value; the whi driver (and the failed earlier arm) uses 130us (0x69). */
#define PORT_LINK_TPOWERON_200US	(0xa1 << 0)
/* EP-side (BCM4390) config offsets + values */
#define WIFI_L1SS_CONTROL		0x248
#define WIFI_L1SS_CONTROL2		0x24c
#define WIFI_L1SS_LTR_LATENCY		0x1b4
#define WIFI_L1SS_LINKCTRL		0xbc
#define WIFI_PCI_EXP_DEVCTL2		0xd4
#define WIFI_ASPM_CONTROL_MASK		(0x3 << 0)
#define WIFI_ASPM_L1_ENTRY_EN		(0x2 << 0)
#define WIFI_USE_SAME_REF_CLK		(0x1 << 6)
#define WIFI_CLK_REQ_EN			(0x1 << 8)
#define WIFI_ALL_PM_ENABEL		(0xf << 0)
#define WIFI_COMMON_RESTORE_TIME	(0xa << 8)
#define MAX_NO_SNOOP_LAT_VALUE_3	(3 << 16)
#define MAX_SNOOP_LAT_VALUE_3		(3 << 0)
#define MAX_NO_SNOOP_LAT_SCALE_MS	(0x4 << 26)
#define MAX_SNOOP_LAT_SCALE_MS		(0x4 << 10)

static struct pci_bus *zumapro_pcie_wifi_ep_bus(struct exynos_pcie *ep)
{
	int domain = pci_domain_nr(ep->pci.pp.bridge->bus);

	return pci_find_bus(domain, 1);		/* EP at domain:01:00.0 */
}

int zumapro_pcie_wifi_l1ss_enable(struct device *rc_dev)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);
	unsigned int devfn = PCI_DEVFN(0, 0);
	struct pci_bus *ep_bus;
	unsigned long flags;
	struct dw_pcie *pci;
	u8 exp;
	u32 val;

	if (!ep)
		return -ENODEV;
	pci = &ep->pci;
	ep_bus = zumapro_pcie_wifi_ep_bus(ep);
	if (!ep_bus)
		return -ENODEV;
	exp = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);

	spin_lock_irqsave(&ep->wifi_l1ss_lock, flags);

	/* Defensive re-assert of the 26MHz aux-clock frequency: 0xb40 clocks
	 * the L1SS substate timers and a wrong value wedges the L1.2 exit in
	 * RCVRY_LOCK.  start_link writes it at boot but a runtime-relinked
	 * controller (soft reset) comes back with the reset default -- make
	 * the arm self-sufficient on whichever link it runs. */
	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi(pci, PCIE_AUX_CLK_FREQ_OFF, PCIE_AUX_CLK_FREQ_26MHZ);
	dw_pcie_dbi_ro_wr_dis(pci);

	/* 1. PCIPM RC: TPowerOn 200us, TPowerOff/T_L1.2/T_PCLKACK (3/10/2 us),
	 * LTR mechanism, then L1.2 LTR threshold 160us + TCommon (reset 0xa |
	 * 0x20 = 42us) + L1SS enable 0xf. */
	dw_pcie_writel_dbi(pci, PCIE_LINK_L1SS_CONTROL2,
			   PORT_LINK_TPOWERON_200US);
	dw_pcie_writel_dbi(pci, PCIE_L1_SUBSTATES_OFF, PCIE_L1_SUB_VAL);
	val = dw_pcie_readl_dbi(pci, exp + PCI_EXP_DEVCTL2);
	val |= PCI_EXP_DEVCTL2_LTR_EN;
	dw_pcie_writel_dbi(pci, exp + PCI_EXP_DEVCTL2, val);
	val = dw_pcie_readl_dbi(pci, PCIE_LINK_L1SS_CONTROL);
	val |= PORT_LINK_L12_LTR_THRESHOLD | PORT_LINK_TCOMMON_32US |
	       (wifi_l1ss_mask & PORT_LINK_L1SS_ENABLE);
	dw_pcie_writel_dbi(pci, PCIE_LINK_L1SS_CONTROL, val);

	/* 2. PCIPM EP: TPowerOn 200us, reported LTR latency 3ms/3ms, LTR
	 * mechanism, then threshold 160us + TCommon 10us + L1SS enable 0xf. */
	pci_bus_write_config_dword(ep_bus, devfn, WIFI_L1SS_CONTROL2,
				   PORT_LINK_TPOWERON_200US);
	pci_bus_write_config_dword(ep_bus, devfn, WIFI_L1SS_LTR_LATENCY,
				   MAX_NO_SNOOP_LAT_SCALE_MS | MAX_NO_SNOOP_LAT_VALUE_3 |
				   MAX_SNOOP_LAT_SCALE_MS | MAX_SNOOP_LAT_VALUE_3);
	pci_bus_read_config_dword(ep_bus, devfn, WIFI_PCI_EXP_DEVCTL2, &val);
	val |= PCI_EXP_DEVCTL2_LTR_EN;
	pci_bus_write_config_dword(ep_bus, devfn, WIFI_PCI_EXP_DEVCTL2, val);
	pci_bus_read_config_dword(ep_bus, devfn, WIFI_L1SS_CONTROL, &val);
	val |= PORT_LINK_L12_LTR_THRESHOLD | WIFI_COMMON_RESTORE_TIME |
	       (wifi_l1ss_mask & WIFI_ALL_PM_ENABEL);
	pci_bus_write_config_dword(ep_bus, devfn, WIFI_L1SS_CONTROL, val);

	/* Re-advertise ASPM L1 support in LNKCAP first: start_link cleared it
	 * (safe baseline so enumeration never auto-arms ASPM), and the arm
	 * below is hollow while the capability reads "no ASPM" -- the earlier
	 * on-device "LNKCAP-re-advertise" finding.  Downstream never clears
	 * LNKCAP, so this write has no downstream counterpart. */
	dw_pcie_dbi_ro_wr_en(pci);
	val = dw_pcie_readl_dbi(pci, exp + PCI_EXP_LNKCAP);
	val |= PCI_EXP_LNKCAP_ASPM_L1;
	dw_pcie_writel_dbi(pci, exp + PCI_EXP_LNKCAP, val);
	dw_pcie_dbi_ro_wr_dis(pci);

	/* 3. ASPM RC: common clock + ASPM L1 entry (only if an ASPM substate
	 * is in the mask -- PM-only bisects must not arm ASPM L1). */
	val = dw_pcie_readl_dbi(pci, exp + PCI_EXP_LNKCTL);
	val &= ~PCI_EXP_LNKCTL_ASPMC;
	val |= PCI_EXP_LNKCTL_CCC;
	if (wifi_l1ss_mask & 0xc)
		val |= PCI_EXP_LNKCTL_ASPM_L1;
	dw_pcie_writel_dbi(pci, exp + PCI_EXP_LNKCTL, val);

	/* 4. ASPM EP: CLKREQ + same refclk + ASPM L1 entry. */
	pci_bus_read_config_dword(ep_bus, devfn, WIFI_L1SS_LINKCTRL, &val);
	val &= ~WIFI_ASPM_CONTROL_MASK;
	val |= WIFI_CLK_REQ_EN | WIFI_USE_SAME_REF_CLK;
	if (wifi_l1ss_mask & 0xc)
		val |= WIFI_ASPM_L1_ENTRY_EN;
	pci_bus_write_config_dword(ep_bus, devfn, WIFI_L1SS_LINKCTRL, val);

	ep->wifi_l1ss_armed = true;

	spin_unlock_irqrestore(&ep->wifi_l1ss_lock, flags);

	dev_info(pci->dev,
		 "Wi-Fi BCM4390 L1SS %#x + LTR armed (zuma seq, TPowerOn 200us)\n",
		 wifi_l1ss_mask & 0xf);
	return 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_wifi_l1ss_enable);

int zumapro_pcie_wifi_l1ss_disable(struct device *rc_dev)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);
	unsigned int devfn = PCI_DEVFN(0, 0);
	struct pci_bus *ep_bus;
	unsigned long flags;
	struct dw_pcie *pci;
	u8 exp;
	u32 val;

	if (!ep)
		return -ENODEV;
	pci = &ep->pci;
	ep_bus = zumapro_pcie_wifi_ep_bus(ep);
	if (!ep_bus)
		return -ENODEV;
	exp = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);

	spin_lock_irqsave(&ep->wifi_l1ss_lock, flags);

	/* Downstream disable order: ASPM EP -> ASPM RC -> PCIPM EP -> PCIPM RC
	 * (exact reverse of enable, so L1 entry is off before L1SS unwinds). */
	pci_bus_read_config_dword(ep_bus, devfn, WIFI_L1SS_LINKCTRL, &val);
	val &= ~WIFI_ASPM_CONTROL_MASK;
	pci_bus_write_config_dword(ep_bus, devfn, WIFI_L1SS_LINKCTRL, val);

	val = dw_pcie_readl_dbi(pci, exp + PCI_EXP_LNKCTL);
	val &= ~PCI_EXP_LNKCTL_ASPMC;
	dw_pcie_writel_dbi(pci, exp + PCI_EXP_LNKCTL, val);

	pci_bus_read_config_dword(ep_bus, devfn, WIFI_L1SS_CONTROL, &val);
	val &= ~WIFI_ALL_PM_ENABEL;
	pci_bus_write_config_dword(ep_bus, devfn, WIFI_L1SS_CONTROL, val);

	val = dw_pcie_readl_dbi(pci, PCIE_LINK_L1SS_CONTROL);
	val &= ~PORT_LINK_L1SS_ENABLE;
	dw_pcie_writel_dbi(pci, PCIE_LINK_L1SS_CONTROL, val);

	ep->wifi_l1ss_armed = false;

	spin_unlock_irqrestore(&ep->wifi_l1ss_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_wifi_l1ss_disable);

/*
 * Transient SW L1-exit -- faithful port of the zuma downstream
 * exynos_pcie_l1_exit() (dwc/pcie-exynos-rc.c): flip the L1-exit controller to
 * SW mode with the exit request raised, poll LTSSM to L0 (<=3ms), then hand
 * back to HW mode.  ELBI-only, so it is safe against a link parked in L1.x
 * (the APB side stays clocked; no config/DBI TLPs are generated).  Skipped
 * when L1SS is not armed: the link then never leaves L0 and the dance would
 * only perturb LTSSM (poking APP_REQ_EXIT_L1 mid-Detect parks the link -- see
 * zumapro_pcie_wifi_link_up()).  Parity note: downstream komodo EXPORTS this
 * but never calls it (no DHD_PCIE_L1_EXIT_DURING_IO, no dhd_plat_l1_exit
 * callers); it is wired to dhd as a recovery/diagnostic hook, and its -EPIPE
 * path logs the stuck LTSSM state -- the exact datum needed if an armed-0xf
 * exit ever hangs again.
 */
#define MAX_L1_EXIT_TIMEOUT	300	/* x10us = 3ms, downstream value */

int zumapro_pcie_wifi_l1_exit(struct device *rc_dev)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);
	void __iomem *elbi;
	unsigned long flags;
	u32 val, count = 0;
	int ret = 0;

	if (!ep)
		return -ENODEV;
	elbi = ep->pci.elbi_base;

	spin_lock_irqsave(&ep->wifi_l1ss_lock, flags);

	if (ep->wifi_l1ss_armed) {
		/* Raise the exit request, then switch exit control to SW. */
		exynos_pcie_writel(elbi, 1, PCIE_APP_REQ_EXIT_L1);
		val = exynos_pcie_readl(elbi, PCIE_ZUMA_APP_REQ_EXIT_L1);
		val &= ~APP_REQ_EXIT_L1_MODE;
		exynos_pcie_writel(elbi, val, PCIE_ZUMA_APP_REQ_EXIT_L1);

		while (count < MAX_L1_EXIT_TIMEOUT) {
			val = exynos_pcie_readl(elbi, PCIE_ZUMA_RDLH_LINKUP) &
			      LTSSM_STATE_MASK;
			if (val == DW_PCIE_LTSSM_L0)
				break;
			count++;
			udelay(10);
		}

		if (count >= MAX_L1_EXIT_TIMEOUT) {
			dev_err(ep->pci.dev,
				"l1_exit: no L0 within 3ms (ltssm %#x)\n", val);
			zumapro_pcie_ltssm_samples(ep, "l1_exit");
			ret = -EPIPE;
		}

		/* Back to HW exit control, drop the request. */
		val = exynos_pcie_readl(elbi, PCIE_ZUMA_APP_REQ_EXIT_L1);
		val |= APP_REQ_EXIT_L1_MODE;
		exynos_pcie_writel(elbi, val, PCIE_ZUMA_APP_REQ_EXIT_L1);
		exynos_pcie_writel(elbi, 0, PCIE_APP_REQ_EXIT_L1);
	}

	spin_unlock_irqrestore(&ep->wifi_l1ss_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_wifi_l1_exit);

/*
 * Nudge AP2CP_WAKEUP so a parked CP raises CP2AP_WAKEUP and the modem driver's
 * wakeup IRQ can relink (downstream s5100_try_gpio_cp_wakeup(), the AP-initiated
 * half of pcie_send_ap2cp_irq()).  Only the GPIO edge is driven here -- the
 * actual relink runs from exynos_zuma_pcie_link_retrain() once the CP answers --
 * so this is a cheap, non-blocking poke the modem send path can issue while the
 * link is parked.  Uses the non-sleeping accessor: the send path reaches this
 * from the MSI hard-IRQ handler and cp_wakeup is a memory-mapped SoC GPIO.
 */
int zumapro_pcie_modem_wake(struct device *rc_dev)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);

	if (!ep)
		return -ENODEV;
	gpiod_set_value(ep->cp_wakeup, 1);
	dev_info(ep->pci.dev, "AP2CP_WAKEUP nudged, reads back %d\n",
		 gpiod_get_value(ep->cp_wakeup));
	return 0;
}
EXPORT_SYMBOL_GPL(zumapro_pcie_modem_wake);

/*
 * FULL CP cold power cycle -- a faithful port of the downstream power_on_cp()'s
 * gpio_power_offon_cp() (non-WRESET_WA).  Unlike the warm reset
 * (exynos_cp_power_warm_reset(), a CP_WRST pulse that leaves CP_PWR asserted so a
 * running MAIN survives in self-refresh DRAM), this genuinely powers the CP
 * down (drops CP_PWR and PM_WRST, resetting the CP PMIC) and back up, so a
 * crashed / self-reset MAIN is guaranteed back in its boot ROM.  This is what
 * the vendor runs to recover a CP after the cp_active crash indication; a
 * warm reset alone cannot stop a live MAIN, which is why a fresh download then
 * lands on it and wedges at INIT_START.
 *
 * The S5910 DCXO clock buffer is only ever RE-ARMED here (its on_seq, applied
 * while the CP is held in NRESET), never shut down -- the downstream normal
 * power path does the same; the shutdown sequence belongs to power_shutdown.
 * Delays and ordering are byte-for-byte the vendor's (mif_gpio_set_value's
 * post-set msleep).
 */
static int exynos_zuma_pcie_cp_power_cycle(struct exynos_pcie *ep)
{
	if (!ep->cp_power)
		return -ENODEV;

	/*
	 * Isolate the RC before CP_PWR drops: with the endpoint about to vanish,
	 * an in-flight RC access would take an SError.  link_down asserts PERST
	 * and powers the PHY off (sets cp_phy_off), so link_up() below does the
	 * full re-init retrain.  Skip if the previous instance already parked it.
	 */
	if (!ep->cp_phy_off)
		exynos_zuma_pcie_link_park(ep);

	/*
	 * Pulse AP2CP_WAKEUP (the RC-owned link signal) then delegate the rail
	 * cold cycle -- power off with the S5910 re-armed while held in reset,
	 * then back on -- to the CP power sequencer.
	 */
	gpiod_set_value_cansleep(ep->cp_wakeup, 1);
	msleep(10);
	gpiod_set_value_cansleep(ep->cp_wakeup, 0);
	exynos_cp_power_cold_cycle(ep->cp_power);

	return exynos_zuma_pcie_link_retrain(ep);
}

/*
 * Carry the AP's sleep state to the CP.  The line itself belongs to the CP
 * power sequencer; this is the modem driver's route to it, the same way the
 * resets are.  Callable from noirq system-sleep callbacks: nothing below
 * sleeps.
 */

int zumapro_pcie_modem_set_ap_active(struct device *rc_dev, bool active)
{
	struct exynos_pcie *ep = zumapro_pcie_from_dev(rc_dev);

	if (!ep || !ep->cp_power)
		return -ENODEV;

	return exynos_cp_power_set_ap_active(ep->cp_power, active);
}
EXPORT_SYMBOL_GPL(zumapro_pcie_modem_set_ap_active);

/*
 * Warm-reset the CP back into its boot ROM and wait for its endpoint to
 * re-link, so the modem driver can (re-)run its boot sequence from scratch.
 *
 * At cold boot the controller probe already reset the CP (exynos_cp_power_warm_reset()
 * before link training).  But on a bare modem-module reload (rmmod/insmod with no
 * reboot) nothing else resets it, so BL1 would land on a still-running MAIN and
 * boot_stage never advances.  The modem driver calls this at the top of its probe
 * -- after it has found the (already-enumerated) endpoint but before it programs
 * MSI/BAR0 -- so both the cold and the reload path continue against a fresh boot
 * ROM.  cp_pwr stays on (MAIN survives in the CP's self-powered DRAM), only the
 * baseband is pulsed, then we wait for the Gen1 boot-ROM link to re-train; the
 * caller reprograms the endpoint's config (MSI target, doorbell BAR) afterwards.
 */
static int exynos_zuma_pcie_cp_reset(struct exynos_pcie *ep, bool dump)
{
	if (!ep->cp_power)
		return -ENODEV;

	/* Dump relink stays at the CP's x1 (see modem_link_up); normal boot is x2. */
	ep->dump_relink = dump;

	exynos_cp_power_warm_reset(ep->cp_power, dump);

	/*
	 * If the previous modem instance parked the link (link_down: PHY off,
	 * LTSSM disabled), a plain wait can never train -- run the full
	 * re-init relink.  Otherwise the LTSSM is still armed and the
	 * freshly-reset boot ROM re-trains by itself; fall back to the full
	 * relink if it does not.
	 */
	if (!ep->cp_phy_off) {
		if (!dw_pcie_wait_for_link(&ep->pci))
			return 0;
		dev_warn(ep->pci.dev,
			 "post-reset light retrain failed; full relink\n");
	}
	return exynos_zuma_pcie_link_retrain(ep);
}

/*
 * The reset lines this root complex offers the endpoint it hosts.
 *
 * All three act on the link, which is the controller's own business, but only
 * the endpoint knows when they are wanted: a baseband whose bootloader
 * re-links part way through its boot has to ask for the bounce at exactly the
 * right point in a sequence the root complex knows nothing about.  Describing
 * them in the device tree is what lets it ask without either driver having to
 * reach into the other.
 *
 * ZUMA_PCIE_RESET_LINK is the only one that can be held: asserting it parks
 * the link and leaves it parked.  The two baseband resets are pulses -- there
 * is no meaningful state to hold a chip in half a power cycle -- so they
 * implement .reset only.
 */
static struct exynos_pcie *rcdev_to_exynos_pcie(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct exynos_pcie, rcdev);
}

static int exynos_zuma_pcie_reset_assert(struct reset_controller_dev *rcdev,
					 unsigned long id)
{
	if (id != ZUMA_PCIE_RESET_LINK)
		return -EOPNOTSUPP;

	return exynos_zuma_pcie_link_park(rcdev_to_exynos_pcie(rcdev));
}

static int exynos_zuma_pcie_reset_deassert(struct reset_controller_dev *rcdev,
					   unsigned long id)
{
	if (id != ZUMA_PCIE_RESET_LINK)
		return -EOPNOTSUPP;

	return exynos_zuma_pcie_link_retrain(rcdev_to_exynos_pcie(rcdev));
}

static int exynos_zuma_pcie_reset(struct reset_controller_dev *rcdev,
				  unsigned long id)
{
	struct exynos_pcie *ep = rcdev_to_exynos_pcie(rcdev);
	int ret;

	switch (id) {
	case ZUMA_PCIE_RESET_LINK:
		ret = exynos_zuma_pcie_link_park(ep);
		if (ret)
			return ret;
		return exynos_zuma_pcie_link_retrain(ep);
	case ZUMA_PCIE_RESET_CP_COLD:
		return exynos_zuma_pcie_cp_power_cycle(ep);
	case ZUMA_PCIE_RESET_CP_DUMP:
		return exynos_zuma_pcie_cp_reset(ep, true);
	default:
		return -EINVAL;
	}
}

static const struct reset_control_ops exynos_zuma_pcie_reset_ops = {
	.assert = exynos_zuma_pcie_reset_assert,
	.deassert = exynos_zuma_pcie_reset_deassert,
	.reset = exynos_zuma_pcie_reset,
};

static int exynos_zuma_pcie_add_reset_controller(struct exynos_pcie *ep)
{
	struct device *dev = ep->pci.dev;

	ep->rcdev.ops = &exynos_zuma_pcie_reset_ops;
	ep->rcdev.owner = THIS_MODULE;
	ep->rcdev.dev = dev;
	ep->rcdev.of_node = dev->of_node;
	ep->rcdev.nr_resets = ZUMA_PCIE_RESET_CP_DUMP + 1;

	return devm_reset_controller_register(dev, &ep->rcdev);
}

static struct platform_driver exynos_pcie_driver = {
	.probe		= exynos_pcie_probe,
	.remove		= exynos_pcie_remove,
	.driver = {
		.name	= "exynos-pcie",
		.of_match_table = exynos_pcie_of_match,
		.pm		= pm_sleep_ptr(&exynos_pcie_pm_ops),
	},
};
module_platform_driver(exynos_pcie_driver);
MODULE_DESCRIPTION("Samsung Exynos PCIe host controller driver");
MODULE_LICENSE("GPL v2");
MODULE_DEVICE_TABLE(of, exynos_pcie_of_match);
