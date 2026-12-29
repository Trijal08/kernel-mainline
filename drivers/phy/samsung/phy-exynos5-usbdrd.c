// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos5 SoC series USB DRD PHY driver
 *
 * Phy provider for USB 3.0 DRD controller on Exynos5 SoC series
 *
 * Copyright (C) 2014 Samsung Electronics Co., Ltd.
 * Author: Vivek Gautam <gautam.vivek@samsung.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/iopoll.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>

/* Exynos USB PHY registers */
#define EXYNOS5_FSEL_9MHZ6		0x0
#define EXYNOS5_FSEL_10MHZ		0x1
#define EXYNOS5_FSEL_12MHZ		0x2
#define EXYNOS5_FSEL_19MHZ2		0x3
#define EXYNOS5_FSEL_20MHZ		0x4
#define EXYNOS5_FSEL_24MHZ		0x5
#define EXYNOS5_FSEL_26MHZ		0x6
#define EXYNOS5_FSEL_50MHZ		0x7

/* USB 3.2 DRD 4nm PHY link controller registers */
#define EXYNOS2200_DRD_CLKRST			0x0c
#define EXYNOS2200_CLKRST_LINK_PCLK_SEL		BIT(1)

#define EXYNOS2200_DRD_UTMI			0x10

/* ExynosAutov920 bits */
#define UTMICTL_FORCE_UTMI_SUSPEND		BIT(13)
#define UTMICTL_FORCE_UTMI_SLEEP		BIT(12)
#define UTMICTL_FORCE_DPPULLDOWN		BIT(9)
#define UTMICTL_FORCE_DMPULLDOWN		BIT(8)

#define EXYNOS2200_UTMI_FORCE_VBUSVALID		BIT(1)
#define EXYNOS2200_UTMI_FORCE_BVALID		BIT(0)

#define EXYNOS2200_DRD_HSP_MISC			0x114
#define HSP_MISC_SET_REQ_IN2			BIT(4)
#define HSP_MISC_RES_TUNE			GENMASK(1, 0)
#define RES_TUNE_PHY1_PHY2			0x1
#define RES_TUNE_PHY1				0x2
#define RES_TUNE_PHY2				0x3

/* Exynos5: USB 3.0 DRD PHY registers */
#define EXYNOS5_DRD_LINKSYSTEM			0x04
#define LINKSYSTEM_XHCI_VERSION_CONTROL		BIT(27)
#define LINKSYSTEM_FORCE_VBUSVALID		BIT(8)
#define LINKSYSTEM_FORCE_BVALID			BIT(7)
#define LINKSYSTEM_FLADJ			GENMASK(6, 1)

#define EXYNOS5_DRD_PHYUTMI			0x08
#define PHYUTMI_UTMI_SUSPEND_COM_N		BIT(12)
#define PHYUTMI_UTMI_L1_SUSPEND_COM_N		BIT(11)
#define PHYUTMI_VBUSVLDEXTSEL			BIT(10)
#define PHYUTMI_VBUSVLDEXT			BIT(9)
#define PHYUTMI_TXBITSTUFFENH			BIT(8)
#define PHYUTMI_TXBITSTUFFEN			BIT(7)
#define PHYUTMI_OTGDISABLE			BIT(6)
#define PHYUTMI_IDPULLUP			BIT(5)
#define PHYUTMI_DRVVBUS				BIT(4)
#define PHYUTMI_DPPULLDOWN			BIT(3)
#define PHYUTMI_DMPULLDOWN			BIT(2)
#define PHYUTMI_FORCESUSPEND			BIT(1)
#define PHYUTMI_FORCESLEEP			BIT(0)

#define EXYNOS5_DRD_PHYPIPE			0x0c

#define EXYNOS5_DRD_PHYCLKRST			0x10
#define PHYCLKRST_EN_UTMISUSPEND		BIT(31)
#define PHYCLKRST_SSC_REFCLKSEL			GENMASK(30, 23)
#define PHYCLKRST_SSC_RANGE			GENMASK(22, 21)
#define PHYCLKRST_SSC_EN			BIT(20)
#define PHYCLKRST_REF_SSP_EN			BIT(19)
#define PHYCLKRST_REF_CLKDIV2			BIT(18)
#define PHYCLKRST_MPLL_MULTIPLIER		GENMASK(17, 11)
#define PHYCLKRST_MPLL_MULTIPLIER_100MHZ_REF	0x19
#define PHYCLKRST_MPLL_MULTIPLIER_50M_REF	0x32
#define PHYCLKRST_MPLL_MULTIPLIER_24MHZ_REF	0x68
#define PHYCLKRST_MPLL_MULTIPLIER_20MHZ_REF	0x7d
#define PHYCLKRST_MPLL_MULTIPLIER_19200KHZ_REF	0x02
#define PHYCLKRST_FSEL_PIPE			GENMASK(10, 8)
#define PHYCLKRST_FSEL_UTMI			GENMASK(7, 5)
#define PHYCLKRST_FSEL_PAD_100MHZ		0x27
#define PHYCLKRST_FSEL_PAD_24MHZ		0x2a
#define PHYCLKRST_FSEL_PAD_20MHZ		0x31
#define PHYCLKRST_FSEL_PAD_19_2MHZ		0x38
#define PHYCLKRST_RETENABLEN			BIT(4)
#define PHYCLKRST_REFCLKSEL			GENMASK(3, 2)
#define PHYCLKRST_REFCLKSEL_PAD_REFCLK		0x2
#define PHYCLKRST_REFCLKSEL_EXT_REFCLK		0x3
#define PHYCLKRST_PORTRESET			BIT(1)
#define PHYCLKRST_COMMONONN			BIT(0)

#define EXYNOS5_DRD_PHYREG0			0x14
#define PHYREG0_SSC_REF_CLK_SEL			BIT(21)
#define PHYREG0_SSC_RANGE			BIT(20)
#define PHYREG0_CR_WRITE			BIT(19)
#define PHYREG0_CR_READ				BIT(18)
#define PHYREG0_CR_DATA_IN			GENMASK(17, 2)
#define PHYREG0_CR_CAP_DATA			BIT(1)
#define PHYREG0_CR_CAP_ADDR			BIT(0)

#define EXYNOS5_DRD_PHYREG1			0x18
#define PHYREG0_CR_DATA_OUT			GENMASK(16, 1)
#define PHYREG1_CR_ACK				BIT(0)

#define EXYNOS5_DRD_PHYPARAM0			0x1c
#define PHYPARAM0_REF_USE_PAD			BIT(31)
#define PHYPARAM0_REF_LOSLEVEL			GENMASK(30, 26)
#define PHYPARAM0_REF_LOSLEVEL_VAL		0x9
#define PHYPARAM0_TXVREFTUNE			GENMASK(25, 22)
#define PHYPARAM0_TXRISETUNE			GENMASK(21, 20)
#define PHYPARAM0_TXRESTUNE			GENMASK(19, 18)
#define PHYPARAM0_TXPREEMPPULSETUNE		BIT(17)
#define PHYPARAM0_TXPREEMPAMPTUNE		GENMASK(16, 15)
#define PHYPARAM0_TXHSXVTUNE			GENMASK(14, 13)
#define PHYPARAM0_TXFSLSTUNE			GENMASK(12, 9)
#define PHYPARAM0_SQRXTUNE			GENMASK(8, 6)
#define PHYPARAM0_OTGTUNE			GENMASK(5, 3)
#define PHYPARAM0_COMPDISTUNE			GENMASK(2, 0)

#define EXYNOS5_DRD_PHYPARAM1			0x20
#define PHYPARAM1_PCS_TXDEEMPH			GENMASK(4, 0)
#define PHYPARAM1_PCS_TXDEEMPH_VAL		0x1c

#define EXYNOS5_DRD_PHYTERM			0x24

#define EXYNOS5_DRD_PHYTEST			0x28
#define PHYTEST_POWERDOWN_SSP			BIT(3)
#define PHYTEST_POWERDOWN_HSP			BIT(2)

#define EXYNOS5_DRD_PHYADP			0x2c

#define EXYNOS5_DRD_PHYUTMICLKSEL		0x30
#define PHYUTMICLKSEL_UTMI_CLKSEL		BIT(2)

#define EXYNOS5_DRD_PHYRESUME			0x34

#define EXYNOS5_DRD_LINKPORT			0x44
#define LINKPORT_HOST_U3_PORT_DISABLE		BIT(8)
#define LINKPORT_HOST_U2_PORT_DISABLE		BIT(7)
#define LINKPORT_HOST_PORT_OVCR_U3		BIT(5)
#define LINKPORT_HOST_PORT_OVCR_U2		BIT(4)
#define LINKPORT_HOST_PORT_OVCR_U3_SEL		BIT(3)
#define LINKPORT_HOST_PORT_OVCR_U2_SEL		BIT(2)

/* USB 3.0 DRD PHY SS Function Control Reg; accessed by CR_PORT */
#define EXYNOS5_DRD_PHYSS_LOSLEVEL_OVRD_IN		(0x15)
#define LOSLEVEL_OVRD_IN_LOS_BIAS_5420			(0x5 << 13)
#define LOSLEVEL_OVRD_IN_LOS_BIAS_DEFAULT		(0x0 << 13)
#define LOSLEVEL_OVRD_IN_EN				(0x1 << 10)
#define LOSLEVEL_OVRD_IN_LOS_LEVEL_DEFAULT		(0x9 << 0)

#define EXYNOS5_DRD_PHYSS_TX_VBOOSTLEVEL_OVRD_IN	(0x12)
#define TX_VBOOSTLEVEL_OVRD_IN_VBOOST_5420		(0x5 << 13)
#define TX_VBOOSTLEVEL_OVRD_IN_VBOOST_DEFAULT		(0x4 << 13)

#define EXYNOS5_DRD_PHYSS_LANE0_TX_DEBUG		(0x1010)
#define LANE0_TX_DEBUG_RXDET_MEAS_TIME_19M2_20M		(0x4 << 4)
#define LANE0_TX_DEBUG_RXDET_MEAS_TIME_24M		(0x8 << 4)
#define LANE0_TX_DEBUG_RXDET_MEAS_TIME_25M_26M		(0x8 << 4)
#define LANE0_TX_DEBUG_RXDET_MEAS_TIME_48M_50M_52M	(0x20 << 4)
#define LANE0_TX_DEBUG_RXDET_MEAS_TIME_62M5		(0x20 << 4)
#define LANE0_TX_DEBUG_RXDET_MEAS_TIME_96M_100M		(0x40 << 4)

/* Exynos7870: USB DRD PHY registers */
#define EXYNOS7870_DRD_PHYPCSVAL		0x3C
#define PHYPCSVAL_PCS_RX_LOS_MASK		GENMASK(9, 0)

#define EXYNOS7870_DRD_PHYPARAM2		0x50
#define PHYPARAM2_TX_VBOOST_LVL		        GENMASK(6, 4)
#define PHYPARAM2_LOS_BIAS			GENMASK(2, 0)

#define EXYNOS7870_DRD_HSPHYCTRL		0x54
#define HSPHYCTRL_PHYSWRSTALL			BIT(31)
#define HSPHYCTRL_SIDDQ				BIT(6)
#define HSPHYCTRL_PHYSWRST			BIT(0)

#define EXYNOS7870_DRD_HSPHYPLLTUNE		0x70
#define HSPHYPLLTUNE_PLL_B_TUNE			BIT(6)
#define HSPHYPLLTUNE_PLL_I_TUNE			GENMASK(5, 4)
#define HSPHYPLLTUNE_PLL_P_TUNE			GENMASK(3, 0)

/* Exynos850: USB DRD PHY registers */
#define EXYNOS850_DRD_LINKCTRL			0x04
#define LINKCTRL_FORCE_RXELECIDLE		BIT(18)
#define LINKCTRL_FORCE_PHYSTATUS		BIT(17)
#define LINKCTRL_FORCE_PIPE_EN			BIT(16)
#define LINKCTRL_FORCE_QACT			BIT(8)
#define LINKCTRL_BUS_FILTER_BYPASS		GENMASK(7, 4)

#define EXYNOS850_DRD_LINKPORT			0x08
#define LINKPORT_HOST_NUM_U3			GENMASK(19, 16)
#define LINKPORT_HOST_NUM_U2			GENMASK(15, 12)

#define EXYNOS850_DRD_CLKRST			0x20
/*
 * On versions without SS ports (like E850), bit 3 is for the 2.0 phy (HS),
 * while on versions with (like gs101), bits 2 and 3 are for the 3.0 phy (SS)
 * and bits 12 & 13 for the 2.0 phy.
 */
#define CLKRST_PHY20_SW_POR			BIT(13)
#define CLKRST_PHY20_SW_POR_SEL			BIT(12)
#define CLKRST_LINK_PCLK_SEL			BIT(7)
#define CLKRST_PHY_SW_RST			BIT(3)
#define CLKRST_PHY_RESET_SEL			BIT(2)
#define CLKRST_PORT_RST				BIT(1)
#define CLKRST_LINK_SW_RST			BIT(0)

#define EXYNOS850_DRD_SSPPLLCTL			0x30
#define SSPPLLCTL_FSEL				GENMASK(2, 0)

#define EXYNOS850_DRD_UTMI			0x50
#define UTMI_FORCE_VBUSVALID			BIT(5)
#define UTMI_FORCE_BVALID			BIT(4)
#define UTMI_DP_PULLDOWN			BIT(3)
#define UTMI_DM_PULLDOWN			BIT(2)
#define UTMI_FORCE_SUSPEND			BIT(1)
#define UTMI_FORCE_SLEEP			BIT(0)

#define EXYNOS850_DRD_HSP			0x54
#define HSP_FSV_OUT_EN				BIT(24)
#define HSP_VBUSVLDEXTSEL			BIT(13)
#define HSP_VBUSVLDEXT				BIT(12)
#define HSP_EN_UTMISUSPEND			BIT(9)
#define HSP_COMMONONN				BIT(8)

#define EXYNOS850_DRD_HSPPARACON		0x58
#define HSPPARACON_TXVREF			GENMASK(31, 28)
#define HSPPARACON_TXRISE			GENMASK(25, 24)
#define HSPPARACON_TXRES			GENMASK(22, 21)
#define HSPPARACON_TXPREEMPPULSE		BIT(20)
#define HSPPARACON_TXPREEMPAMP			GENMASK(19, 18)
#define HSPPARACON_TXHSXV			GENMASK(17, 16)
#define HSPPARACON_TXFSLS			GENMASK(15, 12)
#define HSPPARACON_SQRX				GENMASK(10, 8)
#define HSPPARACON_OTG				GENMASK(6, 4)
#define HSPPARACON_COMPDIS			GENMASK(2, 0)

#define EXYNOS850_DRD_HSP_TEST			0x5c
#define HSP_TEST_SIDDQ				BIT(24)

#define EXYNOSAUTOV920_DRD_HSP_CLKRST		0x100
#define HSPCLKRST_PHY20_SW_PORTRESET		BIT(3)
#define HSPCLKRST_PHY20_SW_POR			BIT(1)
#define HSPCLKRST_PHY20_SW_POR_SEL		BIT(0)

#define EXYNOSAUTOV920_DRD_HSPCTL		0x104
#define HSPCTRL_VBUSVLDEXTSEL			BIT(13)
#define HSPCTRL_VBUSVLDEXT			BIT(12)
#define HSPCTRL_EN_UTMISUSPEND			BIT(9)
#define HSPCTRL_COMMONONN			BIT(8)

#define EXYNOSAUTOV920_DRD_HSP_TEST		0x10c

#define EXYNOSAUTOV920_DRD_HSPPLLTUNE		0x110
#define HSPPLLTUNE_FSEL				GENMASK(18, 16)

/* ExynosAutov920 phy usb31drd port reg */
#define EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL	0x000
#define PHY_RST_CTRL_PIPE_LANE0_RESET_N_OVRD_EN	BIT(5)
#define PHY_RST_CTRL_PIPE_LANE0_RESET_N		BIT(4)
#define PHY_RST_CTRL_PHY_RESET_OVRD_EN		BIT(1)
#define PHY_RST_CTRL_PHY_RESET			BIT(0)

#define EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0	0x0004
#define PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR		GENMASK(31, 16)
#define PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK		BIT(8)
#define PHY_CR_PARA_CON0_PHY0_CR_PARA_ACK		BIT(4)
#define PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL		BIT(0)

#define EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1	0x0008

#define EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2	0x000c
#define PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_EN		BIT(0)
#define PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_DATA		GENMASK(31, 16)

#define EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0	0x100
#define PHY_CONFIG0_PHY0_PMA_PWR_STABLE		BIT(14)
#define PHY_CONFIG0_PHY0_PCS_PWR_STABLE		BIT(13)
#define PHY_CONFIG0_PHY0_ANA_PWR_EN		BIT(1)

#define EXYNOSAUTOV920_USB31DRD_PHY_CONFIG7	0x11c
#define PHY_CONFIG7_PHY_TEST_POWERDOWN		BIT(24)

#define EXYNOSAUTOV920_USB31DRD_PHY_CONFIG4	0x110
#define PHY_CONFIG4_PIPE_RX0_SRIS_MODE_EN	BIT(2)

/*
 * Google Tensor (gs301/gs401) Synopsys USB-DP combo PHY (SuperSpeed/pipe3).
 *
 * Same Synopsys IP and CR-para indirect-access block as exynosautov920 (the
 * PHY_CR_PARA_CONx, PHY_RST_CTRL and PHY_CONFIG0 defines above are reused),
 * but gs301 boots the PHY in RAM mode (SRAM firmware load) and routes the lanes
 * through a Type-C Aggregator (TCA), so it needs the additional registers
 * below. Offsets and fields are taken verbatim from the downstream
 * snps-usbdp-con-reg.h / snps-usbdp-tca-reg.h register maps. All of these
 * (except the TCA and link CSR banks) are offsets into reg_pma (0x11130000).
 */
#define PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_DATA	GENMASK(31, 16)
#define PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_EN	BIT(0)

#define GS301_USBDP_PHY_CONFIG0_ANA_PWR_EN	BIT(1)
#define GS301_USBDP_PHY_CONFIG0_ANA_PWR_STABLE	BIT(2)
#define GS301_USBDP_PHY_CONFIG0_SS_MPLLA_SSC_EN	BIT(21)

#define GS301_USBDP_PHY_CONFIG2			0x108
/* PCS/PMA power-up enables (must be set or the PCS never boots its SRAM) */
#define GS301_USBDP_PHY_CONFIG2_PMA_PWR_EN	BIT(19)
#define GS301_USBDP_PHY_CONFIG2_PCS_PWR_EN	BIT(18)
#define GS301_USBDP_PHY_CONFIG2_UPCS_PWR_EN	BIT(17)
#define GS301_USBDP_PHY_CONFIG2_UPCS_PWR_STABLE	BIT(16)
#define GS301_USBDP_PHY_CONFIG2_TEST_POWERDOWN	BIT(24)

#define GS301_USBDP_PHY_SRAM_CON			0x110
#define GS301_USBDP_PHY_SRAM_INIT_DONE		BIT(2)
#define GS301_USBDP_PHY_SRAM_EXT_LD_DONE		BIT(1)
#define GS301_USBDP_PHY_SRAM_BYPASS		BIT(0)

#define GS301_USBDP_PHY_TCA_CONFIG		0x16c
#define GS301_USBDP_PHY_TCA_CONFIG_FLIP_INVERT	BIT(2)

#define GS301_USBDP_PHY_DP_AUX_CONFIG0		0x200
#define GS301_USBDP_PHY_DP_AUX_CONFIG0_PWDNB	BIT(9)

#define GS301_USBDP_PHY_DP_CONFIG1		0x208
#define GS301_USBDP_PHY_DP_CONFIG1_CP_PROP_GS	GENMASK(30, 24)
#define GS301_USBDP_PHY_DP_CONFIG1_CP_PROP	GENMASK(22, 16)
#define GS301_USBDP_PHY_DP_CONFIG1_CP_INT_GS	GENMASK(14, 8)
#define GS301_USBDP_PHY_DP_CONFIG1_CP_INT	GENMASK(6, 0)

#define GS301_USBDP_PHY_DP_CONFIG2		0x20c
#define GS301_USBDP_PHY_DP_CONFIG2_FRACN_DEN	GENMASK(31, 16)
#define GS301_USBDP_PHY_DP_CONFIG2_FRACN_EN	BIT(15)
#define GS301_USBDP_PHY_DP_CONFIG2_FRACN_CFG_UPD	BIT(14)
#define GS301_USBDP_PHY_DP_CONFIG2_DIV5_CLK_EN	BIT(0)

#define GS301_USBDP_PHY_DP_CONFIG3		0x210
#define GS301_USBDP_PHY_DP_CONFIG3_FRACN_REM	GENMASK(31, 16)
#define GS301_USBDP_PHY_DP_CONFIG3_FRACN_QUOT	GENMASK(15, 0)

#define GS301_USBDP_PHY_DP_CONFIG4		0x214
#define GS301_USBDP_PHY_DP_CONFIG4_SSC_EN	BIT(17)
#define GS301_USBDP_PHY_DP_CONFIG4_PMIX_EN	BIT(16)
#define GS301_USBDP_PHY_DP_CONFIG4_MULTIPLIER	GENMASK(15, 4)
#define GS301_USBDP_PHY_DP_CONFIG4_FREQ_VCO	GENMASK(1, 0)

#define GS301_USBDP_PHY_DP_CONFIG5		0x218
#define GS301_USBDP_PHY_DP_CONFIG5_SSC_PEAK	GENMASK(19, 0)

#define GS301_USBDP_PHY_DP_CONFIG6		0x21c
#define GS301_USBDP_PHY_DP_CONFIG6_SSC_STEPSIZE	GENMASK(20, 0)

#define GS301_USBDP_PHY_DP_CONFIG7		0x220
#define GS301_USBDP_PHY_DP_CONFIG7_REF_CLK_EN	BIT(8)
#define GS301_USBDP_PHY_DP_CONFIG7_WORD_DIV2_EN	BIT(6)
#define GS301_USBDP_PHY_DP_CONFIG7_V2I		GENMASK(5, 4)
#define GS301_USBDP_PHY_DP_CONFIG7_TX_CLK_DIV	GENMASK(3, 1)
#define GS301_USBDP_PHY_DP_CONFIG7_SSC_UP_SPREAD	BIT(0)

/* Per-lane equaliser taps: 6 bits per lane, one byte apart. */
#define GS301_USBDP_PHY_DP_CONFIG8		0x224	/* EQ_MAIN */
#define GS301_USBDP_PHY_DP_CONFIG9		0x228	/* EQ_POST */
#define GS301_USBDP_PHY_DP_CONFIG10		0x22c	/* EQ_PRE  */
#define GS301_USBDP_PHY_DP_EQ_LANE		GENMASK(5, 0)

#define GS301_USBDP_PHY_DP_CONFIG11		0x230
#define GS301_USBDP_PHY_DP_CONFIG11_TX_PSTATE	GENMASK(11, 4)

#define GS301_USBDP_PHY_DP_CONFIG12		0x234
#define GS301_USBDP_PHY_DP_CONFIG12_TX_ACK	GENMASK(19, 16)
#define GS301_USBDP_PHY_DP_CONFIG12_TX_REQ	GENMASK(15, 12)
#define GS301_USBDP_PHY_DP_CONFIG12_TX_MPLL_EN	GENMASK(11, 8)
#define GS301_USBDP_PHY_DP_CONFIG12_TX_WIDTH	GENMASK(7, 0)

#define GS301_USBDP_PHY_DP_CONFIG13		0x238
#define GS301_USBDP_PHY_DP_CONFIG13_TX_RESET	GENMASK(7, 4)
#define GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE	GENMASK(3, 0)

#define GS301_USBDP_PHY_DP_CONFIG17		0x248
#define GS301_USBDP_PHY_DP_CONFIG17_DCC_BYP_AC	GENMASK(3, 0)

#define GS301_USBDP_PHY_DP_CONFIG19		0x250
#define GS301_USBDP_PHY_DP_CONFIG19_DPALT_DIS_ACK BIT(1)

/* TCA (Type-C Aggregator) block - second SS reg region (reg_tca, 0x11140000) */
#define GS301_USBDP_TCA_INTR_EN			0x04
#define TCA_INTR_EN_XA_TIMEOUT_EVT_EN		BIT(1)
#define TCA_INTR_EN_XA_ACK_EVT_EN		BIT(0)
#define GS301_USBDP_TCA_INTR_STS			0x08
#define TCA_INTR_STS_XA_ACK_EVT			BIT(0)
#define GS301_USBDP_TCA_GCFG			0x10
#define TCA_GCFG_OP_MODE			GENMASK(1, 0)
#define GS301_USBDP_TCA_TCPC			0x14
#define TCA_TCPC_VALID				BIT(4)
#define TCA_TCPC_LOW_POWER_EN			BIT(3)
#define TCA_TCPC_CONNECTOR_ORIENTATION		BIT(2)
#define TCA_TCPC_MUX_CONTROL			GENMASK(1, 0)
#define GS301_USBDP_TCA_SYSMODE_CFG		0x18
#define TCA_SYSMODE_CFG_TYPEC_DISABLE		BIT(3)
#define TCA_SYSMODE_CFG_TYPEC_CONN_MODE		GENMASK(1, 0)
#define GS301_USBDP_TCA_CTRLSYNCMODE_CFG0	0x20
#define TCA_CTRLSYNCMODE_CFG0_AUTO_SAFE_STATE	BIT(16)
#define GS301_USBDP_TCA_GEN_STATUS		0x34

/* tcpc_mux_control values */
#define GS301_TCA_MUX_NC				0
#define GS301_TCA_MUX_USB31			1
#define GS301_TCA_MUX_DP				2
#define GS301_TCA_MUX_USB31_DP			3

/* Link LCSR Gen2 Tx de-emphasis registers - offsets into reg_link (0x11210000) */
#define GS301_USB31DRD_LINK_LCSR_TX_DEEMPH	0xd060
#define GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_1	0xd064
#define GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_2	0xd068
#define GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_3	0xd06c

/* Exynos9 - GS101 */
#define EXYNOS850_DRD_SECPMACTL			0x48
#define SECPMACTL_PMA_ROPLL_REF_CLK_SEL		GENMASK(13, 12)
#define SECPMACTL_PMA_LCPLL_REF_CLK_SEL		GENMASK(11, 10)
#define SECPMACTL_PMA_REF_FREQ_SEL		GENMASK(9, 8)
#define SECPMACTL_PMA_LOW_PWR			BIT(4)
#define SECPMACTL_PMA_TRSV_SW_RST		BIT(3)
#define SECPMACTL_PMA_CMN_SW_RST		BIT(2)
#define SECPMACTL_PMA_INIT_SW_RST		BIT(1)
#define SECPMACTL_PMA_APB_SW_RST		BIT(0)

/* PMA registers */
#define EXYNOS9_PMA_USBDP_CMN_REG0008		0x0020
#define CMN_REG0008_OVRD_AUX_EN			BIT(3)
#define CMN_REG0008_AUX_EN			BIT(2)

#define EXYNOS9_PMA_USBDP_CMN_REG00B8		0x02e0
#define CMN_REG00B8_LANE_MUX_SEL_DP		GENMASK(3, 0)
#define CMN_REG00B8_LANE_MUX_SEL_DP_LANE3	BIT(3)
#define CMN_REG00B8_LANE_MUX_SEL_DP_LANE2	BIT(2)
#define CMN_REG00B8_LANE_MUX_SEL_DP_LANE1	BIT(1)
#define CMN_REG00B8_LANE_MUX_SEL_DP_LANE0	BIT(0)

#define EXYNOS9_PMA_USBDP_CMN_REG01C0		0x0700
#define CMN_REG01C0_ANA_LCPLL_LOCK_DONE		BIT(7)
#define CMN_REG01C0_ANA_LCPLL_AFC_DONE		BIT(6)

/* these have similar register layout, for lanes 0 and 2 */
#define EXYNOS9_PMA_USBDP_TRSV_REG03C3			0x0f0c
#define EXYNOS9_PMA_USBDP_TRSV_REG07C3			0x1f0c
#define TRSV_REG03C3_LN0_MON_RX_CDR_AFC_DONE		BIT(3)
#define TRSV_REG03C3_LN0_MON_RX_CDR_CAL_DONE		BIT(2)
#define TRSV_REG03C3_LN0_MON_RX_CDR_FLD_PLL_MODE_DONE	BIT(1)
#define TRSV_REG03C3_LN0_MON_RX_CDR_LOCK_DONE		BIT(0)

/* TRSV_REG0413 and TRSV_REG0813 have similar register layout */
#define EXYNOS9_PMA_USBDP_TRSV_REG0413		0x104c
#define TRSV_REG0413_OVRD_LN1_TX_RXD_COMP_EN	BIT(7)
#define TRSV_REG0413_OVRD_LN1_TX_RXD_EN		BIT(5)

#define EXYNOS9_PMA_USBDP_TRSV_REG0813		0x204c
#define TRSV_REG0813_OVRD_LN3_TX_RXD_COMP_EN	BIT(7)
#define TRSV_REG0813_OVRD_LN3_TX_RXD_EN		BIT(5)

/* PCS registers */
#define EXYNOS9_PCS_NS_VEC_PS1_N1		0x010c
#define EXYNOS9_PCS_NS_VEC_PS2_N0		0x0110
#define EXYNOS9_PCS_NS_VEC_PS3_N0		0x0118
#define NS_VEC_NS_REQ				GENMASK(31, 24)
#define NS_VEC_ENABLE_TIMER			BIT(22)
#define NS_VEC_SEL_TIMEOUT			GENMASK(21, 20)
#define NS_VEC_INV_MASK				GENMASK(19, 16)
#define NS_VEC_COND_MASK			GENMASK(11, 8)
#define NS_VEC_EXP_COND				GENMASK(3, 0)

#define EXYNOS9_PCS_OUT_VEC_2			0x014c
#define EXYNOS9_PCS_OUT_VEC_3			0x0150
#define PCS_OUT_VEC_B9_DYNAMIC			BIT(19)
#define PCS_OUT_VEC_B9_SEL_OUT			BIT(18)
#define PCS_OUT_VEC_B8_DYNAMIC			BIT(17)
#define PCS_OUT_VEC_B8_SEL_OUT			BIT(16)
#define PCS_OUT_VEC_B7_DYNAMIC			BIT(15)
#define PCS_OUT_VEC_B7_SEL_OUT			BIT(14)
#define PCS_OUT_VEC_B6_DYNAMIC			BIT(13)
#define PCS_OUT_VEC_B6_SEL_OUT			BIT(12)
#define PCS_OUT_VEC_B5_DYNAMIC			BIT(11)
#define PCS_OUT_VEC_B5_SEL_OUT			BIT(10)
#define PCS_OUT_VEC_B4_DYNAMIC			BIT(9)
#define PCS_OUT_VEC_B4_SEL_OUT			BIT(8)
#define PCS_OUT_VEC_B3_DYNAMIC			BIT(7)
#define PCS_OUT_VEC_B3_SEL_OUT			BIT(6)
#define PCS_OUT_VEC_B2_DYNAMIC			BIT(5)
#define PCS_OUT_VEC_B2_SEL_OUT			BIT(4)
#define PCS_OUT_VEC_B1_DYNAMIC			BIT(3)
#define PCS_OUT_VEC_B1_SEL_OUT			BIT(2)
#define PCS_OUT_VEC_B0_DYNAMIC			BIT(1)
#define PCS_OUT_VEC_B0_SEL_OUT			BIT(0)

#define EXYNOS9_PCS_TIMEOUT_0			0x0170

#define EXYNOS9_PCS_TIMEOUT_3			0x017c

#define EXYNOS9_PCS_EBUF_PARAM			0x0304
#define EBUF_PARAM_SKP_REMOVE_TH_EMPTY_MODE	GENMASK(29, 24)

#define EXYNOS9_PCS_BACK_END_MODE_VEC		0x030c
#define BACK_END_MODE_VEC_FORCE_EBUF_EMPTY_MODE	BIT(1)
#define BACK_END_MODE_VEC_DISABLE_DATA_MASK	BIT(0)

#define EXYNOS9_PCS_RX_CONTROL			0x03f0
#define RX_CONTROL_EN_BLOCK_ALIGNER_TYPE_B	BIT(22)

#define EXYNOS9_PCS_RX_CONTROL_DEBUG		0x03f4
#define RX_CONTROL_DEBUG_EN_TS_CHECK		BIT(5)
#define RX_CONTROL_DEBUG_NUM_COM_FOUND		GENMASK(3, 0)

#define EXYNOS9_PCS_LOCAL_COEF			0x040c
#define LOCAL_COEF_PMA_CENTER_COEF		GENMASK(21, 16)
#define LOCAL_COEF_LF				GENMASK(13, 8)
#define LOCAL_COEF_FS				GENMASK(5, 0)

#define EXYNOS9_PCS_HS_TX_COEF_MAP_0		0x0410
#define HS_TX_COEF_MAP_0_SSTX_DEEMP		GENMASK(17, 12)
#define HS_TX_COEF_MAP_0_SSTX_LEVEL		GENMASK(11, 6)
#define HS_TX_COEF_MAP_0_SSTX_PRE_SHOOT		GENMASK(5, 0)


#define KHZ	1000
#define MHZ	(KHZ * KHZ)

#define PHY_TUNING_ENTRY_PHY(o, m, v) {	\
		.off = (o),		\
		.mask = (m),		\
		.val = (v),		\
		.region = PTR_PHY	\
	}

#define PHY_TUNING_ENTRY_PCS(o, m, v) {	\
		.off = (o),		\
		.mask = (m),		\
		.val = (v),		\
		.region = PTR_PCS	\
	}

#define PHY_TUNING_ENTRY_PMA(o, m, v) {	\
		.off = (o),		\
		.mask = (m),		\
		.val = (v),		\
		.region = PTR_PMA,	\
	}

#define PHY_TUNING_ENTRY_LAST { .region = PTR_INVALID }

#define for_each_phy_tune(tune) \
	for (; (tune)->region != PTR_INVALID; ++(tune))

struct exynos5_usbdrd_phy_tuning {
	u32 off;
	u32 mask;
	u32 val;
	char region;
#define PTR_INVALID	0
#define PTR_PHY		1
#define PTR_PCS		2
#define PTR_PMA		3
};

enum exynos5_usbdrd_phy_tuning_state {
	PTS_UTMI_POSTINIT,
	PTS_PIPE3_PREINIT,
	PTS_PIPE3_INIT,
	PTS_PIPE3_POSTINIT,
	PTS_PIPE3_POSTLOCK,
	PTS_MAX,
};

enum exynos5_usbdrd_phy_id {
	EXYNOS5_DRDPHY_UTMI,
	EXYNOS5_DRDPHY_PIPE3,
	EXYNOS5_DRDPHYS_NUM,
};

struct phy_usb_instance;
struct exynos5_usbdrd_phy;

struct exynos5_usbdrd_phy_config {
	u32 id;
	void (*phy_isol)(struct phy_usb_instance *inst, bool isolate);
	int (*phy_init)(struct exynos5_usbdrd_phy *phy_drd);
	/* Quiesce what phy_init() started, before the block is isolated. */
	void (*phy_deinit)(struct exynos5_usbdrd_phy *phy_drd);
	unsigned int (*set_refclk)(struct phy_usb_instance *inst);
};

struct exynos5_usbdrd_phy_drvdata {
	const struct exynos5_usbdrd_phy_config *phy_cfg;
	int n_phy_cfg;
	const struct exynos5_usbdrd_phy_tuning **phy_tunes;
	const struct phy_ops *phy_ops;
	int (*resume_prepare)(struct exynos5_usbdrd_phy *phy_drd);
	const char * const *clk_names;
	int n_clks;
	const char * const *core_clk_names;
	int n_core_clks;
	const char * const *regulator_names;
	int n_regulators;
	u32 pmu_offset_usbdrd0_phy;
	u32 pmu_offset_usbdrd0_phy_ss;
	u32 pmu_offset_usbdrd1_phy;
	/*
	 * Harden link session-valid latching: bypass the link debounce filter
	 * on the forced bvalid/vbusvalid and pulse the link soft-reset. Needed
	 * on integrations driving an external eUSB2 repeater (e.g. gs301) where
	 * session-valid is otherwise intermittently missed. Left off elsewhere
	 * so other SoCs keep their existing link-init behaviour.
	 */
	bool link_session_quirk;
	/*
	 * Keep the PHY clock bulk enabled for the PHY's whole active life
	 * (init..exit) instead of only across init(). The SuperSpeed USB-DP PMA
	 * reference clock must keep running for the PLL to stay locked and feed
	 * the pipe clock to the controller; gating it right after init (the
	 * exynos2200 HS-only behaviour) leaves the SS link without a pipe clock.
	 */
	bool pipe3_clk_always_on;
};

/**
 * struct exynos5_usbdrd_phy - driver data for USB 3.0 PHY
 * @dev: pointer to device instance of this platform device
 * @reg_phy: usb phy controller register memory base
 * @reg_pcs: usb phy physical coding sublayer register memory base
 * @reg_pma: usb phy physical media attachment register memory base
 * @clks: clocks for register access
 * @core_clks: core clocks for phy (ref, pipe3, utmi+, ITP, etc. as required)
 * @drv_data: pointer to SoC level driver data structure
 * @hs_phy: pointer to non-Samsung IP high-speed phy controller
 * @phy_mutex: mutex protecting phy_init/exit & TCPC callbacks
 * @phys: array for 'EXYNOS5_DRDPHYS_NUM' number of PHY
 *	    instances each with its 'phy' and 'phy_cfg'.
 * @extrefclk: frequency select settings when using 'separate
 *	       reference clocks' for SS and HS operations
 * @regulators: regulators for phy
 * @sw: TypeC orientation switch handle
 * @mux: TypeC mode switch handle, driving the TCA lane mux
 * @tca_mux: tcpc_mux_control value the mode switch last asked for
 * @tca_sysmode: TCA driven in system-configuration mode (controller never acked)
 * @pipe3_on: the SuperSpeed half is powered, so its registers can be used
 * @dp_on: the DisplayPort driver uses its lanes and AUX
 * @dp_lanes_stale: the PHY started again since DP last used it
 * @orientation: TypeC connector orientation - normal or flipped
 */
struct exynos5_usbdrd_phy {
	struct device *dev;
	void __iomem *reg_phy;
	void __iomem *reg_pcs;
	void __iomem *reg_pma;
	/* gs301 SS combo PHY: TCA block and (shared) USB31DRD link CSRs */
	void __iomem *reg_tca;
	void __iomem *reg_link;
	struct clk_bulk_data *clks;
	struct clk_bulk_data *core_clks;
	const struct exynos5_usbdrd_phy_drvdata *drv_data;
	struct phy *hs_phy;
	struct mutex phy_mutex;
	struct phy_usb_instance {
		struct phy *phy;
		u32 index;
		struct regmap *reg_pmu;
		u32 pmu_offset;
		const struct exynos5_usbdrd_phy_config *phy_cfg;
	} phys[EXYNOS5_DRDPHYS_NUM];
	u32 extrefclk;
	struct regulator_bulk_data *regulators;

	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	/* last tcpc_mux_control the mode switch asked for, reapplied at init */
	u8 tca_mux;
	/* controller never acked a TCA request; drive the crossbar directly */
	bool tca_sysmode;
	/* the SuperSpeed half is powered, so its registers can be used */
	bool pipe3_on;
	/* the DisplayPort driver uses its lanes and AUX */
	bool dp_on;
	/* the PHY started again since DP last used it */
	bool dp_lanes_stale;
	enum typec_orientation orientation;
};

static inline
struct exynos5_usbdrd_phy *to_usbdrd_phy(struct phy_usb_instance *inst)
{
	return container_of((inst), struct exynos5_usbdrd_phy,
			    phys[(inst)->index]);
}

/*
 * exynos5_rate_to_clk() converts the supplied clock rate to the value that
 * can be written to the phy register.
 */
static unsigned int exynos5_rate_to_clk(unsigned long rate, u32 *reg)
{
	/* EXYNOS5_FSEL_MASK */

	switch (rate) {
	case 9600 * KHZ:
		*reg = EXYNOS5_FSEL_9MHZ6;
		break;
	case 10 * MHZ:
		*reg = EXYNOS5_FSEL_10MHZ;
		break;
	case 12 * MHZ:
		*reg = EXYNOS5_FSEL_12MHZ;
		break;
	case 19200 * KHZ:
		*reg = EXYNOS5_FSEL_19MHZ2;
		break;
	case 20 * MHZ:
		*reg = EXYNOS5_FSEL_20MHZ;
		break;
	case 24 * MHZ:
		*reg = EXYNOS5_FSEL_24MHZ;
		break;
	case 26 * MHZ:
		*reg = EXYNOS5_FSEL_26MHZ;
		break;
	case 50 * MHZ:
		*reg = EXYNOS5_FSEL_50MHZ;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void exynos5_usbdrd_phy_isol(struct phy_usb_instance *inst,
				    bool isolate)
{
	unsigned int val;

	if (!inst->reg_pmu)
		return;

	val = isolate ? 0 : EXYNOS4_PHY_ENABLE;

	regmap_update_bits(inst->reg_pmu, inst->pmu_offset,
			   EXYNOS4_PHY_ENABLE, val);
}

/*
 * Sets the pipe3 phy's clk as EXTREFCLK (XXTI) which is internal clock
 * from clock core. Further sets multiplier values and spread spectrum
 * clock settings for SuperSpeed operations.
 */
static unsigned int
exynos5_usbdrd_pipe3_set_refclk(struct phy_usb_instance *inst)
{
	u32 reg;
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	/* restore any previous reference clock settings */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);

	/* Use EXTREFCLK as ref clock */
	reg &= ~PHYCLKRST_REFCLKSEL;
	reg |= FIELD_PREP(PHYCLKRST_REFCLKSEL, PHYCLKRST_REFCLKSEL_EXT_REFCLK);

	/* FSEL settings corresponding to reference clock */
	reg &= ~(PHYCLKRST_FSEL_PIPE |
		 PHYCLKRST_MPLL_MULTIPLIER |
		 PHYCLKRST_SSC_REFCLKSEL);
	switch (phy_drd->extrefclk) {
	case EXYNOS5_FSEL_50MHZ:
		reg |= (FIELD_PREP(PHYCLKRST_SSC_REFCLKSEL, 0x00) |
			FIELD_PREP(PHYCLKRST_MPLL_MULTIPLIER,
				   PHYCLKRST_MPLL_MULTIPLIER_50M_REF));
		break;
	case EXYNOS5_FSEL_24MHZ:
		reg |= (FIELD_PREP(PHYCLKRST_SSC_REFCLKSEL, 0x88) |
			FIELD_PREP(PHYCLKRST_MPLL_MULTIPLIER,
				   PHYCLKRST_MPLL_MULTIPLIER_24MHZ_REF));
		break;
	case EXYNOS5_FSEL_20MHZ:
		reg |= (FIELD_PREP(PHYCLKRST_SSC_REFCLKSEL, 0x00) |
			FIELD_PREP(PHYCLKRST_MPLL_MULTIPLIER,
				   PHYCLKRST_MPLL_MULTIPLIER_20MHZ_REF));
		break;
	case EXYNOS5_FSEL_19MHZ2:
		reg |= (FIELD_PREP(PHYCLKRST_SSC_REFCLKSEL, 0x88) |
			FIELD_PREP(PHYCLKRST_MPLL_MULTIPLIER,
				   PHYCLKRST_MPLL_MULTIPLIER_19200KHZ_REF));
		break;
	default:
		dev_dbg(phy_drd->dev, "unsupported ref clk\n");
		break;
	}

	return reg;
}

/*
 * Sets the utmi phy's clk as EXTREFCLK (XXTI) which is internal clock
 * from clock core. Further sets the FSEL values for HighSpeed operations.
 */
static unsigned int
exynos5_usbdrd_utmi_set_refclk(struct phy_usb_instance *inst)
{
	u32 reg;
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	/* restore any previous reference clock settings */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);

	reg &= ~PHYCLKRST_REFCLKSEL;
	reg |= FIELD_PREP(PHYCLKRST_REFCLKSEL, PHYCLKRST_REFCLKSEL_EXT_REFCLK);

	reg &= ~(PHYCLKRST_FSEL_UTMI |
		 PHYCLKRST_MPLL_MULTIPLIER |
		 PHYCLKRST_SSC_REFCLKSEL);
	reg |= FIELD_PREP(PHYCLKRST_FSEL_UTMI, phy_drd->extrefclk);

	return reg;
}

static void
exynos5_usbdrd_apply_phy_tunes(struct exynos5_usbdrd_phy *phy_drd,
			       enum exynos5_usbdrd_phy_tuning_state state)
{
	const struct exynos5_usbdrd_phy_tuning *tune;

	if (!phy_drd->drv_data->phy_tunes)
		return;

	tune = phy_drd->drv_data->phy_tunes[state];
	if (!tune)
		return;

	for_each_phy_tune(tune) {
		void __iomem *reg_base;
		u32 reg = 0;

		switch (tune->region) {
		case PTR_PHY:
			reg_base = phy_drd->reg_phy;
			break;
		case PTR_PCS:
			reg_base = phy_drd->reg_pcs;
			break;
		case PTR_PMA:
			reg_base = phy_drd->reg_pma;
			break;
		default:
			dev_warn_once(phy_drd->dev,
				      "unknown phy region %d\n", tune->region);
			continue;
		}

		if (~tune->mask) {
			reg = readl(reg_base + tune->off);
			reg &= ~tune->mask;
		}
		reg |= tune->val;
		writel(reg, reg_base + tune->off);
	}
}

static int exynos5_usbdrd_pipe3_init(struct exynos5_usbdrd_phy *phy_drd)
{
	u32 reg;

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM1);
	/* Set Tx De-Emphasis level */
	reg &= ~PHYPARAM1_PCS_TXDEEMPH;
	reg |= FIELD_PREP(PHYPARAM1_PCS_TXDEEMPH, PHYPARAM1_PCS_TXDEEMPH_VAL);
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM1);

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYTEST);
	reg &= ~PHYTEST_POWERDOWN_SSP;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYTEST);

	return 0;
}

static void
exynos5_usbdrd_usbdp_g2_v4_ctrl_pma_ready(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;

	/* link pipe_clock selection to pclk of PMA */
	reg = readl(regs_base + EXYNOS850_DRD_CLKRST);
	reg |= CLKRST_LINK_PCLK_SEL;
	writel(reg, regs_base + EXYNOS850_DRD_CLKRST);

	reg = readl(regs_base + EXYNOS850_DRD_SECPMACTL);
	reg &= ~SECPMACTL_PMA_REF_FREQ_SEL;
	reg |= FIELD_PREP(SECPMACTL_PMA_REF_FREQ_SEL, 1);
	/* SFR reset */
	reg |= (SECPMACTL_PMA_LOW_PWR | SECPMACTL_PMA_APB_SW_RST);
	reg &= ~(SECPMACTL_PMA_ROPLL_REF_CLK_SEL |
		 SECPMACTL_PMA_LCPLL_REF_CLK_SEL);
	/* PMA power off */
	reg |= (SECPMACTL_PMA_TRSV_SW_RST | SECPMACTL_PMA_CMN_SW_RST |
		SECPMACTL_PMA_INIT_SW_RST);
	writel(reg, regs_base + EXYNOS850_DRD_SECPMACTL);

	udelay(1);

	reg = readl(regs_base + EXYNOS850_DRD_SECPMACTL);
	reg &= ~SECPMACTL_PMA_LOW_PWR;
	writel(reg, regs_base + EXYNOS850_DRD_SECPMACTL);

	udelay(1);

	/* release override */
	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	reg &= ~LINKCTRL_FORCE_PIPE_EN;
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	udelay(1);

	/* APB enable */
	reg = readl(regs_base + EXYNOS850_DRD_SECPMACTL);
	reg &= ~SECPMACTL_PMA_APB_SW_RST;
	writel(reg, regs_base + EXYNOS850_DRD_SECPMACTL);
}

static void
exynos5_usbdrd_usbdp_g2_v4_pma_lane_mux_sel(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_base = phy_drd->reg_pma;
	u32 reg;

	/* lane configuration: USB on all lanes */
	reg = readl(regs_base + EXYNOS9_PMA_USBDP_CMN_REG00B8);
	reg &= ~CMN_REG00B8_LANE_MUX_SEL_DP;
	/*
	 * USB on lanes 0 & 1 in normal mode, or 2 & 3 if reversed, DP on the
	 * other ones.
	 */
	reg |= FIELD_PREP(CMN_REG00B8_LANE_MUX_SEL_DP,
			  ((phy_drd->orientation == TYPEC_ORIENTATION_NORMAL)
			   ? (CMN_REG00B8_LANE_MUX_SEL_DP_LANE3
			      | CMN_REG00B8_LANE_MUX_SEL_DP_LANE2)
			   : (CMN_REG00B8_LANE_MUX_SEL_DP_LANE1
			      | CMN_REG00B8_LANE_MUX_SEL_DP_LANE0)));
	writel(reg, regs_base + EXYNOS9_PMA_USBDP_CMN_REG00B8);

	/* override of TX receiver detector and comparator: lane 1 */
	reg = readl(regs_base + EXYNOS9_PMA_USBDP_TRSV_REG0413);
	if (phy_drd->orientation == TYPEC_ORIENTATION_NORMAL) {
		reg &= ~TRSV_REG0413_OVRD_LN1_TX_RXD_COMP_EN;
		reg &= ~TRSV_REG0413_OVRD_LN1_TX_RXD_EN;
	} else {
		reg |= TRSV_REG0413_OVRD_LN1_TX_RXD_COMP_EN;
		reg |= TRSV_REG0413_OVRD_LN1_TX_RXD_EN;
	}
	writel(reg, regs_base + EXYNOS9_PMA_USBDP_TRSV_REG0413);

	/* lane 3 */
	reg = readl(regs_base + EXYNOS9_PMA_USBDP_TRSV_REG0813);
	if (phy_drd->orientation == TYPEC_ORIENTATION_NORMAL) {
		reg |= TRSV_REG0813_OVRD_LN3_TX_RXD_COMP_EN;
		reg |= TRSV_REG0813_OVRD_LN3_TX_RXD_EN;
	} else {
		reg &= ~TRSV_REG0813_OVRD_LN3_TX_RXD_COMP_EN;
		reg &= ~TRSV_REG0813_OVRD_LN3_TX_RXD_EN;
	}
	writel(reg, regs_base + EXYNOS9_PMA_USBDP_TRSV_REG0813);
}

static int
exynos5_usbdrd_usbdp_g2_v4_pma_check_pll_lock(struct exynos5_usbdrd_phy *phy_drd)
{
	static const unsigned int timeout_us = 40000;
	static const unsigned int sleep_us = 40;
	static const u32 locked = (CMN_REG01C0_ANA_LCPLL_LOCK_DONE |
				   CMN_REG01C0_ANA_LCPLL_AFC_DONE);
	u32 reg;
	int err;

	err = readl_poll_timeout(
			phy_drd->reg_pma + EXYNOS9_PMA_USBDP_CMN_REG01C0,
			reg, (reg & locked) == locked, sleep_us, timeout_us);
	if (err)
		dev_err(phy_drd->dev,
			"timed out waiting for PLL lock: %#.8x\n", reg);

	return err;
}

static int
exynos5_usbdrd_usbdp_g2_v4_pma_check_cdr_lock(struct exynos5_usbdrd_phy *phy_drd)
{
	static const unsigned int timeout_us = 40000;
	static const unsigned int sleep_us = 40;
	static const u32 locked =
		(TRSV_REG03C3_LN0_MON_RX_CDR_AFC_DONE
		 | TRSV_REG03C3_LN0_MON_RX_CDR_CAL_DONE
		 | TRSV_REG03C3_LN0_MON_RX_CDR_FLD_PLL_MODE_DONE
		 | TRSV_REG03C3_LN0_MON_RX_CDR_LOCK_DONE);
	u32 reg;
	int err;

	err = readl_poll_timeout(
			/* lane depends on cable orientation */
			(phy_drd->reg_pma
			 + ((phy_drd->orientation == TYPEC_ORIENTATION_NORMAL)
			    ? EXYNOS9_PMA_USBDP_TRSV_REG03C3
			    : EXYNOS9_PMA_USBDP_TRSV_REG07C3)),
			reg, (reg & locked) == locked, sleep_us, timeout_us);
	if (err)
		dev_err(phy_drd->dev,
			"timed out waiting for CDR(l%d) lock: %#.8x\n",
			((phy_drd->orientation == TYPEC_ORIENTATION_NORMAL)
			 ? 0
			 : 2), reg);

	return err;
}

static int exynos5_usbdrd_utmi_init(struct exynos5_usbdrd_phy *phy_drd)
{
	u32 reg;

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM0);
	/* Set Loss-of-Signal Detector sensitivity */
	reg &= ~PHYPARAM0_REF_LOSLEVEL;
	reg |= FIELD_PREP(PHYPARAM0_REF_LOSLEVEL, PHYPARAM0_REF_LOSLEVEL_VAL);
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM0);

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM1);
	/* Set Tx De-Emphasis level */
	reg &= ~PHYPARAM1_PCS_TXDEEMPH;
	reg |= FIELD_PREP(PHYPARAM1_PCS_TXDEEMPH, PHYPARAM1_PCS_TXDEEMPH_VAL);
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM1);

	/* UTMI Power Control */
	writel(PHYUTMI_OTGDISABLE, phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMI);

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYTEST);
	reg &= ~PHYTEST_POWERDOWN_HSP;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYTEST);

	return 0;
}

static int exynos5_usbdrd_phy_init(struct phy *phy)
{
	int ret;
	u32 reg;
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/* Reset USB 3.0 PHY */
	writel(0x0, phy_drd->reg_phy + EXYNOS5_DRD_PHYREG0);
	writel(0x0, phy_drd->reg_phy + EXYNOS5_DRD_PHYRESUME);

	/*
	 * Setting the Frame length Adj value[6:1] to default 0x20
	 * See xHCI 1.0 spec, 5.2.4
	 */
	reg =	LINKSYSTEM_XHCI_VERSION_CONTROL |
		FIELD_PREP(LINKSYSTEM_FLADJ, 0x20);
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_LINKSYSTEM);

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM0);
	/* Select PHY CLK source */
	reg &= ~PHYPARAM0_REF_USE_PAD;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYPARAM0);

	/* This bit must be set for both HS and SS operations */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMICLKSEL);
	reg |= PHYUTMICLKSEL_UTMI_CLKSEL;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMICLKSEL);

	/* UTMI or PIPE3 specific init */
	ret = inst->phy_cfg->phy_init(phy_drd);
	if (ret)
		goto disable_clks;

	/* reference clock settings */
	reg = inst->phy_cfg->set_refclk(inst);

		/* Digital power supply in normal operating mode */
	reg |=	PHYCLKRST_RETENABLEN |
		/* Enable ref clock for SS function */
		PHYCLKRST_REF_SSP_EN |
		/* Enable spread spectrum */
		PHYCLKRST_SSC_EN |
		/* Power down HS Bias and PLL blocks in suspend mode */
		PHYCLKRST_COMMONONN |
		/* Reset the port */
		PHYCLKRST_PORTRESET;

	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);

	fsleep(10);

	reg &= ~PHYCLKRST_PORTRESET;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);

disable_clks:
	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return ret;
}

static int exynos5_usbdrd_phy_exit(struct phy *phy)
{
	int ret;
	u32 reg;
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	reg =	PHYUTMI_OTGDISABLE |
		PHYUTMI_FORCESUSPEND |
		PHYUTMI_FORCESLEEP;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMI);

	/* Resetting the PHYCLKRST enable bits to reduce leakage current */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);
	reg &= ~(PHYCLKRST_REF_SSP_EN |
		 PHYCLKRST_SSC_EN |
		 PHYCLKRST_COMMONONN);
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);

	/* Control PHYTEST to remove leakage current */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYTEST);
	reg |=	PHYTEST_POWERDOWN_SSP |
		PHYTEST_POWERDOWN_HSP;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYTEST);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static int exynos5_usbdrd_phy_power_on(struct phy *phy)
{
	int ret;
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	dev_dbg(phy_drd->dev, "Request to power_on usbdrd_phy phy\n");

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_core_clks,
				      phy_drd->core_clks);
	if (ret)
		return ret;

	/* Enable VBUS supply */
	ret = regulator_bulk_enable(phy_drd->drv_data->n_regulators,
				    phy_drd->regulators);
	if (ret) {
		dev_err(phy_drd->dev, "Failed to enable PHY regulator(s)\n");
		goto fail_vbus;
	}

	/* Power-on PHY */
	inst->phy_cfg->phy_isol(inst, false);

	return 0;

fail_vbus:
	clk_bulk_disable_unprepare(phy_drd->drv_data->n_core_clks,
				   phy_drd->core_clks);

	return ret;
}

static int exynos5_usbdrd_phy_power_off(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	dev_dbg(phy_drd->dev, "Request to power_off usbdrd_phy phy\n");

	/* Power-off the PHY */
	inst->phy_cfg->phy_isol(inst, true);

	/* Disable VBUS supply */
	regulator_bulk_disable(phy_drd->drv_data->n_regulators,
			       phy_drd->regulators);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_core_clks,
				   phy_drd->core_clks);

	return 0;
}

static int crport_handshake(struct exynos5_usbdrd_phy *phy_drd,
			    u32 val, u32 cmd)
{
	unsigned int result;
	int err;

	writel(val | cmd, phy_drd->reg_phy + EXYNOS5_DRD_PHYREG0);

	err = readl_poll_timeout(phy_drd->reg_phy + EXYNOS5_DRD_PHYREG1,
				 result, (result & PHYREG1_CR_ACK), 1, 100);
	if (err == -ETIMEDOUT) {
		dev_err(phy_drd->dev, "CRPORT handshake timeout1 (0x%08x)\n", val);
		return err;
	}

	writel(val, phy_drd->reg_phy + EXYNOS5_DRD_PHYREG0);

	err = readl_poll_timeout(phy_drd->reg_phy + EXYNOS5_DRD_PHYREG1,
				 result, !(result & PHYREG1_CR_ACK), 1, 100);
	if (err == -ETIMEDOUT) {
		dev_err(phy_drd->dev, "CRPORT handshake timeout2 (0x%08x)\n", val);
		return err;
	}

	return 0;
}

static int crport_ctrl_write(struct exynos5_usbdrd_phy *phy_drd,
			     u32 addr, u32 data)
{
	u32 val;
	int ret;

	/* Write Address */
	val = FIELD_PREP(PHYREG0_CR_DATA_IN, addr);
	writel(val, phy_drd->reg_phy + EXYNOS5_DRD_PHYREG0);
	ret = crport_handshake(phy_drd, val, PHYREG0_CR_CAP_ADDR);
	if (ret)
		return ret;

	/* Write Data */
	val = FIELD_PREP(PHYREG0_CR_DATA_IN, data);
	writel(val, phy_drd->reg_phy + EXYNOS5_DRD_PHYREG0);
	ret = crport_handshake(phy_drd, val, PHYREG0_CR_CAP_DATA);
	if (ret)
		return ret;

	ret = crport_handshake(phy_drd, val, PHYREG0_CR_WRITE);

	return ret;
}

/*
 * Calibrate few PHY parameters using CR_PORT register to meet
 * SuperSpeed requirements on Exynos5420 and Exynos5800 systems,
 * which have 28nm USB 3.0 DRD PHY.
 */
static int exynos5420_usbdrd_phy_calibrate(struct exynos5_usbdrd_phy *phy_drd)
{
	unsigned int temp;
	int ret = 0;

	/*
	 * Change los_bias to (0x5) for 28nm PHY from a
	 * default value (0x0); los_level is set as default
	 * (0x9) as also reflected in los_level[30:26] bits
	 * of PHYPARAM0 register.
	 */
	temp = LOSLEVEL_OVRD_IN_LOS_BIAS_5420 |
		LOSLEVEL_OVRD_IN_EN |
		LOSLEVEL_OVRD_IN_LOS_LEVEL_DEFAULT;
	ret = crport_ctrl_write(phy_drd,
				EXYNOS5_DRD_PHYSS_LOSLEVEL_OVRD_IN,
				temp);
	if (ret) {
		dev_err(phy_drd->dev,
			"Failed setting Loss-of-Signal level for SuperSpeed\n");
		return ret;
	}

	/*
	 * Set tx_vboost_lvl to (0x5) for 28nm PHY Tuning,
	 * to raise Tx signal level from its default value of (0x4)
	 */
	temp = TX_VBOOSTLEVEL_OVRD_IN_VBOOST_5420;
	ret = crport_ctrl_write(phy_drd,
				EXYNOS5_DRD_PHYSS_TX_VBOOSTLEVEL_OVRD_IN,
				temp);
	if (ret) {
		dev_err(phy_drd->dev,
			"Failed setting Tx-Vboost-Level for SuperSpeed\n");
		return ret;
	}

	/*
	 * Set proper time to wait for RxDetect measurement, for
	 * desired reference clock of PHY, by tuning the CR_PORT
	 * register LANE0.TX_DEBUG which is internal to PHY.
	 * This fixes issue with few USB 3.0 devices, which are
	 * not detected (not even generate interrupts on the bus
	 * on insertion) without this change.
	 * e.g. Samsung SUM-TSB16S 3.0 USB drive.
	 */
	switch (phy_drd->extrefclk) {
	case EXYNOS5_FSEL_50MHZ:
		temp = LANE0_TX_DEBUG_RXDET_MEAS_TIME_48M_50M_52M;
		break;
	case EXYNOS5_FSEL_20MHZ:
	case EXYNOS5_FSEL_19MHZ2:
		temp = LANE0_TX_DEBUG_RXDET_MEAS_TIME_19M2_20M;
		break;
	case EXYNOS5_FSEL_24MHZ:
	default:
		temp = LANE0_TX_DEBUG_RXDET_MEAS_TIME_24M;
		break;
	}

	ret = crport_ctrl_write(phy_drd,
				EXYNOS5_DRD_PHYSS_LANE0_TX_DEBUG,
				temp);
	if (ret)
		dev_err(phy_drd->dev,
			"Fail to set RxDet measurement time for SuperSpeed\n");

	return ret;
}

static struct phy *exynos5_usbdrd_phy_xlate(struct device *dev,
					const struct of_phandle_args *args)
{
	struct exynos5_usbdrd_phy *phy_drd = dev_get_drvdata(dev);

	if (WARN_ON(args->args[0] >= phy_drd->drv_data->n_phy_cfg))
		return ERR_PTR(-ENODEV);

	return phy_drd->phys[args->args[0]].phy;
}

static int exynos5_usbdrd_phy_calibrate(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI)
		return exynos5420_usbdrd_phy_calibrate(phy_drd);
	return 0;
}

static const struct phy_ops exynos5_usbdrd_phy_ops = {
	.init		= exynos5_usbdrd_phy_init,
	.exit		= exynos5_usbdrd_phy_exit,
	.power_on	= exynos5_usbdrd_phy_power_on,
	.power_off	= exynos5_usbdrd_phy_power_off,
	.calibrate	= exynos5_usbdrd_phy_calibrate,
	.owner		= THIS_MODULE,
};

static void exynos7870_usbdrd_phy_isol(struct phy_usb_instance *inst,
				       bool isolate)
{
	unsigned int val;

	if (!inst->reg_pmu)
		return;

	val = isolate ? 0 : EXYNOS7870_USB2PHY_ENABLE;

	regmap_update_bits(inst->reg_pmu, inst->pmu_offset,
			   EXYNOS7870_USB2PHY_ENABLE, val);
}

static int exynos7870_usbdrd_utmi_init(struct exynos5_usbdrd_phy *phy_drd)
{
	u32 reg;

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);
	/* Use PADREFCLK as ref clock */
	reg &= ~PHYCLKRST_REFCLKSEL;
	reg |= FIELD_PREP(PHYCLKRST_REFCLKSEL, PHYCLKRST_REFCLKSEL_PAD_REFCLK);
	/* Select ref clock rate */
	reg &= ~PHYCLKRST_FSEL_UTMI;
	reg &= ~PHYCLKRST_FSEL_PIPE;
	reg |= FIELD_PREP(PHYCLKRST_FSEL_UTMI, phy_drd->extrefclk);
	/* Enable suspend and reset the port */
	reg |= PHYCLKRST_EN_UTMISUSPEND;
	reg |= PHYCLKRST_COMMONONN;
	reg |= PHYCLKRST_PORTRESET;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);
	udelay(10);

	/* Clear the port reset bit */
	reg &= ~PHYCLKRST_PORTRESET;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYCLKRST);

	/* Change PHY PLL tune value */
	reg = readl(phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYPLLTUNE);
	if (phy_drd->extrefclk == EXYNOS5_FSEL_24MHZ)
		reg |= HSPHYPLLTUNE_PLL_B_TUNE;
	else
		reg &= ~HSPHYPLLTUNE_PLL_B_TUNE;
	reg &= ~HSPHYPLLTUNE_PLL_P_TUNE;
	reg |= FIELD_PREP(HSPHYPLLTUNE_PLL_P_TUNE, 14);
	writel(reg, phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYPLLTUNE);

	/* High-Speed PHY control */
	reg = readl(phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);
	reg &= ~HSPHYCTRL_SIDDQ;
	reg &= ~HSPHYCTRL_PHYSWRST;
	reg &= ~HSPHYCTRL_PHYSWRSTALL;
	writel(reg, phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);
	udelay(500);

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_LINKSYSTEM);
	/*
	 * Setting the Frame length Adj value[6:1] to default 0x20
	 * See xHCI 1.0 spec, 5.2.4
	 */
	reg |= LINKSYSTEM_XHCI_VERSION_CONTROL;
	reg &= ~LINKSYSTEM_FLADJ;
	reg |= FIELD_PREP(LINKSYSTEM_FLADJ, 0x20);
	/* Set VBUSVALID signal as the VBUS pad is not used */
	reg |= LINKSYSTEM_FORCE_BVALID;
	reg |= LINKSYSTEM_FORCE_VBUSVALID;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_LINKSYSTEM);

	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMI);
	/* Release force_sleep & force_suspend */
	reg &= ~PHYUTMI_FORCESLEEP;
	reg &= ~PHYUTMI_FORCESUSPEND;
	/* DP/DM pull down control */
	reg &= ~PHYUTMI_DMPULLDOWN;
	reg &= ~PHYUTMI_DPPULLDOWN;
	reg &= ~PHYUTMI_DRVVBUS;
	/* Set DP-pull up as the VBUS pad is not used */
	reg |= PHYUTMI_VBUSVLDEXTSEL;
	reg |= PHYUTMI_VBUSVLDEXT;
	/* Disable OTG block and VBUS valid comparator */
	reg |= PHYUTMI_OTGDISABLE;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMI);

	/* Configure OVC IO usage */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_LINKPORT);
	reg |= LINKPORT_HOST_PORT_OVCR_U3_SEL | LINKPORT_HOST_PORT_OVCR_U2_SEL;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_LINKPORT);

	/* High-Speed PHY swrst */
	reg = readl(phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);
	reg |= HSPHYCTRL_PHYSWRST;
	writel(reg, phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);
	udelay(20);

	/* Clear the PHY swrst bit */
	reg = readl(phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);
	reg &= ~HSPHYCTRL_PHYSWRST;
	writel(reg, phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);

	if (phy_drd->drv_data->phy_tunes)
		exynos5_usbdrd_apply_phy_tunes(phy_drd,
					       PTS_UTMI_POSTINIT);

	return 0;
}

static int exynos7870_usbdrd_phy_init(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/* UTMI or PIPE3 specific init */
	ret = inst->phy_cfg->phy_init(phy_drd);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return ret;
}

static int exynos7870_usbdrd_phy_exit(struct phy *phy)
{
	int ret;
	u32 reg;
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/*
	 * Disable the VBUS signal and the ID pull-up resistor.
	 * Enable force-suspend and force-sleep modes.
	 */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMI);
	reg &= ~(PHYUTMI_DRVVBUS | PHYUTMI_VBUSVLDEXT | PHYUTMI_VBUSVLDEXTSEL);
	reg &= ~PHYUTMI_IDPULLUP;
	reg |= PHYUTMI_FORCESUSPEND | PHYUTMI_FORCESLEEP;
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_PHYUTMI);

	/* Power down PHY analog blocks */
	reg = readl(phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);
	reg |= HSPHYCTRL_SIDDQ;
	writel(reg, phy_drd->reg_phy + EXYNOS7870_DRD_HSPHYCTRL);

	/* Clear VBUSVALID signal as the VBUS pad is not used */
	reg = readl(phy_drd->reg_phy + EXYNOS5_DRD_LINKSYSTEM);
	reg &= ~(LINKSYSTEM_FORCE_BVALID | LINKSYSTEM_FORCE_VBUSVALID);
	writel(reg, phy_drd->reg_phy + EXYNOS5_DRD_LINKSYSTEM);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static const struct phy_ops exynos7870_usbdrd_phy_ops = {
	.init		= exynos7870_usbdrd_phy_init,
	.exit		= exynos7870_usbdrd_phy_exit,
	.power_on	= exynos5_usbdrd_phy_power_on,
	.power_off	= exynos5_usbdrd_phy_power_off,
	.owner		= THIS_MODULE,
};

static int exynos2200_usbdrd_utmi_init(struct exynos5_usbdrd_phy *phy_drd)
{
	/* Configure non-Samsung IP PHY, responsible for UTMI */
	phy_init(phy_drd->hs_phy);

	return 0;
}

static void exynos2200_usbdrd_link_init(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_base = phy_drd->reg_phy;
	bool quirk = phy_drd->drv_data->link_session_quirk;
	u32 reg;

	/*
	 * Disable HWACG (hardware auto clock gating control). This forces the
	 * QACTIVE signal in the Q-Channel interface HIGH so the PHY clock is not
	 * gated by the hardware. On integrations with link_session_quirk, also
	 * bypass the debounce filters on vbusvalid/bvalid/id so the forced
	 * session signals below are seen by the link immediately and reliably.
	 */
	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	reg |= LINKCTRL_FORCE_QACT;
	if (quirk)
		reg |= LINKCTRL_BUS_FILTER_BYPASS;
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	/*
	 * De-assert link reset. With link_session_quirk, pulse it (assert then
	 * de-assert) so the controller starts from a clean state.
	 */
	reg = readl(regs_base + EXYNOS2200_DRD_CLKRST);
	if (quirk) {
		reg |= CLKRST_LINK_SW_RST;
		writel(reg, regs_base + EXYNOS2200_DRD_CLKRST);
		udelay(10);
	}
	reg &= ~CLKRST_LINK_SW_RST;
	writel(reg, regs_base + EXYNOS2200_DRD_CLKRST);

	/* Set link VBUS Valid */
	reg = readl(regs_base + EXYNOS2200_DRD_UTMI);
	reg |= EXYNOS2200_UTMI_FORCE_BVALID | EXYNOS2200_UTMI_FORCE_VBUSVALID;
	writel(reg, regs_base + EXYNOS2200_DRD_UTMI);
}

static void
exynos2200_usbdrd_link_attach_detach_pipe3_phy(struct phy_usb_instance *inst)
{
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;

	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI) {
		/* force pipe3 signal for link */
		reg &= ~LINKCTRL_FORCE_PHYSTATUS;
		reg |= LINKCTRL_FORCE_PIPE_EN | LINKCTRL_FORCE_RXELECIDLE;
	} else {
		/* disable forcing pipe interface */
		reg &= ~LINKCTRL_FORCE_PIPE_EN;
	}
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	reg = readl(regs_base + EXYNOS2200_DRD_HSP_MISC);
	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI) {
		/* calibrate only eUSB phy */
		reg |= FIELD_PREP(HSP_MISC_RES_TUNE, RES_TUNE_PHY1);
		reg |= HSP_MISC_SET_REQ_IN2;
	} else {
		/* calibrate for dual phy */
		reg |= FIELD_PREP(HSP_MISC_RES_TUNE, RES_TUNE_PHY1_PHY2);
		reg &= ~HSP_MISC_SET_REQ_IN2;
	}
	writel(reg, regs_base + EXYNOS2200_DRD_HSP_MISC);

	reg = readl(regs_base + EXYNOS2200_DRD_CLKRST);
	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI)
		reg &= ~EXYNOS2200_CLKRST_LINK_PCLK_SEL;
	else
		reg |= EXYNOS2200_CLKRST_LINK_PCLK_SEL;

	writel(reg, regs_base + EXYNOS2200_DRD_CLKRST);
}

static int exynos2200_usbdrd_phy_init(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI) {
		/* Power-on PHY ... */
		ret = regulator_bulk_enable(phy_drd->drv_data->n_regulators,
					    phy_drd->regulators);
		if (ret) {
			dev_err(phy_drd->dev,
				"Failed to enable PHY regulator(s)\n");
			return ret;
		}
	}
	/*
	 * ... and ungate power via PMU. Without this here, we get an SError
	 * trying to access PMA registers. Use the per-SoC isolation callback:
	 * some SoCs (gs301) own this PMU register in the secure world.
	 */
	inst->phy_cfg->phy_isol(inst, false);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/* Set up the link controller */
	exynos2200_usbdrd_link_init(phy_drd);

	/* UTMI or PIPE3 link preparation */
	exynos2200_usbdrd_link_attach_detach_pipe3_phy(inst);

	/* UTMI or PIPE3 specific init */
	ret = inst->phy_cfg->phy_init(phy_drd);

	/*
	 * On SuperSpeed-capable integrations the USB-DP PMA reference clock must
	 * keep running past init() or the SS PLL drops out (no pipe clock); such
	 * SoCs balance this enable in exit(). Otherwise gate it back here.
	 */
	if (!phy_drd->drv_data->pipe3_clk_always_on)
		clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks,
					   phy_drd->clks);

	return ret;
}

static int exynos2200_usbdrd_phy_resume_prepare(struct exynos5_usbdrd_phy *phy_drd)
{
	struct phy_usb_instance *inst = &phy_drd->phys[EXYNOS5_DRDPHY_UTMI];
	int ret;

	/*
	 * DWC3 system resume reads its GUSB* registers before phy_init().
	 * Restore the Exynos2200-style link/PMU state needed for those
	 * register accesses here; full PHY init still happens from phy_init().
	 */
	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	exynos5_usbdrd_phy_isol(inst, false);
	exynos2200_usbdrd_link_init(phy_drd);
	exynos2200_usbdrd_link_attach_detach_pipe3_phy(inst);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static int exynos2200_usbdrd_phy_exit(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;
	int ret;

	/*
	 * Balance the phy_init() that exynos2200_usbdrd_utmi_init() runs on the
	 * separate high-speed PHY.  phy_init() only runs the provider's .init
	 * while the init count is zero, so leaving this unbalanced pins that
	 * count above zero forever: the eUSB2 PHY is initialised exactly once,
	 * and every later init -- including the one on every system resume --
	 * silently does nothing to the hardware.  The controller then comes
	 * back without the UTMI clock its soft reset is synchronised to, and
	 * that reset never completes.
	 */
	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI)
		phy_exit(phy_drd->hs_phy);

	/*
	 * With pipe3_clk_always_on the bulk is still enabled from init(); the
	 * unconditional disable below then balances that init() enable. Without
	 * it, re-enable here just for the register access in this function.
	 */
	if (!phy_drd->drv_data->pipe3_clk_always_on) {
		ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks,
					      phy_drd->clks);
		if (ret)
			return ret;
	}

	/*
	 * The SuperSpeed half has its own teardown, and it shares the PMA and
	 * TCA registers with the mode switch, so take the same lock that does.
	 */
	scoped_guard(mutex, &phy_drd->phy_mutex) {
		if (inst->phy_cfg->phy_deinit)
			inst->phy_cfg->phy_deinit(phy_drd);
	}

	reg = readl(regs_base + EXYNOS2200_DRD_UTMI);
	reg &= ~(EXYNOS2200_UTMI_FORCE_BVALID | EXYNOS2200_UTMI_FORCE_VBUSVALID);
	writel(reg, regs_base + EXYNOS2200_DRD_UTMI);

	reg = readl(regs_base + EXYNOS2200_DRD_CLKRST);
	reg |= CLKRST_LINK_SW_RST;
	writel(reg, regs_base + EXYNOS2200_DRD_CLKRST);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	inst->phy_cfg->phy_isol(inst, true);
	return regulator_bulk_disable(phy_drd->drv_data->n_regulators,
				      phy_drd->regulators);
}

static const struct phy_ops exynos2200_usbdrd_phy_ops = {
	.init		= exynos2200_usbdrd_phy_init,
	.exit		= exynos2200_usbdrd_phy_exit,
	.owner		= THIS_MODULE,
};

static void
exynos5_usbdrd_usb_v3p1_pipe_override(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;

	/* force pipe3 signal for link */
	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	reg &= ~LINKCTRL_FORCE_PHYSTATUS;
	reg |= LINKCTRL_FORCE_PIPE_EN | LINKCTRL_FORCE_RXELECIDLE;
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	/* PMA disable */
	reg = readl(regs_base + EXYNOS850_DRD_SECPMACTL);
	reg |= SECPMACTL_PMA_LOW_PWR;
	writel(reg, regs_base + EXYNOS850_DRD_SECPMACTL);
}

static int exynos850_usbdrd_utmi_init(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;
	u32 ss_ports;

	/*
	 * Disable HWACG (hardware auto clock gating control). This will force
	 * QACTIVE signal in Q-Channel interface to HIGH level, to make sure
	 * the PHY clock is not gated by the hardware.
	 */
	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	reg |= LINKCTRL_FORCE_QACT;
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	reg = readl(regs_base + EXYNOS850_DRD_LINKPORT);
	ss_ports = FIELD_GET(LINKPORT_HOST_NUM_U3, reg);

	/* Start PHY Reset (POR=high) */
	reg = readl(regs_base + EXYNOS850_DRD_CLKRST);
	if (ss_ports) {
		reg |= CLKRST_PHY20_SW_POR;
		reg |= CLKRST_PHY20_SW_POR_SEL;
		reg |= CLKRST_PHY_RESET_SEL;
	}
	reg |= CLKRST_PHY_SW_RST;
	writel(reg, regs_base + EXYNOS850_DRD_CLKRST);

	/* Enable UTMI+ */
	reg = readl(regs_base + EXYNOS850_DRD_UTMI);
	reg &= ~(UTMI_FORCE_SUSPEND | UTMI_FORCE_SLEEP | UTMI_DP_PULLDOWN |
		 UTMI_DM_PULLDOWN);
	writel(reg, regs_base + EXYNOS850_DRD_UTMI);

	/* Set PHY clock and control HS PHY */
	reg = readl(regs_base + EXYNOS850_DRD_HSP);
	reg |= HSP_EN_UTMISUSPEND | HSP_COMMONONN;
	writel(reg, regs_base + EXYNOS850_DRD_HSP);

	/* Set VBUS Valid and D+ pull-up control by VBUS pad usage */
	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	reg |= FIELD_PREP(LINKCTRL_BUS_FILTER_BYPASS, 0xf);
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	if (!phy_drd->sw) {
		reg = readl(regs_base + EXYNOS850_DRD_UTMI);
		reg |= UTMI_FORCE_BVALID | UTMI_FORCE_VBUSVALID;
		writel(reg, regs_base + EXYNOS850_DRD_UTMI);

		reg = readl(regs_base + EXYNOS850_DRD_HSP);
		reg |= HSP_VBUSVLDEXT | HSP_VBUSVLDEXTSEL;
		writel(reg, regs_base + EXYNOS850_DRD_HSP);
	}

	reg = readl(regs_base + EXYNOS850_DRD_SSPPLLCTL);
	reg &= ~SSPPLLCTL_FSEL;
	switch (phy_drd->extrefclk) {
	case EXYNOS5_FSEL_50MHZ:
		reg |= FIELD_PREP(SSPPLLCTL_FSEL, 7);
		break;
	case EXYNOS5_FSEL_26MHZ:
		reg |= FIELD_PREP(SSPPLLCTL_FSEL, 6);
		break;
	case EXYNOS5_FSEL_24MHZ:
		reg |= FIELD_PREP(SSPPLLCTL_FSEL, 2);
		break;
	case EXYNOS5_FSEL_20MHZ:
		reg |= FIELD_PREP(SSPPLLCTL_FSEL, 1);
		break;
	case EXYNOS5_FSEL_19MHZ2:
		reg |= FIELD_PREP(SSPPLLCTL_FSEL, 0);
		break;
	default:
		dev_warn(phy_drd->dev, "unsupported ref clk: %#.2x\n",
			 phy_drd->extrefclk);
		break;
	}
	writel(reg, regs_base + EXYNOS850_DRD_SSPPLLCTL);

	if (phy_drd->drv_data->phy_tunes)
		exynos5_usbdrd_apply_phy_tunes(phy_drd,
					       PTS_UTMI_POSTINIT);

	/* Power up PHY analog blocks */
	reg = readl(regs_base + EXYNOS850_DRD_HSP_TEST);
	reg &= ~HSP_TEST_SIDDQ;
	writel(reg, regs_base + EXYNOS850_DRD_HSP_TEST);

	/* Finish PHY reset (POR=low) */
	fsleep(10); /* required before doing POR=low */
	reg = readl(regs_base + EXYNOS850_DRD_CLKRST);
	if (ss_ports) {
		reg |= CLKRST_PHY20_SW_POR_SEL;
		reg &= ~CLKRST_PHY20_SW_POR;
	}
	reg &= ~(CLKRST_PHY_SW_RST | CLKRST_PORT_RST);
	writel(reg, regs_base + EXYNOS850_DRD_CLKRST);
	fsleep(75); /* required after POR=low for guaranteed PHY clock */

	/* Disable single ended signal out */
	reg = readl(regs_base + EXYNOS850_DRD_HSP);
	reg &= ~HSP_FSV_OUT_EN;
	writel(reg, regs_base + EXYNOS850_DRD_HSP);

	if (ss_ports)
		exynos5_usbdrd_usb_v3p1_pipe_override(phy_drd);

	return 0;
}

static int exynos850_usbdrd_phy_init(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/* UTMI or PIPE3 specific init */
	ret = 0;
	scoped_guard(mutex, &phy_drd->phy_mutex)
		ret = inst->phy_cfg->phy_init(phy_drd);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return ret;
}

static int exynos850_usbdrd_phy_exit(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;
	int ret;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	guard(mutex)(&phy_drd->phy_mutex);

	/* Set PHY clock and control HS PHY */
	reg = readl(regs_base + EXYNOS850_DRD_UTMI);
	reg &= ~(UTMI_DP_PULLDOWN | UTMI_DM_PULLDOWN);
	reg |= UTMI_FORCE_SUSPEND | UTMI_FORCE_SLEEP;
	writel(reg, regs_base + EXYNOS850_DRD_UTMI);

	/* Power down PHY analog blocks */
	reg = readl(regs_base + EXYNOS850_DRD_HSP_TEST);
	reg |= HSP_TEST_SIDDQ;
	writel(reg, regs_base + EXYNOS850_DRD_HSP_TEST);

	/* Link reset */
	reg = readl(regs_base + EXYNOS850_DRD_CLKRST);
	reg |= CLKRST_LINK_SW_RST;
	writel(reg, regs_base + EXYNOS850_DRD_CLKRST);
	fsleep(10); /* required before doing POR=low */
	reg &= ~CLKRST_LINK_SW_RST;
	writel(reg, regs_base + EXYNOS850_DRD_CLKRST);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static const struct phy_ops exynos850_usbdrd_phy_ops = {
	.init		= exynos850_usbdrd_phy_init,
	.exit		= exynos850_usbdrd_phy_exit,
	.power_on	= exynos5_usbdrd_phy_power_on,
	.power_off	= exynos5_usbdrd_phy_power_off,
	.owner		= THIS_MODULE,
};

static int exynos5_usbdrd_gs101_pipe3_init(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_pma = phy_drd->reg_pma;
	void __iomem *regs_phy = phy_drd->reg_phy;
	u32 reg;
	int ret;

	exynos5_usbdrd_usbdp_g2_v4_ctrl_pma_ready(phy_drd);

	/* force aux off */
	reg = readl(regs_pma + EXYNOS9_PMA_USBDP_CMN_REG0008);
	reg &= ~CMN_REG0008_AUX_EN;
	reg |= CMN_REG0008_OVRD_AUX_EN;
	writel(reg, regs_pma + EXYNOS9_PMA_USBDP_CMN_REG0008);

	exynos5_usbdrd_apply_phy_tunes(phy_drd, PTS_PIPE3_PREINIT);
	exynos5_usbdrd_apply_phy_tunes(phy_drd, PTS_PIPE3_INIT);
	exynos5_usbdrd_apply_phy_tunes(phy_drd, PTS_PIPE3_POSTINIT);

	exynos5_usbdrd_usbdp_g2_v4_pma_lane_mux_sel(phy_drd);

	/* reset release from port */
	reg = readl(regs_phy + EXYNOS850_DRD_SECPMACTL);
	reg &= ~(SECPMACTL_PMA_TRSV_SW_RST | SECPMACTL_PMA_CMN_SW_RST |
		 SECPMACTL_PMA_INIT_SW_RST);
	writel(reg, regs_phy + EXYNOS850_DRD_SECPMACTL);

	ret = exynos5_usbdrd_usbdp_g2_v4_pma_check_pll_lock(phy_drd);
	if (ret)
		return ret;

	return exynos5_usbdrd_usbdp_g2_v4_pma_check_cdr_lock(phy_drd);
}

static int exynos5_usbdrd_gs101_phy_init(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI) {
		/* Power-on PHY ... */
		ret = regulator_bulk_enable(phy_drd->drv_data->n_regulators,
					    phy_drd->regulators);
		if (ret) {
			dev_err(phy_drd->dev,
				"Failed to enable PHY regulator(s)\n");
			return ret;
		}
	}
	/*
	 * ... and ungate power via PMU. Without this here, we get an SError
	 * trying to access PMA registers
	 */
	exynos5_usbdrd_phy_isol(inst, false);

	ret = exynos850_usbdrd_phy_init(phy);
	if (ret) {
		exynos5_usbdrd_phy_isol(inst, true);
		if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI)
			regulator_bulk_disable(phy_drd->drv_data->n_regulators,
					       phy_drd->regulators);
	}

	return ret;
}

static int exynos5_usbdrd_gs101_phy_exit(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI) {
		ret = exynos850_usbdrd_phy_exit(phy);
		if (ret)
			return ret;
	}

	exynos5_usbdrd_phy_isol(inst, true);

	if (inst->phy_cfg->id != EXYNOS5_DRDPHY_UTMI)
		return 0;

	return regulator_bulk_disable(phy_drd->drv_data->n_regulators,
				      phy_drd->regulators);
}

static const struct phy_ops gs101_usbdrd_phy_ops = {
	.init		= exynos5_usbdrd_gs101_phy_init,
	.exit		= exynos5_usbdrd_gs101_phy_exit,
	.owner		= THIS_MODULE,
};

static int exynos5_usbdrd_phy_clk_handle(struct exynos5_usbdrd_phy *phy_drd)
{
	int ret;
	struct clk *ref_clk;
	unsigned long ref_rate;

	phy_drd->clks = devm_kzalloc_objs(phy_drd->dev, *phy_drd->clks,
					  phy_drd->drv_data->n_clks);
	if (!phy_drd->clks)
		return -ENOMEM;

	for (int i = 0; i < phy_drd->drv_data->n_clks; ++i)
		phy_drd->clks[i].id = phy_drd->drv_data->clk_names[i];

	ret = devm_clk_bulk_get(phy_drd->dev, phy_drd->drv_data->n_clks,
				phy_drd->clks);
	if (ret)
		return dev_err_probe(phy_drd->dev, ret,
				     "failed to get phy clock(s)\n");

	phy_drd->core_clks = devm_kzalloc_objs(phy_drd->dev,
					       *phy_drd->core_clks,
					       phy_drd->drv_data->n_core_clks);
	if (!phy_drd->core_clks)
		return -ENOMEM;

	for (int i = 0; i < phy_drd->drv_data->n_core_clks; ++i)
		phy_drd->core_clks[i].id = phy_drd->drv_data->core_clk_names[i];

	ret = devm_clk_bulk_get(phy_drd->dev, phy_drd->drv_data->n_core_clks,
				phy_drd->core_clks);
	if (ret)
		return dev_err_probe(phy_drd->dev, ret,
				     "failed to get phy core clock(s)\n");

	if (phy_drd->drv_data->n_core_clks) {
		ref_clk = NULL;
		for (int i = 0; i < phy_drd->drv_data->n_core_clks; ++i) {
			if (!strcmp(phy_drd->core_clks[i].id, "ref")) {
				ref_clk = phy_drd->core_clks[i].clk;
				break;
			}
		}
		if (!ref_clk)
			return dev_err_probe(phy_drd->dev, -ENODEV,
					     "failed to find phy reference clock\n");

		ref_rate = clk_get_rate(ref_clk);
		ret = exynos5_rate_to_clk(ref_rate, &phy_drd->extrefclk);
		if (ret)
			return dev_err_probe(phy_drd->dev, ret,
					     "clock rate (%ld) not supported\n",
					     ref_rate);
	}

	return 0;
}

static const struct exynos5_usbdrd_phy_config phy_cfg_exynos2200[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos2200_usbdrd_utmi_init,
	},
};

static int exynos5_usbdrd_orien_sw_set(struct typec_switch_dev *sw,
				       enum typec_orientation orientation)
{
	struct exynos5_usbdrd_phy *phy_drd = typec_switch_get_drvdata(sw);
	int ret;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret) {
		dev_err(phy_drd->dev, "Failed to enable PHY clocks(s)\n");
		return ret;
	}

	scoped_guard(mutex, &phy_drd->phy_mutex) {
		void __iomem * const regs_base = phy_drd->reg_phy;
		unsigned int reg;

		if (orientation == TYPEC_ORIENTATION_NONE) {
			reg = readl(regs_base + EXYNOS850_DRD_UTMI);
			reg &= ~(UTMI_FORCE_VBUSVALID | UTMI_FORCE_BVALID);
			writel(reg, regs_base +  EXYNOS850_DRD_UTMI);

			reg = readl(regs_base + EXYNOS850_DRD_HSP);
			reg |= HSP_VBUSVLDEXTSEL;
			reg &= ~HSP_VBUSVLDEXT;
			writel(reg, regs_base + EXYNOS850_DRD_HSP);
		} else {
			reg = readl(regs_base + EXYNOS850_DRD_UTMI);
			reg |= UTMI_FORCE_VBUSVALID | UTMI_FORCE_BVALID;
			writel(reg, regs_base +  EXYNOS850_DRD_UTMI);

			reg = readl(regs_base + EXYNOS850_DRD_HSP);
			reg |= HSP_VBUSVLDEXTSEL | HSP_VBUSVLDEXT;
			writel(reg, regs_base + EXYNOS850_DRD_HSP);
		}

		phy_drd->orientation = orientation;
	}

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static void exynos5_usbdrd_orien_switch_unregister(void *data)
{
	struct exynos5_usbdrd_phy *phy_drd = data;

	typec_switch_unregister(phy_drd->sw);
}

static int gs301_ss_tca_ctrl_sync(struct exynos5_usbdrd_phy *phy_drd, int mux,
				 int low_power_en);

/*
 * Which SS lane pair the cable put USB on: 0/1 for a normal cable, 2/3 for a
 * flipped one. The PMA lane mux, the CR-para window onto the lane registers
 * and the TCA's own flip all have to agree on it, and the vendor driver keys
 * all three off this one polarity (its used_phy_port).
 */
static bool gs301_ss_phy_flipped(const struct exynos5_usbdrd_phy *phy_drd)
{
	return phy_drd->orientation == TYPEC_ORIENTATION_REVERSE;
}

/*
 * Carry the cable's polarity into the PHY. This has to be redone on every mux
 * change rather than once at init: the PHY is initialised at probe, with no
 * cable attached and the orientation still NONE, and dwc3 role switches only
 * ever call phy_set_mode() - phy_init() is not run again. Writing it only at
 * init therefore left the PHY configured for a normal cable for good, and a
 * flipped one then had the lanes swapped underneath a PHY that did not know
 * it, which wedges the controller on its first transfer. The vendor driver
 * writes it immediately before each TCA sync, which is what this matches.
 */
static void gs301_ss_apply_flip(struct exynos5_usbdrd_phy *phy_drd)
{
	writel(gs301_ss_phy_flipped(phy_drd)
	       ? GS301_USBDP_PHY_TCA_CONFIG_FLIP_INVERT : 0x0,
	       phy_drd->reg_pma + GS301_USBDP_PHY_TCA_CONFIG);
}

/*
 * Route the four SS lanes for the alternate mode TCPM negotiated. Pin
 * assignments C and E give DP all four lanes; D and F split them two and two,
 * leaving USB3 up alongside.
 *
 * The cable's polarity goes into the PHY's own FLIP_INVERT, reapplied here on
 * every mux change; the TCA's CONNECTOR_ORIENTATION bit stays clear, which is
 * what the vendor driver does too.
 */
static int exynos5_usbdrd_mode_sw_set(struct typec_mux_dev *mux,
				      struct typec_mux_state *state)
{
	struct exynos5_usbdrd_phy *phy_drd = typec_mux_get_drvdata(mux);
	int tca_mux, ret, dp_lanes = 0;

	/* Only the gs301 combo PHY has a TCA block to switch. */
	if (!phy_drd->reg_tca)
		return -EOPNOTSUPP;

	switch (state->mode) {
	case TYPEC_STATE_SAFE:
		tca_mux = GS301_TCA_MUX_NC;
		break;
	case TYPEC_STATE_USB:
		tca_mux = GS301_TCA_MUX_USB31;
		break;
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_E:
		tca_mux = GS301_TCA_MUX_DP;
		dp_lanes = 4;
		break;
	case TYPEC_DP_STATE_D:
	case TYPEC_DP_STATE_F:
		tca_mux = GS301_TCA_MUX_USB31_DP;
		dp_lanes = 2;
		break;
	default:
		/* Accessory and other alternate modes: not ours to route. */
		return 0;
	}

	/* How many lanes the DP driver may use; the PHYs come after the mux. */
	if (phy_drd->phys[EXYNOS5_DRDPHY_PIPE3].phy)
		phy_set_bus_width(phy_drd->phys[EXYNOS5_DRDPHY_PIPE3].phy,
				  dp_lanes);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret) {
		dev_err(phy_drd->dev, "Failed to enable PHY clocks(s)\n");
		return ret;
	}

	scoped_guard(mutex, &phy_drd->phy_mutex) {
		phy_drd->tca_mux = tca_mux;
		gs301_ss_apply_flip(phy_drd);
		gs301_ss_tca_ctrl_sync(phy_drd, tca_mux, 0);
	}

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	/*
	 * A timeout here is not the port's problem to solve. The handshake is
	 * controller-synced, so the ack comes from the DWC3 side and simply is
	 * not there while the controller is down -- which is exactly when TCPM
	 * drives SAFE at detach and USB at attach. ->tca_mux carries the request
	 * to the next gs301_usbdrd_pipe3_init(), which applies it once the
	 * controller is back. Failing the mux set instead would only make TCPM
	 * tear down a mode that the hardware is about to end up in anyway.
	 */
	return 0;
}

static void exynos5_usbdrd_mode_switch_unregister(void *data)
{
	struct exynos5_usbdrd_phy *phy_drd = data;

	typec_mux_unregister(phy_drd->mux);
}

static int exynos5_usbdrd_setup_notifiers(struct exynos5_usbdrd_phy *phy_drd)
{
	int ret;

	if (!IS_ENABLED(CONFIG_TYPEC))
		return 0;

	if (device_property_present(phy_drd->dev, "orientation-switch")) {
		struct typec_switch_desc sw_desc = { };

		sw_desc.drvdata = phy_drd;
		sw_desc.fwnode = dev_fwnode(phy_drd->dev);
		sw_desc.set = exynos5_usbdrd_orien_sw_set;

		phy_drd->sw = typec_switch_register(phy_drd->dev, &sw_desc);
		if (IS_ERR(phy_drd->sw))
			return dev_err_probe(phy_drd->dev,
					     PTR_ERR(phy_drd->sw),
					     "Failed to register TypeC orientation switch\n");

		ret = devm_add_action_or_reset(phy_drd->dev,
					       exynos5_usbdrd_orien_switch_unregister,
					       phy_drd);
		if (ret)
			return dev_err_probe(phy_drd->dev, ret,
					     "Failed to register TypeC orientation devm action\n");
	}

	if (device_property_present(phy_drd->dev, "mode-switch")) {
		struct typec_mux_desc mux_desc = { };

		mux_desc.drvdata = phy_drd;
		mux_desc.fwnode = dev_fwnode(phy_drd->dev);
		mux_desc.set = exynos5_usbdrd_mode_sw_set;

		phy_drd->mux = typec_mux_register(phy_drd->dev, &mux_desc);
		if (IS_ERR(phy_drd->mux))
			return dev_err_probe(phy_drd->dev,
					     PTR_ERR(phy_drd->mux),
					     "Failed to register TypeC mode switch\n");

		ret = devm_add_action_or_reset(phy_drd->dev,
					       exynos5_usbdrd_mode_switch_unregister,
					       phy_drd);
		if (ret)
			return dev_err_probe(phy_drd->dev, ret,
					     "Failed to register TypeC mode devm action\n");
	}

	return 0;
}

static const struct exynos5_usbdrd_phy_config phy_cfg_exynos5[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos5_usbdrd_utmi_init,
		.set_refclk	= exynos5_usbdrd_utmi_set_refclk,
	},
	{
		.id		= EXYNOS5_DRDPHY_PIPE3,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos5_usbdrd_pipe3_init,
		.set_refclk	= exynos5_usbdrd_pipe3_set_refclk,
	},
};

static const struct exynos5_usbdrd_phy_config phy_cfg_exynos7870[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos7870_usbdrd_phy_isol,
		.phy_init	= exynos7870_usbdrd_utmi_init,
	},
};

static const struct exynos5_usbdrd_phy_config phy_cfg_exynos850[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos850_usbdrd_utmi_init,
	},
};

static
const struct exynos5_usbdrd_phy_tuning exynos7870_tunes_utmi_postinit[] = {
	PHY_TUNING_ENTRY_PHY(EXYNOS5_DRD_PHYPARAM0,
			     (PHYPARAM0_TXVREFTUNE | PHYPARAM0_TXRISETUNE |
			      PHYPARAM0_TXRESTUNE | PHYPARAM0_TXPREEMPPULSETUNE |
			      PHYPARAM0_TXPREEMPAMPTUNE | PHYPARAM0_TXHSXVTUNE |
			      PHYPARAM0_TXFSLSTUNE | PHYPARAM0_SQRXTUNE |
			      PHYPARAM0_OTGTUNE | PHYPARAM0_COMPDISTUNE),
			     (FIELD_PREP_CONST(PHYPARAM0_TXVREFTUNE, 3) |
			      FIELD_PREP_CONST(PHYPARAM0_TXRISETUNE, 1) |
			      FIELD_PREP_CONST(PHYPARAM0_TXRESTUNE, 2) |
			      FIELD_PREP_CONST(PHYPARAM0_TXPREEMPPULSETUNE, 0) |
			      FIELD_PREP_CONST(PHYPARAM0_TXPREEMPAMPTUNE, 0) |
			      FIELD_PREP_CONST(PHYPARAM0_TXHSXVTUNE, 0) |
			      FIELD_PREP_CONST(PHYPARAM0_TXFSLSTUNE, 3) |
			      FIELD_PREP_CONST(PHYPARAM0_SQRXTUNE, 5) |
			      FIELD_PREP_CONST(PHYPARAM0_OTGTUNE, 2) |
			      FIELD_PREP_CONST(PHYPARAM0_COMPDISTUNE, 3))),
	PHY_TUNING_ENTRY_LAST
};

static const struct exynos5_usbdrd_phy_tuning *exynos7870_tunes[PTS_MAX] = {
	[PTS_UTMI_POSTINIT] = exynos7870_tunes_utmi_postinit,
};

static const char * const exynos5_clk_names[] = {
	"phy",
};

/*
 * gs301 combo PHY: "phy" gates register access (HSI0 NOC), "ref" is the
 * Synopsys USB-DP SS PHY reference clock (shared USB20_REF) that runs its
 * PLL/PCS/SRAM. Both must be enabled across phy_init() (clk_bulk) so the SS
 * bring-up can talk to a live PHY -- without "ref" the SRAM never inits.
 */
/*
 * "phy"/"ref" gate register access and the HS reference. The SuperSpeed
 * (USB-DP) PMA additionally needs its SoC-PLL reference ("ss_phy_ref") plus the
 * PCS/PHY APB and PHY ACLK gates; none carry CLK_IGNORE_UNUSED in the clock
 * driver, so they must be claimed and held enabled here or clk_disable_unused()
 * gates them off and the SS PLL never locks (no pipe clock -> SS link dead).
 */
static const char * const gs301_clk_names[] = {
	"phy", "ref", "ss_phy_ref", "scl_apb", "pcs_apb", "ss_phy_aclk",
};

static const char * const exynos5_core_clk_names[] = {
	"ref",
};

static const char * const exynos5433_core_clk_names[] = {
	"ref", "phy_pipe", "phy_utmi", "itp",
};

static const char * const exynos5_regulator_names[] = {
	"vbus", "vbus-boost",
};

static const struct exynos5_usbdrd_phy_drvdata exynos2200_usb32drd_phy = {
	.phy_cfg		= phy_cfg_exynos2200,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos2200),
	.phy_ops		= &exynos2200_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOS2200_PHY_CTRL_USB20,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	/* clocks and regulators are specific to the underlying PHY blocks */
	.core_clk_names		= NULL,
	.n_core_clks		= 0,
	.regulator_names	= NULL,
	.n_regulators		= 0,
};

static const struct exynos5_usbdrd_phy_drvdata exynos5420_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos5,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos5),
	.phy_ops		= &exynos5_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOS5_USBDRD_PHY_CONTROL,
	.pmu_offset_usbdrd1_phy	= EXYNOS5420_USBDRD1_PHY_CONTROL,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynos5_regulator_names,
	.n_regulators		= ARRAY_SIZE(exynos5_regulator_names),
};

static const struct exynos5_usbdrd_phy_drvdata exynos5250_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos5,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos5),
	.phy_ops		= &exynos5_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOS5_USBDRD_PHY_CONTROL,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynos5_regulator_names,
	.n_regulators		= ARRAY_SIZE(exynos5_regulator_names),
};

static const struct exynos5_usbdrd_phy_drvdata exynos5433_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos5,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos5),
	.phy_ops		= &exynos5_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOS5_USBDRD_PHY_CONTROL,
	.pmu_offset_usbdrd1_phy	= EXYNOS5433_USBHOST30_PHY_CONTROL,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5433_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5433_core_clk_names),
	.regulator_names	= exynos5_regulator_names,
	.n_regulators		= ARRAY_SIZE(exynos5_regulator_names),
};

static const struct exynos5_usbdrd_phy_drvdata exynos7_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos5,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos5),
	.phy_ops		= &exynos5_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOS5_USBDRD_PHY_CONTROL,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5433_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5433_core_clk_names),
	.regulator_names	= exynos5_regulator_names,
	.n_regulators		= ARRAY_SIZE(exynos5_regulator_names),
};

static const struct exynos5_usbdrd_phy_drvdata exynos7870_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos7870,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos7870),
	.phy_tunes		= exynos7870_tunes,
	.phy_ops		= &exynos7870_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOS5_USBDRD_PHY_CONTROL,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynos5_regulator_names,
	.n_regulators		= ARRAY_SIZE(exynos5_regulator_names),
};

static const struct exynos5_usbdrd_phy_drvdata exynos850_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos850,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos850),
	.phy_ops		= &exynos850_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOS5_USBDRD_PHY_CONTROL,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynos5_regulator_names,
	.n_regulators		= ARRAY_SIZE(exynos5_regulator_names),
};

static const struct exynos5_usbdrd_phy_tuning exynos990_tunes_utmi_postinit[] = {
	PHY_TUNING_ENTRY_PHY(EXYNOS850_DRD_HSPPARACON,
			     (HSPPARACON_TXVREF |
			      HSPPARACON_TXPREEMPAMP | HSPPARACON_SQRX |
			      HSPPARACON_COMPDIS),
			     (FIELD_PREP_CONST(HSPPARACON_TXVREF, 7) |
			      FIELD_PREP_CONST(HSPPARACON_TXPREEMPAMP, 3) |
			      FIELD_PREP_CONST(HSPPARACON_SQRX, 5) |
			      FIELD_PREP_CONST(HSPPARACON_COMPDIS, 7))),
	PHY_TUNING_ENTRY_LAST
};

static const struct exynos5_usbdrd_phy_tuning *exynos990_tunes[PTS_MAX] = {
	[PTS_UTMI_POSTINIT] = exynos990_tunes_utmi_postinit,
};

static const struct exynos5_usbdrd_phy_drvdata exynos990_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos850,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos850),
	.phy_ops		= &exynos850_usbdrd_phy_ops,
	.phy_tunes		= exynos990_tunes,
	.pmu_offset_usbdrd0_phy	= EXYNOS990_PHY_CTRL_USB20,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynos5_regulator_names,
	.n_regulators		= ARRAY_SIZE(exynos5_regulator_names),
};

static void
exynosautov920_usb31drd_cr_clk(struct exynos5_usbdrd_phy *phy_drd, bool high)
{
	void __iomem *reg_phy = phy_drd->reg_phy;
	u32 reg;

	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	if (high)
		reg |= PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;
	else
		reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;

	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	fsleep(1);
}

static void
exynosautov920_usb31drd_port_phy_ready(struct exynos5_usbdrd_phy *phy_drd)
{
	struct device *dev = phy_drd->dev;
	void __iomem *reg_phy = phy_drd->reg_phy;
	static const unsigned int timeout_us = 20000;
	static const unsigned int sleep_us = 40;
	u32 reg;
	int err;

	/* Clear cr_para_con */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	reg &= ~(PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK |
			PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR);
	reg |= PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	writel(0x0, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1);
	writel(0x0, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2);

	exynosautov920_usb31drd_cr_clk(phy_drd, true);
	exynosautov920_usb31drd_cr_clk(phy_drd, false);

	/*
	 * The maximum time from phy reset de-assertion to de-assertion of
	 * tx/rx_ack can be as high as 5ms in fast simulation mode.
	 * Time to phy ready is < 20ms
	 */
	err = readl_poll_timeout(reg_phy +
				EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0,
			reg, !(reg & PHY_CR_PARA_CON0_PHY0_CR_PARA_ACK),
			sleep_us, timeout_us);
	if (err)
		dev_err(dev, "timed out waiting for rx/tx_ack: %#.8x\n", reg);

	reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
}

static void
exynosautov920_usb31drd_cr_write(struct exynos5_usbdrd_phy *phy_drd,
				 u16 addr, u16 data)
{
	void __iomem *reg_phy = phy_drd->reg_phy;
	u32 cnt = 0;
	u32 reg;

	/* Pre Clocking */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	reg |= PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	/*
	 * tx clks must be available prior to assertion of tx req.
	 * tx pstate p2 to p0 transition directly is not permitted.
	 * tx clk ready must be asserted synchronously on tx clk prior
	 * to internal transmit clk alignment sequence in the phy
	 * when entering from p2 to p1 to p0.
	 */
	do {
		exynosautov920_usb31drd_cr_clk(phy_drd, true);
		exynosautov920_usb31drd_cr_clk(phy_drd, false);
		cnt++;
	} while (cnt < 15);

	reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	/*
	 * tx data path is active when tx lane is in p0 state
	 * and tx data en asserted. enable cr_para_wr_en.
	 */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2);
	reg &= ~PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_DATA;
	reg |= FIELD_PREP(PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_DATA, data) |
		PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_EN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2);

	/* write addr */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR;
	reg |= FIELD_PREP(PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR, addr) |
		PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK |
		PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	/* check cr_para_ack*/
	cnt = 0;
	do {
		/*
		 * data symbols are captured by phy on rising edge of the
		 * tx_clk when tx data enabled.
		 * completion of the write cycle is acknowledged by assertion
		 * of the cr_para_ack.
		 */
		exynosautov920_usb31drd_cr_clk(phy_drd, true);
		reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
		if ((reg & PHY_CR_PARA_CON0_PHY0_CR_PARA_ACK))
			break;

		exynosautov920_usb31drd_cr_clk(phy_drd, false);

		/*
		 * wait for minimum of 10 cr_para_clk cycles after phy reset
		 * is negated, before accessing control regs to allow for
		 * internal resets.
		 */
		cnt++;
	} while (cnt < 10);

	if (cnt < 10)
		exynosautov920_usb31drd_cr_clk(phy_drd, false);
}

static void
exynosautov920_usb31drd_phy_reset(struct exynos5_usbdrd_phy *phy_drd, int val)
{
	void __iomem *reg_phy = phy_drd->reg_phy;
	u32 reg;

	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
	reg &= ~PHY_RST_CTRL_PHY_RESET_OVRD_EN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);

	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
	if (val)
		reg |= PHY_RST_CTRL_PHY_RESET;
	else
		reg &= ~PHY_RST_CTRL_PHY_RESET;

	reg |= PHY_RST_CTRL_PHY_RESET_OVRD_EN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
}

static void
exynosautov920_usb31drd_lane0_reset(struct exynos5_usbdrd_phy *phy_drd, int val)
{
	void __iomem *reg_phy = phy_drd->reg_phy;
	u32 reg;

	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
	reg |= PHY_RST_CTRL_PIPE_LANE0_RESET_N_OVRD_EN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);

	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
	if (val)
		reg &= ~PHY_RST_CTRL_PIPE_LANE0_RESET_N;
	else
		reg |= PHY_RST_CTRL_PIPE_LANE0_RESET_N;

	reg &= ~PHY_RST_CTRL_PIPE_LANE0_RESET_N_OVRD_EN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
}

static int
exynosautov920_usb31drd_pipe3_init(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *reg_phy = phy_drd->reg_phy;
	u32 reg;

	/*
	 * Phy and Pipe Lane reset assert.
	 * assert reset (phy_reset = 1).
	 * The lane-ack outputs are asserted during reset (tx_ack = rx_ack = 1)
	 */
	exynosautov920_usb31drd_phy_reset(phy_drd, 1);
	exynosautov920_usb31drd_lane0_reset(phy_drd, 1);

	/*
	 * ANA Power En, PCS & PMA PWR Stable Set
	 * ramp-up power suppiles
	 */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);
	reg |= PHY_CONFIG0_PHY0_ANA_PWR_EN | PHY_CONFIG0_PHY0_PCS_PWR_STABLE |
		PHY_CONFIG0_PHY0_PMA_PWR_STABLE;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);

	fsleep(10);

	/*
	 * phy is not functional in test_powerdown mode, test_powerdown to be
	 * de-asserted for normal operation
	 */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG7);
	reg &= ~PHY_CONFIG7_PHY_TEST_POWERDOWN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG7);

	/*
	 * phy reset signal be asserted for minimum 10us after power
	 * supplies are ramped-up
	 */
	fsleep(10);

	/*
	 * Phy and Pipe Lane reset assert de-assert
	 */
	exynosautov920_usb31drd_phy_reset(phy_drd, 0);
	exynosautov920_usb31drd_lane0_reset(phy_drd, 0);

	/* Pipe_rx0_sris_mode_en  = 1 */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG4);
	reg |= PHY_CONFIG4_PIPE_RX0_SRIS_MODE_EN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG4);

	/*
	 * wait for lane ack outputs to de-assert (tx_ack = rx_ack = 0)
	 * Exit from the reset state is indicated by de-assertion of *_ack
	 */
	exynosautov920_usb31drd_port_phy_ready(phy_drd);

	/* override values for level settings */
	exynosautov920_usb31drd_cr_write(phy_drd, 0x22, 0x00F5);

	return 0;
}

static void
exynosautov920_usb31drd_ssphy_disable(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *reg_phy = phy_drd->reg_phy;
	u32 reg;

	/* 1. Assert reset (phy_reset = 1) */
	exynosautov920_usb31drd_lane0_reset(phy_drd, 1);
	exynosautov920_usb31drd_phy_reset(phy_drd, 1);

	/* phy test power down */
	reg = readl(reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG7);
	reg |= PHY_CONFIG7_PHY_TEST_POWERDOWN;
	writel(reg, reg_phy + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG7);
}

static int
exynosautov920_usbdrd_utmi_init(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *reg_phy = phy_drd->reg_phy;
	u32 reg;

	/*
	 * Disable HWACG (hardware auto clock gating control). This
	 * forces QACTIVE signal in Q-Channel interface to HIGH level,
	 * to make sure the PHY clock is not gated by the hardware.
	 */
	reg = readl(reg_phy + EXYNOS850_DRD_LINKCTRL);
	reg |= LINKCTRL_FORCE_QACT;
	writel(reg, reg_phy + EXYNOS850_DRD_LINKCTRL);

	/* De-assert link reset */
	reg = readl(reg_phy + EXYNOS2200_DRD_CLKRST);
	reg &= ~CLKRST_LINK_SW_RST;
	writel(reg, reg_phy + EXYNOS2200_DRD_CLKRST);

	/* Set PHY POR High */
	reg = readl(reg_phy + EXYNOSAUTOV920_DRD_HSP_CLKRST);
	reg |= HSPCLKRST_PHY20_SW_POR | HSPCLKRST_PHY20_SW_POR_SEL;
	writel(reg, reg_phy + EXYNOSAUTOV920_DRD_HSP_CLKRST);

	/* Enable UTMI+ */
	reg = readl(reg_phy + EXYNOS2200_DRD_UTMI);
	reg &= ~(UTMICTL_FORCE_UTMI_SUSPEND | UTMICTL_FORCE_UTMI_SLEEP |
		UTMICTL_FORCE_DPPULLDOWN | UTMICTL_FORCE_DMPULLDOWN);
	writel(reg, reg_phy + EXYNOS2200_DRD_UTMI);

	/* set phy clock & control HS phy */
	reg = readl(reg_phy + EXYNOSAUTOV920_DRD_HSPCTL);
	reg |= HSPCTRL_EN_UTMISUSPEND | HSPCTRL_COMMONONN;
	writel(reg, reg_phy + EXYNOSAUTOV920_DRD_HSPCTL);

	fsleep(100);

	/* Set VBUS Valid and DP-Pull up control by VBUS pad usage */
	reg = readl(reg_phy + EXYNOS850_DRD_LINKCTRL);
	reg |= FIELD_PREP_CONST(LINKCTRL_BUS_FILTER_BYPASS, 0xf);
	writel(reg, reg_phy + EXYNOS850_DRD_LINKCTRL);

	reg = readl(reg_phy + EXYNOS2200_DRD_UTMI);
	reg |= EXYNOS2200_UTMI_FORCE_VBUSVALID | EXYNOS2200_UTMI_FORCE_BVALID;
	writel(reg, reg_phy + EXYNOS2200_DRD_UTMI);

	reg = readl(reg_phy + EXYNOSAUTOV920_DRD_HSPCTL);
	reg |= HSPCTRL_VBUSVLDEXTSEL | HSPCTRL_VBUSVLDEXT;
	writel(reg, reg_phy + EXYNOSAUTOV920_DRD_HSPCTL);

	/* Setting FSEL for refference clock */
	reg = readl(reg_phy + EXYNOSAUTOV920_DRD_HSPPLLTUNE);
	reg &= ~HSPPLLTUNE_FSEL;

	switch (phy_drd->extrefclk) {
	case EXYNOS5_FSEL_50MHZ:
		reg |= FIELD_PREP(HSPPLLTUNE_FSEL, 7);
		break;
	case EXYNOS5_FSEL_26MHZ:
		reg |= FIELD_PREP(HSPPLLTUNE_FSEL, 6);
		break;
	case EXYNOS5_FSEL_24MHZ:
		reg |= FIELD_PREP(HSPPLLTUNE_FSEL, 2);
		break;
	case EXYNOS5_FSEL_20MHZ:
		reg |= FIELD_PREP(HSPPLLTUNE_FSEL, 1);
		break;
	case EXYNOS5_FSEL_19MHZ2:
		reg |= FIELD_PREP(HSPPLLTUNE_FSEL, 0);
		break;
	default:
		dev_warn(phy_drd->dev, "unsupported ref clk: %#.2x\n",
			 phy_drd->extrefclk);
		break;
	}
	writel(reg, reg_phy + EXYNOSAUTOV920_DRD_HSPPLLTUNE);

	/* Enable PHY Power Mode */
	reg = readl(reg_phy + EXYNOSAUTOV920_DRD_HSP_TEST);
	reg &= ~HSP_TEST_SIDDQ;
	writel(reg, reg_phy + EXYNOSAUTOV920_DRD_HSP_TEST);

	/* before POR low, 10us delay is needed to Finish PHY reset */
	fsleep(10);

	/* Set PHY POR Low */
	reg = readl(reg_phy + EXYNOSAUTOV920_DRD_HSP_CLKRST);
	reg |= HSPCLKRST_PHY20_SW_POR_SEL;
	reg &= ~(HSPCLKRST_PHY20_SW_POR | HSPCLKRST_PHY20_SW_PORTRESET);
	writel(reg, reg_phy + EXYNOSAUTOV920_DRD_HSP_CLKRST);

	/* after POR low and delay 75us, PHYCLOCK is guaranteed. */
	fsleep(75);

	/* Disable forcing pipe interface */
	reg = readl(reg_phy + EXYNOS850_DRD_LINKCTRL);
	reg &= ~LINKCTRL_FORCE_PIPE_EN;
	writel(reg, reg_phy + EXYNOS850_DRD_LINKCTRL);

	/* Pclk to pipe_clk */
	reg = readl(reg_phy + EXYNOS2200_DRD_CLKRST);
	reg |= EXYNOS2200_CLKRST_LINK_PCLK_SEL;
	writel(reg, reg_phy + EXYNOS2200_DRD_CLKRST);

	return 0;
}

static void
exynosautov920_usbdrd_hsphy_disable(struct exynos5_usbdrd_phy *phy_drd)
{
	u32 reg;
	void __iomem *reg_phy = phy_drd->reg_phy;

	/* set phy clock & control HS phy */
	reg = readl(reg_phy + EXYNOS2200_DRD_UTMI);
	reg |= UTMICTL_FORCE_UTMI_SUSPEND | UTMICTL_FORCE_UTMI_SLEEP;
	reg &= ~(UTMICTL_FORCE_DPPULLDOWN | UTMICTL_FORCE_DMPULLDOWN);
	writel(reg, reg_phy + EXYNOS2200_DRD_UTMI);

	/* Disable PHY Power Mode */
	reg = readl(reg_phy + EXYNOSAUTOV920_DRD_HSP_TEST);
	reg |= HSP_TEST_SIDDQ;
	writel(reg, reg_phy + EXYNOSAUTOV920_DRD_HSP_TEST);

	/* clear force q-channel */
	reg = readl(reg_phy + EXYNOS850_DRD_LINKCTRL);
	reg &= ~LINKCTRL_FORCE_QACT;
	writel(reg, reg_phy + EXYNOS850_DRD_LINKCTRL);

	/* link sw reset is need for USB_DP/DM high-z in host mode */
	reg = readl(reg_phy + EXYNOS2200_DRD_CLKRST);
	reg |= CLKRST_LINK_SW_RST;
	writel(reg, reg_phy + EXYNOS2200_DRD_CLKRST);
	fsleep(10);
	reg &= ~CLKRST_LINK_SW_RST;
	writel(reg, reg_phy + EXYNOS2200_DRD_CLKRST);
}

static int exynosautov920_usbdrd_phy_init(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/* Bypass PHY isol */
	inst->phy_cfg->phy_isol(inst, false);

	/* UTMI or PIPE3 specific init */
	ret = inst->phy_cfg->phy_init(phy_drd);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return ret;
}

static int exynosautov920_usbdrd_phy_exit(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	exynos850_usbdrd_phy_exit(phy);

	/* enable PHY isol */
	inst->phy_cfg->phy_isol(inst, true);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static int exynosautov920_usbdrd_combo_phy_exit(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret = 0;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	if (inst->phy_cfg->id == EXYNOS5_DRDPHY_UTMI)
		exynosautov920_usbdrd_hsphy_disable(phy_drd);
	else if (inst->phy_cfg->id == EXYNOS5_DRDPHY_PIPE3)
		exynosautov920_usb31drd_ssphy_disable(phy_drd);

	/* enable PHY isol */
	inst->phy_cfg->phy_isol(inst, true);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static int exynosautov920_usbdrd_phy_power_on(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	dev_dbg(phy_drd->dev, "Request to power_on usbdrd_phy phy\n");

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_core_clks,
				      phy_drd->core_clks);
	if (ret)
		return ret;

	/* Enable supply */
	ret = regulator_bulk_enable(phy_drd->drv_data->n_regulators,
				    phy_drd->regulators);
	if (ret) {
		dev_err(phy_drd->dev, "Failed to enable PHY regulator(s)\n");
		goto fail_supply;
	}

	return 0;

fail_supply:
	clk_bulk_disable_unprepare(phy_drd->drv_data->n_core_clks,
				   phy_drd->core_clks);

	return ret;
}

static int exynosautov920_usbdrd_phy_power_off(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	dev_dbg(phy_drd->dev, "Request to power_off usbdrd_phy phy\n");

	/* Disable supply */
	regulator_bulk_disable(phy_drd->drv_data->n_regulators,
			       phy_drd->regulators);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_core_clks,
				   phy_drd->core_clks);

	return 0;
}

static const char * const exynosautov920_usb30_regulators[] = {
	"dvdd", "vdd18",
};

static const char * const exynosautov920_usb20_regulators[] = {
	"dvdd", "vdd18", "vdd33",
};

static const struct
exynos5_usbdrd_phy_config usb31drd_phy_cfg_exynosautov920[] = {
	{
		.id		= EXYNOS5_DRDPHY_PIPE3,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynosautov920_usb31drd_pipe3_init,
	},
};

static const struct phy_ops exynosautov920_usb31drd_combo_ssphy_ops = {
	.init		= exynosautov920_usbdrd_phy_init,
	.exit		= exynosautov920_usbdrd_combo_phy_exit,
	.power_on	= exynosautov920_usbdrd_phy_power_on,
	.power_off	= exynosautov920_usbdrd_phy_power_off,
	.owner		= THIS_MODULE,
};

static const
struct exynos5_usbdrd_phy_drvdata exynosautov920_usb31drd_combo_ssphy = {
	.phy_cfg		= usb31drd_phy_cfg_exynosautov920,
	.n_phy_cfg		= ARRAY_SIZE(usb31drd_phy_cfg_exynosautov920),
	.phy_ops		= &exynosautov920_usb31drd_combo_ssphy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOSAUTOV920_PHY_CTRL_USB31,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynosautov920_usb30_regulators,
	.n_regulators		= ARRAY_SIZE(exynosautov920_usb30_regulators),
};

static const struct phy_ops exynosautov920_usbdrd_combo_hsphy_ops = {
	.init		= exynosautov920_usbdrd_phy_init,
	.exit		= exynosautov920_usbdrd_combo_phy_exit,
	.power_on	= exynosautov920_usbdrd_phy_power_on,
	.power_off	= exynosautov920_usbdrd_phy_power_off,
	.owner		= THIS_MODULE,
};

static const struct
exynos5_usbdrd_phy_config usbdrd_hsphy_cfg_exynosautov920[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynosautov920_usbdrd_utmi_init,
	},
};

static const
struct exynos5_usbdrd_phy_drvdata exynosautov920_usbdrd_combo_hsphy = {
	.phy_cfg		= usbdrd_hsphy_cfg_exynosautov920,
	.n_phy_cfg		= ARRAY_SIZE(usbdrd_hsphy_cfg_exynosautov920),
	.phy_ops		= &exynosautov920_usbdrd_combo_hsphy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOSAUTOV920_PHY_CTRL_USB20,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynosautov920_usb20_regulators,
	.n_regulators		= ARRAY_SIZE(exynosautov920_usb20_regulators),
};

static const struct phy_ops exynosautov920_usbdrd_phy_ops = {
	.init		= exynosautov920_usbdrd_phy_init,
	.exit		= exynosautov920_usbdrd_phy_exit,
	.power_on       = exynosautov920_usbdrd_phy_power_on,
	.power_off      = exynosautov920_usbdrd_phy_power_off,
	.owner		= THIS_MODULE,
};

static const struct exynos5_usbdrd_phy_config phy_cfg_exynosautov920[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos850_usbdrd_utmi_init,
	},
};

static const struct exynos5_usbdrd_phy_drvdata exynosautov920_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynosautov920,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynosautov920),
	.phy_ops		= &exynosautov920_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy	= EXYNOSAUTOV920_PHY_CTRL_USB20,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names	= exynosautov920_usb20_regulators,
	.n_regulators		= ARRAY_SIZE(exynosautov920_usb20_regulators),
};

static const struct exynos5_usbdrd_phy_config phy_cfg_gs101[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos850_usbdrd_utmi_init,
	},
	{
		.id		= EXYNOS5_DRDPHY_PIPE3,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos5_usbdrd_gs101_pipe3_init,
	},
};

static const struct exynos5_usbdrd_phy_tuning gs101_tunes_utmi_postinit[] = {
	PHY_TUNING_ENTRY_PHY(EXYNOS850_DRD_HSPPARACON,
			     (HSPPARACON_TXVREF | HSPPARACON_TXRES |
			      HSPPARACON_TXPREEMPAMP | HSPPARACON_SQRX |
			      HSPPARACON_COMPDIS),
			     (FIELD_PREP_CONST(HSPPARACON_TXVREF, 6) |
			      FIELD_PREP_CONST(HSPPARACON_TXRES, 1) |
			      FIELD_PREP_CONST(HSPPARACON_TXPREEMPAMP, 3) |
			      FIELD_PREP_CONST(HSPPARACON_SQRX, 5) |
			      FIELD_PREP_CONST(HSPPARACON_COMPDIS, 7))),
	PHY_TUNING_ENTRY_LAST
};

static const struct exynos5_usbdrd_phy_tuning gs101_tunes_pipe3_preinit[] = {
	/* preinit */
	/* CDR data mode exit GEN1 ON / GEN2 OFF */
	PHY_TUNING_ENTRY_PMA(0x0c8c, -1, 0xff),
	PHY_TUNING_ENTRY_PMA(0x1c8c, -1, 0xff),
	PHY_TUNING_ENTRY_PMA(0x0c9c, -1, 0x7d),
	PHY_TUNING_ENTRY_PMA(0x1c9c, -1, 0x7d),
	/* improve EDS distribution */
	PHY_TUNING_ENTRY_PMA(0x0e7c, -1, 0x06),
	PHY_TUNING_ENTRY_PMA(0x09e0, -1, 0x00),
	PHY_TUNING_ENTRY_PMA(0x09e4, -1, 0x36),
	PHY_TUNING_ENTRY_PMA(0x1e7c, -1, 0x06),
	PHY_TUNING_ENTRY_PMA(0x19e0, -1, 0x00),
	PHY_TUNING_ENTRY_PMA(0x19e4, -1, 0x36),
	/* fix bootloader bug */
	PHY_TUNING_ENTRY_PMA(0x1e90, -1, 0x02),
	PHY_TUNING_ENTRY_PMA(0x1e94, -1, 0x0b),
	/* improve LVCC */
	PHY_TUNING_ENTRY_PMA(0x08f0, -1, 0x30),
	PHY_TUNING_ENTRY_PMA(0x18f0, -1, 0x30),
	/* LFPS RX VIH shmoo hole */
	PHY_TUNING_ENTRY_PMA(0x0a08, -1, 0x0c),
	PHY_TUNING_ENTRY_PMA(0x1a08, -1, 0x0c),
	/* remove unrelated option for v4 phy */
	PHY_TUNING_ENTRY_PMA(0x0a0c, -1, 0x05),
	PHY_TUNING_ENTRY_PMA(0x1a0c, -1, 0x05),
	/* improve Gen2 LVCC */
	PHY_TUNING_ENTRY_PMA(0x00f8, -1, 0x1c),
	PHY_TUNING_ENTRY_PMA(0x00fc, -1, 0x54),
	/* Change Vth of RCV_DET because of TD 7.40 Polling Retry Test */
	PHY_TUNING_ENTRY_PMA(0x104c, -1, 0x07),
	PHY_TUNING_ENTRY_PMA(0x204c, -1, 0x07),
	/* reduce Ux Exit time, assuming 26MHz clock */
	/* Gen1 */
	PHY_TUNING_ENTRY_PMA(0x0ca8, -1, 0x00),
	PHY_TUNING_ENTRY_PMA(0x0cac, -1, 0x04),
	PHY_TUNING_ENTRY_PMA(0x1ca8, -1, 0x00),
	PHY_TUNING_ENTRY_PMA(0x1cac, -1, 0x04),
	/* Gen2 */
	PHY_TUNING_ENTRY_PMA(0x0cb8, -1, 0x00),
	PHY_TUNING_ENTRY_PMA(0x0cbc, -1, 0x04),
	PHY_TUNING_ENTRY_PMA(0x1cb8, -1, 0x00),
	PHY_TUNING_ENTRY_PMA(0x1cbc, -1, 0x04),
	/* RX impedance setting */
	PHY_TUNING_ENTRY_PMA(0x0bb0, 0x03, 0x01),
	PHY_TUNING_ENTRY_PMA(0x0bb4, 0xf0, 0xa0),
	PHY_TUNING_ENTRY_PMA(0x1bb0, 0x03, 0x01),
	PHY_TUNING_ENTRY_PMA(0x1bb4, 0xf0, 0xa0),

	PHY_TUNING_ENTRY_LAST
};

static const struct exynos5_usbdrd_phy_tuning gs101_tunes_pipe3_init[] = {
	/* init */
	/* abnormal common pattern mask */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_BACK_END_MODE_VEC,
			     BACK_END_MODE_VEC_DISABLE_DATA_MASK, 0),
	/* de-serializer enabled when U2 */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_OUT_VEC_2, PCS_OUT_VEC_B4_DYNAMIC,
			     PCS_OUT_VEC_B4_SEL_OUT),
	/* TX Keeper Disable, Squelch on when U3 */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_OUT_VEC_3, PCS_OUT_VEC_B7_DYNAMIC,
			     PCS_OUT_VEC_B7_SEL_OUT | PCS_OUT_VEC_B2_SEL_OUT),
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_NS_VEC_PS1_N1, -1,
			     (FIELD_PREP_CONST(NS_VEC_NS_REQ, 5) |
			      NS_VEC_ENABLE_TIMER |
			      FIELD_PREP_CONST(NS_VEC_SEL_TIMEOUT, 3))),
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_NS_VEC_PS2_N0, -1,
			     (FIELD_PREP_CONST(NS_VEC_NS_REQ, 1) |
			      NS_VEC_ENABLE_TIMER |
			      FIELD_PREP_CONST(NS_VEC_SEL_TIMEOUT, 3) |
			      FIELD_PREP_CONST(NS_VEC_COND_MASK, 2) |
			      FIELD_PREP_CONST(NS_VEC_EXP_COND, 2))),
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_NS_VEC_PS3_N0, -1,
			     (FIELD_PREP_CONST(NS_VEC_NS_REQ, 1) |
			      NS_VEC_ENABLE_TIMER |
			      FIELD_PREP_CONST(NS_VEC_SEL_TIMEOUT, 3) |
			      FIELD_PREP_CONST(NS_VEC_COND_MASK, 7) |
			      FIELD_PREP_CONST(NS_VEC_EXP_COND, 7))),
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_TIMEOUT_0, -1, 112),
	/* Block Aligner Type B */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_RX_CONTROL, 0,
			     RX_CONTROL_EN_BLOCK_ALIGNER_TYPE_B),
	/* Block align at TS1/TS2 for Gen2 stability (Gen2 only) */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_RX_CONTROL_DEBUG,
		RX_CONTROL_DEBUG_NUM_COM_FOUND,
		(RX_CONTROL_DEBUG_EN_TS_CHECK |
		 /*
		  * increase pcs ts1 adding packet-cnt 1 --> 4
		  * lnx_rx_valid_rstn_delay_rise_sp/ssp :
		  * 19.6us(0x200) -> 15.3us(0x4)
		  */
		 FIELD_PREP_CONST(RX_CONTROL_DEBUG_NUM_COM_FOUND, 4))),
	/* Gen1 Tx DRIVER pre-shoot, de-emphasis, level ctrl */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_HS_TX_COEF_MAP_0,
		(HS_TX_COEF_MAP_0_SSTX_DEEMP | HS_TX_COEF_MAP_0_SSTX_LEVEL |
		 HS_TX_COEF_MAP_0_SSTX_PRE_SHOOT),
		(FIELD_PREP_CONST(HS_TX_COEF_MAP_0_SSTX_DEEMP, 8) |
		 FIELD_PREP_CONST(HS_TX_COEF_MAP_0_SSTX_LEVEL, 0xb) |
		 FIELD_PREP_CONST(HS_TX_COEF_MAP_0_SSTX_PRE_SHOOT, 0))),
	/* Gen2 Tx DRIVER level ctrl */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_LOCAL_COEF,
		LOCAL_COEF_PMA_CENTER_COEF,
		FIELD_PREP_CONST(LOCAL_COEF_PMA_CENTER_COEF, 0xb)),
	/* Gen2 U1 exit LFPS duration : 900ns ~ 1.2us */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_TIMEOUT_3, -1, 4096),
	/* set skp_remove_th 0x2 -> 0x7 for avoiding retry problem. */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_EBUF_PARAM,
		EBUF_PARAM_SKP_REMOVE_TH_EMPTY_MODE,
		FIELD_PREP_CONST(EBUF_PARAM_SKP_REMOVE_TH_EMPTY_MODE, 0x7)),

	PHY_TUNING_ENTRY_LAST
};

static const struct exynos5_usbdrd_phy_tuning gs101_tunes_pipe3_postlock[] = {
	/* Squelch off when U3 */
	PHY_TUNING_ENTRY_PCS(EXYNOS9_PCS_OUT_VEC_3, PCS_OUT_VEC_B2_SEL_OUT, 0),

	PHY_TUNING_ENTRY_LAST
};

static const struct exynos5_usbdrd_phy_tuning *gs101_tunes[PTS_MAX] = {
	[PTS_UTMI_POSTINIT] = gs101_tunes_utmi_postinit,
	[PTS_PIPE3_PREINIT] = gs101_tunes_pipe3_preinit,
	[PTS_PIPE3_INIT] = gs101_tunes_pipe3_init,
	[PTS_PIPE3_POSTLOCK] = gs101_tunes_pipe3_postlock,
};

static const char * const gs101_clk_names[] = {
	"phy", "ctrl_aclk", "ctrl_pclk", "scl_pclk",
};

static const char * const gs101_regulator_names[] = {
	"pll",
	"dvdd-usb20", "vddh-usb20", "vdd33-usb20",
	"vdda-usbdp", "vddh-usbdp",
};

static const struct exynos5_usbdrd_phy_drvdata gs101_usbd31rd_phy = {
	.phy_cfg			= phy_cfg_gs101,
	.n_phy_cfg			= ARRAY_SIZE(phy_cfg_gs101),
	.phy_tunes			= gs101_tunes,
	.phy_ops			= &gs101_usbdrd_phy_ops,
	.pmu_offset_usbdrd0_phy		= GS101_PHY_CTRL_USB20,
	.pmu_offset_usbdrd0_phy_ss	= GS101_PHY_CTRL_USBDP,
	.clk_names			= gs101_clk_names,
	.n_clks				= ARRAY_SIZE(gs101_clk_names),
	.core_clk_names			= exynos5_core_clk_names,
	.n_core_clks			= ARRAY_SIZE(exynos5_core_clk_names),
	.regulator_names		= gs101_regulator_names,
	.n_regulators			= ARRAY_SIZE(gs101_regulator_names),
};

/*
 * Google Tensor (gs301/gs401) SuperSpeed (pipe3) bring-up for the Synopsys
 * USB-DP combo PHY. Ported from the downstream phy-exynos-snps-usbdp.c
 * (phy_exynos_snps_usbdp_phy_enable) so the calibration matches bit-for-bit.
 *
 * Register banks:
 *   reg_pma  -> SNPS USB-DP PHY controller / CR-para indirect access (0x11130000)
 *   reg_tca  -> Type-C Aggregator (0x11140000)
 *   reg_link -> USB31DRD link CSRs, Gen2 Tx de-emphasis (0x11210000)
 *
 * gs301 boots the PHY in RAM mode (sub_phy_version 0x801 -> ver minor 1), so
 * after de-asserting reset we load the firmware patch into SRAM via the
 * CR-para port, then run the documented RX-cal / per-lane termination tuning.
 * The Type-C orientation is whatever the connector last reported; with no
 * cable attached at probe that is normal, and gs301_ss_apply_flip() revisits
 * it on every mux change.
 *
 * The whole sequence is non-fatal: every wait loop is bounded and any failure
 * just logs and returns, so a dead SS PHY can never hang the combo phy_init()
 * (dwc3 still gets its HS UDC). See gs301_usbdrd_pipe3_init().
 */
/*
 * Which SS lane pair the cable put USB on: 0/1 for a normal cable, 2/3 for a
 * flipped one. The PMA lane mux, the CR-para window onto the lane registers
 * and the TCA's own flip all have to agree on it, and the vendor driver keys
 * all three off this one polarity (its used_phy_port).
 */
static u16 gs301_ss_crreg_lane_tx(const struct exynos5_usbdrd_phy *phy_drd,
				 u16 reg)
{
	return reg + (gs301_ss_phy_flipped(phy_drd) ? 0x0300 : 0x0000);
}

static u16 gs301_ss_crreg_lane_rx(const struct exynos5_usbdrd_phy *phy_drd,
				 u16 reg)
{
	return reg + (gs301_ss_phy_flipped(phy_drd) ? 0x0200 : 0x0100);
}

/*
 * CR-para clock toggle. Unlike exynosautov920_usb31drd_cr_clk() (which drives
 * the CR-para block in reg_phy), the gs301 combo PHY's CR-para block lives in
 * reg_pma, so this drives reg_pma directly to stay consistent with the other
 * gs301_ss_cr_* helpers below.
 */
static void gs301_ss_cr_clk(struct exynos5_usbdrd_phy *phy_drd, bool high)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	if (high)
		reg |= PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;
	else
		reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	/*
	 * The CR-para port is a bit-banged serial bus into the PHY's internal
	 * register space; its FSM samples on each clock edge. Without a settle
	 * delay the toggles run far faster than the PHY can sample on a fast
	 * SoC, so calibration writes (RX-cal, RTUNE, term/iBoost, the SRAM
	 * firmware patch) land corrupted and SS RxEQ training never converges.
	 * Match the ~1us/edge timing the bring-up reference uses.
	 */
	udelay(1);
}

static void gs301_ss_cr_port_clear(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;
	int cnt = 100;

	writel(0x0, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1);
	writel(0x0, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2);

	reg = PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	/* Wait for ACK to clear, but never spin forever on a dead PHY. */
	do {
		gs301_ss_cr_clk(phy_drd, true);
		gs301_ss_cr_clk(phy_drd, false);
		reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	} while ((reg & PHY_CR_PARA_CON0_PHY0_CR_PARA_ACK) && --cnt);

	reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
}

static void gs301_ss_cr_write(struct exynos5_usbdrd_phy *phy_drd, u16 addr,
			     u16 data, bool skip_ack)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg, clk_cycle = 0;

	gs301_ss_cr_port_clear(phy_drd);

	/* write addr */
	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR;
	reg |= FIELD_PREP(PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR, addr) |
	       PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	gs301_ss_cr_clk(phy_drd, false);

	/* set write data + wr_en */
	reg = FIELD_PREP(PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_DATA, data) |
	      PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_EN;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2);

	gs301_ss_cr_clk(phy_drd, true);
	gs301_ss_cr_clk(phy_drd, false);

	reg &= ~PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_EN;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2);

	/* wait for ack (bounded) */
	do {
		gs301_ss_cr_clk(phy_drd, true);
		reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
		if (reg & PHY_CR_PARA_CON0_PHY0_CR_PARA_ACK)
			break;
		gs301_ss_cr_clk(phy_drd, false);
		clk_cycle++;
		if (skip_ack)
			break;
	} while (clk_cycle < 10);

	if (!skip_ack && clk_cycle == 10)
		dev_warn(phy_drd->dev, "SS CR write to 0x%04x failed\n", addr);
	else
		gs301_ss_cr_clk(phy_drd, false);
}

static u16 gs301_ss_cr_read(struct exynos5_usbdrd_phy *phy_drd, u16 addr)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg, clk_cycle = 0;

	gs301_ss_cr_port_clear(phy_drd);

	/* write addr + rd_en */
	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	reg &= ~PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR;
	reg |= FIELD_PREP(PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR, addr) |
	       PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	writel(PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_EN,
	       base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1);

	gs301_ss_cr_clk(phy_drd, false);
	gs301_ss_cr_clk(phy_drd, true);

	writel(0x0, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1);
	gs301_ss_cr_clk(phy_drd, false);

	do {
		gs301_ss_cr_clk(phy_drd, true);
		reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
		if (reg & PHY_CR_PARA_CON0_PHY0_CR_PARA_ACK)
			break;
		gs301_ss_cr_clk(phy_drd, false);
		clk_cycle++;
	} while (clk_cycle < 10);

	if (clk_cycle == 10) {
		dev_warn(phy_drd->dev, "SS CR read from 0x%04x failed\n", addr);
		return 0xffff;
	}

	gs301_ss_cr_clk(phy_drd, false);
	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1);

	return FIELD_GET(PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_DATA, reg);
}

static void gs301_ss_phy_reset(struct exynos5_usbdrd_phy *phy_drd, int val)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
	if (val)
		reg |= PHY_RST_CTRL_PHY_RESET;
	else
		reg &= ~PHY_RST_CTRL_PHY_RESET;
	reg |= PHY_RST_CTRL_PHY_RESET_OVRD_EN;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
}

static void gs301_ss_lane0_reset(struct exynos5_usbdrd_phy *phy_drd, int val)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
	if (val) {
		reg &= ~PHY_RST_CTRL_PIPE_LANE0_RESET_N;
		reg |= PHY_RST_CTRL_PIPE_LANE0_RESET_N_OVRD_EN;
	} else {
		reg |= PHY_RST_CTRL_PIPE_LANE0_RESET_N;
		reg &= ~PHY_RST_CTRL_PIPE_LANE0_RESET_N_OVRD_EN;
	}
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL);
}

static void gs301_ss_config_mplla(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);
	reg |= GS301_USBDP_PHY_CONFIG0_SS_MPLLA_SSC_EN;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);

	reg = readl(base + GS301_USBDP_PHY_DP_CONFIG12);
	reg &= ~GS301_USBDP_PHY_DP_CONFIG12_TX_MPLL_EN;
	writel(reg, base + GS301_USBDP_PHY_DP_CONFIG12);
}

static void gs301_ss_dptx_reset(struct exynos5_usbdrd_phy *phy_drd, int val)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	reg = readl(base + GS301_USBDP_PHY_DP_CONFIG13);
	reg |= GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE;
	reg &= ~GS301_USBDP_PHY_DP_CONFIG13_TX_RESET;
	reg |= FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG13_TX_RESET, val ? 0xf : 0x0);
	writel(reg, base + GS301_USBDP_PHY_DP_CONFIG13);
}

/*
 * Answer the TCA's DPALT_DISABLE request. The TCA asks the DP side to let go of
 * the lanes and will not complete a mux switch until something acknowledges;
 * the controller does not, so the ack is ours to drive. Asserted whenever the
 * DP lanes are parked, released once DP has taken them.
 */
static void gs301_ss_dpalt_disable_ack(struct exynos5_usbdrd_phy *phy_drd,
				      bool assert)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	reg = readl(base + GS301_USBDP_PHY_DP_CONFIG19);
	if (assert)
		reg |= GS301_USBDP_PHY_DP_CONFIG19_DPALT_DIS_ACK;
	else
		reg &= ~GS301_USBDP_PHY_DP_CONFIG19_DPALT_DIS_ACK;
	writel(reg, base + GS301_USBDP_PHY_DP_CONFIG19);
}

static void gs301_ss_phy_initiate(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	/*
	 * Power up the PHY to match the stock kernel's working register state
	 * (read back from a live device):
	 *   CONFIG0: analog power enable + analog power stable (bits 1,2)
	 *   CONFIG2: UPCS/PCS/PMA power enables (bits 16-19), test_powerdown=0
	 * The PCS/PMA power enables live in CONFIG2, not CONFIG0 -- without them
	 * the PCS never boots and SRAM init never completes.
	 */
	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);
	reg |= GS301_USBDP_PHY_CONFIG0_ANA_PWR_EN |
	       GS301_USBDP_PHY_CONFIG0_ANA_PWR_STABLE;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);

	fsleep(10);

	/* enable PCS/PMA power, de-assert phy test power down */
	reg = readl(base + GS301_USBDP_PHY_CONFIG2);
	reg |= GS301_USBDP_PHY_CONFIG2_UPCS_PWR_STABLE |
	       GS301_USBDP_PHY_CONFIG2_UPCS_PWR_EN |
	       GS301_USBDP_PHY_CONFIG2_PCS_PWR_EN |
	       GS301_USBDP_PHY_CONFIG2_PMA_PWR_EN;
	reg &= ~GS301_USBDP_PHY_CONFIG2_TEST_POWERDOWN;
	writel(reg, base + GS301_USBDP_PHY_CONFIG2);

	/* cr_para_sel = cr_para_clk */
	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);
	reg |= PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	/* RAM boot mode: clear ext_ld_done and sram_bypass */
	reg = readl(base + GS301_USBDP_PHY_SRAM_CON);
	reg &= ~(GS301_USBDP_PHY_SRAM_EXT_LD_DONE | GS301_USBDP_PHY_SRAM_BYPASS);
	writel(reg, base + GS301_USBDP_PHY_SRAM_CON);

	/* allow REXT calibration to settle */
	udelay(10);

	/* lane flip per Type-C orientation */
	gs301_ss_apply_flip(phy_drd);
}

static int gs301_ss_wait_fw_update_done(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *base = phy_drd->reg_pma;
	int retries = 10000;

	do {
		int i;

		for (i = 0; i < 10; i++) {
			gs301_ss_cr_clk(phy_drd, true);
			gs301_ss_cr_clk(phy_drd, false);
		}
		if (readl(base + GS301_USBDP_PHY_SRAM_CON) &
		    GS301_USBDP_PHY_SRAM_INIT_DONE)
			return 0;
		udelay(1);
	} while (--retries);

	dev_warn(phy_drd->dev, "SS PHY SRAM init not done\n");
	return -ETIMEDOUT;
}

static void gs301_ss_update_fw_to_sram(struct exynos5_usbdrd_phy *phy_drd)
{
	/*
	 * gs301/gs401: sub_phy_version 0x801 -> EXYNOS_USBCON_VER_MINOR == 1,
	 * which loads the single-entry cp_int_ref_x2 patch with the ack check
	 * skipped (downstream update_fw_to_sram, minor == 1 branch).
	 */
	gs301_ss_cr_write(phy_drd, 0x005c, 0xc0c4, true);
}

static void gs301_ss_sram_ext_ld_done(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;
	int retries = 1000;

	gs301_ss_cr_clk(phy_drd, true);
	reg = readl(base + GS301_USBDP_PHY_SRAM_CON);
	reg |= GS301_USBDP_PHY_SRAM_EXT_LD_DONE;
	writel(reg, base + GS301_USBDP_PHY_SRAM_CON);
	gs301_ss_cr_clk(phy_drd, false);

	/* Wait for init_done, bounded so a dead PHY cannot hang the probe. */
	do {
		int i;

		for (i = 0; i < 8; i++) {
			gs301_ss_cr_clk(phy_drd, true);
			gs301_ss_cr_clk(phy_drd, false);
		}
		reg = readl(base + GS301_USBDP_PHY_SRAM_CON);
	} while (!(reg & GS301_USBDP_PHY_SRAM_INIT_DONE) && --retries);
}

/*
 * System-configuration mode: software drives the crossbar's typec_conn_mode
 * directly, with the typec_disable pulse the vendor's nc2usb path uses, so no
 * controller handshake is needed. The DP-only mux needs the controller to give
 * the SS lanes up in controller-synced mode, and on this integration the ack
 * never comes, so that request was never consumed and 4-lane DP never got its
 * lanes.
 */
static void gs301_ss_tca_sysmode_set(struct exynos5_usbdrd_phy *phy_drd, int mux)
{
	void __iomem *tca = phy_drd->reg_tca;
	u32 reg;

	reg = readl(tca + GS301_USBDP_TCA_GCFG);
	reg &= ~TCA_GCFG_OP_MODE;
	writel(reg, tca + GS301_USBDP_TCA_GCFG);

	reg = readl(tca + GS301_USBDP_TCA_SYSMODE_CFG);
	reg |= TCA_SYSMODE_CFG_TYPEC_DISABLE;
	writel(reg, tca + GS301_USBDP_TCA_SYSMODE_CFG);
	udelay(1);
	reg &= ~TCA_SYSMODE_CFG_TYPEC_CONN_MODE;
	reg |= FIELD_PREP(TCA_SYSMODE_CFG_TYPEC_CONN_MODE, mux);
	writel(reg, tca + GS301_USBDP_TCA_SYSMODE_CFG);
	udelay(1);
	reg &= ~TCA_SYSMODE_CFG_TYPEC_DISABLE;
	writel(reg, tca + GS301_USBDP_TCA_SYSMODE_CFG);

	dev_dbg(phy_drd->dev, "TCA sysmode mux %d (gen_status %#.8x)\n", mux,
		readl(tca + GS301_USBDP_TCA_GEN_STATUS));
}

static int gs301_ss_tca_ctrl_sync(struct exynos5_usbdrd_phy *phy_drd, int mux,
				 int low_power_en)
{
	void __iomem *tca = phy_drd->reg_tca;
	u32 reg, sts;
	int err;

	if (phy_drd->tca_sysmode) {
		gs301_ss_tca_sysmode_set(phy_drd, mux);
		return 0;
	}

	/* Controller-synced mode: clear auto safe state */
	reg = readl(tca + GS301_USBDP_TCA_CTRLSYNCMODE_CFG0);
	reg &= ~TCA_CTRLSYNCMODE_CFG0_AUTO_SAFE_STATE;
	writel(reg, tca + GS301_USBDP_TCA_CTRLSYNCMODE_CFG0);

	/* clear pending status */
	writel(readl(tca + GS301_USBDP_TCA_INTR_STS), tca + GS301_USBDP_TCA_INTR_STS);

	/* enable ack + timeout interrupts */
	reg = readl(tca + GS301_USBDP_TCA_INTR_EN);
	reg |= TCA_INTR_EN_XA_ACK_EVT_EN | TCA_INTR_EN_XA_TIMEOUT_EVT_EN;
	writel(reg, tca + GS301_USBDP_TCA_INTR_EN);

	/* program the mux / orientation / valid */
	reg = readl(tca + GS301_USBDP_TCA_TCPC);
	reg &= ~(TCA_TCPC_MUX_CONTROL | TCA_TCPC_CONNECTOR_ORIENTATION |
		 TCA_TCPC_LOW_POWER_EN);
	reg |= FIELD_PREP(TCA_TCPC_MUX_CONTROL, mux);
	if (low_power_en)
		reg |= TCA_TCPC_LOW_POWER_EN;
	reg |= TCA_TCPC_VALID;
	writel(reg, tca + GS301_USBDP_TCA_TCPC);

	/*
	 * Wait for the hardware to consume the request, which it signals by
	 * clearing VALID.
	 *
	 * Not XA_ACK_EVT: that ack comes from the controller, and dwc3 has no
	 * TCA support, so on this integration it never arrives. The TCA's own
	 * arbiter times out instead (XA_TIMEOUT_EVT), applies the mux and drops
	 * VALID -- which is the transition that matters. Waiting on the ack
	 * only stalled every switch for the full timeout before proceeding
	 * exactly as it would have anyway.
	 */
	err = readl_poll_timeout(tca + GS301_USBDP_TCA_TCPC, reg,
				 !(reg & TCA_TCPC_VALID), 1000, 2500 * 1000);

	sts = readl(tca + GS301_USBDP_TCA_INTR_STS);
	if (err) {
		dev_warn(phy_drd->dev,
			 "TCA switch timeout, mux %d low_power %d (tcpc %#.8x sts %#.8x), falling back to system mode\n",
			 mux, low_power_en, reg, sts);
		/* drop the stale request before taking the crossbar over */
		writel(reg & ~TCA_TCPC_VALID, tca + GS301_USBDP_TCA_TCPC);
		phy_drd->tca_sysmode = true;
		gs301_ss_tca_sysmode_set(phy_drd, mux);
		err = 0;
	} else
		dev_dbg(phy_drd->dev, "TCA switch ok, mux %d low_power %d (sts %#.8x)\n",
			mux, low_power_en, sts);

	/* clear pending status, disable interrupts */
	writel(readl(tca + GS301_USBDP_TCA_INTR_STS), tca + GS301_USBDP_TCA_INTR_STS);
	reg = readl(tca + GS301_USBDP_TCA_INTR_EN);
	reg &= ~(TCA_INTR_EN_XA_ACK_EVT_EN | TCA_INTR_EN_XA_TIMEOUT_EVT_EN);
	writel(reg, tca + GS301_USBDP_TCA_INTR_EN);

	return err;
}

static void gs301_ss_tx_gen2_deemp_set(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *link = phy_drd->reg_link;
	u32 reg;

	/* Gen2 Tx pre-shoot/de-emphasis per compliance pattern */
	reg = readl(link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH);
	reg &= ~0x3ffff;
	reg |= 0x8c45;
	writel(reg, link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH);

	reg = readl(link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_1);
	reg &= ~0x3ffff;
	reg |= 0xe45;
	writel(reg, link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_1);

	reg = readl(link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_2);
	reg &= ~0x3ffff;
	reg |= 0x8d80;
	writel(reg, link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_2);

	reg = readl(link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_3);
	reg &= ~0x3ffff;
	reg |= 0xf80;
	writel(reg, link + GS301_USB31DRD_LINK_LCSR_TX_DEEMPH_3);
}

static int gs301_ss_additional_cr_reg_update(struct exynos5_usbdrd_phy *phy_drd)
{
	u16 cr_reg;
	int time_out;

	/* wait for RX calibration done (bounded) */
	for (time_out = 100; time_out > 0; time_out--) {
		cr_reg = gs301_ss_cr_read(phy_drd, gs301_ss_crreg_lane_rx(phy_drd, 0x303e));
		if (cr_reg & 0x2)
			break;
		mdelay(1);
	}
	if (time_out <= 0) {
		dev_err(phy_drd->dev, "SS PHY RX cal not done\n");
		return -ETIMEDOUT;
	}

	/* LFPS threshold control */
	cr_reg = gs301_ss_cr_read(phy_drd, gs301_ss_crreg_lane_rx(phy_drd, 0x10f0));
	cr_reg &= ~(1 << 3);
	gs301_ss_cr_write(phy_drd, gs301_ss_crreg_lane_rx(phy_drd, 0x10f0), cr_reg, false);

	/* TX VSWING_LVL = 7 (override enable bit 7) */
	cr_reg = gs301_ss_cr_read(phy_drd, 0x22);
	cr_reg &= ~(0x7 << 4);
	cr_reg |= (1 << 7) | (0x7 << 4);
	gs301_ss_cr_write(phy_drd, 0x22, cr_reg, false);

	/* TX enable iBoost / rBoost */
	cr_reg = gs301_ss_cr_read(phy_drd, gs301_ss_crreg_lane_tx(phy_drd, 0x10eb));
	cr_reg |= (1 << 3) | (0x3 << 1);
	gs301_ss_cr_write(phy_drd, gs301_ss_crreg_lane_tx(phy_drd, 0x10eb), cr_reg, false);

	/* lanes 0-3 term control: 50 -> 44 ohms */
	cr_reg = gs301_ss_cr_read(phy_drd, 0x301a);
	cr_reg &= ~(0x7 << 4);
	cr_reg |= (1 << 7) | (5 << 4);
	gs301_ss_cr_write(phy_drd, 0x301a, cr_reg, false);

	cr_reg = gs301_ss_cr_read(phy_drd, 0x311a);
	cr_reg &= ~(0x7 << 4);
	cr_reg |= (1 << 7) | (5 << 4);
	gs301_ss_cr_write(phy_drd, 0x311a, cr_reg, false);

	cr_reg = gs301_ss_cr_read(phy_drd, 0x321a);
	cr_reg &= ~(0x7 << 4);
	cr_reg |= (1 << 7) | (5 << 4);
	gs301_ss_cr_write(phy_drd, 0x321a, cr_reg, false);

	cr_reg = gs301_ss_cr_read(phy_drd, 0x331a);
	cr_reg &= ~(0x7 << 4);
	cr_reg |= (1 << 7) | (5 << 4);
	gs301_ss_cr_write(phy_drd, 0x331a, cr_reg, false);

	return 0;
}

static int gs301_usbdrd_pipe3_init(struct exynos5_usbdrd_phy *phy_drd)
{
	int i;

	/*
	 * The SS combo PHY is optional: if its reg banks were not mapped (HS-only
	 * DT without "tca"/"link"), there is nothing to bring up. The link-side
	 * dual-PHY/REXT state was already programmed by the UTMI/link path.
	 */
	if (!phy_drd->reg_pma || !phy_drd->reg_tca || !phy_drd->reg_link)
		return 0;

	phy_drd->pipe3_on = true;
	phy_drd->dp_lanes_stale = true;

	/* 1. assert resets */
	gs301_ss_lane0_reset(phy_drd, 1);
	gs301_ss_phy_reset(phy_drd, 1);

	/* 2. MPLLA config */
	gs301_ss_config_mplla(phy_drd);

	/* 3. reset DP TX lanes, initiate PHY (power/SRAM-mode/lane-flip) */
	gs301_ss_dptx_reset(phy_drd, 1);
	gs301_ss_phy_initiate(phy_drd);

	/* 4. de-assert resets */
	udelay(20);
	gs301_ss_phy_reset(phy_drd, 0);
	gs301_ss_lane0_reset(phy_drd, 0);

	/*
	 * If the PHY's internal logic never reports SRAM-init-done, the CR-para
	 * port is dead and every access below would fail (and the firmware load
	 * + tuning is meaningless). Bail out instead of hammering a dead PHY --
	 * the link-side dual-PHY/REXT state was already programmed before we got
	 * here, so HS is unaffected and the boot completes.
	 */
	if (gs301_ss_wait_fw_update_done(phy_drd)) {
		dev_warn(phy_drd->dev,
			 "SS PHY did not come up; skipping SS tuning\n");
		return 0;
	}

	/* Override vco_lowfreq_val on all rx lanes (ack check skipped) */
	gs301_ss_cr_write(phy_drd, 0x31c5, 0x8000, true);
	gs301_ss_cr_write(phy_drd, 0x32c5, 0x8000, true);

	/* SKIP_TX_RTUNE_CAL on all lanes */
	gs301_ss_cr_write(phy_drd, 0x402d, (1 << 13), true);
	gs301_ss_cr_write(phy_drd, 0x412d, (1 << 13), true);
	gs301_ss_cr_write(phy_drd, 0x422d, (1 << 13), true);
	gs301_ss_cr_write(phy_drd, 0x432d, (1 << 13), true);

	/* RTUNE TXDN/TXUP override values (N = 0..7) */
	for (i = 0; i < 8; i++) {
		gs301_ss_cr_write(phy_drd, 0x2021 + i * 3, 0x0200, true);
		gs301_ss_cr_write(phy_drd, 0x2022 + i * 3, 0x0200, true);
	}

	/* RAM mode: load firmware patch into SRAM, then signal load done */
	gs301_ss_update_fw_to_sram(phy_drd);
	gs301_ss_sram_ext_ld_done(phy_drd);

	if (gs301_ss_additional_cr_reg_update(phy_drd))
		return 0;

	gs301_ss_tx_gen2_deemp_set(phy_drd);

	/*
	 * USB owns the lanes out of reset, so ack DPALT_DISABLE before the
	 * first mux switch. Without this the TCA sits with DPALT_DISABLE set
	 * and DPALT_DISABLE_ACK clear, and every switch times out on VALID.
	 */
	gs301_ss_dpalt_disable_ack(phy_drd, true);

	/*
	 * Switch the TCA away from NC (controller-synced). USB unless the mode
	 * switch asked for something else while the controller was down and
	 * nothing could ack the handshake.
	 */
	gs301_ss_tca_ctrl_sync(phy_drd, phy_drd->tca_mux, 0);

	return 0;
}

/*
 * Undo gs301_usbdrd_pipe3_init() far enough that the block can be isolated:
 * the lanes and the PHY back into reset, the PCS powered down and the analog
 * supply released.  The vendor's phy_disable() does exactly this, and does it
 * before the PMU cuts the block off rather than after -- leaving a running
 * PHY to be isolated underneath itself is what makes the next bring-up find
 * the TCA in a state it cannot be talked out of.
 */
static void gs301_usbdrd_pipe3_exit(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	if (!base || !phy_drd->reg_tca)
		return;

	phy_drd->pipe3_on = false;

	gs301_ss_lane0_reset(phy_drd, 1);
	gs301_ss_phy_reset(phy_drd, 1);

	reg = readl(base + GS301_USBDP_PHY_CONFIG2);
	reg |= GS301_USBDP_PHY_CONFIG2_TEST_POWERDOWN;
	writel(reg, base + GS301_USBDP_PHY_CONFIG2);

	reg = readl(base + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);
	reg &= ~PHY_CONFIG0_PHY0_ANA_PWR_EN;
	writel(reg, base + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0);
}

/*
 * DisplayPort alt mode on the combo PHY.
 *
 * The DP transmitter at 0x110f0000 drives the link layer, but the lanes it
 * feeds belong to this PHY, so the MPLLB, the per-lane power state and the
 * equaliser taps are programmed here and reached through phy_configure() with
 * phy_configure_opts_dp. Ported from the vendor dpphy_reg_* in
 * display/samsung/cal_9865/dp_reg.c; the MPLLB coefficients are that table
 * verbatim, since they are PLL solutions for a 38.4MHz reference and there is
 * nothing to derive them from.
 *
 * Only the DP-facing half lives here. Entering alt mode (the TCA mux switch)
 * is already driven by the TypeC mode switch, and DPALT_DISABLE_ACK -- the
 * handshake that tells the TCA the DP side has let go of the lanes -- is
 * asserted while the lanes are down and released in set_lanes.
 */
struct gs301_dp_mpllb_cfg {
	unsigned int	link_rate;	/* Mb/s, as phy_configure_opts_dp gives it */
	u8		cp_int_gs;
	u8		cp_prop;
	u16		fracn_quot;
	u8		freq_vco;
	u16		multiplier;
	u8		tx_clk_div;
	u8		v2i;
	u32		ssc_peak;
	u32		ssc_stepsize;
};

/* SSC values are max down-spread (-0.5%) at each rate. */
static const struct gs301_dp_mpllb_cfg gs301_dp_mpllb_cfgs[] = {
	{ 1620, 0x41, 0x1c, 0xc000, 0x3, 0x130, 0x2, 0x2, 0xd800,  0x16ae1 },
	{ 2700, 0x43, 0x14, 0xa000, 0x3, 0x0f8, 0x1, 0x3, 0xb400,  0x12e66 },
	{ 5400, 0x43, 0x14, 0xa000, 0x3, 0x0f8, 0x0, 0x3, 0xb400,  0x12e66 },
	{ 8100, 0x43, 0x19, 0xf000, 0x2, 0x184, 0x0, 0x3, 0x10e00, 0x1c59a },
};

/*
 * Equaliser taps indexed [voltage swing][pre-emphasis]: main, post, and the
 * RBOOST written over CR-para. Entries the spec does not allow (swing plus
 * pre-emphasis beyond level 3) are left zero and rejected by ->validate.
 * EQ_PRE is zero throughout the vendor table, so it is not carried here.
 */
struct gs301_dp_eq {
	u8	main;
	u8	post;
};

static const struct gs301_dp_eq gs301_dp_eq_lbr[4][4] = {
	{ { 21, 0 }, { 26,  5 }, { 31, 10 }, { 41, 20 } },
	{ { 31, 0 }, { 38,  7 }, { 46, 15 } },
	{ { 43, 0 }, { 52,  9 } },
	{ { 62, 0 } },
};

static const struct gs301_dp_eq gs301_dp_eq_hbr23[4][4] = {
	{ { 21, 0 }, { 25,  4 }, { 29,  8 }, { 35, 14 } },
	{ { 31, 0 }, { 37,  6 }, { 42, 11 } },
	{ { 43, 0 }, { 51,  8 } },
	{ { 62, 0 } },
};

/*
 * Lane counts map onto per-lane nibbles/byte-fields: 4 lanes is all bits, 2
 * lanes is the low half, 1 lane the lowest. The PSTATE and DISABLE fields are
 * active-low in the sense that the "off" encoding is all-ones.
 */
static u32 gs301_dp_lane_mask(unsigned int lanes)
{
	return lanes >= 4 ? 0xf : (lanes >= 2 ? 0x3 : (lanes ? 0x1 : 0x0));
}

static void gs301_dp_update(struct exynos5_usbdrd_phy *phy_drd, u32 offset,
			   u32 mask, u32 val)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 reg;

	reg = readl(base + offset);
	reg &= ~mask;
	reg |= val & mask;
	writel(reg, base + offset);
}

static void gs301_dp_set_pstate(struct exynos5_usbdrd_phy *phy_drd,
			       unsigned int lanes)
{
	/* Two bits per lane; 0b11 is P2, powered down. */
	u32 mask = gs301_dp_lane_mask(lanes);
	u32 pstate = 0;
	int i;

	for (i = 0; i < 4; i++)
		if (!(mask & BIT(i)))
			pstate |= 0x3 << (i * 2);

	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG11,
		       GS301_USBDP_PHY_DP_CONFIG11_TX_PSTATE,
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG11_TX_PSTATE, pstate));
}

/*
 * Ask the PHY to latch the TX config and wait for it to say it has. Both the
 * request and the acknowledge are per-lane bits; the request self-clears.
 * Bounded and non-fatal, like the rest of the gs301 SS path -- a PHY that never
 * answers must not wedge a modeset.
 */
static void gs301_dp_status_update(struct exynos5_usbdrd_phy *phy_drd,
				  unsigned int lanes)
{
	void __iomem *base = phy_drd->reg_pma;
	u32 req = gs301_dp_lane_mask(lanes);
	u32 reg;

	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG12,
		       GS301_USBDP_PHY_DP_CONFIG12_TX_REQ,
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG12_TX_REQ, req));

	if (readl_poll_timeout_atomic(base + GS301_USBDP_PHY_DP_CONFIG12, reg,
			!(FIELD_GET(GS301_USBDP_PHY_DP_CONFIG12_TX_REQ, reg) & req),
			10, 2000))
		dev_warn(phy_drd->dev, "DP TX request never cleared (0x%08x)\n",
			 readl(base + GS301_USBDP_PHY_DP_CONFIG12));

	if (readl_poll_timeout_atomic(base + GS301_USBDP_PHY_DP_CONFIG12, reg,
			(FIELD_GET(GS301_USBDP_PHY_DP_CONFIG12_TX_ACK, reg) & req) == req,
			10, 2000))
		dev_warn(phy_drd->dev, "DP TX never acked (0x%08x)\n",
			 readl(base + GS301_USBDP_PHY_DP_CONFIG12));
}

static int gs301_dp_set_rate(struct exynos5_usbdrd_phy *phy_drd,
			    const struct phy_configure_opts_dp *dp)
{
	const struct gs301_dp_mpllb_cfg *cfg = NULL;
	u32 ssc_en = dp->ssc ? GS301_USBDP_PHY_DP_CONFIG4_SSC_EN : 0;
	void __iomem *base = phy_drd->reg_pma;
	u32 mask = gs301_dp_lane_mask(dp->lanes);
	u32 width = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(gs301_dp_mpllb_cfgs); i++)
		if (gs301_dp_mpllb_cfgs[i].link_rate == dp->link_rate)
			cfg = &gs301_dp_mpllb_cfgs[i];
	if (!cfg)
		return -EINVAL;

	/* AUX has to be alive before the sink can be talked to at all. */
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_AUX_CONFIG0,
		       GS301_USBDP_PHY_DP_AUX_CONFIG0_PWDNB,
		       GS301_USBDP_PHY_DP_AUX_CONFIG0_PWDNB);

	/*
	 * Park every lane before retuning the PLL underneath them: reset
	 * asserted, powered down, then disabled and released. The DPALT ack
	 * goes up here and comes back down in set_lanes.
	 */
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG13,
		       GS301_USBDP_PHY_DP_CONFIG13_TX_RESET,
		       GS301_USBDP_PHY_DP_CONFIG13_TX_RESET);
	gs301_dp_set_pstate(phy_drd, 0);
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG13,
		       GS301_USBDP_PHY_DP_CONFIG13_TX_RESET, 0);
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG13,
		       GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE,
		       GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE);
	gs301_ss_dpalt_disable_ack(phy_drd, true);

	writel(FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG1_CP_INT, 0x0e) |
	       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG1_CP_INT_GS, cfg->cp_int_gs) |
	       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG1_CP_PROP, cfg->cp_prop) |
	       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG1_CP_PROP_GS, 0x7f),
	       base + GS301_USBDP_PHY_DP_CONFIG1);

	writel(GS301_USBDP_PHY_DP_CONFIG2_DIV5_CLK_EN |
	       GS301_USBDP_PHY_DP_CONFIG2_FRACN_CFG_UPD |
	       GS301_USBDP_PHY_DP_CONFIG2_FRACN_EN |
	       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG2_FRACN_DEN, 1),
	       base + GS301_USBDP_PHY_DP_CONFIG2);

	writel(FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG3_FRACN_QUOT, cfg->fracn_quot),
	       base + GS301_USBDP_PHY_DP_CONFIG3);

	writel(FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG4_FREQ_VCO, cfg->freq_vco) |
	       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG4_MULTIPLIER, cfg->multiplier) |
	       GS301_USBDP_PHY_DP_CONFIG4_PMIX_EN | ssc_en,
	       base + GS301_USBDP_PHY_DP_CONFIG4);

	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG5,
		       GS301_USBDP_PHY_DP_CONFIG5_SSC_PEAK,
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG5_SSC_PEAK,
				  dp->ssc ? cfg->ssc_peak : 0));
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG6,
		       GS301_USBDP_PHY_DP_CONFIG6_SSC_STEPSIZE,
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG6_SSC_STEPSIZE,
				  dp->ssc ? cfg->ssc_stepsize : 0));

	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG7,
		       GS301_USBDP_PHY_DP_CONFIG7_SSC_UP_SPREAD |
		       GS301_USBDP_PHY_DP_CONFIG7_TX_CLK_DIV |
		       GS301_USBDP_PHY_DP_CONFIG7_V2I |
		       GS301_USBDP_PHY_DP_CONFIG7_WORD_DIV2_EN |
		       GS301_USBDP_PHY_DP_CONFIG7_REF_CLK_EN,
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG7_TX_CLK_DIV, cfg->tx_clk_div) |
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG7_V2I, cfg->v2i) |
		       GS301_USBDP_PHY_DP_CONFIG7_REF_CLK_EN);

	/* Bypass the AC coupling capacitor on every lane, as the vendor does. */
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG17,
		       GS301_USBDP_PHY_DP_CONFIG17_DCC_BYP_AC,
		       GS301_USBDP_PHY_DP_CONFIG17_DCC_BYP_AC);

	/* DISABLE is active high, so enabling a lane means clearing its bit. */
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG13,
		       GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE,
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE, ~mask));

	/* Lanes are ours now: let the TCA know the DP side has taken them. */
	gs301_ss_dpalt_disable_ack(phy_drd, false);

	/* Two bits per lane, 0b11 selecting the 20-bit DP TX width. */
	for (i = 0; i < 4; i++)
		if (mask & BIT(i))
			width |= 0x3 << (i * 2);

	/*
	 * MPLLB has to be enabled here, before the link waits on PLL lock. The
	 * lanes stay parked in P2 until set_lanes; the PHY will not align a TX
	 * clock that is not running yet.
	 */
	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG12,
		       GS301_USBDP_PHY_DP_CONFIG12_TX_WIDTH |
		       GS301_USBDP_PHY_DP_CONFIG12_TX_MPLL_EN,
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG12_TX_WIDTH, width) |
		       FIELD_PREP(GS301_USBDP_PHY_DP_CONFIG12_TX_MPLL_EN, mask));
	gs301_dp_status_update(phy_drd, dp->lanes);

	return 0;
}

/*
 * The vendor's dp_hw_set_data_path(): runs only once the link has seen PLL lock
 * and switched the glitch-free mux to the PHY's TX clock. Powering the lanes to
 * P0 before that asks the PHY to align to a clock that is not running, and the
 * TX handshake is never acknowledged.
 */
static int gs301_dp_set_lanes(struct exynos5_usbdrd_phy *phy_drd,
			     const struct phy_configure_opts_dp *dp)
{
	gs301_dp_set_pstate(phy_drd, dp->lanes);
	gs301_dp_status_update(phy_drd, dp->lanes);

	/* RBR keeps the bypass; every higher rate needs the AC cap in circuit. */
	if (dp->link_rate > 1620)
		gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG17,
			       GS301_USBDP_PHY_DP_CONFIG17_DCC_BYP_AC, 0);

	return 0;
}

static int gs301_dp_set_voltages(struct exynos5_usbdrd_phy *phy_drd,
				const struct phy_configure_opts_dp *dp)
{
	bool hbr23 = dp->link_rate > 2700;
	unsigned int i;

	for (i = 0; i < dp->lanes; i++) {
		const struct gs301_dp_eq *eq;
		unsigned int shift = i * 8;

		if (dp->voltage[i] > 3 || dp->pre[i] > 3)
			return -EINVAL;

		eq = hbr23 ? &gs301_dp_eq_hbr23[dp->voltage[i]][dp->pre[i]]
			   : &gs301_dp_eq_lbr[dp->voltage[i]][dp->pre[i]];
		if (!eq->main)
			return -EINVAL;

		gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG8,
			       GS301_USBDP_PHY_DP_EQ_LANE << shift,
			       eq->main << shift);
		gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG9,
			       GS301_USBDP_PHY_DP_EQ_LANE << shift,
			       eq->post << shift);
		gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG10,
			       GS301_USBDP_PHY_DP_EQ_LANE << shift, 0);

		/*
		 * Swing level and receiver boost live behind CR-para, not in
		 * the memory-mapped block. RBOOST is rate-dependent; the vendor
		 * writes the same vswing code at every level.
		 */
		gs301_ss_cr_write(phy_drd, 0x22, 0xd0, false);
		gs301_ss_cr_write(phy_drd, 0x1005 + 0x100 * i,
				 hbr23 ? 0x70 : 0x40, false);
	}

	/* Lane control, written once after the per-lane taps. */
	gs301_ss_cr_write(phy_drd, 0x1002, 0x180, false);
	gs301_ss_cr_write(phy_drd, 0x10eb, 0x0, false);

	gs301_dp_status_update(phy_drd, dp->lanes);

	return 0;
}

static int gs301_usbdrd_phy_dp_configure(struct phy *phy,
					union phy_configure_opts *opts)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	const struct phy_configure_opts_dp *dp = &opts->dp;
	int ret;

	/* DP rides the SuperSpeed lanes; the UTMI instance has nothing to do. */
	if (inst->phy_cfg->id != EXYNOS5_DRDPHY_PIPE3)
		return 0;

	if (!phy_drd->reg_pma)
		return -ENODEV;

	guard(mutex)(&phy_drd->phy_mutex);
	if (!phy_drd->pipe3_on)
		return -EAGAIN;

	if (dp->set_rate) {
		ret = gs301_dp_set_rate(phy_drd, dp);
		if (ret)
			return ret;
	}

	if (dp->set_lanes) {
		ret = gs301_dp_set_lanes(phy_drd, dp);
		if (ret)
			return ret;
	}

	if (dp->set_voltages) {
		ret = gs301_dp_set_voltages(phy_drd, dp);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * DP AUX is a low-speed block independent of the link MPLLB, but it comes up
 * powered down and nothing else switches it on -- so DPCD reads time out long
 * before any rate or lane configuration happens. Tie it to the phy mode: the
 * DP driver sets PHY_MODE_DP when a sink appears, well before it needs AUX.
 */
static int gs301_usbdrd_phy_dp_set_mode(struct phy *phy, enum phy_mode mode,
				       int submode)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	if (inst->phy_cfg->id != EXYNOS5_DRDPHY_PIPE3 || !phy_drd->reg_pma)
		return 0;

	/* The USB controller sets its modes here too, even while DP is on. */
	if (phy_drd->dp_on && mode != PHY_MODE_DP && mode != PHY_MODE_INVALID)
		return 0;

	/*
	 * It is the USB controller that turns the PHY on and off. While it is
	 * off, using the registers crashes the SoC, and there is nothing to
	 * give back.
	 */
	guard(mutex)(&phy_drd->phy_mutex);
	phy_drd->dp_on = mode == PHY_MODE_DP && phy_drd->pipe3_on;
	if (!phy_drd->pipe3_on)
		return mode == PHY_MODE_DP ? -EAGAIN : 0;

	/*
	 * After the PHY has started again, as after sleep, the display gets a
	 * clock but never passes equalization. It works after a change of the
	 * mux. That has to come right before DP starts, and takes USB3 away for
	 * a few microseconds if it has two of the lanes.
	 */
	if (mode == PHY_MODE_DP && phy_drd->dp_lanes_stale) {
		if (phy_drd->tca_mux >= GS301_TCA_MUX_DP) {
			gs301_ss_tca_ctrl_sync(phy_drd, GS301_TCA_MUX_NC, 0);
			gs301_ss_tca_ctrl_sync(phy_drd, phy_drd->tca_mux, 0);
		}
		phy_drd->dp_lanes_stale = false;
	}

	gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_AUX_CONFIG0,
		       GS301_USBDP_PHY_DP_AUX_CONFIG0_PWDNB,
		       mode == PHY_MODE_DP ?
		       GS301_USBDP_PHY_DP_AUX_CONFIG0_PWDNB : 0);

	/*
	 * Leaving DP mode means the lanes go back. set_lanes cleared
	 * DPALT_DISABLE_ACK when it took them; without re-asserting it here the
	 * TCA believes DP still owns them and every later mux switch sits out
	 * the full VALID timeout, inside the TCPM port lock.
	 */
	if (mode != PHY_MODE_DP) {
		gs301_dp_update(phy_drd, GS301_USBDP_PHY_DP_CONFIG13,
			       GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE,
			       GS301_USBDP_PHY_DP_CONFIG13_TX_DISABLE);
		gs301_dp_set_pstate(phy_drd, 0);
		gs301_ss_dpalt_disable_ack(phy_drd, true);
	}

	return 0;
}

static int gs301_usbdrd_phy_dp_validate(struct phy *phy, enum phy_mode mode,
				       int submode, union phy_configure_opts *opts)
{
	const struct phy_configure_opts_dp *dp = &opts->dp;
	int i;

	if (mode != PHY_MODE_DP)
		return -EINVAL;

	if (dp->set_lanes && dp->lanes != 0 && dp->lanes != 1 &&
	    dp->lanes != 2 && dp->lanes != 4)
		return -EINVAL;

	if (dp->set_rate) {
		for (i = 0; i < ARRAY_SIZE(gs301_dp_mpllb_cfgs); i++)
			if (gs301_dp_mpllb_cfgs[i].link_rate == dp->link_rate)
				break;
		if (i == ARRAY_SIZE(gs301_dp_mpllb_cfgs))
			return -EINVAL;
	}

	if (dp->set_voltages)
		for (i = 0; i < dp->lanes; i++)
			if (dp->voltage[i] > 3 || dp->pre[i] > 3 ||
			    dp->voltage[i] + dp->pre[i] > 3)
				return -EINVAL;

	return 0;
}

static const struct phy_ops gs301_usbdrd_phy_ops = {
	.init		= exynos2200_usbdrd_phy_init,
	.exit		= exynos2200_usbdrd_phy_exit,
	.set_mode	= gs301_usbdrd_phy_dp_set_mode,
	.configure	= gs301_usbdrd_phy_dp_configure,
	.validate	= gs301_usbdrd_phy_dp_validate,
	.owner		= THIS_MODULE,
};

/*
 * Google Tensor gs301/gs401 USB3.1 DRD combo PHY. Like exynos2200, the
 * high-speed side is an external Synopsys eUSB2 PHY (the "hs" sub-PHY) reached
 * through the same link/UTMI sequence; the SuperSpeed side is the Synopsys
 * USB-DP combo, brought up by gs301_usbdrd_pipe3_init() (SRAM firmware load via
 * the CR-para port + TCA NC->USB switch). gs301 and gs401 share this PHY; the
 * only delta (eUSB cp_bias) lives in the eUSB2 PHY driver, so a single combo
 * drvdata covers both.
 */
static const struct exynos5_usbdrd_phy_config phy_cfg_gs301[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos2200_usbdrd_utmi_init,
	},
	{
		.id		= EXYNOS5_DRDPHY_PIPE3,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= gs301_usbdrd_pipe3_init,
		.phy_deinit	= gs301_usbdrd_pipe3_exit,
	},
};

static const struct exynos5_usbdrd_phy_drvdata gs301_usb31drd_phy = {
	.phy_cfg			= phy_cfg_gs301,
	.n_phy_cfg			= ARRAY_SIZE(phy_cfg_gs301),
	.phy_ops			= &gs301_usbdrd_phy_ops,
	/* the link comes back isolated and reset; see resume_prepare */
	.resume_prepare			= exynos2200_usbdrd_phy_resume_prepare,
	.pmu_offset_usbdrd0_phy		= GS101_PHY_CTRL_USB20,
	.pmu_offset_usbdrd0_phy_ss	= GS101_PHY_CTRL_USBDP,
	.clk_names			= gs301_clk_names,
	.n_clks				= ARRAY_SIZE(gs301_clk_names),
	/* external eUSB2 repeater: harden link session-valid latching */
	.link_session_quirk		= true,
	/* SuperSpeed USB-DP PMA needs its clocks held on past init() */
	.pipe3_clk_always_on		= true,
	/* SuperSpeed tuning is left at PHY defaults, like the gs301 DT */
	.phy_tunes			= NULL,
	/* clocks and regulators are specific to the underlying PHY blocks */
	.core_clk_names			= NULL,
	.n_core_clks			= 0,
	.regulator_names		= NULL,
	.n_regulators			= 0,
};

static const struct of_device_id exynos5_usbdrd_phy_of_match[] = {
	{
		.compatible = "google,gs101-usb31drd-phy",
		.data = &gs101_usbd31rd_phy
	}, {
		.compatible = "google,gs301-usb31drd-phy",
		.data = &gs301_usb31drd_phy,
	}, {
		.compatible = "samsung,exynos2200-usb32drd-phy",
		.data = &exynos2200_usb32drd_phy,
	}, {
		.compatible = "samsung,exynos5250-usbdrd-phy",
		.data = &exynos5250_usbdrd_phy
	}, {
		.compatible = "samsung,exynos5420-usbdrd-phy",
		.data = &exynos5420_usbdrd_phy
	}, {
		.compatible = "samsung,exynos5433-usbdrd-phy",
		.data = &exynos5433_usbdrd_phy
	}, {
		.compatible = "samsung,exynos7-usbdrd-phy",
		.data = &exynos7_usbdrd_phy
	}, {
		.compatible = "samsung,exynos7870-usbdrd-phy",
		.data = &exynos7870_usbdrd_phy
	}, {
		.compatible = "samsung,exynos850-usbdrd-phy",
		.data = &exynos850_usbdrd_phy
	}, {
		.compatible = "samsung,exynos990-usbdrd-phy",
		.data = &exynos990_usbdrd_phy
	}, {
		.compatible = "samsung,exynosautov920-usb31drd-combo-ssphy",
		.data = &exynosautov920_usb31drd_combo_ssphy
	}, {
		.compatible = "samsung,exynosautov920-usbdrd-combo-hsphy",
		.data = &exynosautov920_usbdrd_combo_hsphy
	}, {
		.compatible = "samsung,exynosautov920-usbdrd-phy",
		.data = &exynosautov920_usbdrd_phy
	},
	{ },
};
MODULE_DEVICE_TABLE(of, exynos5_usbdrd_phy_of_match);

static int exynos5_usbdrd_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct exynos5_usbdrd_phy *phy_drd;
	struct phy_provider *phy_provider;
	const struct exynos5_usbdrd_phy_drvdata *drv_data;
	struct regmap *reg_pmu;
	u32 pmu_offset;
	int i, ret;
	int channel;

	phy_drd = devm_kzalloc_obj(dev, *phy_drd);
	if (!phy_drd)
		return -ENOMEM;

	dev_set_drvdata(dev, phy_drd);
	phy_drd->dev = dev;
	/* gs301: where the TCA lands at init until a mode switch says otherwise */
	phy_drd->tca_mux = GS301_TCA_MUX_USB31;

	drv_data = of_device_get_match_data(dev);
	if (!drv_data)
		return -EINVAL;
	phy_drd->drv_data = drv_data;

	ret = devm_mutex_init(dev, &phy_drd->phy_mutex);
	if (ret)
		return ret;

	if (of_property_present(dev->of_node, "reg-names")) {
		void __iomem *reg;
		int idx;

		reg = devm_platform_ioremap_resource_byname(pdev, "phy");
		if (IS_ERR(reg))
			return PTR_ERR(reg);
		phy_drd->reg_phy = reg;

		/*
		 * The "pcs" and "pma" regions are optional: combo PHYs that
		 * keep SuperSpeed tuning at PHY defaults (e.g. gs301) do not
		 * expose a separate PCS region, and only touch the PMA.
		 */
		if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "pcs")) {
			reg = devm_platform_ioremap_resource_byname(pdev, "pcs");
			if (IS_ERR(reg))
				return PTR_ERR(reg);
			phy_drd->reg_pcs = reg;
		}

		if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "pma")) {
			reg = devm_platform_ioremap_resource_byname(pdev, "pma");
			if (IS_ERR(reg))
				return PTR_ERR(reg);
			phy_drd->reg_pma = reg;
		}

		/*
		 * gs301 SuperSpeed (pipe3) needs the Type-C Aggregator block and
		 * the USB31DRD link CSRs (Gen2 Tx de-emphasis). Both are
		 * optional: only present when usb3-phy is wired, so an HS-only
		 * DT (no "tca"/"link") still probes. The "link" region overlaps
		 * the dwc3 wrapper, so map it non-exclusively with of_iomap()
		 * rather than requesting the resource.
		 */
		if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "tca")) {
			reg = devm_platform_ioremap_resource_byname(pdev, "tca");
			if (IS_ERR(reg))
				return PTR_ERR(reg);
			phy_drd->reg_tca = reg;
		}

		idx = of_property_match_string(dev->of_node, "reg-names", "link");
		if (idx >= 0) {
			phy_drd->reg_link = of_iomap(dev->of_node, idx);
			if (!phy_drd->reg_link)
				return -ENOMEM;
		}
	} else {
		/* DTB with just a single region */
		phy_drd->reg_phy = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(phy_drd->reg_phy))
			return PTR_ERR(phy_drd->reg_phy);
	}

	/*
	 * USB32DRD 4nm controller implements Synopsys eUSB2.0 PHY
	 * and Synopsys SS/USBDP COMBOPHY, managed by external code.
	 */
	if (of_property_present(dev->of_node, "phy-names")) {
		phy_drd->hs_phy = devm_of_phy_get(dev, dev->of_node, "hs");
		if (IS_ERR(phy_drd->hs_phy))
			return dev_err_probe(dev, PTR_ERR(phy_drd->hs_phy),
					     "failed to get hs_phy\n");
	}

	ret = exynos5_usbdrd_phy_clk_handle(phy_drd);
	if (ret)
		return ret;

	reg_pmu = exynos_get_pmu_regmap_by_phandle(dev->of_node,
						   "samsung,pmu-syscon");
	if (IS_ERR(reg_pmu))
		return dev_err_probe(dev, PTR_ERR(reg_pmu),
				     "Failed to lookup PMU regmap\n");

	/*
	 * Exynos5420 SoC has multiple channels for USB 3.0 PHY, with
	 * each having separate power control registers.
	 * 'channel' facilitates to set such registers.
	 */
	channel = of_alias_get_id(node, "usbdrdphy");
	if (channel < 0)
		dev_dbg(dev, "Not a multi-controller usbdrd phy\n");

	/* Get regulators */
	phy_drd->regulators = devm_kzalloc_objs(dev, *phy_drd->regulators,
						drv_data->n_regulators);
	if (!phy_drd->regulators)
		return -ENOMEM;
	regulator_bulk_set_supply_names(phy_drd->regulators,
					drv_data->regulator_names,
					drv_data->n_regulators);
	ret = devm_regulator_bulk_get(dev, drv_data->n_regulators,
				      phy_drd->regulators);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ret = exynos5_usbdrd_setup_notifiers(phy_drd);
	if (ret)
		return ret;

	dev_vdbg(dev, "Creating usbdrd_phy phy\n");

	for (i = 0; i < drv_data->n_phy_cfg; i++) {
		struct phy *phy = devm_phy_create(dev, NULL, drv_data->phy_ops);

		if (IS_ERR(phy))
			return dev_err_probe(dev, PTR_ERR(phy),
					     "Failed to create usbdrd_phy phy\n");

		phy_drd->phys[i].phy = phy;
		phy_drd->phys[i].index = i;
		phy_drd->phys[i].reg_pmu = reg_pmu;
		switch (channel) {
		case 1:
			pmu_offset = drv_data->pmu_offset_usbdrd1_phy;
			break;
		case 0:
		default:
			pmu_offset = drv_data->pmu_offset_usbdrd0_phy;
			if (i == EXYNOS5_DRDPHY_PIPE3 && drv_data
						->pmu_offset_usbdrd0_phy_ss)
				pmu_offset = drv_data->pmu_offset_usbdrd0_phy_ss;
			break;
		}
		phy_drd->phys[i].pmu_offset = pmu_offset;
		phy_drd->phys[i].phy_cfg = &drv_data->phy_cfg[i];
		phy_set_drvdata(phy, &phy_drd->phys[i]);
	}

	phy_provider = devm_of_phy_provider_register(dev,
						     exynos5_usbdrd_phy_xlate);
	if (IS_ERR(phy_provider))
		return dev_err_probe(phy_drd->dev, PTR_ERR(phy_provider),
				     "Failed to register phy provider\n");

	return 0;
}

static int exynos5_usbdrd_phy_resume(struct device *dev)
{
	struct exynos5_usbdrd_phy *phy_drd = dev_get_drvdata(dev);

	if (!phy_drd->drv_data->resume_prepare)
		return 0;

	return phy_drd->drv_data->resume_prepare(phy_drd);
}

static DEFINE_SIMPLE_DEV_PM_OPS(exynos5_usbdrd_phy_pm_ops, NULL,
				exynos5_usbdrd_phy_resume);

static struct platform_driver exynos5_usb3drd_phy = {
	.probe	= exynos5_usbdrd_phy_probe,
	.driver = {
		.of_match_table	= exynos5_usbdrd_phy_of_match,
		.name		= "exynos5_usb3drd_phy",
		.pm		= pm_sleep_ptr(&exynos5_usbdrd_phy_pm_ops),
		.suppress_bind_attrs = true,
	}
};

module_platform_driver(exynos5_usb3drd_phy);
MODULE_DESCRIPTION("Samsung Exynos5 SoCs USB 3.0 DRD controller PHY driver");
MODULE_AUTHOR("Vivek Gautam <gautam.vivek@samsung.com>");
MODULE_LICENSE("GPL v2");
