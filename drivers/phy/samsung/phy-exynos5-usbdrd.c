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
#include <linux/iopoll.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/mutex.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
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

/* Google GS301 USB-DP combo PHY, in the PMA region */
#define PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_DATA	GENMASK(31, 16)
#define PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_EN	BIT(0)

#define PHY_CONFIG0_SS_MPLLA_SSC_EN		BIT(21)
#define PHY_CONFIG0_PHY0_ANA_PWR_STABLE		BIT(2)

#define GS301_USBDP_PHY_CONFIG2			0x108
#define PHY_CONFIG2_PHY_TEST_POWERDOWN		BIT(24)
#define PHY_CONFIG2_PMA_PWR_EN			BIT(19)
#define PHY_CONFIG2_PCS_PWR_EN			BIT(18)
#define PHY_CONFIG2_UPCS_PWR_EN			BIT(17)
#define PHY_CONFIG2_UPCS_PWR_STABLE		BIT(16)

#define GS301_USBDP_PHY_SRAM_CON		0x110
#define PHY_SRAM_CON_INIT_DONE			BIT(2)
#define PHY_SRAM_CON_EXT_LD_DONE		BIT(1)
#define PHY_SRAM_CON_BYPASS			BIT(0)

#define GS301_USBDP_TCA_CONFIG			0x16c
#define TCA_CONFIG_TYPEC_FLIP_INVERT		BIT(2)

#define GS301_USBDP_DP_AUX_CONFIG0		0x200
#define DP_AUX_CONFIG0_AUX_PWDNB		BIT(9)

#define GS301_USBDP_DP_CONFIG1			0x208
#define DP_CONFIG1_CP_PROP_GS			GENMASK(30, 24)
#define DP_CONFIG1_CP_PROP			GENMASK(22, 16)
#define DP_CONFIG1_CP_INT_GS			GENMASK(14, 8)
#define DP_CONFIG1_CP_INT			GENMASK(6, 0)

#define GS301_USBDP_DP_CONFIG2			0x20c
#define DP_CONFIG2_FRACN_DEN			GENMASK(31, 16)
#define DP_CONFIG2_FRACN_EN			BIT(15)
#define DP_CONFIG2_FRACN_CFG_UPDATE		BIT(14)
#define DP_CONFIG2_DIV5_CLK_EN			BIT(0)

#define GS301_USBDP_DP_CONFIG3			0x210
#define DP_CONFIG3_FRACN_QUOT			GENMASK(15, 0)

#define GS301_USBDP_DP_CONFIG4			0x214
#define DP_CONFIG4_SSC_EN			BIT(17)
#define DP_CONFIG4_PMIX_EN			BIT(16)
#define DP_CONFIG4_MULTIPLIER			GENMASK(15, 4)
#define DP_CONFIG4_FREQ_VCO			GENMASK(1, 0)

#define GS301_USBDP_DP_CONFIG5			0x218
#define DP_CONFIG5_SSC_PEAK			GENMASK(19, 0)

#define GS301_USBDP_DP_CONFIG6			0x21c
#define DP_CONFIG6_SSC_STEPSIZE			GENMASK(20, 0)

#define GS301_USBDP_DP_CONFIG7			0x220
#define DP_CONFIG7_REF_CLK_EN			BIT(8)
#define DP_CONFIG7_WORD_DIV2_EN			BIT(6)
#define DP_CONFIG7_V2I				GENMASK(5, 4)
#define DP_CONFIG7_TX_CLK_DIV			GENMASK(3, 1)
#define DP_CONFIG7_SSC_UP_SPREAD		BIT(0)

#define GS301_USBDP_DP_CONFIG8			0x224
#define GS301_USBDP_DP_CONFIG9			0x228
#define GS301_USBDP_DP_CONFIG10			0x22c
#define DP_CONFIG8_10_EQ(lane)			(GENMASK(5, 0) << ((lane) * 8))

#define GS301_USBDP_DP_CONFIG11			0x230
#define DP_CONFIG11_TX_PSTATE			GENMASK(11, 4)

#define GS301_USBDP_DP_CONFIG12			0x234
#define DP_CONFIG12_TX_ACK			GENMASK(19, 16)
#define DP_CONFIG12_TX_REQ			GENMASK(15, 12)
#define DP_CONFIG12_TX_MPLL_EN			GENMASK(11, 8)
#define DP_CONFIG12_TX_WIDTH			GENMASK(7, 0)

#define GS301_USBDP_DP_CONFIG13			0x238
#define DP_CONFIG13_TX_RESET			GENMASK(7, 4)
#define DP_CONFIG13_TX_DISABLE			GENMASK(3, 0)

#define GS301_USBDP_DP_CONFIG17			0x248
#define DP_CONFIG17_DCC_BYP_AC_CAP		GENMASK(3, 0)

#define GS301_USBDP_DP_CONFIG19			0x250
#define DP_CONFIG19_DPALT_DISABLE_ACK		BIT(1)

/* Google GS301 registers behind the CR port, one lane every 0x100 */
#define GS301_CR_LANE(lane, reg)		((reg) + (lane) * 0x100)
#define GS301_CR_NUM_LANES			4

#define GS301_CR_SUP_LVL_OVRD			0x0022
#define CR_SUP_LVL_OVRD_TX_VBOOST_EN		BIT(7)
#define CR_SUP_LVL_OVRD_TX_VBOOST		GENMASK(6, 4)

#define GS301_CR_MPLLA_CP_INT			0x005c
#define CR_MPLLA_CP_INT_VAL			0xc0c4
/* The same with the bias of MPLLB, which makes the clock of DisplayPort */
#define CR_MPLLA_CP_INT_MPLLB_REF		FIELD_PREP_CONST(GENMASK(10, 8), 4)
#define CR_TX_VBOOST_DP				5
#define GS301_CR_TX_DP_CTRL			0x1002
#define CR_TX_DP_CTRL_VAL			0x0180
#define GS301_CR_TX_DP_BOOST			0x1005
#define CR_TX_DP_BOOST_HBR			0x0040
#define CR_TX_DP_BOOST_HBR2			0x0070
#define GS301_CR_TX_BOOST			0x10eb
#define CR_TX_BOOST_IBOOST_EN			BIT(3)
#define CR_TX_BOOST_RBOOST			GENMASK(2, 1)
#define GS301_CR_RX_LFPS			0x10f0
#define CR_RX_LFPS_THRESHOLD			BIT(3)
#define GS301_CR_RTUNE_TXDN(n)			(0x2021 + (n) * 3)
#define GS301_CR_RTUNE_TXUP(n)			(0x2022 + (n) * 3)
#define GS301_CR_RTUNE_NUM			8
#define CR_RTUNE_VAL				0x0200
#define GS301_CR_TX_TERM			0x301a
#define CR_TX_TERM_EN				BIT(7)
#define CR_TX_TERM_CTRL				GENMASK(6, 4)
#define CR_TX_TERM_44_OHM			5
#define GS301_CR_RX_STATUS			0x303e
#define CR_RX_STATUS_CAL_DONE			BIT(1)
#define GS301_CR_RX_VCO_OVRD			0x30c5
#define CR_RX_VCO_OVRD_EN			BIT(15)
#define GS301_CR_TX_CAL				0x402d
#define CR_TX_CAL_SKIP_RTUNE			BIT(13)

/* How many of these DisplayPort shares with USB */
#define GS301_NUM_USB_LEVELS			7

/* Google GS301 Type-C assist block */
#define GS301_TCA_GCFG				0x10
#define TCA_GCFG_OP_MODE			GENMASK(1, 0)
#define TCA_OP_MODE_SYSCONFIG			0
#define GS301_TCA_SYSMODE_CFG			0x18
#define TCA_SYSMODE_CFG_TYPEC_DISABLE		BIT(3)
#define TCA_SYSMODE_CFG_TYPEC_CONN_MODE		GENMASK(1, 0)
#define TCA_MUX_NC				0
#define TCA_MUX_USB31				1
#define TCA_MUX_DP				2
#define TCA_MUX_USB31_DP			3

#define GS301_DP_MAX_LANES			4
#define DP_TX_PSTATE_P2				3
#define DP_CP_INT_VAL				0x0e
#define DP_CP_PROP_GS_VAL			0x7f
#define DP_LINK_RATE_RBR			1620
#define DP_LINK_RATE_HBR			2700

#define GS301_CR_ACK_CYCLES			10
#define GS301_SRAM_INIT_CYCLES			5000
#define GS301_RX_CAL_RETRIES			100
#define GS301_DP_ACK_TIMEOUT_US			2000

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
	void (*phy_exit)(struct exynos5_usbdrd_phy *phy_drd);
	unsigned int (*set_refclk)(struct phy_usb_instance *inst);
};

struct exynos5_usbdrd_phy_drvdata {
	const struct exynos5_usbdrd_phy_config *phy_cfg;
	int n_phy_cfg;
	const struct exynos5_usbdrd_phy_tuning **phy_tunes;
	const struct phy_ops *phy_ops;
	int (*link_on)(struct exynos5_usbdrd_phy *phy_drd);
	typec_switch_set_fn_t orien_sw_set;
	typec_mux_set_fn_t mode_sw_set;
	const char * const *clk_names;
	int n_clks;
	const char * const *core_clk_names;
	int n_core_clks;
	const char * const *regulator_names;
	int n_regulators;
	u32 pmu_offset_usbdrd0_phy;
	u32 pmu_offset_usbdrd0_phy_ss;
	u32 pmu_offset_usbdrd1_phy;
};

/**
 * struct exynos5_usbdrd_phy - driver data for USB 3.0 PHY
 * @dev: pointer to device instance of this platform device
 * @reg_phy: usb phy controller register memory base
 * @reg_pcs: usb phy physical coding sublayer register memory base
 * @reg_pma: usb phy physical media attachment register memory base
 * @reg_tca: Type-C assist block register memory base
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
 * @orientation: TypeC connector orientation - normal or flipped
 * @mux: TypeC mode switch handle
 * @dp_on: whether DisplayPort uses its lanes
 * @dp_reroute: whether the lanes must be routed again for DisplayPort
 * @pipe3_on: whether the SuperSpeed PHY is initialized
 * @tca_mux: functions which the Type-C assist block connects to the lanes
 * @usb_levels: levels of the transmitters which DisplayPort changes
 */
struct exynos5_usbdrd_phy {
	struct device *dev;
	void __iomem *reg_phy;
	void __iomem *reg_pcs;
	void __iomem *reg_pma;
	void __iomem *reg_tca;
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
	enum typec_orientation orientation;
	struct typec_mux_dev *mux;
	bool dp_on;
	bool dp_reroute;
	bool pipe3_on;
	u32 tca_mux;
	u16 usb_levels[GS301_NUM_USB_LEVELS];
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
	return phy_init(phy_drd->hs_phy);
}

static void exynos2200_usbdrd_link_init(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;

	/*
	 * Disable HWACG (hardware auto clock gating control). This will force
	 * QACTIVE signal in Q-Channel interface to HIGH level, to make sure
	 * the PHY clock is not gated by the hardware.
	 */
	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	reg |= LINKCTRL_FORCE_QACT;
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	/* De-assert link reset */
	reg = readl(regs_base + EXYNOS2200_DRD_CLKRST);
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
	reg &= ~HSP_MISC_RES_TUNE;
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
	 * trying to access PMA registers
	 */
	exynos5_usbdrd_phy_isol(inst, false);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/* Set up the link controller */
	exynos2200_usbdrd_link_init(phy_drd);

	/* UTMI or PIPE3 link preparation */
	exynos2200_usbdrd_link_attach_detach_pipe3_phy(inst);

	/* UTMI or PIPE3 specific init */
	ret = inst->phy_cfg->phy_init(phy_drd);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return ret;
}

static int exynos2200_usbdrd_phy_exit(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	void __iomem *regs_base = phy_drd->reg_phy;
	u32 reg;
	int ret;

	phy_exit(phy_drd->hs_phy);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	reg = readl(regs_base + EXYNOS2200_DRD_UTMI);
	reg &= ~(EXYNOS2200_UTMI_FORCE_BVALID | EXYNOS2200_UTMI_FORCE_VBUSVALID);
	writel(reg, regs_base + EXYNOS2200_DRD_UTMI);

	reg = readl(regs_base + EXYNOS2200_DRD_CLKRST);
	reg |= CLKRST_LINK_SW_RST;
	writel(reg, regs_base + EXYNOS2200_DRD_CLKRST);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	exynos5_usbdrd_phy_isol(inst, true);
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
		sw_desc.set = phy_drd->drv_data->orien_sw_set ?:
			      exynos5_usbdrd_orien_sw_set;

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

	if (phy_drd->drv_data->mode_sw_set &&
	    device_property_present(phy_drd->dev, "mode-switch")) {
		struct typec_mux_desc mux_desc = { };

		mux_desc.drvdata = phy_drd;
		mux_desc.fwnode = dev_fwnode(phy_drd->dev);
		mux_desc.set = phy_drd->drv_data->mode_sw_set;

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

static const struct exynos5_usbdrd_phy_tuning exynos5515_tunes_utmi_postinit[] = {
	PHY_TUNING_ENTRY_PHY(EXYNOS850_DRD_HSPPARACON,
			     (HSPPARACON_TXVREF | HSPPARACON_TXRISE |
			      HSPPARACON_TXRES |
			      HSPPARACON_TXPREEMPPULSE |
			      HSPPARACON_TXPREEMPAMP |
			      HSPPARACON_TXHSXV | HSPPARACON_TXFSLS |
			      HSPPARACON_SQRX | HSPPARACON_OTG |
			      HSPPARACON_COMPDIS),
			     (FIELD_PREP_CONST(HSPPARACON_TXVREF, 15) |
			      FIELD_PREP_CONST(HSPPARACON_TXRISE, 3) |
			      FIELD_PREP_CONST(HSPPARACON_TXRES, 3) |
			      FIELD_PREP_CONST(HSPPARACON_TXPREEMPPULSE, 0) |
			      FIELD_PREP_CONST(HSPPARACON_TXPREEMPAMP, 3) |
			      FIELD_PREP_CONST(HSPPARACON_TXHSXV, 3) |
			      FIELD_PREP_CONST(HSPPARACON_TXFSLS, 3) |
			      FIELD_PREP_CONST(HSPPARACON_SQRX, 7) |
			      FIELD_PREP_CONST(HSPPARACON_OTG, 2) |
			      FIELD_PREP_CONST(HSPPARACON_COMPDIS, 7))),
	PHY_TUNING_ENTRY_LAST
};

static const struct exynos5_usbdrd_phy_tuning *exynos5515_tunes[PTS_MAX] = {
	[PTS_UTMI_POSTINIT] = exynos5515_tunes_utmi_postinit,
};

static const struct exynos5_usbdrd_phy_drvdata exynos5515_usbdrd_phy = {
	.phy_cfg		= phy_cfg_exynos850,
	.n_phy_cfg		= ARRAY_SIZE(phy_cfg_exynos850),
	.phy_ops		= &exynos850_usbdrd_phy_ops,
	.phy_tunes		= exynos5515_tunes,
	.pmu_offset_usbdrd0_phy	= EXYNOS990_PHY_CTRL_USB20,
	.clk_names		= exynos5_clk_names,
	.n_clks			= ARRAY_SIZE(exynos5_clk_names),
	.core_clk_names		= exynos5_core_clk_names,
	.n_core_clks		= ARRAY_SIZE(exynos5_core_clk_names),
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

static const char * const gs301_clk_names[] = {
	"phy", "ref", "ctrl_pclk", "tca_pclk",
};

static void gs301_usbdrd_rmw(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void gs301_usbdrd_cr_clk(struct exynos5_usbdrd_phy *phy_drd, bool high)
{
	void __iomem *con0 = phy_drd->reg_pma +
			     EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0;

	gs301_usbdrd_rmw(con0, PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK,
			 high ? PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK : 0);

	/* The PHY misses faster clock edges */
	udelay(1);
}

static int gs301_usbdrd_cr_wait_ack(struct exynos5_usbdrd_phy *phy_drd,
				    bool ack)
{
	void __iomem *con0 = phy_drd->reg_pma +
			     EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0;
	int i;

	for (i = 0; i < GS301_CR_ACK_CYCLES; i++) {
		u32 reg;

		gs301_usbdrd_cr_clk(phy_drd, true);
		reg = readl(con0);
		gs301_usbdrd_cr_clk(phy_drd, false);

		if (!!(reg & PHY_CR_PARA_CON0_PHY0_CR_PARA_ACK) == ack)
			return 0;
	}

	return -ETIMEDOUT;
}

static int gs301_usbdrd_cr_start(struct exynos5_usbdrd_phy *phy_drd, u16 addr)
{
	void __iomem *reg_pma = phy_drd->reg_pma;
	int ret;

	writel(0, reg_pma + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1);
	writel(0, reg_pma + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2);
	writel(PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL,
	       reg_pma + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	ret = gs301_usbdrd_cr_wait_ack(phy_drd, false);
	if (ret)
		return ret;

	writel(FIELD_PREP(PHY_CR_PARA_CON0_PHY0_CR_PARA_ADDR, addr) |
	       PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL |
	       PHY_CR_PARA_CON0_PHY0_CR_PARA_CLK,
	       reg_pma + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0);

	return 0;
}

static int gs301_usbdrd_cr_read(struct exynos5_usbdrd_phy *phy_drd, u16 addr,
				u16 *val)
{
	void __iomem *con1 = phy_drd->reg_pma +
			     EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON1;
	int ret;

	ret = gs301_usbdrd_cr_start(phy_drd, addr);
	if (ret)
		return ret;

	writel(PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_EN, con1);
	gs301_usbdrd_cr_clk(phy_drd, false);
	gs301_usbdrd_cr_clk(phy_drd, true);
	writel(0, con1);
	gs301_usbdrd_cr_clk(phy_drd, false);

	ret = gs301_usbdrd_cr_wait_ack(phy_drd, true);
	if (ret)
		return ret;

	*val = FIELD_GET(PHY_CR_PARA_CON1_PHY0_CR_PARA_RD_DATA, readl(con1));

	return 0;
}

static int gs301_usbdrd_cr_write(struct exynos5_usbdrd_phy *phy_drd, u16 addr,
				 u16 val)
{
	void __iomem *con2 = phy_drd->reg_pma +
			     EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON2;
	u32 data = FIELD_PREP(PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_DATA, val);
	int ret;

	ret = gs301_usbdrd_cr_start(phy_drd, addr);
	if (ret)
		return ret;

	gs301_usbdrd_cr_clk(phy_drd, false);
	writel(data | PHY_CR_PARA_CON2_PHY0_CR_PARA_WR_EN, con2);
	gs301_usbdrd_cr_clk(phy_drd, true);
	gs301_usbdrd_cr_clk(phy_drd, false);
	writel(data, con2);

	return gs301_usbdrd_cr_wait_ack(phy_drd, true);
}

static int gs301_usbdrd_cr_update(struct exynos5_usbdrd_phy *phy_drd, u16 addr,
				  u16 mask, u16 val)
{
	u16 old;
	int ret;

	ret = gs301_usbdrd_cr_read(phy_drd, addr, &old);
	if (ret)
		return ret;

	return gs301_usbdrd_cr_write(phy_drd, addr, (old & ~mask) | val);
}

static void gs301_usbdrd_combo_reset(struct exynos5_usbdrd_phy *phy_drd,
				     bool assert)
{
	void __iomem *rst = phy_drd->reg_pma +
			    EXYNOSAUTOV920_USB31DRD_PHY_RST_CTRL;

	if (assert) {
		gs301_usbdrd_rmw(rst, PHY_RST_CTRL_PIPE_LANE0_RESET_N,
				 PHY_RST_CTRL_PIPE_LANE0_RESET_N_OVRD_EN);
		gs301_usbdrd_rmw(rst, 0, PHY_RST_CTRL_PHY_RESET |
				 PHY_RST_CTRL_PHY_RESET_OVRD_EN);
	} else {
		gs301_usbdrd_rmw(rst, PHY_RST_CTRL_PHY_RESET,
				 PHY_RST_CTRL_PHY_RESET_OVRD_EN);
		gs301_usbdrd_rmw(rst, PHY_RST_CTRL_PIPE_LANE0_RESET_N_OVRD_EN,
				 PHY_RST_CTRL_PIPE_LANE0_RESET_N);
	}
}

/* The PHY boots with the clock of the CR port */
static int gs301_usbdrd_wait_sram_init(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *sram = phy_drd->reg_pma + GS301_USBDP_PHY_SRAM_CON;
	int i;

	for (i = 0; i < GS301_SRAM_INIT_CYCLES; i++) {
		gs301_usbdrd_cr_clk(phy_drd, true);
		gs301_usbdrd_cr_clk(phy_drd, false);

		if (readl(sram) & PHY_SRAM_CON_INIT_DONE)
			return 0;
	}

	return -ETIMEDOUT;
}

static void gs301_usbdrd_combo_power_on(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *reg_pma = phy_drd->reg_pma;

	gs301_usbdrd_combo_reset(phy_drd, true);

	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG12,
			 DP_CONFIG12_TX_MPLL_EN, 0);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG13, 0,
			 DP_CONFIG13_TX_DISABLE | DP_CONFIG13_TX_RESET);

	gs301_usbdrd_rmw(reg_pma + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0, 0,
			 PHY_CONFIG0_SS_MPLLA_SSC_EN |
			 PHY_CONFIG0_PHY0_ANA_PWR_STABLE |
			 PHY_CONFIG0_PHY0_ANA_PWR_EN);
	fsleep(10);

	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_PHY_CONFIG2,
			 PHY_CONFIG2_PHY_TEST_POWERDOWN,
			 PHY_CONFIG2_PMA_PWR_EN | PHY_CONFIG2_PCS_PWR_EN |
			 PHY_CONFIG2_UPCS_PWR_EN | PHY_CONFIG2_UPCS_PWR_STABLE);

	gs301_usbdrd_rmw(reg_pma + EXYNOSAUTOV920_USB31DRD_PHY_CR_PARA_CON0, 0,
			 PHY_CR_PARA_CON0_PHY0_CR_PARA_SEL);

	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_PHY_SRAM_CON,
			 PHY_SRAM_CON_EXT_LD_DONE | PHY_SRAM_CON_BYPASS, 0);

	/* The reference resistor is calibrated before the reset ends */
	fsleep(30);

	gs301_usbdrd_combo_reset(phy_drd, false);
}

static int gs301_usbdrd_combo_boot(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *sram = phy_drd->reg_pma + GS301_USBDP_PHY_SRAM_CON;
	int i, ret;

	ret = gs301_usbdrd_wait_sram_init(phy_drd);
	if (ret)
		return ret;

	/* The PHY can miss the acknowledge until its firmware runs */
	for (i = 1; i <= 2; i++)
		gs301_usbdrd_cr_write(phy_drd,
				      GS301_CR_LANE(i, GS301_CR_RX_VCO_OVRD),
				      CR_RX_VCO_OVRD_EN);

	for (i = 0; i < GS301_CR_NUM_LANES; i++)
		gs301_usbdrd_cr_write(phy_drd,
				      GS301_CR_LANE(i, GS301_CR_TX_CAL),
				      CR_TX_CAL_SKIP_RTUNE);

	for (i = 0; i < GS301_CR_RTUNE_NUM; i++) {
		gs301_usbdrd_cr_write(phy_drd, GS301_CR_RTUNE_TXDN(i),
				      CR_RTUNE_VAL);
		gs301_usbdrd_cr_write(phy_drd, GS301_CR_RTUNE_TXUP(i),
				      CR_RTUNE_VAL);
	}

	gs301_usbdrd_cr_write(phy_drd, GS301_CR_MPLLA_CP_INT,
			      CR_MPLLA_CP_INT_VAL);

	gs301_usbdrd_rmw(sram, 0, PHY_SRAM_CON_EXT_LD_DONE);

	return gs301_usbdrd_wait_sram_init(phy_drd);
}

static const u16 gs301_usb_level_regs[GS301_NUM_USB_LEVELS] = {
	GS301_CR_SUP_LVL_OVRD,
	GS301_CR_TX_DP_CTRL,
	GS301_CR_TX_BOOST,
	GS301_CR_LANE(0, GS301_CR_TX_DP_BOOST),
	GS301_CR_LANE(1, GS301_CR_TX_DP_BOOST),
	GS301_CR_LANE(2, GS301_CR_TX_DP_BOOST),
	GS301_CR_LANE(3, GS301_CR_TX_DP_BOOST),
};

static int gs301_usbdrd_combo_tune(struct exynos5_usbdrd_phy *phy_drd)
{
	int i, ret;

	ret = gs301_usbdrd_cr_update(phy_drd, GS301_CR_SUP_LVL_OVRD,
				     CR_SUP_LVL_OVRD_TX_VBOOST,
				     CR_SUP_LVL_OVRD_TX_VBOOST_EN |
				     CR_SUP_LVL_OVRD_TX_VBOOST);
	if (ret)
		return ret;

	for (i = 0; i < GS301_CR_NUM_LANES; i++) {
		ret = gs301_usbdrd_cr_update(phy_drd,
					     GS301_CR_LANE(i, GS301_CR_TX_TERM),
					     CR_TX_TERM_CTRL,
					     CR_TX_TERM_EN |
					     FIELD_PREP(CR_TX_TERM_CTRL,
							CR_TX_TERM_44_OHM));
		if (ret)
			return ret;
	}

	return 0;
}

/* Tune the lanes of the side on which the cable is plugged in */
static int gs301_usbdrd_combo_tune_side(struct exynos5_usbdrd_phy *phy_drd)
{
	bool flip = phy_drd->orientation == TYPEC_ORIENTATION_REVERSE;
	int rx = flip ? 2 : 1;
	int tx = flip ? 3 : 0;
	int i, ret;
	u16 val;

	for (i = 0; i < GS301_RX_CAL_RETRIES; i++) {
		ret = gs301_usbdrd_cr_read(phy_drd,
					   GS301_CR_LANE(rx, GS301_CR_RX_STATUS),
					   &val);
		if (ret)
			return ret;

		if (val & CR_RX_STATUS_CAL_DONE)
			break;

		fsleep(1000);
	}

	if (i == GS301_RX_CAL_RETRIES)
		return -ETIMEDOUT;

	ret = gs301_usbdrd_cr_update(phy_drd,
				     GS301_CR_LANE(rx, GS301_CR_RX_LFPS),
				     CR_RX_LFPS_THRESHOLD, 0);
	if (ret)
		return ret;

	return gs301_usbdrd_cr_update(phy_drd,
				      GS301_CR_LANE(tx, GS301_CR_TX_BOOST), 0,
				      CR_TX_BOOST_IBOOST_EN |
				      CR_TX_BOOST_RBOOST);
}

/* Remember what gs301_dp_set_voltages() writes over */
static int gs301_usbdrd_combo_save_levels(struct exynos5_usbdrd_phy *phy_drd)
{
	int i, ret;

	for (i = 0; i < GS301_NUM_USB_LEVELS; i++) {
		ret = gs301_usbdrd_cr_read(phy_drd, gs301_usb_level_regs[i],
					   &phy_drd->usb_levels[i]);
		if (ret)
			return ret;
	}

	return 0;
}

/* DisplayPort has its own levels on what it shares with USB, so set USB's again */
static int gs301_usbdrd_combo_after_dp(struct exynos5_usbdrd_phy *phy_drd)
{
	int i, ret;

	for (i = 0; i < GS301_NUM_USB_LEVELS; i++) {
		ret = gs301_usbdrd_cr_write(phy_drd, gs301_usb_level_regs[i],
					    phy_drd->usb_levels[i]);
		if (ret)
			return ret;
	}

	gs301_usbdrd_rmw(phy_drd->reg_pma + GS301_USBDP_DP_CONFIG12,
			 DP_CONFIG12_TX_MPLL_EN, 0);

	ret = gs301_usbdrd_combo_tune(phy_drd);
	if (ret)
		return ret;

	/* Only lane 0 was changed, and USB sends there on this side */
	if (phy_drd->orientation == TYPEC_ORIENTATION_REVERSE)
		return 0;

	return gs301_usbdrd_cr_update(phy_drd,
				      GS301_CR_LANE(0, GS301_CR_TX_BOOST), 0,
				      CR_TX_BOOST_IBOOST_EN |
				      CR_TX_BOOST_RBOOST);
}

static void gs301_usbdrd_combo_route(struct exynos5_usbdrd_phy *phy_drd,
				     u32 mux)
{
	bool flip = phy_drd->orientation == TYPEC_ORIENTATION_REVERSE;
	void __iomem *cfg = phy_drd->reg_tca + GS301_TCA_SYSMODE_CFG;

	gs301_usbdrd_rmw(phy_drd->reg_pma + GS301_USBDP_TCA_CONFIG,
			 TCA_CONFIG_TYPEC_FLIP_INVERT,
			 flip ? TCA_CONFIG_TYPEC_FLIP_INVERT : 0);

	/* The controller never acknowledges a switch, so do not wait for it */
	gs301_usbdrd_rmw(phy_drd->reg_tca + GS301_TCA_GCFG, TCA_GCFG_OP_MODE,
			 FIELD_PREP(TCA_GCFG_OP_MODE, TCA_OP_MODE_SYSCONFIG));

	gs301_usbdrd_rmw(cfg, 0, TCA_SYSMODE_CFG_TYPEC_DISABLE);
	udelay(1);
	gs301_usbdrd_rmw(cfg, TCA_SYSMODE_CFG_TYPEC_CONN_MODE,
			 FIELD_PREP(TCA_SYSMODE_CFG_TYPEC_CONN_MODE, mux));
	udelay(1);
	gs301_usbdrd_rmw(cfg, TCA_SYSMODE_CFG_TYPEC_DISABLE, 0);
}

static void gs301_usbdrd_combo_power_off(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *reg_pma = phy_drd->reg_pma;

	gs301_usbdrd_combo_reset(phy_drd, true);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_PHY_CONFIG2, 0,
			 PHY_CONFIG2_PHY_TEST_POWERDOWN);
	gs301_usbdrd_rmw(reg_pma + EXYNOSAUTOV920_USB31DRD_PHY_CONFIG0,
			 PHY_CONFIG0_PHY0_ANA_PWR_EN, 0);
}

static int gs301_usbdrd_pipe3_init(struct exynos5_usbdrd_phy *phy_drd)
{
	int ret;

	guard(mutex)(&phy_drd->phy_mutex);

	gs301_usbdrd_combo_power_on(phy_drd);

	ret = gs301_usbdrd_combo_boot(phy_drd);
	if (ret)
		goto err_power_off;

	ret = gs301_usbdrd_combo_save_levels(phy_drd);
	if (ret)
		goto err_power_off;

	ret = gs301_usbdrd_combo_tune(phy_drd);
	if (ret)
		goto err_power_off;

	/* The TCA waits for DisplayPort to release the lanes */
	gs301_usbdrd_rmw(phy_drd->reg_pma + GS301_USBDP_DP_CONFIG19, 0,
			 DP_CONFIG19_DPALT_DISABLE_ACK);

	ret = gs301_usbdrd_combo_tune_side(phy_drd);
	if (ret)
		goto err_power_off;

	gs301_usbdrd_combo_route(phy_drd, phy_drd->tca_mux);

	phy_drd->pipe3_on = true;
	phy_drd->dp_reroute = true;

	return 0;

err_power_off:
	dev_err(phy_drd->dev, "failed to start the SuperSpeed PHY: %d\n", ret);
	gs301_usbdrd_combo_power_off(phy_drd);

	return ret;
}

static void gs301_usbdrd_pipe3_exit(struct exynos5_usbdrd_phy *phy_drd)
{
	guard(mutex)(&phy_drd->phy_mutex);

	phy_drd->pipe3_on = false;
	gs301_usbdrd_combo_power_off(phy_drd);
}

static int gs301_usbdrd_orien_sw_set(struct typec_switch_dev *sw,
				     enum typec_orientation orientation)
{
	struct exynos5_usbdrd_phy *phy_drd = typec_switch_get_drvdata(sw);
	int ret;

	guard(mutex)(&phy_drd->phy_mutex);

	if (orientation == TYPEC_ORIENTATION_NONE ||
	    orientation == phy_drd->orientation)
		return 0;

	phy_drd->orientation = orientation;

	if (!phy_drd->pipe3_on)
		return 0;

	ret = gs301_usbdrd_combo_tune_side(phy_drd);
	if (ret)
		return ret;

	gs301_usbdrd_combo_route(phy_drd, phy_drd->tca_mux);

	return 0;
}

static int gs301_usbdrd_mode_sw_set(struct typec_mux_dev *mux,
				    struct typec_mux_state *state)
{
	struct exynos5_usbdrd_phy *phy_drd = typec_mux_get_drvdata(mux);
	u32 tca_mux;

	if (state->mode == TYPEC_STATE_SAFE) {
		tca_mux = TCA_MUX_NC;
	} else if (state->mode == TYPEC_STATE_USB) {
		tca_mux = TCA_MUX_USB31;
	} else if (state->alt && state->alt->svid == USB_TYPEC_DP_SID) {
		switch (state->mode) {
		case TYPEC_DP_STATE_C:
		case TYPEC_DP_STATE_E:
			tca_mux = TCA_MUX_DP;
			break;
		case TYPEC_DP_STATE_D:
			tca_mux = TCA_MUX_USB31_DP;
			break;
		default:
			return -EOPNOTSUPP;
		}
	} else {
		return 0;
	}

	guard(mutex)(&phy_drd->phy_mutex);

	phy_drd->tca_mux = tca_mux;

	if (phy_drd->pipe3_on)
		gs301_usbdrd_combo_route(phy_drd, tca_mux);

	return 0;
}

/* Settings of the DisplayPort PLL for a reference clock of 38.4 MHz */
struct gs301_dp_pll {
	unsigned int link_rate;
	u32 ssc_peak;
	u32 ssc_stepsize;
	u16 fracn_quot;
	u16 multiplier;
	u8 cp_int_gs;
	u8 cp_prop;
	u8 freq_vco;
	u8 tx_clk_div;
	u8 v2i;
};

static const struct gs301_dp_pll gs301_dp_plls[] = {
	{
		.link_rate	= 1620,
		.ssc_peak	= 0xd800,
		.ssc_stepsize	= 0x16ae1,
		.fracn_quot	= 0xc000,
		.multiplier	= 0x130,
		.cp_int_gs	= 0x41,
		.cp_prop	= 0x1c,
		.freq_vco	= 3,
		.tx_clk_div	= 2,
		.v2i		= 2,
	}, {
		.link_rate	= 2700,
		.ssc_peak	= 0xb400,
		.ssc_stepsize	= 0x12e66,
		.fracn_quot	= 0xa000,
		.multiplier	= 0x0f8,
		.cp_int_gs	= 0x43,
		.cp_prop	= 0x14,
		.freq_vco	= 3,
		.tx_clk_div	= 1,
		.v2i		= 3,
	}, {
		.link_rate	= 5400,
		.ssc_peak	= 0xb400,
		.ssc_stepsize	= 0x12e66,
		.fracn_quot	= 0xa000,
		.multiplier	= 0x0f8,
		.cp_int_gs	= 0x43,
		.cp_prop	= 0x14,
		.freq_vco	= 3,
		.tx_clk_div	= 0,
		.v2i		= 3,
	}, {
		.link_rate	= 8100,
		.ssc_peak	= 0x10e00,
		.ssc_stepsize	= 0x1c59a,
		.fracn_quot	= 0xf000,
		.multiplier	= 0x184,
		.cp_int_gs	= 0x43,
		.cp_prop	= 0x19,
		.freq_vco	= 2,
		.tx_clk_div	= 0,
		.v2i		= 3,
	},
};

struct gs301_dp_eq {
	u8 main;
	u8 post;
};

/* Indexed by voltage swing and pre-emphasis */
static const struct gs301_dp_eq gs301_dp_eq_hbr[4][4] = {
	{ { 21, 0 }, { 26, 5 }, { 31, 10 }, { 41, 20 } },
	{ { 31, 0 }, { 38, 7 }, { 46, 15 } },
	{ { 43, 0 }, { 52, 9 } },
	{ { 62, 0 } },
};

static const struct gs301_dp_eq gs301_dp_eq_hbr2[4][4] = {
	{ { 21, 0 }, { 25, 4 }, { 29, 8 }, { 35, 14 } },
	{ { 31, 0 }, { 37, 6 }, { 42, 11 } },
	{ { 43, 0 }, { 51, 8 } },
	{ { 62, 0 } },
};

static const struct gs301_dp_pll *gs301_dp_find_pll(unsigned int link_rate)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(gs301_dp_plls); i++) {
		if (gs301_dp_plls[i].link_rate == link_rate)
			return &gs301_dp_plls[i];
	}

	return NULL;
}

static void gs301_dp_set_pstate(struct exynos5_usbdrd_phy *phy_drd,
				unsigned int lanes)
{
	u32 pstate = 0;
	int i;

	for (i = lanes; i < GS301_DP_MAX_LANES; i++)
		pstate |= DP_TX_PSTATE_P2 << (i * 2);

	gs301_usbdrd_rmw(phy_drd->reg_pma + GS301_USBDP_DP_CONFIG11,
			 DP_CONFIG11_TX_PSTATE,
			 FIELD_PREP(DP_CONFIG11_TX_PSTATE, pstate));
}

static void gs301_dp_disable_lanes(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *reg_pma = phy_drd->reg_pma;

	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG13, 0,
			 DP_CONFIG13_TX_RESET);
	gs301_dp_set_pstate(phy_drd, 0);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG13,
			 DP_CONFIG13_TX_RESET, DP_CONFIG13_TX_DISABLE);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG19, 0,
			 DP_CONFIG19_DPALT_DISABLE_ACK);
}

static int gs301_dp_update_lanes(struct exynos5_usbdrd_phy *phy_drd,
				 unsigned int lanes)
{
	void __iomem *cfg = phy_drd->reg_pma + GS301_USBDP_DP_CONFIG12;
	u32 mask = GENMASK(lanes - 1, 0);
	int ret;
	u32 reg;

	gs301_usbdrd_rmw(cfg, DP_CONFIG12_TX_REQ,
			 FIELD_PREP(DP_CONFIG12_TX_REQ, mask));

	ret = readl_poll_timeout(cfg, reg,
				 !(FIELD_GET(DP_CONFIG12_TX_REQ, reg) & mask),
				 10, GS301_DP_ACK_TIMEOUT_US);
	if (ret)
		return ret;

	/* Vendor CAL waits for ACK to deassert after the request clears. */
	return readl_poll_timeout(cfg, reg, !(reg & DP_CONFIG12_TX_ACK),
				 10, GS301_DP_ACK_TIMEOUT_US);
}

static int gs301_dp_set_rate(struct exynos5_usbdrd_phy *phy_drd,
			     const struct phy_configure_opts_dp *dp)
{
	const struct gs301_dp_pll *pll = gs301_dp_find_pll(dp->link_rate);
	void __iomem *reg_pma = phy_drd->reg_pma;
	u32 lanes = GENMASK(dp->lanes - 1, 0);
	int ret;

	gs301_dp_disable_lanes(phy_drd);

	/* Twice the bias for the charge pump, for less jitter */
	ret = gs301_usbdrd_cr_write(phy_drd, GS301_CR_MPLLA_CP_INT,
				    CR_MPLLA_CP_INT_VAL |
				    CR_MPLLA_CP_INT_MPLLB_REF);
	if (ret)
		return ret;

	writel(FIELD_PREP(DP_CONFIG1_CP_INT, DP_CP_INT_VAL) |
	       FIELD_PREP(DP_CONFIG1_CP_INT_GS, pll->cp_int_gs) |
	       FIELD_PREP(DP_CONFIG1_CP_PROP, pll->cp_prop) |
	       FIELD_PREP(DP_CONFIG1_CP_PROP_GS, DP_CP_PROP_GS_VAL),
	       reg_pma + GS301_USBDP_DP_CONFIG1);
	writel(DP_CONFIG2_DIV5_CLK_EN | DP_CONFIG2_FRACN_CFG_UPDATE |
	       DP_CONFIG2_FRACN_EN | FIELD_PREP(DP_CONFIG2_FRACN_DEN, 1),
	       reg_pma + GS301_USBDP_DP_CONFIG2);
	writel(FIELD_PREP(DP_CONFIG3_FRACN_QUOT, pll->fracn_quot),
	       reg_pma + GS301_USBDP_DP_CONFIG3);
	writel(FIELD_PREP(DP_CONFIG4_FREQ_VCO, pll->freq_vco) |
	       FIELD_PREP(DP_CONFIG4_MULTIPLIER, pll->multiplier) |
	       DP_CONFIG4_PMIX_EN | (dp->ssc ? DP_CONFIG4_SSC_EN : 0),
	       reg_pma + GS301_USBDP_DP_CONFIG4);

	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG5, DP_CONFIG5_SSC_PEAK,
			 dp->ssc ? pll->ssc_peak : 0);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG6,
			 DP_CONFIG6_SSC_STEPSIZE,
			 dp->ssc ? pll->ssc_stepsize : 0);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG7,
			 DP_CONFIG7_SSC_UP_SPREAD | DP_CONFIG7_TX_CLK_DIV |
			 DP_CONFIG7_V2I | DP_CONFIG7_WORD_DIV2_EN,
			 FIELD_PREP(DP_CONFIG7_TX_CLK_DIV, pll->tx_clk_div) |
			 FIELD_PREP(DP_CONFIG7_V2I, pll->v2i) |
			 DP_CONFIG7_REF_CLK_EN);

	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG17, 0,
			 DP_CONFIG17_DCC_BYP_AC_CAP);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG13, lanes, 0);
	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG19,
			 DP_CONFIG19_DPALT_DISABLE_ACK, 0);

	gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG12,
			 DP_CONFIG12_TX_WIDTH | DP_CONFIG12_TX_MPLL_EN,
			 FIELD_PREP(DP_CONFIG12_TX_WIDTH,
				    GENMASK(dp->lanes * 2 - 1, 0)) |
			 FIELD_PREP(DP_CONFIG12_TX_MPLL_EN, lanes));

	return gs301_dp_update_lanes(phy_drd, dp->lanes);
}

/* The lanes only acknowledge this once the link uses the clock of the PLL */
static int gs301_dp_set_lanes(struct exynos5_usbdrd_phy *phy_drd,
			      const struct phy_configure_opts_dp *dp)
{
	int ret;

	gs301_dp_set_pstate(phy_drd, dp->lanes);

	ret = gs301_dp_update_lanes(phy_drd, dp->lanes);
	if (ret)
		return ret;

	if (dp->link_rate > DP_LINK_RATE_RBR)
		gs301_usbdrd_rmw(phy_drd->reg_pma + GS301_USBDP_DP_CONFIG17,
				 DP_CONFIG17_DCC_BYP_AC_CAP, 0);

	return 0;
}

static int gs301_dp_set_voltages(struct exynos5_usbdrd_phy *phy_drd,
				 const struct phy_configure_opts_dp *dp)
{
	bool hbr2 = dp->link_rate > DP_LINK_RATE_HBR;
	void __iomem *reg_pma = phy_drd->reg_pma;
	const struct gs301_dp_eq *eq;
	int i, ret;

	ret = gs301_usbdrd_cr_write(phy_drd, GS301_CR_SUP_LVL_OVRD,
				    CR_SUP_LVL_OVRD_TX_VBOOST_EN |
				    FIELD_PREP(CR_SUP_LVL_OVRD_TX_VBOOST,
					       CR_TX_VBOOST_DP));
	if (ret)
		return ret;

	for (i = 0; i < dp->lanes; i++) {
		if (hbr2)
			eq = &gs301_dp_eq_hbr2[dp->voltage[i]][dp->pre[i]];
		else
			eq = &gs301_dp_eq_hbr[dp->voltage[i]][dp->pre[i]];

		gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG8,
				 DP_CONFIG8_10_EQ(i), eq->main << (i * 8));
		gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG9,
				 DP_CONFIG8_10_EQ(i), eq->post << (i * 8));
		gs301_usbdrd_rmw(reg_pma + GS301_USBDP_DP_CONFIG10,
				 DP_CONFIG8_10_EQ(i), 0);

		ret = gs301_usbdrd_cr_write(phy_drd,
					    GS301_CR_LANE(i, GS301_CR_TX_DP_BOOST),
					    hbr2 ? CR_TX_DP_BOOST_HBR2 :
						   CR_TX_DP_BOOST_HBR);
		if (ret)
			return ret;
	}

	ret = gs301_usbdrd_cr_write(phy_drd, GS301_CR_TX_DP_CTRL,
				    CR_TX_DP_CTRL_VAL);
	if (ret)
		return ret;

	ret = gs301_usbdrd_cr_write(phy_drd, GS301_CR_TX_BOOST, 0);
	if (ret)
		return ret;

	return gs301_dp_update_lanes(phy_drd, dp->lanes);
}

static int gs301_usbdrd_phy_validate(struct phy *phy, enum phy_mode mode,
				     int submode, union phy_configure_opts *opts)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	const struct phy_configure_opts_dp *dp = &opts->dp;
	int i;

	if (inst->phy_cfg->id != EXYNOS5_DRDPHY_PIPE3 || mode != PHY_MODE_DP)
		return -EINVAL;

	if (dp->lanes != 1 && dp->lanes != 2 && dp->lanes != 4)
		return -EINVAL;

	if (!gs301_dp_find_pll(dp->link_rate))
		return -EINVAL;

	if (!dp->set_voltages)
		return 0;

	for (i = 0; i < dp->lanes; i++) {
		if (dp->voltage[i] > 3 || dp->pre[i] > 3 - dp->voltage[i])
			return -EINVAL;
	}

	return 0;
}

static int gs301_usbdrd_phy_configure(struct phy *phy,
				      union phy_configure_opts *opts)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	const struct phy_configure_opts_dp *dp = &opts->dp;
	int ret;

	ret = gs301_usbdrd_phy_validate(phy, PHY_MODE_DP, 0, opts);
	if (ret)
		return ret;

	guard(mutex)(&phy_drd->phy_mutex);

	if (!phy_drd->dp_on || !phy_drd->pipe3_on)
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

	if (dp->set_voltages)
		return gs301_dp_set_voltages(phy_drd, dp);

	return 0;
}

static int gs301_dp_max_lanes(struct exynos5_usbdrd_phy *phy_drd)
{
	switch (phy_drd->tca_mux) {
	case TCA_MUX_DP:
		return 4;
	case TCA_MUX_USB31_DP:
		return 2;
	default:
		return 0;
	}
}

static int gs301_usbdrd_phy_set_mode(struct phy *phy, enum phy_mode mode,
				     int submode)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	if (inst->phy_cfg->id != EXYNOS5_DRDPHY_PIPE3)
		return 0;

	/* The USB controller sets its mode on the same PHY */
	if (mode != PHY_MODE_DP && mode != PHY_MODE_INVALID)
		return 0;

	guard(mutex)(&phy_drd->phy_mutex);

	phy_drd->dp_on = mode == PHY_MODE_DP && phy_drd->pipe3_on;

	if (!phy_drd->pipe3_on)
		return mode == PHY_MODE_DP ? -EAGAIN : 0;

	if (mode == PHY_MODE_INVALID) {
		gs301_usbdrd_rmw(phy_drd->reg_pma + GS301_USBDP_DP_AUX_CONFIG0,
				 DP_AUX_CONFIG0_AUX_PWDNB, 0);
		gs301_dp_disable_lanes(phy_drd);

		return gs301_usbdrd_combo_after_dp(phy_drd);
	}

	phy_set_bus_width(phy, gs301_dp_max_lanes(phy_drd));

	/* Equalization fails if the lanes were routed before the PHY started */
	if (phy_drd->dp_reroute) {
		gs301_usbdrd_combo_route(phy_drd, TCA_MUX_NC);
		gs301_usbdrd_combo_route(phy_drd, phy_drd->tca_mux);
		phy_drd->dp_reroute = false;
	}

	gs301_usbdrd_rmw(phy_drd->reg_pma + GS301_USBDP_DP_AUX_CONFIG0, 0,
			 DP_AUX_CONFIG0_AUX_PWDNB);

	return 0;
}

static int gs301_usbdrd_link_on(struct exynos5_usbdrd_phy *phy_drd)
{
	void __iomem *regs_base = phy_drd->reg_phy;
	int i, ret;
	u32 reg;

	for (i = 0; i < phy_drd->drv_data->n_phy_cfg; i++)
		exynos5_usbdrd_phy_isol(&phy_drd->phys[i], false);

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	reg = readl(regs_base + EXYNOS850_DRD_LINKCTRL);
	reg |= LINKCTRL_BUS_FILTER_BYPASS;
	writel(reg, regs_base + EXYNOS850_DRD_LINKCTRL);

	reg = readl(regs_base + EXYNOS2200_DRD_CLKRST);
	reg |= CLKRST_LINK_SW_RST;
	writel(reg, regs_base + EXYNOS2200_DRD_CLKRST);
	fsleep(10);

	exynos2200_usbdrd_link_init(phy_drd);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static void gs301_usbdrd_utmi_exit(struct exynos5_usbdrd_phy *phy_drd)
{
	phy_exit(phy_drd->hs_phy);
}

static int gs301_usbdrd_phy_init(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);
	int ret;

	ret = clk_bulk_prepare_enable(phy_drd->drv_data->n_clks, phy_drd->clks);
	if (ret)
		return ret;

	/* The PHY can still run from an earlier use */
	inst->phy_cfg->phy_isol(inst, true);
	inst->phy_cfg->phy_isol(inst, false);

	exynos2200_usbdrd_link_init(phy_drd);
	exynos2200_usbdrd_link_attach_detach_pipe3_phy(inst);

	ret = inst->phy_cfg->phy_init(phy_drd);
	if (ret)
		clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks,
					   phy_drd->clks);

	return ret;
}

static int gs301_usbdrd_phy_exit(struct phy *phy)
{
	struct phy_usb_instance *inst = phy_get_drvdata(phy);
	struct exynos5_usbdrd_phy *phy_drd = to_usbdrd_phy(inst);

	inst->phy_cfg->phy_exit(phy_drd);

	clk_bulk_disable_unprepare(phy_drd->drv_data->n_clks, phy_drd->clks);

	return 0;
}

static const struct phy_ops gs301_usbdrd_phy_ops = {
	.init		= gs301_usbdrd_phy_init,
	.exit		= gs301_usbdrd_phy_exit,
	.set_mode	= gs301_usbdrd_phy_set_mode,
	.configure	= gs301_usbdrd_phy_configure,
	.validate	= gs301_usbdrd_phy_validate,
	.owner		= THIS_MODULE,
};

static const struct exynos5_usbdrd_phy_config phy_cfg_gs301[] = {
	{
		.id		= EXYNOS5_DRDPHY_UTMI,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= exynos2200_usbdrd_utmi_init,
		.phy_exit	= gs301_usbdrd_utmi_exit,
	},
	{
		.id		= EXYNOS5_DRDPHY_PIPE3,
		.phy_isol	= exynos5_usbdrd_phy_isol,
		.phy_init	= gs301_usbdrd_pipe3_init,
		.phy_exit	= gs301_usbdrd_pipe3_exit,
	},
};

static const struct exynos5_usbdrd_phy_drvdata gs301_usb31drd_phy = {
	.phy_cfg			= phy_cfg_gs301,
	.n_phy_cfg			= ARRAY_SIZE(phy_cfg_gs301),
	.phy_ops			= &gs301_usbdrd_phy_ops,
	.link_on			= gs301_usbdrd_link_on,
	.orien_sw_set			= gs301_usbdrd_orien_sw_set,
	.mode_sw_set			= gs301_usbdrd_mode_sw_set,
	.pmu_offset_usbdrd0_phy		= GS101_PHY_CTRL_USB20,
	.pmu_offset_usbdrd0_phy_ss	= GS101_PHY_CTRL_USBDP,
	.clk_names			= gs301_clk_names,
	.n_clks				= ARRAY_SIZE(gs301_clk_names),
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
		.compatible = "samsung,exynos5515-usbdrd-phy",
		.data = &exynos5515_usbdrd_phy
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

	drv_data = of_device_get_match_data(dev);
	if (!drv_data)
		return -EINVAL;
	phy_drd->drv_data = drv_data;

	ret = devm_mutex_init(dev, &phy_drd->phy_mutex);
	if (ret)
		return ret;

	if (of_property_present(dev->of_node, "reg-names")) {
		void __iomem *reg;

		reg = devm_platform_ioremap_resource_byname(pdev, "phy");
		if (IS_ERR(reg))
			return PTR_ERR(reg);
		phy_drd->reg_phy = reg;

		if (of_property_match_string(node, "reg-names", "pcs") >= 0) {
			reg = devm_platform_ioremap_resource_byname(pdev, "pcs");
			if (IS_ERR(reg))
				return PTR_ERR(reg);
			phy_drd->reg_pcs = reg;
		}

		reg = devm_platform_ioremap_resource_byname(pdev, "pma");
		if (IS_ERR(reg))
			return PTR_ERR(reg);
		phy_drd->reg_pma = reg;

		if (of_property_match_string(node, "reg-names", "tca") >= 0) {
			reg = devm_platform_ioremap_resource_byname(pdev, "tca");
			if (IS_ERR(reg))
				return PTR_ERR(reg);
			phy_drd->reg_tca = reg;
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

	reg_pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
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

	phy_drd->tca_mux = TCA_MUX_USB31;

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

	/* The controller cannot be accessed while its PHY is isolated */
	if (drv_data->link_on) {
		ret = drv_data->link_on(phy_drd);
		if (ret)
			return dev_err_probe(dev, ret,
					     "Failed to start the link\n");
	}

	phy_provider = devm_of_phy_provider_register(dev,
						     exynos5_usbdrd_phy_xlate);
	if (IS_ERR(phy_provider))
		return dev_err_probe(phy_drd->dev, PTR_ERR(phy_provider),
				     "Failed to register phy provider\n");

	return 0;
}

static int exynos5_usbdrd_phy_suspend(struct device *dev)
{
	struct exynos5_usbdrd_phy *phy_drd = dev_get_drvdata(dev);
	int i;

	if (!phy_drd->drv_data->link_on)
		return 0;

	for (i = 0; i < phy_drd->drv_data->n_phy_cfg; i++)
		exynos5_usbdrd_phy_isol(&phy_drd->phys[i], true);

	return 0;
}

static int exynos5_usbdrd_phy_resume(struct device *dev)
{
	struct exynos5_usbdrd_phy *phy_drd = dev_get_drvdata(dev);

	if (!phy_drd->drv_data->link_on)
		return 0;

	return phy_drd->drv_data->link_on(phy_drd);
}

static DEFINE_SIMPLE_DEV_PM_OPS(exynos5_usbdrd_phy_pm_ops,
				exynos5_usbdrd_phy_suspend,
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
