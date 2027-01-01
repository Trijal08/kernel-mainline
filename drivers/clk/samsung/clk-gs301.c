// SPDX-License-Identifier: GPL-2.0-only
/*
 * Common Clock Framework support for Google GS301 (Tensor G3) and GS401
 * (Tensor G4).
 *
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 */

#include <linux/clk-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <dt-bindings/clock/google,gs301.h>

#include "clk.h"
#include "clk-exynos-arm64.h"
#include "clk-pll.h"

#define CLKS_NR_TOP	(CLK_GOUT_CMU_TPU_TPUCTL + 1)
#define CLKS_NR_APM	(CLK_APM_PLL_DIV16_APM + 1)
#define CLKS_NR_HSI0	(CLK_GOUT_HSI0_USI4 + 1)
#define CLKS_NR_HSI2	(CLK_GOUT_HSI2_SR_HCI_SW_RST_PULSE_CLK + 1)
#define CLKS_NR_MISC	(CLK_GOUT_MISC_XIU_D0_MISC_ACLK + 1)
#define CLKS_NR_PERIC0	(CLK_GOUT_PERIC0_SYSREG_PERIC0_PCLK + 1)
#define CLKS_NR_PERIC1	(CLK_GOUT_PERIC1_SYSREG_PERIC1_PCLK + 1)
#define CLKS_NR_DPUB	(CLK_GOUT_DPUB_SYSREG_DPUB_PCLK + 1)
#define CLKS_NR_HSI1	(CLK_GOUT_HSI1_XIU_P_HSI1_ACLK + 1)
#define CLKS_NR_MFC	(CLK_GOUT_MFC_SYSREG_MFC_PCLK + 1)

#define GS301_GATE_DBG_OFFSET	0x4000
#define GS301_DRCG_EN_OFFSET	0x0104
#define GS301_MEMCLK_OFFSET	0x0108

#define TOP_OSCCLK		"gs301_top_oscclk"
#define APM_OSCCLK		"gs301_apm_oscclk"
#define HSI0_OSCCLK		"gs301_hsi0_oscclk"
#define HSI0_BUS		"gs301_hsi0_bus"
#define HSI0_DPGTC		"gs301_hsi0_dpgtc"
#define HSI0_USB32DRD		"gs301_hsi0_usb32drd"
#define HSI0_USBDPDBG		"gs301_hsi0_usbdpdbg"
#define HSI0_PERI		"gs301_hsi0_peri"
#define HSI2_OSCCLK		"gs301_hsi2_oscclk"
#define HSI2_BUS		"gs301_hsi2_bus"
#define HSI2_PCIE		"gs301_hsi2_pcie"
#define HSI2_UFS		"gs301_hsi2_ufs"
#define HSI2_MMC		"gs301_hsi2_mmc"
#define MISC_OSCCLK		"gs301_misc_oscclk"
#define MISC_BUS		"gs301_misc_bus"
#define MISC_SSS		"gs301_misc_sss"
#define PERIC0_OSCCLK		"gs301_peric0_oscclk"
#define PERIC0_BUS		"gs301_peric0_bus"
#define PERIC0_IP		"gs301_peric0_ip"
#define PERIC1_OSCCLK		"gs301_peric1_oscclk"
#define PERIC1_BUS		"gs301_peric1_bus"
#define PERIC1_IP		"gs301_peric1_ip"

struct gs301_cmu_input {
	const char *name;
	const char *fw_name;
};

struct gs301_cmu_data {
	struct samsung_cmu_info cmu;
	const struct gs301_cmu_input *inputs;
	unsigned int nr_inputs;
};

static const unsigned long drcg_memclk_sysreg[] __initconst = {
	GS301_DRCG_EN_OFFSET,
	GS301_MEMCLK_OFFSET,
};

static const unsigned long drcg_sysreg[] __initconst = {
	GS301_DRCG_EN_OFFSET,
};

/* Register offset definitions for CMU_TOP (0x26040000) */
#define PLL_LOCKTIME_PLL_LF_MIF				0x0000
#define PLL_LOCKTIME_PLL_SHARED0			0x0004
#define PLL_LOCKTIME_PLL_SHARED1			0x0008
#define PLL_LOCKTIME_PLL_SHARED2			0x000c
#define PLL_LOCKTIME_PLL_SHARED3			0x0010
#define PLL_LOCKTIME_PLL_SPARE				0x0014
#define PLL_CON3_PLL_LF_MIF				0x010c
#define PLL_CON0_PLL_SHARED0				0x0140
#define PLL_CON3_PLL_SHARED0				0x014c
#define PLL_CON0_PLL_SHARED1				0x0180
#define PLL_CON3_PLL_SHARED1				0x018c
#define PLL_CON0_PLL_SHARED2				0x01c0
#define PLL_CON3_PLL_SHARED2				0x01cc
#define PLL_CON0_PLL_SHARED3				0x0200
#define PLL_CON3_PLL_SHARED3				0x020c
#define PLL_CON0_PLL_SPARE				0x0240
#define PLL_CON3_PLL_SPARE				0x024c
#define CMU_CMU_TOP_CONTROLLER_OPTION			0x0800
#define CLKOUT_CON_BLK_CMU_CMU_TOP_CLKOUT0		0x0810
#define CMU_HCHGEN_CLKMUX				0x0850
#define CLK_CON_MUX_MUX_CLKCMU_AUR_AUR			0x1000
#define CLK_CON_MUX_MUX_CLKCMU_AUR_AURCTL		0x1004
#define CLK_CON_MUX_MUX_CLKCMU_AUR_NOC			0x1008
#define CLK_CON_MUX_MUX_CLKCMU_BW_NOC			0x100c
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK0			0x1010
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK1			0x1014
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK2			0x1018
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK3			0x101c
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK4			0x1020
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK5			0x1024
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK6			0x1028
#define CLK_CON_MUX_MUX_CLKCMU_CIS_CLK7			0x102c
#define CLK_CON_MUX_MUX_CLKCMU_CMU_BOOST		0x1030
#define CLK_CON_MUX_MUX_CLKCMU_CMU_BOOST_OPTION1	0x1034
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL0_BCI_SWITCH	0x1038
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL0_CPU_SWITCH	0x103c
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL0_DBG		0x1040
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL0_DSU_SWITCH	0x1044
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL1_SWITCH		0x1048
#define CLK_CON_MUX_MUX_CLKCMU_CPUCL2_SWITCH		0x104c
#define CLK_CON_MUX_MUX_CLKCMU_DPUB_DSIM		0x1050
#define CLK_CON_MUX_MUX_CLKCMU_DPUB_NOC			0x1054
#define CLK_CON_MUX_MUX_CLKCMU_DPUF0_NOC		0x1058
#define CLK_CON_MUX_MUX_CLKCMU_DPUF1_NOC		0x105c
#define CLK_CON_MUX_MUX_CLKCMU_EH_NOC			0x1060
#define CLK_CON_MUX_MUX_CLKCMU_G2D_G2D			0x1064
#define CLK_CON_MUX_MUX_CLKCMU_G2D_JPEG			0x1068
#define CLK_CON_MUX_MUX_CLKCMU_G3D_GLB			0x106c
#define CLK_CON_MUX_MUX_CLKCMU_G3D_NOCD			0x1070
#define CLK_CON_MUX_MUX_CLKCMU_G3D_SWITCH		0x1074
#define CLK_CON_MUX_MUX_CLKCMU_G3D_TRACE		0x1078
#define CLK_CON_MUX_MUX_CLKCMU_GDC_GDC0			0x107c
#define CLK_CON_MUX_MUX_CLKCMU_GDC_GDC1			0x1080
#define CLK_CON_MUX_MUX_CLKCMU_GDC_LME			0x1084
#define CLK_CON_MUX_MUX_CLKCMU_GSE_NOC			0x1088
#define CLK_CON_MUX_MUX_CLKCMU_HSI0_DPGTC		0x108c
#define CLK_CON_MUX_MUX_CLKCMU_HSI0_DPOSC		0x1090
#define CLK_CON_MUX_MUX_CLKCMU_HSI0_NOC			0x1094
#define CLK_CON_MUX_MUX_CLKCMU_HSI0_PERI		0x1098
#define CLK_CON_MUX_MUX_CLKCMU_HSI0_USB32DRD		0x109c
#define CLK_CON_MUX_MUX_CLKCMU_HSI0_USBDPDBG		0x10a0
#define CLK_CON_MUX_MUX_CLKCMU_HSI1_NOC			0x10a4
#define CLK_CON_MUX_MUX_CLKCMU_HSI1_PCIE		0x10a8
#define CLK_CON_MUX_MUX_CLKCMU_HSI2_MMC_CARD		0x10ac
#define CLK_CON_MUX_MUX_CLKCMU_HSI2_NOC			0x10b0
#define CLK_CON_MUX_MUX_CLKCMU_HSI2_PCIE		0x10b4
#define CLK_CON_MUX_MUX_CLKCMU_HSI2_UFS_EMBD		0x10b8
#define CLK_CON_MUX_MUX_CLKCMU_ISPFE_NOC		0x10bc
#define CLK_CON_MUX_MUX_CLKCMU_MCSC_NOC			0x10c0
#define CLK_CON_MUX_MUX_CLKCMU_MFC_MFC			0x10c4
#define CLK_CON_MUX_MUX_CLKCMU_MIF_NOCP			0x10c8
#define CLK_CON_MUX_MUX_CLKCMU_MIF_SWITCH		0x10cc
#define CLK_CON_MUX_MUX_CLKCMU_MISC_NOC			0x10d0
#define CLK_CON_MUX_MUX_CLKCMU_MISC_SC			0x10d4
#define CLK_CON_MUX_MUX_CLKCMU_NOCL0_NOC		0x10d8
#define CLK_CON_MUX_MUX_CLKCMU_NOCL1A_NOC		0x10dc
#define CLK_CON_MUX_MUX_CLKCMU_NOCL1B_NOC		0x10e0
#define CLK_CON_MUX_MUX_CLKCMU_NOCL2AA_NOC		0x10e4
#define CLK_CON_MUX_MUX_CLKCMU_NOCL2AB_NOC		0x10e8
#define CLK_CON_MUX_MUX_CLKCMU_PERIC0_IP		0x10ec
#define CLK_CON_MUX_MUX_CLKCMU_PERIC0_NOC		0x10f0
#define CLK_CON_MUX_MUX_CLKCMU_PERIC1_IP		0x10f4
#define CLK_CON_MUX_MUX_CLKCMU_PERIC1_NOC		0x10f8
#define CLK_CON_MUX_MUX_CLKCMU_RGBP_MCFP		0x10fc
#define CLK_CON_MUX_MUX_CLKCMU_RGBP_RGBP		0x1100
#define CLK_CON_MUX_MUX_CLKCMU_TNR_ALIGN		0x1104
#define CLK_CON_MUX_MUX_CLKCMU_TNR_MERGE		0x1108
#define CLK_CON_MUX_MUX_CLKCMU_TOP_BOOST_OPTION1	0x110c
#define CLK_CON_MUX_MUX_CLKCMU_TOP_CMUREF		0x1110
#define CLK_CON_MUX_MUX_CLKCMU_TPU_NOC			0x1114
#define CLK_CON_MUX_MUX_CLKCMU_TPU_TPU			0x1118
#define CLK_CON_MUX_MUX_CLKCMU_TPU_TPUCTL		0x111c
#define CLK_CON_MUX_MUX_CLKCMU_YUVP_NOC			0x1120
#define CLK_CON_MUX_MUX_CMU_CMUREF			0x1124
#define CLK_CON_DIV_CLKCMU_AUR_AUR			0x1800
#define CLK_CON_DIV_CLKCMU_AUR_AURCTL			0x1804
#define CLK_CON_DIV_CLKCMU_AUR_NOC			0x1808
#define CLK_CON_DIV_CLKCMU_BW_NOC			0x180c
#define CLK_CON_DIV_CLKCMU_CIS_CLK0			0x1810
#define CLK_CON_DIV_CLKCMU_CIS_CLK1			0x1814
#define CLK_CON_DIV_CLKCMU_CIS_CLK2			0x1818
#define CLK_CON_DIV_CLKCMU_CIS_CLK3			0x181c
#define CLK_CON_DIV_CLKCMU_CIS_CLK4			0x1820
#define CLK_CON_DIV_CLKCMU_CIS_CLK5			0x1824
#define CLK_CON_DIV_CLKCMU_CIS_CLK6			0x1828
#define CLK_CON_DIV_CLKCMU_CIS_CLK7			0x182c
#define CLK_CON_DIV_CLKCMU_CPUCL0_BCI_SWITCH		0x1830
#define CLK_CON_DIV_CLKCMU_CPUCL0_CPU_SWITCH		0x1834
#define CLK_CON_DIV_CLKCMU_CPUCL0_DBG			0x1838
#define CLK_CON_DIV_CLKCMU_CPUCL0_DSU_SWITCH		0x183c
#define CLK_CON_DIV_CLKCMU_CPUCL1_SWITCH		0x1840
#define CLK_CON_DIV_CLKCMU_CPUCL2_SWITCH		0x1844
#define CLK_CON_DIV_CLKCMU_DPUB_DSIM			0x1848
#define CLK_CON_DIV_CLKCMU_DPUB_NOC			0x184c
#define CLK_CON_DIV_CLKCMU_DPUF0_NOC			0x1850
#define CLK_CON_DIV_CLKCMU_DPUF1_NOC			0x1854
#define CLK_CON_DIV_CLKCMU_EH_NOC			0x1858
#define CLK_CON_DIV_CLKCMU_G2D_G2D			0x185c
#define CLK_CON_DIV_CLKCMU_G2D_JPEG			0x1860
#define CLK_CON_DIV_CLKCMU_G3D_GLB			0x1864
#define CLK_CON_DIV_CLKCMU_G3D_NOCD			0x1868
#define CLK_CON_DIV_CLKCMU_G3D_SWITCH			0x186c
#define CLK_CON_DIV_CLKCMU_G3D_TRACE			0x1870
#define CLK_CON_DIV_CLKCMU_GDC_GDC0			0x1874
#define CLK_CON_DIV_CLKCMU_GDC_GDC1			0x1878
#define CLK_CON_DIV_CLKCMU_GDC_LME			0x187c
#define CLK_CON_DIV_CLKCMU_GSE_NOC			0x1880
#define CLK_CON_DIV_CLKCMU_HSI0_DPGTC			0x1884
#define CLK_CON_DIV_CLKCMU_HSI0_DPOSC			0x1888
#define CLK_CON_DIV_CLKCMU_HSI0_NOC			0x188c
#define CLK_CON_DIV_CLKCMU_HSI0_PERI			0x1890
#define CLK_CON_DIV_CLKCMU_HSI0_USB32DRD		0x1894
#define CLK_CON_DIV_CLKCMU_HSI1_NOC			0x189c
#define CLK_CON_DIV_CLKCMU_HSI1_PCIE			0x18a0
#define CLK_CON_DIV_CLKCMU_HSI2_MMC_CARD		0x18a4
#define CLK_CON_DIV_CLKCMU_HSI2_NOC			0x18a8
#define CLK_CON_DIV_CLKCMU_HSI2_PCIE			0x18ac
#define CLK_CON_DIV_CLKCMU_HSI2_UFS_EMBD		0x18b0
#define CLK_CON_DIV_CLKCMU_ISPFE_NOC			0x18b4
#define CLK_CON_DIV_CLKCMU_MCSC_NOC			0x18b8
#define CLK_CON_DIV_CLKCMU_MFC_MFC			0x18bc
#define CLK_CON_DIV_CLKCMU_MIF_NOCP			0x18c0
#define CLK_CON_DIV_CLKCMU_MISC_NOC			0x18c4
#define CLK_CON_DIV_CLKCMU_MISC_SC			0x18c8
#define CLK_CON_DIV_CLKCMU_NOCL0_NOC			0x18cc
#define CLK_CON_DIV_CLKCMU_NOCL1A_NOC			0x18d0
#define CLK_CON_DIV_CLKCMU_NOCL1B_NOC			0x18d4
#define CLK_CON_DIV_CLKCMU_NOCL2AA_NOC			0x18d8
#define CLK_CON_DIV_CLKCMU_NOCL2AB_NOC			0x18dc
#define CLK_CON_DIV_CLKCMU_PERIC0_IP			0x18e4
#define CLK_CON_DIV_CLKCMU_PERIC0_NOC			0x18e8
#define CLK_CON_DIV_CLKCMU_PERIC1_IP			0x18ec
#define CLK_CON_DIV_CLKCMU_PERIC1_NOC			0x18f0
#define CLK_CON_DIV_CLKCMU_RGBP_MCFP			0x18f4
#define CLK_CON_DIV_CLKCMU_RGBP_RGBP			0x18f8
#define CLK_CON_DIV_CLKCMU_TNR_ALIGN			0x18fc
#define CLK_CON_DIV_CLKCMU_TNR_MERGE			0x1900
#define CLK_CON_DIV_CLKCMU_TPU_NOC			0x1904
#define CLK_CON_DIV_CLKCMU_TPU_TPU			0x1908
#define CLK_CON_DIV_CLKCMU_TPU_TPUCTL			0x190c
#define CLK_CON_DIV_CLKCMU_YUVP_NOC			0x1910
#define CLK_CON_DIV_DIV_CLKCMU_CMU_BOOST		0x1914
#define CLK_CON_DIV_DIV_CLK_CMU_CMUREF			0x1918
#define CLK_CON_DIV_PLL_SHARED0_DIV5			0x191c
#define CLK_CON_GAT_CLKCMU_CPUCL0_BOOST			0x2000
#define CLK_CON_GAT_CLKCMU_CPUCL1_BOOST			0x2004
#define CLK_CON_GAT_CLKCMU_CPUCL2_BOOST			0x2008
#define CLK_CON_GAT_CLKCMU_MIF_BOOST			0x200c
#define CLK_CON_GAT_CLKCMU_MIF_SWITCH			0x2010
#define CLK_CON_GAT_CLKCMU_NOCL0_BOOST			0x2014
#define CLK_CON_GAT_CLKCMU_NOCL1A_BOOST			0x2018
#define CLK_CON_GAT_CLKCMU_NOCL1B_BOOST			0x201c
#define CLK_CON_GAT_CLKCMU_NOCL2AA_BOOST		0x2020
#define CLK_CON_GAT_CLKCMU_NOCL2AB_BOOST		0x2024
#define CLK_CON_GAT_GATE_CLKCMU_AUR_AUR			0x2028
#define CLK_CON_GAT_GATE_CLKCMU_AUR_AURCTL		0x202c
#define CLK_CON_GAT_GATE_CLKCMU_AUR_NOC			0x2030
#define CLK_CON_GAT_GATE_CLKCMU_BW_NOC			0x2034
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK0		0x2038
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK1		0x203c
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK2		0x2040
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK3		0x2044
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK4		0x2048
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK5		0x204c
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK6		0x2050
#define CLK_CON_GAT_GATE_CLKCMU_CIS_CLK7		0x2054
#define CLK_CON_GAT_GATE_CLKCMU_CMU_BOOST		0x2058
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL0_BCI_SWITCH	0x205c
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL0_CPU_SWITCH	0x2060
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL0_DBG_NOC		0x2064
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL0_DSU_SWITCH	0x2068
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL1_SWITCH		0x206c
#define CLK_CON_GAT_GATE_CLKCMU_CPUCL2_SWITCH		0x2070
#define CLK_CON_GAT_GATE_CLKCMU_DNS_NOC			0x2074
#define CLK_CON_GAT_GATE_CLKCMU_DPUB_DSIM		0x2078
#define CLK_CON_GAT_GATE_CLKCMU_DPUB_NOC		0x207c
#define CLK_CON_GAT_GATE_CLKCMU_DPUF0_NOC		0x2080
#define CLK_CON_GAT_GATE_CLKCMU_DPUF1_NOC		0x2084
#define CLK_CON_GAT_GATE_CLKCMU_EH_NOC			0x2088
#define CLK_CON_GAT_GATE_CLKCMU_G2D_G2D			0x208c
#define CLK_CON_GAT_GATE_CLKCMU_G2D_JPEG		0x2090
#define CLK_CON_GAT_GATE_CLKCMU_G3D_GLB			0x2094
#define CLK_CON_GAT_GATE_CLKCMU_G3D_NOCD		0x2098
#define CLK_CON_GAT_GATE_CLKCMU_G3D_SWITCH		0x209c
#define CLK_CON_GAT_GATE_CLKCMU_G3D_TRACE		0x20a0
#define CLK_CON_GAT_GATE_CLKCMU_GDC_GDC0		0x20a4
#define CLK_CON_GAT_GATE_CLKCMU_GDC_GDC1		0x20a8
#define CLK_CON_GAT_GATE_CLKCMU_GDC_LME			0x20ac
#define CLK_CON_GAT_GATE_CLKCMU_GSE_NOC			0x20b0
#define CLK_CON_GAT_GATE_CLKCMU_HSI0_DPGTC		0x20b4
#define CLK_CON_GAT_GATE_CLKCMU_HSI0_DPOSC		0x20b8
#define CLK_CON_GAT_GATE_CLKCMU_HSI0_NOC		0x20bc
#define CLK_CON_GAT_GATE_CLKCMU_HSI0_PERI		0x20c0
#define CLK_CON_GAT_GATE_CLKCMU_HSI0_USB32DRD		0x20c4
#define CLK_CON_GAT_GATE_CLKCMU_HSI0_USBDPDBG		0x20c8
#define CLK_CON_GAT_GATE_CLKCMU_HSI1_NOC		0x20cc
#define CLK_CON_GAT_GATE_CLKCMU_HSI1_PCIE		0x20d0
#define CLK_CON_GAT_GATE_CLKCMU_HSI2_MMCCARD		0x20d4
#define CLK_CON_GAT_GATE_CLKCMU_HSI2_NOC		0x20d8
#define CLK_CON_GAT_GATE_CLKCMU_HSI2_PCIE		0x20dc
#define CLK_CON_GAT_GATE_CLKCMU_HSI2_UFS_EMBD		0x20e0
#define CLK_CON_GAT_GATE_CLKCMU_ISPFE_NOC		0x20e4
#define CLK_CON_GAT_GATE_CLKCMU_MCSC_NOC		0x20e8
#define CLK_CON_GAT_GATE_CLKCMU_MFC_MFC			0x20ec
#define CLK_CON_GAT_GATE_CLKCMU_MIF_NOCP		0x20f0
#define CLK_CON_GAT_GATE_CLKCMU_MISC_NOC		0x20f4
#define CLK_CON_GAT_GATE_CLKCMU_MISC_SC			0x20f8
#define CLK_CON_GAT_GATE_CLKCMU_NOCL0_NOC		0x20fc
#define CLK_CON_GAT_GATE_CLKCMU_NOCL1A_NOC		0x2100
#define CLK_CON_GAT_GATE_CLKCMU_NOCL1B_NOC		0x2104
#define CLK_CON_GAT_GATE_CLKCMU_NOCL2AA_NOC		0x2108
#define CLK_CON_GAT_GATE_CLKCMU_NOCL2AB_NOC		0x210c
#define CLK_CON_GAT_GATE_CLKCMU_PERIC0_IP		0x2110
#define CLK_CON_GAT_GATE_CLKCMU_PERIC0_NOC		0x2114
#define CLK_CON_GAT_GATE_CLKCMU_PERIC1_IP		0x2118
#define CLK_CON_GAT_GATE_CLKCMU_PERIC1_NOC		0x211c
#define CLK_CON_GAT_GATE_CLKCMU_RGBP_MCFP		0x2120
#define CLK_CON_GAT_GATE_CLKCMU_RGBP_RGBP		0x2124
#define CLK_CON_GAT_GATE_CLKCMU_TNR_ALIGN		0x2128
#define CLK_CON_GAT_GATE_CLKCMU_TNR_MERGE		0x212c
#define CLK_CON_GAT_GATE_CLKCMU_TOP_CMUREF		0x2130
#define CLK_CON_GAT_GATE_CLKCMU_TPU_NOC			0x2134
#define CLK_CON_GAT_GATE_CLKCMU_TPU_TPU			0x2138
#define CLK_CON_GAT_GATE_CLKCMU_TPU_TPUCTL		0x213c
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK0		0x3004
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK1		0x3008
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK2		0x300c
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK3		0x3010
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK4		0x3014
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK5		0x3018
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK6		0x301c
#define DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK7		0x3020

static const unsigned long top_clk_regs[] __initconst = {
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK0,
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK1,
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK2,
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK3,
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK4,
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK5,
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK6,
	DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK7,
	CLKOUT_CON_BLK_CMU_CMU_TOP_CLKOUT0,
	CMU_CMU_TOP_CONTROLLER_OPTION,
	CMU_HCHGEN_CLKMUX,
};

static const struct samsung_pll_clock top_pll_clks[] __initconst = {
	PLL(pll_0518x, CLK_FOUT_LF_MIF_PLL, "fout_lf_mif_pll", TOP_OSCCLK,
	    PLL_LOCKTIME_PLL_LF_MIF, PLL_CON3_PLL_LF_MIF, NULL),
	PLL(pll_0517x, CLK_FOUT_SHARED0_PLL, "fout_shared0_pll", TOP_OSCCLK,
	    PLL_LOCKTIME_PLL_SHARED0, PLL_CON3_PLL_SHARED0, NULL),
	PLL(pll_0517x, CLK_FOUT_SHARED1_PLL, "fout_shared1_pll", TOP_OSCCLK,
	    PLL_LOCKTIME_PLL_SHARED1, PLL_CON3_PLL_SHARED1, NULL),
	PLL(pll_0518x, CLK_FOUT_SHARED2_PLL, "fout_shared2_pll", TOP_OSCCLK,
	    PLL_LOCKTIME_PLL_SHARED2, PLL_CON3_PLL_SHARED2, NULL),
	PLL(pll_0518x, CLK_FOUT_SHARED3_PLL, "fout_shared3_pll", TOP_OSCCLK,
	    PLL_LOCKTIME_PLL_SHARED3, PLL_CON3_PLL_SHARED3, NULL),
	PLL(pll_0518x, CLK_FOUT_SPARE_PLL, "fout_spare_pll", TOP_OSCCLK,
	    PLL_LOCKTIME_PLL_SPARE, PLL_CON3_PLL_SPARE, NULL),
};

PNAME(mout_pll_shared0_p)		= { TOP_OSCCLK, "fout_shared0_pll" };
PNAME(mout_pll_shared1_p)		= { TOP_OSCCLK, "fout_shared1_pll" };
PNAME(mout_pll_shared2_p)		= { TOP_OSCCLK, "fout_shared2_pll" };
PNAME(mout_pll_shared3_p)		= { TOP_OSCCLK, "fout_shared3_pll" };
PNAME(mout_pll_spare_p)			= { TOP_OSCCLK, "fout_spare_pll" };
PNAME(mout_cmu_aur_aur_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "mout_pll_spare" };
PNAME(mout_cmu_aur_aurctl_p)		= { "mout_pll_shared2",
					    "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_aur_noc_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div5",
					    "mout_pll_spare" };
PNAME(mout_cmu_bw_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk0_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk1_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk2_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk3_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk4_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk5_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk6_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cis_clk7_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cmu_boost_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2" };
PNAME(mout_cmu_cmu_boost_option1_p)	= { "dout_cmu_cmu_boost",
					    "gout_cmu_boost_option1" };
PNAME(mout_cmu_cpucl0_bci_switch_p)	= { "mout_pll_shared1",
					    "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "mout_pll_spare" };
PNAME(mout_cmu_cpucl0_cpu_switch_p)	= { "mout_pll_shared1",
					    "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "mout_pll_spare" };
PNAME(mout_cmu_cpucl0_dbg_p)		= { "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_cpucl0_dsu_switch_p)	= { "mout_pll_shared1",
					    "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "mout_pll_spare" };
PNAME(mout_cmu_cpucl1_switch_p)		= { "mout_pll_shared1",
					    "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "mout_pll_spare" };
PNAME(mout_cmu_cpucl2_switch_p)		= { "mout_pll_shared1",
					    "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "mout_pll_spare" };
PNAME(mout_cmu_dpub_dsim_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2" };
PNAME(mout_cmu_dpub_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_dpuf0_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_dpuf1_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_eh_noc_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div5",
					    "mout_pll_spare" };
PNAME(mout_cmu_g2d_g2d_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_g2d_jpeg_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_g3d_glb_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "mout_pll_spare" };
PNAME(mout_cmu_g3d_nocd_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "mout_pll_spare" };
PNAME(mout_cmu_g3d_switch_p)		= { "mout_pll_shared2",
					    "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "mout_pll_spare",
					    "mout_pll_spare" };
PNAME(mout_cmu_g3d_trace_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2" };
PNAME(mout_cmu_gdc_gdc0_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_gdc_gdc1_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_gdc_lme_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_gse_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_hsi0_dpgtc_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_hsi0_dposc_p)		= { TOP_OSCCLK, "dout_cmu_shared2_div2" };
PNAME(mout_cmu_hsi0_noc_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_hsi0_peri_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_hsi0_usb32drd_p)		= { TOP_OSCCLK, "dout_cmu_shared2_div2" };
PNAME(mout_cmu_hsi0_usbdpdbg_p)		= { TOP_OSCCLK, "dout_cmu_shared2_div2" };
PNAME(mout_cmu_hsi1_noc_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_hsi1_pcie_p)		= { TOP_OSCCLK, "dout_cmu_shared2_div2" };
PNAME(mout_cmu_hsi2_mmc_card_p)		= { "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div4",
					    "mout_pll_spare" };
PNAME(mout_cmu_hsi2_noc_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK,
					    TOP_OSCCLK,
					    TOP_OSCCLK };
PNAME(mout_cmu_hsi2_pcie_p)		= { TOP_OSCCLK, "dout_cmu_shared2_div2" };
PNAME(mout_cmu_hsi2_ufs_embd_p)		= { TOP_OSCCLK,
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_ispfe_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_mcsc_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_mfc_mfc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_mif_nocp_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared0_div5",
					    "mout_pll_spare" };
PNAME(mout_cmu_mif_switch_p)		= { "mout_pll_shared0",
					    "mout_pll_shared1",
					    "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "dout_cmu_shared0_div3",
					    "fout_lf_mif_pll",
					    "mout_pll_spare" };
PNAME(mout_cmu_misc_noc_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_misc_sc_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_nocl0_noc_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div5",
					    "mout_pll_spare" };
PNAME(mout_cmu_nocl1a_noc_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div5",
					    "mout_pll_spare" };
PNAME(mout_cmu_nocl1b_noc_p)		= { "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_nocl2aa_noc_p)		= { "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_nocl2ab_noc_p)		= { "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_peric0_ip_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_peric0_noc_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_peric1_ip_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_peric1_noc_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2",
					    "mout_pll_spare" };
PNAME(mout_cmu_rgbp_mcfp_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_rgbp_rgbp_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_tnr_align_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_tnr_merge_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_top_boost_option1_p)	= { TOP_OSCCLK,
					    "gout_cmu_boost_option1" };
PNAME(mout_cmu_top_cmuref_p)		= { "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "dout_cmu_shared3_div2" };
PNAME(mout_cmu_tpu_noc_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "mout_pll_spare" };
PNAME(mout_cmu_tpu_tpu_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "mout_pll_spare" };
PNAME(mout_cmu_tpu_tpuctl_p)		= { "dout_cmu_shared0_div2",
					    "dout_cmu_shared1_div2",
					    "mout_pll_shared2",
					    "mout_pll_shared3",
					    "dout_cmu_shared0_div3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "mout_pll_spare" };
PNAME(mout_cmu_yuvp_noc_p)		= { "dout_cmu_shared0_div3",
					    "mout_pll_shared3",
					    "dout_cmu_shared1_div3",
					    "dout_cmu_shared0_div4",
					    "dout_cmu_shared1_div4",
					    "dout_cmu_shared2_div2",
					    "mout_pll_spare",
					    TOP_OSCCLK };
PNAME(mout_cmu_cmuref_p)		= { "mout_cmu_top_boost_option1",
					    "dout_cmu_cmuref" };

static const struct samsung_mux_clock top_mux_clks[] __initconst = {
	MUX(CLK_MOUT_PLL_SHARED0, "mout_pll_shared0", mout_pll_shared0_p,
	    PLL_CON0_PLL_SHARED0, 4, 1),
	MUX(CLK_MOUT_PLL_SHARED1, "mout_pll_shared1", mout_pll_shared1_p,
	    PLL_CON0_PLL_SHARED1, 4, 1),
	MUX(CLK_MOUT_PLL_SHARED2, "mout_pll_shared2", mout_pll_shared2_p,
	    PLL_CON0_PLL_SHARED2, 4, 1),
	MUX(CLK_MOUT_PLL_SHARED3, "mout_pll_shared3", mout_pll_shared3_p,
	    PLL_CON0_PLL_SHARED3, 4, 1),
	MUX(CLK_MOUT_PLL_SPARE, "mout_pll_spare", mout_pll_spare_p,
	    PLL_CON0_PLL_SPARE, 4, 1),
	MUX(CLK_MOUT_CMU_AUR_AUR, "mout_cmu_aur_aur", mout_cmu_aur_aur_p,
	    CLK_CON_MUX_MUX_CLKCMU_AUR_AUR, 0, 3),
	MUX(CLK_MOUT_CMU_AUR_AURCTL, "mout_cmu_aur_aurctl",
	    mout_cmu_aur_aurctl_p,
	    CLK_CON_MUX_MUX_CLKCMU_AUR_AURCTL, 0, 3),
	MUX(CLK_MOUT_CMU_AUR_NOC, "mout_cmu_aur_noc", mout_cmu_aur_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_AUR_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_BW_NOC, "mout_cmu_bw_noc", mout_cmu_bw_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_BW_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK0, "mout_cmu_cis_clk0", mout_cmu_cis_clk0_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK0, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK1, "mout_cmu_cis_clk1", mout_cmu_cis_clk1_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK1, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK2, "mout_cmu_cis_clk2", mout_cmu_cis_clk2_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK2, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK3, "mout_cmu_cis_clk3", mout_cmu_cis_clk3_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK3, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK4, "mout_cmu_cis_clk4", mout_cmu_cis_clk4_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK4, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK5, "mout_cmu_cis_clk5", mout_cmu_cis_clk5_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK5, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK6, "mout_cmu_cis_clk6", mout_cmu_cis_clk6_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK6, 0, 3),
	MUX(CLK_MOUT_CMU_CIS_CLK7, "mout_cmu_cis_clk7", mout_cmu_cis_clk7_p,
	    CLK_CON_MUX_MUX_CLKCMU_CIS_CLK7, 0, 3),
	MUX(CLK_MOUT_CMU_CMU_BOOST, "mout_cmu_cmu_boost", mout_cmu_cmu_boost_p,
	    CLK_CON_MUX_MUX_CLKCMU_CMU_BOOST, 0, 2),
	MUX(CLK_MOUT_CMU_CMU_BOOST_OPTION1, "mout_cmu_cmu_boost_option1",
	    mout_cmu_cmu_boost_option1_p,
	    CLK_CON_MUX_MUX_CLKCMU_CMU_BOOST_OPTION1, 0, 1),
	MUX(CLK_MOUT_CMU_CPUCL0_BCI_SWITCH, "mout_cmu_cpucl0_bci_switch",
	    mout_cmu_cpucl0_bci_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL0_BCI_SWITCH, 0, 3),
	MUX(CLK_MOUT_CMU_CPUCL0_CPU_SWITCH, "mout_cmu_cpucl0_cpu_switch",
	    mout_cmu_cpucl0_cpu_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL0_CPU_SWITCH, 0, 3),
	MUX(CLK_MOUT_CMU_CPUCL0_DBG, "mout_cmu_cpucl0_dbg",
	    mout_cmu_cpucl0_dbg_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL0_DBG, 0, 3),
	MUX(CLK_MOUT_CMU_CPUCL0_DSU_SWITCH, "mout_cmu_cpucl0_dsu_switch",
	    mout_cmu_cpucl0_dsu_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL0_DSU_SWITCH, 0, 3),
	MUX(CLK_MOUT_CMU_CPUCL1_SWITCH, "mout_cmu_cpucl1_switch",
	    mout_cmu_cpucl1_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL1_SWITCH, 0, 3),
	MUX(CLK_MOUT_CMU_CPUCL2_SWITCH, "mout_cmu_cpucl2_switch",
	    mout_cmu_cpucl2_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_CPUCL2_SWITCH, 0, 3),
	MUX(CLK_MOUT_CMU_DPUB_DSIM, "mout_cmu_dpub_dsim", mout_cmu_dpub_dsim_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPUB_DSIM, 0, 1),
	MUX(CLK_MOUT_CMU_DPUB_NOC, "mout_cmu_dpub_noc", mout_cmu_dpub_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPUB_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_DPUF0_NOC, "mout_cmu_dpuf0_noc", mout_cmu_dpuf0_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPUF0_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_DPUF1_NOC, "mout_cmu_dpuf1_noc", mout_cmu_dpuf1_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_DPUF1_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_EH_NOC, "mout_cmu_eh_noc", mout_cmu_eh_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_EH_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_G2D_G2D, "mout_cmu_g2d_g2d", mout_cmu_g2d_g2d_p,
	    CLK_CON_MUX_MUX_CLKCMU_G2D_G2D, 0, 3),
	MUX(CLK_MOUT_CMU_G2D_JPEG, "mout_cmu_g2d_jpeg", mout_cmu_g2d_jpeg_p,
	    CLK_CON_MUX_MUX_CLKCMU_G2D_JPEG, 0, 3),
	MUX(CLK_MOUT_CMU_G3D_GLB, "mout_cmu_g3d_glb", mout_cmu_g3d_glb_p,
	    CLK_CON_MUX_MUX_CLKCMU_G3D_GLB, 0, 3),
	MUX(CLK_MOUT_CMU_G3D_NOCD, "mout_cmu_g3d_nocd", mout_cmu_g3d_nocd_p,
	    CLK_CON_MUX_MUX_CLKCMU_G3D_NOCD, 0, 3),
	MUX(CLK_MOUT_CMU_G3D_SWITCH, "mout_cmu_g3d_switch",
	    mout_cmu_g3d_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_G3D_SWITCH, 0, 3),
	MUX(CLK_MOUT_CMU_G3D_TRACE, "mout_cmu_g3d_trace", mout_cmu_g3d_trace_p,
	    CLK_CON_MUX_MUX_CLKCMU_G3D_TRACE, 0, 2),
	MUX(CLK_MOUT_CMU_GDC_GDC0, "mout_cmu_gdc_gdc0", mout_cmu_gdc_gdc0_p,
	    CLK_CON_MUX_MUX_CLKCMU_GDC_GDC0, 0, 3),
	MUX(CLK_MOUT_CMU_GDC_GDC1, "mout_cmu_gdc_gdc1", mout_cmu_gdc_gdc1_p,
	    CLK_CON_MUX_MUX_CLKCMU_GDC_GDC1, 0, 3),
	MUX(CLK_MOUT_CMU_GDC_LME, "mout_cmu_gdc_lme", mout_cmu_gdc_lme_p,
	    CLK_CON_MUX_MUX_CLKCMU_GDC_LME, 0, 3),
	MUX(CLK_MOUT_CMU_GSE_NOC, "mout_cmu_gse_noc", mout_cmu_gse_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_GSE_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_HSI0_DPGTC, "mout_cmu_hsi0_dpgtc",
	    mout_cmu_hsi0_dpgtc_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI0_DPGTC, 0, 2),
	MUX(CLK_MOUT_CMU_HSI0_DPOSC, "mout_cmu_hsi0_dposc",
	    mout_cmu_hsi0_dposc_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI0_DPOSC, 0, 1),
	MUX(CLK_MOUT_CMU_HSI0_NOC, "mout_cmu_hsi0_noc", mout_cmu_hsi0_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI0_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_HSI0_PERI, "mout_cmu_hsi0_peri", mout_cmu_hsi0_peri_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI0_PERI, 0, 2),
	MUX(CLK_MOUT_CMU_HSI0_USB32DRD, "mout_cmu_hsi0_usb32drd",
	    mout_cmu_hsi0_usb32drd_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI0_USB32DRD, 0, 1),
	MUX(CLK_MOUT_CMU_HSI0_USBDPDBG, "mout_cmu_hsi0_usbdpdbg",
	    mout_cmu_hsi0_usbdpdbg_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI0_USBDPDBG, 0, 1),
	MUX(CLK_MOUT_CMU_HSI1_NOC, "mout_cmu_hsi1_noc", mout_cmu_hsi1_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI1_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_HSI1_PCIE, "mout_cmu_hsi1_pcie", mout_cmu_hsi1_pcie_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI1_PCIE, 0, 1),
	MUX(CLK_MOUT_CMU_HSI2_MMC_CARD, "mout_cmu_hsi2_mmc_card",
	    mout_cmu_hsi2_mmc_card_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI2_MMC_CARD, 0, 2),
	MUX(CLK_MOUT_CMU_HSI2_NOC, "mout_cmu_hsi2_noc", mout_cmu_hsi2_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI2_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_HSI2_PCIE, "mout_cmu_hsi2_pcie", mout_cmu_hsi2_pcie_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI2_PCIE, 0, 1),
	MUX(CLK_MOUT_CMU_HSI2_UFS_EMBD, "mout_cmu_hsi2_ufs_embd",
	    mout_cmu_hsi2_ufs_embd_p,
	    CLK_CON_MUX_MUX_CLKCMU_HSI2_UFS_EMBD, 0, 2),
	MUX(CLK_MOUT_CMU_ISPFE_NOC, "mout_cmu_ispfe_noc", mout_cmu_ispfe_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_ISPFE_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_MCSC_NOC, "mout_cmu_mcsc_noc", mout_cmu_mcsc_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_MCSC_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_MFC_MFC, "mout_cmu_mfc_mfc", mout_cmu_mfc_mfc_p,
	    CLK_CON_MUX_MUX_CLKCMU_MFC_MFC, 0, 3),
	MUX(CLK_MOUT_CMU_MIF_NOCP, "mout_cmu_mif_nocp", mout_cmu_mif_nocp_p,
	    CLK_CON_MUX_MUX_CLKCMU_MIF_NOCP, 0, 2),
	MUX(CLK_MOUT_CMU_MIF_SWITCH, "mout_cmu_mif_switch",
	    mout_cmu_mif_switch_p,
	    CLK_CON_MUX_MUX_CLKCMU_MIF_SWITCH, 0, 3),
	MUX(CLK_MOUT_CMU_MISC_NOC, "mout_cmu_misc_noc", mout_cmu_misc_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_MISC_NOC, 0, 2),
	MUX(CLK_MOUT_CMU_MISC_SC, "mout_cmu_misc_sc", mout_cmu_misc_sc_p,
	    CLK_CON_MUX_MUX_CLKCMU_MISC_SC, 0, 2),
	MUX(CLK_MOUT_CMU_NOCL0_NOC, "mout_cmu_nocl0_noc", mout_cmu_nocl0_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_NOCL0_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_NOCL1A_NOC, "mout_cmu_nocl1a_noc",
	    mout_cmu_nocl1a_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_NOCL1A_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_NOCL1B_NOC, "mout_cmu_nocl1b_noc",
	    mout_cmu_nocl1b_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_NOCL1B_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_NOCL2AA_NOC, "mout_cmu_nocl2aa_noc",
	    mout_cmu_nocl2aa_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_NOCL2AA_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_NOCL2AB_NOC, "mout_cmu_nocl2ab_noc",
	    mout_cmu_nocl2ab_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_NOCL2AB_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_PERIC0_IP, "mout_cmu_peric0_ip", mout_cmu_peric0_ip_p,
	    CLK_CON_MUX_MUX_CLKCMU_PERIC0_IP, 0, 2),
	MUX(CLK_MOUT_CMU_PERIC0_NOC, "mout_cmu_peric0_noc",
	    mout_cmu_peric0_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_PERIC0_NOC, 0, 2),
	MUX(CLK_MOUT_CMU_PERIC1_IP, "mout_cmu_peric1_ip", mout_cmu_peric1_ip_p,
	    CLK_CON_MUX_MUX_CLKCMU_PERIC1_IP, 0, 2),
	MUX(CLK_MOUT_CMU_PERIC1_NOC, "mout_cmu_peric1_noc",
	    mout_cmu_peric1_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_PERIC1_NOC, 0, 2),
	MUX(CLK_MOUT_CMU_RGBP_MCFP, "mout_cmu_rgbp_mcfp", mout_cmu_rgbp_mcfp_p,
	    CLK_CON_MUX_MUX_CLKCMU_RGBP_MCFP, 0, 3),
	MUX(CLK_MOUT_CMU_RGBP_RGBP, "mout_cmu_rgbp_rgbp", mout_cmu_rgbp_rgbp_p,
	    CLK_CON_MUX_MUX_CLKCMU_RGBP_RGBP, 0, 3),
	MUX(CLK_MOUT_CMU_TNR_ALIGN, "mout_cmu_tnr_align", mout_cmu_tnr_align_p,
	    CLK_CON_MUX_MUX_CLKCMU_TNR_ALIGN, 0, 3),
	MUX(CLK_MOUT_CMU_TNR_MERGE, "mout_cmu_tnr_merge", mout_cmu_tnr_merge_p,
	    CLK_CON_MUX_MUX_CLKCMU_TNR_MERGE, 0, 3),
	MUX(CLK_MOUT_CMU_TOP_BOOST_OPTION1, "mout_cmu_top_boost_option1",
	    mout_cmu_top_boost_option1_p,
	    CLK_CON_MUX_MUX_CLKCMU_TOP_BOOST_OPTION1, 0, 1),
	MUX(CLK_MOUT_CMU_TOP_CMUREF, "mout_cmu_top_cmuref",
	    mout_cmu_top_cmuref_p,
	    CLK_CON_MUX_MUX_CLKCMU_TOP_CMUREF, 0, 2),
	MUX(CLK_MOUT_CMU_TPU_NOC, "mout_cmu_tpu_noc", mout_cmu_tpu_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_TPU_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_TPU_TPU, "mout_cmu_tpu_tpu", mout_cmu_tpu_tpu_p,
	    CLK_CON_MUX_MUX_CLKCMU_TPU_TPU, 0, 3),
	MUX(CLK_MOUT_CMU_TPU_TPUCTL, "mout_cmu_tpu_tpuctl",
	    mout_cmu_tpu_tpuctl_p,
	    CLK_CON_MUX_MUX_CLKCMU_TPU_TPUCTL, 0, 3),
	MUX(CLK_MOUT_CMU_YUVP_NOC, "mout_cmu_yuvp_noc", mout_cmu_yuvp_noc_p,
	    CLK_CON_MUX_MUX_CLKCMU_YUVP_NOC, 0, 3),
	MUX(CLK_MOUT_CMU_CMUREF, "mout_cmu_cmuref", mout_cmu_cmuref_p,
	    CLK_CON_MUX_MUX_CMU_CMUREF, 0, 1),
};

static const struct samsung_div_clock top_div_clks[] __initconst = {
	DIV(CLK_DOUT_CMU_AUR_AUR, "dout_cmu_aur_aur", "gout_cmu_aur_aur",
	    CLK_CON_DIV_CLKCMU_AUR_AUR, 0, 4),
	DIV(CLK_DOUT_CMU_AUR_AURCTL, "dout_cmu_aur_aurctl",
	    "gout_cmu_aur_aurctl",
	    CLK_CON_DIV_CLKCMU_AUR_AURCTL, 0, 4),
	DIV(CLK_DOUT_CMU_AUR_NOC, "dout_cmu_aur_noc", "gout_cmu_aur_noc",
	    CLK_CON_DIV_CLKCMU_AUR_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_BW_NOC, "dout_cmu_bw_noc", "gout_cmu_bw_noc",
	    CLK_CON_DIV_CLKCMU_BW_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_CIS_CLK0, "dout_cmu_cis_clk0", "gout_cmu_cis_clk0",
	    CLK_CON_DIV_CLKCMU_CIS_CLK0, 0, 5),
	DIV(CLK_DOUT_CMU_CIS_CLK1, "dout_cmu_cis_clk1", "gout_cmu_cis_clk1",
	    CLK_CON_DIV_CLKCMU_CIS_CLK1, 0, 5),
	DIV(CLK_DOUT_CMU_CIS_CLK2, "dout_cmu_cis_clk2", "gout_cmu_cis_clk2",
	    CLK_CON_DIV_CLKCMU_CIS_CLK2, 0, 5),
	DIV(CLK_DOUT_CMU_CIS_CLK3, "dout_cmu_cis_clk3", "gout_cmu_cis_clk3",
	    CLK_CON_DIV_CLKCMU_CIS_CLK3, 0, 5),
	DIV(CLK_DOUT_CMU_CIS_CLK4, "dout_cmu_cis_clk4", "gout_cmu_cis_clk4",
	    CLK_CON_DIV_CLKCMU_CIS_CLK4, 0, 5),
	DIV(CLK_DOUT_CMU_CIS_CLK5, "dout_cmu_cis_clk5", "gout_cmu_cis_clk5",
	    CLK_CON_DIV_CLKCMU_CIS_CLK5, 0, 5),
	DIV(CLK_DOUT_CMU_CIS_CLK6, "dout_cmu_cis_clk6", "gout_cmu_cis_clk6",
	    CLK_CON_DIV_CLKCMU_CIS_CLK6, 0, 5),
	DIV(CLK_DOUT_CMU_CIS_CLK7, "dout_cmu_cis_clk7", "gout_cmu_cis_clk7",
	    CLK_CON_DIV_CLKCMU_CIS_CLK7, 0, 5),
	DIV(CLK_DOUT_CMU_CPUCL0_BCI_SWITCH, "dout_cmu_cpucl0_bci_switch",
	    "gout_cmu_cpucl0_bci_switch",
	    CLK_CON_DIV_CLKCMU_CPUCL0_BCI_SWITCH, 0, 3),
	DIV(CLK_DOUT_CMU_CPUCL0_CPU_SWITCH, "dout_cmu_cpucl0_cpu_switch",
	    "gout_cmu_cpucl0_cpu_switch",
	    CLK_CON_DIV_CLKCMU_CPUCL0_CPU_SWITCH, 0, 3),
	DIV(CLK_DOUT_CMU_CPUCL0_DBG, "dout_cmu_cpucl0_dbg",
	    "gout_cmu_cpucl0_dbg_noc",
	    CLK_CON_DIV_CLKCMU_CPUCL0_DBG, 0, 4),
	DIV(CLK_DOUT_CMU_CPUCL0_DSU_SWITCH, "dout_cmu_cpucl0_dsu_switch",
	    "gout_cmu_cpucl0_dsu_switch",
	    CLK_CON_DIV_CLKCMU_CPUCL0_DSU_SWITCH, 0, 3),
	DIV(CLK_DOUT_CMU_CPUCL1_SWITCH, "dout_cmu_cpucl1_switch",
	    "gout_cmu_cpucl1_switch",
	    CLK_CON_DIV_CLKCMU_CPUCL1_SWITCH, 0, 3),
	DIV(CLK_DOUT_CMU_CPUCL2_SWITCH, "dout_cmu_cpucl2_switch",
	    "gout_cmu_cpucl2_switch",
	    CLK_CON_DIV_CLKCMU_CPUCL2_SWITCH, 0, 3),
	DIV(CLK_DOUT_CMU_DPUB_DSIM, "dout_cmu_dpub_dsim", "gout_cmu_dpub_dsim",
	    CLK_CON_DIV_CLKCMU_DPUB_DSIM, 0, 4),
	DIV(CLK_DOUT_CMU_DPUB_NOC, "dout_cmu_dpub_noc", "gout_cmu_dpub_noc",
	    CLK_CON_DIV_CLKCMU_DPUB_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_DPUF0_NOC, "dout_cmu_dpuf0_noc", "gout_cmu_dpuf0_noc",
	    CLK_CON_DIV_CLKCMU_DPUF0_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_DPUF1_NOC, "dout_cmu_dpuf1_noc", "gout_cmu_dpuf1_noc",
	    CLK_CON_DIV_CLKCMU_DPUF1_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_EH_NOC, "dout_cmu_eh_noc", "gout_cmu_eh_noc",
	    CLK_CON_DIV_CLKCMU_EH_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_G2D_G2D, "dout_cmu_g2d_g2d", "gout_cmu_g2d_g2d",
	    CLK_CON_DIV_CLKCMU_G2D_G2D, 0, 4),
	DIV(CLK_DOUT_CMU_G2D_JPEG, "dout_cmu_g2d_jpeg", "gout_cmu_g2d_jpeg",
	    CLK_CON_DIV_CLKCMU_G2D_JPEG, 0, 4),
	DIV(CLK_DOUT_CMU_G3D_GLB, "dout_cmu_g3d_glb", "gout_cmu_g3d_glb",
	    CLK_CON_DIV_CLKCMU_G3D_GLB, 0, 4),
	DIV(CLK_DOUT_CMU_G3D_NOCD, "dout_cmu_g3d_nocd", "gout_cmu_g3d_nocd",
	    CLK_CON_DIV_CLKCMU_G3D_NOCD, 0, 4),
	DIV(CLK_DOUT_CMU_G3D_SWITCH, "dout_cmu_g3d_switch",
	    "gout_cmu_g3d_switch",
	    CLK_CON_DIV_CLKCMU_G3D_SWITCH, 0, 3),
	DIV(CLK_DOUT_CMU_G3D_TRACE, "dout_cmu_g3d_trace", "gout_cmu_g3d_trace",
	    CLK_CON_DIV_CLKCMU_G3D_TRACE, 0, 4),
	DIV(CLK_DOUT_CMU_GDC_GDC0, "dout_cmu_gdc_gdc0", "gout_cmu_gdc_gdc0",
	    CLK_CON_DIV_CLKCMU_GDC_GDC0, 0, 4),
	DIV(CLK_DOUT_CMU_GDC_GDC1, "dout_cmu_gdc_gdc1", "gout_cmu_gdc_gdc1",
	    CLK_CON_DIV_CLKCMU_GDC_GDC1, 0, 4),
	DIV(CLK_DOUT_CMU_GDC_LME, "dout_cmu_gdc_lme", "gout_cmu_gdc_lme",
	    CLK_CON_DIV_CLKCMU_GDC_LME, 0, 4),
	DIV(CLK_DOUT_CMU_GSE_NOC, "dout_cmu_gse_noc", "gout_cmu_gse_noc",
	    CLK_CON_DIV_CLKCMU_GSE_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_HSI0_DPGTC, "dout_cmu_hsi0_dpgtc",
	    "gout_cmu_hsi0_dpgtc",
	    CLK_CON_DIV_CLKCMU_HSI0_DPGTC, 0, 4),
	DIV(CLK_DOUT_CMU_HSI0_DPOSC, "dout_cmu_hsi0_dposc",
	    "gout_cmu_hsi0_dposc",
	    CLK_CON_DIV_CLKCMU_HSI0_DPOSC, 0, 5),
	DIV(CLK_DOUT_CMU_HSI0_NOC, "dout_cmu_hsi0_noc", "gout_cmu_hsi0_noc",
	    CLK_CON_DIV_CLKCMU_HSI0_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_HSI0_PERI, "dout_cmu_hsi0_peri", "gout_cmu_hsi0_peri",
	    CLK_CON_DIV_CLKCMU_HSI0_PERI, 0, 4),
	DIV(CLK_DOUT_CMU_HSI0_USB32DRD, "dout_cmu_hsi0_usb32drd",
	    "gout_cmu_hsi0_usb32drd",
	    CLK_CON_DIV_CLKCMU_HSI0_USB32DRD, 0, 5),
	DIV(CLK_DOUT_CMU_HSI1_NOC, "dout_cmu_hsi1_noc", "gout_cmu_hsi1_noc",
	    CLK_CON_DIV_CLKCMU_HSI1_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_HSI1_PCIE, "dout_cmu_hsi1_pcie", "gout_cmu_hsi1_pcie",
	    CLK_CON_DIV_CLKCMU_HSI1_PCIE, 0, 3),
	DIV(CLK_DOUT_CMU_HSI2_MMC_CARD, "dout_cmu_hsi2_mmc_card",
	    "gout_cmu_hsi2_mmccard",
	    CLK_CON_DIV_CLKCMU_HSI2_MMC_CARD, 0, 9),
	DIV(CLK_DOUT_CMU_HSI2_NOC, "dout_cmu_hsi2_noc", "gout_cmu_hsi2_noc",
	    CLK_CON_DIV_CLKCMU_HSI2_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_HSI2_PCIE, "dout_cmu_hsi2_pcie", "gout_cmu_hsi2_pcie",
	    CLK_CON_DIV_CLKCMU_HSI2_PCIE, 0, 3),
	DIV(CLK_DOUT_CMU_HSI2_UFS_EMBD, "dout_cmu_hsi2_ufs_embd",
	    "gout_cmu_hsi2_ufs_embd",
	    CLK_CON_DIV_CLKCMU_HSI2_UFS_EMBD, 0, 4),
	DIV(CLK_DOUT_CMU_ISPFE_NOC, "dout_cmu_ispfe_noc", "gout_cmu_ispfe_noc",
	    CLK_CON_DIV_CLKCMU_ISPFE_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_MCSC_NOC, "dout_cmu_mcsc_noc", "gout_cmu_mcsc_noc",
	    CLK_CON_DIV_CLKCMU_MCSC_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_MFC_MFC, "dout_cmu_mfc_mfc", "gout_cmu_mfc_mfc",
	    CLK_CON_DIV_CLKCMU_MFC_MFC, 0, 4),
	DIV(CLK_DOUT_CMU_MIF_NOCP, "dout_cmu_mif_nocp", "gout_cmu_mif_nocp",
	    CLK_CON_DIV_CLKCMU_MIF_NOCP, 0, 4),
	DIV(CLK_DOUT_CMU_MISC_NOC, "dout_cmu_misc_noc", "gout_cmu_misc_noc",
	    CLK_CON_DIV_CLKCMU_MISC_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_MISC_SC, "dout_cmu_misc_sc", "gout_cmu_misc_sc",
	    CLK_CON_DIV_CLKCMU_MISC_SC, 0, 4),
	DIV(CLK_DOUT_CMU_NOCL0_NOC, "dout_cmu_nocl0_noc", "gout_cmu_nocl0_noc",
	    CLK_CON_DIV_CLKCMU_NOCL0_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_NOCL1A_NOC, "dout_cmu_nocl1a_noc",
	    "gout_cmu_nocl1a_noc",
	    CLK_CON_DIV_CLKCMU_NOCL1A_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_NOCL1B_NOC, "dout_cmu_nocl1b_noc",
	    "gout_cmu_nocl1b_noc",
	    CLK_CON_DIV_CLKCMU_NOCL1B_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_NOCL2AA_NOC, "dout_cmu_nocl2aa_noc",
	    "gout_cmu_nocl2aa_noc",
	    CLK_CON_DIV_CLKCMU_NOCL2AA_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_NOCL2AB_NOC, "dout_cmu_nocl2ab_noc",
	    "gout_cmu_nocl2ab_noc",
	    CLK_CON_DIV_CLKCMU_NOCL2AB_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_PERIC0_IP, "dout_cmu_peric0_ip", "gout_cmu_peric0_ip",
	    CLK_CON_DIV_CLKCMU_PERIC0_IP, 0, 4),
	DIV(CLK_DOUT_CMU_PERIC0_NOC, "dout_cmu_peric0_noc",
	    "gout_cmu_peric0_noc",
	    CLK_CON_DIV_CLKCMU_PERIC0_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_PERIC1_IP, "dout_cmu_peric1_ip", "gout_cmu_peric1_ip",
	    CLK_CON_DIV_CLKCMU_PERIC1_IP, 0, 4),
	DIV(CLK_DOUT_CMU_PERIC1_NOC, "dout_cmu_peric1_noc",
	    "gout_cmu_peric1_noc",
	    CLK_CON_DIV_CLKCMU_PERIC1_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_RGBP_MCFP, "dout_cmu_rgbp_mcfp", "gout_cmu_rgbp_mcfp",
	    CLK_CON_DIV_CLKCMU_RGBP_MCFP, 0, 4),
	DIV(CLK_DOUT_CMU_RGBP_RGBP, "dout_cmu_rgbp_rgbp", "gout_cmu_rgbp_rgbp",
	    CLK_CON_DIV_CLKCMU_RGBP_RGBP, 0, 4),
	DIV(CLK_DOUT_CMU_TNR_ALIGN, "dout_cmu_tnr_align", "gout_cmu_tnr_align",
	    CLK_CON_DIV_CLKCMU_TNR_ALIGN, 0, 4),
	DIV(CLK_DOUT_CMU_TNR_MERGE, "dout_cmu_tnr_merge", "gout_cmu_tnr_merge",
	    CLK_CON_DIV_CLKCMU_TNR_MERGE, 0, 4),
	DIV(CLK_DOUT_CMU_TPU_NOC, "dout_cmu_tpu_noc", "gout_cmu_tpu_noc",
	    CLK_CON_DIV_CLKCMU_TPU_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_TPU_TPU, "dout_cmu_tpu_tpu", "gout_cmu_tpu_tpu",
	    CLK_CON_DIV_CLKCMU_TPU_TPU, 0, 4),
	DIV(CLK_DOUT_CMU_TPU_TPUCTL, "dout_cmu_tpu_tpuctl",
	    "gout_cmu_tpu_tpuctl",
	    CLK_CON_DIV_CLKCMU_TPU_TPUCTL, 0, 4),
	DIV(CLK_DOUT_CMU_YUVP_NOC, "dout_cmu_yuvp_noc", "gout_cmu_dns_noc",
	    CLK_CON_DIV_CLKCMU_YUVP_NOC, 0, 4),
	DIV(CLK_DOUT_CMU_CMU_BOOST, "dout_cmu_cmu_boost",
	    "gout_cmu_cmu_boost",
	    CLK_CON_DIV_DIV_CLKCMU_CMU_BOOST, 0, 2),
	DIV(CLK_DOUT_CMU_CMUREF, "dout_cmu_cmuref", "gout_cmu_top_cmuref",
	    CLK_CON_DIV_DIV_CLK_CMU_CMUREF, 0, 2),
	DIV(CLK_DOUT_CMU_SHARED0_DIV5, "dout_cmu_shared0_div5",
	    "mout_pll_shared0",
	    CLK_CON_DIV_PLL_SHARED0_DIV5, 0, 3),
};

static const struct samsung_fixed_factor_clock top_ffactor_clks[] __initconst = {
	FFACTOR(CLK_DOUT_CMU_SHARED0_DIV2, "dout_cmu_shared0_div2",
		"mout_pll_shared0", 1, 2, 0),
	FFACTOR(CLK_DOUT_CMU_SHARED0_DIV3, "dout_cmu_shared0_div3",
		"mout_pll_shared0", 1, 3, 0),
	FFACTOR(CLK_DOUT_CMU_SHARED0_DIV4, "dout_cmu_shared0_div4",
		"dout_cmu_shared0_div2", 1, 2, 0),
	FFACTOR(CLK_DOUT_CMU_SHARED1_DIV2, "dout_cmu_shared1_div2",
		"mout_pll_shared1", 1, 2, 0),
	FFACTOR(CLK_DOUT_CMU_SHARED1_DIV3, "dout_cmu_shared1_div3",
		"mout_pll_shared1", 1, 3, 0),
	FFACTOR(CLK_DOUT_CMU_SHARED1_DIV4, "dout_cmu_shared1_div4",
		"mout_pll_shared1", 1, 4, 0),
	FFACTOR(CLK_DOUT_CMU_SHARED2_DIV2, "dout_cmu_shared2_div2",
		"mout_pll_shared2", 1, 2, 0),
	FFACTOR(CLK_DOUT_CMU_SHARED3_DIV2, "dout_cmu_shared3_div2",
		"mout_pll_shared3", 1, 2, 0),
	FFACTOR(CLK_DOUT_CMU_HSI0_USBDPDBG, "dout_cmu_hsi0_usbdpdbg",
		"gout_cmu_hsi0_usbdpdbg", 1, 4, 0),
	FFACTOR(CLK_DOUT_CMU_OTP, "dout_cmu_otp", TOP_OSCCLK, 1, 8, 0),
};

static const struct samsung_gate_clock top_gate_clks[] __initconst = {
	GATE(CLK_GOUT_CMU_CPUCL0_BOOST, "gout_cmu_cpucl0_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_CPUCL0_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL1_BOOST, "gout_cmu_cpucl1_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_CPUCL1_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL2_BOOST, "gout_cmu_cpucl2_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_CPUCL2_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_MIF_BOOST, "gout_cmu_mif_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_MIF_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_MIF_SWITCH, "gout_cmu_mif_switch",
	     "mout_cmu_mif_switch",
	     CLK_CON_GAT_CLKCMU_MIF_SWITCH, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL0_BOOST, "gout_cmu_nocl0_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_NOCL0_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL1A_BOOST, "gout_cmu_nocl1a_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_NOCL1A_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL1B_BOOST, "gout_cmu_nocl1b_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_NOCL1B_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL2AA_BOOST, "gout_cmu_nocl2aa_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_NOCL2AA_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL2AB_BOOST, "gout_cmu_nocl2ab_boost",
	     "mout_cmu_cmu_boost_option1",
	     CLK_CON_GAT_CLKCMU_NOCL2AB_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_AUR_AUR, "gout_cmu_aur_aur", "mout_cmu_aur_aur",
	     CLK_CON_GAT_GATE_CLKCMU_AUR_AUR, 21, 0, 0),
	GATE(CLK_GOUT_CMU_AUR_AURCTL, "gout_cmu_aur_aurctl",
	     "mout_cmu_aur_aurctl",
	     CLK_CON_GAT_GATE_CLKCMU_AUR_AURCTL, 21, 0, 0),
	GATE(CLK_GOUT_CMU_AUR_NOC, "gout_cmu_aur_noc", "mout_cmu_aur_noc",
	     CLK_CON_GAT_GATE_CLKCMU_AUR_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_BW_NOC, "gout_cmu_bw_noc", "mout_cmu_bw_noc",
	     CLK_CON_GAT_GATE_CLKCMU_BW_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK0, "gout_cmu_cis_clk0", "mout_cmu_cis_clk0",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK0, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK1, "gout_cmu_cis_clk1", "mout_cmu_cis_clk1",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK1, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK2, "gout_cmu_cis_clk2", "mout_cmu_cis_clk2",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK2, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK3, "gout_cmu_cis_clk3", "mout_cmu_cis_clk3",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK3, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK4, "gout_cmu_cis_clk4", "mout_cmu_cis_clk4",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK4, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK5, "gout_cmu_cis_clk5", "mout_cmu_cis_clk5",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK5, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK6, "gout_cmu_cis_clk6", "mout_cmu_cis_clk6",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK6, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CIS_CLK7, "gout_cmu_cis_clk7", "mout_cmu_cis_clk7",
	     CLK_CON_GAT_GATE_CLKCMU_CIS_CLK7, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CMU_BOOST, "gout_cmu_cmu_boost", "mout_cmu_cmu_boost",
	     CLK_CON_GAT_GATE_CLKCMU_CMU_BOOST, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL0_BCI_SWITCH, "gout_cmu_cpucl0_bci_switch",
	     "mout_cmu_cpucl0_bci_switch",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL0_BCI_SWITCH, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL0_CPU_SWITCH, "gout_cmu_cpucl0_cpu_switch",
	     "mout_cmu_cpucl0_cpu_switch",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL0_CPU_SWITCH, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL0_DBG_NOC, "gout_cmu_cpucl0_dbg_noc",
	     "mout_cmu_cpucl0_dbg",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL0_DBG_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL0_DSU_SWITCH, "gout_cmu_cpucl0_dsu_switch",
	     "mout_cmu_cpucl0_dsu_switch",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL0_DSU_SWITCH, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL1_SWITCH, "gout_cmu_cpucl1_switch",
	     "mout_cmu_cpucl1_switch",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL1_SWITCH, 21, 0, 0),
	GATE(CLK_GOUT_CMU_CPUCL2_SWITCH, "gout_cmu_cpucl2_switch",
	     "mout_cmu_cpucl2_switch",
	     CLK_CON_GAT_GATE_CLKCMU_CPUCL2_SWITCH, 21, 0, 0),
	GATE(CLK_GOUT_CMU_DNS_NOC, "gout_cmu_dns_noc", "mout_cmu_yuvp_noc",
	     CLK_CON_GAT_GATE_CLKCMU_DNS_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_DPUB_DSIM, "gout_cmu_dpub_dsim", "mout_cmu_dpub_dsim",
	     CLK_CON_GAT_GATE_CLKCMU_DPUB_DSIM, 21, 0, 0),
	GATE(CLK_GOUT_CMU_DPUB_NOC, "gout_cmu_dpub_noc", "mout_cmu_dpub_noc",
	     CLK_CON_GAT_GATE_CLKCMU_DPUB_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_DPUF0_NOC, "gout_cmu_dpuf0_noc", "mout_cmu_dpuf0_noc",
	     CLK_CON_GAT_GATE_CLKCMU_DPUF0_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_DPUF1_NOC, "gout_cmu_dpuf1_noc", "mout_cmu_dpuf1_noc",
	     CLK_CON_GAT_GATE_CLKCMU_DPUF1_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_EH_NOC, "gout_cmu_eh_noc", "mout_cmu_eh_noc",
	     CLK_CON_GAT_GATE_CLKCMU_EH_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_G2D_G2D, "gout_cmu_g2d_g2d", "mout_cmu_g2d_g2d",
	     CLK_CON_GAT_GATE_CLKCMU_G2D_G2D, 21, 0, 0),
	GATE(CLK_GOUT_CMU_G2D_JPEG, "gout_cmu_g2d_jpeg", "mout_cmu_g2d_jpeg",
	     CLK_CON_GAT_GATE_CLKCMU_G2D_JPEG, 21, 0, 0),
	GATE(CLK_GOUT_CMU_G3D_GLB, "gout_cmu_g3d_glb", "mout_cmu_g3d_glb",
	     CLK_CON_GAT_GATE_CLKCMU_G3D_GLB, 21, 0, 0),
	GATE(CLK_GOUT_CMU_G3D_NOCD, "gout_cmu_g3d_nocd", "mout_cmu_g3d_nocd",
	     CLK_CON_GAT_GATE_CLKCMU_G3D_NOCD, 21, 0, 0),
	GATE(CLK_GOUT_CMU_G3D_SWITCH, "gout_cmu_g3d_switch",
	     "mout_cmu_g3d_switch",
	     CLK_CON_GAT_GATE_CLKCMU_G3D_SWITCH, 21, 0, 0),
	GATE(CLK_GOUT_CMU_G3D_TRACE, "gout_cmu_g3d_trace", "mout_cmu_g3d_trace",
	     CLK_CON_GAT_GATE_CLKCMU_G3D_TRACE, 21, 0, 0),
	GATE(CLK_GOUT_CMU_GDC_GDC0, "gout_cmu_gdc_gdc0", "mout_cmu_gdc_gdc0",
	     CLK_CON_GAT_GATE_CLKCMU_GDC_GDC0, 21, 0, 0),
	GATE(CLK_GOUT_CMU_GDC_GDC1, "gout_cmu_gdc_gdc1", "mout_cmu_gdc_gdc1",
	     CLK_CON_GAT_GATE_CLKCMU_GDC_GDC1, 21, 0, 0),
	GATE(CLK_GOUT_CMU_GDC_LME, "gout_cmu_gdc_lme", "mout_cmu_gdc_lme",
	     CLK_CON_GAT_GATE_CLKCMU_GDC_LME, 21, 0, 0),
	GATE(CLK_GOUT_CMU_GSE_NOC, "gout_cmu_gse_noc", "mout_cmu_gse_noc",
	     CLK_CON_GAT_GATE_CLKCMU_GSE_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI0_DPGTC, "gout_cmu_hsi0_dpgtc",
	     "mout_cmu_hsi0_dpgtc",
	     CLK_CON_GAT_GATE_CLKCMU_HSI0_DPGTC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI0_DPOSC, "gout_cmu_hsi0_dposc",
	     "mout_cmu_hsi0_dposc",
	     CLK_CON_GAT_GATE_CLKCMU_HSI0_DPOSC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI0_NOC, "gout_cmu_hsi0_noc", "mout_cmu_hsi0_noc",
	     CLK_CON_GAT_GATE_CLKCMU_HSI0_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI0_PERI, "gout_cmu_hsi0_peri", "mout_cmu_hsi0_peri",
	     CLK_CON_GAT_GATE_CLKCMU_HSI0_PERI, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI0_USB32DRD, "gout_cmu_hsi0_usb32drd",
	     "mout_cmu_hsi0_usb32drd",
	     CLK_CON_GAT_GATE_CLKCMU_HSI0_USB32DRD, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI0_USBDPDBG, "gout_cmu_hsi0_usbdpdbg",
	     "mout_cmu_hsi0_usbdpdbg",
	     CLK_CON_GAT_GATE_CLKCMU_HSI0_USBDPDBG, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI1_NOC, "gout_cmu_hsi1_noc", "mout_cmu_hsi1_noc",
	     CLK_CON_GAT_GATE_CLKCMU_HSI1_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI1_PCIE, "gout_cmu_hsi1_pcie", "mout_cmu_hsi1_pcie",
	     CLK_CON_GAT_GATE_CLKCMU_HSI1_PCIE, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI2_MMCCARD, "gout_cmu_hsi2_mmccard",
	     "mout_cmu_hsi2_mmc_card",
	     CLK_CON_GAT_GATE_CLKCMU_HSI2_MMCCARD, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI2_NOC, "gout_cmu_hsi2_noc", "mout_cmu_hsi2_noc",
	     CLK_CON_GAT_GATE_CLKCMU_HSI2_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI2_PCIE, "gout_cmu_hsi2_pcie", "mout_cmu_hsi2_pcie",
	     CLK_CON_GAT_GATE_CLKCMU_HSI2_PCIE, 21, 0, 0),
	GATE(CLK_GOUT_CMU_HSI2_UFS_EMBD, "gout_cmu_hsi2_ufs_embd",
	     "mout_cmu_hsi2_ufs_embd",
	     CLK_CON_GAT_GATE_CLKCMU_HSI2_UFS_EMBD, 21, 0, 0),
	GATE(CLK_GOUT_CMU_ISPFE_NOC, "gout_cmu_ispfe_noc", "mout_cmu_ispfe_noc",
	     CLK_CON_GAT_GATE_CLKCMU_ISPFE_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_MCSC_NOC, "gout_cmu_mcsc_noc", "mout_cmu_mcsc_noc",
	     CLK_CON_GAT_GATE_CLKCMU_MCSC_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_MFC_MFC, "gout_cmu_mfc_mfc", "mout_cmu_mfc_mfc",
	     CLK_CON_GAT_GATE_CLKCMU_MFC_MFC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_MIF_NOCP, "gout_cmu_mif_nocp", "mout_cmu_mif_nocp",
	     CLK_CON_GAT_GATE_CLKCMU_MIF_NOCP, 21, 0, 0),
	GATE(CLK_GOUT_CMU_MISC_NOC, "gout_cmu_misc_noc", "mout_cmu_misc_noc",
	     CLK_CON_GAT_GATE_CLKCMU_MISC_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_MISC_SC, "gout_cmu_misc_sc", "mout_cmu_misc_sc",
	     CLK_CON_GAT_GATE_CLKCMU_MISC_SC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL0_NOC, "gout_cmu_nocl0_noc", "mout_cmu_nocl0_noc",
	     CLK_CON_GAT_GATE_CLKCMU_NOCL0_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL1A_NOC, "gout_cmu_nocl1a_noc",
	     "mout_cmu_nocl1a_noc",
	     CLK_CON_GAT_GATE_CLKCMU_NOCL1A_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL1B_NOC, "gout_cmu_nocl1b_noc",
	     "mout_cmu_nocl1b_noc",
	     CLK_CON_GAT_GATE_CLKCMU_NOCL1B_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL2AA_NOC, "gout_cmu_nocl2aa_noc",
	     "mout_cmu_nocl2aa_noc",
	     CLK_CON_GAT_GATE_CLKCMU_NOCL2AA_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_NOCL2AB_NOC, "gout_cmu_nocl2ab_noc",
	     "mout_cmu_nocl2ab_noc",
	     CLK_CON_GAT_GATE_CLKCMU_NOCL2AB_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_PERIC0_IP, "gout_cmu_peric0_ip", "mout_cmu_peric0_ip",
	     CLK_CON_GAT_GATE_CLKCMU_PERIC0_IP, 21, 0, 0),
	GATE(CLK_GOUT_CMU_PERIC0_NOC, "gout_cmu_peric0_noc",
	     "mout_cmu_peric0_noc",
	     CLK_CON_GAT_GATE_CLKCMU_PERIC0_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_PERIC1_IP, "gout_cmu_peric1_ip", "mout_cmu_peric1_ip",
	     CLK_CON_GAT_GATE_CLKCMU_PERIC1_IP, 21, 0, 0),
	GATE(CLK_GOUT_CMU_PERIC1_NOC, "gout_cmu_peric1_noc",
	     "mout_cmu_peric1_noc",
	     CLK_CON_GAT_GATE_CLKCMU_PERIC1_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_RGBP_MCFP, "gout_cmu_rgbp_mcfp", "mout_cmu_rgbp_mcfp",
	     CLK_CON_GAT_GATE_CLKCMU_RGBP_MCFP, 21, 0, 0),
	GATE(CLK_GOUT_CMU_RGBP_RGBP, "gout_cmu_rgbp_rgbp", "mout_cmu_rgbp_rgbp",
	     CLK_CON_GAT_GATE_CLKCMU_RGBP_RGBP, 21, 0, 0),
	GATE(CLK_GOUT_CMU_TNR_ALIGN, "gout_cmu_tnr_align", "mout_cmu_tnr_align",
	     CLK_CON_GAT_GATE_CLKCMU_TNR_ALIGN, 21, 0, 0),
	GATE(CLK_GOUT_CMU_TNR_MERGE, "gout_cmu_tnr_merge", "mout_cmu_tnr_merge",
	     CLK_CON_GAT_GATE_CLKCMU_TNR_MERGE, 21, 0, 0),
	GATE(CLK_GOUT_CMU_TOP_CMUREF, "gout_cmu_top_cmuref",
	     "mout_cmu_top_cmuref",
	     CLK_CON_GAT_GATE_CLKCMU_TOP_CMUREF, 21, 0, 0),
	GATE(CLK_GOUT_CMU_TPU_NOC, "gout_cmu_tpu_noc", "mout_cmu_tpu_noc",
	     CLK_CON_GAT_GATE_CLKCMU_TPU_NOC, 21, 0, 0),
	GATE(CLK_GOUT_CMU_TPU_TPU, "gout_cmu_tpu_tpu", "mout_cmu_tpu_tpu",
	     CLK_CON_GAT_GATE_CLKCMU_TPU_TPU, 21, 0, 0),
	GATE(CLK_GOUT_CMU_TPU_TPUCTL, "gout_cmu_tpu_tpuctl",
	     "mout_cmu_tpu_tpuctl",
	     CLK_CON_GAT_GATE_CLKCMU_TPU_TPUCTL, 21, 0, 0),
};

static const struct samsung_cmu_info top_cmu_info __initconst = {
	.pll_clks		= top_pll_clks,
	.nr_pll_clks		= ARRAY_SIZE(top_pll_clks),
	.mux_clks		= top_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(top_mux_clks),
	.div_clks		= top_div_clks,
	.nr_div_clks		= ARRAY_SIZE(top_div_clks),
	.fixed_factor_clks	= top_ffactor_clks,
	.nr_fixed_factor_clks	= ARRAY_SIZE(top_ffactor_clks),
	.gate_clks		= top_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(top_gate_clks),
	.nr_clk_ids		= CLKS_NR_TOP,
	.clk_regs		= top_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(top_clk_regs),
	.auto_clock_gate	= true,
	.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
	.option_offset		= CMU_CMU_TOP_CONTROLLER_OPTION,
};

static struct clk_hw * __init gs301_register_input(struct device_node *np,
						   const char *name,
						   const char *input)
{
	struct clk_hw *hw;

	hw = clk_hw_register_fixed_factor_fwname(NULL, np, name, input,
						 CLK_SET_RATE_PARENT, 1, 1);
	if (IS_ERR(hw))
		pr_err("%pOF: failed to register %s: %pe\n", np, input, hw);

	return hw;
}

static void __init gs301_cmu_top_init(struct device_node *np)
{
	if (IS_ERR(gs301_register_input(np, TOP_OSCCLK, "oscclk")))
		return;

	exynos_arm64_register_cmu(NULL, np, &top_cmu_info);
}

CLK_OF_DECLARE(gs301_cmu_top, "google,gs301-cmu-top",
	       gs301_cmu_top_init);

/* Register offset definitions for CMU_APM (0x15400000) */
#define APM_CMU_APM_CONTROLLER_OPTION					0x0800
#define CLKOUT_CON_BLK_APM_CMU_APM_CLKOUT0				0x0810
#define CLK_CON_MUX_MUX_CLKCMU_APM_FUNC					0x1000
#define CLK_CON_MUX_MUX_CLKCMU_APM_FUNCSRC				0x1004
#define CLK_CON_DIV_DIV_CLK_APM_BOOST					0x1800
#define CLK_CON_DIV_DIV_CLK_APM_I3C_PMIC				0x1804
#define CLK_CON_DIV_DIV_CLK_APM_NOC					0x1808
#define CLK_CON_DIV_DIV_CLK_APM_NOC_LH					0x180c
#define CLK_CON_DIV_DIV_CLK_APM_USI0_UART				0x1810
#define CLK_CON_DIV_DIV_CLK_APM_USI0_USI				0x1814
#define CLK_CON_DIV_DIV_CLK_APM_USI1_UART				0x1818
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_GPIO_CUSTOM_ALIVE_IPCLKPORT_PCLK	0x2000
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_INTCOMB_VGPIO2APM_IPCLKPORT_PCLK	0x2004
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_INTCOMB_VGPIO2AP_IPCLKPORT_PCLK	0x2008
#define CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_INTCOMB_VGPIO2PMU_IPCLKPORT_PCLK	0x200c
#define CLK_CON_GAT_CLK_BLK_APM_UID_APM_CMU_APM_IPCLKPORT_PCLK		0x2010
#define CLK_CON_GAT_CLK_BLK_APM_UID_APM_DMA_IPCLKPORT_PCLK		0x2014
#define CLK_CON_GAT_CLK_BLK_APM_UID_APM_I3C_PMIC_IPCLKPORT_I_PCLK	0x2018
#define CLK_CON_GAT_CLK_BLK_APM_UID_APM_I3C_PMIC_IPCLKPORT_I_SCLK	0x201c
#define CLK_CON_GAT_CLK_BLK_APM_UID_D_TZPC_APM_CUSTOM_IPCLKPORT_PCLK	0x2020
#define CLK_CON_GAT_CLK_BLK_APM_UID_GPC_APM_CUSTOM_IPCLKPORT_PCLK	0x2024
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_LG_SCAN2DRAM_CD_IPCLKPORT_I_CLK	0x2028
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_LP_ALIVE_CPUCL0_CD_IPCLKPORT_I_CLK	0x202c
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_LP_AOC_ALIVE_CU_IPCLKPORT_I_CLK	0x2030
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_P_ALIVE_CU_IPCLKPORT_I_CLK	0x2034
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_LG_SCAN2DRAM_CD_IPCLKPORT_I_CLK	0x2038
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_LP_ALIVE_CPUCL0_CD_IPCLKPORT_I_CLK	0x203c
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_LP_AOC_ALIVE_CU_IPCLKPORT_I_CLK	0x2040
#define CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_P_ALIVE_CU_IPCLKPORT_I_CLK	0x2044
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURCORE0_IPCLKPORT_PCLK	0x2048
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURCORE1_IPCLKPORT_PCLK	0x204c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURCORE2_IPCLKPORT_PCLK	0x2050
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURMCU_IPCLKPORT_PCLK	0x2054
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_AURMCU_IPCLKPORT_PCLK	0x2058
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_AUR_IPCLKPORT_PCLK	0x205c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AOCA32_IPCLKPORT_PCLK	0x2060
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AOCF1_IPCLKPORT_PCLK	0x2064
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AOCP6_IPCLKPORT_PCLK	0x2068
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURCORE0_IPCLKPORT_PCLK	0x206c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURCORE1_IPCLKPORT_PCLK	0x2070
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURCORE2_IPCLKPORT_PCLK	0x2074
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS0_IPCLKPORT_PCLK	0x2078
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS1_IPCLKPORT_PCLK	0x207c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS2_IPCLKPORT_PCLK	0x2080
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS3_IPCLKPORT_PCLK	0x2084
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS4_IPCLKPORT_PCLK	0x2088
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUTZ_IPCLKPORT_PCLK	0x208c
#define CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_TPU_AURMCU_IPCLKPORT_PCLK	0x2090
#define CLK_CON_GAT_CLK_BLK_APM_UID_PMU_IPCLKPORT_ACLK			0x2094
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_GREBE_DBGCORE_IPCLKPORT_CLK	0x2098
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_GREBE_IPCLKPORT_CLK	0x209c
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_I3C_PMIC_IPCLKPORT_CLK	0x20a0
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_NOC_IPCLKPORT_CLK	0x20a4
#define CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_NOC_LH_IPCLKPORT_CLK	0x20a8
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_LP_AOC_ALIVE_IPCLKPORT_I_CLK	0x20ac
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_P_ALIVE_IPCLKPORT_I_CLK	0x20b0
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LG_SCAN2DRAM_IPCLKPORT_I_CLK	0x20b4
#define CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_ALIVE_CPUCL0_IPCLKPORT_I_CLK	0x20b8
#define CLK_CON_GAT_CLK_BLK_APM_UID_SYSMMU_S0_ALIVE_IPCLKPORT_CLK	0x20bc
#define CLK_CON_GAT_CLK_BLK_APM_UID_SYSREG_APM_CUSTOM_IPCLKPORT_PCLK	0x20c0
#define CLK_CON_GAT_CLK_BLK_APM_UID_XIU_D_ALIVE_IPCLKPORT_ACLK		0x20c4
#define CLK_CON_GAT_CLK_CMU_BOOST_OPTION1				0x20c8
#define CLK_CON_GAT_CLK_NOCL0_BOOST_OPTION1				0x20cc
#define CLK_CON_GAT_CLK_NOCL1B_BOOST_OPTION1				0x20d0
#define CLK_CON_GAT_GATE_CLKCMU_APM_FUNC				0x20d4
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_GPIO_ALIVE_IPCLKPORT_PCLK	0x20d8
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_GPIO_FAR_ALIVE_IPCLKPORT_PCLK	0x20dc
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_PMU_ALIVE_IPCLKPORT_PCLK	0x20e0
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_UART_IPCLKPORT_IPCLK	0x20e4
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_UART_IPCLKPORT_PCLK	0x20e8
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_USI_IPCLKPORT_IPCLK	0x20ec
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_USI_IPCLKPORT_PCLK	0x20f0
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI1_UART_INT_IPCLKPORT_IPCLK	0x20f4
#define CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI1_UART_INT_IPCLKPORT_PCLK	0x20f8
#define CLK_CON_GAT_GOUT_BLK_APM_UID_D_TZPC_APM_IPCLKPORT_PCLK		0x20fc
#define CLK_CON_GAT_GOUT_BLK_APM_UID_GPC_APM_IPCLKPORT_PCLK		0x2100
#define CLK_CON_GAT_GOUT_BLK_APM_UID_GREBEINTEGRATION_IPCLKPORT_HCLK	0x2104
#define CLK_CON_GAT_GOUT_BLK_APM_UID_INTMEM_IPCLKPORT_ACLK		0x2108
#define CLK_CON_GAT_GOUT_BLK_APM_UID_INTMEM_IPCLKPORT_PCLK		0x210c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_LH_AXI_MI_IG_SWD_IPCLKPORT_I_CLK	0x2110
#define CLK_CON_GAT_GOUT_BLK_APM_UID_LH_AXI_SI_D_ALIVE_IPCLKPORT_I_CLK	0x2114
#define CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_AOC_IPCLKPORT_PCLK	0x2118
#define CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_AP_IPCLKPORT_PCLK	0x211c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_GSA_IPCLKPORT_PCLK	0x2120
#define CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_SWD_IPCLKPORT_PCLK	0x2124
#define CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_TPU_IPCLKPORT_PCLK	0x2128
#define CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_AP_DBGCORE_IPCLKPORT_PCLK	0x212c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_PMU_INTR_GEN_IPCLKPORT_PCLK	0x2130
#define CLK_CON_GAT_GOUT_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_ACLK	0x2134
#define CLK_CON_GAT_GOUT_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_PCLK	0x2138
#define CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_CLK_APM_NOC_IPCLKPORT_CLK	0x213c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_USI0_UART_IPCLKPORT_CLK	0x2140
#define CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_USI0_USI_IPCLKPORT_CLK	0x2144
#define CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_USI1_UART_INT_IPCLKPORT_CLK	0x2148
#define CLK_CON_GAT_GOUT_BLK_APM_UID_RTC_IPCLKPORT_PCLK			0x214c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_D_ALIVE_IPCLKPORT_ACLK	0x2150
#define CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_D_ALIVE_IPCLKPORT_PCLK	0x2154
#define CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_LP_ALIVE_CPUCL0_IPCLKPORT_ACLK	0x2158
#define CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_LP_ALIVE_CPUCL0_IPCLKPORT_PCLK	0x215c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_SS_DBGCORE_IPCLKPORT_SS_DBGCORE_IPCLKPORT_HCLK	0x2160
#define CLK_CON_GAT_GOUT_BLK_APM_UID_SYSMMU_S0_PMMU0_ALIVE_IPCLKPORT_CLK	0x2164
#define CLK_CON_GAT_GOUT_BLK_APM_UID_SYSREG_APM_IPCLKPORT_PCLK		0x2168
#define CLK_CON_GAT_GOUT_BLK_APM_UID_TRTC_IPCLKPORT_PCLK		0x216c
#define CLK_CON_GAT_GOUT_BLK_APM_UID_WDT_APM_IPCLKPORT_PCLK		0x2170
#define CLK_CON_GAT_GOUT_BLK_APM_UID_XIU_DP_ALIVE_IPCLKPORT_ACLK	0x2174
#define DMYQCH_CON_APM_I3C_PMIC_QCH_S					0x3000
#define QCH_CON_APBIF_GPIO_ALIVE_QCH					0x303c
#define QCH_CON_APBIF_GPIO_CUSTOM_ALIVE_QCH				0x3040
#define QCH_CON_APBIF_GPIO_FAR_ALIVE_QCH				0x3044
#define QCH_CON_APBIF_INTCOMB_VGPIO2APM_QCH				0x3048
#define QCH_CON_APBIF_INTCOMB_VGPIO2AP_QCH				0x304c
#define QCH_CON_APBIF_INTCOMB_VGPIO2PMU_QCH				0x3050
#define QCH_CON_APBIF_PMU_ALIVE_QCH					0x3054
#define QCH_CON_APM_CMU_APM_QCH						0x3058
#define QCH_CON_APM_DMA_QCH						0x305c
#define QCH_CON_APM_I3C_PMIC_QCH_P					0x3060
#define QCH_CON_APM_USI0_UART_QCH					0x3064
#define QCH_CON_APM_USI0_USI_QCH					0x3068
#define QCH_CON_APM_USI1_UART_INT_QCH					0x306c
#define QCH_CON_D_TZPC_APM_CUSTOM_QCH					0x3070
#define QCH_CON_D_TZPC_APM_QCH						0x3074
#define QCH_CON_GPC_APM_CUSTOM_QCH					0x3078
#define QCH_CON_GPC_APM_QCH						0x307c
#define QCH_CON_GREBEINTEGRATION_QCH_DBG				0x3080
#define QCH_CON_GREBEINTEGRATION_QCH_GREBE				0x3084
#define QCH_CON_INTMEM_QCH						0x3088
#define QCH_CON_LH_AXI_MI_IG_SWD_QCH					0x308c
#define QCH_CON_LH_AXI_MI_LG_SCAN2DRAM_CD_QCH				0x3090
#define QCH_CON_LH_AXI_MI_LP_ALIVE_CPUCL0_CD_QCH			0x3094
#define QCH_CON_LH_AXI_MI_LP_AOC_ALIVE_CU_QCH				0x3098
#define QCH_CON_LH_AXI_MI_P_ALIVE_CU_QCH				0x309c
#define QCH_CON_LH_AXI_SI_D_ALIVE_QCH					0x30a0
#define QCH_CON_LH_AXI_SI_LG_SCAN2DRAM_CD_QCH				0x30a4
#define QCH_CON_LH_AXI_SI_LP_ALIVE_CPUCL0_CD_QCH			0x30a8
#define QCH_CON_LH_AXI_SI_LP_AOC_ALIVE_CU_QCH				0x30ac
#define QCH_CON_LH_AXI_SI_P_ALIVE_CU_QCH				0x30b0
#define QCH_CON_MAILBOX_AOC_AURCORE0_QCH				0x30b4
#define QCH_CON_MAILBOX_AOC_AURCORE1_QCH				0x30b8
#define QCH_CON_MAILBOX_AOC_AURCORE2_QCH				0x30bc
#define QCH_CON_MAILBOX_AOC_AURMCU_QCH					0x30c0
#define QCH_CON_MAILBOX_APM_AOC_QCH					0x30c4
#define QCH_CON_MAILBOX_APM_AP_QCH					0x30c8
#define QCH_CON_MAILBOX_APM_AURMCU_QCH					0x30cc
#define QCH_CON_MAILBOX_APM_AUR_QCH					0x30d0
#define QCH_CON_MAILBOX_APM_GSA_QCH					0x30d4
#define QCH_CON_MAILBOX_APM_SWD_QCH					0x30d8
#define QCH_CON_MAILBOX_APM_TPU_QCH					0x30dc
#define QCH_CON_MAILBOX_AP_AOCA32_QCH					0x30e0
#define QCH_CON_MAILBOX_AP_AOCF1_QCH					0x30e4
#define QCH_CON_MAILBOX_AP_AOCP6_QCH					0x30e8
#define QCH_CON_MAILBOX_AP_AURCORE0_QCH					0x30ec
#define QCH_CON_MAILBOX_AP_AURCORE1_QCH					0x30f0
#define QCH_CON_MAILBOX_AP_AURCORE2_QCH					0x30f4
#define QCH_CON_MAILBOX_AP_AURMCUNS0_QCH				0x30f8
#define QCH_CON_MAILBOX_AP_AURMCUNS1_QCH				0x30fc
#define QCH_CON_MAILBOX_AP_AURMCUNS2_QCH				0x3100
#define QCH_CON_MAILBOX_AP_AURMCUNS3_QCH				0x3104
#define QCH_CON_MAILBOX_AP_AURMCUNS4_QCH				0x3108
#define QCH_CON_MAILBOX_AP_AURMCUTZ_QCH					0x310c
#define QCH_CON_MAILBOX_AP_DBGCORE_QCH					0x3110
#define QCH_CON_MAILBOX_TPU_AURMCU_QCH					0x3114
#define QCH_CON_PMU_INTR_GEN_QCH					0x3118
#define QCH_CON_PMU_QCH							0x311c
#define QCH_CON_ROM_CRC32_HOST_QCH					0x3120
#define QCH_CON_RSTNSYNC_CLK_APM_GREBE_DBGCORE_QCH			0x3124
#define QCH_CON_RSTNSYNC_CLK_APM_GREBE_QCH				0x3128
#define QCH_CON_RTC_QCH							0x312c
#define QCH_CON_SLH_AXI_MI_LP_AOC_ALIVE_QCH				0x3130
#define QCH_CON_SLH_AXI_MI_P_ALIVE_QCH					0x3134
#define QCH_CON_SLH_AXI_SI_LG_SCAN2DRAM_QCH				0x3138
#define QCH_CON_SLH_AXI_SI_LP_ALIVE_CPUCL0_QCH				0x313c
#define QCH_CON_SSMT_D_ALIVE_QCH					0x3140
#define QCH_CON_SSMT_LP_ALIVE_CPUCL0_QCH				0x3144
#define QCH_CON_SS_DBGCORE_QCH_DBG					0x3148
#define QCH_CON_SS_DBGCORE_QCH_GREBE					0x314c
#define QCH_CON_SYSMMU_S0_ALIVE_QCH					0x3150
#define QCH_CON_SYSMMU_S0_PMMU0_ALIVE_QCH				0x3154
#define QCH_CON_SYSREG_APM_CUSTOM_QCH					0x3158
#define QCH_CON_SYSREG_APM_QCH						0x315c
#define QCH_CON_TRTC_QCH						0x3160
#define QCH_CON_WDT_APM_QCH						0x3180

static const unsigned long apm_clk_regs[] __initconst = {
	CLK_CON_DIV_DIV_CLK_APM_BOOST,
	CLK_CON_DIV_DIV_CLK_APM_I3C_PMIC,
	CLK_CON_DIV_DIV_CLK_APM_NOC,
	CLK_CON_DIV_DIV_CLK_APM_NOC_LH,
	CLK_CON_DIV_DIV_CLK_APM_USI0_UART,
	CLK_CON_DIV_DIV_CLK_APM_USI0_USI,
	CLK_CON_DIV_DIV_CLK_APM_USI1_UART,
	CLK_CON_MUX_MUX_CLKCMU_APM_FUNC,
	CLK_CON_MUX_MUX_CLKCMU_APM_FUNCSRC,
	DMYQCH_CON_APM_I3C_PMIC_QCH_S,
	QCH_CON_APBIF_GPIO_ALIVE_QCH,
	QCH_CON_APBIF_GPIO_CUSTOM_ALIVE_QCH,
	QCH_CON_APBIF_GPIO_FAR_ALIVE_QCH,
	QCH_CON_APBIF_INTCOMB_VGPIO2APM_QCH,
	QCH_CON_APBIF_INTCOMB_VGPIO2AP_QCH,
	QCH_CON_APBIF_INTCOMB_VGPIO2PMU_QCH,
	QCH_CON_APBIF_PMU_ALIVE_QCH,
	QCH_CON_APM_CMU_APM_QCH,
	QCH_CON_APM_DMA_QCH,
	QCH_CON_APM_I3C_PMIC_QCH_P,
	QCH_CON_APM_USI0_UART_QCH,
	QCH_CON_APM_USI0_USI_QCH,
	QCH_CON_APM_USI1_UART_INT_QCH,
	QCH_CON_D_TZPC_APM_CUSTOM_QCH,
	QCH_CON_D_TZPC_APM_QCH,
	QCH_CON_GPC_APM_CUSTOM_QCH,
	QCH_CON_GPC_APM_QCH,
	QCH_CON_GREBEINTEGRATION_QCH_DBG,
	QCH_CON_GREBEINTEGRATION_QCH_GREBE,
	QCH_CON_INTMEM_QCH,
	QCH_CON_LH_AXI_MI_IG_SWD_QCH,
	QCH_CON_LH_AXI_MI_LG_SCAN2DRAM_CD_QCH,
	QCH_CON_LH_AXI_MI_LP_ALIVE_CPUCL0_CD_QCH,
	QCH_CON_LH_AXI_MI_LP_AOC_ALIVE_CU_QCH,
	QCH_CON_LH_AXI_MI_P_ALIVE_CU_QCH,
	QCH_CON_LH_AXI_SI_D_ALIVE_QCH,
	QCH_CON_LH_AXI_SI_LG_SCAN2DRAM_CD_QCH,
	QCH_CON_LH_AXI_SI_LP_ALIVE_CPUCL0_CD_QCH,
	QCH_CON_LH_AXI_SI_LP_AOC_ALIVE_CU_QCH,
	QCH_CON_LH_AXI_SI_P_ALIVE_CU_QCH,
	QCH_CON_MAILBOX_AOC_AURCORE0_QCH,
	QCH_CON_MAILBOX_AOC_AURCORE1_QCH,
	QCH_CON_MAILBOX_AOC_AURCORE2_QCH,
	QCH_CON_MAILBOX_AOC_AURMCU_QCH,
	QCH_CON_MAILBOX_APM_AOC_QCH,
	QCH_CON_MAILBOX_APM_AP_QCH,
	QCH_CON_MAILBOX_APM_AURMCU_QCH,
	QCH_CON_MAILBOX_APM_AUR_QCH,
	QCH_CON_MAILBOX_APM_GSA_QCH,
	QCH_CON_MAILBOX_APM_SWD_QCH,
	QCH_CON_MAILBOX_APM_TPU_QCH,
	QCH_CON_MAILBOX_AP_AOCA32_QCH,
	QCH_CON_MAILBOX_AP_AOCF1_QCH,
	QCH_CON_MAILBOX_AP_AOCP6_QCH,
	QCH_CON_MAILBOX_AP_AURCORE0_QCH,
	QCH_CON_MAILBOX_AP_AURCORE1_QCH,
	QCH_CON_MAILBOX_AP_AURCORE2_QCH,
	QCH_CON_MAILBOX_AP_AURMCUNS0_QCH,
	QCH_CON_MAILBOX_AP_AURMCUNS1_QCH,
	QCH_CON_MAILBOX_AP_AURMCUNS2_QCH,
	QCH_CON_MAILBOX_AP_AURMCUNS3_QCH,
	QCH_CON_MAILBOX_AP_AURMCUNS4_QCH,
	QCH_CON_MAILBOX_AP_AURMCUTZ_QCH,
	QCH_CON_MAILBOX_AP_DBGCORE_QCH,
	QCH_CON_MAILBOX_TPU_AURMCU_QCH,
	QCH_CON_PMU_INTR_GEN_QCH,
	QCH_CON_PMU_QCH,
	QCH_CON_ROM_CRC32_HOST_QCH,
	QCH_CON_RSTNSYNC_CLK_APM_GREBE_DBGCORE_QCH,
	QCH_CON_RSTNSYNC_CLK_APM_GREBE_QCH,
	QCH_CON_RTC_QCH,
	QCH_CON_SLH_AXI_MI_LP_AOC_ALIVE_QCH,
	QCH_CON_SLH_AXI_MI_P_ALIVE_QCH,
	QCH_CON_SLH_AXI_SI_LG_SCAN2DRAM_QCH,
	QCH_CON_SLH_AXI_SI_LP_ALIVE_CPUCL0_QCH,
	QCH_CON_SSMT_D_ALIVE_QCH,
	QCH_CON_SSMT_LP_ALIVE_CPUCL0_QCH,
	QCH_CON_SS_DBGCORE_QCH_DBG,
	QCH_CON_SS_DBGCORE_QCH_GREBE,
	QCH_CON_SYSMMU_S0_ALIVE_QCH,
	QCH_CON_SYSMMU_S0_PMMU0_ALIVE_QCH,
	QCH_CON_SYSREG_APM_CUSTOM_QCH,
	QCH_CON_SYSREG_APM_QCH,
	QCH_CON_TRTC_QCH,
	QCH_CON_WDT_APM_QCH,
	CLKOUT_CON_BLK_APM_CMU_APM_CLKOUT0,
	APM_CMU_APM_CONTROLLER_OPTION,
};

PNAME(mout_apm_func_p)			= { APM_OSCCLK,
					    "mout_apm_funcsrc",
					    "pad_clk_apm",
					    APM_OSCCLK };
PNAME(mout_apm_funcsrc_p)		= { "pll_alv_div2_apm",
					    "pll_alv_div4_apm",
					    "pll_alv_div16_apm",
					    "pll_alv_div8_apm" };

static const struct samsung_fixed_rate_clock apm_fixed_clks[] __initconst = {
	FRATE(CLK_APM_PLL_DIV2_APM, "pll_alv_div2_apm", NULL, 0, 393216000),
	FRATE(CLK_APM_PLL_DIV4_APM, "pll_alv_div4_apm", NULL, 0, 196608000),
	FRATE(CLK_APM_PLL_DIV8_APM, "pll_alv_div8_apm", NULL, 0, 98304000),
	FRATE(CLK_APM_PLL_DIV16_APM, "pll_alv_div16_apm", NULL, 0, 49152000),
	FRATE(0, "pad_clk_apm", NULL, 0, 100000000),
};

static const struct samsung_mux_clock apm_mux_clks[] __initconst = {
	MUX(CLK_MOUT_APM_FUNC, "mout_apm_func", mout_apm_func_p,
	    CLK_CON_MUX_MUX_CLKCMU_APM_FUNC, 0, 2),
	MUX(CLK_MOUT_APM_FUNCSRC, "mout_apm_funcsrc", mout_apm_funcsrc_p,
	    CLK_CON_MUX_MUX_CLKCMU_APM_FUNCSRC, 0, 2),
};

static const struct samsung_div_clock apm_div_clks[] __initconst = {
	DIV(CLK_DOUT_APM_BOOST, "dout_apm_boost", "gout_apm_func",
	    CLK_CON_DIV_DIV_CLK_APM_BOOST, 0, 2),
	DIV(CLK_DOUT_APM_I3C_PMIC, "dout_apm_i3c_pmic", "gout_apm_func",
	    CLK_CON_DIV_DIV_CLK_APM_I3C_PMIC, 0, 4),
	DIV(CLK_DOUT_APM_NOC, "dout_apm_noc", "gout_apm_func",
	    CLK_CON_DIV_DIV_CLK_APM_NOC, 0, 3),
	DIV(CLK_DOUT_APM_NOC_LH, "dout_apm_noc_lh", "dout_apm_noc",
	    CLK_CON_DIV_DIV_CLK_APM_NOC_LH, 0, 3),
	DIV(CLK_DOUT_APM_USI0_UART, "dout_apm_usi0_uart", "gout_apm_func",
	    CLK_CON_DIV_DIV_CLK_APM_USI0_UART, 0, 7),
	DIV(CLK_DOUT_APM_USI0_USI, "dout_apm_usi0_usi", "gout_apm_func",
	    CLK_CON_DIV_DIV_CLK_APM_USI0_USI, 0, 7),
	DIV(CLK_DOUT_APM_USI1_UART, "dout_apm_usi1_uart", "gout_apm_func",
	    CLK_CON_DIV_DIV_CLK_APM_USI1_UART, 0, 7),
};

static const struct samsung_gate_clock apm_gate_clks[] __initconst = {
	GATE(CLK_GOUT_APM_APBIF_GPIO_CUSTOM_ALIVE_PCLK,
	     "gout_apm_apbif_gpio_custom_alive_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_GPIO_CUSTOM_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_INTCOMB_VGPIO2APM_PCLK,
	     "gout_apm_apbif_intcomb_vgpio2apm_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_INTCOMB_VGPIO2APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_INTCOMB_VGPIO2AP_PCLK,
	     "gout_apm_apbif_intcomb_vgpio2ap_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_INTCOMB_VGPIO2AP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_INTCOMB_VGPIO2PMU_PCLK,
	     "gout_apm_apbif_intcomb_vgpio2pmu_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APBIF_INTCOMB_VGPIO2PMU_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_CMU_APM_PCLK, "gout_apm_apm_cmu_apm_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APM_CMU_APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_DMA_PCLK, "gout_apm_apm_dma_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APM_DMA_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_I3C_PMIC_I_PCLK, "gout_apm_apm_i3c_pmic_i_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APM_I3C_PMIC_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_I3C_PMIC_I_SCLK, "gout_apm_apm_i3c_pmic_i_sclk",
	     "dout_apm_i3c_pmic",
	     CLK_CON_GAT_CLK_BLK_APM_UID_APM_I3C_PMIC_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_D_TZPC_APM_CUSTOM_PCLK,
	     "gout_apm_d_tzpc_apm_custom_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_D_TZPC_APM_CUSTOM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_GPC_APM_CUSTOM_PCLK, "gout_apm_gpc_apm_custom_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_GPC_APM_CUSTOM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_MI_LG_SCAN2DRAM_CD_I_CLK,
	     "gout_apm_lh_axi_mi_lg_scan2dram_cd_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_LG_SCAN2DRAM_CD_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_MI_LP_ALIVE_CPUCL0_CD_I_CLK,
	     "gout_apm_lh_axi_mi_lp_alive_cpucl0_cd_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_LP_ALIVE_CPUCL0_CD_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_MI_LP_AOC_ALIVE_CU_I_CLK,
	     "gout_apm_lh_axi_mi_lp_aoc_alive_cu_i_clk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_LP_AOC_ALIVE_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_MI_P_ALIVE_CU_I_CLK,
	     "gout_apm_lh_axi_mi_p_alive_cu_i_clk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_MI_P_ALIVE_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_SI_LG_SCAN2DRAM_CD_I_CLK,
	     "gout_apm_lh_axi_si_lg_scan2dram_cd_i_clk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_LG_SCAN2DRAM_CD_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_SI_LP_ALIVE_CPUCL0_CD_I_CLK,
	     "gout_apm_lh_axi_si_lp_alive_cpucl0_cd_i_clk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_LP_ALIVE_CPUCL0_CD_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_SI_LP_AOC_ALIVE_CU_I_CLK,
	     "gout_apm_lh_axi_si_lp_aoc_alive_cu_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_LP_AOC_ALIVE_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_SI_P_ALIVE_CU_I_CLK,
	     "gout_apm_lh_axi_si_p_alive_cu_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_LH_AXI_SI_P_ALIVE_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AOC_AURCORE0_PCLK,
	     "gout_apm_mailbox_aoc_aurcore0_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURCORE0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AOC_AURCORE1_PCLK,
	     "gout_apm_mailbox_aoc_aurcore1_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURCORE1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AOC_AURCORE2_PCLK,
	     "gout_apm_mailbox_aoc_aurcore2_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURCORE2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AOC_AURMCU_PCLK,
	     "gout_apm_mailbox_aoc_aurmcu_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AOC_AURMCU_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_APM_AURMCU_PCLK,
	     "gout_apm_mailbox_apm_aurmcu_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_AURMCU_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_APM_AUR_PCLK, "gout_apm_mailbox_apm_aur_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_APM_AUR_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AOCA32_PCLK,
	     "gout_apm_mailbox_ap_aoca32_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AOCA32_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AOCF1_PCLK,
	     "gout_apm_mailbox_ap_aocf1_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AOCF1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AOCP6_PCLK,
	     "gout_apm_mailbox_ap_aocp6_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AOCP6_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURCORE0_PCLK,
	     "gout_apm_mailbox_ap_aurcore0_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURCORE0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURCORE1_PCLK,
	     "gout_apm_mailbox_ap_aurcore1_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURCORE1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURCORE2_PCLK,
	     "gout_apm_mailbox_ap_aurcore2_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURCORE2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURMCUNS0_PCLK,
	     "gout_apm_mailbox_ap_aurmcuns0_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURMCUNS1_PCLK,
	     "gout_apm_mailbox_ap_aurmcuns1_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURMCUNS2_PCLK,
	     "gout_apm_mailbox_ap_aurmcuns2_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURMCUNS3_PCLK,
	     "gout_apm_mailbox_ap_aurmcuns3_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS3_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURMCUNS4_PCLK,
	     "gout_apm_mailbox_ap_aurmcuns4_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUNS4_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_AURMCUTZ_PCLK,
	     "gout_apm_mailbox_ap_aurmcutz_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_AP_AURMCUTZ_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_TPU_AURMCU_PCLK,
	     "gout_apm_mailbox_tpu_aurmcu_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_MAILBOX_TPU_AURMCU_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_PMU_ACLK, "gout_apm_pmu_aclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_PMU_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_CLK_APM_GREBE_DBGCORE_CLK,
	     "gout_apm_clk_apm_grebe_dbgcore_clk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_GREBE_DBGCORE_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_CLK_APM_GREBE_CLK, "gout_apm_clk_apm_grebe_clk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_GREBE_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_CLK_APM_I3C_PMIC_CLK, "gout_apm_clk_apm_i3c_pmic_clk",
	     "dout_apm_i3c_pmic",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_CLK_APM_I3C_PMIC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SR_CLK_APM_NOC_CLK, "gout_apm_sr_clk_apm_noc_clk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_NOC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SR_CLK_APM_NOC_LH_CLK,
	     "gout_apm_sr_clk_apm_noc_lh_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_NOC_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_MI_LP_AOC_ALIVE_I_CLK,
	     "gout_apm_slh_axi_mi_lp_aoc_alive_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_LP_AOC_ALIVE_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_MI_P_ALIVE_I_CLK,
	     "gout_apm_slh_axi_mi_p_alive_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_MI_P_ALIVE_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_SI_LG_SCAN2DRAM_I_CLK,
	     "gout_apm_slh_axi_si_lg_scan2dram_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LG_SCAN2DRAM_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SLH_AXI_SI_LP_ALIVE_CPUCL0_I_CLK,
	     "gout_apm_slh_axi_si_lp_alive_cpucl0_i_clk", "dout_apm_noc_lh",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SLH_AXI_SI_LP_ALIVE_CPUCL0_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SYSMMU_S0_ALIVE_CLK, "gout_apm_sysmmu_s0_alive_clk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SYSMMU_S0_ALIVE_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SYSREG_APM_CUSTOM_PCLK,
	     "gout_apm_sysreg_apm_custom_pclk", "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_SYSREG_APM_CUSTOM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_XIU_D_ALIVE_ACLK, "gout_apm_xiu_d_alive_aclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_CLK_BLK_APM_UID_XIU_D_ALIVE_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_CMU_BOOST_OPTION1, "gout_cmu_boost_option1",
	     "dout_apm_boost",
	     CLK_CON_GAT_CLK_CMU_BOOST_OPTION1,
	     21, 0, 0),
	GATE(CLK_GOUT_NOCL0_BOOST_OPTION1, "gout_nocl0_boost_option1",
	     "dout_apm_boost",
	     CLK_CON_GAT_CLK_NOCL0_BOOST_OPTION1,
	     21, 0, 0),
	GATE(CLK_GOUT_NOCL1B_BOOST_OPTION1, "gout_nocl1b_boost_option1",
	     "dout_apm_boost",
	     CLK_CON_GAT_CLK_NOCL1B_BOOST_OPTION1,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_FUNC, "gout_apm_func", "mout_apm_func",
	     CLK_CON_GAT_GATE_CLKCMU_APM_FUNC,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_GPIO_ALIVE_PCLK,
	     "gout_apm_apbif_gpio_alive_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_GPIO_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_GPIO_FAR_ALIVE_PCLK,
	     "gout_apm_apbif_gpio_far_alive_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_GPIO_FAR_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APBIF_PMU_ALIVE_PCLK, "gout_apm_apbif_pmu_alive_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APBIF_PMU_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_USI0_UART_IPCLK, "gout_apm_apm_usi0_uart_ipclk",
	     "dout_apm_usi0_uart",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_UART_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_USI0_UART_PCLK, "gout_apm_apm_usi0_uart_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_UART_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_USI0_USI_IPCLK, "gout_apm_apm_usi0_usi_ipclk",
	     "dout_apm_usi0_usi",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_USI_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_USI0_USI_PCLK, "gout_apm_apm_usi0_usi_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI0_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_USI1_UART_INT_IPCLK,
	     "gout_apm_apm_usi1_uart_int_ipclk", "dout_apm_usi1_uart",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI1_UART_INT_IPCLKPORT_IPCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_APM_USI1_UART_INT_PCLK,
	     "gout_apm_apm_usi1_uart_int_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_APM_USI1_UART_INT_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_D_TZPC_APM_PCLK, "gout_apm_d_tzpc_apm_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_D_TZPC_APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_GPC_APM_PCLK, "gout_apm_gpc_apm_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_GPC_APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_GREBEINTEGRATION_HCLK,
	     "gout_apm_grebeintegration_hclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_GREBEINTEGRATION_IPCLKPORT_HCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_INTMEM_ACLK, "gout_apm_intmem_aclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_INTMEM_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_INTMEM_PCLK, "gout_apm_intmem_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_INTMEM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_MI_IG_SWD_I_CLK,
	     "gout_apm_lh_axi_mi_ig_swd_i_clk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_LH_AXI_MI_IG_SWD_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_LH_AXI_SI_D_ALIVE_I_CLK,
	     "gout_apm_lh_axi_si_d_alive_i_clk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_LH_AXI_SI_D_ALIVE_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_APM_AOC_PCLK, "gout_apm_mailbox_apm_aoc_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_AOC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_APM_AP_PCLK, "gout_apm_mailbox_apm_ap_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_AP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_APM_GSA_PCLK, "gout_apm_mailbox_apm_gsa_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_GSA_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_APM_SWD_PCLK, "gout_apm_mailbox_apm_swd_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_SWD_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_APM_TPU_PCLK, "gout_apm_mailbox_apm_tpu_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_APM_TPU_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_MAILBOX_AP_DBGCORE_PCLK,
	     "gout_apm_mailbox_ap_dbgcore_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_MAILBOX_AP_DBGCORE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_PMU_INTR_GEN_PCLK, "gout_apm_pmu_intr_gen_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_PMU_INTR_GEN_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_ROM_CRC32_HOST_ACLK, "gout_apm_rom_crc32_host_aclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_ROM_CRC32_HOST_PCLK, "gout_apm_rom_crc32_host_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_ROM_CRC32_HOST_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_CLK_APM_NOC_CLK, "gout_apm_clk_apm_noc_clk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_CLK_APM_NOC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SR_CLK_APM_USI0_UART_CLK,
	     "gout_apm_sr_clk_apm_usi0_uart_clk", "dout_apm_usi0_uart",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_USI0_UART_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SR_CLK_APM_USI0_USI_CLK,
	     "gout_apm_sr_clk_apm_usi0_usi_clk", "dout_apm_usi0_usi",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_USI0_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SR_CLK_APM_USI1_UART_INT_CLK,
	     "gout_apm_sr_clk_apm_usi1_uart_int_clk", "dout_apm_usi1_uart",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_RSTNSYNC_SR_CLK_APM_USI1_UART_INT_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_RTC_PCLK, "gout_apm_rtc_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_RTC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SSMT_D_ALIVE_ACLK, "gout_apm_ssmt_d_alive_aclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_D_ALIVE_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SSMT_D_ALIVE_PCLK, "gout_apm_ssmt_d_alive_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_D_ALIVE_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SSMT_LP_ALIVE_CPUCL0_ACLK,
	     "gout_apm_ssmt_lp_alive_cpucl0_aclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_LP_ALIVE_CPUCL0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SSMT_LP_ALIVE_CPUCL0_PCLK,
	     "gout_apm_ssmt_lp_alive_cpucl0_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_SSMT_LP_ALIVE_CPUCL0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SS_DBGCORE_SS_DBGCORE_HCLK,
	     "gout_apm_ss_dbgcore_ss_dbgcore_hclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_SS_DBGCORE_IPCLKPORT_SS_DBGCORE_IPCLKPORT_HCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SYSMMU_S0_PMMU0_ALIVE_CLK,
	     "gout_apm_sysmmu_s0_pmmu0_alive_clk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_SYSMMU_S0_PMMU0_ALIVE_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_SYSREG_APM_PCLK, "gout_apm_sysreg_apm_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_SYSREG_APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_TRTC_PCLK, "gout_apm_trtc_pclk", "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_TRTC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_WDT_APM_PCLK, "gout_apm_wdt_apm_pclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_WDT_APM_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_APM_XIU_DP_ALIVE_ACLK, "gout_apm_xiu_dp_alive_aclk",
	     "dout_apm_noc",
	     CLK_CON_GAT_GOUT_BLK_APM_UID_XIU_DP_ALIVE_IPCLKPORT_ACLK,
	     21, CLK_IS_CRITICAL, 0),
};

static const struct samsung_cmu_info apm_cmu_info __initconst = {
	.mux_clks		= apm_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(apm_mux_clks),
	.div_clks		= apm_div_clks,
	.nr_div_clks		= ARRAY_SIZE(apm_div_clks),
	.gate_clks		= apm_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(apm_gate_clks),
	.fixed_clks		= apm_fixed_clks,
	.nr_fixed_clks		= ARRAY_SIZE(apm_fixed_clks),
	.nr_clk_ids		= CLKS_NR_APM,
	.clk_regs		= apm_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(apm_clk_regs),
	.sysreg_clk_regs	= drcg_memclk_sysreg,
	.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_memclk_sysreg),
	.auto_clock_gate	= true,
	.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
	.drcg_offset		= GS301_DRCG_EN_OFFSET,
	.memclk_offset		= GS301_MEMCLK_OFFSET,
};

static void __init gs301_cmu_apm_init(struct device_node *np)
{
	if (IS_ERR(gs301_register_input(np, APM_OSCCLK, "oscclk")))
		return;

	exynos_arm64_register_cmu(NULL, np, &apm_cmu_info);
}

CLK_OF_DECLARE(gs301_cmu_apm, "google,gs301-cmu-apm",
	       gs301_cmu_apm_init);

/* Register offset definitions for CMU_HSI0 (0x11000000) */
#define PLL_LOCKTIME_PLL_USB				0x0000
#define PLL_LOCKTIME_REG_PLL_USB			0x0080
#define PLL_CON0_PLL_USB				0x0100
#define PLL_CON1_PLL_USB				0x0104
#define PLL_CON2_PLL_USB				0x0108
#define PLL_CON3_PLL_USB				0x010c
#define PLL_CON4_PLL_USB				0x0110
#define PLL_CON5_PLL_USB				0x0114
#define PLL_CON6_PLL_USB				0x0118
#define PLL_CON7_PLL_USB				0x011c
#define PLL_CON8_PLL_USB				0x0120
#define PLL_CON0_MUX_CLKCMU_HSI0_ALT_USER		0x0600
#define PLL_CON0_MUX_CLKCMU_HSI0_DPGTC_USER		0x0610
#define PLL_CON0_MUX_CLKCMU_HSI0_NOC_USER		0x0620
#define PLL_CON0_MUX_CLKCMU_HSI0_TCXO_USER		0x0630
#define PLL_CON0_MUX_CLKCMU_HSI0_USB20_USER		0x0640
#define PLL_CON0_MUX_CLKCMU_HSI0_USB32DRD_USER		0x0650
#define PLL_CON0_MUX_CLKCMU_HSI0_USPDPDBG_USER		0x0660
#define PLL_CON0_MUX_CLKCMU_HSI0_DPOSC_USER		0x0670
#define PLL_CON0_MUX_CLKCMU_HSI0_PERI_USER		0x0680
#define HSI0_CMU_HSI0_CONTROLLER_OPTION			0x0800
#define CLK_CON_MUX_MUX_CLK_HSI0_NOC			0x1000
#define CLK_CON_MUX_MUX_CLK_HSI0_USB20_REF		0x1004
#define CLK_CON_MUX_MUX_CLK_HSI0_USB32DRD		0x1008
#define CLK_CON_MUX_MUX_CLK_HSI0_I3C			0x100c
#define CLK_CON_MUX_MUX_CLK_HSI0_RTCCLK			0x1010
#define CLK_CON_MUX_MUX_CLK_HSI0_USI0			0x1014
#define CLK_CON_MUX_MUX_CLK_HSI0_USI1			0x1018
#define CLK_CON_MUX_MUX_CLK_HSI0_USI2			0x101c
#define CLK_CON_MUX_MUX_CLK_HSI0_USI3			0x1020
#define CLK_CON_MUX_MUX_CLK_HSI0_USI4			0x1024
#define CLK_CON_DIV_DIV_CLK_HSI0_NOC_LH			0x1800
#define CLK_CON_DIV_DIV_CLK_HSI0_USB			0x1804
#define CLK_CON_DIV_DIV_CLK_HSI0_USB32DRD		0x1808
#define CLK_CON_DIV_DIV_CLK_HSI0_EUSB			0x180c
#define CLK_CON_DIV_DIV_CLK_HSI0_I3C			0x1810
#define CLK_CON_DIV_DIV_CLK_HSI0_USI0			0x1814
#define CLK_CON_DIV_DIV_CLK_HSI0_USI1			0x1818
#define CLK_CON_DIV_DIV_CLK_HSI0_USI2			0x181c
#define CLK_CON_DIV_DIV_CLK_HSI0_USI3			0x1820
#define CLK_CON_DIV_DIV_CLK_HSI0_USI4			0x1824
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_HSI0_CMU_HSI0_IPCLKPORT_PCLK	0x2000
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_AD_APB_EUSBPHY_HSI0_IPCLKPORT_PCLKM	0x2004
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_MI_LG_ETR_HSI0_CU_IPCLKPORT_I_CLK	0x2008
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_MI_LP_AOC_HSI0_CU_IPCLKPORT_I_CLK	0x200c
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_MI_P_HSI0_CU_IPCLKPORT_I_CLK	0x2010
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_SI_LG_ETR_HSI0_CU_IPCLKPORT_I_CLK	0x2014
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_SI_LP_AOC_HSI0_CU_IPCLKPORT_I_CLK	0x2018
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_SI_P_HSI0_CU_IPCLKPORT_I_CLK	0x201c
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_BLK_HSI0_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK	0x2020
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_SR_CLK_HSI0_NOC_IPCLKPORT_CLK	0x2024
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_SR_CLK_HSI0_NOC_LH_IPCLKPORT_CLK	0x2028
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_SLH_AXI_MI_LG_ETR_HSI0_IPCLKPORT_I_CLK	0x202c
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_SLH_AXI_MI_LP_AOC_HSI0_IPCLKPORT_I_CLK	0x2030
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_SLH_AXI_MI_P_HSI0_IPCLKPORT_I_CLK	0x2034
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_SYSMMU_S0_HSI0_IPCLKPORT_CLK	0x2038
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_SYSMMU_S0_PMMU0_HSI0_IPCLKPORT_CLK	0x203c
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_DP_LINK_IPCLKPORT_I_DP_OSC_CLK	0x2040
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C2_HSI0_IPCLKPORT_I_PCLK	0x2044
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C2_HSI0_IPCLKPORT_I_SCLK	0x2048
#define CLK_CON_GAT_CLK_HSI0_ALT			0x204c
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_DP_LINK_IPCLKPORT_I_DP_GTC_CLK	0x2050
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_DP_LINK_IPCLKPORT_I_PCLK	0x2054
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_D_TZPC_HSI0_IPCLKPORT_PCLK	0x2058
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_ETR_MIU_IPCLKPORT_I_ACLK	0x205c
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_ETR_MIU_IPCLKPORT_I_PCLK	0x2060
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_GPC_HSI0_IPCLKPORT_PCLK	0x2064
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_LH_ACEL_SI_D_HSI0_IPCLKPORT_I_CLK	0x2068
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_LH_AXI_SI_LD_HSI0_AOC_IPCLKPORT_I_CLK	0x206c
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_PPMU_HSI0_IPCLKPORT_ACLK	0x2070
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_PPMU_HSI0_IPCLKPORT_PCLK	0x2074
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C3_HSI0_IPCLKPORT_I_PCLK	0x2078
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C3_HSI0_IPCLKPORT_I_SCLK	0x207c
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_NOC_IPCLKPORT_CLK	0x2080
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_SSMT_HSI0_IPCLKPORT_ACLK	0x2084
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_SSMT_HSI0_IPCLKPORT_PCLK	0x2088
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_SYSREG_HSI0_IPCLKPORT_PCLK	0x208c
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_EUSB_IPCLKPORT_CLK	0x2090
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_I3C_IPCLKPORT_CLK	0x2094
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_UASC_HSI0_LINK_IPCLKPORT_ACLK	0x2098
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_UASC_HSI0_LINK_IPCLKPORT_PCLK	0x209c
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBSUBCTL_APB_PCLK	0x20a0
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBLINK_ACLK	0x20a4
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI0_IPCLKPORT_CLK	0x20a8
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USB32DRD_REF_CLK_40	0x20ac
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI1_IPCLKPORT_CLK	0x20b0
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBDPPHY_CTRL_PCLK	0x20b4
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_EUSB_CTRL_PCLK	0x20b8
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI2_IPCLKPORT_CLK	0x20bc
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBDPPHY_TCA_APB_CLK	0x20c0
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_XIU_D0_HSI0_IPCLKPORT_ACLK	0x20c4
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_XIU_D2_HSI0_IPCLKPORT_ACLK	0x20c8
#define CLK_CON_GAT_GOUT_BLK_HSI0_UID_XIU_P_HSI0_IPCLKPORT_ACLK	0x20cc
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI3_IPCLKPORT_CLK	0x20d0
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI4_IPCLKPORT_CLK	0x20d4
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_EUSB_APB_CLK	0x20d8
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_EUSB_PHY_REFCLK_26	0x20dc
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_RTC_CLK_HSI0__ALV	0x20e0
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USB32DRD_SUSPEND_CLK_26	0x20e4
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USB32DRD_U3REWA_ALV_CLK	0x20e8
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI0_HSI0_IPCLKPORT_IPCLK	0x20ec
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI0_HSI0_IPCLKPORT_PCLK	0x20f0
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI1_HSI0_IPCLKPORT_IPCLK	0x20f4
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI1_HSI0_IPCLKPORT_PCLK	0x20f8
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI2_HSI0_IPCLKPORT_IPCLK	0x20fc
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI2_HSI0_IPCLKPORT_PCLK	0x2100
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI3_HSI0_IPCLKPORT_IPCLK	0x2104
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI3_HSI0_IPCLKPORT_PCLK	0x2108
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI4_HSI0_IPCLKPORT_IPCLK	0x210c
#define CLK_CON_GAT_CLK_BLK_HSI0_UID_USI4_HSI0_IPCLKPORT_PCLK	0x2110
#define CLK_CON_GAT_GATE_CLK_HSI0_I3C			0x2114
#define CLK_CON_GAT_GATE_CLK_HSI0_USI0			0x2118
#define CLK_CON_GAT_GATE_CLK_HSI0_USI1			0x211c
#define CLK_CON_GAT_GATE_CLK_HSI0_USI2			0x2120
#define CLK_CON_GAT_GATE_CLK_HSI0_USI3			0x2124
#define CLK_CON_GAT_GATE_CLK_HSI0_USI4			0x2128
#define DMYQCH_CON_USB32DRD_QCH_REF			0x3000
#define DMYQCH_CON_I3C2_HSI0_QCH_SCLK			0x3004
#define QCH_CON_DP_LINK_QCH_GTC_CLK			0x3038
#define QCH_CON_DP_LINK_QCH_PCLK			0x303c
#define QCH_CON_D_TZPC_HSI0_QCH				0x3040
#define QCH_CON_ETR_MIU_QCH_ACLK			0x3044
#define QCH_CON_ETR_MIU_QCH_PCLK			0x3048
#define QCH_CON_GPC_HSI0_QCH				0x304c
#define QCH_CON_HSI0_CMU_HSI0_QCH			0x3050
#define QCH_CON_LH_ACEL_SI_D_HSI0_QCH			0x3054
#define QCH_CON_LH_AXI_MI_LG_ETR_HSI0_CU_QCH		0x305c
#define QCH_CON_LH_AXI_MI_LP_AOC_HSI0_CU_QCH		0x3060
#define QCH_CON_LH_AXI_MI_P_HSI0_CU_QCH			0x3064
#define QCH_CON_LH_AXI_SI_LD_HSI0_AOC_QCH		0x3068
#define QCH_CON_LH_AXI_SI_LG_ETR_HSI0_CU_QCH		0x306c
#define QCH_CON_LH_AXI_SI_LP_AOC_HSI0_CU_QCH		0x3070
#define QCH_CON_LH_AXI_SI_P_HSI0_CU_QCH			0x3074
#define QCH_CON_PPMU_HSI0_QCH				0x3078
#define DMYQCH_CON_I3C3_HSI0_QCH_SCLK			0x307c
#define QCH_CON_SLH_AXI_MI_LG_ETR_HSI0_QCH		0x3080
#define QCH_CON_SLH_AXI_MI_LP_AOC_HSI0_QCH		0x3084
#define QCH_CON_SLH_AXI_MI_P_HSI0_QCH			0x3088
#define QCH_CON_SSMT_HSI0_QCH				0x308c
#define QCH_CON_SYSMMU_S0_HSI0_QCH_S0			0x3090
#define QCH_CON_DP_LINK_QCH_OSC_CLK			0x3094
#define QCH_CON_SYSMMU_S0_PMMU0_HSI0_QCH_S0		0x3098
#define QCH_CON_I3C2_HSI0_QCH_PCLK			0x309c
#define QCH_CON_I3C3_HSI0_QCH_PCLK			0x30a0
#define QCH_CON_SYSREG_HSI0_QCH				0x30a4
#define QCH_CON_USB32DRD_QCH_EUSBPHY			0x30a8
#define QCH_CON_UASC_HSI0_LINK_QCH			0x30ac
#define QCH_CON_USB32DRD_QCH_USBDPPHY_CTRL		0x30b0
#define QCH_CON_USB32DRD_QCH_USBDPPHY_TCA		0x30b4
#define QCH_CON_USB32DRD_QCH_EUSBCTL			0x30b8
#define QCH_CON_USB32DRD_QCH_SUBCTL			0x30bc
#define QCH_CON_USB32DRD_QCH_LINK			0x30c0
#define QCH_CON_USI0_HSI0_QCH				0x30c4
#define QCH_CON_USI1_HSI0_QCH				0x30c8
#define QCH_CON_USI2_HSI0_QCH				0x30cc
#define QCH_CON_USI3_HSI0_QCH				0x30d0
#define QCH_CON_USI4_HSI0_QCH				0x30d4

static const unsigned long hsi0_clk_regs[] __initconst = {
	PLL_LOCKTIME_PLL_USB,
	PLL_LOCKTIME_REG_PLL_USB,
	PLL_CON2_PLL_USB,
	PLL_CON4_PLL_USB,
	PLL_CON5_PLL_USB,
	PLL_CON6_PLL_USB,
	PLL_CON7_PLL_USB,
	PLL_CON8_PLL_USB,
	PLL_CON3_PLL_USB,
	CLK_CON_DIV_DIV_CLK_HSI0_NOC_LH,
	CLK_CON_DIV_DIV_CLK_HSI0_USB,
	CLK_CON_DIV_DIV_CLK_HSI0_USB32DRD,
	CLK_CON_DIV_DIV_CLK_HSI0_EUSB,
	CLK_CON_DIV_DIV_CLK_HSI0_I3C,
	CLK_CON_DIV_DIV_CLK_HSI0_USI0,
	CLK_CON_DIV_DIV_CLK_HSI0_USI1,
	CLK_CON_DIV_DIV_CLK_HSI0_USI2,
	CLK_CON_DIV_DIV_CLK_HSI0_USI3,
	CLK_CON_DIV_DIV_CLK_HSI0_USI4,
	CLK_CON_MUX_MUX_CLK_HSI0_NOC,
	CLK_CON_MUX_MUX_CLK_HSI0_USB20_REF,
	CLK_CON_MUX_MUX_CLK_HSI0_USB32DRD,
	CLK_CON_MUX_MUX_CLK_HSI0_I3C,
	CLK_CON_MUX_MUX_CLK_HSI0_RTCCLK,
	CLK_CON_MUX_MUX_CLK_HSI0_USI0,
	CLK_CON_MUX_MUX_CLK_HSI0_USI1,
	CLK_CON_MUX_MUX_CLK_HSI0_USI2,
	CLK_CON_MUX_MUX_CLK_HSI0_USI3,
	CLK_CON_MUX_MUX_CLK_HSI0_USI4,
	PLL_CON0_MUX_CLKCMU_HSI0_ALT_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_DPGTC_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_NOC_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_TCXO_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_USB20_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_USB32DRD_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_USPDPDBG_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_DPOSC_USER,
	PLL_CON0_MUX_CLKCMU_HSI0_PERI_USER,
	PLL_CON0_PLL_USB,
	PLL_CON1_PLL_USB,
	DMYQCH_CON_USB32DRD_QCH_REF,
	DMYQCH_CON_I3C2_HSI0_QCH_SCLK,
	QCH_CON_DP_LINK_QCH_GTC_CLK,
	QCH_CON_DP_LINK_QCH_PCLK,
	QCH_CON_D_TZPC_HSI0_QCH,
	QCH_CON_ETR_MIU_QCH_ACLK,
	QCH_CON_ETR_MIU_QCH_PCLK,
	QCH_CON_GPC_HSI0_QCH,
	QCH_CON_HSI0_CMU_HSI0_QCH,
	QCH_CON_LH_ACEL_SI_D_HSI0_QCH,
	QCH_CON_LH_AXI_MI_LG_ETR_HSI0_CU_QCH,
	QCH_CON_LH_AXI_MI_LP_AOC_HSI0_CU_QCH,
	QCH_CON_LH_AXI_MI_P_HSI0_CU_QCH,
	QCH_CON_LH_AXI_SI_LD_HSI0_AOC_QCH,
	QCH_CON_LH_AXI_SI_LG_ETR_HSI0_CU_QCH,
	QCH_CON_LH_AXI_SI_LP_AOC_HSI0_CU_QCH,
	QCH_CON_LH_AXI_SI_P_HSI0_CU_QCH,
	QCH_CON_PPMU_HSI0_QCH,
	DMYQCH_CON_I3C3_HSI0_QCH_SCLK,
	QCH_CON_SLH_AXI_MI_LG_ETR_HSI0_QCH,
	QCH_CON_SLH_AXI_MI_LP_AOC_HSI0_QCH,
	QCH_CON_SLH_AXI_MI_P_HSI0_QCH,
	QCH_CON_SSMT_HSI0_QCH,
	QCH_CON_SYSMMU_S0_HSI0_QCH_S0,
	QCH_CON_DP_LINK_QCH_OSC_CLK,
	QCH_CON_SYSMMU_S0_PMMU0_HSI0_QCH_S0,
	QCH_CON_I3C2_HSI0_QCH_PCLK,
	QCH_CON_I3C3_HSI0_QCH_PCLK,
	QCH_CON_SYSREG_HSI0_QCH,
	QCH_CON_USB32DRD_QCH_EUSBPHY,
	QCH_CON_UASC_HSI0_LINK_QCH,
	QCH_CON_USB32DRD_QCH_USBDPPHY_CTRL,
	QCH_CON_USB32DRD_QCH_USBDPPHY_TCA,
	QCH_CON_USB32DRD_QCH_EUSBCTL,
	QCH_CON_USB32DRD_QCH_SUBCTL,
	QCH_CON_USB32DRD_QCH_LINK,
	QCH_CON_USI0_HSI0_QCH,
	QCH_CON_USI1_HSI0_QCH,
	QCH_CON_USI2_HSI0_QCH,
	QCH_CON_USI3_HSI0_QCH,
	QCH_CON_USI4_HSI0_QCH,
	HSI0_CMU_HSI0_CONTROLLER_OPTION,
};

PNAME(mout_pll_usb_p)			= { HSI0_OSCCLK, "fout_usb_pll" };
PNAME(mout_hsi0_alt_user_p)		= { HSI0_OSCCLK,
					    "gout_hsi0_clk_hsi0_alt" };
PNAME(mout_hsi0_dpgtc_user_p)		= { HSI0_OSCCLK, HSI0_DPGTC };
PNAME(mout_hsi0_noc_user_p)		= { HSI0_OSCCLK, HSI0_BUS };
PNAME(mout_hsi0_tcxo_user_p)		= { HSI0_OSCCLK, "tcxo_hsi1_hsi0" };
PNAME(mout_hsi0_usb20_user_p)		= { HSI0_OSCCLK, "usb20phy_phy_clock" };
PNAME(mout_hsi0_usb32drd_user_p)	= { HSI0_OSCCLK, HSI0_USB32DRD };
PNAME(mout_hsi0_usbdpdbg_user_p)	= { HSI0_OSCCLK, HSI0_USBDPDBG };
static const struct clk_parent_data mout_hsi0_dposc_user_p[] = {
	{ .fw_name = "oscclk" },
	{ .fw_name = "dposc" },
};
PNAME(mout_hsi0_peri_user_p)		= { HSI0_OSCCLK, HSI0_PERI };
PNAME(mout_hsi0_noc_p)			= { "mout_hsi0_noc_user",
					    "mout_hsi0_alt_user" };
PNAME(mout_hsi0_usb20_ref_p)		= { "dout_hsi0_usb",
					    "mout_hsi0_tcxo_user" };
PNAME(mout_hsi0_usb32drd_p)		= { "dout_hsi0_usb",
					    "mout_hsi0_tcxo_user",
					    "mout_hsi0_usb32drd_user",
					    "dout_hsi0_usb32drd" };
PNAME(mout_hsi0_i3c_p)			= { "mout_hsi0_peri_user",
					    "mout_hsi0_alt_user",
					    HSI0_OSCCLK,
					    HSI0_OSCCLK };
PNAME(mout_hsi0_rtcclk_p)		= { "rtcclk_hsi0",
					    "mout_hsi0_tcxo_user" };
PNAME(mout_hsi0_usi_p)			= { "mout_hsi0_peri_user", HSI0_OSCCLK };

static const struct samsung_pll_rate_table hsi0_usb_pll_rates[] __initconst = {
	PLL_35XX_RATE(24576000, 614400000, 200, 4, 1),
	{ /* sentinel */ }
};

static const struct samsung_pll_clock hsi0_pll_clks[] __initconst = {
	PLL(pll_0518x, CLK_FOUT_USB_PLL, "fout_usb_pll", HSI0_OSCCLK,
	    PLL_LOCKTIME_PLL_USB, PLL_CON3_PLL_USB,
	    hsi0_usb_pll_rates),
};

static const struct samsung_fixed_rate_clock hsi0_fixed_clks[] __initconst = {
	FRATE(0, "tcxo_hsi1_hsi0", NULL, 0, 26000000),
	FRATE(0, "usb20phy_phy_clock", NULL, 0, 120000000),
	FRATE(0, "ioclk_clk_hsi0_alt", NULL, 0, 213000000),
};

static const struct samsung_mux_clock hsi0_mux_clks[] __initconst = {
	MUX(CLK_MOUT_PLL_USB, "mout_pll_usb", mout_pll_usb_p, PLL_CON0_PLL_USB,
	    4, 1),
	MUX(CLK_MOUT_HSI0_ALT_USER, "mout_hsi0_alt_user", mout_hsi0_alt_user_p,
	    PLL_CON0_MUX_CLKCMU_HSI0_ALT_USER, 4, 1),
	MUX(CLK_MOUT_HSI0_DPGTC_USER, "mout_hsi0_dpgtc_user",
	    mout_hsi0_dpgtc_user_p, PLL_CON0_MUX_CLKCMU_HSI0_DPGTC_USER, 4, 1),
	MUX(CLK_MOUT_HSI0_NOC_USER, "mout_hsi0_noc_user", mout_hsi0_noc_user_p,
	    PLL_CON0_MUX_CLKCMU_HSI0_NOC_USER, 4, 1),
	MUX(CLK_MOUT_HSI0_TCXO_USER, "mout_hsi0_tcxo_user",
	    mout_hsi0_tcxo_user_p, PLL_CON0_MUX_CLKCMU_HSI0_TCXO_USER, 4, 1),
	MUX(CLK_MOUT_HSI0_USB20_USER, "mout_hsi0_usb20_user",
	    mout_hsi0_usb20_user_p, PLL_CON0_MUX_CLKCMU_HSI0_USB20_USER, 4, 1),
	MUX(CLK_MOUT_HSI0_USB32DRD_USER, "mout_hsi0_usb32drd_user",
	    mout_hsi0_usb32drd_user_p, PLL_CON0_MUX_CLKCMU_HSI0_USB32DRD_USER,
	    4, 1),
	MUX(CLK_MOUT_HSI0_USBDPDBG_USER, "mout_hsi0_usbdpdbg_user",
	    mout_hsi0_usbdpdbg_user_p, PLL_CON0_MUX_CLKCMU_HSI0_USPDPDBG_USER,
	    4, 1),
	{
		.id = CLK_MOUT_HSI0_DPOSC_USER,
		.name = "mout_hsi0_dposc_user",
		.parent_data = mout_hsi0_dposc_user_p,
		.num_parents = ARRAY_SIZE(mout_hsi0_dposc_user_p),
		.flags = CLK_SET_RATE_NO_REPARENT,
		.offset = PLL_CON0_MUX_CLKCMU_HSI0_DPOSC_USER,
		.shift = 4,
		.width = 1,
	},
	MUX(CLK_MOUT_HSI0_PERI_USER, "mout_hsi0_peri_user",
	    mout_hsi0_peri_user_p, PLL_CON0_MUX_CLKCMU_HSI0_PERI_USER, 4, 1),
	MUX(CLK_MOUT_HSI0_NOC, "mout_hsi0_noc", mout_hsi0_noc_p,
	    CLK_CON_MUX_MUX_CLK_HSI0_NOC, 0, 1),
	MUX(CLK_MOUT_HSI0_USB20_REF, "mout_hsi0_usb20_ref",
	    mout_hsi0_usb20_ref_p, CLK_CON_MUX_MUX_CLK_HSI0_USB20_REF, 0, 1),
	MUX(CLK_MOUT_HSI0_USB32DRD, "mout_hsi0_usb32drd", mout_hsi0_usb32drd_p,
	    CLK_CON_MUX_MUX_CLK_HSI0_USB32DRD, 0, 2),
	MUX(CLK_MOUT_HSI0_I3C, "mout_hsi0_i3c", mout_hsi0_i3c_p,
	    CLK_CON_MUX_MUX_CLK_HSI0_I3C, 0, 2),
	MUX(CLK_MOUT_HSI0_RTCCLK, "mout_hsi0_rtcclk", mout_hsi0_rtcclk_p,
	    CLK_CON_MUX_MUX_CLK_HSI0_RTCCLK, 0, 1),
	nMUX(CLK_MOUT_HSI0_USI0, "mout_hsi0_usi0", mout_hsi0_usi_p,
	     CLK_CON_MUX_MUX_CLK_HSI0_USI0, 0, 1),
	nMUX(CLK_MOUT_HSI0_USI1, "mout_hsi0_usi1", mout_hsi0_usi_p,
	     CLK_CON_MUX_MUX_CLK_HSI0_USI1, 0, 1),
	nMUX(CLK_MOUT_HSI0_USI2, "mout_hsi0_usi2", mout_hsi0_usi_p,
	     CLK_CON_MUX_MUX_CLK_HSI0_USI2, 0, 1),
	nMUX(CLK_MOUT_HSI0_USI3, "mout_hsi0_usi3", mout_hsi0_usi_p,
	     CLK_CON_MUX_MUX_CLK_HSI0_USI3, 0, 1),
	nMUX(CLK_MOUT_HSI0_USI4, "mout_hsi0_usi4", mout_hsi0_usi_p,
	     CLK_CON_MUX_MUX_CLK_HSI0_USI4, 0, 1),
};

static const struct samsung_div_clock hsi0_div_clks[] __initconst = {
	DIV(CLK_DOUT_HSI0_NOC_LH, "dout_hsi0_noc_lh", "mout_hsi0_noc",
	    CLK_CON_DIV_DIV_CLK_HSI0_NOC_LH, 0, 2),
	DIV(CLK_DOUT_HSI0_USB, "dout_hsi0_usb", "mout_pll_usb",
	    CLK_CON_DIV_DIV_CLK_HSI0_USB, 0, 6),
	DIV(CLK_DOUT_HSI0_USB32DRD, "dout_hsi0_usb32drd",
	    "mout_hsi0_usb20_user", CLK_CON_DIV_DIV_CLK_HSI0_USB32DRD, 0, 3),
	DIV(CLK_DOUT_HSI0_EUSB, "dout_hsi0_eusb", "mout_hsi0_noc",
	    CLK_CON_DIV_DIV_CLK_HSI0_EUSB, 0, 2),
	DIV(CLK_DOUT_HSI0_I3C, "dout_hsi0_i3c", "gout_hsi0_i3c",
	    CLK_CON_DIV_DIV_CLK_HSI0_I3C, 0, 4),
	DIV_F(CLK_DOUT_HSI0_USI0, "dout_hsi0_usi0", "gout_hsi0_usi0",
	      CLK_CON_DIV_DIV_CLK_HSI0_USI0, 0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_HSI0_USI1, "dout_hsi0_usi1", "gout_hsi0_usi1",
	      CLK_CON_DIV_DIV_CLK_HSI0_USI1, 0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_HSI0_USI2, "dout_hsi0_usi2", "gout_hsi0_usi2",
	      CLK_CON_DIV_DIV_CLK_HSI0_USI2, 0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_HSI0_USI3, "dout_hsi0_usi3", "gout_hsi0_usi3",
	      CLK_CON_DIV_DIV_CLK_HSI0_USI3, 0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_HSI0_USI4, "dout_hsi0_usi4", "gout_hsi0_usi4",
	      CLK_CON_DIV_DIV_CLK_HSI0_USI4, 0, 4, CLK_SET_RATE_PARENT, 0),
};

static const struct samsung_gate_clock hsi0_gate_clks[] __initconst = {
	GATE(CLK_GOUT_HSI0_HSI0_CMU_HSI0_PCLK, "gout_hsi0_hsi0_cmu_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_HSI0_CMU_HSI0_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_AD_APB_EUSBPHY_HSI0_PCLKM,
	     "gout_hsi0_ad_apb_eusbphy_hsi0_pclkm", "dout_hsi0_eusb",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_AD_APB_EUSBPHY_HSI0_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_LH_AXI_MI_LG_ETR_HSI0_CU_I_CLK,
	     "gout_hsi0_lh_axi_mi_lg_etr_hsi0_cu_i_clk", "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_MI_LG_ETR_HSI0_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_LH_AXI_MI_LP_AOC_HSI0_CU_I_CLK,
	     "gout_hsi0_lh_axi_mi_lp_aoc_hsi0_cu_i_clk", "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_MI_LP_AOC_HSI0_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_LH_AXI_MI_P_HSI0_CU_I_CLK,
	     "gout_hsi0_lh_axi_mi_p_hsi0_cu_i_clk", "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_MI_P_HSI0_CU_IPCLKPORT_I_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_LH_AXI_SI_LG_ETR_HSI0_CU_I_CLK,
	     "gout_hsi0_lh_axi_si_lg_etr_hsi0_cu_i_clk", "dout_hsi0_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_SI_LG_ETR_HSI0_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_LH_AXI_SI_LP_AOC_HSI0_CU_I_CLK,
	     "gout_hsi0_lh_axi_si_lp_aoc_hsi0_cu_i_clk", "dout_hsi0_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_SI_LP_AOC_HSI0_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_LH_AXI_SI_P_HSI0_CU_I_CLK,
	     "gout_hsi0_lh_axi_si_p_hsi0_cu_i_clk", "dout_hsi0_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_LH_AXI_SI_P_HSI0_CU_IPCLKPORT_I_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_BLK_HSI0_FRC_OTP_DESERIAL_I_CLK,
	     "gout_hsi0_blk_hsi0_frc_otp_deserial_i_clk", HSI0_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_BLK_HSI0_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_SR_CLK_HSI0_NOC_CLK, "gout_hsi0_sr_clk_hsi0_noc_clk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_SR_CLK_HSI0_NOC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_SR_CLK_HSI0_NOC_LH_CLK,
	     "gout_hsi0_sr_clk_hsi0_noc_lh_clk", "dout_hsi0_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_SR_CLK_HSI0_NOC_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_SLH_AXI_MI_LG_ETR_HSI0_I_CLK,
	     "gout_hsi0_slh_axi_mi_lg_etr_hsi0_i_clk", "dout_hsi0_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_SLH_AXI_MI_LG_ETR_HSI0_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_SLH_AXI_MI_LP_AOC_HSI0_I_CLK,
	     "gout_hsi0_slh_axi_mi_lp_aoc_hsi0_i_clk", "dout_hsi0_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_SLH_AXI_MI_LP_AOC_HSI0_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_SLH_AXI_MI_P_HSI0_I_CLK,
	     "gout_hsi0_slh_axi_mi_p_hsi0_i_clk", "dout_hsi0_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_SLH_AXI_MI_P_HSI0_IPCLKPORT_I_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_SYSMMU_S0_HSI0_CLK, "gout_hsi0_sysmmu_s0_hsi0_clk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_SYSMMU_S0_HSI0_IPCLKPORT_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_SYSMMU_S0_PMMU0_HSI0_CLK,
	     "gout_hsi0_sysmmu_s0_pmmu0_hsi0_clk", "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_SYSMMU_S0_PMMU0_HSI0_IPCLKPORT_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_DP_LINK_I_DP_OSC_CLK,
	     "gout_hsi0_dp_link_i_dp_osc_clk", "mout_hsi0_dposc_user",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_DP_LINK_IPCLKPORT_I_DP_OSC_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_I3C2_HSI0_I_PCLK, "gout_hsi0_i3c2_hsi0_i_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C2_HSI0_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_I3C2_HSI0_I_SCLK, "gout_hsi0_i3c2_hsi0_i_sclk",
	     "dout_hsi0_i3c",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C2_HSI0_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_ALT, "gout_hsi0_clk_hsi0_alt",
	     "ioclk_clk_hsi0_alt",
	     CLK_CON_GAT_CLK_HSI0_ALT,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_DP_LINK_I_DP_GTC_CLK,
	     "gout_hsi0_dp_link_i_dp_gtc_clk", "mout_hsi0_dpgtc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_DP_LINK_IPCLKPORT_I_DP_GTC_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_DP_LINK_I_PCLK, "gout_hsi0_dp_link_i_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_DP_LINK_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_D_TZPC_HSI0_PCLK, "gout_hsi0_d_tzpc_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_D_TZPC_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_ETR_MIU_I_ACLK, "gout_hsi0_etr_miu_i_aclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_ETR_MIU_IPCLKPORT_I_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_ETR_MIU_I_PCLK, "gout_hsi0_etr_miu_i_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_ETR_MIU_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_GPC_HSI0_PCLK, "gout_hsi0_gpc_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_GPC_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_LH_ACEL_SI_D_HSI0_I_CLK,
	     "gout_hsi0_lh_acel_si_d_hsi0_i_clk", "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_LH_ACEL_SI_D_HSI0_IPCLKPORT_I_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_LH_AXI_SI_LD_HSI0_AOC_I_CLK,
	     "gout_hsi0_lh_axi_si_ld_hsi0_aoc_i_clk", "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_LH_AXI_SI_LD_HSI0_AOC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_PPMU_HSI0_ACLK, "gout_hsi0_ppmu_hsi0_aclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_PPMU_HSI0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_PPMU_HSI0_PCLK, "gout_hsi0_ppmu_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_PPMU_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_I3C3_HSI0_I_PCLK, "gout_hsi0_i3c3_hsi0_i_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C3_HSI0_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_I3C3_HSI0_I_SCLK, "gout_hsi0_i3c3_hsi0_i_sclk",
	     "dout_hsi0_i3c",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_I3C3_HSI0_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_NOC_CLK, "gout_hsi0_clk_hsi0_noc_clk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_NOC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_SSMT_HSI0_ACLK, "gout_hsi0_ssmt_hsi0_aclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_SSMT_HSI0_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_SSMT_HSI0_PCLK, "gout_hsi0_ssmt_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_SSMT_HSI0_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_SYSREG_HSI0_PCLK, "gout_hsi0_sysreg_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_SYSREG_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_EUSB_CLK, "gout_hsi0_clk_hsi0_eusb_clk",
	     "dout_hsi0_eusb",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_EUSB_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_I3C_CLK, "gout_hsi0_clk_hsi0_i3c_clk",
	     "dout_hsi0_i3c",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_I3C_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_UASC_HSI0_LINK_ACLK, "gout_hsi0_uasc_hsi0_link_aclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_UASC_HSI0_LINK_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_UASC_HSI0_LINK_PCLK, "gout_hsi0_uasc_hsi0_link_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_UASC_HSI0_LINK_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_USBSUBCTL_APB_PCLK,
	     "gout_hsi0_usb32drd_i_usbsubctl_apb_pclk", "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBSUBCTL_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_USBLINK_ACLK,
	     "gout_hsi0_usb32drd_i_usblink_aclk", "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBLINK_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_USI0_CLK, "gout_hsi0_clk_hsi0_usi0_clk",
	     "dout_hsi0_usi0",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI0_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_USB32DRD_REF_CLK_40,
	     "gout_hsi0_usb32drd_i_usb32drd_ref_clk_40", "mout_hsi0_usb32drd",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USB32DRD_REF_CLK_40,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_USI1_CLK, "gout_hsi0_clk_hsi0_usi1_clk",
	     "dout_hsi0_usi1",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI1_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_USBDPPHY_CTRL_PCLK,
	     "gout_hsi0_usb32drd_i_usbdpphy_ctrl_pclk", "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBDPPHY_CTRL_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_EUSB_CTRL_PCLK,
	     "gout_hsi0_usb32drd_i_eusb_ctrl_pclk", "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_EUSB_CTRL_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_USI2_CLK, "gout_hsi0_clk_hsi0_usi2_clk",
	     "dout_hsi0_usi2",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI2_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_USBDPPHY_TCA_APB_CLK,
	     "gout_hsi0_usb32drd_i_usbdpphy_tca_apb_clk", "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USBDPPHY_TCA_APB_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_XIU_D0_HSI0_ACLK, "gout_hsi0_xiu_d0_hsi0_aclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_XIU_D0_HSI0_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_XIU_D2_HSI0_ACLK, "gout_hsi0_xiu_d2_hsi0_aclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_XIU_D2_HSI0_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_XIU_P_HSI0_ACLK, "gout_hsi0_xiu_p_hsi0_aclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI0_UID_XIU_P_HSI0_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_USI3_CLK, "gout_hsi0_clk_hsi0_usi3_clk",
	     "dout_hsi0_usi3",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI3_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_CLK_HSI0_USI4_CLK, "gout_hsi0_clk_hsi0_usi4_clk",
	     "dout_hsi0_usi4",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_RSTNSYNC_CLK_HSI0_USI4_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_EUSB_APB_CLK,
	     "gout_hsi0_usb32drd_i_eusb_apb_clk", "dout_hsi0_eusb",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_EUSB_APB_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_EUSB_PHY_REFCLK_26,
	     "gout_hsi0_usb32drd_i_eusb_phy_refclk_26", "mout_hsi0_usb20_ref",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_EUSB_PHY_REFCLK_26,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_RTC_CLK_HSI0__ALV,
	     "gout_hsi0_usb32drd_i_rtc_clk_hsi0__alv", "mout_hsi0_rtcclk",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_RTC_CLK_HSI0__ALV,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_USB32DRD_SUSPEND_CLK_26,
	     "gout_hsi0_usb32drd_i_usb32drd_suspend_clk_26",
	     "mout_hsi0_usb20_ref",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USB32DRD_SUSPEND_CLK_26,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USB32DRD_I_USB32DRD_U3REWA_ALV_CLK,
	     "gout_hsi0_usb32drd_i_usb32drd_u3rewa_alv_clk",
	     "mout_hsi0_usb32drd",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USB32DRD_IPCLKPORT_I_USB32DRD_U3REWA_ALV_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USI0_HSI0_IPCLK, "gout_hsi0_usi0_hsi0_ipclk",
	     "dout_hsi0_usi0",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI0_HSI0_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI0_HSI0_PCLK, "gout_hsi0_usi0_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI0_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USI1_HSI0_IPCLK, "gout_hsi0_usi1_hsi0_ipclk",
	     "dout_hsi0_usi1",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI1_HSI0_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI1_HSI0_PCLK, "gout_hsi0_usi1_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI1_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USI2_HSI0_IPCLK, "gout_hsi0_usi2_hsi0_ipclk",
	     "dout_hsi0_usi2",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI2_HSI0_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI2_HSI0_PCLK, "gout_hsi0_usi2_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI2_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USI3_HSI0_IPCLK, "gout_hsi0_usi3_hsi0_ipclk",
	     "dout_hsi0_usi3",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI3_HSI0_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI3_HSI0_PCLK, "gout_hsi0_usi3_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI3_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USI4_HSI0_IPCLK, "gout_hsi0_usi4_hsi0_ipclk",
	     "dout_hsi0_usi4",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI4_HSI0_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI4_HSI0_PCLK, "gout_hsi0_usi4_hsi0_pclk",
	     "mout_hsi0_noc",
	     CLK_CON_GAT_CLK_BLK_HSI0_UID_USI4_HSI0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_I3C, "gout_hsi0_i3c", "mout_hsi0_i3c",
	     CLK_CON_GAT_GATE_CLK_HSI0_I3C,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI0_USI0, "gout_hsi0_usi0", "mout_hsi0_usi0",
	     CLK_CON_GAT_GATE_CLK_HSI0_USI0,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI1, "gout_hsi0_usi1", "mout_hsi0_usi1",
	     CLK_CON_GAT_GATE_CLK_HSI0_USI1,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI2, "gout_hsi0_usi2", "mout_hsi0_usi2",
	     CLK_CON_GAT_GATE_CLK_HSI0_USI2,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI3, "gout_hsi0_usi3", "mout_hsi0_usi3",
	     CLK_CON_GAT_GATE_CLK_HSI0_USI3,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_HSI0_USI4, "gout_hsi0_usi4", "mout_hsi0_usi4",
	     CLK_CON_GAT_GATE_CLK_HSI0_USI4,
	     21, CLK_SET_RATE_PARENT, 0),
};

static const struct gs301_cmu_input hsi0_inputs[] __initconst = {
	{ HSI0_OSCCLK, "oscclk" },
	{ HSI0_BUS, "bus" },
	{ HSI0_DPGTC, "dpgtc" },
	{ HSI0_USB32DRD, "usb32drd" },
	{ HSI0_USBDPDBG, "usbdpdbg" },
	{ HSI0_PERI, "peri" },
};

static const struct gs301_cmu_data hsi0_cmu_data __initconst = {
	.cmu = {
		.pll_clks		= hsi0_pll_clks,
		.nr_pll_clks		= ARRAY_SIZE(hsi0_pll_clks),
		.mux_clks		= hsi0_mux_clks,
		.nr_mux_clks		= ARRAY_SIZE(hsi0_mux_clks),
		.div_clks		= hsi0_div_clks,
		.nr_div_clks		= ARRAY_SIZE(hsi0_div_clks),
		.gate_clks		= hsi0_gate_clks,
		.nr_gate_clks		= ARRAY_SIZE(hsi0_gate_clks),
		.fixed_clks		= hsi0_fixed_clks,
		.nr_fixed_clks		= ARRAY_SIZE(hsi0_fixed_clks),
		.nr_clk_ids		= CLKS_NR_HSI0,
		.clk_regs		= hsi0_clk_regs,
		.nr_clk_regs		= ARRAY_SIZE(hsi0_clk_regs),
		.sysreg_clk_regs	= drcg_memclk_sysreg,
		.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_memclk_sysreg),
		.clk_name		= "bus",
		.auto_clock_gate	= true,
		.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
		.option_offset		= HSI0_CMU_HSI0_CONTROLLER_OPTION,
		.drcg_offset		= GS301_DRCG_EN_OFFSET,
		.memclk_offset		= GS301_MEMCLK_OFFSET,
	},
	.inputs		= hsi0_inputs,
	.nr_inputs	= ARRAY_SIZE(hsi0_inputs),
};

/* Register offset definitions for CMU_HSI2 (0x13000000) */
#define PLL_CON0_MUX_CLKCMU_HSI2_MMC_CARD_USER		0x0600
#define PLL_CON0_MUX_CLKCMU_HSI2_NOC_USER		0x0610
#define PLL_CON0_MUX_CLKCMU_HSI2_PCIE_USER		0x0620
#define PLL_CON0_MUX_CLKCMU_HSI2_UFS_EMBD_USER		0x0630
#define HSI2_CMU_HSI2_CONTROLLER_OPTION			0x0800
#define CLKOUT_CON_BLK_HSI2_CMU_HSI2_CLKOUT0		0x0810
#define CLK_CON_DIV_DIV_CLK_HSI2_NOCP			0x1800
#define CLK_CON_DIV_DIV_CLK_HSI2_NOC_LH			0x1804
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_AS_APB_PCIEPHY_0_HSI2_IPCLKPORT_PCLKM	0x2000
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_BLK_HSI2_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK	0x2004
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_GPIO_HSI2UFS_IPCLKPORT_PCLK	0x2008
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_MI_LP_CPUCL0_HSI2_CU_IPCLKPORT_I_CLK	0x200c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_MI_LP_CPUCL0_HSI2_IPCLKPORT_I_CLK	0x2010
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_SI_LP_CPUCL0_HSI2_CU_IPCLKPORT_I_CLK	0x2014
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_SI_P_HSI2_CU_IPCLKPORT_I_CLK	0x2018
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3A_1_PHY_REFCLK_IN	0x201c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3A_1_PCIEPHY_X1_QCH_I_APB_PCLK	0x2020
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_CLK_HSI2_NOC_IPCLKPORT_CLK	0x202c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_CLK_HSI2_NOC_LH_IPCLKPORT_CLK	0x2030
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_SLH_AXI_MI_P_HSI2_IPCLKPORT_I_CLK	0x2034
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3A_1_IPCLKPORT_ACLK	0x2038
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3A_1_IPCLKPORT_PCLK	0x203c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3B_1_IPCLKPORT_ACLK	0x2040
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3B_1_IPCLKPORT_PCLK	0x2044
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_I_DRIVER_APB_CLK	0x2048
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_SYSMMU_S0_HSI2_IPCLKPORT_CLK	0x204c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_SYSMMU_S0_PMMU0_HSI2_IPCLKPORT_CLK	0x2050
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_XIU_D1_HSI2_IPCLKPORT_ACLK	0x2054
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_D_TZPC_HSI2_IPCLKPORT_PCLK	0x2058
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_GPC_HSI2_IPCLKPORT_PCLK	0x205c
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_GPIO_HSI2_IPCLKPORT_PCLK	0x2060
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_HSI2_CMU_HSI2_IPCLKPORT_PCLK	0x2064
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_LH_ACEL_SI_D_HSI2_IPCLKPORT_I_CLK	0x2068
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_LH_AXI_MI_P_HSI2_CU_IPCLKPORT_I_CLK	0x206c
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_MMC_CARD_IPCLKPORT_I_ACLK	0x2070
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_MMC_CARD_IPCLKPORT_SDCLKIN	0x2074
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PHY_UDBG_I_APB_PCLK	0x2078
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PIPE_PAL_PCIE_I_APB_PCLK	0x207c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PCIEPHY_X1_QCH_I_APB_PCLK	0x2080
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_DBI_ACLK_UG	0x2084
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_DBI_ACLK_UG	0x2088
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_MSTR_ACLK_UG	0x208c
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_SLV_ACLK_UG	0x2090
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_I_DRIVER_APB_CLK	0x2094
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_PHY_UDBG_I_APB_PCLK	0x2098
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_PIPE_PAL_PCIE_I_APB_PCLK	0x209c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_MSTR_ACLK_UG	0x20a0
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_IA_GEN3A_1_IPCLKPORT_I_CLK	0x20a4
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_IA_GEN3B_1_IPCLKPORT_I_CLK	0x20a8
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PPMU_HSI2_IPCLKPORT_ACLK	0x20ac
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_PPMU_HSI2_IPCLKPORT_PCLK	0x20b0
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_MMC_CARD_HSI2_IPCLKPORT_ACLK	0x20b4
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_MMC_CARD_HSI2_IPCLKPORT_PCLK	0x20b8
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3A_HSI2_IPCLKPORT_ACLK	0x20bc
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3A_HSI2_IPCLKPORT_PCLK	0x20c0
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3B_HSI2_IPCLKPORT_ACLK	0x20c4
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3B_HSI2_IPCLKPORT_PCLK	0x20c8
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_UFS_EMBD_HSI2_IPCLKPORT_ACLK	0x20cc
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_UFS_EMBD_HSI2_IPCLKPORT_PCLK	0x20d0
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_RSTNSYNC_CLK_HSI2_NOCP_IPCLKPORT_CLK	0x20d4
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_RSTNSYNC_CLK_HSI2_NOC_IPCLKPORT_CLK	0x20d8
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_RSTNSYNC_CLK_HSI2_OSCCLK_IPCLKPORT_CLK	0x20dc
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_SSMT_HSI2_IPCLKPORT_ACLK	0x20e0
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_SSMT_HSI2_IPCLKPORT_PCLK	0x20e4
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_SYSREG_HSI2_IPCLKPORT_PCLK	0x20e8
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_DBI_1_IPCLKPORT_ACLK	0x20ec
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_DBI_1_IPCLKPORT_PCLK	0x20f0
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_SLV_1_IPCLKPORT_ACLK	0x20f4
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_SLV_1_IPCLKPORT_PCLK	0x20f8
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_DBI_1_IPCLKPORT_ACLK	0x20fc
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_DBI_1_IPCLKPORT_PCLK	0x2100
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_SLV_1_IPCLKPORT_ACLK	0x2104
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_SLV_1_IPCLKPORT_PCLK	0x2108
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UFS_EMBD_IPCLKPORT_I_ACLK	0x210c
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UFS_EMBD_IPCLKPORT_I_CLK_UNIPRO	0x2110
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_UFS_EMBD_IPCLKPORT_I_FMP_CLK	0x2114
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_XIU_D0_HSI2_IPCLKPORT_ACLK	0x2118
#define CLK_CON_GAT_GOUT_BLK_HSI2_UID_XIU_P_HSI2_IPCLKPORT_ACLK	0x211c
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_SLV_ACLK_UG	0x2120
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PHY_REFCLK_IN	0x2124
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_CLK_HSI2_OSCCLK_IPCLKPORT_CLK	0x2128
#define CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_HCI_SW_RST_PULSE_IPCLKPORT_CLK	0x212c
#define DMYQCH_CON_PCIE_GEN3A_1_QCH_REF			0x3000
#define DMYQCH_CON_PCIE_GEN3B_1_QCH_REF			0x3004
#define QCH_CON_D_TZPC_HSI2_QCH				0x3024
#define QCH_CON_GPC_HSI2_QCH				0x3028
#define QCH_CON_GPIO_HSI2UFS_QCH			0x302c
#define QCH_CON_GPIO_HSI2_QCH				0x3030
#define QCH_CON_HSI2_CMU_HSI2_QCH			0x3034
#define QCH_CON_LH_ACEL_SI_D_HSI2_QCH			0x3038
#define QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI2_CU_QCH		0x303c
#define QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI2_QCH		0x3040
#define QCH_CON_LH_AXI_MI_P_HSI2_CU_QCH			0x3044
#define QCH_CON_LH_AXI_SI_LP_CPUCL0_HSI2_CU_QCH		0x3048
#define QCH_CON_LH_AXI_SI_P_HSI2_CU_QCH			0x304c
#define QCH_CON_MMC_CARD_QCH				0x3050
#define QCH_CON_PCIE_GEN3B_1_QCH_APB			0x3054
#define QCH_CON_PCIE_GEN3A_1_QCH_APB			0x3058
#define QCH_CON_PCIE_GEN3B_1_QCH_AXI			0x305c
#define QCH_CON_PCIE_GEN3A_1_QCH_AXI			0x3060
#define QCH_CON_PCIE_GEN3B_1_QCH_DBG			0x3064
#define QCH_CON_PCIE_GEN3A_1_QCH_DBG			0x3068
#define QCH_CON_PCIE_GEN3A_1_QCH_PCS_APB		0x306c
#define QCH_CON_PCIE_GEN3A_1_QCH_PMA_APB		0x3070
#define QCH_CON_PCIE_GEN3A_1_QCH_UDBG			0x3074
#define QCH_CON_PCIE_IA_GEN3A_1_QCH			0x3078
#define QCH_CON_PCIE_IA_GEN3B_1_QCH			0x307c
#define QCH_CON_PPMU_HSI2_QCH				0x3080
#define QCH_CON_QE_MMC_CARD_HSI2_QCH			0x3084
#define QCH_CON_QE_PCIE_GEN3A_HSI2_QCH			0x3088
#define QCH_CON_QE_PCIE_GEN3B_HSI2_QCH			0x308c
#define QCH_CON_QE_UFS_EMBD_HSI2_QCH			0x3090
#define QCH_CON_SLH_AXI_MI_P_HSI2_QCH			0x3094
#define QCH_CON_SSMT_HSI2_QCH				0x3098
#define QCH_CON_SSMT_PCIE_IA_GEN3A_1_QCH		0x309c
#define QCH_CON_SSMT_PCIE_IA_GEN3B_1_QCH		0x30a0
#define QCH_CON_SYSMMU_S0_HSI2_QCH			0x30a4
#define QCH_CON_PCIE_GEN3B_1_QCH_PCS_APB		0x30a8
#define QCH_CON_SYSMMU_S0_PMMU0_HSI2_QCH		0x30ac
#define QCH_CON_SYSREG_HSI2_QCH				0x30b0
#define QCH_CON_UASC_PCIE_GEN3A_DBI_1_QCH		0x30b4
#define QCH_CON_UASC_PCIE_GEN3A_SLV_1_QCH		0x30b8
#define QCH_CON_UASC_PCIE_GEN3B_DBI_1_QCH		0x30bc
#define QCH_CON_UASC_PCIE_GEN3B_SLV_1_QCH		0x30c0
#define QCH_CON_UFS_EMBD_QCH				0x30c4
#define QCH_CON_UFS_EMBD_QCH_FMP			0x30c8
#define QCH_CON_PCIE_GEN3B_1_QCH_PMA_APB		0x30cc
#define QCH_CON_PCIE_GEN3B_1_QCH_UDBG			0x30d0

static const unsigned long hsi2_clk_regs[] __initconst = {
	PLL_CON0_MUX_CLKCMU_HSI2_MMC_CARD_USER,
	PLL_CON0_MUX_CLKCMU_HSI2_NOC_USER,
	PLL_CON0_MUX_CLKCMU_HSI2_PCIE_USER,
	PLL_CON0_MUX_CLKCMU_HSI2_UFS_EMBD_USER,
	DMYQCH_CON_PCIE_GEN3A_1_QCH_REF,
	DMYQCH_CON_PCIE_GEN3B_1_QCH_REF,
	QCH_CON_D_TZPC_HSI2_QCH,
	QCH_CON_GPC_HSI2_QCH,
	QCH_CON_GPIO_HSI2UFS_QCH,
	QCH_CON_GPIO_HSI2_QCH,
	QCH_CON_HSI2_CMU_HSI2_QCH,
	QCH_CON_LH_ACEL_SI_D_HSI2_QCH,
	QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI2_CU_QCH,
	QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI2_QCH,
	QCH_CON_LH_AXI_MI_P_HSI2_CU_QCH,
	QCH_CON_LH_AXI_SI_LP_CPUCL0_HSI2_CU_QCH,
	QCH_CON_LH_AXI_SI_P_HSI2_CU_QCH,
	QCH_CON_MMC_CARD_QCH,
	QCH_CON_PCIE_GEN3B_1_QCH_APB,
	QCH_CON_PCIE_GEN3A_1_QCH_APB,
	QCH_CON_PCIE_GEN3B_1_QCH_AXI,
	QCH_CON_PCIE_GEN3A_1_QCH_AXI,
	QCH_CON_PCIE_GEN3B_1_QCH_DBG,
	QCH_CON_PCIE_GEN3A_1_QCH_DBG,
	QCH_CON_PCIE_GEN3A_1_QCH_PCS_APB,
	QCH_CON_PCIE_GEN3A_1_QCH_PMA_APB,
	QCH_CON_PCIE_GEN3A_1_QCH_UDBG,
	QCH_CON_PCIE_IA_GEN3A_1_QCH,
	QCH_CON_PCIE_IA_GEN3B_1_QCH,
	QCH_CON_PPMU_HSI2_QCH,
	QCH_CON_QE_MMC_CARD_HSI2_QCH,
	QCH_CON_QE_PCIE_GEN3A_HSI2_QCH,
	QCH_CON_QE_PCIE_GEN3B_HSI2_QCH,
	QCH_CON_QE_UFS_EMBD_HSI2_QCH,
	QCH_CON_SLH_AXI_MI_P_HSI2_QCH,
	QCH_CON_SSMT_HSI2_QCH,
	QCH_CON_SSMT_PCIE_IA_GEN3A_1_QCH,
	QCH_CON_SSMT_PCIE_IA_GEN3B_1_QCH,
	QCH_CON_SYSMMU_S0_HSI2_QCH,
	QCH_CON_PCIE_GEN3B_1_QCH_PCS_APB,
	QCH_CON_SYSMMU_S0_PMMU0_HSI2_QCH,
	QCH_CON_SYSREG_HSI2_QCH,
	QCH_CON_UASC_PCIE_GEN3A_DBI_1_QCH,
	QCH_CON_UASC_PCIE_GEN3A_SLV_1_QCH,
	QCH_CON_UASC_PCIE_GEN3B_DBI_1_QCH,
	QCH_CON_UASC_PCIE_GEN3B_SLV_1_QCH,
	QCH_CON_UFS_EMBD_QCH,
	QCH_CON_UFS_EMBD_QCH_FMP,
	QCH_CON_PCIE_GEN3B_1_QCH_PMA_APB,
	QCH_CON_PCIE_GEN3B_1_QCH_UDBG,
	CLKOUT_CON_BLK_HSI2_CMU_HSI2_CLKOUT0,
	HSI2_CMU_HSI2_CONTROLLER_OPTION,
};

PNAME(mout_hsi2_mmc_card_user_p)	= { HSI2_OSCCLK, HSI2_MMC };
PNAME(mout_hsi2_noc_user_p)		= { HSI2_OSCCLK, HSI2_BUS };
PNAME(mout_hsi2_pcie_user_p)		= { HSI2_OSCCLK, HSI2_PCIE };
PNAME(mout_hsi2_ufs_embd_user_p)	= { HSI2_OSCCLK, HSI2_UFS };

static const struct samsung_mux_clock hsi2_mux_clks[] __initconst = {
	MUX(CLK_MOUT_HSI2_MMC_CARD_USER, "mout_hsi2_mmc_card_user",
	    mout_hsi2_mmc_card_user_p, PLL_CON0_MUX_CLKCMU_HSI2_MMC_CARD_USER,
	    4, 1),
	MUX(CLK_MOUT_HSI2_NOC_USER, "mout_hsi2_noc_user", mout_hsi2_noc_user_p,
	    PLL_CON0_MUX_CLKCMU_HSI2_NOC_USER, 4, 1),
	MUX(CLK_MOUT_HSI2_PCIE_USER, "mout_hsi2_pcie_user",
	    mout_hsi2_pcie_user_p, PLL_CON0_MUX_CLKCMU_HSI2_PCIE_USER, 4, 1),
	MUX(CLK_MOUT_HSI2_UFS_EMBD_USER, "mout_hsi2_ufs_embd_user",
	    mout_hsi2_ufs_embd_user_p, PLL_CON0_MUX_CLKCMU_HSI2_UFS_EMBD_USER,
	    4, 1),
};

static const struct samsung_div_clock hsi2_div_clks[] __initconst = {
	DIV(CLK_DOUT_HSI2_NOCP, "dout_hsi2_nocp", "mout_hsi2_noc_user",
	    CLK_CON_DIV_DIV_CLK_HSI2_NOCP, 0, 3),
	DIV(CLK_DOUT_HSI2_NOC_LH, "dout_hsi2_noc_lh", "mout_hsi2_noc_user",
	    CLK_CON_DIV_DIV_CLK_HSI2_NOC_LH, 0, 3),
};

static const struct samsung_gate_clock hsi2_gate_clks[] __initconst = {
	GATE(CLK_GOUT_HSI2_AS_APB_PCIEPHY_0_HSI2_PCLKM,
	     "gout_hsi2_as_apb_pciephy_0_hsi2_pclkm", "dout_hsi2_nocp",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_AS_APB_PCIEPHY_0_HSI2_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_BLK_HSI2_FRC_OTP_DESERIAL_I_CLK,
	     "gout_hsi2_blk_hsi2_frc_otp_deserial_i_clk", HSI2_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_BLK_HSI2_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_GPIO_HSI2UFS_PCLK, "gout_hsi2_gpio_hsi2ufs_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_GPIO_HSI2UFS_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_LH_AXI_MI_LP_CPUCL0_HSI2_CU_I_CLK,
	     "gout_hsi2_lh_axi_mi_lp_cpucl0_hsi2_cu_i_clk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_MI_LP_CPUCL0_HSI2_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_LH_AXI_MI_LP_CPUCL0_HSI2_I_CLK,
	     "gout_hsi2_lh_axi_mi_lp_cpucl0_hsi2_i_clk", "dout_hsi2_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_MI_LP_CPUCL0_HSI2_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_LH_AXI_SI_LP_CPUCL0_HSI2_CU_I_CLK,
	     "gout_hsi2_lh_axi_si_lp_cpucl0_hsi2_cu_i_clk", "dout_hsi2_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_SI_LP_CPUCL0_HSI2_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_LH_AXI_SI_P_HSI2_CU_I_CLK,
	     "gout_hsi2_lh_axi_si_p_hsi2_cu_i_clk", "dout_hsi2_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_LH_AXI_SI_P_HSI2_CU_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_PHY_REFCLK_IN,
	     "gout_hsi2_pcie_gen3a_1_phy_refclk_in", "mout_hsi2_pcie_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3A_1_PHY_REFCLK_IN,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_PCIEPHY_X1_QCH_I_APB_PCLK,
	     "gout_hsi2_pcie_gen3a_1_pciephy_x1_qch_i_apb_pclk",
	     "dout_hsi2_nocp",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3A_1_PCIEPHY_X1_QCH_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SR_CLK_HSI2_NOC_CLK, "gout_hsi2_sr_clk_hsi2_noc_clk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_CLK_HSI2_NOC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SR_CLK_HSI2_NOC_LH_CLK,
	     "gout_hsi2_sr_clk_hsi2_noc_lh_clk", "dout_hsi2_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_CLK_HSI2_NOC_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SLH_AXI_MI_P_HSI2_I_CLK,
	     "gout_hsi2_slh_axi_mi_p_hsi2_i_clk", "dout_hsi2_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_SLH_AXI_MI_P_HSI2_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_SSMT_PCIE_IA_GEN3A_1_ACLK,
	     "gout_hsi2_ssmt_pcie_ia_gen3a_1_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3A_1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SSMT_PCIE_IA_GEN3A_1_PCLK,
	     "gout_hsi2_ssmt_pcie_ia_gen3a_1_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3A_1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SSMT_PCIE_IA_GEN3B_1_ACLK,
	     "gout_hsi2_ssmt_pcie_ia_gen3b_1_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3B_1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SSMT_PCIE_IA_GEN3B_1_PCLK,
	     "gout_hsi2_ssmt_pcie_ia_gen3b_1_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_SSMT_PCIE_IA_GEN3B_1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_I_DRIVER_APB_CLK,
	     "gout_hsi2_pcie_gen3b_1_i_driver_apb_clk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_I_DRIVER_APB_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SYSMMU_S0_HSI2_CLK, "gout_hsi2_sysmmu_s0_hsi2_clk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_SYSMMU_S0_HSI2_IPCLKPORT_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_SYSMMU_S0_PMMU0_HSI2_CLK,
	     "gout_hsi2_sysmmu_s0_pmmu0_hsi2_clk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_SYSMMU_S0_PMMU0_HSI2_IPCLKPORT_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_XIU_D1_HSI2_ACLK, "gout_hsi2_xiu_d1_hsi2_aclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_XIU_D1_HSI2_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_D_TZPC_HSI2_PCLK, "gout_hsi2_d_tzpc_hsi2_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_D_TZPC_HSI2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_GPC_HSI2_PCLK, "gout_hsi2_gpc_hsi2_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_GPC_HSI2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_GPIO_HSI2_PCLK, "gout_hsi2_gpio_hsi2_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_GPIO_HSI2_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_HSI2_CMU_HSI2_PCLK, "gout_hsi2_hsi2_cmu_hsi2_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_HSI2_CMU_HSI2_IPCLKPORT_PCLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_LH_ACEL_SI_D_HSI2_I_CLK,
	     "gout_hsi2_lh_acel_si_d_hsi2_i_clk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_LH_ACEL_SI_D_HSI2_IPCLKPORT_I_CLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_LH_AXI_MI_P_HSI2_CU_I_CLK,
	     "gout_hsi2_lh_axi_mi_p_hsi2_cu_i_clk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_LH_AXI_MI_P_HSI2_CU_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_MMC_CARD_I_ACLK, "gout_hsi2_mmc_card_i_aclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_MMC_CARD_IPCLKPORT_I_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_MMC_CARD_SDCLKIN, "gout_hsi2_mmc_card_sdclkin",
	     "mout_hsi2_mmc_card_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_MMC_CARD_IPCLKPORT_SDCLKIN,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_PHY_UDBG_I_APB_PCLK,
	     "gout_hsi2_pcie_gen3b_1_phy_udbg_i_apb_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PHY_UDBG_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_PIPE_PAL_PCIE_I_APB_PCLK,
	     "gout_hsi2_pcie_gen3b_1_pipe_pal_pcie_i_apb_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PIPE_PAL_PCIE_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_PCIEPHY_X1_QCH_I_APB_PCLK,
	     "gout_hsi2_pcie_gen3b_1_pciephy_x1_qch_i_apb_pclk",
	     "dout_hsi2_nocp",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PCIEPHY_X1_QCH_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_DBI_ACLK_UG,
	     "gout_hsi2_pcie_gen3b_1_dbi_aclk_ug", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_DBI_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_DBI_ACLK_UG,
	     "gout_hsi2_pcie_gen3a_1_dbi_aclk_ug", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_DBI_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_MSTR_ACLK_UG,
	     "gout_hsi2_pcie_gen3a_1_mstr_aclk_ug", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_MSTR_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_SLV_ACLK_UG,
	     "gout_hsi2_pcie_gen3a_1_slv_aclk_ug", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_SLV_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_I_DRIVER_APB_CLK,
	     "gout_hsi2_pcie_gen3a_1_i_driver_apb_clk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_I_DRIVER_APB_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_PHY_UDBG_I_APB_PCLK,
	     "gout_hsi2_pcie_gen3a_1_phy_udbg_i_apb_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_PHY_UDBG_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3A_1_PIPE_PAL_PCIE_I_APB_PCLK,
	     "gout_hsi2_pcie_gen3a_1_pipe_pal_pcie_i_apb_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_GEN3A_1_PIPE_PAL_PCIE_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_MSTR_ACLK_UG,
	     "gout_hsi2_pcie_gen3b_1_mstr_aclk_ug", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_MSTR_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_IA_GEN3A_1_I_CLK,
	     "gout_hsi2_pcie_ia_gen3a_1_i_clk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_IA_GEN3A_1_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_IA_GEN3B_1_I_CLK,
	     "gout_hsi2_pcie_ia_gen3b_1_i_clk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PCIE_IA_GEN3B_1_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PPMU_HSI2_ACLK, "gout_hsi2_ppmu_hsi2_aclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PPMU_HSI2_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PPMU_HSI2_PCLK, "gout_hsi2_ppmu_hsi2_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_PPMU_HSI2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_QE_MMC_CARD_HSI2_ACLK,
	     "gout_hsi2_qe_mmc_card_hsi2_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_MMC_CARD_HSI2_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_QE_MMC_CARD_HSI2_PCLK,
	     "gout_hsi2_qe_mmc_card_hsi2_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_MMC_CARD_HSI2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_QE_PCIE_GEN3A_HSI2_ACLK,
	     "gout_hsi2_qe_pcie_gen3a_hsi2_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3A_HSI2_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_QE_PCIE_GEN3A_HSI2_PCLK,
	     "gout_hsi2_qe_pcie_gen3a_hsi2_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3A_HSI2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_QE_PCIE_GEN3B_HSI2_ACLK,
	     "gout_hsi2_qe_pcie_gen3b_hsi2_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3B_HSI2_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_QE_PCIE_GEN3B_HSI2_PCLK,
	     "gout_hsi2_qe_pcie_gen3b_hsi2_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_PCIE_GEN3B_HSI2_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_QE_UFS_EMBD_HSI2_ACLK,
	     "gout_hsi2_qe_ufs_embd_hsi2_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_UFS_EMBD_HSI2_IPCLKPORT_ACLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_QE_UFS_EMBD_HSI2_PCLK,
	     "gout_hsi2_qe_ufs_embd_hsi2_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_QE_UFS_EMBD_HSI2_IPCLKPORT_PCLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_CLK_HSI2_NOCP_CLK, "gout_hsi2_clk_hsi2_nocp_clk",
	     "dout_hsi2_nocp",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_RSTNSYNC_CLK_HSI2_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_CLK_HSI2_NOC_CLK, "gout_hsi2_clk_hsi2_noc_clk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_RSTNSYNC_CLK_HSI2_NOC_IPCLKPORT_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_CLK_HSI2_OSCCLK_CLK, "gout_hsi2_clk_hsi2_oscclk_clk",
	     HSI2_OSCCLK,
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_RSTNSYNC_CLK_HSI2_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SSMT_HSI2_ACLK, "gout_hsi2_ssmt_hsi2_aclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_SSMT_HSI2_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_SSMT_HSI2_PCLK, "gout_hsi2_ssmt_hsi2_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_SSMT_HSI2_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_SYSREG_HSI2_PCLK, "gout_hsi2_sysreg_hsi2_pclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_SYSREG_HSI2_IPCLKPORT_PCLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3A_DBI_1_ACLK,
	     "gout_hsi2_uasc_pcie_gen3a_dbi_1_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_DBI_1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3A_DBI_1_PCLK,
	     "gout_hsi2_uasc_pcie_gen3a_dbi_1_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_DBI_1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3A_SLV_1_ACLK,
	     "gout_hsi2_uasc_pcie_gen3a_slv_1_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_SLV_1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3A_SLV_1_PCLK,
	     "gout_hsi2_uasc_pcie_gen3a_slv_1_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3A_SLV_1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3B_DBI_1_ACLK,
	     "gout_hsi2_uasc_pcie_gen3b_dbi_1_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_DBI_1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3B_DBI_1_PCLK,
	     "gout_hsi2_uasc_pcie_gen3b_dbi_1_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_DBI_1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3B_SLV_1_ACLK,
	     "gout_hsi2_uasc_pcie_gen3b_slv_1_aclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_SLV_1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UASC_PCIE_GEN3B_SLV_1_PCLK,
	     "gout_hsi2_uasc_pcie_gen3b_slv_1_pclk", "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UASC_PCIE_GEN3B_SLV_1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_UFS_EMBD_I_ACLK, "gout_hsi2_ufs_embd_i_aclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UFS_EMBD_IPCLKPORT_I_ACLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_UFS_EMBD_I_CLK_UNIPRO,
	     "gout_hsi2_ufs_embd_i_clk_unipro", "mout_hsi2_ufs_embd_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UFS_EMBD_IPCLKPORT_I_CLK_UNIPRO,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_UFS_EMBD_I_FMP_CLK, "gout_hsi2_ufs_embd_i_fmp_clk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_UFS_EMBD_IPCLKPORT_I_FMP_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_HSI2_XIU_D0_HSI2_ACLK, "gout_hsi2_xiu_d0_hsi2_aclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_XIU_D0_HSI2_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_XIU_P_HSI2_ACLK, "gout_hsi2_xiu_p_hsi2_aclk",
	     "mout_hsi2_noc_user",
	     CLK_CON_GAT_GOUT_BLK_HSI2_UID_XIU_P_HSI2_IPCLKPORT_ACLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_SLV_ACLK_UG,
	     "gout_hsi2_pcie_gen3b_1_slv_aclk_ug", "mout_hsi2_noc_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_SLV_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_PCIE_GEN3B_1_PHY_REFCLK_IN,
	     "gout_hsi2_pcie_gen3b_1_phy_refclk_in", "mout_hsi2_pcie_user",
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_PCIE_GEN3B_1_PHY_REFCLK_IN,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SR_CLK_HSI2_OSCCLK_CLK,
	     "gout_hsi2_sr_clk_hsi2_oscclk_clk", HSI2_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_CLK_HSI2_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI2_SR_HCI_SW_RST_PULSE_CLK,
	     "gout_hsi2_sr_hci_sw_rst_pulse_clk", HSI2_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_HSI2_UID_RSTNSYNC_SR_HCI_SW_RST_PULSE_IPCLKPORT_CLK,
	     21, 0, 0),
};

static const struct gs301_cmu_input hsi2_inputs[] __initconst = {
	{ HSI2_OSCCLK, "oscclk" },
	{ HSI2_BUS, "bus" },
	{ HSI2_PCIE, "pcie" },
	{ HSI2_UFS, "ufs" },
	{ HSI2_MMC, "mmc" },
};

static const struct gs301_cmu_data hsi2_cmu_data __initconst = {
	.cmu = {
		.mux_clks		= hsi2_mux_clks,
		.nr_mux_clks		= ARRAY_SIZE(hsi2_mux_clks),
		.div_clks		= hsi2_div_clks,
		.nr_div_clks		= ARRAY_SIZE(hsi2_div_clks),
		.gate_clks		= hsi2_gate_clks,
		.nr_gate_clks		= ARRAY_SIZE(hsi2_gate_clks),
		.nr_clk_ids		= CLKS_NR_HSI2,
		.clk_regs		= hsi2_clk_regs,
		.nr_clk_regs		= ARRAY_SIZE(hsi2_clk_regs),
		.sysreg_clk_regs	= drcg_sysreg,
		.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_sysreg),
		.clk_name		= "bus",
		.auto_clock_gate	= true,
		.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
		.option_offset		= HSI2_CMU_HSI2_CONTROLLER_OPTION,
		.drcg_offset		= GS301_DRCG_EN_OFFSET,
	},
	.inputs		= hsi2_inputs,
	.nr_inputs	= ARRAY_SIZE(hsi2_inputs),
};

/* Register offset definitions for CMU_MISC (0x10010000) */
#define PLL_CON0_MUX_CLKCMU_MISC_NOC_USER				0x0600
#define PLL_CON0_MUX_CLKCMU_MISC_SC_USER				0x0610
#define MISC_CMU_MISC_CONTROLLER_OPTION					0x0800
#define CLKOUT_CON_BLK_MISC_CMU_MISC_CLKOUT0				0x0810
#define CLK_CON_DIV_DIV_CLK_MISC_GIC					0x1800
#define CLK_CON_DIV_DIV_CLK_MISC_GIC_LH					0x1804
#define CLK_CON_DIV_DIV_CLK_MISC_NOCP					0x1808
#define CLK_CON_DIV_DIV_CLK_MISC_NOCP_LH				0x180c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_BLK_MISC_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK	0x2000
#define CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_MI_L_ICC_CLUSTER0_GIC_IPCLKPORT_I_CLK	0x2004
#define CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_MI_L_IRI_GIC_CLUSTER0_CD_IPCLKPORT_I_CLK	0x2008
#define CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_SI_L_ICC_CLUSTER0_GIC_CU_IPCLKPORT_I_CLK	0x200c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_SI_L_IRI_GIC_CLUSTER0_IPCLKPORT_I_CLK	0x2010
#define CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AXI_SI_P_MISC_CU_IPCLKPORT_I_CLK	0x2014
#define CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AXI_SI_P_MISC_GIC_CU_IPCLKPORT_I_CLK	0x2018
#define CLK_CON_GAT_CLK_BLK_MISC_UID_MCT_SUB_IPCLKPORT_PCLK		0x201c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_MCT_V41_IPCLKPORT_I_PCLK		0x2020
#define CLK_CON_GAT_CLK_BLK_MISC_UID_MISC_CMU_MISC_IPCLKPORT_PCLK	0x2024
#define CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_BIRA_IPCLKPORT_I_OSCCLK	0x2028
#define CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_BISR_IPCLKPORT_I_OSCCLK	0x202c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_BISR_IPCLKPORT_PCLK	0x2030
#define CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_TOP_IPCLKPORT_I_OSCCLK	0x2034
#define CLK_CON_GAT_CLK_BLK_MISC_UID_PDMA1_IPCLKPORT_ACLK		0x2038
#define CLK_CON_GAT_CLK_BLK_MISC_UID_QE_PDMA1_IPCLKPORT_ACLK		0x203c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_QE_PDMA1_IPCLKPORT_PCLK		0x2040
#define CLK_CON_GAT_CLK_BLK_MISC_UID_QE_SPDMA1_IPCLKPORT_ACLK		0x2044
#define CLK_CON_GAT_CLK_BLK_MISC_UID_QE_SPDMA1_IPCLKPORT_PCLK		0x2048
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_CLK_MISC_OSCCLK_IPCLKPORT_CLK	0x204c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_GIC_IPCLKPORT_CLK	0x2050
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_GIC_LH_IPCLKPORT_CLK	0x2054
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_NOCD_IPCLKPORT_CLK	0x2058
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_NOCP_IPCLKPORT_CLK	0x205c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_NOCP_LH_IPCLKPORT_CLK	0x2060
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_OSCCLK_IPCLKPORT_CLK	0x2064
#define CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_SC_IPCLKPORT_CLK	0x2068
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SC_IPCLKPORT_I_ACLK		0x206c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SLH_AXI_MI_P_MISC_GIC_IPCLKPORT_I_CLK	0x2070
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SLH_AXI_MI_P_MISC_IPCLKPORT_I_CLK	0x2074
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SPDMA1_IPCLKPORT_ACLK		0x2078
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_PDMA1_IPCLKPORT_ACLK		0x207c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_PDMA1_IPCLKPORT_PCLK		0x2080
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_SPDMA1_IPCLKPORT_ACLK		0x2084
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_SPDMA1_IPCLKPORT_PCLK		0x2088
#define CLK_CON_GAT_CLK_BLK_MISC_UID_SYSMMU_S0_MISC_IPCLKPORT_CLK	0x208c
#define CLK_CON_GAT_CLK_BLK_MISC_UID_XIU_D1_MISC_IPCLKPORT_ACLK		0x2090
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_AD_APB_DIT_IPCLKPORT_PCLKM	0x2094
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_AD_APB_PUF_IPCLKPORT_PCLKM	0x2098
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_DIT_IPCLKPORT_ICLKL2A		0x209c
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_D_TZPC_MISC_IPCLKPORT_PCLK	0x20a0
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_GIC_IPCLKPORT_GICCLK		0x20a4
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_GPC_MISC_IPCLKPORT_PCLK		0x20a8
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_ACEL_SI_D_MISC_IPCLKPORT_I_CLK	0x20ac
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AST_MI_L_ICC_CLUSTER0_GIC_CU_IPCLKPORT_I_CLK	0x20b0
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AST_SI_L_IRI_GIC_CLUSTER0_CD_IPCLKPORT_I_CLK	0x20b4
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_MI_ID_SC_IPCLKPORT_I_CLK	0x20b8
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_MI_P_MISC_CU_IPCLKPORT_I_CLK	0x20bc
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_MI_P_MISC_GIC_CU_IPCLKPORT_I_CLK	0x20c0
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_SI_ID_SC_IPCLKPORT_I_CLK	0x20c4
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_MCT_IPCLKPORT_PCLK		0x20c8
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_OTP_CON_BIRA_IPCLKPORT_PCLK	0x20cc
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_OTP_CON_TOP_IPCLKPORT_PCLK	0x20d0
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_PDMA0_IPCLKPORT_ACLK		0x20d4
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_PPMU_MISC_IPCLKPORT_ACLK		0x20d8
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_PPMU_MISC_IPCLKPORT_PCLK		0x20dc
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_PUF_IPCLKPORT_I_CLK		0x20e0
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_DIT_IPCLKPORT_ACLK		0x20e4
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_DIT_IPCLKPORT_PCLK		0x20e8
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_PDMA0_IPCLKPORT_ACLK		0x20ec
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_PDMA0_IPCLKPORT_PCLK		0x20f0
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_RTIC_IPCLKPORT_ACLK		0x20f4
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_RTIC_IPCLKPORT_PCLK		0x20f8
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SC_IPCLKPORT_ACLK		0x20fc
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SC_IPCLKPORT_PCLK		0x2100
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SPDMA0_IPCLKPORT_ACLK		0x2104
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SPDMA0_IPCLKPORT_PCLK		0x2108
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_GIC_IPCLKPORT_CLK	0x210c
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_NOCD_IPCLKPORT_CLK	0x2110
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_NOCP_IPCLKPORT_CLK	0x2114
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_SC_IPCLKPORT_CLK	0x2118
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_RTIC_IPCLKPORT_I_ACLK		0x211c
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_RTIC_IPCLKPORT_I_PCLK		0x2120
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SC_IPCLKPORT_I_PCLK		0x2124
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SPDMA0_IPCLKPORT_ACLK		0x2128
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_DIT_IPCLKPORT_ACLK		0x212c
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_DIT_IPCLKPORT_PCLK		0x2130
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_PDMA0_IPCLKPORT_ACLK		0x2134
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_PDMA0_IPCLKPORT_PCLK		0x2138
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_RTIC_IPCLKPORT_ACLK		0x213c
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_RTIC_IPCLKPORT_PCLK		0x2140
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SC_IPCLKPORT_ACLK		0x2144
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SC_IPCLKPORT_PCLK		0x2148
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SPDMA0_IPCLKPORT_ACLK	0x214c
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SPDMA0_IPCLKPORT_PCLK	0x2150
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SYSMMU_S0_PMMU0_MISC_IPCLKPORT_CLK	0x2154
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_SYSREG_MISC_IPCLKPORT_PCLK	0x2158
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_TMU_SUB_IPCLKPORT_PCLK		0x215c
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_TMU_TOP_IPCLKPORT_PCLK		0x2160
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_WDT_CLUSTER0_IPCLKPORT_PCLK	0x2164
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_WDT_CLUSTER1_IPCLKPORT_PCLK	0x2168
#define CLK_CON_GAT_GOUT_BLK_MISC_UID_XIU_D0_MISC_IPCLKPORT_ACLK	0x216c
#define DMYQCH_CON_PUF_QCH						0x3000
#define QCH_CON_DIT_QCH							0x3040
#define QCH_CON_D_TZPC_MISC_QCH						0x3044
#define QCH_CON_GIC_QCH							0x3048
#define QCH_CON_GPC_MISC_QCH						0x304c
#define QCH_CON_LH_ACEL_SI_D_MISC_QCH					0x3050
#define QCH_CON_LH_AST_MI_L_ICC_CLUSTER0_GIC_CU_QCH			0x3054
#define QCH_CON_LH_AST_MI_L_ICC_CLUSTER0_GIC_QCH			0x3058
#define QCH_CON_LH_AST_MI_L_IRI_GIC_CLUSTER0_CD_QCH			0x305c
#define QCH_CON_LH_AST_SI_L_ICC_CLUSTER0_GIC_CU_QCH			0x3060
#define QCH_CON_LH_AST_SI_L_IRI_GIC_CLUSTER0_CD_QCH			0x3064
#define QCH_CON_LH_AST_SI_L_IRI_GIC_CLUSTER0_QCH			0x3068
#define QCH_CON_LH_AXI_MI_ID_SC_QCH					0x306c
#define QCH_CON_LH_AXI_MI_P_MISC_CU_QCH					0x3070
#define QCH_CON_LH_AXI_MI_P_MISC_GIC_CU_QCH				0x3074
#define QCH_CON_LH_AXI_SI_ID_SC_QCH					0x3078
#define QCH_CON_LH_AXI_SI_P_MISC_CU_QCH					0x307c
#define QCH_CON_LH_AXI_SI_P_MISC_GIC_CU_QCH				0x3080
#define QCH_CON_MCT_QCH							0x3084
#define QCH_CON_MCT_SUB_QCH						0x3088
#define QCH_CON_MCT_V41_QCH						0x308c
#define QCH_CON_MISC_CMU_MISC_QCH					0x3090
#define QCH_CON_OTP_CON_BIRA_QCH					0x3094
#define QCH_CON_OTP_CON_BISR_QCH					0x3098
#define QCH_CON_OTP_CON_TOP_QCH						0x309c
#define QCH_CON_PDMA0_QCH						0x30a0
#define QCH_CON_PDMA1_QCH						0x30a4
#define QCH_CON_PPMU_MISC_QCH						0x30a8
#define QCH_CON_QE_DIT_QCH						0x30ac
#define QCH_CON_QE_PDMA0_QCH						0x30b0
#define QCH_CON_QE_PDMA1_QCH						0x30b4
#define QCH_CON_QE_RTIC_QCH						0x30b8
#define QCH_CON_QE_SC_QCH						0x30bc
#define QCH_CON_QE_SPDMA0_QCH						0x30c0
#define QCH_CON_QE_SPDMA1_QCH						0x30c4
#define QCH_CON_RTIC_QCH						0x30c8
#define QCH_CON_SC_QCH							0x30cc
#define QCH_CON_SLH_AXI_MI_P_MISC_GIC_QCH				0x30d0
#define QCH_CON_SLH_AXI_MI_P_MISC_QCH					0x30d4
#define QCH_CON_SPDMA0_QCH						0x30d8
#define QCH_CON_SPDMA1_QCH						0x30dc
#define QCH_CON_SSMT_DIT_QCH						0x30e0
#define QCH_CON_SSMT_PDMA0_QCH						0x30e4
#define QCH_CON_SSMT_PDMA1_QCH						0x30e8
#define QCH_CON_SSMT_RTIC_QCH						0x30ec
#define QCH_CON_SSMT_SC_QCH						0x30f0
#define QCH_CON_SSMT_SPDMA0_QCH						0x30f4
#define QCH_CON_SSMT_SPDMA1_QCH						0x30f8
#define QCH_CON_SYSMMU_S0_MISC_QCH					0x30fc
#define QCH_CON_SYSMMU_S0_PMMU0_MISC_QCH				0x3100
#define QCH_CON_SYSREG_MISC_QCH						0x3104
#define QCH_CON_TMU_SUB_QCH						0x3108
#define QCH_CON_TMU_TOP_QCH						0x310c
#define QCH_CON_WDT_CLUSTER0_QCH					0x3110
#define QCH_CON_WDT_CLUSTER1_QCH					0x3114

static const unsigned long misc_clk_regs[] __initconst = {
	PLL_CON0_MUX_CLKCMU_MISC_NOC_USER,
	PLL_CON0_MUX_CLKCMU_MISC_SC_USER,
	DMYQCH_CON_PUF_QCH,
	QCH_CON_DIT_QCH,
	QCH_CON_D_TZPC_MISC_QCH,
	QCH_CON_GIC_QCH,
	QCH_CON_GPC_MISC_QCH,
	QCH_CON_LH_ACEL_SI_D_MISC_QCH,
	QCH_CON_LH_AST_MI_L_ICC_CLUSTER0_GIC_CU_QCH,
	QCH_CON_LH_AST_MI_L_ICC_CLUSTER0_GIC_QCH,
	QCH_CON_LH_AST_MI_L_IRI_GIC_CLUSTER0_CD_QCH,
	QCH_CON_LH_AST_SI_L_ICC_CLUSTER0_GIC_CU_QCH,
	QCH_CON_LH_AST_SI_L_IRI_GIC_CLUSTER0_CD_QCH,
	QCH_CON_LH_AST_SI_L_IRI_GIC_CLUSTER0_QCH,
	QCH_CON_LH_AXI_MI_ID_SC_QCH,
	QCH_CON_LH_AXI_MI_P_MISC_CU_QCH,
	QCH_CON_LH_AXI_MI_P_MISC_GIC_CU_QCH,
	QCH_CON_LH_AXI_SI_ID_SC_QCH,
	QCH_CON_LH_AXI_SI_P_MISC_CU_QCH,
	QCH_CON_LH_AXI_SI_P_MISC_GIC_CU_QCH,
	QCH_CON_MCT_QCH,
	QCH_CON_MCT_SUB_QCH,
	QCH_CON_MCT_V41_QCH,
	QCH_CON_MISC_CMU_MISC_QCH,
	QCH_CON_OTP_CON_BIRA_QCH,
	QCH_CON_OTP_CON_BISR_QCH,
	QCH_CON_OTP_CON_TOP_QCH,
	QCH_CON_PDMA0_QCH,
	QCH_CON_PDMA1_QCH,
	QCH_CON_PPMU_MISC_QCH,
	QCH_CON_QE_DIT_QCH,
	QCH_CON_QE_PDMA0_QCH,
	QCH_CON_QE_PDMA1_QCH,
	QCH_CON_QE_RTIC_QCH,
	QCH_CON_QE_SC_QCH,
	QCH_CON_QE_SPDMA0_QCH,
	QCH_CON_QE_SPDMA1_QCH,
	QCH_CON_RTIC_QCH,
	QCH_CON_SC_QCH,
	QCH_CON_SLH_AXI_MI_P_MISC_GIC_QCH,
	QCH_CON_SLH_AXI_MI_P_MISC_QCH,
	QCH_CON_SPDMA0_QCH,
	QCH_CON_SPDMA1_QCH,
	QCH_CON_SSMT_DIT_QCH,
	QCH_CON_SSMT_PDMA0_QCH,
	QCH_CON_SSMT_PDMA1_QCH,
	QCH_CON_SSMT_RTIC_QCH,
	QCH_CON_SSMT_SC_QCH,
	QCH_CON_SSMT_SPDMA0_QCH,
	QCH_CON_SSMT_SPDMA1_QCH,
	QCH_CON_SYSMMU_S0_MISC_QCH,
	QCH_CON_SYSMMU_S0_PMMU0_MISC_QCH,
	QCH_CON_SYSREG_MISC_QCH,
	QCH_CON_TMU_SUB_QCH,
	QCH_CON_TMU_TOP_QCH,
	QCH_CON_WDT_CLUSTER0_QCH,
	QCH_CON_WDT_CLUSTER1_QCH,
	CLKOUT_CON_BLK_MISC_CMU_MISC_CLKOUT0,
	MISC_CMU_MISC_CONTROLLER_OPTION,
};

PNAME(mout_misc_noc_user_p)		= { MISC_OSCCLK, MISC_BUS };
PNAME(mout_misc_sc_user_p)		= { MISC_OSCCLK, MISC_SSS };

static const struct samsung_mux_clock misc_mux_clks[] __initconst = {
	MUX(CLK_MOUT_MISC_NOC_USER, "mout_misc_noc_user", mout_misc_noc_user_p,
	    PLL_CON0_MUX_CLKCMU_MISC_NOC_USER, 4, 1),
	MUX(CLK_MOUT_MISC_SC_USER, "mout_misc_sc_user", mout_misc_sc_user_p,
	    PLL_CON0_MUX_CLKCMU_MISC_SC_USER, 4, 1),
};

static const struct samsung_div_clock misc_div_clks[] __initconst = {
	DIV(CLK_DOUT_MISC_GIC, "dout_misc_gic", "mout_misc_noc_user",
	    CLK_CON_DIV_DIV_CLK_MISC_GIC, 0, 3),
	DIV(CLK_DOUT_MISC_GIC_LH, "dout_misc_gic_lh", "dout_misc_gic",
	    CLK_CON_DIV_DIV_CLK_MISC_GIC_LH, 0, 3),
	DIV(CLK_DOUT_MISC_NOCP, "dout_misc_nocp", "mout_misc_noc_user",
	    CLK_CON_DIV_DIV_CLK_MISC_NOCP, 0, 3),
	DIV(CLK_DOUT_MISC_NOCP_LH, "dout_misc_nocp_lh", "dout_misc_nocp",
	    CLK_CON_DIV_DIV_CLK_MISC_NOCP_LH, 0, 3),
};

static const struct samsung_gate_clock misc_gate_clks[] __initconst = {
	GATE(CLK_GOUT_MISC_BLK_MISC_FRC_OTP_DESERIAL_I_CLK,
	     "gout_misc_blk_misc_frc_otp_deserial_i_clk", MISC_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_MISC_UID_BLK_MISC_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AST_MI_L_ICC_CLUSTER0_GIC_I_CLK,
	     "gout_misc_lh_ast_mi_l_icc_cluster0_gic_i_clk",
	     "dout_misc_gic_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_MI_L_ICC_CLUSTER0_GIC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AST_MI_L_IRI_GIC_CLUSTER0_CD_I_CLK,
	     "gout_misc_lh_ast_mi_l_iri_gic_cluster0_cd_i_clk",
	     "dout_misc_gic_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_MI_L_IRI_GIC_CLUSTER0_CD_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AST_SI_L_ICC_CLUSTER0_GIC_CU_I_CLK,
	     "gout_misc_lh_ast_si_l_icc_cluster0_gic_cu_i_clk",
	     "dout_misc_gic_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_SI_L_ICC_CLUSTER0_GIC_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AST_SI_L_IRI_GIC_CLUSTER0_I_CLK,
	     "gout_misc_lh_ast_si_l_iri_gic_cluster0_i_clk",
	     "dout_misc_gic_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AST_SI_L_IRI_GIC_CLUSTER0_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AXI_SI_P_MISC_CU_I_CLK,
	     "gout_misc_lh_axi_si_p_misc_cu_i_clk", "dout_misc_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AXI_SI_P_MISC_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AXI_SI_P_MISC_GIC_CU_I_CLK,
	     "gout_misc_lh_axi_si_p_misc_gic_cu_i_clk", "dout_misc_gic_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_LH_AXI_SI_P_MISC_GIC_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_MCT_SUB_PCLK, "gout_misc_mct_sub_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_MCT_SUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_MCT_V41_I_PCLK, "gout_misc_mct_v41_i_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_MCT_V41_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_MISC_CMU_MISC_PCLK, "gout_misc_misc_cmu_misc_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_MISC_CMU_MISC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_OTP_CON_BIRA_I_OSCCLK,
	     "gout_misc_otp_con_bira_i_oscclk", MISC_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_BIRA_IPCLKPORT_I_OSCCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_OTP_CON_BISR_I_OSCCLK,
	     "gout_misc_otp_con_bisr_i_oscclk", MISC_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_BISR_IPCLKPORT_I_OSCCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_OTP_CON_BISR_PCLK, "gout_misc_otp_con_bisr_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_BISR_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_OTP_CON_TOP_I_OSCCLK,
	     "gout_misc_otp_con_top_i_oscclk", MISC_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_MISC_UID_OTP_CON_TOP_IPCLKPORT_I_OSCCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_PDMA1_ACLK, "gout_misc_pdma1_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_PDMA1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_PDMA1_ACLK, "gout_misc_qe_pdma1_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_QE_PDMA1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_PDMA1_PCLK, "gout_misc_qe_pdma1_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_QE_PDMA1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_SPDMA1_ACLK, "gout_misc_qe_spdma1_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_QE_SPDMA1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_SPDMA1_PCLK, "gout_misc_qe_spdma1_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_QE_SPDMA1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_CLK_MISC_OSCCLK_CLK, "gout_misc_clk_misc_oscclk_clk",
	     MISC_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_CLK_MISC_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SR_CLK_MISC_GIC_CLK, "gout_misc_sr_clk_misc_gic_clk",
	     "dout_misc_gic",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_GIC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SR_CLK_MISC_GIC_LH_CLK,
	     "gout_misc_sr_clk_misc_gic_lh_clk", "dout_misc_gic_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_GIC_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SR_CLK_MISC_NOCD_CLK,
	     "gout_misc_sr_clk_misc_nocd_clk", "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_NOCD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SR_CLK_MISC_NOCP_CLK,
	     "gout_misc_sr_clk_misc_nocp_clk", "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SR_CLK_MISC_NOCP_LH_CLK,
	     "gout_misc_sr_clk_misc_nocp_lh_clk", "dout_misc_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_NOCP_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SR_CLK_MISC_OSCCLK_CLK,
	     "gout_misc_sr_clk_misc_oscclk_clk", MISC_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SR_CLK_MISC_SC_CLK, "gout_misc_sr_clk_misc_sc_clk",
	     "mout_misc_sc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_RSTNSYNC_SR_CLK_MISC_SC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SC_I_ACLK, "gout_misc_sc_i_aclk",
	     "mout_misc_sc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SC_IPCLKPORT_I_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SLH_AXI_MI_P_MISC_GIC_I_CLK,
	     "gout_misc_slh_axi_mi_p_misc_gic_i_clk", "dout_misc_gic_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SLH_AXI_MI_P_MISC_GIC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SLH_AXI_MI_P_MISC_I_CLK,
	     "gout_misc_slh_axi_mi_p_misc_i_clk", "dout_misc_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SLH_AXI_MI_P_MISC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SPDMA1_ACLK, "gout_misc_spdma1_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SPDMA1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_PDMA1_ACLK, "gout_misc_ssmt_pdma1_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_PDMA1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_PDMA1_PCLK, "gout_misc_ssmt_pdma1_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_PDMA1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_SPDMA1_ACLK, "gout_misc_ssmt_spdma1_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_SPDMA1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_SPDMA1_PCLK, "gout_misc_ssmt_spdma1_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SSMT_SPDMA1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SYSMMU_S0_MISC_CLK, "gout_misc_sysmmu_s0_misc_clk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_SYSMMU_S0_MISC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_XIU_D1_MISC_ACLK, "gout_misc_xiu_d1_misc_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_CLK_BLK_MISC_UID_XIU_D1_MISC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_AD_APB_DIT_PCLKM, "gout_misc_ad_apb_dit_pclkm",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_AD_APB_DIT_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_AD_APB_PUF_PCLKM, "gout_misc_ad_apb_puf_pclkm",
	     "mout_misc_sc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_AD_APB_PUF_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_DIT_ICLKL2A, "gout_misc_dit_iclkl2a",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_DIT_IPCLKPORT_ICLKL2A,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_D_TZPC_MISC_PCLK, "gout_misc_d_tzpc_misc_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_D_TZPC_MISC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_GIC_GICCLK, "gout_misc_gic_gicclk", "dout_misc_gic",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_GIC_IPCLKPORT_GICCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_GPC_MISC_PCLK, "gout_misc_gpc_misc_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_GPC_MISC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_ACEL_SI_D_MISC_I_CLK,
	     "gout_misc_lh_acel_si_d_misc_i_clk", "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_ACEL_SI_D_MISC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AST_MI_L_ICC_CLUSTER0_GIC_CU_I_CLK,
	     "gout_misc_lh_ast_mi_l_icc_cluster0_gic_cu_i_clk",
	     "dout_misc_gic",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AST_MI_L_ICC_CLUSTER0_GIC_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AST_SI_L_IRI_GIC_CLUSTER0_CD_I_CLK,
	     "gout_misc_lh_ast_si_l_iri_gic_cluster0_cd_i_clk",
	     "dout_misc_gic",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AST_SI_L_IRI_GIC_CLUSTER0_CD_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AXI_MI_ID_SC_I_CLK,
	     "gout_misc_lh_axi_mi_id_sc_i_clk", "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_MI_ID_SC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AXI_MI_P_MISC_CU_I_CLK,
	     "gout_misc_lh_axi_mi_p_misc_cu_i_clk", "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_MI_P_MISC_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AXI_MI_P_MISC_GIC_CU_I_CLK,
	     "gout_misc_lh_axi_mi_p_misc_gic_cu_i_clk", "dout_misc_gic",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_MI_P_MISC_GIC_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_LH_AXI_SI_ID_SC_I_CLK,
	     "gout_misc_lh_axi_si_id_sc_i_clk", "mout_misc_sc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_LH_AXI_SI_ID_SC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_MCT_PCLK, "gout_misc_mct_pclk", "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_MCT_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_OTP_CON_BIRA_PCLK, "gout_misc_otp_con_bira_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_OTP_CON_BIRA_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_OTP_CON_TOP_PCLK, "gout_misc_otp_con_top_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_OTP_CON_TOP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_PDMA0_ACLK, "gout_misc_pdma0_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_PDMA0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_PPMU_MISC_ACLK, "gout_misc_ppmu_misc_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_PPMU_MISC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_PPMU_MISC_PCLK, "gout_misc_ppmu_misc_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_PPMU_MISC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_PUF_I_CLK, "gout_misc_puf_i_clk",
	     "mout_misc_sc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_PUF_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_DIT_ACLK, "gout_misc_qe_dit_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_DIT_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_DIT_PCLK, "gout_misc_qe_dit_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_DIT_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_PDMA0_ACLK, "gout_misc_qe_pdma0_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_PDMA0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_PDMA0_PCLK, "gout_misc_qe_pdma0_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_PDMA0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_RTIC_ACLK, "gout_misc_qe_rtic_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_RTIC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_RTIC_PCLK, "gout_misc_qe_rtic_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_RTIC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_SC_ACLK, "gout_misc_qe_sc_aclk",
	     "mout_misc_sc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_SC_PCLK, "gout_misc_qe_sc_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_SPDMA0_ACLK, "gout_misc_qe_spdma0_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SPDMA0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_QE_SPDMA0_PCLK, "gout_misc_qe_spdma0_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_QE_SPDMA0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_CLK_MISC_GIC_CLK, "gout_misc_clk_misc_gic_clk",
	     "dout_misc_gic",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_GIC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_CLK_MISC_NOCD_CLK, "gout_misc_clk_misc_nocd_clk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_NOCD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_CLK_MISC_NOCP_CLK, "gout_misc_clk_misc_nocp_clk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_CLK_MISC_SC_CLK, "gout_misc_clk_misc_sc_clk",
	     "mout_misc_sc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_RSTNSYNC_CLK_MISC_SC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_RTIC_I_ACLK, "gout_misc_rtic_i_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_RTIC_IPCLKPORT_I_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_RTIC_I_PCLK, "gout_misc_rtic_i_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_RTIC_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SC_I_PCLK, "gout_misc_sc_i_pclk", "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SC_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SPDMA0_ACLK, "gout_misc_spdma0_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SPDMA0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_DIT_ACLK, "gout_misc_ssmt_dit_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_DIT_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_DIT_PCLK, "gout_misc_ssmt_dit_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_DIT_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_PDMA0_ACLK, "gout_misc_ssmt_pdma0_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_PDMA0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_PDMA0_PCLK, "gout_misc_ssmt_pdma0_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_PDMA0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_RTIC_ACLK, "gout_misc_ssmt_rtic_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_RTIC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_RTIC_PCLK, "gout_misc_ssmt_rtic_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_RTIC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_SC_ACLK, "gout_misc_ssmt_sc_aclk",
	     "mout_misc_sc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_SC_PCLK, "gout_misc_ssmt_sc_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_SPDMA0_ACLK, "gout_misc_ssmt_spdma0_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SPDMA0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SSMT_SPDMA0_PCLK, "gout_misc_ssmt_spdma0_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SSMT_SPDMA0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SYSMMU_S0_PMMU0_MISC_CLK,
	     "gout_misc_sysmmu_s0_pmmu0_misc_clk", "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SYSMMU_S0_PMMU0_MISC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_SYSREG_MISC_PCLK, "gout_misc_sysreg_misc_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_SYSREG_MISC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_TMU_SUB_PCLK, "gout_misc_tmu_sub_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_TMU_SUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_TMU_TOP_PCLK, "gout_misc_tmu_top_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_TMU_TOP_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_WDT_CLUSTER0_PCLK, "gout_misc_wdt_cluster0_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_WDT_CLUSTER0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_WDT_CLUSTER1_PCLK, "gout_misc_wdt_cluster1_pclk",
	     "dout_misc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_WDT_CLUSTER1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MISC_XIU_D0_MISC_ACLK, "gout_misc_xiu_d0_misc_aclk",
	     "mout_misc_noc_user",
	     CLK_CON_GAT_GOUT_BLK_MISC_UID_XIU_D0_MISC_IPCLKPORT_ACLK,
	     21, 0, 0),
};

static const struct samsung_cmu_info misc_cmu_info __initconst = {
	.mux_clks		= misc_mux_clks,
	.nr_mux_clks		= ARRAY_SIZE(misc_mux_clks),
	.div_clks		= misc_div_clks,
	.nr_div_clks		= ARRAY_SIZE(misc_div_clks),
	.gate_clks		= misc_gate_clks,
	.nr_gate_clks		= ARRAY_SIZE(misc_gate_clks),
	.nr_clk_ids		= CLKS_NR_MISC,
	.clk_regs		= misc_clk_regs,
	.nr_clk_regs		= ARRAY_SIZE(misc_clk_regs),
	.sysreg_clk_regs	= drcg_memclk_sysreg,
	.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_memclk_sysreg),
	.clk_name		= "bus",
	.auto_clock_gate	= true,
	.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
	.option_offset		= MISC_CMU_MISC_CONTROLLER_OPTION,
	.drcg_offset		= GS301_DRCG_EN_OFFSET,
	.memclk_offset		= GS301_MEMCLK_OFFSET,
};

static void __init gs301_cmu_misc_init(struct device_node *np)
{
	struct clk_hw *bus, *sss, *oscclk;

	bus = gs301_register_input(np, MISC_BUS, "bus");
	if (IS_ERR(bus))
		return;

	sss = gs301_register_input(np, MISC_SSS, "sss");
	if (IS_ERR(sss))
		goto unregister_bus;

	oscclk = gs301_register_input(np, MISC_OSCCLK, "oscclk");
	if (IS_ERR(oscclk))
		goto unregister_sss;

	exynos_arm64_register_cmu(NULL, np, &misc_cmu_info);
	return;

unregister_sss:
	clk_hw_unregister_fixed_factor(sss);
unregister_bus:
	clk_hw_unregister_fixed_factor(bus);
}

CLK_OF_DECLARE(gs301_cmu_misc, "google,gs301-cmu-misc",
	       gs301_cmu_misc_init);

/* Register offset definitions for CMU_PERIC0 (0x10800000) */
#define PLL_CON0_MUX_CLKCMU_PERIC0_NOC_USER		0x0600
#define PLL_CON0_MUX_CLKCMU_PERIC0_I3C_USER		0x0610
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI0_UART_USER	0x0620
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI14_USI_USER	0x0640
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI1_USI_USER	0x0650
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI2_USI_USER	0x0660
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI3_USI_USER	0x0670
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI4_USI_USER	0x0680
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI5_USI_USER	0x0690
#define PLL_CON0_MUX_CLKCMU_PERIC0_USI6_USI_USER	0x06a0
#define PERIC0_CMU_PERIC0_CONTROLLER_OPTION		0x0800
#define CLKOUT_CON_BLK_PERIC0_CMU_PERIC0_CLKOUT0	0x0810
#define CLK_CON_DIV_DIV_CLK_PERIC0_I3C			0x1800
#define CLK_CON_DIV_DIV_CLK_PERIC0_NOCP_LH		0x1804
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI0_UART		0x1808
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI14_USI		0x180c
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI1_USI		0x1810
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI2_USI		0x1814
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI3_USI		0x1818
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI4_USI		0x181c
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI5_USI		0x1820
#define CLK_CON_DIV_DIV_CLK_PERIC0_USI6_USI		0x1824
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C1_IPCLKPORT_I_PCLK	0x2004
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C1_IPCLKPORT_I_SCLK	0x2008
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C2_IPCLKPORT_I_PCLK	0x200c
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C2_IPCLKPORT_I_SCLK	0x2010
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C3_IPCLKPORT_I_PCLK	0x2014
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C3_IPCLKPORT_I_SCLK	0x2018
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C4_IPCLKPORT_I_PCLK	0x201c
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C4_IPCLKPORT_I_SCLK	0x2020
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C5_IPCLKPORT_I_PCLK	0x2024
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C5_IPCLKPORT_I_SCLK	0x2028
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C6_IPCLKPORT_I_PCLK	0x202c
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C6_IPCLKPORT_I_SCLK	0x2030
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_LH_AXI_SI_P_PERIC0_CU_IPCLKPORT_I_CLK	0x2044
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_PERIC0_CMU_PERIC0_IPCLKPORT_PCLK	0x2048
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_OSCCLK_IPCLKPORT_CLK	0x2050
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_RSTNSYNC_SR_CLK_PERIC0_NOCP_IPCLKPORT_CLK	0x2054
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_RSTNSYNC_SR_CLK_PERIC0_NOCP_LH_IPCLKPORT_CLK	0x2058
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_SLH_AXI_MI_P_PERIC0_IPCLKPORT_I_CLK	0x205c
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI0_UART_IPCLKPORT_IPCLK	0x2060
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI0_UART_IPCLKPORT_PCLK	0x2064
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI14_USI_IPCLKPORT_IPCLK	0x2068
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI14_USI_IPCLKPORT_PCLK	0x206c
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI1_USI_IPCLKPORT_IPCLK	0x2070
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI1_USI_IPCLKPORT_PCLK	0x2074
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI2_USI_IPCLKPORT_IPCLK	0x2078
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI2_USI_IPCLKPORT_PCLK	0x207c
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI3_USI_IPCLKPORT_IPCLK	0x2080
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI3_USI_IPCLKPORT_PCLK	0x2084
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI4_USI_IPCLKPORT_IPCLK	0x2088
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI4_USI_IPCLKPORT_PCLK	0x208c
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI5_USI_IPCLKPORT_IPCLK	0x2090
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI5_USI_IPCLKPORT_PCLK	0x2094
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI6_USI_IPCLKPORT_IPCLK	0x2098
#define CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI6_USI_IPCLKPORT_PCLK	0x209c
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_D_TZPC_PERIC0_IPCLKPORT_PCLK	0x20b0
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_GPC_PERIC0_IPCLKPORT_PCLK	0x20b4
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_GPIO_PERIC0_IPCLKPORT_PCLK	0x20b8
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_LH_AXI_MI_P_PERIC0_CU_IPCLKPORT_I_CLK	0x20bc
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_I3C_IPCLKPORT_CLK	0x20c0
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_NOCP_IPCLKPORT_CLK	0x20c4
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI0_UART_IPCLKPORT_CLK	0x20c8
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI14_USI_IPCLKPORT_CLK	0x20cc
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI1_USI_IPCLKPORT_CLK	0x20d0
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI2_USI_IPCLKPORT_CLK	0x20d4
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI3_USI_IPCLKPORT_CLK	0x20d8
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI4_USI_IPCLKPORT_CLK	0x20dc
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI5_USI_IPCLKPORT_CLK	0x20e0
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI6_USI_IPCLKPORT_CLK	0x20e4
#define CLK_CON_GAT_GOUT_BLK_PERIC0_UID_SYSREG_PERIC0_IPCLKPORT_PCLK	0x20f0
#define DMYQCH_CON_I3C1_QCH_SCLK			0x3000
#define DMYQCH_CON_I3C2_QCH_SCLK			0x3004
#define DMYQCH_CON_I3C3_QCH_SCLK			0x3008
#define DMYQCH_CON_I3C4_QCH_SCLK			0x300c
#define DMYQCH_CON_I3C5_QCH_SCLK			0x3010
#define DMYQCH_CON_I3C6_QCH_SCLK			0x3014
#define QCH_CON_D_TZPC_PERIC0_QCH			0x302c
#define QCH_CON_GPC_PERIC0_QCH				0x3030
#define QCH_CON_GPIO_PERIC0_QCH				0x3034
#define QCH_CON_I3C1_QCH_PCLK				0x3038
#define QCH_CON_I3C2_QCH_PCLK				0x303c
#define QCH_CON_I3C3_QCH_PCLK				0x3040
#define QCH_CON_I3C4_QCH_PCLK				0x3044
#define QCH_CON_I3C5_QCH_PCLK				0x3048
#define QCH_CON_I3C6_QCH_PCLK				0x304c
#define QCH_CON_LH_AXI_MI_P_PERIC0_CU_QCH		0x3058
#define QCH_CON_LH_AXI_SI_P_PERIC0_CU_QCH		0x305c
#define QCH_CON_PERIC0_CMU_PERIC0_QCH			0x3060
#define QCH_CON_SLH_AXI_MI_P_PERIC0_QCH			0x3064
#define QCH_CON_SYSREG_PERIC0_QCH			0x3068
#define QCH_CON_USI0_UART_QCH				0x306c
#define QCH_CON_USI14_USI_QCH				0x3070
#define QCH_CON_USI1_USI_QCH				0x3074
#define QCH_CON_USI2_USI_QCH				0x3078
#define QCH_CON_USI3_USI_QCH				0x307c
#define QCH_CON_USI4_USI_QCH				0x3080
#define QCH_CON_USI5_USI_QCH				0x3084
#define QCH_CON_USI6_USI_QCH				0x3088

static const unsigned long peric0_clk_regs[] __initconst = {
	CLK_CON_DIV_DIV_CLK_PERIC0_I3C,
	CLK_CON_DIV_DIV_CLK_PERIC0_NOCP_LH,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI0_UART,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI14_USI,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI1_USI,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI2_USI,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI3_USI,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI4_USI,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI5_USI,
	CLK_CON_DIV_DIV_CLK_PERIC0_USI6_USI,
	PLL_CON0_MUX_CLKCMU_PERIC0_NOC_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_I3C_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI0_UART_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI14_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI1_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI2_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI3_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI4_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI5_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC0_USI6_USI_USER,
	DMYQCH_CON_I3C1_QCH_SCLK,
	DMYQCH_CON_I3C2_QCH_SCLK,
	DMYQCH_CON_I3C3_QCH_SCLK,
	DMYQCH_CON_I3C4_QCH_SCLK,
	DMYQCH_CON_I3C5_QCH_SCLK,
	DMYQCH_CON_I3C6_QCH_SCLK,
	QCH_CON_D_TZPC_PERIC0_QCH,
	QCH_CON_GPC_PERIC0_QCH,
	QCH_CON_GPIO_PERIC0_QCH,
	QCH_CON_I3C1_QCH_PCLK,
	QCH_CON_I3C2_QCH_PCLK,
	QCH_CON_I3C3_QCH_PCLK,
	QCH_CON_I3C4_QCH_PCLK,
	QCH_CON_I3C5_QCH_PCLK,
	QCH_CON_I3C6_QCH_PCLK,
	QCH_CON_LH_AXI_MI_P_PERIC0_CU_QCH,
	QCH_CON_LH_AXI_SI_P_PERIC0_CU_QCH,
	QCH_CON_PERIC0_CMU_PERIC0_QCH,
	QCH_CON_SLH_AXI_MI_P_PERIC0_QCH,
	QCH_CON_SYSREG_PERIC0_QCH,
	QCH_CON_USI0_UART_QCH,
	QCH_CON_USI14_USI_QCH,
	QCH_CON_USI1_USI_QCH,
	QCH_CON_USI2_USI_QCH,
	QCH_CON_USI3_USI_QCH,
	QCH_CON_USI4_USI_QCH,
	QCH_CON_USI5_USI_QCH,
	QCH_CON_USI6_USI_QCH,
	CLKOUT_CON_BLK_PERIC0_CMU_PERIC0_CLKOUT0,
	PERIC0_CMU_PERIC0_CONTROLLER_OPTION,
};

PNAME(mout_peric0_noc_user_p)		= { PERIC0_OSCCLK, PERIC0_BUS };
PNAME(mout_peric0_ip_user_p)		= { PERIC0_OSCCLK, PERIC0_IP };

static const struct samsung_mux_clock peric0_mux_clks[] __initconst = {
	MUX(CLK_MOUT_PERIC0_NOC_USER, "mout_peric0_noc_user",
	    mout_peric0_noc_user_p, PLL_CON0_MUX_CLKCMU_PERIC0_NOC_USER, 4, 1),
	MUX(CLK_MOUT_PERIC0_I3C_USER, "mout_peric0_i3c_user",
	    mout_peric0_ip_user_p, PLL_CON0_MUX_CLKCMU_PERIC0_I3C_USER, 4, 1),
	MUX(CLK_MOUT_PERIC0_USI0_UART_USER, "mout_peric0_usi0_uart_user",
	    mout_peric0_ip_user_p,
	    PLL_CON0_MUX_CLKCMU_PERIC0_USI0_UART_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC0_USI14_USI_USER, "mout_peric0_usi14_usi_user",
	     mout_peric0_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC0_USI14_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC0_USI1_USI_USER, "mout_peric0_usi1_usi_user",
	     mout_peric0_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC0_USI1_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC0_USI2_USI_USER, "mout_peric0_usi2_usi_user",
	     mout_peric0_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC0_USI2_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC0_USI3_USI_USER, "mout_peric0_usi3_usi_user",
	     mout_peric0_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC0_USI3_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC0_USI4_USI_USER, "mout_peric0_usi4_usi_user",
	     mout_peric0_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC0_USI4_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC0_USI5_USI_USER, "mout_peric0_usi5_usi_user",
	     mout_peric0_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC0_USI5_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC0_USI6_USI_USER, "mout_peric0_usi6_usi_user",
	     mout_peric0_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC0_USI6_USI_USER, 4, 1),
};

static const struct samsung_div_clock peric0_div_clks[] __initconst = {
	DIV(CLK_DOUT_PERIC0_I3C, "dout_peric0_i3c", "mout_peric0_i3c_user",
	    CLK_CON_DIV_DIV_CLK_PERIC0_I3C, 0, 4),
	DIV(CLK_DOUT_PERIC0_NOCP_LH, "dout_peric0_nocp_lh",
	    "mout_peric0_noc_user", CLK_CON_DIV_DIV_CLK_PERIC0_NOCP_LH, 0, 3),
	DIV(CLK_DOUT_PERIC0_USI0_UART, "dout_peric0_usi0_uart",
	    "mout_peric0_usi0_uart_user", CLK_CON_DIV_DIV_CLK_PERIC0_USI0_UART,
	    0, 4),
	DIV_F(CLK_DOUT_PERIC0_USI14_USI, "dout_peric0_usi14_usi",
	      "mout_peric0_usi14_usi_user",
	      CLK_CON_DIV_DIV_CLK_PERIC0_USI14_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC0_USI1_USI, "dout_peric0_usi1_usi",
	      "mout_peric0_usi1_usi_user", CLK_CON_DIV_DIV_CLK_PERIC0_USI1_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC0_USI2_USI, "dout_peric0_usi2_usi",
	      "mout_peric0_usi2_usi_user", CLK_CON_DIV_DIV_CLK_PERIC0_USI2_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC0_USI3_USI, "dout_peric0_usi3_usi",
	      "mout_peric0_usi3_usi_user", CLK_CON_DIV_DIV_CLK_PERIC0_USI3_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC0_USI4_USI, "dout_peric0_usi4_usi",
	      "mout_peric0_usi4_usi_user", CLK_CON_DIV_DIV_CLK_PERIC0_USI4_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC0_USI5_USI, "dout_peric0_usi5_usi",
	      "mout_peric0_usi5_usi_user", CLK_CON_DIV_DIV_CLK_PERIC0_USI5_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC0_USI6_USI, "dout_peric0_usi6_usi",
	      "mout_peric0_usi6_usi_user", CLK_CON_DIV_DIV_CLK_PERIC0_USI6_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
};

static const struct samsung_gate_clock peric0_gate_clks[] __initconst = {
	GATE(CLK_GOUT_PERIC0_I3C1_I_PCLK, "gout_peric0_i3c1_i_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C1_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C1_I_SCLK, "gout_peric0_i3c1_i_sclk",
	     "dout_peric0_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C1_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C2_I_PCLK, "gout_peric0_i3c2_i_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C2_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C2_I_SCLK, "gout_peric0_i3c2_i_sclk",
	     "dout_peric0_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C2_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C3_I_PCLK, "gout_peric0_i3c3_i_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C3_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C3_I_SCLK, "gout_peric0_i3c3_i_sclk",
	     "dout_peric0_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C3_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C4_I_PCLK, "gout_peric0_i3c4_i_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C4_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C4_I_SCLK, "gout_peric0_i3c4_i_sclk",
	     "dout_peric0_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C4_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C5_I_PCLK, "gout_peric0_i3c5_i_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C5_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C5_I_SCLK, "gout_peric0_i3c5_i_sclk",
	     "dout_peric0_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C5_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C6_I_PCLK, "gout_peric0_i3c6_i_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C6_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_I3C6_I_SCLK, "gout_peric0_i3c6_i_sclk",
	     "dout_peric0_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_I3C6_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_LH_AXI_SI_P_PERIC0_CU_I_CLK,
	     "gout_peric0_lh_axi_si_p_peric0_cu_i_clk", "dout_peric0_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_LH_AXI_SI_P_PERIC0_CU_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC0_PERIC0_CMU_PERIC0_PCLK,
	     "gout_peric0_peric0_cmu_peric0_pclk", "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_PERIC0_CMU_PERIC0_IPCLKPORT_PCLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_OSCCLK_CLK,
	     "gout_peric0_clk_peric0_oscclk_clk", PERIC0_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_SR_CLK_PERIC0_NOCP_CLK,
	     "gout_peric0_sr_clk_peric0_nocp_clk", "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_RSTNSYNC_SR_CLK_PERIC0_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_SR_CLK_PERIC0_NOCP_LH_CLK,
	     "gout_peric0_sr_clk_peric0_nocp_lh_clk", "dout_peric0_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_RSTNSYNC_SR_CLK_PERIC0_NOCP_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_SLH_AXI_MI_P_PERIC0_I_CLK,
	     "gout_peric0_slh_axi_mi_p_peric0_i_clk", "dout_peric0_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_SLH_AXI_MI_P_PERIC0_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC0_USI0_UART_IPCLK, "gout_peric0_usi0_uart_ipclk",
	     "dout_peric0_usi0_uart",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI0_UART_IPCLKPORT_IPCLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC0_USI0_UART_PCLK, "gout_peric0_usi0_uart_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI0_UART_IPCLKPORT_PCLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC0_USI14_USI_IPCLK, "gout_peric0_usi14_usi_ipclk",
	     "dout_peric0_usi14_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI14_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC0_USI14_USI_PCLK, "gout_peric0_usi14_usi_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI14_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_USI1_USI_IPCLK, "gout_peric0_usi1_usi_ipclk",
	     "dout_peric0_usi1_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI1_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC0_USI1_USI_PCLK, "gout_peric0_usi1_usi_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI1_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_USI2_USI_IPCLK, "gout_peric0_usi2_usi_ipclk",
	     "dout_peric0_usi2_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI2_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC0_USI2_USI_PCLK, "gout_peric0_usi2_usi_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI2_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_USI3_USI_IPCLK, "gout_peric0_usi3_usi_ipclk",
	     "dout_peric0_usi3_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI3_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC0_USI3_USI_PCLK, "gout_peric0_usi3_usi_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI3_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_USI4_USI_IPCLK, "gout_peric0_usi4_usi_ipclk",
	     "dout_peric0_usi4_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI4_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC0_USI4_USI_PCLK, "gout_peric0_usi4_usi_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI4_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_USI5_USI_IPCLK, "gout_peric0_usi5_usi_ipclk",
	     "dout_peric0_usi5_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI5_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC0_USI5_USI_PCLK, "gout_peric0_usi5_usi_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI5_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_USI6_USI_IPCLK, "gout_peric0_usi6_usi_ipclk",
	     "dout_peric0_usi6_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI6_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC0_USI6_USI_PCLK, "gout_peric0_usi6_usi_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC0_UID_USI6_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_D_TZPC_PERIC0_PCLK,
	     "gout_peric0_d_tzpc_peric0_pclk", "mout_peric0_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_D_TZPC_PERIC0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_GPC_PERIC0_PCLK, "gout_peric0_gpc_peric0_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_GPC_PERIC0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_GPIO_PERIC0_PCLK, "gout_peric0_gpio_peric0_pclk",
	     "mout_peric0_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_GPIO_PERIC0_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_PERIC0_LH_AXI_MI_P_PERIC0_CU_I_CLK,
	     "gout_peric0_lh_axi_mi_p_peric0_cu_i_clk", "mout_peric0_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_LH_AXI_MI_P_PERIC0_CU_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_I3C_CLK,
	     "gout_peric0_clk_peric0_i3c_clk", "dout_peric0_i3c",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_I3C_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_NOCP_CLK,
	     "gout_peric0_clk_peric0_nocp_clk", "mout_peric0_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI0_UART_CLK,
	     "gout_peric0_clk_peric0_usi0_uart_clk", "dout_peric0_usi0_uart",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI0_UART_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI14_USI_CLK,
	     "gout_peric0_clk_peric0_usi14_usi_clk", "dout_peric0_usi14_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI14_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI1_USI_CLK,
	     "gout_peric0_clk_peric0_usi1_usi_clk", "dout_peric0_usi1_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI1_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI2_USI_CLK,
	     "gout_peric0_clk_peric0_usi2_usi_clk", "dout_peric0_usi2_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI2_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI3_USI_CLK,
	     "gout_peric0_clk_peric0_usi3_usi_clk", "dout_peric0_usi3_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI3_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI4_USI_CLK,
	     "gout_peric0_clk_peric0_usi4_usi_clk", "dout_peric0_usi4_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI4_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI5_USI_CLK,
	     "gout_peric0_clk_peric0_usi5_usi_clk", "dout_peric0_usi5_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI5_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_CLK_PERIC0_USI6_USI_CLK,
	     "gout_peric0_clk_peric0_usi6_usi_clk", "dout_peric0_usi6_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_RSTNSYNC_CLK_PERIC0_USI6_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC0_SYSREG_PERIC0_PCLK,
	     "gout_peric0_sysreg_peric0_pclk", "mout_peric0_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC0_UID_SYSREG_PERIC0_IPCLKPORT_PCLK,
	     21, 0, 0),
};

static const struct gs301_cmu_input peric0_inputs[] __initconst = {
	{ PERIC0_OSCCLK, "oscclk" },
	{ PERIC0_BUS, "bus" },
	{ PERIC0_IP, "ip" },
};

static const struct gs301_cmu_data peric0_cmu_data __initconst = {
	.cmu = {
		.mux_clks		= peric0_mux_clks,
		.nr_mux_clks		= ARRAY_SIZE(peric0_mux_clks),
		.div_clks		= peric0_div_clks,
		.nr_div_clks		= ARRAY_SIZE(peric0_div_clks),
		.gate_clks		= peric0_gate_clks,
		.nr_gate_clks		= ARRAY_SIZE(peric0_gate_clks),
		.nr_clk_ids		= CLKS_NR_PERIC0,
		.clk_regs		= peric0_clk_regs,
		.nr_clk_regs		= ARRAY_SIZE(peric0_clk_regs),
		.sysreg_clk_regs	= drcg_sysreg,
		.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_sysreg),
		.clk_name		= "bus",
		.auto_clock_gate	= true,
		.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
		.option_offset		= PERIC0_CMU_PERIC0_CONTROLLER_OPTION,
		.drcg_offset		= GS301_DRCG_EN_OFFSET,
	},
	.inputs		= peric0_inputs,
	.nr_inputs	= ARRAY_SIZE(peric0_inputs),
};

/* Register offset definitions for CMU_PERIC1 (0x10c00000) */
#define PLL_CON0_MUX_CLKCMU_PERIC1_I3C_USER		0x0600
#define PLL_CON0_MUX_CLKCMU_PERIC1_NOC_USER		0x0610
#define PLL_CON0_MUX_CLKCMU_PERIC1_USI0_USI_USER	0x0620
#define PLL_CON0_MUX_CLKCMU_PERIC1_USI10_USI_USER	0x0630
#define PLL_CON0_MUX_CLKCMU_PERIC1_USI11_USI_USER	0x0640
#define PLL_CON0_MUX_CLKCMU_PERIC1_USI12_USI_USER	0x0650
#define PLL_CON0_MUX_CLKCMU_PERIC1_USI13_USI_USER	0x0660
#define PLL_CON0_MUX_CLKCMU_PERIC1_USI15_USI_USER	0x0670
#define PLL_CON0_MUX_CLKCMU_PERIC1_USI9_USI_USER	0x0690
#define PERIC1_CMU_PERIC1_CONTROLLER_OPTION		0x0800
#define CLKOUT_CON_BLK_PERIC1_CMU_PERIC1_CLKOUT0	0x0810
#define CLK_CON_DIV_DIV_CLK_PERIC1_I3C			0x1800
#define CLK_CON_DIV_DIV_CLK_PERIC1_NOCP_LH		0x1804
#define CLK_CON_DIV_DIV_CLK_PERIC1_USI0_USI		0x1808
#define CLK_CON_DIV_DIV_CLK_PERIC1_USI10_USI		0x180c
#define CLK_CON_DIV_DIV_CLK_PERIC1_USI11_USI		0x1810
#define CLK_CON_DIV_DIV_CLK_PERIC1_USI12_USI		0x1814
#define CLK_CON_DIV_DIV_CLK_PERIC1_USI13_USI		0x1818
#define CLK_CON_DIV_DIV_CLK_PERIC1_USI15_USI		0x181c
#define CLK_CON_DIV_DIV_CLK_PERIC1_USI9_USI		0x1824
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_I3C0_IPCLKPORT_I_PCLK	0x2004
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_I3C0_IPCLKPORT_I_SCLK	0x2008
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_LH_AXI_SI_P_PERIC1_CU_IPCLKPORT_I_CLK	0x200c
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_PERIC1_CMU_PERIC1_IPCLKPORT_PCLK	0x2010
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_PWM_IPCLKPORT_I_PCLK_S0	0x2014
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_I3C_IPCLKPORT_CLK	0x2018
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_OSCCLK_IPCLKPORT_CLK	0x2020
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI15_USI_IPCLKPORT_CLK	0x2024
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_SR_CLK_PERIC1_NOCP_IPCLKPORT_CLK	0x202c
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_SR_CLK_PERIC1_NOCP_LH_IPCLKPORT_CLK	0x2030
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_SLH_AXI_MI_P_PERIC1_IPCLKPORT_I_CLK	0x2034
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI0_USI_IPCLKPORT_IPCLK	0x2038
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI0_USI_IPCLKPORT_PCLK	0x203c
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI10_USI_IPCLKPORT_IPCLK	0x2040
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI10_USI_IPCLKPORT_PCLK	0x2044
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI11_USI_IPCLKPORT_IPCLK	0x2048
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI11_USI_IPCLKPORT_PCLK	0x204c
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI12_USI_IPCLKPORT_IPCLK	0x2050
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI12_USI_IPCLKPORT_PCLK	0x2054
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI13_USI_IPCLKPORT_IPCLK	0x2058
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI13_USI_IPCLKPORT_PCLK	0x205c
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI15_USI_IPCLKPORT_IPCLK	0x2060
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI15_USI_IPCLKPORT_PCLK	0x2064
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI9_USI_IPCLKPORT_IPCLK	0x2070
#define CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI9_USI_IPCLKPORT_PCLK	0x2074
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_D_TZPC_PERIC1_IPCLKPORT_PCLK	0x2078
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_GPC_PERIC1_IPCLKPORT_PCLK	0x207c
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_GPIO_PERIC1_IPCLKPORT_PCLK	0x2080
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_LH_AXI_MI_P_PERIC1_CU_IPCLKPORT_I_CLK	0x2084
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_NOCP_IPCLKPORT_CLK	0x2088
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI0_USI_IPCLKPORT_CLK	0x208c
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI10_USI_IPCLKPORT_CLK	0x2090
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI11_USI_IPCLKPORT_CLK	0x2094
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI12_USI_IPCLKPORT_CLK	0x2098
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI13_USI_IPCLKPORT_CLK	0x209c
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI9_USI_IPCLKPORT_CLK	0x20a0
#define CLK_CON_GAT_GOUT_BLK_PERIC1_UID_SYSREG_PERIC1_IPCLKPORT_PCLK	0x20a4
#define DMYQCH_CON_I3C0_QCH_SCLK			0x3000
#define QCH_CON_D_TZPC_PERIC1_QCH			0x3010
#define QCH_CON_GPC_PERIC1_QCH				0x3014
#define QCH_CON_GPIO_PERIC1_QCH				0x3018
#define QCH_CON_I3C0_QCH_PCLK				0x301c
#define QCH_CON_LH_AXI_MI_P_PERIC1_CU_QCH		0x3020
#define QCH_CON_LH_AXI_SI_P_PERIC1_CU_QCH		0x3024
#define QCH_CON_PERIC1_CMU_PERIC1_QCH			0x3028
#define QCH_CON_PWM_QCH					0x302c
#define QCH_CON_SLH_AXI_MI_P_PERIC1_QCH			0x3030
#define QCH_CON_SYSREG_PERIC1_QCH			0x3034
#define QCH_CON_USI0_USI_QCH				0x3038
#define QCH_CON_USI10_USI_QCH				0x303c
#define QCH_CON_USI11_USI_QCH				0x3040
#define QCH_CON_USI12_USI_QCH				0x3044
#define QCH_CON_USI13_USI_QCH				0x3048
#define QCH_CON_USI15_USI_QCH				0x304c
#define QCH_CON_USI9_USI_QCH				0x3054

static const unsigned long peric1_clk_regs[] __initconst = {
	CLK_CON_DIV_DIV_CLK_PERIC1_I3C,
	CLK_CON_DIV_DIV_CLK_PERIC1_NOCP_LH,
	CLK_CON_DIV_DIV_CLK_PERIC1_USI0_USI,
	CLK_CON_DIV_DIV_CLK_PERIC1_USI10_USI,
	CLK_CON_DIV_DIV_CLK_PERIC1_USI11_USI,
	CLK_CON_DIV_DIV_CLK_PERIC1_USI12_USI,
	CLK_CON_DIV_DIV_CLK_PERIC1_USI13_USI,
	CLK_CON_DIV_DIV_CLK_PERIC1_USI15_USI,
	CLK_CON_DIV_DIV_CLK_PERIC1_USI9_USI,
	PLL_CON0_MUX_CLKCMU_PERIC1_I3C_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_NOC_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_USI0_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_USI10_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_USI11_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_USI12_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_USI13_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_USI15_USI_USER,
	PLL_CON0_MUX_CLKCMU_PERIC1_USI9_USI_USER,
	DMYQCH_CON_I3C0_QCH_SCLK,
	QCH_CON_D_TZPC_PERIC1_QCH,
	QCH_CON_GPC_PERIC1_QCH,
	QCH_CON_GPIO_PERIC1_QCH,
	QCH_CON_I3C0_QCH_PCLK,
	QCH_CON_LH_AXI_MI_P_PERIC1_CU_QCH,
	QCH_CON_LH_AXI_SI_P_PERIC1_CU_QCH,
	QCH_CON_PERIC1_CMU_PERIC1_QCH,
	QCH_CON_PWM_QCH,
	QCH_CON_SLH_AXI_MI_P_PERIC1_QCH,
	QCH_CON_SYSREG_PERIC1_QCH,
	QCH_CON_USI0_USI_QCH,
	QCH_CON_USI10_USI_QCH,
	QCH_CON_USI11_USI_QCH,
	QCH_CON_USI12_USI_QCH,
	QCH_CON_USI13_USI_QCH,
	QCH_CON_USI15_USI_QCH,
	QCH_CON_USI9_USI_QCH,
	CLKOUT_CON_BLK_PERIC1_CMU_PERIC1_CLKOUT0,
	PERIC1_CMU_PERIC1_CONTROLLER_OPTION,
};

PNAME(mout_peric1_ip_user_p)		= { PERIC1_OSCCLK, PERIC1_IP };
PNAME(mout_peric1_noc_user_p)		= { PERIC1_OSCCLK, PERIC1_BUS };

static const struct samsung_mux_clock peric1_mux_clks[] __initconst = {
	MUX(CLK_MOUT_PERIC1_I3C_USER, "mout_peric1_i3c_user",
	    mout_peric1_ip_user_p, PLL_CON0_MUX_CLKCMU_PERIC1_I3C_USER, 4, 1),
	MUX(CLK_MOUT_PERIC1_NOC_USER, "mout_peric1_noc_user",
	    mout_peric1_noc_user_p, PLL_CON0_MUX_CLKCMU_PERIC1_NOC_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC1_USI0_USI_USER, "mout_peric1_usi0_usi_user",
	     mout_peric1_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC1_USI0_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC1_USI10_USI_USER, "mout_peric1_usi10_usi_user",
	     mout_peric1_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC1_USI10_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC1_USI11_USI_USER, "mout_peric1_usi11_usi_user",
	     mout_peric1_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC1_USI11_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC1_USI12_USI_USER, "mout_peric1_usi12_usi_user",
	     mout_peric1_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC1_USI12_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC1_USI13_USI_USER, "mout_peric1_usi13_usi_user",
	     mout_peric1_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC1_USI13_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC1_USI15_USI_USER, "mout_peric1_usi15_usi_user",
	     mout_peric1_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC1_USI15_USI_USER, 4, 1),
	nMUX(CLK_MOUT_PERIC1_USI9_USI_USER, "mout_peric1_usi9_usi_user",
	     mout_peric1_ip_user_p,
	     PLL_CON0_MUX_CLKCMU_PERIC1_USI9_USI_USER, 4, 1),
};

static const struct samsung_div_clock peric1_div_clks[] __initconst = {
	DIV(CLK_DOUT_PERIC1_I3C, "dout_peric1_i3c", "mout_peric1_i3c_user",
	    CLK_CON_DIV_DIV_CLK_PERIC1_I3C, 0, 4),
	DIV(CLK_DOUT_PERIC1_NOCP_LH, "dout_peric1_nocp_lh",
	    "mout_peric1_noc_user", CLK_CON_DIV_DIV_CLK_PERIC1_NOCP_LH, 0, 3),
	DIV_F(CLK_DOUT_PERIC1_USI0_USI, "dout_peric1_usi0_usi",
	      "mout_peric1_usi0_usi_user", CLK_CON_DIV_DIV_CLK_PERIC1_USI0_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC1_USI10_USI, "dout_peric1_usi10_usi",
	      "mout_peric1_usi10_usi_user",
	      CLK_CON_DIV_DIV_CLK_PERIC1_USI10_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC1_USI11_USI, "dout_peric1_usi11_usi",
	      "mout_peric1_usi11_usi_user",
	      CLK_CON_DIV_DIV_CLK_PERIC1_USI11_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC1_USI12_USI, "dout_peric1_usi12_usi",
	      "mout_peric1_usi12_usi_user",
	      CLK_CON_DIV_DIV_CLK_PERIC1_USI12_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC1_USI13_USI, "dout_peric1_usi13_usi",
	      "mout_peric1_usi13_usi_user",
	      CLK_CON_DIV_DIV_CLK_PERIC1_USI13_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC1_USI15_USI, "dout_peric1_usi15_usi",
	      "mout_peric1_usi15_usi_user",
	      CLK_CON_DIV_DIV_CLK_PERIC1_USI15_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
	DIV_F(CLK_DOUT_PERIC1_USI9_USI, "dout_peric1_usi9_usi",
	      "mout_peric1_usi9_usi_user", CLK_CON_DIV_DIV_CLK_PERIC1_USI9_USI,
	      0, 4, CLK_SET_RATE_PARENT, 0),
};

static const struct samsung_gate_clock peric1_gate_clks[] __initconst = {
	GATE(CLK_GOUT_PERIC1_I3C0_I_PCLK, "gout_peric1_i3c0_i_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_I3C0_IPCLKPORT_I_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_I3C0_I_SCLK, "gout_peric1_i3c0_i_sclk",
	     "dout_peric1_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_I3C0_IPCLKPORT_I_SCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_LH_AXI_SI_P_PERIC1_CU_I_CLK,
	     "gout_peric1_lh_axi_si_p_peric1_cu_i_clk", "dout_peric1_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_LH_AXI_SI_P_PERIC1_CU_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC1_PERIC1_CMU_PERIC1_PCLK,
	     "gout_peric1_peric1_cmu_peric1_pclk", "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_PERIC1_CMU_PERIC1_IPCLKPORT_PCLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC1_PWM_I_PCLK_S0, "gout_peric1_pwm_i_pclk_s0",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_PWM_IPCLKPORT_I_PCLK_S0,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_I3C_CLK,
	     "gout_peric1_clk_peric1_i3c_clk", "dout_peric1_i3c",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_I3C_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_OSCCLK_CLK,
	     "gout_peric1_clk_peric1_oscclk_clk", PERIC1_OSCCLK,
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_USI15_USI_CLK,
	     "gout_peric1_clk_peric1_usi15_usi_clk", "dout_peric1_usi15_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI15_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_SR_CLK_PERIC1_NOCP_CLK,
	     "gout_peric1_sr_clk_peric1_nocp_clk", "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_SR_CLK_PERIC1_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_SR_CLK_PERIC1_NOCP_LH_CLK,
	     "gout_peric1_sr_clk_peric1_nocp_lh_clk", "dout_peric1_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_RSTNSYNC_SR_CLK_PERIC1_NOCP_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_SLH_AXI_MI_P_PERIC1_I_CLK,
	     "gout_peric1_slh_axi_mi_p_peric1_i_clk", "dout_peric1_nocp_lh",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_SLH_AXI_MI_P_PERIC1_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC1_USI0_USI_IPCLK, "gout_peric1_usi0_usi_ipclk",
	     "dout_peric1_usi0_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI0_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC1_USI0_USI_PCLK, "gout_peric1_usi0_usi_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI0_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_USI10_USI_IPCLK, "gout_peric1_usi10_usi_ipclk",
	     "dout_peric1_usi10_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI10_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC1_USI10_USI_PCLK, "gout_peric1_usi10_usi_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI10_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_USI11_USI_IPCLK, "gout_peric1_usi11_usi_ipclk",
	     "dout_peric1_usi11_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI11_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC1_USI11_USI_PCLK, "gout_peric1_usi11_usi_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI11_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_USI12_USI_IPCLK, "gout_peric1_usi12_usi_ipclk",
	     "dout_peric1_usi12_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI12_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC1_USI12_USI_PCLK, "gout_peric1_usi12_usi_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI12_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_USI13_USI_IPCLK, "gout_peric1_usi13_usi_ipclk",
	     "dout_peric1_usi13_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI13_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC1_USI13_USI_PCLK, "gout_peric1_usi13_usi_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI13_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_USI15_USI_IPCLK, "gout_peric1_usi15_usi_ipclk",
	     "dout_peric1_usi15_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI15_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC1_USI15_USI_PCLK, "gout_peric1_usi15_usi_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI15_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_USI9_USI_IPCLK, "gout_peric1_usi9_usi_ipclk",
	     "dout_peric1_usi9_usi",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI9_USI_IPCLKPORT_IPCLK,
	     21, CLK_SET_RATE_PARENT, 0),
	GATE(CLK_GOUT_PERIC1_USI9_USI_PCLK, "gout_peric1_usi9_usi_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_CLK_BLK_PERIC1_UID_USI9_USI_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_D_TZPC_PERIC1_PCLK,
	     "gout_peric1_d_tzpc_peric1_pclk", "mout_peric1_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_D_TZPC_PERIC1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_GPC_PERIC1_PCLK, "gout_peric1_gpc_peric1_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_GPC_PERIC1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_GPIO_PERIC1_PCLK, "gout_peric1_gpio_peric1_pclk",
	     "mout_peric1_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_GPIO_PERIC1_IPCLKPORT_PCLK,
	     21, CLK_IGNORE_UNUSED, 0),
	GATE(CLK_GOUT_PERIC1_LH_AXI_MI_P_PERIC1_CU_I_CLK,
	     "gout_peric1_lh_axi_mi_p_peric1_cu_i_clk", "mout_peric1_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_LH_AXI_MI_P_PERIC1_CU_IPCLKPORT_I_CLK,
	     21, CLK_IS_CRITICAL, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_NOCP_CLK,
	     "gout_peric1_clk_peric1_nocp_clk", "mout_peric1_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_USI0_USI_CLK,
	     "gout_peric1_clk_peric1_usi0_usi_clk", "dout_peric1_usi0_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI0_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_USI10_USI_CLK,
	     "gout_peric1_clk_peric1_usi10_usi_clk", "dout_peric1_usi10_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI10_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_USI11_USI_CLK,
	     "gout_peric1_clk_peric1_usi11_usi_clk", "dout_peric1_usi11_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI11_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_USI12_USI_CLK,
	     "gout_peric1_clk_peric1_usi12_usi_clk", "dout_peric1_usi12_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI12_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_USI13_USI_CLK,
	     "gout_peric1_clk_peric1_usi13_usi_clk", "dout_peric1_usi13_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI13_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_CLK_PERIC1_USI9_USI_CLK,
	     "gout_peric1_clk_peric1_usi9_usi_clk", "dout_peric1_usi9_usi",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_RSTNSYNC_CLK_PERIC1_USI9_USI_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_PERIC1_SYSREG_PERIC1_PCLK,
	     "gout_peric1_sysreg_peric1_pclk", "mout_peric1_noc_user",
	     CLK_CON_GAT_GOUT_BLK_PERIC1_UID_SYSREG_PERIC1_IPCLKPORT_PCLK,
	     21, 0, 0),
};

static const struct gs301_cmu_input peric1_inputs[] __initconst = {
	{ PERIC1_OSCCLK, "oscclk" },
	{ PERIC1_BUS, "bus" },
	{ PERIC1_IP, "ip" },
};

static const struct gs301_cmu_data peric1_cmu_data __initconst = {
	.cmu = {
		.mux_clks		= peric1_mux_clks,
		.nr_mux_clks		= ARRAY_SIZE(peric1_mux_clks),
		.div_clks		= peric1_div_clks,
		.nr_div_clks		= ARRAY_SIZE(peric1_div_clks),
		.gate_clks		= peric1_gate_clks,
		.nr_gate_clks		= ARRAY_SIZE(peric1_gate_clks),
		.nr_clk_ids		= CLKS_NR_PERIC1,
		.clk_regs		= peric1_clk_regs,
		.nr_clk_regs		= ARRAY_SIZE(peric1_clk_regs),
		.sysreg_clk_regs	= drcg_sysreg,
		.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_sysreg),
		.clk_name		= "bus",
		.auto_clock_gate	= true,
		.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
		.option_offset		= PERIC1_CMU_PERIC1_CONTROLLER_OPTION,
		.drcg_offset		= GS301_DRCG_EN_OFFSET,
	},
	.inputs		= peric1_inputs,
	.nr_inputs	= ARRAY_SIZE(peric1_inputs),
};

/* ---- CMU_DPU ------------------------------------------------------------- */

/* Register Offset definitions for CMU_DPUB (0x19400000) */
#define PLL_CON0_MUX_CLKCMU_DPUB_DSIM_USER						0x0600
#define PLL_CON0_MUX_CLKCMU_DPUB_NOC_USER						0x0610
#define DPUB_CMU_DPUB_CONTROLLER_OPTION							0x0800
#define CLK_CON_DIV_DIV_CLK_DPUB_NOCP							0x1800
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_BLK_DPUB_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK		0x2000
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_CMU_DPUB_IPCLKPORT_PCLK			0x2004
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_ALVCLK_DSIM0			0x2008
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_ALVCLK_DSIM1			0x200c
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_OSCCLK_DSIM0			0x2010
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_OSCCLK_DSIM1			0x2014
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_RSTNSYNC_SR_CLK_DPUB_NOCD_IPCLKPORT_CLK		0x2018
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_RSTNSYNC_SR_CLK_DPUB_NOCP_IPCLKPORT_CLK		0x201c
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_RSTNSYNC_SR_CLK_DPUB_OSCCLK_IPCLKPORT_CLK		0x2020
#define CLK_CON_GAT_CLK_BLK_DPUB_UID_SLH_AXI_MI_P_DPUB_IPCLKPORT_I_CLK			0x2024
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_AD_APB_DECON_MAIN_IPCLKPORT_PCLKM			0x2028
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_DPUB_IPCLKPORT_ACLK_DECON				0x202c
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_D_TZPC_DPUB_IPCLKPORT_PCLK			0x2030
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_GPC_DPUB_IPCLKPORT_PCLK				0x2034
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_RSTNSYNC_CLK_DPUB_NOCD_IPCLKPORT_CLK		0x2038
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_RSTNSYNC_CLK_DPUB_NOCP_IPCLKPORT_CLK		0x203c
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_RSTNSYNC_CLK_DPUB_OSCCLK_IPCLKPORT_CLK		0x2040
#define CLK_CON_GAT_GOUT_BLK_DPUB_UID_SYSREG_DPUB_IPCLKPORT_PCLK			0x2044
#define QCH_CON_DPUB_CMU_DPUB_QCH							0x3060
#define QCH_CON_DPUB_QCH								0x3064
#define QCH_CON_DPUB_QCH_ALV_DSIM0							0x3068
#define QCH_CON_DPUB_QCH_ALV_DSIM1							0x306c
#define QCH_CON_DPUB_QCH_OSC_DSIM0							0x3070
#define QCH_CON_DPUB_QCH_OSC_DSIM1							0x3074
#define QCH_CON_D_TZPC_DPUB_QCH								0x3078
#define QCH_CON_GPC_DPUB_QCH								0x307c
#define QCH_CON_SLH_AXI_MI_P_DPUB_QCH							0x30ec
#define QCH_CON_SYSREG_DPUB_QCH								0x30f0

/*
 * Saved and restored across a DPU power cycle. Generated, in the vendor's own
 * order, from the GS301 PMU-calibration table
 * google-modules/soc/gs/drivers/soc/google/cal-if/zuma/flexpmu_cal_local_zuma.h:
 * every PMUCAL_SAVE_RESTORE row of DPU_save[] based at this CMU. Those rows
 * are the sequence the firmware itself runs, so the offsets are the hardware's
 * and not a transcription of a register dump. No CLK_CON_GAT_* is in here: the
 * gates are hardware-controlled (auto_clock_gate), and the vendor does not save
 * them either. The domain's sysreg DRCG/MEMCLK pair is carried separately by
 * sysreg_clk_regs.
 */
static const unsigned long dpub_clk_regs[] __initconst = {
	CLK_CON_DIV_DIV_CLK_DPUB_NOCP,
	PLL_CON0_MUX_CLKCMU_DPUB_DSIM_USER,
	PLL_CON0_MUX_CLKCMU_DPUB_NOC_USER,
	QCH_CON_DPUB_CMU_DPUB_QCH,
	QCH_CON_DPUB_QCH,
	QCH_CON_DPUB_QCH_ALV_DSIM0,
	QCH_CON_DPUB_QCH_ALV_DSIM1,
	QCH_CON_DPUB_QCH_OSC_DSIM0,
	QCH_CON_DPUB_QCH_OSC_DSIM1,
	QCH_CON_D_TZPC_DPUB_QCH,
	QCH_CON_GPC_DPUB_QCH,
	QCH_CON_SLH_AXI_MI_P_DPUB_QCH,
	QCH_CON_SYSREG_DPUB_QCH,
	DPUB_CMU_DPUB_CONTROLLER_OPTION,
};

/* List of parent clocks for Muxes in CMU_DPUB */
PNAME(mout_dpub_dsim_user_p)		= { "oscclk", "dout_cmu_dpub_dsim" };
PNAME(mout_dpub_noc_user_p)		= { "oscclk", "dout_cmu_dpub_noc" };

static const struct samsung_mux_clock dpub_mux_clks[] __initconst = {
	MUX(CLK_MOUT_DPUB_DSIM_USER, "mout_dpub_dsim_user",
	    mout_dpub_dsim_user_p, PLL_CON0_MUX_CLKCMU_DPUB_DSIM_USER, 4, 1),
	MUX(CLK_MOUT_DPUB_NOC_USER, "mout_dpub_noc_user", mout_dpub_noc_user_p,
	    PLL_CON0_MUX_CLKCMU_DPUB_NOC_USER, 4, 1),
};

static const struct samsung_div_clock dpub_div_clks[] __initconst = {
	DIV(CLK_DOUT_DPUB_NOCP, "dout_dpub_nocp", "mout_dpub_noc_user",
	    CLK_CON_DIV_DIV_CLK_DPUB_NOCP, 0, 3),
};

static const struct samsung_gate_clock dpub_gate_clks[] __initconst = {
	GATE(CLK_GOUT_DPUB_BLK_DPUB_FRC_OTP_DESERIAL_I_CLK,
	     "gout_dpub_blk_dpub_frc_otp_deserial_i_clk", "oscclk",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_BLK_DPUB_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_DPUB_CMU_DPUB_PCLK, "gout_dpub_dpub_cmu_dpub_pclk",
	     "dout_dpub_nocp",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_CMU_DPUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_DPUB_ALVCLK_DSIM0, "gout_dpub_dpub_alvclk_dsim0",
	     "mout_dpub_dsim_user",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_ALVCLK_DSIM0,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_DPUB_ALVCLK_DSIM1, "gout_dpub_dpub_alvclk_dsim1",
	     "mout_dpub_dsim_user",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_ALVCLK_DSIM1,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_DPUB_OSCCLK_DSIM0, "gout_dpub_dpub_oscclk_dsim0",
	     "oscclk",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_OSCCLK_DSIM0,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_DPUB_OSCCLK_DSIM1, "gout_dpub_dpub_oscclk_dsim1",
	     "oscclk",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_DPUB_IPCLKPORT_OSCCLK_DSIM1,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_SR_CLK_DPUB_NOCD_CLK,
	     "gout_dpub_sr_clk_dpub_nocd_clk", "mout_dpub_noc_user",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_RSTNSYNC_SR_CLK_DPUB_NOCD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_SR_CLK_DPUB_NOCP_CLK,
	     "gout_dpub_sr_clk_dpub_nocp_clk", "dout_dpub_nocp",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_RSTNSYNC_SR_CLK_DPUB_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_SR_CLK_DPUB_OSCCLK_CLK,
	     "gout_dpub_sr_clk_dpub_oscclk_clk", "oscclk",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_RSTNSYNC_SR_CLK_DPUB_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_SLH_AXI_MI_P_DPUB_I_CLK,
	     "gout_dpub_slh_axi_mi_p_dpub_i_clk", "dout_dpub_nocp",
	     CLK_CON_GAT_CLK_BLK_DPUB_UID_SLH_AXI_MI_P_DPUB_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_AD_APB_DECON_MAIN_PCLKM,
	     "gout_dpub_ad_apb_decon_main_pclkm", "mout_dpub_noc_user",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_AD_APB_DECON_MAIN_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_DPUB_ACLK_DECON, "gout_dpub_dpub_aclk_decon",
	     "mout_dpub_noc_user",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_DPUB_IPCLKPORT_ACLK_DECON,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_D_TZPC_DPUB_PCLK, "gout_dpub_d_tzpc_dpub_pclk",
	     "dout_dpub_nocp",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_D_TZPC_DPUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_GPC_DPUB_PCLK, "gout_dpub_gpc_dpub_pclk",
	     "dout_dpub_nocp",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_GPC_DPUB_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_CLK_DPUB_NOCD_CLK, "gout_dpub_clk_dpub_nocd_clk",
	     "mout_dpub_noc_user",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_RSTNSYNC_CLK_DPUB_NOCD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_CLK_DPUB_NOCP_CLK, "gout_dpub_clk_dpub_nocp_clk",
	     "dout_dpub_nocp",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_RSTNSYNC_CLK_DPUB_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_CLK_DPUB_OSCCLK_CLK, "gout_dpub_clk_dpub_oscclk_clk",
	     "oscclk",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_RSTNSYNC_CLK_DPUB_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_DPUB_SYSREG_DPUB_PCLK, "gout_dpub_sysreg_dpub_pclk",
	     "dout_dpub_nocp",
	     CLK_CON_GAT_GOUT_BLK_DPUB_UID_SYSREG_DPUB_IPCLKPORT_PCLK,
	     21, 0, 0),
};

static const struct gs301_cmu_data dpub_cmu_data __initconst = {
	.cmu = {
		.mux_clks		= dpub_mux_clks,
		.nr_mux_clks		= ARRAY_SIZE(dpub_mux_clks),
		.div_clks		= dpub_div_clks,
		.nr_div_clks		= ARRAY_SIZE(dpub_div_clks),
		.gate_clks		= dpub_gate_clks,
		.nr_gate_clks		= ARRAY_SIZE(dpub_gate_clks),
		.nr_clk_ids		= CLKS_NR_DPUB,
		.clk_regs		= dpub_clk_regs,
		.nr_clk_regs		= ARRAY_SIZE(dpub_clk_regs),
		.sysreg_clk_regs	= drcg_memclk_sysreg,
		.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_memclk_sysreg),
		.clk_name		= "bus",
		.auto_clock_gate        = true,
		.gate_dbg_offset        = GS301_GATE_DBG_OFFSET,
		.option_offset		= DPUB_CMU_DPUB_CONTROLLER_OPTION,
		.drcg_offset		= GS301_DRCG_EN_OFFSET,
	},
};

/* ---- CMU_HSI1 ------------------------------------------------------------ */

/* Register Offset definitions for CMU_HSI1 (0x12000000) */
#define PLL_CON0_MUX_CLKCMU_HSI1_NOC_USER						0x0600
#define PLL_CON0_MUX_CLKCMU_HSI1_PCIE_USER						0x0610
#define PLL_CON0_MUX_CLKCMU_HSI1_ALT_USER						0x0620
#define HSI1_CMU_HSI1_CONTROLLER_OPTION							0x0800
#define CLK_CON_MUX_MUX_CLK_HSI1_NOC							0x1000
#define CLK_CON_DIV_DIV_CLK_HSI1_NOCP							0x1800
#define CLK_CON_DIV_DIV_CLK_HSI1_NOC_LH							0x1804
#define CLK_CON_DIV_CLK_HSI1_ALT							0x1808
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_BLK_HSI1_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK		0x2000
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_HSI1_CMU_HSI1_IPCLKPORT_PCLK			0x2004
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_MI_LP_AOC_HSI1_CU_IPCLKPORT_I_CLK		0x2008
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_MI_LP_CPUCL0_HSI1_CU_IPCLKPORT_I_CLK	0x200c
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_LD_HSI1_AOC_IPCLKPORT_I_CLK		0x2010
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_LP_AOC_HSI1_CU_IPCLKPORT_I_CLK		0x2014
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_P_HSI1_CU_IPCLKPORT_I_CLK		0x2018
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_LP_CPUCL0_HSI1_CU_IPCLKPORT_I_CLK	0x201c
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_RSTNSYNC_SR_CLK_HSI1_NOC_IPCLKPORT_CLK		0x2028
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_SLH_AXI_MI_LP_AOC_HSI1_IPCLKPORT_I_CLK		0x2030
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_SLH_AXI_MI_P_HSI1_IPCLKPORT_I_CLK			0x2034
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_MI_LP_CPUCL0_HSI1_IPCLKPORT_I_CLK		0x2038
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_SSMT_PCIE_IA_GEN3A_0_IPCLKPORT_ACLK		0x203c
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_SSMT_PCIE_IA_GEN3A_0_IPCLKPORT_PCLK		0x2040
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_RSTNSYNC_SR_CLK_HSI1_NOC_LH_IPCLKPORT_CLK		0x2044
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_RSTNSYNC_SR_CLK_HSI1_OSCCLK_IPCLKPORT_CLK		0x2048
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_SYSMMU_S0_HSI1_IPCLKPORT_CLK			0x204c
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_AS_APB_PCIEPHY_HSI1_IPCLKPORT_PCLKM		0x2050
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_D_TZPC_HSI1_IPCLKPORT_PCLK			0x2054
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_GPC_HSI1_IPCLKPORT_PCLK				0x2058
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_GPIO_HSI1_IPCLKPORT_PCLK				0x205c
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_LH_ACEL_SI_D_HSI1_IPCLKPORT_I_CLK			0x2060
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_LH_AXI_MI_P_HSI1_CU_IPCLKPORT_I_CLK		0x2064
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PAMIR_G3X2_DWC_PCIE_CTL_INST_0_DBI_ACLK_UG	0x2068
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PAMIR_G3X2_DWC_PCIE_CTL_INST_0_MSTR_ACLK_UG	0x206c
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PAMIR_G3X2_DWC_PCIE_CTL_INST_0_SLV_ACLK_UG	0x2070
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_003_PCIE_SUB_CTRL_INST_0_I_DRIVER_APB_CLK	0x2074
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_SYSMMU_S0_PMMU0_HSI1_IPCLKPORT_CLK			0x2078
#define CLK_CON_GAT_CLK_BLK_HSI1_UID_XIU_D1_HSI1_IPCLKPORT_ACLK				0x207c
#define CLK_CON_GAT_GATE_CLK_HSI1_ALT							0x2080
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_SUB_CTRL_A_G3X2_PHY_REFCLK_IN	0x208c
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PHY_TOP_INST_0_PHY_UDBG_I_APB_PCLK	0x2090
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PHY_TOP_INST_0_PIPE_PAL_PCIE_INST_0_I_APB_PCLK	0x2094
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PHY_TOP_INST_0_SF_PCIEPHY_X2_QCH_TM_WRAPPER_INST_0_I_APB_PCLK	0x2098
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_IA_GEN3A_0_IPCLKPORT_I_CLK			0x209c
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PPMU_HSI1_IPCLKPORT_ACLK				0x20a4
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_PPMU_HSI1_IPCLKPORT_PCLK				0x20a8
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_RSTNSYNC_CLK_HSI1_NOCP_IPCLKPORT_CLK		0x20bc
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_RSTNSYNC_CLK_HSI1_NOC_IPCLKPORT_CLK		0x20c0
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_RSTNSYNC_CLK_HSI1_OSCCLK_IPCLKPORT_CLK		0x20c4
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_SSMT_HSI1_IPCLKPORT_ACLK				0x20c8
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_SSMT_HSI1_IPCLKPORT_PCLK				0x20cc
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_SYSREG_HSI1_IPCLKPORT_PCLK			0x20d4
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_DBI_0_IPCLKPORT_ACLK		0x20d8
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_DBI_0_IPCLKPORT_PCLK		0x20dc
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_SLV_0_IPCLKPORT_ACLK		0x20e0
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_SLV_0_IPCLKPORT_PCLK		0x20e4
#define CLK_CON_GAT_GOUT_BLK_HSI1_UID_XIU_P_HSI1_IPCLKPORT_ACLK				0x20fc
#define DMYQCH_CON_PCIE_GEN3_0_QCH_REF							0x3000
#define QCH_CON_SYSMMU_S0_PMMU0_HSI1_QCH_S0						0x3004
#define QCH_CON_D_TZPC_HSI1_QCH								0x3034
#define QCH_CON_GPC_HSI1_QCH								0x3038
#define QCH_CON_GPIO_HSI1_QCH								0x303c
#define QCH_CON_HSI1_CMU_HSI1_QCH							0x3040
#define QCH_CON_LH_ACEL_SI_D_HSI1_QCH							0x3044
#define QCH_CON_LH_AXI_MI_LP_AOC_HSI1_CU_QCH						0x3048
#define QCH_CON_LH_AXI_MI_P_HSI1_CU_QCH							0x304c
#define QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI1_CU_QCH						0x3050
#define QCH_CON_LH_AXI_SI_LD_HSI1_AOC_QCH						0x3054
#define QCH_CON_LH_AXI_SI_LP_AOC_HSI1_CU_QCH						0x3058
#define QCH_CON_LH_AXI_SI_P_HSI1_CU_QCH							0x305c
#define QCH_CON_LH_AXI_SI_LP_CPUCL0_HSI1_CU_QCH						0x3060
#define QCH_CON_PCIE_GEN3_0_QCH_APB							0x3064
#define QCH_CON_PCIE_GEN3_0_QCH_AXI							0x306c
#define QCH_CON_PCIE_GEN3_0_QCH_DBI							0x3074
#define QCH_CON_PCIE_GEN3_0_QCH_PCS_APB							0x307c
#define QCH_CON_PCIE_GEN3_0_QCH_PMA_APB							0x3080
#define QCH_CON_PCIE_GEN3_0_QCH_UDBG							0x3084
#define QCH_CON_PCIE_IA_GEN3A_0_QCH							0x3088
#define QCH_CON_PPMU_HSI1_QCH								0x3090
#define QCH_CON_SLH_AXI_MI_LP_AOC_HSI1_QCH						0x309c
#define QCH_CON_SLH_AXI_MI_P_HSI1_QCH							0x30a0
#define QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI1_QCH						0x30a4
#define QCH_CON_SSMT_HSI1_QCH								0x30a8
#define QCH_CON_SSMT_PCIE_IA_GEN3A_0_QCH						0x30ac
#define QCH_CON_SYSMMU_S0_HSI1_QCH_S0							0x30b4
#define QCH_CON_SYSREG_HSI1_QCH								0x30bc
#define QCH_CON_UASC_PCIE_GEN3A_DBI_0_QCH						0x30c0
#define QCH_CON_UASC_PCIE_GEN3A_SLV_0_QCH						0x30c4

/*
 * Saved and restored across a HSI1 power cycle. Generated, in the vendor's own
 * order, from the GS301 PMU-calibration table
 * google-modules/soc/gs/drivers/soc/google/cal-if/zuma/flexpmu_cal_local_zuma.h:
 * every PMUCAL_SAVE_RESTORE row of HSI1_save[] based at this CMU. Those rows
 * are the sequence the firmware itself runs, so the offsets are the hardware's
 * and not a transcription of a register dump. No CLK_CON_GAT_* is in here: the
 * gates are hardware-controlled (auto_clock_gate), and the vendor does not save
 * them either. The domain's sysreg DRCG/MEMCLK pair is carried separately by
 * sysreg_clk_regs.
 */
static const unsigned long hsi1_clk_regs[] __initconst = {
	CLK_CON_DIV_DIV_CLK_HSI1_NOCP,
	CLK_CON_DIV_DIV_CLK_HSI1_NOC_LH,
	CLK_CON_DIV_CLK_HSI1_ALT,
	CLK_CON_MUX_MUX_CLK_HSI1_NOC,
	PLL_CON0_MUX_CLKCMU_HSI1_NOC_USER,
	PLL_CON0_MUX_CLKCMU_HSI1_PCIE_USER,
	PLL_CON0_MUX_CLKCMU_HSI1_ALT_USER,
	DMYQCH_CON_PCIE_GEN3_0_QCH_REF,
	QCH_CON_SYSMMU_S0_PMMU0_HSI1_QCH_S0,
	QCH_CON_D_TZPC_HSI1_QCH,
	QCH_CON_GPC_HSI1_QCH,
	QCH_CON_GPIO_HSI1_QCH,
	QCH_CON_HSI1_CMU_HSI1_QCH,
	QCH_CON_LH_ACEL_SI_D_HSI1_QCH,
	QCH_CON_LH_AXI_MI_LP_AOC_HSI1_CU_QCH,
	QCH_CON_LH_AXI_MI_P_HSI1_CU_QCH,
	QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI1_CU_QCH,
	QCH_CON_LH_AXI_SI_LD_HSI1_AOC_QCH,
	QCH_CON_LH_AXI_SI_LP_AOC_HSI1_CU_QCH,
	QCH_CON_LH_AXI_SI_P_HSI1_CU_QCH,
	QCH_CON_LH_AXI_SI_LP_CPUCL0_HSI1_CU_QCH,
	QCH_CON_PCIE_GEN3_0_QCH_APB,
	QCH_CON_PCIE_GEN3_0_QCH_AXI,
	QCH_CON_PCIE_GEN3_0_QCH_DBI,
	QCH_CON_PCIE_GEN3_0_QCH_PCS_APB,
	QCH_CON_PCIE_GEN3_0_QCH_PMA_APB,
	QCH_CON_PCIE_GEN3_0_QCH_UDBG,
	QCH_CON_PCIE_IA_GEN3A_0_QCH,
	QCH_CON_PPMU_HSI1_QCH,
	QCH_CON_SLH_AXI_MI_LP_AOC_HSI1_QCH,
	QCH_CON_SLH_AXI_MI_P_HSI1_QCH,
	QCH_CON_LH_AXI_MI_LP_CPUCL0_HSI1_QCH,
	QCH_CON_SSMT_HSI1_QCH,
	QCH_CON_SSMT_PCIE_IA_GEN3A_0_QCH,
	QCH_CON_SYSMMU_S0_HSI1_QCH_S0,
	QCH_CON_SYSREG_HSI1_QCH,
	QCH_CON_UASC_PCIE_GEN3A_DBI_0_QCH,
	QCH_CON_UASC_PCIE_GEN3A_SLV_0_QCH,
	HSI1_CMU_HSI1_CONTROLLER_OPTION,
};

/* List of parent clocks for Muxes in CMU_HSI1 */
PNAME(mout_hsi1_noc_user_p)		= { "oscclk", "dout_cmu_hsi1_noc" };
PNAME(mout_hsi1_pcie_user_p)		= { "oscclk", "dout_cmu_hsi1_pcie" };
PNAME(mout_hsi1_alt_user_p)		= { "oscclk", "dout_hsi1_alt" };
PNAME(mout_hsi1_noc_p)			= { "mout_hsi1_noc_user",
					    "mout_hsi1_alt_user" };

static const struct samsung_fixed_rate_clock hsi1_fixed_clks[] __initconst = {
	/* until we implement APMGSA */
	FRATE(0, "ioclk_clk_hsi1_alt", NULL, 0, 400000000),
};

static const struct samsung_mux_clock hsi1_mux_clks[] __initconst = {
	MUX(CLK_MOUT_HSI1_NOC_USER, "mout_hsi1_noc_user", mout_hsi1_noc_user_p,
	    PLL_CON0_MUX_CLKCMU_HSI1_NOC_USER, 4, 1),
	MUX(CLK_MOUT_HSI1_PCIE_USER, "mout_hsi1_pcie_user",
	    mout_hsi1_pcie_user_p, PLL_CON0_MUX_CLKCMU_HSI1_PCIE_USER, 4, 1),
	MUX(CLK_MOUT_HSI1_ALT_USER, "mout_hsi1_alt_user", mout_hsi1_alt_user_p,
	    PLL_CON0_MUX_CLKCMU_HSI1_ALT_USER, 4, 1),
	MUX(CLK_MOUT_HSI1_NOC, "mout_hsi1_noc", mout_hsi1_noc_p,
	    CLK_CON_MUX_MUX_CLK_HSI1_NOC, 0, 1),
};

static const struct samsung_div_clock hsi1_div_clks[] __initconst = {
	DIV(CLK_DOUT_HSI1_NOCP, "dout_hsi1_nocp", "mout_hsi1_noc",
	    CLK_CON_DIV_DIV_CLK_HSI1_NOCP, 0, 3),
	DIV(CLK_DOUT_HSI1_NOC_LH, "dout_hsi1_noc_lh", "mout_hsi1_noc",
	    CLK_CON_DIV_DIV_CLK_HSI1_NOC_LH, 0, 3),
	DIV(CLK_DOUT_HSI1_ALT, "dout_hsi1_alt", "gout_hsi1_alt",
	    CLK_CON_DIV_CLK_HSI1_ALT, 0, 4),
};

static const struct samsung_gate_clock hsi1_gate_clks[] __initconst = {
	GATE(CLK_GOUT_HSI1_BLK_HSI1_FRC_OTP_DESERIAL_I_CLK,
	     "gout_hsi1_blk_hsi1_frc_otp_deserial_i_clk", "oscclk",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_BLK_HSI1_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_HSI1_CMU_HSI1_PCLK, "gout_hsi1_hsi1_cmu_hsi1_pclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_HSI1_CMU_HSI1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_MI_LP_AOC_HSI1_CU_I_CLK,
	     "gout_hsi1_lh_axi_mi_lp_aoc_hsi1_cu_i_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_MI_LP_AOC_HSI1_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_MI_LP_CPUCL0_HSI1_CU_I_CLK,
	     "gout_hsi1_lh_axi_mi_lp_cpucl0_hsi1_cu_i_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_MI_LP_CPUCL0_HSI1_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_SI_LD_HSI1_AOC_I_CLK,
	     "gout_hsi1_lh_axi_si_ld_hsi1_aoc_i_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_LD_HSI1_AOC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_SI_LP_AOC_HSI1_CU_I_CLK,
	     "gout_hsi1_lh_axi_si_lp_aoc_hsi1_cu_i_clk", "dout_hsi1_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_LP_AOC_HSI1_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_SI_P_HSI1_CU_I_CLK,
	     "gout_hsi1_lh_axi_si_p_hsi1_cu_i_clk", "dout_hsi1_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_P_HSI1_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_SI_LP_CPUCL0_HSI1_CU_I_CLK,
	     "gout_hsi1_lh_axi_si_lp_cpucl0_hsi1_cu_i_clk", "dout_hsi1_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_SI_LP_CPUCL0_HSI1_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SR_CLK_HSI1_NOC_CLK, "gout_hsi1_sr_clk_hsi1_noc_clk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_RSTNSYNC_SR_CLK_HSI1_NOC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SLH_AXI_MI_LP_AOC_HSI1_I_CLK,
	     "gout_hsi1_slh_axi_mi_lp_aoc_hsi1_i_clk", "dout_hsi1_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_SLH_AXI_MI_LP_AOC_HSI1_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SLH_AXI_MI_P_HSI1_I_CLK,
	     "gout_hsi1_slh_axi_mi_p_hsi1_i_clk", "dout_hsi1_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_SLH_AXI_MI_P_HSI1_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_MI_LP_CPUCL0_HSI1_I_CLK,
	     "gout_hsi1_lh_axi_mi_lp_cpucl0_hsi1_i_clk", "dout_hsi1_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_LH_AXI_MI_LP_CPUCL0_HSI1_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SSMT_PCIE_IA_GEN3A_0_ACLK,
	     "gout_hsi1_ssmt_pcie_ia_gen3a_0_aclk", "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_SSMT_PCIE_IA_GEN3A_0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SSMT_PCIE_IA_GEN3A_0_PCLK,
	     "gout_hsi1_ssmt_pcie_ia_gen3a_0_pclk", "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_SSMT_PCIE_IA_GEN3A_0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SR_CLK_HSI1_NOC_LH_CLK,
	     "gout_hsi1_sr_clk_hsi1_noc_lh_clk", "dout_hsi1_noc_lh",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_RSTNSYNC_SR_CLK_HSI1_NOC_LH_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SR_CLK_HSI1_OSCCLK_CLK,
	     "gout_hsi1_sr_clk_hsi1_oscclk_clk", "oscclk",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_RSTNSYNC_SR_CLK_HSI1_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SYSMMU_S0_HSI1_CLK, "gout_hsi1_sysmmu_s0_hsi1_clk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_SYSMMU_S0_HSI1_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_AS_APB_PCIEPHY_HSI1_PCLKM,
	     "gout_hsi1_as_apb_pciephy_hsi1_pclkm", "dout_hsi1_nocp",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_AS_APB_PCIEPHY_HSI1_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_D_TZPC_HSI1_PCLK, "gout_hsi1_d_tzpc_hsi1_pclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_D_TZPC_HSI1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_GPC_HSI1_PCLK, "gout_hsi1_gpc_hsi1_pclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_GPC_HSI1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_GPIO_HSI1_PCLK, "gout_hsi1_gpio_hsi1_pclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_GPIO_HSI1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_ACEL_SI_D_HSI1_I_CLK,
	     "gout_hsi1_lh_acel_si_d_hsi1_i_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_LH_ACEL_SI_D_HSI1_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_LH_AXI_MI_P_HSI1_CU_I_CLK,
	     "gout_hsi1_lh_axi_mi_p_hsi1_cu_i_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_LH_AXI_MI_P_HSI1_CU_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_DBI_ACLK_UG,
	     "gout_hsi1_pcie_gen3_0_dbi_aclk_ug", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PAMIR_G3X2_DWC_PCIE_CTL_INST_0_DBI_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_MSTR_ACLK_UG,
	     "gout_hsi1_pcie_gen3_0_mstr_aclk_ug", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PAMIR_G3X2_DWC_PCIE_CTL_INST_0_MSTR_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_SLV_ACLK_UG,
	     "gout_hsi1_pcie_gen3_0_slv_aclk_ug", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PAMIR_G3X2_DWC_PCIE_CTL_INST_0_SLV_ACLK_UG,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_I_DRIVER_APB_CLK,
	     "gout_hsi1_pcie_gen3_0_i_driver_apb_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_003_PCIE_SUB_CTRL_INST_0_I_DRIVER_APB_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SYSMMU_S0_PMMU0_HSI1_CLK,
	     "gout_hsi1_sysmmu_s0_pmmu0_hsi1_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_SYSMMU_S0_PMMU0_HSI1_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_XIU_D1_HSI1_ACLK, "gout_hsi1_xiu_d1_hsi1_aclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_CLK_BLK_HSI1_UID_XIU_D1_HSI1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_ALT, "gout_hsi1_alt", "ioclk_clk_hsi1_alt",
	     CLK_CON_GAT_GATE_CLK_HSI1_ALT,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_PHY_REFCLK_IN,
	     "gout_hsi1_pcie_gen3_0_phy_refclk_in", "mout_hsi1_pcie_user",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_SUB_CTRL_A_G3X2_PHY_REFCLK_IN,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_PHY_UDBG_I_APB_PCLK,
	     "gout_hsi1_pcie_gen3_0_phy_udbg_i_apb_pclk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PHY_TOP_INST_0_PHY_UDBG_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_PIPE_PAL_PCIE_I_APB_PCLK,
	     "gout_hsi1_pcie_gen3_0_pipe_pal_pcie_i_apb_pclk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PHY_TOP_INST_0_PIPE_PAL_PCIE_INST_0_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_GEN3_0_PCIEPHY_X2_QCH_I_APB_PCLK,
	     "gout_hsi1_pcie_gen3_0_pciephy_x2_qch_i_apb_pclk",
	     "dout_hsi1_nocp",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_GEN3_0_IPCLKPORT_PCIE_PHY_TOP_INST_0_SF_PCIEPHY_X2_QCH_TM_WRAPPER_INST_0_I_APB_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PCIE_IA_GEN3A_0_I_CLK,
	     "gout_hsi1_pcie_ia_gen3a_0_i_clk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PCIE_IA_GEN3A_0_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PPMU_HSI1_ACLK, "gout_hsi1_ppmu_hsi1_aclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PPMU_HSI1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_PPMU_HSI1_PCLK, "gout_hsi1_ppmu_hsi1_pclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_PPMU_HSI1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_CLK_HSI1_NOCP_CLK, "gout_hsi1_clk_hsi1_nocp_clk",
	     "dout_hsi1_nocp",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_RSTNSYNC_CLK_HSI1_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_CLK_HSI1_NOC_CLK, "gout_hsi1_clk_hsi1_noc_clk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_RSTNSYNC_CLK_HSI1_NOC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_CLK_HSI1_OSCCLK_CLK, "gout_hsi1_clk_hsi1_oscclk_clk",
	     "oscclk",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_RSTNSYNC_CLK_HSI1_OSCCLK_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SSMT_HSI1_ACLK, "gout_hsi1_ssmt_hsi1_aclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_SSMT_HSI1_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SSMT_HSI1_PCLK, "gout_hsi1_ssmt_hsi1_pclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_SSMT_HSI1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_SYSREG_HSI1_PCLK, "gout_hsi1_sysreg_hsi1_pclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_SYSREG_HSI1_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_UASC_PCIE_GEN3A_DBI_0_ACLK,
	     "gout_hsi1_uasc_pcie_gen3a_dbi_0_aclk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_DBI_0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_UASC_PCIE_GEN3A_DBI_0_PCLK,
	     "gout_hsi1_uasc_pcie_gen3a_dbi_0_pclk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_DBI_0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_UASC_PCIE_GEN3A_SLV_0_ACLK,
	     "gout_hsi1_uasc_pcie_gen3a_slv_0_aclk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_SLV_0_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_UASC_PCIE_GEN3A_SLV_0_PCLK,
	     "gout_hsi1_uasc_pcie_gen3a_slv_0_pclk", "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_UASC_PCIE_GEN3A_SLV_0_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_HSI1_XIU_P_HSI1_ACLK, "gout_hsi1_xiu_p_hsi1_aclk",
	     "mout_hsi1_noc",
	     CLK_CON_GAT_GOUT_BLK_HSI1_UID_XIU_P_HSI1_IPCLKPORT_ACLK,
	     21, 0, 0),
};

static const struct gs301_cmu_data hsi1_cmu_data __initconst = {
	.cmu = {
		.mux_clks		= hsi1_mux_clks,
		.nr_mux_clks		= ARRAY_SIZE(hsi1_mux_clks),
		.div_clks		= hsi1_div_clks,
		.nr_div_clks		= ARRAY_SIZE(hsi1_div_clks),
		.gate_clks		= hsi1_gate_clks,
		.nr_gate_clks		= ARRAY_SIZE(hsi1_gate_clks),
		.fixed_clks		= hsi1_fixed_clks,
		.nr_fixed_clks		= ARRAY_SIZE(hsi1_fixed_clks),
		.nr_clk_ids		= CLKS_NR_HSI1,
		.clk_regs		= hsi1_clk_regs,
		.nr_clk_regs		= ARRAY_SIZE(hsi1_clk_regs),
		.sysreg_clk_regs	= drcg_memclk_sysreg,
		.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_memclk_sysreg),
		.clk_name		= "bus",
		.auto_clock_gate	= true,
		.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
		.option_offset		= HSI1_CMU_HSI1_CONTROLLER_OPTION,
		.drcg_offset		= GS301_DRCG_EN_OFFSET,
	},
};

/* ---- CMU_MFC ------------------------------------------------------------ */

/* Register Offset definitions for CMU_MFC (0x1a400000) */
#define PLL_CON0_MUX_CLKCMU_MFC_MFC_USER						0x0600
#define MFC_CMU_MFC_CONTROLLER_OPTION							0x0800
#define CLK_CON_DIV_DIV_CLK_MFC_NOCP							0x1800
#define CLK_CON_GAT_CLK_BLK_MFC_UID_BLK_MFC_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK		0x2000
#define CLK_CON_GAT_CLK_BLK_MFC_UID_MFC_CMU_MFC_IPCLKPORT_PCLK				0x2004
#define CLK_CON_GAT_CLK_BLK_MFC_UID_RSTNSYNC_SR_CLK_MFC_NOCD_IPCLKPORT_CLK		0x2008
#define CLK_CON_GAT_CLK_BLK_MFC_UID_RSTNSYNC_SR_CLK_MFC_NOCP_IPCLKPORT_CLK		0x2010
#define CLK_CON_GAT_CLK_BLK_MFC_UID_SYSMMU_S0_MFC_IPCLKPORT_CLK				0x2014
#define CLK_CON_GAT_CLK_BLK_MFC_UID_XIU_D_MFC_IPCLKPORT_ACLK				0x2018
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_AS_APB_MFC_IPCLKPORT_PCLKM				0x201c
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_D_TZPC_MFC_IPCLKPORT_PCLK				0x2020
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_GPC_MFC_IPCLKPORT_PCLK				0x2024
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_LH_AXI_SI_D0_MFC_IPCLKPORT_I_CLK			0x2028
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_LH_AXI_SI_D1_MFC_IPCLKPORT_I_CLK			0x202c
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_MFC_IPCLKPORT_ACLK					0x2030
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D0_MFC_IPCLKPORT_ACLK				0x2034
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D0_MFC_IPCLKPORT_PCLK				0x2038
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D1_MFC_IPCLKPORT_ACLK				0x203c
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D1_MFC_IPCLKPORT_PCLK				0x2040
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_RSTNSYNC_CLK_MFC_NOCD_IPCLKPORT_CLK		0x2044
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_RSTNSYNC_CLK_MFC_NOCD_SW_RESET_IPCLKPORT_CLK	0x2048
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_RSTNSYNC_CLK_MFC_NOCP_IPCLKPORT_CLK		0x204c
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SLH_AXI_MI_P_MFC_IPCLKPORT_I_CLK			0x2050
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D0_MFC_IPCLKPORT_ACLK				0x2054
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D0_MFC_IPCLKPORT_PCLK				0x2058
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D1_MFC_IPCLKPORT_ACLK				0x205c
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D1_MFC_IPCLKPORT_PCLK				0x2060
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SYSMMU_S0_PMMU0_MFC_IPCLKPORT_CLK			0x2064
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SYSMMU_S0_PMMU1_MFC_IPCLKPORT_CLK			0x2068
#define CLK_CON_GAT_GOUT_BLK_MFC_UID_SYSREG_MFC_IPCLKPORT_PCLK				0x206c
#define QCH_CON_D_TZPC_MFC_QCH								0x300c
#define QCH_CON_GPC_MFC_QCH								0x3010
#define QCH_CON_LH_AXI_SI_D0_MFC_QCH							0x3014
#define QCH_CON_LH_AXI_SI_D1_MFC_QCH							0x3018
#define QCH_CON_MFC_CMU_MFC_QCH								0x301c
#define QCH_CON_MFC_QCH									0x3020
#define QCH_CON_PPMU_D0_MFC_QCH								0x3024
#define QCH_CON_PPMU_D1_MFC_QCH								0x3028
#define QCH_CON_RSTNSYNC_CLK_MFC_NOCD_SW_RESET_QCH					0x302c
#define QCH_CON_SLH_AXI_MI_P_MFC_QCH							0x3034
#define QCH_CON_SSMT_D0_MFC_QCH								0x3038
#define QCH_CON_SSMT_D1_MFC_QCH								0x303c
#define QCH_CON_SYSMMU_S0_MFC_QCH							0x3040
#define QCH_CON_SYSMMU_S0_PMMU0_MFC_QCH							0x3044
#define QCH_CON_SYSMMU_S0_PMMU1_MFC_QCH							0x3048
#define QCH_CON_SYSREG_MFC_QCH								0x304c

static const unsigned long mfc_clk_regs[] __initconst = {
	CLK_CON_DIV_DIV_CLK_MFC_NOCP,
	PLL_CON0_MUX_CLKCMU_MFC_MFC_USER,
	CLK_CON_GAT_GOUT_BLK_MFC_UID_MFC_IPCLKPORT_ACLK,
	CLK_CON_GAT_GOUT_BLK_MFC_UID_SYSREG_MFC_IPCLKPORT_PCLK,
	CLK_CON_GAT_CLK_BLK_MFC_UID_SYSMMU_S0_MFC_IPCLKPORT_CLK,
	QCH_CON_D_TZPC_MFC_QCH,
	QCH_CON_GPC_MFC_QCH,
	QCH_CON_LH_AXI_SI_D0_MFC_QCH,
	QCH_CON_LH_AXI_SI_D1_MFC_QCH,
	QCH_CON_MFC_CMU_MFC_QCH,
	QCH_CON_MFC_QCH,
	QCH_CON_PPMU_D0_MFC_QCH,
	QCH_CON_PPMU_D1_MFC_QCH,
	QCH_CON_RSTNSYNC_CLK_MFC_NOCD_SW_RESET_QCH,
	QCH_CON_SLH_AXI_MI_P_MFC_QCH,
	QCH_CON_SSMT_D0_MFC_QCH,
	QCH_CON_SSMT_D1_MFC_QCH,
	QCH_CON_SYSMMU_S0_MFC_QCH,
	QCH_CON_SYSMMU_S0_PMMU0_MFC_QCH,
	QCH_CON_SYSMMU_S0_PMMU1_MFC_QCH,
	QCH_CON_SYSREG_MFC_QCH,
	MFC_CMU_MFC_CONTROLLER_OPTION,
};

static const struct samsung_clk_reg_dump mfc_suspend_regs[] = {
	/*
	 * Keep the automatic-mode bits CMU initialisation installed, but clear
	 * controller-option bit 24 so the CMU may reset while the domain is
	 * down, matching the downstream MFC power-off sequence.  The saved
	 * active value is restored on power-up.  The CMU owns this register, so
	 * the power-domain node needs only its PMU resource.
	 */
	{ MFC_CMU_MFC_CONTROLLER_OPTION, 0xf0000000 },
};

/* List of parent clocks for Muxes in CMU_MFC */
PNAME(mout_mfc_mfc_user_p)		= { "oscclk", "dout_cmu_mfc_mfc" };

static const struct samsung_mux_clock mfc_mux_clks[] __initconst = {
	MUX(CLK_MOUT_MFC_MFC_USER, "mout_mfc_mfc_user", mout_mfc_mfc_user_p,
	    PLL_CON0_MUX_CLKCMU_MFC_MFC_USER, 4, 1),
};

static const struct samsung_div_clock mfc_div_clks[] __initconst = {
	DIV(CLK_DOUT_MFC_NOCP, "dout_mfc_nocp", "mout_mfc_mfc_user",
	    CLK_CON_DIV_DIV_CLK_MFC_NOCP, 0, 3),
};

static const struct samsung_gate_clock mfc_gate_clks[] __initconst = {
	GATE(CLK_GOUT_MFC_BLK_MFC_FRC_OTP_DESERIAL_I_CLK,
	     "gout_mfc_blk_mfc_frc_otp_deserial_i_clk", "oscclk",
	     CLK_CON_GAT_CLK_BLK_MFC_UID_BLK_MFC_FRC_OTP_DESERIAL_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_MFC_CMU_MFC_PCLK, "gout_mfc_mfc_cmu_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_CLK_BLK_MFC_UID_MFC_CMU_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SR_CLK_MFC_NOCD_CLK, "gout_mfc_sr_clk_mfc_nocd_clk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_CLK_BLK_MFC_UID_RSTNSYNC_SR_CLK_MFC_NOCD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SR_CLK_MFC_NOCP_CLK, "gout_mfc_sr_clk_mfc_nocp_clk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_CLK_BLK_MFC_UID_RSTNSYNC_SR_CLK_MFC_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SYSMMU_S0_MFC_CLK, "gout_mfc_sysmmu_s0_mfc_clk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_CLK_BLK_MFC_UID_SYSMMU_S0_MFC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_XIU_D_MFC_ACLK, "gout_mfc_xiu_d_mfc_aclk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_CLK_BLK_MFC_UID_XIU_D_MFC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_AS_APB_MFC_PCLKM, "gout_mfc_as_apb_mfc_pclkm",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_AS_APB_MFC_IPCLKPORT_PCLKM,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_D_TZPC_MFC_PCLK, "gout_mfc_d_tzpc_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_D_TZPC_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_GPC_MFC_PCLK, "gout_mfc_gpc_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_GPC_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_LH_AXI_SI_D0_MFC_I_CLK,
	     "gout_mfc_lh_axi_si_d0_mfc_i_clk", "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_LH_AXI_SI_D0_MFC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_LH_AXI_SI_D1_MFC_I_CLK,
	     "gout_mfc_lh_axi_si_d1_mfc_i_clk", "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_LH_AXI_SI_D1_MFC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_MFC_ACLK, "gout_mfc_mfc_aclk", "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_MFC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_PPMU_D0_MFC_ACLK, "gout_mfc_ppmu_d0_mfc_aclk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D0_MFC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_PPMU_D0_MFC_PCLK, "gout_mfc_ppmu_d0_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D0_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_PPMU_D1_MFC_ACLK, "gout_mfc_ppmu_d1_mfc_aclk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D1_MFC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_PPMU_D1_MFC_PCLK, "gout_mfc_ppmu_d1_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_PPMU_D1_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_CLK_MFC_NOCD_CLK, "gout_mfc_clk_mfc_nocd_clk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_RSTNSYNC_CLK_MFC_NOCD_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_CLK_MFC_NOCD_SW_RESET_CLK,
	     "gout_mfc_clk_mfc_nocd_sw_reset_clk", "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_RSTNSYNC_CLK_MFC_NOCD_SW_RESET_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_CLK_MFC_NOCP_CLK, "gout_mfc_clk_mfc_nocp_clk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_RSTNSYNC_CLK_MFC_NOCP_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SLH_AXI_MI_P_MFC_I_CLK,
	     "gout_mfc_slh_axi_mi_p_mfc_i_clk", "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SLH_AXI_MI_P_MFC_IPCLKPORT_I_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SSMT_D0_MFC_ACLK, "gout_mfc_ssmt_d0_mfc_aclk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D0_MFC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SSMT_D0_MFC_PCLK, "gout_mfc_ssmt_d0_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D0_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SSMT_D1_MFC_ACLK, "gout_mfc_ssmt_d1_mfc_aclk",
	     "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D1_MFC_IPCLKPORT_ACLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SSMT_D1_MFC_PCLK, "gout_mfc_ssmt_d1_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SSMT_D1_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SYSMMU_S0_PMMU0_MFC_CLK,
	     "gout_mfc_sysmmu_s0_pmmu0_mfc_clk", "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SYSMMU_S0_PMMU0_MFC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SYSMMU_S0_PMMU1_MFC_CLK,
	     "gout_mfc_sysmmu_s0_pmmu1_mfc_clk", "mout_mfc_mfc_user",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SYSMMU_S0_PMMU1_MFC_IPCLKPORT_CLK,
	     21, 0, 0),
	GATE(CLK_GOUT_MFC_SYSREG_MFC_PCLK, "gout_mfc_sysreg_mfc_pclk",
	     "dout_mfc_nocp",
	     CLK_CON_GAT_GOUT_BLK_MFC_UID_SYSREG_MFC_IPCLKPORT_PCLK,
	     21, 0, 0),
};

static const struct gs301_cmu_data mfc_cmu_data __initconst = {
	.cmu = {
		.mux_clks		= mfc_mux_clks,
		.nr_mux_clks		= ARRAY_SIZE(mfc_mux_clks),
		.div_clks		= mfc_div_clks,
		.nr_div_clks		= ARRAY_SIZE(mfc_div_clks),
		.gate_clks		= mfc_gate_clks,
		.nr_gate_clks		= ARRAY_SIZE(mfc_gate_clks),
		.nr_clk_ids		= CLKS_NR_MFC,
		.clk_regs		= mfc_clk_regs,
		.nr_clk_regs		= ARRAY_SIZE(mfc_clk_regs),
		.sysreg_clk_regs	= drcg_memclk_sysreg,
		.nr_sysreg_clk_regs	= ARRAY_SIZE(drcg_memclk_sysreg),
		.suspend_regs		= mfc_suspend_regs,
		.nr_suspend_regs	= ARRAY_SIZE(mfc_suspend_regs),
		.clk_name		= "bus",
		.auto_clock_gate	= true,
		.gate_dbg_offset	= GS301_GATE_DBG_OFFSET,
		.option_offset		= MFC_CMU_MFC_CONTROLLER_OPTION,
		.drcg_offset		= GS301_DRCG_EN_OFFSET,
		.memclk_offset		= GS301_MEMCLK_OFFSET,
	},
};

/*
 * Every CMU here saves and restores its registers through runtime PM, while
 * its block is still powered. The plain registration would leave them on the
 * syscore list instead, which runs after genpd has powered blocks down --
 * reading a gated CMU there raises a synchronous external abort.
 */

static int __init gs301_register_cmu_input(struct device *dev,
					   const struct gs301_cmu_input *input)
{
	struct clk_hw *hw;

	hw = devm_clk_hw_register_fixed_factor_fwname(dev, dev->of_node,
						      input->name,
						      input->fw_name,
						      CLK_SET_RATE_PARENT,
						      1, 1);
	if (IS_ERR(hw))
		return dev_err_probe(dev, PTR_ERR(hw), "failed to register %s\n",
				     input->fw_name);

	return 0;
}

static int __init gs301_cmu_register(struct platform_device *pdev)
{
	const struct samsung_cmu_info *cmu;
	const struct gs301_cmu_data *data;
	struct device *dev = &pdev->dev;
	unsigned int i;
	int ret;

	cmu = of_device_get_match_data(dev);
	data = container_of_const(cmu, struct gs301_cmu_data, cmu);

	for (i = 0; i < data->nr_inputs; i++) {
		ret = gs301_register_cmu_input(dev, &data->inputs[i]);
		if (ret)
			return ret;
	}

	return exynos_arm64_register_cmu_pm(pdev, true);
}

/* A probe through sysfs can come after the init code and data are freed. */
static int __ref gs301_cmu_probe(struct platform_device *pdev)
{
	if (system_state >= SYSTEM_FREEING_INITMEM)
		return -ENODEV;

	return gs301_cmu_register(pdev);
}

static const struct of_device_id gs301_cmu_of_match[] = {
	{
		.compatible = "google,gs301-cmu-dpu",
		.data = &dpub_cmu_data.cmu,
	}, {
		.compatible = "google,gs301-cmu-hsi0",
		.data = &hsi0_cmu_data.cmu,
	}, {
		.compatible = "google,gs401-cmu-hsi0",
		.data = &hsi0_cmu_data.cmu,
	}, {
		.compatible = "google,gs301-cmu-hsi1",
		.data = &hsi1_cmu_data.cmu,
	}, {
		.compatible = "google,gs401-cmu-hsi1",
		.data = &hsi1_cmu_data.cmu,
	}, {
		.compatible = "google,gs301-cmu-hsi2",
		.data = &hsi2_cmu_data.cmu,
	}, {
		.compatible = "google,gs401-cmu-hsi2",
		.data = &hsi2_cmu_data.cmu,
	}, {
		.compatible = "google,gs301-cmu-peric0",
		.data = &peric0_cmu_data.cmu,
	}, {
		.compatible = "google,gs401-cmu-peric0",
		.data = &peric0_cmu_data.cmu,
	}, {
		.compatible = "google,gs301-cmu-peric1",
		.data = &peric1_cmu_data.cmu,
	}, {
		.compatible = "google,gs401-cmu-peric1",
		.data = &peric1_cmu_data.cmu,
	}, {
		.compatible = "google,gs301-cmu-mfc",
		.data = &mfc_cmu_data.cmu,
	}, {
		.compatible = "google,gs401-cmu-mfc",
		.data = &mfc_cmu_data.cmu,
	}, {
	},
};

static const struct dev_pm_ops gs301_cmu_pm_ops = {
	RUNTIME_PM_OPS(exynos_arm64_cmu_suspend, exynos_arm64_cmu_resume, NULL)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				  pm_runtime_force_resume)
};

static struct platform_driver gs301_cmu_driver __refdata = {
	.driver	= {
		.name = "gs301-cmu",
		.of_match_table = gs301_cmu_of_match,
		.suppress_bind_attrs = true,
		.pm = pm_ptr(&gs301_cmu_pm_ops),
	},
	.probe = gs301_cmu_probe,
};

static int __init gs301_cmu_init(void)
{
	return platform_driver_register(&gs301_cmu_driver);
}
core_initcall(gs301_cmu_init);
