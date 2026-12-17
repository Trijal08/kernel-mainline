// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/console.h>
#include <linux/gpio/consumer.h>
#include <linux/hdmi.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/irq.h>
#include <linux/iopoll.h>
#include <linux/timer.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_vblank.h>
#include <drm/drm_mode.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_print.h>
#include <video/videomode.h>

#include "exynos_drm_fb.h"
#include "exynos_dpp.h"
#include "exynos_dpu_dma.h"
#include "exynos_drm_crtc.h"
#include "exynos_drm_dp.h"
#include "exynos_drm_drv.h"
#include "exynos_drm_plane.h"

#include "exynos9_decon.h"
#include "regs-decon9.h"

/*
 * Command-mode escape hatch: leaving the trigger armed makes the DECON re-send
 * the last frame on every TE, which is how this driver ran before one-shot.
 */
static bool decon_oneshot = true;
module_param_named(oneshot, decon_oneshot, bool, 0644);
MODULE_PARM_DESC(oneshot, "command mode: send one frame per commit");

/* PD : Porter-Duff */
enum decon_blend_pd_func {
	PD_FUNC_CLEAR = 0x0,
	PD_FUNC_COPY = 0x1,
	PD_FUNC_DESTINATION = 0x2,
	PD_FUNC_SOURCE_OVER = 0x3,
	PD_FUNC_DESTINATION_OVER = 0x4,
	PD_FUNC_SOURCE_IN = 0x5,
	PD_FUNC_DESTINATION_IN = 0x6,
	PD_FUNC_SOURCE_OUT = 0x7,
	PD_FUNC_DESTINATION_OUT = 0x8,
	PD_FUNC_SOURCE_A_TOP = 0x9,
	PD_FUNC_DESTINATION_A_TOP = 0xa,
	PD_FUNC_XOR = 0xb,
	PD_FUNC_PLUS = 0xc,
	PD_FUNC_USER_DEFINED = 0xd,
};

/*
 * ALPHA_MULT_SRC_SEL_ALPHA0 : ALPHA_MULT = WINx_ALPHA_0_F * WINx_ALPHA_0_F
 * ALPHA_MULT_SRC_SEL_ALPHA1 : ALPHA_MULT = WINx_ALPHA_1_F * WINx_ALPHA_0_F
 * ALPHA_MULT_SRC_SEL_AF     : ALPHA_MULT = Af (Foreground incoming pixel-alpha) * WINx_ALPHA_0_F
 * ALPHA_MULT_SRC_SEL_AB     : ALPHA_MULT = Ab (Background incoming pixel-alpha) * WINx_ALPHA_0_F
 */
enum decon_blend_alpha_mult_src {
	ALPHA_MULT_SRC_SEL_ALPHA0 = 0x0,
	ALPHA_MULT_SRC_SEL_ALPHA1 = 0x1,
	ALPHA_MULT_SRC_SEL_AF = 0x2,
	ALPHA_MULT_SRC_SEL_AB = 0x3,
};

enum decon_win_alpha_coef {
	BND_COEF_ZERO = 0x0,
	BND_COEF_ONE = 0x1,
	BND_COEF_AF = 0x2,
	BND_COEF_1_M_AF = 0x3,
	BND_COEF_AB = 0x4,
	BND_COEF_1_M_AB = 0x5,
	BND_COEF_PLANE_ALPHA0 = 0x6,
	BND_COEF_1_M_PLANE_ALPHA0 = 0x7,
	BND_COEF_PLANE_ALPHA1 = 0x8,
	BND_COEF_1_M_PLANE_ALPHA1 = 0x9,
	BND_COEF_ALPHA_MULT = 0xA,
	BND_COEF_1_M_ALPHA_MULT = 0xB,
};

enum decon_rgb_order {
	DECON_RGB = 0x0,
	DECON_GBR = 0x1,
	DECON_BRG = 0x2,
	DECON_BGR = 0x4,
	DECON_RBG = 0x5,
	DECON_GRB = 0x6,
};

enum decon_te_from {
	DECON_TE_FROM_DDI0 = 0,
	DECON_TE_FROM_DDI1 = 1,
	DECON_TE_FROM_DDI2 = 2,
	MAX_DECON_TE_FROM_DDI = 3,
};

struct decon_urgent {
	u32 rd_en;
	u32 rd_hi_thres;
	u32 rd_lo_thres;
	u32 rd_wait_cycle;
	u32 wr_en;
	u32 wr_hi_thres;
	u32 wr_lo_thres;
	bool dta_en;
	u32 dta_hi_thres;
	u32 dta_lo_thres;
};

struct decon_vendor_pps {
	unsigned int initial_xmit_delay;
	unsigned int initial_dec_delay;
	unsigned int scale_increment_interval;
	unsigned int final_offset;
};

#define IS_DECON0(decon_idx) ((decon_idx) & 1 ? 0 : 1)
#define IS_DSC0(dsc_idx) ((dsc_idx) & 1 ? 0 : 1)

struct decon_cal_info {
	u32 id;
	const char *name;
};

#define DECON_CAL_INFO(_type) [(_type)] = { .id = (_type), .name = #_type }

#define DECON_VIDEO_MODE_WIDTH_MIN 160
#define DECON_COMMAND_MODE_WIDTH_MIN 16
#define DECON_WIDTH_MAX 8192
#define DECON_HEIGHT_MIN 8
#define DECON_HEIGHT_MAX 8192

#ifndef MSEC
#define MSEC (1000)
#endif

/*
 * Windows in the shared bank. The window registers are strided 0x1000 apart
 * and the DECON's "win" region is 0xe000 long, so there are fourteen of them -
 * the same number the vendor hands out from its available_win_mask.
 */
#define MAX_WIN_PER_DECON 14

enum {
	DPUM_DECON0 = 0,
	DPUM_DECON1,

	DPUS0_DECON0,
	DPUS0_DECON1,

	DPUS1_DECON0,
	DPUS1_DECON1,

	MAX_EXYNOS910_DECON,
};

enum decon_idma_type {
	IDMA_GF0 = 0,
	IDMA_G0,
	IDMA_VG0,
	IDMA_G1,
	IDMA_GF1,
	IDMA_G2 = 5,
	IDMA_VG1,
	IDMA_G3,
	IOTF0,
	IOTF1,
	IDMA_NONE,
};

enum decon_fifo_mode {
	DECON_FIFO_00K = 0,
	DECON_FIFO_04K,
	DECON_FIFO_08K,
	DECON_FIFO_12K,
	DECON_FIFO_16K,
	DECON_FIFO_20K,
	DECON_FIFO_24K,
	DECON_FIFO_28K,
};

enum decon_dsc_path {
	DECON_DSC_NONE = 0x0,
	DECON0_DSC_ENC0 = 0x1,
	DECON1_DSC_ENC1 = 0x2,
	DECON0_DSCC_DSC_ENC01 = 0xB,
};

enum decon_outif_path {
	DECON0_OUTFIFO0_DSIMIF0 = 0x1,
	DECON0_OUTFIFO0_DSIMIF1 = 0x2,
	DECON0_SPLITTER_OUTFIFO01_DSIMIF01 = 0x3,
	DECON0_OUTFIFO0_DPIF = 0x8,
	DECON1_OUTFIFO0_DSIMIF = 0x1,
	DECON1_OUTFIFO0_DPIF = 0x8,
};

enum decon_connection {
	DECON0_OUT0_TO_DSIM0 = 0,
	DECON0_OUT1_TO_DSIM0 = 1,
	DECON1_OUT0_TO_DSIM0 = 2,

	DECON0_OUT0_TO_DSIM1 = 0,
	DECON0_OUT1_TO_DSIM1 = 1,
	DECON1_OUT0_TO_DSIM1 = 2,

	DECON0_OUT0_TO_DP = 0,
	DECON1_OUT0_TO_DP = 1,
};

/*
 * Per-SoC DECON register offsets (1:1-remappable registers only); see the
 * exynos910_reg_offsets / gs301_reg_offsets tables further down for the values
 * and the rationale.
 */
struct decon_reg_offsets {
	u32 global_control;
	u32 shadow_reg_update_req;
	u32 interrupt_enable;
	u32 interrupt_pending;
	u32 extra_interrupt_enable;
	u32 extra_interrupt_pending;
	u32 blender_bg_image_size_0;
	u32 outfifo_size_control_0;
};

/* Active SoC's register offsets, set from the match data in decon_probe(). */
static const struct decon_reg_offsets *decon_regoff;

static void __iomem *regs_decon[MAX_EXYNOS910_DECON];
static inline uint32_t decon_read(u32 idx, u32 offset)
{
	return readl(regs_decon[idx] + offset);
}
static inline void decon_write(u32 idx, u32 offset, u32 val)
{
	writel(val, regs_decon[idx] + offset);
}
static inline void decon_write_mask(u32 idx, u32 offset, u32 val, u32 mask)
{
	uint32_t old = decon_read(idx, offset);
	val = (val & mask) | (old & ~mask);
	decon_write(idx, offset, val);
}

static void __iomem *regs_decon_con[MAX_EXYNOS910_DECON];
static inline uint32_t decon_con_read(u32 idx, u32 offset)
{
	return readl(regs_decon_con[idx] + offset);
}
static inline void decon_con_write(u32 idx, u32 offset, u32 val)
{
	writel(val, regs_decon_con[idx] + offset);
}
static inline void decon_con_write_mask(u32 idx, u32 offset, u32 val, u32 mask)
{
	uint32_t old = decon_con_read(idx, offset);
	val = (val & mask) | (old & ~mask);
	decon_con_write(idx, offset, val);
}
static void __iomem *regs_decon_global[MAX_EXYNOS910_DECON];
static inline uint32_t decon_global_read(u32 idx, u32 offset)
{
	return readl(regs_decon_global[idx] + offset);
}
static inline void decon_global_write(u32 idx, u32 offset, u32 val)
{
	writel(val, regs_decon_global[idx] + offset);
}
static inline void decon_global_write_mask(u32 idx, u32 offset, u32 val,
					   u32 mask)
{
	uint32_t old = decon_global_read(idx, offset);
	val = (val & mask) | (old & ~mask);
	decon_global_write(idx, offset, val);
}
static void __iomem *regs_win[MAX_EXYNOS910_DECON * MAX_WIN_PER_DECON];
static inline uint32_t win_read(u32 idx, u32 offset)
{
	return readl(regs_win[idx] + offset);
}
static inline void win_write(u32 idx, u32 offset, u32 val)
{
	writel(val, regs_win[idx] + offset);
}
static inline void win_write_mask(u32 idx, u32 offset, u32 val, u32 mask)
{
	uint32_t old = win_read(idx, offset);
	val = (val & mask) | (old & ~mask);
	win_write(idx, offset, val);
}
static void __iomem *regs_winctrl[MAX_EXYNOS910_DECON * MAX_WIN_PER_DECON];
static inline uint32_t winctrl_read(u32 idx, u32 offset)
{
	return readl(regs_winctrl[idx] + offset);
}
static inline uint32_t winctrl_read_mask(u32 idx, u32 offset, u32 mask)
{
	uint32_t val = winctrl_read(idx, offset);
	val &= (mask);
	return val;
}
static inline void winctrl_write(u32 idx, u32 offset, u32 val)
{
	writel(val, regs_winctrl[idx] + offset);
}
static inline void winctrl_write_mask(u32 idx, u32 offset, u32 val, u32 mask)
{
	uint32_t old = winctrl_read(idx, offset);
	val = (val & mask) | (old & ~mask);
	winctrl_write(idx, offset, val);
}

#define to_regwin_idx(decon_idx, win_idx) \
	((decon_idx) * MAX_WIN_PER_DECON + (win_idx))

static inline u32 decon_reg_dmaid2chmap(u32 dma_id)
{
	switch (dma_id) {
	case 0:
		return IDMA_GF0;
	case 1:
		return IDMA_G0;
	case 2:
		return IDMA_G1;
	case 3:
		return IDMA_GF1;
	case 4:
		return IDMA_VG0;
	case 5:
		return IDMA_G2;
	case 6:
		return IDMA_VG1;
	case 7:
		return IDMA_G3;
	default:
		return IDMA_NONE;
	}
}

static void decon_reg_set_window_channel(u32 decon_idx, u32 win_idx, u32 dma_id)
{
	u32 val, mask;
	u32 ch_type = decon_reg_dmaid2chmap(dma_id);

	val = WIN_CHMAP_F(1, ch_type);
	mask = WIN_CHMAP_MASK(1);
	winctrl_write_mask(to_regwin_idx(decon_idx, win_idx),
			   DATA_PATH_CONTROL_WIN, val, mask);
}

/*
 * argb_color : 32-bit
 * A[31:24] - R[23:16] - G[15:8] - B[7:0]
 */
static void decon_reg_set_window_colormap(u32 decon_idx, u32 win_idx,
					  u32 argb_color)
{
	u32 val, mask;
	u32 mc_alpha = 0, mc_red = 0;
	u32 mc_green = 0, mc_blue = 0;

	mc_alpha = (argb_color >> 24) & 0xFF;
	mc_red = (argb_color >> 16) & 0xFF;
	mc_green = (argb_color >> 8) & 0xFF;
	mc_blue = (argb_color >> 0) & 0xFF;

	val = WIN_MAPCOLOR_A_F(mc_alpha) | WIN_MAPCOLOR_R_F(mc_red);
	mask = WIN_MAPCOLOR_A_MASK | WIN_MAPCOLOR_R_MASK;
	win_write_mask(to_regwin_idx(decon_idx, win_idx), WIN_COLORMAP_0, val,
		       mask);

	val = WIN_MAPCOLOR_G_F(mc_green) | WIN_MAPCOLOR_B_F(mc_blue);
	mask = WIN_MAPCOLOR_G_MASK | WIN_MAPCOLOR_B_MASK;
	win_write_mask(to_regwin_idx(decon_idx, win_idx), WIN_COLORMAP_1, val,
		       mask);
}

/* ALPHA_MULT selection used in (a',b',c',d') coefficient */
static void decon_reg_set_win_alpha_mult(u32 decon_idx, u32 win_idx,
					 enum decon_blend_alpha_mult_src a_sel)
{
	u32 val, mask;

	val = WIN_ALPHA_MULT_SRC_SEL_F(a_sel);
	mask = WIN_ALPHA_MULT_SRC_SEL_MASK;
	win_write_mask(to_regwin_idx(decon_idx, win_idx), WIN_CONTROL_0, val,
		       mask);
}

static void decon_reg_set_win_func(u32 decon_idx, u32 win_idx,
				   enum decon_blend_pd_func pd_func)
{
	u32 val, mask;

	val = WIN_FUNC_F(pd_func);
	mask = WIN_FUNC_MASK;
	win_write_mask(to_regwin_idx(decon_idx, win_idx), WIN_CONTROL_0, val,
		       mask);
}

static void decon_reg_set_win_sub_coeff(u32 decon_idx, u32 win_idx, u32 fgd,
					u32 bgd, u32 fga, u32 bga)
{
	u32 val, mask;

	/*
	 * [ Blending Equation ]
	 * Color : Cr = (a x Cf) + (b x Cb)  <Cf=FG pxl_C, Cb=BG pxl_C>
	 * Alpha : Ar = (c x Af) + (d x Ab)  <Af=FG pxl_A, Ab=BG pxl_A>
	 *
	 * [ User-defined ]
	 * a' = WINx_FG_ALPHA_D_SEL : Af' that is multiplied by FG Pixel Color
	 * b' = WINx_BG_ALPHA_D_SEL : Ab' that is multiplied by BG Pixel Color
	 * c' = WINx_FG_ALPHA_A_SEL : Af' that is multiplied by FG Pixel Alpha
	 * d' = WINx_BG_ALPHA_A_SEL : Ab' that is multiplied by BG Pixel Alpha
	 */

	val = (WIN_FG_ALPHA_D_SEL_F(fgd) | WIN_BG_ALPHA_D_SEL_F(bgd) |
	       WIN_FG_ALPHA_A_SEL_F(fga) | WIN_BG_ALPHA_A_SEL_F(bga));
	mask = (WIN_FG_ALPHA_D_SEL_MASK | WIN_BG_ALPHA_D_SEL_MASK |
		WIN_FG_ALPHA_A_SEL_MASK | WIN_BG_ALPHA_A_SEL_MASK);
	win_write_mask(to_regwin_idx(decon_idx, win_idx), WIN_CONTROL_1, val,
		       mask);
}

static void decon_reg_set_win_plane_alpha(u32 decon_idx, u32 win_idx, u32 a0,
					  u32 a1)
{
	u32 val, mask;

	val = WIN_ALPHA1_F(a1) | WIN_ALPHA0_F(a0);
	mask = WIN_ALPHA1_MASK | WIN_ALPHA0_MASK;
	win_write_mask(to_regwin_idx(decon_idx, win_idx), WIN_CONTROL_0, val,
		       mask);
}

static void decon_reg_set_win_blend_config(u32 decon_idx, u32 win_idx,
					   struct decon_win_config *config)
{
	enum decon_blend_pd_func pd_func = PD_FUNC_USER_DEFINED;
	u32 af_d = BND_COEF_ONE, ab_d = BND_COEF_ZERO, af_a = BND_COEF_ONE,
	    ab_a = BND_COEF_ZERO;

	switch (config->blend_mode) {
	case DECON_BLENDING_COVERAGE:
		af_d = BND_COEF_ALPHA_MULT;
		ab_d = BND_COEF_1_M_ALPHA_MULT;
		af_a = BND_COEF_ALPHA_MULT;
		ab_a = BND_COEF_1_M_ALPHA_MULT;
		break;
	case DECON_BLENDING_PREMULT:
		af_d = BND_COEF_PLANE_ALPHA0;
		ab_d = BND_COEF_1_M_ALPHA_MULT;
		af_a = BND_COEF_PLANE_ALPHA0;
		ab_a = BND_COEF_1_M_ALPHA_MULT;
		break;
	case DECON_BLENDING_NONE:
		pd_func = PD_FUNC_COPY;
		pr_debug("%s:%d none blending mode\n", __func__, __LINE__);
		break;
	default:
		pr_warn("%s:%d undefined blending mode\n", __func__, __LINE__);
		break;
	}

	/* We use 'ALPHA_MULT_SRC_SEL_AF' alpha mode only */
	decon_reg_set_win_alpha_mult(decon_idx, win_idx, ALPHA_MULT_SRC_SEL_AF);
	decon_reg_set_win_plane_alpha(decon_idx, win_idx, config->alpha, 0x00);
	decon_reg_set_win_func(decon_idx, win_idx, pd_func);
	if (pd_func == PD_FUNC_USER_DEFINED)
		decon_reg_set_win_sub_coeff(decon_idx, win_idx, af_d, ab_d,
					    af_a, ab_a);
}

static inline u32 win_start_pos(int x, int y)
{
	return (WIN_STRPTR_Y_F(y) | WIN_STRPTR_X_F(x));
}

static inline u32 win_end_pos(int x, int y, u32 w, u32 h)
{
	return (WIN_ENDPTR_Y_F(y + h - 1) | WIN_ENDPTR_X_F(x + w - 1));
}

static void decon_reg_set_window_enable_colormap(u32 decon_idx, u32 win_idx,
						 u32 en)
{
	u32 val, mask;

	val = en ? ~0 : 0;
	mask = WIN_MAPCOLOR_EN_F(0);
	winctrl_write_mask(to_regwin_idx(decon_idx, win_idx),
			   DATA_PATH_CONTROL_WIN, val, mask);
}

/* Decon window setting procedure
 *
 * 1. decon_reg_clear_window_update_req()
 * 2. decon_reg_set_window_config()
 * 3. decon_reg_set_window_enable()
 * 4. decon_reg_set_window_update_req()
 */

static void decon_reg_set_window_enable(u32 decon_idx, u32 win_idx, u32 dma_id)
{
	u32 mask;

	decon_reg_set_window_channel(decon_idx, win_idx, dma_id);
	mask = WIN_EN_F(0);
	winctrl_write_mask(to_regwin_idx(decon_idx, win_idx),
			   DATA_PATH_CONTROL_WIN, ~0, mask);
}

static void decon_reg_set_window_disable(u32 decon_idx, u32 win_idx)
{
	u32 mask;

	mask = WIN_EN_F(0);
	winctrl_write_mask(to_regwin_idx(decon_idx, win_idx),
			   DATA_PATH_CONTROL_WIN, 0, mask);
	decon_reg_set_window_channel(decon_idx, win_idx, IDMA_GF0);
}

static void decon_reg_set_window_config(u32 decon_idx, u32 win_idx,
					struct decon_win_config *config)
{
	u32 start_pos = win_start_pos(config->x, config->y);
	u32 end_pos = win_end_pos(config->x, config->y, config->w, config->h);

	win_write(to_regwin_idx(decon_idx, win_idx), WIN_START_POSITION,
		  start_pos);
	win_write(to_regwin_idx(decon_idx, win_idx), WIN_END_POSITION, end_pos);
	win_write(to_regwin_idx(decon_idx, win_idx), WIN_START_TIME_CONTROL,
		  config->start_time);

	decon_reg_set_window_enable_colormap(decon_idx, win_idx,
					     config->color_map.en);
	decon_reg_set_window_colormap(decon_idx, win_idx,
				      config->color_map.val);

	decon_reg_set_win_blend_config(decon_idx, win_idx, config);
}

static void decon_reg_clear_window_config(u32 decon_idx, u32 win_idx)
{
	win_write(to_regwin_idx(decon_idx, win_idx), WIN_CONTROL_0, 0);
	win_write(to_regwin_idx(decon_idx, win_idx), WIN_CONTROL_1, 0);

	win_write(to_regwin_idx(decon_idx, win_idx), WIN_START_POSITION, 0);
	win_write(to_regwin_idx(decon_idx, win_idx), WIN_END_POSITION, 0);
	win_write(to_regwin_idx(decon_idx, win_idx), WIN_START_TIME_CONTROL, 0);
}

static void decon_reg_set_window_update_req(u32 decon_idx, u32 win_idx)
{
	u32 mask;

	mask = SHD_UP_REQ;
	winctrl_write_mask(to_regwin_idx(decon_idx, win_idx), UPDATE_REQ_WIN,
			   ~0, mask);
}

static u32 decon_reg_get_window_status(u32 decon_idx, u32 win_idx)
{
	/* FIXME: Due to HW restrictions, cannot use to the shadow register
	 * of winctrl(WINx_EN_F bit) in auto9. As an alternative, use the
	 * WIN_END_POSITION value to check the status.
	 */
	return win_read(to_regwin_idx(decon_idx, win_idx),
			WIN_END_POSITION + WIN_SHD_OFFSET) ?
		       1 :
		       0;
}

static int decon_reg_reset(u32 decon_idx)
{
	int tries;

	decon_write_mask(decon_idx, decon_regoff->global_control, ~0,
			 GLOBAL_CONTROL_SRESET);
	for (tries = 2000; tries; --tries) {
		if (~decon_read(decon_idx, decon_regoff->global_control) &
		    GLOBAL_CONTROL_SRESET)
			break;
		udelay(10);
	}

	if (!tries) {
		pr_err("failed to reset Decon\n");
		return -EBUSY;
	}

	return 0;
}

static void __decon_reg_set_enable(u32 decon_idx)
{
	u32 val, mask;

	val = ~0;
	mask = (GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F);
	decon_write_mask(decon_idx, decon_regoff->global_control, val, mask);
}

static void __decon_reg_set_disable(u32 decon_idx)
{
	u32 val, mask;

	val = 0;
	mask = (GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F);
	decon_write_mask(decon_idx, decon_regoff->global_control, val, mask);
}

static void decon_reg_set_disable_per_frame(u32 decon_idx)
{
	decon_write_mask(decon_idx, decon_regoff->global_control, 0,
			 GLOBAL_CONTROL_DECON_EN_F);
}

static void decon_reg_set_operation_mode(u32 decon_idx, enum decon_op_mode mode)
{
	u32 val, mask;

	mask = GLOBAL_CONTROL_OPERATION_MODE_F;

	if (mode == DECON_MIPI_COMMAND_MODE)
		val = GLOBAL_CONTROL_OPERATION_MODE_CMD_F;
	else
		val = GLOBAL_CONTROL_OPERATION_MODE_VIDEO_F;

	decon_write_mask(decon_idx, decon_regoff->global_control, val, mask);
}

static void decon_reg_set_blender_bg_image_size(u32 decon_idx, u32 width,
						u32 height)
{
	u32 val, mask;

	val = BLENDER_BG_HEIGHT_F(height) | BLENDER_BG_WIDTH_F(width);
	mask = BLENDER_BG_HEIGHT_MASK | BLENDER_BG_WIDTH_MASK;
	decon_write_mask(decon_idx, decon_regoff->blender_bg_image_size_0, val, mask);
}

static u32 decon_reg_get_run_status(u32 decon_idx)
{
	u32 val;

	val = decon_read(decon_idx, decon_regoff->global_control);
	if (val & GLOBAL_CONTROL_RUN_STATUS)
		return 1;

	return 0;
}

static int decon_reg_wait_run_status_timeout(u32 decon_idx,
					     unsigned long timeout)
{
	u32 val;
	int ret;

	ret = read_poll_timeout_atomic(decon_reg_get_run_status, val, val, 100,
				       timeout, false, decon_idx);
	if (ret)
		pr_err("decon%u wait timeout decon run status(%u)\n", decon_idx,
		       val);

	return ret;
}

/* Determine that DECON is perfectly shuttled off through
 * checking this function
 */
static int decon_reg_wait_run_is_off_timeout(u32 decon_idx,
					     unsigned long timeout)
{
	u32 val;
	int ret;

	ret = read_poll_timeout_atomic(decon_reg_get_run_status, val, !val, 100,
				       timeout, false, decon_idx);
	if (ret)
		pr_err("decon%u wait timeout decon run is shut-off(%u)\n",
		       decon_idx, val);

	return ret;
}

/*
 * API is considering real possible Display Scenario
 * such as following examples
 *  < Single display >
 *  < Dual/Triple display >
 *  < Dual display + DP >
 *
 * Modify/add configuration cases if necessary
 * "Resource Confliction" will happen if enabled simultaneously
 *
 * it's in EVT1
 * Total of SRAM = 28k (4k * 7ea)
 *  DECON0 + DECON1 <= under 28k
 * The SRAM should be combinated in accordance with the scenario
 * without "resource conflicts"
 *
 * DECON0 : ~5k (DSC supported dual DSI and dual DSC)
 * DECON1 : ~3k (not supported dual DSI and      DSC)
 *
 *   OF0    OF1    CAPA
 *  SRAM0  SRAM0    2K (Shared)
 *  SRAM1  SRAM4    4K
 *  SRAM2  SRAM5    4K
 *  SRAM3  SRAM6    4K
 */
static void decon_reg_set_sram_share(u32 decon_idx,
				     enum decon_fifo_mode fifo_mode)
{
	u32 val = 0;
	u32 id = IS_DECON0(decon_idx) ? 0 : 1;

	switch (fifo_mode) {
	case DECON_FIFO_04K:
		if (id == 0)
			val = SRAM0_SHARE_ENABLE_F;
		else
			val = SRAM1_SHARE_ENABLE_F;
		break;
	case DECON_FIFO_08K:
		if (id == 0)
			val = SRAM1_SHARE_ENABLE_F | SRAM4_SHARE_ENABLE_F;
		else
			val = SRAM2_SHARE_ENABLE_F | SRAM5_SHARE_ENABLE_F;
		break;
	case DECON_FIFO_12K:
		if (id == 0)
			val = SRAM1_SHARE_ENABLE_F | SRAM4_SHARE_ENABLE_F |
			      SRAM0_SHARE_ENABLE_F;
		else
			val = SRAM3_SHARE_ENABLE_F | SRAM6_SHARE_ENABLE_F |
			      SRAM0_SHARE_ENABLE_F;
		break;
	case DECON_FIFO_16K:
		if (id == 0)
			val = SRAM1_SHARE_ENABLE_F | SRAM4_SHARE_ENABLE_F |
			      SRAM2_SHARE_ENABLE_F | SRAM5_SHARE_ENABLE_F;
		else
			val = SRAM2_SHARE_ENABLE_F | SRAM5_SHARE_ENABLE_F |
			      SRAM3_SHARE_ENABLE_F | SRAM6_SHARE_ENABLE_F;
		break;
	case DECON_FIFO_20K:
		if (id == 0)
			val = SRAM1_SHARE_ENABLE_F | SRAM4_SHARE_ENABLE_F |
			      SRAM3_SHARE_ENABLE_F | SRAM6_SHARE_ENABLE_F |
			      SRAM0_SHARE_ENABLE_F;
		else
			val = SRAM2_SHARE_ENABLE_F | SRAM5_SHARE_ENABLE_F |
			      SRAM3_SHARE_ENABLE_F | SRAM6_SHARE_ENABLE_F |
			      SRAM0_SHARE_ENABLE_F;
		break;
	case DECON_FIFO_24K:
		if (id == 0)
			val = SRAM0_SHARE_ENABLE_F | SRAM4_SHARE_ENABLE_F |
			      SRAM2_SHARE_ENABLE_F | SRAM5_SHARE_ENABLE_F |
			      SRAM3_SHARE_ENABLE_F | SRAM6_SHARE_ENABLE_F;
		else
			val = SRAM1_SHARE_ENABLE_F | SRAM4_SHARE_ENABLE_F |
			      SRAM2_SHARE_ENABLE_F | SRAM5_SHARE_ENABLE_F |
			      SRAM3_SHARE_ENABLE_F | SRAM6_SHARE_ENABLE_F;
		break;
	case DECON_FIFO_28K:
		val = ALL_SRAM_SHARE_ENABLE;
		break;
	case DECON_FIFO_00K:
		val = ALL_SRAM_SHARE_DISABLE;
		break;
	default:
		break;
	}

	decon_write(decon_idx, SRAM_SHARE_ENABLE, val);
}

static void decon_reg_set_outfifo_size_ctl0(u32 decon_idx, u32 width,
					    u32 height)
{
	u32 val;
	u32 th, mask;

	/* OUTFIFO_0 */
	val = OUTFIFO_HEIGHT_F(height) | OUTFIFO_WIDTH_F(width);
	mask = OUTFIFO_HEIGHT_MASK | OUTFIFO_WIDTH_MASK;
	decon_write(decon_idx, decon_regoff->outfifo_size_control_0, val);

	/* may be implemented later by considering 1/2H transfer */
	th = OUTFIFO_TH_1H_F; /* 1H transfer */
	mask = OUTFIFO_TH_MASK;
	decon_write_mask(decon_idx, OUTFIFO_TH_CONTROL_0, th, mask);
}

static void decon_reg_set_outfifo_rgb_order(u32 decon_idx,
					    enum decon_rgb_order order)
{
	u32 val, mask;

	val = OUTFIFO_PIXEL_ORDER_SWAP_F(order);
	mask = OUTFIFO_PIXEL_ORDER_SWAP_MASK;
	decon_write_mask(decon_idx, OUTFIFO_DATA_ORDER_CONTROL, val, mask);
}

static void decon_reg_clear_interrupt_all(u32 decon_idx)
{
	u32 mask;

	mask = (DPU_FRAME_DONE_INT_EN | DPU_FRAME_START_INT_EN);
	decon_write_mask(decon_idx, decon_regoff->interrupt_pending, ~0, mask);

	mask = (DPU_RESOURCE_CONFLICT_INT_EN | DPU_TIME_OUT_INT_EN);
	decon_write_mask(decon_idx, decon_regoff->extra_interrupt_pending, ~0, mask);
}

static void decon_reg_set_dsc_path(u32 decon_idx, enum decon_dsc_path dpath)
{
	u32 mask;

	mask = DSC_PATH_MASK;

	decon_write_mask(decon_idx, DATA_PATH_CONTROL_2, DSC_PATH_F(dpath),
			 mask);
}

static void decon_reg_set_outif_path(u32 decon_idx, enum decon_outif_path opath)
{
	u32 mask;

	mask = OUTIF_PATH_MASK;

	decon_write_mask(decon_idx, DATA_PATH_CONTROL_2, OUTIF_PATH_F(opath),
			 mask);
}

/*  <SEL_ATB relation between DECON and DPTX>
DPUM ATB0 DP0_SST1
     ATB1 DP0_SST2
     ATB2 X(non wired)
     ATB3 X(non wired)
DPUS0 ATB0 DP0_SST3
      ATB1 DP0_SST4
      ATB2 DP1_SST1
      ATB3 DP1_SST2
DPUS1 ATB0 DP1_SST3
      ATB1 DP1_SST4
      ATB2 X(non wired)
      ATB3 X(non wired) */
static u32 decon_reg_get_sel_atb(u32 decon_idx, enum decon_out_type out_type)
{
	u32 sel_atb =
		0x4; /* The ATB reset value is 0x4.(DP does not drive any ATB path) */

	switch (out_type) {
	case DECON_OUT_DP0_SST1:
	case DECON_OUT_DP0_SST3:
	case DECON_OUT_DP1_SST3:
		sel_atb = 0x0;
		break;
	case DECON_OUT_DP0_SST2:
	case DECON_OUT_DP0_SST4:
	case DECON_OUT_DP1_SST4:
		sel_atb = 0x1;
		break;
	case DECON_OUT_DP1_SST1:
		sel_atb = 0x2;
		break;
	case DECON_OUT_DP1_SST2:
		sel_atb = 0x3;
		break;
	default:
		pr_err("decon %u, invalid out_type = %#x\n", decon_idx,
		       out_type);
		break;
	}

	return DP_CONNECTION_SEL_ATB_F(sel_atb);
}

static void decon_reg_set_output(u32 decon_idx, enum decon_out_type out_type)
{
	u32 con_ctrl, out_if, sel_if, sel_atb = 0x4; /* IF: Interface */

	if (out_type & DECON_OUT_DSI) {
		if (decon_idx > DPUM_DECON1)
			return;

		if (out_type & DECON_OUT_DSI0) {
			if (IS_DECON0(decon_idx)) {
				/*
				 * DSIM can be connected with any DSIMIF.
				 * Below two combinations are possible.
				 * 1. OUT0 + OUTFIFO0_DSIMIF0
				 * 2. OUT1 + OUTFIFO0_DSIMIF1
				 */
				out_if = DECON0_OUTFIFO0_DSIMIF0;
				sel_if = DECON0_OUT0_TO_DSIM0;
			} else {
				out_if = DECON1_OUTFIFO0_DSIMIF;
				sel_if = DECON1_OUT0_TO_DSIM0;
			}
			con_ctrl = DSIM0_CONNECTION_CONTROL;

			decon_reg_set_outif_path(decon_idx, out_if);
			decon_con_write_mask(decon_idx, con_ctrl, sel_if,
					     DSIM_CONNECTION_DSIM_MASK);
		}
		if (out_type & DECON_OUT_DSI1) {
			if (IS_DECON0(decon_idx)) {
				/*
				 * DSIM can be connected with any DSIMIF.
				 * Below two combinations are possible.
				 * 1. OUT0 + OUTFIFO0_DSIMIF0
				 * 2. OUT1 + OUTFIFO0_DSIMIF1
				 */
				out_if = DECON0_OUTFIFO0_DSIMIF1;
				sel_if = DECON0_OUT1_TO_DSIM1;
			} else {
				out_if = DECON1_OUTFIFO0_DSIMIF;
				sel_if = DECON1_OUT0_TO_DSIM1;
			}
			con_ctrl = DSIM1_CONNECTION_CONTROL;

			decon_reg_set_outif_path(decon_idx, out_if);
			decon_con_write_mask(decon_idx, con_ctrl, sel_if,
					     DSIM_CONNECTION_DSIM_MASK);
		}
	}

	if (out_type & DECON_OUT_DP) {
		sel_atb = decon_reg_get_sel_atb(decon_idx, out_type);

		if (IS_DECON0(decon_idx)) {
			out_if = DECON0_OUTFIFO0_DPIF;
			sel_if = DP_CONNECTION_SEL_F(DECON0_OUT0_TO_DP) |
				 sel_atb;
			con_ctrl = DP0_CONNECTION_CONTROL_0;
		} else {
			out_if = DECON1_OUTFIFO0_DPIF;
			sel_if = DP_CONNECTION_SEL_F(DECON1_OUT0_TO_DP) |
				 sel_atb;
			con_ctrl = DP1_CONNECTION_CONTROL_0;
		}

		decon_reg_set_outif_path(decon_idx, out_if);
		decon_con_write_mask(decon_idx, con_ctrl, sel_if,
				     DP_CONNECTION_SEL_MASK |
					     DP_CONNECTION_SEL_ATB_MASK);
	}
}

static void decon_reg_set_te(u32 decon_idx, struct decon_mode mode,
			     enum decon_set_trig trig)
{
	u32 val, mask;

	if (mode.op_mode == DECON_VIDEO_MODE)
		return;

	if (mode.te_mode == DECON_SW_TRIG) {
		val = (trig == DECON_TRIG_UNMASK) ? SW_TRIG_EN : 0;
		mask = HW_TRIG_EN | SW_TRIG_EN;
	} else { /* DECON_HW_TRIG */
		val = (trig == DECON_TRIG_UNMASK) ? HW_TRIG_EN :
						    HW_TRIG_MASK_DECON;
		mask = HW_TRIG_EN | HW_TRIG_MASK_DECON;
	}

	decon_write_mask(decon_idx, HW_SW_TRIG_CONTROL, val, mask);
}

static void decon_reg_set_update_req_global(u32 decon_idx)
{
	decon_global_write_mask(decon_idx, decon_regoff->shadow_reg_update_req, ~0,
				SHADOW_REG_UPDATE_REQ_GLOBAL);
}

static void decon_reg_set_interrupt(u32 decon_idx, u32 en)
{
	u32 val, mask;

	decon_reg_clear_interrupt_all(decon_idx);

	if (en) {
		val = (DPU_FRAME_DONE_INT_EN | DPU_FRAME_START_INT_EN |
		       DPU_EXTRA_INT_EN | DPU_INT_EN);

		decon_write_mask(decon_idx, decon_regoff->interrupt_enable, val,
				 INTERRUPT_ENABLE_MASK);
		pr_debug("decon %u, interrupt val = %x\n", decon_idx, val);

		val = (DPU_RESOURCE_CONFLICT_INT_EN | DPU_TIME_OUT_INT_EN);
		decon_write(decon_idx, decon_regoff->extra_interrupt_enable, val);
	} else {
		mask = (DPU_EXTRA_INT_EN | DPU_INT_EN);
		decon_write_mask(decon_idx, decon_regoff->interrupt_enable, 0, mask);
	}
}

static u32 decon_reg_clear_extra_interrupt(u32 decon_idx)
{
	u32 reg = decon_regoff->extra_interrupt_pending;
	u32 val = decon_read(decon_idx, reg);

	if (val & DPU_RESOURCE_CONFLICT_INT_PEND) {
		decon_write(decon_idx, reg, DPU_RESOURCE_CONFLICT_INT_PEND);
		pr_warn("decon%u INFO0: SRAM_RSC & DSC = 0x%x\n", decon_idx,
			decon_read(decon_idx, RESOURCE_OCCUPANCY_INFO_0));
		pr_warn("decon%u INFO1: DMA_CH_RSC= 0x%x\n", decon_idx,
			decon_read(decon_idx, RESOURCE_OCCUPANCY_INFO_1));
		pr_warn("decon%u INFO2: WIN_RSC= 0x%x\n", decon_idx,
			decon_read(decon_idx, RESOURCE_OCCUPANCY_INFO_2));
	}

	/*
	 * Timeout interrupt is occurred when aclk counter is over
	 * 'DECONx_TIME_OUT_VALUE'.
	 * This counter value is reset by FRAME_DONE signal
	 */
	if (val & DPU_TIME_OUT_INT_PEND) {
		decon_write(decon_idx, reg, DPU_TIME_OUT_INT_PEND);
		pr_warn("decon%u time out interrupt occured!\n", decon_idx);
		pr_warn("decon%u maybe stuck now!\n", decon_idx);
	}

	return val;
}

static u32 decon_reg_clear_interrupt(u32 decon_idx, enum decon_irq irq)
{
	u32 pending_val = decon_read(decon_idx, decon_regoff->interrupt_pending);

	if (irq == DECON_IRQ_FS && (pending_val & DPU_FRAME_START_INT_PEND)) {
		/* Clear Interrupt */
		decon_write(decon_idx, decon_regoff->interrupt_pending,
			    DPU_FRAME_START_INT_PEND);
	}

	if (irq == DECON_IRQ_FD && (pending_val & DPU_FRAME_DONE_INT_PEND)) {
		/* Clear Interrupt */
		decon_write(decon_idx, decon_regoff->interrupt_pending,
			    DPU_FRAME_DONE_INT_PEND);
	}

	if (irq == DECON_IRQ_EXT && (pending_val & DPU_EXTRA_INT_PEND)) {
		/* Clear Interrupt */
		decon_write(decon_idx, decon_regoff->interrupt_pending, DPU_EXTRA_INT_PEND);
		decon_reg_clear_extra_interrupt(decon_idx);
	}

	return pending_val;
}

#define SHADOW_UPDATE_TIMEOUT (50 * 1000)

static u32 decon_reg_get_window_update_req(u32 decon_idx, u32 win_idx)
{
	return winctrl_read_mask(to_regwin_idx(decon_idx, win_idx),
				 UPDATE_REQ_WIN, SHD_UP_REQ);
}

static void decon_reg_set_bpc(u32 decon_idx, u32 bpc)
{
	u32 val;

	val = (bpc == 10) ? GLOBAL_CONTROL_TEN_BPC_MODE_F : 0;

	decon_write_mask(decon_idx, decon_regoff->global_control, val,
			 GLOBAL_CONTROL_TEN_BPC_MODE_MASK);
}

static int decon_reg_set_config(u32 decon_idx, struct decon_config config)
{
	enum decon_rgb_order rgb_order = DECON_RGB;

	/* OUTFIFO_PIXEL_ORDER_SWAP_F
	  * Use DECON_BGR at raw image transfer to DSIM.
	  * Use DECON_RGB at compressed stream tranfer to DSIM.
	  * Use DECON_RGB at DP connection.
	  *
	  * TODO : if DSC feature added, code must be modified like this.
	  * if((config->out_type & DECON_OUT_DSI) && (DSC==DISABLE))
	  *	rgb_order = DECON_BGR;
	  * else
	  *	rgb_order = DECON_RGB;
	 */
	if (config.out_type & DECON_OUT_DSI)
		rgb_order = DECON_BGR;

	decon_reg_set_operation_mode(decon_idx, config.mode.op_mode);
	decon_reg_set_blender_bg_image_size(decon_idx,
					    (config.mode.dsi_mode ==
					     DSI_MODE_DUAL_DSI) ?
						    (config.image_width * 2) :
						    config.image_width,
					    config.image_height);
	decon_reg_set_bpc(decon_idx, config.out_bpc);
	decon_reg_clear_interrupt_all(decon_idx);
	decon_reg_set_outfifo_size_ctl0(decon_idx, config.image_width,
					config.image_height);
	decon_reg_set_sram_share(decon_idx, DECON_FIFO_08K);

	decon_reg_set_outfifo_rgb_order(decon_idx, rgb_order);
	decon_reg_set_output(decon_idx, config.out_type);

	return 0;
}

static int decon_reg_set_enable(u32 decon_idx, struct decon_config config)
{
	int ret = 0;

	decon_reg_set_config(decon_idx, config);
	// if (config.dsc.enable)
	//	decon_reg_set_dsc(decon_idx, config.dsc);
	// else
	decon_reg_set_dsc_path(decon_idx, DECON_DSC_NONE);
	__decon_reg_set_enable(decon_idx);
	decon_reg_set_update_req_global(decon_idx);
	decon_reg_wait_run_status_timeout(decon_idx, 20 * 1000);
	decon_reg_set_te(decon_idx, config.mode, DECON_TRIG_UNMASK);

	return ret;
}

static int decon_reg_set_disable(u32 decon_idx, struct decon_mode mode)
{
	int ret = 0;
	const int timeout_value = 1000 / 60 * 12 / 10 + 5;

	if (!decon_reg_get_run_status(decon_idx)) {
		pr_info("already IDLE status\n");
		return 0;
	}

	decon_reg_set_te(decon_idx, mode, DECON_TRIG_MASK);

	decon_reg_set_disable_per_frame(decon_idx);
	decon_reg_set_update_req_global(decon_idx);

	ret = decon_reg_wait_run_is_off_timeout(decon_idx,
						timeout_value * MSEC);
	if (!ret) {
		decon_reg_reset(decon_idx);
		return 0;
	} else {
		__decon_reg_set_disable(decon_idx);
		decon_reg_set_update_req_global(decon_idx);

		ret = decon_reg_wait_run_is_off_timeout(decon_idx,
							timeout_value * MSEC);
		decon_reg_clear_interrupt_all(decon_idx);
	}

	return ret;
}

static void decon_reg_enable_window(u32 decon_idx, u32 win_idx,
				    struct decon_win_config *config)
{
	if (!config) {
		pr_err("window%d config is NULL\n", win_idx);
		return;
	}

	decon_reg_set_window_config(decon_idx, win_idx, config);
	decon_reg_set_window_enable(decon_idx, win_idx, config->dpp_type);
}

static void decon_reg_disable_window(u32 decon_idx, u32 win_idx)
{
	decon_reg_clear_window_config(decon_idx, win_idx);
	decon_reg_set_window_disable(decon_idx, win_idx);
}

static int decon_reg_enable(u32 decon_idx, struct decon_config config)
{
	int ret = 0;

	ret = decon_reg_set_enable(decon_idx, config);
	if (ret)
		return ret;

	decon_reg_set_interrupt(decon_idx, 1);

	return ret;
}

static int decon_reg_disable(u32 decon_idx, struct decon_config config)
{
	int ret = 0;

	decon_reg_set_interrupt(decon_idx, 0);

	ret = decon_reg_set_disable(decon_idx, config.mode);
	if (ret)
		return ret;

	return ret;
}

/*
 * exynos910 (Exynos Auto v9) cal_ops.
 *
 * These are thin wrappers over the decon_reg_*() helpers above, which encode
 * the exynos910 register layout via @decon_regoff and the regs-decon9.h
 * offsets. Kept as-is so exynos910 behaviour is byte-for-byte unchanged by the
 * cal_ops indirection.
 */
static int exynos910_decon_init(struct decon_context *ctx,
				struct platform_device *pdev)
{
	struct device *dev = ctx->dev;
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "main");
	ctx->regs[0] = devm_ioremap_resource(dev, res);
	if (IS_ERR(ctx->regs[0]))
		return PTR_ERR(ctx->regs[0]);
	regs_win[0] = ctx->regs[0];
	regs_decon[0] = ctx->regs[0] + 0x8000;
	regs_decon_con[0] = ctx->regs[0] + 0xc000;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sub0");
	ctx->regs[1] = devm_ioremap_resource(dev, res);
	if (IS_ERR(ctx->regs[1]))
		return PTR_ERR(ctx->regs[1]);
	regs_decon_global[0] = ctx->regs[1] + 0xa000;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sub1");
	ctx->regs[2] = devm_ioremap_resource(dev, res);
	if (IS_ERR(ctx->regs[2]))
		return PTR_ERR(ctx->regs[2]);
	regs_winctrl[0] = ctx->regs[2];

	return 0;
}

static int exynos910_decon_enable(struct decon_context *ctx)
{
	return decon_reg_enable(ctx->idx, ctx->config);
}

static int exynos910_decon_disable(struct decon_context *ctx)
{
	return decon_reg_disable(ctx->idx, ctx->config);
}

static void exynos910_decon_set_te(struct decon_context *ctx,
				   enum decon_set_trig trig)
{
	decon_reg_set_te(ctx->idx, ctx->config.mode, trig);
}

static void exynos910_decon_enable_window(struct decon_context *ctx,
					  u32 win_idx,
					  struct decon_win_config *config)
{
	decon_reg_enable_window(ctx->idx, win_idx, config);
}

static void exynos910_decon_disable_window(struct decon_context *ctx,
					   u32 win_idx)
{
	decon_reg_disable_window(ctx->idx, win_idx);
}

static void exynos910_decon_win_update_req(struct decon_context *ctx,
					   u32 win_idx)
{
	decon_reg_set_window_update_req(ctx->idx, win_idx);
}

static u32 exynos910_decon_win_status(struct decon_context *ctx, u32 win_idx)
{
	return decon_reg_get_window_status(ctx->idx, win_idx);
}

static u32 exynos910_decon_win_update_req_get(struct decon_context *ctx,
					      u32 win_idx)
{
	return decon_reg_get_window_update_req(ctx->idx, win_idx);
}

static void exynos910_decon_update_req_global(struct decon_context *ctx)
{
	decon_reg_set_update_req_global(ctx->idx);
}

static u32 exynos910_decon_clear_interrupt(struct decon_context *ctx,
					   enum decon_irq irq)
{
	return decon_reg_clear_interrupt(ctx->idx, irq);
}

static const struct decon_cal_ops exynos910_decon_cal_ops = {
	.init			= exynos910_decon_init,
	.enable			= exynos910_decon_enable,
	.disable		= exynos910_decon_disable,
	.set_te			= exynos910_decon_set_te,
	.enable_window		= exynos910_decon_enable_window,
	.disable_window		= exynos910_decon_disable_window,
	.win_update_req		= exynos910_decon_win_update_req,
	.win_status		= exynos910_decon_win_status,
	.win_update_req_get	= exynos910_decon_win_update_req_get,
	.update_req_global	= exynos910_decon_update_req_global,
	.clear_interrupt	= exynos910_decon_clear_interrupt,
};

/*
 * Per-SoC DECON register offsets.
 *
 * The Exynos9-class DECON IP was re-laid-out between revisions: the same
 * functional registers live at different offsets on exynos910 (Exynos Auto v9)
 * and on the Google Tensor "gs301" family (vendor cal_9865). Rather than a
 * single set of #define'd offsets, the offsets that are a straight 1:1 remap
 * are looked up per-SoC through the match data (@decon_regoff).
 *
 * Only 1:1-remappable registers belong here. Registers whose *programming
 * model* differs between the revisions - SRAM allocation (single
 * SRAM_SHARE_ENABLE on exynos910 vs. the per-priority SRAM_EN_OF_PRI[] banks
 * on gs301), the data-path and the resource-occupancy status - are not just a
 * different offset and must be handled with SoC-specific code via
 * decon_dev_data.cal_ops, which is a separate follow-up.
 */
static const struct decon_reg_offsets exynos910_reg_offsets = {
	.global_control		 = 0x0000,
	/*
	 * FIXME: regs-decon9.h defines decon_regoff->shadow_reg_update_req == 0x0000, i.e. the
	 * same offset as decon_regoff->global_control. That is almost certainly a bug in the
	 * WIP exynos910 series; the value is preserved verbatim here so exynos910
	 * behaviour is byte-for-byte unchanged until the exynos910 TRM confirms
	 * the real offset.
	 */
	.shadow_reg_update_req	 = 0x0000,
	.interrupt_enable	 = 0x0040,
	.interrupt_pending	 = 0x004c,
	.extra_interrupt_enable	 = 0x0044,
	.extra_interrupt_pending = 0x0050,
	.blender_bg_image_size_0 = 0x0200,
	.outfifo_size_control_0	 = 0x0120,
};

struct decon_dev_data {
	const u32 nr_decon;
	const u32 nr_win;
	const struct decon_cal_ops *cal_ops;
	const struct decon_reg_offsets *reg;
};

static const struct decon_dev_data exynos910_decon = {
	.nr_decon = 2,
	.nr_win = 8,
	.reg = &exynos910_reg_offsets,
	.cal_ops = &exynos910_decon_cal_ops,
};

static const struct decon_dev_data gs301_decon = {
	.nr_decon = 3,
	.nr_win = 8,
	/* gs301 drives the hardware through its own cal_ops back-end, not the
	 * exynos910 decon_regoff offset table, so .reg is intentionally unset.
	 */
	.cal_ops = &gs301_decon_cal_ops,
};

static const struct of_device_id decon_driver_dt_match[] = {
	{ .compatible = "samsung,exynos910-decon",
	  .data = (void *)&exynos910_decon },
	{ .compatible = "google,gs301-decon",
	  .data = (void *)&gs301_decon },
	{},
};

MODULE_DEVICE_TABLE(of, decon_driver_dt_match);

/* ARGB value - opaque red (alpha 0xff, else the window blends to transparent) */
#define COLOR_MAP_VALUE 0xffff0000

static void decon_set_win_color_map(struct decon_win *window, bool en)
{
	struct decon_win_config *config = &window->config;

	config->color_map.en = en;
	config->color_map.val = COLOR_MAP_VALUE;
}

static enum drm_mode_status
decon_mode_valid(struct exynos_drm_crtc *crtc,
		 const struct drm_display_mode *mode)
{
	struct decon_context *ctx = crtc->ctx;

	/* DECON use only video mode */
	if ((mode->hdisplay < DECON_VIDEO_MODE_WIDTH_MIN) ||
	    (mode->hdisplay > DECON_WIDTH_MAX) || (mode->hdisplay % 2)) {
		drm_err(ctx->drm_dev, "mode hdisplay(%d) is bad\n",
			mode->hdisplay);
		return MODE_BAD_HVALUE;
	}

	if ((mode->vdisplay < DECON_HEIGHT_MIN) ||
	    (mode->vdisplay > DECON_WIDTH_MAX)) {
		drm_err(ctx->drm_dev, "mode vdisplay(%d) is bad\n",
			mode->vdisplay);
		return MODE_BAD_VVALUE;
	}

	return MODE_OK;
}

/* Multiplies by the inverse of @m, for matrices with coefficients around 1. */
static bool decon_solve(const s64 *m, const s64 *in, unsigned int cols, s64 *out)
{
	const unsigned int f = EXYNOS_DPP_GAMUT_FRAC;
	s64 inv[9], det = 0;
	unsigned int i, j;

	for (i = 0; i < 9; i++) {
		unsigned int r = i % 3, c = i / 3;
		unsigned int r1 = (r + 1) % 3, r2 = (r + 2) % 3;
		unsigned int c1 = (c + 1) % 3, c2 = (c + 2) % 3;

		inv[i] = (m[r1 * 3 + c1] * m[r2 * 3 + c2] -
			  m[r1 * 3 + c2] * m[r2 * 3 + c1]) >> f;
	}

	for (i = 0; i < 3; i++)
		det += (m[i] * inv[i * 3]) >> f;
	/* the primaries are on a line, or close to it */
	if (det < BIT(f) / 64)
		return false;

	for (i = 0; i < 3; i++)
		for (j = 0; j < cols; j++)
			out[i * cols + j] = div64_s64(inv[i * 3] * in[j] +
						      inv[i * 3 + 1] * in[cols + j] +
						      inv[i * 3 + 2] * in[2 * cols + j],
						      det);

	return true;
}

/* The matrix that takes light from BT.2020 to the primaries in an EDID. */
static bool decon_gamut(const struct edid *edid, s64 *gamut)
{
	/* BT.2020 to CIE XYZ, with a white of D65 */
	static const s64 bt2020[] = {
		10686581, 2426310, 2833356,
		 4407370, 11374840, 995006,
		       0,   470983, 17800770,
	};
	/* chromaticities as a fraction of 1024, in the order of the EDID */
	const unsigned int xy[][2] = {
		{ edid->red_x << 2 | edid->red_green_lo >> 6,
		  edid->red_y << 2 | (edid->red_green_lo >> 4 & 3) },
		{ edid->green_x << 2 | (edid->red_green_lo >> 2 & 3),
		  edid->green_y << 2 | (edid->red_green_lo & 3) },
		{ edid->blue_x << 2 | edid->blue_white_lo >> 6,
		  edid->blue_y << 2 | (edid->blue_white_lo >> 4 & 3) },
		{ edid->white_x << 2 | (edid->blue_white_lo >> 2 & 3),
		  edid->white_y << 2 | (edid->blue_white_lo & 3) },
	};
	const unsigned int shift = EXYNOS_DPP_GAMUT_FRAC - 10;
	s64 primaries[9], white[3], lum[3];
	unsigned int i;

	if (!xy[3][1])
		return false;

	for (i = 0; i < 3; i++) {
		primaries[i] = (s64)xy[i][0] << shift;
		primaries[3 + i] = (s64)xy[i][1] << shift;
		primaries[6 + i] = (1024LL - xy[i][0] - xy[i][1]) << shift;
	}
	white[0] = div_s64((s64)xy[3][0] << EXYNOS_DPP_GAMUT_FRAC, xy[3][1]);
	white[1] = BIT(EXYNOS_DPP_GAMUT_FRAC);
	white[2] = div_s64((1024LL - xy[3][0] - xy[3][1]) << EXYNOS_DPP_GAMUT_FRAC,
			   xy[3][1]);

	/* how much of each primary it takes to make white */
	if (!decon_solve(primaries, white, 1, lum) ||
	    !decon_solve(primaries, bt2020, 3, gamut))
		return false;

	for (i = 0; i < 9; i++) {
		if (lum[i / 3] <= 0)
			return false;
		gamut[i] = div64_s64(gamut[i] << EXYNOS_DPP_GAMUT_FRAC, lum[i / 3]);
	}

	return true;
}

/*
 * The connector of a DSI panel carries the properties of an HDR monitor, but
 * there is no such signal on that link. Work out what userspace is sending, for
 * the DPPs to make of it what the panel takes.
 */
static void decon_signal(const struct drm_connector_state *state,
			 struct exynos_dpp_signal *signal)
{
	/* 50 * 2^(n / 32), as CTA-861 has it */
	static const u8 nits[] = {
		50, 51, 52, 53, 55, 56, 57, 58, 59, 61, 62, 63, 65, 66, 68, 69,
		71, 72, 74, 75, 77, 79, 81, 82, 84, 86, 88, 90, 92, 94, 96, 98
	};
	const struct drm_connector *connector = state->connector;
	const struct hdr_output_metadata *metadata;
	u8 code;

	signal->type = EXYNOS_DPP_SIGNAL_PANEL;
	signal->peak = 0;

	if (connector->connector_type != DRM_MODE_CONNECTOR_DSI ||
	    state->colorspace != DRM_MODE_COLORIMETRY_BT2020_RGB ||
	    !connector->edid_blob_ptr ||
	    !decon_gamut(connector->edid_blob_ptr->data, signal->gamut))
		return;

	signal->type = EXYNOS_DPP_SIGNAL_BT2020;
	signal->gain = BIT(EXYNOS_DPP_GAMUT_FRAC);

	if (!state->hdr_output_metadata)
		return;

	metadata = state->hdr_output_metadata->data;
	if (metadata->hdmi_metadata_type1.eotf == HDMI_EOTF_SMPTE_ST2084) {
		code = connector->display_info.hdr_sink_metadata.hdmi_type1.max_cll;
		signal->type = EXYNOS_DPP_SIGNAL_PQ;
		signal->peak = nits[code % 32] << (code / 32);
	}
}

/* The signal of the DECON's panel, as of @state or, if NULL, the present. */
static void decon_pipe_signal(struct decon_context *ctx,
			      struct drm_atomic_commit *state,
			      struct exynos_dpp_signal *signal)
{
	const struct drm_connector_state *conn_state;
	struct drm_connector_list_iter iter;
	struct drm_connector *connector;

	signal->type = EXYNOS_DPP_SIGNAL_PANEL;

	drm_connector_list_iter_begin(ctx->drm_dev, &iter);
	drm_for_each_connector_iter(connector, &iter) {
		conn_state = state ?
			drm_atomic_get_new_connector_state(state, connector) : NULL;
		if (!conn_state)
			conn_state = connector->state;
		if (!conn_state || conn_state->crtc != &ctx->crtc->base)
			continue;

		/* A writeback can be on the same CRTC. It gets what the panel gets. */
		decon_signal(conn_state, signal);
		if (signal->type != EXYNOS_DPP_SIGNAL_PANEL)
			break;
	}
	drm_connector_list_iter_end(&iter);
}

static bool decon_plane_needs_10bpc(const struct drm_plane_state *state)
{
	if (!state->fb || !state->visible)
		return false;

	/* Light takes more bits than the code it is made from. */
	if (state->color_pipeline)
		return true;

	switch (state->fb->format->format) {
	case DRM_FORMAT_ARGB16161616F:
	case DRM_FORMAT_ABGR16161616F:
	case DRM_FORMAT_ARGB2101010:
	case DRM_FORMAT_ABGR2101010:
	case DRM_FORMAT_RGBA1010102:
	case DRM_FORMAT_BGRA1010102:
	case DRM_FORMAT_P010:
		return true;
	default:
		return false;
	}
}

static bool decon_state_needs_10bpc(const struct drm_crtc_state *crtc_state)
{
	const struct drm_plane_state *plane_state;
	struct drm_plane *plane;

	drm_atomic_crtc_state_for_each_plane_state(plane, plane_state, crtc_state)
		if (decon_plane_needs_10bpc(plane_state))
			return true;

	return false;
}

/* Whether a table, if there is one, leaves everything as it is. */
static bool decon_lut_is_identity(const struct drm_property_blob *blob)
{
	const struct drm_color_lut *lut;
	int i, size;

	if (!blob)
		return true;

	lut = blob->data;
	size = drm_color_lut_size(blob);
	for (i = 0; i < size; i++) {
		int want = i * U16_MAX / (size - 1);

		/* to within half a step of a 10-bit pipe */
		if (abs(lut[i].red - want) > 32 ||
		    abs(lut[i].green - want) > 32 ||
		    abs(lut[i].blue - want) > 32)
			return false;
	}

	return true;
}

/* Whether a table makes 16 steps or more of the first that goes in. */
static bool decon_lut_is_steep(const struct drm_property_blob *blob)
{
	const struct drm_color_lut *lut;
	int size;

	if (!blob)
		return false;

	lut = blob->data;
	size = drm_color_lut_size(blob);

	return lut[1].green > 16 * U16_MAX / (size - 1);
}

/* Has the DPPs do what the CRTC's tables are for, or returns false. */
static bool decon_signal_luts(const struct drm_crtc_state *state,
			      struct exynos_dpp_signal *signal)
{
	if (signal->type == EXYNOS_DPP_SIGNAL_PANEL)
		return true;

	if (state->degamma_lut || state->ctm)
		return false;

	if (decon_lut_is_identity(state->gamma_lut))
		return true;

	return signal->type == EXYNOS_DPP_SIGNAL_PQ &&
	       gs301_hdr_signal_lut(state->gamma_lut, signal);
}

static int decon_atomic_check(struct exynos_drm_crtc *crtc,
			      struct drm_crtc_state *crtc_state)
{
	struct decon_context *ctx = crtc->ctx;
	struct drm_atomic_commit *state = crtc_state->state;
	const struct drm_connector_state *old_conn, *new_conn;
	const struct drm_plane_state *old, *new;
	const struct drm_plane_state *plane_state;
	struct exynos_dpp_signal signal, new_signal;
	struct drm_connector *connector;
	struct drm_plane *plane;
	int i, ret;

	if (ctx->lut_size && crtc_state->color_mgmt_changed) {
		const struct drm_property_blob *luts[] = {
			crtc_state->degamma_lut, crtc_state->gamma_lut,
		};

		for (i = 0; i < ARRAY_SIZE(luts); i++)
			if (luts[i] && drm_color_lut_size(luts[i]) != ctx->lut_size)
				return -EINVAL;
	}

	if (!ctx->cal_ops->set_in_bpc)
		return 0;

	/* The degamma stage drops the top bits of what it makes of 10. */
	if (crtc_state->degamma_lut && decon_state_needs_10bpc(crtc_state))
		return -EINVAL;

	decon_pipe_signal(ctx, state, &signal);

	/*
	 * These come after the blender, where a signal has been converted for
	 * the panel already, but userspace means them to make that signal.
	 */
	if (!decon_signal_luts(crtc_state, &signal))
		return -EINVAL;

	/* That is light going in, which is more than there are bits for. */
	if (signal.type == EXYNOS_DPP_SIGNAL_PANEL &&
	    decon_lut_is_steep(crtc_state->gamma_lut))
		return -EINVAL;

	if (signal.type != EXYNOS_DPP_SIGNAL_PANEL &&
	    crtc_state->color_mgmt_changed) {
		ret = drm_atomic_add_affected_planes(state, &crtc->base);
		if (ret)
			return ret;
	}

	drm_atomic_crtc_state_for_each_plane_state(plane, plane_state, crtc_state) {
		const struct exynos_dpp_context *dpp = plane_to_decon_win(plane)->dpp;

		if (!plane_state->fb || !plane_state->visible || !dpp->ops)
			continue;

		ret = dpp->ops->check_signal(plane_state, &signal);
		if (ret)
			return ret;
	}

	/* Switching to HDR or back changes how every plane is set up. */
	for_each_oldnew_connector_in_state(state, connector, old_conn, new_conn, i) {
		if (new_conn->crtc != &crtc->base)
			continue;

		decon_signal(old_conn, &signal);
		decon_signal(new_conn, &new_signal);
		if (signal.type != new_signal.type ||
		    signal.peak != new_signal.peak)
			return drm_atomic_add_affected_planes(state, &crtc->base);
	}

	/*
	 * The pipe runs at one depth, set in every DPP. A plane coming or
	 * going that needs 10 bits can change it, which the planes that are
	 * not otherwise part of this commit have to hear about.
	 */
	for_each_oldnew_plane_in_state(state, plane, old, new, i)
		if (decon_plane_needs_10bpc(old) != decon_plane_needs_10bpc(new))
			return drm_atomic_add_affected_planes(state, &crtc->base);

	return 0;
}

/* Still more than three TE periods at 60 Hz. See decon_vblank_timeout(). */
#define DECON_VBLANK_TIMEOUT_MS	60

/*
 * Let the frame that is out, or armed, finish. Commits are paced by the
 * vblank, which says nothing about that.
 */
static void decon_wait_frame_done(struct decon_context *ctx)
{
	if (!wait_event_timeout(ctx->frame_done_wq,
				!atomic_read(&ctx->frames_pending) &&
				!atomic_read(&ctx->wb_pending),
				msecs_to_jiffies(DECON_VBLANK_TIMEOUT_MS)))
		drm_dbg_kms(ctx->drm_dev, "DECON%u is still busy\n", ctx->idx);
}

/* The depth the state now being committed calls for. */
static unsigned int decon_pipe_bpc(struct decon_context *ctx)
{
	struct drm_plane *plane;

	if (ctx->config.out_bpc == 10 ||
	    ctx->config.signal.type != EXYNOS_DPP_SIGNAL_PANEL)
		return 10;

	drm_for_each_plane_mask(plane, ctx->drm_dev,
				ctx->crtc->base.state->plane_mask)
		if (decon_plane_needs_10bpc(plane->state))
			return 10;

	return 8;
}

/* The check lets a new refresh rate through without a modeset. */
static void decon_update_refresh(struct decon_context *ctx)
{
	const struct drm_crtc_state *state = ctx->crtc->base.state;
	unsigned int fps = drm_mode_vrefresh(&state->adjusted_mode);

	if (!ctx->enabled || !ctx->crtc->set_refresh ||
	    (ctx->config.fps == fps &&
	     ctx->config.vrr_enabled == state->vrr_enabled))
		return;

	decon_wait_frame_done(ctx);
	ctx->config.vrr = ctx->crtc->set_refresh(ctx->crtc, &state->adjusted_mode,
						 state->vrr_enabled);
	ctx->config.vrr_enabled = state->vrr_enabled;
	ctx->config.fps = fps;
}

static void decon_atomic_begin(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;

	/* The writeback path must not be taken from under a frame using it. */
	if (ctx->wb_on && !ctx->wb_requested)
		decon_wait_frame_done(ctx);

	decon_bw_begin(ctx);
	decon_update_refresh(ctx);

	ctx->cal_ops->set_te(ctx, DECON_TRIG_MASK);

	decon_pipe_signal(ctx, NULL, &ctx->config.signal);
	decon_signal_luts(crtc->base.state, &ctx->config.signal);
	ctx->config.in_bpc = decon_pipe_bpc(ctx);
}

static enum decon_blend_mode to_decon_blend_mode(u16 drm_blend_mode)
{
	switch (drm_blend_mode) {
	case DRM_MODE_BLEND_PIXEL_NONE:
		return DECON_BLENDING_NONE;

	case DRM_MODE_BLEND_COVERAGE:
		return DECON_BLENDING_COVERAGE;

	case DRM_MODE_BLEND_PREMULTI:
	default:
		return DECON_BLENDING_PREMULT;
	}
}

static void decon_update_plane(struct exynos_drm_crtc *crtc,
			       struct exynos_drm_plane *plane)
{
	struct exynos_drm_plane_state *state =
		to_exynos_plane_state(plane->base.state);
	struct decon_context *ctx = crtc->ctx;
	struct decon_win *window = plane_to_decon_win(&plane->base);
	struct decon_win_config *config = &window->config;
	struct exynos_drm_rect *rect = &state->crtc;
	struct drm_device *drm_dev = ctx->drm_dev;
	struct exynos_drm_private *priv = drm_dev->dev_private;
	struct exynos_dpu_dma_context *dma_ctx = dev_get_drvdata(priv->dma_dev);

	ctx->plane_mask |= drm_plane_mask(&plane->base);

	config->x = state->crtc.x;
	config->y = state->crtc.y;
	config->w = state->crtc.w;
	config->h = state->crtc.h;
	config->start_time = 0;
	config->alpha = state->base.alpha >> 8;
	config->blend_mode = to_decon_blend_mode(state->base.pixel_blend_mode);
	config->dpp_type = window->dpp->type;

	/*
	 * Feed the window from the real framebuffer via IDMA/DPP (colormap off).
	 * The solid-colour map path proved the DECON blender -> DSC -> OUTFIFO ->
	 * DSIM -> panel chain works; now drive actual pixels through the DPP.
	 */
	decon_set_win_color_map(window, false);

	if (window->dpp->ops) {
		const struct exynos_dpp_pipe pipe = {
			.bpc = ctx->config.in_bpc,
			.signal = ctx->config.signal,
		};

		window->dpp->ops->update(window->dpp, dma_ctx, state, &pipe);
	} else {
		dpp_update(window->dpp, state);
		dpu_dma_update(dma_ctx, window->dpp->type, state);
	}

	ctx->cal_ops->enable_window(ctx, window->idx, config);

	drm_dbg(ctx->drm_dev, "WINDOW-%d(%s)(%4d, %4d, %4d, %4d)", window->idx,
		dev_name(window->dpp->dev), rect->x, rect->y, rect->w, rect->h);
}

static void decon_disable_plane(struct exynos_drm_crtc *crtc,
				struct exynos_drm_plane *plane)
{
	struct decon_context *ctx = crtc->ctx;
	struct decon_win *window = plane_to_decon_win(&plane->base);

	ctx->plane_mask |= drm_plane_mask(&plane->base);

	ctx->cal_ops->disable_window(ctx, window->idx);

	ctx->disable_mask |= (1 << window->idx);

	drm_dbg(ctx->drm_dev, "WINDOW-%d(%s)\n", window->idx,
		dev_name(window->dpp->dev));
}

/*
 * A command-mode frame is triggered by the panel's TE, and that same TE is the
 * vblank (see decon_te_irq_handler).  A TE that never arrives therefore strands
 * the commit that armed it: the vblank counter does not advance and the flip
 * event queued by exynos_crtc_handle_event() is never delivered.
 * drm_atomic_helper_wait_for_vblanks() warns after 100 ms, and the *next*
 * commit then blocks 10 s per object in
 * drm_atomic_helper_wait_for_dependencies(), so one lost TE freezes the display
 * for ~30 s.
 *
 * The vendor driver does not assume that cannot happen: decon_wait_for_flip_done()
 * bounds the wait and calls decon_force_vblank_event() on a miss.  Do the same
 * with a timer, since this driver uses the generic commit tail.  The timeout is
 * deliberately shorter than the 100 ms the vblank helper allows, so recovery
 * lands before it gives up; it is still more than three TE periods at 60 Hz.
 *
 * Damage control, not a cure: the frame did not scan out, completing the vblank
 * only keeps the pipeline moving.
 */
static void decon_vblank_timeout(struct timer_list *t)
{
	struct decon_context *ctx = timer_container_of(ctx, t, vblank_timer);

	if (!ctx->crtc)
		return;

	ctx->frame_start = 0;

	/*
	 * win_update_req_get() still set means the shadow -> active latch never
	 * happened, so the window config the commit programmed is not live and
	 * the blender has nothing to send.
	 */
	dev_warn_ratelimited(ctx->dev,
			     "DECON%u frame timed out, completing vblank (int_pend %#x win%u shd_req %#x live %#x)\n",
			     ctx->idx,
			     ctx->cal_ops->int_pend ? ctx->cal_ops->int_pend(ctx) : 0,
			     ctx->win[0].idx,
			     ctx->cal_ops->win_update_req_get(ctx, ctx->win[0].idx),
			     ctx->cal_ops->win_status(ctx, ctx->win[0].idx));

	/* no frame-done will follow this frame; a stale count would never mask again */
	atomic_set(&ctx->frames_pending, 0);
	drm_crtc_handle_vblank(&ctx->crtc->base);
}

/*
 * The panel's TE keeps completing vblanks whether or not the DECON sends
 * anything, so a DECON that has stopped looks healthy from the outside while
 * the panel goes on showing the last frame it was given. Frame done is the only
 * evidence that a frame went out: if none follows a commit, reset the pipe.
 *
 * Long enough for a TE at the panel's lowest refresh rate to come round first.
 */
#define DECON_FRAME_TIMEOUT_MS	500

/* Give up on a pipe that resets do not help, rather than blink forever. */
#define DECON_RECOVERY_ATTEMPTS	3

static void decon_recovery_work(struct work_struct *work)
{
	struct decon_context *ctx =
		container_of(work, struct decon_context, recovery_work);
	struct drm_modeset_acquire_ctx acquire_ctx;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(ctx->drm_dev, acquire_ctx, 0, ret);
	/* decon_disable() runs under the same locks, so this cannot go stale */
	if (!ret && ctx->enabled)
		ret = drm_atomic_helper_reset_crtc(&ctx->crtc->base,
						   &acquire_ctx);
	else if (!ret)
		ret = -ENODEV;
	DRM_MODESET_LOCK_ALL_END(ctx->drm_dev, acquire_ctx, ret);

	if (ret == -ENODEV)
		return;

	if (ret) {
		drm_err(ctx->drm_dev, "DECON%u reset failed: %d\n", ctx->idx,
			ret);
		return;
	}

	ctx->recovery_count++;
	drm_info(ctx->drm_dev, "DECON%u was reset\n", ctx->idx);
}

static void decon_frame_timeout(struct timer_list *t)
{
	struct decon_context *ctx = timer_container_of(ctx, t, frame_timer);

	if (atomic_inc_return(&ctx->recovery_attempts) > DECON_RECOVERY_ATTEMPTS) {
		dev_err_ratelimited(ctx->dev,
				    "DECON%u sends no frames and resets do not help\n",
				    ctx->idx);
		return;
	}

	dev_err(ctx->dev, "DECON%u sent no frame for %u ms, resetting it\n",
		ctx->idx, DECON_FRAME_TIMEOUT_MS);
	schedule_work(&ctx->recovery_work);
}

static int decon_recovery_get(void *data, u64 *val)
{
	struct decon_context *ctx = data;

	*val = ctx->recovery_count;

	return 0;
}

static int decon_recovery_set(void *data, u64 val)
{
	struct decon_context *ctx = data;

	schedule_work(&ctx->recovery_work);

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(decon_recovery_fops, decon_recovery_get,
			 decon_recovery_set, "%llu\n");

static void decon_debugfs_init(struct exynos_drm_crtc *crtc,
			       struct dentry *root)
{
	struct decon_context *ctx = crtc->ctx;

	debugfs_create_file_unsafe("recovery", 0600, root, ctx,
				   &decon_recovery_fops);
	debugfs_create_u32("late-frames", 0444, root, &ctx->late_frames);
	if (ctx->cal_ops->debugfs_init)
		ctx->cal_ops->debugfs_init(ctx, root);
}

static void decon_atomic_flush(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	struct drm_plane *plane;

	synchronize_irq(ctx->irq_fd);

	drm_for_each_plane_mask(plane, ctx->drm_dev, ctx->plane_mask) {
		struct decon_win *window = plane_to_decon_win(plane);

		/* window update first to guarantee dma stop during dpp_disable */
		ctx->cal_ops->win_update_req(ctx, window->idx);
	}
	ctx->disable_mask = 0;

	/* the tables are in units that depend on the depth of the pipe */
	if (ctx->lut_size &&
	    (ctx->color_bpc != ctx->config.in_bpc ||
	     ctx->color_signal != ctx->config.signal.type ||
	     crtc->base.state->color_mgmt_changed)) {
		ctx->cal_ops->set_color(ctx, crtc->base.state);
		ctx->color_bpc = ctx->config.in_bpc;
		ctx->color_signal = ctx->config.signal.type;
	}

	if (ctx->cal_ops->set_in_bpc)
		ctx->cal_ops->set_in_bpc(ctx);

	if (ctx->wb_on != ctx->wb_requested) {
		ctx->cal_ops->set_writeback(ctx, ctx->wb_requested);
		ctx->wb_on = ctx->wb_requested;
	}
	ctx->wb_requested = false;

	/*
	 * Always request a global shadow-update latch. Skipping it while a window
	 * is already running (the old req_global optimisation) leaves a freshly
	 * reprogrammed window unlatched, so in command mode the DECON keeps
	 * scanning out the previously-latched (bootloader) window - the vendor
	 * issues the shadow request unconditionally every frame.
	 */
	ctx->cal_ops->update_req_global(ctx);

	atomic_inc(&ctx->frames_pending);
	ctx->cal_ops->set_te(ctx, DECON_TRIG_UNMASK);

	/*
	 * A frame is now expected.  Arm the recovery timer before handing the
	 * event over, so a vblank that never arrives cannot strand this commit.
	 * Video mode needs this as much as command mode: its vblank is the
	 * frame-done interrupt, and a DECON that emits no frame freezes every
	 * later commit for 10 s apiece in wait_for_dependencies().
	 */
	mod_timer(&ctx->vblank_timer,
		  jiffies + msecs_to_jiffies(DECON_VBLANK_TIMEOUT_MS));

	/* A DisplayPort sink can vanish mid-frame; its own hotplug handles that. */
	if (ctx->config.mode.op_mode == DECON_MIPI_COMMAND_MODE)
		mod_timer(&ctx->frame_timer,
			  jiffies + msecs_to_jiffies(DECON_FRAME_TIMEOUT_MS));

	exynos_crtc_handle_event(crtc);
}

static unsigned int decon_request_writeback(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;

	/* The caller is about to program what the last frame may still use. */
	decon_wait_frame_done(ctx);

	ctx->wb_requested = ctx->cal_ops->set_writeback;
	atomic_set(&ctx->wb_pending, ctx->wb_requested);

	return decon_pipe_bpc(ctx);
}

/*
 * The frame is over: sent, and written if it was to be. Both ends come through
 * here in whichever order they happen, and the second one finds the other done.
 */
static void decon_frame_over(struct decon_context *ctx)
{
	if (atomic_read(&ctx->frames_pending) || atomic_read(&ctx->wb_pending))
		return;

	if (decon_oneshot)
		ctx->cal_ops->set_te(ctx, DECON_TRIG_MASK);
	wake_up(&ctx->frame_done_wq);
}

static void decon_writeback_done(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;

	if (atomic_xchg(&ctx->wb_pending, 0) && ctx->enabled)
		decon_frame_over(ctx);
}

static void decon_config_print(struct decon_config *config)
{
	struct decon_context *ctx =
		container_of(config, struct decon_context, config);
	char *str_output = NULL;

	drm_dbg(ctx->drm_dev, "Operation Mode: %s\n",
		config->mode.op_mode ? "MIPI Command" : "Video");
	if (config->mode.op_mode == DECON_MIPI_COMMAND_MODE)
		drm_info(ctx->drm_dev, "Trigger Mode: %s\n",
			 config->mode.te_mode ? "SW" : "HW");

	if (config->out_type & DECON_OUT_DSI0)
		str_output = "DSI0";
	else if (config->out_type & DECON_OUT_DSI1)
		str_output = "DSI1";
	else if (config->out_type & DECON_OUT_DP0)
		str_output = "DP0";
	else if (config->out_type & DECON_OUT_DP1)
		str_output = "DP1";

	drm_info(ctx->drm_dev, "Output: %s\n", str_output);
}

static void decon_set_mode(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	struct decon_mode *mode = &(ctx->config.mode);
	enum decon_out_type out_type = DECON_OUT_DSI0;
	struct drm_encoder *encoder;

	/*
	 * Derive the output interface from the attached encoder. DisplayPort
	 * presents as a TMDS encoder; everything else (the exynos DSIM) drives
	 * a MIPI-DSI panel, which is the default.
	 * TODO: read the port number to distinguish DSI0/DSI1 and DP SSTs.
	 */
	drm_for_each_encoder_mask(encoder, crtc->base.dev,
				  crtc->base.state->encoder_mask) {
		if (encoder->encoder_type == DRM_MODE_ENCODER_TMDS)
			out_type = DECON_OUT_DP0_SST1;
	}

	if (out_type & DECON_OUT_DP)
		mode->op_mode = DECON_VIDEO_MODE;
	else
		mode->op_mode = crtc->i80_mode ? DECON_MIPI_COMMAND_MODE :
						 DECON_VIDEO_MODE;

	/*
	 * Command mode: drive frames from the panel's hardware TE. The DECON
	 * latches the shadow config and emits a frame on each TE edge; the SW
	 * trigger does not reliably latch on this DECON (the shadow-update
	 * request was never consumed and the DECON sat idle). TE is confirmed
	 * reaching the DECON (HW_TE_CNT increments), and the TE pad is routed to
	 * DDI0, so use HW trigger as the vendor does for command mode.
	 */
	if (mode->op_mode == DECON_MIPI_COMMAND_MODE)
		mode->te_mode = DECON_HW_TRIG;

	ctx->config.out_type = out_type;
}

/*
 * The output bit depth comes from whatever is attached, and only a panel knows
 * it -- there is no EDID on DSI.  decon_reg_set_bpc() and gs301_reg_set_bpc()
 * both act only on 10 and treat everything else as 8, so an undeclared depth is
 * 8 either way; reporting it is what lets a 10-bit panel select TEN_BPC_MODE.
 */
static unsigned int decon_connector_bpc(struct decon_context *ctx,
					struct exynos_drm_crtc *crtc)
{
	struct drm_connector_list_iter iter;
	struct drm_connector *connector;
	unsigned int bpc = 8;

	drm_connector_list_iter_begin(ctx->drm_dev, &iter);
	drm_for_each_connector_iter(connector, &iter) {
		if (!connector->state || connector->state->crtc != &crtc->base)
			continue;
		if ((ctx->config.out_type & DECON_OUT_DP) &&
		    exynos_dp_use_uncompressed_policy())
			bpc = connector->state->max_bpc ?: EXYNOS_DP_OUTPUT_BPC;
		else if (connector->display_info.bpc)
			bpc = connector->display_info.bpc;
		break;
	}
	drm_connector_list_iter_end(&iter);

	return bpc;
}

static void decon_enable(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	struct exynos_drm_private *priv = ctx->drm_dev->dev_private;
	int ret;

	if (ctx->enabled)
		return;

	/*
	 * Powers pd-dpuf0/pd-dpub and, through the "iommus" device link, the
	 * SysMMU the DPP fetches through. Must precede cal_ops->enable(): the
	 * DECON must not start fetching before its translation is up.
	 */
	ret = pm_runtime_resume_and_get(priv->dma_dev);
	if (ret < 0) {
		drm_err(ctx->drm_dev, "cannot resume DPU DMA: %d\n", ret);
		return;
	}

	ret = pm_runtime_resume_and_get(ctx->dev);
	if (ret < 0) {
		drm_err(ctx->drm_dev, "cannot resume DECON: %d\n", ret);
		pm_runtime_put_sync(priv->dma_dev);
		return;
	}

	drm_display_mode_to_videomode(&crtc->base.mode, &ctx->v_mode);

	ctx->config.image_width = ctx->v_mode.hactive;
	ctx->config.image_height = ctx->v_mode.vactive;
	ctx->config.fps = drm_mode_vrefresh(&crtc->base.mode);
	/* the panel starts out with a fixed rate */
	ctx->config.vrr_enabled = false;
	ctx->config.vrr = false;
	ctx->frame_start = 0;
	ctx->config.dsc = crtc->dsc;

	decon_set_mode(crtc);
	if ((ctx->config.out_type & DECON_OUT_DP) &&
	    exynos_dp_use_uncompressed_policy())
		ctx->config.dsc = NULL;
	ctx->config.out_bpc = decon_connector_bpc(ctx, crtc);

	ctx->cal_ops->enable(ctx);

	enable_irq(ctx->irq_fd);
	if (ctx->irq_ext)
		enable_irq(ctx->irq_ext);
	ctx->enabled = true;
	ctx->wb_on = false;
	ctx->color_bpc = 0;
	atomic_set(&ctx->wb_pending, 0);
	atomic_set(&ctx->frames_pending, 0);

	decon_config_print(&ctx->config);
	drm_info(ctx->drm_dev, "enabled! crtc[%d] = %dx%d-%dHz (%d out_bpc)\n",
		 crtc->base.base.id, ctx->config.image_width,
		 ctx->config.image_height, ctx->config.fps,
		 ctx->config.out_bpc);
}

static void decon_disable(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;
	struct exynos_drm_private *priv = ctx->drm_dev->dev_private;

	/*
	 * A CRTC can be disabled twice without an enable in between, so this has
	 * to be idempotent: disable_irq() nests, and a second one leaves frame
	 * done masked for good once the next enable has undone only one of them.
	 */
	if (!ctx->enabled)
		return;
	ctx->enabled = false;

	disable_irq(ctx->irq_fd);
	if (ctx->irq_ext)
		disable_irq(ctx->irq_ext);
	timer_delete_sync(&ctx->vblank_timer);
	timer_delete_sync(&ctx->frame_timer);

	/*
	 * The next enable quiesces with a per-frame off, which retires at a frame
	 * boundary that one frame per commit no longer guarantees. Stop it here.
	 */
	ctx->cal_ops->disable(ctx);
	decon_bw_stop(ctx);

	pm_runtime_put_sync(ctx->dev);
	pm_runtime_put_sync(priv->dma_dev);
}

static irqreturn_t decon_te_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = dev_id;

	/*
	 * The panel's hardware tearing-effect edge is the command-mode vblank:
	 * continuous (every panel refresh) and synced to the panel, independent
	 * of whether the DECON emitted a frame this cycle.
	 */
	/*
	 * With a variable rate, the panel offers more times to start a frame
	 * than it can show. While one is being sent they are no good, and an
	 * event would say that the next is on the screen when it is not.
	 */
	if (ctx->config.vrr && ctx->frame_start)
		return IRQ_HANDLED;

	timer_delete(&ctx->vblank_timer);
	if (!ctx->frame_start && atomic_read(&ctx->frames_pending))
		ctx->frame_start = ktime_get();

	if (ctx->crtc)
		drm_crtc_handle_vblank(&ctx->crtc->base);

	return IRQ_HANDLED;
}

static int decon_enable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;

	if (ctx->te_irq > 0)
		enable_irq(ctx->te_irq);

	return 0;
}

static void decon_disable_vblank(struct exynos_drm_crtc *crtc)
{
	struct decon_context *ctx = crtc->ctx;

	if (ctx->te_irq > 0)
		disable_irq_nosync(ctx->te_irq);

	timer_delete(&ctx->vblank_timer);
}

static const struct exynos_drm_crtc_ops decon_crtc_ops = {
	.atomic_enable = decon_enable,
	.atomic_disable = decon_disable,
	.enable_vblank = decon_enable_vblank,
	.disable_vblank = decon_disable_vblank,
	.mode_valid = decon_mode_valid,
	.atomic_check = decon_atomic_check,
	.atomic_begin = decon_atomic_begin,
	.update_plane = decon_update_plane,
	.disable_plane = decon_disable_plane,
	.atomic_flush = decon_atomic_flush,
	.request_writeback = decon_request_writeback,
	.writeback_done = decon_writeback_done,
	.debugfs_init = decon_debugfs_init,
};

static const enum drm_plane_type decon_win_types[WINDOWS_NR] = {
	[PRIMARY_WIN] = DRM_PLANE_TYPE_PRIMARY,
	[CURSOR_WIN] = DRM_PLANE_TYPE_CURSOR,
};

/*
 * Every window can blend, including the primary: decon_update_plane() programs
 * WINx_ALPHA from the plane's alpha and the per-pixel blend function from its
 * blend mode whichever window it is handed. The primary has nothing beneath it
 * in the blender, but it is offered the same formats as the rest and some of
 * those carry alpha, and DRM asks that a plane exposing an alpha format also
 * expose a blend mode to say what should be done with it.
 */
#define DECON_WIN_BLEND_CAPS \
	(EXYNOS_DRM_PLANE_CAP_WIN_BLEND | EXYNOS_DRM_PLANE_CAP_PIX_BLEND)

static const unsigned int capabilities[WINDOWS_NR] = {
	[PRIMARY_WIN] = DECON_WIN_BLEND_CAPS,
	[1] = DECON_WIN_BLEND_CAPS,
	[2] = DECON_WIN_BLEND_CAPS,
	[3] = DECON_WIN_BLEND_CAPS,
	[4] = DECON_WIN_BLEND_CAPS,
	[5] = DECON_WIN_BLEND_CAPS,
	[6] = DECON_WIN_BLEND_CAPS,
	[7] = DECON_WIN_BLEND_CAPS,
	[8] = DECON_WIN_BLEND_CAPS,
	[9] = DECON_WIN_BLEND_CAPS,
	[10] = DECON_WIN_BLEND_CAPS,
	[11] = DECON_WIN_BLEND_CAPS,
	[12] = DECON_WIN_BLEND_CAPS,
	[CURSOR_WIN] = DECON_WIN_BLEND_CAPS,
};

/* What a DPP that does not describe itself is taken to support. */
static const u32 dpp_gf_formats[] = {
	DRM_FORMAT_ARGB8888,	DRM_FORMAT_ABGR8888,	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRA8888,	DRM_FORMAT_XRGB8888,	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGBX8888,	DRM_FORMAT_BGRX8888,	DRM_FORMAT_RGB565,
	DRM_FORMAT_BGR565,
};

/*
 * Each DECON fetches through its own DPP. Taking whichever DPP bound last
 * would back this DECON's planes with the channel already feeding another
 * one, so disabling an unused plane here would stop that DECON's scanout.
 */
static struct exynos_dpp_context *decon_find_dpp(struct device *dev,
						unsigned int index)
{
	struct device_node *np;
	struct platform_device *pdev;

	np = of_parse_phandle(dev->of_node, "dpps", index);
	if (!np)
		return NULL;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return NULL;

	return dev_get_drvdata(&pdev->dev);
}

static int decon_bind(struct device *dev, struct device *master, void *data)
{
	struct decon_context *ctx = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	int i, ret = 0;

	/*
	 * Bootloader handover: do NOT reset the DECON here. The bootloader
	 * leaves it running (driving the splash through the DSIM to the panel);
	 * resetting it now would desync the still-running DSIM/panel. The
	 * running DECON is reconfigured in place at enable, matching the vendor
	 * DECON_STATE_HANDOVER path (_decon_reinit_locked + decon_reg_init, no
	 * decon_reg_stop/SRESET).
	 */

	ctx->drm_dev = drm_dev;

	/*
	 * The window registers are one bank shared by every DECON -- WIN_OFFSET
	 * indexes by window, not by DECON, and the "win" reg region is the same
	 * physical block in both DECON nodes. Two DECONs both using window 0
	 * therefore write the same registers: DECON1 stamped its 1920x1080
	 * geometry over the panel's 1280x2856 window, blacking out everything
	 * below line 1080 and leaving neither DECON with a sane window.
	 *
	 * Carve the bank up statically instead, WINDOWS_NR per DECON, which is
	 * decided in decon_probe(). The vendor hands windows out dynamically
	 * from a driver-wide available_win_mask.
	 */
	for (i = 0; i < ctx->win_cnt; i++) {
		struct decon_win *win = &ctx->win[i];

		win->dpp = decon_find_dpp(dev, i);
		win->idx = ctx->first_win + i;

		if (!win->dpp)
			continue;

		win->plane_config.pixel_formats = dpp_gf_formats;
		win->plane_config.num_pixel_formats = ARRAY_SIZE(dpp_gf_formats);
		win->plane_config.zpos = i;
		win->plane_config.type = decon_win_types[i];
		win->plane_config.capabilities = capabilities[i];
		if (win->dpp->ops)
			win->dpp->ops->init_plane(win->dpp, &win->plane_config);

		ret = exynos_plane_init(drm_dev, &win->plane, i,
					&win->plane_config);
		if (ret)
			return ret;
	}

	if (!ctx->win[PRIMARY_WIN].dpp)
		return dev_err_probe(dev, -ENODEV,
				     "no channel for the primary window\n");

	ctx->crtc = exynos_drm_crtc_create(drm_dev,
					   &ctx->win[PRIMARY_WIN].plane.base,
					   EXYNOS_DISPLAY_TYPE_LCD,
					   &decon_crtc_ops, ctx);

	if (IS_ERR(ctx->crtc))
		return PTR_ERR(ctx->crtc);

	if (ctx->lut_size) {
		ret = drm_mode_crtc_set_gamma_size(&ctx->crtc->base,
						   ctx->lut_size);
		if (ret)
			return ret;
		drm_crtc_enable_color_mgmt(&ctx->crtc->base, ctx->lut_size,
					   true, ctx->lut_size);
	}

	//encoder, connector init. not this way
	ctx->crtc->base.port = of_graph_get_port_by_id(dev->of_node, 0);

	return 0;
}

static void decon_unbind(struct device *dev, struct device *master, void *data)
{
	struct decon_context *ctx = dev_get_drvdata(dev);

	decon_disable(ctx->crtc);
	cancel_work_sync(&ctx->recovery_work);
}

static const struct component_ops decon_component_ops = {
	.bind = decon_bind,
	.unbind = decon_unbind,
};

/*
 * The panel starts to show a frame while it is still coming in. One that takes
 * longer to send than to show is overtaken, and has the last one below a line.
 */
static void decon_check_late(struct decon_context *ctx)
{
	if (ctx->frame_start && ctx->config.fps &&
	    ktime_us_delta(ktime_get(), ctx->frame_start) >
	    USEC_PER_SEC / ctx->config.fps)
		ctx->late_frames++;

	ctx->frame_start = 0;
}

static irqreturn_t decon_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = dev_id;

	ctx->cal_ops->clear_interrupt(ctx, DECON_IRQ_FD);

	/*
	 * In command mode the panel's hardware TE drives vblank (see
	 * decon_te_irq_handler): it is continuous and panel-synced, so page-flips
	 * complete and no-op commits (e.g. framebuffer removal, which emit no new
	 * frame) still observe a vblank instead of timing out.  In video mode
	 * there is no panel TE, so frame-done is the vblank.
	 */
	if (ctx->config.mode.op_mode == DECON_VIDEO_MODE) {
		timer_delete(&ctx->vblank_timer);
		drm_crtc_handle_vblank(&ctx->crtc->base);
		return IRQ_HANDLED;
	}

	/*
	 * The frame is out.  Disarm the trigger so the next TE does not send it
	 * again: the panel holds the image in its own GRAM, and re-sending it
	 * every TE keeps the DSI link at full rate on a static screen and denies
	 * the DDIC the gap in host traffic that its frame insertion waits for.
	 * decon_atomic_flush() re-arms the trigger when there is a new frame.
	 *
	 * Only when no newer frame is armed: a frame-done that lands after the
	 * next commit re-armed the trigger would otherwise disarm a frame that
	 * has not been sent.  The panel then holds the old frame in GRAM while
	 * the TE keeps completing vblanks, so nothing upstream notices; the last
	 * frame of an animation stays stale until the next commit.
	 */
	atomic_set(&ctx->recovery_attempts, 0);
	decon_check_late(ctx);
	if (atomic_dec_if_positive(&ctx->frames_pending) <= 0) {
		timer_delete(&ctx->frame_timer);
		/*
		 * The writeback path can join in a frame late. The trigger then
		 * stays armed, and the next TE sends the same frame again.
		 */
		decon_frame_over(ctx);
	}

	return IRQ_HANDLED;
}

static irqreturn_t decon_ext_irq_handler(int irq, void *dev_id)
{
	struct decon_context *ctx = dev_id;
	u32 pend = ctx->cal_ops->int_pend(ctx);

	ctx->cal_ops->clear_interrupt(ctx, DECON_IRQ_EXT);
	dev_err_ratelimited(ctx->dev,
			    "DECON%u resource conflict or timeout (%#x)\n",
			    ctx->idx, pend);

	return IRQ_HANDLED;
}

static int decon_probe(struct platform_device *pdev)
{
	int ret;
	struct decon_context *ctx;
	struct device *dev = &pdev->dev;
	const struct decon_dev_data *drv_data;
	struct device_node *dsi_np;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;

	/*
	 * Which DECON this is. Indexes every per-instance register array in the
	 * cal back-ends, so two DECONs without distinct ids would scribble on
	 * each other's blocks.
	 */
	if (of_property_read_u32(dev->of_node, "decon,id", &ctx->idx))
		ctx->idx = 0;

	drv_data = of_device_get_match_data(dev);
	if (!drv_data)
		return -ENODEV;
	decon_regoff = drv_data->reg;
	ctx->cal_ops = drv_data->cal_ops;
	if (!ctx->cal_ops)
		return -ENODEV;

	ctx->aclk = devm_clk_get_enabled(dev, "aclk");
	if (IS_ERR(ctx->aclk))
		return dev_err_probe(dev, PTR_ERR(ctx->aclk),
				     "cannot get aclk\n");

	ret = decon_bw_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get memory path\n");

	timer_setup(&ctx->vblank_timer, decon_vblank_timeout, 0);
	timer_setup(&ctx->frame_timer, decon_frame_timeout, 0);
	init_waitqueue_head(&ctx->frame_done_wq);
	INIT_WORK(&ctx->recovery_work, decon_recovery_work);

	ctx->irq_fd = platform_get_irq(pdev, 0);
	if (ctx->irq_fd < 0)
		return ctx->irq_fd;

	irq_set_status_flags(ctx->irq_fd, IRQ_NOAUTOEN);
	ret = devm_request_irq(dev, ctx->irq_fd, decon_irq_handler,
			       0, dev_name(dev), ctx);
	if (ret)
		return dev_err_probe(dev, ret,
				     "cannot request the frame-done irq\n");

	ret = platform_get_irq_byname_optional(pdev, "extra");
	if (ret > 0 && ctx->cal_ops->int_pend) {
		ctx->irq_ext = ret;
		irq_set_status_flags(ctx->irq_ext, IRQ_NOAUTOEN);
		ret = devm_request_irq(dev, ctx->irq_ext, decon_ext_irq_handler,
				       0, dev_name(dev), ctx);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot request the extra irq\n");
	}

	/*
	 * Command-mode vblank source: the panel's hardware TE.  The te-gpio lives
	 * in the DSIM node (the DECON's OF-graph peer, muxed to EINT), so grab it
	 * there and use it as a continuous, panel-synced vblank.  Leave it
	 * disabled until enable_vblank(); HW trigger still drives the frame latch.
	 */
	dsi_np = of_graph_get_remote_node(dev->of_node, 0, 0);
	if (dsi_np) {
		struct gpio_desc *te_gpiod;

		te_gpiod = devm_fwnode_gpiod_get(dev, of_fwnode_handle(dsi_np),
						 "te", GPIOD_IN, "TE");
		of_node_put(dsi_np);
		if (!IS_ERR(te_gpiod))
			ctx->te_irq = gpiod_to_irq(te_gpiod);
	}
	if (ctx->te_irq > 0) {
		irq_set_status_flags(ctx->te_irq, IRQ_NOAUTOEN);
		ret = devm_request_irq(dev, ctx->te_irq, decon_te_irq_handler,
				       IRQF_TRIGGER_RISING, "decon-te", ctx);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot request the TE irq\n");
	}

	ctx->type = 0;

	/*
	 * One window per channel the device tree gives this DECON, and a slice
	 * of the shared window bank to put them in. Two DECONs must not land on
	 * the same window: WIN_OFFSET indexes by window and the "win" reg
	 * region is the same physical block in both DECON nodes.
	 */
	ret = of_count_phandle_with_args(dev->of_node, "dpps", NULL);
	if (ret <= 0)
		return dev_err_probe(dev, -EINVAL, "no dpps\n");
	ctx->win_cnt = min_t(u32, ret, WINDOWS_NR);
	/*
	 * DECON0 takes its windows from the bottom of the bank and any other
	 * DECON from the top, so two of them stay apart whatever number of
	 * channels the device tree gives each. They overlap only if the lists
	 * together ask for more windows than the bank holds, which is a
	 * device tree to answer for.
	 */
	ctx->first_win = ctx->idx ? MAX_WIN_PER_DECON - ctx->win_cnt : 0;
	if (ctx->first_win + ctx->win_cnt > MAX_WIN_PER_DECON)
		return dev_err_probe(dev, -EINVAL,
				     "windows %u..%u are outside the bank\n",
				     ctx->first_win,
				     ctx->first_win + ctx->win_cnt - 1);

	ret = ctx->cal_ops->init(ctx, pdev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, ctx);

	/* Taken in decon_enable(), dropped in decon_disable(). */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return component_add(dev, &decon_component_ops);
}

struct platform_driver decon_driver = {
	.probe		= decon_probe,
	.driver		= {
		.name	= "exynos9-decon",
		.of_match_table = decon_driver_dt_match,
	},
};
