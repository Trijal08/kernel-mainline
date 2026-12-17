// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (c) Samsung Electronics Co., Ltd.
 * Copyright (c) Google LLC
 *
 * gs301/gs401 (Google Tensor, gs201-class) DECON low-level back-end.
 *
 * Implements the decon_cal_ops vtable declared in exynos9_decon.h for the
 * Tensor "gs301" DECON register topology. The sequences are ported from the
 * vendor cal_9865 DECON code (decon_reg.c); the register map lives in
 * regs-decon-gs301.h. This TU is deliberately separate from exynos9_decon.c
 * because the exynos910 and gs301 register headers collide by macro name.
 *
 * Scope: single active DECON, single primary window, DSI (video or command)
 * or DP output - enough to match the exynos7 DECON feature bar. DSC, CWB,
 * DQE, partial update, PLL-sleep and EWR are intentionally not ported.
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_modeset_lock.h>

#include "exynos9_decon.h"
#include "exynos_drm_dp.h"
#include "regs-decon-gs301.h"

#define ZD_MAX_DECON		3

/*
 * DSC configuration for the komodo (google,gs-km4) panel: dual DSC, two
 * 672x34 slices, 8.0 bpp, taken verbatim from the vendor panel's
 * drm_dsc_config (wqhd_pps_config). The bootloader programs the panel's DSC
 * decoder from these same parameters, so the DECON encoder PPS must match.
 *
 * This is hardcoded for the single gs301 DSI panel wired today (komodo). The
 * mainline-clean path is for the panel/connector to advertise its
 * drm_dsc_config and the DECON to read it; that is a follow-up.
 */
static const struct drm_dsc_config komodo_wqhd_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_width = 672,
	.slice_height = 34,
	.slice_count = 2,
	.simple_422 = false,
	.pic_width = 1344,
	.pic_height = 2992,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.bits_per_pixel = 128,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit1 = 11,
	.rc_quant_incr_limit0 = 11,
	.initial_xmit_delay = 512,
	.initial_dec_delay = 592,
	.block_pred_enable = true,
	.first_line_bpg_offset = 12,
	.initial_offset = 6144,
	.rc_buf_thresh = {
		14, 28, 42, 56, 70, 84, 98, 105,
		112, 119, 121, 123, 125, 126
	},
	.rc_range_params = {
		{ 0, 4, 2 }, { 0, 4, 0 }, { 1, 5, 0 }, { 1, 6, 62 },
		{ 3, 7, 60 }, { 3, 7, 58 }, { 3, 7, 56 }, { 3, 8, 56 },
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 9,
	.scale_increment_interval = 932,
	.nfl_bpg_offset = 745,
	.slice_bpg_offset = 616,
	.final_offset = 4336,
	.vbr_enable = false,
	.slice_chunk_size = 672,
	.dsc_version_minor = 2,
	.dsc_version_major = 1,
};

/* komodo FHD (1008x2244) DSC; see the panel driver for the shared derivation. */
static const struct drm_dsc_config komodo_fhd_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_width = 504,
	.slice_height = 34,
	.slice_count = 2,
	.simple_422 = false,
	.pic_width = 1008,
	.pic_height = 2244,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.bits_per_pixel = 128,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit1 = 11,
	.rc_quant_incr_limit0 = 11,
	.initial_xmit_delay = 512,
	.initial_dec_delay = 508,
	.block_pred_enable = true,
	.first_line_bpg_offset = 12,
	.initial_offset = 6144,
	.rc_buf_thresh = {
		14, 28, 42, 56, 70, 84, 98, 105,
		112, 119, 121, 123, 125, 126
	},
	.rc_range_params = {
		{ 0, 4, 2 }, { 0, 4, 0 }, { 1, 5, 0 }, { 1, 6, 62 },
		{ 3, 7, 60 }, { 3, 7, 58 }, { 3, 7, 56 }, { 3, 8, 56 },
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 7,
	.scale_increment_interval = 810,
	.nfl_bpg_offset = 745,
	.slice_bpg_offset = 821,
	.final_offset = 4336,
	.vbr_enable = false,
	.slice_chunk_size = 504,
	.dsc_version_minor = 2,
	.dsc_version_major = 1,
};

/* tokay TK4C (1080x2424), dual DSC with two 540x101 slices. */
static const struct drm_dsc_config tokay_tk4c_dsc = {
	.line_buf_depth = 9,
	.bits_per_component = 8,
	.convert_rgb = true,
	.slice_width = 540,
	.slice_height = 101,
	.slice_count = 2,
	.simple_422 = false,
	.pic_width = 1080,
	.pic_height = 2424,
	.rc_tgt_offset_high = 3,
	.rc_tgt_offset_low = 3,
	.bits_per_pixel = 128,
	.rc_edge_factor = 6,
	.rc_quant_incr_limit1 = 11,
	.rc_quant_incr_limit0 = 11,
	.initial_xmit_delay = 512,
	.initial_dec_delay = 526,
	.block_pred_enable = true,
	.first_line_bpg_offset = 12,
	.initial_offset = 6144,
	.rc_buf_thresh = {
		14, 28, 42, 56, 70, 84, 98, 105,
		112, 119, 121, 123, 125, 126
	},
	.rc_range_params = {
		{ 0, 4, 2 }, { 0, 4, 0 }, { 1, 5, 0 }, { 1, 6, 62 },
		{ 3, 7, 60 }, { 3, 7, 58 }, { 3, 7, 56 }, { 3, 8, 56 },
		{ 3, 9, 56 }, { 3, 10, 54 }, { 5, 11, 54 }, { 5, 12, 52 },
		{ 5, 13, 52 }, { 7, 13, 52 }, { 13, 15, 52 }
	},
	.rc_model_size = 8192,
	.flatness_min_qp = 3,
	.flatness_max_qp = 12,
	.initial_scale_value = 32,
	.scale_decrement_interval = 7,
	.scale_increment_interval = 2517,
	.nfl_bpg_offset = 246,
	.slice_bpg_offset = 258,
	.final_offset = 4336,
	.vbr_enable = false,
	.slice_chunk_size = 540,
	.dsc_version_minor = 2,
	.dsc_version_major = 1,
};

/* Porter-Duff window functions (WIN_FUNC_CON_0.WIN_FUNC_F) */
enum {
	ZD_PD_FUNC_COPY		= 0x1,
	ZD_PD_FUNC_USER_DEFINED	= 0xd,
};

/* blend sub-coefficients (WIN_FUNC_CON_1) */
enum {
	ZD_BND_COEF_ZERO		= 0x0,
	ZD_BND_COEF_ONE			= 0x1,
	ZD_BND_COEF_PLANE_ALPHA0	= 0x6,
	ZD_BND_COEF_ALPHA_MULT		= 0xA,
	ZD_BND_COEF_1_M_ALPHA_MULT	= 0xB,
};

#define ZD_ALPHA_MULT_SRC_SEL_AF	0x2

/* OF_PIXEL_ORDER swap values */
#define ZD_DECON_RGB			0x0
#define ZD_DECON_BGR			0x4

static inline u32 zd_main_read(struct decon_context *ctx, u32 off)
{
	return readl(ctx->gs301.main + off);
}

static inline void zd_main_write(struct decon_context *ctx, u32 off, u32 val)
{
	writel(val, ctx->gs301.main + off);
}

static inline void zd_main_write_mask(struct decon_context *ctx, u32 off, u32 val, u32 mask)
{
	u32 old = zd_main_read(ctx, off);

	writel((val & mask) | (old & ~mask), ctx->gs301.main + off);
}

static inline u32 zd_win_read(struct decon_context *ctx, u32 off)
{
	return readl(ctx->gs301.win + off);
}

static inline void zd_win_write(struct decon_context *ctx, u32 off, u32 val)
{
	writel(val, ctx->gs301.win + off);
}

static inline void zd_win_write_mask(struct decon_context *ctx, u32 off, u32 val, u32 mask)
{
	u32 old = zd_win_read(ctx, off);

	writel((val & mask) | (old & ~mask), ctx->gs301.win + off);
}

static inline void zd_sub_write(struct decon_context *ctx, u32 off, u32 val)
{
	writel(val, ctx->gs301.sub + off);
}

static inline void zd_wincon_write_mask(struct decon_context *ctx, u32 off, u32 val, u32 mask)
{
	u32 old = readl(ctx->gs301.wincon + off);

	writel((val & mask) | (old & ~mask), ctx->gs301.wincon + off);
}

/* ------------------------------------------------------------------ */
/* Global control							      */
/* ------------------------------------------------------------------ */

static int gs301_reg_reset(struct decon_context *ctx)
{
	u32 val;
	int ret;

	zd_main_write_mask(ctx, ZD_GLOBAL_CON, ~0, ZD_GLOBAL_CON_SRESET);
	ret = readl_poll_timeout_atomic(ctx->gs301.main + ZD_GLOBAL_CON, val,
					!(val & ZD_GLOBAL_CON_SRESET), 10, 2000);
	if (ret)
		pr_err("decon%u: failed to reset\n", ctx->idx);

	return ret;
}

static void gs301_reg_set_operation_mode(struct decon_context *ctx, enum decon_op_mode mode)
{
	u32 val = (mode == DECON_MIPI_COMMAND_MODE) ?
			  ZD_GLOBAL_CON_OPERATION_MODE_CMD_F :
			  ZD_GLOBAL_CON_OPERATION_MODE_VIDEO_F;

	zd_main_write_mask(ctx, ZD_GLOBAL_CON, val,
			   ZD_GLOBAL_CON_OPERATION_MODE_F);
}

static void gs301_reg_direct_on_off(struct decon_context *ctx, bool en)
{
	u32 val = en ? ~0 : 0;

	zd_main_write_mask(ctx, ZD_GLOBAL_CON, val,
			   ZD_GLOBAL_CON_DECON_EN | ZD_GLOBAL_CON_DECON_EN_F);
}

static void gs301_reg_per_frame_off(struct decon_context *ctx)
{
	zd_main_write_mask(ctx, ZD_GLOBAL_CON, 0, ZD_GLOBAL_CON_DECON_EN_F);
}

static bool gs301_reg_get_run_status(struct decon_context *ctx)
{
	return !!(zd_main_read(ctx, ZD_GLOBAL_CON) & ZD_GLOBAL_CON_RUN_STATUS);
}

static int gs301_reg_wait_run_status(struct decon_context *ctx, unsigned long timeout_us)
{
	u32 val;

	return readl_poll_timeout_atomic(ctx->gs301.main + ZD_GLOBAL_CON, val,
					 (val & ZD_GLOBAL_CON_RUN_STATUS), 10,
					 timeout_us);
}

static int gs301_reg_wait_run_is_off(struct decon_context *ctx, unsigned long timeout_us)
{
	u32 val;

	return readl_poll_timeout_atomic(ctx->gs301.main + ZD_GLOBAL_CON, val,
					 !(val & ZD_GLOBAL_CON_RUN_STATUS), 10,
					 timeout_us);
}

/* clock gating is left disabled during bring-up */
static void gs301_reg_set_clkgate_mode(struct decon_context *ctx, bool en)
{
	u32 val = en ? ~0 : 0;

	zd_main_write_mask(ctx, ZD_CLOCK_CON(ctx->idx), val,
			   ZD_CLOCK_CON_AUTO_CG_MASK | ZD_CLOCK_CON_QACTIVE_MASK);
}

static void gs301_reg_set_bpc(struct decon_context *ctx, u32 bpc)
{
	u32 val = (bpc == 10) ? ZD_GLOBAL_CON_TEN_BPC_MODE_F : 0;

	zd_main_write_mask(ctx, ZD_GLOBAL_CON, val,
			   ZD_GLOBAL_CON_TEN_BPC_MODE_MASK);
}

/* ------------------------------------------------------------------ */
/* SRAM sharing							      */
/* ------------------------------------------------------------------ */

/*
 * Static SRAM assignment for bring-up (vendor: decon0 owns 11 instances,
 * decon1 the next 11, decon2 shares the rest dynamically). decon2 is not used,
 * so the rest goes to whichever DECON is writing frames back to memory.
 */
static const u64 zd_pri_sram[ZD_MAX_DECON] = {
	GENMASK_ULL(10, 0),
	GENMASK_ULL(21, 11),
	0,
};

#define ZD_SHARED_SRAM	GENMASK_ULL(32, 22)

static void gs301_reg_set_writeback_sram(struct decon_context *ctx, bool on)
{
	u64 sram = on ? ZD_SHARED_SRAM : 0;
	int i, j;

	for (j = 0; j < ZD_SRAM_EN_OF_PRI_REG_CNT; j++) {
		u32 val = 0;

		for (i = 0; i < ZD_SRAM_EN_CNT; i++)
			if (sram & BIT_ULL(8 * j + i))
				val |= ZD_SRAM_EN_ID(i);
		zd_main_write(ctx, ZD_SRAM_EN_OF_SEC(j), val);
	}
	zd_main_write(ctx, ZD_SRAM_EN_OF_SEC_4, on ? ZD_SRAM32_EN_F : 0);
}

static void gs301_reg_set_sram_enable(struct decon_context *ctx)
{
	int i, j;

	for (j = 0; j < ZD_SRAM_EN_OF_PRI_REG_CNT; j++) {
		u32 val = 0;

		for (i = 0; i < ZD_SRAM_EN_CNT; i++) {
			if (zd_pri_sram[ctx->idx] & BIT_ULL(8 * j + i))
				val |= ZD_SRAM_EN_ID(i);
		}
		zd_main_write(ctx, ZD_SRAM_EN_OF_PRI(j), val);
		zd_main_write(ctx, ZD_SRAM_EN_OF_SEC(j), 0);
	}

	if (zd_pri_sram[ctx->idx] & BIT_ULL(32))
		zd_main_write(ctx, ZD_SRAM_EN_OF_PRI_4, ZD_SRAM32_EN_F);
}

/* ------------------------------------------------------------------ */
/* OUTFIFO / blender / data path					      */
/* ------------------------------------------------------------------ */

static void gs301_reg_set_outfifo_size(struct decon_context *ctx, u32 width, u32 height)
{
	zd_main_write(ctx, ZD_OF_SIZE_0,
		      ZD_OUTFIFO_HEIGHT_F(height) | ZD_OUTFIFO_WIDTH_F(width));
	zd_main_write_mask(ctx, ZD_OF_TH_TYPE, ZD_OUTFIFO_TH_1H_F,
			   ZD_OUTFIFO_TH_MASK);
}

static void gs301_reg_set_rgb_order(struct decon_context *ctx, u32 order)
{
	zd_main_write_mask(ctx, ZD_OF_PIXEL_ORDER,
			   ZD_OUTFIFO_PIXEL_ORDER_SWAP_F(order),
			   ZD_OUTFIFO_PIXEL_ORDER_SWAP_MASK);
}

static void gs301_reg_set_blender_bg_size(struct decon_context *ctx, u32 width, u32 height)
{
	zd_main_write(ctx, ZD_BLD_BG_IMG_SIZE_PRI,
		      ZD_BLENDER_BG_HEIGHT_F(height) |
			      ZD_BLENDER_BG_WIDTH_F(width));
}

static void gs301_reg_set_latency_monitor_enable(struct decon_context *ctx, bool en)
{
	zd_main_write_mask(ctx, ZD_OF_LAT_MON, en ? ~0 : 0,
			   ZD_LATENCY_COUNTER_ENABLE);
}

/*
 * Program the OUTFIFO read urgent + DTA thresholds (vendor decon_reg_set_urgent,
 * values from zumapro-drm-dpu.dtsi decon0). Without this the IDMA is not raised
 * to priority when the OUTFIFO runs low, so under a real framebuffer feed the
 * fifo underruns partway down the frame and frame_done never fires. Write path
 * urgent is unused (wr_en = 0).
 */
static void gs301_reg_set_urgent(struct decon_context *ctx)
{
	zd_main_write_mask(ctx, ZD_OF_URGENT_EN, ZD_READ_URGENT_GENERATION_EN_F,
			   ZD_READ_URGENT_GENERATION_EN_F |
			   ZD_WRITE_URGENT_GENERATION_EN_F);
	zd_main_write(ctx, ZD_OF_RD_URGENT_0,
		      ZD_READ_URGENT_HIGH_THRESHOLD_F(0x800) |
		      ZD_READ_URGENT_LOW_THRESHOLD_F(0x400));
	zd_main_write(ctx, ZD_OF_RD_URGENT_1, ZD_READ_URGENT_WAIT_CYCLE_F(0x10));
	zd_main_write_mask(ctx, ZD_OF_DTA_CONTROL, ZD_DTA_EN_F, ZD_DTA_EN_F);
	zd_main_write(ctx, ZD_OF_DTA_THRESHOLD,
		      ZD_DTA_HIGH_TH_F(0x3200) | ZD_DTA_LOW_TH_F(0x600));
}

/*
 * Route the blended output to the requested interface. In single-DSI mode
 * only OUTIF_DSI0 is used regardless of which physical DSIM drives the panel;
 * the DSIMIF_SEL register picks which DECON's OUTFIFO feeds the DSIMIF.
 */
static void gs301_reg_set_data_path(struct decon_context *ctx, enum decon_out_type out_type,
				   bool dsc)
{
	u32 sel = (ctx->idx == 1) ? ZD_DECON1_OFIFO0 : ZD_DECON0_OFIFO0;
	u32 val;

	if ((out_type & DECON_OUT_DSI0) && (out_type & DECON_OUT_DSI1)) {
		/* dual DSI */
		val = ZD_OUTIF_DSI0 | ZD_OUTIF_DSI1;
		zd_sub_write(ctx, ZD_DSIMIF_SEL(0), ZD_SEL_DSIM(ZD_DECON0_OFIFO0));
		zd_sub_write(ctx, ZD_DSIMIF_SEL(1), ZD_SEL_DSIM(ZD_DECON0_OFIFO1));
	} else if (out_type & DECON_OUT_DSI1) {
		val = ZD_OUTIF_DSI0;
		zd_sub_write(ctx, ZD_DSIMIF_SEL(1), ZD_SEL_DSIM(sel));
	} else if (out_type & DECON_OUT_DSI0) {
		val = ZD_OUTIF_DSI0;
		zd_sub_write(ctx, ZD_DSIMIF_SEL(0), ZD_SEL_DSIM(sel));
	} else if (out_type & DECON_OUT_DP0) {
		val = ZD_OUTIF_DPIF;
		zd_sub_write(ctx, ZD_DPIF_SEL(0), ZD_SEL_DP(ctx->idx));
	} else if (out_type & DECON_OUT_DP1) {
		val = ZD_OUTIF_DPIF;
		zd_sub_write(ctx, ZD_DPIF_SEL(1), ZD_SEL_DP(ctx->idx));
	} else if (out_type & DECON_OUT_WB) {
		val = ZD_OUTIF_WB;
	} else {
		val = ZD_OUTIF_DSI0;
		zd_sub_write(ctx, ZD_DSIMIF_SEL(0), ZD_SEL_DSIM(sel));
	}

	if (dsc)
		val |= ZD_COMP_DSCC | ZD_COMP_DSC(1) | ZD_COMP_DSC(0);

	zd_main_write_mask(ctx, ZD_DATA_PATH_CON_0, ZD_COMP_OUTIF_PATH_F(val),
			   ZD_COMP_OUTIF_PATH_MASK);
}

/* ------------------------------------------------------------------ */
/* DSC encoders							      */
/* ------------------------------------------------------------------ */

/*
 * Compressed output width per encoder, from the vendor formula
 * (cal_common/exynos_panel.h decon_get_comp_dsc_width):
 *   DIV_ROUND_UP(DIV_ROUND_UP(slice_width * bpc, 8), 6) * 2
 */
static u32 gs301_dsc_comp_width(const struct drm_dsc_config *cfg)
{
	u32 slice_px = DIV_ROUND_UP(cfg->slice_width * cfg->bits_per_component,
				    8);

	return DIV_ROUND_UP(slice_px, 6) * 2;
}

/*
 * The encoders come out of the bootloader configured for its own geometry, and
 * nothing else here resets them. Reset before programming (vendor
 * dsc_reg_swreset); the bit is self-clearing.
 */
static void gs301_reg_dsc_swreset(struct decon_context *ctx, u32 dsc_id)
{
	u32 val;

	writel(ZD_DSC_SW_RESET, ctx->gs301.sub + ZD_DSC_CONTROL1(dsc_id));
	if (readl_poll_timeout_atomic(ctx->gs301.sub + ZD_DSC_CONTROL1(dsc_id), val,
				      !(val & ZD_DSC_SW_RESET), 10, 2000))
		pr_warn("decon%u: DSC%u reset did not clear\n", ctx->idx, dsc_id);
}

static void gs301_reg_dsc_config_control(struct decon_context *ctx, u32 dsc_id, u32 ds_en,
					u32 sm_ch, u32 slice_width)
{
	u32 remainder = (slice_width % 3) ? (slice_width % 3) : 3;
	u32 grpcntline = (slice_width + 2) / 3;

	gs301_reg_dsc_swreset(ctx, dsc_id);

	writel(ZD_DSC_CONTROL0_BOOT_VALUE, ctx->gs301.sub + ZD_DSC_CONTROL0(dsc_id));

	writel(ZD_DSC_SWAP(0x0, 0x1, 0x0) | ZD_DSC_DUAL_SLICE_EN_F(ds_en) |
		       ZD_DSC_SLICE_MODE_CH_F(sm_ch) |
		       ZD_DSC_FLATNESS_DET_TH_F(0x2),
	       ctx->gs301.sub + ZD_DSC_CONTROL1(dsc_id));

	writel(ZD_DSC_REMAINDER_F(remainder) | ZD_DSC_GRPCNTLINE_F(grpcntline),
	       ctx->gs301.sub + ZD_DSC_CONTROL3(dsc_id));
}

/*
 * Program one DSC encoder's PPS.
 *
 * With one slice per encoder, the encoder's picture width is the slice width.
 * With both slices on ENC0, use the full picture width from the panel PPS.
 */
static void gs301_reg_dsc_set_pps(struct decon_context *ctx, u32 dsc_id,
				 const struct drm_dsc_config *cfg, bool slice_local)
{
	struct drm_dsc_picture_parameter_set pps;
	struct drm_dsc_config enc_cfg = *cfg;
	const u8 *raw = (const u8 *)&pps;
	int i;

	if (slice_local)
		enc_cfg.pic_width = cfg->slice_width;

	drm_dsc_pps_payload_pack(&pps, &enc_cfg);

	/* PPS bytes 0..87, 4 bytes (big-endian) per register from +0x40 */
	for (i = 0; i < ZD_DSC_PPS_REG_CNT; i++)
		writel(get_unaligned_be32(raw + i * 4),
		       ctx->gs301.sub + ZD_DSC_PPS00_03(dsc_id) + i * 4);
}

static void gs301_reg_set_dsc(struct decon_context *ctx, const struct drm_dsc_config *cfg)
{
	/* an encoder to every slice, so none has to take turns */
	u32 ds_en = 0;
	u32 sm_ch = 1;
	u32 dsc_id;

	for (dsc_id = 0; dsc_id < cfg->slice_count; dsc_id++) {
		gs301_reg_dsc_config_control(ctx, dsc_id, ds_en, sm_ch,
					    cfg->slice_width);
		gs301_reg_dsc_set_pps(ctx, dsc_id, cfg, true);
	}
}

/* OUTFIFO sizing for a DSC (compressed) output. */
static void gs301_reg_set_outfifo_dsc(struct decon_context *ctx, const struct drm_dsc_config *cfg,
				     u32 height)
{
	u32 comp_w = gs301_dsc_comp_width(cfg);

	zd_main_write(ctx, ZD_OF_SIZE_0,
		      ZD_OUTFIFO_HEIGHT_F(height) | ZD_OUTFIFO_WIDTH_F(comp_w));
	/* dual DSC on decon0 uses the second outfifo too */
	if (cfg->slice_count == 2)
		zd_main_write(ctx, ZD_OF_SIZE_1, ZD_OUTFIFO_1_WIDTH_F(comp_w));
	zd_main_write(ctx, ZD_OF_SIZE_2,
		      ZD_OUTFIFO_COMPRESSED_SLICE_HEIGHT_F(cfg->slice_height) |
			      ZD_OUTFIFO_COMPRESSED_SLICE_WIDTH_F(comp_w));
	zd_main_write_mask(ctx, ZD_OF_TH_TYPE, ZD_OUTFIFO_TH_1H_F,
			   ZD_OUTFIFO_TH_MASK);
}

/* ------------------------------------------------------------------ */
/* Triggers / shadow update / interrupts				      */
/* ------------------------------------------------------------------ */

static void gs301_reg_init_trigger(struct decon_context *ctx, const struct decon_mode *mode)
{
	u32 mask = ZD_HW_TRIG_EN | ZD_HW_TRIG_SEL_MASK | ZD_HW_TRIG_MASK_DECON;
	u32 val;

	/*
	 * Video mode frames are paced by the output interface, not by a
	 * trigger. Masking the trigger here strands the DECON, because
	 * gs301_reg_set_trigger() returns early in video mode and so never
	 * unmasks it: the block sits in RUN and emits nothing.
	 */
	if (mode->op_mode == DECON_VIDEO_MODE) {
		val = 0;
	} else {
		val = (mode->te_mode == DECON_SW_TRIG) ? 0 : ZD_HW_TRIG_EN;
		/* default HW TE source; keep the trigger masked until start */
		val |= ZD_HW_TRIG_SEL_FROM_DDI0;
		val |= ZD_HW_TRIG_MASK_DECON;
	}

	zd_main_write_mask(ctx, ZD_TRIG_CON, val, mask);
}

static void gs301_reg_set_trigger(struct decon_context *ctx, const struct decon_mode *mode,
				 enum decon_set_trig trig)
{
	u32 val, mask;

	if (mode->op_mode == DECON_VIDEO_MODE)
		return;

	if (mode->te_mode == DECON_SW_TRIG) {
		val = (trig == DECON_TRIG_UNMASK) ?
			      (ZD_SW_TRIG_EN | ZD_SW_TRIG_DET_EN) : 0;
		mask = ZD_HW_TRIG_EN | ZD_SW_TRIG_EN | ZD_SW_TRIG_DET_EN;
	} else {
		val = (trig == DECON_TRIG_UNMASK) ? ZD_HW_TRIG_EN :
						    ZD_HW_TRIG_MASK_DECON;
		mask = ZD_HW_TRIG_EN | ZD_HW_TRIG_MASK_DECON;
	}

	zd_main_write_mask(ctx, ZD_TRIG_CON, val, mask);
}

static void gs301_reg_update_req_global(struct decon_context *ctx)
{
	/*
	 * Request a shadow -> active latch on the next HW-TE trigger. In command
	 * mode the vendor issues decon_reg_all_win_shadow_update_req() (all
	 * per-window bits, FOR_DECON) alongside the global/compress request every
	 * frame; without the window bits the DECON keeps scanning out the
	 * previously-latched (bootloader) window and the reprogrammed window sits
	 * unlatched in shadow. Request all three so window, compress and global
	 * config latch together.
	 */
	u32 mask = ZD_SHD_REG_UP_REQ_GLOBAL | ZD_SHD_REG_UP_REQ_FOR_DECON;

	if (ctx->idx != 2)
		mask |= ZD_SHD_REG_UP_REQ_CMP;

	zd_main_write_mask(ctx, ZD_SHD_REG_UP_REQ, ~0, mask);
}

static void gs301_reg_clear_int_all(struct decon_context *ctx)
{
	zd_main_write_mask(ctx, ZD_DECON_INT_PEND, ~0,
			   ZD_INT_PEND_FRAME_DONE | ZD_INT_PEND_FRAME_START);
	zd_main_write_mask(ctx, ZD_DECON_INT_PEND_EXTRA, ~0,
			   ZD_INT_PEND_RESOURCE_CONFLICT | ZD_INT_PEND_TIME_OUT);
}

static void gs301_reg_set_interrupts(struct decon_context *ctx, bool en)
{
	gs301_reg_clear_int_all(ctx);

	if (en) {
		u32 val = ZD_INT_EN_FRAME_DONE | ZD_INT_EN_FRAME_START |
			  ZD_INT_EN_EXTRA | ZD_INT_EN;

		zd_main_write_mask(ctx, ZD_DECON_INT_EN, val, ZD_INT_EN_MASK);
		zd_main_write(ctx, ZD_DECON_INT_EN_EXTRA,
			      ZD_INT_EN_RESOURCE_CONFLICT | ZD_INT_EN_TIME_OUT);
	} else {
		zd_main_write_mask(ctx, ZD_DECON_INT_EN, 0,
				   ZD_INT_EN_EXTRA | ZD_INT_EN);
	}
}

/* ------------------------------------------------------------------ */
/* Window (blend / geometry / colormap / enable)			      */
/* ------------------------------------------------------------------ */

static void gs301_reg_set_win_bnd_function(struct decon_context *ctx, u32 win,
					  enum decon_blend_mode blend,
					  u32 plane_alpha)
{
	u32 af_d = ZD_BND_COEF_ONE, ab_d = ZD_BND_COEF_ZERO;
	u32 af_a = ZD_BND_COEF_ONE, ab_a = ZD_BND_COEF_ZERO;
	bool is_plane_a = (plane_alpha > 0) && (plane_alpha <= 0xff);

	if (blend == DECON_BLENDING_NONE && is_plane_a) {
		af_d = ZD_BND_COEF_PLANE_ALPHA0;
		af_a = ZD_BND_COEF_PLANE_ALPHA0;
	} else if (blend == DECON_BLENDING_COVERAGE) {
		af_d = ZD_BND_COEF_ALPHA_MULT;
		ab_d = ZD_BND_COEF_1_M_ALPHA_MULT;
		af_a = ZD_BND_COEF_ALPHA_MULT;
		ab_a = ZD_BND_COEF_1_M_ALPHA_MULT;
	} else if (blend == DECON_BLENDING_PREMULT) {
		af_d = ZD_BND_COEF_PLANE_ALPHA0;
		ab_d = ZD_BND_COEF_1_M_ALPHA_MULT;
		af_a = ZD_BND_COEF_PLANE_ALPHA0;
		ab_a = ZD_BND_COEF_1_M_ALPHA_MULT;
	}

	zd_win_write_mask(ctx, ZD_WIN_FUNC_CON_0(win),
			  ZD_WIN_ALPHA1_F(0) | ZD_WIN_ALPHA0_F(plane_alpha),
			  ZD_WIN_ALPHA1_MASK | ZD_WIN_ALPHA0_MASK);
	zd_win_write_mask(ctx, ZD_WIN_FUNC_CON_0(win),
			  ZD_WIN_ALPHA_MULT_SRC_SEL_F(ZD_ALPHA_MULT_SRC_SEL_AF),
			  ZD_WIN_ALPHA_MULT_SRC_SEL_MASK);
	zd_win_write_mask(ctx, ZD_WIN_FUNC_CON_0(win),
			  ZD_WIN_FUNC_F(ZD_PD_FUNC_USER_DEFINED),
			  ZD_WIN_FUNC_MASK);
	zd_win_write_mask(ctx, ZD_WIN_FUNC_CON_1(win),
			  ZD_WIN_FG_ALPHA_D_SEL_F(af_d) |
				  ZD_WIN_BG_ALPHA_D_SEL_F(ab_d) |
				  ZD_WIN_FG_ALPHA_A_SEL_F(af_a) |
				  ZD_WIN_BG_ALPHA_A_SEL_F(ab_a),
			  ZD_WIN_FG_ALPHA_D_SEL_MASK | ZD_WIN_BG_ALPHA_D_SEL_MASK |
				  ZD_WIN_FG_ALPHA_A_SEL_MASK |
				  ZD_WIN_BG_ALPHA_A_SEL_MASK);
}

static void gs301_reg_set_winmap(struct decon_context *ctx, u32 win, u32 argb, bool en)
{
	u32 a = (argb >> 24) & 0xff;
	u32 r = (argb >> 16) & 0xff;
	u32 g = (argb >> 8) & 0xff;
	u32 b = (argb >> 0) & 0xff;

	zd_wincon_write_mask(ctx, ZD_DECON_CON_WIN(win), en ? ~0 : 0,
			     ZD_WIN_MAPCOLOR_EN_F);

	zd_win_write_mask(ctx, ZD_WIN_COLORMAP_0(win),
			  ZD_WIN_MAPCOLOR_A_F(a) | ZD_WIN_MAPCOLOR_R_F(r),
			  ZD_WIN_MAPCOLOR_A_MASK | ZD_WIN_MAPCOLOR_R_MASK);
	zd_win_write_mask(ctx, ZD_WIN_COLORMAP_1(win),
			  ZD_WIN_MAPCOLOR_G_F(g) | ZD_WIN_MAPCOLOR_B_F(b),
			  ZD_WIN_MAPCOLOR_G_MASK | ZD_WIN_MAPCOLOR_B_MASK);
}

static void gs301_reg_config_win_channel(struct decon_context *ctx, u32 win, u32 ch)
{
	/* L7 layer is not present on gs301 - skip the gap */
	if (ch > 6)
		ch++;

	zd_wincon_write_mask(ctx, ZD_DECON_CON_WIN(win), ZD_WIN_CHMAP_F(ch),
			     ZD_WIN_CHMAP_MASK);
}

static void gs301_reg_set_win_enable(struct decon_context *ctx, u32 win, bool en)
{
	zd_wincon_write_mask(ctx, ZD_DECON_CON_WIN(win), en ? ~0 : 0,
			     ZD_WIN_EN_F);
}

/* ------------------------------------------------------------------ */
/* decon_cal_ops							      */
/* ------------------------------------------------------------------ */

/* What userspace gets, and what the hardware's points are picked from. */
#define GS301_LUT_SIZE	256

static int gs301_decon_init(struct decon_context *ctx,
			   struct platform_device *pdev)
{
	const struct {
		const char *name;
		void __iomem **base;
	} blocks[] = {
		{ "main", &ctx->gs301.main },
		{ "win", &ctx->gs301.win },
		{ "sub", &ctx->gs301.sub },
		{ "wincon", &ctx->gs301.wincon },
	};
	struct resource *dqe;
	int i;

	if (ctx->idx >= ZD_MAX_DECON)
		return -EINVAL;

	/*
	 * Mapped without claiming the regions: DECON instances share the
	 * window and sub blocks (decon0 and decon1 both describe 0x19480000
	 * and 0x19490000), so an exclusive request would leave whichever
	 * probes second with -EBUSY.
	 */
	for (i = 0; i < ARRAY_SIZE(blocks); i++) {
		struct resource *res;
		void __iomem *base;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   blocks[i].name);
		if (!res)
			return -EINVAL;

		base = devm_ioremap(ctx->dev, res->start, resource_size(res));
		if (!base)
			return -ENOMEM;
		*blocks[i].base = base;
	}

	dqe = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dqe");
	if (dqe) {
		ctx->gs301.dqe_phys = dqe->start;
		ctx->gs301.dqe = devm_platform_ioremap_resource_byname(pdev, "dqe");
		if (IS_ERR(ctx->gs301.dqe))
			return PTR_ERR(ctx->gs301.dqe);

		ctx->gs301.dqe_cgc = devm_platform_ioremap_resource_byname(pdev,
								       "dqe-cgc");
		if (IS_ERR(ctx->gs301.dqe_cgc))
			return PTR_ERR(ctx->gs301.dqe_cgc);

		ctx->lut_size = GS301_LUT_SIZE;
	}

	return 0;
}

/*
 * Return the DSC config for this output, or NULL for an uncompressed path.
 * Match each currently wired Pixel panel by its native resolution.
 */
static const struct drm_dsc_config *
gs301_decon_dsc(const struct decon_config *cfg)
{
	static const struct drm_dsc_config *const dscs[] = {
		&komodo_wqhd_dsc, &komodo_fhd_dsc, &tokay_tk4c_dsc,
	};
	unsigned int i;

	if (!(cfg->out_type & DECON_OUT_DSI))
		return NULL;

	/*
	 * The panel's own config, published by the DSIM. It has to describe the
	 * mode being set: the DECON's encoders and the DDIC's decoder are
	 * programmed from separate copies (the panel driver sends its own PPS),
	 * and compressing to a geometry the panel is not decoding puts noise on
	 * the screen rather than failing.
	 */
	if (cfg->dsc && cfg->dsc->pic_width == cfg->image_width &&
	    cfg->dsc->pic_height == cfg->image_height)
		return cfg->dsc;

	for (i = 0; i < ARRAY_SIZE(dscs); i++)
		if (cfg->image_width == dscs[i]->pic_width &&
		    cfg->image_height == dscs[i]->pic_height)
			return dscs[i];

	return NULL;
}

/*
 * Put every stage of the DQE in a known state, which is off. The bootloader
 * may have left any of them on, and they all take effect together.
 */
static void gs301_reg_dqe_init(struct decon_context *ctx, u32 width, u32 height)
{
	static const u16 stages[] = {
		ZQ_ATC_CONTROL, ZQ_HSC_CONTROL, ZQ_GAMMA_MATRIX_CON,
		ZQ_DEGAMMA_CON, ZQ_LINEAR_MATRIX_CON, ZQ_REGAMMA_CON,
		ZQ_CGC_DITHER, ZQ_DISP_DITHER,
	};
	void __iomem *dqe = ctx->gs301.dqe;
	int i;

	writel(height << 16 | width, dqe + ZQ_TOP_IMG_SIZE);
	writel(height << 16 | width, dqe + ZQ_TOP_FRM_SIZE);
	writel(height * width, dqe + ZQ_TOP_FRM_PXL_NUM);
	writel(0, dqe + ZQ_TOP_PARTIAL_START);
	writel(0, dqe + ZQ_TOP_PARTIAL_CON);

	for (i = 0; i < ARRAY_SIZE(stages); i++)
		writel(0, dqe + stages[i]);

	writel(0, ctx->gs301.dqe_cgc + ZQ_CGC_CON);
}

static int gs301_decon_enable(struct decon_context *ctx)
{
	struct decon_config *cfg = &ctx->config;
	u32 bg_w = (cfg->mode.dsi_mode == DSI_MODE_DUAL_DSI) ?
			   cfg->image_width * 2 : cfg->image_width;
	const struct drm_dsc_config *dsc = gs301_decon_dsc(cfg);
	/* compressed output uses RGB order; raw DSI uses BGR */
	u32 order = ((cfg->out_type & DECON_OUT_DSI) && !dsc) ? ZD_DECON_BGR :
								ZD_DECON_RGB;
	int i;

	/*
	 * Clean stop before reconfiguring. The DCS command path reaches the panel
	 * fine, but the DECON-driven pixel stream never updated the visible GRAM:
	 * reconfiguring the still-running bootloader DECON left the DSIM's
	 * per-frame write_memory framing continuing mid-stream, so the panel kept
	 * dropping the writes. Per-frame-off the DECON and wait for it to go idle
	 * so the next frame begins a fresh write_memory_start. The panel keeps its
	 * image from GRAM self-refresh while the DECON is briefly stopped.
	 */
	gs301_reg_per_frame_off(ctx);
	if (gs301_reg_wait_run_is_off(ctx, 20 * 1000))
		pr_warn("decon%u: still running before reinit (GLOBAL_CON 0x%08x)\n",
			ctx->idx, zd_main_read(ctx, ZD_GLOBAL_CON));

	/*
	 * Handover reinit (vendor _decon_reinit_locked): clear any windows the
	 * bootloader left enabled before reconfiguring.
	 */
	for (i = 0; i < ctx->win_cnt; i++)
		gs301_reg_set_win_enable(ctx, ctx->first_win + i, false);

	/* init (vendor decon_reg_init) */
	gs301_reg_set_clkgate_mode(ctx, false);
	/* vendor decon_reg_set_qactive_pll_mode(1) for DP: keep the PLL request up */
	if (cfg->out_type & DECON_OUT_DP)
		zd_main_write_mask(ctx, ZD_CLOCK_CON(ctx->idx), ~0,
				   ZD_CLOCK_CON_QACTIVE_PLL_ON);
	gs301_reg_set_sram_enable(ctx);
	gs301_reg_set_operation_mode(ctx, cfg->mode.op_mode);
	gs301_reg_set_blender_bg_size(ctx, bg_w, cfg->image_height);
	gs301_reg_set_bpc(ctx, cfg->out_bpc);
	gs301_reg_set_latency_monitor_enable(ctx, true);
	gs301_reg_set_urgent(ctx);
	gs301_reg_set_rgb_order(ctx, order);
	gs301_reg_set_data_path(ctx, cfg->out_type, dsc != NULL);
	/* DSC path must be set up after the data path enables the encoders */
	if (dsc) {
		gs301_reg_set_dsc(ctx, dsc);
		gs301_reg_set_outfifo_dsc(ctx, dsc, cfg->image_height);
	} else {
		gs301_reg_set_outfifo_size(ctx, cfg->image_width,
					  cfg->image_height);
	}
	if (ctx->gs301.dqe)
		gs301_reg_dqe_init(ctx, cfg->image_width, cfg->image_height);
	gs301_reg_init_trigger(ctx, &cfg->mode);
	gs301_reg_clear_int_all(ctx);

	/*
	 * Video mode (the DP) runs from the first flush instead, which comes
	 * after the encoder enable; the vendor direct-ons a video-mode DECON in
	 * every flush and never here.
	 */
	if (cfg->mode.op_mode == DECON_VIDEO_MODE) {
		gs301_reg_set_interrupts(ctx, true);
		return 0;
	}

	/* start (vendor decon_reg_start) */
	gs301_reg_direct_on_off(ctx, true);
	gs301_reg_update_req_global(ctx);
	gs301_reg_wait_run_status(ctx, 20 * 1000);
	gs301_reg_set_trigger(ctx, &cfg->mode, DECON_TRIG_UNMASK);

	gs301_reg_set_interrupts(ctx, true);

	return 0;
}

static int gs301_decon_disable(struct decon_context *ctx)
{
	const struct decon_mode *mode = &ctx->config.mode;
	/* one frame at 60fps + 20% margin, in us */
	const unsigned long timeout_us = (1000 / 60 * 12 / 10 + 5) * 1000;
	int ret;

	gs301_reg_set_interrupts(ctx, false);

	if (!gs301_reg_get_run_status(ctx))
		return 0;

	gs301_reg_set_trigger(ctx, mode, DECON_TRIG_MASK);

	/* try a clean per-frame off first */
	gs301_reg_per_frame_off(ctx);
	gs301_reg_update_req_global(ctx);

	ret = gs301_reg_wait_run_is_off(ctx, timeout_us);
	if (!ret) {
		gs301_reg_reset(ctx);
		return 0;
	}

	/* per-frame off timed out: force instant off */
	gs301_reg_direct_on_off(ctx, false);
	gs301_reg_update_req_global(ctx);
	ret = gs301_reg_wait_run_is_off(ctx, timeout_us);
	gs301_reg_clear_int_all(ctx);
	/* a frame cut off mid-way leaves lines in the OUTFIFO; the next start would emit them first */
	gs301_reg_reset(ctx);

	return ret;
}

static void gs301_decon_set_te(struct decon_context *ctx,
			      enum decon_set_trig trig)
{
	gs301_reg_set_trigger(ctx, &ctx->config.mode, trig);
}

static void gs301_decon_enable_window(struct decon_context *ctx, u32 win,
				     struct decon_win_config *config)
{
	u32 start_pos = ZD_WIN_STRPTR_Y_F(config->y) |
			ZD_WIN_STRPTR_X_F(config->x);
	u32 end_pos = ZD_WIN_ENDPTR_Y_F(config->y + config->h - 1) |
		      ZD_WIN_ENDPTR_X_F(config->x + config->w - 1);

	gs301_reg_set_win_bnd_function(ctx, win, config->blend_mode,
				      config->alpha);
	zd_win_write(ctx, ZD_WIN_START_POSITION(win), start_pos);
	zd_win_write(ctx, ZD_WIN_END_POSITION(win), end_pos);
	zd_win_write(ctx, ZD_WIN_START_TIME_CON(win), config->start_time);
	gs301_reg_set_winmap(ctx, win, config->color_map.val,
			    config->color_map.en);
	gs301_reg_config_win_channel(ctx, win, config->dpp_type);
	gs301_reg_set_win_enable(ctx, win, true);
}

static void gs301_decon_disable_window(struct decon_context *ctx, u32 win)
{

	zd_win_write(ctx, ZD_WIN_FUNC_CON_0(win), 0);
	zd_win_write(ctx, ZD_WIN_FUNC_CON_1(win), 0);
	zd_win_write(ctx, ZD_WIN_START_POSITION(win), 0);
	zd_win_write(ctx, ZD_WIN_END_POSITION(win), 0);
	zd_win_write(ctx, ZD_WIN_START_TIME_CON(win), 0);
	gs301_reg_set_win_enable(ctx, win, false);
}

static void gs301_decon_win_update_req(struct decon_context *ctx, u32 win)
{
	zd_main_write_mask(ctx, ZD_SHD_REG_UP_REQ, ~0,
			   ZD_SHD_REG_UP_REQ_WIN(win));
}

static u32 gs301_decon_int_pend(struct decon_context *ctx)
{
	return zd_main_read(ctx, ZD_DECON_INT_PEND) |
	       zd_main_read(ctx, ZD_DECON_INT_PEND_EXTRA) << 16;
}

static u32 gs301_decon_win_status(struct decon_context *ctx, u32 win)
{
	/*
	 * The winctrl WIN_EN shadow cannot be read back reliably; use the
	 * shadow copy of WIN_END_POSITION as the "window is live" indicator,
	 * mirroring the exynos910 back-end.
	 */
	return zd_win_read(ctx,
			   ZD_WIN_END_POSITION(win) + ZD_SHADOW_OFFSET) ?
		       1 : 0;
}

static u32 gs301_decon_win_update_req_get(struct decon_context *ctx, u32 win)
{
	return zd_main_read(ctx, ZD_SHD_REG_UP_REQ) &
	       ZD_SHD_REG_UP_REQ_WIN(win);
}

static void gs301_decon_update_req_global(struct decon_context *ctx)
{
	/* a video-mode DECON (the DP) runs from the flush, as the vendor's decon_atomic_flush */
	if (ctx->config.mode.op_mode == DECON_VIDEO_MODE && ctx->enabled)
		gs301_reg_direct_on_off(ctx, true);
	gs301_reg_update_req_global(ctx);
}

static u32 gs301_decon_clear_interrupt(struct decon_context *ctx,
				      enum decon_irq irq)
{
	u32 pend = zd_main_read(ctx, ZD_DECON_INT_PEND);

	if (irq == DECON_IRQ_FS && (pend & ZD_INT_PEND_FRAME_START))
		zd_main_write(ctx, ZD_DECON_INT_PEND, ZD_INT_PEND_FRAME_START);

	if (irq == DECON_IRQ_FD && (pend & ZD_INT_PEND_FRAME_DONE))
		zd_main_write(ctx, ZD_DECON_INT_PEND, ZD_INT_PEND_FRAME_DONE);

	if (irq == DECON_IRQ_EXT && (pend & ZD_INT_PEND_EXTRA)) {
		u32 ext = zd_main_read(ctx, ZD_DECON_INT_PEND_EXTRA);

		zd_main_write(ctx, ZD_DECON_INT_PEND, ZD_INT_PEND_EXTRA);
		if (ext)
			zd_main_write(ctx, ZD_DECON_INT_PEND_EXTRA, ext);
	}

	return pend;
}

/*
 * Where the points of a curve sit, for a stage that takes @bits of which the
 * pixels leave the bottom @unused at zero.
 *
 * The hardware only joins two points correctly if they are a power of two
 * apart, and a point can be no higher than the largest value that fits. So end
 * on the largest value a pixel has: steps that double, from the smallest there
 * is, come to one short of a 32nd of the range, and whole 32nds make up the
 * rest, two at a time at the top where curves are straightest. The last point
 * of all only marks the end, and the line to it is not drawn reliably.
 */
static void gs301_curve_points(u16 x[ZQ_CURVE_POINTS], unsigned int bits,
			      unsigned int unused)
{
	const unsigned int segments = ZQ_CURVE_POINTS - 2;
	const unsigned int unit = 1 << (bits - 5);
	unsigned int small = bits - 5 - unused;
	unsigned int i;

	x[0] = 0;
	for (i = 0; i < segments; i++) {
		unsigned int step = unit;

		if (i < small)
			step = 1 << (unused + i);
		else if (i >= segments - small)
			step = 2 * unit;

		x[i + 1] = x[i] + step;
	}
	x[ZQ_CURVE_POINTS - 1] = (1 << bits) - 1;
}

/*
 * @channel is the offset of a colour in struct drm_color_lut. @unused goes for
 * both axes: the next stage rounds, and a result any higher than the largest
 * pixel value would wrap around to black.
 */
static void gs301_reg_set_curve(void __iomem *dqe, u32 con, unsigned int curve,
			       const struct drm_color_lut *lut, size_t channel,
			       unsigned int x_bits, unsigned int unused,
			       unsigned int y_bits)
{
	u32 x_regs[ZQ_CURVE_REGS] = { }, y_regs[ZQ_CURVE_REGS] = { };
	u16 x[ZQ_CURVE_POINTS];
	const u32 y_max = round_down((1 << y_bits) - 1, 1 << unused);
	unsigned int i, end;

	gs301_curve_points(x, x_bits, unused);
	end = x[ZQ_CURVE_POINTS - 2];

	for (i = 0; i < ZQ_CURVE_POINTS; i++) {
		/* between two entries of the table, more often than not */
		unsigned int pos = min(x[i], end) * (GS301_LUT_SIZE - 1);
		unsigned int entry = pos / end;
		unsigned int frac = pos % end;
		const u8 *lo = (const u8 *)&lut[entry] + channel;
		const u8 *hi = frac ? lo + sizeof(*lut) : lo;
		unsigned int shift = (i & 1) * 16;
		u32 y;

		y = *(const u16 *)lo * (end - frac) + *(const u16 *)hi * frac;
		y = DIV_ROUND_CLOSEST(y, end);
		y = DIV_ROUND_CLOSEST(y * y_max, U16_MAX);

		x_regs[i / 2] |= x[i] << shift;
		y_regs[i / 2] |= y << shift;
	}

	for (i = 0; i < ZQ_CURVE_REGS; i++) {
		writel(x_regs[i], dqe + ZQ_CURVE_X(con, curve, i));
		writel(y_regs[i], dqe + ZQ_CURVE_Y(con, curve, i));
	}
}

/* 1.0 is 0x2000, in two's complement where DRM has a sign and a magnitude. */
#define GS301_CTM_FRAC_BITS	13

static u16 gs301_ctm_coeff(u64 s31_32)
{
	u64 mag = DIV_ROUND_CLOSEST_ULL(s31_32 & ~BIT_ULL(63),
					BIT_ULL(32 - GS301_CTM_FRAC_BITS));
	s32 val = min_t(u64, mag, S16_MAX);

	return s31_32 & BIT_ULL(63) ? -val : val;
}

static void gs301_decon_set_color(struct decon_context *ctx,
				 const struct drm_crtc_state *state)
{
	/* what degamma puts out has two bits more than what went in */
	unsigned int bits = ctx->config.in_bpc, linear_bits = bits + 2;
	void __iomem *dqe = ctx->gs301.dqe;
	/* the DPPs see to this if the signal is not the panel's */
	const struct drm_property_blob *gamma_lut =
		ctx->config.signal.type == EXYNOS_DPP_SIGNAL_PANEL ?
		state->gamma_lut : NULL;
	int i;

	/* one curve for all three, as there is only one to set */
	if (state->degamma_lut)
		gs301_reg_set_curve(dqe, ZQ_DEGAMMA_CON, 0,
				   state->degamma_lut->data,
				   offsetof(struct drm_color_lut, green),
				   bits, 0, linear_bits);
	writel(state->degamma_lut ? ZQ_STAGE_EN : 0, dqe + ZQ_DEGAMMA_CON);

	if (state->ctm) {
		const struct drm_color_ctm *ctm = state->ctm->data;
		u32 coeff[5] = { };

		for (i = 0; i < ARRAY_SIZE(ctm->matrix); i++)
			coeff[i / 2] |= (u32)gs301_ctm_coeff(ctm->matrix[i]) <<
					((i & 1) * 16);
		for (i = 0; i < ARRAY_SIZE(coeff); i++)
			writel(coeff[i], dqe + ZQ_LINEAR_MATRIX_COEFF(i));
		writel(0, dqe + ZQ_LINEAR_MATRIX_OFFSET(0));
		writel(0, dqe + ZQ_LINEAR_MATRIX_OFFSET(1));
	}
	writel(state->ctm ? ZQ_STAGE_EN : 0, dqe + ZQ_LINEAR_MATRIX_CON);

	if (gamma_lut) {
		static const size_t channels[] = {
			offsetof(struct drm_color_lut, red),
			offsetof(struct drm_color_lut, green),
			offsetof(struct drm_color_lut, blue),
		};

		for (i = 0; i < ARRAY_SIZE(channels); i++)
			gs301_reg_set_curve(dqe, ZQ_REGAMMA_CON, i,
					   gamma_lut->data, channels[i],
					   linear_bits, 2, linear_bits);
	}
	writel(gamma_lut ? ZQ_STAGE_EN : 0, dqe + ZQ_REGAMMA_CON);

	ctx->color_on = state->degamma_lut || state->ctm || gamma_lut;
}

/*
 * The panel link carries 8 bits a colour. Left to itself the output takes the
 * bottom eight of a 10-bit pipe, which wraps around every quarter of the range,
 * so something has to bring the depth down: the last stage of the DQE on
 * DECON0, and a plain ditherer that needs no setting up on the others.
 */
static void gs301_decon_set_in_bpc(struct decon_context *ctx)
{
	const struct decon_config *cfg = &ctx->config;
	bool dither = cfg->in_bpc == 10 && cfg->out_bpc == 8;
	u32 path = dither ? ZD_ENHANCE_DITHER_ON : 0;

	gs301_reg_set_bpc(ctx, cfg->in_bpc);

	if (!ctx->idx && ctx->gs301.dqe) {
		if (dither || ctx->color_on || ctx->histogram_on)
			path |= ZD_ENHANCE_DQE_ON;
		writel(dither ? ZQ_DITHER_EN : 0, ctx->gs301.dqe + ZQ_DISP_DITHER);
		zd_main_write_mask(ctx, ZD_SHD_REG_UP_REQ, ~0,
				   ZD_SHD_REG_UP_REQ_DQE);
	}

	zd_main_write_mask(ctx, ZD_DATA_PATH_CON_0, path,
			   ZD_ENHANCE_DQE_ON | ZD_ENHANCE_DITHER_ON);
}

static void gs301_decon_set_writeback(struct decon_context *ctx, bool on)
{

	gs301_reg_set_writeback_sram(ctx, on);
	/* the source that is right at both depths, ahead of the colour stages */
	zd_main_write_mask(ctx, ZD_DATA_PATH_CON_1,
			   ZD_CWB_OF_IDX_F(ZD_CWB_OF_IDX_OF2) | ZD_CWB_SRC,
			   ZD_CWB_SRC | ZD_CWB_OF_IDX_MASK | ZD_WB_SEL_IF_MASK);
	zd_main_write_mask(ctx, ZD_DATA_PATH_CON_0, on ? ~0 : 0, ZD_OUTIF_WB);
}

#define GS301_SMC_DQE_HISTOGRAM		0x82002013

static u32 gs301_hist_read(struct decon_context *ctx, u32 reg)
{
	struct arm_smccc_res res;

	arm_smccc_smc(GS301_SMC_DQE_HISTOGRAM, ctx->gs301.dqe_phys + reg,
		      0, 0, 0, 0, 0, 0, &res);

	return res.a0;
}

static void gs301_hist_write(struct decon_context *ctx, u32 reg, u32 val)
{
	struct arm_smccc_res res;

	arm_smccc_smc(GS301_SMC_DQE_HISTOGRAM, ctx->gs301.dqe_phys + reg,
		      1, val, 0, 0, 0, 0, &res);
}

static int gs301_histogram_show(struct seq_file *m, void *unused)
{
	struct decon_context *ctx = m->private;
	struct drm_crtc *crtc = &ctx->crtc->base;
	int i;

	drm_modeset_lock(&crtc->mutex, NULL);
	if (ctx->enabled && ctx->histogram_on) {
		for (i = 0; i < ZQ_HIST_BINS / 2; i++) {
			u32 val = gs301_hist_read(ctx, ZQ_HIST_BIN(i));

			seq_printf(m, "%u\n%u\n", lower_16_bits(val),
				   upper_16_bits(val));
		}
	}
	drm_modeset_unlock(&crtc->mutex);

	return 0;
}

static int gs301_histogram_open(struct inode *inode, struct file *file)
{
	return single_open(file, gs301_histogram_show, inode->i_private);
}

/*
 * "pre" or "post", for which side of the colour stages to look at, then the
 * weights of red, green and blue out of 1024, and the rectangle to count as x,
 * y, width and height. Anything else turns it off. Counts from the next frame.
 */
static ssize_t gs301_histogram_write(struct file *file, const char __user *ubuf,
				    size_t len, loff_t *pos)
{
	struct decon_context *ctx = file_inode(file)->i_private;
	struct drm_crtc *crtc = &ctx->crtc->base;
	unsigned int r, g, b, x, y, w, h;
	char buf[64], side[5];
	ssize_t ret;
	bool on;

	ret = simple_write_to_buffer(buf, sizeof(buf) - 1, pos, ubuf, len);
	if (ret < 0)
		return ret;
	buf[ret] = '\0';

	on = sscanf(buf, "%4s %u %u %u %u %u %u %u", side, &r, &g, &b, &x, &y,
		    &w, &h) == 8;

	drm_modeset_lock(&crtc->mutex, NULL);
	if (!ctx->enabled) {
		len = -EAGAIN;
	} else if (on) {
		gs301_hist_write(ctx, ZQ_HIST_START, y << 16 | x);
		gs301_hist_write(ctx, ZQ_HIST_SIZE, h << 16 | w);
		gs301_hist_write(ctx, ZQ_HIST_WEIGHT_RG, g << 16 | r);
		gs301_hist_write(ctx, ZQ_HIST_WEIGHT_B, b);
		gs301_hist_write(ctx, ZQ_HIST_THRESHOLD, 0);
		gs301_hist_write(ctx, ZQ_HIST_CON, ZQ_HIST_EN | ZQ_HIST_ROI_ON |
				(strcmp(side, "pre") ? 0 : ZQ_HIST_PRE_DQE));
		ctx->histogram_on = true;
	} else {
		gs301_hist_write(ctx, ZQ_HIST_CON, 0);
		ctx->histogram_on = false;
	}
	drm_modeset_unlock(&crtc->mutex);

	return len;
}

static const struct file_operations gs301_histogram_fops = {
	.owner = THIS_MODULE,
	.open = gs301_histogram_open,
	.read = seq_read,
	.write = gs301_histogram_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void gs301_decon_debugfs_init(struct decon_context *ctx,
				    struct dentry *root)
{
	if (ctx->gs301.dqe)
		debugfs_create_file("histogram", 0600, root, ctx,
				    &gs301_histogram_fops);
}

const struct decon_cal_ops gs301_decon_cal_ops = {
	.init			= gs301_decon_init,
	.enable			= gs301_decon_enable,
	.disable		= gs301_decon_disable,
	.set_te			= gs301_decon_set_te,
	.enable_window		= gs301_decon_enable_window,
	.disable_window		= gs301_decon_disable_window,
	.win_update_req		= gs301_decon_win_update_req,
	.int_pend		= gs301_decon_int_pend,
	.win_status		= gs301_decon_win_status,
	.win_update_req_get	= gs301_decon_win_update_req_get,
	.update_req_global	= gs301_decon_update_req_global,
	.set_in_bpc		= gs301_decon_set_in_bpc,
	.set_writeback		= gs301_decon_set_writeback,
	.set_color		= gs301_decon_set_color,
	.debugfs_init		= gs301_decon_debugfs_init,
	.clear_interrupt	= gs301_decon_clear_interrupt,
};
