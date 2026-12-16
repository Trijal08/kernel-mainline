// SPDX-License-Identifier: GPL-2.0-only
/*
 * Display pre-processor of the Google Tensor "gs301" family.
 *
 * Every DECON window is fed by one channel: a DMA that fetches the framebuffer
 * (exynos_dpu_dma.c) and the blocks here that turn it into pixels for the
 * blender. A channel can scale and take compressed buffers; the video ones can
 * also convert YUV and rotate it.
 *
 * Based on the downstream driver, which is
 * Copyright (c) 2019 Samsung Electronics Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/log2.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_rect.h>

#include "exynos_dpp.h"
#include "exynos_dpu_dma.h"
#include "exynos_drm_fb.h"
#include "regs-dpp-gs301.h"

#define ZP_MIN_SIZE		16
#define ZP_MAX_SIZE		4096
#define ZP_MAX_PITCH		65534
#define ZP_MAX_ROT_HEIGHT	2160
#define ZP_MAX_DOWNSCALE	4
#define ZP_MAX_UPSCALE		8

/* channels that can convert YUV and rotate */
#define ZP_VIDEO_CHANNELS	(BIT(1) | BIT(3) | BIT(5) | \
				 BIT(8) | BIT(10) | BIT(12))

#define ZP_RATIOS		7
/* The filters are symmetric, so half the sixteen phases describe them all. */
#define ZP_PHASES		9

static const s16 gs301_h_coef[ZP_RATIOS][ZP_PHASES][8] = {
	{
		{    0,    0,    0,  512,    0,    0,    0,    0 },
		{   -2,    8,  -25,  509,   30,   -9,    2,   -1 },
		{   -4,   14,  -46,  499,   64,  -19,    5,   -1 },
		{   -5,   20,  -62,  482,  101,  -30,    8,   -2 },
		{   -6,   23,  -73,  458,  142,  -41,   12,   -3 },
		{   -6,   25,  -80,  429,  185,  -53,   15,   -3 },
		{   -6,   26,  -83,  395,  228,  -63,   19,   -4 },
		{   -6,   25,  -82,  357,  273,  -71,   21,   -5 },
		{   -5,   23,  -78,  316,  316,  -78,   23,   -5 },
	},
	{
		{   12,  -32,   56,  444,   52,  -32,   12,    0 },
		{    9,  -24,   29,  445,   82,  -39,   13,   -3 },
		{    7,  -16,    6,  438,  112,  -46,   14,   -3 },
		{    5,   -9,  -14,  426,  144,  -52,   15,   -3 },
		{    3,   -3,  -30,  410,  177,  -58,   16,   -3 },
		{    2,    2,  -43,  390,  211,  -63,   16,   -3 },
		{    1,    7,  -53,  365,  244,  -66,   16,   -2 },
		{    0,   10,  -60,  338,  277,  -66,   15,   -2 },
		{   -1,   13,  -65,  309,  309,  -65,   13,   -1 },
	},
	{
		{    8,  -44,  100,  384,  100,  -44,    8,    0 },
		{    9,  -40,   77,  382,  123,  -47,    8,    0 },
		{    8,  -36,   57,  377,  147,  -49,    7,    1 },
		{    8,  -32,   38,  369,  171,  -49,    5,    2 },
		{    8,  -27,   20,  358,  196,  -48,    3,    2 },
		{    7,  -22,    5,  344,  221,  -47,    1,    3 },
		{    7,  -18,   -9,  329,  245,  -43,   -2,    3 },
		{    5,  -13,  -20,  310,  268,  -37,   -5,    4 },
		{    5,   -9,  -30,  290,  290,  -30,   -9,    5 },
	},
	{
		{   -3,  -31,  130,  320,  130,  -31,   -3,    0 },
		{   -3,  -32,  113,  319,  147,  -29,   -6,    3 },
		{   -1,  -33,   97,  315,  165,  -26,   -8,    3 },
		{    0,  -32,   81,  311,  182,  -22,  -11,    3 },
		{    1,  -31,   66,  304,  199,  -17,  -13,    3 },
		{    2,  -30,   52,  296,  216,  -11,  -16,    3 },
		{    2,  -28,   38,  286,  232,   -3,  -18,    3 },
		{    3,  -25,   26,  274,  247,    5,  -21,    3 },
		{    3,  -23,   15,  261,  261,   15,  -23,    3 },
	},
	{
		{  -11,    0,  140,  255,  140,    0,  -12,    0 },
		{  -10,   -4,  129,  254,  151,    5,  -13,    0 },
		{   -9,   -7,  117,  253,  163,   10,  -14,   -1 },
		{   -8,  -10,  106,  250,  174,   16,  -15,   -1 },
		{   -7,  -12,   95,  246,  185,   22,  -16,   -1 },
		{   -6,  -14,   85,  241,  195,   29,  -16,   -2 },
		{   -5,  -15,   74,  236,  204,   37,  -17,   -2 },
		{   -5,  -16,   64,  229,  214,   46,  -17,   -3 },
		{   -4,  -17,   55,  222,  222,   55,  -17,   -4 },
	},
	{
		{   -5,   31,  133,  195,  133,   31,   -6,    0 },
		{   -5,   27,  126,  195,  139,   37,   -4,   -3 },
		{   -5,   23,  119,  194,  146,   41,   -3,   -3 },
		{   -5,   19,  112,  193,  152,   47,   -2,   -4 },
		{   -5,   16,  105,  191,  158,   53,   -2,   -4 },
		{   -5,   12,   98,  189,  163,   59,    0,   -4 },
		{   -5,   10,   91,  185,  169,   65,    1,   -4 },
		{   -5,    7,   84,  182,  174,   71,    3,   -4 },
		{   -5,    5,   78,  178,  178,   78,    5,   -5 },
	},
	{
		{   10,   52,  118,  152,  118,   52,   10,    0 },
		{    9,   48,  114,  152,  122,   56,   11,    0 },
		{    7,   45,  110,  151,  125,   60,   13,    1 },
		{    6,   41,  106,  150,  129,   64,   15,    1 },
		{    5,   38,  102,  149,  132,   68,   17,    1 },
		{    4,   35,   98,  148,  135,   72,   19,    1 },
		{    4,   31,   94,  146,  138,   77,   21,    1 },
		{    3,   29,   89,  145,  140,   81,   23,    2 },
		{    2,   26,   85,  143,  143,   85,   26,    2 },
	},
};

static const s16 gs301_v_coef[ZP_RATIOS][ZP_PHASES][4] = {
	{
		{    0,  512,    0,    0 },
		{  -15,  508,   20,   -1 },
		{  -25,  495,   45,   -3 },
		{  -31,  473,   75,   -5 },
		{  -33,  443,  110,   -8 },
		{  -33,  408,  148,  -11 },
		{  -31,  367,  190,  -14 },
		{  -27,  324,  234,  -19 },
		{  -23,  279,  279,  -23 },
	},
	{
		{   32,  448,   32,    0 },
		{   17,  446,   55,   -6 },
		{    3,  437,   79,   -7 },
		{   -7,  421,  107,   -9 },
		{  -14,  399,  138,  -11 },
		{  -18,  373,  170,  -13 },
		{  -20,  343,  204,  -15 },
		{  -20,  310,  240,  -18 },
		{  -19,  275,  275,  -19 },
	},
	{
		{   61,  390,   61,    0 },
		{   46,  390,   83,   -7 },
		{   31,  383,  106,   -8 },
		{   19,  371,  130,   -8 },
		{    9,  356,  156,   -9 },
		{    2,  337,  183,  -10 },
		{   -3,  315,  210,  -10 },
		{   -7,  291,  238,  -10 },
		{   -9,  265,  265,   -9 },
	},
	{
		{   85,  341,   86,    0 },
		{   71,  341,  105,   -5 },
		{   56,  336,  124,   -4 },
		{   43,  328,  145,   -4 },
		{   32,  317,  166,   -3 },
		{   23,  304,  187,   -2 },
		{   16,  288,  209,   -1 },
		{    9,  271,  231,    1 },
		{    5,  251,  251,    5 },
	},
	{
		{  104,  304,  104,    0 },
		{   89,  302,  120,    1 },
		{   76,  298,  136,    2 },
		{   63,  293,  153,    3 },
		{   52,  285,  170,    5 },
		{   42,  275,  188,    7 },
		{   33,  264,  205,   10 },
		{   26,  251,  221,   14 },
		{   20,  236,  236,   20 },
	},
	{
		{  118,  276,  118,    0 },
		{  103,  273,  129,    7 },
		{   90,  270,  143,    9 },
		{   78,  266,  157,   11 },
		{   67,  260,  171,   14 },
		{   57,  253,  185,   17 },
		{   48,  244,  199,   21 },
		{   40,  234,  211,   27 },
		{   33,  223,  223,   33 },
	},
	{
		{  127,  258,  127,    0 },
		{  111,  252,  135,   14 },
		{  100,  250,  147,   15 },
		{   88,  247,  159,   18 },
		{   78,  242,  171,   21 },
		{   68,  237,  182,   25 },
		{   59,  230,  193,   30 },
		{   50,  222,  204,   36 },
		{   43,  213,  213,   43 },
	},
};

/*
 * @dma_format: the order the DMA reads components out of memory in. The
 *	hardware names these from the lowest byte up and DRM from the highest bit
 *	down, so the names here run the other way from the fourcc.
 */
struct gs301_dpp_format {
	u32 fourcc;
	u8 dma_format;
	u8 dpp_format;
	u8 sramc_format;
	u8 bpc;
};

static const struct gs301_dpp_format gs301_dpp_formats[] = {
	{ DRM_FORMAT_ARGB8888, 0, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_ABGR8888, 1, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_RGBA8888, 2, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_BGRA8888, 3, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_XRGB8888, 4, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_XBGR8888, 5, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_RGBX8888, 6, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_BGRX8888, 7, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB32, 8 },
	{ DRM_FORMAT_RGB565, 8, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB16, 8 },
	{ DRM_FORMAT_BGR565, 9, ZP_IO_FORMAT_ARGB8888, ZP_SRAMC_FORMAT_RGB16, 8 },
	{ DRM_FORMAT_ARGB2101010, 16, ZP_IO_FORMAT_ARGB8101010, ZP_SRAMC_FORMAT_RGB32, 10 },
	{ DRM_FORMAT_ABGR2101010, 17, ZP_IO_FORMAT_ARGB8101010, ZP_SRAMC_FORMAT_RGB32, 10 },
	{ DRM_FORMAT_RGBA1010102, 18, ZP_IO_FORMAT_ARGB8101010, ZP_SRAMC_FORMAT_RGB32, 10 },
	{ DRM_FORMAT_BGRA1010102, 19, ZP_IO_FORMAT_ARGB8101010, ZP_SRAMC_FORMAT_RGB32, 10 },
	{ DRM_FORMAT_NV21, 24, ZP_IO_FORMAT_YUV420_8P, ZP_SRAMC_FORMAT_YUV8, 8 },
	{ DRM_FORMAT_NV12, 25, ZP_IO_FORMAT_YUV420_8P, ZP_SRAMC_FORMAT_YUV8, 8 },
	{ DRM_FORMAT_P010, 29, ZP_IO_FORMAT_YUV420_P010, ZP_SRAMC_FORMAT_YUV10, 10 },
	{ DRM_FORMAT_NV61, 56, ZP_IO_FORMAT_YUV422_8P, ZP_SRAMC_FORMAT_YUV8, 8 },
	{ DRM_FORMAT_NV16, 57, ZP_IO_FORMAT_YUV422_8P, ZP_SRAMC_FORMAT_YUV8, 8 },
};

/* The video channels take all of these, the graphics ones stop at the RGB. */
static const u32 gs301_dpp_fourccs[] = {
	DRM_FORMAT_ARGB8888,	DRM_FORMAT_ABGR8888,	DRM_FORMAT_RGBA8888,
	DRM_FORMAT_BGRA8888,	DRM_FORMAT_XRGB8888,	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGBX8888,	DRM_FORMAT_BGRX8888,	DRM_FORMAT_RGB565,
	DRM_FORMAT_BGR565,	DRM_FORMAT_ARGB2101010,	DRM_FORMAT_ABGR2101010,
	DRM_FORMAT_RGBA1010102,	DRM_FORMAT_BGRA1010102,
	DRM_FORMAT_NV12,	DRM_FORMAT_NV21,	DRM_FORMAT_NV16,
	DRM_FORMAT_NV61,	DRM_FORMAT_P010,
};

#define ZP_NUM_RGB_FOURCCS	14

/* The decoder does not undo the colour transform, so no AFBC_FORMAT_MOD_YTR. */
static const u64 gs301_dpp_modifiers[] = {
	DRM_FORMAT_MOD_ARM_AFBC(AFBC_FORMAT_MOD_BLOCK_SIZE_16x16 |
				AFBC_FORMAT_MOD_SPARSE),
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

static const struct gs301_dpp_format *gs301_dpp_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs301_dpp_formats); i++)
		if (gs301_dpp_formats[i].fourcc == fourcc)
			return &gs301_dpp_formats[i];

	return NULL;
}

static struct exynos_dpp_context *plane_to_dpp(struct exynos_drm_plane *plane)
{
	return plane->config->priv;
}

static bool gs301_dpp_format_mod_supported(struct exynos_drm_plane *plane,
					  u32 fourcc, u64 modifier)
{
	const struct gs301_dpp_format *format = gs301_dpp_find_format(fourcc);

	if (!format)
		return false;

	if (modifier == DRM_FORMAT_MOD_LINEAR)
		return true;

	if (modifier != gs301_dpp_modifiers[0])
		return false;

	/* The decoder wants alpha, or its padding, in the top bits. */
	switch (fourcc) {
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ARGB2101010:
	case DRM_FORMAT_ABGR2101010:
		return true;
	default:
		return false;
	}
}

/* The DMA takes whole pixels, and whole chroma samples for YUV. */
static void gs301_dpp_src_rect(const struct drm_plane_state *state,
			      struct drm_rect *src)
{
	const struct drm_format_info *info = state->fb->format;
	unsigned int x = rounddown(state->src.x1 >> 16, info->hsub);
	/* 4:2:2 chroma is addressed as if it were 4:2:0 */
	unsigned int y = rounddown(state->src.y1 >> 16, info->is_yuv ? 2 : 1);

	drm_rect_init(src, x, y,
		      rounddown(drm_rect_width(&state->src) >> 16, info->hsub),
		      rounddown(drm_rect_height(&state->src) >> 16,
				info->is_yuv ? 2 : 1));
}

static unsigned int gs301_dpp_rotation(const struct drm_plane_state *state)
{
	return drm_rotation_simplify(state->rotation,
				     DRM_MODE_ROTATE_0 | DRM_MODE_ROTATE_90 |
				     DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y);
}

static int gs301_dpp_atomic_check(struct exynos_drm_plane *plane,
				 struct exynos_drm_plane_state *exynos_state,
				 struct drm_crtc_state *crtc_state)
{
	struct exynos_dpp_context *dpp = plane_to_dpp(plane);
	struct drm_plane_state *state = &exynos_state->base;
	const struct drm_framebuffer *fb = state->fb;
	const struct drm_format_info *info = fb->format;
	unsigned int min_src = info->is_yuv ? 2 * ZP_MIN_SIZE : ZP_MIN_SIZE;
	unsigned int max_src_h = ZP_MAX_SIZE;
	struct drm_rect src;
	int ret;

	ret = drm_atomic_helper_check_plane_state(state, crtc_state,
						  DRM_PLANE_NO_SCALING / ZP_MAX_UPSCALE,
						  DRM_PLANE_NO_SCALING * ZP_MAX_DOWNSCALE,
						  true, true);
	if (ret || !state->visible)
		return ret;

	gs301_dpp_src_rect(state, &src);

	if (drm_rotation_90_or_270(state->rotation)) {
		if (info->format != DRM_FORMAT_NV12 &&
		    info->format != DRM_FORMAT_NV21 &&
		    info->format != DRM_FORMAT_P010) {
			drm_dbg_atomic(state->plane->dev,
				       "dpp%u: only 4:2:0 can be turned\n",
				       dpp->type);
			return -EINVAL;
		}
		max_src_h = ZP_MAX_ROT_HEIGHT;
	}

	if (drm_rect_width(&src) < min_src || drm_rect_width(&src) > ZP_MAX_SIZE ||
	    drm_rect_height(&src) < min_src || drm_rect_height(&src) > max_src_h ||
	    drm_rect_width(&state->dst) < ZP_MIN_SIZE ||
	    drm_rect_height(&state->dst) < ZP_MIN_SIZE) {
		drm_dbg_atomic(state->plane->dev,
			       "dpp%u: cannot take " DRM_RECT_FMT " to " DRM_RECT_FMT "\n",
			       dpp->type, DRM_RECT_ARG(&src),
			       DRM_RECT_ARG(&state->dst));
		return -EINVAL;
	}

	/* One pitch register, in pixels, serves both planes of a YUV buffer. */
	if (fb->pitches[0] % info->cpp[0] ||
	    fb->pitches[0] / info->cpp[0] > ZP_MAX_PITCH ||
	    (info->num_planes > 1 && fb->pitches[1] != fb->pitches[0])) {
		drm_dbg_atomic(state->plane->dev, "dpp%u: bad pitch\n", dpp->type);
		return -EINVAL;
	}

	exynos_state->crtc.x = state->dst.x1;
	exynos_state->crtc.y = state->dst.y1;
	exynos_state->crtc.w = drm_rect_width(&state->dst);
	exynos_state->crtc.h = drm_rect_height(&state->dst);

	return 0;
}

static unsigned int gs301_dpp_coef_set(u32 ratio)
{
	unsigned int eighths;

	/* a set for each eighth lost, from none down to five and beyond */
	for (eighths = 8; eighths > 2; eighths--)
		if (ratio <= (1 << 20) * 8 / eighths)
			return 8 - eighths;

	return ZP_RATIOS - 1;
}

static void gs301_dpp_set_scaler(struct exynos_dpp_context *dpp,
				const struct drm_rect *src,
				const struct drm_rect *dst, bool turned)
{
	unsigned int src_w = drm_rect_width(src), src_h = drm_rect_height(src);
	unsigned int dst_w = drm_rect_width(dst), dst_h = drm_rect_height(dst);
	/* four channels to a bank, as the downstream driver shares them out */
	unsigned int bank = dpp->type / 4;
	unsigned int set, phase, tap;
	u32 h_ratio, v_ratio;

	if (turned)
		swap(src_w, src_h);

	writel(ZP_SIZE(dst_w, dst_h), dpp->regs + ZP_SCL_SCALED_SIZE);
	writel(0, dpp->regs + ZP_SCL_HPOSITION);
	writel(0, dpp->regs + ZP_SCL_VPOSITION);

	if (src_w == dst_w && src_h == dst_h) {
		writel(0, dpp->regs + ZP_SCL_CTRL);
		return;
	}

	h_ratio = mult_frac(1 << 20, src_w, dst_w);
	v_ratio = mult_frac(1 << 20, src_h, dst_h);

	writel(FIELD_PREP(ZP_SCL_COEF_SEL_MASK, bank) | ZP_SCL_ENABLE,
	       dpp->regs + ZP_SCL_CTRL);
	writel(h_ratio, dpp->regs + ZP_SCL_H_RATIO);
	writel(v_ratio, dpp->regs + ZP_SCL_V_RATIO);

	set = gs301_dpp_coef_set(h_ratio);
	for (phase = 0; phase < ZP_PHASES; phase++)
		for (tap = 0; tap < ARRAY_SIZE(gs301_h_coef[0][0]); tap++)
			writel(gs301_h_coef[set][phase][tap],
			       dpp->scl_coef + ZP_H_COEF(bank, phase, tap));

	set = gs301_dpp_coef_set(v_ratio);
	for (phase = 0; phase < ZP_PHASES; phase++)
		for (tap = 0; tap < ARRAY_SIZE(gs301_v_coef[0][0]); tap++)
			writel(gs301_v_coef[set][phase][tap],
			       dpp->scl_coef + ZP_V_COEF(bank, phase, tap));
}

static void gs301_dpp_set_csc(struct exynos_dpp_context *dpp,
			     const struct drm_plane_state *state)
{
	u32 type, val = 0;

	switch (state->color_encoding) {
	case DRM_COLOR_YCBCR_BT709:
		type = ZP_CSC_TYPE_BT709;
		break;
	case DRM_COLOR_YCBCR_BT2020:
		type = ZP_CSC_TYPE_BT2020;
		break;
	default:
		type = ZP_CSC_TYPE_BT601;
		break;
	}

	if (state->color_range == DRM_COLOR_YCBCR_FULL_RANGE)
		val |= ZP_CSC_RANGE_FULL;

	writel(val | FIELD_PREP(ZP_CSC_TYPE_MASK, type), dpp->regs + ZP_CSC_CON);
}

/*
 * Tables for the HDR block. It joins the points with straight lines, and does
 * so correctly only if they are a power of two apart. The last point of each
 * has to be out of reach, as the line to it is not drawn.
 *
 * The first two decode a 10-bit PQ signal to light, where full brightness is
 * 10000 nits. The other two encode light for a panel with a gamma of 2.2,
 * where it is the most that the panel can do.
 */
static const u16 gs301_eotf_in[] = {
	    0,    32,    96,   160,   224,   256,   288,   304,
	  336,   368,   400,   432,   464,   496,   528,   560,
	  568,   600,   616,   632,   640,   672,   688,   704,
	  712,   716,   732,   748,   764,   780,   788,   792,
	  796,   812,   828,   892,  1020,  1022,  1023,  2047,
};

static const u16 gs301_eotf_out[] = {
	    0, 10509, 18026, 22234, 25273, 26745, 27894, 28637,
	29617, 30836, 31753, 32886, 33732, 34844, 35608, 36628,
	36898, 37629, 38080, 38600, 38889, 39593, 40020, 40512,
	40785, 40929, 41260, 41623, 42042, 42525, 42793, 42935,
	43045, 43366, 43737, 45476, 49039, 49114, 49152, 49152,
};

static const u16 gs301_oetf_in[] = {
	    0,  2048,  3072,  4096,  5120,  5632,  6144,  6656,
	 7168,  7424,  7680,  7936,  8192,  8448,  8704,  8960,
	 9216,  9344,  9472,  9728,  9856,  9984, 10112, 10240,
	10368, 10496, 10624, 10752, 10816, 10944, 11072, 11200,
	11264, 11328, 11392, 11456, 11584, 11712, 11776, 11840,
	11904, 11968, 12032, 12096, 12224, 12288, 14336, 16383,
};

static const u16 gs301_oetf_out[] = {
	    0,     2,     4,     7,    12,    17,    23,    32,
	   44,    53,    60,    72,    82,    99,   113,   136,
	  154,   171,   186,   212,   234,   255,   273,   290,
	  321,   349,   374,   398,   419,   459,   496,   529,
	  545,   575,   603,   630,   679,   725,   747,   788,
	  826,   863,   898,   931,   993,  1023,  1023,  1023,
};

static const u16 gs301_bt2020_to_p3[] = {
	0x7ac0, 0xe908, 0xd7b8, 0xd85c, 0x789b, 0xc2be, 0x338f, 0xca09, 0x7822,
};

static void gs301_dpp_write_table(struct exynos_dpp_context *dpp, u32 reg,
				 const u16 *table, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len; i += 2)
		writel(table[i + 1] << 16 | table[i], dpp->hdr + reg + i * 2);
}

/*
 * A panel that takes no HDR signal can still show one if it is bright enough.
 * Play the part of the electronics an HDR monitor would have: turn the PQ and
 * BT.2020 that userspace was told to send into what drives this panel to that
 * brightness and colour, down to the nit.
 */
static void gs301_dpp_set_hdr(struct exynos_dpp_context *dpp,
			     unsigned int peak_nits)
{
	unsigned int i, exp;
	u32 ratio;

	if (!peak_nits) {
		writel(0, dpp->hdr + ZP_HDR_CON);
		return;
	}

	gs301_dpp_write_table(dpp, ZP_HDR_EOTF_IN(0), gs301_eotf_in,
			     ARRAY_SIZE(gs301_eotf_in));
	gs301_dpp_write_table(dpp, ZP_HDR_EOTF_OUT(0), gs301_eotf_out,
			     ARRAY_SIZE(gs301_eotf_out));
	gs301_dpp_write_table(dpp, ZP_HDR_OETF_IN(0), gs301_oetf_in,
			     ARRAY_SIZE(gs301_oetf_in));
	gs301_dpp_write_table(dpp, ZP_HDR_OETF_OUT(0), gs301_oetf_out,
			     ARRAY_SIZE(gs301_oetf_out));
	for (i = 0; i < ARRAY_SIZE(gs301_bt2020_to_p3); i++)
		writel(gs301_bt2020_to_p3[i], dpp->hdr + ZP_HDR_GM_COEFF(i));
	for (i = 0; i < 3; i++)
		writel(0, dpp->hdr + ZP_HDR_GM_OFFSET(i));

	/* from a full brightness of 10000 nits to that of the panel */
	ratio = DIV_ROUND_CLOSEST(10000 << ZP_HDR_MANTISSA_BITS, peak_nits);
	exp = ilog2(ratio) - ZP_HDR_MANTISSA_BITS;
	writel(ZP_HDR_SCALER_ONE + (exp << ZP_HDR_MANTISSA_BITS) +
	       (ratio >> exp) - BIT(ZP_HDR_MANTISSA_BITS),
	       dpp->hdr + ZP_HDR_EOTF_SCALER);

	writel(ZP_HDR_EN | ZP_HDR_EOTF_EN | ZP_HDR_GM_EN | ZP_HDR_OETF_EN,
	       dpp->hdr + ZP_HDR_CON);
}

static void gs301_dpp_update(struct exynos_dpp_context *dpp,
			    struct exynos_dpu_dma_context *dma,
			    const struct exynos_drm_plane_state *exynos_state,
			    const struct exynos_dpp_pipe *pipe)
{
	const struct drm_plane_state *state = &exynos_state->base;
	struct drm_framebuffer *fb = state->fb;
	const struct drm_format_info *info = fb->format;
	const struct gs301_dpp_format *format = gs301_dpp_find_format(info->format);
	const struct drm_rect *dst = &state->dst;
	unsigned int rotation = gs301_dpp_rotation(state);
	bool turned = rotation & DRM_MODE_ROTATE_90;
	struct dpu_dma_config cfg = { };
	struct drm_rect src;
	bool scaled;
	u32 val;

	if (WARN_ON_ONCE(!format))
		return;

	if (pm_runtime_resume_and_get(dpp->dev) < 0)
		return;

	gs301_dpp_src_rect(state, &src);
	scaled = drm_rect_width(dst) != (turned ? drm_rect_height(&src) :
						  drm_rect_width(&src)) ||
		 drm_rect_height(dst) != (turned ? drm_rect_width(&src) :
						   drm_rect_height(&src));

	val = FIELD_PREP(ZP_SRAMC_FORMAT_MASK, format->sramc_format);
	if (scaled)
		val |= ZP_SRAMC_SCL;
	if (scaled && info->has_alpha)
		val |= ZP_SRAMC_SCL_ALPHA;
	if (turned)
		val |= ZP_SRAMC_ROT;
	if (info->is_yuv && info->vsub == 1)
		val |= ZP_SRAMC_YUV422;
	if (drm_is_afbc(fb->modifier))
		val |= ZP_SRAMC_COMP;
	writel(val, dpp->sramc + ZP_SRAMC_MODE);
	writel((dst->y2 - 1) << 16 | dst->y1, dpp->sramc + ZP_SRAMC_DST_POSITION);

	if (info->is_yuv)
		gs301_dpp_set_csc(dpp, state);

	gs301_dpp_set_scaler(dpp, &src, dst, turned);

	if (turned)
		val = ZP_SIZE(drm_rect_height(&src), drm_rect_width(&src));
	else
		val = ZP_SIZE(drm_rect_width(&src), drm_rect_height(&src));
	writel(val, dpp->regs + ZP_IMG_SIZE);

	/*
	 * The depth is that of the pipe rather than of this buffer: the DECON
	 * and everything feeding it have to agree on one.
	 */
	val = FIELD_PREP(ZP_IO_FORMAT_MASK, format->dpp_format);
	if (pipe->bpc == 10)
		val |= ZP_IO_TEN_BPC;
	writel(val, dpp->hdr_comm + ZP_HDRC_IO_CON);
	writel(ZP_SIZE(drm_rect_width(dst), drm_rect_height(dst)),
	       dpp->hdr_comm + ZP_HDRC_SIZE);
	if (info->has_alpha)
		val |= ZP_IO_ALPHA_PER_PIXEL;
	writel(val, dpp->regs + ZP_IO_CON);

	gs301_dpp_set_hdr(dpp, pipe->hdr_peak);

	cfg.format = format->dma_format;
	cfg.addr[0] = exynos_drm_fb_dma_addr(fb, 0);
	if (drm_is_afbc(fb->modifier)) {
		const struct drm_afbc_framebuffer *afbc = fb_to_afbc_fb(fb);

		cfg.afbc = true;
		cfg.addr[1] = cfg.addr[0];
		cfg.fb_w = afbc->aligned_width;
		cfg.fb_h = afbc->aligned_height;
	} else {
		if (info->num_planes > 1)
			cfg.addr[1] = exynos_drm_fb_dma_addr(fb, 1);
		cfg.fb_w = fb->pitches[0] / info->cpp[0];
		cfg.fb_h = fb->height;
	}
	cfg.src_x = src.x1;
	cfg.src_y = src.y1;
	cfg.src_w = drm_rect_width(&src);
	cfg.src_h = drm_rect_height(&src);
	cfg.mirror_h = rotation & DRM_MODE_REFLECT_X;
	cfg.mirror_v = rotation & DRM_MODE_REFLECT_Y;
	cfg.turn = turned;
	if (turned) {
		/*
		 * The hardware turns clockwise where DRM turns the other way.
		 * That is half a turn apart, so mirroring both ways makes up
		 * the difference. It also mirrors after turning rather than
		 * before, which swaps the two.
		 */
		cfg.mirror_h = !(rotation & DRM_MODE_REFLECT_Y);
		cfg.mirror_v = !(rotation & DRM_MODE_REFLECT_X);
	}
	dpu_dma_configure(dma, dpp->type, &cfg);

	pm_runtime_put_sync(dpp->dev);
}

static void gs301_dpp_init_plane(struct exynos_dpp_context *dpp,
				struct exynos_drm_plane_config *config)
{
	config->priv = dpp;
	config->atomic_check = gs301_dpp_atomic_check;
	config->format_mod_supported = gs301_dpp_format_mod_supported;
	config->pixel_formats = gs301_dpp_fourccs;
	config->num_pixel_formats = ZP_NUM_RGB_FOURCCS;
	config->modifiers = gs301_dpp_modifiers;
	config->rotations = DRM_MODE_ROTATE_0 | DRM_MODE_ROTATE_180 |
			    DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y;

	if (BIT(dpp->type) & ZP_VIDEO_CHANNELS) {
		config->num_pixel_formats = ARRAY_SIZE(gs301_dpp_fourccs);
		config->rotations |= DRM_MODE_ROTATE_90 | DRM_MODE_ROTATE_270;
		config->color_encodings = BIT(DRM_COLOR_YCBCR_BT601) |
					  BIT(DRM_COLOR_YCBCR_BT709) |
					  BIT(DRM_COLOR_YCBCR_BT2020);
	}
}

static int gs301_dpp_init(struct exynos_dpp_context *dpp,
			 struct platform_device *pdev)
{
	struct resource *res;

	/* Shared by the seven channels of a fetch block, so not claimed. */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "scl-coef");
	if (!res)
		return -EINVAL;
	dpp->scl_coef = devm_ioremap(dpp->dev, res->start, resource_size(res));
	if (!dpp->scl_coef)
		return -ENOMEM;

	dpp->sramc = devm_platform_ioremap_resource_byname(pdev, "sramc");
	if (IS_ERR(dpp->sramc))
		return PTR_ERR(dpp->sramc);

	dpp->hdr_comm = devm_platform_ioremap_resource_byname(pdev, "hdr-comm");
	if (IS_ERR(dpp->hdr_comm))
		return PTR_ERR(dpp->hdr_comm);

	dpp->hdr = devm_platform_ioremap_resource_byname(pdev, "hdr");
	if (IS_ERR(dpp->hdr))
		return PTR_ERR(dpp->hdr);

	return 0;
}

const struct exynos_dpp_ops gs301_dpp_ops = {
	.init = gs301_dpp_init,
	.init_plane = gs301_dpp_init_plane,
	.update = gs301_dpp_update,
};
