// SPDX-License-Identifier: GPL-2.0-only
/*
 * The HDR block of each display pre-processor of the Google Tensor "gs301"
 * family: decodes a transfer function, applies a matrix to the light and
 * encodes it again.
 *
 * It serves two purposes, at the same time if need be. One is the colour
 * pipeline that userspace can set up for a plane. The other is to make up for
 * a panel that only takes its own signal, when userspace was told that it can
 * send PQ or BT.2020: what reaches the blender has to be the panel's already.
 */
#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/slab.h>

#include <drm/drm_atomic.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_colorop.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>

#include "exynos_dpp.h"
#include "exynos9_hdr_gs301_tables.h"
#include "regs-dpp-gs301.h"

/* matrices are in fixed point, with this many bits after the point */
#define HDR_FRAC	EXYNOS_DPP_GAMUT_FRAC
#define HDR_ONE		((s64)BIT_ULL(HDR_FRAC))
/* far more than any sensible coefficient, and safe to multiply */
#define HDR_COEF_MAX	(HDR_ONE << 10)

/* DRM has 80 nits for 1.0 of the light that PQ decodes to, and we 10000. */
#define HDR_PQ_REF	80
#define HDR_PQ_FULL	125

/*
 * Sizes of the tables that userspace can set. Light needs more, as they are
 * evenly spaced and the eye is not.
 */
#define HDR_DECODE_LUT	1024
#define HDR_ENCODE_LUT	4096

enum gs301_hdr_curve {
	HDR_LINEAR,
	HDR_GAMMA22,
	HDR_SRGB,
	HDR_PQ,
	HDR_LUT,	/* a table of userspace */
};

static const struct gs301_hdr_tables {
	const u16 *eotf_in, *eotf_out, *oetf_in, *oetf_out;
} gs301_hdr_tables[] = {
	[HDR_LINEAR] = {
		gs301_linear_eotf_in, gs301_linear_eotf_out,
		gs301_linear_oetf_in, gs301_linear_oetf_out,
	},
	[HDR_GAMMA22] = {
		gs301_gamma22_eotf_in, gs301_gamma22_eotf_out,
		gs301_gamma22_oetf_in, gs301_gamma22_oetf_out,
	},
	[HDR_SRGB] = {
		gs301_srgb_eotf_in, gs301_srgb_eotf_out,
		gs301_srgb_oetf_in, gs301_srgb_oetf_out,
	},
	[HDR_PQ] = {
		gs301_pq_eotf_in, gs301_pq_eotf_out,
		gs301_pq_oetf_in, gs301_pq_oetf_out,
	},
};

/* A curve by userspace. There is only one for all three colours. */
struct gs301_hdr_lut {
	const struct drm_color_lut32 *data;
	unsigned int size;
};

struct gs301_hdr_config {
	enum gs301_hdr_curve decode, encode;
	struct gs301_hdr_lut decode_lut, encode_lut;
	s64 matrix[9];
	/* to add after the matrix, the same for all colours */
	s64 offset;
	bool on;
};

/* 1.0 of what follows, which works with 32 bits after the point */
#define HDR_LIGHT_ONE	BIT_ULL(32)

/* from the block's own float, where 1.0 is 0xc000 */
static u64 hdr_float_to_light(u16 code)
{
	unsigned int exp = code >> ZP_HDR_MANTISSA_BITS;
	u64 mantissa = code & (BIT(ZP_HDR_MANTISSA_BITS) - 1);

	if (!exp)
		return mantissa >> 2;

	mantissa |= BIT(ZP_HDR_MANTISSA_BITS);

	return exp >= 3 ? mantissa << (exp - 3) : mantissa >> (3 - exp);
}

static u16 hdr_light_to_float(u64 light)
{
	unsigned int top;
	u64 mantissa;

	light = min(light, HDR_LIGHT_ONE);
	if (light < 512)
		return light << 2;

	top = fls64(light) - 1;
	mantissa = top >= ZP_HDR_MANTISSA_BITS ?
		   light >> (top - ZP_HDR_MANTISSA_BITS) :
		   light << (ZP_HDR_MANTISSA_BITS - top);

	return ((top - 9) << ZP_HDR_MANTISSA_BITS) + mantissa;
}

/* What a table has for @in, with both up to HDR_LIGHT_ONE. */
static u64 hdr_lut(const struct gs301_hdr_lut *lut, s64 in)
{
	u64 pos = clamp(in, 0LL, (s64)HDR_LIGHT_ONE) * (lut->size - 1);
	unsigned int i = pos >> 32;
	s64 lo, hi;

	if (i >= lut->size - 1)
		return lut->data[lut->size - 1].green;

	lo = lut->data[i].green;
	hi = lut->data[i + 1].green;

	return lo + (((hi - lo) * (s64)(lower_32_bits(pos) >> 16)) >> 16);
}

/* What one of our tables makes of a signal of 16 bits, as a float. */
static u16 hdr_decode(enum gs301_hdr_curve curve, u16 val)
{
	const struct gs301_hdr_tables *tables = &gs301_hdr_tables[curve];
	const u16 *in = tables->eotf_in, *out = tables->eotf_out;
	u32 pos = val * 1023, start, len;
	unsigned int i = 0;

	if (val == U16_MAX)
		return ZP_HDR_FLOAT_ONE;

	while (pos >= in[i + 1] * U16_MAX)
		i++;

	start = in[i] * U16_MAX;
	len = (in[i + 1] - in[i]) * U16_MAX;

	return out[i] + div_u64((u64)(out[i + 1] - out[i]) * (pos - start), len);
}

/* To within 4%, which is about what the tables are good for. */
static bool hdr_about_same(u64 a, u64 b)
{
	return max(a, b) - min(a, b) <= max(a, b) / 25;
}

static const struct drm_colorop_funcs gs301_colorop_funcs = {
	.destroy = drm_colorop_destroy,
};

static s64 hdr_mul(s64 a, s64 b)
{
	return (a * b) >> HDR_FRAC;
}

static void hdr_matrix_mul(s64 *out, const s64 *a, const s64 *b)
{
	s64 tmp[9];
	int i;

	for (i = 0; i < 9; i++)
		tmp[i] = hdr_mul(a[i / 3 * 3], b[i % 3]) +
			 hdr_mul(a[i / 3 * 3 + 1], b[i % 3 + 3]) +
			 hdr_mul(a[i / 3 * 3 + 2], b[i % 3 + 6]);

	memcpy(out, tmp, sizeof(tmp));
}

static int hdr_curve(const struct drm_colorop_state *state,
		     enum gs301_hdr_curve *curve)
{
	if (state->bypass) {
		*curve = HDR_LINEAR;
		return 0;
	}

	switch (state->curve_1d_type) {
	case DRM_COLOROP_1D_CURVE_SRGB_EOTF:
	case DRM_COLOROP_1D_CURVE_SRGB_INV_EOTF:
		*curve = HDR_SRGB;
		return 0;
	case DRM_COLOROP_1D_CURVE_GAMMA22:
	case DRM_COLOROP_1D_CURVE_GAMMA22_INV:
		*curve = HDR_GAMMA22;
		return 0;
	case DRM_COLOROP_1D_CURVE_PQ_125_EOTF:
	case DRM_COLOROP_1D_CURVE_PQ_125_INV_EOTF:
		*curve = HDR_PQ;
		return 0;
	default:
		return -EINVAL;
	}
}

static int hdr_stage(const struct drm_colorop *colorop,
		     const struct drm_colorop_state *state,
		     enum gs301_hdr_curve *curve, struct gs301_hdr_lut *lut)
{
	unsigned int i;

	if (colorop->type != DRM_COLOROP_1D_LUT || state->bypass)
		return hdr_curve(state, curve);

	if (!state->data)
		return -EINVAL;

	*curve = HDR_LUT;
	lut->data = state->data->data;
	lut->size = drm_color_lut32_size(state->data);
	for (i = 0; i < lut->size; i++)
		if (lut->data[i].red != lut->data[i].green ||
		    lut->data[i].blue != lut->data[i].green)
			return -EINVAL;

	return 0;
}

/*
 * Whether a table encodes light for a gamma of 2.2, but for a factor. That is
 * what a conversion to the panel can be joined with.
 */
static bool hdr_lut_is_gamma22(const struct gs301_hdr_config *cfg, s64 *factor)
{
	u64 first = 0;
	int i;

	for (i = 10; i >= 0; i--) {
		u64 light = HDR_LIGHT_ONE >> i;
		u64 val = hdr_lut(&cfg->encode_lut,
				  light + cfg->offset * (s64)BIT(32 - HDR_FRAC));

		/* too dark to tell, with this few bits */
		if (val < U32_MAX / 12)
			continue;
		/* all the light there is, and more has been cut off */
		if (val >= U32_MAX - U32_MAX / 512)
			break;

		light = hdr_float_to_light(hdr_decode(HDR_GAMMA22, val >> 16));
		light <<= i;
		if (!first)
			first = light;
		else if (!hdr_about_same(light, first))
			return false;
	}

	*factor = first >> (32 - HDR_FRAC);

	return first;
}

/*
 * The CRTC's gamma table can make PQ of planes that have a gamma of 2.2, once
 * they are blended. With that gamma, scaling the light does not change how they
 * blend, so it can be scaled for the panel before just as well.
 */
bool gs301_hdr_signal_lut(const struct drm_property_blob *blob,
			 struct exynos_dpp_signal *signal)
{
	const struct drm_color_lut *lut = blob->data;
	int i, size = drm_color_lut_size(blob);
	u64 light, full;

	/* a share of 10000 nits */
	full = hdr_float_to_light(hdr_decode(HDR_PQ, lut[size - 1].green));

	for (i = size - 1; i > size / 12; i -= size / 12) {
		if (lut[i].red != lut[i].green || lut[i].blue != lut[i].green)
			return false;

		light = hdr_float_to_light(hdr_decode(HDR_GAMMA22,
						      i * U16_MAX / (size - 1)));
		if (!hdr_about_same(hdr_float_to_light(hdr_decode(HDR_PQ,
								  lut[i].green)),
				    (light * (full >> 8)) >> 24))
			return false;
	}

	signal->type = EXYNOS_DPP_SIGNAL_BT2020;
	signal->gain = div_u64((full >> (32 - HDR_FRAC)) * HDR_PQ_REF *
			       HDR_PQ_FULL, signal->peak);

	return true;
}

static int hdr_ctm(const struct drm_colorop_state *state, s64 *matrix,
		   s64 *offset)
{
	const struct drm_color_ctm_3x4 *ctm;
	int i;

	if (state->bypass)
		return 0;

	if (!state->data || state->data->length != sizeof(*ctm))
		return -EINVAL;

	ctm = state->data->data;
	for (i = 0; i < 12; i++) {
		/* sign and magnitude, with 32 bits after the point */
		s64 val = (ctm->matrix[i] & ~BIT_ULL(63)) >> (32 - HDR_FRAC);

		/*
		 * The block has offsets as well, but nobody knows how to set
		 * them. If they are the same, the next table can have it.
		 */
		if (i % 4 == 3) {
			if (val <= HDR_ONE / 65536)
				val = 0;
			if (ctm->matrix[i] & BIT_ULL(63))
				val = -val;
			if (i == 3)
				*offset = val;
			else if (abs(val - *offset) > HDR_ONE / 65536)
				return -EINVAL;
			continue;
		}

		if (val > HDR_COEF_MAX)
			return -EINVAL;
		matrix[i / 4 * 3 + i % 4] =
			ctm->matrix[i] & BIT_ULL(63) ? -val : val;
	}

	return 0;
}

/*
 * The state of a colorop in @commit, or, if it is not part of that or if
 * @commit is NULL, the one in effect.
 */
static const struct drm_colorop_state *
hdr_colorop_state(struct drm_atomic_commit *commit, struct drm_colorop *colorop)
{
	const struct drm_colorop_state *state = NULL;

	if (commit)
		state = drm_atomic_get_new_colorop_state(commit, colorop);

	return state ?: colorop->state;
}

/* What the plane's pipeline and the signal to the panel add up to. */
static int gs301_hdr_resolve(const struct drm_plane_state *plane_state,
			    struct drm_atomic_commit *commit,
			    const struct exynos_dpp_signal *signal,
			    struct gs301_hdr_config *cfg)
{
	struct drm_colorop *colorop = plane_state->color_pipeline;
	const struct drm_colorop_state *state;
	bool pipeline = false;
	s64 scale = HDR_ONE;
	int i, ret;

	*cfg = (struct gs301_hdr_config) {
		.matrix = { HDR_ONE, 0, 0, 0, HDR_ONE, 0, 0, 0, HDR_ONE },
	};

	if (colorop && colorop->type == DRM_COLOROP_FIXED_MATRIX)
		colorop = colorop->next;

	for (i = 0; colorop; colorop = colorop->next, i++) {
		state = hdr_colorop_state(commit, colorop);
		if (!state->bypass)
			pipeline = true;

		if (i == 0)
			ret = hdr_stage(colorop, state, &cfg->decode,
					&cfg->decode_lut);
		else if (i == 1)
			ret = hdr_ctm(state, cfg->matrix, &cfg->offset);
		else
			ret = hdr_stage(colorop, state, &cfg->encode,
					&cfg->encode_lut);
		if (ret)
			return ret;
	}

	/* The curves have no way to take an offset. Less than a code is fine. */
	if (cfg->encode != HDR_LUT) {
		if (abs(cfg->offset) > HDR_ONE / 4096)
			return -EINVAL;
		cfg->offset = 0;
	}

	cfg->on = pipeline || signal->type != EXYNOS_DPP_SIGNAL_PANEL;
	if (!cfg->on)
		return 0;

	if (signal->type != EXYNOS_DPP_SIGNAL_PANEL) {
		enum gs301_hdr_curve curve =
			signal->type == EXYNOS_DPP_SIGNAL_PQ ? HDR_PQ : HDR_GAMMA22;

		/*
		 * Decoding the signal undoes the last step of a pipeline that
		 * makes it, so the two can be left out.
		 */
		if (pipeline && cfg->encode == HDR_LUT &&
		    hdr_lut_is_gamma22(cfg, &scale))
			cfg->encode = HDR_GAMMA22;

		if (!pipeline)
			cfg->decode = curve;
		else if (cfg->encode != curve)
			return -EINVAL;

		cfg->encode = HDR_GAMMA22;
		cfg->offset = 0;
		hdr_matrix_mul(cfg->matrix, signal->gamut, cfg->matrix);
		if (curve == HDR_PQ)
			scale = div_s64(HDR_ONE * HDR_PQ_REF, signal->peak);
		else
			scale = hdr_mul(scale, signal->gain);
	} else if (cfg->encode == HDR_PQ) {
		scale = div_s64(HDR_ONE, HDR_PQ_FULL);
	}

	if (cfg->decode == HDR_PQ)
		scale *= HDR_PQ_FULL;

	for (i = 0; i < 9; i++)
		cfg->matrix[i] = hdr_mul(cfg->matrix[i], scale);

	return 0;
}

int gs301_hdr_check(const struct drm_plane_state *state,
		   struct drm_atomic_commit *commit,
		   const struct exynos_dpp_signal *signal)
{
	struct gs301_hdr_config cfg;
	int ret;

	ret = gs301_hdr_resolve(state, commit, signal, &cfg);
	if (ret)
		drm_dbg_atomic(state->plane->dev,
			       "[PLANE:%d:%s] cannot convert these colours\n",
			       state->plane->base.id, state->plane->name);

	return ret;
}

static void hdr_write_table(struct exynos_dpp_context *dpp, u32 reg,
			    const u16 *table, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len; i += 2)
		writel(table[i + 1] << 16 | table[i], dpp->hdr + reg + i * 2);
}

/* A sign and a float. @exp is what the decoder has made up for already. */
static u32 hdr_coef(s64 val, int exp)
{
	u64 mag = abs(val);
	int top, e;
	u32 coef;

	if (!mag)
		return 0;

	top = fls64(mag) - 1;
	e = top - HDR_FRAC - exp + ZP_HDR_GM_BIAS;
	if (e < 1 || top < ZP_HDR_MANTISSA_BITS + 1)
		return 0;

	mag += BIT_ULL(top - ZP_HDR_MANTISSA_BITS - 1);
	coef = ((e - 1) << ZP_HDR_MANTISSA_BITS) +
	       (mag >> (top - ZP_HDR_MANTISSA_BITS));

	return min(coef, ZP_HDR_GM_MAX) | (val < 0 ? ZP_HDR_GM_NEGATIVE : 0);
}

/*
 * For a table of userspace, take the points of one of ours that bends alike:
 * the one for PQ if it is as steep as that, or else the one for a gamma.
 */
static void hdr_set_decoder(struct exynos_dpp_context *dpp,
			    const struct gs301_hdr_config *cfg)
{
	const struct gs301_hdr_tables *tables;
	u16 out[ZP_HDR_EOTF_POINTS];
	bool steep;
	int i;

	if (cfg->decode != HDR_LUT) {
		tables = &gs301_hdr_tables[cfg->decode];
		memcpy(out, tables->eotf_out, sizeof(out));
	} else {
		steep = hdr_lut(&cfg->decode_lut, HDR_LIGHT_ONE / 2) <
			HDR_LIGHT_ONE / 20;
		tables = &gs301_hdr_tables[steep ? HDR_PQ : HDR_GAMMA22];
		for (i = 0; i < ZP_HDR_EOTF_POINTS; i++)
			out[i] = hdr_light_to_float(hdr_lut(&cfg->decode_lut,
				div_u64(min(tables->eotf_in[i], 1023) *
					HDR_LIGHT_ONE, 1023)));
	}

	hdr_write_table(dpp, ZP_HDR_EOTF_IN(0), tables->eotf_in,
			ZP_HDR_EOTF_POINTS);
	hdr_write_table(dpp, ZP_HDR_EOTF_OUT(0), out, ZP_HDR_EOTF_POINTS);
}

static void hdr_set_encoder(struct exynos_dpp_context *dpp,
			    const struct gs301_hdr_config *cfg)
{
	s64 offset = cfg->offset * (s64)BIT(32 - HDR_FRAC);
	const struct gs301_hdr_tables *tables;
	u16 out[ZP_HDR_OETF_POINTS];
	bool steep;
	u64 light;
	int i;

	if (cfg->encode != HDR_LUT) {
		tables = &gs301_hdr_tables[cfg->encode];
		memcpy(out, tables->oetf_out, sizeof(out));
	} else {
		steep = hdr_lut(&cfg->encode_lut, HDR_LIGHT_ONE / 100 + offset) >
			HDR_LIGHT_ONE / 3;
		tables = &gs301_hdr_tables[steep ? HDR_PQ : HDR_GAMMA22];
		for (i = 0; i < ZP_HDR_OETF_POINTS; i++) {
			/* the encoder drops the two bits at the bottom */
			light = hdr_float_to_light(min(tables->oetf_in[i] << 2,
						       ZP_HDR_FLOAT_ONE));
			light = hdr_lut(&cfg->encode_lut, light + offset);
			out[i] = (light * 1023 + HDR_LIGHT_ONE / 2) >> 32;
		}
	}

	hdr_write_table(dpp, ZP_HDR_OETF_IN(0), tables->oetf_in,
			ZP_HDR_OETF_POINTS);
	hdr_write_table(dpp, ZP_HDR_OETF_OUT(0), out, ZP_HDR_OETF_POINTS);
}

void gs301_hdr_update(struct exynos_dpp_context *dpp,
		     const struct drm_plane_state *state,
		     const struct exynos_dpp_signal *signal)
{
	struct gs301_hdr_config cfg;
	int i, exp = 0;
	s64 max = 0;

	if (gs301_hdr_resolve(state, NULL, signal, &cfg) || !cfg.on) {
		writel(0, dpp->hdr + ZP_HDR_CON);
		return;
	}

	hdr_set_decoder(dpp, &cfg);
	hdr_set_encoder(dpp, &cfg);

	/* No coefficient can reach 2, so have the decoder multiply as well. */
	for (i = 0; i < 9; i++)
		max = max(max, abs(cfg.matrix[i]));
	if (max >= HDR_ONE)
		exp = fls64(max) - 1 - HDR_FRAC;
	writel(ZP_HDR_SCALER_ONE + (exp << ZP_HDR_MANTISSA_BITS),
	       dpp->hdr + ZP_HDR_EOTF_SCALER);

	for (i = 0; i < 9; i++)
		writel(hdr_coef(cfg.matrix[i], exp), dpp->hdr + ZP_HDR_GM_COEFF(i));
	for (i = 0; i < 3; i++)
		writel(0, dpp->hdr + ZP_HDR_GM_OFFSET(i));

	writel(ZP_HDR_EN | ZP_HDR_EOTF_EN | ZP_HDR_GM_EN | ZP_HDR_OETF_EN,
	       dpp->hdr + ZP_HDR_CON);
}

/*
 * The YCbCr conversion a pipeline asks for, in place of the plane's properties.
 * Returns false if it has none.
 */
bool gs301_hdr_ycbcr(const struct drm_plane_state *state,
		    struct drm_atomic_commit *commit,
		    enum drm_color_encoding *encoding,
		    enum drm_color_range *range)
{
	struct drm_colorop *colorop = state->color_pipeline;
	const struct drm_colorop_state *matrix;

	if (!colorop || colorop->type != DRM_COLOROP_FIXED_MATRIX)
		return false;

	matrix = hdr_colorop_state(commit, colorop);
	if (matrix->bypass)
		return false;

	switch (matrix->fixed_matrix_type) {
	case DRM_COLOROP_FM_YCBCR601_FULL_RGB:
	case DRM_COLOROP_FM_YCBCR601_LIMITED_RGB:
		*encoding = DRM_COLOR_YCBCR_BT601;
		break;
	case DRM_COLOROP_FM_YCBCR709_FULL_RGB:
	case DRM_COLOROP_FM_YCBCR709_LIMITED_RGB:
		*encoding = DRM_COLOR_YCBCR_BT709;
		break;
	default:
		*encoding = DRM_COLOR_YCBCR_BT2020;
		break;
	}

	switch (matrix->fixed_matrix_type) {
	case DRM_COLOROP_FM_YCBCR601_FULL_RGB:
	case DRM_COLOROP_FM_YCBCR709_FULL_RGB:
	case DRM_COLOROP_FM_YCBCR2020_NC_FULL_RGB:
		*range = DRM_COLOR_YCBCR_FULL_RANGE;
		break;
	default:
		*range = DRM_COLOR_YCBCR_LIMITED_RANGE;
		break;
	}

	return true;
}

/*
 * Adds a pipeline of a YCbCr conversion, for the planes that can, a curve, a
 * matrix and another curve, with the curves either of a kind or a table.
 */
static int hdr_add_pipeline(struct drm_plane *plane, bool ycbcr, bool luts,
			    struct drm_prop_enum_list *pipeline)
{
	const u64 eotfs = BIT(DRM_COLOROP_1D_CURVE_SRGB_EOTF) |
			  BIT(DRM_COLOROP_1D_CURVE_PQ_125_EOTF) |
			  BIT(DRM_COLOROP_1D_CURVE_GAMMA22);
	const u64 inv_eotfs = BIT(DRM_COLOROP_1D_CURVE_SRGB_INV_EOTF) |
			      BIT(DRM_COLOROP_1D_CURVE_PQ_125_INV_EOTF) |
			      BIT(DRM_COLOROP_1D_CURVE_GAMMA22_INV);
	const u64 matrices = BIT(DRM_COLOROP_FM_YCBCR601_FULL_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR601_LIMITED_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR709_FULL_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR709_LIMITED_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR2020_NC_FULL_RGB) |
			     BIT(DRM_COLOROP_FM_YCBCR2020_NC_LIMITED_RGB);
	struct drm_device *dev = plane->dev;
	struct drm_colorop *ops[4] = { };
	int i, n = 0, ret;

	for (i = ycbcr ? 0 : 1; i < ARRAY_SIZE(ops); i++) {
		struct drm_colorop *op = kzalloc_obj(*op);

		if (!op) {
			ret = -ENOMEM;
			goto err;
		}

		if (i == 0)
			ret = drm_plane_colorop_fixed_matrix_init(dev, op, plane,
					&gs301_colorop_funcs, matrices,
					DRM_COLOROP_FLAG_ALLOW_BYPASS);
		else if (i == 2)
			ret = drm_plane_colorop_ctm_3x4_init(dev, op, plane,
					&gs301_colorop_funcs,
					DRM_COLOROP_FLAG_ALLOW_BYPASS);
		else if (luts)
			ret = drm_plane_colorop_curve_1d_lut_init(dev, op, plane,
					&gs301_colorop_funcs,
					i == 1 ? HDR_DECODE_LUT : HDR_ENCODE_LUT,
					DRM_COLOROP_LUT1D_INTERPOLATION_LINEAR,
					DRM_COLOROP_FLAG_ALLOW_BYPASS);
		else
			ret = drm_plane_colorop_curve_1d_init(dev, op, plane,
					&gs301_colorop_funcs,
					i == 1 ? eotfs : inv_eotfs,
					DRM_COLOROP_FLAG_ALLOW_BYPASS);
		if (ret) {
			kfree(op);
			goto err;
		}

		if (n)
			drm_colorop_set_next_property(ops[n - 1], op);
		ops[n++] = op;
	}

	pipeline->type = ops[0]->base.id;
	pipeline->name = kasprintf(GFP_KERNEL, "Color Pipeline %d",
				   pipeline->type);
	if (pipeline->name)
		return 0;

	ret = -ENOMEM;
err:
	while (n--)
		drm_colorop_destroy(ops[n]);
	return ret;
}

int gs301_hdr_init_plane(struct drm_plane *plane, bool ycbcr)
{
	struct drm_prop_enum_list pipelines[2] = { };
	int ret;

	ret = hdr_add_pipeline(plane, ycbcr, false, &pipelines[0]);
	if (!ret)
		ret = hdr_add_pipeline(plane, ycbcr, true, &pipelines[1]);
	if (!ret)
		ret = drm_plane_create_color_pipeline_property(plane, pipelines,
							       ARRAY_SIZE(pipelines));

	/* the colorops go with the device */
	kfree(pipelines[0].name);
	kfree(pipelines[1].name);

	return ret;
}
