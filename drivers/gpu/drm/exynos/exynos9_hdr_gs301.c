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

enum gs301_hdr_curve {
	HDR_LINEAR,
	HDR_GAMMA22,
	HDR_SRGB,
	HDR_PQ,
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

struct gs301_hdr_config {
	enum gs301_hdr_curve decode, encode;
	s64 matrix[9];
	bool on;
};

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

static int hdr_ctm(const struct drm_colorop_state *state, s64 *matrix)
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

		/* the offsets, which the block has, but nobody knows how */
		if (i % 4 == 3) {
			if (val > HDR_ONE / 4096)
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
			ret = hdr_curve(state, &cfg->decode);
		else if (i == 1)
			ret = hdr_ctm(state, cfg->matrix);
		else
			ret = hdr_curve(state, &cfg->encode);
		if (ret)
			return ret;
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
		if (!pipeline)
			cfg->decode = curve;
		else if (cfg->encode != curve)
			return -EINVAL;

		cfg->encode = HDR_GAMMA22;
		hdr_matrix_mul(cfg->matrix, signal->gamut, cfg->matrix);
		if (curve == HDR_PQ)
			scale = div_s64(HDR_ONE * HDR_PQ_REF, signal->peak);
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

void gs301_hdr_update(struct exynos_dpp_context *dpp,
		     const struct drm_plane_state *state,
		     const struct exynos_dpp_signal *signal)
{
	const struct gs301_hdr_tables *tables;
	struct gs301_hdr_config cfg;
	int i, exp = 0;
	s64 max = 0;

	if (gs301_hdr_resolve(state, NULL, signal, &cfg) || !cfg.on) {
		writel(0, dpp->hdr + ZP_HDR_CON);
		return;
	}

	tables = &gs301_hdr_tables[cfg.decode];
	hdr_write_table(dpp, ZP_HDR_EOTF_IN(0), tables->eotf_in,
			ZP_HDR_EOTF_POINTS);
	hdr_write_table(dpp, ZP_HDR_EOTF_OUT(0), tables->eotf_out,
			ZP_HDR_EOTF_POINTS);
	tables = &gs301_hdr_tables[cfg.encode];
	hdr_write_table(dpp, ZP_HDR_OETF_IN(0), tables->oetf_in,
			ZP_HDR_OETF_POINTS);
	hdr_write_table(dpp, ZP_HDR_OETF_OUT(0), tables->oetf_out,
			ZP_HDR_OETF_POINTS);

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

int gs301_hdr_init_plane(struct drm_plane *plane, bool ycbcr)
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
	struct drm_prop_enum_list pipeline = { };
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

	pipeline.type = ops[0]->base.id;
	pipeline.name = kasprintf(GFP_KERNEL, "Color Pipeline %d", pipeline.type);
	if (!pipeline.name) {
		ret = -ENOMEM;
		goto err;
	}

	ret = drm_plane_create_color_pipeline_property(plane, &pipeline, 1);
	kfree(pipeline.name);
	if (!ret)
		return 0;

err:
	while (n--)
		drm_colorop_destroy(ops[n]);
	return ret;
}
