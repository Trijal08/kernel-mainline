// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/console.h>
#include <linux/debugfs.h>
#include <linux/gpio/consumer.h>
#include <linux/hdmi.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/timer.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_mode.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>
#include <video/videomode.h>

#include "exynos_drm_fb.h"
#include "exynos_dpp.h"
#include "exynos_dpu_dma.h"
#include "exynos_drm_crtc.h"
#include "exynos_drm_dp.h"
#include "exynos_drm_drv.h"
#include "exynos_drm_plane.h"

#include "exynos9_decon.h"

#define DECON_VIDEO_MODE_WIDTH_MIN 160
#define DECON_WIDTH_MAX 8192
#define DECON_HEIGHT_MIN 8
#define MAX_WIN_PER_DECON 14

struct decon_dev_data {
	const u32 nr_decon;
	const u32 nr_win;
	const struct decon_cal_ops *cal_ops;
};

static const struct decon_dev_data gs301_decon = {
	.nr_decon = 3,
	.nr_win = 8,
	.cal_ops = &gs301_decon_cal_ops,
};

static const struct of_device_id decon_driver_dt_match[] = {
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

static bool decon_format_needs_10bpc(u32 format)
{
	switch (format) {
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

static bool decon_plane_needs_10bpc(const struct drm_plane_state *state)
{
	if (!state->fb || !state->visible)
		return false;

	/* Light takes more bits than the code it is made from. */
	return state->color_pipeline ||
	       decon_format_needs_10bpc(state->fb->format->format);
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

/*
 * The output bit depth comes from whatever is attached, and only a panel knows
 * it -- there is no EDID on DSI.  decon_reg_set_bpc() and gs301_reg_set_bpc()
 * both act only on 10 and treat everything else as 8, so an undeclared depth is
 * 8 either way; reporting it is what lets a 10-bit panel select TEN_BPC_MODE.
 *
 * This is as of @state or, if NULL, the present.
 */
static unsigned int decon_connector_bpc(struct decon_context *ctx,
					struct drm_atomic_commit *state)
{
	const struct drm_connector_state *conn_state;
	struct drm_connector_list_iter iter;
	struct drm_connector *connector;
	unsigned int bpc = 8;

	drm_connector_list_iter_begin(ctx->drm_dev, &iter);
	drm_for_each_connector_iter(connector, &iter) {
		conn_state = state ?
			drm_atomic_get_new_connector_state(state, connector) : NULL;
		if (!conn_state)
			conn_state = connector->state;
		if (!conn_state || conn_state->crtc != &ctx->crtc->base)
			continue;
		if (connector->connector_type == DRM_MODE_CONNECTOR_DisplayPort &&
		    exynos_dp_use_uncompressed_policy())
			bpc = conn_state->max_bpc ?: EXYNOS_DP_OUTPUT_BPC;
		else if (connector->display_info.bpc)
			bpc = connector->display_info.bpc;
		break;
	}
	drm_connector_list_iter_end(&iter);

	return bpc;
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

	/* There is nothing to bring it down with, see decon_pipe_bpc(). */
	if (ctx->no_dither && decon_state_needs_10bpc(crtc_state) &&
	    decon_connector_bpc(ctx, state) != 10)
		return -EINVAL;

	/*
	 * The degamma stage drops the top bits of what it makes of 10, which is
	 * the depth for an output of 10 bits as well, see decon_pipe_bpc().
	 */
	if (crtc_state->degamma_lut && (decon_state_needs_10bpc(crtc_state) ||
					decon_connector_bpc(ctx, state) == 10))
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

		if (!plane_state->fb || !plane_state->visible)
			continue;

		ret = dpp->ops->check_signal(plane_state, &signal);
		if (ret)
			return ret;

		if (!decon_clk_check(ctx, plane_state,
				     &crtc_state->adjusted_mode)) {
			drm_dbg_atomic(plane->dev,
				       "[PLANE:%d:%s] cannot scale that much in time\n",
				       plane->base.id, plane->name);
			return -EINVAL;
		}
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

	/*
	 * Nothing behind the blender can bring the depth down here, and a DPP
	 * does not do it either. The planes have to be 8 bits deep.
	 */
	if (ctx->no_dither && ctx->config.out_bpc != 10)
		return 8;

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
	const struct exynos_dpp_pipe pipe = {
		.bpc = ctx->config.in_bpc,
		.signal = ctx->config.signal,
	};

	/*
	 * Windows are blended in the order of their numbers, and each one can
	 * take its pixels from any channel. So the plane goes to the window of
	 * its place in the stack, which lets planes be ordered as asked.
	 */
	int hw = state->base.normalized_zpos;

	if (window->hw_idx >= 0 && window->hw_idx != hw &&
	    ctx->win_owner[window->hw_idx] == window) {
		ctx->win_owner[window->hw_idx] = NULL;
		ctx->win_stale |= BIT(window->hw_idx);
	}
	window->hw_idx = hw;
	ctx->win_owner[hw] = window;
	ctx->win_touched |= BIT(hw);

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

	window->dpp->ops->update(window->dpp, dma_ctx, state, &pipe);

	ctx->cal_ops->enable_window(ctx, ctx->first_win + hw, config);

	drm_dbg(ctx->drm_dev, "WINDOW-%d(%s)(%4d, %4d, %4d, %4d)", ctx->first_win + hw,
		dev_name(window->dpp->dev), rect->x, rect->y, rect->w, rect->h);
}

static void decon_disable_plane(struct exynos_drm_crtc *crtc,
				struct exynos_drm_plane *plane)
{
	struct decon_context *ctx = crtc->ctx;
	struct decon_win *window = plane_to_decon_win(&plane->base);

	ctx->plane_mask |= drm_plane_mask(&plane->base);

	/* Another plane may have just moved into its window */
	if (window->hw_idx >= 0 && ctx->win_owner[window->hw_idx] == window) {
		ctx->win_owner[window->hw_idx] = NULL;
		ctx->win_stale |= BIT(window->hw_idx);
	}

	drm_dbg(ctx->drm_dev, "WINDOW-%d(%s) off\n", window->hw_idx,
		dev_name(window->dpp->dev));
	window->hw_idx = -1;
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
			     "DECON%u frame timed out, completing vblank (int_pend %#x win%u shd_req %#x live %#x, %u TE)\n",
			     ctx->idx,
			     ctx->cal_ops->int_pend ? ctx->cal_ops->int_pend(ctx) : 0,
			     ctx->win[0].idx,
			     ctx->cal_ops->win_update_req_get(ctx, ctx->win[0].idx),
			     ctx->cal_ops->win_status(ctx, ctx->win[0].idx),
			     READ_ONCE(ctx->te_count));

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
	int i;

	synchronize_irq(ctx->irq_fd);

	/* Windows that no plane is shown in any longer */
	for (i = 0; i < WINDOWS_NR; i++) {
		if (!(ctx->win_stale & BIT(i)) || ctx->win_owner[i])
			continue;
		ctx->cal_ops->disable_window(ctx, ctx->first_win + i);
		ctx->disable_mask |= BIT(ctx->first_win + i);
		ctx->win_touched |= BIT(i);
	}

	/* window update first to guarantee dma stop during dpp_disable */
	for (i = 0; i < WINDOWS_NR; i++)
		if (ctx->win_touched & BIT(i))
			ctx->cal_ops->win_update_req(ctx, ctx->first_win + i);

	ctx->win_touched = 0;
	ctx->win_stale = 0;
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
	ctx->config.out_bpc = decon_connector_bpc(ctx, NULL);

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

	WRITE_ONCE(ctx->te_count, ctx->te_count + 1);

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
	(EXYNOS_DRM_PLANE_CAP_WIN_BLEND | EXYNOS_DRM_PLANE_CAP_PIX_BLEND | \
	 EXYNOS_DRM_PLANE_CAP_ZPOS)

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

/* The formats of 8 bits come first in every list. */
static void decon_drop_10bpc_formats(struct exynos_drm_plane_config *config)
{
	unsigned int i;

	for (i = 0; i < config->num_pixel_formats; i++)
		if (decon_format_needs_10bpc(config->pixel_formats[i]))
			break;

	config->num_pixel_formats = i;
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
		win->hw_idx = -1;

		if (!win->dpp)
			continue;

		win->plane_config.pixel_formats = dpp_gf_formats;
		win->plane_config.num_pixel_formats = ARRAY_SIZE(dpp_gf_formats);
		win->plane_config.type = decon_win_types[i];
		win->plane_config.capabilities = capabilities[i];
		win->dpp->ops->init_plane(win->dpp, &win->plane_config);
		if (ctx->no_dither)
			decon_drop_10bpc_formats(&win->plane_config);

		/*
		 * Any plane can be put above or below any other, and goes to the
		 * window of its place. Those that can be highest are taken first
		 * for what is on its own: the primary, so that it can go above a
		 * video as well as hold one, then those that can read video.
		 */
		if (i == PRIMARY_WIN)
			win->plane_config.max_zpos = ctx->win_cnt - 1;
		else if (win->plane_config.color_encodings)
			win->plane_config.max_zpos = ctx->win_cnt - 2;
		else
			win->plane_config.max_zpos = ctx->win_cnt - 3;
		win->plane_config.zpos = min_t(unsigned int, i, win->plane_config.max_zpos);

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

	/*
	 * On the gs301 no frame gets out of DECON1 with its ditherer on. The
	 * gs401 has the same compatible, but was not seen to do that.
	 */
	ctx->no_dither = ctx->idx && of_machine_is_compatible("google,gs301");

	drv_data = of_device_get_match_data(dev);
	if (!drv_data)
		return -ENODEV;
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
