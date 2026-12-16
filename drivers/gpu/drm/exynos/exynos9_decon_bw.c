// SPDX-License-Identifier: GPL-2.0-only
/*
 * Memory bandwidth for the fetch channels of a DECON.
 *
 * The panel does not wait. If memory is too slow to keep up with it, the rest
 * of the frame is garbage, so ask for what the planes take.
 */
#include <linux/interconnect.h>
#include <linux/math64.h>
#include <linux/workqueue.h>

#include <dt-bindings/interconnect/google,zumapro.h>

#include <drm/drm_atomic.h>
#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_print.h>

#include "exynos9_decon.h"
#include "exynos_dpp.h"

/* how long to hold on to more than is needed, in case it is needed again */
#define DECON_BW_HOLD_MS	100

/* a channel that turns a video reads this many lines ahead during the blank */
#define DECON_ROT_LINES		32
#define DECON_VBLANK_US		120
#define DECON_ROT_UTIL		60

/* what is left of a desktop by AFBC at worst, in percent */
#define DECON_AFBC_RATIO	75

/* The fetch channels share two ports. */
static unsigned int decon_bw_port(const struct exynos_dpp_context *dpp)
{
	return dpp->type >= 4 && dpp->type <= 10;
}

/* What a plane reads, in kB/s, while the part of the panel with it goes out. */
static u32 decon_bw_plane(const struct drm_plane_state *state,
			  const struct drm_display_mode *mode)
{
	const struct drm_format_info *info = state->fb->format;
	u64 w = drm_rect_width(&state->src) >> 16;
	u64 h = drm_rect_height(&state->src) >> 16;
	u32 bits = 0, bw, rot;
	int i;

	for (i = 0; i < info->num_planes; i++)
		bits += drm_format_info_bpp(info, i) /
			(i ? info->hsub * info->vsub : 1);

	/* a tenth more, as the blanking does not count */
	bw = div_u64(w * h * bits / 8 * drm_mode_vrefresh(mode) * 11 / 10 *
		     mode->vdisplay / drm_rect_height(&state->dst), 1000);

	if (drm_is_afbc(state->fb->modifier))
		bw = mult_frac(bw, DECON_AFBC_RATIO, 100);

	if (drm_rotation_90_or_270(state->rotation)) {
		rot = div_u64(h * DECON_ROT_LINES * bits / 8 * USEC_PER_SEC,
			      DECON_VBLANK_US * DECON_ROT_UTIL * 1000 / 100);
		bw = max(bw, rot);
	}

	return bw;
}

/* The most that is read at any line of the panel. */
static void decon_bw_calc(struct decon_context *ctx, struct decon_bw *bw)
{
	const struct drm_crtc_state *crtc_state = ctx->crtc->base.state;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct drm_plane *top, *plane;

	*bw = (struct decon_bw) { };

	drm_for_each_plane_mask(top, ctx->drm_dev, crtc_state->plane_mask) {
		u32 port[2] = { };

		if (!top->state->visible)
			continue;

		/* it cannot grow but where a plane begins */
		drm_for_each_plane_mask(plane, ctx->drm_dev, crtc_state->plane_mask)
			if (plane->state->visible &&
			    plane->state->dst.y1 <= top->state->dst.y1 &&
			    plane->state->dst.y2 > top->state->dst.y1)
				port[decon_bw_port(plane_to_decon_win(plane)->dpp)] +=
					decon_bw_plane(plane->state, mode);

		bw->total = max(bw->total, port[0] + port[1]);
		bw->peak = max3(bw->peak, port[0], port[1]);
	}

	/* a capture is as large as the panel, in four bytes a pixel */
	if (ctx->wb_requested)
		bw->total += div_u64((u64)mode->hdisplay * mode->vdisplay * 4 *
				     drm_mode_vrefresh(mode), 1000);

	bw->urgent = mode->hdisplay * mode->vdisplay >= 1344 * 2992 &&
		     drm_mode_vrefresh(mode) >= 120;
}

static void decon_bw_apply(struct decon_context *ctx, const struct decon_bw *bw)
{
	int ret;

	if (bw->total == ctx->bw_set.total && bw->peak == ctx->bw_set.peak &&
	    bw->urgent == ctx->bw_set.urgent)
		return;

	icc_set_tag(ctx->icc_path, bw->urgent ? ZUMAPRO_BTS_DISP_URGENT : 0);
	ret = icc_set_bw(ctx->icc_path, bw->total, bw->peak);
	if (ret) {
		drm_warn_once(ctx->drm_dev, "no memory bandwidth: %d\n", ret);
		return;
	}

	ctx->bw_set = *bw;
}

static void decon_bw_work(struct work_struct *work)
{
	struct decon_context *ctx =
		container_of(to_delayed_work(work), struct decon_context, bw_work);

	guard(mutex)(&ctx->bw_lock);
	decon_bw_apply(ctx, &ctx->bw_wanted);
}

/* Before anything of the new state is programmed. */
void decon_bw_begin(struct decon_context *ctx)
{
	struct decon_bw bw;

	if (!ctx->icc_path)
		return;

	decon_bw_calc(ctx, &bw);

	guard(mutex)(&ctx->bw_lock);
	ctx->bw_wanted = bw;
	/* the last frame may still be going out with what it needs */
	bw.total = max(bw.total, ctx->bw_set.total);
	bw.peak = max(bw.peak, ctx->bw_set.peak);
	bw.urgent |= ctx->bw_set.urgent;
	decon_bw_apply(ctx, &bw);

	if (ctx->bw_wanted.total < bw.total || ctx->bw_wanted.peak < bw.peak ||
	    ctx->bw_wanted.urgent != bw.urgent)
		/* not put off by the next frame, or an animation would hold it up */
		queue_delayed_work(system_wq, &ctx->bw_work,
				   msecs_to_jiffies(DECON_BW_HOLD_MS));
}

/* With the DECON off. */
void decon_bw_stop(struct decon_context *ctx)
{
	if (!ctx->icc_path)
		return;

	cancel_delayed_work_sync(&ctx->bw_work);

	guard(mutex)(&ctx->bw_lock);
	ctx->bw_wanted = (struct decon_bw) { };
	decon_bw_apply(ctx, &ctx->bw_wanted);
}

int decon_bw_init(struct decon_context *ctx)
{
	int ret;

	ret = devm_mutex_init(ctx->dev, &ctx->bw_lock);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&ctx->bw_work, decon_bw_work);

	/* there is none if the DT does not mention it, which is fine */
	ctx->icc_path = devm_of_icc_get(ctx->dev, "memory");

	return PTR_ERR_OR_ZERO(ctx->icc_path);
}
