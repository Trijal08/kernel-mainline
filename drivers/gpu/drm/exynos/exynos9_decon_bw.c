// SPDX-License-Identifier: GPL-2.0-only
/*
 * Memory bandwidth for the fetch channels of a DECON.
 *
 * The panel does not wait. If memory is too slow to keep up with it, the rest
 * of the frame is garbage, so ask for what the planes take. The same goes for
 * the clock that the channels run at.
 */
#include <linux/clk.h>
#include <linux/interconnect.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/pm_opp.h>
#include <linux/workqueue.h>

#include <dt-bindings/interconnect/google,gs401.h>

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

/* pixels a second, from where on reads have to be served with priority */
#define DECON_URGENT_PIXEL_RATE	480000000

/* what AFBC leaves of a drawn image at worst, in percent */
#define DECON_AFBC_RATIO	75

/* of every DPP, and clocks between two lines of the panel */
#define DECON_PIXELS_PER_CLK	2
#define DECON_LINE_GAP		68

/* for the firmware to act on a request for a clock */
#define DECON_CLK_TIMEOUT_US	10000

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

/*
 * The clock, in kHz, that a channel needs to have each line ready in time. It
 * has to go through all the lines of the source that make one of the panel, and
 * through the full width of each.
 */
static u32 decon_clk_plane(const struct drm_plane_state *state,
			   const struct drm_display_mode *mode)
{
	u32 src_w = drm_rect_width(&state->src) >> 16;
	u32 src_h = drm_rect_height(&state->src) >> 16;
	u32 dst_w = drm_rect_width(&state->dst);
	u32 dst_h = drm_rect_height(&state->dst);
	u32 width = mode->hdisplay, least, lines, part;
	u64 cycles;

	if (drm_rotation_90_or_270(state->rotation))
		swap(src_w, src_h);

	least = width + (src_w > dst_w ? src_w - dst_w : 0);
	if (src_h > dst_h) {
		/* some take a line more than others, so many out of 1000 */
		lines = DIV_ROUND_UP(src_h, dst_h);
		part = lines * 1000 - mult_frac(src_h, 1000, dst_h);
		cycles = (u64)max((lines - 2) * src_w + max(src_w, dst_w),
				  least) * part +
			 (u64)max((lines - 1) * src_w + max(src_w, dst_w),
				  least) * (1000 - part);
	} else {
		part = mult_frac(src_h, 1000, dst_h);
		cycles = (u64)least * part + (u64)width * (1000 - part);
	}

	/* a tenth to spare, and what is lost between lines */
	cycles = div_u64(cycles * (1100 + DECON_LINE_GAP * 1000 / width), 1000);

	return div_u64(div_u64(cycles, 1000) * mode->vdisplay *
		       drm_mode_vrefresh(mode), 1000 * DECON_PIXELS_PER_CLK);
}

/* Whether the clock goes up to what a plane needs. */
bool decon_clk_check(struct decon_context *ctx,
		     const struct drm_plane_state *state,
		     const struct drm_display_mode *mode)
{
	return !ctx->max_clk || decon_clk_plane(state, mode) <= ctx->max_clk;
}

/* The most that is read at any line of the panel, and the clock for it. */
u32 decon_dp_dsc_clk(const struct drm_display_mode *mode, unsigned int encoders)
{
	u64 pixels = (u64)mode->hdisplay * mode->vdisplay * drm_mode_vrefresh(mode);

	return DIV_ROUND_UP(max_t(u32, mode->clock,
				  DIV_ROUND_UP_ULL(pixels * 11, 10000)), encoders);
}

static void decon_bw_calc(struct decon_context *ctx, struct decon_bw *bw)
{
	const struct drm_crtc_state *crtc_state = ctx->crtc->base.state;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct drm_plane *top, *plane;

	*bw = (struct decon_bw) { };

	drm_for_each_plane_mask(top, ctx->drm_dev, crtc_state->plane_mask) {
		u32 port[EXYNOS_DPP_PORTS] = { };

		if (!top->state->visible)
			continue;

		bw->clk = max(bw->clk, decon_clk_plane(top->state, mode));

		/* it cannot grow but where a plane begins */
		drm_for_each_plane_mask(plane, ctx->drm_dev, crtc_state->plane_mask)
			if (plane->state->visible &&
			    plane->state->dst.y1 <= top->state->dst.y1 &&
			    plane->state->dst.y2 > top->state->dst.y1)
				port[plane_to_decon_win(plane)->dpp->port] +=
					decon_bw_plane(plane->state, mode);

		bw->total = max(bw->total, port[0] + port[1]);
		bw->peak = max3(bw->peak, port[0], port[1]);
	}

	if (ctx->dp_dsc.slice_count && (ctx->config.out_type & DECON_OUT_DP))
		bw->clk = max(bw->clk, decon_dp_dsc_clk(mode,
						min_t(u8, 2, ctx->dp_dsc.slice_count)));

	/* a capture is as large as the panel, in four bytes a pixel */
	if (ctx->wb_requested)
		bw->total += div_u64((u64)mode->hdisplay * mode->vdisplay * 4 *
				     drm_mode_vrefresh(mode), 1000);

	bw->urgent = (u64)mode->hdisplay * mode->vdisplay *
		     drm_mode_vrefresh(mode) >= DECON_URGENT_PIXEL_RATE;
}

/* Without this the clock stays at what this DECON needed, until the other asks */
static void decon_clk_lowest(struct decon_context *ctx)
{
	unsigned long rate = 0;
	struct dev_pm_opp *opp;

	if (!ctx->max_clk)
		return;

	opp = dev_pm_opp_find_freq_ceil(ctx->dev, &rate);
	if (IS_ERR(opp))
		return;

	dev_pm_opp_put(opp);
	clk_set_rate(ctx->dvfs, rate);
}

/*
 * All DECONs run from this one clock. Each asks for the least it can do with,
 * and the clock goes by the highest of these.
 */
static void decon_clk_apply(struct decon_context *ctx, u32 khz)
{
	unsigned long rate = khz * 1000UL, cur;
	struct dev_pm_opp *opp;
	int ret;

	if (!ctx->max_clk)
		return;

	if (!khz) {
		clk_set_min_rate(ctx->dvfs, 0);
		ctx->clk_set = 0;
		return;
	}

	opp = dev_pm_opp_find_freq_ceil(ctx->dev, &rate);
	if (IS_ERR(opp))
		return;
	dev_pm_opp_put(opp);

	if (rate == ctx->clk_set)
		return;

	ret = clk_set_min_rate(ctx->dvfs, rate);
	if (!ret)
		ret = clk_set_rate(ctx->dvfs, rate);
	/* a frame that needs it must not start before it is there */
	if (!ret && rate > ctx->clk_set)
		ret = read_poll_timeout(clk_get_rate, cur, cur >= rate, 50,
					DECON_CLK_TIMEOUT_US, false, ctx->dvfs);
	if (ret)
		drm_warn_once(ctx->drm_dev, "no clock of %lu Hz: %d\n", rate, ret);

	ctx->clk_set = ret ? 0 : rate;
}

static void decon_bw_apply(struct decon_context *ctx, const struct decon_bw *bw)
{
	int ret;

	decon_clk_apply(ctx, bw->clk);
	ctx->bw_set.clk = bw->clk;

	if (bw->total == ctx->bw_set.total && bw->peak == ctx->bw_set.peak &&
	    bw->urgent == ctx->bw_set.urgent)
		return;

	icc_set_tag(ctx->icc_path, bw->urgent ? GS401_BTS_DISP_URGENT : 0);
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
	bw.clk = max(bw.clk, ctx->bw_set.clk);
	bw.urgent |= ctx->bw_set.urgent;
	decon_bw_apply(ctx, &bw);

	if (ctx->bw_wanted.total < bw.total || ctx->bw_wanted.peak < bw.peak ||
	    ctx->bw_wanted.clk < bw.clk ||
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
	decon_clk_lowest(ctx);
}

/* Without a table of rates the clock stays as it is. */
static int decon_clk_init(struct decon_context *ctx)
{
	unsigned long max = ULONG_MAX;
	struct dev_pm_opp *opp;
	int ret;

	ctx->dvfs = devm_clk_get_optional(ctx->dev, "dvfs");
	if (IS_ERR_OR_NULL(ctx->dvfs))
		return PTR_ERR_OR_ZERO(ctx->dvfs);

	ret = devm_pm_opp_set_clkname(ctx->dev, "dvfs");
	if (ret)
		return ret;

	ret = devm_pm_opp_of_add_table(ctx->dev);
	if (ret)
		return ret;

	opp = dev_pm_opp_find_freq_floor(ctx->dev, &max);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);
	ctx->max_clk = max / 1000;

	return 0;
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
	if (IS_ERR(ctx->icc_path))
		return PTR_ERR(ctx->icc_path);

	return decon_clk_init(ctx);
}
