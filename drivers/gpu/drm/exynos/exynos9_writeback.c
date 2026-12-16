// SPDX-License-Identifier: GPL-2.0-only
/*
 * Display writeback of the Google Tensor "gs301" family.
 *
 * Writes what the DECON blends to memory, alongside sending it to the panel.
 *
 * Based on the downstream driver, which is
 * Copyright (c) 2020 Samsung Electronics Co., Ltd.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/timer.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_writeback.h>

#include "exynos_drm_crtc.h"
#include "exynos_drm_drv.h"
#include "exynos_drm_fb.h"
#include "regs-dpp-gs301.h"

#define WDMA_ENABLE			0x0000
#define WDMA_SRESET			BIT(8)
#define WDMA_IRQ			0x0004
#define WDMA_IRQ_CONFIG_ERR		BIT(28)
#define WDMA_IRQ_INST_OFF_DONE		BIT(20)
#define WDMA_IRQ_WRITE_SLAVE_ERR	BIT(19)
#define WDMA_IRQ_DEADLOCK		BIT(17)
#define WDMA_IRQ_FRAME_DONE		BIT(16)
#define WDMA_IRQ_ERRORS			(WDMA_IRQ_CONFIG_ERR | \
					 WDMA_IRQ_WRITE_SLAVE_ERR | \
					 WDMA_IRQ_DEADLOCK)
#define WDMA_IRQ_PENDING		(WDMA_IRQ_ERRORS | \
					 WDMA_IRQ_INST_OFF_DONE | \
					 WDMA_IRQ_FRAME_DONE)
/*
 * Each interrupt's mask sits fifteen bits below it. The ones not named here are
 * undocumented and fire all through a frame, so they always stay masked.
 */
#define WDMA_IRQ_MASK_ALL		GENMASK(13, 1)
#define WDMA_IRQ_MASK_UNUSED		(WDMA_IRQ_MASK_ALL & \
					 ~(WDMA_IRQ_PENDING >> 15))
#define WDMA_IRQ_ENABLE			BIT(0)
#define WDMA_OUT_CTRL_0			0x0008
#define WDMA_ALPHA(_v)			((_v) << 24)
#define WDMA_IC_MAX(_v)			((_v) << 16)
#define WDMA_FORMAT(_v)			((_v) << 8)
#define WDMA_DST_WIDTH			0x0010
#define WDMA_DST_HEIGHT			0x0014
#define WDMA_DST_OFFSET			0x0018
#define WDMA_IMG_SIZE			0x001c
#define WDMA_BASEADDR_P0		0x0040
#define WDMA_QOS_LUT_LOW		0x0130
#define WDMA_QOS_LUT_HIGH		0x0134
#define WDMA_DYNAMIC_GATING_EN		0x0140
#define WDMA_CONFIG_ERR_STATUS		0x0740

struct gs301_writeback {
	struct device *dev;
	struct drm_writeback_connector connector;
	struct exynos_drm_crtc *crtc;
	void __iomem *dma;
	void __iomem *dpp;
	int irq;
	bool enabled;
	/* a job is queued and the hardware has not finished it */
	atomic_t busy;
	struct timer_list timeout;
};

static struct gs301_writeback *
connector_to_gs301_wb(struct drm_connector *connector)
{
	return container_of(drm_connector_to_writeback(connector),
			    struct gs301_writeback, connector);
}

static struct gs301_writeback *encoder_to_gs301_wb(struct drm_encoder *encoder)
{
	return container_of(encoder, struct gs301_writeback, connector.encoder);
}

static const u32 gs301_wb_formats[] = {
	DRM_FORMAT_XRGB8888,	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ARGB8888,	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_ARGB2101010,	DRM_FORMAT_ABGR2101010,
};

/* Numbered as the fetch DMA does it: see struct gs301_dpp_format. */
static u32 gs301_wb_dma_format(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_ARGB8888:
		return 0;
	case DRM_FORMAT_ABGR8888:
		return 1;
	case DRM_FORMAT_XBGR8888:
		return 5;
	case DRM_FORMAT_ARGB2101010:
		return 16;
	case DRM_FORMAT_ABGR2101010:
		return 17;
	case DRM_FORMAT_XRGB8888:
	default:
		return 4;
	}
}

static int gs301_wb_get_modes(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;

	return drm_add_modes_noedid(connector, dev->mode_config.max_width,
				    dev->mode_config.max_height);
}

static void gs301_wb_finish(struct gs301_writeback *wb, int status)
{
	if (!atomic_xchg(&wb->busy, 0))
		return;

	wb->crtc->ops->writeback_done(wb->crtc);
	drm_writeback_signal_completion(&wb->connector, status);
}

/*
 * Jobs complete in the order they were queued, so one that the hardware lost
 * has to be given up, or it would take the next one's completion. Its frame is
 * at most one slow refresh away.
 */
#define GS301_WB_TIMEOUT_MS	200

static void gs301_wb_timeout(struct timer_list *t)
{
	struct gs301_writeback *wb = timer_container_of(wb, t, timeout);

	dev_warn_ratelimited(wb->dev, "frame was not written\n");
	gs301_wb_finish(wb, -ETIMEDOUT);
}

static void gs301_wb_atomic_commit(struct drm_connector *connector,
				  struct drm_atomic_commit *state)
{
	struct gs301_writeback *wb = connector_to_gs301_wb(connector);
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_framebuffer *fb = conn_state->writeback_job->fb;
	u32 size = ZP_SIZE(fb->width, fb->height);
	u32 fourcc = fb->format->format;
	unsigned int pipe_bpc;
	u32 dpp_format;

	if (!wb->enabled)
		return;

	/* The last job is done, or will be given up here. */
	if (timer_delete_sync(&wb->timeout))
		gs301_wb_finish(wb, -ETIMEDOUT);

	/* Takes effect with the frame this commit sends. */
	pipe_bpc = wb->crtc->ops->request_writeback(wb->crtc);

	writel(0, wb->dma + WDMA_DST_OFFSET);
	writel(fb->pitches[0] / fb->format->cpp[0], wb->dma + WDMA_DST_WIDTH);
	writel(fb->height, wb->dma + WDMA_DST_HEIGHT);
	writel(size, wb->dma + WDMA_IMG_SIZE);
	writel(exynos_drm_fb_dma_addr(fb, 0), wb->dma + WDMA_BASEADDR_P0);
	writel(WDMA_ALPHA(0xff) | WDMA_IC_MAX(0x40) |
	       WDMA_FORMAT(gs301_wb_dma_format(fourcc)),
	       wb->dma + WDMA_OUT_CTRL_0);

	writel(size, wb->dpp + ZP_IMG_SIZE);
	dpp_format = fourcc == DRM_FORMAT_ARGB2101010 ||
		     fourcc == DRM_FORMAT_ABGR2101010 ?
			ZP_IO_FORMAT_ARGB8101010 : ZP_IO_FORMAT_ARGB8888;
	writel(FIELD_PREP(ZP_IO_FORMAT_MASK, dpp_format) |
	       (pipe_bpc == 10 ? ZP_IO_TEN_BPC : 0) |
	       (fb->format->has_alpha ? ZP_IO_ALPHA_PER_PIXEL : 0),
	       wb->dpp + ZP_IO_CON);

	drm_writeback_queue_job(&wb->connector, conn_state);
	atomic_set(&wb->busy, 1);
	mod_timer(&wb->timeout, jiffies + msecs_to_jiffies(GS301_WB_TIMEOUT_MS));
}

static const struct drm_connector_helper_funcs gs301_wb_connector_helper_funcs = {
	.get_modes = gs301_wb_get_modes,
	.atomic_commit = gs301_wb_atomic_commit,
};

static const struct drm_connector_funcs gs301_wb_connector_funcs = {
	.atomic_create_state = drm_atomic_helper_connector_create_state,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static void gs301_wb_enable(struct drm_encoder *encoder,
			   struct drm_atomic_commit *state)
{
	struct gs301_writeback *wb = encoder_to_gs301_wb(encoder);

	if (pm_runtime_resume_and_get(wb->dev) < 0)
		return;

	writel(WDMA_IRQ_PENDING | WDMA_IRQ_MASK_UNUSED | WDMA_IRQ_ENABLE,
	       wb->dma + WDMA_IRQ);
	writel(0x44444444, wb->dma + WDMA_QOS_LUT_LOW);
	writel(0x44444444, wb->dma + WDMA_QOS_LUT_HIGH);
	writel(0, wb->dma + WDMA_DYNAMIC_GATING_EN);

	wb->enabled = true;
	enable_irq(wb->irq);
}

static void gs301_wb_disable(struct drm_encoder *encoder,
			    struct drm_atomic_commit *state)
{
	struct gs301_writeback *wb = encoder_to_gs301_wb(encoder);
	u32 val;

	if (!wb->enabled)
		return;

	disable_irq(wb->irq);
	wb->enabled = false;

	writel(WDMA_IRQ_PENDING | WDMA_IRQ_MASK_ALL, wb->dma + WDMA_IRQ);
	writel(WDMA_SRESET, wb->dma + WDMA_ENABLE);
	if (readl_poll_timeout(wb->dma + WDMA_ENABLE, val,
			       !(val & WDMA_SRESET), 10, 2000))
		dev_warn(wb->dev, "reset did not finish\n");

	/* The frame this was waiting for is not coming any more. */
	timer_delete_sync(&wb->timeout);
	gs301_wb_finish(wb, -ECANCELED);

	pm_runtime_put(wb->dev);
}

static int gs301_wb_atomic_check(struct drm_encoder *encoder,
				struct drm_crtc_state *crtc_state,
				struct drm_connector_state *conn_state)
{
	const struct drm_writeback_job *job = conn_state->writeback_job;
	const struct drm_framebuffer *fb;
	unsigned int i;

	if (!job || !job->fb)
		return 0;

	fb = job->fb;
	if (fb->width != crtc_state->mode.hdisplay ||
	    fb->height != crtc_state->mode.vdisplay ||
	    fb->modifier != DRM_FORMAT_MOD_LINEAR ||
	    fb->pitches[0] % fb->format->cpp[0])
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(gs301_wb_formats); i++)
		if (fb->format->format == gs301_wb_formats[i])
			return 0;

	return -EINVAL;
}

static const struct drm_encoder_helper_funcs gs301_wb_encoder_helper_funcs = {
	.atomic_enable = gs301_wb_enable,
	.atomic_disable = gs301_wb_disable,
	.atomic_check = gs301_wb_atomic_check,
};

static irqreturn_t gs301_wb_irq_handler(int irq, void *data)
{
	struct gs301_writeback *wb = data;
	u32 val = readl(wb->dma + WDMA_IRQ);
	u32 pending = val & WDMA_IRQ_PENDING;

	if (!pending)
		return IRQ_NONE;

	if (pending & WDMA_IRQ_ERRORS)
		dev_err_ratelimited(wb->dev, "error %#x (config %#x)\n", pending,
				    readl(wb->dma + WDMA_CONFIG_ERR_STATUS));

	writel(val, wb->dma + WDMA_IRQ);

	if (pending & WDMA_IRQ_ERRORS)
		gs301_wb_finish(wb, -EIO);
	else if (pending & WDMA_IRQ_FRAME_DONE)
		gs301_wb_finish(wb, 0);
	if (!atomic_read(&wb->busy))
		timer_delete(&wb->timeout);

	return IRQ_HANDLED;
}

static int gs301_wb_bind(struct device *dev, struct device *master, void *data)
{
	struct gs301_writeback *wb = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	struct drm_encoder *own = &wb->connector.encoder;
	struct drm_encoder *encoder;
	struct exynos_drm_crtc *crtc;
	int ret;

	crtc = exynos_drm_crtc_get_by_type(drm, EXYNOS_DISPLAY_TYPE_LCD);
	if (IS_ERR(crtc))
		return PTR_ERR(crtc);
	if (!crtc->ops->request_writeback)
		return -ENODEV;
	wb->crtc = crtc;

	drm_connector_helper_add(&wb->connector.base,
				 &gs301_wb_connector_helper_funcs);
	ret = drm_writeback_connector_init(drm, &wb->connector,
					   &gs301_wb_connector_funcs,
					   &gs301_wb_encoder_helper_funcs,
					   gs301_wb_formats,
					   ARRAY_SIZE(gs301_wb_formats),
					   drm_crtc_mask(&crtc->base));
	if (ret)
		return ret;

	/* The point is to run beside the panel, so let them share the CRTC. */
	own->possible_clones = drm_encoder_mask(own);
	drm_for_each_encoder(encoder, drm) {
		if (encoder->encoder_type != DRM_MODE_ENCODER_DSI ||
		    !(encoder->possible_crtcs & own->possible_crtcs))
			continue;
		encoder->possible_clones |= drm_encoder_mask(encoder) |
					    drm_encoder_mask(own);
		own->possible_clones |= drm_encoder_mask(encoder);
	}

	return 0;
}

static const struct component_ops gs301_wb_component_ops = {
	.bind = gs301_wb_bind,
};

static int gs301_wb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs301_writeback *wb;
	struct clk *aclk;
	int ret;

	wb = devm_kzalloc(dev, sizeof(*wb), GFP_KERNEL);
	if (!wb)
		return -ENOMEM;

	wb->dev = dev;
	timer_setup(&wb->timeout, gs301_wb_timeout, 0);
	platform_set_drvdata(pdev, wb);

	aclk = devm_clk_get_enabled(dev, "aclk");
	if (IS_ERR(aclk))
		return dev_err_probe(dev, PTR_ERR(aclk), "cannot get aclk\n");

	wb->dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(wb->dma))
		return PTR_ERR(wb->dma);

	wb->dpp = devm_platform_ioremap_resource_byname(pdev, "dpp");
	if (IS_ERR(wb->dpp))
		return PTR_ERR(wb->dpp);

	wb->irq = platform_get_irq(pdev, 0);
	if (wb->irq < 0)
		return wb->irq;

	ret = devm_request_irq(dev, wb->irq, gs301_wb_irq_handler,
			       IRQF_NO_AUTOEN, dev_name(dev), wb);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return component_add(dev, &gs301_wb_component_ops);
}

static void gs301_wb_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &gs301_wb_component_ops);
}

static const struct of_device_id gs301_wb_of_match[] = {
	{ .compatible = "google,gs301-writeback" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gs301_wb_of_match);

struct platform_driver gs301_writeback_driver = {
	.probe = gs301_wb_probe,
	.remove = gs301_wb_remove,
	.driver = {
		.name = "gs301-writeback",
		.of_match_table = gs301_wb_of_match,
	},
};
