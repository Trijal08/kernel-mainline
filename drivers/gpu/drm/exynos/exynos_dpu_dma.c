// SPDX-License-Identifier: GPL-2.0-only

#define pr_fmt(fmt) "exynos-dpu: " fmt

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>

#include "exynos_drm_fb.h"
#include <linux/pm_domain.h>

#include "exynos_dpu_dma.h"

#define DMA_SHD_OFFSET 0x0800

#define DPU_DMA_TEST_PATTERN0_3 0x0020
#define DPU_DMA_TEST_PATTERN0_2 0x0024
#define DPU_DMA_TEST_PATTERN0_1 0x0028
#define DPU_DMA_TEST_PATTERN0_0 0x002C
#define DPU_DMA_TEST_PATTERN1_3 0x0030
#define DPU_DMA_TEST_PATTERN1_2 0x0034
#define DPU_DMA_TEST_PATTERN1_1 0x0038
#define DPU_DMA_TEST_PATTERN1_0 0x003C
#define DPU_DMA_DEBUG_DATA 0x0104

/*
 * 1.1 - IDMA Register
 *
 * One 0x1000 window per channel from the start of the block, so channel n is
 * at n * 0x1000 -- channel 0 included, there is no common region in front of
 * it. (An older comment here carried the Exynos Auto v9 layout, where the
 * window names are shifted by one against the channel numbers; on this SoC the
 * channel number and the window index are the same thing, which the vendor's
 * own description agrees with: its layer 5 names 0x19905000.)
 */

#define IDMA_ENABLE 0x0000
#define IDMA_ASSIGNED_MO(_v) ((_v) << 24)
#define IDMA_ASSIGNED_MO_MASK (0xffU << 24)
#define IDMA_IRQ 0x0004
#define IDMA_AFBC_CONFLICT_IRQ BIT(25)
#define IDMA_VR_CONFLICT_IRQ BIT(24)
#define IDMA_AFBC_TIMEOUT_IRQ BIT(23)
#define IDMA_RECOVERY_START_IRQ BIT(22)
#define IDMA_CONFIG_ERROR BIT(21)
#define IDMA_LOCAL_HW_RESET_DONE BIT(20)
#define IDMA_READ_SLAVE_ERROR BIT(19)
#define IDMA_STATUS_DEADLOCK_IRQ BIT(17)
#define IDMA_STATUS_FRAMEDONE_IRQ BIT(16)
#define IDMA_ALL_IRQ_CLEAR (0x3FB << 16)

#define IDMA_ALL_IRQ                                                           \
	(IDMA_AFBC_CONFLICT_IRQ | IDMA_VR_CONFLICT_IRQ |                       \
	 IDMA_AFBC_TIMEOUT_IRQ | IDMA_RECOVERY_START_IRQ | IDMA_CONFIG_ERROR | \
	 IDMA_LOCAL_HW_RESET_DONE | IDMA_READ_SLAVE_ERROR |                    \
	 IDMA_STATUS_DEADLOCK_IRQ | IDMA_STATUS_FRAMEDONE_IRQ)

#define IDMA_AFBC_CONFLICT_MASK BIT(10)
#define IDMA_CONFIG_ERROR_MASK BIT(6)
#define IDMA_READ_SLAVE_ERROR_MASK BIT(4)
#define IDMA_IRQ_DEADLOCK_MASK BIT(2)
#define IDMA_IRQ_FRAMEDONE_MASK BIT(1)
#define IDMA_ALL_IRQ_MASK (0x3FB << 1)
#define IDMA_IRQ_ENABLE BIT(0)

#define IDMA_IN_CON 0x0008
#define IDMA_ALPHA(_v) ((_v) << 24)
#define IDMA_ALPHA_MASK (0xffU << 24)
#define IDMA_IC_MAX(_v) ((_v) << 16)
#define IDMA_IC_MAX_MASK (0xff << 16)
#define IDMA_IMG_FORMAT(_v) ((_v) << 8)
#define IDMA_IMG_FORMAT_MASK (0x3f << 8)
/*
 * DRM fourccs are little-endian (DRM_FORMAT_XRGB8888 = 0xXXRRGGBB stored as
 * bytes B,G,R,X), so the IDMA format that consumes those bytes in order is the
 * one Samsung names "BGRX8888" - not "XRGB8888". Confirmed on hardware: fmt 7
 * leaks the X byte into blue, fmt 4 renders correctly.
 */
#define IDMA_IMG_FORMAT_BGRA8888 (0)
#define IDMA_IMG_FORMAT_RGBA8888 (1)
#define IDMA_IMG_FORMAT_ABGR8888 (2)
#define IDMA_IMG_FORMAT_ARGB8888 (3)
#define IDMA_IMG_FORMAT_BGRX8888 (4)
#define IDMA_IMG_FORMAT_RGBX8888 (5)
#define IDMA_IMG_FORMAT_XBGR8888 (6)
#define IDMA_IMG_FORMAT_XRGB8888 (7)
#define IDMA_IMG_FORMAT_BGR565 (8)
#define IDMA_IMG_FORMAT_RGB565 (9)
#define IDMA_IMG_FORMAT_BGRA1010102 (16)
#define IDMA_IMG_FORMAT_RGBA1010102 (17)
#define IDMA_IMG_FORMAT_ABGR2101010 (18)
#define IDMA_IMG_FORMAT_ARGB2101010 (19)

#define IDMA_BLOCK_EN BIT(3)

#define IDMA_QOS_LUT_LOW 0x0130
#define IDMA_QOS_LUT_HIGH 0x0134
#define IDMA_DYNAMIC_GATING_EN 0x0140
#define IDMA_SRAM_CG_EN BIT(31)
#define IDMA_DG_EN_ALL (0x7fffffff << 0)

/*
 * gs301/gs401 (cal_9865) split the source geometry across four standalone
 * registers - SRC_WIDTH/SRC_HEIGHT are 24-bit width-only/height-only, offset
 * and img-size are separate. The older gs101-era layout packed height|width
 * into one register; using that map here left SRC_HEIGHT and IMG_SIZE at 0, so
 * the IDMA fetched an initial burst then never delivered a full frame (no
 * error, no frame-done - the DECON blender starved mid-frame).
 */
#define IDMA_SRC_WIDTH 0x0010
#define IDMA_SRC_WIDTH_F(_v) ((_v) << 0)
#define IDMA_SRC_WIDTH_MASK (0xFFFFFF << 0)

#define IDMA_SRC_HEIGHT 0x0014
#define IDMA_SRC_HEIGHT_F(_v) ((_v) << 0)
#define IDMA_SRC_HEIGHT_MASK (0xFFFFFF << 0)

#define IDMA_SRC_OFFSET 0x0018
#define IDMA_SRC_OFFSET_Y(_v) ((_v) << 16)
#define IDMA_SRC_OFFSET_Y_MASK (0xFFFF << 16)
#define IDMA_SRC_OFFSET_X(_v) ((_v) << 0)
#define IDMA_SRC_OFFSET_X_MASK (0xFFFF << 0)

#define IDMA_IMG_SIZE 0x001C
#define IDMA_IMG_HEIGHT(_v) ((_v) << 16)
#define IDMA_IMG_HEIGHT_MASK (0xFFFF << 16)
#define IDMA_IMG_WIDTH(_v) ((_v) << 0)
#define IDMA_IMG_WIDTH_MASK (0xFFFF << 0)

#define IDMA_BLOCK_OFFSET 0x0024
#define IDMA_BLK_OFFSET_Y(_v) ((_v) << 16)
#define IDMA_BLK_OFFSET_Y_MASK (0x1FFF << 16)
#define IDMA_BLK_OFFSET_X(_v) ((_v) << 0)
#define IDMA_BLK_OFFSET_X_MASK (0x1FFF << 0)

#define IDMA_BLOCK_SIZE 0x0028
#define IDMA_BLK_HEIGHT(_v) ((_v) << 16)
#define IDMA_BLK_HEIGHT_MASK (0x1FFF << 16)
#define IDMA_BLK_WIDTH(_v) ((_v) << 0)
#define IDMA_BLK_WIDTH_MASK (0x1FFF << 0)

#define IDMA_2BIT_STRIDE 0x0030
#define IDMA_CHROMA_2B_STRIDE(_v) ((_v) << 16)
#define IDMA_CHROMA_2B_STRIDE_MASK (0xFFFF << 16)
#define IDMA_LUMA_2B_STRIDE(_v) ((_v) << 0)
#define IDMA_LUMA_2B_STRIDE_MASK (0xFFFF << 0)

#define IDMA_IN_BASE_ADDR_Y 0x0040
#define IDMA_IN_BASE_ADDR_C 0x0044
#define IDMA_IN_BASE_ADDR_Y2 0x0048
#define IDMA_IN_BASE_ADDR_C2 0x004C

#define IDMA_IN_REQ_DEST 0x0068
#define IDMA_IN_REG_DEST_SEL(_v) ((_v) << 0)
#define IDMA_IN_REG_DEST_SEL_MASK (0x3 << 0)

#define IDMA_S_CFG_ERR_STATE 0x0870
/* gs301 moved the status and reports more causes in it */
#define GS301_IDMA_CFG_ERR_STATE 0x0740
#define IDMA_S_CFG_ERR_IMG_AFBC BIT(13)
#define IDMA_S_CFG_ERR_IMG_ROTATION BIT(12)
#define IDMA_S_CFG_ERR_IMG_FORMAT BIT(11)
#define IDMA_S_CFG_ERR_SRC_WIDTH BIT(10)
#define IDMA_S_CFG_ERR_CHROM_STRIDE BIT(9)
#define IDMA_S_CFG_ERR_BASE_ADDR_Y BIT(8)
#define IDMA_S_CFG_ERR_BASE_ADDR_C BIT(7)
#define IDMA_S_CFG_ERR_IMG_WIDTH_AFBC BIT(6)
#define IDMA_S_CFG_ERR_IMG_WIDTH BIT(5)
#define IDMA_S_CFG_ERR_IMG_HEIGHT_ROTATION BIT(4)
#define IDMA_S_CFG_ERR_IMG_HEIGHT BIT(3)
#define IDMA_S_CFG_ERR_BLOCKING BIT(2)
#define IDMA_S_CFG_ERR_SRC_OFFSET_X BIT(1)
#define IDMA_S_CFG_ERR_SRC_OFFSET_Y BIT(0)
#define IDMA_S_CFG_ERR_GET(_v) (((_v) >> 0) & 0x7FF)

/*
 * The channels are split between two DPUF blocks, seven each, and the second
 * block's registers are a separate region rather than a continuation of the
 * first: channel 0 to 6 sit at DPUF0 + channel * 0x1000, channel 7 to 13 at
 * DPUF1 + (channel - 7) * 0x1000. A device tree that describes only DPUF0
 * leaves @regs_hi NULL and simply has no channels above six.
 */
#define DPU_DMA_CH_PER_BLOCK	7

static inline void __iomem *dma_base(struct exynos_dpu_dma_context *ctx, u32 idx)
{
	if (idx < DPU_DMA_CH_PER_BLOCK)
		return ctx->regs + 0x1000 * idx;

	return ctx->regs_hi + 0x1000 * (idx - DPU_DMA_CH_PER_BLOCK);
}

static inline u32 dma_read(struct exynos_dpu_dma_context *ctx, u32 idx,
				u32 offset)
{
	return readl(dma_base(ctx, idx) + offset);
}

static inline u32 dma_read_mask(struct exynos_dpu_dma_context *ctx,
				u32 idx, u32 offset, u32 mask)
{
	u32 val = readl(dma_base(ctx, idx) + offset);

	return val & mask;
}

static inline void dma_write(struct exynos_dpu_dma_context *ctx, u32 idx,
			     u32 offset, u32 val)
{
	writel(val, dma_base(ctx, idx) + offset);
}

static inline void dma_write_mask(struct exynos_dpu_dma_context *ctx, u32 idx,
				  u32 offset, u32 val, u32 mask)
{
	u32 old = dma_read(ctx, idx, offset);

	val = (val & mask) | (old & ~mask);
	dma_write(ctx, idx, offset, val);
}

static void dma_reg_clear_irq(struct exynos_dpu_dma_context *ctx, u32 id,
			      u32 irq)
{
	dma_write_mask(ctx, id, IDMA_IRQ, ~0, irq);
}

static u32 idma_reg_get_irq_and_clear(struct exynos_dpu_dma_context *ctx,
				      u32 id)
{
	u32 val, cfg_err;

	val = dma_read_mask(ctx, id, IDMA_IRQ, IDMA_ALL_IRQ);
	if (!val)
		return 0;

	if (val & IDMA_AFBC_CONFLICT_IRQ)
		dev_err_ratelimited(ctx->dev, "ch%u: AFBC conflict\n", id);

	if (val & IDMA_VR_CONFLICT_IRQ)
		dev_err_ratelimited(ctx->dev, "ch%u: VR conflict\n", id);

	if (val & IDMA_RECOVERY_START_IRQ)
		dev_err_ratelimited(ctx->dev, "ch%u: recovery started\n", id);

	if (val & IDMA_CONFIG_ERROR) {
		cfg_err = dma_read(ctx, id, ctx->data->cfg_err_state);
		dev_err_ratelimited(ctx->dev, "ch%u: config error (%#x)\n",
				    id, cfg_err);
	}

	if (val & IDMA_LOCAL_HW_RESET_DONE)
		dev_err_ratelimited(ctx->dev, "ch%u: local hw reset done\n", id);

	if (val & IDMA_READ_SLAVE_ERROR)
		dev_err_ratelimited(ctx->dev, "ch%u: read slave error\n", id);

	if (val & IDMA_STATUS_DEADLOCK_IRQ)
		dev_err_ratelimited(ctx->dev, "ch%u: status deadlock\n", id);

	if (val & IDMA_STATUS_FRAMEDONE_IRQ)
		dev_dbg(ctx->dev, "ch%u: frame done\n", id);

	dma_reg_clear_irq(ctx, id, val);

	return val;
}

/* Per-channel IDMA bring-up, ported from the vendor dpp_reg_init() (cal_9865). */
static void dma_reg_init(struct exynos_dpu_dma_context *ctx, u32 id,
			 const unsigned long attr)
{
	/*
	 * Unmask + enable the error IRQs. Frame done stays masked: the DECON
	 * reports it once for the whole frame, and leaving it on here would
	 * cost an interrupt per plane per frame.
	 */
	dma_write_mask(ctx, id, IDMA_IRQ, IDMA_IRQ_FRAMEDONE_MASK,
		       IDMA_ALL_IRQ_MASK);
	dma_write_mask(ctx, id, IDMA_IRQ, ~0, IDMA_IRQ_ENABLE);

	/* QoS look-up tables */
	dma_write(ctx, id, IDMA_QOS_LUT_LOW, 0x44444444);
	dma_write(ctx, id, IDMA_QOS_LUT_HIGH, 0x44444444);

	/* leave SRAM + dynamic clock gating off for bring-up */
	dma_write_mask(ctx, id, IDMA_DYNAMIC_GATING_EN, 0,
		       IDMA_SRAM_CG_EN | IDMA_DG_EN_ALL);

	/* opaque frame alpha + internal-cache max */
	dma_write_mask(ctx, id, IDMA_IN_CON, IDMA_ALPHA(0xff), IDMA_ALPHA_MASK);
	dma_write_mask(ctx, id, IDMA_IN_CON, IDMA_IC_MAX(0x40),
		       IDMA_IC_MAX_MASK);

	/*
	 * Assigned max-outstanding. This is mandatory: with MO left at its
	 * reset value of 0 the IDMA issues no AXI read bursts, so the DECON
	 * blender never receives pixels and stalls mid-frame.
	 */
	dma_write_mask(ctx, id, IDMA_ENABLE, IDMA_ASSIGNED_MO(0x40),
		       IDMA_ASSIGNED_MO_MASK);
}

static irqreturn_t dma_irq_handler(int irq, void *priv)
{
	struct dpu_dma_channel *ch = priv;
	struct exynos_dpu_dma_context *ctx = ch->ctx;
	u32 val;

	/* The registers fault if their power domain is already off. */
	if (pm_runtime_get_if_active(ctx->dev) <= 0)
		return IRQ_NONE;

	val = idma_reg_get_irq_and_clear(ctx, ch->id);

	pm_runtime_put_autosuspend(ctx->dev);

	return val ? IRQ_HANDLED : IRQ_NONE;
}

/*
 * The IDMA format field names the component order the block reads out of
 * memory; a DRM fourcc names a little-endian packed word, so the matching
 * IDMA format is the byte-reversed fourcc (DRM_FORMAT_XRGB8888 -> bytes
 * B,G,R,X -> IDMA BGRX8888).  Hardcoding one format only worked because the
 * fbdev console happens to be XRGB8888; a compositor picking any other format
 * (ARGB8888, a 10-bit XRGB2101010, ...) was read with the wrong channel order
 * or bit depth, which shows as garbage on screen.
 */
static u32 idma_img_format(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_ARGB8888:	return IDMA_IMG_FORMAT_BGRA8888;
	case DRM_FORMAT_ABGR8888:	return IDMA_IMG_FORMAT_RGBA8888;
	case DRM_FORMAT_RGBA8888:	return IDMA_IMG_FORMAT_ABGR8888;
	case DRM_FORMAT_BGRA8888:	return IDMA_IMG_FORMAT_ARGB8888;
	case DRM_FORMAT_XRGB8888:	return IDMA_IMG_FORMAT_BGRX8888;
	case DRM_FORMAT_XBGR8888:	return IDMA_IMG_FORMAT_RGBX8888;
	case DRM_FORMAT_RGBX8888:	return IDMA_IMG_FORMAT_XBGR8888;
	case DRM_FORMAT_BGRX8888:	return IDMA_IMG_FORMAT_XRGB8888;
	case DRM_FORMAT_RGB565:		return IDMA_IMG_FORMAT_BGR565;
	case DRM_FORMAT_BGR565:		return IDMA_IMG_FORMAT_RGB565;
	case DRM_FORMAT_ARGB2101010:	return IDMA_IMG_FORMAT_BGRA1010102;
	case DRM_FORMAT_ABGR2101010:	return IDMA_IMG_FORMAT_RGBA1010102;
	case DRM_FORMAT_RGBA1010102:	return IDMA_IMG_FORMAT_ABGR2101010;
	case DRM_FORMAT_BGRA1010102:	return IDMA_IMG_FORMAT_ARGB2101010;
	default:			return IDMA_IMG_FORMAT_BGRX8888;
	}
}

/* @idma is the physical channel: GF0 is 5, GF1 is 6 (block at idma * 0x1000). */
int dpu_dma_update(struct exynos_dpu_dma_context *ctx, unsigned int idma,
		   struct exynos_drm_plane_state *state)
{
	struct drm_framebuffer *fb = state->base.fb;
	dma_addr_t addr = exynos_drm_fb_dma_addr(fb, 0);

	dma_reg_init(ctx, idma, 0);
	dma_write(ctx, idma, IDMA_IN_BASE_ADDR_Y, addr);
	/* full source buffer: width from the pitch, height from the fb */
	dma_write(ctx, idma, IDMA_SRC_WIDTH,
		  IDMA_SRC_WIDTH_F(fb->pitches[0] / fb->format->cpp[0]));
	dma_write(ctx, idma, IDMA_SRC_HEIGHT,
		  IDMA_SRC_HEIGHT_F(fb->height));
	dma_write(ctx, idma, IDMA_SRC_OFFSET,
		  IDMA_SRC_OFFSET_Y(state->src.y) |
			  IDMA_SRC_OFFSET_X(state->src.x));
	/* fetched region delivered to the blender */
	dma_write(ctx, idma, IDMA_IMG_SIZE,
		  IDMA_IMG_HEIGHT(state->src.h) | IDMA_IMG_WIDTH(state->src.w));

	dma_write_mask(ctx, idma, IDMA_IN_CON,
		       IDMA_IMG_FORMAT(idma_img_format(fb->format->format)),
		       IDMA_IMG_FORMAT_MASK);

	return 0;
}

/*
 * gs301 keeps the Exynos Auto v9 register offsets used above, but not what the
 * low bits of IN_CON mean.
 */
#define GS301_IDMA_MIRROR_V		BIT(4)
#define GS301_IDMA_MIRROR_H		BIT(5)
#define GS301_IDMA_TURN			BIT(6)
#define GS301_IDMA_AFBC_EN		BIT(3)
#define GS301_IDMA_MODE_MASK		GENMASK(6, 0)

#define GS301_IDMA_AFBC_PARAM		0x0070
#define GS301_IDMA_AFBC_BLK_16X16	0

#define GS301_IDMA_RECOVERY_CTRL		0x0080
#define GS301_IDMA_RECOVERY_NUM_MAX	GENMASK(31, 1)
#define GS301_IDMA_RECOVERY_EN		BIT(0)

void dpu_dma_configure(struct exynos_dpu_dma_context *ctx, unsigned int ch,
		       const struct dpu_dma_config *cfg)
{
	u32 mode = 0;

	dma_reg_init(ctx, ch, 0);

	dma_write(ctx, ch, IDMA_IN_BASE_ADDR_Y, cfg->addr[0]);
	dma_write(ctx, ch, IDMA_IN_BASE_ADDR_C, cfg->addr[1]);
	dma_write(ctx, ch, IDMA_SRC_WIDTH, IDMA_SRC_WIDTH_F(cfg->fb_w));
	dma_write(ctx, ch, IDMA_SRC_HEIGHT, IDMA_SRC_HEIGHT_F(cfg->fb_h));
	dma_write(ctx, ch, IDMA_SRC_OFFSET, IDMA_SRC_OFFSET_Y(cfg->src_y) |
					    IDMA_SRC_OFFSET_X(cfg->src_x));
	dma_write(ctx, ch, IDMA_IMG_SIZE, IDMA_IMG_HEIGHT(cfg->src_h) |
					  IDMA_IMG_WIDTH(cfg->src_w));

	if (cfg->mirror_h)
		mode |= GS301_IDMA_MIRROR_H;
	if (cfg->mirror_v)
		mode |= GS301_IDMA_MIRROR_V;
	if (cfg->turn)
		mode |= GS301_IDMA_TURN;
	if (cfg->afbc)
		mode |= GS301_IDMA_AFBC_EN;

	dma_write_mask(ctx, ch, IDMA_IN_CON,
		       IDMA_IMG_FORMAT(cfg->format) | mode,
		       IDMA_IMG_FORMAT_MASK | GS301_IDMA_MODE_MASK);
	dma_write(ctx, ch, GS301_IDMA_AFBC_PARAM, GS301_IDMA_AFBC_BLK_16X16);
	dma_write(ctx, ch, GS301_IDMA_RECOVERY_CTRL,
		  GS301_IDMA_RECOVERY_NUM_MAX |
		  (cfg->afbc ? GS301_IDMA_RECOVERY_EN : 0));
}

static int dma_bind(struct device *dev, struct device *master, void *data)
{
	struct exynos_dpu_dma_context *ctx = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	struct exynos_drm_private *priv = drm_dev->dev_private;

	/* the CRTC reaches the DMA context through priv->dma_dev */
	priv->dma_dev = dev;

	return exynos_drm_register_dma(drm_dev, dev, &ctx->dma_priv);
};

static const struct component_ops dma_component_ops = {
	.bind = dma_bind,
};

/* DECON GLOBAL_CON, see regs-decon-gs301.h. */
#define QUIESCE_GLOBAL_CON	0x0020
#define QUIESCE_DECON_EN_F	BIT(0)
#define QUIESCE_DECON_EN	BIT(1)
#define QUIESCE_RUN_STATUS	BIT(4)
#define QUIESCE_IDLE_STATUS	BIT(5)
#define QUIESCE_SRESET		BIT(28)

static bool quiesce_boot_decon = true;
module_param(quiesce_boot_decon, bool, 0444);
MODULE_PARM_DESC(quiesce_boot_decon,
		 "stop the bootloader's DECON before powering the DPU SysMMU");

static const struct of_device_id quiesce_decon_match[] = {
	{ .compatible = "samsung,exynos910-decon" },
	{ .compatible = "google,gs301-decon" },
	{ /* sentinel */ }
};

/*
 * Stop one DECON fetching. Mapped straight from its DT node rather than
 * through the DECON driver, which probes later and does not own the hardware
 * until it binds.
 */
static void dpu_dma_quiesce_decon(struct device_node *np)
{
	void __iomem *main;
	int idx, ret;
	u32 val;

	idx = of_property_match_string(np, "reg-names", "main");
	main = of_iomap(np, idx < 0 ? 0 : idx);
	if (!main) {
		pr_warn("quiesce: cannot map %pOFn\n", np);
		return;
	}

	val = readl(main + QUIESCE_GLOBAL_CON);
	if (!(val & QUIESCE_RUN_STATUS)) {
		pr_debug("quiesce: %pOFn already idle (%#x)\n", np, val);
		goto out;
	}

	/*
	 * DECON_EN_F is the per-frame off: it retires at the next frame
	 * boundary, and in command mode that boundary needs a TE trigger the
	 * self-refreshing DDIC is not sending. Clearing it alone leaves
	 * GLOBAL_CON at 0x132 -- DECON_EN still set, RUN_STATUS still set --
	 * which is what let the fetch run into the SysMMU enable.
	 */
	writel(val & ~(QUIESCE_DECON_EN_F | QUIESCE_DECON_EN),
	       main + QUIESCE_GLOBAL_CON);

	ret = readl_poll_timeout(main + QUIESCE_GLOBAL_CON, val,
				 !(val & QUIESCE_RUN_STATUS), 100, 100000);
	if (!ret) {
		pr_info("quiesce: %pOFn stopped (%#x)\n", np, val);
		goto out;
	}

	pr_warn("quiesce: %pOFn still running (%#x), SRESET\n", np, val);

	/*
	 * Only SRESET between frames. Resetting mid-frame -- IDLE_STATUS clear,
	 * GLOBAL_CON 0x110 -- jams the DSIM: every DCS command to the DDIC then
	 * times out (62 of them) and the panel stays dark. 0x130, idle, is the
	 * state that hands over cleanly. Measured over six boots, the bit
	 * predicted the outcome exactly.
	 */
	ret = readl_poll_timeout(main + QUIESCE_GLOBAL_CON, val,
				 val & QUIESCE_IDLE_STATUS, 100, 100000);
	if (ret)
		pr_warn("quiesce: %pOFn never idle (%#x), SRESET anyway\n",
			np, val);

	writel(val | QUIESCE_SRESET, main + QUIESCE_GLOBAL_CON);
	ret = readl_poll_timeout(main + QUIESCE_GLOBAL_CON, val,
				 !(val & (QUIESCE_SRESET | QUIESCE_RUN_STATUS)),
				 100, 100000);
	if (ret)
		pr_warn("quiesce: %pOFn SRESET did not settle (%#x)\n", np, val);
	else
		pr_info("quiesce: %pOFn reset (%#x)\n", np, val);
out:
	iounmap(main);
}

/*
 * The bootloader hands the panel over with a DECON still fetching, and
 * enabling SysMMU translation under a live DMA master resets the SoC. Stop
 * every DECON the bootloader may have left running.
 *
 * Called from exynos_drm_init(), NOT from dpu_dma_probe(): the "iommus" link
 * makes the SysMMU a supplier of this device, so really_probe() runs
 * pm_runtime_get_suppliers() -- and with it __sysmmu_enable() -- before .probe
 * is entered. Quiescing inside the probe is 100ms too late, which is exactly
 * what the first version of this patch did.
 */
void dpu_dma_quiesce_boot_decon(void)
{
	struct device_node *np;

	if (!quiesce_boot_decon)
		return;

	for_each_matching_node(np, quiesce_decon_match)
		if (of_device_is_available(np))
			dpu_dma_quiesce_decon(np);
}

static int dpu_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_dpu_dma_context *ctx;
	unsigned int i;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->data = of_device_get_match_data(dev);

	platform_set_drvdata(pdev, ctx);

	/*
	 * Take the framebuffer pool if one is described.  Dumb buffers are
	 * allocated physically contiguous, so each one needs a single run the
	 * size of a screen; drawn from the global CMA they compete with every
	 * other contiguous allocator on the SoC and eventually cannot be
	 * assembled at all -- not for want of free pages, but because the ones
	 * that are free cannot be migrated together.  A pool of our own is not
	 * shared with those allocators, so the run is always there.
	 *
	 * Not fatal: without it allocations simply come from global CMA as
	 * before.  of_dma_configure() only wires up restricted-dma-pool
	 * automatically, so a shared-dma-pool has to be claimed here.
	 */
	ret = of_reserved_mem_device_init_by_idx(dev, dev->of_node, 0);
	if (ret && ret != -ENODEV)
		dev_warn(dev, "no framebuffer pool (%d); using global CMA\n", ret);

	ctx->aclk = devm_clk_get_enabled(dev, "aclk");
	if (IS_ERR(ctx->aclk))
		return dev_err_probe(dev, PTR_ERR(ctx->aclk),
				     "cannot get aclk\n");

	/* Map before the handler is installed: it reads ctx->regs. */
	ctx->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ctx->regs))
		return PTR_ERR(ctx->regs);

	if (platform_get_resource(pdev, IORESOURCE_MEM, 1)) {
		ctx->regs_hi = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(ctx->regs_hi))
			return PTR_ERR(ctx->regs_hi);

		/*
		 * The second block's registers are in a power domain of their
		 * own, so both have to follow this device. The driver core
		 * attaches a power domain by itself only when the device names
		 * exactly one, so with two named here nothing is attached
		 * until this is called.
		 */
		ret = devm_pm_domain_attach_list(dev, NULL, &ctx->pd_list);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "cannot attach the power domains\n");
	}

	/*
	 * No reference is taken here. The SysMMU is a supplier of this device,
	 * so a resume pulls it up with us -- and holding one from probe pinned
	 * pd-dpuf0, and through it pd-dpub, for the lifetime of the driver. The
	 * CRTC takes the reference across its enable window instead.
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* After runtime PM is up: the handler uses it to test for power. */
	for (i = 0; i < ctx->data->num_irqs; i++) {
		struct dpu_dma_channel *ch = &ctx->channels[i];
		int irq = platform_get_irq(pdev, i);

		if (irq < 0)
			return irq;

		ch->ctx = ctx;
		ch->id = ctx->data->first_irq_channel + i;

		ret = devm_request_irq(dev, irq, dma_irq_handler, 0,
				       dev_name(dev), ch);
		if (ret)
			return ret;
	}

	return component_add(dev, &dma_component_ops);
}

static const struct dpu_dma_data exynosauto_dpu_dma = {
	.cfg_err_state = IDMA_S_CFG_ERR_STATE,
	.first_irq_channel = 5,
	.num_irqs = 1,
};

static const struct dpu_dma_data gs301_dpu_dma = {
	.cfg_err_state = GS301_IDMA_CFG_ERR_STATE,
	.first_irq_channel = 0,
	.num_irqs = DPU_DMA_MAX_CHANNELS,
};

static const struct of_device_id dpu_dma_of_match[] = {
	{ .compatible = "google,gs301-dpu-dma", .data = &gs301_dpu_dma },
	{ .compatible = "samsung,exynosauto-dpu-dma", .data = &exynosauto_dpu_dma },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dpu_dma_of_match);

struct platform_driver dpu_dma_driver = {
	.probe = dpu_dma_probe,
	.driver = {
		.name = "exynos-dpu-dma",
		.of_match_table = dpu_dma_of_match,
	},
};
