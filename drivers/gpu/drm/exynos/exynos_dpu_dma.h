/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _EXYNOSAUTO_DPU_DMA_H_
#define _EXYNOSAUTO_DPU_DMA_H_

#include <linux/pm_domain.h>

#include "exynos_drm_drv.h"

#define DPU_DMA_MAX_CHANNELS	14

struct exynos_dpu_dma_context;

struct dpu_dma_data {
	u32 cfg_err_state;
	unsigned int first_irq_channel;
	unsigned int num_irqs;
};

/* What an interrupt needs to find its channel's registers. */
struct dpu_dma_channel {
	struct exynos_dpu_dma_context *ctx;
	unsigned int id;
};

struct exynos_dpu_dma_context {
	struct device *dev;
	const struct dpu_dma_data *data;
	struct dpu_dma_channel channels[DPU_DMA_MAX_CHANNELS];
	struct clk *aclk;
	void __iomem *regs;
	void __iomem *regs_hi;
	struct dev_pm_domain_list *pd_list;
	void *dma_priv;
};

int dpu_dma_update(struct exynos_dpu_dma_context *ctx, unsigned int idma,
		   struct exynos_drm_plane_state *state);

#endif
