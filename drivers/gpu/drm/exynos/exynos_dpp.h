/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Samsung Exynos DRM display pre-processor (DPP)
 *
 * Copyright (C) 2018 Samsung Electronics Co.Ltd
 */

#ifndef _EXYNOS_DRM_DPP_H_
#define _EXYNOS_DRM_DPP_H_

#include <linux/clk.h>
#include "exynos_drm_drv.h"

struct exynos_dpp_context;
struct exynos_dpu_dma_context;
struct platform_device;

enum exynos_dpp_signal_type {
	EXYNOS_DPP_SIGNAL_PANEL,	/* whatever the panel takes */
	EXYNOS_DPP_SIGNAL_BT2020,	/* BT.2020 with a gamma of 2.2 */
	EXYNOS_DPP_SIGNAL_PQ,		/* BT.2020 with PQ */
};

#define EXYNOS_DPP_GAMUT_FRAC	24

/* What userspace sends, and what it takes to show that on the panel. */
struct exynos_dpp_signal {
	enum exynos_dpp_signal_type type;
	unsigned int peak;	/* how bright the panel gets, in nits */
	s64 gain;		/* of that for 1.0 if not PQ, in fixed point */
	s64 gamut[9];		/* BT.2020 to the panel, in fixed point */
};

/* at most, for the channels of a DECON */
#define EXYNOS_DPP_PORTS	2

/* What every channel feeding a DECON has to agree on. */
struct exynos_dpp_pipe {
	unsigned int bpc;
	struct exynos_dpp_signal signal;
};

/* What a DPP that needs more than its format and size set provides. */
struct exynos_dpp_ops {
	int (*init)(struct exynos_dpp_context *dpp,
		    struct platform_device *pdev);
	void (*init_plane)(struct exynos_dpp_context *dpp,
			   struct exynos_drm_plane_config *config);
	/* whether the plane can be shown with such a signal */
	int (*check_signal)(const struct drm_plane_state *state,
			    const struct exynos_dpp_signal *signal);
	/* programs the channel's DMA too */
	void (*update)(struct exynos_dpp_context *dpp,
		       struct exynos_dpu_dma_context *dma,
		       const struct exynos_drm_plane_state *state,
		       const struct exynos_dpp_pipe *pipe);
};

extern const struct exynos_dpp_ops zuma_dpp_ops;

struct drm_property_blob;

bool zuma_hdr_signal_lut(const struct drm_property_blob *blob,
			 struct exynos_dpp_signal *signal);
int zuma_hdr_init_plane(struct drm_plane *plane, bool ycbcr);
int zuma_hdr_check(const struct drm_plane_state *state,
		   struct drm_atomic_commit *commit,
		   const struct exynos_dpp_signal *signal);
bool zuma_hdr_ycbcr(const struct drm_plane_state *state,
		    struct drm_atomic_commit *commit,
		    enum drm_color_encoding *encoding,
		    enum drm_color_range *range);
void zuma_hdr_update(struct exynos_dpp_context *dpp,
		     const struct drm_plane_state *state,
		     const struct exynos_dpp_signal *signal);

struct exynos_dpp_context {
	struct device *dev;
	const struct exynos_dpp_ops *ops;
	void __iomem *regs;
	void __iomem *scl_coef;
	void __iomem *sramc;
	void __iomem *hdr_comm;
	void __iomem *hdr;

	u32 type;
	/* to memory, shared with other channels */
	unsigned int port;
	struct clk *aclk;
};

#endif
