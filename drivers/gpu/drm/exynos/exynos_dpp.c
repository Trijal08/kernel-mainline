// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <drm/drm_atomic.h>
#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_vblank.h>
#include <drm/exynos_drm.h>

#include "exynos_dpp.h"
#include "exynos_drm_fb.h"

static const struct of_device_id dpp_of_match[] = {
	{ .compatible = "google,gs301-dpp", .data = &gs301_dpp_ops },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dpp_of_match);

/* Nothing to do: each DECON picks its own DPP out of DT. */
static int dpp_bind(struct device *dev, struct device *master, void *data)
{
	return 0;
}

static const struct component_ops dpp_component_ops = {
	.bind = dpp_bind,
};

static int dpp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_dpp_context *dpp;
	int ret;

	dpp = devm_kzalloc(dev, sizeof(*dpp), GFP_KERNEL);
	if (!dpp)
		return -ENOMEM;

	dpp->dev = dev;
	dpp->ops = of_device_get_match_data(dev);

	/*
	 * Physical DPU channel this DPP/IDMA drives, and the one number the
	 * whole fetch path is indexed by: the DECON's WIN_CHMAP, the DPP block
	 * (0x19930000 + ch * 0x1000) and the IDMA block (0x19900000 + ch *
	 * 0x1000). GF0 is 5, GF1 is 6. Get it wrong and the DECON blender reads
	 * an unfed channel and stalls mid-frame waiting for pixels.
	 */
	if (of_property_read_u32(dev->of_node, "dpp,id", &dpp->type))
		dpp->type = 5;

	dpp->aclk = devm_clk_get_enabled(dpp->dev, "aclk");
	if (IS_ERR(dpp->aclk))
		return dev_err_probe(dev, PTR_ERR(dpp->aclk),
				     "cannot get aclk\n");

	dpp->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dpp->regs))
		return PTR_ERR(dpp->regs);

	ret = dpp->ops->init(dpp, pdev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot map registers\n");

	platform_set_drvdata(pdev, dpp);

	/* Taken around the register writes of an update. */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return component_add(dev, &dpp_component_ops);
}

struct platform_driver dpp_driver = {
	.probe = dpp_probe,
	.driver = {
		.name = "exynos-dpp",
		.of_match_table = dpp_of_match,
	},
};
