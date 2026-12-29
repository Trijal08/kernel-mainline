// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GXP: the DSP of Google Tensor SoCs
 *
 * Three DSP cores and an MCU that runs them. The MCU's firmware takes
 * commands from the host over mailboxes; it runs while the accel device is
 * open.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/soc/samsung/exynos-gsa.h>
#include <drm/drm_accel.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/gxp_accel.h>

#include "gxp.h"
#include "gxp_regs.h"

#define GXP_AUTOSUSPEND_MS		1000

static int gxp_open(struct drm_device *drm, struct drm_file *file)
{
	struct gxp_dev *gxp = to_gxp_dev(drm);
	struct gxp_file *gf;
	int ret;

	gf = kzalloc_obj(*gf);
	if (!gf)
		return -ENOMEM;
	gf->gxp = gxp;

	ret = ida_alloc_range(&gxp->pasids, 1, GXP_MAX_CLIENTS, GFP_KERNEL);
	if (ret < 0) {
		/* Out of PASIDs is out of clients */
		ret = ret == -ENOSPC ? -EBUSY : ret;
		goto err_free;
	}
	gf->vm.pasid = ret;
	ret = gcip_vm_init(&gf->vm, gxp->dev, GXP_VA_START, GXP_VA_END);
	if (ret)
		goto err_pasid;

	/* The MCU runs while it has clients */
	ret = pm_runtime_resume_and_get(drm->dev);
	if (ret)
		goto err_vm;
	ret = gxp_client_open(gf);
	if (ret)
		goto err_put;
	file->driver_priv = gf;

	return 0;

err_put:
	pm_runtime_put_autosuspend(drm->dev);
err_vm:
	gcip_vm_fini(&gf->vm, gxp->dev);
err_pasid:
	ida_free(&gxp->pasids, gf->vm.pasid);
err_free:
	kfree(gf);
	return ret;
}

static void gxp_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct gxp_file *gf = file->driver_priv;
	struct gxp_dev *gxp = gf->gxp;

	gxp_client_close(gf);
	gcip_vm_fini(&gf->vm, gxp->dev);
	ida_free(&gxp->pasids, gf->vm.pasid);
	kfree(gf);
	pm_runtime_put_autosuspend(drm->dev);
}

static const struct drm_ioctl_desc gxp_ioctls[] = {
#define GXP_IOCTL(n, func) \
	DRM_IOCTL_DEF_DRV(GXP_##n, gxp_ioctl_##func, 0)
	GXP_IOCTL(CREATE_BO, create_bo),
	GXP_IOCTL(BO_INFO, bo_info),
	GXP_IOCTL(SET_PROPERTIES, set_properties),
	GXP_IOCTL(SUBMIT, submit),
	GXP_IOCTL(WAIT, wait),
#undef GXP_IOCTL
};

DEFINE_DRM_ACCEL_FOPS(gxp_fops);

static const struct drm_driver gxp_drm_driver = {
	.driver_features = DRIVER_COMPUTE_ACCEL | DRIVER_GEM,
	.open = gxp_open,
	.postclose = gxp_postclose,
	.gem_create_object = gxp_gem_create_object,
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	.ioctls = gxp_ioctls,
	.num_ioctls = ARRAY_SIZE(gxp_ioctls),
	.fops = &gxp_fops,
	.name = "gxp",
	.desc = "Google GXP DSP",
	.major = 1,
};

static ssize_t firmware_version_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	struct gxp_dev *gxp = dev_get_drvdata(dev);

	if (!gxp->fw_loaded)
		return -ENODATA;
	return sysfs_emit(buf, "%u.%u.%u.%u\n", gxp->fw_version[0], gxp->fw_version[1],
			  gxp->fw_version[2], gxp->fw_version[3]);
}
static DEVICE_ATTR_RO(firmware_version);

static ssize_t firmware_changelist_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	struct gxp_dev *gxp = dev_get_drvdata(dev);

	if (!gxp->fw_info.flavor)
		return -ENODATA;
	return sysfs_emit(buf, "%u\n", gxp->fw_info.changelist);
}
static DEVICE_ATTR_RO(firmware_changelist);

static ssize_t firmware_running_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	struct gxp_dev *gxp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", gxp->fw_running);
}
static DEVICE_ATTR_RO(firmware_running);

static struct attribute *gxp_attrs[] = {
	&dev_attr_firmware_version.attr,
	&dev_attr_firmware_changelist.attr,
	&dev_attr_firmware_running.attr,
	NULL
};
ATTRIBUTE_GROUPS(gxp);

static int gxp_runtime_resume(struct device *dev)
{
	return gxp_fw_start(dev_get_drvdata(dev));
}

static int gxp_runtime_suspend(struct device *dev)
{
	gxp_fw_stop(dev_get_drvdata(dev));
	return 0;
}

static int gxp_get_gsa(struct gxp_dev *gxp)
{
	struct device_node *np;
	struct platform_device *pdev;

	np = of_parse_phandle(gxp->dev->of_node, "google,gsa", 0);
	if (!np)
		return dev_err_probe(gxp->dev, -EINVAL, "no GSA\n");
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	if (!dev_get_drvdata(&pdev->dev)) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}
	/* The GSA must stay bound while the DSP runs the images it started */
	if (!device_link_add(gxp->dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&pdev->dev);
		return -EINVAL;
	}
	gxp->gsa = &pdev->dev;

	return 0;
}

static void gxp_put_gsa(void *data)
{
	struct gxp_dev *gxp = data;

	gxp_fw_unload(gxp);
	put_device(gxp->gsa);
}

/* A reserved-memory region, mapped for the host */
static void *gxp_map_region(struct gxp_dev *gxp, const char *name, phys_addr_t *phys,
			    size_t *size)
{
	struct resource res;
	int ret;

	ret = of_reserved_mem_region_to_resource_byname(gxp->dev->of_node, name, &res);
	if (ret)
		return ERR_PTR(dev_err_probe(gxp->dev, ret, "no %s carveout\n", name));
	*phys = res.start;
	*size = resource_size(&res);
	return devm_memremap(gxp->dev, res.start, *size, MEMREMAP_WC);
}

static void __iomem *gxp_ioremap(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	/* The power domain maps the clock controller too */
	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

static void gxp_ida_destroy(void *data)
{
	ida_destroy(data);
}

static int gxp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gxp_dev *gxp;
	int i, irq, ret;

	gxp = devm_drm_dev_alloc(dev, &gxp_drm_driver, struct gxp_dev, drm);
	if (IS_ERR(gxp))
		return PTR_ERR(gxp);
	gxp->dev = dev;
	gxp->variant = device_get_match_data(dev);
	platform_set_drvdata(pdev, gxp);
	spin_lock_init(&gxp->cmd_lock);
	init_completion(&gxp->resp_done);
	ret = devm_mutex_init(dev, &gxp->wait_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &gxp->clients_lock);
	if (ret)
		return ret;
	spin_lock_init(&gxp->job_lock);
	init_waitqueue_head(&gxp->job_wq);
	ida_init(&gxp->pasids);
	ret = devm_add_action_or_reset(dev, gxp_ida_destroy, &gxp->pasids);
	if (ret)
		return ret;
	ida_init(&gxp->slices);
	ret = devm_add_action_or_reset(dev, gxp_ida_destroy, &gxp->slices);
	if (ret)
		return ret;

	gxp->aur = devm_platform_ioremap_resource_byname(pdev, "aur");
	if (IS_ERR(gxp->aur))
		return PTR_ERR(gxp->aur);
	gxp->kci.regs = devm_platform_ioremap_resource_byname(pdev, "kci");
	if (IS_ERR(gxp->kci.regs))
		return PTR_ERR(gxp->kci.regs);
	gxp->uci.regs = devm_platform_ioremap_resource_byname(pdev, "uci");
	if (IS_ERR(gxp->uci.regs))
		return PTR_ERR(gxp->uci.regs);
	gxp->cmu = gxp_ioremap(pdev, "cmu");
	if (IS_ERR(gxp->cmu))
		return PTR_ERR(gxp->cmu);
	for (i = 0; i < ARRAY_SIZE(gxp->ssmt); i++) {
		char name[8];

		snprintf(name, sizeof(name), "ssmt%d", i);
		gxp->ssmt[i] = devm_platform_ioremap_resource_byname(pdev, name);
		if (IS_ERR(gxp->ssmt[i]))
			return PTR_ERR(gxp->ssmt[i]);
	}
	gxp->sysreg = syscon_regmap_lookup_by_phandle_args(dev->of_node, "samsung,sysreg",
							   1, &gxp->shareability);
	if (IS_ERR(gxp->sysreg))
		return dev_err_probe(dev, PTR_ERR(gxp->sysreg), "no SYSREG\n");
	gxp->clk = devm_clk_get_enabled(dev, "aur");
	if (IS_ERR(gxp->clk))
		return dev_err_probe(dev, PTR_ERR(gxp->clk), "no clock\n");
	ret = gcip_bus_init(dev, &gxp->bus);
	if (ret)
		return dev_err_probe(dev, ret, "no bus to vote on\n");

	gxp->mcu = gxp_map_region(gxp, "mcu", &gxp->mcu_phys, &gxp->mcu_size);
	if (IS_ERR(gxp->mcu))
		return PTR_ERR(gxp->mcu);
	if (gxp->mcu_size < GXP_MCU_SIZE)
		return dev_err_probe(dev, -EINVAL, "MCU carveout too small\n");
	gxp->cores = gxp_map_region(gxp, "cores", &gxp->cores_phys, &gxp->cores_size);
	if (IS_ERR(gxp->cores))
		return PTR_ERR(gxp->cores);

	/* Where the mailboxes' queues are */
	gxp->kci.desc = GXP_MCU_KCI_DESC;
	gxp->kci.cmd = GXP_MCU_KCI_CMD;
	gxp->kci.resp = GXP_MCU_KCI_RESP;
	gxp->uci.desc = GXP_MCU_UCI_DESC;
	gxp->uci.cmd = GXP_MCU_UCI_CMD;
	gxp->uci.resp = GXP_MCU_UCI_RESP;

	ret = gxp_get_gsa(gxp);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, gxp_put_gsa, gxp);
	if (ret)
		return ret;
	gxp->hwmgr = devm_gsa_hwmgr_get(dev, GSA_HWMGR_DSP);
	if (IS_ERR(gxp->hwmgr))
		return PTR_ERR(gxp->hwmgr);

	irq = platform_get_irq_byname(pdev, "kci");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, gxp_kci_irq, IRQF_ONESHOT,
					dev_name(dev), gxp);
	if (ret)
		return ret;
	irq = platform_get_irq_byname(pdev, "uci");
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, gxp_uci_irq, 0, dev_name(dev), gxp);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, GXP_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return drm_dev_register(&gxp->drm, 0);
}

static void gxp_remove(struct platform_device *pdev)
{
	struct gxp_dev *gxp = platform_get_drvdata(pdev);

	drm_dev_unplug(&gxp->drm);
	/* A client may still have the MCU running; unbinding powers it off */
	if (gxp->powered)
		gxp_fw_stop(gxp);
}

/* Fixes to the LPM microcode of the GS301 DSP, as Google's driver applies them */
static const struct gxp_lpm_patch gs301_lpm_patch[] = {
	{ GXP_LPM_IMEM(116), 0x11090011 }, { GXP_LPM_IMEM(117), 0x10080011 },
	{ GXP_LPM_IMEM(122), 0x007b5302 }, { GXP_LPM_IMEM(125), 0x007e5003 },
	{ GXP_LPM_IMEM(127), 0x00805002 }, { GXP_LPM_IMEM(128), 0x11070011 },
	{ GXP_LPM_IMEM(130), 0x0011110e }, { GXP_LPM_IMEM(132), 0x100e0011 },
	{ GXP_LPM_IMEM(133), 0x10020011 }, { GXP_LPM_IMEM(134), 0x00111003 },
	{ GXP_LPM_IMEM(136), 0x00111106 }, { GXP_LPM_IMEM(139), 0x100c0011 },
	{ GXP_LPM_IMEM(143), 0x10070011 }, { GXP_LPM_IMEM(147), 0x00945302 },
	{ GXP_LPM_IMEM(150), 0x00975003 }, { GXP_LPM_IMEM(152), 0x00995002 },
	{ GXP_LPM_IMEM(155), 0x11020011 }, { GXP_LPM_IMEM(156), 0x00111103 },
	{ GXP_LPM_IMEM(157), 0x0011100e }, { GXP_LPM_IMEM(159), 0x10090011 },
	{ GXP_LPM_IMEM(160), 0x00111106 }, { GXP_LPM_IMEM(162), 0x100d0011 },
	{ GXP_LPM_IMEM(165), 0x100a0011 }, { GXP_LPM_IMEM(166), 0x100c0011 },
	/* The cores' PSMs, for a slow NOC clock */
	{ GXP_PSM_DMEM(0, 0), 0x4a }, { GXP_PSM_DMEM(0, 1), 0x0a },
	{ GXP_PSM_DMEM(1, 0), 0x4a }, { GXP_PSM_DMEM(1, 1), 0x0a },
	{ GXP_PSM_DMEM(2, 0), 0x4a }, { GXP_PSM_DMEM(2, 1), 0x0a },
};

static const struct gxp_variant gs301_variant = {
	.mcu_fw = "google/gxp-callisto.fw",
	.core_fw = "google/gxp_callisto_fw_core%u",
	.lpm_patch = gs301_lpm_patch,
	.num_lpm_patch = ARRAY_SIZE(gs301_lpm_patch),
};

static const struct of_device_id gxp_of_match[] = {
	{ .compatible = "google,gs301-gxp", .data = &gs301_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, gxp_of_match);

/* The GSA has forgotten the images, so the next start has to load them */
static int gxp_restore(struct device *dev)
{
	struct gxp_dev *gxp = dev_get_drvdata(dev);

	gxp->fw_loaded = false;

	return pm_runtime_force_resume(dev);
}

static const struct dev_pm_ops gxp_pm_ops = {
	RUNTIME_PM_OPS(gxp_runtime_suspend, gxp_runtime_resume, NULL)
	.suspend = pm_sleep_ptr(pm_runtime_force_suspend),
	.resume = pm_sleep_ptr(pm_runtime_force_resume),
	.freeze = pm_sleep_ptr(pm_runtime_force_suspend),
	.thaw = pm_sleep_ptr(pm_runtime_force_resume),
	.poweroff = pm_sleep_ptr(pm_runtime_force_suspend),
	.restore = pm_sleep_ptr(gxp_restore),
};

static struct platform_driver gxp_driver = {
	.probe = gxp_probe,
	.remove = gxp_remove,
	.driver = {
		.name = "gxp",
		.of_match_table = gxp_of_match,
		.pm = pm_ptr(&gxp_pm_ops),
		.dev_groups = gxp_groups,
	},
};
module_platform_driver(gxp_driver);

MODULE_FIRMWARE("google/gxp-callisto.fw");
MODULE_FIRMWARE("google/gxp_callisto_fw_core0");
MODULE_FIRMWARE("google/gxp_callisto_fw_core1");
MODULE_FIRMWARE("google/gxp_callisto_fw_core2");
MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Google GXP DSP");
MODULE_LICENSE("GPL");
