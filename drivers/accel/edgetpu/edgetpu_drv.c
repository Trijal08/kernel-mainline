// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google EdgeTPU accelerator
 *
 * The EdgeTPU is the neural network accelerator of Google's Tensor SoCs. A
 * microcontroller in it runs firmware that the GSA security core authenticates
 * and starts; the host talks to the firmware through the KCI mailbox. This
 * driver powers the TPU and starts its firmware while the accel device is
 * open, and stops it and powers it down when it has been idle a while.
 * Each open file is a client of the firmware, with buffers it can share by
 * PRIME and commands it submits to the firmware through a scheduler.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/dma-mapping.h>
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
#include <linux/workqueue.h>
#include <drm/drm_accel.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/edgetpu_accel.h>

#include "edgetpu.h"

#define EDGETPU_AUTOSUSPEND_MS		1000

static int edgetpu_open(struct drm_device *drm, struct drm_file *file)
{
	struct edgetpu_file *ef;
	int ret;

	ef = kzalloc_obj(*ef);
	if (!ef)
		return -ENOMEM;
	ef->etdev = to_edgetpu_dev(drm);

	/* The firmware runs while it has clients */
	ret = pm_runtime_resume_and_get(drm->dev);
	if (ret)
		goto err_free;
	ret = edgetpu_client_open(ef);
	if (ret)
		goto err_put;
	file->driver_priv = ef;

	return 0;

err_put:
	pm_runtime_put_autosuspend(drm->dev);
err_free:
	kfree(ef);
	return ret;
}

static void edgetpu_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct edgetpu_file *ef = file->driver_priv;

	edgetpu_client_close(ef);
	kfree(ef);
	pm_runtime_put_autosuspend(drm->dev);
}

static const struct drm_ioctl_desc edgetpu_ioctls[] = {
#define EDGETPU_IOCTL(n, func) \
	DRM_IOCTL_DEF_DRV(EDGETPU_##n, edgetpu_ioctl_##func, 0)
	EDGETPU_IOCTL(CREATE_BO, create_bo),
	EDGETPU_IOCTL(BO_INFO, bo_info),
	EDGETPU_IOCTL(SUBMIT, submit),
	EDGETPU_IOCTL(WAIT, wait),
#undef EDGETPU_IOCTL
};

DEFINE_DRM_ACCEL_FOPS(edgetpu_fops);

static const struct drm_driver edgetpu_drm_driver = {
	.driver_features = DRIVER_COMPUTE_ACCEL | DRIVER_GEM | DRIVER_SYNCOBJ,
	.open = edgetpu_open,
	.postclose = edgetpu_postclose,
	.gem_create_object = edgetpu_gem_create_object,
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	.ioctls = edgetpu_ioctls,
	.num_ioctls = ARRAY_SIZE(edgetpu_ioctls),
	.fops = &edgetpu_fops,
	.name = "edgetpu",
	.desc = "Google EdgeTPU",
	.major = 1,
};

static ssize_t firmware_version_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	struct edgetpu_dev *etdev = dev_get_drvdata(dev);

	if (!etdev->fw_loaded)
		return -ENODATA;
	return sysfs_emit(buf, "%u.%u.%u.%u\n", etdev->fw_version[0], etdev->fw_version[1],
			  etdev->fw_version[2], etdev->fw_version[3]);
}
static DEVICE_ATTR_RO(firmware_version);

static ssize_t firmware_changelist_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	struct edgetpu_dev *etdev = dev_get_drvdata(dev);

	if (!etdev->fw_info.flavor)
		return -ENODATA;
	return sysfs_emit(buf, "%u\n", etdev->fw_info.changelist);
}
static DEVICE_ATTR_RO(firmware_changelist);

static ssize_t firmware_build_time_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	struct edgetpu_dev *etdev = dev_get_drvdata(dev);

	if (!etdev->fw_info.flavor)
		return -ENODATA;
	return sysfs_emit(buf, "%llu\n", etdev->fw_info.build_time);
}
static DEVICE_ATTR_RO(firmware_build_time);

static ssize_t firmware_running_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	struct edgetpu_dev *etdev = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", etdev->fw_running);
}
static DEVICE_ATTR_RO(firmware_running);

static struct attribute *edgetpu_attrs[] = {
	&dev_attr_firmware_version.attr,
	&dev_attr_firmware_changelist.attr,
	&dev_attr_firmware_build_time.attr,
	&dev_attr_firmware_running.attr,
	NULL
};
ATTRIBUTE_GROUPS(edgetpu);

static int edgetpu_runtime_resume(struct device *dev)
{
	return edgetpu_fw_start(dev_get_drvdata(dev));
}

static int edgetpu_runtime_suspend(struct device *dev)
{
	edgetpu_fw_stop(dev_get_drvdata(dev));
	return 0;
}

static int edgetpu_get_gsa(struct edgetpu_dev *etdev)
{
	struct device_node *np;
	struct platform_device *pdev;

	np = of_parse_phandle(etdev->dev->of_node, "google,gsa", 0);
	if (!np)
		return dev_err_probe(etdev->dev, -EINVAL, "no GSA\n");
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	if (!dev_get_drvdata(&pdev->dev)) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}
	/* The GSA must stay bound while the TPU runs the image it started */
	if (!device_link_add(etdev->dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&pdev->dev);
		return -EINVAL;
	}
	etdev->gsa = &pdev->dev;

	return 0;
}

static void edgetpu_put_gsa(void *data)
{
	struct edgetpu_dev *etdev = data;

	edgetpu_fw_unload(etdev);
	put_device(etdev->gsa);
}

static void edgetpu_destroy_wq(struct drm_device *drm, void *wq)
{
	destroy_workqueue(wq);
}

static int edgetpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct edgetpu_dev *etdev;
	struct resource res;
	int i, irq, ret;

	etdev = devm_drm_dev_alloc(dev, &edgetpu_drm_driver, struct edgetpu_dev, drm);
	if (IS_ERR(etdev))
		return PTR_ERR(etdev);
	etdev->dev = dev;
	etdev->variant = device_get_match_data(dev);
	platform_set_drvdata(pdev, etdev);
	spin_lock_init(&etdev->cmd_lock);
	spin_lock_init(&etdev->vii_lock);
	init_completion(&etdev->resp_done);
	ret = devm_mutex_init(dev, &etdev->wait_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &etdev->clients_lock);
	if (ret)
		return ret;

	/*
	 * An inference is many short commands, each waited for, so a command
	 * goes out from the CPU that submits it rather than from an idle one.
	 */
	etdev->sched_wq = alloc_workqueue("edgetpu", WQ_HIGHPRI | WQ_MEM_RECLAIM | WQ_PERCPU, 0);
	if (!etdev->sched_wq)
		return -ENOMEM;
	ret = drmm_add_action_or_reset(&etdev->drm, edgetpu_destroy_wq, etdev->sched_wq);
	if (ret)
		return ret;

	ret = dma_set_mask(dev, DMA_BIT_MASK(36));
	if (ret)
		return dev_err_probe(dev, ret, "no 36-bit DMA\n");

	etdev->regs = devm_platform_ioremap_resource_byname(pdev, "tpu");
	if (IS_ERR(etdev->regs))
		return PTR_ERR(etdev->regs);
	etdev->kci = etdev->regs + EDGETPU_KCI_MBOX;
	etdev->vii = etdev->regs + EDGETPU_VII_MBOX;
	for (i = 0; i < EDGETPU_MAX_SSMTS; i++) {
		char name[8];

		snprintf(name, sizeof(name), "ssmt%d", i);
		if (platform_get_resource_byname(pdev, IORESOURCE_MEM, name)) {
			etdev->ssmt[i] = devm_platform_ioremap_resource_byname(pdev, name);
			if (IS_ERR(etdev->ssmt[i]))
				return PTR_ERR(etdev->ssmt[i]);
		}
	}
	etdev->sysreg = syscon_regmap_lookup_by_phandle_args(dev->of_node, "samsung,sysreg",
							     1, &etdev->shareability);
	if (IS_ERR(etdev->sysreg))
		return dev_err_probe(dev, PTR_ERR(etdev->sysreg), "no SYSREG\n");

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware carveout\n");
	etdev->carveout_phys = res.start;
	etdev->carveout_size = resource_size(&res);
	etdev->carveout = devm_memremap(dev, res.start, etdev->carveout_size, MEMREMAP_WC);
	if (IS_ERR(etdev->carveout))
		return PTR_ERR(etdev->carveout);

	ret = edgetpu_get_gsa(etdev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, edgetpu_put_gsa, etdev);
	if (ret)
		return ret;
	etdev->hwmgr = devm_gsa_hwmgr_get(dev, GSA_HWMGR_TPU);
	if (IS_ERR(etdev->hwmgr))
		return PTR_ERR(etdev->hwmgr);

	ret = edgetpu_dump_init(etdev);
	if (ret)
		return ret;
	ret = gcip_bus_init(dev, &etdev->bus);
	if (ret)
		return dev_err_probe(dev, ret, "no memory bus\n");
	ret = edgetpu_mmu_init(etdev);
	if (ret)
		return dev_err_probe(dev, ret, "no IOMMU context\n");

	irq = platform_get_irq_byname(pdev, "kci");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, edgetpu_kci_irq, IRQF_ONESHOT,
					dev_name(dev), etdev);
	if (ret)
		return ret;
	irq = platform_get_irq_byname(pdev, "vii");
	if (irq < 0)
		return irq;
	/* Clients wait for each command in turn, so not from a thread */
	ret = devm_request_irq(dev, irq, edgetpu_vii_irq, 0, dev_name(dev), etdev);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, EDGETPU_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return drm_dev_register(&etdev->drm, 0);
}

static void edgetpu_remove(struct platform_device *pdev)
{
	struct edgetpu_dev *etdev = platform_get_drvdata(pdev);

	drm_dev_unplug(&etdev->drm);
	/* A client may still have the firmware running; unbinding powers it off */
	edgetpu_fw_stop(etdev);
}

/* Fixes to the LPM microcode of the GS301 TPU, as Google's driver applies them */
static const struct edgetpu_lpm_patch gs301_lpm_patch[] = {
	/* P-channel handshake */
	{ EDGETPU_LPM_IMEM_OPS(190), 0x11061104 },
	/* FRC retention */
	{ EDGETPU_LPM_IMEM_OPS(3), 0x10051101 },
	{ EDGETPU_LPM_IMEM_OPS(13), 0x11051001 },
	{ EDGETPU_LPM_IMEM_OPS(22), 0x22001005 },
	{ EDGETPU_LPM_IMEM_OPS(28), 0x21261004 },
	{ EDGETPU_LPM_IMEM_OPS(32), 0x100b1104 },
	{ EDGETPU_LPM_IMEM_OPS(33), 0x100f2126 },
	{ EDGETPU_LPM_IMEM_OPS(41), 0x10090011 },
	{ EDGETPU_LPM_IMEM_OPS(135), 0x110e100b },
	{ EDGETPU_LPM_IMEM_OPS(138), 0x21251110 },
	{ EDGETPU_LPM_IMEM_OPS(164), 0x100b1109 },
	{ EDGETPU_LPM_IMEM_OPS(174), 0x22b32125 },
	/* DVFS */
	{ EDGETPU_LPM_IMEM_OPS(197), 0x00241002 },
	{ EDGETPU_LPM_IMEM_OPS(198), 0x0bc75301 },
	{ EDGETPU_LPM_IMEM_OPS(199), 0x00241102 },
	{ EDGETPU_LPM_IMEM_OPS(200), 0x0bc95001 },
	{ EDGETPU_LPM_IMEM_OPS(201), 0x14171018 },
	{ EDGETPU_LPM_IMEM_OPS(202), 0x02001118 },
	/* A second transition for power state machine 1, and its trigger */
	{ 0x1c2020, 0x00000000 },
	{ 0x1c2024, 0x000000c5 },
	{ 0x1c2030, 0x00000005 },
	{ 0x1c2034, 0x00000001 },
	{ 0x1c012c, 0x00000003 },
	/* A longer delay between cluster clocks and retention */
	{ EDGETPU_LPM_IMEM_OPS(3), 0x21261101 },
	{ EDGETPU_LPM_IMEM_OPS(4), 0x11111005 },
};

static const struct edgetpu_variant gs301_variant = {
	.fw_name = "google/edgetpu-rio.fw",
	.lpm_patch = gs301_lpm_patch,
	.num_lpm_patch = ARRAY_SIZE(gs301_lpm_patch),
};

static const struct of_device_id edgetpu_of_match[] = {
	{ .compatible = "google,gs301-edgetpu", .data = &gs301_variant },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, edgetpu_of_match);

/* The GSA has forgotten the image, so the next start has to load it */
static int edgetpu_restore(struct device *dev)
{
	struct edgetpu_dev *etdev = dev_get_drvdata(dev);

	etdev->fw_loaded = false;

	return pm_runtime_force_resume(dev);
}

static const struct dev_pm_ops edgetpu_pm_ops = {
	RUNTIME_PM_OPS(edgetpu_runtime_suspend, edgetpu_runtime_resume, NULL)
	.suspend = pm_sleep_ptr(pm_runtime_force_suspend),
	.resume = pm_sleep_ptr(pm_runtime_force_resume),
	.freeze = pm_sleep_ptr(pm_runtime_force_suspend),
	.thaw = pm_sleep_ptr(pm_runtime_force_resume),
	.poweroff = pm_sleep_ptr(pm_runtime_force_suspend),
	.restore = pm_sleep_ptr(edgetpu_restore),
};

static struct platform_driver edgetpu_driver = {
	.probe = edgetpu_probe,
	.remove = edgetpu_remove,
	.driver = {
		.name = "edgetpu",
		.of_match_table = edgetpu_of_match,
		.pm = pm_ptr(&edgetpu_pm_ops),
		.dev_groups = edgetpu_groups,
	},
};
module_platform_driver(edgetpu_driver);

MODULE_FIRMWARE("google/edgetpu-rio.fw");
MODULE_DESCRIPTION("Google EdgeTPU accelerator");
MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_LICENSE("GPL");
