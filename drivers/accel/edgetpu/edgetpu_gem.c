// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google EdgeTPU: memory
 *
 * The TPU reaches memory through an IOMMU with several translation contexts.
 * The firmware's is the device's own; each client gets a further one (see
 * the gcip library) which the TPU picks per transaction by the client's
 * PASID.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/iommu.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/edgetpu_accel.h>

#include "edgetpu.h"

static struct gcip_vm *edgetpu_file_vm(struct drm_file *file)
{
	struct edgetpu_file *ef = file->driver_priv;

	return &ef->vm;
}

static void edgetpu_bo_mapped(struct drm_file *file, struct gcip_vm *vm, u64 addr, size_t size,
			      bool imported, bool unmap)
{
	struct edgetpu_file *ef = file->driver_priv;

	edgetpu_dump_mapping(ef->etdev, vm->pasid, addr, size, imported, unmap);
}

static const struct gcip_gem_ops edgetpu_gem_ops = {
	.file_vm = edgetpu_file_vm,
	.mapped = edgetpu_bo_mapped,
};

struct drm_gem_object *edgetpu_gem_create_object(struct drm_device *drm, size_t size)
{
	return gcip_gem_create_object(drm, size, &edgetpu_gem_ops);
}

int edgetpu_ioctl_create_bo(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_edgetpu_create_bo *args = data;

	if ((args->flags & ~DRM_EDGETPU_BO_HIGH) || !args->size)
		return -EINVAL;
	return gcip_gem_create(file, args->size, 0, args->flags & DRM_EDGETPU_BO_HIGH,
			       &args->handle, &args->dma_address, &args->offset);
}

int edgetpu_ioctl_bo_info(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_edgetpu_bo_info *args = data;

	if (args->pad)
		return -EINVAL;
	return gcip_gem_info(file, args->handle, &args->dma_address, &args->offset);
}

static void edgetpu_mmu_fini(void *data)
{
	struct edgetpu_dev *etdev = data;
	unsigned int i;

	iommu_detach_device(etdev->fw_domain, etdev->dev);
	for (i = 0; i < etdev->num_ns; i++) {
		struct edgetpu_ns_region *ns = &etdev->ns[i];

		if (ns->bo) {
			iommu_unmap(etdev->fw_domain, ns->tpu_addr, ns->size);
			drm_gem_object_put(&ns->bo->base);
		}
	}
	iommu_domain_free(etdev->fw_domain);
	ida_destroy(&etdev->pasids);
	ida_destroy(&etdev->vcids);
}

/**
 * edgetpu_mmu_init() - give the firmware a context of its own
 * @etdev: the TPU
 *
 * The firmware wants memory at fixed addresses, which a DMA API domain
 * cannot promise, so the device gets a domain of the driver's. Clients'
 * contexts are attached beside it, by PASID.
 *
 * Return: 0 on success, or a negative errno.
 */
int edgetpu_mmu_init(struct edgetpu_dev *etdev)
{
	int ret;

	/* The TPU streams weights from buffers at speed */
	gcip_gem_huge_pages(&etdev->drm);

	etdev->fw_domain = iommu_paging_domain_alloc(etdev->dev);
	if (IS_ERR(etdev->fw_domain))
		return PTR_ERR(etdev->fw_domain);

	ret = iommu_attach_device(etdev->fw_domain, etdev->dev);
	if (ret) {
		iommu_domain_free(etdev->fw_domain);
		return ret;
	}
	ida_init(&etdev->pasids);
	ida_init(&etdev->vcids);

	return devm_add_action_or_reset(etdev->dev, edgetpu_mmu_fini, etdev);
}

/**
 * edgetpu_mmu_map_ns() - map the memory the firmware asks for
 * @etdev: the TPU
 *
 * Done once, before the firmware first starts; the pages stay with it.
 *
 * Return: 0 on success, or a negative errno.
 */
int edgetpu_mmu_map_ns(struct edgetpu_dev *etdev)
{
	unsigned int i;

	for (i = 0; i < etdev->num_ns; i++) {
		struct edgetpu_ns_region *ns = &etdev->ns[i];
		struct drm_gem_shmem_object *bo;
		struct sg_table *sgt;
		ssize_t mapped;

		if (ns->bo)
			continue;

		bo = drm_gem_shmem_create(&etdev->drm, ns->size);
		if (IS_ERR(bo))
			return PTR_ERR(bo);
		sgt = drm_gem_shmem_get_pages_sgt(bo);
		if (IS_ERR(sgt)) {
			drm_gem_object_put(&bo->base);
			return PTR_ERR(sgt);
		}
		mapped = iommu_map_sgtable(etdev->fw_domain, ns->tpu_addr, sgt,
					   IOMMU_READ | IOMMU_WRITE);
		if (mapped != ns->size) {
			if (mapped > 0)
				iommu_unmap(etdev->fw_domain, ns->tpu_addr, mapped);
			drm_gem_object_put(&bo->base);
			return mapped < 0 ? mapped : -ENOMEM;
		}
		ns->bo = bo;
	}

	return 0;
}
