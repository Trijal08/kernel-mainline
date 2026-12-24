// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GXP: memory
 *
 * Each client reaches memory through an IOMMU context of its own (see the
 * gcip library), which the DSP picks per transaction by the client's PASID.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <drm/drm_file.h>
#include <drm/gxp_accel.h>

#include "gxp.h"

static struct gcip_vm *gxp_file_vm(struct drm_file *file)
{
	struct gxp_file *gf = file->driver_priv;

	return &gf->vm;
}

static const struct gcip_gem_ops gxp_gem_ops = {
	.file_vm = gxp_file_vm,
};

struct drm_gem_object *gxp_gem_create_object(struct drm_device *drm,
					     size_t size)
{
	return gcip_gem_create_object(drm, size, &gxp_gem_ops);
}

int gxp_ioctl_create_bo(struct drm_device *drm, void *data,
			struct drm_file *file)
{
	struct drm_gxp_create_bo *args = data;

	if (args->flags & ~DRM_GXP_BO_FIXED || !args->size)
		return -EINVAL;
	return gcip_gem_create(file, args->size,
			       args->flags & DRM_GXP_BO_FIXED ?
				       args->dma_address :
				       0,
			       false, &args->handle, &args->dma_address,
			       &args->offset);
}

int gxp_ioctl_bo_info(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_gxp_bo_info *args = data;

	if (args->pad)
		return -EINVAL;
	return gcip_gem_info(file, args->handle, &args->dma_address,
			     &args->offset);
}
