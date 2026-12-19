// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google EdgeTPU: memory
 *
 * The TPU reaches memory through an IOMMU with several translation contexts.
 * The firmware's is the device's own; each client gets a further one, which
 * the TPU picks per transaction by the client's PASID. A buffer is mapped
 * into the context of every client that holds a handle to it, so one shared
 * with PRIME sits at a different address for each.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/property.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/edgetpu_accel.h>

#include "edgetpu.h"

/**
 * struct edgetpu_bo_mapping - a buffer in one client's address space
 * @node: in &edgetpu_bo.mappings
 * @vm: the client's address space
 * @obj: the buffer
 * @mm: where in it
 * @refs: handles the client has to the buffer
 */
struct edgetpu_bo_mapping {
	struct list_head node;
	struct edgetpu_vm *vm;
	struct drm_gem_object *obj;
	struct drm_mm_node mm;
	unsigned int refs;
};

static struct edgetpu_bo_mapping *bo_find_mapping(struct edgetpu_bo *bo,
						  struct edgetpu_vm *vm)
{
	struct edgetpu_bo_mapping *map;

	lockdep_assert_held(&bo->lock);
	list_for_each_entry(map, &bo->mappings, node)
		if (map->vm == vm)
			return map;
	return NULL;
}

static int edgetpu_gem_open(struct drm_gem_object *obj, struct drm_file *file)
{
	struct edgetpu_file *ef = file->driver_priv;
	struct edgetpu_bo *bo = to_edgetpu_bo(obj);
	struct edgetpu_vm *vm = &ef->vm;
	struct edgetpu_bo_mapping *map;
	struct sg_table *sgt;
	ssize_t mapped;
	u64 align;
	int ret;

	guard(mutex)(&bo->lock);
	map = bo_find_mapping(bo, vm);
	if (map) {
		map->refs++;
		return 0;
	}

	sgt = drm_gem_shmem_get_pages_sgt(&bo->base);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);

	map = kzalloc_obj(*map);
	if (!map)
		return -ENOMEM;
	map->vm = vm;
	map->obj = obj;
	map->refs = 1;

	/*
	 * From the top, as Google's runtime places its buffers: the firmware
	 * reads command buffers itself, and does not reach the bottom of the
	 * window.
	 */
	/* Aligned for the IOMMU's large entries, which huge pages can fill */
	align = obj->size >= SZ_1M ? SZ_1M : obj->size >= SZ_64K ? SZ_64K : PAGE_SIZE;
	scoped_guard(mutex, &vm->lock)
		ret = drm_mm_insert_node_generic(&vm->mm, &map->mm, obj->size, align, 0,
						 DRM_MM_INSERT_HIGH);
	if (ret)
		goto err_free;

	mapped = iommu_map_sgtable(vm->domain, map->mm.start, sgt,
				   IOMMU_READ | IOMMU_WRITE);
	if (mapped != obj->size) {
		ret = mapped < 0 ? mapped : -ENOMEM;
		if (mapped > 0)
			iommu_unmap(vm->domain, map->mm.start, mapped);
		goto err_remove;
	}
	list_add_tail(&map->node, &bo->mappings);
	edgetpu_dump_mapping(ef->etdev, vm->pasid, map->mm.start, obj->size,
			     drm_gem_is_imported(obj), false);

	return 0;

err_remove:
	scoped_guard(mutex, &vm->lock)
		drm_mm_remove_node(&map->mm);
err_free:
	kfree(map);
	return ret;
}

/*
 * The client lets go of a handle. Commands of its own that still use the
 * buffer fault in its own context once it is gone; nobody else's memory is
 * reachable from there.
 */
static void edgetpu_gem_close(struct drm_gem_object *obj, struct drm_file *file)
{
	struct edgetpu_file *ef = file->driver_priv;
	struct edgetpu_bo *bo = to_edgetpu_bo(obj);
	struct edgetpu_vm *vm = &ef->vm;
	struct edgetpu_bo_mapping *map;

	guard(mutex)(&bo->lock);
	map = bo_find_mapping(bo, vm);
	if (WARN_ON(!map) || --map->refs)
		return;

	edgetpu_dump_mapping(ef->etdev, vm->pasid, map->mm.start, obj->size,
			     drm_gem_is_imported(obj), true);
	iommu_unmap(vm->domain, map->mm.start, obj->size);
	scoped_guard(mutex, &vm->lock)
		drm_mm_remove_node(&map->mm);
	list_del(&map->node);
	kfree(map);
}

static void edgetpu_gem_free(struct drm_gem_object *obj)
{
	struct edgetpu_bo *bo = to_edgetpu_bo(obj);

	drm_WARN_ON(obj->dev, !list_empty(&bo->mappings));
	mutex_destroy(&bo->lock);
	drm_gem_shmem_free(&bo->base);
}

static const struct drm_gem_object_funcs edgetpu_gem_funcs = {
	.free = edgetpu_gem_free,
	.open = edgetpu_gem_open,
	.close = edgetpu_gem_close,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

struct drm_gem_object *edgetpu_gem_create_object(struct drm_device *drm, size_t size)
{
	struct edgetpu_bo *bo;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	mutex_init(&bo->lock);
	INIT_LIST_HEAD(&bo->mappings);
	/* A TPU that snoops the CPU's caches must not see a stale line */
	bo->base.map_wc = device_get_dma_attr(drm->dev) != DEV_DMA_COHERENT;
	bo->base.base.funcs = &edgetpu_gem_funcs;

	return &bo->base.base;
}

static int bo_dma_address(struct drm_gem_object *obj, struct drm_file *file,
			  u64 *dma_address)
{
	struct edgetpu_file *ef = file->driver_priv;
	struct edgetpu_bo *bo = to_edgetpu_bo(obj);
	struct edgetpu_bo_mapping *map;

	guard(mutex)(&bo->lock);
	map = bo_find_mapping(bo, &ef->vm);
	if (!map)
		return -ENOENT;
	*dma_address = map->mm.start;

	return 0;
}

/**
 * edgetpu_vm_find_bo() - the buffer a client has at an address
 * @vm: the client's address space
 * @addr: the address
 * @size: bytes from there that must be in the buffer
 * @offset: set to @addr's offset into the buffer
 *
 * Return: the buffer, with a reference, or NULL.
 */
struct drm_gem_object *edgetpu_vm_find_bo(struct edgetpu_vm *vm, u64 addr, u32 size,
					  u64 *offset)
{
	struct drm_mm_node *node;

	guard(mutex)(&vm->lock);
	drm_mm_for_each_node(node, &vm->mm) {
		if (addr >= node->start && addr - node->start <= node->size &&
		    size <= node->size - (addr - node->start)) {
			struct edgetpu_bo_mapping *map =
				container_of(node, struct edgetpu_bo_mapping, mm);

			*offset = addr - node->start;
			drm_gem_object_get(map->obj);
			return map->obj;
		}
	}
	return NULL;
}

int edgetpu_ioctl_create_bo(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_edgetpu_create_bo *args = data;
	struct drm_gem_shmem_object *shmem;
	int ret;

	if (args->flags || !args->size)
		return -EINVAL;

	shmem = drm_gem_shmem_create(drm, args->size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);

	/* Mapping it for the TPU happens as the handle opens it */
	ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
	if (!ret)
		ret = bo_dma_address(&shmem->base, file, &args->dma_address);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&shmem->base.vma_node);
	drm_gem_object_put(&shmem->base);

	return ret;
}

int edgetpu_ioctl_bo_info(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_edgetpu_bo_info *args = data;
	struct drm_gem_object *obj;
	int ret;

	if (args->pad)
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	ret = bo_dma_address(obj, file, &args->dma_address);
	if (!ret)
		ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);
	drm_gem_object_put(obj);

	return ret;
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

	/*
	 * Huge pages let the IOMMU map buffers with large entries, which the
	 * TPU's TLB needs to stream weights at speed.
	 */
	if (IS_ENABLED(CONFIG_TRANSPARENT_HUGEPAGE)) {
		ret = drm_gem_huge_mnt_create(&etdev->drm, "within_size");
		if (ret)
			drm_warn(&etdev->drm, "no transparent huge pages: %d\n", ret);
	}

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
