// SPDX-License-Identifier: GPL-2.0-only
/*
 * Memory for Google's coprocessors
 *
 * Each client reaches memory through an IOMMU context of its own, which the
 * device picks per transaction by the client's PASID. A buffer is mapped into
 * the context of every client that holds a handle to it, so one shared with
 * PRIME sits at a different address for each.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/device.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>

#include "gcip_gem.h"

/**
 * gcip_vm_init() - give a client an address space
 * @vm: its address space; set @vm->pasid before attaching it
 * @dev: the device
 * @start: the lowest address buffers go at
 * @end: the end of where they go
 *
 * Return: 0 on success, or a negative errno.
 */
int gcip_vm_init(struct gcip_vm *vm, struct device *dev, u64 start, u64 end)
{
	struct iommu_domain *domain = iommu_paging_domain_alloc(dev);

	if (IS_ERR(domain))
		return PTR_ERR(domain);

	start = max(domain->geometry.aperture_start, start);
	end = min(domain->geometry.aperture_end + 1, end);
	drm_mm_init(&vm->mm, start, end - start);
	mutex_init(&vm->lock);
	vm->domain = domain;
	vm->attached = false;

	return 0;
}
EXPORT_SYMBOL_GPL(gcip_vm_init);

/**
 * gcip_vm_fini() - drop a client's address space, its buffers gone
 * @vm: the address space
 * @dev: the device
 */
void gcip_vm_fini(struct gcip_vm *vm, struct device *dev)
{
	if (vm->attached)
		iommu_detach_device_pasid(vm->domain, dev, vm->pasid);
	vm->attached = false;
	drm_mm_takedown(&vm->mm);
	mutex_destroy(&vm->lock);
	iommu_domain_free(vm->domain);
}
EXPORT_SYMBOL_GPL(gcip_vm_fini);

/**
 * gcip_vm_attach() - (re)attach a client's address space at its PASID
 * @vm: the address space
 * @dev: the device
 *
 * Firmware that resets a client's IOMMU context when it allocates the client
 * wants this after that.
 *
 * Return: 0 on success, or a negative errno.
 */
int gcip_vm_attach(struct gcip_vm *vm, struct device *dev)
{
	int ret;

	if (vm->attached)
		iommu_detach_device_pasid(vm->domain, dev, vm->pasid);
	ret = iommu_attach_device_pasid(vm->domain, dev, vm->pasid, NULL);
	vm->attached = !ret;

	return ret;
}
EXPORT_SYMBOL_GPL(gcip_vm_attach);

/**
 * struct gcip_bo_mapping - a buffer in one client's address space
 * @node: in &gcip_bo.mappings
 * @vm: the client's address space
 * @obj: the buffer
 * @mm: where in it
 * @refs: handles the client has to the buffer
 */
struct gcip_bo_mapping {
	struct list_head node;
	struct gcip_vm *vm;
	struct drm_gem_object *obj;
	struct drm_mm_node mm;
	unsigned int refs;
};

static struct gcip_bo_mapping *bo_find_mapping(struct gcip_bo *bo, struct gcip_vm *vm)
{
	struct gcip_bo_mapping *map;

	lockdep_assert_held(&bo->lock);
	list_for_each_entry(map, &bo->mappings, node)
		if (map->vm == vm)
			return map;
	return NULL;
}

static int gcip_gem_open(struct drm_gem_object *obj, struct drm_file *file)
{
	struct gcip_bo *bo = to_gcip_bo(obj);
	struct gcip_vm *vm = bo->ops->file_vm(file);
	struct gcip_bo_mapping *map;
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
	 * Where its creator asked, or from the top, as Google's runtimes place
	 * their buffers, aligned for the IOMMU's large entries, which huge
	 * pages can fill. Not every part of a device takes more than 32 bits,
	 * so above 4 GiB only if its creator said that will do.
	 */
	align = obj->size >= SZ_1M ? SZ_1M : obj->size >= SZ_64K ? SZ_64K : PAGE_SIZE;
	scoped_guard(mutex, &vm->lock) {
		if (bo->fixed)
			ret = drm_mm_insert_node_in_range(&vm->mm, &map->mm, obj->size, 0, 0,
							  bo->fixed, bo->fixed + obj->size,
							  DRM_MM_INSERT_LOW);
		else
			ret = drm_mm_insert_node_in_range(&vm->mm, &map->mm, obj->size, align, 0,
							  0, bo->high ? U64_MAX : SZ_4G,
							  DRM_MM_INSERT_HIGH);
	}
	/* Only its creator's mapping goes there */
	bo->fixed = 0;
	bo->high = false;
	if (ret)
		goto err_free;

	mapped = iommu_map_sgtable(vm->domain, map->mm.start, sgt, IOMMU_READ | IOMMU_WRITE);
	if (mapped != obj->size) {
		ret = mapped < 0 ? mapped : -ENOMEM;
		if (mapped > 0)
			iommu_unmap(vm->domain, map->mm.start, mapped);
		goto err_remove;
	}
	list_add_tail(&map->node, &bo->mappings);
	if (bo->ops->mapped)
		bo->ops->mapped(file, vm, map->mm.start, obj->size, drm_gem_is_imported(obj),
				false);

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
static void gcip_gem_close(struct drm_gem_object *obj, struct drm_file *file)
{
	struct gcip_bo *bo = to_gcip_bo(obj);
	struct gcip_vm *vm = bo->ops->file_vm(file);
	struct gcip_bo_mapping *map;

	guard(mutex)(&bo->lock);
	map = bo_find_mapping(bo, vm);
	if (WARN_ON(!map) || --map->refs)
		return;

	if (bo->ops->mapped)
		bo->ops->mapped(file, vm, map->mm.start, obj->size, drm_gem_is_imported(obj),
				true);
	iommu_unmap(vm->domain, map->mm.start, obj->size);
	scoped_guard(mutex, &vm->lock)
		drm_mm_remove_node(&map->mm);
	list_del(&map->node);
	kfree(map);
}

static void gcip_gem_free(struct drm_gem_object *obj)
{
	struct gcip_bo *bo = to_gcip_bo(obj);

	drm_WARN_ON(obj->dev, !list_empty(&bo->mappings));
	mutex_destroy(&bo->lock);
	drm_gem_shmem_free(&bo->base);
}

static const struct drm_gem_object_funcs gcip_gem_funcs = {
	.free = gcip_gem_free,
	.open = gcip_gem_open,
	.close = gcip_gem_close,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

/**
 * gcip_gem_create_object() - &drm_driver.gem_create_object for a coprocessor
 * @drm: the device
 * @size: the buffer's size
 * @ops: what the buffer is to tell its driver
 *
 * Return: the buffer, or an ERR_PTR().
 */
struct drm_gem_object *gcip_gem_create_object(struct drm_device *drm, size_t size,
					      const struct gcip_gem_ops *ops)
{
	struct gcip_bo *bo;

	bo = kzalloc_obj(*bo);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	mutex_init(&bo->lock);
	INIT_LIST_HEAD(&bo->mappings);
	bo->ops = ops;
	/* A device that snoops the CPU's caches must not see a stale line */
	bo->base.map_wc = device_get_dma_attr(drm->dev) != DEV_DMA_COHERENT;
	bo->base.base.funcs = &gcip_gem_funcs;

	return &bo->base.base;
}
EXPORT_SYMBOL_GPL(gcip_gem_create_object);

static int bo_dma_address(struct drm_gem_object *obj, struct drm_file *file, u64 *dma_address)
{
	struct gcip_bo *bo = to_gcip_bo(obj);
	struct gcip_bo_mapping *map;

	if (obj->funcs != &gcip_gem_funcs)
		return -EINVAL;
	guard(mutex)(&bo->lock);
	map = bo_find_mapping(bo, bo->ops->file_vm(file));
	if (!map)
		return -ENOENT;
	*dma_address = map->mm.start;

	return 0;
}

/**
 * gcip_gem_create() - a new buffer, with a handle and the device's address of it
 * @file: the client
 * @size: its size
 * @fixed: where in the client's address space it must go, page aligned, or 0
 *	   for anywhere; for code and data built for fixed addresses
 * @high: whether anywhere includes above 4 GiB
 * @handle: set to the client's handle
 * @dma_address: set to where the client's commands reach it
 * @offset: set to its mmap() offset
 *
 * Return: 0 on success, or a negative errno.
 */
int gcip_gem_create(struct drm_file *file, size_t size, u64 fixed, bool high,
		    u32 *handle, u64 *dma_address, u64 *offset)
{
	struct drm_gem_shmem_object *shmem;
	int ret;

	if (!PAGE_ALIGNED(fixed))
		return -EINVAL;
	shmem = drm_gem_shmem_create(file->minor->dev, size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	if (shmem->base.funcs->open == gcip_gem_open) {
		to_gcip_bo(&shmem->base)->fixed = fixed;
		to_gcip_bo(&shmem->base)->high = high;
	}

	/* Mapping it for the device happens as the handle opens it */
	ret = drm_gem_handle_create(file, &shmem->base, handle);
	if (!ret)
		ret = bo_dma_address(&shmem->base, file, dma_address);
	if (!ret)
		*offset = drm_vma_node_offset_addr(&shmem->base.vma_node);
	drm_gem_object_put(&shmem->base);

	return ret;
}
EXPORT_SYMBOL_GPL(gcip_gem_create);

/**
 * gcip_gem_info() - where a client's commands reach a buffer, and its mmap() offset
 * @file: the client
 * @handle: its handle to the buffer, one it created or imported
 * @dma_address: set to the device's address of it
 * @offset: set to its mmap() offset
 *
 * Return: 0 on success, or a negative errno.
 */
int gcip_gem_info(struct drm_file *file, u32 handle, u64 *dma_address, u64 *offset)
{
	struct drm_gem_object *obj;
	int ret;

	obj = drm_gem_object_lookup(file, handle);
	if (!obj)
		return -ENOENT;

	ret = bo_dma_address(obj, file, dma_address);
	if (!ret)
		ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		*offset = drm_vma_node_offset_addr(&obj->vma_node);
	drm_gem_object_put(obj);

	return ret;
}
EXPORT_SYMBOL_GPL(gcip_gem_info);

/**
 * gcip_vm_find_bo() - the buffer a client has at an address
 * @vm: the client's address space
 * @addr: the address
 * @size: bytes from there that must be in the buffer
 * @offset: set to @addr's offset into the buffer
 *
 * Return: the buffer, with a reference, or NULL.
 */
struct drm_gem_object *gcip_vm_find_bo(struct gcip_vm *vm, u64 addr, u32 size, u64 *offset)
{
	struct drm_mm_node *node;

	guard(mutex)(&vm->lock);
	drm_mm_for_each_node_in_range(node, &vm->mm, addr, addr + 1) {
		if (addr >= node->start && addr - node->start <= node->size &&
		    size <= node->size - (addr - node->start)) {
			struct gcip_bo_mapping *map =
				container_of(node, struct gcip_bo_mapping, mm);

			*offset = addr - node->start;
			drm_gem_object_get(map->obj);
			return map->obj;
		}
	}
	return NULL;
}
EXPORT_SYMBOL_GPL(gcip_vm_find_bo);

/**
 * gcip_gem_huge_pages() - back buffers with transparent huge pages, if there are any
 * @drm: the device
 *
 * Huge pages let the IOMMU map buffers with large entries, which a device's
 * TLB needs to stream big buffers at speed.
 *
 * Return: 0, also when there are none.
 */
int gcip_gem_huge_pages(struct drm_device *drm)
{
	int ret;

	if (!IS_ENABLED(CONFIG_TRANSPARENT_HUGEPAGE))
		return 0;
	ret = drm_gem_huge_mnt_create(drm, "within_size");
	if (ret)
		drm_warn(drm, "no transparent huge pages: %d\n", ret);
	return 0;
}
EXPORT_SYMBOL_GPL(gcip_gem_huge_pages);
