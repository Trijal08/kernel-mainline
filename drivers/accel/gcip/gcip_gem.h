/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Memory for Google's coprocessors: each client of one reaches memory through
 * an IOMMU context of its own, picked per transaction by the client's PASID,
 * and a buffer is mapped into the context of every client holding a handle
 * to it.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __GCIP_GEM_H__
#define __GCIP_GEM_H__

#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>

struct device;
struct drm_device;
struct drm_file;
struct iommu_domain;

/**
 * struct gcip_vm - a client's view of memory
 * @domain: its page table, which the device reaches through @pasid
 * @mm: allocator for addresses in it
 * @lock: protects @mm
 * @pasid: the IOMMU context, which is also the firmware's ID of the client
 * @attached: @domain is attached at @pasid
 */
struct gcip_vm {
	struct iommu_domain *domain;
	struct drm_mm mm;
	struct mutex lock;
	u32 pasid;
	bool attached;
};

int gcip_vm_init(struct gcip_vm *vm, struct device *dev, u64 start, u64 end);
void gcip_vm_fini(struct gcip_vm *vm, struct device *dev);
int gcip_vm_attach(struct gcip_vm *vm, struct device *dev);

/**
 * struct gcip_gem_ops - what a driver tells the buffers it creates
 * @file_vm: the address space of a client
 * @mapped: optional, told of each buffer mapped into (or unmapped from) one
 */
struct gcip_gem_ops {
	struct gcip_vm *(*file_vm)(struct drm_file *file);
	void (*mapped)(struct drm_file *file, struct gcip_vm *vm, u64 addr, size_t size,
		       bool imported, bool unmap);
};

/**
 * struct gcip_bo - a buffer the device can reach
 * @base: the shmem buffer
 * @ops: its driver's
 * @lock: protects @mappings
 * @mappings: the clients' address spaces it is mapped into
 * @fixed: where its first mapping must go, or 0 for anywhere
 * @high: its first mapping may go above 4 GiB
 */
struct gcip_bo {
	struct drm_gem_shmem_object base;
	const struct gcip_gem_ops *ops;
	struct mutex lock;
	struct list_head mappings;
	u64 fixed;
	bool high;
};

#define to_gcip_bo(obj) container_of(to_drm_gem_shmem_obj(obj), struct gcip_bo, base)

struct drm_gem_object *gcip_gem_create_object(struct drm_device *drm, size_t size,
					      const struct gcip_gem_ops *ops);
int gcip_gem_create(struct drm_file *file, size_t size, u64 fixed, bool high,
		    u32 *handle, u64 *dma_address, u64 *offset);
int gcip_gem_info(struct drm_file *file, u32 handle, u64 *dma_address, u64 *offset);
struct drm_gem_object *gcip_vm_find_bo(struct gcip_vm *vm, u64 addr, u32 size, u64 *offset);
int gcip_gem_huge_pages(struct drm_device *drm);

#endif /* __GCIP_GEM_H__ */
