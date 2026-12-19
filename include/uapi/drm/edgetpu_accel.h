/* SPDX-License-Identifier: MIT */
/*
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __DRM_UAPI_EDGETPU_ACCEL_H__
#define __DRM_UAPI_EDGETPU_ACCEL_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_EDGETPU_CREATE_BO			0x00
#define DRM_EDGETPU_BO_INFO			0x01
#define DRM_EDGETPU_SUBMIT			0x02

#define DRM_IOCTL_EDGETPU_CREATE_BO		DRM_IOWR(DRM_COMMAND_BASE + DRM_EDGETPU_CREATE_BO, struct drm_edgetpu_create_bo)
#define DRM_IOCTL_EDGETPU_BO_INFO		DRM_IOWR(DRM_COMMAND_BASE + DRM_EDGETPU_BO_INFO, struct drm_edgetpu_bo_info)
#define DRM_IOCTL_EDGETPU_SUBMIT		DRM_IOW(DRM_COMMAND_BASE + DRM_EDGETPU_SUBMIT, struct drm_edgetpu_submit)

/**
 * struct drm_edgetpu_create_bo - ioctl argument for creating a buffer
 *
 * The buffer is mapped write-combined when userspace maps it, so the CPU and
 * the TPU see the same contents without cache maintenance.
 */
struct drm_edgetpu_create_bo {
	/** @size: Input: size of the buffer, in bytes. */
	__u64 size;

	/** @flags: Input: must be zero. */
	__u32 flags;

	/** @handle: Output: GEM handle of the buffer. */
	__u32 handle;

	/**
	 * @dma_address: Output: the address of the buffer in the TPU's
	 * address space. It is private to this file and valid while the
	 * handle is.
	 */
	__u64 dma_address;

	/** @offset: Output: offset to mmap() the buffer at. */
	__u64 offset;
};

/**
 * struct drm_edgetpu_bo_info - ioctl argument for finding a buffer
 *
 * Every buffer this file has a handle to is mapped for the TPU, including
 * ones imported with PRIME; this says where.
 */
struct drm_edgetpu_bo_info {
	/** @handle: Input: GEM handle of the buffer. */
	__u32 handle;

	/** @pad: Must be zero. */
	__u32 pad;

	/** @dma_address: Output: as in &struct drm_edgetpu_create_bo. */
	__u64 dma_address;

	/** @offset: Output: offset to mmap() the buffer at. */
	__u64 offset;
};

/**
 * struct drm_edgetpu_submit - ioctl argument for sending the TPU a command
 *
 * The command goes to the TPU's firmware, which interprets it; most point
 * at a buffer of further commands. It runs once the buffers it uses are
 * idle and the syncobjs it waits on have signalled, and signals
 * @out_syncobj when the firmware answers, with an error if the firmware
 * failed it.
 */
struct drm_edgetpu_submit {
	/** @in_bo_handles: Input: pointer to a u32 array of the buffers it reads. */
	__u64 in_bo_handles;

	/** @out_bo_handles: Input: pointer to a u32 array of the buffers it writes. */
	__u64 out_bo_handles;

	/** @in_bo_handle_count: Input: entries in @in_bo_handles. */
	__u32 in_bo_handle_count;

	/** @out_bo_handle_count: Input: entries in @out_bo_handles. */
	__u32 out_bo_handle_count;

	/** @in_syncobjs: Input: pointer to a u32 array of syncobjs to wait on. */
	__u64 in_syncobjs;

	/** @in_syncobj_count: Input: entries in @in_syncobjs. */
	__u32 in_syncobj_count;

	/** @out_syncobj: Input: syncobj to signal on completion, or zero. */
	__u32 out_syncobj;

	/** @dma_address: Input: TPU address of the command's buffer, if any. */
	__u64 dma_address;

	/** @dma_size: Input: size of that buffer. */
	__u32 dma_size;

	/** @dma_flags: Input: flags for that buffer, for the firmware. */
	__u32 dma_flags;

	/** @code: Input: the command. */
	__u16 code;

	/** @priority: Input: 0 is the highest, up to 11. */
	__u8 priority;

	/** @qos_class: Input: for the firmware. */
	__u8 qos_class;

	/** @cluster_mask: Input: TPU clusters to run on, or zero for any. */
	__u8 cluster_mask;

	/** @atomic: Input: for the firmware. */
	__u8 atomic;

	/** @pad: Must be zero. */
	__u16 pad;
};

#if defined(__cplusplus)
}
#endif

#endif /* __DRM_UAPI_EDGETPU_ACCEL_H__ */
