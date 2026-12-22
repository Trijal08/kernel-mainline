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
#define DRM_EDGETPU_WAIT			0x03

#define DRM_IOCTL_EDGETPU_CREATE_BO		DRM_IOWR(DRM_COMMAND_BASE + DRM_EDGETPU_CREATE_BO, struct drm_edgetpu_create_bo)
#define DRM_IOCTL_EDGETPU_BO_INFO		DRM_IOWR(DRM_COMMAND_BASE + DRM_EDGETPU_BO_INFO, struct drm_edgetpu_bo_info)
#define DRM_IOCTL_EDGETPU_SUBMIT		DRM_IOWR(DRM_COMMAND_BASE + DRM_EDGETPU_SUBMIT, struct drm_edgetpu_submit)
#define DRM_IOCTL_EDGETPU_WAIT			DRM_IOWR(DRM_COMMAND_BASE + DRM_EDGETPU_WAIT, struct drm_edgetpu_wait)

/* Size of a command for the TPU's firmware */
#define DRM_EDGETPU_COMMAND_SIZE		48

/* Response codes the kernel gives a command the firmware did not answer */
#define DRM_EDGETPU_CODE_TIMEOUT		0x8000
#define DRM_EDGETPU_CODE_CANCELED		0x8004
#define DRM_EDGETPU_CODE_FAULT			0x8005

/*
 * The buffer may go above 4 GiB in the TPU's address space. Its compute cores
 * reach it there; its control processor, and so programs and commands, do not.
 */
#define DRM_EDGETPU_BO_HIGH			(1 << 0)

/**
 * struct drm_edgetpu_create_bo - ioctl argument for creating a buffer
 *
 * The CPU and the TPU see the same contents without cache maintenance: the
 * buffer is mapped cached when the TPU snoops the CPU's caches, and
 * write-combined when it does not.
 */
struct drm_edgetpu_create_bo {
	/** @size: Input: size of the buffer, in bytes. */
	__u64 size;

	/** @flags: Input: DRM_EDGETPU_BO_*. */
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
 * The command goes to the TPU's firmware, which interprets it: a 48-byte
 * record whose layout is the firmware's, most of which points at a buffer
 * of further commands. The kernel sets its sequence number (bytes 0-7) and
 * client ID (bytes 40-43) and passes the rest through. The firmware runs a
 * file's commands in the order they are submitted.
 *
 * The command runs once the buffers it uses are idle and the syncobjs it
 * waits on have signalled, and signals @out_syncobj when the firmware
 * answers, with an error if it failed the command. The answer itself is
 * read with &DRM_IOCTL_EDGETPU_WAIT.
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

	/** @command: Input: the command, as the firmware reads it. */
	__u8 command[DRM_EDGETPU_COMMAND_SIZE];

	/**
	 * @job_id: Output: the command's ID in this file, for
	 * &DRM_IOCTL_EDGETPU_WAIT. IDs count up from 1.
	 */
	__u64 job_id;
};

/**
 * struct drm_edgetpu_wait - ioctl argument for a command's answer
 *
 * Waits until the firmware has answered the command, or the kernel has
 * given up on it, and returns the answer. The answers of the last 256
 * commands a file submitted are kept.
 */
struct drm_edgetpu_wait {
	/** @job_id: Input: as &drm_edgetpu_submit returned it. */
	__u64 job_id;

	/** @timeout_ns: Input: absolute CLOCK_MONOTONIC time to wait until. */
	__s64 timeout_ns;

	/** @retval: Output: the value the firmware answered with. */
	__u64 retval;

	/**
	 * @code: Output: 0 for success, the firmware's error code, or one of
	 * the DRM_EDGETPU_CODE_* the kernel gives a command it gave up on.
	 */
	__u16 code;

	/** @cluster: Output: the TPU cluster that ran the command, or -1. */
	__s8 cluster;

	/** @pad: Must be zero. */
	__u8 pad[5];
};

#if defined(__cplusplus)
}
#endif

#endif /* __DRM_UAPI_EDGETPU_ACCEL_H__ */
