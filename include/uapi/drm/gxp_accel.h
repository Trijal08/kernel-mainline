/* SPDX-License-Identifier: MIT */
/*
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __DRM_UAPI_GXP_ACCEL_H__
#define __DRM_UAPI_GXP_ACCEL_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_GXP_CREATE_BO			0x00
#define DRM_GXP_BO_INFO				0x01
#define DRM_GXP_SET_PROPERTIES			0x02
#define DRM_GXP_SUBMIT				0x03
#define DRM_GXP_WAIT				0x04

#define DRM_IOCTL_GXP_CREATE_BO			DRM_IOWR(DRM_COMMAND_BASE + DRM_GXP_CREATE_BO, struct drm_gxp_create_bo)
#define DRM_IOCTL_GXP_BO_INFO			DRM_IOWR(DRM_COMMAND_BASE + DRM_GXP_BO_INFO, struct drm_gxp_bo_info)
#define DRM_IOCTL_GXP_SET_PROPERTIES		DRM_IOW(DRM_COMMAND_BASE + DRM_GXP_SET_PROPERTIES, struct drm_gxp_set_properties)
#define DRM_IOCTL_GXP_SUBMIT			DRM_IOWR(DRM_COMMAND_BASE + DRM_GXP_SUBMIT, struct drm_gxp_submit)
#define DRM_IOCTL_GXP_WAIT			DRM_IOWR(DRM_COMMAND_BASE + DRM_GXP_WAIT, struct drm_gxp_wait)

/**
 * struct drm_gxp_create_bo - ioctl argument for creating a buffer
 *
 * The CPU and the DSP see the same contents without cache maintenance: the
 * buffer is mapped cached when the DSP snoops the CPU's caches, and
 * write-combined when it does not.
 */
/*
 * Place the buffer at &drm_gxp_create_bo.dma_address, for code and data built
 * for it
 */
#define DRM_GXP_BO_FIXED			(1 << 0)

struct drm_gxp_create_bo {
	/** @size: Input: size of the buffer, in bytes. */
	__u64 size;

	/** @flags: Input: DRM_GXP_BO_*. */
	__u32 flags;

	/** @handle: Output: GEM handle of the buffer. */
	__u32 handle;

	/**
	 * @dma_address: Output: the address of the buffer in the DSP's
	 * address space. It is private to this file and valid while the
	 * handle is. Input, page aligned, with DRM_GXP_BO_FIXED: where it
	 * must go; the ioctl fails with -ENOSPC if that is taken.
	 */
	__u64 dma_address;

	/** @offset: Output: offset to mmap() the buffer at. */
	__u64 offset;
};

/**
 * struct drm_gxp_bo_info - ioctl argument for finding a buffer
 *
 * Every buffer this file has a handle to is mapped for the DSP, including
 * ones imported with PRIME; this says where.
 */
struct drm_gxp_bo_info {
	/** @handle: Input: GEM handle of the buffer. */
	__u32 handle;

	/** @pad: Must be zero. */
	__u32 pad;

	/** @dma_address: Output: as in &struct drm_gxp_create_bo. */
	__u64 dma_address;

	/** @offset: Output: offset to mmap() the buffer at. */
	__u64 offset;
};

/**
 * struct drm_gxp_set_properties - ioctl argument for describing the device
 *
 * The runtime describes the device to the DSP's firmware in a blob of its
 * own format, for all clients. The firmware gets it now and at each start.
 */
struct drm_gxp_set_properties {
	/** @data: Input: the blob. */
	__u8 data[256];
};

/* Run no work: the firmware answers the command at once */
#define DRM_GXP_SUBMIT_NULL			(1 << 0)

/**
 * struct drm_gxp_submit - ioctl argument for running a command on the DSP
 *
 * The command is in the format of the DSP's firmware; for work on the cores
 * it starts with the address of the runtime's description of the work, in
 * a buffer of this file, and that description's size.
 */
struct drm_gxp_submit {
	/** @command: Input: the command. */
	__u8 command[48];

	/** @timeout_ms: Input: how long the firmware gives the work; 0 for its default. */
	__u32 timeout_ms;

	/** @flags: Input: DRM_GXP_SUBMIT_*. */
	__u32 flags;

	/** @pad: Must be zero. */
	__u32 pad;

	/** @reserved: Must be zero. */
	__u32 reserved;

	/** @job_id: Output: the command's ID, to wait for it with. */
	__u64 job_id;
};

/**
 * struct drm_gxp_wait - ioctl argument for collecting a command's answer
 *
 * Returns -ETIME if the firmware has not answered by @timeout_ns; the
 * command can be waited for again. Once collected, an answer is gone.
 */
struct drm_gxp_wait {
	/** @job_id: Input: the command's ID. */
	__u64 job_id;

	/** @timeout_ns: Input: absolute CLOCK_MONOTONIC time to give up at. */
	__s64 timeout_ns;

	/** @code: Output: the firmware's response code; 0 is success. */
	__u16 code;

	/** @pad: Must be zero. */
	__u16 pad;

	/** @reserved: Must be zero. */
	__u32 reserved;

	/** @result: Output: what the firmware answered besides the code. */
	__u8 result[16];
};

#if defined(__cplusplus)
}
#endif

#endif /* __DRM_UAPI_GXP_ACCEL_H__ */
