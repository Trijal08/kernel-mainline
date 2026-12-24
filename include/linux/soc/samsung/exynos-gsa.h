/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Interface to the Google GSA (Google Security Algorithm subsystem) security
 * core on Tensor SoCs, for drivers that need it to authenticate and load a
 * coprocessor's firmware.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __LINUX_SOC_SAMSUNG_EXYNOS_GSA_H
#define __LINUX_SOC_SAMSUNG_EXYNOS_GSA_H

#include <linux/err.h>
#include <linux/types.h>

struct device;

/**
 * gsa_gsc_nos_call() - call a Titan/GSC application through the GSA
 * @gsa: the bound GSA device; the caller must keep it bound during the call
 * @app_id: NOS application ID
 * @params: application-specific command parameter
 * @args: request data (may be NULL when @arg_len is zero)
 * @arg_len: request length, at most 4096 bytes
 * @reply: response buffer (may be NULL when its capacity is zero)
 * @reply_len: response capacity on entry, actual length on success (max 4096)
 * @call_status: NOS application status on success, zero means APP_SUCCESS
 *
 * Sleeps. Request/reply data is copied through a coherent DMA buffer allocated
 * on the GSA device. Calls share the mailbox with AoC operations. Output
 * lengths and status are unchanged on transport errors; a nonzero application
 * status is returned separately from the transport result. A timed-out call
 * disables further GSC calls and quarantines the DMA buffer until reboot.
 *
 * Return: 0 for a completed call (inspect @call_status), or a negative errno.
 */
int gsa_gsc_nos_call(struct device *gsa, u8 app_id, u16 params,
		     const void *args, size_t arg_len, void *reply,
		     size_t *reply_len, u32 *call_status);

/**
 * gsa_load_aoc_fw_image() - have the GSA authenticate and load an AOC image
 * @gsa:    the GSA device (resolve it from a "gsa-device" phandle)
 * @header: DMA address of the image's authentication header (in coherent memory
 *          the GSA can read by DMA)
 * @body:   physical address of the image body, staged where the GSA can read it
 *          (the AOC DRAM carveout)
 *
 * Return: 0 on success, or a negative errno (-EACCES on authentication failure,
 * -ENODEV if the GSA is not ready).
 */
int gsa_load_aoc_fw_image(struct device *gsa, dma_addr_t header,
			  phys_addr_t body);

/**
 * gsa_aoc_start() - ask the GSA to take the AOC out of reset
 * @gsa: the GSA device
 *
 * The AOC's reset lives in the secure domain, so the non-secure AP cannot
 * release it directly; the GSA does.  Call only after gsa_load_aoc_fw_image()
 * has succeeded.
 *
 * Return: 0 on success, or a negative errno.
 */
int gsa_aoc_start(struct device *gsa);

/**
 * gsa_aoc_get_state() - query the AOC's state from the GSA
 * @gsa: the GSA device
 *
 * Return: the GSA-reported AOC state (>= 0), or a negative errno.
 */
int gsa_aoc_get_state(struct device *gsa);

/**
 * enum gsa_tpu_state - TPU state as the GSA reports it
 * @GSA_TPU_STATE_INACTIVE: no image loaded, TPU in reset
 * @GSA_TPU_STATE_LOADED: image loaded, TPU in reset
 * @GSA_TPU_STATE_RUNNING: TPU running
 * @GSA_TPU_STATE_SUSPENDED: TPU suspended
 */
enum gsa_tpu_state {
	GSA_TPU_STATE_INACTIVE = 0,
	GSA_TPU_STATE_LOADED,
	GSA_TPU_STATE_RUNNING,
	GSA_TPU_STATE_SUSPENDED,
};

/**
 * enum gsa_tpu_cmd - TPU management commands
 * @GSA_TPU_GET_STATE: report the state
 * @GSA_TPU_START: take the TPU out of reset to run the loaded image
 * @GSA_TPU_SUSPEND: suspend the TPU
 * @GSA_TPU_RESUME: resume a suspended TPU
 * @GSA_TPU_SHUTDOWN: put the TPU back in reset
 */
enum gsa_tpu_cmd {
	GSA_TPU_GET_STATE = 0,
	GSA_TPU_START,
	GSA_TPU_SUSPEND,
	GSA_TPU_RESUME,
	GSA_TPU_SHUTDOWN,
};

/**
 * gsa_load_tpu_fw_image() - have the GSA authenticate and load a TPU image
 * @gsa:    the GSA device
 * @header: DMA address of the image's authentication header
 * @body:   physical address of the image body, staged in the TPU carveout
 *
 * Start the TPU after with the hardware manager.
 *
 * Return: 0 on success, or a negative errno.
 */
int gsa_load_tpu_fw_image(struct device *gsa, dma_addr_t header,
			  phys_addr_t body);

/**
 * enum gsa_dsp_state - DSP state as the GSA reports it
 * @GSA_DSP_STATE_INACTIVE: no image loaded, DSP in reset
 * @GSA_DSP_STATE_LOADING: images being loaded
 * @GSA_DSP_STATE_LOADED: images loaded, DSP in reset
 * @GSA_DSP_STATE_RUNNING: DSP running
 * @GSA_DSP_STATE_SUSPENDED: DSP suspended
 */
enum gsa_dsp_state {
	GSA_DSP_STATE_INACTIVE = 0,
	GSA_DSP_STATE_LOADING,
	GSA_DSP_STATE_LOADED,
	GSA_DSP_STATE_RUNNING,
	GSA_DSP_STATE_SUSPENDED,
};

/**
 * enum gsa_dsp_cmd - DSP management commands
 * @GSA_DSP_GET_STATE: report the state
 * @GSA_DSP_START: take the DSP out of reset to run the loaded images
 * @GSA_DSP_SUSPEND: suspend the DSP
 * @GSA_DSP_RESUME: resume a suspended DSP
 * @GSA_DSP_SHUTDOWN: put the DSP back in reset
 */
enum gsa_dsp_cmd {
	GSA_DSP_GET_STATE = 0,
	GSA_DSP_START,
	GSA_DSP_SUSPEND,
	GSA_DSP_RESUME,
	GSA_DSP_SHUTDOWN,
};

int gsa_load_dsp_fw_image(struct device *gsa, dma_addr_t header,
			  phys_addr_t body);

/*
 * The GSA hardware manager, a Trusty application, starts and stops the
 * coprocessors whose images the GSA loaded, and unloads the images.
 */
struct gsa_hwmgr;

/**
 * enum gsa_hwmgr_unit - coprocessors the hardware manager looks after
 * @GSA_HWMGR_TPU: the EdgeTPU
 * @GSA_HWMGR_AOC: the always-on compute core
 * @GSA_HWMGR_DSP: the DSP
 */
enum gsa_hwmgr_unit {
	GSA_HWMGR_TPU,
	GSA_HWMGR_AOC,
	GSA_HWMGR_DSP,
};

#if IS_ENABLED(CONFIG_EXYNOS_GSA_HWMGR)
struct gsa_hwmgr *devm_gsa_hwmgr_get(struct device *dev,
				     enum gsa_hwmgr_unit unit);
int gsa_hwmgr_state(struct gsa_hwmgr *hw, u32 cmd);
int gsa_hwmgr_unload(struct gsa_hwmgr *hw);
#else
static inline struct gsa_hwmgr *devm_gsa_hwmgr_get(struct device *dev,
						   enum gsa_hwmgr_unit unit)
{
	return ERR_PTR(-ENODEV);
}

static inline int gsa_hwmgr_state(struct gsa_hwmgr *hw, u32 cmd)
{
	return -ENODEV;
}

static inline int gsa_hwmgr_unload(struct gsa_hwmgr *hw)
{
	return -ENODEV;
}
#endif

#endif /* __LINUX_SOC_SAMSUNG_EXYNOS_GSA_H */
