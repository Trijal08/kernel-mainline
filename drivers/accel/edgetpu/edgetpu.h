/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google EdgeTPU accelerator
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __EDGETPU_H__
#define __EDGETPU_H__

#include <linux/completion.h>
#include <linux/irqreturn.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <drm/drm_device.h>

struct gsa_hwmgr;
struct regmap;

/* TPU registers, from the start of the TPU block */
#define EDGETPU_KCI_MBOX			0x30000
#define EDGETPU_LPM_IMEM_OPS(n)			(0x1c0800 + 4 * (n))
#define EDGETPU_PSM_CFG(n)			(0x1c1700 + 0x1000 * (n))
#define EDGETPU_PSM_START(n)			(0x1c1704 + 0x1000 * (n))
#define EDGETPU_PSM_STATUS(n)			(0x1c1708 + 0x1000 * (n))
#define   EDGETPU_PSM_STATUS_VALID		BIT(4)
#define   EDGETPU_PSM_STATUS_DONE		BIT(7)
#define EDGETPU_NUM_PSMS			4
#define EDGETPU_LPM_CONTROL			0x1d0020
#define   EDGETPU_LPM_CONTROL_CLOCK_GATE	BIT(3)
#define   EDGETPU_LPM_CONTROL_POWER_OFF		BIT(5)
#define   EDGETPU_LPM_CONTROL_OFF_STATE		BIT(8)
#define EDGETPU_LPM_CORE			0x1d0028
#define   EDGETPU_LPM_CORE_STATE_ON		(4 << 3)
#define   EDGETPU_LPM_CORE_STATE_REQ		BIT(6)
#define EDGETPU_LPM_CLUSTER(n)			(0x1d0030 + 8 * (n))
#define   EDGETPU_LPM_CLUSTER_STATE_ON		BIT(1)
#define EDGETPU_TOP_CLOCK_GATE			0x1d0068
#define   EDGETPU_TOP_CLOCK_GATE_EN		3

/* KCI mailbox registers, from its base */
#define KCI_CONTEXT_ENABLE			0x0000
#define KCI_CMD_DOORBELL_ENABLE			0x0008
#define KCI_CMD_DOORBELL_CLEAR			0x0010
#define KCI_CMD_ADDR_LO				0x0014
#define KCI_CMD_ADDR_HI				0x0018
#define KCI_CMD_SIZE				0x001c
#define KCI_RESP_DOORBELL_ENABLE		0x0020
#define KCI_RESP_ADDR_LO			0x0028
#define KCI_RESP_ADDR_HI			0x002c
#define KCI_RESP_SIZE				0x0030
#define KCI_SPARE(n)				(0x0034 + 4 * (n))
#define KCI_CMD_DOORBELL_SET			0x1000
#define KCI_CMD_HEAD				0x1008
#define KCI_CMD_TAIL				0x100c
#define KCI_RESP_DOORBELL_CLEAR			0x1804
#define KCI_RESP_DOORBELL_STATUS		0x1808
#define KCI_RESP_HEAD				0x180c
#define KCI_RESP_TAIL				0x1810

/* SSMT stream ID tables */
#define EDGETPU_SSMT_READ_VID(vid)		(0x1000 + 4 * (vid))
#define EDGETPU_SSMT_WRITE_VID(vid)		(0x1200 + 4 * (vid))
#define EDGETPU_SSMT_NUM_VIDS			64
#define EDGETPU_MAX_SSMTS			2

/* SYSREG shareability of the TPU's two AXI ports */
#define EDGETPU_SHAREABLE			((1 << 13) | (1 << 12) | 1)

/**
 * struct edgetpu_lpm_patch - a write to the LPM before it powers the TPU up
 * @offset: offset from the start of the TPU block
 * @value: value to write
 */
struct edgetpu_lpm_patch {
	u32 offset;
	u32 value;
};

/**
 * struct edgetpu_variant - what differs between TPU generations
 * @fw_name: firmware file
 * @lpm_patch: fixes to the LPM microcode, written in order before power-up
 * @num_lpm_patch: number of @lpm_patch entries
 */
struct edgetpu_variant {
	const char *fw_name;
	const struct edgetpu_lpm_patch *lpm_patch;
	unsigned int num_lpm_patch;
};

/* The firmware's description of itself, filled in by EXCHANGE_INFO */
struct edgetpu_fw_info {
	u64 build_time;
	u32 flavor;
	u32 changelist;
	u32 spare[10];
} __packed;

/**
 * struct edgetpu_dev - an EdgeTPU
 * @drm: the accel device
 * @dev: the platform device
 * @variant: generation-specific data
 * @regs: TPU block
 * @kci: KCI mailbox
 * @ssmt: SSMT blocks, or NULL
 * @sysreg: the TPU's SYSREG
 * @shareability: offset of its shareability registers there
 * @gsa: the security core that authenticates the firmware
 * @hwmgr: its hardware manager, which starts and stops the TPU
 * @carveout: firmware carveout, mapped
 * @carveout_phys: its physical address
 * @carveout_size: its size
 * @fw_base: physical address the image runs from
 * @shared_phys: physical address of the region shared with the firmware
 * @shared_size: its size
 * @shared_tpu: the address the TPU sees it at
 * @shared: the shared region, mapped
 * @fw_version: major, minor, VII and KCI versions from the image
 * @fw_loaded: the GSA holds an authenticated image
 * @powered: the TPU block is up, so its registers can be read
 * @fw_running: the firmware has answered the handshake
 * @fw_info: the firmware's answer to the handshake
 * @cmd_lock: serialises writes to the command queue
 * @wait_lock: serialises commands that wait for a response
 * @cmd_tail: command queue tail
 * @resp_head: response queue head
 * @seq: last command sequence number
 * @wait_seq: sequence number of the command being waited for
 * @resp_code: its response code
 * @resp_done: completed when that response arrives
 */
struct edgetpu_dev {
	struct drm_device drm;
	struct device *dev;
	const struct edgetpu_variant *variant;
	void __iomem *regs;
	void __iomem *kci;
	void __iomem *ssmt[EDGETPU_MAX_SSMTS];
	struct regmap *sysreg;
	unsigned int shareability;
	struct device *gsa;
	struct gsa_hwmgr *hwmgr;

	void *carveout;
	phys_addr_t carveout_phys;
	size_t carveout_size;
	phys_addr_t fw_base;
	phys_addr_t shared_phys;
	size_t shared_size;
	u32 shared_tpu;
	void *shared;
	u32 fw_version[4];
	bool fw_loaded;
	bool powered;
	bool fw_running;
	struct edgetpu_fw_info fw_info;

	spinlock_t cmd_lock;		/* the command queue and @seq */
	struct mutex wait_lock;		/* one waiting command at a time */
	u32 cmd_tail;
	u32 resp_head;
	u64 seq;
	u64 wait_seq;
	u16 resp_code;
	struct completion resp_done;
};

/* KCI */
#define KCI_CODE_SHUTDOWN			7
#define KCI_CODE_EXCHANGE_INFO			11
#define KCI_CODE_MAP_LOG_BUFFER			2
#define KCI_CODE_RKCI_ACK			256

void edgetpu_kci_setup(struct edgetpu_dev *etdev);
int edgetpu_kci_send(struct edgetpu_dev *etdev, u16 code, u64 addr, u32 size);
irqreturn_t edgetpu_kci_irq(int irq, void *data);
void edgetpu_kci_print_log(struct edgetpu_dev *etdev);
int edgetpu_kci_handshake(struct edgetpu_dev *etdev);

/* Firmware */
int edgetpu_fw_load(struct edgetpu_dev *etdev);
void edgetpu_fw_unload(struct edgetpu_dev *etdev);
int edgetpu_fw_start(struct edgetpu_dev *etdev);
void edgetpu_fw_stop(struct edgetpu_dev *etdev);

#endif /* __EDGETPU_H__ */
