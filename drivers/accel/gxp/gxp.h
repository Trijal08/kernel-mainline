/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google GXP: the DSP of Google Tensor SoCs
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __GXP_H__
#define __GXP_H__

#include <linux/completion.h>
#include <linux/irqreturn.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <drm/drm_device.h>

#include "../gcip/gcip.h"

struct clk;
struct gsa_hwmgr;
struct regmap;

/* The DSP cores, whose images the MCU boots */
#define GXP_NUM_CORES			3

/* Where the MCU sees the start of its carveout */
#define GXP_MCU_BASE			0x10000000

/**
 * struct gxp_mbox - one of the mailboxes the host and the MCU talk through
 * @regs: its registers, as the host sees them
 * @desc: offset in the carveout of its descriptor, which places its queues
 * @cmd: offset in the carveout of its command queue
 * @resp: offset in the carveout of its response queue
 * @cmd_tail: the host's next command slot, with the wrap bit
 * @resp_head: the host's next response slot, with the wrap bit
 */
struct gxp_mbox {
	void __iomem *regs;
	u32 desc;
	u32 cmd;
	u32 resp;
	u32 cmd_tail;
	u32 resp_head;
};

/**
 * struct gxp_variant - what differs between SoCs
 * @mcu_fw: firmware of the MCU
 * @core_fw: firmware of each DSP core, %u being its number
 * @lpm_patch: words written to the LPM microcode at each power-up
 * @num_lpm_patch: how many
 */
struct gxp_variant {
	const char *mcu_fw;
	const char *core_fw;
	const struct gxp_lpm_patch {
		u32 offset;
		u32 value;
	} *lpm_patch;
	unsigned int num_lpm_patch;
};

/**
 * struct gxp_dev - the DSP
 * @drm: its accel device
 * @dev: its platform device
 * @variant: what this SoC's DSP needs
 * @aur: the block's registers, LPM and timers included
 * @cmu: its clock controller, for the bus muxes
 * @sysreg: its system registers
 * @shareability: offset of the shareability registers in @sysreg
 * @clk: its ACPM rate
 * @gsa: the GSA security core
 * @hwmgr: the GSA's hardware manager, which starts and stops the DSP
 * @mcu: the MCU's carveout: its image, then memory it shares with the host
 * @mcu_phys: its physical address
 * @mcu_size: its size
 * @cores: the carveout the DSP cores' images are in
 * @cores_phys: its physical address
 * @cores_size: its size
 * @powered: the block is up, so its registers can be touched
 * @fw_loaded: the GSA holds the images
 * @fw_running: the MCU answered the handshake
 * @fw_version: the MCU image's version, from its header
 * @fw_info: what the MCU reported at the handshake
 * @kci: the kernel control mailbox
 * @uci: the mailbox for clients' commands
 * @cmd_lock: serialises the KCI command queue
 * @wait_lock: one KCI command waited for at a time
 * @seq: the last KCI sequence number
 * @wait_seq: the one being waited for
 * @resp_code: the code it was answered with
 * @resp_done: completed when it is
 */
struct gxp_dev {
	struct drm_device drm;
	struct device *dev;
	const struct gxp_variant *variant;

	void __iomem *aur;
	void __iomem *cmu;
	struct regmap *sysreg;
	u32 shareability;
	struct clk *clk;

	struct device *gsa;
	struct gsa_hwmgr *hwmgr;

	void *mcu;
	phys_addr_t mcu_phys;
	size_t mcu_size;
	void *cores;
	phys_addr_t cores_phys;
	size_t cores_size;

	bool powered;
	bool fw_loaded;
	bool fw_running;
	u32 fw_version[4];
	struct gcip_fw_info fw_info;

	struct gxp_mbox kci;
	struct gxp_mbox uci;
	spinlock_t cmd_lock;
	struct mutex wait_lock;
	u64 seq;
	u64 wait_seq;
	u16 resp_code;
	struct completion resp_done;
};

#define to_gxp_dev(d) container_of_const(d, struct gxp_dev, drm)

int gxp_fw_start(struct gxp_dev *gxp);
void gxp_fw_stop(struct gxp_dev *gxp);
void gxp_fw_unload(struct gxp_dev *gxp);

void gxp_mbox_setup(struct gxp_dev *gxp, struct gxp_mbox *mbox);
int gxp_kci_send(struct gxp_dev *gxp, u16 code, u64 addr, u32 size, u32 flags);
int gxp_kci_handshake(struct gxp_dev *gxp);
void gxp_kci_print_log(struct gxp_dev *gxp);
irqreturn_t gxp_kci_irq(int irq, void *data);

#endif /* __GXP_H__ */
