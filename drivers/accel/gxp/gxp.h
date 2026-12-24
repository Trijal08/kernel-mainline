/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google GXP: the DSP of Google Tensor SoCs
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __GXP_H__
#define __GXP_H__

#include <linux/completion.h>
#include <linux/idr.h>
#include <linux/irqreturn.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/types.h>
#include <drm/drm_device.h>

#include "../gcip/gcip.h"
#include "../gcip/gcip_gem.h"

struct clk;
struct gsa_hwmgr;
struct regmap;

/* The DSP cores, whose images the MCU boots */
#define GXP_NUM_CORES			3

/* Clients the DSP takes at once: the PASIDs past the MCU's own */
#define GXP_MAX_CLIENTS			7

/* The memory regions the cores' firmware asks of each client, at most */
#define GXP_MAX_NS_REGIONS		4
/* Jobs in flight on the DSP at once, all clients together */
#define GXP_MAX_JOBS			128
/* The opaque blobs the runtime gives the firmware */
#define GXP_PROPERTIES_SIZE		256
#define GXP_COMMAND_SIZE		48
#define GXP_RESULT_SIZE			16

/* Where clients' buffers go in their address spaces */
#define GXP_VA_START			0x30000000ull
#define GXP_VA_END			0xf0000000ull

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
 * struct gxp_ns_region - memory the cores' firmware wants in each client's
 * space
 * @iova: where
 * @size: how much
 */
struct gxp_ns_region {
	u32 iova;
	u32 size;
};

/**
 * struct gxp_job - a client's command on the DSP, until the client collects its
 * answer
 * @file: the client, or NULL once it is gone
 * @seq: the command's sequence number on the clients' mailbox, which is also
 * its ID
 * @done: the MCU answered
 * @code: the MCU's response code
 * @result: what it answered beside the code
 */
struct gxp_job {
	struct gxp_file *file;
	u32 seq;
	bool done;
	u16 code;
	u8 result[GXP_RESULT_SIZE];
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
 * @ssmt: the two stream mappers, which tag the DSP's memory traffic with a
 * client's PASID
 * @sysreg: its system registers
 * @shareability: offset of the shareability registers in @sysreg
 * @clk: its ACPM rate
 * @bus: the bus rates the MCU asked for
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
 * @pasids: the clients' PASIDs
 * @clients_lock: protects @clients
 * @clients: the open clients, by PASID
 * @slices: the clients' slices of the memory the MCU shares with the cores
 * @ns: the memory regions the cores' firmware asks of each client
 * @num_ns: how many
 * @props: the device properties the runtime gave, sent at each MCU start
 * @props_set: it gave them
 * @job_lock: protects @jobs and @uci_seq, and the clients' mailbox
 * @jobs: the commands in flight, by the slot of their additional info
 * @uci_seq: the last sequence number on the clients' mailbox
 * @job_wq: woken as commands are answered
 */
struct gxp_dev {
	struct drm_device drm;
	struct device *dev;
	const struct gxp_variant *variant;

	void __iomem *aur;
	void __iomem *cmu;
	void __iomem *ssmt[2];
	struct regmap *sysreg;
	u32 shareability;
	struct clk *clk;
	struct gcip_bus bus;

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

	struct ida pasids;
	struct mutex clients_lock;
	struct gxp_file *clients[GXP_MAX_CLIENTS + 1];
	struct ida slices;
	struct gxp_ns_region ns[GXP_MAX_NS_REGIONS];
	unsigned int num_ns;
	u8 props[GXP_PROPERTIES_SIZE];
	bool props_set;

	spinlock_t job_lock;
	struct gxp_job jobs[GXP_MAX_JOBS];
	u32 uci_seq;
	wait_queue_head_t job_wq;
};

/**
 * struct gxp_file - a client of the DSP
 * @gxp: the DSP
 * @vm: its view of memory
 * @slice: its slice of the memory the MCU shares with the cores
 * @ns: the memory backing the regions the cores' firmware asks of it
 * @first_open: the MCU has not seen it yet
 * @active: the MCU has it, and the DSP reaches its memory
 */
struct gxp_file {
	struct gxp_dev *gxp;
	struct gcip_vm vm;
	int slice;
	struct drm_gem_shmem_object *ns[GXP_MAX_NS_REGIONS];
	bool first_open;
	bool active;
};

#define to_gxp_dev(d) container_of_const(d, struct gxp_dev, drm)

struct drm_gem_object *gxp_gem_create_object(struct drm_device *drm,
					     size_t size);
int gxp_ioctl_create_bo(struct drm_device *drm, void *data,
			struct drm_file *file);
int gxp_ioctl_bo_info(struct drm_device *drm, void *data,
		      struct drm_file *file);

int gxp_client_open(struct gxp_file *gf);
void gxp_clients_restore(struct gxp_dev *gxp);
void gxp_client_close(struct gxp_file *gf);
int gxp_ioctl_set_properties(struct drm_device *drm, void *data,
			     struct drm_file *file);
int gxp_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file);
int gxp_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file);
irqreturn_t gxp_uci_irq(int irq, void *data);

int gxp_fw_start(struct gxp_dev *gxp);
void gxp_fw_stop(struct gxp_dev *gxp);
void gxp_fw_unload(struct gxp_dev *gxp);

void gxp_mbox_setup(struct gxp_dev *gxp, struct gxp_mbox *mbox);
int gxp_kci_send(struct gxp_dev *gxp, u16 code, u64 addr, u32 size, u32 flags);
int gxp_kci_send_data(struct gxp_dev *gxp, u16 code, const void *data,
		      u32 size);
int gxp_kci_handshake(struct gxp_dev *gxp);
void gxp_kci_print_log(struct gxp_dev *gxp);
irqreturn_t gxp_kci_irq(int irq, void *data);

#endif /* __GXP_H__ */
