/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google EdgeTPU accelerator
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __EDGETPU_H__
#define __EDGETPU_H__

#include <linux/completion.h>
#include <linux/idr.h>
#include <linux/irqreturn.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <drm/drm_device.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>
#include <drm/gpu_scheduler.h>

struct clk;
struct devfreq;
struct gsa_hwmgr;
struct iommu_domain;
struct sg_table;
struct regmap;

/* TPU registers, from the start of the TPU block */
#define EDGETPU_KCI_MBOX			0x30000
#define EDGETPU_VII_MBOX			0x32000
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

/* Mailbox registers, from the base of a mailbox */
#define MBOX_CONTEXT_ENABLE			0x0000
#define MBOX_CMD_DOORBELL_ENABLE			0x0008
#define MBOX_CMD_DOORBELL_CLEAR			0x0010
#define MBOX_CMD_ADDR_LO				0x0014
#define MBOX_CMD_ADDR_HI				0x0018
#define MBOX_CMD_SIZE				0x001c
#define MBOX_RESP_DOORBELL_ENABLE		0x0020
#define MBOX_RESP_ADDR_LO			0x0028
#define MBOX_RESP_ADDR_HI			0x002c
#define MBOX_RESP_SIZE				0x0030
#define MBOX_SPARE(n)				(0x0034 + 4 * (n))
#define MBOX_CMD_DOORBELL_SET			0x1000
#define MBOX_CMD_HEAD				0x1008
#define MBOX_CMD_TAIL				0x100c
#define MBOX_RESP_DOORBELL_CLEAR			0x1804
#define MBOX_RESP_DOORBELL_STATUS		0x1808
#define MBOX_RESP_HEAD				0x180c
#define MBOX_RESP_TAIL				0x1810

/* SSMT stream ID tables */
#define EDGETPU_SSMT_READ_VID(vid)		(0x1000 + 4 * (vid))
#define EDGETPU_SSMT_WRITE_VID(vid)		(0x1200 + 4 * (vid))
#define EDGETPU_SSMT_NUM_VIDS			64
#define EDGETPU_MAX_SSMTS			2

/* SYSREG shareability of the TPU's two AXI ports */
#define EDGETPU_SHAREABLE			((1 << 13) | (1 << 12) | 1)

/* Mailbox queue indices count elements and carry a wrap bit above them */
#define MBOX_WRAP				BIT(10)

/*
 * What clients see of the TPU's address space: everything below is the
 * firmware's, and the page tables reach 4 GiB.
 */
#define EDGETPU_VA_START			0x18000000ULL
#define EDGETPU_VA_END				SZ_4G

/* Firmware contexts for clients, and the VMs they translate through */
#define EDGETPU_MAX_CLIENTS			7
#define EDGETPU_NUM_VCIDS			16
/* VCIDs below this are the firmware's own */
#define EDGETPU_FIRST_VCID			2
/* Commands a client may have with the firmware at once */
#define EDGETPU_VII_CREDITS			8

#define EDGETPU_MAX_NS_REGIONS			5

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

/* gcipdump channels, as Google's driver numbers them */
#define EDGETPU_DUMP_CH_KCI			0
#define EDGETPU_DUMP_CH_VII			1
#define EDGETPU_DUMP_CH_PAYLOAD			0x80
#define EDGETPU_DUMP_CH_MAP			0xff

/**
 * struct edgetpu_dump - a capture of mailbox traffic, see edgetpu_dump.c
 * @buf: the records
 * @size: room for them
 * @used: bytes of them
 * @dropped: records that did not fit
 * @on: capturing
 * @lock: protects the rest
 */
struct edgetpu_dump {
	u8 *buf;
	size_t size;
	size_t used;
	u64 dropped;
	bool on;
	spinlock_t lock;
};

/**
 * struct edgetpu_ns_region - memory the firmware wants mapped for it
 * @tpu_addr: where the firmware expects it
 * @size: its size
 * @bo: the pages behind it
 */
struct edgetpu_ns_region {
	u32 tpu_addr;
	u32 size;
	struct drm_gem_shmem_object *bo;
};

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
 * @fw_warm: the firmware has been started once since it was loaded
 * @powered: the TPU block is up, so its registers can be read
 * @fw_running: the firmware has answered the handshake
 * @fw_info: the firmware's answer to the handshake
 * @ns: memory the firmware wants mapped in its own context
 * @num_ns: how many such regions there are
 * @fw_domain: the firmware's context, which clients' contexts sit beside
 * @cmd_lock: serialises writes to the command queue
 * @wait_lock: serialises commands that wait for a response
 * @cmd_tail: command queue tail
 * @resp_head: response queue head
 * @seq: last command sequence number
 * @wait_seq: sequence number of the command being waited for
 * @resp_code: its response code
 * @resp_done: completed when that response arrives
 * @clients_lock: protects @clients, @pasids and @vcids
 * @clients: open clients, by PASID
 * @pasids: PASIDs in use
 * @vcids: VCIDs in use
 * @vii: VII mailbox, which carries clients' commands
 * @vii_lock: serialises its queues
 * @vii_tail: its command queue tail
 * @vii_head: its response queue head
 * @dump: capture of mailbox traffic
 * @mif: the memory bus, if the TPU can vote for its rate
 * @mif_req: that vote
 * @int_clk: the interconnect clock the TPU's traffic runs on, if it can vote
 * @int_idle: its rate when the TPU asks for nothing
 * @kci_dump_seq: the KCI command whose data is captured again with its
 *		  response
 * @kci_dump_addr: where that data is
 * @kci_dump_size: its size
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
	bool fw_warm;
	bool powered;
	bool fw_running;
	struct edgetpu_fw_info fw_info;
	struct edgetpu_ns_region ns[EDGETPU_MAX_NS_REGIONS];
	unsigned int num_ns;
	struct iommu_domain *fw_domain;

	struct mutex clients_lock;
	struct edgetpu_file *clients[EDGETPU_MAX_CLIENTS + 1];
	struct ida pasids;
	struct ida vcids;

	void __iomem *vii;
	spinlock_t vii_lock;
	u32 vii_tail;
	u32 vii_head;
	struct edgetpu_dump dump;
	struct devfreq *mif;
	struct dev_pm_qos_request mif_req;
	struct clk *int_clk;
	unsigned long int_idle;
	u64 kci_dump_seq;
	u64 kci_dump_addr;
	u32 kci_dump_size;

	spinlock_t cmd_lock;		/* the command queue and @seq */
	struct mutex wait_lock;		/* one waiting command at a time */
	u32 cmd_tail;
	u32 resp_head;
	u64 seq;
	u64 wait_seq;
	u16 resp_code;
	struct completion resp_done;
};

#define to_edgetpu_dev(drm)	container_of(drm, struct edgetpu_dev, drm)

/**
 * struct edgetpu_vm - a client's view of memory
 * @domain: its page table, which the TPU reaches through @pasid
 * @mm: allocator for addresses in it
 * @lock: protects @mm
 * @pasid: the IOMMU VM, which is also the firmware's ID of the client
 * @attached: @domain is attached at @pasid
 */
struct edgetpu_vm {
	struct iommu_domain *domain;
	struct drm_mm mm;
	struct mutex lock;
	u32 pasid;
	bool attached;
};

/* Answers a client keeps, of its most recent commands */
#define EDGETPU_RESULTS				256

/**
 * struct edgetpu_result - the firmware's answer to a command
 * @job_id: the command's ID in its client
 * @retval: the value the firmware answered with
 * @code: its response code, or a DRM_EDGETPU_CODE_*
 * @cluster: the TPU cluster that ran it
 * @done: answered
 */
struct edgetpu_result {
	u64 job_id;
	u64 retval;
	u16 code;
	s8 cluster;
	bool done;
};

/**
 * struct edgetpu_file - an open accel device, which the firmware calls a client
 * @etdev: the TPU
 * @vm: its memory
 * @vcid: the firmware's virtual context
 * @sched: its queue of commands; the firmware schedules between clients
 * @entity: what its jobs are pushed to
 * @fence_context: of its hardware fences
 * @fence_lock: for them, and @in_flight
 * @in_flight: jobs the firmware has and has not answered
 * @seq: last hardware fence sequence number
 * @vii_seq: sequence number of its next command; protected by the VII lock
 * @next_job_id: last job ID given out
 * @results: answers to its recent commands, by job ID; protected by @fence_lock
 * @result_wq: woken as answers arrive
 */
struct edgetpu_file {
	struct edgetpu_dev *etdev;
	struct edgetpu_vm vm;
	u32 vcid;
	struct drm_gpu_scheduler sched;
	struct drm_sched_entity entity;
	u64 fence_context;
	spinlock_t fence_lock;
	struct list_head in_flight;
	u64 seq;
	u64 vii_seq;
	atomic64_t next_job_id;
	struct edgetpu_result results[EDGETPU_RESULTS];
	wait_queue_head_t result_wq;
};

/**
 * struct edgetpu_bo - a buffer the TPU can reach
 * @base: shmem object
 * @lock: protects @mappings
 * @mappings: where it is mapped, one per client that has a handle to it
 */
struct edgetpu_bo {
	struct drm_gem_shmem_object base;
	struct mutex lock;
	struct list_head mappings;
};

#define to_edgetpu_bo(obj) \
	container_of(to_drm_gem_shmem_obj(obj), struct edgetpu_bo, base)

/* Mailboxes */
u32 edgetpu_mbox_inc(u32 index, u32 size);
void edgetpu_mbox_setup(void __iomem *mbox, u32 cmd, u32 resp, u32 size);

/* KCI */
#define KCI_CODE_SHUTDOWN			7
#define KCI_CODE_EXCHANGE_INFO			11
#define KCI_CODE_MAP_LOG_BUFFER			2
#define KCI_CODE_ALLOCATE_VMBOX			15
#define KCI_CODE_RELEASE_VMBOX			16
#define KCI_CODE_RKCI_ACK			256

void edgetpu_kci_setup(struct edgetpu_dev *etdev);
int edgetpu_kci_send(struct edgetpu_dev *etdev, u16 code, u64 addr, u32 size);
int edgetpu_kci_send_data(struct edgetpu_dev *etdev, u16 code, const void *data,
			  u32 size);
irqreturn_t edgetpu_kci_irq(int irq, void *data);
void edgetpu_kci_print_log(struct edgetpu_dev *etdev);
int edgetpu_kci_handshake(struct edgetpu_dev *etdev);

/* Clients and jobs */
void edgetpu_vii_setup(struct edgetpu_dev *etdev);
irqreturn_t edgetpu_vii_irq(int irq, void *data);
bool edgetpu_vii_rkci(struct edgetpu_dev *etdev, u16 code, u32 client_id);
int edgetpu_client_activate(struct edgetpu_file *ef, bool first);
int edgetpu_client_open(struct edgetpu_file *ef);
void edgetpu_client_close(struct edgetpu_file *ef);
int edgetpu_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file);
int edgetpu_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file);

/* Memory */
int edgetpu_mmu_init(struct edgetpu_dev *etdev);
int edgetpu_mmu_map_ns(struct edgetpu_dev *etdev);
struct drm_gem_object *edgetpu_gem_create_object(struct drm_device *drm, size_t size);
int edgetpu_ioctl_create_bo(struct drm_device *drm, void *data, struct drm_file *file);
int edgetpu_ioctl_bo_info(struct drm_device *drm, void *data, struct drm_file *file);

/* Capture */
int edgetpu_dump_init(struct edgetpu_dev *etdev);
void edgetpu_dump_record(struct edgetpu_dev *etdev, u8 channel, bool rx,
			 const void *data, size_t len);
void edgetpu_dump_mapping(struct edgetpu_dev *etdev, u32 pasid, u64 device_address,
			  u64 size, bool imported, bool unmap);
void edgetpu_dump_payload(struct edgetpu_dev *etdev, u8 channel, bool rx, u64 seq,
			  u32 client, u64 addr, u32 size, const void *vaddr,
			  struct sg_table *sgt, size_t skip);
struct drm_gem_object *edgetpu_vm_find_bo(struct edgetpu_vm *vm, u64 addr, u32 size,
					  u64 *offset);

/* Power */
int edgetpu_pm_init(struct edgetpu_dev *etdev);
void edgetpu_set_bus(struct edgetpu_dev *etdev, s32 int_khz, s32 mif_khz);

/* Firmware */
int edgetpu_fw_load(struct edgetpu_dev *etdev);
void edgetpu_fw_unload(struct edgetpu_dev *etdev);
int edgetpu_fw_start(struct edgetpu_dev *etdev);
void edgetpu_fw_stop(struct edgetpu_dev *etdev);

#endif /* __EDGETPU_H__ */
