// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GXP: clients and their commands
 *
 * The MCU runs work for clients it has been told of (a "VMBox" each), on the
 * DSP cores, whose firmware runs in the client's IOMMU context: besides the
 * client's buffers that context holds the cores' code, memory the cores'
 * firmware asks for, and the client's slice of the memory the MCU shares
 * with the cores. The stream mappers tag the DSP's traffic with the client's
 * PASID.
 *
 * A command names, in client memory, what the runtime wants run; the MCU
 * answers it on the same mailbox with a code and a few bytes of result.
 * Commands are matched to answers by sequence number, and the MCU schedules
 * them itself.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/iommu.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/sched/signal.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_timeout.h>
#include <drm/gxp_accel.h>

#include "gxp.h"
#include "gxp_regs.h"

#define UCI_QUEUE_SIZE			1024
#define UCI_WRAP			BIT(15)

/* Command types */
#define UCI_CORE_COMMAND		0
#define UCI_NULL_COMMAND		1

/* The cores of the DSP, as the stream mappers know their streams */
#define SSMT_SID_INST(core)		((core) << 4)
#define SSMT_SID_DATA(core)		(((core) << 4) | 8)
#define SSMT_SID_IDMA(core)		(0x40 | ((core) << 4))

struct uci_cmd {
	u32 seq;
	u32 info_addr;
	u32 client_id;
	u8 type;
	u8 reserved;
	u16 info_size;
	u8 command[GXP_COMMAND_SIZE];
} __packed;

struct uci_resp {
	u64 seq;
	u32 client_id;
	u16 code;
	u8 reserved[2];
	u8 result[GXP_RESULT_SIZE];
} __packed;

/*
 * What the kernel adds to a command: its fences and its timeout, in a
 * header, a root object, and arrays after it, all offsets relative to the
 * root. Without fences every array is empty and starts at the root's end.
 */
struct uci_info {
	u8 identifier;
	u8 version;
	u8 reserved[6];
	u64 root_offset;
	struct {
		u32 object_size;
		s32 in_fences_offset;
		u32 in_fences_size;
		s32 out_fences_offset;
		u32 out_fences_size;
		u32 timeout_ms;
		s32 runtime_info_offset;
		u32 runtime_info_size;
		s32 mid_in_fence_fds_offset;
		u32 mid_in_fence_fds_size;
		s32 mid_in_fence_ids_offset;
		u32 mid_in_fence_ids_size;
		s32 mid_out_fence_fds_offset;
		u32 mid_out_fence_fds_size;
		s32 mid_out_fence_ids_offset;
		u32 mid_out_fence_ids_size;
	} __packed root;
} __packed;

struct kci_vmbox {
	u32 client_id;
	u8 num_cores;
	u8 slice;
	u8 first_open;
	u8 reserved[57];
} __packed;

static u32 mcu_addr(u32 offset)
{
	return GXP_MCU_BASE + offset;
}

/* Tag the DSP's traffic for @pasid with it, or stop doing so with 0 */
static void client_set_vid(struct gxp_dev *gxp, u32 pasid, u32 vid)
{
	int i, core;

	for (i = 0; i < ARRAY_SIZE(gxp->ssmt); i++) {
		void __iomem *ssmt = gxp->ssmt[i];

		if (readl(gxp->ssmt[0] + SSMT_CFG) == SSMT_CFG_CLIENT) {
			/* The MCU tags the cores' traffic with the client's ID itself */
			writel(vid, ssmt + SSMT_READ_VID(pasid));
			writel(vid, ssmt + SSMT_WRITE_VID(pasid));
			continue;
		}
		/* Clamped: the cores' streams pass through untranslated by ID */
		if (!vid)
			continue;
		for (core = 0; core < GXP_NUM_CORES; core++) {
			u32 sids[] = { SSMT_SID_INST(core), SSMT_SID_DATA(core),
				       SSMT_SID_IDMA(core) };
			int s;

			for (s = 0; s < ARRAY_SIZE(sids); s++) {
				writel(SSMT_VID_BYPASS, ssmt + SSMT_READ_VID(sids[s]));
				writel(SSMT_VID_BYPASS, ssmt + SSMT_WRITE_VID(sids[s]));
			}
		}
	}
}

static int map_phys(struct gcip_vm *vm, u32 iova, phys_addr_t phys, size_t size, int prot)
{
	return iommu_map(vm->domain, iova, phys, size, prot | IOMMU_CACHE, GFP_KERNEL);
}

/* Put what the cores' firmware needs in a client's address space */
static int client_map_dsp(struct gxp_file *gf)
{
	struct gxp_dev *gxp = gf->gxp;
	struct gcip_vm *vm = &gf->vm;
	phys_addr_t shared = gxp->mcu_phys + GXP_MCU_SHARED;
	phys_addr_t slice = shared + gf->slice * GXP_SHARED_SLICE_SIZE;
	phys_addr_t sys = gxp->mcu_phys + GXP_SHARED_SYS_CFG;
	int i, ret;

	/* The cores' code, all three images */
	ret = map_phys(vm, GXP_IOVA_CORE_FW, gxp->cores_phys, gxp->cores_size, IOMMU_READ);
	if (ret)
		return ret;
	/* The client's slice: the cores' descriptors, then the client's */
	ret = map_phys(vm, GXP_IOVA_CORE_CFG, slice, GXP_IOVA_CORE_CFG_SIZE,
		       IOMMU_READ | IOMMU_WRITE);
	if (!ret)
		ret = map_phys(vm, GXP_IOVA_VD_CFG, slice + GXP_IOVA_CORE_CFG_SIZE, SZ_4K,
			       IOMMU_READ | IOMMU_WRITE);
	/* The system's description, and where the cores report back */
	if (!ret)
		ret = map_phys(vm, GXP_IOVA_SYS_CFG, sys, SZ_4K, IOMMU_READ);
	if (!ret)
		ret = map_phys(vm, GXP_IOVA_SYS_CFG + SZ_4K, sys + SZ_4K, SZ_4K,
			       IOMMU_READ | IOMMU_WRITE);
	if (ret)
		return ret;

	for (i = 0; i < gxp->num_ns; i++) {
		struct drm_gem_shmem_object *bo;
		struct sg_table *sgt;
		ssize_t mapped;

		bo = drm_gem_shmem_create(&gxp->drm, gxp->ns[i].size);
		if (IS_ERR(bo))
			return PTR_ERR(bo);
		gf->ns[i] = bo;
		sgt = drm_gem_shmem_get_pages_sgt(bo);
		if (IS_ERR(sgt))
			return PTR_ERR(sgt);
		mapped = iommu_map_sgtable(vm->domain, gxp->ns[i].iova, sgt,
					   IOMMU_READ | IOMMU_WRITE);
		if (mapped != gxp->ns[i].size)
			return mapped < 0 ? mapped : -ENOMEM;
	}

	return 0;
}

/* What client_map_dsp() mapped, or as much as it got to */
static void client_unmap_dsp(struct gxp_file *gf)
{
	struct gxp_dev *gxp = gf->gxp;
	struct iommu_domain *domain = gf->vm.domain;
	int i;

	for (i = 0; i < gxp->num_ns; i++) {
		if (!gf->ns[i])
			continue;
		iommu_unmap(domain, gxp->ns[i].iova, gxp->ns[i].size);
		drm_gem_object_put(&gf->ns[i]->base);
		gf->ns[i] = NULL;
	}
	iommu_unmap(domain, GXP_IOVA_SYS_CFG, 2 * SZ_4K);
	iommu_unmap(domain, GXP_IOVA_VD_CFG, SZ_4K);
	iommu_unmap(domain, GXP_IOVA_CORE_CFG, GXP_IOVA_CORE_CFG_SIZE);
	iommu_unmap(domain, GXP_IOVA_CORE_FW, gxp->cores_size);
}

/* Tell the MCU of the client, its memory in place */
static int client_activate(struct gxp_file *gf)
{
	struct gxp_dev *gxp = gf->gxp;
	struct kci_vmbox vmbox = {
		.client_id = gf->vm.pasid,
		.num_cores = GXP_NUM_CORES,
		.slice = gf->slice,
		.first_open = gf->first_open,
	};
	int ret;

	ret = gcip_vm_attach(&gf->vm, gxp->dev);
	if (ret)
		return ret;
	client_set_vid(gxp, gf->vm.pasid, gf->vm.pasid);

	ret = gxp_kci_send_data(gxp, GCIP_KCI_ALLOCATE_VMBOX, &vmbox, sizeof(vmbox));
	if (ret) {
		client_set_vid(gxp, gf->vm.pasid, 0);
		return ret;
	}
	gf->first_open = false;
	gf->active = true;

	return 0;
}

static void client_deactivate(struct gxp_file *gf)
{
	struct gxp_dev *gxp = gf->gxp;
	struct kci_vmbox vmbox = { .client_id = gf->vm.pasid };

	if (!gf->active)
		return;
	/* The MCU answers or cancels the client's commands before it lets go */
	if (gxp_kci_send_data(gxp, GCIP_KCI_RELEASE_VMBOX, &vmbox, sizeof(vmbox)))
		dev_warn(gxp->dev, "MCU kept client %u\n", gf->vm.pasid);
	client_set_vid(gxp, gf->vm.pasid, 0);
	gf->active = false;
}

/**
 * gxp_client_open() - set a client up, on an MCU kept running for it
 * @gf: the client, its address space made
 *
 * Return: 0 on success, or a negative errno.
 */
int gxp_client_open(struct gxp_file *gf)
{
	struct gxp_dev *gxp = gf->gxp;
	int ret;

	ret = ida_alloc_max(&gxp->slices, GXP_SHARED_SLICES - 1, GFP_KERNEL);
	if (ret < 0)
		return ret == -ENOSPC ? -EBUSY : ret;
	gf->slice = ret;
	gf->first_open = true;

	ret = client_map_dsp(gf);
	if (!ret) {
		guard(mutex)(&gxp->clients_lock);
		ret = client_activate(gf);
		if (!ret)
			gxp->clients[gf->vm.pasid] = gf;
	}
	if (ret) {
		client_unmap_dsp(gf);
		ida_free(&gxp->slices, gf->slice);
	}
	return ret;
}

/**
 * gxp_clients_restore() - tell a restarted MCU of the clients open across its stop
 * @gxp: the DSP, its MCU just started
 *
 * Across system sleep the block goes down with clients open; the MCU starts
 * again knowing none of them.
 */
void gxp_clients_restore(struct gxp_dev *gxp)
{
	int i;

	guard(mutex)(&gxp->clients_lock);
	for (i = 1; i <= GXP_MAX_CLIENTS; i++) {
		struct gxp_file *gf = gxp->clients[i];

		if (!gf)
			continue;
		gf->active = false;
		if (client_activate(gf))
			dev_warn(gxp->dev, "client %d not restored\n", i);
	}
}

/**
 * gxp_client_close() - take a client down, before its address space goes
 * @gf: the client
 */
void gxp_client_close(struct gxp_file *gf)
{
	struct gxp_dev *gxp = gf->gxp;
	int i;

	scoped_guard(mutex, &gxp->clients_lock) {
		client_deactivate(gf);
		gxp->clients[gf->vm.pasid] = NULL;
	}

	/* Answers still to come are dropped as they arrive */
	scoped_guard(spinlock_irqsave, &gxp->job_lock) {
		for (i = 0; i < GXP_MAX_JOBS; i++) {
			struct gxp_job *job = &gxp->jobs[i];

			if (job->file != gf)
				continue;
			if (job->done)
				memset(job, 0, sizeof(*job));
			else
				job->file = ERR_PTR(-ENOENT);
		}
	}

	client_unmap_dsp(gf);
	ida_free(&gxp->slices, gf->slice);
}

int gxp_ioctl_set_properties(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct gxp_dev *gxp = to_gxp_dev(drm);
	struct drm_gxp_set_properties *args = data;

	BUILD_BUG_ON(sizeof(args->data) != GXP_PROPERTIES_SIZE);
	memcpy(gxp->props, args->data, sizeof(gxp->props));
	gxp->props_set = true;

	/* The MCU runs, its clients holding it up; it gets them again at its next start */
	return gxp_kci_send_data(gxp, GCIP_KCI_SET_DEVICE_PROPERTIES, gxp->props,
				 sizeof(gxp->props));
}

/* A free slot for a command's additional info; with job_lock held */
static int job_slot(struct gxp_dev *gxp)
{
	int i;

	for (i = 0; i < GXP_MAX_JOBS; i++)
		if (!gxp->jobs[i].file)
			return i;
	return -EBUSY;
}

int gxp_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct gxp_dev *gxp = to_gxp_dev(drm);
	struct gxp_file *gf = file->driver_priv;
	struct drm_gxp_submit *args = data;
	struct gxp_mbox *uci = &gxp->uci;
	struct uci_info *info;
	struct uci_cmd *cmd;
	u32 head;
	int slot;

	BUILD_BUG_ON(sizeof(struct uci_cmd) != 64 || sizeof(struct uci_info) != 80);
	if (args->flags & ~DRM_GXP_SUBMIT_NULL || args->pad || args->reserved)
		return -EINVAL;
	if (!gf->active)
		return -ENODEV;

	guard(spinlock_irqsave)(&gxp->job_lock);
	head = FIELD_GET(MBOX_CMD_HEAD, readl(uci->regs + MBOX_CMD_HEAD_RESP_TAIL));
	if (head == (uci->cmd_tail ^ UCI_WRAP))
		return -EBUSY;
	slot = job_slot(gxp);
	if (slot < 0)
		return slot;

	info = gxp->mcu + GXP_MCU_UCI_INFO + slot * GXP_MCU_UCI_INFO_SLOT;
	memset(info, 0, sizeof(*info));
	info->root_offset = offsetof(struct uci_info, root);
	info->root.object_size = sizeof(info->root);
	info->root.in_fences_offset = sizeof(info->root);
	info->root.out_fences_offset = sizeof(info->root);
	info->root.timeout_ms = args->timeout_ms;
	info->root.runtime_info_offset = sizeof(info->root);
	info->root.mid_in_fence_fds_offset = sizeof(info->root);
	info->root.mid_in_fence_ids_offset = sizeof(info->root);
	info->root.mid_out_fence_fds_offset = sizeof(info->root);
	info->root.mid_out_fence_ids_offset = sizeof(info->root);

	cmd = gxp->mcu + uci->cmd + (uci->cmd_tail & (UCI_WRAP - 1)) * sizeof(*cmd);
	memset(cmd, 0, sizeof(*cmd));
	cmd->seq = ++gxp->uci_seq;
	cmd->info_addr = mcu_addr(GXP_MCU_UCI_INFO + slot * GXP_MCU_UCI_INFO_SLOT);
	cmd->info_size = sizeof(*info);
	cmd->client_id = gf->vm.pasid;
	cmd->type = args->flags & DRM_GXP_SUBMIT_NULL ? UCI_NULL_COMMAND : UCI_CORE_COMMAND;
	memcpy(cmd->command, args->command, sizeof(cmd->command));

	gxp->jobs[slot] = (struct gxp_job) { .file = gf, .seq = cmd->seq };
	args->job_id = cmd->seq;

	/* The command and its info before the index that hands them over */
	wmb();
	uci->cmd_tail = gcip_queue_inc(uci->cmd_tail, UCI_QUEUE_SIZE, UCI_WRAP);
	writel(FIELD_PREP(MBOX_CMD_TAIL, uci->cmd_tail) |
	       FIELD_PREP(MBOX_RESP_HEAD, uci->resp_head),
	       uci->regs + MBOX_CMD_TAIL_RESP_HEAD);
	writel(MBOX_INT_DOORBELL, uci->regs + MBOX_INTGR0);

	return 0;
}

/* The client's job @id, answered or not; with job_lock held */
static struct gxp_job *job_find(struct gxp_dev *gxp, struct gxp_file *gf, u64 id)
{
	int i;

	for (i = 0; i < GXP_MAX_JOBS; i++)
		if (gxp->jobs[i].file == gf && gxp->jobs[i].seq == id)
			return &gxp->jobs[i];
	return NULL;
}

static bool job_answered(struct gxp_dev *gxp, struct gxp_file *gf, u64 id)
{
	struct gxp_job *job;

	guard(spinlock_irqsave)(&gxp->job_lock);
	job = job_find(gxp, gf, id);
	return !job || job->done;
}

int gxp_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct gxp_dev *gxp = to_gxp_dev(drm);
	struct gxp_file *gf = file->driver_priv;
	struct drm_gxp_wait *args = data;
	struct gxp_job *job;
	long timeout;

	if (args->pad || args->reserved)
		return -EINVAL;

	timeout = drm_timeout_abs_to_jiffies(args->timeout_ns);
	timeout = wait_event_interruptible_timeout(gxp->job_wq,
						   job_answered(gxp, gf, args->job_id), timeout);
	if (timeout < 0)
		return timeout;

	guard(spinlock_irqsave)(&gxp->job_lock);
	job = job_find(gxp, gf, args->job_id);
	if (!job)
		return -ENOENT;
	if (!job->done)
		return -ETIME;
	args->code = job->code;
	memcpy(args->result, job->result, sizeof(args->result));
	memset(job, 0, sizeof(*job));

	return 0;
}

irqreturn_t gxp_uci_irq(int irq, void *data)
{
	struct gxp_dev *gxp = data;
	struct gxp_mbox *uci = &gxp->uci;
	u32 bits, tail;
	bool woke = false;

	if (!READ_ONCE(gxp->powered))
		return IRQ_NONE;
	bits = readl(uci->regs + MBOX_INTMSR1);
	if (!bits)
		return IRQ_NONE;
	writel(bits, uci->regs + MBOX_INTCR1);
	if (!(bits & MBOX_INT_DOORBELL))
		return IRQ_HANDLED;

	scoped_guard(spinlock_irqsave, &gxp->job_lock) {
		tail = FIELD_GET(MBOX_RESP_TAIL, readl(uci->regs + MBOX_CMD_HEAD_RESP_TAIL));
		/* The answers after the index that hands them over */
		rmb();
		while (uci->resp_head != tail) {
			const struct uci_resp *resp = gxp->mcu + uci->resp +
				(uci->resp_head & (UCI_WRAP - 1)) * sizeof(*resp);
			int i;

			for (i = 0; i < GXP_MAX_JOBS; i++) {
				struct gxp_job *job = &gxp->jobs[i];

				if (!job->file || job->done || job->seq != resp->seq)
					continue;
				if (IS_ERR(job->file)) {
					/* Its client is gone */
					memset(job, 0, sizeof(*job));
				} else {
					job->code = resp->code;
					memcpy(job->result, resp->result, sizeof(job->result));
					job->done = true;
					woke = true;
				}
				break;
			}
			uci->resp_head = gcip_queue_inc(uci->resp_head, UCI_QUEUE_SIZE, UCI_WRAP);
		}
		writel(FIELD_PREP(MBOX_CMD_TAIL, uci->cmd_tail) |
		       FIELD_PREP(MBOX_RESP_HEAD, uci->resp_head),
		       uci->regs + MBOX_CMD_TAIL_RESP_HEAD);
	}
	if (woke)
		wake_up_all(&gxp->job_wq);

	return IRQ_HANDLED;
}
