// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google EdgeTPU: clients and their commands
 *
 * Each open accel device is a client of the firmware, with an address space
 * of its own (see edgetpu_gem.c) and a context in the firmware, which the
 * firmware schedules against the others. Clients' commands go through the
 * VII mailbox, a pair of queues like the KCI's that all clients share; the
 * firmware tells them apart by the client ID in each command, which is the
 * client's PASID, and answers each with a response carrying the command's
 * sequence number. The firmware does the scheduling, so each client gets a
 * scheduler of its own, whose credits are the commands the firmware takes
 * from one client at once.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/dma-resv.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/sizes.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>
#include <drm/drm_timeout.h>
#include <drm/edgetpu_accel.h>

#include "edgetpu.h"

/* Where the VII queues live in the shared region, past the KCI's */
#define VII_CMD_OFFSET			0xc0000
#define VII_RESP_OFFSET			0xc1000
/* Room for every client's credits, so the queue cannot fill */
#define VII_QUEUE_SIZE			64

/* The firmware's own limit; an inference can take this long */
#define VII_TIMEOUT			msecs_to_jiffies(120000)

/* A client fault, and a firmware crash, as the firmware reports them */
#define RKCI_CLIENT_FATAL_ERROR		5
#define RKCI_FIRMWARE_CRASH		7

struct vii_cmd {
	u64 seq;
	u16 code;
	u8 priority;
	u8 reserved0[5];
	u64 dma_address;
	u32 dma_size;
	u32 dma_flags;
	u8 reserved1[8];
	u32 client_id;
	u8 qos_class;
	u8 cluster_mask;
	u8 atomic;
	u8 reserved2;
} __packed;

struct vii_resp {
	u64 seq;
	u16 code;
	s8 cluster;
	u8 reserved;
	u32 client_id;
	u64 retval;
} __packed;

/* What ALLOCATE_VMBOX tells the firmware about a client */
struct kci_vmbox {
	u32 client_id;
	u8 reserved_cores;
	u8 vcid;
	u8 first_open;
	u8 first_party;
	u8 reserved[56];
} __packed;

static_assert(sizeof(struct vii_cmd) == 48);
static_assert(sizeof(struct vii_resp) == 24);
static_assert(sizeof(struct kci_vmbox) == 64);
static_assert(VII_QUEUE_SIZE >= EDGETPU_MAX_CLIENTS * EDGETPU_VII_CREDITS);
static_assert(VII_QUEUE_SIZE * sizeof(struct vii_cmd) <= VII_RESP_OFFSET - VII_CMD_OFFSET);

/**
 * struct edgetpu_job - a command for the firmware
 * @base: scheduler job
 * @ef: the client
 * @cmd: the command
 * @in_bos: buffers it reads
 * @out_bos: buffers it writes
 * @in_bo_count: entries in @in_bos
 * @out_bo_count: entries in @out_bos
 * @done_fence: signalled when the firmware answers
 * @node: in &edgetpu_file.in_flight while the firmware has it
 * @desc_bo: the buffer the command points at, for the capture, or NULL
 * @desc_offset: where in it
 * @id: its ID in its client
 */
struct edgetpu_job {
	struct drm_sched_job base;
	struct edgetpu_file *ef;
	struct vii_cmd cmd;
	struct drm_gem_object **in_bos;
	struct drm_gem_object **out_bos;
	u32 in_bo_count;
	u32 out_bo_count;
	struct dma_fence *done_fence;
	struct list_head node;
	struct drm_gem_object *desc_bo;
	u64 desc_offset;
	u64 id;
};

#define to_edgetpu_job(job)	container_of(job, struct edgetpu_job, base)

static struct vii_cmd *vii_cmds(struct edgetpu_dev *etdev)
{
	return etdev->shared + VII_CMD_OFFSET;
}

static struct vii_resp *vii_resps(struct edgetpu_dev *etdev)
{
	return etdev->shared + VII_RESP_OFFSET;
}

/* Empty queues, before each firmware start */
void edgetpu_vii_setup(struct edgetpu_dev *etdev)
{
	edgetpu_mbox_setup(etdev->vii, etdev->shared_tpu + VII_CMD_OFFSET,
			   etdev->shared_tpu + VII_RESP_OFFSET, VII_QUEUE_SIZE);
	etdev->vii_tail = 0;
	etdev->vii_head = 0;
}

/* Capture the buffer a command points at */
static void job_dump_payload(struct edgetpu_job *job, bool rx)
{
	struct vii_cmd *cmd = &job->cmd;

	if (!cmd->dma_address || !cmd->dma_size)
		return;
	edgetpu_dump_payload(job->ef->etdev, EDGETPU_DUMP_CH_VII, rx, cmd->seq,
			     cmd->client_id, cmd->dma_address, cmd->dma_size, NULL,
			     job->desc_bo ? to_edgetpu_bo(job->desc_bo)->base.sgt : NULL,
			     job->desc_offset);
}

static int vii_push(struct edgetpu_dev *etdev, struct edgetpu_job *job)
{
	void __iomem *vii = etdev->vii;
	struct vii_cmd *cmd = &job->cmd;

	guard(spinlock_irqsave)(&etdev->vii_lock);
	if (readl(vii + MBOX_CMD_HEAD) == (etdev->vii_tail ^ MBOX_WRAP))
		return -EBUSY;

	/* The firmware counts each client's commands from 0 */
	cmd->seq = job->ef->vii_seq++;
	vii_cmds(etdev)[etdev->vii_tail & (MBOX_WRAP - 1)] = *cmd;
	edgetpu_dump_record(etdev, EDGETPU_DUMP_CH_VII, false, cmd, sizeof(*cmd));
	job_dump_payload(job, false);
	/* The command before the index that hands it over */
	wmb();
	etdev->vii_tail = gcip_queue_inc(etdev->vii_tail, VII_QUEUE_SIZE, MBOX_WRAP);
	writel(etdev->vii_tail, vii + MBOX_CMD_TAIL);
	writel(1, vii + MBOX_CMD_DOORBELL_SET);

	return 0;
}

/* Complete a job the firmware has, or had */
/* Complete a job the firmware has, or had, with its answer */
static void job_complete(struct edgetpu_job *job, u16 code, s8 cluster, u64 retval)
{
	struct edgetpu_file *ef = job->ef;
	struct edgetpu_result *res = &ef->results[job->id % EDGETPU_RESULTS];

	lockdep_assert_held(&ef->fence_lock);

	list_del_init(&job->node);
	if (res->job_id == job->id) {
		res->code = code;
		res->cluster = cluster;
		res->retval = retval;
		res->done = true;
	}
	switch (code) {
	case 0:
		break;
	case DRM_EDGETPU_CODE_TIMEOUT:
		dma_fence_set_error(job->done_fence, -ETIMEDOUT);
		break;
	case DRM_EDGETPU_CODE_CANCELED:
		dma_fence_set_error(job->done_fence, -ECANCELED);
		break;
	default:
		dma_fence_set_error(job->done_fence, -EIO);
		break;
	}
	dma_fence_signal_locked(job->done_fence);
	wake_up_all(&ef->result_wq);
}

static void client_fail_all(struct edgetpu_file *ef, u16 code)
{
	struct edgetpu_job *job, *next;

	guard(spinlock_irqsave)(&ef->fence_lock);
	list_for_each_entry_safe(job, next, &ef->in_flight, node)
		job_complete(job, code, -1, 0);
}

static void vii_handle_resp(struct edgetpu_dev *etdev, const struct vii_resp *resp)
{
	u32 pasid = resp->client_id & 0xffff;
	struct edgetpu_file *ef;
	struct edgetpu_job *job;

	lockdep_assert_held(&etdev->vii_lock);
	ef = pasid <= EDGETPU_MAX_CLIENTS ? etdev->clients[pasid] : NULL;
	if (!ef)
		return;

	/* A response for a job given up on finds nothing */
	guard(spinlock)(&ef->fence_lock);
	list_for_each_entry(job, &ef->in_flight, node) {
		if (job->cmd.seq == resp->seq) {
			if (resp->code)
				drm_dbg(&etdev->drm, "command %u failed: %u (%llu)\n",
					job->cmd.code, resp->code, resp->retval);
			job_dump_payload(job, true);
			job_complete(job, resp->code, resp->cluster, resp->retval);
			return;
		}
	}
}

irqreturn_t edgetpu_vii_irq(int irq, void *data)
{
	struct edgetpu_dev *etdev = data;
	void __iomem *vii = etdev->vii;
	unsigned int count = 0;
	u32 tail;

	if (!READ_ONCE(etdev->powered) || !readl(vii + MBOX_RESP_DOORBELL_STATUS))
		return IRQ_NONE;
	writel(1, vii + MBOX_RESP_DOORBELL_CLEAR);

	guard(spinlock_irqsave)(&etdev->vii_lock);
	tail = readl(vii + MBOX_RESP_TAIL);
	/* The responses after the index that hands them over */
	rmb();
	while (etdev->vii_head != tail) {
		struct vii_resp resp = vii_resps(etdev)[etdev->vii_head & (MBOX_WRAP - 1)];

		edgetpu_dump_record(etdev, EDGETPU_DUMP_CH_VII, true, &resp, sizeof(resp));
		vii_handle_resp(etdev, &resp);
		etdev->vii_head = gcip_queue_inc(etdev->vii_head, VII_QUEUE_SIZE, MBOX_WRAP);
		count++;
	}
	writel(etdev->vii_head, vii + MBOX_RESP_HEAD);
	/* The firmware waits for this before refilling a busy queue */
	if (count >= VII_QUEUE_SIZE / 2)
		writel(1, vii + MBOX_CMD_DOORBELL_SET);

	return IRQ_HANDLED;
}

/**
 * edgetpu_vii_rkci() - act on a firmware request about clients
 * @etdev: the TPU
 * @code: the request
 * @client_id: the client it concerns, where there is one
 *
 * Return: true if the request was about clients.
 */
bool edgetpu_vii_rkci(struct edgetpu_dev *etdev, u16 code, u32 client_id)
{
	u32 pasid = client_id & 0xffff;
	unsigned int i;

	guard(spinlock_irqsave)(&etdev->vii_lock);
	switch (code) {
	case RKCI_CLIENT_FATAL_ERROR:
		dev_err(etdev->dev, "client %u faulted\n", pasid);
		if (pasid <= EDGETPU_MAX_CLIENTS && etdev->clients[pasid])
			client_fail_all(etdev->clients[pasid], DRM_EDGETPU_CODE_FAULT);
		return true;
	case RKCI_FIRMWARE_CRASH:
		dev_err(etdev->dev, "firmware crashed\n");
		for (i = 0; i <= EDGETPU_MAX_CLIENTS; i++)
			if (etdev->clients[i])
				client_fail_all(etdev->clients[i], DRM_EDGETPU_CODE_FAULT);
		return true;
	}
	return false;
}

static const char *edgetpu_fence_get_driver_name(struct dma_fence *fence)
{
	return "edgetpu";
}

static const char *edgetpu_fence_get_timeline_name(struct dma_fence *fence)
{
	return "edgetpu-client";
}

static const struct dma_fence_ops edgetpu_fence_ops = {
	.get_driver_name = edgetpu_fence_get_driver_name,
	.get_timeline_name = edgetpu_fence_get_timeline_name,
};

static struct dma_fence *edgetpu_job_run(struct drm_sched_job *sched_job)
{
	struct edgetpu_job *job = to_edgetpu_job(sched_job);
	struct edgetpu_file *ef = job->ef;
	struct edgetpu_dev *etdev = ef->etdev;
	struct dma_fence *fence;
	int ret;

	if (unlikely(sched_job->s_fence->finished.error))
		return NULL;
	if (!READ_ONCE(etdev->fw_running))
		return ERR_PTR(-ENODEV);

	fence = kzalloc_obj(*fence);
	if (!fence)
		return ERR_PTR(-ENOMEM);
	dma_fence_init(fence, &edgetpu_fence_ops, &ef->fence_lock, ef->fence_context,
		       ++ef->seq);
	dma_fence_put(job->done_fence);
	job->done_fence = dma_fence_get(fence);
	job->cmd.client_id = ef->vm.pasid;

	scoped_guard(spinlock_irqsave, &ef->fence_lock)
		list_add_tail(&job->node, &ef->in_flight);
	ret = vii_push(etdev, job);
	if (ret) {
		scoped_guard(spinlock_irqsave, &ef->fence_lock)
			list_del_init(&job->node);
		dma_fence_put(job->done_fence);
		job->done_fence = NULL;
		dma_fence_put(fence);
		return ERR_PTR(ret);
	}

	return fence;
}

/*
 * The firmware has not answered. Nothing in this client's context can be
 * trusted to finish, and nothing outside it is at risk, so its commands are
 * failed and the client carries on; a late answer matches nothing.
 */
static enum drm_gpu_sched_stat edgetpu_job_timedout(struct drm_sched_job *bad)
{
	struct edgetpu_job *job = to_edgetpu_job(bad);
	struct edgetpu_file *ef = job->ef;

	drm_err(&ef->etdev->drm, "command %u of client %u timed out\n",
		job->cmd.code, ef->vm.pasid);

	drm_sched_stop(&ef->sched, bad);
	client_fail_all(ef, DRM_EDGETPU_CODE_TIMEOUT);
	drm_sched_start(&ef->sched, 0);

	return DRM_GPU_SCHED_STAT_RESET;
}

static void edgetpu_job_cancel(struct drm_sched_job *sched_job)
{
	struct edgetpu_job *job = to_edgetpu_job(sched_job);

	guard(spinlock_irqsave)(&job->ef->fence_lock);
	if (!list_empty(&job->node))
		job_complete(job, DRM_EDGETPU_CODE_CANCELED, -1, 0);
}

static void edgetpu_job_put_bos(struct drm_gem_object **bos, u32 count)
{
	u32 i;

	if (!bos)
		return;
	for (i = 0; i < count; i++)
		drm_gem_object_put(bos[i]);
	kvfree(bos);
}

static void edgetpu_job_free(struct drm_sched_job *sched_job)
{
	struct edgetpu_job *job = to_edgetpu_job(sched_job);

	drm_sched_job_cleanup(sched_job);
	dma_fence_put(job->done_fence);
	if (job->desc_bo)
		drm_gem_object_put(job->desc_bo);
	edgetpu_job_put_bos(job->in_bos, job->in_bo_count);
	edgetpu_job_put_bos(job->out_bos, job->out_bo_count);
	kfree(job);
}

static const struct drm_sched_backend_ops edgetpu_sched_ops = {
	.run_job = edgetpu_job_run,
	.timedout_job = edgetpu_job_timedout,
	.cancel_job = edgetpu_job_cancel,
	.free_job = edgetpu_job_free,
};

static void client_set_vid(struct edgetpu_dev *etdev, u32 pasid, u32 vid)
{
	unsigned int i;

	/* The TPU's streams for this client go through its VM */
	for (i = 0; i < EDGETPU_MAX_SSMTS; i++) {
		if (!etdev->ssmt[i])
			continue;
		writel(vid, etdev->ssmt[i] + EDGETPU_SSMT_READ_VID(pasid));
		writel(vid, etdev->ssmt[i] + EDGETPU_SSMT_WRITE_VID(pasid));
	}
}

/**
 * edgetpu_client_activate() - give a client a context in running firmware
 * @ef: the client
 * @first: the firmware has not seen the client before
 *
 * Return: 0 on success, or a negative errno.
 */
int edgetpu_client_activate(struct edgetpu_file *ef, bool first)
{
	struct edgetpu_dev *etdev = ef->etdev;
	struct kci_vmbox vmbox = {
		.client_id = ef->vm.pasid,
		.vcid = ef->vcid,
		.first_open = first,
		/* As Google's runtime registers its clients */
		.first_party = 1,
	};

	struct edgetpu_vm *vm = &ef->vm;
	int ret;

	client_set_vid(etdev, vm->pasid, vm->pasid);

	ret = edgetpu_kci_send_data(etdev, GCIP_KCI_ALLOCATE_VMBOX, &vmbox,
				    sizeof(vmbox));
	if (ret)
		return ret;

	/*
	 * Giving the firmware a client resets the client's IOMMU context, so
	 * the client's page table goes in afterwards, every time.
	 */
	if (vm->attached)
		iommu_detach_device_pasid(vm->domain, etdev->dev, vm->pasid);
	ret = iommu_attach_device_pasid(vm->domain, etdev->dev, vm->pasid, NULL);
	vm->attached = !ret;

	return ret;
}

static void client_deactivate(struct edgetpu_file *ef)
{
	struct edgetpu_dev *etdev = ef->etdev;
	struct kci_vmbox vmbox = { .client_id = ef->vm.pasid };

	if (READ_ONCE(etdev->fw_running) &&
	    edgetpu_kci_send_data(etdev, GCIP_KCI_RELEASE_VMBOX, &vmbox, sizeof(vmbox)))
		drm_warn(&etdev->drm, "firmware kept client %u\n", ef->vm.pasid);
	client_set_vid(etdev, ef->vm.pasid, 0);
}

static int client_vm_init(struct edgetpu_file *ef)
{
	struct edgetpu_dev *etdev = ef->etdev;
	struct edgetpu_vm *vm = &ef->vm;
	struct iommu_domain *domain;
	u64 start, end;
	int ret;

	domain = iommu_paging_domain_alloc(etdev->dev);
	if (IS_ERR(domain))
		return PTR_ERR(domain);

	ret = ida_alloc_range(&etdev->pasids, 1, EDGETPU_MAX_CLIENTS, GFP_KERNEL);
	if (ret < 0)
		goto err_free;
	vm->pasid = ret;

	start = max(domain->geometry.aperture_start, EDGETPU_VA_START);
	end = min(domain->geometry.aperture_end + 1, EDGETPU_VA_END);
	drm_mm_init(&vm->mm, start, end - start);
	mutex_init(&vm->lock);
	vm->domain = domain;

	return 0;

err_free:
	iommu_domain_free(domain);
	/* Out of PASIDs is out of clients */
	return ret == -ENOSPC ? -EBUSY : ret;
}

static void client_vm_fini(struct edgetpu_file *ef)
{
	struct edgetpu_dev *etdev = ef->etdev;
	struct edgetpu_vm *vm = &ef->vm;

	if (vm->attached)
		iommu_detach_device_pasid(vm->domain, etdev->dev, vm->pasid);
	vm->attached = false;
	ida_free(&etdev->pasids, vm->pasid);
	drm_mm_takedown(&vm->mm);
	mutex_destroy(&vm->lock);
	iommu_domain_free(vm->domain);
}

/**
 * edgetpu_client_open() - set a client up, on a TPU kept running for it
 * @ef: the client
 *
 * Return: 0 on success, or a negative errno.
 */
int edgetpu_client_open(struct edgetpu_file *ef)
{
	struct edgetpu_dev *etdev = ef->etdev;
	struct drm_gpu_scheduler *sched = &ef->sched;
	struct drm_sched_init_args args = {
		.ops = &edgetpu_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = EDGETPU_VII_CREDITS,
		.timeout = VII_TIMEOUT,
		.name = "edgetpu",
		.dev = etdev->dev,
	};
	int ret;

	spin_lock_init(&ef->fence_lock);
	INIT_LIST_HEAD(&ef->in_flight);
	init_waitqueue_head(&ef->result_wq);
	ef->fence_context = dma_fence_context_alloc(1);

	guard(mutex)(&etdev->clients_lock);
	ret = client_vm_init(ef);
	if (ret)
		return ret;

	ret = ida_alloc_range(&etdev->vcids, EDGETPU_FIRST_VCID,
			      EDGETPU_NUM_VCIDS - 1, GFP_KERNEL);
	if (ret < 0)
		goto err_vm;
	ef->vcid = ret;

	ret = drm_sched_init(sched, &args);
	if (ret)
		goto err_vcid;
	ret = drm_sched_entity_init(&ef->entity, DRM_SCHED_PRIORITY_NORMAL, &sched, 1, NULL);
	if (ret)
		goto err_sched;

	ret = edgetpu_client_activate(ef, true);
	if (ret)
		goto err_entity;
	scoped_guard(spinlock_irqsave, &etdev->vii_lock)
		etdev->clients[ef->vm.pasid] = ef;

	return 0;

err_entity:
	client_set_vid(etdev, ef->vm.pasid, 0);
	drm_sched_entity_destroy(&ef->entity);
err_sched:
	drm_sched_fini(sched);
err_vcid:
	ida_free(&etdev->vcids, ef->vcid);
err_vm:
	client_vm_fini(ef);
	return ret;
}

/**
 * edgetpu_client_close() - tear a client down
 * @ef: the client
 *
 * Its handles are closed by now, so nothing is mapped in its context.
 */
void edgetpu_client_close(struct edgetpu_file *ef)
{
	struct edgetpu_dev *etdev = ef->etdev;

	drm_sched_entity_destroy(&ef->entity);

	guard(mutex)(&etdev->clients_lock);
	client_deactivate(ef);
	scoped_guard(spinlock_irqsave, &etdev->vii_lock)
		etdev->clients[ef->vm.pasid] = NULL;
	/* Fails what the firmware still had */
	drm_sched_fini(&ef->sched);
	ida_free(&etdev->vcids, ef->vcid);
	client_vm_fini(ef);
}

static int job_add_implicit_deps(struct drm_gem_object **bos, u32 count,
				 struct drm_sched_job *job, bool write)
{
	u32 i;
	int ret;

	for (i = 0; i < count; i++) {
		ret = dma_resv_reserve_fences(bos[i]->resv, 1);
		if (ret)
			return ret;
		ret = drm_sched_job_add_implicit_dependencies(job, bos[i], write);
		if (ret)
			return ret;
	}
	return 0;
}

static void job_attach_fences(struct drm_gem_object **bos, u32 count,
			      struct dma_fence *fence, enum dma_resv_usage usage)
{
	u32 i;

	for (i = 0; i < count; i++)
		dma_resv_add_fence(bos[i]->resv, fence, usage);
}

/* Queue the job; *@done gets a reference to its finished fence */
static int job_push(struct edgetpu_job *job, struct dma_fence **done)
{
	struct drm_gem_object **bos;
	struct ww_acquire_ctx ctx;
	u32 count;
	int ret;

	if (check_add_overflow(job->in_bo_count, job->out_bo_count, &count))
		return -EINVAL;
	bos = kvmalloc_array(count, sizeof(*bos), GFP_KERNEL);
	if (!bos)
		return -ENOMEM;
	memcpy(bos, job->in_bos, job->in_bo_count * sizeof(*bos));
	memcpy(bos + job->in_bo_count, job->out_bos, job->out_bo_count * sizeof(*bos));

	ret = drm_gem_lock_reservations(bos, count, &ctx);
	if (ret)
		goto out;

	drm_sched_job_arm(&job->base);
	ret = job_add_implicit_deps(job->in_bos, job->in_bo_count, &job->base, false);
	if (!ret)
		ret = job_add_implicit_deps(job->out_bos, job->out_bo_count, &job->base, true);
	if (!ret) {
		/* Taken before the push, which hands the job to the scheduler */
		*done = dma_fence_get(&job->base.s_fence->finished);
		job_attach_fences(job->in_bos, job->in_bo_count, *done, DMA_RESV_USAGE_READ);
		job_attach_fences(job->out_bos, job->out_bo_count, *done, DMA_RESV_USAGE_WRITE);
		drm_sched_entity_push_job(&job->base);
	}

	drm_gem_unlock_reservations(bos, count, &ctx);
out:
	kvfree(bos);
	return ret;
}

int edgetpu_ioctl_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct edgetpu_file *ef = file->driver_priv;
	struct drm_edgetpu_submit *args = data;
	struct drm_syncobj *out_sync = NULL;
	struct dma_fence *done;
	struct edgetpu_job *job;
	u32 i, handle;
	int ret;

	if (args->out_syncobj) {
		out_sync = drm_syncobj_find(file, args->out_syncobj);
		if (!out_sync)
			return -ENOENT;
	}

	job = kzalloc_obj(*job);
	if (!job) {
		ret = -ENOMEM;
		goto out_sync;
	}
	job->ef = ef;
	INIT_LIST_HEAD(&job->node);
	static_assert(sizeof(job->cmd) == sizeof(args->command));
	memcpy(&job->cmd, args->command, sizeof(job->cmd));

	ret = drm_sched_job_init(&job->base, &ef->entity, 1, NULL, file->client_id);
	if (ret) {
		kfree(job);
		goto out_sync;
	}
	if (job->cmd.dma_address && job->cmd.dma_size)
		job->desc_bo = edgetpu_vm_find_bo(&ef->vm, job->cmd.dma_address,
						  job->cmd.dma_size, &job->desc_offset);

	ret = drm_gem_objects_lookup(file, u64_to_user_ptr(args->in_bo_handles),
				     args->in_bo_handle_count, &job->in_bos);
	if (ret)
		goto err_job;
	job->in_bo_count = args->in_bo_handle_count;
	ret = drm_gem_objects_lookup(file, u64_to_user_ptr(args->out_bo_handles),
				     args->out_bo_handle_count, &job->out_bos);
	if (ret)
		goto err_job;
	job->out_bo_count = args->out_bo_handle_count;

	for (i = 0; i < args->in_syncobj_count; i++) {
		if (get_user(handle, (u32 __user *)u64_to_user_ptr(args->in_syncobjs) + i)) {
			ret = -EFAULT;
			goto err_job;
		}
		ret = drm_sched_job_add_syncobj_dependency(&job->base, file, handle, 0);
		if (ret)
			goto err_job;
	}

	job->id = atomic64_inc_return(&ef->next_job_id);
	scoped_guard(spinlock_irqsave, &ef->fence_lock)
		ef->results[job->id % EDGETPU_RESULTS] = (struct edgetpu_result) {
			.job_id = job->id,
		};
	args->job_id = job->id;

	ret = job_push(job, &done);
	if (ret)
		goto err_job;

	if (out_sync)
		drm_syncobj_replace_fence(out_sync, done);
	dma_fence_put(done);
	goto out_sync;

err_job:
	drm_sched_job_cleanup(&job->base);
	if (job->desc_bo)
		drm_gem_object_put(job->desc_bo);
	edgetpu_job_put_bos(job->in_bos, job->in_bo_count);
	edgetpu_job_put_bos(job->out_bos, job->out_bo_count);
	kfree(job);
out_sync:
	if (out_sync)
		drm_syncobj_put(out_sync);
	return ret;
}

/* The answer to job @id: 1 if it is in, 0 if not yet, -ENOENT if it is gone */
static int job_result(struct edgetpu_file *ef, u64 id, struct edgetpu_result *out)
{
	struct edgetpu_result *res = &ef->results[id % EDGETPU_RESULTS];

	guard(spinlock_irqsave)(&ef->fence_lock);
	if (res->job_id != id)
		return -ENOENT;
	if (!res->done)
		return 0;
	*out = *res;
	return 1;
}

int edgetpu_ioctl_wait(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct edgetpu_file *ef = file->driver_priv;
	struct drm_edgetpu_wait *args = data;
	unsigned long timeout = drm_timeout_abs_to_jiffies(args->timeout_ns);
	struct edgetpu_result res;
	long ret;
	int state;

	if (memchr_inv(args->pad, 0, sizeof(args->pad)))
		return -EINVAL;
	if (!args->job_id || args->job_id > atomic64_read(&ef->next_job_id))
		return -EINVAL;

	ret = wait_event_interruptible_timeout(ef->result_wq,
					       (state = job_result(ef, args->job_id, &res)),
					       timeout);
	if (ret < 0)
		return ret;
	if (!state)
		return timeout ? -ETIMEDOUT : -EBUSY;
	if (state < 0)
		return state;

	args->code = res.code;
	args->cluster = res.cluster;
	args->retval = res.retval;
	return 0;
}
