// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google EdgeTPU: a capture of mailbox traffic and mappings, in debugfs
 *
 * gcipdump records every element crossing the KCI and VII mailboxes, both
 * directions, and every buffer mapped for a client, in the container and
 * with the channels Google's driver uses for the same capture, so captures
 * from either driver parse and compare alike. Records are packed back to
 * back, little endian:
 *
 *	[u64 ts_ns][u16 len][u16 tag][len bytes of payload]
 *
 * @ts is CLOCK_BOOTTIME and @tag is (channel << 8) | direction. Channel 0 is
 * the KCI and 1 the VII; direction 0 is host to firmware, 1 firmware to host,
 * and the payload is the queue element as queued. Channel 0xff is mappings,
 * direction 0 map and 1 unmap, with a struct edgetpu_dump_map payload whose
 * PASID is the client the mapping belongs to, the client ID its commands
 * carry; 0 is the firmware's own context.
 *
 * The capture starts at probe and stops when full rather than wrapping, so
 * a session is kept from its start. gcipdump_ctl reads "on used size
 * dropped"; write 1 to restart it, discarding the previous run, or 0 to
 * stop it and keep it.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/debugfs.h>
#include <linux/kstrtox.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <drm/drm_managed.h>

#include "edgetpu.h"

#define DUMP_SIZE		SZ_16M
#define DUMP_REC_HDR		12

/* As Google's driver numbers them */
#define DUMP_TYPE_BUFFER	0
#define DUMP_TYPE_DMABUF	1

struct edgetpu_dump_map {
	__le64 device_address;
	__le64 size;
	__le64 host_address;	/* not known here; always 0 */
	__le32 type;
	__le32 dir;		/* enum dma_data_direction */
	__le32 pasid;
	__le32 reserved;
} __packed;

void edgetpu_dump_record(struct edgetpu_dev *etdev, u8 channel, bool rx,
			 const void *data, size_t len)
{
	struct edgetpu_dump *d = &etdev->dump;
	unsigned long flags;
	size_t need = DUMP_REC_HDR + len;
	u8 *p;

	if (!READ_ONCE(d->on) || !len || len > U16_MAX)
		return;

	spin_lock_irqsave(&d->lock, flags);
	if (d->used + need > DUMP_SIZE) {
		d->dropped++;
		spin_unlock_irqrestore(&d->lock, flags);
		return;
	}
	p = d->buf + d->used;
	put_unaligned_le64(ktime_get_boottime_ns(), p);
	put_unaligned_le16(len, p + 8);
	put_unaligned_le16(((u16)channel << 8) | (rx ? 1 : 0), p + 10);
	memcpy(p + DUMP_REC_HDR, data, len);
	d->used += need;
	spin_unlock_irqrestore(&d->lock, flags);
}

void edgetpu_dump_mapping(struct edgetpu_dev *etdev, u32 pasid, u64 device_address,
			  u64 size, bool imported, bool unmap)
{
	struct edgetpu_dump_map rec = {
		.device_address = cpu_to_le64(device_address),
		.size = cpu_to_le64(size),
		.type = cpu_to_le32(imported ? DUMP_TYPE_DMABUF : DUMP_TYPE_BUFFER),
		.dir = cpu_to_le32(DMA_BIDIRECTIONAL),
		.pasid = cpu_to_le32(pasid),
	};

	edgetpu_dump_record(etdev, EDGETPU_DUMP_CH_MAP, unmap, &rec, sizeof(rec));
}

static ssize_t dump_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct edgetpu_dump *d = file->private_data;

	return simple_read_from_buffer(buf, count, ppos, d->buf, READ_ONCE(d->used));
}

static const struct file_operations dump_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = dump_read,
	.llseek = default_llseek,
};

static ssize_t dump_ctl_read(struct file *file, char __user *buf, size_t count,
			     loff_t *ppos)
{
	struct edgetpu_dump *d = file->private_data;
	char line[64];
	int n;

	n = scnprintf(line, sizeof(line), "%u %zu %u %llu\n", READ_ONCE(d->on) ? 1 : 0,
		      READ_ONCE(d->used), DUMP_SIZE, d->dropped);
	return simple_read_from_buffer(buf, count, ppos, line, n);
}

static ssize_t dump_ctl_write(struct file *file, const char __user *buf, size_t count,
			      loff_t *ppos)
{
	struct edgetpu_dump *d = file->private_data;
	unsigned long flags;
	bool on;
	int ret;

	ret = kstrtobool_from_user(buf, count, &on);
	if (ret)
		return ret;

	spin_lock_irqsave(&d->lock, flags);
	if (on) {
		d->used = 0;
		d->dropped = 0;
	}
	WRITE_ONCE(d->on, on);
	spin_unlock_irqrestore(&d->lock, flags);

	return count;
}

static const struct file_operations dump_ctl_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = dump_ctl_read,
	.write = dump_ctl_write,
	.llseek = default_llseek,
};

/* The buffer lives as long as the files, which go with the DRM device */
static void dump_fini(struct drm_device *drm, void *data)
{
	struct edgetpu_dump *d = data;

	WRITE_ONCE(d->on, false);
	vfree(d->buf);
}

/**
 * edgetpu_dump_init() - start capturing, from before the firmware first runs
 * @etdev: the TPU
 *
 * Without the memory for it there is no capture, and the TPU works anyway.
 *
 * Return: 0, or a negative errno if the cleanup could not be registered.
 */
int edgetpu_dump_init(struct edgetpu_dev *etdev)
{
	struct edgetpu_dump *d = &etdev->dump;

	spin_lock_init(&d->lock);
	d->buf = vmalloc(DUMP_SIZE);
	if (!d->buf)
		return 0;
	WRITE_ONCE(d->on, true);

	debugfs_create_file("gcipdump", 0400, etdev->drm.debugfs_root, d, &dump_fops);
	debugfs_create_file("gcipdump_ctl", 0600, etdev->drm.debugfs_root, d,
			    &dump_ctl_fops);

	return drmm_add_action_or_reset(&etdev->drm, dump_fini, d);
}
