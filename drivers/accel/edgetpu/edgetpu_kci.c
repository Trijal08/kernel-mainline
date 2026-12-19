// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google EdgeTPU: the kernel control interface (KCI)
 *
 * The KCI is a pair of circular queues in memory shared with the firmware, a
 * command queue the host fills and a response queue the firmware fills, with
 * their indices and doorbells in a mailbox block. Indices carry a wrap bit, so
 * that a full queue is told apart from an empty one. Responses match commands
 * by sequence number; one with the top bit of its number set is a request from
 * the firmware instead.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/sizes.h>

#include "edgetpu.h"

/* Where things live in the shared region */
#define KCI_LOG_OFFSET			0
#define KCI_LOG_SIZE			SZ_64K
#define KCI_CMD_OFFSET			0xa0000
#define KCI_RESP_OFFSET			0xa8000
#define KCI_INFO_OFFSET			0xac000
/* A command's data, for those that send it in a buffer */
#define KCI_DATA_OFFSET			0xb0000
#define KCI_DATA_SIZE			SZ_4K

#define KCI_QUEUE_SIZE			1023
#define KCI_TIMEOUT			msecs_to_jiffies(2000)
#define KCI_RKCI			BIT_ULL(63)
#define RKCI_PM_QOS_BTS_REQUEST		3
/* Its value: minimum INT and MIF rates in MHz, or all ones for no change */
#define RKCI_PM_QOS_INT			GENMASK(31, 16)
#define RKCI_PM_QOS_MIF			GENMASK(15, 0)

struct kci_cmd {
	u64 seq;
	u16 code;
	u16 reserved[3];
	u64 addr;
	u32 size;
	u32 flags;
} __packed;

struct kci_resp {
	u64 seq;
	u16 code;
	u16 value;
	u32 retval;
} __packed;

/* The ring the firmware writes its log to, after a 128-byte header */
struct kci_log_header {
	u32 head;
	u32 size;
	u32 reserved0[14];
	u32 tail;
	u32 dropped;
	u32 reserved1[14];
} __packed;

struct kci_log_entry {
	s16 code;
	u16 length;
	u64 timestamp;
	u16 crc16;
} __packed;

/* The queue index after @index, in a queue of @size elements */
u32 edgetpu_mbox_inc(u32 index, u32 size)
{
	u32 next = (index & (MBOX_WRAP - 1)) + 1;

	return next >= size ? (index & MBOX_WRAP) ^ MBOX_WRAP :
			      (index & MBOX_WRAP) | next;
}

/**
 * edgetpu_mbox_setup() - point a mailbox at empty queues and enable it
 * @mbox: the mailbox
 * @cmd: TPU address of its command queue
 * @resp: TPU address of its response queue
 * @size: elements in each
 */
void edgetpu_mbox_setup(void __iomem *mbox, u32 cmd, u32 resp, u32 size)
{
	writel(0, mbox + MBOX_CONTEXT_ENABLE);
	writel(cmd, mbox + MBOX_CMD_ADDR_LO);
	writel(0, mbox + MBOX_CMD_ADDR_HI);
	writel(size, mbox + MBOX_CMD_SIZE);
	writel(resp, mbox + MBOX_RESP_ADDR_LO);
	writel(0, mbox + MBOX_RESP_ADDR_HI);
	writel(size, mbox + MBOX_RESP_SIZE);
	writel(0, mbox + MBOX_CMD_HEAD);
	writel(0, mbox + MBOX_CMD_TAIL);
	writel(0, mbox + MBOX_RESP_HEAD);
	writel(0, mbox + MBOX_RESP_TAIL);
	writel(1, mbox + MBOX_RESP_DOORBELL_CLEAR);
	writel(1, mbox + MBOX_CMD_DOORBELL_CLEAR);
	writel(1, mbox + MBOX_CMD_DOORBELL_ENABLE);
	writel(1, mbox + MBOX_RESP_DOORBELL_ENABLE);
	writel(1, mbox + MBOX_CONTEXT_ENABLE);
}

static struct kci_cmd *kci_cmds(struct edgetpu_dev *etdev)
{
	return etdev->shared + KCI_CMD_OFFSET;
}

static struct kci_resp *kci_resps(struct edgetpu_dev *etdev)
{
	return etdev->shared + KCI_RESP_OFFSET;
}

/* Empty queues and the log ring, before each firmware start */
void edgetpu_kci_setup(struct edgetpu_dev *etdev)
{
	void __iomem *kci = etdev->kci;
	struct kci_log_header *log = etdev->shared + KCI_LOG_OFFSET;
	u32 cmd = etdev->shared_tpu + KCI_CMD_OFFSET;
	u32 resp = etdev->shared_tpu + KCI_RESP_OFFSET;
	int i;

	memset(etdev->shared, 0, KCI_INFO_OFFSET + sizeof(etdev->fw_info));
	log->size = KCI_LOG_SIZE;

	for (i = 0; i < 4; i++)
		writel(0, kci + MBOX_SPARE(i));
	edgetpu_mbox_setup(kci, cmd, resp, KCI_QUEUE_SIZE);
	/* The version of this interface the driver speaks */
	writel(1, kci + MBOX_SPARE(0));

	etdev->cmd_tail = 0;
	etdev->resp_head = 0;
}

/* Capture the data a command points at, which is in the shared region */
static void kci_dump_payload(struct edgetpu_dev *etdev, bool rx, u64 seq, u64 addr, u32 size)
{
	u64 off = addr - etdev->shared_tpu;
	const void *vaddr = NULL;

	if (addr >= etdev->shared_tpu && off <= etdev->shared_size &&
	    size <= etdev->shared_size - off)
		vaddr = etdev->shared + off;
	edgetpu_dump_payload(etdev, EDGETPU_DUMP_CH_KCI, rx, seq, 0, addr, size, vaddr,
			     NULL, 0);
}

static u64 kci_push(struct edgetpu_dev *etdev, u64 seq, u16 code, u64 addr, u32 size)
{
	struct kci_cmd *cmd;
	unsigned long flags;

	spin_lock_irqsave(&etdev->cmd_lock, flags);
	if (!seq)
		seq = ++etdev->seq;
	cmd = &kci_cmds(etdev)[etdev->cmd_tail & (MBOX_WRAP - 1)];
	cmd->seq = seq;
	cmd->code = code;
	cmd->addr = addr;
	cmd->size = size;
	cmd->flags = 0;
	edgetpu_dump_record(etdev, EDGETPU_DUMP_CH_KCI, false, cmd, sizeof(*cmd));
	if (addr && size) {
		kci_dump_payload(etdev, false, seq, addr, size);
		/* The firmware answers in it too */
		etdev->kci_dump_seq = seq;
		etdev->kci_dump_addr = addr;
		etdev->kci_dump_size = size;
	}
	/* The command before the index that hands it over */
	wmb();
	etdev->cmd_tail = edgetpu_mbox_inc(etdev->cmd_tail, KCI_QUEUE_SIZE);
	writel(etdev->cmd_tail, etdev->kci + MBOX_CMD_TAIL);
	writel(1, etdev->kci + MBOX_CMD_DOORBELL_SET);
	spin_unlock_irqrestore(&etdev->cmd_lock, flags);

	return seq;
}

static int kci_send_locked(struct edgetpu_dev *etdev, u16 code, u64 addr, u32 size)
{
	int ret;

	lockdep_assert_held(&etdev->wait_lock);
	reinit_completion(&etdev->resp_done);
	WRITE_ONCE(etdev->wait_seq, etdev->seq + 1);
	kci_push(etdev, 0, code, addr, size);
	if (!wait_for_completion_timeout(&etdev->resp_done, KCI_TIMEOUT))
		ret = -ETIMEDOUT;
	else
		ret = etdev->resp_code ? -EIO : 0;
	WRITE_ONCE(etdev->wait_seq, 0);

	if (ret)
		dev_err(etdev->dev, "KCI command %u failed: %d (code %u, stage %#x)\n",
			code, ret, etdev->resp_code, readl(etdev->kci + MBOX_SPARE(1)));
	return ret;
}

/**
 * edgetpu_kci_send() - send a command and wait for its response
 * @etdev: the TPU
 * @code: command code
 * @addr: TPU address of the command's buffer, or 0
 * @size: its size
 *
 * Return: 0 when the firmware answers with success, -ETIMEDOUT when it does
 * not answer, -EIO when it answers with an error.
 */
int edgetpu_kci_send(struct edgetpu_dev *etdev, u16 code, u64 addr, u32 size)
{
	int ret;

	mutex_lock(&etdev->wait_lock);
	ret = kci_send_locked(etdev, code, addr, size);
	mutex_unlock(&etdev->wait_lock);

	return ret;
}

/**
 * edgetpu_kci_send_data() - send a command with data and wait for its response
 * @etdev: the TPU
 * @code: command code
 * @data: the command's data, copied to where the firmware can read it
 * @size: its size
 *
 * Return: as edgetpu_kci_send().
 */
int edgetpu_kci_send_data(struct edgetpu_dev *etdev, u16 code, const void *data,
			  u32 size)
{
	int ret;

	if (WARN_ON(size > KCI_DATA_SIZE))
		return -EINVAL;

	mutex_lock(&etdev->wait_lock);
	memcpy(etdev->shared + KCI_DATA_OFFSET, data, size);
	ret = kci_send_locked(etdev, code, etdev->shared_tpu + KCI_DATA_OFFSET, size);
	mutex_unlock(&etdev->wait_lock);

	return ret;
}

/* A request from the firmware; acknowledge the ones that want it */
static void kci_handle_rkci(struct edgetpu_dev *etdev, const struct kci_resp *resp)
{
	switch (resp->code) {
	case RKCI_PM_QOS_BTS_REQUEST:
		/*
		 * The firmware asks for the memory rate the work it is about
		 * to run needs; without it, inference runs at a fraction of
		 * its speed.
		 */
		if (resp->retval != U32_MAX)
			edgetpu_set_bus(etdev,
					FIELD_GET(RKCI_PM_QOS_INT, resp->retval) * 1000,
					FIELD_GET(RKCI_PM_QOS_MIF, resp->retval) * 1000);
		kci_push(etdev, resp->seq, KCI_CODE_RKCI_ACK, 0, 0);
		break;
	default:
		if (!edgetpu_vii_rkci(etdev, resp->code, resp->retval))
			dev_warn(etdev->dev, "firmware request %u (%u, %u)\n", resp->code,
				 resp->value, resp->retval);
		break;
	}
}

irqreturn_t edgetpu_kci_irq(int irq, void *data)
{
	struct edgetpu_dev *etdev = data;
	void __iomem *kci = etdev->kci;
	u32 tail;

	if (!READ_ONCE(etdev->powered) || !readl(kci + MBOX_RESP_DOORBELL_STATUS))
		return IRQ_NONE;
	writel(1, kci + MBOX_RESP_DOORBELL_CLEAR);

	tail = readl(kci + MBOX_RESP_TAIL);
	/* The responses after the index that hands them over */
	rmb();
	while (etdev->resp_head != tail) {
		struct kci_resp resp = kci_resps(etdev)[etdev->resp_head & (MBOX_WRAP - 1)];

		edgetpu_dump_record(etdev, EDGETPU_DUMP_CH_KCI, true, &resp, sizeof(resp));
		if (etdev->kci_dump_size && resp.seq == etdev->kci_dump_seq) {
			kci_dump_payload(etdev, true, resp.seq, etdev->kci_dump_addr,
					 etdev->kci_dump_size);
			etdev->kci_dump_size = 0;
		}

		if (resp.seq & KCI_RKCI) {
			kci_handle_rkci(etdev, &resp);
		} else if (resp.seq == READ_ONCE(etdev->wait_seq)) {
			etdev->resp_code = resp.code;
			complete(&etdev->resp_done);
		}
		etdev->resp_head = edgetpu_mbox_inc(etdev->resp_head, KCI_QUEUE_SIZE);
	}
	writel(etdev->resp_head, kci + MBOX_RESP_HEAD);

	return IRQ_HANDLED;
}

/* Copy @len bytes out of the log ring from its head, wrapping */
static void kci_log_copy(struct kci_log_header *log, void *dst, u32 len)
{
	u8 *ring = (u8 *)(log + 1);
	u32 size = log->size - sizeof(*log);
	u32 first = min(len, size - log->head);

	memcpy(dst, ring + log->head, first);
	memcpy(dst + first, ring, len - first);
	log->head = (log->head + len) % size;
}

/* Print what the firmware has logged since last time */
void edgetpu_kci_print_log(struct edgetpu_dev *etdev)
{
	struct kci_log_header *log = etdev->shared + KCI_LOG_OFFSET;
	u32 size = KCI_LOG_SIZE - sizeof(*log);
	struct kci_log_entry entry;
	char text[256];

	while (log->head != log->tail && log->head < size && log->tail < size) {
		kci_log_copy(log, &entry, sizeof(entry));
		if (!entry.length || entry.length > size - sizeof(entry)) {
			log->head = log->tail;
			break;
		}
		if (entry.length >= sizeof(text)) {
			log->head = (log->head + entry.length) % size;
			continue;
		}
		kci_log_copy(log, text, entry.length);
		text[entry.length] = '\0';
		dev_info(etdev->dev, "firmware: %s", strim(text));
	}
}

/* The first exchange after the firmware starts, which proves it runs */
int edgetpu_kci_handshake(struct edgetpu_dev *etdev)
{
	struct edgetpu_fw_info *info = etdev->shared + KCI_INFO_OFFSET;
	int ret;

	ret = edgetpu_kci_send(etdev, KCI_CODE_EXCHANGE_INFO,
			       etdev->shared_tpu + KCI_INFO_OFFSET, sizeof(*info));
	if (ret)
		return ret;
	etdev->fw_info = *info;
	/* Builds of the production, test and bootloader kinds */
	if (!etdev->fw_info.flavor || etdev->fw_info.flavor > 4) {
		dev_err(etdev->dev, "firmware of unknown flavor %u\n", etdev->fw_info.flavor);
		return -EIO;
	}

	/* Its log; the firmware runs without one */
	if (edgetpu_kci_send(etdev, KCI_CODE_MAP_LOG_BUFFER,
			     etdev->shared_tpu + KCI_LOG_OFFSET, KCI_LOG_SIZE))
		dev_warn(etdev->dev, "firmware log not mapped\n");

	return 0;
}
