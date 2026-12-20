// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GXP: mailboxes and the kernel control interface (KCI)
 *
 * The host and the DSP's MCU talk through mailbox blocks outside the DSP.
 * Each carries a pair of circular queues in the MCU's carveout, a command
 * queue the host fills and a response queue the MCU fills. Where the queues
 * are is in a descriptor in memory the mailbox points at; the queue indices,
 * which carry a wrap bit so that a full queue is told apart from an empty
 * one, are packed two to a register, and each side rings the other with an
 * interrupt bit. The MCU sees the same block 64 KiB further up.
 *
 * On the KCI, responses match commands by sequence number; one with the top
 * bit of its number set is a request from the MCU instead.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/sizes.h>
#include <linux/string.h>

#include "gxp.h"
#include "gxp_regs.h"

#define MBOX_QUEUE_SIZE			1024
#define MBOX_WRAP			BIT(15)

#define KCI_TIMEOUT			msecs_to_jiffies(5000)
/* The interface version the driver speaks, which EXCHANGE_INFO carries */
#define KCI_INTERFACE_VERSION		((1 << 16) | 33)

/* Requests from the MCU that want an acknowledgment, besides GCIP_RKCI_PM_QOS_BTS */
#define RKCI_TELEMETRY			4
#define RKCI_CLIENT_FATAL_ERROR		5
#define RKCI_COHERENT_FABRIC_QOS	6

struct mbox_desc {
	u64 cmd;
	u64 resp;
	u32 cmd_size;
	u32 resp_size;
} __packed;

static u32 mbox_inc(u32 index)
{
	return gcip_queue_inc(index, MBOX_QUEUE_SIZE, MBOX_WRAP);
}

static u32 mcu_addr(u32 offset)
{
	return GXP_MCU_BASE + offset;
}

/**
 * gxp_mbox_setup() - point a mailbox at empty queues, before the MCU starts
 * @gxp: the DSP
 * @mbox: the mailbox, its queues placed
 */
void gxp_mbox_setup(struct gxp_dev *gxp, struct gxp_mbox *mbox)
{
	struct mbox_desc *desc = gxp->mcu + mbox->desc;

	desc->cmd = mcu_addr(mbox->cmd);
	desc->resp = mcu_addr(mbox->resp);
	desc->cmd_size = MBOX_QUEUE_SIZE;
	desc->resp_size = MBOX_QUEUE_SIZE;
	/* The descriptor before the mailbox points at it */
	wmb();
	writel(mcu_addr(mbox->desc), mbox->regs + MBOX_DESCRIPTOR_ADDR);
	writel(0, mbox->regs + MBOX_CMD_TAIL_RESP_HEAD);
	writel(0, mbox->regs + MBOX_CMD_HEAD_RESP_TAIL);
	writel(1, mbox->regs + MBOX_STATUS);
	mbox->cmd_tail = 0;
	mbox->resp_head = 0;
}

/* The host's two indices share a register */
static void mbox_write_indices(struct gxp_mbox *mbox)
{
	writel(FIELD_PREP(MBOX_CMD_TAIL, mbox->cmd_tail) |
	       FIELD_PREP(MBOX_RESP_HEAD, mbox->resp_head),
	       mbox->regs + MBOX_CMD_TAIL_RESP_HEAD);
}

static struct gcip_kci_cmd *kci_cmds(struct gxp_dev *gxp)
{
	return gxp->mcu + gxp->kci.cmd;
}

static struct gcip_kci_resp *kci_resps(struct gxp_dev *gxp)
{
	return gxp->mcu + gxp->kci.resp;
}

static u64 kci_push(struct gxp_dev *gxp, u64 seq, u16 code, u64 addr, u32 size, u32 flags)
{
	struct gxp_mbox *kci = &gxp->kci;
	struct gcip_kci_cmd *cmd;
	unsigned long irqflags;

	spin_lock_irqsave(&gxp->cmd_lock, irqflags);
	if (!seq)
		seq = ++gxp->seq;
	cmd = &kci_cmds(gxp)[kci->cmd_tail & (MBOX_WRAP - 1)];
	cmd->seq = seq;
	cmd->code = code;
	cmd->addr = addr;
	cmd->size = size;
	cmd->flags = flags;
	/* The command before the index that hands it over */
	wmb();
	kci->cmd_tail = mbox_inc(kci->cmd_tail);
	mbox_write_indices(kci);
	writel(MBOX_INT_DOORBELL, kci->regs + MBOX_INTGR0);
	spin_unlock_irqrestore(&gxp->cmd_lock, irqflags);

	return seq;
}

/**
 * gxp_kci_send() - send a command and wait for its response
 * @gxp: the DSP
 * @code: command code
 * @addr: MCU address of the command's buffer, or 0
 * @size: its size
 * @flags: the command's flags word
 *
 * Return: 0 when the MCU answers with success, -ETIMEDOUT when it does not
 * answer, -EIO when it answers with an error.
 */
static int kci_send_locked(struct gxp_dev *gxp, u16 code, u64 addr, u32 size, u32 flags)
{
	int ret;

	lockdep_assert_held(&gxp->wait_lock);
	reinit_completion(&gxp->resp_done);
	WRITE_ONCE(gxp->wait_seq, gxp->seq + 1);
	kci_push(gxp, 0, code, addr, size, flags);
	if (!wait_for_completion_timeout(&gxp->resp_done, KCI_TIMEOUT))
		ret = -ETIMEDOUT;
	else
		ret = gxp->resp_code ? -EIO : 0;
	WRITE_ONCE(gxp->wait_seq, 0);

	if (ret)
		dev_err(gxp->dev, "KCI command %u failed: %d (code %u, boot stage %#x)\n",
			code, ret, gxp->resp_code, readl(gxp->aur + GXP_MCU_BOOT_STAGE));
	return ret;
}

int gxp_kci_send(struct gxp_dev *gxp, u16 code, u64 addr, u32 size, u32 flags)
{
	guard(mutex)(&gxp->wait_lock);
	return kci_send_locked(gxp, code, addr, size, flags);
}

/**
 * gxp_kci_send_data() - send a command with data and wait for its response
 * @gxp: the DSP
 * @code: command code
 * @data: the command's data, copied to where the MCU reads it
 * @size: its size, at most a page
 *
 * Return: as gxp_kci_send().
 */
int gxp_kci_send_data(struct gxp_dev *gxp, u16 code, const void *data, u32 size)
{
	if (WARN_ON(size > GXP_MCU_KCI_DATA_SIZE))
		return -EINVAL;

	guard(mutex)(&gxp->wait_lock);
	memcpy(gxp->mcu + GXP_MCU_KCI_DATA, data, size);
	return kci_send_locked(gxp, code, mcu_addr(GXP_MCU_KCI_DATA), size, 0);
}

/* A request from the MCU; acknowledge the ones that want it */
static void kci_handle_rkci(struct gxp_dev *gxp, const struct gcip_kci_resp *resp)
{
	switch (resp->code) {
	case GCIP_RKCI_PM_QOS_BTS:
		gcip_bus_rkci(&gxp->bus, resp->retval);
		fallthrough;
	case RKCI_TELEMETRY:
	case RKCI_CLIENT_FATAL_ERROR:
	case RKCI_COHERENT_FABRIC_QOS:
		kci_push(gxp, resp->seq, GCIP_KCI_RKCI_ACK, 0, 0, 0);
		break;
	default:
		dev_warn(gxp->dev, "MCU request %u (%u, %#x)\n", resp->code, resp->value,
			 resp->retval);
		break;
	}
}

irqreturn_t gxp_kci_irq(int irq, void *data)
{
	struct gxp_dev *gxp = data;
	struct gxp_mbox *kci = &gxp->kci;
	u32 bits, tail, drained = 0;

	if (!READ_ONCE(gxp->powered))
		return IRQ_NONE;
	bits = readl(kci->regs + MBOX_INTMSR1);
	if (!bits)
		return IRQ_NONE;
	writel(bits, kci->regs + MBOX_INTCR1);
	if (!(bits & MBOX_INT_DOORBELL))
		return IRQ_HANDLED;

	tail = FIELD_GET(MBOX_RESP_TAIL, readl(kci->regs + MBOX_CMD_HEAD_RESP_TAIL));
	/* The responses after the index that hands them over */
	rmb();
	while (kci->resp_head != tail) {
		struct gcip_kci_resp resp = kci_resps(gxp)[kci->resp_head & (MBOX_WRAP - 1)];

		if (resp.seq & GCIP_KCI_RKCI) {
			kci_handle_rkci(gxp, &resp);
		} else if (resp.seq == READ_ONCE(gxp->wait_seq)) {
			gxp->resp_code = resp.code;
			complete(&gxp->resp_done);
		}
		kci->resp_head = mbox_inc(kci->resp_head);
		drained++;
	}
	spin_lock(&gxp->cmd_lock);
	mbox_write_indices(kci);
	/* An MCU that filled the response queue waits to be told there is room */
	if (drained >= MBOX_QUEUE_SIZE / 2)
		writel(MBOX_INT_DOORBELL, kci->regs + MBOX_INTGR0);
	spin_unlock(&gxp->cmd_lock);

	return IRQ_HANDLED;
}

/* Print what the MCU has logged since last time */
void gxp_kci_print_log(struct gxp_dev *gxp)
{
	gcip_log_print(gxp->dev, gxp->mcu + GXP_MCU_LOG, GXP_MCU_LOG_SIZE, "MCU");
}

/**
 * gxp_kci_handshake() - the first exchange after the MCU starts
 * @gxp: the DSP
 *
 * Return: 0 when the MCU runs, or a negative errno.
 */
int gxp_kci_handshake(struct gxp_dev *gxp)
{
	struct gcip_fw_info *info = gxp->mcu + GXP_MCU_KCI_DATA;
	int ret;

	memset(info, 0, sizeof(*info));
	ret = gxp_kci_send(gxp, GCIP_KCI_EXCHANGE_INFO, mcu_addr(GXP_MCU_KCI_DATA),
			   sizeof(*info), KCI_INTERFACE_VERSION);
	if (ret)
		return ret;
	gxp->fw_info = *info;
	/* Builds of the production, test and bootloader kinds */
	if (!gxp->fw_info.flavor || gxp->fw_info.flavor > GCIP_FW_FLAVOR_MAX) {
		dev_err(gxp->dev, "MCU firmware of unknown flavor %u\n", gxp->fw_info.flavor);
		return -EIO;
	}

	/* Its log and trace; it runs without them */
	if (gxp_kci_send(gxp, GCIP_KCI_MAP_LOG_BUFFER, mcu_addr(GXP_MCU_LOG),
			 GXP_MCU_LOG_SIZE, 0))
		dev_warn(gxp->dev, "MCU log not mapped\n");
	if (gxp_kci_send(gxp, GCIP_KCI_MAP_TRACE_BUFFER, mcu_addr(GXP_MCU_TRACE),
			 GXP_MCU_TRACE_SIZE, 0))
		dev_warn(gxp->dev, "MCU trace not mapped\n");

	/* What the runtime said of the device, which the MCU forgets as it stops */
	if (gxp->props_set) {
		ret = gxp_kci_send_data(gxp, GCIP_KCI_SET_DEVICE_PROPERTIES, gxp->props,
					sizeof(gxp->props));
		if (ret)
			return ret;
	}

	return 0;
}
