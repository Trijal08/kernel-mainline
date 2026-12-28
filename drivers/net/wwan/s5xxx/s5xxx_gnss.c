// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 GNSS receiver boot
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 */

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/reset-controller.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "s5xxx.h"

/* The first reply after a boot of the modem 5400 takes much longer */
#define GNSS_REPLY_TIMEOUT	msecs_to_jiffies(5000)

#define GNSS_RESTART_TRIES	5
#define GNSS_RESTART_DELAY_MS	(10 * MSEC_PER_SEC)

#define GNSS_INIT_COUNT		3
#define GNSS_STATUS_ROUNDS	2

#define GNSS_CMD_INIT		0x0201
#define GNSS_CMD_POWER_ON	0x0202
#define GNSS_CMD_ASSERT_RESET	0x0203
#define GNSS_CMD_RELEASE_RESET	0x0204
#define GNSS_CMD_LOAD		0x0e05
#define GNSS_CMD_CONTROL	0x0e09

/*
 * A reply is the low byte of the command, the number of bytes that follow, a
 * status and data. The data of GNSS_CMD_INIT is the number of boots.
 */
#define GNSS_REPLY_HDR_SIZE	2
#define GNSS_REPLY_MIN_SIZE	(GNSS_REPLY_HDR_SIZE + 1)
#define GNSS_REPLY_INIT_SIZE	(GNSS_REPLY_HDR_SIZE + 2)

/* First argument of GNSS_CMD_CONTROL, the second is 0 if there is no name */
#define GNSS_CONTROL_START	0x00020020
#define  GNSS_CONTROL_START_ARG	0x60000001
#define GNSS_CONTROL_STOP	0x01020000
#define GNSS_CONTROL_STATUS1	0x00240000
#define GNSS_CONTROL_STATUS2	0x00230000

/* The configuration is a part of the image and starts with its own size */
struct s5xxx_gnss_image {
	__le32 magic;
	__le32 config_size;
};

struct s5xxx_gnss_cmd {
	__le16 cmd;
	__le32 args[3];
} __packed;

static void s5xxx_gnss_accept(struct s5xxx_modem *sm, int error)
{
	lockdep_assert_held(&sm->gnss_rx_lock);

	sm->gnss_error = error;
	sm->gnss_waiting = false;
	complete(&sm->gnss_reply);
}

/*
 * Without @skb, there was no memory for a reply. It is not known to which
 * command it belongs, so fail the one that waits.
 */
void s5xxx_gnss_rx(struct s5xxx_modem *sm, const struct sk_buff *skb)
{
	unsigned int len;

	guard(spinlock)(&sm->gnss_rx_lock);

	if (!sm->gnss_waiting) {
		/* This ends the wait in s5xxx_gnss_reset() for a late reply */
		if (sm->gnss_late) {
			sm->gnss_late--;
			complete(&sm->gnss_reply);
		}
		return;
	}

	if (!skb) {
		s5xxx_gnss_accept(sm, -ENOMEM);
		return;
	}

	if (skb->data[0] != sm->gnss_cmd) {
		dev_warn_ratelimited(sm->dev, "Unexpected GNSS reply\n");
		return;
	}

	/*
	 * Replies come in order and each boot starts with GNSS_CMD_INIT, so
	 * with the reply to another command, there are no earlier ones left
	 */
	if (sm->gnss_cmd != (GNSS_CMD_INIT & 0xff))
		sm->gnss_late = 0;

	if (skb->len < GNSS_REPLY_MIN_SIZE) {
		s5xxx_gnss_accept(sm, -EPROTO);
		return;
	}

	len = GNSS_REPLY_HDR_SIZE + skb->data[1];
	if (len < GNSS_REPLY_MIN_SIZE || len > skb->len) {
		s5xxx_gnss_accept(sm, -EPROTO);
		return;
	}
	sm->gnss_status = skb->data[2];

	if (sm->gnss_cmd == (GNSS_CMD_INIT & 0xff) && !sm->gnss_status) {
		if (len < GNSS_REPLY_INIT_SIZE) {
			s5xxx_gnss_accept(sm, -EPROTO);
			return;
		}
		sm->gnss_boots = skb->data[3];
	}

	s5xxx_gnss_accept(sm, 0);
}

static int s5xxx_gnss_send(struct s5xxx_modem *sm, const void *cmd, u32 len)
{
	const u8 *id = cmd;
	int ret;

	/* A crash completes this too, so check the state only afterwards */
	scoped_guard(spinlock, &sm->gnss_rx_lock) {
		reinit_completion(&sm->gnss_reply);
		sm->gnss_cmd = *id;
		sm->gnss_waiting = true;
	}

	if (READ_ONCE(sm->state) == S5XXX_STATE_ONLINE)
		ret = s5xxx_ring_send(&sm->rings[S5XXX_RING_RAW],
				      S5XXX_CH_GNSS_BOOT, &sm->gnss_seq,
				      S5XXX_FRAME_SINGLE, cmd, len);
	else
		ret = -ENODEV;
	if (!ret)
		wait_for_completion_timeout(&sm->gnss_reply,
					    GNSS_REPLY_TIMEOUT);

	guard(spinlock)(&sm->gnss_rx_lock);
	if (ret) {
		/* Any reply was a late one, as this command was not sent */
		if (!sm->gnss_waiting && sm->gnss_late)
			sm->gnss_late--;
		sm->gnss_waiting = false;
		return ret;
	}

	if (!sm->gnss_waiting)
		return sm->gnss_error;

	sm->gnss_waiting = false;
	if (READ_ONCE(sm->state) != S5XXX_STATE_ONLINE)
		return -ENODEV;

	sm->gnss_pending = true;
	sm->gnss_late++;

	return -ETIMEDOUT;
}

/* Not for GNSS_CMD_CONTROL, see s5xxx_gnss_control() */
static int s5xxx_gnss_send_check(struct s5xxx_modem *sm, const void *cmd,
				 u32 len)
{
	int ret;

	ret = s5xxx_gnss_send(sm, cmd, len);
	if (ret)
		return ret;

	if (sm->gnss_status) {
		dev_err(sm->dev, "GNSS command %#x failed: %u\n",
			sm->gnss_cmd, sm->gnss_status);
		return -EIO;
	}

	return 0;
}

static int s5xxx_gnss_cmd(struct s5xxx_modem *sm, u16 cmd)
{
	__le16 msg = cpu_to_le16(cmd);

	return s5xxx_gnss_send_check(sm, &msg, sizeof(msg));
}

static int s5xxx_gnss_load(struct s5xxx_modem *sm, u32 addr, const void *data,
			   u32 size)
{
	struct s5xxx_gnss_cmd msg = {
		.cmd = cpu_to_le16(GNSS_CMD_LOAD),
		.args = { cpu_to_le32(addr), 0, cpu_to_le32(size) },
	};

	memcpy_toio(sm->ipc + S5XXX_IPC_GNSS, data, size);

	return s5xxx_gnss_send_check(sm, &msg, sizeof(msg));
}

/*
 * The replies to all requests of GNSS_CMD_CONTROL look the same, as they only
 * repeat the low byte of the command.
 */
static int s5xxx_gnss_control(struct s5xxx_modem *sm, u32 arg0, u32 arg1)
{
	struct s5xxx_gnss_cmd msg = {
		.cmd = cpu_to_le16(GNSS_CMD_CONTROL),
		.args = { cpu_to_le32(arg0), cpu_to_le32(arg1), 0 },
	};

	return s5xxx_gnss_send(sm, &msg, sizeof(msg));
}

static int s5xxx_gnss_reset(struct s5xxx_modem *sm)
{
	unsigned int count;
	unsigned int i;
	int ret;

	/* The modem does not echo @gnss_seq, so wait for a late reply first */
	if (sm->gnss_pending) {
		wait_for_completion_timeout(&sm->gnss_reply,
					    GNSS_REPLY_TIMEOUT);
		sm->gnss_pending = false;
	}

	/*
	 * Replies to earlier commands can be taken for the first ones. The
	 * count starts again with the reply to a command that is not
	 * GNSS_CMD_INIT, or with the next boot of the modem. Do not limit it,
	 * or the number of boots can be that of an old reply.
	 */
	scoped_guard(spinlock, &sm->gnss_rx_lock)
		count = GNSS_INIT_COUNT + sm->gnss_late;

	for (i = 0; i < count; i++) {
		ret = s5xxx_gnss_cmd(sm, GNSS_CMD_INIT);
		if (ret)
			return ret;
	}

	/*
	 * The modem crashes if a running receiver is reset. A receiver that
	 * hangs does not stop, but can be reset.
	 */
	if (sm->gnss_boots)
		ret = s5xxx_gnss_control(sm, GNSS_CONTROL_STOP, 0);
	else
		ret = s5xxx_gnss_cmd(sm, GNSS_CMD_POWER_ON);
	if (ret)
		return ret;

	ret = s5xxx_gnss_cmd(sm, GNSS_CMD_ASSERT_RESET);
	if (ret)
		return ret;

	return s5xxx_gnss_cmd(sm, GNSS_CMD_RELEASE_RESET);
}

/* The vendor's daemon sends the same requests, also the repeated ones */
static int s5xxx_gnss_start(struct s5xxx_modem *sm, void *data, u32 size)
{
	static const u32 status_seq[] = {
		GNSS_CONTROL_STATUS1,
		GNSS_CONTROL_STATUS2,
		GNSS_CONTROL_STATUS2,
	};
	struct s5xxx_gnss_image *image = data;
	const void *config = &image->config_size;
	u32 config_size;
	unsigned int round, i;
	int ret;

	if (size < sizeof(*image))
		return -EINVAL;

	config_size = le32_to_cpu(image->config_size);
	if (config_size < sizeof(image->config_size) ||
	    config_size > size - sizeof(image->magic))
		return -EINVAL;

	const struct firmware *fw __free(firmware) = NULL;

	ret = s5xxx_request_optional(sm, S5XXX_FILE_GNSS_CONFIG, &fw);
	if (!ret) {
		if (fw->size != config_size ||
		    memcmp(fw->data, config, sizeof(image->config_size)))
			return -EINVAL;
		config = fw->data;
	} else if (ret != -ENOENT) {
		return ret;
	}

	ret = s5xxx_gnss_reset(sm);
	if (ret)
		return ret;

	ret = s5xxx_gnss_load(sm, 0, data, size);
	if (ret)
		return ret;

	ret = s5xxx_gnss_load(sm, sizeof(image->magic), config, config_size);
	if (ret)
		return ret;

	ret = s5xxx_gnss_control(sm, GNSS_CONTROL_START,
				 GNSS_CONTROL_START_ARG);
	if (ret)
		return ret;

	for (round = 0; round < GNSS_STATUS_ROUNDS; round++) {
		for (i = 0; i < ARRAY_SIZE(status_seq); i++) {
			ret = s5xxx_gnss_control(sm, status_seq[i], 0);
			if (ret)
				return ret;

			/* Even if it works, only GNSS_CONTROL_START has 1 */
			if (sm->gnss_status) {
				dev_err(sm->dev,
					"The GNSS receiver did not start\n");
				return -EIO;
			}
		}
	}

	return 0;
}

static int s5xxx_gnss_boot_locked(struct s5xxx_modem *sm, bool force)
{
	int ret;

	lockdep_assert_held(&sm->gnss_lock);

	/* Its driver can try again when the modem is up */
	if (READ_ONCE(sm->state) != S5XXX_STATE_ONLINE)
		return -EAGAIN;

	if (sm->gnss_booted && !force)
		return 0;

	void *data __free(kvfree) = kvmalloc(S5XXX_IPC_GNSS_SIZE, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	sm->gnss_booted = false;

	ret = s5xxx_read_file(sm, S5XXX_FILE_GNSS, data, S5XXX_IPC_GNSS_SIZE,
			      0);
	if (ret >= 0)
		ret = s5xxx_gnss_start(sm, data, ret);

	/* The modem can crash at any time, also after the last reply */
	if (READ_ONCE(sm->state) != S5XXX_STATE_ONLINE)
		ret = -EAGAIN;
	sm->gnss_booted = !ret;

	return ret;
}

static int s5xxx_gnss_boot(struct s5xxx_modem *sm, bool force)
{
	guard(mutex)(&sm->gnss_lock);
	return s5xxx_gnss_boot_locked(sm, force);
}

static void s5xxx_gnss_work(struct work_struct *work)
{
	struct s5xxx_modem *sm = container_of(to_delayed_work(work),
					      struct s5xxx_modem, gnss_work);
	int ret;

	guard(mutex)(&sm->gnss_lock);
	if (!sm->gnss_restart)
		return;

	ret = s5xxx_gnss_boot_locked(sm, false);
	sm->gnss_restart = ret != 0;

	/* After a crash, the next boot of the modem starts this again */
	if (!ret || READ_ONCE(sm->state) != S5XXX_STATE_ONLINE)
		return;

	dev_warn(sm->dev, "Failed to restart GNSS: %d\n", ret);
	if (++sm->gnss_tries < GNSS_RESTART_TRIES)
		queue_delayed_work(system_freezable_wq, &sm->gnss_work,
				   msecs_to_jiffies(GNSS_RESTART_DELAY_MS));
}

/* Start the receiver again if it ran before, even if nobody has it open */
void s5xxx_gnss_restart(struct s5xxx_modem *sm)
{
	sm->gnss_tries = 0;
	queue_delayed_work(system_freezable_wq, &sm->gnss_work, 0);
}

static int s5xxx_gnss_rcdev_reset(struct reset_controller_dev *rcdev,
				  unsigned long id)
{
	return s5xxx_gnss_boot(container_of(rcdev, struct s5xxx_modem,
					    gnss_rcdev), true);
}

/* The receiver keeps what it knows about the satellites if it already runs */
static int s5xxx_gnss_rcdev_deassert(struct reset_controller_dev *rcdev,
				     unsigned long id)
{
	return s5xxx_gnss_boot(container_of(rcdev, struct s5xxx_modem,
					    gnss_rcdev), false);
}

/* The caller may turn the supplies off, so do not rely on the firmware */
static int s5xxx_gnss_rcdev_assert(struct reset_controller_dev *rcdev,
				   unsigned long id)
{
	struct s5xxx_modem *sm = container_of(rcdev, struct s5xxx_modem,
					      gnss_rcdev);

	guard(mutex)(&sm->gnss_lock);
	sm->gnss_booted = false;
	sm->gnss_restart = false;

	return 0;
}

/* Asserted means that the receiver has to be booted, not the line level */
static int s5xxx_gnss_rcdev_status(struct reset_controller_dev *rcdev,
				   unsigned long id)
{
	struct s5xxx_modem *sm = container_of(rcdev, struct s5xxx_modem,
					      gnss_rcdev);

	guard(mutex)(&sm->gnss_lock);

	/* After a crash, @gnss_booted is only cleared once the modem is stopped */
	return READ_ONCE(sm->state) != S5XXX_STATE_ONLINE || !sm->gnss_booted;
}

static const struct reset_control_ops s5xxx_gnss_reset_ops = {
	.reset = s5xxx_gnss_rcdev_reset,
	.assert = s5xxx_gnss_rcdev_assert,
	.deassert = s5xxx_gnss_rcdev_deassert,
	.status = s5xxx_gnss_rcdev_status,
};

static int s5xxx_gnss_rcdev_xlate(struct reset_controller_dev *rcdev,
				  const struct of_phandle_args *args)
{
	return 0;
}

/* Called after a change of the state. The receiver is off with the modem. */
void s5xxx_gnss_stop(struct s5xxx_modem *sm)
{
	cancel_delayed_work_sync(&sm->gnss_work);

	guard(mutex)(&sm->gnss_lock);

	scoped_guard(spinlock, &sm->gnss_rx_lock)
		sm->gnss_late = 0;
	sm->gnss_pending = false;
	sm->gnss_restart |= sm->gnss_booted;
	sm->gnss_seq = 0;
	sm->gnss_booted = false;
}

int s5xxx_gnss_init(struct s5xxx_modem *sm)
{
	mutex_init(&sm->gnss_lock);
	spin_lock_init(&sm->gnss_rx_lock);
	init_completion(&sm->gnss_reply);
	INIT_DELAYED_WORK(&sm->gnss_work, s5xxx_gnss_work);

	sm->gnss_rcdev.ops = &s5xxx_gnss_reset_ops;
	sm->gnss_rcdev.owner = THIS_MODULE;
	sm->gnss_rcdev.dev = sm->dev;
	sm->gnss_rcdev.of_node = sm->dev->of_node;
	sm->gnss_rcdev.of_xlate = s5xxx_gnss_rcdev_xlate;
	sm->gnss_rcdev.nr_resets = 1;
	sm->gnss_rcdev.can_sleep = true;

	return devm_reset_controller_register(sm->dev, &sm->gnss_rcdev);
}
