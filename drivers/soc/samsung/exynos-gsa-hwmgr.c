// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GSA hardware manager
 *
 * The GSA authenticates coprocessor firmware over its own mailbox, but the
 * coprocessors' resets and secure IOMMU contexts are in the secure domain: a
 * Trusty application, the GSA hardware manager, starts and stops them. Each
 * coprocessor has its own port on it, with one protocol for all of them.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos-gsa.h>
#include <linux/trusty/trusty_ipc.h>

#define HWMGR_CMD_RESP			BIT(31)
#define HWMGR_CMD_STATE			1
#define HWMGR_CMD_UNLOAD_IMG		2

#define HWMGR_TIMEOUT			msecs_to_jiffies(10000)

static const char *const hwmgr_ports[] = {
	[GSA_HWMGR_TPU] = "com.android.trusty.gsa.hwmgr.tpu",
	[GSA_HWMGR_AOC] = "com.android.trusty.gsa.hwmgr.aoc",
	[GSA_HWMGR_DSP] = "com.android.trusty.gsa.hwmgr.dsp",
};

struct hwmgr_rsp {
	u32 cmd;
	u32 err;
	u32 state;
};

/**
 * struct gsa_hwmgr - a connection to one port of the hardware manager
 * @dev: the device it is for, for messages
 * @port: the port
 * @chan: the channel, connected on first use
 * @lock: serialises requests
 * @reply: completed by a reply or a channel event
 * @rsp: the last reply
 * @rsp_len: its length, or a negative errno
 */
struct gsa_hwmgr {
	struct device *dev;
	const char *port;
	struct tipc_chan *chan;
	struct mutex lock;		/* one request at a time */
	struct completion reply;
	struct hwmgr_rsp rsp;
	int rsp_len;
};

static struct tipc_msg_buf *hwmgr_handle_msg(void *data, struct tipc_msg_buf *rxbuf)
{
	struct gsa_hwmgr *hw = data;
	size_t len = mb_avail_data(rxbuf);

	if (len <= sizeof(hw->rsp)) {
		memcpy(&hw->rsp, mb_get_data(rxbuf, len), len);
		hw->rsp_len = len;
	} else {
		hw->rsp_len = -EMSGSIZE;
	}
	complete(&hw->reply);

	return rxbuf;
}

static void hwmgr_handle_event(void *data, int event)
{
	struct gsa_hwmgr *hw = data;

	complete(&hw->reply);
}

static const struct tipc_chan_ops hwmgr_chan_ops = {
	.handle_msg = hwmgr_handle_msg,
	.handle_event = hwmgr_handle_event,
};

static void hwmgr_disconnect(struct gsa_hwmgr *hw)
{
	if (!hw->chan)
		return;
	tipc_chan_shutdown(hw->chan);
	tipc_chan_destroy(hw->chan);
	hw->chan = NULL;
}

/* Trusty may come up after the consumer probes, so connect on first use */
static int hwmgr_connect(struct gsa_hwmgr *hw)
{
	struct tipc_chan *chan;
	int ret;

	chan = tipc_create_channel(NULL, &hwmgr_chan_ops, hw);
	if (IS_ERR(chan))
		return PTR_ERR(chan);

	reinit_completion(&hw->reply);
	ret = tipc_chan_connect(chan, hw->port);
	if (!ret && !wait_for_completion_timeout(&hw->reply, HWMGR_TIMEOUT))
		ret = -ETIMEDOUT;
	if (ret) {
		tipc_chan_shutdown(chan);
		tipc_chan_destroy(chan);
		return ret;
	}
	hw->chan = chan;

	/* The coprocessor needs the service to come back from hibernation */
	if (!device_link_add(hw->dev, tipc_chan_device(chan),
			     DL_FLAG_AUTOREMOVE_CONSUMER))
		dev_warn(hw->dev, "no link to the hardware manager\n");
	dev_dbg(hw->dev, "connected to %s\n", hw->port);

	return 0;
}

static int hwmgr_send(struct gsa_hwmgr *hw, const u32 *req, size_t req_len)
{
	struct tipc_msg_buf *txbuf;
	int ret;

	if (!hw->chan) {
		ret = hwmgr_connect(hw);
		if (ret) {
			dev_err(hw->dev, "cannot reach %s: %d\n", hw->port, ret);
			return ret;
		}
	}

	txbuf = tipc_chan_get_txbuf_timeout(hw->chan, jiffies_to_msecs(HWMGR_TIMEOUT));
	if (IS_ERR(txbuf))
		return PTR_ERR(txbuf);
	memcpy(mb_put_data(txbuf, req_len), req, req_len);

	hw->rsp_len = -ENOMSG;
	reinit_completion(&hw->reply);
	ret = tipc_chan_queue_msg(hw->chan, txbuf);
	if (ret) {
		tipc_chan_put_txbuf(hw->chan, txbuf);
		hwmgr_disconnect(hw);
	}

	return ret;
}

/* Send a request and wait for its reply, which has at least @len bytes */
static int hwmgr_xchg(struct gsa_hwmgr *hw, const u32 *req, size_t req_len,
		      size_t len)
{
	int ret;

	guard(mutex)(&hw->lock);

	ret = hwmgr_send(hw, req, req_len);
	/* The service closes the channel when it goes away; connect again */
	if (ret == -ESHUTDOWN || ret == -ENOTCONN)
		ret = hwmgr_send(hw, req, req_len);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&hw->reply, HWMGR_TIMEOUT)) {
		hwmgr_disconnect(hw);
		return -ETIMEDOUT;
	}

	if (hw->rsp_len < 0)
		return hw->rsp_len;
	if (hw->rsp_len < len || hw->rsp.cmd != (req[0] | HWMGR_CMD_RESP) || hw->rsp.err)
		return -EIO;

	return 0;
}

/**
 * gsa_hwmgr_state() - have the hardware manager act on a coprocessor
 * @hw: the coprocessor's connection
 * @cmd: the unit's state command, such as &enum gsa_tpu_cmd
 *
 * Return: the unit's state after the command, or a negative errno.
 */
int gsa_hwmgr_state(struct gsa_hwmgr *hw, u32 cmd)
{
	u32 req[] = { HWMGR_CMD_STATE, cmd };
	int ret;

	ret = hwmgr_xchg(hw, req, sizeof(req), sizeof(hw->rsp));

	return ret ?: hw->rsp.state;
}
EXPORT_SYMBOL_GPL(gsa_hwmgr_state);

/**
 * gsa_hwmgr_unload() - have the GSA drop a coprocessor's loaded image
 * @hw: the coprocessor's connection
 *
 * Return: 0 on success, or a negative errno.
 */
int gsa_hwmgr_unload(struct gsa_hwmgr *hw)
{
	u32 req[] = { HWMGR_CMD_UNLOAD_IMG };

	return hwmgr_xchg(hw, req, sizeof(req), offsetof(struct hwmgr_rsp, state));
}
EXPORT_SYMBOL_GPL(gsa_hwmgr_unload);

static void hwmgr_release(void *data)
{
	struct gsa_hwmgr *hw = data;

	hwmgr_disconnect(hw);
	mutex_destroy(&hw->lock);
}

/**
 * devm_gsa_hwmgr_get() - get a connection to the hardware manager
 * @dev: the coprocessor's device
 * @unit: which coprocessor
 *
 * Return: the connection, or an ERR_PTR.
 */
struct gsa_hwmgr *devm_gsa_hwmgr_get(struct device *dev, enum gsa_hwmgr_unit unit)
{
	struct gsa_hwmgr *hw;
	int ret;

	if (unit >= ARRAY_SIZE(hwmgr_ports))
		return ERR_PTR(-EINVAL);

	hw = devm_kzalloc(dev, sizeof(*hw), GFP_KERNEL);
	if (!hw)
		return ERR_PTR(-ENOMEM);
	hw->dev = dev;
	hw->port = hwmgr_ports[unit];
	mutex_init(&hw->lock);
	init_completion(&hw->reply);

	ret = devm_add_action_or_reset(dev, hwmgr_release, hw);

	return ret ? ERR_PTR(ret) : hw;
}
EXPORT_SYMBOL_GPL(devm_gsa_hwmgr_get);

MODULE_DESCRIPTION("Google GSA hardware manager");
MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_LICENSE("GPL");
