// SPDX-License-Identifier: GPL-2.0
/*
 * Touch Bus Negotiator (TBN) for Google Pixel devices.
 *
 * Arbitrates ownership of the touch SPI bus between the AP and the AoC
 * coprocessor, and delivers low-power touch-wake (LPTW) gesture events that
 * AoC detects while it owns the bus.  When the display turns off the touch
 * driver releases the bus to AoC (tbn_release_bus); on resume it reclaims it
 * (tbn_request_bus).  A tap detected by AoC arrives as a TbnLptwEvent over the
 * com.google.tbn_service AoC channel and is handed to the registered callback.
 *
 * Ported from the downstream google-modules/touch touch_bus_negotiator; only
 * the AoC-channel mode (tbn,mode = 2) used by tegu is implemented.  The
 * reference GPIO and MOCK arbitration modes are dropped.
 *
 * Copyright (C) 2021 Google, Inc.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/of_platform.h>
#include <linux/wait.h>

#include <linux/soc/google/aoc.h>

#include "touch_bus_negotiator.h"

#define TBN_MODULE_NAME "touch_bus_negotiator"
#define TBN_AOC_CHANNEL_THREAD_NAME "tbn_aoc_channel"
#define TBN_AOC_READY_TIMEOUT_MS 2000
#define TBN_AOC_SERVICE "com.google.tbn_service"

#undef pr_fmt
#define pr_fmt(fmt) "gti: tbn: " fmt

static struct tbn_context *tbn_context;

/*
 * AoC service access.  Downstream this lives behind an aoc_driver that binds
 * to the service as a device; here the AOC exposes a flat lookup, so the
 * service is resolved once at probe from the google,aoc phandle.
 *
 * The negotiator's kthread wants a blocking read, which the flat API does not
 * offer, so the service doorbell wakes a waitqueue and the read sleeps on it.
 */
static struct aoc_service *tbn_service;
static DECLARE_WAIT_QUEUE_HEAD(tbn_rx_wait);

static void tbn_service_doorbell(struct aoc_service *svc, void *priv)
{
	wake_up_interruptible(&tbn_rx_wait);
}

static bool aoc_tbn_service_ready(void)
{
	return READ_ONCE(tbn_service) != NULL;
}

static ssize_t aoc_tbn_service_write(void *cmd, size_t size)
{
	struct aoc_service *svc = READ_ONCE(tbn_service);

	if (!svc)
		return -ENODEV;

	return aoc_service_write(svc, cmd, size);
}

static ssize_t aoc_tbn_service_read(void *cmd, size_t size)
{
	struct aoc_service *svc = READ_ONCE(tbn_service);
	int ret;

	if (!svc)
		return -ENODEV;

	ret = wait_event_interruptible(tbn_rx_wait,
				       aoc_service_can_read(svc) ||
				       kthread_should_stop());
	if (ret)
		return ret;
	if (kthread_should_stop())
		return -EINTR;

	return aoc_service_read(svc, cmd, size);
}

static void handle_tbn_event_response(struct tbn_context *tbn,
				      struct TbnEventResponse *response);

static int aoc_channel_kthread(void *data)
{
	struct tbn_context *tbn = data;
	struct TbnEventHeader header;
	ssize_t len;
	bool service_ready = false;

	while (!kthread_should_stop()) {
		if (service_ready != aoc_tbn_service_ready()) {
			service_ready = !service_ready;
			pr_info("%s: AOC TBN service is %s.\n",
				__func__, service_ready ? "ready" : "not ready");
		}

		if (!service_ready) {
			msleep(1000);
			continue;
		}

		len = aoc_tbn_service_read(&header, sizeof(header));
		if (len < 0) {
			pr_err("%s: failed to read message, err: %zd\n",
			       __func__, len);
			msleep(1000);
			continue;
		}

		if (kthread_should_stop())
			break;

		if (header.operation == TBN_OPERATION_AOC_RESET) {
			complete_all(&tbn->aoc_ready);
			if (tbn->event_wq)
				queue_work(tbn->event_wq, &tbn->aoc_reset_work);
		} else if (header.operation == TBN_OPERATION_AOC_SEND_LPTW_EVENT) {
			struct TbnLptwEvent *gesture;

			if (len != sizeof(*gesture)) {
				pr_err("%s: Abnormal gesture data length: %zd\n",
				       __func__, len);
				continue;
			}
			gesture = (struct TbnLptwEvent *)&header;
			pr_info("%s: LPTW event, x=%u y=%u major=%u minor=%u angle=%d\n",
				__func__, gesture->x, gesture->y, gesture->major,
				gesture->minor, gesture->angle);
			if (tbn->lptw_event_cb)
				tbn->lptw_event_cb(gesture, tbn->lptw_event_cbdata);
		} else {
			struct TbnEventResponse *resp;

			if (len != sizeof(*resp)) {
				pr_err("%s: Abnormal resp data length: %zd\n",
				       __func__, len);
				continue;
			}
			resp = (struct TbnEventResponse *)&header;
			handle_tbn_event_response(tbn, resp);
		}
	}

	return 0;
}

static void handle_tbn_event_response(struct tbn_context *tbn,
				      struct TbnEventResponse *response)
{
	mutex_lock(&tbn->event_lock);

	if (response->id != tbn->event.id) {
		pr_err("%s: receive wrong response, id: %d, expected id: %d, "
		       "bus_released:%d bus_requested:%d.\n",
		       __func__, response->id, tbn->event.id,
		       completion_done(&tbn->bus_released),
		       completion_done(&tbn->bus_requested));
		goto exit;
	}

	if (response->err != 0) {
		pr_err("%s: send tbn event failed, err %d!\n",
		       __func__, response->err);
		tbn->event_resp.err = response->err;
	} else {
		tbn->event_resp.lptw_triggered = response->lptw_triggered;
	}

	if (response->operation == TBN_OPERATION_AP_REQUEST_BUS)
		complete_all(&tbn->bus_requested);
	else if (response->operation == TBN_OPERATION_AP_RELEASE_BUS)
		complete_all(&tbn->bus_released);
	else
		pr_err("%s: response unknown operation, op: %d!\n",
		       __func__, response->operation);

exit:
	mutex_unlock(&tbn->event_lock);
}

static void send_tbn_event(struct tbn_context *tbn, enum TbnOperation operation)
{
	ssize_t len;
	int retry = 3;

	if (!aoc_tbn_service_ready()) {
		pr_err("%s: AOC TBN service is not ready.\n", __func__);
		return;
	}

	mutex_lock(&tbn->event_lock);

	tbn->event.operation = operation;
	tbn->event.id++;

	while (retry) {
		len = aoc_tbn_service_write(&tbn->event, sizeof(tbn->event));
		if (len == sizeof(tbn->event))
			break;
		pr_err("%s: failed to send TBN event, retry: %d.\n",
		       __func__, retry);
		retry--;
	}

	mutex_unlock(&tbn->event_lock);
}

static int tbn_handshaking(struct tbn_context *tbn, enum TbnOperation operation)
{
	struct completion *wait_for_completion;
	unsigned int timeout;
	const char *msg;
	int ret = 0;

	if (!tbn || tbn->registered_mask == 0) {
		pr_err("%s: tbn is not ready to serve.\n", __func__);
		return -EINVAL;
	}

	if (operation == TBN_OPERATION_AP_REQUEST_BUS) {
		wait_for_completion = &tbn->bus_requested;
		timeout = TBN_REQUEST_BUS_TIMEOUT_MS;
		msg = "request";
	} else if (operation == TBN_OPERATION_AP_RELEASE_BUS) {
		wait_for_completion = &tbn->bus_released;
		timeout = TBN_RELEASE_BUS_TIMEOUT_MS;
		msg = "release";
	} else {
		pr_err("%s: request unknown operation, op: %d.\n",
		       __func__, operation);
		return -EINVAL;
	}

	if (tbn->mode != TBN_MODE_AOC_CHANNEL)
		return -EINVAL;

	if (!wait_for_completion_timeout(&tbn->aoc_ready,
					 msecs_to_jiffies(TBN_AOC_READY_TIMEOUT_MS)))
		pr_warn("%s: AOC has not said that it is ready\n", __func__);

	tbn->event_resp.lptw_triggered = false;
	tbn->event_resp.err = 0;

	reinit_completion(wait_for_completion);

	send_tbn_event(tbn, operation);
	if (wait_for_completion_timeout(wait_for_completion,
					msecs_to_jiffies(timeout)) == 0) {
		pr_err("AP %s bus ... timeout!\n", msg);
		complete_all(wait_for_completion);
		ret = -ETIMEDOUT;
	} else if (tbn->event_resp.err == 0) {
		pr_info("AP %s bus ... SUCCESS!\n", msg);
	} else {
		pr_info("AP %s bus ... failed!\n", msg);
		ret = -EBUSY;
	}

	return ret;
}

static int tbn_impl_request_bus(u32 dev_mask, bool *lptw_triggered)
{
	int ret = 0;

	if (!tbn_context)
		return -ENODEV;

	mutex_lock(&tbn_context->dev_mask_mutex);

	if ((dev_mask & tbn_context->registered_mask) == 0) {
		mutex_unlock(&tbn_context->dev_mask_mutex);
		pr_err("%s: dev_mask %#x is invalid.\n", __func__, dev_mask);
		return -EINVAL;
	}

	if (tbn_context->requested_dev_mask == 0) {
		ret = tbn_handshaking(tbn_context, TBN_OPERATION_AP_REQUEST_BUS);
		if (ret == 0 && lptw_triggered != NULL)
			*lptw_triggered = tbn_context->event_resp.lptw_triggered;
	} else {
		dev_dbg(tbn_context->dev,
			"%s: Bus already requested, requested_dev_mask %#x dev_mask %#x.\n",
			__func__, tbn_context->requested_dev_mask, dev_mask);
	}
	tbn_context->requested_dev_mask |= dev_mask;

	mutex_unlock(&tbn_context->dev_mask_mutex);

	return ret;
}


static int tbn_impl_release_bus(u32 dev_mask)
{
	int ret = 0;

	if (!tbn_context)
		return -ENODEV;

	mutex_lock(&tbn_context->dev_mask_mutex);

	if ((dev_mask & tbn_context->registered_mask) == 0) {
		mutex_unlock(&tbn_context->dev_mask_mutex);
		pr_err("%s: dev_mask %#x is invalid.\n", __func__, dev_mask);
		return -EINVAL;
	}

	if (tbn_context->requested_dev_mask == 0) {
		pr_warn("%s: Bus already released, dev_mask %#x.\n",
			__func__, dev_mask);
		mutex_unlock(&tbn_context->dev_mask_mutex);
		return 0;
	}

	/* Release the bus when the last requested_dev_mask bit releases. */
	if (tbn_context->requested_dev_mask == dev_mask)
		ret = tbn_handshaking(tbn_context, TBN_OPERATION_AP_RELEASE_BUS);
	else
		dev_dbg(tbn_context->dev,
			"%s: Bus is still in use, requested_dev_mask %#x dev_mask %#x.\n",
			__func__, tbn_context->requested_dev_mask, dev_mask);

	tbn_context->requested_dev_mask &= ~dev_mask;

	mutex_unlock(&tbn_context->dev_mask_mutex);

	return ret;
}

/*
 * True only when a consumer can safely hand the bus to AoC: the negotiator
 * has probed and the AoC TBN service is live.  Consumers gate their
 * suspend-time release on this so a missing/crashed AoC falls back to the
 * AP-owns-the-bus path instead of stalling on 500 ms handshake timeouts.
 */
static bool tbn_impl_ready(void)
{
	return tbn_context != NULL && aoc_tbn_service_ready();
}

static int tbn_impl_register(u32 *output)
{
	u32 i;

	*output = 0;

	if (!tbn_context) {
		pr_warn("%s: tbn_context doesn't exist.\n", __func__);
		return 0;
	}

	mutex_lock(&tbn_context->dev_mask_mutex);
	for (i = 0; i < tbn_context->max_devices; i++) {
		if (tbn_context->registered_mask & BIT_MASK(i))
			continue;
		tbn_context->registered_mask |= BIT_MASK(i);
		/* Assume screen is on while registering tbn. */
		tbn_context->requested_dev_mask |= BIT_MASK(i);
		*output = BIT_MASK(i);
		break;
	}
	mutex_unlock(&tbn_context->dev_mask_mutex);

	return 0;
}

static void tbn_impl_register_lptw_callback(void (*callback)(struct TbnLptwEvent *lptw,
							     void *user_data),
					    void *cbdata)
{
	if (!tbn_context)
		return;

	tbn_context->lptw_event_cb = callback;
	tbn_context->lptw_event_cbdata = cbdata;
}

static void tbn_aoc_reset_work(struct work_struct *work)
{
	struct tbn_context *tbn = container_of(work, struct tbn_context,
					       aoc_reset_work);

	pr_warn("%s: AOC has been reset\n", __func__);

	/* The answer to a consumer must not be taken for the answer to this */
	mutex_lock(&tbn->dev_mask_mutex);
	if (tbn->registered_mask == 0)
		dev_dbg(tbn->dev, "No consumer to tell the AOC about\n");
	else if (tbn->requested_dev_mask == 0)
		tbn_handshaking(tbn, TBN_OPERATION_AP_RELEASE_BUS);
	else
		tbn_handshaking(tbn, TBN_OPERATION_AP_REQUEST_BUS);
	mutex_unlock(&tbn->dev_mask_mutex);
}

static void tbn_impl_unregister(u32 *output)
{
	if (!tbn_context)
		return;

	mutex_lock(&tbn_context->dev_mask_mutex);
	tbn_context->registered_mask &= ~(*output);
	*output = 0;
	mutex_unlock(&tbn_context->dev_mask_mutex);
}

/*
 * Resolve the AoC TBN service.  Deferring keeps the negotiator out of the way
 * until the AoC is actually up, rather than leaving consumers to time out on
 * handshakes against a service that never answers.
 */
static int tbn_attach_aoc(struct device *dev)
{
	struct platform_device *aoc_pdev;
	struct aoc_service *svc;
	struct device_link *link;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "google,aoc", 0);
	if (!np) {
		dev_err(dev, "no google,aoc phandle\n");
		return -EINVAL;
	}

	aoc_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!aoc_pdev)
		return -EPROBE_DEFER;

	if (!aoc_is_ready(&aoc_pdev->dev)) {
		put_device(&aoc_pdev->dev);
		return -EPROBE_DEFER;
	}

	svc = aoc_service_find(&aoc_pdev->dev, TBN_AOC_SERVICE);
	if (!svc) {
		put_device(&aoc_pdev->dev);
		dev_dbg(dev, "AoC has no %s yet\n", TBN_AOC_SERVICE);
		return -EPROBE_DEFER;
	}

	link = device_link_add(dev, &aoc_pdev->dev,
			       DL_FLAG_AUTOREMOVE_CONSUMER);
	put_device(&aoc_pdev->dev);
	if (!link)
		return -EINVAL;

	aoc_service_set_handler(svc, tbn_service_doorbell, NULL);
	WRITE_ONCE(tbn_service, svc);

	return 0;
}

static const struct tbn_ops tbn_impl_ops = {
	.ready			= tbn_impl_ready,
	.register_tbn		= tbn_impl_register,
	.unregister_tbn		= tbn_impl_unregister,
	.register_lptw_callback	= tbn_impl_register_lptw_callback,
	.request_bus		= tbn_impl_request_bus,
	.release_bus		= tbn_impl_release_bus,
};

static int tbn_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct tbn_context *tbn;
	int err;

	tbn = devm_kzalloc(dev, sizeof(*tbn), GFP_KERNEL);
	if (!tbn)
		return -ENOMEM;

	tbn->dev = dev;
	tbn->event_resp.lptw_triggered = false;
	dev_set_drvdata(dev, tbn);

	err = tbn_attach_aoc(dev);
	if (err)
		return err;

	if (of_property_read_u32(np, "tbn,max_devices", &tbn->max_devices))
		tbn->max_devices = 1;

	if (of_property_read_u32(np, "tbn,mode", &tbn->mode))
		tbn->mode = TBN_MODE_AOC_CHANNEL;

	if (tbn->mode != TBN_MODE_AOC_CHANNEL) {
		dev_err(dev,
			"unsupported tbn,mode %u (only AoC channel is implemented)\n",
			tbn->mode);
		return -EINVAL;
	}

	mutex_init(&tbn->dev_mask_mutex);
	mutex_init(&tbn->event_lock);

	init_completion(&tbn->bus_requested);
	init_completion(&tbn->bus_released);
	complete_all(&tbn->bus_requested);
	complete_all(&tbn->bus_released);
	init_completion(&tbn->aoc_ready);
	complete_all(&tbn->aoc_ready);

	tbn->event_wq = alloc_workqueue("tbn_wq",
					WQ_UNBOUND | WQ_HIGHPRI | WQ_CPU_INTENSIVE,
					1);
	if (!tbn->event_wq) {
		dev_err(dev, "Failed to create work thread for tbn!\n");
		return -ENOMEM;
	}
	INIT_WORK(&tbn->aoc_reset_work, tbn_aoc_reset_work);

	tbn->aoc_channel_task = kthread_run(aoc_channel_kthread, tbn,
					    TBN_AOC_CHANNEL_THREAD_NAME);
	if (IS_ERR(tbn->aoc_channel_task)) {
		err = PTR_ERR(tbn->aoc_channel_task);
		destroy_workqueue(tbn->event_wq);
		return err;
	}
	sched_set_fifo(tbn->aoc_channel_task);

	tbn_context = tbn;

	err = tbn_register_ops(&tbn_impl_ops);
	if (err) {
		tbn_context = NULL;
		kthread_stop(tbn->aoc_channel_task);
		destroy_workqueue(tbn->event_wq);
		return err;
	}

	dev_info(dev, "bus negotiator initialized, mode: %u\n", tbn->mode);

	return 0;
}

static void tbn_remove(struct platform_device *pdev)
{
	struct tbn_context *tbn = platform_get_drvdata(pdev);

	if (!tbn)
		return;

	/* No new callers past this point. */
	tbn_unregister_ops();

	tbn_context = NULL;
	if (tbn_service) {
		aoc_service_set_handler(tbn_service, NULL, NULL);
		WRITE_ONCE(tbn_service, NULL);
	}
	/* Let the kthread out of its blocking read before stopping it. */
	wake_up_interruptible(&tbn_rx_wait);
	if (!IS_ERR_OR_NULL(tbn->aoc_channel_task))
		kthread_stop(tbn->aoc_channel_task);
	if (tbn->event_wq)
		destroy_workqueue(tbn->event_wq);
}

/* The image must have this, as the AoC can be ready before the restore of us */
static int tbn_freeze(struct device *dev)
{
	struct tbn_context *tbn = dev_get_drvdata(dev);

	reinit_completion(&tbn->aoc_ready);

	return 0;
}

static int tbn_thaw(struct device *dev)
{
	struct tbn_context *tbn = dev_get_drvdata(dev);

	complete_all(&tbn->aoc_ready);

	return 0;
}

static const struct dev_pm_ops tbn_pm_ops = {
	.freeze = pm_sleep_ptr(tbn_freeze),
	.thaw = pm_sleep_ptr(tbn_thaw),
};

static const struct of_device_id tbn_of_match_table[] = {
	{ .compatible = TBN_MODULE_NAME, },
	{ },
};
MODULE_DEVICE_TABLE(of, tbn_of_match_table);

static struct platform_driver tbn_driver = {
	.driver = {
		.pm = pm_ptr(&tbn_pm_ops),
		.name = TBN_MODULE_NAME,
		.of_match_table = tbn_of_match_table,
	},
	.probe = tbn_probe,
	.remove = tbn_remove,
};
module_platform_driver(tbn_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Touch Bus Negotiator");
MODULE_AUTHOR("Google, Inc.");
