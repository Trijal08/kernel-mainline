// SPDX-License-Identifier: GPL-2.0-only
/*
 * Wake gestures hosted by the AoC USF firmware, as input events.
 *
 * The AoC coprocessor watches the touch panel and the accelerometer while the
 * AP is suspended, and reports each gesture as a USF sample. The gestures are
 * armed only while the panel is off.
 *
 * Copyright 2026 Steffen Deusch
 */

#define pr_fmt(fmt) "aoc-gesture-wake: " fmt

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/input.h>
#include <linux/input/sparse-keymap.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#include <linux/soc/google/aoc.h>
#include <linux/soc/google/usf.h>

#define AGW_RETRY_MS		1000	/* fast phase cadence */
#define AGW_RETRY_SLOW_MS	10000	/* once the fast phase is spent */
#define AGW_FAST_RETRIES	15	/* ~15 s before backing off */
#define AGW_MAX_RETRIES		75	/* ~10 min in total */
#define AGW_LIST_MAX		64	/* enumerated sensor handles */
#define AGW_WAKE_HOLD_MS	1000	/* keep the AP up long enough to react */
#define AGW_DOUBLE_TAP_MS	500	/* longest time between two taps */

/* Has no effect on a gesture, but the firmware wants one */
#define AGW_PERIOD_NS		2500000

struct agw_gesture {
	const char *name;
	const char *usf_name;	/* USF sensor name substring to match */
	bool twice;		/* reported when the sensor fires twice */
};

/*
 * The handles and the full names of the sensors differ between firmware
 * versions, so match the part of the name that they have in common. No sensor
 * reports a double tap, so it is two events of the tap sensor.
 */
static const struct agw_gesture agw_gestures[] = {
	{ "single_tap", "Single Tap" },
	{ "double_tap", "Single Tap", true },
	{ "long_press", "Long Press" },
	{ "lift_to_wake", "Lift to Wake" },
};

#define AGW_NR_GESTURES ARRAY_SIZE(agw_gestures)

/*
 * The scancodes are the indices above. A gesture without a key is off, user
 * space turns it on by mapping it to one.
 */
static const struct key_entry agw_keymap[] = {
	{ KE_KEY, 0, { KEY_RESERVED } },
	{ KE_KEY, 1, { KEY_WAKEUP } },
	{ KE_KEY, 2, { KEY_RESERVED } },
	{ KE_KEY, 3, { KEY_RESERVED } },
	{ KE_END }
};

struct agw {
	struct device *dev;
	struct input_dev *input;
	struct usf_session *usf;
	struct device *aoc_dev;

	struct delayed_work bootstrap_work;
	struct work_struct rearm_work;
	unsigned long fired;		/* gestures to arm again */
	unsigned int retries;
	bool ready;			/* USF bootstrapped, handles resolved */
	bool gated;			/* found sensors gated by proximity */

	struct drm_panel_follower follower;
	bool following;

	/* Arming state and everything it depends on. */
	struct mutex lock;
	bool panel_off;
	u32 handle[AGW_NR_GESTURES];	/* 0 = sensor not present */
	u32 client_id[AGW_NR_GESTURES];
	u32 sampling_id[AGW_NR_GESTURES];	/* 0 = not sampling */

	/* Only used by the AOCC demux thread. */
	ktime_t last_tap;
};

static bool agw_name_has(const char *name, const char *sub)
{
	size_t nlen = strlen(name), slen = strlen(sub);
	size_t i;

	if (slen > nlen)
		return false;
	for (i = 0; i + slen <= nlen; i++)
		if (!strncasecmp(name + i, sub, slen))
			return true;
	return false;
}

/* The first tap can be late, as it has to wake the AP. */
static bool agw_second_tap(struct agw *agw)
{
	ktime_t now = ktime_get_boottime();
	ktime_t last = agw->last_tap;

	if (last && ktime_ms_delta(now, last) <= AGW_DOUBLE_TAP_MS) {
		agw->last_tap = 0;
		return true;
	}
	agw->last_tap = now;

	return false;
}

/* Runs in the AOCC demux thread, so it must not sleep. */
static void agw_sample(void *ctx, const u8 *pay, u32 plen)
{
	struct agw *agw = ctx;
	const struct usf_sample_hdr *hdr;
	u32 sid;
	int i;

	if (plen < sizeof(*hdr))
		return;
	hdr = (const struct usf_sample_hdr *)pay;
	sid = hdr->sampling_id;
	if (!sid)
		return;

	for (i = 0; i < AGW_NR_GESTURES; i++) {
		if (READ_ONCE(agw->sampling_id[i]) != sid)
			continue;

		set_bit(i, &agw->fired);
		schedule_work(&agw->rearm_work);

		if (agw_gestures[i].twice && !agw_second_tap(agw)) {
			dev_dbg(agw->dev, "first tap\n");
			pm_wakeup_event(agw->dev, AGW_DOUBLE_TAP_MS);
			return;
		}

		dev_dbg(agw->dev, "%s gesture\n", agw_gestures[i].name);
		pm_wakeup_event(agw->dev, AGW_WAKE_HOLD_MS);
		sparse_keymap_report_event(agw->input, i, 1, true);
		return;
	}
}

/* Called with the lock held. */
static void agw_set_sampling(struct agw *agw, int i, bool on)
{
	u32 sid;
	int ret;

	if (!agw->handle[i])
		return;
	if (on == !!agw->sampling_id[i])
		return;

	if (on) {
		ret = usf_session_start_sampling(agw->usf, agw->handle[i],
						 USF_MODE_WAKE_GESTURE,
						 AGW_PERIOD_NS,
						 agw->client_id[i], &sid);
		if (ret) {
			dev_warn(agw->dev, "%s: arming failed: %d\n",
				 agw_gestures[i].name, ret);
			return;
		}
		WRITE_ONCE(agw->sampling_id[i], sid);
		dev_dbg(agw->dev, "%s armed (sampling_id=%u)\n",
			agw_gestures[i].name, sid);
	} else {
		sid = agw->sampling_id[i];
		WRITE_ONCE(agw->sampling_id[i], 0);
		usf_session_stop_sampling(agw->usf, agw->handle[i], sid);
		dev_dbg(agw->dev, "%s disarmed\n", agw_gestures[i].name);
	}
}

static bool agw_has_key(struct agw *agw, int i)
{
	return sparse_keymap_entry_from_scancode(agw->input, i)->keycode !=
	       KEY_RESERVED;
}

/* Called with the lock held. */
static void agw_sync(struct agw *agw)
{
	bool arm = agw->ready && agw->panel_off && device_may_wakeup(agw->dev);
	int i;

	for (i = 0; i < AGW_NR_GESTURES; i++)
		agw_set_sampling(agw, i, arm && agw_has_key(agw, i));
}

/* A stream reports one gesture and is silent after that, so replace it. */
static void agw_rearm_work(struct work_struct *work)
{
	struct agw *agw = container_of(work, struct agw, rearm_work);
	int i;

	mutex_lock(&agw->lock);
	for (i = 0; i < AGW_NR_GESTURES; i++)
		if (test_and_clear_bit(i, &agw->fired))
			agw_set_sampling(agw, i, false);
	agw_sync(agw);
	mutex_unlock(&agw->lock);
}

static int agw_panel_prepared(struct drm_panel_follower *follower)
{
	struct agw *agw = container_of(follower, struct agw, follower);

	mutex_lock(&agw->lock);
	agw->panel_off = false;
	agw_sync(agw);
	mutex_unlock(&agw->lock);
	return 0;
}

static int agw_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct agw *agw = container_of(follower, struct agw, follower);

	mutex_lock(&agw->lock);
	agw->panel_off = true;
	agw_sync(agw);
	mutex_unlock(&agw->lock);
	return 0;
}

static const struct drm_panel_follower_funcs agw_follower_funcs = {
	.panel_prepared = agw_panel_prepared,
	.panel_unpreparing = agw_panel_unpreparing,
};

static int agw_resolve_handles(struct agw *agw)
{
	u32 handles[AGW_LIST_MAX];
	char name[USF_NAME_MAX];
	int count, found = 0, i, g;
	bool gated;

	count = usf_session_sensor_list(agw->usf, handles, AGW_LIST_MAX);
	if (count <= 0)
		return count;

	for (i = 0; i < count; i++) {
		if (usf_session_sensor_info(agw->usf, handles[i], name,
					    sizeof(name), NULL))
			continue;
		for (g = 0; g < AGW_NR_GESTURES; g++) {
			if (!agw_name_has(name, agw_gestures[g].usf_name))
				continue;
			gated = agw_name_has(name, "Gated");
			agw->gated |= gated;
			if (agw->handle[g] && !gated)
				continue;
			agw->handle[g] = handles[i];
			agw->client_id[g] = 0xC0DE0000u | g << 12 | handles[i];
			dev_dbg(agw->dev, "%s: USF '%s' (handle 0x%x)\n",
				agw_gestures[g].name, name, handles[i]);
		}
	}
	for (g = 0; g < AGW_NR_GESTURES; g++)
		found += !!agw->handle[g];

	return found;
}

static void agw_retry(struct agw *agw, const char *why)
{
	unsigned int delay_ms;

	if (agw->retries++ < AGW_MAX_RETRIES) {
		delay_ms = agw->retries < AGW_FAST_RETRIES ? AGW_RETRY_MS
							   : AGW_RETRY_SLOW_MS;
		if (agw->retries == AGW_FAST_RETRIES)
			dev_info(agw->dev,
				 "%s; still waiting, slowing to %u s between tries\n",
				 why, AGW_RETRY_SLOW_MS / 1000);
		else
			dev_dbg(agw->dev, "%s; retry %u/%u\n", why,
				agw->retries, AGW_MAX_RETRIES);

		schedule_delayed_work(&agw->bootstrap_work,
				      msecs_to_jiffies(delay_ms));
		return;
	}
	dev_warn(agw->dev,
		 "no gestures after %u retries: %s\n",
		 agw->retries, why);
}

static void agw_bootstrap_work(struct work_struct *work)
{
	struct agw *agw = container_of(to_delayed_work(work), struct agw,
				       bootstrap_work);
	int ret;

	if (agw->ready)
		return;

	/* A stream ends with the session, so keep it open. */
	ret = usf_session_open(agw->usf);
	if (ret) {
		agw_retry(agw, "AOCC channels not ready");
		return;
	}

	/* The file system with the registry may not be mounted yet. */
	ret = usf_registry_load(agw->usf);
	if (ret) {
		agw_retry(agw, "sensor registry not loaded");
		return;
	}

	ret = usf_session_bootstrap(agw->usf);
	if (ret) {
		agw_retry(agw, "USF servers not responding after registry load");
		return;
	}

	ret = agw_resolve_handles(agw);
	if (ret <= 0) {
		agw_retry(agw, "no wake gestures in the USF sensor list");
		return;
	}

	/* The sensors that ignore a covered phone can show up later. */
	if (!agw->gated && agw->retries < AGW_FAST_RETRIES) {
		agw_retry(agw, "no gestures gated by proximity");
		return;
	}

	mutex_lock(&agw->lock);
	agw->ready = true;
	agw_sync(agw);
	mutex_unlock(&agw->lock);
}

static struct device *agw_get_aoc(struct device *dev)
{
	struct platform_device *aoc_pdev;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "google,aoc", 0);
	if (!np) {
		dev_err(dev, "no google,aoc phandle\n");
		return ERR_PTR(-EINVAL);
	}

	aoc_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!aoc_pdev)
		return ERR_PTR(-EPROBE_DEFER);

	if (!aoc_is_ready(&aoc_pdev->dev)) {
		put_device(&aoc_pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return &aoc_pdev->dev;
}

static int agw_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct agw *agw;
	int ret;

	agw = devm_kzalloc(dev, sizeof(*agw), GFP_KERNEL);
	if (!agw)
		return -ENOMEM;

	agw->dev = dev;
	mutex_init(&agw->lock);
	INIT_DELAYED_WORK(&agw->bootstrap_work, agw_bootstrap_work);
	INIT_WORK(&agw->rearm_work, agw_rearm_work);
	platform_set_drvdata(pdev, agw);

	agw->aoc_dev = agw_get_aoc(dev);
	if (IS_ERR(agw->aoc_dev))
		return PTR_ERR(agw->aoc_dev);

	agw->usf = usf_session_alloc(dev, agw->aoc_dev, agw_sample, agw);
	if (IS_ERR(agw->usf))
		return PTR_ERR(agw->usf);

	agw->input = devm_input_allocate_device(dev);
	if (!agw->input)
		return -ENOMEM;
	agw->input->name = "AoC gesture wake";
	agw->input->phys = "aoc-gesture-wake/input0";
	agw->input->id.bustype = BUS_HOST;
	ret = sparse_keymap_setup(agw->input, agw_keymap, NULL);
	if (ret)
		return ret;
	ret = input_register_device(agw->input);
	if (ret)
		return ret;

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;
	}

	agw->follower.funcs = &agw_follower_funcs;
	ret = drm_panel_add_follower(dev, &agw->follower);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret)
		dev_warn(dev, "not following a panel (%d): gestures stay disarmed\n",
			 ret);
	else
		agw->following = true;

	schedule_delayed_work(&agw->bootstrap_work, 0);
	return 0;
}

static void agw_remove(struct platform_device *pdev)
{
	struct agw *agw = platform_get_drvdata(pdev);
	int i;

	cancel_delayed_work_sync(&agw->bootstrap_work);

	if (agw->following)
		drm_panel_remove_follower(&agw->follower);

	mutex_lock(&agw->lock);
	agw->ready = false;
	for (i = 0; i < AGW_NR_GESTURES; i++)
		agw_set_sampling(agw, i, false);
	mutex_unlock(&agw->lock);
	cancel_work_sync(&agw->rearm_work);

	usf_session_close(agw->usf);
	put_device(agw->aoc_dev);
}

static int agw_freeze(struct device *dev)
{
	struct agw *agw = dev_get_drvdata(dev);
	int i;

	cancel_delayed_work_sync(&agw->bootstrap_work);

	mutex_lock(&agw->lock);
	agw->ready = false;
	for (i = 0; i < AGW_NR_GESTURES; i++) {
		agw_set_sampling(agw, i, false);
		agw->handle[i] = 0;
	}
	mutex_unlock(&agw->lock);
	cancel_work_sync(&agw->rearm_work);

	usf_session_close(agw->usf);

	return 0;
}

static int agw_restore(struct device *dev)
{
	struct agw *agw = dev_get_drvdata(dev);

	agw->retries = 0;
	agw->gated = false;
	schedule_delayed_work(&agw->bootstrap_work, 0);

	return 0;
}

/* The session lasts as long as the firmware runs, only hibernation ends it */
static const struct dev_pm_ops agw_pm_ops = {
	.freeze = pm_sleep_ptr(agw_freeze),
	.thaw = pm_sleep_ptr(agw_restore),
	.poweroff = pm_sleep_ptr(agw_freeze),
	.restore = pm_sleep_ptr(agw_restore),
};

static const struct of_device_id agw_of_match[] = {
	{ .compatible = "google,aoc-gesture-wake" },
	{ }
};
MODULE_DEVICE_TABLE(of, agw_of_match);

static struct platform_driver agw_driver = {
	.driver = {
		.name = "aoc-gesture-wake",
		.of_match_table = agw_of_match,
		.pm = pm_ptr(&agw_pm_ops),
	},
	.probe = agw_probe,
	.remove = agw_remove,
};
module_platform_driver(agw_driver);

MODULE_DESCRIPTION("AoC USF wake gestures as input events");
MODULE_LICENSE("GPL");
