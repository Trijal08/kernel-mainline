// SPDX-License-Identifier: GPL-2.0-only
/*
 * Wake gestures hosted by the AoC USF firmware, as input events.
 *
 * The AoC coprocessor keeps watching for user gestures while the AP is
 * suspended: a single tap or a long press on the (powered-down) touch panel,
 * and lift-to-wake from the accelerometer. It reports each as a USF sample,
 * which this driver turns into a key press.
 *
 * Waking comes from pm_wakeup_event() rather than from the key code, so a
 * gesture reaches the AP whatever it reports. The wake gestures report
 * KEY_WAKEUP, so the display comes back the way a power-key press would bring
 * it back.
 *
 * Three things make the gestures actually able to wake the AP:
 *
 * - The stream must be created with USF_MODE_WAKE_GESTURE. The firmware
 *   delivers the streaming modes on com.google.usf.non_wake_up, whose mailbox
 *   doorbell is masked while the AP is suspended, so those samples sit in the
 *   ring until something else wakes it. A wake-gesture stream arrives on
 *   com.google.usf instead, which is not masked.
 *
 * - A stream reports one gesture and is silent after that, so it is created
 *   again after each one.
 *
 * - The session must stay open. A USF sampling session belongs to the AOCC
 *   channel that created it and dies with it, so the channel is held for the
 *   lifetime of the driver rather than opened around each use.
 *
 * Gestures are armed only while the panel is off, both to keep AoC (and the
 * proximity sensor it pulls up to gate them) idle while the screen is on, and
 * because a wake gesture means nothing to a user who is already looking at the
 * display.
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

#include <linux/soc/google/usf.h>

/* See usf-iio.c: the fast phase waits for the AoC, the slow one for the
 * registry scripts to become reachable in the firmware search path.
 */
#define AGW_RETRY_MS		1000	/* fast phase cadence */
#define AGW_RETRY_SLOW_MS	10000	/* once the fast phase is spent */
#define AGW_FAST_RETRIES	15	/* ~15 s before backing off */
#define AGW_MAX_RETRIES		75	/* ~10 min in total */
#define AGW_LIST_MAX		64	/* enumerated sensor handles */
#define AGW_WAKE_HOLD_MS	1000	/* keep the AP up long enough to react */
#define AGW_DOUBLE_TAP_MS	500	/* longest time between two taps */

/*
 * A gesture is an on-change event, not a stream, so the period is a formality;
 * the firmware reports when the gesture happens. This mirrors what the vendor
 * HAL asks for.
 */
#define AGW_PERIOD_NS		2500000

struct agw_gesture {
	const char *name;
	const char *usf_name;	/* USF sensor name substring to match */
	bool twice;		/* reported when the sensor fires twice */
};

/*
 * Match sensors by name: USF handles are assigned by the firmware and are not
 * stable across devices or firmware versions. The names are not stable either,
 * so match the shortest distinctive part - the tap sensor is "Proximity Gated
 * Single Tap" on some firmware and "Touch Single Tap Sensor" on others, and
 * only "Single Tap" is common to both.
 *
 * No sensor reports a double tap, so it is two events of the tap sensor.
 */
static const struct agw_gesture agw_gestures[] = {
	{ "single_tap", "Single Tap" },
	{ "double_tap", "Single Tap", true },
	{ "long_press", "Long Press" },
	{ "lift_to_wake", "Lift to Wake" },
};

#define AGW_NR_GESTURES ARRAY_SIZE(agw_gestures)

/*
 * The scancodes are the indices above. A gesture without a key is off, and user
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

/* Case-insensitive substring test. */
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

/*
 * Whether this is the second tap. The first one can take longer to get here, as
 * it has to wake the AP, so that the time between them only looks shorter.
 */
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

/*
 * A gesture fired. This runs in the AOCC demux thread, so it must not sleep:
 * report the wakeup and the key, and leave the arming state to the work.
 */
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
		/*
		 * Unlocked read: sampling_id is written under the lock but read
		 * here only to attribute the sample. A stale match at worst
		 * reports a wake for a gesture that was just disarmed, which is
		 * the same race the user creates by disarming mid-gesture.
		 */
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

/* Start or stop one gesture's stream. Caller holds @lock. */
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

/*
 * Bring the streams in line with the arming state: a gesture samples when it
 * has a key, the panel is off, and the device is allowed to wake the system.
 * Caller holds @lock.
 */
static void agw_sync(struct agw *agw)
{
	bool arm = agw->ready && agw->panel_off && device_may_wakeup(agw->dev);
	int i;

	for (i = 0; i < AGW_NR_GESTURES; i++)
		agw_set_sampling(agw, i, arm && agw_has_key(agw, i));
}

/* Replace the streams that have reported their gesture. */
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

/* ---- panel following --------------------------------------------------- */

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

/* ---- bootstrap --------------------------------------------------------- */

/* Find the USF handle for each configured gesture. Returns how many resolved. */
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

	/*
	 * Opened once and kept: usf_session_open() is idempotent, and closing
	 * between attempts would tear the AoC-side transport down and stand a
	 * new one up on every retry.
	 */
	ret = usf_session_open(agw->usf);
	if (ret) {
		/* AoC / AOCC not up yet: transient, keep retrying. */
		agw_retry(agw, "AOCC channels not ready");
		return;
	}

	/*
	 * The servers stay dormant until the registry is up, so load it, once,
	 * for whichever of us gets here first.  Not reaching it yet is the
	 * ordinary case early on -- the scripts come out of the firmware path,
	 * which may not be mounted -- so retry rather than give up.  The
	 * session stays open across the retry, per above.
	 */
	ret = usf_registry_load(agw->usf);
	if (ret) {
		agw_retry(agw, "sensor registry not loaded");
		return;
	}

	ret = usf_session_bootstrap(agw->usf);
	if (ret) {
		/* -EAGAIN: the servers did not come up after the registry. */
		agw_retry(agw, "USF servers not responding after registry load");
		return;
	}

	ret = agw_resolve_handles(agw);
	if (ret <= 0) {
		agw_retry(agw, "no wake gestures in the USF sensor list");
		return;
	}

	/*
	 * Some firmware also has versions of the sensors that ignore a covered
	 * phone. They take longer to show up, so give them some time.
	 */
	if (!agw->gated && agw->retries < AGW_FAST_RETRIES) {
		agw_retry(agw, "no gestures gated by proximity");
		return;
	}

	mutex_lock(&agw->lock);
	agw->ready = true;
	agw_sync(agw);
	mutex_unlock(&agw->lock);
}

/* ---- driver ------------------------------------------------------------ */

/* The AoC carries the USF services; resolve it the way the IIO bridge does. */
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

	if (!platform_get_drvdata(aoc_pdev)) {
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

	/*
	 * Follow the panel: gestures are armed while it is off. Without a panel
	 * to follow there is no screen-off signal, so nothing arms -- the
	 * driver stays loaded and inert rather than sampling with the display
	 * on.
	 */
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

static const struct of_device_id agw_of_match[] = {
	{ .compatible = "google,aoc-gesture-wake" },
	{ }
};
MODULE_DEVICE_TABLE(of, agw_of_match);

static struct platform_driver agw_driver = {
	.driver = {
		.name = "aoc-gesture-wake",
		.of_match_table = agw_of_match,
	},
	.probe = agw_probe,
	.remove = agw_remove,
};
module_platform_driver(agw_driver);

MODULE_DESCRIPTION("AoC USF wake gestures as input events");
MODULE_LICENSE("GPL");
