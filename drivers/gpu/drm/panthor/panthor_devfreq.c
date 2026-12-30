// SPDX-License-Identifier: GPL-2.0 or MIT
/* Copyright 2019 Collabora ltd. */

#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>

#include <drm/drm_managed.h>
#include <drm/drm_print.h>

#include "panthor_devfreq.h"
#include "panthor_device.h"

/**
 * struct panthor_devfreq - Device frequency management
 */
struct panthor_devfreq {
	/** @devfreq: devfreq device. */
	struct devfreq *devfreq;

	/** @gov_data: Governor data. */
	struct devfreq_simple_ondemand_data gov_data;

	/** @busy_time: Busy time. */
	ktime_t busy_time;

	/** @idle_time: Idle time. */
	ktime_t idle_time;

	/** @time_last_update: Last update time. */
	ktime_t time_last_update;

	/** @last_busy_state: True if the GPU was busy last time we updated the state. */
	bool last_busy_state;

	/**
	 * @lock: Lock used to protect busy_time, idle_time, time_last_update and
	 * last_busy_state.
	 *
	 * These fields can be accessed concurrently by panthor_devfreq_get_dev_status()
	 * and panthor_devfreq_record_{busy,idle}().
	 */
	spinlock_t lock;

	/**
	 * @pending_freq: Rate to apply once the GPU is active again, or 0.
	 *
	 * Applied by panthor_devfreq_resume(). Protected by @lock.
	 */
	unsigned long pending_freq;
};

static void panthor_devfreq_update_utilization(struct panthor_devfreq *pdevfreq)
{
	ktime_t now, last;

	now = ktime_get();
	last = pdevfreq->time_last_update;

	if (pdevfreq->last_busy_state)
		pdevfreq->busy_time += ktime_sub(now, last);
	else
		pdevfreq->idle_time += ktime_sub(now, last);

	pdevfreq->time_last_update = now;
}

static int panthor_devfreq_apply(struct panthor_device *ptdev,
				 struct dev_pm_opp *opp, unsigned long freq)
{
	struct device *dev = ptdev->base.dev;

	/*
	 * dev_pm_opp_set_rate() only ever drives clock #0. When the OPP table
	 * carries a rate for more than one clock, apply the OPP itself so all
	 * of them move together.
	 */
	if (ptdev->soc_data && ptdev->soc_data->opp_clk_names)
		return dev_pm_opp_set_opp(dev, opp);

	return dev_pm_opp_set_rate(dev, freq);
}

static int panthor_devfreq_target(struct device *dev, unsigned long *freq,
				  u32 flags)
{
	struct panthor_device *ptdev = dev_get_drvdata(dev);
	struct panthor_devfreq *pdevfreq = ptdev->devfreq;
	struct dev_pm_opp *opp;
	unsigned long irqflags;
	int err;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	/*
	 * The governor's timer stops with the GPU, but a request can still
	 * arrive at any time through PM QoS: the thermal cooling device and
	 * the user's min/max limits. The GPU's clocks may sit in its power
	 * domain, or be driven by firmware that programs them there, so a rate
	 * must not be applied while the domain may be off. Hold the device
	 * active for the duration, and if it is not active keep the request
	 * for panthor_devfreq_resume(). A request that lands while the device
	 * is resuming, after the resume has applied the held one, waits for
	 * the next resume; the governor re-evaluates on its first poll anyway,
	 * and a request applied here clears it.
	 */
	if (IS_ENABLED(CONFIG_PM) && pm_runtime_get_if_active(dev) <= 0) {
		spin_lock_irqsave(&pdevfreq->lock, irqflags);
		pdevfreq->pending_freq = *freq;
		spin_unlock_irqrestore(&pdevfreq->lock, irqflags);
		dev_pm_opp_put(opp);
		return 0;
	}

	/* This request supersedes anything still held. */
	spin_lock_irqsave(&pdevfreq->lock, irqflags);
	pdevfreq->pending_freq = 0;
	spin_unlock_irqrestore(&pdevfreq->lock, irqflags);

	err = panthor_devfreq_apply(ptdev, opp, *freq);
	if (IS_ENABLED(CONFIG_PM))
		pm_runtime_put(dev);
	dev_pm_opp_put(opp);

	return err;
}

static void panthor_devfreq_reset(struct panthor_devfreq *pdevfreq)
{
	pdevfreq->busy_time = 0;
	pdevfreq->idle_time = 0;
	pdevfreq->time_last_update = ktime_get();
}

static int panthor_devfreq_get_dev_status(struct device *dev,
					  struct devfreq_dev_status *status)
{
	struct panthor_device *ptdev = dev_get_drvdata(dev);
	struct panthor_devfreq *pdevfreq = ptdev->devfreq;
	unsigned long irqflags;

	status->current_frequency = clk_get_rate(ptdev->clks.core);

	spin_lock_irqsave(&pdevfreq->lock, irqflags);

	panthor_devfreq_update_utilization(pdevfreq);

	status->total_time = ktime_to_ns(ktime_add(pdevfreq->busy_time,
						   pdevfreq->idle_time));

	status->busy_time = ktime_to_ns(pdevfreq->busy_time);

	panthor_devfreq_reset(pdevfreq);

	spin_unlock_irqrestore(&pdevfreq->lock, irqflags);

	drm_dbg(&ptdev->base, "busy %lu total %lu %lu %% freq %lu MHz\n",
		status->busy_time, status->total_time,
		status->busy_time / (status->total_time / 100),
		status->current_frequency / 1000 / 1000);

	return 0;
}

static int panthor_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct panthor_device *ptdev = dev_get_drvdata(dev);

	*freq = clk_get_rate(ptdev->clks.core);

	return 0;
}

static struct devfreq_dev_profile panthor_devfreq_profile = {
	.timer = DEVFREQ_TIMER_DELAYED,
	.polling_ms = 50, /* ~3 frames */
	.target = panthor_devfreq_target,
	.get_dev_status = panthor_devfreq_get_dev_status,
	.get_cur_freq = panthor_devfreq_get_cur_freq,
};

static void panthor_devfreq_cooling_unregister(void *cooling)
{
	devfreq_cooling_unregister(cooling);
}

int panthor_devfreq_init(struct panthor_device *ptdev)
{
	/* There's actually 2 regulators (mali and sram), but the OPP core only
	 * supports one.
	 *
	 * We assume the sram regulator is coupled with the mali one and let
	 * the coupling logic deal with voltage updates.
	 */
	static const char * const reg_names[] = { "mali", NULL };
	struct thermal_cooling_device *cooling;
	struct device *dev = ptdev->base.dev;
	struct panthor_devfreq *pdevfreq;
	struct opp_table *table;
	struct dev_pm_opp *opp;
	unsigned long cur_freq;
	unsigned long freq = ULONG_MAX;
	int ret;

	pdevfreq = drmm_kzalloc(&ptdev->base, sizeof(*ptdev->devfreq), GFP_KERNEL);
	if (!pdevfreq)
		return -ENOMEM;

	ptdev->devfreq = pdevfreq;

	/*
	 * The power domain associated with the GPU may have already added an
	 * OPP table, complete with OPPs, as part of the platform bus
	 * initialization. If this is the case, the power domain is in charge of
	 * also controlling the performance, with a set_performance callback.
	 * Only add a new OPP table from DT if there isn't such a table present
	 * already.
	 */
	table = dev_pm_opp_get_opp_table(dev);
	if (IS_ERR_OR_NULL(table)) {
		/* Firmware that sets several clocks also sets the voltage */
		if (ptdev->soc_data && ptdev->soc_data->opp_clk_names)
			ret = 0;
		else
			ret = devm_pm_opp_set_regulators(dev, reg_names);
		if (ret && ret != -ENODEV) {
			if (ret != -EPROBE_DEFER)
				DRM_DEV_ERROR(dev, "Couldn't set OPP regulators\n");
			return ret;
		}

		/*
		 * Has to happen before the table is parsed: it is what tells
		 * the OPP core how many rates to expect per "opp-hz".
		 */
		if (ptdev->soc_data && ptdev->soc_data->opp_clk_names) {
			struct dev_pm_opp_config config = {
				.clk_names = ptdev->soc_data->opp_clk_names,
				/*
				 * Required once there is more than one clock:
				 * the OPP core has no default for setting
				 * several, and rejects the config without it.
				 */
				.config_clks = dev_pm_opp_config_clks_simple,
			};

			ret = devm_pm_opp_set_config(dev, &config);
			if (ret) {
				if (ret != -EPROBE_DEFER)
					DRM_DEV_ERROR(dev, "Couldn't set OPP clocks\n");
				return ret;
			}
		}

		ret = devm_pm_opp_of_add_table(dev);
		if (ret)
			return ret;
	} else {
		dev_pm_opp_put_opp_table(table);
	}

	spin_lock_init(&pdevfreq->lock);

	panthor_devfreq_reset(pdevfreq);

	/*
	 * The initial OPP below is applied before runtime PM is enabled, with
	 * the power domains possibly off (they are attached without
	 * DL_FLAG_RPM_ACTIVE and genpd queues a power-off after the attach).
	 * It only stays off the clock provider because the boot rate is an
	 * OPP rate and the clock framework skips an unchanged rate; a
	 * bootloader leaving the GPU at a rate outside the table would send
	 * the request panthor_devfreq_target() guards against.
	 */
	cur_freq = clk_get_rate(ptdev->clks.core);

	/* Regulator coupling only takes care of synchronizing/balancing voltage
	 * updates, but the coupled regulator needs to be enabled manually.
	 *
	 * We use devm_regulator_get_enable_optional() and keep the sram supply
	 * enabled until the device is removed, just like we do for the mali
	 * supply, which is enabled when dev_pm_opp_set_opp(dev, opp) is called,
	 * and disabled when the opp_table is torn down, using the devm action.
	 *
	 * If we really care about disabling regulators on suspend, we should:
	 * - use devm_regulator_get_optional() here
	 * - call dev_pm_opp_set_opp(dev, NULL) before leaving this function
	 *   (this disables the regulator passed to the OPP layer)
	 * - call dev_pm_opp_set_opp(dev, NULL) and
	 *   regulator_disable(ptdev->regulators.sram) in
	 *   panthor_devfreq_suspend()
	 * - call dev_pm_opp_set_opp(dev, default_opp) and
	 *   regulator_enable(ptdev->regulators.sram) in
	 *   panthor_devfreq_resume()
	 *
	 * But without knowing if it's beneficial or not (in term of power
	 * consumption), or how much it slows down the suspend/resume steps,
	 * let's just keep regulators enabled for the device lifetime.
	 */
	ret = devm_regulator_get_enable_optional(dev, "sram");
	if (ret && ret != -ENODEV) {
		if (ret != -EPROBE_DEFER)
			DRM_DEV_ERROR(dev, "Couldn't retrieve/enable sram supply\n");
		return ret;
	}

	opp = devfreq_recommended_opp(dev, &cur_freq, 0);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	panthor_devfreq_profile.initial_freq = cur_freq;

	/*
	 * Set the recommend OPP this will enable and configure the regulator
	 * if any and will avoid a switch off by regulator_late_cleanup()
	 */
	ret = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);
	if (ret) {
		DRM_DEV_ERROR(dev, "Couldn't set recommended OPP\n");
		return ret;
	}

	/* Find the fastest defined rate  */
	opp = dev_pm_opp_find_freq_floor_indexed(dev, &freq, 0);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	ptdev->fast_rate = freq;

	dev_pm_opp_put(opp);

	/*
	 * Setup default thresholds for the simple_ondemand governor.
	 * The values are chosen based on experiments.
	 */
	pdevfreq->gov_data.upthreshold = 45;
	pdevfreq->gov_data.downdifferential = 5;

	pdevfreq->devfreq = devm_devfreq_add_device(dev, &panthor_devfreq_profile,
						    DEVFREQ_GOV_SIMPLE_ONDEMAND,
						    &pdevfreq->gov_data);
	if (IS_ERR(pdevfreq->devfreq)) {
		DRM_DEV_ERROR(dev, "Couldn't initialize GPU devfreq\n");
		ret = PTR_ERR(pdevfreq->devfreq);
		pdevfreq->devfreq = NULL;
		return ret;
	}

	cooling = devfreq_cooling_em_register(pdevfreq->devfreq, NULL);
	if (IS_ERR(cooling)) {
		DRM_DEV_INFO(dev, "Failed to register cooling device\n");
		return 0;
	}

	/*
	 * The devfreq device above is devm-managed and goes away with the
	 * driver; the cooling device refers to it, so it has to go first.
	 */
	return devm_add_action_or_reset(dev, panthor_devfreq_cooling_unregister,
					cooling);
}

void panthor_devfreq_resume(struct panthor_device *ptdev)
{
	struct panthor_devfreq *pdevfreq = ptdev->devfreq;
	struct device *dev = ptdev->base.dev;
	unsigned long irqflags, freq;

	if (!pdevfreq->devfreq)
		return;

	panthor_devfreq_reset(pdevfreq);

	/* The domain is on again: apply what was requested while it was not. */
	spin_lock_irqsave(&pdevfreq->lock, irqflags);
	freq = pdevfreq->pending_freq;
	pdevfreq->pending_freq = 0;
	spin_unlock_irqrestore(&pdevfreq->lock, irqflags);

	if (freq) {
		/* Indexed: the table may carry more than one clock. */
		struct dev_pm_opp *opp =
			dev_pm_opp_find_freq_exact_indexed(dev, freq, 0, true);

		if (!IS_ERR(opp)) {
			int err = panthor_devfreq_apply(ptdev, opp, freq);

			dev_pm_opp_put(opp);
			if (err)
				drm_warn(&ptdev->base,
					 "Couldn't apply the held %lu Hz (%d)\n",
					 freq, err);
		}
	}

	drm_WARN_ON(&ptdev->base, devfreq_resume_device(pdevfreq->devfreq));
}

void panthor_devfreq_suspend(struct panthor_device *ptdev)
{
	struct panthor_devfreq *pdevfreq = ptdev->devfreq;
	struct device *dev = ptdev->base.dev;
	unsigned long irqflags, freq = 0;
	struct dev_pm_opp *opp;
	int err;

	if (!pdevfreq->devfreq)
		return;

	drm_WARN_ON(&ptdev->base, devfreq_suspend_device(pdevfreq->devfreq));

	/*
	 * An OPP can also vote for a voltage and for memory bandwidth, which
	 * an idle GPU does not need. Go to the lowest OPP, and leave it to
	 * panthor_devfreq_resume() to restore the current one.
	 */
	opp = dev_pm_opp_find_freq_ceil_indexed(dev, &freq, 0);
	if (IS_ERR(opp))
		return;

	spin_lock_irqsave(&pdevfreq->lock, irqflags);
	if (!pdevfreq->pending_freq)
		pdevfreq->pending_freq = pdevfreq->devfreq->previous_freq;
	spin_unlock_irqrestore(&pdevfreq->lock, irqflags);

	err = panthor_devfreq_apply(ptdev, opp, freq);
	dev_pm_opp_put(opp);
	if (err)
		drm_warn(&ptdev->base, "Couldn't apply the lowest OPP (%d)\n", err);
}

void panthor_devfreq_record_busy(struct panthor_device *ptdev)
{
	struct panthor_devfreq *pdevfreq = ptdev->devfreq;
	unsigned long irqflags;

	if (!pdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pdevfreq->lock, irqflags);

	panthor_devfreq_update_utilization(pdevfreq);
	pdevfreq->last_busy_state = true;

	spin_unlock_irqrestore(&pdevfreq->lock, irqflags);
}

void panthor_devfreq_record_idle(struct panthor_device *ptdev)
{
	struct panthor_devfreq *pdevfreq = ptdev->devfreq;
	unsigned long irqflags;

	if (!pdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pdevfreq->lock, irqflags);

	panthor_devfreq_update_utilization(pdevfreq);
	pdevfreq->last_busy_state = false;

	spin_unlock_irqrestore(&pdevfreq->lock, irqflags);
}

unsigned long panthor_devfreq_get_freq(struct panthor_device *ptdev)
{
	struct panthor_devfreq *pdevfreq = ptdev->devfreq;
	unsigned long freq = 0;
	int ret;

	if (!pdevfreq->devfreq)
		return 0;

	ret = pdevfreq->devfreq->profile->get_cur_freq(ptdev->base.dev, &freq);
	if (ret)
		return 0;

	return freq;
}
