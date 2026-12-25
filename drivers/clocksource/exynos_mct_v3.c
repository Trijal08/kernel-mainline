// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2011, 2022 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Samsung Exynos MCT (Multi-Core Timer) version 3
 *
 * The rating of the comparators is lower than that of the arch timer, so the
 * tick code uses them as the oneshot wakeup devices of the CPUs.
 */

#define pr_fmt(fmt) "exynos-mct-v3: " fmt

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/cpuhotplug.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/math.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/percpu.h>
#include <linux/time64.h>

#define MCT_CFG				0x000
#define MCT_INCR_RTCCLK			0x004
#define MCT_FRC_ENABLE			0x100
#define MCT_CNT_L			0x110
#define MCT_COMPENSATE_VALUE		0x124
#define MCT_COMP_MODE(i)		(0x208 + (i) * 0x100)
#define MCT_COMP_PERIOD(i)		(0x20c + (i) * 0x100)
#define MCT_COMP_ENABLE(i)		(0x210 + (i) * 0x100)
#define MCT_INT_ENB(i)			(0x214 + (i) * 0x100)
#define MCT_INT_CSTAT(i)		(0x218 + (i) * 0x100)

#define MCT_CFG_DIV_REQ			BIT(8)
#define MCT_FRC_ENABLE_EN		BIT(0)
#define MCT_COMP_MODE_CIRCULAR		BIT(0)
#define MCT_COMP_ENABLE_EN		BIT(0)
#define MCT_INT_ENB_EN			BIT(0)
#define MCT_INT_CSTAT_CLEAR		BIT(0)

#define MCT_RTC_CLK_RATE		32768
#define MCT_COMP_TIMEOUT_US		1000
#define MCT_MIN_DELTA			0xf
#define MCT_MAX_DELTA			0x7fffffff

#define MCT_CLKEVENTS_RATING		350
#define MCT_CLKSOURCE_RATING		350

struct mct_clock_event_device {
	struct clock_event_device evt;
	unsigned int index;
	char name[11];
};

static DEFINE_PER_CPU(struct mct_clock_event_device, percpu_mct_tick);
static void __iomem *reg_base;
static unsigned long osc_clk_rate;

static struct mct_clock_event_device *to_mct(struct clock_event_device *evt)
{
	return container_of(evt, struct mct_clock_event_device, evt);
}

static void exynos_mct_set_compensation(void)
{
	unsigned long incr;
	unsigned long frac;

	/* Oscillator cycles per RTC cycle, rounded up to an integer */
	incr = DIV_ROUND_UP(osc_clk_rate, MCT_RTC_CLK_RATE);
	writel_relaxed(incr, reg_base + MCT_INCR_RTCCLK);

	/* What the rounding added, in hundredths of a cycle */
	frac = incr * 100 - DIV_ROUND_CLOSEST(osc_clk_rate * 100,
					      MCT_RTC_CLK_RATE);
	writel_relaxed(frac, reg_base + MCT_COMPENSATE_VALUE);
}

static void exynos_mct_frc_start(void)
{
	writel_relaxed(MCT_CFG_DIV_REQ, reg_base + MCT_CFG);
	writel_relaxed(MCT_FRC_ENABLE_EN, reg_base + MCT_FRC_ENABLE);
}

static u64 exynos_frc_read(struct clocksource *cs)
{
	return readl_relaxed(reg_base + MCT_CNT_L);
}

static void exynos_frc_resume(struct clocksource *cs)
{
	exynos_mct_frc_start();
}

static struct clocksource mct_frc = {
	.name	= "mct-frc",
	.rating	= MCT_CLKSOURCE_RATING,
	.read	= exynos_frc_read,
	.resume	= exynos_frc_resume,
	.mask	= CLOCKSOURCE_MASK(32),
	.flags	= CLOCK_SOURCE_IS_CONTINUOUS,
};

static int exynos_mct_comp_enable(unsigned int index, u32 enable)
{
	void __iomem *reg = reg_base + MCT_COMP_ENABLE(index);
	u32 val;
	int ret;

	writel_relaxed(enable, reg);

	ret = readl_relaxed_poll_timeout_atomic(reg, val, val == enable, 1,
						MCT_COMP_TIMEOUT_US);
	if (ret)
		pr_err_ratelimited("comparator %u does not turn %s\n", index,
				   enable ? "on" : "off");

	return ret;
}

static int exynos_mct_comp_stop(unsigned int index)
{
	int ret;

	ret = exynos_mct_comp_enable(index, 0);

	writel_relaxed(0, reg_base + MCT_COMP_MODE(index));
	writel_relaxed(0, reg_base + MCT_INT_ENB(index));
	writel_relaxed(MCT_INT_CSTAT_CLEAR, reg_base + MCT_INT_CSTAT(index));

	return ret;
}

static int exynos_mct_comp_start(unsigned int index, u32 mode,
				 unsigned long cycles)
{
	int ret;

	if (readl_relaxed(reg_base + MCT_COMP_ENABLE(index))) {
		ret = exynos_mct_comp_stop(index);
		if (ret)
			return ret;
	}

	writel_relaxed(mode, reg_base + MCT_COMP_MODE(index));
	writel_relaxed(cycles, reg_base + MCT_COMP_PERIOD(index));
	writel_relaxed(MCT_INT_ENB_EN, reg_base + MCT_INT_ENB(index));

	return exynos_mct_comp_enable(index, MCT_COMP_ENABLE_EN);
}

static int mct_set_next_event(unsigned long cycles,
			      struct clock_event_device *evt)
{
	return exynos_mct_comp_start(to_mct(evt)->index, 0, cycles);
}

static int mct_set_state_shutdown(struct clock_event_device *evt)
{
	return exynos_mct_comp_stop(to_mct(evt)->index);
}

static int mct_set_state_periodic(struct clock_event_device *evt)
{
	return exynos_mct_comp_start(to_mct(evt)->index,
				     MCT_COMP_MODE_CIRCULAR,
				     DIV_ROUND_CLOSEST(osc_clk_rate, HZ));
}

/*
 * The timer loses power in system sleep. A comparator that expires on the way
 * there can keep the SoC from going to sleep.
 */
static void mct_suspend(struct clock_event_device *evt)
{
	exynos_mct_comp_stop(to_mct(evt)->index);
}

static irqreturn_t exynos_mct_comp_isr(int irq, void *dev_id)
{
	struct mct_clock_event_device *mevt = dev_id;
	struct clock_event_device *evt = &mevt->evt;

	writel_relaxed(MCT_INT_CSTAT_CLEAR,
		       reg_base + MCT_INT_CSTAT(mevt->index));
	evt->event_handler(evt);

	return IRQ_HANDLED;
}

static int exynos_mct_starting_cpu(unsigned int cpu)
{
	struct mct_clock_event_device *mevt;
	struct clock_event_device *evt;

	mevt = per_cpu_ptr(&percpu_mct_tick, cpu);
	evt = &mevt->evt;

	snprintf(mevt->name, sizeof(mevt->name), "mct_comp%u", cpu);

	evt->name = mevt->name;
	evt->cpumask = cpumask_of(cpu);
	evt->set_next_event = mct_set_next_event;
	evt->set_state_periodic = mct_set_state_periodic;
	evt->set_state_shutdown = mct_set_state_shutdown;
	evt->set_state_oneshot = mct_set_state_shutdown;
	evt->set_state_oneshot_stopped = mct_set_state_shutdown;
	evt->tick_resume = mct_set_state_shutdown;
	evt->suspend = mct_suspend;
	evt->features = CLOCK_EVT_FEAT_PERIODIC | CLOCK_EVT_FEAT_ONESHOT |
			CLOCK_EVT_FEAT_PERCPU;
	evt->rating = MCT_CLKEVENTS_RATING;

	irq_force_affinity(evt->irq, cpumask_of(cpu));
	enable_irq(evt->irq);
	clockevents_config_and_register(evt, osc_clk_rate, MCT_MIN_DELTA,
					MCT_MAX_DELTA);

	return 0;
}

static int exynos_mct_dying_cpu(unsigned int cpu)
{
	struct mct_clock_event_device *mevt;

	mevt = per_cpu_ptr(&percpu_mct_tick, cpu);
	exynos_mct_comp_stop(mevt->index);
	disable_irq_nosync(mevt->evt.irq);

	return 0;
}

static void __init exynos_mct_free_irqs(void)
{
	struct mct_clock_event_device *mevt;
	int cpu;

	for_each_possible_cpu(cpu) {
		mevt = per_cpu_ptr(&percpu_mct_tick, cpu);
		if (!mevt->evt.irq)
			continue;

		free_irq(mevt->evt.irq, mevt);
		irq_dispose_mapping(mevt->evt.irq);
		mevt->evt.irq = 0;
	}
}

static int __init exynos_mct_request_irqs(struct device_node *np)
{
	struct mct_clock_event_device *mevt;
	int irq;
	int cpu;
	int ret;

	for_each_possible_cpu(cpu) {
		mevt = per_cpu_ptr(&percpu_mct_tick, cpu);
		mevt->index = cpu;

		irq = irq_of_parse_and_map(np, cpu);
		if (!irq) {
			ret = -EINVAL;
			goto err_free_irqs;
		}

		irq_set_status_flags(irq, IRQ_NOAUTOEN);
		ret = request_irq(irq, exynos_mct_comp_isr,
				  IRQF_TIMER | IRQF_NOBALANCING | IRQF_PERCPU,
				  "exynos-mct-v3", mevt);
		if (ret) {
			irq_dispose_mapping(irq);
			goto err_free_irqs;
		}

		mevt->evt.irq = irq;
	}

	return 0;

err_free_irqs:
	pr_err("failed to request the interrupt of CPU %d: %d\n", cpu, ret);
	exynos_mct_free_irqs();

	return ret;
}

static int __init exynos_mct_init(struct device_node *np)
{
	struct clk *tick_clk;
	struct clk *mct_clk;
	int ret;

	reg_base = of_iomap(np, 0);
	if (!reg_base)
		return -ENOMEM;

	tick_clk = of_clk_get_by_name(np, "fin_pll");
	if (IS_ERR(tick_clk)) {
		ret = PTR_ERR(tick_clk);
		goto err_unmap;
	}

	osc_clk_rate = clk_get_rate(tick_clk);
	clk_put(tick_clk);
	if (!osc_clk_rate) {
		ret = -EINVAL;
		goto err_unmap;
	}

	mct_clk = of_clk_get_by_name(np, "mct");
	if (IS_ERR(mct_clk)) {
		ret = PTR_ERR(mct_clk);
		goto err_unmap;
	}

	ret = clk_prepare_enable(mct_clk);
	if (ret)
		goto err_put_clk;

	exynos_mct_set_compensation();
	exynos_mct_frc_start();

	ret = exynos_mct_request_irqs(np);
	if (ret)
		goto err_disable_clk;

	ret = clocksource_register_hz(&mct_frc, osc_clk_rate);
	if (ret)
		goto err_free_irqs;

	ret = cpuhp_setup_state(CPUHP_AP_EXYNOS4_MCT_TIMER_STARTING,
				"clockevents/exynos/mct_timer_v3:starting",
				exynos_mct_starting_cpu, exynos_mct_dying_cpu);
	if (ret)
		goto err_unregister;

	return 0;

err_unregister:
	clocksource_unregister(&mct_frc);
err_free_irqs:
	exynos_mct_free_irqs();
err_disable_clk:
	clk_disable_unprepare(mct_clk);
err_put_clk:
	clk_put(mct_clk);
err_unmap:
	iounmap(reg_base);

	return ret;
}

TIMER_OF_DECLARE(google_zumapro_mct, "google,zumapro-mct", exynos_mct_init);
