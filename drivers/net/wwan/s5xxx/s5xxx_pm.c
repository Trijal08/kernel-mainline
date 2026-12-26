// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 link and power management
 *
 * Copyright (c) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (c) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The modem doesn't use ASPM L1. While it is idle, it is suspended with runtime
 * PM, and then the root port takes the PCIe link down and asserts PERST#. Both
 * sides use a GPIO to ask for the link.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/pci.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeirq.h>
#include <linux/reset.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>

#include "s5xxx.h"

/* Time for the modem to change its mind before the link goes down */
#define AUTOSUSPEND_DELAY_MS	30

/* Keep the link that long after traffic that usually isn't the last */
#define LINK_BUSY_MS		500

#define LINK_RETRY_MS		100
#define LINK_MAX_ERRORS		10

/* The modem samples @ap2cp_wakeup around a change of the link */
#define WAKEUP_DELAY_US		(5 * USEC_PER_MSEC)

#define LINK_POLL_US		USEC_PER_MSEC
#define LINK_OFF_TIMEOUT_US	USEC_PER_SEC
#define LINK_RENEW_TIMEOUT_US	(4 * USEC_PER_SEC)

/* The modem usually has something to say when user space prepares to sleep */
#define SLEEP_TIMEOUT_US	(2 * USEC_PER_SEC)

/*
 * Take the link down and up again. The modem has lost its config space then, and
 * after a crash or a power cycle it can't be read before that. So don't use
 * pci_reset_bus(), which would save it.
 */
int s5xxx_link_reset(struct s5xxx_modem *sm)
{
	struct pci_dev *bridge = pci_upstream_bridge(sm->pdev);
	int ret;

	pci_cfg_access_lock(bridge);
	ret = pci_bridge_secondary_bus_reset(bridge);
	pci_cfg_access_unlock(bridge);
	if (ret)
		return ret;

	if (!pci_device_is_present(sm->pdev))
		return -ENOTCONN;

	/* The PCI core only restores the MSI registers of a device in D0 */
	ret = pci_set_power_state(sm->pdev, PCI_D0);
	if (ret)
		return ret;

	pci_load_saved_state(sm->pdev, sm->pdev_cfg);
	pci_restore_state(sm->pdev);

	return 0;
}

/*
 * Keep the link for the modem or while it boots. The modem does not answer
 * before it has seen @ap2cp_wakeup, so that comes first. After a system sleep
 * the root port and the modem are active for the PCI core, but without a link.
 */
static int s5xxx_link_get(struct s5xxx_modem *sm)
{
	struct pci_dev *bridge = pci_upstream_bridge(sm->pdev);
	int ret;

	gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);

	if (sm->link_ref)
		return 0;

	ret = pm_runtime_resume_and_get(&bridge->dev);
	if (ret)
		return ret;

	if (!pci_device_is_present(sm->pdev))
		ret = s5xxx_link_reset(sm);
	if (!ret)
		ret = pm_runtime_resume_and_get(sm->dev);
	if (!ret)
		sm->link_ref = true;

	pm_runtime_put(&bridge->dev);

	return ret;
}

static void s5xxx_link_put(struct s5xxx_modem *sm)
{
	if (!sm->link_ref)
		return;

	sm->link_ref = false;
	pm_runtime_mark_last_busy(sm->dev);
	pm_runtime_put_autosuspend(sm->dev);
}

/*
 * The bootloader wants a new link before it uses the shared memory. It may only
 * ask for it once the old one is down, so a reset of the link is not enough.
 */
int s5xxx_link_renew(struct s5xxx_modem *sm)
{
	struct device *pcie = pci_find_host_bridge(sm->pdev->bus)->dev.parent;
	bool suspended;
	int wakeup;
	int ret;

	gpiod_set_value_cansleep(sm->ap2cp_wakeup, 0);
	fsleep(WAKEUP_DELAY_US);
	s5xxx_link_put(sm);

	ret = read_poll_timeout(pm_runtime_suspended, suspended, suspended,
				LINK_POLL_US, LINK_OFF_TIMEOUT_US, false, pcie);
	if (ret)
		return ret;

	ret = read_poll_timeout(gpiod_get_value_cansleep, wakeup, wakeup > 0,
				LINK_POLL_US, LINK_RENEW_TIMEOUT_US, false,
				sm->cp2ap_wakeup);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);
	fsleep(WAKEUP_DELAY_US);

	ret = s5xxx_link_get(sm);
	if (ret)
		return ret;

	return s5xxx_ring_doorbell(sm, S5XXX_DB_LINK_ACK);
}

/*
 * Power cycle the modem, which breaks the link and leaves it in its boot ROM.
 * That only copes with a single reset of the link, and getting the link may be
 * one. So get it before, unless the modem no longer answers.
 */
int s5xxx_reset(struct s5xxx_modem *sm)
{
	bool dead = s5xxx_link_get(sm);
	int ret;

	ret = reset_control_reset(sm->modem_reset);
	if (ret)
		return ret;

	return dead ? s5xxx_link_get(sm) : s5xxx_link_reset(sm);
}

/* Give the modem up */
void s5xxx_off(struct s5xxx_modem *sm)
{
	WRITE_ONCE(sm->state, S5XXX_STATE_OFF);
	s5xxx_link_put(sm);
}

/* The modem needs a moment after the link came up until it answers */
int s5xxx_ring_doorbell(struct s5xxx_modem *sm, u32 val)
{
	int i;

	for (i = 0; i < 10; i++) {
		writel(val, sm->doorbell);
		if (!PCI_POSSIBLE_ERROR(readl(sm->doorbell)))
			return 0;
		if (!pci_device_is_present(sm->pdev))
			break;
		udelay(100);
	}

	return -ENOTCONN;
}

/*
 * Send a message, or ask the modem for the link if it is down. The modem agrees
 * through its own GPIO, before that the link can't come up.
 */
void s5xxx_send_msg(struct s5xxx_modem *sm, u32 msg)
{
	spin_lock_bh(&sm->db_lock);

	writel(msg, sm->ipc + S5XXX_IPC_AP2CP_MSG);

	if (!sm->link_up || s5xxx_ring_doorbell(sm, S5XXX_DB_MSG)) {
		sm->link_up = false;
		sm->db_pending = true;
		gpiod_set_value(sm->ap2cp_wakeup, 1);
		mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);
	}

	spin_unlock_bh(&sm->db_lock);
}

void s5xxx_mark_busy(struct s5xxx_modem *sm)
{
	WRITE_ONCE(sm->busy_until, jiffies + msecs_to_jiffies(LINK_BUSY_MS));
}

/*
 * The modem only starts to read the rings when the link comes back for the
 * first time, so until then nothing may keep the link up.
 */
static bool s5xxx_link_is_busy(struct s5xxx_modem *sm)
{
	int i;

	if (!sm->link_armed)
		return false;

	for (i = 0; i < S5XXX_NUM_RINGS; i++)
		if (s5xxx_ring_pending(&sm->rings[i]))
			return true;

	return sm->db_pending;
}

/*
 * Tell the modem that the link goes down, unless one of the sides needs it. With
 * @sleep, the latency of the next message does not matter.
 */
static bool s5xxx_link_release(struct s5xxx_modem *sm, bool sleep)
{
	guard(spinlock_bh)(&sm->db_lock);

	if (gpiod_get_value(sm->cp2ap_wakeup) || s5xxx_link_is_busy(sm))
		return false;

	if (!sleep && sm->link_armed &&
	    time_before(jiffies, READ_ONCE(sm->busy_until)))
		return false;

	sm->link_up = false;
	gpiod_set_value(sm->ap2cp_wakeup, 0);

	return true;
}

/* The link is up again, so tell the modem what it has missed */
static int s5xxx_link_ready(struct s5xxx_modem *sm)
{
	int ret;

	spin_lock_bh(&sm->db_lock);
	/* Without this the modem keeps what it wanted to send */
	ret = s5xxx_ring_doorbell(sm, S5XXX_DB_LINK_ACK);
	if (!ret) {
		sm->link_armed = true;
		if (sm->db_pending)
			ret = s5xxx_ring_doorbell(sm, S5XXX_DB_MSG);
		if (!ret)
			sm->db_pending = false;
	}
	sm->link_up = !ret;
	spin_unlock_bh(&sm->db_lock);

	return ret;
}

static int s5xxx_link_wake(struct s5xxx_modem *sm)
{
	int ret;

	ret = s5xxx_link_get(sm);
	if (ret || READ_ONCE(sm->link_up))
		return ret;

	/* The link was lost since. The modem does not cope with a needless reset. */
	if (!pci_device_is_present(sm->pdev)) {
		ret = s5xxx_link_reset(sm);
		if (ret)
			return ret;
	}

	return s5xxx_link_ready(sm);
}

/*
 * Follow what the modem wants. This is freezable because the interrupt can come
 * before the memory that the modem would access has been resumed.
 */
static void s5xxx_pm_work(struct work_struct *work)
{
	struct s5xxx_modem *sm = container_of(to_delayed_work(work),
					      struct s5xxx_modem, pm_work);
	int ret;

	if (!s5xxx_is_ready(sm))
		return;

	if (!gpiod_get_value_cansleep(sm->cp2ap_wakeup)) {
		s5xxx_link_put(sm);
		return;
	}

	ret = s5xxx_link_wake(sm);
	if (!ret) {
		sm->relink_errors = 0;
		return;
	}

	if (++sm->relink_errors < LINK_MAX_ERRORS) {
		mod_delayed_work(system_freezable_wq, &sm->pm_work,
				 msecs_to_jiffies(LINK_RETRY_MS));
		return;
	}

	dev_err(sm->dev, "failed to get the link back: %d\n", ret);
	s5xxx_crashed(sm);
}

/*
 * This is a level interrupt whose polarity always is the level that the GPIO
 * does not have. With an edge interrupt, a request of the modem from before the
 * interrupt was enabled would be lost, and it does not repeat it.
 */
static void s5xxx_wakeup_irq_set_type(struct s5xxx_modem *sm)
{
	irq_set_irq_type(sm->wakeup_irq, gpiod_get_value(sm->cp2ap_wakeup) ?
			 IRQ_TYPE_LEVEL_LOW : IRQ_TYPE_LEVEL_HIGH);
}

static irqreturn_t s5xxx_wakeup_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;

	disable_irq_nosync(irq);
	s5xxx_wakeup_irq_set_type(sm);
	enable_irq(irq);

	mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);

	return IRQ_HANDLED;
}

/* From here on the modem can take the link down */
void s5xxx_pm_start(struct s5xxx_modem *sm)
{
	s5xxx_wakeup_irq_set_type(sm);
	enable_irq(sm->wakeup_irq);
	mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);
}

/* Called when s5xxx_is_ready() is no longer true, which stops the work */
void s5xxx_pm_stop(struct s5xxx_modem *sm)
{
	disable_irq(sm->wakeup_irq);
	cancel_delayed_work_sync(&sm->pm_work);
}

/*
 * Called before the modem boots, with the link up. A message that could not be
 * sent to the modem that ran before must not keep this one from getting any.
 */
void s5xxx_pm_reset(struct s5xxx_modem *sm)
{
	spin_lock_bh(&sm->db_lock);
	sm->link_up = true;
	sm->link_armed = false;
	sm->db_pending = false;
	spin_unlock_bh(&sm->db_lock);

	sm->relink_errors = 0;
}

/* The modem uses this to match the times in its log to the system's */
static void s5xxx_publish_time(struct s5xxx_modem *sm)
{
	struct timespec64 ts;

	ktime_get_ts64(&ts);
	writel(FIELD_PREP(S5XXX_TIME_SEC, (u32)ts.tv_sec % 3600) |
	       FIELD_PREP(S5XXX_TIME_USEC, ts.tv_nsec / NSEC_PER_USEC),
	       sm->ipc + S5XXX_IPC_AP2CP_TIME);
}

/*
 * The PCI core resumes the device before it suspends it, and can't do that
 * without @ap2cp_wakeup.
 */
static int s5xxx_pm_prepare(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);
	int ret;

	switch (READ_ONCE(sm->state)) {
	case S5XXX_STATE_OFF:
		return 0;
	case S5XXX_STATE_ONLINE:
		ret = s5xxx_link_wake(sm);
		/* This runs when the system is awake again */
		if (ret)
			mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);
		return ret;
	default:
		return -EBUSY;
	}
}

/*
 * If the link went down during a transfer, the modem would ask for it again at
 * once and wake up the system. So wait until it is idle, and otherwise do not
 * sleep.
 */
static int s5xxx_pm_suspend(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);
	bool idle;
	int ret;

	if (!s5xxx_is_ready(sm))
		return 0;

	if (read_poll_timeout(s5xxx_link_release, idle, idle,
			      AUTOSUSPEND_DELAY_MS * USEC_PER_MSEC,
			      SLEEP_TIMEOUT_US, true, sm, true)) {
		dev_dbg(dev, "not ready to sleep\n");
		return -EBUSY;
	}

	pci_save_state(sm->pdev);
	ret = pci_set_power_state(sm->pdev, PCI_D3hot);
	if (ret)
		return ret;

	s5xxx_link_put(sm);
	s5xxx_publish_time(sm);
	gpiod_set_value_cansleep(sm->ap2cp_active, 0);

	return 0;
}

/*
 * The work has been frozen since before s5xxx_pm_prepare(). If the modem has
 * asked for the link since s5xxx_pm_suspend(), the interrupt now waits for it
 * to let go of the link again, and the request would only be seen after the
 * sleep. From here on a request is a wakeup event.
 */
static int s5xxx_pm_suspend_noirq(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	if (!s5xxx_is_ready(sm))
		return 0;

	if (gpiod_get_value(sm->cp2ap_wakeup))
		return -EBUSY;

	/* Keep the PCI core from restoring it before the modem can be reached */
	sm->pdev->state_saved = false;

	return 0;
}

/*
 * The PCI core has left the modem suspended, because it does not answer before
 * it has seen @ap2cp_wakeup.
 */
static int s5xxx_pm_resume(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	if (!s5xxx_is_ready(sm))
		return 0;

	s5xxx_publish_time(sm);
	gpiod_set_value_cansleep(sm->ap2cp_active, 1);
	gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);

	if (pm_runtime_suspended(dev))
		pci_load_saved_state(sm->pdev, sm->pdev_cfg);

	/* If this fails, s5xxx_pm_work() tries it again */
	s5xxx_link_wake(sm);

	return 0;
}

/* Let the modem sleep again if it is idle */
static void s5xxx_pm_complete(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);
}

static int s5xxx_pm_runtime_suspend(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	if (!s5xxx_is_ready(sm))
		return 0;

	if (!s5xxx_link_release(sm, false)) {
		/* Try again after the delay */
		pm_runtime_mark_last_busy(dev);
		return -EBUSY;
	}

	fsleep(5000);

	return 0;
}

static int s5xxx_pm_runtime_resume(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	if (!s5xxx_is_ready(sm))
		return 0;

	gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);
	if (s5xxx_link_ready(sm))
		mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);

	return 0;
}

int s5xxx_pm_init(struct s5xxx_modem *sm)
{
	struct device *dev = sm->dev;
	int ret;

	spin_lock_init(&sm->db_lock);
	INIT_DELAYED_WORK(&sm->pm_work, s5xxx_pm_work);
	/* From the PCI core, for the probe */
	sm->link_ref = true;

	pm_runtime_set_autosuspend_delay(dev, AUTOSUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(dev);

	sm->wakeup_irq = gpiod_to_irq(sm->cp2ap_wakeup);
	if (sm->wakeup_irq < 0)
		return dev_err_probe(dev, sm->wakeup_irq,
				     "failed to get wakeup interrupt\n");

	ret = devm_request_irq(dev, sm->wakeup_irq, s5xxx_wakeup_irq,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			       "s5xxx-wakeup", sm);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to request wakeup interrupt\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	return devm_pm_set_wake_irq(dev, sm->wakeup_irq);
}

const struct dev_pm_ops s5xxx_pm_ops = {
	.prepare = pm_sleep_ptr(s5xxx_pm_prepare),
	.complete = pm_sleep_ptr(s5xxx_pm_complete),
	SYSTEM_SLEEP_PM_OPS(s5xxx_pm_suspend, s5xxx_pm_resume)
	.suspend_noirq = pm_sleep_ptr(s5xxx_pm_suspend_noirq),
	RUNTIME_PM_OPS(s5xxx_pm_runtime_suspend, s5xxx_pm_runtime_resume, NULL)
};
