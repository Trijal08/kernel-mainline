// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 link and power management
 *
 * Copyright (C) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 *
 * The modem does not use ASPM L1. While it is idle, it is suspended with
 * runtime PM, and then the root port takes the PCIe link down and asserts
 * PERST#. Both sides use a GPIO to ask for the link.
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
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/reset.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>

#include "s5xxx.h"

/* Time for the modem to change its mind before the link goes down */
#define AUTOSUSPEND_DELAY_MS	30

/* Keep the link that long after traffic that usually is not the last */
#define LINK_BUSY_MS		500

#define LINK_RETRY_MS		100
#define LINK_MAX_ERRORS		10

/* The modem usually asks for the link some milliseconds after the host */
#define LINK_WAKE_TIMEOUT_MS	(5 * MSEC_PER_SEC)

/*
 * A modem that has not read everything is told again at most once a second. It
 * is booted again if one of the queues was not read from for a long time. Both
 * are only checked when the driver tries to release the link.
 */
#define STALL_REPEAT_MS		MSEC_PER_SEC
#define STALL_TIMEOUT_MS	(60 * MSEC_PER_SEC)

/* The modem samples @ap2cp_wakeup around a change of the link */
#define WAKEUP_DELAY_US		(5 * USEC_PER_MSEC)

#define LINK_POLL_US		USEC_PER_MSEC
#define LOCK_POLL_US		USEC_PER_MSEC
#define LINK_OFF_TIMEOUT_US	USEC_PER_SEC
#define LINK_RENEW_TIMEOUT_US	(4 * USEC_PER_SEC)

/* The modem usually has something to say when user space prepares to sleep */
#define SLEEP_TIMEOUT_US	(2 * USEC_PER_SEC)

/*
 * A modem 5400 has crashed when the system started to sleep in the first
 * seconds after its boot. The limit is not known, this is a lot more.
 */
#define POST_BOOT_SUSPEND_DELAY_MS	(30 * MSEC_PER_SEC)

#define RESET_TRIES		5

#define DOORBELL_TRIES		10
#define DOORBELL_DELAY_US	100

/* The PCI core can have saved either device while the link was dead */
static int s5xxx_load_config(struct s5xxx_modem *sm)
{
	int ret;

	ret = pci_load_saved_state(pci_upstream_bridge(sm->pdev),
				   sm->bridge_cfg);
	if (ret)
		return ret;

	return pci_load_saved_state(sm->pdev, sm->pdev_cfg);
}

/*
 * Do not use pci_reset_bus(), which would save the config space, as the modem
 * has lost it.
 */
static int s5xxx_link_reset_locked(struct s5xxx_modem *sm)
{
	int ret;

	ret = pci_bridge_secondary_bus_reset(pci_upstream_bridge(sm->pdev));
	if (ret)
		return ret;

	if (!pci_device_is_present(sm->pdev))
		return -ENOTCONN;

	/* The PCI core only restores the MSI registers of a device in D0 */
	ret = pci_set_power_state(sm->pdev, PCI_D0);
	if (ret)
		return ret;

	ret = pci_load_saved_state(sm->pdev, sm->pdev_cfg);
	if (ret)
		return ret;
	pci_restore_state(sm->pdev);

	return 0;
}

/*
 * The PCI core holds the lock of the modem, and usually that of the root port,
 * while s5xxx_reset_prepare() waits for the callers. So give up on either then.
 */
static int s5xxx_config_lock_one(struct s5xxx_modem *sm, struct pci_dev *pdev)
{
	bool locked;

	read_poll_timeout(pci_cfg_access_trylock, locked,
			  locked || READ_ONCE(sm->pci_reset), LOCK_POLL_US, 0,
			  false, pdev);

	return locked ? 0 : -EBUSY;
}

/* User space must not access the config space of either device in a reset */
static int s5xxx_config_lock(struct s5xxx_modem *sm)
{
	struct pci_dev *bridge = pci_upstream_bridge(sm->pdev);
	int ret;

	ret = s5xxx_config_lock_one(sm, bridge);
	if (ret)
		return ret;

	ret = s5xxx_config_lock_one(sm, sm->pdev);
	if (ret)
		pci_cfg_access_unlock(bridge);

	return ret;
}

static void s5xxx_config_unlock(struct s5xxx_modem *sm)
{
	pci_cfg_access_unlock(sm->pdev);
	pci_cfg_access_unlock(pci_upstream_bridge(sm->pdev));
}

static int s5xxx_link_reset(struct s5xxx_modem *sm)
{
	int ret;

	ret = s5xxx_config_lock(sm);
	if (ret)
		return ret;

	ret = s5xxx_link_reset_locked(sm);
	s5xxx_config_unlock(sm);

	return ret;
}

/*
 * The modem only answers after @ap2cp_wakeup. After a system sleep, the PCI
 * core sees active devices without a link.
 */
static int s5xxx_link_get_locked(struct s5xxx_modem *sm)
{
	struct pci_dev *bridge = pci_upstream_bridge(sm->pdev);
	int awake;
	int ret;

	guard(mutex)(&sm->link_lock);

	awake = gpiod_get_value_cansleep(sm->ap2cp_wakeup);
	if (awake < 0)
		return awake;

	ret = gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);
	if (ret)
		return ret;

	/* The modem needs time to wake before it can take a doorbell */
	if (!awake)
		fsleep(WAKEUP_DELAY_US);

	if (sm->link_ref)
		return 0;

	ret = pm_runtime_resume_and_get(&bridge->dev);
	if (ret)
		return ret;

	if (!pci_device_is_present(sm->pdev))
		ret = s5xxx_link_reset_locked(sm);
	if (!ret)
		ret = pm_runtime_resume_and_get(sm->dev);
	if (!ret)
		sm->link_ref = true;

	pm_runtime_put(&bridge->dev);

	return ret;
}

static int s5xxx_link_get(struct s5xxx_modem *sm)
{
	int ret;

	ret = s5xxx_config_lock(sm);
	if (ret)
		return ret;

	ret = s5xxx_link_get_locked(sm);
	s5xxx_config_unlock(sm);

	return ret;
}

/* Hold the link if it is up, but do not get it back */
bool s5xxx_link_get_if_up(struct s5xxx_modem *sm)
{
	guard(mutex)(&sm->link_lock);
	if (!sm->link_ref)
		sm->link_ref = pm_runtime_get_if_active(sm->dev) > 0;

	return sm->link_ref;
}

void s5xxx_link_put(struct s5xxx_modem *sm)
{
	guard(mutex)(&sm->link_lock);
	if (!sm->link_ref)
		return;

	sm->link_ref = false;
	pm_runtime_mark_last_busy(sm->dev);
	pm_runtime_put(sm->dev);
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

	ret = gpiod_set_value_cansleep(sm->ap2cp_wakeup, 0);
	if (ret)
		return ret;
	fsleep(WAKEUP_DELAY_US);
	s5xxx_link_put(sm);

	ret = read_poll_timeout(pm_runtime_suspended, suspended, suspended,
				LINK_POLL_US, LINK_OFF_TIMEOUT_US, false, pcie);
	if (ret)
		return ret;

	ret = read_poll_timeout(gpiod_get_value_cansleep, wakeup, wakeup,
				LINK_POLL_US, LINK_RENEW_TIMEOUT_US, false,
				sm->cp2ap_wakeup);
	if (wakeup < 0)
		return wakeup;
	if (ret)
		return ret;

	ret = gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);
	if (ret)
		return ret;
	fsleep(WAKEUP_DELAY_US);

	ret = s5xxx_link_get(sm);
	if (ret)
		return ret;

	return s5xxx_ring_doorbell(sm, S5XXX_DB_LINK_ACK);
}

/*
 * Resume first since the boot ROM only tolerates one link reset. If it misses
 * the link, it needs another reset itself.
 */
int s5xxx_reset(struct s5xxx_modem *sm, struct reset_control *reset)
{
	int ret;
	int i;

	/* A crashed modem only looks at @ap2cp_wakeup after the reset */
	if (READ_ONCE(sm->state) == S5XXX_STATE_CRASHED) {
		ret = gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1);
		if (ret)
			return ret;
	} else {
		ret = s5xxx_link_get(sm);
		if (ret && sm->link_ref)
			return ret;
	}

	/* The modem has no config space from here until the link is reset */
	ret = s5xxx_config_lock(sm);
	if (ret)
		return ret;

	for (i = 0; i < RESET_TRIES; i++) {
		ret = reset_control_reset(reset);
		if (ret)
			break;

		/* The boot ROM reads the memory as soon as it has the link */
		ret = s5xxx_load_config(sm);
		if (ret)
			break;

		if (sm->link_ref)
			ret = s5xxx_link_reset_locked(sm);
		else
			ret = s5xxx_link_get_locked(sm);
		if (!ret || reset == sm->dump_reset)
			break;
	}
	s5xxx_config_unlock(sm);

	return ret;
}

/*
 * The modem may not answer as soon as the link comes up. Callers holding
 * db_lock can spend up to 1 ms per call in udelay() alone.
 */
int s5xxx_ring_doorbell(struct s5xxx_modem *sm, u32 val)
{
	int i;

	for (i = 0; i < DOORBELL_TRIES; i++) {
		writel(val, sm->doorbell);
		if (!PCI_POSSIBLE_ERROR(readl(sm->doorbell)))
			return 0;
		if (!pci_device_is_present(sm->pdev))
			break;
		udelay(DOORBELL_DELAY_US);
	}

	return -ENOTCONN;
}

static bool s5xxx_msg_pending(struct s5xxx_modem *sm)
{
	return sm->pending_cmd || sm->pending_msgs;
}

/*
 * There is one word for all messages, and it is not known when the modem has
 * read it. The command goes first, as the modem repeats PHONE_START if it
 * misses INIT_END.
 */
static int s5xxx_flush_msgs(struct s5xxx_modem *sm)
{
	int ret;

	lockdep_assert_held(&sm->db_lock);

	if (sm->pending_cmd) {
		writel(sm->pending_cmd, sm->ipc + S5XXX_IPC_AP2CP_MSG);
		ret = s5xxx_ring_doorbell(sm, S5XXX_DB_MSG);
		if (ret)
			return ret;
		sm->pending_cmd = 0;
	}

	if (sm->pending_msgs) {
		writel(sm->pending_msgs, sm->ipc + S5XXX_IPC_AP2CP_MSG);
		ret = s5xxx_ring_doorbell(sm, S5XXX_DB_MSG);
		if (ret)
			return ret;
		sm->pending_msgs = 0;
	}

	return 0;
}

/* If the link is down, defer the message until the modem wakes up. */
static void s5xxx_send_msg_locked(struct s5xxx_modem *sm, u32 msg)
{
	lockdep_assert_held(&sm->db_lock);

	if (!s5xxx_msg_pending(sm))
		sm->db_deadline = jiffies +
				  msecs_to_jiffies(LINK_WAKE_TIMEOUT_MS);

	/* Commands use the same bits as the other messages */
	if (msg & S5XXX_MSG_CMD)
		sm->pending_cmd = msg;
	else
		sm->pending_msgs |= msg;

	if (!sm->link_up || s5xxx_flush_msgs(sm)) {
		sm->link_up = false;
		if (gpiod_set_value(sm->ap2cp_wakeup, 1))
			dev_err_ratelimited(sm->dev,
					    "Failed to request link\n");
		mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);
	}
}

void s5xxx_send_msg(struct s5xxx_modem *sm, u32 msg)
{
	guard(spinlock_bh)(&sm->db_lock);
	s5xxx_send_msg_locked(sm, msg);
}

void s5xxx_mark_busy(struct s5xxx_modem *sm)
{
	WRITE_ONCE(sm->busy_until, jiffies + msecs_to_jiffies(LINK_BUSY_MS));
}

/*
 * The modem reads the rings after the link was down once, so do not keep it up
 */
static bool s5xxx_link_is_busy(struct s5xxx_modem *sm)
{
	int i;

	if (!sm->link_armed)
		return false;

	for (i = 0; i < S5XXX_NUM_RINGS; i++)
		if (s5xxx_ring_pending(&sm->rings[i]))
			return true;

	return s5xxx_msg_pending(sm) || s5xxx_net_tx_pending(sm);
}

static void s5xxx_clear_stalls(struct s5xxx_modem *sm)
{
	int i;

	sm->stalled = false;
	for (i = 0; i < S5XXX_NUM_RINGS; i++)
		sm->rings[i].stall.pending = false;
	sm->ul_stall.pending = false;
}

/*
 * Called with the tail that is used to look for space, before each write. Later
 * the modem can be at the same position again, after a turn of the queue.
 */
void s5xxx_tx_progress(struct s5xxx_modem *sm, struct s5xxx_stall *stall,
		       u32 tail)
{
	guard(spinlock_bh)(&sm->db_lock);
	if (tail != stall->tail)
		stall->pending = false;
}

static bool s5xxx_queue_stalled(struct s5xxx_modem *sm,
				struct s5xxx_stall *stall, const char *name,
				u32 head, u32 tail)
{
	if (head == tail) {
		stall->pending = false;
		return false;
	}

	if (!stall->pending || tail != stall->tail) {
		stall->pending = true;
		stall->tail = tail;
		stall->since = jiffies;
		return false;
	}

	if (time_before_eq(jiffies, stall->since +
			   msecs_to_jiffies(STALL_TIMEOUT_MS)))
		return false;

	dev_err(sm->dev, "%s stalled, written up to %u and read up to %u\n",
		name, head, tail);

	return true;
}

/* Called while the modem has something to read, but does not want the link */
static void s5xxx_check_stall(struct s5xxx_modem *sm)
{
	static const char * const names[S5XXX_NUM_RINGS] = {
		[S5XXX_RING_FMT] = "FMT ring",
		[S5XXX_RING_RAW] = "RAW ring",
	};
	bool stalled = false;
	u32 head;
	u32 tail;
	int i;

	lockdep_assert_held(&sm->db_lock);

	for (i = 0; i < S5XXX_NUM_RINGS; i++) {
		s5xxx_ring_tx_ptrs(&sm->rings[i], &head, &tail);
		stalled |= s5xxx_queue_stalled(sm, &sm->rings[i].stall,
					       names[i], head, tail);
	}

	if (s5xxx_net_tx_pending(sm)) {
		s5xxx_net_tx_ptrs(sm, &head, &tail);
		stalled |= s5xxx_queue_stalled(sm, &sm->ul_stall, "Uplink",
					       head, tail);
	} else {
		sm->ul_stall.pending = false;
	}

	if (stalled) {
		s5xxx_crashed(sm, "stalled queue");
		return;
	}

	if (!sm->stalled) {
		sm->stalled = true;
		sm->stall_told = jiffies;
		return;
	}

	if (time_after(jiffies, sm->stall_told +
		       msecs_to_jiffies(STALL_REPEAT_MS))) {
		sm->stall_told = jiffies;
		s5xxx_send_msg_locked(sm, S5XXX_MSG_VALID | S5XXX_MSG_SEND_RAW |
				      S5XXX_MSG_SEND_FMT);
	}
}

/*
 * Tell the modem that the link goes down. With @sleep, the latency does not
 * matter.
 */
static bool s5xxx_link_release(struct s5xxx_modem *sm, bool sleep)
{
	int wakeup;

	guard(spinlock_bh)(&sm->db_lock);
	wakeup = gpiod_get_value(sm->cp2ap_wakeup);
	if (wakeup < 0)
		dev_err_ratelimited(sm->dev, "Failed to read wake GPIO: %d\n",
				    wakeup);

	if (!wakeup && s5xxx_link_is_busy(sm)) {
		s5xxx_check_stall(sm);
		return false;
	}

	/* A queue that is stuck does not count as read when the modem wakes */
	sm->stalled = false;
	if (wakeup)
		return false;
	s5xxx_clear_stalls(sm);

	if (!sleep && sm->link_armed &&
	    time_before(jiffies, READ_ONCE(sm->busy_until)))
		return false;

	if (gpiod_set_value(sm->ap2cp_wakeup, 0))
		return false;
	sm->link_up = false;

	return true;
}

/* The link is up again, so tell the modem what it has missed */
static int s5xxx_link_ready(struct s5xxx_modem *sm)
{
	int ret;

	guard(spinlock_bh)(&sm->db_lock);

	/* Without this the modem keeps what it wanted to send */
	ret = s5xxx_ring_doorbell(sm, S5XXX_DB_LINK_ACK);
	if (!ret) {
		sm->link_armed = true;
		ret = s5xxx_flush_msgs(sm);
	}
	sm->link_up = !ret;

	return ret;
}

static int s5xxx_link_wake(struct s5xxx_modem *sm)
{
	int ret;

	ret = s5xxx_link_get(sm);
	if (ret || READ_ONCE(sm->link_up))
		return ret;

	if (!pci_device_is_present(sm->pdev)) {
		ret = s5xxx_link_reset(sm);
		if (ret)
			return ret;
	}

	return s5xxx_link_ready(sm);
}

/* Arm the opposite level so a change while masked is not lost. */
static int s5xxx_wakeup_irq_set_type(struct s5xxx_modem *sm)
{
	int level = gpiod_get_raw_value(sm->cp2ap_wakeup);
	unsigned int type;

	if (level < 0)
		return level;

	type = level ? IRQ_TYPE_LEVEL_LOW : IRQ_TYPE_LEVEL_HIGH;
	return irq_set_irq_type(sm->wakeup_irq, type);
}

/*
 * Ask for the link if the modem has missed the doorbell, also again after
 * s5xxx_link_release(). Returns 1 while the modem has to answer.
 */
static int s5xxx_link_request(struct s5xxx_modem *sm)
{
	int ret;

	guard(spinlock_bh)(&sm->db_lock);
	if (!s5xxx_msg_pending(sm))
		return 0;

	ret = gpiod_set_value(sm->ap2cp_wakeup, 1);
	if (ret)
		return ret;

	return time_after(jiffies, sm->db_deadline) ? -ETIMEDOUT : 1;
}

/* Freezable, because the modem can only access the memory after the resume */
static void s5xxx_pm_work(struct work_struct *work)
{
	struct s5xxx_modem *sm = container_of(to_delayed_work(work),
					      struct s5xxx_modem, pm_work);
	int ret;

	if (!s5xxx_is_ready(sm))
		return;

	if (READ_ONCE(sm->wake_masked)) {
		ret = s5xxx_wakeup_irq_set_type(sm);
		if (ret)
			goto retry;
		WRITE_ONCE(sm->wake_masked, false);
		enable_irq(sm->wakeup_irq);
	}

	ret = gpiod_get_value_cansleep(sm->cp2ap_wakeup);
	if (ret < 0)
		goto retry;
	if (!ret) {
		ret = s5xxx_link_request(sm);
		if (ret == -ETIMEDOUT)
			goto crashed;
		if (ret < 0)
			goto retry;

		s5xxx_link_put(sm);
		if (ret)
			mod_delayed_work(system_freezable_wq, &sm->pm_work,
					 msecs_to_jiffies(LINK_RETRY_MS));
		else
			sm->relink_errors = 0;
		return;
	}

	ret = s5xxx_link_wake(sm);
	if (!ret) {
		sm->relink_errors = 0;
		return;
	}

retry:
	if (++sm->relink_errors < LINK_MAX_ERRORS) {
		mod_delayed_work(system_freezable_wq, &sm->pm_work,
				 msecs_to_jiffies(LINK_RETRY_MS));
		return;
	}

crashed:
	dev_err(sm->dev, "Failed to get the link back: %d\n", ret);
	s5xxx_crashed(sm, "link wake failed");
}

static irqreturn_t s5xxx_wakeup_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;

	disable_irq_nosync(irq);
	if (s5xxx_wakeup_irq_set_type(sm)) {
		dev_err_ratelimited(sm->dev, "Failed to arm wake interrupt\n");
		WRITE_ONCE(sm->wake_masked, true);
	} else {
		enable_irq(irq);
	}

	mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);

	return IRQ_HANDLED;
}

/* From here on the modem can take the link down */
int s5xxx_pm_start(struct s5xxx_modem *sm)
{
	int ret;

	ret = s5xxx_wakeup_irq_set_type(sm);
	if (ret)
		return ret;

	enable_irq(sm->wakeup_irq);
	mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);

	return 0;
}

/* The wakeup event is for autosleep, s5xxx_pm_prepare() stops the others */
void s5xxx_pm_delay_suspend(struct s5xxx_modem *sm)
{
	sm->online_since = jiffies;
	pm_wakeup_dev_event(sm->dev, POST_BOOT_SUSPEND_DELAY_MS, false);
}

/* Called when s5xxx_is_ready() is no longer true, which stops the work */
void s5xxx_pm_stop(struct s5xxx_modem *sm)
{
	pm_relax(sm->dev);
	disable_irq(sm->wakeup_irq);
	cancel_delayed_work_sync(&sm->pm_work);
	if (sm->wake_masked) {
		sm->wake_masked = false;
		enable_irq(sm->wakeup_irq);
	}
}

/* A message for the modem that ran before must not block those for this one */
void s5xxx_pm_reset(struct s5xxx_modem *sm)
{
	spin_lock_bh(&sm->db_lock);
	sm->link_up = true;
	sm->link_armed = false;
	sm->busy_until = jiffies;
	sm->pending_cmd = 0;
	sm->pending_msgs = 0;
	s5xxx_clear_stalls(sm);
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

/* The PCI core resumes the device first, which needs @ap2cp_wakeup */
static int s5xxx_pm_prepare(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);
	int ret;

	switch (READ_ONCE(sm->state)) {
	case S5XXX_STATE_OFF:
		return 0;
	case S5XXX_STATE_ONLINE:
		if (time_before(jiffies, sm->online_since +
				msecs_to_jiffies(POST_BOOT_SUSPEND_DELAY_MS)))
			return -EBUSY;

		ret = s5xxx_link_wake(sm);

		/* This runs when the system is awake again */
		if (ret)
			mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);
		return ret;
	default:
		return -EBUSY;
	}
}

/* The modem would wake the system up at once if a transfer was not complete */
static int s5xxx_pm_suspend(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);
	bool idle;
	int ret;
	int err;

	/* The modem can only be booted again when the system is awake */
	if (READ_ONCE(sm->state) == S5XXX_STATE_CRASHED)
		return -EBUSY;

	if (!s5xxx_is_ready(sm))
		return 0;

	if (read_poll_timeout(s5xxx_link_release, idle, idle,
			      AUTOSUSPEND_DELAY_MS * USEC_PER_MSEC,
			      SLEEP_TIMEOUT_US, true, sm, true)) {
		dev_dbg(dev, "Not ready to sleep\n");
		return -EBUSY;
	}

	ret = pci_save_state(sm->pdev);
	if (ret)
		goto wake;
	ret = pci_set_power_state(sm->pdev, PCI_D3hot);
	if (ret)
		goto restore;

	s5xxx_publish_time(sm);
	ret = gpiod_set_value_cansleep(sm->ap2cp_active, 0);
	if (!ret) {
		s5xxx_link_put(sm);
		return 0;
	}

	if (gpiod_set_value_cansleep(sm->ap2cp_active, 1))
		dev_warn(dev, "Failed to signal resume\n");
restore:
	if (gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1))
		dev_warn(dev, "Failed to request link\n");
	if (pci_set_power_state(sm->pdev, PCI_D0)) {
		dev_err(dev, "Failed to return to D0\n");
		s5xxx_crashed(sm, "failed suspend");
		return ret;
	}
	pci_restore_state(sm->pdev);
wake:
	/* If this fails, the next message or request gets the link back */
	err = s5xxx_link_wake(sm);
	if (err)
		dev_warn(dev, "Failed to wake the link: %d\n", err);

	return ret;
}

/*
 * The interrupt does not see a request from after s5xxx_pm_suspend(), and the
 * work is frozen. From here on, a request is a wakeup event.
 */
static int s5xxx_pm_suspend_noirq(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);
	int wakeup;

	if (READ_ONCE(sm->state) == S5XXX_STATE_CRASHED)
		return -EBUSY;

	if (!s5xxx_is_ready(sm))
		return 0;

	wakeup = gpiod_get_value(sm->cp2ap_wakeup);
	if (wakeup)
		return wakeup < 0 ? wakeup : -EBUSY;

	/* Let the driver restore the saved state after waking the modem. */
	sm->pdev->state_saved = false;

	return 0;
}

/*
 * The modem needs @ap2cp_wakeup first. The PCI core leaves it suspended, unless
 * its wakeup is disabled. The attempt to resume it then fails, and the reset of
 * the link in s5xxx_link_wake() is what gets it back.
 */
static int s5xxx_pm_resume(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	s5xxx_publish_time(sm);
	if (gpiod_set_value_cansleep(sm->ap2cp_active, 1))
		dev_warn(dev, "Failed to signal resume\n");

	if (!s5xxx_is_ready(sm))
		return 0;

	if (gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1))
		dev_warn(dev, "Failed to request link\n");

	if (pm_runtime_suspended(dev) &&
	    pci_load_saved_state(sm->pdev, sm->pdev_cfg))
		dev_warn(dev, "Failed to load PCI state\n");

	/* If this fails, s5xxx_pm_work() tries it again */
	s5xxx_link_wake(sm);

	return 0;
}

/* The interrupts are off now, so no crash can get into the image after this */
static int s5xxx_pm_freeze_noirq(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	return READ_ONCE(sm->state) == S5XXX_STATE_CRASHED ? -EBUSY : 0;
}

/*
 * The modem has lost its firmware and is booted again after the resume. While
 * the image is made, s5xxx_pm_prepare() keeps the link up, the interrupts are
 * off, and the modem only writes to reserved memory that is not in the image.
 */
static int s5xxx_pm_restore(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	if (gpiod_set_value_cansleep(sm->ap2cp_active, 1))
		dev_warn(dev, "Failed to signal resume\n");

	/* The state in the image can be older than the last boot */
	sm->boot_tried = true;
	s5xxx_restart(sm);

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

	fsleep(WAKEUP_DELAY_US);

	return 0;
}

static int s5xxx_pm_runtime_resume(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	if (!s5xxx_is_ready(sm))
		return 0;

	if (gpiod_set_value_cansleep(sm->ap2cp_wakeup, 1) ||
	    s5xxx_link_ready(sm))
		mod_delayed_work(system_freezable_wq, &sm->pm_work, 0);

	return 0;
}

void s5xxx_pm_enable(struct s5xxx_modem *sm)
{
	pm_runtime_set_autosuspend_delay(sm->dev, AUTOSUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(sm->dev);
}

static void s5xxx_clear_wakeup_capable(void *dev)
{
	device_set_wakeup_capable(dev, false);
}

static void s5xxx_disable_wakeup(void *dev)
{
	device_wakeup_disable(dev);
}

/* The PCI core has set the capability already if the modem supports PME */
static int s5xxx_init_wakeup(struct device *dev)
{
	int ret;

	if (!device_can_wakeup(dev)) {
		device_set_wakeup_capable(dev, true);
		ret = devm_add_action_or_reset(dev, s5xxx_clear_wakeup_capable,
					       dev);
		if (ret)
			return ret;
	}

	if (device_may_wakeup(dev))
		return 0;

	ret = device_wakeup_enable(dev);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, s5xxx_disable_wakeup, dev);
}

int s5xxx_pm_init(struct s5xxx_modem *sm)
{
	struct device *dev = sm->dev;
	int ret;

	spin_lock_init(&sm->db_lock);
	mutex_init(&sm->link_lock);
	INIT_DELAYED_WORK(&sm->pm_work, s5xxx_pm_work);

	/* From the PCI core, for the probe */
	sm->link_ref = true;

	sm->wakeup_irq = gpiod_to_irq(sm->cp2ap_wakeup);
	if (sm->wakeup_irq < 0)
		return dev_err_probe(dev, sm->wakeup_irq,
				     "Failed to get wakeup interrupt\n");

	ret = devm_request_irq(dev, sm->wakeup_irq, s5xxx_wakeup_irq,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			       "s5xxx-wakeup", sm);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to request wakeup interrupt\n");

	ret = s5xxx_init_wakeup(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable wakeup\n");

	return devm_pm_set_wake_irq(dev, sm->wakeup_irq);
}

const struct dev_pm_ops s5xxx_pm_ops = {
	.prepare = pm_sleep_ptr(s5xxx_pm_prepare),
	.complete = pm_sleep_ptr(s5xxx_pm_complete),
	.suspend = pm_sleep_ptr(s5xxx_pm_suspend),
	.resume = pm_sleep_ptr(s5xxx_pm_resume),
	.restore = pm_sleep_ptr(s5xxx_pm_restore),
	.suspend_noirq = pm_sleep_ptr(s5xxx_pm_suspend_noirq),
	.freeze_noirq = pm_sleep_ptr(s5xxx_pm_freeze_noirq),
	RUNTIME_PM_OPS(s5xxx_pm_runtime_suspend, s5xxx_pm_runtime_resume, NULL)
};
