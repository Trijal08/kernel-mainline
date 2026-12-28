// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 PCIe driver
 *
 * Copyright (C) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>

#include "s5xxx.h"

#define S5XXX_BAR_DOORBELL	0

/* Time for user space to open the RFS port before the modem asks for files */
#define OPEN_TIMEOUT_MS		2000

/* A crash before this delays the next boot if there was a retry before */
#define STABLE_BOOT_MS		(60 * MSEC_PER_SEC)

/* The first retry is immediate, then the delay doubles up to the maximum */
#define BOOT_RETRY_MIN_MS	(30 * MSEC_PER_SEC)
#define BOOT_RETRY_MAX_MS	(960 * MSEC_PER_SEC)

/* Returns the old state, and only changes it if the modem was running */
static enum s5xxx_state s5xxx_set_crashed(struct s5xxx_modem *sm)
{
	enum s5xxx_state state = READ_ONCE(sm->state);

	do {
		if (state != S5XXX_STATE_READY && state != S5XXX_STATE_ONLINE)
			break;
	} while (!try_cmpxchg(&sm->state, &state, S5XXX_STATE_CRASHED));

	return state;
}

static void s5xxx_boot_again(struct s5xxx_modem *sm, enum s5xxx_state state)
{
	/* No reply will come any more */
	complete(&sm->gnss_reply);

	/* The boot work still runs before the modem is online, so wake it */
	if (state == S5XXX_STATE_READY)
		complete_all(&sm->opened);
	else
		queue_delayed_work(system_freezable_wq, &sm->boot_work, 0);
}

void s5xxx_crashed(struct s5xxx_modem *sm, const char *reason)
{
	enum s5xxx_state state = s5xxx_set_crashed(sm);

	if (state != S5XXX_STATE_READY && state != S5XXX_STATE_ONLINE)
		return;

	dev_err(sm->dev, "Modem crashed (%s), error %#x\n", reason,
		readl(sm->boot + S5XXX_BOOT_ERR_REPORT));
	s5xxx_boot_again(sm, state);
}

/*
 * Boot a modem that has lost its firmware, but did not crash. Called while
 * @boot_work is frozen. An interrupt can already have taken this for a crash.
 */
void s5xxx_restart(struct s5xxx_modem *sm)
{
	enum s5xxx_state state = s5xxx_set_crashed(sm);

	sm->restarted = true;
	if (state == S5XXX_STATE_READY || state == S5XXX_STATE_ONLINE)
		s5xxx_boot_again(sm, state);
}

static irqreturn_t s5xxx_active_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;
	int active = gpiod_get_value(sm->cp2ap_active);

	if (active < 0)
		dev_err_ratelimited(sm->dev, "Failed to read active: %d\n",
				    active);
	else if (!active && READ_ONCE(sm->state) == S5XXX_STATE_ONLINE)
		s5xxx_crashed(sm, "CP2AP_ACTIVE interrupt");

	return IRQ_HANDLED;
}

static irqreturn_t s5xxx_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;
	u32 msg;

	if (READ_ONCE(sm->state) == S5XXX_STATE_OFF)
		return IRQ_NONE;

	/* Packets do not always come with a message */
	if (READ_ONCE(sm->state) == S5XXX_STATE_ONLINE)
		napi_schedule(&sm->napi);

	msg = readl(sm->ipc + S5XXX_IPC_CP2AP_MSG);
	if (!(msg & S5XXX_MSG_VALID))
		return IRQ_HANDLED;

	if (msg & S5XXX_MSG_CMD)
		set_bit(FIELD_GET(S5XXX_MSG_CMD_MASK, msg), sm->irq_cmds);
	else
		atomic_or(msg, &sm->irq_msgs);

	return IRQ_WAKE_THREAD;
}

static void s5xxx_handle_init_start(struct s5xxx_modem *sm)
{
	/* The firmware has started over, and waits for a new handshake */
	s5xxx_crashed(sm, "INIT_START");
	if (READ_ONCE(sm->state) != S5XXX_STATE_BOOT)
		return;

	s5xxx_net_publish_rings(sm);

	/* The modem does not use the rings without S5XXX_CAP_UL_PKTPROC */
	writel(S5XXX_CAP_UL_PKTPROC | S5XXX_CAP_EXT_CHANNELS,
	       sm->ipc + S5XXX_IPC_CAP);
	s5xxx_send_msg(sm, S5XXX_MSG_VALID | S5XXX_MSG_CMD |
		       S5XXX_CMD_PIF_INIT_DONE);
}

/* The modem repeats PHONE_START every 100 ms until it gets INIT_END */
static void s5xxx_handle_phone_start(struct s5xxx_modem *sm)
{
	if (READ_ONCE(sm->state) == S5XXX_STATE_ONLINE) {
		s5xxx_send_msg(sm, S5XXX_MSG_VALID | S5XXX_MSG_CMD |
			       S5XXX_CMD_INIT_END);
	} else if (READ_ONCE(sm->state) == S5XXX_STATE_BOOT) {
		complete(&sm->started);
	}
}

static void s5xxx_handle_crash(struct s5xxx_modem *sm, const char *reason)
{
	/* The command comes only once, so keep it for s5xxx_start_boot() */
	if (READ_ONCE(sm->state) == S5XXX_STATE_BOOT) {
		sm->boot_crashed = true;
		complete(&sm->started);
		return;
	}

	s5xxx_crashed(sm, reason);
}

static irqreturn_t s5xxx_irq_thread(int irq, void *data)
{
	struct s5xxx_modem *sm = data;
	u32 msgs;

	msgs = atomic_xchg(&sm->irq_msgs, 0);
	if (test_and_clear_bit(S5XXX_CMD_INIT_START, sm->irq_cmds))
		s5xxx_handle_init_start(sm);
	if (test_and_clear_bit(S5XXX_CMD_PHONE_START, sm->irq_cmds))
		s5xxx_handle_phone_start(sm);
	if (test_and_clear_bit(S5XXX_CMD_CRASH_RESET, sm->irq_cmds))
		s5xxx_handle_crash(sm, "CRASH_RESET");
	if (test_and_clear_bit(S5XXX_CMD_CRASH_EXIT, sm->irq_cmds))
		s5xxx_handle_crash(sm, "CRASH_EXIT");

	if (msgs && s5xxx_is_ready(sm)) {
		s5xxx_ring_rx(&sm->rings[S5XXX_RING_RAW], msgs);
		s5xxx_ring_rx(&sm->rings[S5XXX_RING_FMT], msgs);
	}

	return IRQ_HANDLED;
}

/* Called with the interrupt disabled */
static void s5xxx_stop_boot_irq_off(struct s5xxx_modem *sm)
{
	s5xxx_rings_stop(sm);
	s5xxx_net_stop(sm);
	cancel_delayed_work_sync(&sm->pm_work);
}

static void s5xxx_stop_boot(struct s5xxx_modem *sm)
{
	disable_irq(pci_irq_vector(sm->pdev, 0));
	s5xxx_stop_boot_irq_off(sm);
}

/* Boot the modem, but do not let it run yet */
static int s5xxx_start_boot(struct s5xxx_modem *sm)
{
	int irq = pci_irq_vector(sm->pdev, 0);
	int ret;

	WRITE_ONCE(sm->state, S5XXX_STATE_BOOT);
	reinit_completion(&sm->started);
	reinit_completion(&sm->opened);
	bitmap_zero(sm->irq_cmds, S5XXX_MSG_CMD_MASK + 1);
	atomic_set(&sm->irq_msgs, 0);
	sm->boot_crashed = false;
	sm->restarted = false;
	s5xxx_pm_reset(sm);

	/* An interrupt from before the reset must not find an old command */
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_MSG);

	/* The handler can run on another CPU at once */
	wmb();
	enable_irq(irq);

	ret = s5xxx_boot(sm);
	if (ret) {
		s5xxx_stop_boot(sm);
		return ret;
	}

	/* The handler must not see the new rings in the old state */
	disable_irq(irq);
	if (sm->boot_crashed) {
		dev_err(sm->dev, "The firmware crashed while it started\n");
		s5xxx_stop_boot_irq_off(sm);
		return -ECONNRESET;
	}

	s5xxx_net_start(sm);
	s5xxx_rings_reset(sm, S5XXX_IPC_MAGIC_RUN);
	WRITE_ONCE(sm->state, S5XXX_STATE_READY);
	enable_irq(irq);

	return 0;
}

static int s5xxx_online(struct s5xxx_modem *sm)
{
	int ret;

	ret = s5xxx_ports_register(sm);
	if (ret)
		return ret;
	ret = s5xxx_net_register(sm);
	if (ret)
		return ret;
	ret = s5xxx_pm_start(sm);
	if (ret)
		return ret;

	/* The modem asks for its configuration once, so wait for a daemon */
	wait_for_completion_timeout(&sm->opened,
				    msecs_to_jiffies(OPEN_TIMEOUT_MS));

	s5xxx_pm_delay_suspend(sm);
	if (cmpxchg(&sm->state, S5XXX_STATE_READY,
		    S5XXX_STATE_ONLINE) != S5XXX_STATE_READY) {
		s5xxx_pm_stop(sm);
		return -ECONNRESET;
	}

	s5xxx_send_msg(sm,
		       S5XXX_MSG_VALID | S5XXX_MSG_CMD | S5XXX_CMD_INIT_END);

	/* The interrupt is ignored before the modem is online */
	ret = gpiod_get_value_cansleep(sm->cp2ap_active);
	if (ret < 0)
		dev_err(sm->dev, "Failed to read active: %d\n", ret);
	else if (!ret)
		s5xxx_crashed(sm, "CP2AP_ACTIVE low after INIT_END");

	return 0;
}

/* Undo s5xxx_online() and s5xxx_start_boot(), after a change of the state */
static void s5xxx_stop(struct s5xxx_modem *sm)
{
	s5xxx_gnss_stop(sm);
	s5xxx_pm_stop(sm);
	s5xxx_stop_boot(sm);
	s5xxx_net_unregister(sm);
	s5xxx_ports_unregister(sm);

	/* A port can have queued a message after the rings were stopped */
	s5xxx_rings_stop(sm);
}

/*
 * The system can sleep in the meantime. The modem is reset before the next
 * boot, so its state does not matter, and that also gets back a lost link. So
 * do not keep the link for a wait of up to 16 minutes.
 */
static void s5xxx_retry_boot(struct s5xxx_modem *sm)
{
	unsigned int delay = sm->retry_delay;

	sm->retry_delay = clamp(2 * delay, BOOT_RETRY_MIN_MS,
				BOOT_RETRY_MAX_MS);
	if (delay)
		dev_warn(sm->dev, "Booting the modem again in %lu s\n",
			 delay / MSEC_PER_SEC);

	WRITE_ONCE(sm->state, S5XXX_STATE_OFF);
	if (delay)
		s5xxx_link_put(sm);
	queue_delayed_work(system_freezable_wq, &sm->boot_work,
			   msecs_to_jiffies(delay));
}

static int s5xxx_boot_once(struct s5xxx_modem *sm)
{
	int ret;

	/* The modem was powered on when the bus was scanned */
	if (sm->boot_tried) {
		ret = s5xxx_reset(sm, sm->modem_reset);
		if (ret)
			return ret;
	}
	sm->boot_tried = true;

	ret = s5xxx_start_boot(sm);
	if (ret)
		return ret;

	ret = s5xxx_online(sm);
	if (ret) {
		WRITE_ONCE(sm->state, S5XXX_STATE_OFF);
		s5xxx_stop_boot(sm);
		s5xxx_net_unregister(sm);
		s5xxx_ports_unregister(sm);
		s5xxx_rings_stop(sm);
	}

	return ret;
}

static void s5xxx_report_crash(struct s5xxx_modem *sm)
{
	int ret;

	if (!IS_ENABLED(CONFIG_DEV_COREDUMP) || !sm->dump_reset)
		return;

	/* The warm reset does not bring back a link that was down */
	if (!s5xxx_link_get_if_up(sm))
		return;

	ret = s5xxx_coredump(sm);
	if (ret)
		dev_warn(sm->dev, "No crash report: %d\n", ret);
}

static void s5xxx_boot_work(struct work_struct *work)
{
	struct s5xxx_modem *sm = container_of(to_delayed_work(work),
					      struct s5xxx_modem, boot_work);
	int ret;

	if (READ_ONCE(sm->state) == S5XXX_STATE_CRASHED) {
		if (sm->restarted ||
		    time_after_eq(jiffies, sm->online_since +
				  msecs_to_jiffies(STABLE_BOOT_MS)))
			sm->retry_delay = 0;
		s5xxx_stop(sm);
		if (!sm->restarted)
			s5xxx_report_crash(sm);
		if (sm->retry_delay) {
			/*
			 * Get the modem to its boot ROM now, as the reset of a
			 * crashed one would fail after a system sleep
			 */
			ret = s5xxx_reset(sm, sm->modem_reset);
			if (ret)
				dev_warn(sm->dev, "Failed to reset: %d\n", ret);
			s5xxx_retry_boot(sm);
			return;
		}

		/* The system stays awake until this boot is done */
		sm->retry_delay = BOOT_RETRY_MIN_MS;
	}

	ret = s5xxx_boot_once(sm);
	if (ret) {
		dev_err(sm->dev, "Failed to boot the modem: %d\n", ret);
		s5xxx_retry_boot(sm);
		return;
	}

	s5xxx_gnss_restart(sm);
}

static void __iomem *s5xxx_map_memory(struct s5xxx_modem *sm, const char *name,
				      struct resource *res)
{
	void __iomem *base;
	int ret;

	ret = of_reserved_mem_region_to_resource_byname(sm->dev->of_node, name,
							res);
	if (ret)
		return IOMEM_ERR_PTR(ret);

	/* The accesses of the modem are not coherent */
	base = devm_ioremap_wc(sm->dev, res->start, resource_size(res));

	return base ?: IOMEM_ERR_PTR(-ENOMEM);
}

static int s5xxx_map_memories(struct s5xxx_modem *sm)
{
	struct device *dev = sm->dev;
	struct resource res;

	sm->ipc = s5xxx_map_memory(sm, "ipc", &res);
	if (IS_ERR(sm->ipc))
		return dev_err_probe(dev, PTR_ERR(sm->ipc),
				     "Failed to map memory for messages\n");
	if (resource_size(&res) < S5XXX_IPC_GNSS + S5XXX_IPC_GNSS_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "Memory for messages is too small\n");
	sm->ipc_phys = res.start;

	sm->boot = s5xxx_map_memory(sm, "msi", &res);
	if (IS_ERR(sm->boot))
		return dev_err_probe(dev, PTR_ERR(sm->boot),
				     "Failed to map memory for boot status\n");
	if (resource_size(&res) < S5XXX_BOOT_STATUS_END)
		return dev_err_probe(dev, -EINVAL,
				     "Boot status region too small\n");

	sm->pktproc = s5xxx_map_memory(sm, "pktproc", &res);
	if (IS_ERR(sm->pktproc))
		return dev_err_probe(dev, PTR_ERR(sm->pktproc),
				     "Failed to map memory for packets\n");
	if (resource_size(&res) < S5XXX_PKTPROC_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "Memory for packets is too small\n");

	return 0;
}

static int s5xxx_get_resources(struct s5xxx_modem *sm)
{
	struct device *dev = sm->dev;
	struct gpio_desc *gpio;

	sm->modem_reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(sm->modem_reset))
		return dev_err_probe(dev, PTR_ERR(sm->modem_reset),
				     "Failed to get modem reset\n");

	sm->dump_reset = devm_reset_control_get_optional_exclusive(dev, "dump");
	if (IS_ERR(sm->dump_reset))
		return dev_err_probe(dev, PTR_ERR(sm->dump_reset),
				     "Failed to get dump reset\n");

	sm->ap2cp_wakeup = devm_gpiod_get(dev, "ap2cp-wakeup", GPIOD_OUT_HIGH);
	if (IS_ERR(sm->ap2cp_wakeup))
		return dev_err_probe(dev, PTR_ERR(sm->ap2cp_wakeup),
				     "Failed to get ap2cp-wakeup GPIO\n");

	sm->ap2cp_active = devm_gpiod_get(dev, "ap2cp-active", GPIOD_OUT_HIGH);
	if (IS_ERR(sm->ap2cp_active))
		return dev_err_probe(dev, PTR_ERR(sm->ap2cp_active),
				     "Failed to get ap2cp-active GPIO\n");

	sm->cp2ap_wakeup = devm_gpiod_get(dev, "cp2ap-wakeup", GPIOD_IN);
	if (IS_ERR(sm->cp2ap_wakeup))
		return dev_err_probe(dev, PTR_ERR(sm->cp2ap_wakeup),
				     "Failed to get cp2ap-wakeup GPIO\n");

	sm->cp2ap_active = devm_gpiod_get(dev, "cp2ap-active", GPIOD_IN);
	if (IS_ERR(sm->cp2ap_active))
		return dev_err_probe(dev, PTR_ERR(sm->cp2ap_active),
				     "Failed to get cp2ap-active GPIO\n");

	if (gpiod_cansleep(sm->ap2cp_wakeup) ||
	    gpiod_cansleep(sm->cp2ap_wakeup) ||
	    gpiod_cansleep(sm->cp2ap_active))
		return dev_err_probe(dev, -EINVAL,
				     "Link GPIOs must support atomic access\n");

	/* The firmware resets itself when this is asserted */
	gpio = devm_gpiod_get_optional(dev, "partial-reset", GPIOD_OUT_LOW);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio),
				     "Failed to get partial-reset GPIO\n");

	return s5xxx_map_memories(sm);
}

static int s5xxx_request_irqs(struct s5xxx_modem *sm)
{
	struct device *dev = sm->dev;
	unsigned long trigger;
	int irq;
	int ret;

	/* The boot ROM supports one */
	ret = pci_alloc_irq_vectors(sm->pdev, 1, 1, PCI_IRQ_MSI);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to allocate MSI\n");

	ret = devm_request_threaded_irq(dev, pci_irq_vector(sm->pdev, 0),
					s5xxx_irq, s5xxx_irq_thread,
					IRQF_NO_AUTOEN, "s5xxx", sm);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request MSI\n");

	irq = gpiod_to_irq(sm->cp2ap_active);
	if (irq < 0)
		return dev_err_probe(dev, irq,
				     "Failed to get crash interrupt\n");

	trigger = gpiod_is_active_low(sm->cp2ap_active) ?
		  IRQF_TRIGGER_RISING : IRQF_TRIGGER_FALLING;
	ret = devm_request_irq(dev, irq, s5xxx_active_irq, trigger,
			       "s5xxx-active", sm);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to request crash interrupt\n");

	return 0;
}

static int s5xxx_save_config(struct s5xxx_modem *sm)
{
	struct pci_dev *bridge = pci_upstream_bridge(sm->pdev);
	int ret;

	ret = pci_save_state(bridge);
	if (ret)
		return ret;
	ret = pci_save_state(sm->pdev);
	if (ret)
		return ret;

	sm->bridge_cfg = pci_store_saved_state(bridge);
	sm->pdev_cfg = pci_store_saved_state(sm->pdev);
	if (!sm->bridge_cfg || !sm->pdev_cfg) {
		kfree(sm->bridge_cfg);
		kfree(sm->pdev_cfg);
		return -ENOMEM;
	}

	return 0;
}

static int s5xxx_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct s5xxx_modem *sm;
	int ret;

	/* The root port in the SoC has the same ID */
	if (pci_pcie_type(pdev) != PCI_EXP_TYPE_ENDPOINT)
		return -ENODEV;

	sm = devm_kzalloc_obj(dev, *sm);
	if (!sm)
		return -ENOMEM;

	/* All modems have the same ID while they are in the boot ROM */
	sm->variant = of_device_get_match_data(dev);
	if (!sm->variant)
		return dev_err_probe(dev, -ENODEV, "Unknown modem\n");

	sm->dev = dev;
	sm->pdev = pdev;
	INIT_DELAYED_WORK(&sm->boot_work, s5xxx_boot_work);
	init_completion(&sm->started);
	init_completion(&sm->opened);
	s5xxx_rings_init(sm);
	s5xxx_ports_init(sm);
	pci_set_drvdata(pdev, sm);

	ret = s5xxx_gnss_init(sm);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to register the reset\n");

	ret = s5xxx_get_resources(sm);
	if (ret)
		return ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable device\n");
	pci_set_master(pdev);

	/* Disabling ASPM is best effort. Runtime PM takes the link down. */
	ret = pci_disable_link_state(pdev, PCIE_LINK_STATE_ALL);
	if (ret)
		dev_dbg(dev, "Could not disable ASPM: %d\n", ret);

	sm->doorbell = pcim_iomap_region(pdev, S5XXX_BAR_DOORBELL, "s5xxx");
	if (IS_ERR(sm->doorbell))
		return dev_err_probe(dev, PTR_ERR(sm->doorbell),
				     "Failed to map doorbell\n");

	if (pci_resource_len(pdev, S5XXX_BAR_DOORBELL) <
	    sm->variant->doorbell + sizeof(u32))
		return dev_err_probe(dev, -ENODEV, "Doorbell BAR too small\n");
	sm->doorbell += sm->variant->doorbell;

	ret = s5xxx_net_init(sm);
	if (ret)
		return ret;

	ret = s5xxx_pm_init(sm);
	if (ret)
		goto err_net_exit;

	ret = s5xxx_request_irqs(sm);
	if (ret)
		goto err_net_exit;

	ret = s5xxx_save_config(sm);
	if (ret)
		goto err_net_exit;

	sm->d3cold_delay = pdev->d3cold_delay;
	pdev->d3cold_delay = 0;
	s5xxx_pm_enable(sm);

	dev_pm_set_driver_flags(dev, DPM_FLAG_MAY_SKIP_RESUME);
	pm_runtime_allow(dev);

	/* This takes several seconds */
	queue_delayed_work(system_freezable_wq, &sm->boot_work, 0);

	return 0;

err_net_exit:
	s5xxx_net_exit(sm);

	return ret;
}

static void s5xxx_shutdown(struct pci_dev *pdev)
{
	struct s5xxx_modem *sm = pci_get_drvdata(pdev);

	disable_delayed_work_sync(&sm->boot_work);
	if (xchg(&sm->state, S5XXX_STATE_OFF) != S5XXX_STATE_OFF)
		s5xxx_stop(sm);
	cancel_delayed_work_sync(&sm->pm_work);
}

static void s5xxx_remove(struct pci_dev *pdev)
{
	struct s5xxx_modem *sm = pci_get_drvdata(pdev);

	s5xxx_shutdown(pdev);

	/* Leave the modem in its boot ROM and with the link, as it was found */
	if (s5xxx_reset(sm, sm->modem_reset))
		dev_warn(sm->dev, "Failed to return to boot ROM\n");
	pdev->d3cold_delay = sm->d3cold_delay;
	pm_runtime_forbid(sm->dev);
	pm_runtime_dont_use_autosuspend(sm->dev);
	if (!sm->link_ref)
		pm_runtime_get_noresume(sm->dev);

	kfree(sm->bridge_cfg);
	kfree(sm->pdev_cfg);
	s5xxx_net_exit(sm);
}

/* User space can reset the modem, which then needs its firmware again */
static void s5xxx_reset_prepare(struct pci_dev *pdev)
{
	struct s5xxx_modem *sm = pci_get_drvdata(pdev);

	WRITE_ONCE(sm->pci_reset, true);
	s5xxx_shutdown(pdev);
}

/* The boot ROM only tolerates one link reset, so reset the modem as well */
static void s5xxx_reset_done(struct pci_dev *pdev)
{
	struct s5xxx_modem *sm = pci_get_drvdata(pdev);

	sm->boot_tried = true;
	sm->retry_delay = 0;
	WRITE_ONCE(sm->pci_reset, false);
	enable_delayed_work(&sm->boot_work);
	queue_delayed_work(system_freezable_wq, &sm->boot_work, 0);
}

static const struct pci_error_handlers s5xxx_err_handler = {
	.reset_prepare = s5xxx_reset_prepare,
	.reset_done = s5xxx_reset_done,
};

static const struct pci_device_id s5xxx_pci_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_SAMSUNG, 0xa5a5) },
	{ }
};
MODULE_DEVICE_TABLE(pci, s5xxx_pci_ids);

static const struct of_device_id s5xxx_of_match[] = {
	{ .compatible = "samsung,s5300-modem", .data = &s5300_variant },
	{ .compatible = "samsung,s5400-modem", .data = &s5400_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, s5xxx_of_match);

static struct pci_driver s5xxx_driver = {
	.name = "s5xxx-modem",
	.id_table = s5xxx_pci_ids,
	.probe = s5xxx_probe,
	.remove = s5xxx_remove,
	.shutdown = s5xxx_shutdown,
	.err_handler = &s5xxx_err_handler,
	.driver = {
		.of_match_table = s5xxx_of_match,
		.pm = pm_ptr(&s5xxx_pm_ops),
	},
};
module_pci_driver(s5xxx_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_AUTHOR("Luka Gejak <luka.gejak@linux.dev>");
MODULE_DESCRIPTION("Samsung Exynos Modem 5300/5400 PCIe driver");
MODULE_LICENSE("GPL");
