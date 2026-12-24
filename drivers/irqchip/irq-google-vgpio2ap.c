// SPDX-License-Identifier: GPL-2.0
/*
 * Google Tensor VGPIO2AP interrupt controller
 *
 * Copyright 2026 Trijal Saha
 *
 * The PMICs raise in-band interrupts on their I3C bus. The SoC has one
 * interrupt for all of them, and a register with the source.
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

/*
 * One bit for each I3C target. The PMIC drivers read the source from their
 * chip.
 */
#define VGPIO2AP_IBI0_PMIC_MAIN		BIT(0)
#define VGPIO2AP_IBI0_PMIC_SUB		BIT(1)
#define VGPIO2AP_IBI0_MASK		GENMASK(7, 0)

#define VGPIO2AP_IRQ_PMIC_MAIN		0
#define VGPIO2AP_IRQ_PMIC_SUB		1
#define VGPIO2AP_NR_IRQS		2

struct vgpio2ap {
	void __iomem		*ipend;
	void __iomem		*monitor;
	struct irq_domain	*domain;
	unsigned int		parent_irq;
};

/* There is no mask, but IRQF_ONESHOT needs these callbacks */
static void vgpio2ap_irq_mask(struct irq_data *d)
{
}

static void vgpio2ap_irq_unmask(struct irq_data *d)
{
}

/* A wakeup needs the parent interrupt */
static int vgpio2ap_irq_set_wake(struct irq_data *d, unsigned int on)
{
	struct vgpio2ap *v = irq_data_get_irq_chip_data(d);

	return irq_set_irq_wake(v->parent_irq, on);
}

static struct irq_chip vgpio2ap_irq_chip = {
	.name			= "VGPIO2AP",
	.irq_mask		= vgpio2ap_irq_mask,
	.irq_unmask		= vgpio2ap_irq_unmask,
	.irq_set_wake		= vgpio2ap_irq_set_wake,
};

static void vgpio2ap_handle_irq(struct irq_desc *desc)
{
	struct vgpio2ap *v = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	u32 pending, ibi;

	chained_irq_enter(chip, desc);

	/*
	 * Clear the interrupt before the source is read, so that a new one is
	 * not lost
	 */
	pending = readl(v->ipend);
	writel(pending, v->ipend);

	ibi = readl(v->monitor) & VGPIO2AP_IBI0_MASK;

	if (ibi & VGPIO2AP_IBI0_PMIC_MAIN)
		generic_handle_domain_irq(v->domain, VGPIO2AP_IRQ_PMIC_MAIN);
	if (ibi & VGPIO2AP_IBI0_PMIC_SUB)
		generic_handle_domain_irq(v->domain, VGPIO2AP_IRQ_PMIC_SUB);

	chained_irq_exit(chip, desc);
}

static int vgpio2ap_domain_map(struct irq_domain *d, unsigned int virq,
			       irq_hw_number_t hw)
{
	struct vgpio2ap *v = d->host_data;

	irq_set_chip_and_handler(virq, &vgpio2ap_irq_chip, handle_simple_irq);
	irq_set_chip_data(virq, v);

	return 0;
}

static const struct irq_domain_ops vgpio2ap_domain_ops = {
	.map	= vgpio2ap_domain_map,
	.xlate	= irq_domain_xlate_twocell,
};

static int vgpio2ap_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vgpio2ap *v;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;

	v->ipend = devm_platform_ioremap_resource_byname(pdev, "ipend");
	if (IS_ERR(v->ipend))
		return PTR_ERR(v->ipend);

	v->monitor = devm_platform_ioremap_resource_byname(pdev, "monitor");
	if (IS_ERR(v->monitor))
		return PTR_ERR(v->monitor);

	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
	v->parent_irq = ret;

	v->domain = irq_domain_create_linear(dev_fwnode(dev), VGPIO2AP_NR_IRQS,
					     &vgpio2ap_domain_ops, v);
	if (!v->domain)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to create IRQ domain\n");

	irq_set_chained_handler_and_data(v->parent_irq, vgpio2ap_handle_irq, v);

	/* Clear the interrupts of the bootloader */
	writel(readl(v->ipend), v->ipend);

	platform_set_drvdata(pdev, v);

	return 0;
}

static void vgpio2ap_remove(struct platform_device *pdev)
{
	struct vgpio2ap *v = platform_get_drvdata(pdev);

	irq_set_chained_handler_and_data(v->parent_irq, NULL, NULL);
	irq_domain_remove(v->domain);
}

static const struct of_device_id vgpio2ap_of_match[] = {
	{ .compatible = "google,zuma-vgpio2ap" },
	{ }
};
MODULE_DEVICE_TABLE(of, vgpio2ap_of_match);

/* The PMICs probe late, so this does not have to be an early driver */
static struct platform_driver vgpio2ap_driver = {
	.probe	= vgpio2ap_probe,
	.remove	= vgpio2ap_remove,
	.driver	= {
		.name		= "google-vgpio2ap",
		.of_match_table	= vgpio2ap_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(vgpio2ap_driver);

MODULE_DESCRIPTION("VGPIO2AP interrupt demultiplexer for Google Tensor SoCs");
MODULE_LICENSE("GPL");
