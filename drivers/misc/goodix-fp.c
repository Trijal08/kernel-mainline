// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix under-display fingerprint sensor whose SPI bus is owned by the
 * secure world, as in the Google Pixel 8.
 *
 * A trusted application talks to the sensor and matches the fingers, so no
 * image ever gets here. What is left is the power: the sensor is on and out of
 * reset while a program has /dev/goodix_fp open. Only one can have it open.
 * Closing and opening it again is the reset that the trusted application asks
 * for at times.
 */

#include <linux/bitops.h>
#include <linux/container_of.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

/* For the supply and after the reset. Tested, there is no datasheet. */
#define GOODIX_FP_DELAY_MS	10

struct goodix_fp {
	struct miscdevice misc;
	struct gpio_desc *reset;
	struct regulator *avdd;
	unsigned long open;
};

static int goodix_fp_open(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = container_of(file->private_data,
					    struct goodix_fp, misc);
	int ret;

	if (test_and_set_bit(0, &fp->open))
		return -EBUSY;

	ret = regulator_enable(fp->avdd);
	if (ret) {
		clear_bit(0, &fp->open);
		return ret;
	}

	fsleep(GOODIX_FP_DELAY_MS * USEC_PER_MSEC);
	gpiod_set_value_cansleep(fp->reset, 0);
	fsleep(GOODIX_FP_DELAY_MS * USEC_PER_MSEC);

	return 0;
}

static int goodix_fp_release(struct inode *inode, struct file *file)
{
	struct goodix_fp *fp = container_of(file->private_data,
					    struct goodix_fp, misc);

	gpiod_set_value_cansleep(fp->reset, 1);
	regulator_disable(fp->avdd);
	clear_bit_unlock(0, &fp->open);

	return 0;
}

static const struct file_operations goodix_fp_fops = {
	.owner = THIS_MODULE,
	.open = goodix_fp_open,
	.release = goodix_fp_release,
};

static int goodix_fp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct goodix_fp *fp;
	int ret;

	fp = devm_kzalloc_obj(dev, *fp);
	if (!fp)
		return -ENOMEM;

	/* Stays in reset until someone opens the device */
	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset),
				     "failed to get the reset line\n");

	fp->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(fp->avdd))
		return dev_err_probe(dev, PTR_ERR(fp->avdd),
				     "failed to get the supply\n");

	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = "goodix_fp";
	fp->misc.fops = &goodix_fp_fops;
	fp->misc.parent = dev;
	platform_set_drvdata(pdev, fp);

	ret = misc_register(&fp->misc);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register the device\n");

	return 0;
}

static void goodix_fp_remove(struct platform_device *pdev)
{
	struct goodix_fp *fp = platform_get_drvdata(pdev);

	misc_deregister(&fp->misc);
}

static const struct of_device_id goodix_fp_of_match[] = {
	{ .compatible = "google,shiba-fingerprint" },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_fp_of_match);

static struct platform_driver goodix_fp_driver = {
	.probe = goodix_fp_probe,
	.remove = goodix_fp_remove,
	.driver = {
		.name = "goodix-fp",
		.of_match_table = goodix_fp_of_match,
		/* An open file would outlive the device */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(goodix_fp_driver);

MODULE_DESCRIPTION("Goodix fingerprint sensor behind a secure SPI bus");
MODULE_LICENSE("GPL");
