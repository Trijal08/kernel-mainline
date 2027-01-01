// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/*
 * Support for the ST VL53L8CX multizone ToF ranging sensor on an SPI bus.
 *
 * Copyright (C) 2027 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * Datasheet available at
 * <https://www.st.com/resource/en/datasheet/vl53l8cx.pdf>
 *
 * The sensor has no flash, so it needs its firmware after every power on.
 * The register sequences are those of ST's VL53L8CX Ultra Lite Driver.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dev_printk.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/types.h>

#include <asm/byteorder.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#define VL53L8CX_FIRMWARE		"st/vl53l8cx.bin"
#define VL53L8CX_ID			0xf00c

#define VL53L8CX_REG_PAGE		0x7fff

/* Page 0 */
#define VL53L8CX_REG_ID			0x0000
#define VL53L8CX_REG_GO2_STATUS0	0x0006
#define   VL53L8CX_GO2_BOOTED		BIT(0)
#define   VL53L8CX_GO2_MCU_EVENT	BIT(7)
#define VL53L8CX_REG_POWER		0x0009
#define   VL53L8CX_POWER_ON		0x04
#define   VL53L8CX_POWER_ON_INT		0x05
#define VL53L8CX_REG_MCU_STOP		0x0014
#define VL53L8CX_REG_MCU_STOP_KEY	0x0015

/* Page 1 */
#define VL53L8CX_REG_FW_ACCESS		0x0021
#define   VL53L8CX_FW_ACCESS_READY	0x04

/* Pages of the firmware memory */
#define VL53L8CX_PAGE_FW		0x09
#define VL53L8CX_PAGE_SIZE		0x8000

/* Page 2, the mailbox of the firmware. A command ends at its last byte. */
#define VL53L8CX_REG_FRAME		0x0000
#define VL53L8CX_REG_CMD_STATUS		0x2c00
#define   VL53L8CX_CMD_STATUS_NVM	GENMASK(31, 24)
#define   VL53L8CX_CMD_STATUS		GENMASK(23, 16)
#define   VL53L8CX_CMD_ERROR		GENMASK(15, 8)
#define VL53L8CX_REG_CMD_DATA		0x2c04
#define VL53L8CX_REG_DEFAULT_CONFIG	0x2c34
#define VL53L8CX_REG_XTALK		0x2cf8
#define VL53L8CX_REG_CHECKSUM		0x2ffc
#define VL53L8CX_REG_CMD_END		0x3000

#define VL53L8CX_CMD_NVM_DONE		2
#define VL53L8CX_CMD_DONE		3
#define VL53L8CX_CMD_FAILED		0x7f

/* Settings of the firmware */
#define VL53L8CX_DCI_DATA_SIZE		0x5440
#define VL53L8CX_DCI_ZONES		0x5450
#define VL53L8CX_DCI_FREQUENCY		0x5458
#define VL53L8CX_DCI_RANGING_MODE	0xad30
#define VL53L8CX_DCI_SPADS		0xad38
#define VL53L8CX_DCI_SINGLE_RANGE	0xd964
#define VL53L8CX_DCI_OUTPUT_SIZE	0xd968
#define VL53L8CX_DCI_OUTPUT_ENABLE	0xd970
#define VL53L8CX_DCI_OUTPUT_LIST	0xd980
#define VL53L8CX_DCI_PIPE_CONTROL	0xdb80
#define VL53L8CX_DCI_LASER_SAFETY	0xe0c4
#define   VL53L8CX_LASER_SAFETY_FAULT	GENMASK(23, 16)

#define VL53L8CX_DCI_INDEX		GENMASK(31, 16)
#define VL53L8CX_DCI_SIZE		GENMASK(15, 4)
#define VL53L8CX_DCI_MAX_WORDS		8

/* A block of a frame starts with its index, its length and the item size */
#define VL53L8CX_BLOCK_INDEX		GENMASK(31, 16)
#define VL53L8CX_BLOCK_LEN		GENMASK(15, 4)
#define VL53L8CX_BLOCK_ITEM		GENMASK(3, 0)
#define VL53L8CX_BLOCK_START		0x0000000d
#define VL53L8CX_BLOCK_METADATA		0x54b400c0
#define VL53L8CX_BLOCK_COMMON		0x54c00040
#define VL53L8CX_BLOCK_TARGETS		0xdb840401
#define VL53L8CX_BLOCK_DISTANCE		0xdf440402
#define VL53L8CX_BLOCK_STATUS		0xe0840401

#define VL53L8CX_ZONES			64
#define VL53L8CX_FRAME_SIZE		320
#define VL53L8CX_FRAME_WORDS		(VL53L8CX_FRAME_SIZE / 4)
#define VL53L8CX_FRAME_HEADER_WORDS	4
#define VL53L8CX_FRAME_ID		GENMASK(15, 0)

#define VL53L8CX_STATUS_VALID		5
#define VL53L8CX_STATUS_VALID_MERGED	9

/* The highest rate with all zones */
#define VL53L8CX_FREQUENCY_HZ		15

#define VL53L8CX_OFFSET_SIZE		480
#define VL53L8CX_NVM_HEADER_SIZE	8

/* Starting takes about half a second, so stay on for a while */
#define VL53L8CX_AUTOSUSPEND_MS		2000

struct vl53l8cx_firmware {
	u8 code[0x15000];
	u8 config[972];
	u8 xtalk[776];
	__be32 checksum;
} __packed;

struct vl53l8cx_data {
	struct regmap *regmap;
	struct regulator *avdd;
	const struct firmware *fw;
	struct completion completion;
	int irq;
	u32 frame[VL53L8CX_FRAME_WORDS];
	u16 distance[VL53L8CX_ZONES];
};

static const struct regmap_config vl53l8cx_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.write_flag_mask = 0x80,
};

static const struct reg_sequence vl53l8cx_reboot_seq[] = {
	{ VL53L8CX_REG_PAGE, 0x00 },
	{ VL53L8CX_REG_POWER, VL53L8CX_POWER_ON },
	{ 0x000f, 0x40 },
	{ 0x000a, 0x03 },
	{ 0x000c, 0x01 },
	{ 0x0101, 0x00 },
	{ 0x0102, 0x00 },
	{ 0x010a, 0x01 },
	{ 0x4002, 0x01 },
	{ 0x4002, 0x00 },
	{ 0x010a, 0x03 },
	{ 0x0103, 0x01 },
	{ 0x000c, 0x00 },
	{ 0x000f, 0x43, 1000 },
	{ 0x000f, 0x40 },
	{ 0x000a, 0x01, 100000 },
};

static const struct reg_sequence vl53l8cx_fw_access_seq[] = {
	{ 0x000e, 0x01 },
	{ VL53L8CX_REG_PAGE, 0x01 },
	{ 0x0006, 0x01 },
};

static const struct reg_sequence vl53l8cx_power_seq[] = {
	{ VL53L8CX_REG_PAGE, 0x00 },
	{ 0x000c, 0x01 },
	{ 0x0101, 0x00 },
	{ 0x0102, 0x00 },
	{ 0x010a, 0x01 },
	{ 0x4002, 0x01 },
	{ 0x4002, 0x00 },
	{ 0x010a, 0x03 },
	{ 0x0103, 0x01 },
	{ 0x400f, 0x00 },
	{ 0x021a, 0x43 },
	{ 0x021a, 0x03 },
	{ 0x021a, 0x01 },
	{ 0x021a, 0x00 },
	{ 0x0219, 0x00 },
	{ 0x021b, 0x00 },
};

static const struct reg_sequence vl53l8cx_mcu_boot_seq[] = {
	{ VL53L8CX_REG_PAGE, 0x01 },
	{ 0x0006, 0x03, 5000 },
	{ VL53L8CX_REG_PAGE, 0x00 },
	{ 0x000c, 0x01 },
	{ 0x0114, 0x00 },
	{ 0x0115, 0x00 },
	{ 0x0116, 0x42 },
	{ 0x0117, 0x00 },
	{ 0x000b, 0x00 },
	{ 0x000c, 0x00 },
	{ 0x000b, 0x01 },
};

static const struct reg_sequence vl53l8cx_interrupt_seq[] = {
	{ VL53L8CX_REG_PAGE, 0x00 },
	{ VL53L8CX_REG_POWER, VL53L8CX_POWER_ON_INT },
	{ VL53L8CX_REG_PAGE, 0x02 },
};

static const struct reg_sequence vl53l8cx_stop_seq[] = {
	{ VL53L8CX_REG_PAGE, 0x00 },
	{ VL53L8CX_REG_MCU_STOP_KEY, 0x16 },
	{ VL53L8CX_REG_MCU_STOP, 0x01 },
};

static const u8 vl53l8cx_read_nvm_cmd[] = {
	0x54, 0x00, 0x00, 0x40, 0x9e, 0x14, 0x00, 0xc0,
	0x9e, 0x20, 0x01, 0x40, 0x9e, 0x34, 0x00, 0x40,
	0x9e, 0x38, 0x04, 0x04, 0x9f, 0x38, 0x04, 0x02,
	0x9f, 0xb8, 0x01, 0x00, 0x9f, 0xc8, 0x01, 0x00,
	0x00, 0x00, 0x00, 0x0f, 0x02, 0x02, 0x00, 0x24,
};

static const u8 vl53l8cx_offset_footer[] = {
	0x00, 0x00, 0x00, 0x0f, 0x03, 0x01, 0x01, 0xe4,
};

static const u8 vl53l8cx_start_cmd[] = { 0x00, 0x03, 0x00, 0x00 };

static const u32 vl53l8cx_outputs[] = {
	VL53L8CX_BLOCK_START,
	VL53L8CX_BLOCK_METADATA,
	VL53L8CX_BLOCK_COMMON,
	VL53L8CX_BLOCK_TARGETS,
	VL53L8CX_BLOCK_DISTANCE,
	VL53L8CX_BLOCK_STATUS,
};

static int vl53l8cx_write_seq(struct vl53l8cx_data *data,
			      const struct reg_sequence *seq, int len)
{
	return regmap_multi_reg_write(data->regmap, seq, len);
}

/* The data may be on the stack or in read-only memory, which cannot do DMA */
static int vl53l8cx_write(struct vl53l8cx_data *data, unsigned int reg,
			  const void *buf, size_t len)
{
	void *tmp __free(kfree) = kmemdup(buf, len, GFP_KERNEL);

	if (!tmp)
		return -ENOMEM;

	return regmap_raw_write(data->regmap, reg, tmp, len);
}

static int vl53l8cx_wait_cmd(struct vl53l8cx_data *data, u32 mask, u32 done)
{
	__be32 raw;
	u32 status;
	int ret, err;

	ret = read_poll_timeout(regmap_bulk_read, err,
				err || (be32_to_cpu(raw) & mask) == done ||
				FIELD_GET(VL53L8CX_CMD_ERROR, be32_to_cpu(raw)) >=
					VL53L8CX_CMD_FAILED,
				1000, 2000000, false, data->regmap,
				VL53L8CX_REG_CMD_STATUS, &raw, sizeof(raw));
	if (err)
		return err;
	if (ret)
		return ret;

	status = be32_to_cpu(raw);
	if (FIELD_GET(VL53L8CX_CMD_ERROR, status) >= VL53L8CX_CMD_FAILED)
		return -EIO;

	return 0;
}

static int vl53l8cx_send_cmd(struct vl53l8cx_data *data, unsigned int reg,
			     const void *buf, size_t len)
{
	int ret;

	ret = vl53l8cx_write(data, reg, buf, len);
	if (ret)
		return ret;

	return vl53l8cx_wait_cmd(data, VL53L8CX_CMD_STATUS,
				 FIELD_PREP(VL53L8CX_CMD_STATUS,
					    VL53L8CX_CMD_DONE));
}

static int vl53l8cx_dci_read(struct vl53l8cx_data *data, u16 index, u32 *val,
			     unsigned int words)
{
	__be32 buf[VL53L8CX_DCI_MAX_WORDS + 1];
	__be32 cmd[3];
	int ret;

	if (words > VL53L8CX_DCI_MAX_WORDS)
		return -EINVAL;

	cmd[0] = cpu_to_be32(FIELD_PREP(VL53L8CX_DCI_INDEX, index) |
			     FIELD_PREP(VL53L8CX_DCI_SIZE, words * 4));
	cmd[1] = cpu_to_be32(0x0000000f);
	cmd[2] = cpu_to_be32(0x00020008);

	ret = vl53l8cx_send_cmd(data, VL53L8CX_REG_CMD_END - sizeof(cmd), cmd,
				sizeof(cmd));
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, VL53L8CX_REG_CMD_DATA, buf,
			       (words + 1) * 4);
	if (ret)
		return ret;

	be32_to_cpu_array(val, buf + 1, words);

	return 0;
}

static int vl53l8cx_dci_write(struct vl53l8cx_data *data, u16 index,
			      const u32 *val, unsigned int words)
{
	__be32 buf[VL53L8CX_DCI_MAX_WORDS + 3];
	size_t len = (words + 3) * 4;

	if (words > VL53L8CX_DCI_MAX_WORDS)
		return -EINVAL;

	buf[0] = cpu_to_be32(FIELD_PREP(VL53L8CX_DCI_INDEX, index) |
			     FIELD_PREP(VL53L8CX_DCI_SIZE, words * 4));
	cpu_to_be32_array(buf + 1, val, words);
	buf[words + 1] = cpu_to_be32(0x0000000f);
	buf[words + 2] = cpu_to_be32(0x05010000 | (words * 4 + 8));

	return vl53l8cx_send_cmd(data, VL53L8CX_REG_CMD_END - len, buf, len);
}

static int vl53l8cx_wait_reg(struct vl53l8cx_data *data, unsigned int reg,
			     unsigned int mask, unsigned int expected)
{
	unsigned int val;

	return regmap_read_poll_timeout(data->regmap, reg, val,
					(val & mask) == expected, 1000, 500000);
}

static int vl53l8cx_load_firmware(struct vl53l8cx_data *data)
{
	const struct vl53l8cx_firmware *fw = (const void *)data->fw->data;
	unsigned int i, status, page = VL53L8CX_PAGE_FW;
	__be32 checksum;
	size_t len;
	int ret;

	for (i = 0; i < sizeof(fw->code); i += len, page++) {
		len = min(sizeof(fw->code) - i, VL53L8CX_PAGE_SIZE);

		ret = regmap_write(data->regmap, VL53L8CX_REG_PAGE, page);
		if (ret)
			return ret;

		ret = vl53l8cx_write(data, 0, fw->code + i, len);
		if (ret)
			return ret;
	}

	ret = vl53l8cx_write_seq(data, vl53l8cx_mcu_boot_seq,
				 ARRAY_SIZE(vl53l8cx_mcu_boot_seq));
	if (ret)
		return ret;

	/* Either one means that the firmware runs, the checksum tells for sure */
	ret = regmap_read_poll_timeout(data->regmap, VL53L8CX_REG_GO2_STATUS0,
				       status, status & (VL53L8CX_GO2_BOOTED |
							 VL53L8CX_GO2_MCU_EVENT),
				       1000, 500000);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, VL53L8CX_REG_PAGE, 0x02);
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, VL53L8CX_REG_CHECKSUM, &checksum,
			       sizeof(checksum));
	if (ret)
		return ret;

	return checksum == fw->checksum ? 0 : -EIO;
}

static int vl53l8cx_boot(struct vl53l8cx_data *data)
{
	__be16 id;
	int ret;

	ret = regmap_write(data->regmap, VL53L8CX_REG_PAGE, 0x00);
	if (ret)
		return ret;

	ret = regmap_bulk_read(data->regmap, VL53L8CX_REG_ID, &id, sizeof(id));
	if (ret)
		return ret;

	if (be16_to_cpu(id) != VL53L8CX_ID) {
		dev_err(regmap_get_device(data->regmap), "unknown ID 0x%04x\n",
			be16_to_cpu(id));
		return -ENODEV;
	}

	ret = vl53l8cx_write_seq(data, vl53l8cx_reboot_seq,
				 ARRAY_SIZE(vl53l8cx_reboot_seq));
	if (ret)
		return ret;

	ret = vl53l8cx_wait_reg(data, VL53L8CX_REG_GO2_STATUS0, GENMASK(7, 0),
				VL53L8CX_GO2_BOOTED);
	if (ret)
		return ret;

	ret = vl53l8cx_write_seq(data, vl53l8cx_fw_access_seq,
				 ARRAY_SIZE(vl53l8cx_fw_access_seq));
	if (ret)
		return ret;

	ret = vl53l8cx_wait_reg(data, VL53L8CX_REG_FW_ACCESS, GENMASK(7, 0),
				VL53L8CX_FW_ACCESS_READY);
	if (ret)
		return ret;

	ret = vl53l8cx_write_seq(data, vl53l8cx_power_seq,
				 ARRAY_SIZE(vl53l8cx_power_seq));
	if (ret)
		return ret;

	return vl53l8cx_load_firmware(data);
}

/* Give the factory calibration in the sensor's memory to the firmware */
static int vl53l8cx_calibrate(struct vl53l8cx_data *data)
{
	size_t len = VL53L8CX_OFFSET_SIZE + sizeof(vl53l8cx_offset_footer);
	u8 *buf __free(kfree) = kmalloc(len, GFP_KERNEL);
	int ret;

	if (!buf)
		return -ENOMEM;

	ret = vl53l8cx_write(data,
			     VL53L8CX_REG_CMD_END - sizeof(vl53l8cx_read_nvm_cmd),
			     vl53l8cx_read_nvm_cmd,
			     sizeof(vl53l8cx_read_nvm_cmd));
	if (ret)
		return ret;

	ret = vl53l8cx_wait_cmd(data, VL53L8CX_CMD_STATUS_NVM,
				FIELD_PREP(VL53L8CX_CMD_STATUS_NVM,
					   VL53L8CX_CMD_NVM_DONE));
	if (ret)
		return ret;

	ret = regmap_raw_read(data->regmap,
			      VL53L8CX_REG_CMD_DATA + VL53L8CX_NVM_HEADER_SIZE,
			      buf, VL53L8CX_OFFSET_SIZE);
	if (ret)
		return ret;

	memcpy(buf + VL53L8CX_OFFSET_SIZE, vl53l8cx_offset_footer,
	       sizeof(vl53l8cx_offset_footer));

	return vl53l8cx_send_cmd(data, VL53L8CX_REG_CMD_END - len, buf, len);
}

static int vl53l8cx_configure(struct vl53l8cx_data *data)
{
	const struct vl53l8cx_firmware *fw = (const void *)data->fw->data;
	u32 val[4];
	int ret;

	ret = vl53l8cx_send_cmd(data, VL53L8CX_REG_DEFAULT_CONFIG, fw->config,
				sizeof(fw->config));
	if (ret)
		return ret;

	/* One target per zone */
	val[0] = 0x00010001;
	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_PIPE_CONTROL, val, 1);
	if (ret)
		return ret;

	/* 8x8 zones */
	ret = vl53l8cx_dci_read(data, VL53L8CX_DCI_SPADS, val, 4);
	if (ret)
		return ret;

	FIELD_MODIFY(GENMASK(7, 0), &val[1], 16);
	FIELD_MODIFY(GENMASK(23, 16), &val[1], 16);
	FIELD_MODIFY(GENMASK(15, 8), &val[2], 1);
	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_SPADS, val, 4);
	if (ret)
		return ret;

	ret = vl53l8cx_dci_read(data, VL53L8CX_DCI_ZONES, val, 2);
	if (ret)
		return ret;

	FIELD_MODIFY(GENMASK(15, 0), &val[0], 0x0808);
	FIELD_MODIFY(GENMASK(15, 0), &val[1], 0x0404);
	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_ZONES, val, 2);
	if (ret)
		return ret;

	ret = vl53l8cx_calibrate(data);
	if (ret)
		return ret;

	ret = vl53l8cx_send_cmd(data, VL53L8CX_REG_XTALK, fw->xtalk,
				sizeof(fw->xtalk));
	if (ret)
		return ret;

	ret = vl53l8cx_dci_read(data, VL53L8CX_DCI_FREQUENCY, val, 1);
	if (ret)
		return ret;

	FIELD_MODIFY(GENMASK(15, 8), &val[0], VL53L8CX_FREQUENCY_HZ);
	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_FREQUENCY, val, 1);
	if (ret)
		return ret;

	/* Continuous, so the laser is on for the whole period */
	ret = vl53l8cx_dci_read(data, VL53L8CX_DCI_RANGING_MODE, val, 2);
	if (ret)
		return ret;

	FIELD_MODIFY(GENMASK(15, 8), &val[0], 1);
	FIELD_MODIFY(GENMASK(31, 24), &val[0], 3);
	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_RANGING_MODE, val, 2);
	if (ret)
		return ret;

	val[0] = 0;
	return vl53l8cx_dci_write(data, VL53L8CX_DCI_SINGLE_RANGE, val, 1);
}

static int vl53l8cx_start(struct vl53l8cx_data *data)
{
	const u32 size[] = {
		VL53L8CX_FRAME_SIZE, ARRAY_SIZE(vl53l8cx_outputs) + 1
	};
	const u32 enable[] = {
		GENMASK(ARRAY_SIZE(vl53l8cx_outputs) - 1, 0), 0, 0,
		GENMASK(31, 30)
	};
	u32 val[3];
	int ret;

	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_OUTPUT_LIST,
				 vl53l8cx_outputs,
				 ARRAY_SIZE(vl53l8cx_outputs));
	if (ret)
		return ret;

	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_OUTPUT_SIZE, size,
				 ARRAY_SIZE(size));
	if (ret)
		return ret;

	ret = vl53l8cx_dci_write(data, VL53L8CX_DCI_OUTPUT_ENABLE, enable,
				 ARRAY_SIZE(enable));
	if (ret)
		return ret;

	ret = vl53l8cx_write_seq(data, vl53l8cx_interrupt_seq,
				 ARRAY_SIZE(vl53l8cx_interrupt_seq));
	if (ret)
		return ret;

	ret = vl53l8cx_send_cmd(data,
				VL53L8CX_REG_CMD_END - sizeof(vl53l8cx_start_cmd),
				vl53l8cx_start_cmd, sizeof(vl53l8cx_start_cmd));
	if (ret)
		return ret;

	ret = vl53l8cx_dci_read(data, VL53L8CX_DCI_DATA_SIZE, val, 3);
	if (ret)
		return ret;

	if (FIELD_GET(GENMASK(15, 0), val[2]) != VL53L8CX_FRAME_SIZE)
		return -EIO;

	ret = vl53l8cx_dci_read(data, VL53L8CX_DCI_LASER_SAFETY, val, 2);
	if (ret)
		return ret;

	if (FIELD_GET(VL53L8CX_LASER_SAFETY_FAULT, val[1])) {
		dev_err(regmap_get_device(data->regmap), "laser safety fault\n");
		return -EIO;
	}

	return 0;
}

static void vl53l8cx_stop(struct vl53l8cx_data *data)
{
	int ret;

	ret = vl53l8cx_write_seq(data, vl53l8cx_stop_seq,
				 ARRAY_SIZE(vl53l8cx_stop_seq));
	if (!ret)
		ret = vl53l8cx_wait_reg(data, VL53L8CX_REG_GO2_STATUS0,
					VL53L8CX_GO2_MCU_EVENT,
					VL53L8CX_GO2_MCU_EVENT);
	if (ret)
		dev_warn(regmap_get_device(data->regmap),
			 "failed to stop: %d\n", ret);
}

/* Zones without a valid target get a distance of 0 */
static int vl53l8cx_read_frame(struct vl53l8cx_data *data)
{
	const u32 *targets = NULL, *distance = NULL, *status = NULL;
	u32 *frame = data->frame;
	unsigned int i, item, len;
	int ret;

	ret = regmap_raw_read(data->regmap, VL53L8CX_REG_FRAME, frame,
			      VL53L8CX_FRAME_SIZE);
	if (ret)
		return ret;

	be32_to_cpu_array(frame, (__force __be32 *)frame, VL53L8CX_FRAME_WORDS);

	/* The ID is at both ends, so a frame that changed meanwhile shows */
	if (FIELD_GET(VL53L8CX_FRAME_ID, frame[2]) !=
	    FIELD_GET(VL53L8CX_FRAME_ID, frame[VL53L8CX_FRAME_WORDS - 1]))
		return -EIO;

	for (i = VL53L8CX_FRAME_HEADER_WORDS; i < VL53L8CX_FRAME_WORDS;
	     i += len / 4 + 1) {
		item = FIELD_GET(VL53L8CX_BLOCK_ITEM, frame[i]);
		len = FIELD_GET(VL53L8CX_BLOCK_LEN, frame[i]);
		if (item > 1 && item < 0xd)
			len *= item;
		if (i + len / 4 >= VL53L8CX_FRAME_WORDS)
			break;

		switch (frame[i]) {
		case VL53L8CX_BLOCK_TARGETS:
			targets = &frame[i + 1];
			break;
		case VL53L8CX_BLOCK_DISTANCE:
			distance = &frame[i + 1];
			break;
		case VL53L8CX_BLOCK_STATUS:
			status = &frame[i + 1];
			break;
		}
	}

	if (!targets || !distance || !status)
		return -EIO;

	for (i = 0; i < VL53L8CX_ZONES; i++) {
		unsigned int shift = i % 4 * 8;
		u8 zone_status = status[i / 4] >> shift;
		s16 val = distance[i / 2] >> (i % 2 * 16);
		bool valid;

		valid = (u8)(targets[i / 4] >> shift) &&
			(zone_status == VL53L8CX_STATUS_VALID ||
			 zone_status == VL53L8CX_STATUS_VALID_MERGED);
		data->distance[i] = valid ? max(val, 0) : 0;
	}

	return 0;
}

#define VL53L8CX_CHANNEL(_zone) {					\
	.type = IIO_DISTANCE,						\
	.indexed = 1,							\
	.channel = (_zone),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.scan_index = (_zone),						\
	.scan_type = {							\
		.sign = 'u',						\
		.realbits = 16,						\
		.storagebits = 16,					\
	},								\
}

#define VL53L8CX_ROW(_zone)						\
	VL53L8CX_CHANNEL(_zone), VL53L8CX_CHANNEL((_zone) + 1),		\
	VL53L8CX_CHANNEL((_zone) + 2), VL53L8CX_CHANNEL((_zone) + 3),	\
	VL53L8CX_CHANNEL((_zone) + 4), VL53L8CX_CHANNEL((_zone) + 5),	\
	VL53L8CX_CHANNEL((_zone) + 6), VL53L8CX_CHANNEL((_zone) + 7)

static const struct iio_chan_spec vl53l8cx_channels[] = {
	VL53L8CX_ROW(0),
	VL53L8CX_ROW(8),
	VL53L8CX_ROW(16),
	VL53L8CX_ROW(24),
	VL53L8CX_ROW(32),
	VL53L8CX_ROW(40),
	VL53L8CX_ROW(48),
	VL53L8CX_ROW(56),
	IIO_CHAN_SOFT_TIMESTAMP(VL53L8CX_ZONES),
};

static int vl53l8cx_read_zone(struct vl53l8cx_data *data, unsigned int zone,
			      int *val)
{
	int ret;

	reinit_completion(&data->completion);
	if (!wait_for_completion_timeout(&data->completion, HZ))
		return -ETIMEDOUT;

	ret = vl53l8cx_read_frame(data);
	if (ret)
		return ret;

	*val = data->distance[zone];

	return 0;
}

static int vl53l8cx_read_raw(struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan,
			     int *val, int *val2, long mask)
{
	struct vl53l8cx_data *data = iio_priv(indio_dev);
	struct device *dev = regmap_get_device(data->regmap);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		ret = pm_runtime_resume_and_get(dev);
		if (!ret) {
			ret = vl53l8cx_read_zone(data, chan->channel, val);
			pm_runtime_put_autosuspend(dev);
		}
		iio_device_release_direct(indio_dev);
		if (ret)
			return ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* A quarter of a millimetre */
		*val = 0;
		*val2 = 250;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static const struct iio_info vl53l8cx_info = {
	.read_raw = vl53l8cx_read_raw,
	.validate_trigger = iio_validate_own_trigger,
};

static irqreturn_t vl53l8cx_trigger_handler(int irq, void *priv)
{
	struct iio_poll_func *pf = priv;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct vl53l8cx_data *data = iio_priv(indio_dev);
	struct {
		u16 distance[VL53L8CX_ZONES];
		aligned_s64 timestamp;
	} scan = { };
	unsigned int bit, i = 0;

	if (vl53l8cx_read_frame(data))
		goto done;

	iio_for_each_active_channel(indio_dev, bit) {
		if (bit < VL53L8CX_ZONES)
			scan.distance[i++] = data->distance[bit];
	}

	iio_push_to_buffers_with_ts(indio_dev, &scan, sizeof(scan),
				    iio_get_time_ns(indio_dev));

done:
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static irqreturn_t vl53l8cx_irq_handler(int irq, void *priv)
{
	struct iio_dev *indio_dev = priv;
	struct vl53l8cx_data *data = iio_priv(indio_dev);

	if (iio_buffer_enabled(indio_dev))
		iio_trigger_poll(indio_dev->trig);
	else
		complete(&data->completion);

	return IRQ_HANDLED;
}

static const struct iio_trigger_ops vl53l8cx_trigger_ops = {
	.validate_device = iio_trigger_validate_own_device,
};

static int vl53l8cx_buffer_preenable(struct iio_dev *indio_dev)
{
	struct vl53l8cx_data *data = iio_priv(indio_dev);

	return pm_runtime_resume_and_get(regmap_get_device(data->regmap));
}

static int vl53l8cx_buffer_postdisable(struct iio_dev *indio_dev)
{
	struct vl53l8cx_data *data = iio_priv(indio_dev);

	pm_runtime_put_autosuspend(regmap_get_device(data->regmap));

	return 0;
}

static const struct iio_buffer_setup_ops vl53l8cx_buffer_ops = {
	.preenable = vl53l8cx_buffer_preenable,
	.postdisable = vl53l8cx_buffer_postdisable,
};

static int vl53l8cx_runtime_suspend(struct device *dev)
{
	struct vl53l8cx_data *data = iio_priv(dev_get_drvdata(dev));

	disable_irq(data->irq);
	vl53l8cx_stop(data);
	pinctrl_pm_select_sleep_state(dev);

	return regulator_disable(data->avdd);
}

static int vl53l8cx_runtime_resume(struct device *dev)
{
	struct vl53l8cx_data *data = iio_priv(dev_get_drvdata(dev));
	int ret;

	ret = regulator_enable(data->avdd);
	if (ret)
		return ret;

	fsleep(1000);
	pinctrl_pm_select_default_state(dev);

	ret = vl53l8cx_boot(data);
	if (ret)
		goto err_off;

	ret = vl53l8cx_configure(data);
	if (ret)
		goto err_off;

	ret = vl53l8cx_start(data);
	if (ret)
		goto err_off;

	enable_irq(data->irq);

	return 0;

err_off:
	pinctrl_pm_select_sleep_state(dev);
	regulator_disable(data->avdd);
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(vl53l8cx_pm_ops, vl53l8cx_runtime_suspend,
				 vl53l8cx_runtime_resume, NULL);

static void vl53l8cx_release_firmware(void *fw)
{
	release_firmware(fw);
}

/* Runs after runtime PM is disabled */
static void vl53l8cx_off_action(void *dev)
{
	if (!pm_runtime_status_suspended(dev))
		vl53l8cx_runtime_suspend(dev);
	pm_runtime_set_suspended(dev);
}

static int vl53l8cx_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct vl53l8cx_data *data;
	struct iio_trigger *trig;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->irq = spi->irq;
	init_completion(&data->completion);
	spi_set_drvdata(spi, indio_dev);

	data->regmap = devm_regmap_init_spi(spi, &vl53l8cx_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "regmap initialization failed\n");

	data->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(data->avdd))
		return dev_err_probe(dev, PTR_ERR(data->avdd),
				     "Cannot get AVDD regulator\n");

	ret = request_firmware(&data->fw, VL53L8CX_FIRMWARE, dev);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot load the firmware\n");

	ret = devm_add_action_or_reset(dev, vl53l8cx_release_firmware,
				       (void *)data->fw);
	if (ret)
		return ret;

	if (data->fw->size != sizeof(struct vl53l8cx_firmware))
		return dev_err_probe(dev, -EINVAL,
				     "the firmware has a wrong size\n");

	indio_dev->name = "vl53l8cx";
	indio_dev->info = &vl53l8cx_info;
	indio_dev->channels = vl53l8cx_channels;
	indio_dev->num_channels = ARRAY_SIZE(vl53l8cx_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	trig = devm_iio_trigger_alloc(dev, "%s-dev%d", indio_dev->name,
				      iio_device_id(indio_dev));
	if (!trig)
		return -ENOMEM;

	trig->ops = &vl53l8cx_trigger_ops;
	iio_trigger_set_drvdata(trig, indio_dev);
	ret = devm_iio_trigger_register(dev, trig);
	if (ret)
		return ret;

	indio_dev->trig = iio_trigger_get(trig);

	ret = devm_request_irq(dev, data->irq, vl53l8cx_irq_handler,
			       IRQF_NO_THREAD | IRQF_NO_AUTOEN,
			       indio_dev->name, indio_dev);
	if (ret)
		return ret;

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev, NULL,
					      vl53l8cx_trigger_handler,
					      &vl53l8cx_buffer_ops);
	if (ret)
		return ret;

	/* Find out now whether the sensor works, it goes off again after this */
	ret = vl53l8cx_runtime_resume(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the sensor\n");

	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);

	ret = devm_add_action_or_reset(dev, vl53l8cx_off_action, dev);
	if (ret)
		goto err_put;

	pm_runtime_set_autosuspend_delay(dev, VL53L8CX_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);

err_put:
	pm_runtime_put_autosuspend(dev);
	if (ret)
		return ret;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id vl53l8cx_of_match[] = {
	{ .compatible = "st,vl53l8cx" },
	{ }
};
MODULE_DEVICE_TABLE(of, vl53l8cx_of_match);

static const struct spi_device_id vl53l8cx_id[] = {
	{ "vl53l8cx" },
	{ }
};
MODULE_DEVICE_TABLE(spi, vl53l8cx_id);

static struct spi_driver vl53l8cx_driver = {
	.driver = {
		.name = "vl53l8cx",
		.of_match_table = vl53l8cx_of_match,
		.pm = pm_ptr(&vl53l8cx_pm_ops),
	},
	.probe = vl53l8cx_probe,
	.id_table = vl53l8cx_id,
};
module_spi_driver(vl53l8cx_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("ST VL53L8CX multizone ToF ranging sensor driver");
MODULE_LICENSE("Dual BSD/GPL");
MODULE_FIRMWARE(VL53L8CX_FIRMWARE);
