// SPDX-License-Identifier: GPL-2.0
/*
 * Speaker protection of the AOC, for amplifiers that only sense the current
 * and the voltage of their speaker. The firmware models the excursion and the
 * temperature of the voice coils, but it has no tuning of its own.
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/hwmon.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/units.h>
#include <sound/soc.h>

#include "aoc-audio.h"
#include "aoc-audio-ipc.h"

#define AOC_TUNING_SERVICE	"audio_output_tuning"
#define AOC_BULK_SERVICE	"audio_bulk_tx"

/* The order of the names in the firmware-name property */
enum {
	AOC_PROT_FW_TUNING,
	AOC_PROT_FW_CALIBRATION,
	AOC_PROT_FW_POST,
};

#define AOC_PROT_CHANNELS	2

#define AOC_PROT_TUNING_CHANNELS	GENMASK(31, 24)
#define AOC_PROT_TUNING_SIZE		GENMASK(15, 0)

struct aoc_prot_tuning {
	u8 header[0x48];
	__le32 num_profiles;
	__le32 info;
	__le32 reserved[2];
	u8 data[];
} __packed;

struct aoc_prot_calibration {
	struct aoc_audio_param_hdr hdr;
	struct {
		__le32 resistance;
		__le32 temperature;
		__le32 done;
	} __packed channel[AOC_PROT_CHANNELS];
} __packed;

static int aoc_prot_load_tuning(struct aoc_audio *aud,
				const struct firmware *fw)
{
	const struct aoc_prot_tuning *tuning = (const void *)fw->data;
	unsigned int i;
	size_t size;
	size_t len;
	u32 info;
	int ret;

	if (fw->size < sizeof(*tuning))
		return -EINVAL;

	info = le32_to_cpu(tuning->info);
	size = FIELD_GET(AOC_PROT_TUNING_SIZE, info);
	if (!tuning->num_profiles || !size || size % AOC_PROT_CHANNELS ||
	    size > fw->size - sizeof(*tuning) ||
	    FIELD_GET(AOC_PROT_TUNING_CHANNELS, info) != AOC_PROT_CHANNELS)
		return -EINVAL;

	len = size / AOC_PROT_CHANNELS;

	struct aoc_audio_param *param __free(kfree) =
		kmalloc(struct_size(param, data, len), GFP_KERNEL);
	if (!param)
		return -ENOMEM;

	param->hdr.len = cpu_to_le32(len);
	for (i = 0; i < AOC_PROT_CHANNELS; i++) {
		param->hdr.id = cpu_to_le32(AOC_PROT_PARAM_TUNING_LEFT + i);
		memcpy(param->data, tuning->data + i * len, len);

		ret = aoc_audio_tuning_bulk(aud, AOC_COMPONENT_PROT, param,
					    struct_size(param, data, len));
		if (ret)
			return ret;
	}

	return 0;
}

static int aoc_prot_load_calibration(struct aoc_audio *aud,
				     const struct firmware *fw)
{
	const struct aoc_prot_calibration *cal = (const void *)fw->data;
	unsigned int i;

	if (fw->size != sizeof(*cal) ||
	    le32_to_cpu(cal->hdr.id) != AOC_PROT_PARAM_CALIBRATION ||
	    le32_to_cpu(cal->hdr.len) != sizeof(cal->channel))
		return -EINVAL;

	for (i = 0; i < AOC_PROT_CHANNELS; i++) {
		if (!cal->channel[i].resistance ||
		    le32_to_cpu(cal->channel[i].done) != 1)
			return -EINVAL;
	}

	return aoc_audio_tuning_bulk(aud, AOC_COMPONENT_PROT, cal,
				     sizeof(*cal));
}

static int aoc_prot_load_post(struct aoc_audio *aud, const struct firmware *fw)
{
	const struct aoc_audio_param *param = (const void *)fw->data;

	if (fw->size <= sizeof(*param) ||
	    le32_to_cpu(param->hdr.len) != fw->size - sizeof(*param))
		return -EINVAL;

	return aoc_audio_tuning_bulk_get(aud, AOC_COMPONENT_POST, param,
					 fw->size);
}

static int aoc_prot_load_file(struct aoc_audio *aud, unsigned int index)
{
	const char *name = aud->prot_fw[index];
	struct device *dev = aud->card.dev;
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ret;

	switch (index) {
	case AOC_PROT_FW_TUNING:
		ret = aoc_prot_load_tuning(aud, fw);
		break;
	case AOC_PROT_FW_CALIBRATION:
		ret = aoc_prot_load_calibration(aud, fw);
		break;
	default:
		ret = aoc_prot_load_post(aud, fw);
		break;
	}

	if (ret)
		dev_err(dev, "cannot use %s: %d\n", name, ret);

	release_firmware(fw);
	return ret;
}

static int aoc_prot_set_mode(struct aoc_audio *aud)
{
	return aoc_audio_tuning_set(aud, AOC_COMPONENT_PROT,
				    AOC_PROT_PARAM_LIBRARY_MODE,
				    AOC_PROT_LIBRARY_MODE_SPEAKER);
}

/**
 * aoc_prot_load() - load the speaker protection unless it is there already
 * @aud: the card.
 *
 * Call this before a source is bound to the speakers.
 *
 * Return: 0 if the protection is loaded or the amplifiers have their own, or a
 * negative error, on which nothing may be played.
 */
int aoc_prot_load(struct aoc_audio *aud)
{
	unsigned int i;
	int ret;

	if (!aud->num_prot_fw)
		return 0;

	guard(mutex)(&aud->prot_lock);

	if (!aud->prot_loaded) {
		ret = aoc_prot_set_mode(aud);
		if (ret)
			goto err;

		for (i = 0; i < aud->num_prot_fw; i++) {
			ret = aoc_prot_load_file(aud, i);
			if (ret)
				goto err;
		}
	}

	/* The speaker mixer bypasses its processing by default */
	ret = aoc_audio_set_param_checked(aud, AOC_SPEAKER_SINK_BLOCK,
					  AOC_COMPONENT_POST,
					  AOC_PARAM_KEY_ASP_MODE,
					  AOC_ASP_MODE_ON);
	if (ret)
		goto err;

	aud->prot_loaded = true;
	return 0;

err:
	aud->prot_loaded = false;
	dev_err(aud->card.dev, "no speaker protection, speakers stay off: %d\n",
		ret);
	return ret;
}

/**
 * aoc_prot_enable() - let the protection limit the signal
 * @aud: the card.
 *
 * Until this the firmware only estimates the state of the speakers. Call it
 * whenever the speakers start.
 *
 * Return: 0 on success or if there is nothing to enable, or a negative error,
 * on which nothing may be played.
 */
int aoc_prot_enable(struct aoc_audio *aud)
{
	struct aoc_prot_op_mode mode = {
		.hdr.id = cpu_to_le32(AOC_PROT_PARAM_CONFIG),
		.hdr.len = cpu_to_le32(sizeof(mode) - sizeof(mode.hdr)),
		.selector = cpu_to_le32(AOC_PROT_CONFIG_OP_MODE),
		.value = cpu_to_le32(AOC_PROT_OP_MODE_SPEAKER),
	};
	int ret;

	if (!aud->num_prot_fw)
		return 0;

	guard(mutex)(&aud->prot_lock);

	if (!aud->prot_loaded)
		return -EIO;

	ret = aoc_audio_tuning_bulk(aud, AOC_COMPONENT_PROT, &mode,
				    sizeof(mode));
	if (!ret)
		ret = aoc_prot_set_mode(aud);

	if (ret) {
		aud->prot_loaded = false;
		dev_err(aud->card.dev, "cannot enable speaker protection: %d\n",
			ret);
	}

	return ret;
}

static umode_t aoc_prot_hwmon_is_visible(const void *data,
					 enum hwmon_sensor_types type,
					 u32 attr, int channel)
{
	return 0444;
}

static int aoc_prot_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			       u32 attr, int channel, long *val)
{
	struct aoc_audio *aud = dev_get_drvdata(dev);
	s32 temp;
	int ret;

	guard(mutex)(&aud->prot_lock);

	if (!aud->prot_loaded)
		return -ENODATA;

	ret = aoc_audio_tuning_get(aud, AOC_COMPONENT_PROT,
				   channel ? AOC_PROT_PARAM_TEMP_RIGHT :
					     AOC_PROT_PARAM_TEMP_LEFT, &temp);
	if (ret)
		return ret;

	*val = ((s64)temp * MILLIDEGREE_PER_DEGREE) >> AOC_PROT_FRACTION_BITS;
	return 0;
}

static int aoc_prot_hwmon_read_string(struct device *dev,
				      enum hwmon_sensor_types type, u32 attr,
				      int channel, const char **str)
{
	*str = channel ? "Right voice coil" : "Left voice coil";
	return 0;
}

static const struct hwmon_channel_info * const aoc_prot_hwmon_info[] = {
	HWMON_CHANNEL_INFO(temp,
			   HWMON_T_INPUT | HWMON_T_LABEL,
			   HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_ops aoc_prot_hwmon_ops = {
	.is_visible = aoc_prot_hwmon_is_visible,
	.read = aoc_prot_hwmon_read,
	.read_string = aoc_prot_hwmon_read_string,
};

static const struct hwmon_chip_info aoc_prot_hwmon_chip_info = {
	.ops = &aoc_prot_hwmon_ops,
	.info = aoc_prot_hwmon_info,
};

/**
 * aoc_prot_init() - find out if the amplifiers need the protection of the AOC
 * @aud: the card.
 * @dev: the device of the card.
 * @np: the device tree node of the speakers, or NULL.
 *
 * Return: 0 on success, or a negative error.
 */
int aoc_prot_init(struct aoc_audio *aud, struct device *dev,
		  struct device_node *np)
{
	struct device *hwmon;
	int count;
	int ret;

	ret = devm_mutex_init(dev, &aud->prot_lock);
	if (ret)
		return ret;

	if (!of_property_present(np, "firmware-name"))
		return 0;

	count = of_property_count_strings(np, "firmware-name");
	if (count < 0)
		return count;

	if (count <= AOC_PROT_FW_CALIBRATION)
		return -EINVAL;

	aud->prot_fw = devm_kcalloc(dev, count, sizeof(*aud->prot_fw),
				    GFP_KERNEL);
	if (!aud->prot_fw)
		return -ENOMEM;

	ret = of_property_read_string_array(np, "firmware-name", aud->prot_fw,
					    count);
	if (ret < 0)
		return ret;

	aud->tuning = aoc_service_find(aud->aoc_dev, AOC_TUNING_SERVICE);
	aud->bulk = aoc_service_find(aud->aoc_dev, AOC_BULK_SERVICE);
	if (!aud->tuning || !aud->bulk)
		return -ENODEV;

	aud->num_prot_fw = count;

	if (IS_REACHABLE(CONFIG_HWMON)) {
		hwmon = devm_hwmon_device_register_with_info(dev, "aoc_speaker",
							     aud,
							     &aoc_prot_hwmon_chip_info,
							     NULL);
		if (IS_ERR(hwmon))
			return PTR_ERR(hwmon);
	}

	return 0;
}
