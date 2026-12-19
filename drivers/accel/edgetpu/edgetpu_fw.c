// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google EdgeTPU: firmware loading and starting
 *
 * The firmware is a signed image: a 4 KiB header the GSA checks the body
 * against, then the body, which runs from the start of a carveout. The GSA
 * authenticates it there and holds the TPU's reset, so starting and stopping
 * the TPU go through it as well. The header carries an image config, which
 * says where the image runs and where the memory it shares with the host is.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/soc/samsung/exynos-gsa.h>
#include <linux/unaligned.h>

#include "edgetpu.h"

#define FW_HEADER_SIZE			SZ_4K
#define FW_MAGIC_OFFSET			0x400
#define FW_MAGIC			0x46555054	/* "TPUF" */
#define FW_GENERATION_OFFSET		0x404
#define FW_CONFIG_GEN1			0x560
#define FW_CONFIG_GEN2			0x580

/* Image config fields, from its start */
#define CFG_FIRMWARE_BASE		0x04
#define CFG_FIRMWARE_SIZE		0x08
#define CFG_FIRMWARE_VERSIONS		0x0c
#define CFG_SHARED_DATA_IOVA		0xc4
#define CFG_SHARED_DATA_START		0xe0
#define CFG_SHARED_DATA_SIZE		0xe4
#define CFG_NUM_NS_MAPPINGS		0xe8
#define CFG_NS_MAPPINGS			0xec
#define   CFG_NS_ADDR			GENMASK(31, 12)
/* Set, the size counts pages; clear, MiB */
#define   CFG_NS_SIZE_PAGES		BIT(11)
#define   CFG_NS_SIZE			GENMASK(10, 0)
#define CFG_SIZE			0x100

/* The TPU runs the image from this address */
#define FW_TPU_BASE			0x10000000
/* The end of what the KCI and the VII keep in the shared region */
#define FW_SHARED_MIN			0xc2000

#define LPM_TIMEOUT_US			30000
#define LPM_DOWN_TRIES			20

static bool fw_in_carveout(struct edgetpu_dev *etdev, phys_addr_t start, size_t size)
{
	return start >= etdev->carveout_phys && size <= etdev->carveout_size &&
	       start - etdev->carveout_phys <= etdev->carveout_size - size;
}

/* Where the image runs and what it shares, from the config in its header */
static int fw_parse(struct edgetpu_dev *etdev, const struct firmware *fw)
{
	const u8 *cfg;
	u32 fw_size, iova, num_ns;
	int i;

	if (fw->size <= FW_HEADER_SIZE ||
	    get_unaligned_le32(fw->data + FW_MAGIC_OFFSET) != FW_MAGIC) {
		dev_err(etdev->dev, "firmware has no image header\n");
		return -EINVAL;
	}
	cfg = fw->data + (get_unaligned_le32(fw->data + FW_GENERATION_OFFSET) ?
			  FW_CONFIG_GEN2 : FW_CONFIG_GEN1);

	etdev->fw_base = get_unaligned_le32(cfg + CFG_FIRMWARE_BASE);
	fw_size = get_unaligned_le32(cfg + CFG_FIRMWARE_SIZE);
	for (i = 0; i < ARRAY_SIZE(etdev->fw_version); i++)
		etdev->fw_version[i] = get_unaligned_le32(cfg + CFG_FIRMWARE_VERSIONS + 4 * i);
	etdev->shared_phys = get_unaligned_le32(cfg + CFG_SHARED_DATA_START);
	etdev->shared_size = get_unaligned_le32(cfg + CFG_SHARED_DATA_SIZE);
	iova = get_unaligned_le32(cfg + CFG_SHARED_DATA_IOVA);

	if (!fw_in_carveout(etdev, etdev->fw_base, fw_size) ||
	    fw->size - FW_HEADER_SIZE > fw_size) {
		dev_err(etdev->dev, "image at %pa+%#x is not in the carveout\n",
			&etdev->fw_base, fw_size);
		return -EINVAL;
	}
	if (!fw_in_carveout(etdev, etdev->shared_phys, etdev->shared_size) ||
	    etdev->shared_size < FW_SHARED_MIN) {
		dev_err(etdev->dev, "shared region %pa+%#zx is not usable\n",
			&etdev->shared_phys, etdev->shared_size);
		return -EINVAL;
	}
	etdev->shared_tpu = iova ?: FW_TPU_BASE + (etdev->shared_phys - etdev->fw_base);
	etdev->shared = etdev->carveout + (etdev->shared_phys - etdev->carveout_phys);

	/* Memory the firmware wants of the host, in its own context */
	if (etdev->num_ns)
		return 0;
	num_ns = get_unaligned_le32(cfg + CFG_NUM_NS_MAPPINGS);
	if (num_ns > EDGETPU_MAX_NS_REGIONS)
		return -EINVAL;
	for (i = 0; i < num_ns; i++) {
		u32 map = get_unaligned_le32(cfg + CFG_NS_MAPPINGS + 4 * i);
		u32 size = FIELD_GET(CFG_NS_SIZE, map);

		etdev->ns[i].tpu_addr = map & CFG_NS_ADDR;
		etdev->ns[i].size = map & CFG_NS_SIZE_PAGES ? size * SZ_4K : size * SZ_1M;
		if (!etdev->ns[i].tpu_addr || !etdev->ns[i].size ||
		    etdev->ns[i].tpu_addr + etdev->ns[i].size > EDGETPU_VA_START)
			return -EINVAL;
	}
	etdev->num_ns = num_ns;

	return 0;
}

/**
 * edgetpu_fw_load() - have the GSA authenticate the firmware in the carveout
 * @etdev: the TPU, powered
 *
 * Return: 0 on success, or a negative errno.
 */
int edgetpu_fw_load(struct edgetpu_dev *etdev)
{
	const struct firmware *fw;
	dma_addr_t header_dma;
	void *header;
	int ret, state;

	ret = request_firmware(&fw, etdev->variant->fw_name, etdev->dev);
	if (ret)
		return ret;
	ret = fw_parse(etdev, fw);
	if (ret)
		goto out;

	/* An image left loaded, by a previous boot or an earlier driver */
	state = gsa_hwmgr_state(etdev->hwmgr, GSA_TPU_GET_STATE);
	if (state > GSA_TPU_STATE_INACTIVE) {
		ret = gsa_hwmgr_unload(etdev->hwmgr);
		if (ret) {
			dev_err(etdev->dev, "GSA did not unload the old image: %d\n", ret);
			goto out;
		}
	}

	memcpy(etdev->carveout + (etdev->fw_base - etdev->carveout_phys),
	       fw->data + FW_HEADER_SIZE, fw->size - FW_HEADER_SIZE);
	/* The GSA reads the body from memory */
	wmb();

	header = dma_alloc_coherent(etdev->gsa, FW_HEADER_SIZE, &header_dma, GFP_KERNEL);
	if (!header) {
		ret = -ENOMEM;
		goto out;
	}
	memcpy(header, fw->data, FW_HEADER_SIZE);
	ret = gsa_load_tpu_fw_image(etdev->gsa, header_dma, etdev->fw_base);
	dma_free_coherent(etdev->gsa, FW_HEADER_SIZE, header, header_dma);
	if (ret) {
		dev_err(etdev->dev, "GSA did not authenticate the firmware: %d\n", ret);
		goto out;
	}

	etdev->fw_loaded = true;
	etdev->fw_warm = false;
	dev_info(etdev->dev, "firmware %u.%u (interfaces %u and %u) loaded\n",
		 etdev->fw_version[0], etdev->fw_version[1], etdev->fw_version[2],
		 etdev->fw_version[3]);
out:
	release_firmware(fw);
	return ret;
}

/* Drop the image from the GSA, for removal */
void edgetpu_fw_unload(struct edgetpu_dev *etdev)
{
	if (etdev->fw_loaded && gsa_hwmgr_unload(etdev->hwmgr))
		dev_warn(etdev->dev, "GSA did not unload the firmware\n");
	etdev->fw_loaded = false;
}

/* Bring the TPU's power state machines up, patching the LPM first */
static int fw_lpm_up(struct edgetpu_dev *etdev)
{
	void __iomem *regs = etdev->regs;
	u32 val;
	int i, ret;

	for (i = 0; i < etdev->variant->num_lpm_patch; i++)
		writel(etdev->variant->lpm_patch[i].value,
		       regs + etdev->variant->lpm_patch[i].offset);

	val = readl(regs + EDGETPU_LPM_CORE);
	writel(val | EDGETPU_LPM_CORE_STATE_ON | EDGETPU_LPM_CORE_STATE_REQ,
	       regs + EDGETPU_LPM_CORE);
	writel(EDGETPU_LPM_CLUSTER_STATE_ON, regs + EDGETPU_LPM_CLUSTER(0));
	writel(EDGETPU_LPM_CLUSTER_STATE_ON, regs + EDGETPU_LPM_CLUSTER(1));

	/* An LPM that is up but was told to power off only needs that undone */
	val = readl(regs + EDGETPU_LPM_CONTROL);
	if (val & EDGETPU_LPM_CONTROL_OFF_STATE) {
		writel(val & ~EDGETPU_LPM_CONTROL_POWER_OFF, regs + EDGETPU_LPM_CONTROL);
		return 0;
	}

	for (i = 0; i < EDGETPU_NUM_PSMS; i++)
		if (!(readl(regs + EDGETPU_PSM_STATUS(i)) & EDGETPU_PSM_STATUS_VALID))
			writel(1, regs + EDGETPU_PSM_START(i));
	for (i = 0; i < EDGETPU_NUM_PSMS; i++) {
		ret = readl_poll_timeout(regs + EDGETPU_PSM_STATUS(i), val,
					 val & EDGETPU_PSM_STATUS_DONE, 5, LPM_TIMEOUT_US);
		if (ret) {
			dev_err(etdev->dev, "power state machine %d did not start\n", i);
			return ret;
		}
	}
	for (i = 0; i < EDGETPU_NUM_PSMS; i++)
		writel(0, regs + EDGETPU_PSM_CFG(i));
	writel(EDGETPU_LPM_CONTROL_CLOCK_GATE, regs + EDGETPU_LPM_CONTROL);
	writel(EDGETPU_TOP_CLOCK_GATE_EN, regs + EDGETPU_TOP_CLOCK_GATE);

	return 0;
}

/* Wait for the LPM to take the TPU down after the firmware shut down */
static void fw_lpm_down(struct edgetpu_dev *etdev)
{
	int i;

	for (i = 0; i < LPM_DOWN_TRIES; i++) {
		u32 val;

		usleep_range(200, 250);
		val = readl(etdev->regs + EDGETPU_LPM_CONTROL);
		if (!val || (val & EDGETPU_LPM_CONTROL_OFF_STATE))
			return;
	}
	dev_warn(etdev->dev, "LPM did not power down\n");
}

/* Let the TPU's streams through untagged, and its memory accesses coherent */
static void fw_setup_streams(struct edgetpu_dev *etdev)
{
	int i, vid;

	regmap_write(etdev->sysreg, etdev->shareability, EDGETPU_SHAREABLE);
	regmap_write(etdev->sysreg, etdev->shareability + 4, EDGETPU_SHAREABLE);

	for (i = 0; i < EDGETPU_MAX_SSMTS; i++) {
		if (!etdev->ssmt[i])
			continue;
		for (vid = 0; vid < EDGETPU_SSMT_NUM_VIDS; vid++) {
			writel(0, etdev->ssmt[i] + EDGETPU_SSMT_READ_VID(vid));
			writel(0, etdev->ssmt[i] + EDGETPU_SSMT_WRITE_VID(vid));
		}
	}
}

/**
 * edgetpu_fw_start() - start the firmware on a powered TPU
 * @etdev: the TPU
 *
 * Loads the firmware the first time, then has the GSA take the TPU out of
 * reset and waits for the firmware's answer to the handshake.
 *
 * Return: 0 on success, or a negative errno.
 */
int edgetpu_fw_start(struct edgetpu_dev *etdev)
{
	int i, ret, state;

	WRITE_ONCE(etdev->powered, true);
	fw_setup_streams(etdev);
	ret = fw_lpm_up(etdev);
	if (ret)
		goto err;

	if (!etdev->fw_loaded) {
		ret = edgetpu_fw_load(etdev);
		if (ret)
			goto err;
	}
	ret = edgetpu_mmu_map_ns(etdev);
	if (ret)
		goto err;

	edgetpu_kci_setup(etdev);
	edgetpu_vii_setup(etdev);
	state = gsa_hwmgr_state(etdev->hwmgr, GSA_TPU_START);
	if (state != GSA_TPU_STATE_RUNNING) {
		dev_err(etdev->dev, "GSA did not start the TPU: %d\n", state);
		ret = state < 0 ? state : -EIO;
		goto err;
	}

	ret = edgetpu_kci_handshake(etdev);
	if (ret) {
		edgetpu_kci_print_log(etdev);
		gsa_hwmgr_state(etdev->hwmgr, GSA_TPU_SHUTDOWN);
		goto err;
	}
	etdev->fw_running = true;
	edgetpu_kci_print_log(etdev);

	/*
	 * Clients' commands go unanswered on the firmware's first run after
	 * it is loaded, until it has been restarted once; Google's driver
	 * restarts it on first use for the same reason.
	 */
	if (!etdev->fw_warm) {
		etdev->fw_warm = true;
		edgetpu_fw_stop(etdev);
		return edgetpu_fw_start(etdev);
	}

	/* Clients that were open when the TPU went down, across system sleep */
	scoped_guard(mutex, &etdev->clients_lock) {
		for (i = 1; i <= EDGETPU_MAX_CLIENTS; i++)
			if (etdev->clients[i] && edgetpu_client_activate(etdev->clients[i], false))
				dev_warn(etdev->dev, "client %d not restored\n", i);
	}

	return 0;
err:
	WRITE_ONCE(etdev->powered, false);
	return ret;
}

/**
 * edgetpu_fw_stop() - stop the firmware before the TPU powers down
 * @etdev: the TPU
 *
 * The image stays loaded in the GSA, for the next start.
 */
void edgetpu_fw_stop(struct edgetpu_dev *etdev)
{
	int state;

	if (!etdev->fw_running) {
		WRITE_ONCE(etdev->powered, false);
		return;
	}
	edgetpu_kci_print_log(etdev);
	if (edgetpu_kci_send(etdev, KCI_CODE_SHUTDOWN, 0, 0))
		dev_warn(etdev->dev, "firmware did not shut down\n");
	fw_lpm_down(etdev);
	edgetpu_set_bus(etdev, 0, 0);
	state = gsa_hwmgr_state(etdev->hwmgr, GSA_TPU_SHUTDOWN);
	if (state < 0)
		dev_warn(etdev->dev, "GSA did not reset the TPU: %d\n", state);
	etdev->fw_running = false;
	WRITE_ONCE(etdev->powered, false);
}
