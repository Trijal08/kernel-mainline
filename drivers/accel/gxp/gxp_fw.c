// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GXP: firmware loading, power and starting
 *
 * The DSP's MCU runs a signed image from a carveout and boots the DSP cores
 * itself, each from a signed image of its own in a second carveout. The GSA
 * authenticates all of them in place and holds the MCU's reset, so starting
 * and stopping the DSP go through it as well. Images have a 4 KiB header the
 * GSA checks the body against, with an image config that says where the body
 * runs.
 *
 * The block's low-power manager (LPM) sequences its power with a state
 * machine (PSM) per core, one for the MCU and one for the block: the host
 * brings the block's up and leaves the MCU's power-gated, which the GSA then
 * takes out of reset.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/soc/samsung/exynos-gsa.h>
#include <linux/units.h>
#include <linux/unaligned.h>

#include "gxp.h"
#include "gxp_regs.h"

#define FW_MAGIC			0x46505344	/* "DSPF" */

/* Image config fields of the cores' images: memory they want of each client */
#define CFG_NUM_NS_MAPPINGS		0xe8
#define CFG_NS_MAPPINGS			0xec
#define   CFG_NS_ADDR			GENMASK(31, 12)
/* Set, the size counts pages; clear, MiB */
#define   CFG_NS_SIZE_PAGES		BIT(11)
#define   CFG_NS_SIZE			GENMASK(10, 0)

/* Each core's image has a MiB of the cores' carveout */
#define CORE_FW_SIZE			SZ_1M

/* The rate the block starts at */
#define GXP_INIT_RATE			(178 * HZ_PER_MHZ)

#define PSM_TIMEOUT_US			10000
#define PSM_GATED_TIMEOUT_US		200000

/* Whether an image runs in its carveout, @start + @size */
static bool fw_fits(const struct gcip_image *img, phys_addr_t start, size_t size)
{
	return img->base >= start && img->max_size <= size &&
	       img->base - start <= size - img->max_size;
}

struct fw_slot {
	const struct firmware *fw;
	struct gcip_image img;
};

/* Stage an image where it runs */
static int fw_stage(struct gxp_dev *gxp, const char *name, struct fw_slot *slot,
		    void *carveout, phys_addr_t start, size_t size)
{
	int ret;

	ret = request_firmware(&slot->fw, name, gxp->dev);
	if (ret)
		return ret;
	ret = gcip_image_parse(slot->fw, FW_MAGIC, &slot->img);
	if (!ret && !fw_fits(&slot->img, start, size))
		ret = -EINVAL;
	if (ret) {
		dev_err(gxp->dev, "%s is not an image for its carveout\n", name);
		release_firmware(slot->fw);
		slot->fw = NULL;
		return ret;
	}
	memcpy(carveout + (slot->img.base - start), slot->img.body, slot->img.size);
	return 0;
}

/* The memory the cores' firmware wants in each client's space, from core 0's image */
static int fw_parse_ns(struct gxp_dev *gxp, const struct gcip_image *img)
{
	u32 num = get_unaligned_le32(img->config + CFG_NUM_NS_MAPPINGS);
	int i;

	if (num > GXP_MAX_NS_REGIONS)
		return -EINVAL;
	for (i = 0; i < num; i++) {
		u32 map = get_unaligned_le32(img->config + CFG_NS_MAPPINGS + 4 * i);
		u32 size = FIELD_GET(CFG_NS_SIZE, map);

		gxp->ns[i].iova = map & CFG_NS_ADDR;
		gxp->ns[i].size = map & CFG_NS_SIZE_PAGES ? size * SZ_4K : size * SZ_1M;
		if (gxp->ns[i].iova < GXP_VA_END || !gxp->ns[i].size)
			return -EINVAL;
	}
	gxp->num_ns = num;

	return 0;
}

/*
 * Have the GSA authenticate the MCU's image, then each core's. All are staged
 * first: the MCU's image protects the memory the cores' are in.
 */
static int fw_load(struct gxp_dev *gxp)
{
	struct fw_slot slots[1 + GXP_NUM_CORES] = { };
	dma_addr_t header_dma;
	void *header;
	char name[64];
	int i, ret, state;

	/* Images left loaded, by a previous boot or an earlier driver */
	state = gsa_hwmgr_state(gxp->hwmgr, GSA_DSP_GET_STATE);
	if (state > GSA_DSP_STATE_INACTIVE) {
		ret = gsa_hwmgr_unload(gxp->hwmgr);
		if (ret) {
			dev_err(gxp->dev, "GSA did not unload the old images: %d\n", ret);
			return ret;
		}
	}

	ret = fw_stage(gxp, gxp->variant->mcu_fw, &slots[0], gxp->mcu, gxp->mcu_phys,
		       GXP_MCU_DATA);
	for (i = 0; !ret && i < GXP_NUM_CORES; i++) {
		snprintf(name, sizeof(name), gxp->variant->core_fw, i);
		ret = fw_stage(gxp, name, &slots[1 + i], gxp->cores, gxp->cores_phys,
			       gxp->cores_size);
	}
	if (!ret)
		ret = fw_parse_ns(gxp, &slots[1].img);
	if (ret)
		goto out;
	/* The GSA reads the bodies from memory */
	wmb();

	header = dma_alloc_coherent(gxp->gsa, GCIP_IMAGE_HEADER_SIZE, &header_dma, GFP_KERNEL);
	if (!header) {
		ret = -ENOMEM;
		goto out;
	}
	for (i = 0; !ret && i < ARRAY_SIZE(slots); i++) {
		memcpy(header, slots[i].fw->data, GCIP_IMAGE_HEADER_SIZE);
		ret = gsa_load_dsp_fw_image(gxp->gsa, header_dma, slots[i].img.base);
		if (ret)
			dev_err(gxp->dev, "GSA did not authenticate image %d: %d\n", i, ret);
	}
	dma_free_coherent(gxp->gsa, GCIP_IMAGE_HEADER_SIZE, header, header_dma);
	if (ret) {
		gsa_hwmgr_unload(gxp->hwmgr);
		goto out;
	}

	memcpy(gxp->fw_version, slots[0].img.versions, sizeof(gxp->fw_version));
	gxp->fw_loaded = true;
	/* New images know none of the clients that are still open */
	scoped_guard(mutex, &gxp->clients_lock) {
		for (i = 1; i <= GXP_MAX_CLIENTS; i++)
			if (gxp->clients[i])
				gxp->clients[i]->first_open = true;
	}
	dev_info(gxp->dev, "MCU firmware %u.%u (interfaces %u and %u) loaded\n",
		 gxp->fw_version[0], gxp->fw_version[1], gxp->fw_version[2],
		 gxp->fw_version[3]);
out:
	for (i = 0; i < ARRAY_SIZE(slots); i++)
		release_firmware(slots[i].fw);
	return ret;
}

/* Drop the images from the GSA, for removal */
void gxp_fw_unload(struct gxp_dev *gxp)
{
	if (gxp->fw_loaded && gsa_hwmgr_unload(gxp->hwmgr))
		dev_warn(gxp->dev, "GSA did not unload the firmware\n");
	gxp->fw_loaded = false;
}

static u32 psm_status(struct gxp_dev *gxp, unsigned int psm)
{
	return readl(gxp->aur + GXP_PSM_STATUS(psm));
}

/* Allow only low-power state @state to be entered on its own */
static void psm_enable_state(struct gxp_dev *gxp, unsigned int psm, unsigned int state)
{
	int i;

	for (i = 1; i <= GXP_PS_GATED; i++)
		writel(0, gxp->aur + GXP_PSM_ENABLE_STATE(psm, i));
	writel(1, gxp->aur + GXP_PSM_ENABLE_STATE(psm, state));
}

/* Have a PSM sequence to @state now */
static int psm_go(struct gxp_dev *gxp, unsigned int psm, unsigned int state)
{
	u32 val;

	writel(GXP_PSM_CFG_SW | FIELD_PREP(GXP_PSM_CFG_TARGET, state),
	       gxp->aur + GXP_PSM_CFG(psm));
	writel(1, gxp->aur + GXP_PSM_START(psm));
	return readl_poll_timeout_atomic(gxp->aur + GXP_PSM_STATUS(psm), val,
					 val & GXP_PSM_DONE, 1, PSM_TIMEOUT_US);
}

/*
 * Start a PSM, leaving it to sequence on its own. One that was started
 * before, which the block keeps across power cycles of its cores, is put back
 * in @state instead.
 */
static int psm_enable(struct gxp_dev *gxp, unsigned int psm, unsigned int state)
{
	unsigned int cur = FIELD_GET(GXP_PSM_STATE, psm_status(gxp, psm));
	u32 val;
	int ret;

	if (!(psm_status(gxp, psm) & GXP_PSM_VALID)) {
		writel(1, gxp->aur + GXP_PSM_START(psm));
		ret = readl_poll_timeout_atomic(gxp->aur + GXP_PSM_STATUS(psm), val,
						val & GXP_PSM_DONE, 1, PSM_TIMEOUT_US);
		if (ret)
			return ret;
		writel(0, gxp->aur + GXP_PSM_CFG(psm));
		return 0;
	}
	if (psm == GXP_PSM_TOP || cur == state)
		return 0;

	psm_enable_state(gxp, psm, state);
	/* Low-power states are entered from the active one */
	if (cur != GXP_PS_ACTIVE && state != GXP_PS_ACTIVE)
		psm_go(gxp, psm, GXP_PS_ACTIVE);
	ret = psm_go(gxp, psm, state);
	writel(0, gxp->aur + GXP_PSM_CFG(psm));
	return ret;
}

/* Patch the LPM, which forgets it when the block is off, and bring the block's PSM up */
static int fw_lpm_up(struct gxp_dev *gxp)
{
	const struct gxp_variant *v = gxp->variant;
	int i, ret;

	for (i = 0; i < v->num_lpm_patch; i++)
		writel(v->lpm_patch[i].value, gxp->aur + v->lpm_patch[i].offset);

	ret = psm_enable(gxp, GXP_PSM_TOP, GXP_PS_ACTIVE);
	if (ret) {
		dev_err(gxp->dev, "block PSM did not start\n");
		return ret;
	}

	/* The MCU's, power-gated: the GSA starts it */
	writel(1, gxp->aur + GXP_DOORBELL_CLEAR(GXP_PSM_MCU));
	ret = psm_enable(gxp, GXP_PSM_MCU, GXP_PS_GATED);
	if (ret)
		dev_err(gxp->dev, "MCU PSM did not start\n");
	return ret;
}

/* Memory the MCU finds at boot: queues, log and trace rings, boot mode */
static void fw_setup_shared(struct gxp_dev *gxp)
{
	u32 *dump = gxp->mcu + GXP_MCU_DUMP_CONFIG;

	memset(gxp->mcu + GXP_MCU_DATA, 0, GXP_MCU_DATA_END - GXP_MCU_DATA);
	gcip_log_init(gxp->mcu + GXP_MCU_LOG, GXP_MCU_LOG_SIZE);
	gcip_log_init(gxp->mcu + GXP_MCU_TRACE, GXP_MCU_TRACE_SIZE);
	writel(GXP_MCU_BOOT_NORMAL, gxp->mcu + GXP_MCU_BOOT_MODE);
	dump[0] = GXP_MCU_BASE + GXP_MCU_DUMP;
	dump[1] = GXP_MCU_DUMP_SIZE;
	dump[2] = 0;
	dump[3] = 0;

	gxp_mbox_setup(gxp, &gxp->uci);
	gxp_mbox_setup(gxp, &gxp->kci);
	gxp->seq = 0;
}

/**
 * gxp_fw_start() - power the block up and start the MCU
 * @gxp: the DSP, its power domain up
 *
 * Return: 0 on success, or a negative errno.
 */
int gxp_fw_start(struct gxp_dev *gxp)
{
	int ret, state;

	WRITE_ONCE(gxp->powered, true);
	ret = clk_set_rate(gxp->clk, GXP_INIT_RATE);
	if (ret)
		goto err;
	regmap_write(gxp->sysreg, gxp->shareability, GXP_SHAREABLE);
	regmap_write(gxp->sysreg, gxp->shareability + 4, GXP_SHAREABLE);
	/* The bus muxes, normal rather than slow */
	writel(GXP_CMU_MUX_NORMAL, gxp->cmu + GXP_CMU_PLL_AUR);
	writel(GXP_CMU_MUX_NORMAL, gxp->cmu + GXP_CMU_NOC_USER);

	if (!gxp->fw_loaded) {
		ret = fw_load(gxp);
		if (ret)
			goto err;
	}
	ret = fw_lpm_up(gxp);
	if (ret)
		goto err;

	fw_setup_shared(gxp);
	writel(0, gxp->aur + GXP_MCU_BOOT_STAGE);
	state = gsa_hwmgr_state(gxp->hwmgr, GSA_DSP_START);
	if (state != GSA_DSP_STATE_RUNNING) {
		dev_err(gxp->dev, "GSA did not start the MCU: %d\n", state);
		ret = state < 0 ? state : -EIO;
		goto err;
	}

	ret = gxp_kci_handshake(gxp);
	gxp_kci_print_log(gxp);
	if (ret) {
		gsa_hwmgr_state(gxp->hwmgr, GSA_DSP_SHUTDOWN);
		goto err;
	}
	gxp->fw_running = true;
	dev_info(gxp->dev, "MCU running (changelist %u, boot stage %#x)\n",
		 gxp->fw_info.changelist, readl(gxp->aur + GXP_MCU_BOOT_STAGE));
	gxp_clients_restore(gxp);

	return 0;
err:
	WRITE_ONCE(gxp->powered, false);
	return ret;
}

/**
 * gxp_fw_stop() - stop the MCU before the block powers down
 * @gxp: the DSP
 *
 * The images stay loaded in the GSA, for the next start.
 */
void gxp_fw_stop(struct gxp_dev *gxp)
{
	u32 val;
	int state;

	if (gxp->fw_running) {
		gxp_kci_print_log(gxp);
		/* The MCU power-gates itself once it has shut down */
		psm_enable_state(gxp, GXP_PSM_MCU, GXP_PS_GATED);
		if (gxp_kci_send(gxp, GCIP_KCI_SHUTDOWN, 0, 0, 0))
			dev_warn(gxp->dev, "MCU did not shut down\n");
		if (readl_poll_timeout(gxp->aur + GXP_PSM_STATUS(GXP_PSM_MCU), val,
				       FIELD_GET(GXP_PSM_STATE, val) == GXP_PS_GATED, 2,
				       PSM_GATED_TIMEOUT_US))
			dev_warn(gxp->dev, "MCU did not power-gate\n");
		state = gsa_hwmgr_state(gxp->hwmgr, GSA_DSP_SHUTDOWN);
		if (state < 0)
			dev_warn(gxp->dev, "GSA did not reset the MCU: %d\n", state);
		gxp->fw_running = false;
	}

	gcip_bus_set(&gxp->bus, 0, 0);

	/* The block's PSM out of clock gating, so the block can go down */
	writel(0, gxp->aur + GXP_PSM_ENABLE_STATE(GXP_PSM_TOP, 1));
	writel(0, gxp->aur + GXP_PSM_ENABLE_STATE(GXP_PSM_TOP, 2));
	if (readl_poll_timeout(gxp->aur + GXP_PSM_STATUS(GXP_PSM_TOP), val,
			       FIELD_GET(GXP_PSM_STATE, val) == GXP_PS_ACTIVE, 2,
			       PSM_GATED_TIMEOUT_US))
		dev_warn(gxp->dev, "block PSM did not leave clock gating\n");
	WRITE_ONCE(gxp->powered, false);
}
