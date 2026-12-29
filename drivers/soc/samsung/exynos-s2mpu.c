// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung/Google Exynos Stage-2 Memory Protection Unit (S2MPU), v9.
 *
 * The S2MPU is a bus-master firewall in front of a device's DMA path (GPU,
 * codecs, camera, ...). Out of reset it blocks all traffic until its Memory
 * Protection Table (MPT) is programmed. On production Android this is done by
 * the pKVM hypervisor at EL2; here we program the same registers from EL1.
 *
 * The v9 programming order matters: a context id must be allocated to a VID
 * (CONTEXT_CFG_VALID_VID) before any L1ENTRY* register for that VID may be
 * written - otherwise the write is rejected on the bus and raises an SError.
 * The unit is then enabled per-VID via CTRL_PROT_EN_PER_VID_SET (CTRL0 stays
 * 0 on v9).
 *
 * For bring-up this installs a fully-permissive MPT: every 1GB granule is
 * marked read/write for every context-backed VID. Covering the whole map at
 * the 1GB L1 granule means the S2MPU never walks an L2 table, so no
 * walk-attribute/SLC tuning is needed. A future extension can install a
 * tighter, per-buffer allow list.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#define S2MPU_CTRL0				0x0
#define S2MPU_V9_CFG_MPTW_ATTRIBUTE		0x10
#define S2MPU_INTERRUPT_ENABLE_PER_VID_SET	0x20
#define S2MPU_V9_CTRL_PROT_EN_PER_VID_SET	0x50
#define S2MPU_V9_CTRL_PROT_EN_PER_VID_CLR	0x54
#define S2MPU_VERSION				0x60
#define S2MPU_V9_CTRL_ERR_RESP_T_PER_VID_SET	0x70
#define S2MPU_NUM_CONTEXT			0x100
#define S2MPU_NUM_CONTEXT_MASK			GENMASK(3, 0)
#define S2MPU_CONTEXT_CFG_VALID_VID		0x104
#define S2MPU_ALL_INVALIDATION			0x1000
#define S2MPU_ALL_INVALIDATION_GO		BIT(0)
#define S2MPU_L1ENTRY_ATTR(vid, gb)		(0x4004 + ((vid) * 0x200) + ((gb) * 0x8))

#define S2MPU_NR_VIDS				8
#define S2MPU_NR_GB_GRANULES			64
#define S2MPU_ALL_VIDS_BITMAP			GENMASK(S2MPU_NR_VIDS - 1, 0)

/* L1 attribute: 1GB granule (L2TABLE disabled), MPT_PROT in bits [2:1]. */
#define S2MPU_MPT_PROT_RW			3
#define S2MPU_L1ENTRY_ATTR_1G_RW		FIELD_PREP(GENMASK(2, 1), S2MPU_MPT_PROT_RW)

/* CONTEXT_CFG_VALID_VID: 4 bits per context - [vid in low 3, valid in bit 3]. */
#define S2MPU_CTX_CFG_VALID(ctx)		BIT((4 * (ctx)) + 3)
#define S2MPU_CTX_CFG_VID(ctx, vid)		(((u32)(vid) & 0x7) << (4 * (ctx)))

struct exynos_s2mpu {
	void __iomem *base;
	struct notifier_block genpd_nb;
	unsigned int num_ctx;
	bool has_pd;		/* follows a power domain, see genpd_notify() */
	bool pd_on;		/* that domain is powered, as genpd last told us */
};

static void exynos_s2mpu_install(struct exynos_s2mpu *s2mpu)
{
	void __iomem *base = s2mpu->base;
	u8 ctx_vid[S2MPU_NR_VIDS] = { };
	unsigned int num_ctx = s2mpu->num_ctx;
	unsigned int ctx, gb;
	unsigned int vid_bmap;
	u32 ctx_cfg = 0;

	/*
	 * Allocate a context id to each VID (in order), building the
	 * CONTEXT_CFG_VALID_VID value. This MUST be written before any L1ENTRY
	 * register for the corresponding VID, or the L1 write bus-errors.
	 */
	vid_bmap = S2MPU_ALL_VIDS_BITMAP;
	for (ctx = 0; ctx < num_ctx && vid_bmap; ctx++) {
		unsigned int vid = __ffs(vid_bmap);

		vid_bmap &= ~BIT(vid);
		ctx_vid[ctx] = vid;
		ctx_cfg |= S2MPU_CTX_CFG_VID(ctx, vid) | S2MPU_CTX_CFG_VALID(ctx);
	}
	writel_relaxed(ctx_cfg, base + S2MPU_CONTEXT_CFG_VALID_VID);

	/* Grant RW to the whole address map at the 1GB granule for each VID. */
	for (ctx = 0; ctx < num_ctx; ctx++)
		for (gb = 0; gb < S2MPU_NR_GB_GRANULES; gb++)
			writel_relaxed(S2MPU_L1ENTRY_ATTR_1G_RW,
				       base + S2MPU_L1ENTRY_ATTR(ctx_vid[ctx], gb));

	/*
	 * Make the unit fully transparent, mirroring the vendor pKVM EL1 resume
	 * path (which CLEARs per-VID enforcement and leaves CTRL0=0 before the
	 * hypervisor installs its own MPT). Leaving per-VID protection ENABLED,
	 * even with an all-permissive MPT, can make a v9 unit silently drop a
	 * transaction whose context is not the one it expects - without latching
	 * a fault - which looks exactly like our GPU_BUS_FAULT + FAULT_STATUS=0.
	 * Disabling enforcement outright avoids that class of failure.
	 */
	writel_relaxed(0, base + S2MPU_INTERRUPT_ENABLE_PER_VID_SET);
	writel_relaxed(S2MPU_ALL_VIDS_BITMAP,
		       base + S2MPU_V9_CTRL_PROT_EN_PER_VID_CLR);
	writel_relaxed(0, base + S2MPU_CTRL0);

	/* Flush the MPT cache and make all of the above visible. */
	writel_relaxed(S2MPU_ALL_INVALIDATION_GO, base + S2MPU_ALL_INVALIDATION);

	/* The unit must be open before the masters it guards are released. */
	wmb();
}

/*
 * The MPT lives in the DPU power domain and is lost every time it gates. genpd
 * fires GENPD_NOTIFY_ON from genpd_power_on(), which genpd_runtime_resume()
 * calls before resuming any device in the domain -- so the firewall is open
 * again before the DPP, DECON or DMA controller can issue a transaction. genpd
 * does not order peer devices, so a runtime_resume callback on this device
 * would not be enough.
 */
static int exynos_s2mpu_genpd_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct exynos_s2mpu *s2mpu = container_of(nb, struct exynos_s2mpu,
						  genpd_nb);

	switch (action) {
	case GENPD_NOTIFY_ON:
		exynos_s2mpu_install(s2mpu);
		WRITE_ONCE(s2mpu->pd_on, true);
		break;
	case GENPD_NOTIFY_PRE_OFF:
		WRITE_ONCE(s2mpu->pd_on, false);
		break;
	}

	return NOTIFY_OK;
}

static int exynos_s2mpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_s2mpu *s2mpu;
	u32 version;
	int ret;

	s2mpu = devm_kzalloc(dev, sizeof(*s2mpu), GFP_KERNEL);
	if (!s2mpu)
		return -ENOMEM;

	s2mpu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s2mpu->base))
		return PTR_ERR(s2mpu->base);

	version = readl_relaxed(s2mpu->base + S2MPU_VERSION);
	s2mpu->num_ctx = readl_relaxed(s2mpu->base + S2MPU_NUM_CONTEXT) &
			 S2MPU_NUM_CONTEXT_MASK;
	if (!s2mpu->num_ctx) {
		dev_warn(dev, "no MPT contexts (version %#x); leaving as-is\n",
			 version);
		return 0;
	}

	platform_set_drvdata(pdev, s2mpu);
	exynos_s2mpu_install(s2mpu);

	/*
	 * An always-on unit has no domain to watch, and dev_pm_genpd_add_notifier()
	 * says -ENODEV for it.  That is not a failure: the permissive mapping is
	 * already installed above, there is no power-down to lose it to, and
	 * nothing needs re-installing until system sleep -- which resume_early
	 * below covers.  Treating it as fatal left the unit open but the device
	 * unbound, so anything naming it in access-controllers waited forever for
	 * a supplier that would never be ready.
	 */
	s2mpu->genpd_nb.notifier_call = exynos_s2mpu_genpd_notify;
	ret = dev_pm_genpd_add_notifier(dev, &s2mpu->genpd_nb);
	if (ret == -ENODEV) {
		dev_info(dev, "v9 allow-all installed, always-on (version %#x, %u contexts)\n",
			 version, s2mpu->num_ctx);
		return 0;
	}
	if (ret)
		return dev_err_probe(dev, ret, "cannot watch the power domain\n");

	/* Probe runs with the domain powered: the install above just used it. */
	s2mpu->has_pd = true;
	s2mpu->pd_on = true;

	/*
	 * Nothing here ever takes a reference: the unit has no clients of its
	 * own, and the masters it guards keep the domain up while they run.
	 * Enabling runtime PM is what lets the domain gate at all -- genpd
	 * counts a device with runtime PM disabled as not-suspended, so leaving
	 * it off vetoed every power-off for the whole domain.
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dev_info(dev, "v9 allow-all installed (version %#x, %u contexts)\n",
		 version, s2mpu->num_ctx);

	return 0;
}

/*
 * Firmware resets these units to blocking across system sleep, and the genpd
 * notifier above cannot cover the always-on ones: their domain never gates, so
 * nothing fires.  Reinstall on resume_early, before any consumer's resume
 * callback can issue a transaction -- consumers that name us in
 * access-controllers are ordered after us, which is what that link is for here.
 */
static int __maybe_unused exynos_s2mpu_resume_early(struct device *dev)
{
	struct exynos_s2mpu *s2mpu = dev_get_drvdata(dev);

	if (!s2mpu)
		return 0;

	/*
	 * A unit whose domain is off cannot be touched -- the access would be
	 * an SError -- and needs nothing now: it is reinstalled from
	 * GENPD_NOTIFY_ON whenever the domain powers back up.  One whose
	 * domain stayed on across the sleep lost its state all the same, as
	 * firmware powers the whole SoC down, and genpd sends it no notifier,
	 * so it is reinstalled here like the always-on units.
	 */
	if (s2mpu->has_pd && !READ_ONCE(s2mpu->pd_on))
		return 0;

	exynos_s2mpu_install(s2mpu);
	return 0;
}

static const struct dev_pm_ops exynos_s2mpu_pm_ops = {
	.resume_early = exynos_s2mpu_resume_early,
	.restore_early = exynos_s2mpu_resume_early,
};

static const struct of_device_id exynos_s2mpu_of_match[] = {
	{ .compatible = "google,s2mpu-v9" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos_s2mpu_of_match);

static struct platform_driver exynos_s2mpu_driver = {
	.probe	= exynos_s2mpu_probe,
	.driver	= {
		.name		= "exynos-s2mpu",
		.of_match_table	= exynos_s2mpu_of_match,
		.pm		= pm_sleep_ptr(&exynos_s2mpu_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(exynos_s2mpu_driver);

MODULE_DESCRIPTION("Exynos/Google S2MPU v9 permissive driver");
MODULE_LICENSE("GPL");
