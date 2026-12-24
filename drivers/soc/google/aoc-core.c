// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google always-on compute (AOC) coprocessor
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The AOC runs the audio, the sensors and Bluetooth. The GSA authenticates its
 * firmware. After that, the firmware provides services with rings or queues in
 * shared memory.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/mfd/syscon.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/random.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/kstrtox.h>

#include <linux/soc/google/aoc.h>
#include <linux/soc/samsung/exynos-gsa.h>
#include <linux/math64.h>
#include <linux/timekeeping.h>
#include <linux/regulator/consumer.h>
#include <asm/arch_timer.h>
#include <clocksource/arm_arch_timer.h>

#include "aoc-boot.h"

#define AOC_FIRMWARE_NAME	"google/zumapro/aoc.bin"

/* A signed AOC image begins with a fixed-size authentication header (the cert
 * the GSA verifies); the body that the certificate signs follows it.
 */
#define AOC_AUTH_HEADER_SIZE	4096

/* The running AOC firmware stamps this into its DRAM control block. */
#define AOC_MAGIC		0xa0c00a0cU

/* The size in the header of the image is the offset of the control block */
#define AOC_SUPERBIN_IMAGE_SIZE	0x0c

/* Boot parameters, which the firmware replaces with its control block */
#define AOC_PARAMETER_MAGIC		0x0a0cda7a
#define kAOCBoardID			0x1001
#define kAOCBoardRevision		0x1002
#define kAOCSRAMRepaired		0x1003
#define kAOCCarveoutAddress		0x1005
#define kAOCCarveoutSize		0x1006
#define kAOCSensorDirectHeapAddress	0x1007
#define kAOCSensorDirectHeapSize	0x1008
#define kAOCForceVNOM			0x1009
#define kAOCDisableMM			0x100a
#define kAOCEnableUART			0x100b
#define kAOCPlaybackHeapAddress		0x100c
#define kAOCPlaybackHeapSize		0x100d
#define kAOCCaptureHeapAddress		0x100e
#define kAOCCaptureHeapSize		0x100f
#define kAOCForceSpeakerUltrasonic	0x1010
#define kAOCRandSeed			0x1011
#define kAOCChipRevision		0x1012
#define kAOCChipType			0x1013
#define kAOCGnssType			0x1014
#define kAOCVolteReleaseMif		0x1015
#define kAOCChipProductId		0x1016
#define kAOCWifiChip			0x1017

/* The AOC's own view of the carveout base (its DRAM window). */
#define AOC_DRAM_BASE			0x98000000
#define AOC_SENSOR_HEAP_SIZE		SZ_4M
#define AOC_PLAYBACK_HEAP_SIZE		SZ_16K
#define AOC_CAPTURE_HEAP_SIZE		SZ_64K

/*
 * Requests power for the core, which it needs before it starts. The status is
 * at 0x40.
 */
#define AOC_REQ_ACK_OFFSET		0x40

/*
 * The SSMT sets the partition of each DMA stream. All of them have to be in
 * bypass.
 */
#define SSMT_BYPASS_VALUE		0x80000000
#define SSMT_NS_READ_PID(n)		(0x4000 + 4 * (n))
#define SSMT_NS_WRITE_PID(n)		(0x4200 + 4 * (n))

/* SoC chip-id (OTP) block - zumapro uses the zuma layout (product_ver 1). */
#define CHIPID_PRODUCT_ID_MASK		0xfffff000
#define CHIPID_TYPE_MASK		0x000000ff
#define CHIPID_MAIN_REV_MASK		0x0000000f
#define CHIPID_SUB_REV_REG		0x10
#define CHIPID_SUB_REV_SHIFT		16

/*
 * The SysMMU table is in the image config of the signed header. An entry has
 * the virtual page in bits 0-19, the physical one in 20-43, and the number of
 * 4K pages in 44-63.
 */
#define AOC_HDR_GENERATION_OFF		1028
#define AOC_IMG_CONFIG_V1_OFF		1376
#define AOC_IMG_CONFIG_V2_OFF		1408
#define AOC_IMG_CFG_IOMMU_OFF		20
#define AOC_IMG_CFG_IOMMU_SIZE		22
#define AOC_IOMMU_VA(v)			((((u64)(v) >> 0)  & 0xfffff)  << 12)
#define AOC_IOMMU_PA(v)			((((u64)(v) >> 20) & 0xffffff) << 12)
#define AOC_IOMMU_SZ(v)			((((u64)(v) >> 44) & 0xfffff)  << 12)

struct aoc_data {
	struct device *dev;
	/* the GSA that authenticates our image */
	struct device *gsa;
	phys_addr_t carveout_base;
	size_t carveout_size;
	void *carveout;			/* mapped for staging the body */
	/* control block offset within the carveout */
	u32 ipc_offset;
	u32 board_id;
	u32 board_rev;
	u32 chip_product_id;
	u32 chip_type;
	u32 chip_rev;
	u32 wifi_chip;
	struct iommu_domain *domain;	/* the AOC's SysMMU translation */

	/* Runtime IPC, valid once the AOC has published its control block. */
	/* control block = ipc base = carveout + ipc_offset */
	void *ipc;
	u32 n_services;
	u32 service_size;
	u32 services_offset;
	struct aoc_service *svc_tbl;	/* one wrapper per published service */
	void __iomem *mbox[3];		/* the three AOC2AP mailbox blocks */
	void __iomem *req;		/* AOC power-on request block */
	/* AOC stream security management table */
	void __iomem *ssmt;
	struct aoc_mbox_irq {
		struct aoc_data *aoc;
		int block;
	} mbox_irq[3];
	/* AOC->AP interrupts seen (diagnostic) */
	atomic_t mbox_irqs;
	/* serializes control-service requests */
	struct mutex control_lock;

	/*
	 * The core's own console, which is the only view of what it is doing.
	 */
	struct aoc_service *log_svc;
	struct delayed_work log_work;
	struct dentry *dbgfs;		/* service-table dump */

	/* How the core gets out of reset; NULL if no backend is built in. */
	const struct aoc_boot_backend *boot;
	void *boot_priv;
};

/* The firmware checks the chip id. It is not fatal if there is none. */
static void aoc_read_chipid(struct aoc_data *aoc)
{
	struct regmap *cid;
	u32 raw, sub;

	cid = syscon_regmap_lookup_by_phandle(aoc->dev->of_node,
					      "google,chipid");
	if (IS_ERR(cid)) {
		dev_warn(aoc->dev, "no chip-id syscon: %pe\n", cid);
		return;
	}
	if (regmap_read(cid, 0, &raw) ||
	    regmap_read(cid, CHIPID_SUB_REV_REG, &sub))
		return;

	aoc->chip_product_id = raw & CHIPID_PRODUCT_ID_MASK;
	aoc->chip_type = raw & CHIPID_TYPE_MASK;
	aoc->chip_rev = ((raw & CHIPID_MAIN_REV_MASK) << 4) |
			((sub >> CHIPID_SUB_REV_SHIFT) & 0xf);
	dev_info(aoc->dev, "chip id: product %#x type %#x rev %#x\n",
		 aoc->chip_product_id, aoc->chip_type, aoc->chip_rev);
}

/* Stamp every AOC DMA stream as "bypass" in the SSMT (mirrors the vendor). */
static void aoc_configure_ssmt(struct aoc_data *aoc)
{
	void __iomem *ssmt = aoc->ssmt;
	int sid;

	if (!ssmt)
		return;
	for (sid = 0; sid <= 32; sid++) {
		if (sid == 31)			/* the vendor skips stream 31 */
			continue;
		writel_relaxed(SSMT_BYPASS_VALUE, ssmt + SSMT_NS_READ_PID(sid));
		writel_relaxed(SSMT_BYPASS_VALUE,
			       ssmt + SSMT_NS_WRITE_PID(sid));
	}
}

/*
 * Ask the AOC power controller to keep the core powered, and wait for its ack.
 */
static int aoc_request_on(struct aoc_data *aoc)
{
	void __iomem *req = aoc->req;
	unsigned int i;
	u32 ack = 0;

	if (!req)
		return -ENODEV;

	writel(1, req);
	for (i = 0; i < 20; i++) {	/* up to ~2s, like the vendor */
		ack = readl(req + AOC_REQ_ACK_OFFSET);
		if (ack)
			break;
		msleep(100);
	}
	dev_info(aoc->dev, "aoc_req asserted, ack=%u\n", ack);
	return 0;
}

/* Write the boot parameter block the AOC reads at ipc_offset. */
static void aoc_write_params(struct aoc_data *aoc)
{
	__le32 *p = (__le32 *)((u8 *)aoc->carveout + aoc->ipc_offset);
	/* Heaps are carved from the end of the carveout, in the AOC's view. */
	u32 sensor_heap =
		AOC_DRAM_BASE + aoc->carveout_size - AOC_SENSOR_HEAP_SIZE;
	u32 playback_heap = sensor_heap - AOC_PLAYBACK_HEAP_SIZE;
	u32 capture_heap = playback_heap - AOC_CAPTURE_HEAP_SIZE;
	const struct { u32 key, val;
	} tbl[] = {
		{ kAOCBoardID, aoc->board_id },
		{ kAOCBoardRevision, aoc->board_rev },
		{ kAOCSRAMRepaired, 0 },
		{ kAOCCarveoutAddress, lower_32_bits(aoc->carveout_base) },
		{ kAOCCarveoutSize, aoc->carveout_size },
		{ kAOCSensorDirectHeapAddress, sensor_heap },
		{ kAOCSensorDirectHeapSize, AOC_SENSOR_HEAP_SIZE },
		{ kAOCPlaybackHeapAddress, playback_heap },
		{ kAOCPlaybackHeapSize, AOC_PLAYBACK_HEAP_SIZE },
		{ kAOCCaptureHeapAddress, capture_heap },
		{ kAOCCaptureHeapSize, AOC_CAPTURE_HEAP_SIZE },
		{ kAOCForceVNOM, 0 },
		{ kAOCDisableMM, 0 },
		{ kAOCEnableUART, 0 },
		{ kAOCForceSpeakerUltrasonic, 0 },
		{ kAOCRandSeed, get_random_u32() },
		{ kAOCChipRevision, aoc->chip_rev },
		{ kAOCChipType, aoc->chip_type },
		{ kAOCGnssType, 0 },
		{ kAOCVolteReleaseMif, 0 },
		{ kAOCChipProductId, aoc->chip_product_id },
		{ kAOCWifiChip, aoc->wifi_chip },
	};
	unsigned int i, w = 0, n = ARRAY_SIZE(tbl);

	/* The AOC is not coherent */
	WRITE_ONCE(p[w++], cpu_to_le32(AOC_PARAMETER_MAGIC));
	WRITE_ONCE(p[w++], cpu_to_le32(n));
	/* header + n * (key,len,val) */
	WRITE_ONCE(p[w++], cpu_to_le32(12 + n * 12));
	for (i = 0; i < n; i++) {
		WRITE_ONCE(p[w++], cpu_to_le32(tbl[i].key));
		WRITE_ONCE(p[w++], cpu_to_le32(sizeof(u32)));
		WRITE_ONCE(p[w++], cpu_to_le32(tbl[i].val));
	}
	/* land before the core starts */
	wmb();
}

/*
 * The firmware runs at fixed virtual addresses, so its mappings have to exist
 * before the core starts
 */
static int aoc_setup_iommu(struct aoc_data *aoc, const struct firmware *fw)
{
	struct device *dev = aoc->dev;
	struct iommu_domain *domain;
	const __le64 *ent;
	unsigned int i, n;
	u16 ioff, isize;
	size_t cfg;
	u32 gen;
	int ret;

	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV,
				     "no SysMMU bound (check DT iommus=)\n");

	gen = le32_to_cpu(*(const __le32 *)(fw->data + AOC_HDR_GENERATION_OFF));
	cfg = (gen == 2) ? AOC_IMG_CONFIG_V2_OFF : AOC_IMG_CONFIG_V1_OFF;
	ioff = le16_to_cpu(*(const __le16 *)(fw->data + cfg +
					     AOC_IMG_CFG_IOMMU_OFF));
	isize = le16_to_cpu(*(const __le16 *)(fw->data + cfg +
					      AOC_IMG_CFG_IOMMU_SIZE));
	if (!isize || isize % sizeof(u64) ||
	    cfg + ioff + isize > AOC_AUTH_HEADER_SIZE) {
		dev_err(dev, "bad iommu table (off %#x size %#x)\n", ioff,
			isize);
		return -EINVAL;
	}
	ent = (const __le64 *)(fw->data + cfg + ioff);
	n = isize / sizeof(u64);

	domain = iommu_paging_domain_alloc(dev);
	if (IS_ERR(domain))
		return dev_err_probe(dev, PTR_ERR(domain),
				     "cannot allocate a paging domain\n");

	ret = iommu_attach_device(domain, dev);
	if (ret) {
		dev_err(dev, "cannot attach the SysMMU: %d\n", ret);
		goto err_free;
	}

	for (i = 0; i < n; i++) {
		u64 v = le64_to_cpu(ent[i]);
		u64 va = AOC_IOMMU_VA(v), pa = AOC_IOMMU_PA(v),
		    sz = AOC_IOMMU_SZ(v);

		ret = iommu_map(domain, va, pa, sz, IOMMU_READ | IOMMU_WRITE,
				GFP_KERNEL);
		if (ret) {
			dev_err(dev,
				"iommu_map %#llx->%#llx (%#llx) failed: %d\n",
				va, pa, sz, ret);
			goto err_detach;
		}
		dev_dbg(dev, "iommu: VA %#llx -> PA %#llx size %#llx\n",
			va, pa, sz);
	}

	aoc->domain = domain;
	return 0;

err_detach:
	iommu_detach_device(domain, dev);
err_free:
	iommu_domain_free(domain);
	return ret;
}

/* Stage the image and have the GSA authenticate it. */
static int aoc_load_image(struct aoc_data *aoc, const struct firmware *fw)
{
	struct device *dev = aoc->dev;
	dma_addr_t hdr_da;
	size_t body_size;
	void *hdr;
	int ret;

	if (fw->size <= AOC_AUTH_HEADER_SIZE) {
		dev_err(dev, "firmware too small (%zu bytes)\n", fw->size);
		return -EINVAL;
	}
	body_size = fw->size - AOC_AUTH_HEADER_SIZE;
	if (body_size > aoc->carveout_size) {
		dev_err(dev, "body (%zu) exceeds carveout (%zu)\n",
			body_size, aoc->carveout_size);
		return -EFBIG;
	}

	aoc->ipc_offset = le32_to_cpu(*(const __le32 *)(fw->data +
			  AOC_AUTH_HEADER_SIZE + AOC_SUPERBIN_IMAGE_SIZE));

	/* The GSA reads the header by DMA, so allocate it for that device */
	hdr = dma_alloc_coherent(aoc->gsa, AOC_AUTH_HEADER_SIZE, &hdr_da,
				 GFP_KERNEL);
	if (!hdr)
		return -ENOMEM;
	memcpy(hdr, fw->data, AOC_AUTH_HEADER_SIZE);

	/* The body, staged into the carveout for the GSA to verify + unlock. */
	memcpy(aoc->carveout, fw->data + AOC_AUTH_HEADER_SIZE, body_size);
	/* flush the write-combined body to DRAM before the GSA reads it */
	wmb();

	ret = gsa_load_aoc_fw_image(aoc->gsa, hdr_da, aoc->carveout_base);
	if (ret)
		dev_err(dev, "GSA rejected the AOC image: %d\n", ret);
	else
		dev_info(dev,
			 "AOC firmware authenticated and loaded by the GSA\n");

	dma_free_coherent(aoc->gsa, AOC_AUTH_HEADER_SIZE, hdr, hdr_da);
	return ret;
}

/* struct aoc_control_block field offsets. */
#define AOC_CB_STATUS		0x0c
#define AOC_CB_SERVICES		0x18
#define AOC_CB_SERVICE_SIZE	0x1c
#define AOC_CB_SERVICES_OFFSET	0x20
#define AOC_CB_FW_VERSION_NAME	0x24
#define AOC_CB_HW_VERSION_NAME	0x54
#define AOC_VERSION_LEN		48
#define AOC_CB_SYSTEM_CLOCK_OFFSET 0x84
/* struct aoc_ipc_service_header: name[32], then flags and two ring regions. */
#define AOC_SERVICE_NAME_LEN	32

static u32 cb_rd(const void *cb, size_t off)
{
	return le32_to_cpu(*(const __le32 *)((const u8 *)cb + off));
}

/* Dump the running AOC's IPC control block and its service table. */
static void aoc_dump_control_block(struct aoc_data *aoc, const void *cb)
{
	u32 status   = cb_rd(cb, AOC_CB_STATUS);
	u32 services = cb_rd(cb, AOC_CB_SERVICES);
	u32 sz       = cb_rd(cb, AOC_CB_SERVICE_SIZE);
	u32 soff     = cb_rd(cb, AOC_CB_SERVICES_OFFSET);
	char fw[AOC_VERSION_LEN + 1], hw[AOC_VERSION_LEN + 1];
	unsigned int i;

	memcpy(fw, (const u8 *)cb + AOC_CB_FW_VERSION_NAME, AOC_VERSION_LEN);
	fw[AOC_VERSION_LEN] = '\0';
	memcpy(hw, (const u8 *)cb + AOC_CB_HW_VERSION_NAME, AOC_VERSION_LEN);
	hw[AOC_VERSION_LEN] = '\0';

	dev_info(aoc->dev,
		 "fw '%s' hw '%s' status %#x, %u services (size %u, off %#x)\n",
		 fw, hw, status, services, sz, soff);

	if (services > 256) {
		dev_warn(aoc->dev,
			 "implausible service count; skipping table\n");
		return;
	}
	for (i = 0; i < services; i++) {
		const void *svc = (const u8 *)cb + soff + (size_t)i * sz;
		char name[AOC_SERVICE_NAME_LEN + 1];

		memcpy(name, svc, AOC_SERVICE_NAME_LEN);
		name[AOC_SERVICE_NAME_LEN] = '\0';
		dev_dbg(aoc->dev, "  service[%u] = '%s'\n", i, name);
	}
}

static int aoc_boot_attach(struct aoc_data *aoc)
{
	void *priv;

	if (IS_ENABLED(CONFIG_GOOGLE_AOC_TRUSTY))
		aoc->boot = &aoc_boot_trusty;

	if (!aoc->boot) {
		dev_warn(aoc->dev,
			 "no boot backend; firmware will be staged but the core cannot be started\n");
		return 0;
	}

	priv = aoc->boot->attach(aoc->dev);
	if (IS_ERR(priv))
		return dev_err_probe(aoc->dev, PTR_ERR(priv),
				     "%s boot backend: attach failed\n",
				     aoc->boot->name);
	aoc->boot_priv = priv;
	return 0;
}

static void aoc_boot_detach(struct aoc_data *aoc)
{
	if (aoc->boot && aoc->boot_priv && aoc->boot->detach)
		aoc->boot->detach(aoc->boot_priv);
}

static int aoc_boot_get_state(struct aoc_data *aoc)
{
	if (!aoc->boot)
		return -ENODEV;
	return aoc->boot->get_state(aoc->boot_priv);
}

static int aoc_boot_start(struct aoc_data *aoc)
{
	if (!aoc->boot)
		return -ENODEV;
	return aoc->boot->start(aoc->boot_priv);
}

/* Poll the AOC state + control block over a few seconds; log the trajectory. */
static bool aoc_check_alive(struct aoc_data *aoc)
{
	static const unsigned int delays_ms[] = { 100, 400, 500, 1000, 1000 };
	const void *cb = (const u8 *)aoc->carveout + aoc->ipc_offset;
	unsigned int elapsed = 0;
	unsigned int i;
	u32 magic = 0;
	int state;

	if (aoc->ipc_offset + 0x100 > aoc->carveout_size) {
		dev_warn(aoc->dev, "ipc_offset %#x out of range\n",
			 aoc->ipc_offset);
		return false;
	}

	for (i = 0; i < ARRAY_SIZE(delays_ms); i++) {
		msleep(delays_ms[i]);
		elapsed += delays_ms[i];

		state = aoc_boot_get_state(aoc);
		magic = cb_rd(cb, 0);
		dev_dbg(aoc->dev,
			"+%ums: AOC state %d, control-block magic %#x\n",
			elapsed, state, magic);
		if (magic == AOC_MAGIC)
			break;
	}

	if (magic != AOC_MAGIC) {
		/*
		 * The firmware can leave a crash signature in the control block
		 */
		const __le32 *w = cb;

		dev_info(aoc->dev,
			 "AOC did not publish (magic %#x); cb dump: %#x %#x %#x %#x %#x %#x %#x %#x\n",
			 magic, le32_to_cpu(w[0]), le32_to_cpu(w[1]),
			 le32_to_cpu(w[2]), le32_to_cpu(w[3]),
			 le32_to_cpu(w[4]), le32_to_cpu(w[5]),
			 le32_to_cpu(w[6]), le32_to_cpu(w[7]));
		return false;
	}

	dev_info(aoc->dev, "AOC alive: control block at carveout+%#x\n",
		 aoc->ipc_offset);
	aoc_dump_control_block(aoc, cb);
	return true;
}

#define AOC_UP			0	/* FW -> AP (AP reads) */
#define AOC_DOWN		1	/* AP -> FW (AP writes) */

/* struct aoc_ipc_service_header: name[32], flags, then two regions. */
#define SVC_FLAGS		0x20
#define SVC_REGIONS		0x24
/* sizeof(struct aoc_ipc_memory_region) */
#define REG_STRIDE		28
/* region field offsets */
/* ring base, relative to the ipc base */
#define REG_OFFSET		0x00
/* ring size, or queue slot size, in bytes */
#define REG_SIZE		0x04
#define REG_SLOTS		0x08	/* number of queue slots */
/* bytes/slots written (by the region's writer) */
#define REG_TX			0x0c
/* bytes/slots read (by the region's reader) */
#define REG_RX			0x10
#define REG_WP			0x14	/* write offset into the ring */
#define REG_RP			0x18	/* read offset into the ring */

#define SVC_TYPE_MASK		0x00070000
#define SVC_TYPE_SHIFT		16
#define SVC_TYPE_QUEUE		0
#define SVC_TYPE_RING		1
#define SVC_IRQ_MASK		0x00f80000
#define SVC_IRQ_SHIFT		19

/* struct aoc_ipc_message_header (queues) */
#define AOC_MSG_HDR_SIZE	8

/* There are three mailboxes with 16 channels each */
#define AOC_MBOX_BLOCKS		3
#define AOC_MBOX_CH_PER_BLOCK	16
#define MB_INTGR0		0x0020	/* AP -> AOC: generate interrupt */
#define MB_INTCR1		0x0044	/* AOC -> AP: clear interrupt */
#define MB_INTMR1		0x0048	/* AOC -> AP: interrupt mask */
#define MB_INTSR1		0x004c	/* AOC -> AP: interrupt status */

/* Command for the version of the firmware */
#define AOC_DATA_TYPE_CMD	0
#define CMD_SYS_VERSION_GET_ID	6
#define AOC_VERSION_STR_MAX	64
struct aoc_container_hdr {
	u8 type;
	u8 cntr;
	__le16 len;
} __packed;
struct aoc_cmd_hdr {
	struct aoc_container_hdr parent;
	__le16 id;
	__le16 reply;
} __packed;
struct cmd_sys_version_get {
	struct aoc_cmd_hdr hdr;
	__le32 core;
	char version[AOC_VERSION_STR_MAX];
	char link_time[AOC_VERSION_STR_MAX];
} __packed;

/* The carveout is write-combining; keep these accesses uncached and ordered. */
static u16 ipc_r16(const void *p)
{
	return le16_to_cpu(READ_ONCE(*(const __le16 *)p));
}

static void ipc_w16(void *p, u16 v)
{
	WRITE_ONCE(*(__le16 *)p, cpu_to_le16(v));
}

static u32 ipc_r32(const void *p)
{
	return le32_to_cpu(READ_ONCE(*(const __le32 *)p));
}

static void ipc_w32(void *p, u32 v)
{
	WRITE_ONCE(*(__le32 *)p, cpu_to_le32(v));
}

static void *svc_region(void *svc, int dir)
{
	return (u8 *)svc + SVC_REGIONS + dir * REG_STRIDE;
}

static u32 svc_flags(void *svc)
{
	return ipc_r32((u8 *)svc + SVC_FLAGS);
}

static int svc_type(void *svc)
{
	return (svc_flags(svc) & SVC_TYPE_MASK) >> SVC_TYPE_SHIFT;
}

static u32 svc_mbox(void *svc)
{
	return (svc_flags(svc) & SVC_IRQ_MASK) >> SVC_IRQ_SHIFT;
}

/* A service of the firmware. The table is created when the firmware runs. */
struct aoc_service {
	void *hdr;			/* service header in the carveout */
	struct aoc_data *aoc;
	u32 mbox;			/* doorbell channel (0..47) */
	void (*handler)(struct aoc_service *svc, void *priv);
	void *priv;
};

/* Look a service up by name in the published table. */
static struct aoc_service *aoc_service_lookup(struct aoc_data *aoc,
					      const char *name)
{
	unsigned int i;

	if (!aoc->svc_tbl)
		return NULL;
	for (i = 0; i < aoc->n_services; i++) {
		char nm[AOC_SERVICE_NAME_LEN + 1];

		memcpy(nm, aoc->svc_tbl[i].hdr, AOC_SERVICE_NAME_LEN);
		nm[AOC_SERVICE_NAME_LEN] = '\0';
		if (!strcmp(nm, name))
			return &aoc->svc_tbl[i];
	}
	return NULL;
}

/* Ring the AOC's doorbell for the given 0..47 channel. */
static void aoc_signal(struct aoc_data *aoc, u32 channel)
{
	u32 blk = channel / AOC_MBOX_CH_PER_BLOCK;
	u32 bit = channel % AOC_MBOX_CH_PER_BLOCK;

	if (blk >= AOC_MBOX_BLOCKS || !aoc->mbox[blk])
		return;
	/* IPC writes must land before the doorbell */
	wmb();
	writel(1U << bit, aoc->mbox[blk] + MB_INTGR0);
}

/* Is there a message for the AP to read on this service? */
static bool aoc_service_readable(void *svc)
{
	void *r = svc_region(svc, AOC_UP);

	return ipc_r32((u8 *)r + REG_TX) != ipc_r32((u8 *)r + REG_RX);
}

/* Write one queued message (AP -> AOC).  Returns 0 or a negative errno. */
static int aoc_queue_write(struct aoc_data *aoc, void *svc,
			   const void *buf, size_t len)
{
	void *r = svc_region(svc, AOC_DOWN);
	u32 tx = ipc_r32((u8 *)r + REG_TX);
	u32 rx = ipc_r32((u8 *)r + REG_RX);
	u32 wp = ipc_r32((u8 *)r + REG_WP);
	u32 slots;
	u32 size;
	u8 *dst;
	u32 off;

	slots = ipc_r32((u8 *)r + REG_SLOTS);
	size = ipc_r32((u8 *)r + REG_SIZE);
	if (!slots || len + AOC_MSG_HDR_SIZE > size)
		return -EMSGSIZE;
	if ((tx - rx) >= slots)			/* queue full */
		return -EAGAIN;

	off = ipc_r32((u8 *)r + REG_OFFSET) + size * (tx % slots);
	dst = (u8 *)aoc->ipc + off;
	/* message header: length + reserved */
	ipc_w16(dst, len);
	ipc_w16(dst + 2, 0);
	ipc_w16(dst + 4, 0);
	ipc_w16(dst + 6, 0);
	memcpy(dst + AOC_MSG_HDR_SIZE, buf, len);
	/* data before the advanced index */
	wmb();
	ipc_w32((u8 *)r + REG_TX, tx + 1);
	ipc_w32((u8 *)r + REG_WP, (wp + 1) % size);
	return 0;
}

/*
 * Read one queued message (AOC -> AP).  Returns the length or a negative errno.
 */
static int aoc_queue_read(struct aoc_data *aoc, void *svc, void *buf,
			  size_t max)
{
	void *r = svc_region(svc, AOC_UP);
	const u8 *src;
	u32 slots;
	u32 size;
	u32 off;
	u16 len;
	u32 tx;
	u32 rx;
	u32 rp;

	slots = ipc_r32((u8 *)r + REG_SLOTS);
	size = ipc_r32((u8 *)r + REG_SIZE);
	tx = ipc_r32((u8 *)r + REG_TX);
	rx = ipc_r32((u8 *)r + REG_RX);
	rp = ipc_r32((u8 *)r + REG_RP);
	if (!slots || tx == rx)
		return -ENODATA;

	off = ipc_r32((u8 *)r + REG_OFFSET) + size * (rx % slots);
	src = (const u8 *)aoc->ipc + off;
	len = ipc_r16(src);
	if (len > max || len + AOC_MSG_HDR_SIZE > size)
		return -EMSGSIZE;

	rmb();					/* index seen before the data */
	memcpy(buf, src + AOC_MSG_HDR_SIZE, len);
	ipc_w32((u8 *)r + REG_RX, rx + 1);
	ipc_w32((u8 *)r + REG_RP, (rp + 1) % size);
	return len;
}

/*
 * Drain bytes from a ring (AOC -> AP).  Returns the count or a negative errno.
 */
static int aoc_ring_read(struct aoc_data *aoc, void *svc, void *buf, size_t max)
{
	void *r = svc_region(svc, AOC_UP);
	u32 avail, to_read;
	const u8 *ring;
	u32 size;
	u32 tx;
	u32 rx;
	u32 wp;
	u32 rp;

	ring = (const u8 *)aoc->ipc + ipc_r32((u8 *)r + REG_OFFSET);
	size = ipc_r32((u8 *)r + REG_SIZE);
	tx = ipc_r32((u8 *)r + REG_TX);
	rx = ipc_r32((u8 *)r + REG_RX);
	wp = ipc_r32((u8 *)r + REG_WP);
	rp = ipc_r32((u8 *)r + REG_RP);
	if (!size)
		return -ENODATA;

	/*
	 * If the writer lapped us, drop the stale bytes and keep the last ring.
	 */
	if ((tx - rx) > size) {
		u32 adv = (tx - rx) - size;

		rx += adv;
		rp = (rp + adv) % size;
		ipc_w32((u8 *)r + REG_RX, rx);
		ipc_w32((u8 *)r + REG_RP, rp);
	}

	if (wp > rp)
		avail = wp - rp;
	else if (wp < rp)
		avail = wp + size - rp;
	else
		avail = (tx == rx) ? 0 : size;
	if (!avail)
		return -ENODATA;

	to_read = min_t(u32, avail, max);

	/* Order the index reads above against the ring copy below. */
	rmb();
	if (rp + to_read <= size) {
		memcpy(buf, ring + rp, to_read);
	} else {
		u32 part = size - rp;

		memcpy(buf, ring + rp, part);
		memcpy((u8 *)buf + part, ring, to_read - part);
	}
	ipc_w32((u8 *)r + REG_RX, rx + to_read);
	ipc_w32((u8 *)r + REG_RP, (rp + to_read) % size);
	return to_read;
}

/* Fill a ring (AP -> AOC).  Returns the count written or a negative errno. */
static int aoc_ring_write(struct aoc_data *aoc, void *svc,
			  const void *buf, size_t len)
{
	void *r = svc_region(svc, AOC_DOWN);
	u32 tx = ipc_r32((u8 *)r + REG_TX);
	u32 rx = ipc_r32((u8 *)r + REG_RX);
	u32 wp = ipc_r32((u8 *)r + REG_WP);
	const u8 *src = buf;
	u32 to_write;
	u8 *ring;
	u32 size;

	ring = (u8 *)aoc->ipc + ipc_r32((u8 *)r + REG_OFFSET);
	size = ipc_r32((u8 *)r + REG_SIZE);
	if (!size)
		return -ENODATA;
	/*
	 * The counters don't stop at the end of the ring, so their difference
	 * is the size of the unread data
	 */
	to_write = min((u32)len, size - (tx - rx));
	if (!to_write)
		return 0;			/* full: the reader is behind */
	if (wp + to_write <= size) {
		memcpy(ring + wp, src, to_write);
	} else {
		u32 part = size - wp;

		memcpy(ring + wp, src, part);
		memcpy(ring, src + part, to_write - part);
	}
	/* data before the advanced index */
	wmb();
	ipc_w32((u8 *)r + REG_TX, tx + to_write);
	ipc_w32((u8 *)r + REG_WP, (wp + to_write) % size);
	return to_write;
}


/*
 * The AOC uses the architected counter plus the offset in the control block,
 * and CLOCK_BOOTTIME runs with the same counter
 */
#define AOC_TS_SANITY_NS	(10ULL * NSEC_PER_SEC)

u64 aoc_ts_to_boottime_ns(struct device *dev, u64 aoc_ts)
{
	struct aoc_data *aoc = platform_get_drvdata(to_platform_device(dev));
	u64 now_cnt, now_boot, aoc_now_ns, delta_ns, offset;
	u32 rate;

	if (!aoc || !aoc->ipc)
		return 0;

	/* arch_timer_get_rate() is not exported to modules */
	rate = arch_timer_get_cntfrq();
	if (!rate)
		return 0;

	offset = (u64)cb_rd(aoc->ipc, AOC_CB_SYSTEM_CLOCK_OFFSET) |
		 ((u64)cb_rd(aoc->ipc, AOC_CB_SYSTEM_CLOCK_OFFSET + 4) << 32);

	now_cnt = arch_timer_read_counter();
	now_boot = ktime_get_boottime_ns();
	aoc_now_ns = mul_u64_u64_div_u64(now_cnt - offset, NSEC_PER_SEC, rate);

	if (aoc_ts <= aoc_now_ns) {
		delta_ns = aoc_now_ns - aoc_ts;
		/*
		 * Too far back to believe, or before boot: let the caller
		 * stamp.
		 */
		if (delta_ns > AOC_TS_SANITY_NS || delta_ns > now_boot)
			return 0;
		return now_boot - delta_ns;
	}

	/* Stamped just ahead of our read; the two clock reads race. */
	delta_ns = aoc_ts - aoc_now_ns;
	if (delta_ns > AOC_TS_SANITY_NS)
		return 0;

	return now_boot + delta_ns;
}
EXPORT_SYMBOL_GPL(aoc_ts_to_boottime_ns);

struct aoc_service *aoc_service_find(struct device *dev, const char *name)
{
	struct aoc_data *aoc = platform_get_drvdata(to_platform_device(dev));

	if (!aoc)
		return NULL;
	return aoc_service_lookup(aoc, name);
}
EXPORT_SYMBOL_GPL(aoc_service_find);

int aoc_service_read(struct aoc_service *svc, void *buf, size_t len)
{
	if (svc_type(svc->hdr) == SVC_TYPE_RING)
		return aoc_ring_read(svc->aoc, svc->hdr, buf, len);
	return aoc_queue_read(svc->aoc, svc->hdr, buf, len);
}
EXPORT_SYMBOL_GPL(aoc_service_read);

int aoc_service_write(struct aoc_service *svc, const void *buf, size_t len)
{
	int ret;

	if (svc_type(svc->hdr) == SVC_TYPE_RING) {
		ret = aoc_ring_write(svc->aoc, svc->hdr, buf, len);
	} else {
		ret = aoc_queue_write(svc->aoc, svc->hdr, buf, len);
		if (ret == 0)
			/* report the payload as accepted */
			ret = len;
	}
	if (ret >= 0)
		aoc_signal(svc->aoc, svc->mbox);
	return ret;
}
EXPORT_SYMBOL_GPL(aoc_service_write);

bool aoc_service_can_read(struct aoc_service *svc)
{
	return aoc_service_readable(svc->hdr);
}
EXPORT_SYMBOL_GPL(aoc_service_can_read);

bool aoc_service_can_write(struct aoc_service *svc)
{
	void *r = svc_region(svc->hdr, AOC_DOWN);

	if (svc_type(svc->hdr) == SVC_TYPE_RING)
		/* ring writes always make progress */
		return true;
	return ipc_r32((u8 *)r + REG_TX) - ipc_r32((u8 *)r + REG_RX) <
	       ipc_r32((u8 *)r + REG_SLOTS);
}
EXPORT_SYMBOL_GPL(aoc_service_can_write);

/* Position in the stream, for the pointer of a PCM device */
u32 aoc_service_progress(struct aoc_service *svc, bool playback)
{
	void *r = svc_region(svc->hdr, playback ? AOC_DOWN : AOC_UP);

	return ipc_r32((u8 *)r + (playback ? REG_RX : REG_TX));
}
EXPORT_SYMBOL_GPL(aoc_service_progress);

/* Size of the ring in bytes, or zero without one */
u32 aoc_service_ring_size(struct aoc_service *svc, bool playback)
{
	void *r = svc_region(svc->hdr, playback ? AOC_DOWN : AOC_UP);

	if (svc_type(svc->hdr) != SVC_TYPE_RING)
		return 0;
	return ipc_r32((u8 *)r + REG_SIZE);
}
EXPORT_SYMBOL_GPL(aoc_service_ring_size);

void aoc_service_set_handler(struct aoc_service *svc,
			     void (*handler)(struct aoc_service *svc,
					     void *priv),
			     void *priv)
{
	svc->priv = priv;
	/* priv visible before the handler */
	smp_wmb();
	WRITE_ONCE(svc->handler, handler);
}
EXPORT_SYMBOL_GPL(aoc_service_set_handler);

/* Call the handlers of the services that use the channel */
static irqreturn_t aoc_mbox_isr(int irq, void *dev_id)
{
	struct aoc_mbox_irq *mi = dev_id;
	struct aoc_data *aoc = mi->aoc;
	void __iomem *base;
	u32 status;

	base = aoc->mbox[mi->block];
	status = readl(base + MB_INTSR1);
	if (!status)
		return IRQ_NONE;

	writel(status, base + MB_INTCR1);	/* ack every asserted channel */
	atomic_inc(&aoc->mbox_irqs);
	/* see the AOC's writes after the ack */
	rmb();

	while (status) {
		unsigned int bit = __ffs(status);
		u32 channel = mi->block * AOC_MBOX_CH_PER_BLOCK + bit;
		unsigned int i;

		status &= ~(1U << bit);
		for (i = 0; i < aoc->n_services; i++) {
			struct aoc_service *svc = &aoc->svc_tbl[i];
			void (*h)(struct aoc_service *svc, void *ctx);

			if (svc->mbox != channel)
				continue;
			h = READ_ONCE(svc->handler);
			if (h)
				h(svc, svc->priv);
		}
	}
	return IRQ_HANDLED;
}

/* Build the service table and map the doorbell mailboxes + their interrupts. */
static int aoc_ipc_init(struct aoc_data *aoc, struct platform_device *pdev)
{
	const void *cb = (const u8 *)aoc->carveout + aoc->ipc_offset;
	int b, irq, ret;
	unsigned int i;

	aoc->ipc = (u8 *)aoc->carveout + aoc->ipc_offset;
	aoc->n_services = cb_rd(cb, AOC_CB_SERVICES);
	aoc->service_size = cb_rd(cb, AOC_CB_SERVICE_SIZE);
	aoc->services_offset = cb_rd(cb, AOC_CB_SERVICES_OFFSET);
	atomic_set(&aoc->mbox_irqs, 0);

	if (!aoc->n_services || aoc->n_services > 256)
		return -EINVAL;

	/* One handle per service; the interrupt path indexes this table. */
	aoc->svc_tbl = devm_kcalloc(aoc->dev, aoc->n_services,
				    sizeof(*aoc->svc_tbl), GFP_KERNEL);
	if (!aoc->svc_tbl)
		return -ENOMEM;
	for (i = 0; i < aoc->n_services; i++) {
		void *hdr = (u8 *)aoc->ipc + aoc->services_offset +
			    (size_t)i * aoc->service_size;

		aoc->svc_tbl[i].hdr = hdr;
		aoc->svc_tbl[i].aoc = aoc;
		aoc->svc_tbl[i].mbox = svc_mbox(hdr);
	}

	for (b = 0; b < AOC_MBOX_BLOCKS; b++) {
		/* clear stale */
		writel(0xffff, aoc->mbox[b] + MB_INTCR1);
		writel(0, aoc->mbox[b] + MB_INTMR1);		/* unmask all */

		aoc->mbox_irq[b].aoc = aoc;
		aoc->mbox_irq[b].block = b;
		irq = platform_get_irq(pdev, b);
		if (irq < 0)
			return irq;
		ret = devm_request_irq(aoc->dev, irq, aoc_mbox_isr, 0,
				       "aoc-mbox", &aoc->mbox_irq[b]);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Read the firmware version. This polls, so that it does not depend on the
 * interrupt.
 */
static void aoc_log_work(struct work_struct *w)
{
	struct aoc_data *aoc = container_of(to_delayed_work(w), struct aoc_data,
					    log_work);
	char buf[257];
	int ret, n;

	for (n = 0; n < 64; n++) {
		ret = aoc_service_read(aoc->log_svc, buf, sizeof(buf) - 1);
		if (ret <= 0)
			break;
		buf[ret] = '\0';
		dev_dbg(aoc->dev, "AOC: %s\n", buf);
	}
	schedule_delayed_work(&aoc->log_work, msecs_to_jiffies(200));
}

static void aoc_ipc_selftest(struct aoc_data *aoc)
{
	struct cmd_sys_version_get cmd = { };
	struct aoc_service *ctrl, *log;
	char scratch[256];
	int ret, i;

	ctrl = aoc_service_lookup(aoc, "control");
	if (!ctrl) {
		dev_warn(aoc->dev, "no control service in the table\n");
		return;
	}
	if (svc_type(ctrl->hdr) != SVC_TYPE_QUEUE) {
		dev_warn(aoc->dev, "control service is not a queue (type %d)\n",
			 svc_type(ctrl->hdr));
		return;
	}

	/* Discard anything stale left in the reply direction (bounded). */
	for (i = 0; i < 64 && aoc_service_can_read(ctrl); i++)
		aoc_service_read(ctrl, scratch, sizeof(scratch));

	cmd.hdr.parent.type = AOC_DATA_TYPE_CMD;
	cmd.hdr.parent.len = cpu_to_le16(sizeof(cmd));
	cmd.hdr.id = cpu_to_le16(CMD_SYS_VERSION_GET_ID);
	cmd.core = cpu_to_le32(1);			/* the A32 core */

	/* writes + signals */
	ret = aoc_service_write(ctrl, &cmd, sizeof(cmd));
	if (ret < 0) {
		dev_err(aoc->dev, "control write failed: %d\n", ret);
		return;
	}

	for (i = 0; i < 100; i++) {			/* up to ~1s */
		if (aoc_service_can_read(ctrl))
			break;
		usleep_range(10000, 11000);
	}

	ret = aoc_service_read(ctrl, &cmd, sizeof(cmd));
	if (ret < 0) {
		dev_err(aoc->dev, "control read failed: %d (mbox irqs=%d)\n",
			ret, atomic_read(&aoc->mbox_irqs));
		return;
	}

	dev_info(aoc->dev,
		 "IPC round-trip OK: A32 build '%.64s' linked '%.64s' (mbox irqs=%d)\n",
		 cmd.version, cmd.link_time, atomic_read(&aoc->mbox_irqs));

	/* Bonus RX proof: surface whatever the AOC has logged so far. */
	log = aoc_service_lookup(aoc, "logging");
	if (log) {
		ret = aoc_service_read(log, scratch, sizeof(scratch) - 1);
		if (ret > 0) {
			scratch[ret] = '\0';
			dev_info(aoc->dev, "AOC log: %s\n", scratch);
		}
		/* Keep draining it: what the core says as it runs is the only
		 * account we get of what it thinks it is doing.
		 */
		aoc->log_svc = log;
		schedule_delayed_work(&aoc->log_work, msecs_to_jiffies(200));
	}
}

/* The firmware can add services later, so read the table each time */
static int aoc_services_show(struct seq_file *s, void *unused)
{
	static const char * const types[] = { "queue", "ring", "buffer" };
	struct aoc_data *aoc = s->private;
	u32 live, size, soff;
	unsigned int i;

	if (!aoc || !aoc->ipc) {
		seq_puts(s, "AOC offline\n");
		return 0;
	}

	/*
	 * The firmware can add services after probe. Mark those without a
	 * handle.
	 */
	live = cb_rd(aoc->ipc, AOC_CB_SERVICES);
	size = cb_rd(aoc->ipc, AOC_CB_SERVICE_SIZE);
	soff = cb_rd(aoc->ipc, AOC_CB_SERVICES_OFFSET);

	seq_printf(s, "# %u services live (%u at probe), size %u, off %#x\n",
		   live, aoc->n_services, size, soff);

	if (!size || live > 256) {
		seq_puts(s, "# implausible table; not walking it\n");
		return 0;
	}

	for (i = 0; i < live; i++) {
		void *hdr = (u8 *)aoc->ipc + soff + (size_t)i * size;
		void *up = svc_region(hdr, AOC_UP);
		void *dn = svc_region(hdr, AOC_DOWN);
		char nm[AOC_SERVICE_NAME_LEN + 1];
		int t = svc_type(hdr);

		memcpy(nm, hdr, AOC_SERVICE_NAME_LEN);
		nm[AOC_SERVICE_NAME_LEN] = '\0';
		seq_printf(s, "%3u %-32s %-6s %2u%s\n", i, nm,
			   t < (int)ARRAY_SIZE(types) ? types[t] : "?",
			   svc_mbox(hdr),
			   i >= aoc->n_services ? "  [appeared after probe]" :
						  "");
		/* The pointers show whether the firmware has read the data */
		seq_printf(s,
			   "     up size %u slots %u tx %u rx %u wp %#x rp %#x\n",
			   ipc_r32(up + REG_SIZE), ipc_r32(up + REG_SLOTS),
			   ipc_r32(up + REG_TX), ipc_r32(up + REG_RX),
			   ipc_r32(up + REG_WP), ipc_r32(up + REG_RP));
		seq_printf(s,
			   "     dn size %u slots %u tx %u rx %u wp %#x rp %#x\n",
			   ipc_r32(dn + REG_SIZE), ipc_r32(dn + REG_SLOTS),
			   ipc_r32(dn + REG_TX), ipc_r32(dn + REG_RX),
			   ipc_r32(dn + REG_WP), ipc_r32(dn + REG_RP));
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(aoc_services);

/* The AOC does not turn on the supplies of its sensors */
static const char * const aoc_sensor_supplies[] = {
	"sensor_1v8",
	"sensor_3v3",
};

static int aoc_enable_sensor_rails(struct device *dev)
{
	unsigned int i, n = 0;
	const char *names[ARRAY_SIZE(aoc_sensor_supplies)];

	for (i = 0; i < ARRAY_SIZE(aoc_sensor_supplies); i++) {
		char prop[32];

		scnprintf(prop, sizeof(prop), "%s-supply",
			  aoc_sensor_supplies[i]);
		if (of_property_present(dev->of_node, prop))
			names[n++] = aoc_sensor_supplies[i];
	}

	if (!n) {
		dev_dbg(dev, "no sensor rails described\n");
		return 0;
	}

	/* Left enabled for the life of the device; the AoC owns them after. */
	return devm_regulator_bulk_get_enable(dev, n, names);
}

/* All of these are needed before the core starts */
static int aoc_map_regs(struct aoc_data *aoc, struct platform_device *pdev)
{
	static const char * const mbox_names[AOC_MBOX_BLOCKS] = {
		"mbox-a32", "mbox-f1", "mbox-p6",
	};
	int b;

	aoc->req = devm_platform_ioremap_resource_byname(pdev, "req");
	if (IS_ERR(aoc->req))
		return dev_err_probe(aoc->dev, PTR_ERR(aoc->req),
				     "cannot map the power request block\n");

	aoc->ssmt = devm_platform_ioremap_resource_byname(pdev, "ssmt");
	if (IS_ERR(aoc->ssmt))
		return dev_err_probe(aoc->dev, PTR_ERR(aoc->ssmt),
				     "cannot map the ssmt\n");

	for (b = 0; b < AOC_MBOX_BLOCKS; b++) {
		void __iomem *mbox;

		mbox = devm_platform_ioremap_resource_byname(pdev,
							     mbox_names[b]);
		if (IS_ERR(mbox))
			return dev_err_probe(aoc->dev, PTR_ERR(mbox),
					     "cannot map %s\n", mbox_names[b]);
		aoc->mbox[b] = mbox;
	}
	return 0;
}

/*
 * The AOC selects the clock of the fingerprint sensor, by a command on its
 * control queue
 */
#define CMD_UDFPS_SET_CLOCK_SOURCE_ID		210
#define CMD_UDFPS_GET_CLOCK_FREQUENCY_ID	211
enum {
	AOC_UDFPS_SOURCE_NONE,
	AOC_UDFPS_SOURCE_OSC,
	AOC_UDFPS_SOURCE_DISP,
	AOC_UDFPS_SOURCE_TOT,
};
struct cmd_udfps_set_clock_source {
	struct aoc_cmd_hdr hdr;
	u8 clock_source;
} __packed;
struct cmd_udfps_get_clock_frequency {
	struct aoc_cmd_hdr hdr;
	__le32 clock_freq_in_u32;
	u8 clock_source;
} __packed;

/*
 * Send a command on the control queue. @reply can be NULL. Return the length of
 * the reply.
 */
static int aoc_control_xfer(struct aoc_data *aoc, const void *cmd,
			    size_t cmd_len, void *reply, size_t reply_len)
{
	struct aoc_service *ctrl;
	char scratch[64];
	int ret, i;

	ctrl = aoc_service_lookup(aoc, "control");
	if (!ctrl)
		return -ENODEV;
	if (svc_type(ctrl->hdr) != SVC_TYPE_QUEUE)
		return -ENXIO;

	mutex_lock(&aoc->control_lock);

	/* Drop any stale reply left in the channel (bounded). */
	for (i = 0; i < 64 && aoc_service_can_read(ctrl); i++)
		aoc_service_read(ctrl, scratch, sizeof(scratch));

	ret = aoc_service_write(ctrl, cmd, cmd_len);
	if (ret < 0)
		goto out;

	if (!reply || !reply_len) {
		ret = 0;
		goto out;
	}

	ret = -ETIMEDOUT;
	for (i = 0; i < 100; i++) {		/* up to ~1 s */
		if (aoc_service_can_read(ctrl)) {
			ret = aoc_service_read(ctrl, reply, reply_len);
			break;
		}
		usleep_range(10000, 11000);
	}
out:
	mutex_unlock(&aoc->control_lock);
	return ret;
}

static ssize_t udfps_set_clock_source_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct aoc_data *aoc = dev_get_drvdata(dev);
	struct cmd_udfps_set_clock_source cmd = { };
	int ret;
	u8 src;

	ret = kstrtou8(buf, 10, &src);
	if (ret < 0)
		return ret;
	if (src >= AOC_UDFPS_SOURCE_TOT)
		return -EINVAL;

	cmd.hdr.parent.type = AOC_DATA_TYPE_CMD;
	cmd.hdr.parent.len = cpu_to_le16(sizeof(cmd));
	cmd.hdr.id = cpu_to_le16(CMD_UDFPS_SET_CLOCK_SOURCE_ID);
	cmd.clock_source = src;

	ret = aoc_control_xfer(aoc, &cmd, sizeof(cmd), NULL, 0);
	return ret < 0 ? ret : count;
}
static DEVICE_ATTR_WO(udfps_set_clock_source);

static ssize_t udfps_get_freq(struct device *dev, u8 src, char *buf)
{
	struct cmd_udfps_get_clock_frequency cmd = { };
	struct aoc_data *aoc = dev_get_drvdata(dev);
	int ret;

	cmd.hdr.parent.type = AOC_DATA_TYPE_CMD;
	cmd.hdr.parent.len = cpu_to_le16(sizeof(cmd));
	cmd.hdr.id = cpu_to_le16(CMD_UDFPS_GET_CLOCK_FREQUENCY_ID);
	cmd.clock_source = src;

	ret = aoc_control_xfer(aoc, &cmd, sizeof(cmd), &cmd, sizeof(cmd));
	if (ret < 0)
		return ret;
	if (ret < (int)sizeof(cmd))
		return -EIO;
	return sysfs_emit(buf, "%u\n", le32_to_cpu(cmd.clock_freq_in_u32));
}
static ssize_t udfps_get_osc_freq_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return udfps_get_freq(dev, AOC_UDFPS_SOURCE_OSC, buf);
}
static DEVICE_ATTR_RO(udfps_get_osc_freq);
static ssize_t udfps_get_disp_freq_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return udfps_get_freq(dev, AOC_UDFPS_SOURCE_DISP, buf);
}
static DEVICE_ATTR_RO(udfps_get_disp_freq);

/* The HAL reads/writes these under .../<aoc>/control/, matching the vendor. */
static struct attribute *aoc_control_attrs[] = {
	&dev_attr_udfps_set_clock_source.attr,
	&dev_attr_udfps_get_osc_freq.attr,
	&dev_attr_udfps_get_disp_freq.attr,
	NULL,
};
static const struct attribute_group aoc_control_group = {
	.name = "control",
	.attrs = aoc_control_attrs,
};
static const struct attribute_group *aoc_dev_groups[] = {
	&aoc_control_group,
	NULL,
};

static int aoc_probe(struct platform_device *pdev)
{
	struct platform_device *gsa_pdev;
	struct device *dev = &pdev->dev;
	const struct firmware *fw;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct aoc_data *aoc;
	int ret;

	aoc = devm_kzalloc(dev, sizeof(*aoc), GFP_KERNEL);
	if (!aoc)
		return -ENOMEM;
	aoc->dev = dev;
	INIT_DELAYED_WORK(&aoc->log_work, aoc_log_work);
	mutex_init(&aoc->control_lock);
	platform_set_drvdata(pdev, aoc);

	ret = aoc_boot_attach(aoc);
	if (ret)
		return ret;

	ret = aoc_enable_sensor_rails(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable sensor rails\n");

	/* The GSA that will authenticate our image. */
	np = of_parse_phandle(dev->of_node, "gsa-device", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no gsa-device phandle\n");
	gsa_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!gsa_pdev)
		return -EPROBE_DEFER;
	aoc->gsa = &gsa_pdev->dev;
	if (!aoc->gsa->driver) {
		put_device(aoc->gsa);
		return -EPROBE_DEFER;
	}

	/* The AOC DRAM carveout the firmware body is staged into. */
	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np) {
		ret = dev_err_probe(dev, -EINVAL, "no memory-region\n");
		goto err_put_gsa;
	}
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem) {
		ret = dev_err_probe(dev, -EINVAL, "bad memory-region\n");
		goto err_put_gsa;
	}
	aoc->carveout_base = rmem->base;
	aoc->carveout_size = rmem->size;

	/* The GSA reads the memory directly, so it can't be cached */
	aoc->carveout = devm_memremap(dev, aoc->carveout_base,
				      aoc->carveout_size, MEMREMAP_WC);
	if (IS_ERR(aoc->carveout)) {
		ret = PTR_ERR(aoc->carveout);
		goto err_put_gsa;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		goto err_put_gsa;

	ret = aoc_map_regs(aoc, pdev);
	if (ret)
		goto err_put_gsa;

	of_property_read_u32(dev->of_node, "aoc-board-id", &aoc->board_id);
	of_property_read_u32(dev->of_node, "aoc-board-rev", &aoc->board_rev);
	of_property_read_u32(dev->of_node, "google,wifi-chip", &aoc->wifi_chip);
	aoc_read_chipid(aoc);

	dev_info(dev, "carveout %pa (%zu MiB), gsa %s\n", &aoc->carveout_base,
		 aoc->carveout_size >> 20, dev_name(aoc->gsa));

	/* Only load the firmware if it does not run yet */
	dev_dbg(dev, "pre-load: GSA state %d, carveout[0]=%#x\n",
		gsa_aoc_get_state(aoc->gsa),
		le32_to_cpu(*(const __le32 *)aoc->carveout));

	/* Loaded as a module after the rootfs is up, so a plain synchronous
	 * request is fine and reports the authentication result inline.
	 */
	ret = request_firmware(&fw, AOC_FIRMWARE_NAME, dev);
	if (ret) {
		dev_err(dev, "cannot load %s: %d\n", AOC_FIRMWARE_NAME, ret);
		goto err_put_gsa;
	}
	dev_info(dev, "loaded %s (%zu bytes)\n", AOC_FIRMWARE_NAME, fw->size);

	/* Ask the power controller to keep the AOC on before we start it. */
	aoc_request_on(aoc);
	aoc_configure_ssmt(aoc);

	aoc->dbgfs = debugfs_create_dir("aoc", NULL);
	debugfs_create_file("services", 0444, aoc->dbgfs, aoc,
			    &aoc_services_fops);

	if (aoc_load_image(aoc, fw) == 0) {
		dev_dbg(dev, "post-load pre-start: GSA state %d\n",
			gsa_aoc_get_state(aoc->gsa));
		/*
		 * The core needs its mappings and parameters before it starts
		 */
		ret = aoc_setup_iommu(aoc, fw);
		if (ret) {
			release_firmware(fw);
			goto err_put_gsa;
		}
		aoc_write_params(aoc);
		/*
		 * The reset of the core is only accessible from the secure
		 * world
		 */
		ret = aoc_boot_start(aoc);
		if (ret < 0) {
			dev_err(dev, "%s backend failed to start the AOC: %d\n",
				aoc->boot ? aoc->boot->name : "no", ret);
		} else {
			dev_info(dev, "AOC started via %s (state now %d)\n",
				 aoc->boot->name, ret);
			if (aoc_check_alive(aoc)) {
				ret = aoc_ipc_init(aoc, pdev);
				if (ret)
					dev_warn(dev,
						 "AOC IPC init failed: %d\n",
						 ret);
				else
					aoc_ipc_selftest(aoc);
			}
		}
	}
	release_firmware(fw);

	return 0;

err_put_gsa:
	put_device(aoc->gsa);
	return ret;
}

static void aoc_remove(struct platform_device *pdev)
{
	struct aoc_data *aoc = platform_get_drvdata(pdev);

	debugfs_remove_recursive(aoc->dbgfs);
	cancel_delayed_work_sync(&aoc->log_work);
	aoc_boot_detach(aoc);
	if (aoc->domain) {
		iommu_detach_device(aoc->domain, aoc->dev);
		iommu_domain_free(aoc->domain);
	}
	put_device(aoc->gsa);
}


static const struct of_device_id aoc_of_match[] = {
	{ .compatible = "google,aoc" },
	{}
};
MODULE_DEVICE_TABLE(of, aoc_of_match);

static struct platform_driver aoc_driver = {
	.probe = aoc_probe,
	.remove = aoc_remove,
	.driver = {
		.name = "google-aoc",
		.of_match_table = aoc_of_match,
		.dev_groups = aoc_dev_groups,
	},
};
module_platform_driver(aoc_driver);

MODULE_DESCRIPTION("Google AOC coprocessor firmware loader");
MODULE_LICENSE("GPL");
