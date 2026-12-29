// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GSA (on-die security core) mailbox driver.
 *
 * The GSA is the always-running root of trust on Tensor SoCs.  The AP talks to
 * it over a Samsung-style MCU mailbox: a doorbell interrupt each way plus 16
 * shared data registers carrying a {cmd, argc, args...} request and a
 * {cmd|RSP, err, argc, args...} response.  The GSA firmware is booted by the
 * boot ROM, so this driver loads no firmware - it only opens the channel.
 *
 * This is a minimal bring-up port of the vendor google-modules GSA driver
 * (gsa_core.c + gsa_mbox.c): just enough to probe and round-trip a command.
 * The Trusty (HWMGR) service link, KDN/SJTAG
 * helpers, the log region, the char device and the pKVM S2MPU wakelock dance
 * are all omitted; the GSA S2MPU is a permissive google,s2mpu-v9 handled by its
 * own driver and is not needed for MMIO mailbox traffic.
 *
 * Copyright (C) 2019-2020 Google LLC.
 * Mainline port 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/ktime.h>
#include <linux/fs.h>
#include <linux/proc_fs.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/unaligned.h>

#include <linux/soc/samsung/exynos-gsa.h>

/* Read-only bring-up query; leave the external security chip alone by default. */
static bool gsc_version;
module_param(gsc_version, bool, 0400);
MODULE_PARM_DESC(gsc_version, "Query the Titan/GSC firmware version at probe");

#define GSA_GSC_BUFFER_SIZE	4096
#define GSC_APP_NUGGET		0
#define GSC_PARAM_VERSION	0

/* Mailbox registers (base = the gsa-ns MMIO window). */
#define MBOX_INTCR0_REG		0x0024	/* GSA->AP interrupt clear */
#define MBOX_INTMR0_REG		0x0028	/* GSA->AP interrupt mask */
#define MBOX_INTMSR0_REG	0x0030	/* GSA->AP masked status */
#define MBOX_INTGR1_REG		0x0040	/* AP->GSA interrupt generate (doorbell) */
#define MBOX_SR_BASE_REG	0x0080	/* shared data registers */
#define MBOX_SR_REG(n)		(MBOX_SR_BASE_REG + (n) * 4)
#define MBOX_SR_NUM		16

/* Bit 0 of each interrupt group carries the request / response. */
#define MBOX_HOST_REQ_IRQ	0
#define MBOX_CLIENT_RSP_IRQ	0

/* Most commands answer in well under a second, but an image-authenticate/load
 * makes the GSA hash a multi-MB body, so allow generous headroom.  The point of
 * the cap is only to fail instead of hanging the (uninterruptible) caller if the
 * GSA is wedged or absent; the firmware is far faster than this in practice.
 */
#define GSA_MBOX_TIMEOUT_MS	10000

/* Mailbox command opcodes (subset; full set in the vendor gsa_mbox.h). */
enum gsa_mbox_cmd {
	GSA_MB_CMD_LOAD_TPU_FW_IMG	= 50,
	GSA_MB_CMD_GSC_NOS_CALL		= 65,
	GSA_MB_CMD_LOAD_AOC_FW_IMG	= 90,
	GSA_MB_CMD_AOC_CMD		= 91,
	GSA_MB_CMD_UNLOAD_AOC_FW_IMG	= 92,
	GSA_MB_CMD_SJTAG_GET_CHIP_ID	= 101,
	GSA_MB_CMD_LOAD_DSP_FW_IMG	= 240,
};

/* Arguments to GSA_MB_CMD_AOC_CMD. */
#define GSA_AOC_GET_STATE	0
#define GSA_AOC_START		1

/* Response cmd word = request cmd with this bit set. */
#define GSA_MB_CMD_RSP		BIT(31)

/* Mailbox error codes returned in the response err word. */
enum gsa_mb_error {
	GSA_MB_OK			= 0,
	GSA_MB_ERR_INVALID_ARGS		= 1,
	GSA_MB_ERR_AUTH_FAILED		= 2,
	GSA_MB_ERR_BUSY			= 3,
	GSA_MB_ERR_ALREADY_RUNNING	= 4,
	GSA_MB_ERR_OUT_OF_RESOURCES	= 5,
	GSA_MB_ERR_BAD_HANDLE		= 6,
	GSA_MB_ERR_GENERIC		= 128,
	GSA_MB_ERR_INTERNAL		= 129,
	GSA_MB_ERR_TIMED_OUT		= 130,
	GSA_MB_ERR_BAD_STATE		= 131,
};

struct gsa_dev_state {
	struct device *dev;
	void __iomem *base;
	int irq;
	spinlock_t slock;		/* RMW of the interrupt-mask register */
	struct mutex mbox_lock;		/* one command in flight at a time */
	struct completion rsp;
	bool mbox_timed_out;	/* a late response must not satisfy a new command */
	struct mutex gsc_lock;	/* protects the shared request/reply buffer */
	void *gsc_buf;
	dma_addr_t gsc_buf_da;
	bool gsc_timed_out;	/* retain the buffer if firmware may still use it */
	u32 exp_intmr0;			/* expected mask, re-synced if GSA reset us */
};

static void gsa_mbox_mask_irq0(struct gsa_dev_state *s, u32 mask)
{
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&s->slock, flags);
	v = readl(s->base + MBOX_INTMR0_REG) | mask;
	writel(v, s->base + MBOX_INTMR0_REG);
	s->exp_intmr0 = v;
	spin_unlock_irqrestore(&s->slock, flags);
}

static void gsa_mbox_unmask_irq0(struct gsa_dev_state *s, u32 mask)
{
	unsigned long flags;
	u32 v;

	spin_lock_irqsave(&s->slock, flags);
	v = readl(s->base + MBOX_INTMR0_REG) & ~mask;
	writel(v, s->base + MBOX_INTMR0_REG);
	s->exp_intmr0 = v;
	spin_unlock_irqrestore(&s->slock, flags);
}

static void gsa_mbox_sync_irq0(struct gsa_dev_state *s)
{
	unsigned long flags;

	spin_lock_irqsave(&s->slock, flags);
	if (readl(s->base + MBOX_INTMR0_REG) != s->exp_intmr0)
		writel(s->exp_intmr0, s->base + MBOX_INTMR0_REG);
	spin_unlock_irqrestore(&s->slock, flags);
}

static void gsa_mbox_clr_irq0(struct gsa_dev_state *s, u32 mask)
{
	writel(mask, s->base + MBOX_INTCR0_REG);
}

static irqreturn_t gsa_mbox_irq(int irq, void *data)
{
	struct gsa_dev_state *s = data;

	/* Re-assert our mask in case the GSA reset the block under us. */
	gsa_mbox_sync_irq0(s);

	if (readl(s->base + MBOX_INTMSR0_REG) & BIT(MBOX_CLIENT_RSP_IRQ)) {
		gsa_mbox_mask_irq0(s, BIT(MBOX_CLIENT_RSP_IRQ));
		complete(&s->rsp);
	}

	return IRQ_HANDLED;
}

static int gsa_mb_err_to_errno(u32 err)
{
	switch (err) {
	case GSA_MB_OK:
		return 0;
	case GSA_MB_ERR_BAD_HANDLE:
	case GSA_MB_ERR_INVALID_ARGS:
		return -EINVAL;
	case GSA_MB_ERR_BUSY:
		return -EBUSY;
	case GSA_MB_ERR_AUTH_FAILED:
		return -EACCES;
	case GSA_MB_ERR_OUT_OF_RESOURCES:
		return -ENOMEM;
	case GSA_MB_ERR_ALREADY_RUNNING:
		return -EEXIST;
	case GSA_MB_ERR_TIMED_OUT:
		return -ETIMEDOUT;
	default:
		return -EIO;
	}
}

/*
 * ---------------------------------------------------------------------------
 * /proc/gsadump -- a timestamped capture of every AP<->GSA mailbox transaction,
 * in the same record container the modem's /proc sitdump and /proc/trustydump
 * use so one parser reads all three:
 *
 *     [u64 ts_ns][u16 len][u16 tag][len bytes of u32 words, little-endian]
 *
 * ts_ns is ktime_get_boottime_ns(); @tag is GSA_DUMP_TX (0) for a request the AP
 * stages into the shared registers (words: cmd, argc, args...) and GSA_DUMP_RX
 * (1) for the response the GSA leaves there (words: rsp_cmd, rsp_err, rsp_argc,
 * rsp_args...), captured before validation so error/malformed responses are kept
 * too.  A command that times out shows as a TX with no following RX.  The ring,
 * its lap/wrap and the read-time freeze match /proc/trustydump exactly.  The
 * capture runs from probe (before the boot chip-id read); /proc/gsadump is
 * read-only and there is no enable/disable.
 */
#define GSA_DUMP_SIZE		SZ_1M
#define GSA_DUMP_REC_HDR	12
#define GSA_DUMP_TX		0	/* AP -> GSA request */
#define GSA_DUMP_RX		1	/* GSA -> AP response */

static struct gsa_dump {
	u8		*buf;
	size_t		size;
	size_t		head;		/* where the next record goes */
	size_t		tail;		/* oldest record kept */
	size_t		limit;		/* end of the previous lap */
	bool		wrapped;
	u64		dropped;
	u64		evicted;
	unsigned int	readers;	/* dumps open; freezes the ring */
	spinlock_t	lock;
} gsa_dump = {
	.lock = __SPIN_LOCK_UNLOCKED(gsa_dump.lock),
};

/* Caller holds gsa_dump.lock. */
static bool gsa_dump_room(struct gsa_dump *d, size_t need)
{
	if (need > d->size)
		return false;

	for (;;) {
		if (!d->wrapped) {
			if (d->size - d->head >= need)
				return true;
			if (d->readers)
				return false;
			d->limit = d->head;
			d->head = 0;
			d->wrapped = true;
			continue;
		}
		if (d->tail - d->head >= need)
			return true;
		if (d->readers)
			return false;
		d->tail += GSA_DUMP_REC_HDR +
			   get_unaligned_le16(d->buf + d->tail + 8);
		d->evicted++;
		if (d->tail >= d->limit) {
			d->tail = 0;
			d->wrapped = false;
		}
	}
}

/* One transaction half @words of @len bytes (u32 words), direction @dir. */
static void gsa_dump_record(const void *words, u32 len, u16 dir)
{
	struct gsa_dump *d = &gsa_dump;
	size_t need = GSA_DUMP_REC_HDR + len;
	unsigned long flags;
	u8 *p;

	if (!len || len > U16_MAX)
		return;

	spin_lock_irqsave(&d->lock, flags);
	if (!d->buf || !gsa_dump_room(d, need)) {
		if (d->buf)
			d->dropped++;
		spin_unlock_irqrestore(&d->lock, flags);
		return;
	}
	p = d->buf + d->head;
	put_unaligned_le64(ktime_get_boottime_ns(), p);
	put_unaligned_le16((u16)len, p + 8);
	put_unaligned_le16(dir, p + 10);
	memcpy(p + GSA_DUMP_REC_HDR, words, len);
	d->head += need;
	spin_unlock_irqrestore(&d->lock, flags);
}

/*
 * Send one mailbox command and collect the response.  Returns the number of
 * response args on success, or a negative errno.  Serialised internally.
 */
static int gsa_send_mbox_cmd(struct gsa_dev_state *s, u32 cmd,
			     const u32 *req_args, u32 req_argc,
			     u32 *rsp_args, u32 rsp_max_argc)
{
	u32 rsp_cmd, rsp_err, rsp_argc;
	unsigned long timeleft;
	int ret;
	u32 i;

	if (req_argc > MBOX_SR_NUM - 2)
		return -EINVAL;
	if (req_argc && !req_args)
		return -EINVAL;
	if (rsp_max_argc && !rsp_args)
		return -EINVAL;

	mutex_lock(&s->mbox_lock);
	if (s->mbox_timed_out) {
		ret = -ESHUTDOWN;
		goto out;
	}

	/* stage the request in the shared registers */
	writel(cmd, s->base + MBOX_SR_REG(0));
	writel(req_argc, s->base + MBOX_SR_REG(1));
	for (i = 0; i < req_argc; i++)
		writel(req_args[i], s->base + MBOX_SR_REG(i + 2));

	/* Capture the request (cmd, argc, args...) on its way to the GSA. */
	if (READ_ONCE(gsa_dump.buf)) {
		u32 rec[MBOX_SR_NUM];
		u32 n = 0, j;

		rec[n++] = cmd;
		rec[n++] = req_argc;
		for (j = 0; j < req_argc && n < MBOX_SR_NUM; j++)
			rec[n++] = req_args[j];
		gsa_dump_record(rec, n * sizeof(u32), GSA_DUMP_TX);
	}

	reinit_completion(&s->rsp);
	gsa_mbox_clr_irq0(s, BIT(MBOX_CLIENT_RSP_IRQ));
	gsa_mbox_unmask_irq0(s, BIT(MBOX_CLIENT_RSP_IRQ));

	/* ring the doorbell */
	writel(BIT(MBOX_HOST_REQ_IRQ), s->base + MBOX_INTGR1_REG);

	timeleft = wait_for_completion_timeout(&s->rsp,
					       msecs_to_jiffies(GSA_MBOX_TIMEOUT_MS));
	if (!timeleft) {
		s->mbox_timed_out = true;
		dev_err(s->dev, "mbox cmd 0x%x timed out\n", cmd);
		ret = -ETIMEDOUT;
		goto out;
	}

	rsp_cmd = readl(s->base + MBOX_SR_REG(0));
	rsp_err = readl(s->base + MBOX_SR_REG(1));
	rsp_argc = readl(s->base + MBOX_SR_REG(2));

	/* Capture the raw response before validation (keep error/malformed ones). */
	if (READ_ONCE(gsa_dump.buf)) {
		u32 rec[MBOX_SR_NUM];
		u32 n = 0, j, ac = min(rsp_argc, (u32)(MBOX_SR_NUM - 3));

		rec[n++] = rsp_cmd;
		rec[n++] = rsp_err;
		rec[n++] = rsp_argc;
		for (j = 0; j < ac; j++)
			rec[n++] = readl(s->base + MBOX_SR_REG(j + 3));
		gsa_dump_record(rec, n * sizeof(u32), GSA_DUMP_RX);
	}

	if (rsp_cmd != (cmd | GSA_MB_CMD_RSP)) {
		dev_err(s->dev, "mbox cmd 0x%x: bad response cmd 0x%x\n",
			cmd, rsp_cmd);
		ret = -EIO;
		goto out;
	}
	if (rsp_err != GSA_MB_OK) {
		dev_err(s->dev, "mbox cmd 0x%x returned err %u\n", cmd, rsp_err);
		ret = gsa_mb_err_to_errno(rsp_err);
		goto out;
	}
	if (rsp_argc > MBOX_SR_NUM - 3) {
		dev_err(s->dev, "mbox cmd 0x%x: malformed argc %u\n",
			cmd, rsp_argc);
		ret = -EIO;
		goto out;
	}

	for (i = 0; i < min(rsp_argc, rsp_max_argc); i++)
		rsp_args[i] = readl(s->base + MBOX_SR_REG(i + 3));

	ret = rsp_argc;
out:
	gsa_mbox_clr_irq0(s, BIT(MBOX_CLIENT_RSP_IRQ));
	gsa_mbox_mask_irq0(s, BIT(MBOX_CLIENT_RSP_IRQ));
	mutex_unlock(&s->mbox_lock);
	return ret;
}

static void gsa_gsc_free_buffer(void *data)
{
	struct gsa_dev_state *s = data;

	/* The AP has no way to cancel DMA by the always-running GSA firmware. */
	if (s->gsc_timed_out) {
		dev_warn(s->dev, "retaining GSC DMA buffer after timeout; reboot required\n");
		return;
	}
	dma_free_coherent(s->dev, GSA_GSC_BUFFER_SIZE, s->gsc_buf,
			  s->gsc_buf_da);
}

int gsa_gsc_nos_call(struct device *gsa, u8 app_id, u16 params,
		     const void *args, size_t arg_len, void *reply,
		     size_t *reply_len, u32 *call_status)
{
	struct gsa_dev_state *s = dev_get_drvdata(gsa);
	u32 req[8], rsp[2];
	size_t capacity;
	int ret;

	if (!s)
		return -ENODEV;
	if (!reply_len || !call_status || (arg_len && !args))
		return -EINVAL;
	capacity = *reply_len;
	if (capacity && !reply)
		return -EINVAL;
	if (arg_len > GSA_GSC_BUFFER_SIZE || capacity > GSA_GSC_BUFFER_SIZE)
		return -E2BIG;

	mutex_lock(&s->gsc_lock);
	if (s->gsc_timed_out) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (!s->gsc_buf) {
		s->gsc_buf = dma_alloc_coherent(gsa, GSA_GSC_BUFFER_SIZE,
						&s->gsc_buf_da, GFP_KERNEL);
		if (!s->gsc_buf) {
			ret = -ENOMEM;
			goto out;
		}
		ret = devm_add_action_or_reset(gsa, gsa_gsc_free_buffer, s);
		if (ret) {
			s->gsc_buf = NULL;
			goto out;
		}
	}

	/* The vendor ABI aliases request and response in one coherent buffer. */
	memset(s->gsc_buf, 0, GSA_GSC_BUFFER_SIZE);
	if (arg_len)
		memcpy(s->gsc_buf, args, arg_len);
	req[0] = app_id;
	req[1] = params;
	req[2] = lower_32_bits(s->gsc_buf_da);
	req[3] = upper_32_bits(s->gsc_buf_da);
	req[4] = arg_len;
	req[5] = req[2];
	req[6] = req[3];
	req[7] = capacity;

	ret = gsa_send_mbox_cmd(s, GSA_MB_CMD_GSC_NOS_CALL, req,
				ARRAY_SIZE(req), rsp, ARRAY_SIZE(rsp));
	if (ret < 0) {
		if (ret == -ETIMEDOUT)
			s->gsc_timed_out = true;
		goto out;
	}
	if (ret != ARRAY_SIZE(rsp)) {
		ret = -EPROTO;
		goto out;
	}
	if (rsp[1] > capacity) {
		ret = -EMSGSIZE;
		goto out;
	}

	*call_status = rsp[0];
	*reply_len = rsp[1];
	if (rsp[1])
		memcpy(reply, s->gsc_buf, rsp[1]);
	ret = 0;
out:
	mutex_unlock(&s->gsc_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(gsa_gsc_nos_call);

static void gsa_gsc_query_version(struct device *dev)
{
	char version[256];
	size_t len = sizeof(version) - 1;
	u32 status;
	int ret;

	ret = gsa_gsc_nos_call(dev, GSC_APP_NUGGET, GSC_PARAM_VERSION,
			       NULL, 0, version, &len, &status);
	if (ret) {
		dev_warn(dev, "GSC version query failed: %d\n", ret);
		return;
	}
	if (status) {
		dev_warn(dev, "GSC version query returned NOS status %#x\n", status);
		return;
	}
	if (!len) {
		dev_warn(dev, "GSC version query returned an empty reply\n");
		return;
	}
	version[len] = '\0';
	dev_info(dev, "GSC firmware version: %s\n", version);
}

/**
 * gsa_load_aoc_fw_image() - have the GSA authenticate and load an AOC image
 * @gsa:    the GSA device, resolved from the consumer's "gsa-device" phandle
 * @header: DMA address of the image's 4K authentication header (coherent memory
 *          the GSA reads by DMA)
 * @body:   physical address of the image body, already staged where the GSA can
 *          read it (the AOC DRAM carveout)
 *
 * The GSA reads the header, verifies it over the body and, on success, unlocks
 * the AOC firmware.  Returns 0 on success or a negative errno; -EACCES means the
 * image failed authentication.
 */
int gsa_load_aoc_fw_image(struct device *gsa, dma_addr_t header, phys_addr_t body)
{
	struct gsa_dev_state *s = dev_get_drvdata(gsa);
	u32 args[4] = {
		lower_32_bits(header), upper_32_bits(header),
		lower_32_bits(body), upper_32_bits(body),
	};

	if (!s)
		return -ENODEV;

	return gsa_send_mbox_cmd(s, GSA_MB_CMD_LOAD_AOC_FW_IMG, args,
				 ARRAY_SIZE(args), NULL, 0);
}
EXPORT_SYMBOL_GPL(gsa_load_aoc_fw_image);

/**
 * gsa_aoc_start() - ask the GSA to take the AOC out of reset
 * @gsa: the GSA device
 *
 * The AOC's reset is in the secure domain and cannot be released by the
 * non-secure AP; the GSA does it in response to this command.  Must be called
 * only after a successful gsa_load_aoc_fw_image().  Returns 0 on success or a
 * negative errno.
 */
int gsa_aoc_start(struct device *gsa)
{
	struct gsa_dev_state *s = dev_get_drvdata(gsa);
	u32 arg = GSA_AOC_START;

	if (!s)
		return -ENODEV;

	return gsa_send_mbox_cmd(s, GSA_MB_CMD_AOC_CMD, &arg, 1, NULL, 0);
}
EXPORT_SYMBOL_GPL(gsa_aoc_start);

/**
 * gsa_aoc_get_state() - query the AOC's state from the GSA
 * @gsa: the GSA device
 *
 * Return: the GSA-reported AOC state (>= 0), -ENODATA if the GSA returned no
 * state word, or another negative errno.
 */
int gsa_aoc_get_state(struct device *gsa)
{
	struct gsa_dev_state *s = dev_get_drvdata(gsa);
	u32 arg = GSA_AOC_GET_STATE;
	u32 state = 0;
	int ret;

	if (!s)
		return -ENODEV;

	ret = gsa_send_mbox_cmd(s, GSA_MB_CMD_AOC_CMD, &arg, 1, &state, 1);
	if (ret < 0)
		return ret;
	if (ret < 1)
		return -ENODATA;

	return state;
}
EXPORT_SYMBOL_GPL(gsa_aoc_get_state);

static int gsa_load_fw_image(struct device *gsa, u32 cmd, dma_addr_t header,
			     phys_addr_t body)
{
	struct gsa_dev_state *s = dev_get_drvdata(gsa);
	u32 args[4] = {
		lower_32_bits(header), upper_32_bits(header),
		lower_32_bits(body), upper_32_bits(body),
	};

	if (!s)
		return -ENODEV;

	return gsa_send_mbox_cmd(s, cmd, args, ARRAY_SIZE(args), NULL, 0);
}

/**
 * gsa_load_tpu_fw_image() - have the GSA authenticate and load a TPU image
 * @gsa:    the GSA device
 * @header: DMA address of the image's authentication header
 * @body:   physical address of the image body, staged in the TPU carveout
 *
 * Return: 0 on success, or a negative errno.
 */
int gsa_load_tpu_fw_image(struct device *gsa, dma_addr_t header, phys_addr_t body)
{
	return gsa_load_fw_image(gsa, GSA_MB_CMD_LOAD_TPU_FW_IMG, header, body);
}
EXPORT_SYMBOL_GPL(gsa_load_tpu_fw_image);

/**
 * gsa_load_dsp_fw_image() - have the GSA authenticate and load a DSP image
 * @gsa:    the GSA device
 * @header: DMA address of the image's authentication header
 * @body:   physical address of the image body, staged in its carveout
 *
 * The DSP's MCU and each of its cores have an image of their own; start the
 * DSP with the hardware manager once all are loaded.
 *
 * Return: 0 on success, or a negative errno.
 */
int gsa_load_dsp_fw_image(struct device *gsa, dma_addr_t header, phys_addr_t body)
{
	return gsa_load_fw_image(gsa, GSA_MB_CMD_LOAD_DSP_FW_IMG, header, body);
}
EXPORT_SYMBOL_GPL(gsa_load_dsp_fw_image);

static int gsa_dump_open(struct inode *inode, struct file *file)
{
	unsigned long flags;

	spin_lock_irqsave(&gsa_dump.lock, flags);
	gsa_dump.readers++;
	spin_unlock_irqrestore(&gsa_dump.lock, flags);
	return 0;
}

static int gsa_dump_release(struct inode *inode, struct file *file)
{
	unsigned long flags;

	spin_lock_irqsave(&gsa_dump.lock, flags);
	gsa_dump.readers--;
	spin_unlock_irqrestore(&gsa_dump.lock, flags);
	return 0;
}

/* The capture, as a plain file of records, oldest first (two regions on a lap). */
static ssize_t gsa_dump_read(struct file *file, char __user *buf,
			     size_t count, loff_t *ppos)
{
	struct gsa_dump *d = &gsa_dump;
	size_t off[2], seg[2], pos, done = 0;
	unsigned long flags;
	int i;

	if (*ppos < 0)
		return -EINVAL;
	pos = *ppos;

	spin_lock_irqsave(&d->lock, flags);
	if (!d->buf) {
		spin_unlock_irqrestore(&d->lock, flags);
		return 0;
	}
	off[0] = d->tail;
	seg[0] = (d->wrapped ? d->limit : d->head) - d->tail;
	off[1] = 0;
	seg[1] = d->wrapped ? d->head : 0;
	spin_unlock_irqrestore(&d->lock, flags);

	for (i = 0; i < 2 && count; i++) {
		size_t n;

		if (pos >= seg[i]) {
			pos -= seg[i];
			continue;
		}
		n = min(count, seg[i] - pos);
		if (copy_to_user(buf + done, d->buf + off[i] + pos, n))
			return done ? (ssize_t)done : -EFAULT;
		done += n;
		count -= n;
		pos = 0;
	}
	*ppos += done;
	return done;
}

static const struct proc_ops gsa_dump_proc_ops = {
	.proc_open	= gsa_dump_open,
	.proc_read	= gsa_dump_read,
	.proc_release	= gsa_dump_release,
	.proc_lseek	= default_llseek,
};

static void gsa_dump_cleanup(void *data)
{
	remove_proc_entry("gsadump", NULL);
	vfree(gsa_dump.buf);
	gsa_dump.buf = NULL;
}

static int gsa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gsa_dev_state *s;
	u32 chip_id[2];
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->dev = dev;
	spin_lock_init(&s->slock);
	mutex_init(&s->mbox_lock);
	mutex_init(&s->gsc_lock);
	init_completion(&s->rsp);
	platform_set_drvdata(pdev, s);

	/*
	 * Bring the capture up before the first mailbox command below, so the
	 * boot chip-id read lands in /proc/gsadump.  It runs from here on; the
	 * file is read-only and there is no enable/disable.
	 */
	gsa_dump.buf = vmalloc(GSA_DUMP_SIZE);
	if (gsa_dump.buf)
		gsa_dump.size = GSA_DUMP_SIZE;
	proc_create("gsadump", 0400, NULL, &gsa_dump_proc_ops);
	devm_add_action_or_reset(dev, gsa_dump_cleanup, NULL);

	/* GSA DMA (used by later data-transfer commands) is 36-bit. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	s->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s->base))
		return PTR_ERR(s->base);

	/* mask everything, then wire up the response interrupt */
	s->exp_intmr0 = 0xffff;
	writel(s->exp_intmr0, s->base + MBOX_INTMR0_REG);

	s->irq = platform_get_irq(pdev, 0);
	if (s->irq < 0)
		return s->irq;

	ret = devm_request_irq(dev, s->irq, gsa_mbox_irq, 0, "gsa-mbox", s);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	/*
	 * Prove the channel: SJTAG_GET_CHIP_ID takes no arguments, does no DMA
	 * and returns the chip id in two inline response words, so a clean reply
	 * means the AP<->GSA mailbox works end to end.  A failure is logged but
	 * left non-fatal so the device stays bound for inspection.
	 */
	ret = gsa_send_mbox_cmd(s, GSA_MB_CMD_SJTAG_GET_CHIP_ID, NULL, 0,
				chip_id, ARRAY_SIZE(chip_id));
	if (ret < 0)
		dev_warn(dev, "GSA mailbox up but chip-id read failed (%d)\n", ret);
	else if (ret != ARRAY_SIZE(chip_id))
		dev_warn(dev, "GSA mailbox up, unexpected chip-id arg count %d\n", ret);
	else
		dev_info(dev, "GSA up: chip id %08x%08x\n", chip_id[1], chip_id[0]);

	if (gsc_version)
		gsa_gsc_query_version(dev);

	return 0;
}

static int gsa_restore(struct device *dev)
{
	struct gsa_dev_state *s = dev_get_drvdata(dev);

	guard(mutex)(&s->mbox_lock);

	/* The GSA has started again, and forgot a request it was stuck on */
	s->mbox_timed_out = false;
	gsa_mbox_sync_irq0(s);

	return 0;
}

static const struct dev_pm_ops gsa_pm_ops = {
	.restore = pm_sleep_ptr(gsa_restore),
};

static const struct of_device_id gsa_of_match[] = {
	{ .compatible = "google,gs101-gsa-v1" },
	{}
};
MODULE_DEVICE_TABLE(of, gsa_of_match);

static struct platform_driver gsa_driver = {
	.probe = gsa_probe,
	.driver = {
		.name = "exynos-gsa",
		.pm = pm_ptr(&gsa_pm_ops),
		.of_match_table = gsa_of_match,
	},
};
module_platform_driver(gsa_driver);

MODULE_DESCRIPTION("Google GSA on-die security-core mailbox driver");
MODULE_LICENSE("GPL");
