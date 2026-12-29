// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 boot
 *
 * Copyright (C) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 *
 * The boot ROM loads the bootloader from the shared memory. The bootloader then
 * wants the link to be taken down once, and gets the rest of the firmware
 * through one of the message rings. When the firmware runs, it does a handshake
 * with commands, for which see s5xxx_irq_thread().
 */

#include <linux/array_size.h>
#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devcoredump.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/pci.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>

#include "s5xxx.h"

#define BOOT_POLL_US		(20 * USEC_PER_MSEC)
#define BOOT_TIMEOUT_US		(4 * USEC_PER_SEC)
#define START_TIMEOUT_MS	(15 * MSEC_PER_SEC)

/* Commands of the bootloader, with the number of the section */
#define DL_SECTION_START	0xa100
#define DL_SECTION_DATA		0xa10b
#define DL_SECTION_END		0xa10d
#define DL_SECTION_VERIFY	0xa301
#define DL_FINISH		0xa400
#define DL_CMD(cmd, num)	((cmd) | ((num) << 4))

/* Replies of the bootloader */
#define DL_REPLY(cmd)		((cmd) + 0x2000)
#define DL_VERIFY_REPLY		0xc300

#define DL_CHUNK_SIZE		0xc000

/* Each read opens the file again, so read many frames at once */
#define DL_READ_SIZE		(85 * DL_CHUNK_SIZE)

#define TOC_MAX_SIZE		SZ_4K

#define CRASH_POLL_US		(10 * USEC_PER_MSEC)
#define CRASH_TIMEOUT_US	USEC_PER_SEC

/* Header of the frames with DL_SECTION_DATA, not all of @len is the data */
struct s5xxx_dl_data {
	__le16 cmd;
	__le16 len;
	__le32 total;
	__le32 offset;
	u8 data[];
};

static_assert(sizeof(struct s5xxx_dl_data) == 12);

struct s5xxx_dl_verify {
	__le16 cmd;
	__le16 reserved;
	__le32 crc;
};

static_assert(sizeof(struct s5xxx_dl_verify) == 8);

/* Entry of the table of contents, of which the first describes the table */
struct s5xxx_toc_entry {
	char name[12];
	__le32 offset;
	__le32 load_addr;
	__le32 size;
	__le32 crc;
	__le32 misc;
};

static_assert(sizeof(struct s5xxx_toc_entry) == 32);

/* The bootloader adds text after this and extends @len line by line */
struct s5xxx_crash_hdr {
	char magic[8];
	__le32 reserved[2];
	__le32 len;
};

static_assert(sizeof(struct s5xxx_crash_hdr) == 20);

static const char * const s5300_files[S5XXX_NUM_FILES] = {
	[S5XXX_FILE_MODEM] = "samsung/s5300/modem/images/default/modem.bin",
	[S5XXX_FILE_HANDOVER] = "samsung/s5300/handover.bin",
	[S5XXX_FILE_NV_NORMAL] = "samsung/s5300/efs/nv_normal.bin",
	[S5XXX_FILE_NV_PROTECTED] = "samsung/s5300/efs/nv_protected.bin",
	[S5XXX_FILE_REPLAY] = "samsung/s5300/replay_region.bin",
	[S5XXX_FILE_GNSS] = "samsung/s5300/kepler.bin",
	[S5XXX_FILE_GNSS_CONFIG] = "samsung/s5300/kepler_config.bin",
};

static const struct s5xxx_section s5300_sections[] = {
	{ .name = NULL },
	{ .name = "MAIN", .verify = true },
	{ .name = "VSS" },
	{ .name = "APM" },
	{ .name = "NV_NORM", .file = S5XXX_FILE_NV_NORMAL },
	{ .name = "NV_PROT", .file = S5XXX_FILE_NV_PROTECTED },
	{ .name = "REPLAY", .file = S5XXX_FILE_REPLAY, .optional = true },
};

const struct s5xxx_variant s5300_variant = {
	.files = s5300_files,
	.sections = s5300_sections,
	.num_sections = ARRAY_SIZE(s5300_sections),
	.doorbell = 0x60000,
};

static const char * const s5400_files[S5XXX_NUM_FILES] = {
	[S5XXX_FILE_MODEM] = "samsung/s5400/modem/images/default/modem.bin",
	[S5XXX_FILE_HANDOVER] = "samsung/s5400/handover.bin",
	[S5XXX_FILE_NV_NORMAL] = "samsung/s5400/efs/nv_normal.bin",
	[S5XXX_FILE_NV_PROTECTED] = "samsung/s5400/efs/nv_protected.bin",
	[S5XXX_FILE_REPLAY] = "samsung/s5400/replay_region.bin",
	[S5XXX_FILE_GNSS] = "samsung/s5400/kepler.bin",
	[S5XXX_FILE_GNSS_CONFIG] = "samsung/s5400/kepler_config.bin",
	[S5XXX_FILE_RF_CONFIG] = "samsung/s5400/rf_cfg.bin",
};

static const struct s5xxx_section s5400_sections[] = {
	{ .name = NULL },
	{ .name = "PSP" },
	{ .name = "MAIN", .verify = true },
	{ .name = "APM" },
	{ .name = "VSS" },
	{ .name = "DBGCORE" },
	{ .name = "RF_CFG", .file = S5XXX_FILE_RF_CONFIG },
	{ .name = "NV_NORM", .file = S5XXX_FILE_NV_NORMAL },
	{ .name = "NV_PROT", .file = S5XXX_FILE_NV_PROTECTED },
	{ .name = "REPLAY", .file = S5XXX_FILE_REPLAY, .optional = true },
};

const struct s5xxx_variant s5400_variant = {
	.files = s5400_files,
	.sections = s5400_sections,
	.num_sections = ARRAY_SIZE(s5400_sections),
	.bl1_size = 0xb400,
};

/*
 * The main image is large, so the callers read it and the settings in parts.
 * The GNSS image is read at once. The firmware loader does not cache any of
 * these for a system sleep.
 */
int s5xxx_read_file(struct s5xxx_modem *sm, enum s5xxx_file file, void *buf,
		    size_t size, size_t offset)
{
	const char *name = sm->variant->files[file];
	const struct firmware *fw;
	int ret;

	if (file == S5XXX_FILE_GNSS)
		ret = request_firmware_into_buf(&fw, name, sm->dev, buf, size);
	else
		ret = request_partial_firmware_into_buf(&fw, name, sm->dev, buf,
							size, offset);
	if (ret) {
		dev_err(sm->dev, "Cannot read %s at %zu: %d\n", name, offset,
			ret);
		return ret;
	}

	ret = fw->size;
	release_firmware(fw);

	return ret;
}

/* Returns -ENOENT without a message if there is no such file */
int s5xxx_request_optional(struct s5xxx_modem *sm, enum s5xxx_file file,
			   const struct firmware **fw)
{
	const char *name = sm->variant->files[file];
	int ret;

	ret = request_firmware_direct(fw, name, sm->dev);
	if (ret && ret != -ENOENT)
		dev_err(sm->dev, "Cannot read %s: %d\n", name, ret);

	return ret;
}

static struct s5xxx_toc_entry *s5xxx_read_toc(struct s5xxx_modem *sm)
{
	int ret;

	struct s5xxx_toc_entry *toc __free(kfree) =
		kzalloc(TOC_MAX_SIZE, GFP_KERNEL);
	if (!toc)
		return ERR_PTR(-ENOMEM);

	ret = s5xxx_read_file(sm, S5XXX_FILE_MODEM, toc, TOC_MAX_SIZE, 0);
	if (ret < 0)
		return ERR_PTR(ret);

	/* The size can include more, 16 bytes were seen after the last entry */
	if (strncmp(toc->name, "TOC", sizeof(toc->name)) ||
	    le32_to_cpu(toc->size) < sizeof(*toc) ||
	    le32_to_cpu(toc->size) > ret)
		return ERR_PTR(-EINVAL);

	return no_free_ptr(toc);
}

static const struct s5xxx_toc_entry *
s5xxx_find_section(const struct s5xxx_toc_entry *toc, const char *name)
{
	u32 num = le32_to_cpu(toc->size) / sizeof(*toc);
	u32 i;

	if (!name)
		return toc;

	for (i = 1; i < num; i++)
		if (!strncmp(toc[i].name, name, sizeof(toc[i].name)))
			return &toc[i];

	return NULL;
}

/* What the firmware has to know about the device, the driver does not use it */
static int s5xxx_write_handover(struct s5xxx_modem *sm)
{
	u8 handover[S5XXX_IPC_HANDOVER_SIZE];
	int ret;

	ret = s5xxx_read_file(sm, S5XXX_FILE_HANDOVER, handover,
			      sizeof(handover), 0);
	if (ret >= 0 && ret < sizeof(handover))
		ret = -EINVAL;
	if (ret < 0) {
		dev_err(sm->dev, "Failed to load the handover block: %d\n",
			ret);
		return ret;
	}

	memcpy_toio(sm->ipc + S5XXX_IPC_HANDOVER, handover, sizeof(handover));

	return 0;
}

static void s5xxx_clear_boot_status(struct s5xxx_modem *sm)
{
	writel(0, sm->boot + S5XXX_BOOT_STAGE);
	memset_io(sm->boot + S5XXX_BOOT_STATUS_START, 0,
		  S5XXX_BOOT_STATUS_END - S5XXX_BOOT_STATUS_START);
}

/* The memory still has what was there before the modem was reset */
static int s5xxx_init_memory(struct s5xxx_modem *sm)
{
	s5xxx_clear_boot_status(sm);

	writel(S5XXX_IPC_SRINFO, sm->ipc + S5XXX_IPC_SRINFO_OFFSET);
	writel(S5XXX_IPC_CAP, sm->ipc + S5XXX_IPC_CAP_OFFSET);
	memset_io(sm->ipc + S5XXX_IPC_CAP, 0, S5XXX_IPC_CAP_SIZE);
	writel(0, sm->ipc + S5XXX_IPC_AP2CP_MSG);
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_MSG);
	writel(S5XXX_STATUS_AP_ONLINE | S5XXX_STATUS_AP_ACTIVE |
	       S5XXX_STATUS_LINK_SLEEP, sm->ipc + S5XXX_IPC_AP2CP_STATUS);
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_STATUS);

	s5xxx_net_setup_rings(sm);
	s5xxx_rings_reset(sm, S5XXX_IPC_MAGIC_BOOT);

	return s5xxx_write_handover(sm);
}

static int s5xxx_boot_rom_load(struct s5xxx_modem *sm, const void *data,
			       u32 size, u32 done)
{
	phys_addr_t addr = sm->ipc_phys + S5XXX_IPC_BOOT_IMAGE;
	u32 stage;
	int ret;

	memcpy_toio(sm->ipc + S5XXX_IPC_BOOT_IMAGE, data, size);
	writel(lower_32_bits(addr), sm->boot + S5XXX_BOOT_IMG_ADDR_LO);
	writel(upper_32_bits(addr), sm->boot + S5XXX_BOOT_IMG_ADDR_HI);
	writel(size, sm->boot + S5XXX_BOOT_IMG_SIZE);

	ret = s5xxx_ring_doorbell(sm, S5XXX_DB_MSG);
	if (ret)
		return ret;

	ret = readl_poll_timeout(sm->boot + S5XXX_BOOT_STAGE, stage,
				 stage == done, BOOT_POLL_US, BOOT_TIMEOUT_US);
	if (ret)
		dev_err(sm->dev, "Boot ROM stopped at stage %#x, error %#x\n",
			stage, readl(sm->boot + S5XXX_BOOT_ERR_REPORT));

	return ret;
}

static int s5xxx_load_bootloader(struct s5xxx_modem *sm,
				 const struct s5xxx_toc_entry *toc)
{
	const struct s5xxx_toc_entry *entry = s5xxx_find_section(toc, "BOOT");
	u32 bl1_size = sm->variant->bl1_size;
	u32 size;
	int ret;

	if (!entry) {
		dev_err(sm->dev, "Missing BOOT section\n");
		return -ENOENT;
	}

	size = le32_to_cpu(entry->size);
	if (size <= bl1_size ||
	    size > S5XXX_IPC_SRINFO - S5XXX_IPC_BOOT_IMAGE)
		return -EINVAL;

	void *data __free(kvfree) = kvmalloc(size, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	ret = s5xxx_read_file(sm, S5XXX_FILE_MODEM, data, size,
			      le32_to_cpu(entry->offset));
	if (ret < 0)
		return ret;
	if (ret < size)
		return -EINVAL;

	if (!bl1_size)
		return s5xxx_boot_rom_load(sm, data, size,
					   S5XXX_BOOT_STAGE_BL1_DONE);

	ret = s5xxx_boot_rom_load(sm, data, bl1_size,
				  S5XXX_BOOT_STAGE_BL1_DONE);
	if (ret)
		return ret;

	return s5xxx_boot_rom_load(sm, data + bl1_size, size - bl1_size,
				   S5XXX_BOOT_STAGE_DONE);
}

/* Read a part of a section, and fill up what an optional file does not have */
static int s5xxx_read_section(struct s5xxx_modem *sm,
			      const struct s5xxx_section *section, void *data,
			      u32 len, size_t offset)
{
	const struct firmware *fw;
	int ret;

	if (!section->optional) {
		ret = s5xxx_read_file(sm, section->file, data, len, offset);
		if (ret < 0)
			return ret;

		return ret < len ? -EINVAL : 0;
	}

	memset(data, 0, len);
	ret = s5xxx_request_optional(sm, section->file, &fw);
	if (ret)
		return ret == -ENOENT ? 0 : ret;

	if (offset < fw->size)
		memcpy(data, fw->data + offset,
		       min_t(size_t, len, fw->size - offset));
	release_firmware(fw);

	return 0;
}

static int s5xxx_load_section(struct s5xxx_modem *sm, unsigned int num,
			      const struct s5xxx_section *section,
			      const struct s5xxx_toc_entry *entry)
{
	struct s5xxx_ring *ring = &sm->rings[S5XXX_RING_RAW];
	struct s5xxx_dl_verify cmd_verify = {
		.cmd = cpu_to_le16(DL_CMD(DL_SECTION_VERIFY, num)),
		.crc = entry->crc,
	};
	__le32 start = cpu_to_le32(DL_CMD(DL_SECTION_START, num));
	__le32 end = cpu_to_le32(DL_CMD(DL_SECTION_END, num));
	u32 data_cmd = DL_CMD(DL_SECTION_DATA, num);
	u32 size = le32_to_cpu(entry->size);
	size_t base = 0;
	u32 offset;
	u32 pos;
	u32 len;
	int ret;

	struct s5xxx_dl_data *chunk __free(kfree) =
		kmalloc_flex(*chunk, data, DL_CHUNK_SIZE);
	if (!chunk)
		return -ENOMEM;

	void *buf __free(kvfree) = kvmalloc(min(size, DL_READ_SIZE),
					    GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (section->file == S5XXX_FILE_MODEM)
		base = le32_to_cpu(entry->offset);
	if (size > SIZE_MAX - base)
		return -EOVERFLOW;

	ret = s5xxx_ring_send_boot(ring, &sm->boot_seq, &start, sizeof(start),
				   DL_REPLY(DL_CMD(DL_SECTION_START, num)),
				   false);
	if (ret)
		return ret;

	for (offset = 0; offset < size; offset += len) {
		len = min_t(u32, size - offset, DL_CHUNK_SIZE);
		pos = offset % DL_READ_SIZE;

		if (!pos) {
			ret = s5xxx_read_section(sm, section, buf,
						 min(size - offset,
						     DL_READ_SIZE),
						 base + offset);
			if (ret)
				return ret;
		}

		chunk->cmd = cpu_to_le16(data_cmd);
		chunk->len = cpu_to_le16(len + sizeof(chunk->total) +
					 sizeof(chunk->offset));
		chunk->total = cpu_to_le32(size);
		chunk->offset = cpu_to_le32(offset);
		memcpy(chunk->data, buf + pos, len);

		ret = s5xxx_ring_send_boot(ring, &sm->boot_seq, chunk,
					   struct_size(chunk, data, len),
					   DL_REPLY(data_cmd), false);
		if (ret)
			return ret;
	}

	if (section->verify) {
		ret = s5xxx_ring_send_boot(ring, &sm->boot_seq, &cmd_verify,
					   sizeof(cmd_verify),
					   DL_CMD(DL_VERIFY_REPLY, num),
					   false);
		if (ret)
			return ret;
	}

	return s5xxx_ring_send_boot(ring, &sm->boot_seq, &end, sizeof(end),
				    DL_REPLY(DL_CMD(DL_SECTION_END, num)),
				    false);
}

static int s5xxx_load_firmware(struct s5xxx_modem *sm,
			       const struct s5xxx_toc_entry *toc)
{
	struct s5xxx_ring *ring = &sm->rings[S5XXX_RING_RAW];
	__le32 finish = cpu_to_le32(DL_FINISH);
	const struct s5xxx_toc_entry *entry;
	unsigned int i;
	int ret;

	for (i = 0; i < sm->variant->num_sections; i++) {
		const struct s5xxx_section *section = &sm->variant->sections[i];

		entry = s5xxx_find_section(toc, section->name);
		ret = entry ? s5xxx_load_section(sm, i + 1, section, entry) :
			      -ENOENT;
		if (ret) {
			dev_err(sm->dev, "Failed to load section %s: %d\n",
				section->name ?: "TOC", ret);
			return ret;
		}
	}

	return s5xxx_ring_send_boot(ring, &sm->boot_seq, &finish,
				    sizeof(finish), DL_REPLY(DL_FINISH), true);
}

static int s5xxx_read_crash(struct s5xxx_modem *sm)
{
	void __iomem *base = sm->ipc + S5XXX_IPC_SRINFO;
	void __iomem *len_reg = base + offsetof(struct s5xxx_crash_hdr, len);
	struct s5xxx_crash_hdr hdr;
	unsigned long timeout;
	void *data;
	u32 magic;
	u32 last;
	u32 len;
	int ret;

	ret = readl_poll_timeout(base, magic, magic, CRASH_POLL_US,
				 CRASH_TIMEOUT_US);
	if (ret)
		return ret;

	ret = readl_poll_timeout(len_reg, len, len, CRASH_POLL_US,
				 CRASH_TIMEOUT_US);
	if (ret)
		return ret;

	/* Nothing marks the end of the text, so wait for a stable length */
	timeout = jiffies + usecs_to_jiffies(CRASH_TIMEOUT_US);
	do {
		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;

		last = len;
		fsleep(CRASH_POLL_US);
		len = readl(len_reg);
	} while (!len || len != last);

	memcpy_fromio(&hdr, base, sizeof(hdr));
	if (strncmp(hdr.magic, "SRINFO", sizeof(hdr.magic)) ||
	    len > S5XXX_IPC_GNSS - S5XXX_IPC_SRINFO - sizeof(hdr))
		return -EINVAL;

	data = vmalloc(len);
	if (!data)
		return -ENOMEM;
	memcpy_fromio(data, base + sizeof(hdr), len);
	dev_coredumpv(sm->dev, data, len, GFP_KERNEL);

	return 0;
}

/*
 * After the warm reset the bootloader decodes the state of the crashed firmware
 * instead of asking for a new one. The modem has to be reset once more then.
 */
int s5xxx_coredump(struct s5xxx_modem *sm)
{
	int ret;

	struct s5xxx_toc_entry *toc __free(kfree) = s5xxx_read_toc(sm);
	if (IS_ERR(toc))
		return PTR_ERR(toc);

	ret = s5xxx_reset(sm, sm->dump_reset);
	if (ret)
		return ret;

	s5xxx_clear_boot_status(sm);
	memset_io(sm->ipc + S5XXX_IPC_SRINFO, 0,
		  sizeof(struct s5xxx_crash_hdr));
	writel(S5XXX_IPC_MAGIC_BOOT, sm->ipc + S5XXX_IPC_MAGIC);

	ret = s5xxx_load_bootloader(sm, toc);
	if (ret)
		return ret;
	writel(0, sm->boot + S5XXX_BOOT_STAGE);

	ret = s5xxx_link_renew(sm);
	if (ret)
		return ret;

	return s5xxx_read_crash(sm);
}

/* Boot a modem that has been reset, up to the command PHONE_START */
int s5xxx_boot(struct s5xxx_modem *sm)
{
	int ret;

	struct s5xxx_toc_entry *toc __free(kfree) = s5xxx_read_toc(sm);
	if (IS_ERR(toc)) {
		ret = PTR_ERR(toc);
		dev_err(sm->dev, "Failed to load the firmware: %d\n", ret);
		return ret;
	}

	sm->boot_seq = 0;

	ret = s5xxx_init_memory(sm);
	if (ret)
		return ret;

	ret = s5xxx_load_bootloader(sm, toc);
	if (ret) {
		dev_err(sm->dev, "Failed to load the bootloader: %d\n", ret);
		return ret;
	}

	writel(0, sm->boot + S5XXX_BOOT_STAGE);

	ret = s5xxx_link_renew(sm);
	if (ret) {
		dev_err(sm->dev, "Failed to renew the link: %d\n", ret);
		return ret;
	}

	ret = s5xxx_load_firmware(sm, toc);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&sm->started,
					 msecs_to_jiffies(START_TIMEOUT_MS))) {
		dev_err(sm->dev, "The firmware did not start\n");
		return -ETIMEDOUT;
	}

	return 0;
}
