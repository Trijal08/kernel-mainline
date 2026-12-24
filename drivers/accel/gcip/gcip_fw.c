// SPDX-License-Identifier: GPL-2.0-only
/*
 * What the firmware of Google's coprocessors has in common
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "gcip.h"

#define IMAGE_MAGIC_OFFSET		0x400
#define IMAGE_GENERATION_OFFSET		0x404
#define IMAGE_CONFIG_GEN1		0x560
#define IMAGE_CONFIG_GEN2		0x580

/* Image config fields, from its start */
#define CFG_FIRMWARE_BASE		0x04
#define CFG_FIRMWARE_SIZE		0x08
#define CFG_FIRMWARE_VERSIONS		0x0c

/**
 * gcip_image_parse() - read a signed image's header
 * @fw: the image
 * @magic: what the coprocessor's images carry after the signature
 * @img: what the header says
 *
 * Return: 0 on success, or -EINVAL if @fw is not such an image.
 */
int gcip_image_parse(const struct firmware *fw, u32 magic,
		     struct gcip_image *img)
{
	const u8 *cfg;
	int i;

	if (fw->size <= GCIP_IMAGE_HEADER_SIZE ||
	    get_unaligned_le32(fw->data + IMAGE_MAGIC_OFFSET) != magic)
		return -EINVAL;

	cfg = fw->data +
	      (get_unaligned_le32(fw->data + IMAGE_GENERATION_OFFSET) ?
		       IMAGE_CONFIG_GEN2 :
		       IMAGE_CONFIG_GEN1);
	img->config = cfg;
	img->body = fw->data + GCIP_IMAGE_HEADER_SIZE;
	img->size = fw->size - GCIP_IMAGE_HEADER_SIZE;
	img->base = get_unaligned_le32(cfg + CFG_FIRMWARE_BASE);
	img->max_size = get_unaligned_le32(cfg + CFG_FIRMWARE_SIZE);
	for (i = 0; i < ARRAY_SIZE(img->versions); i++)
		img->versions[i] =
			get_unaligned_le32(cfg + CFG_FIRMWARE_VERSIONS + 4 * i);

	return img->size <= img->max_size ? 0 : -EINVAL;
}
EXPORT_SYMBOL_GPL(gcip_image_parse);

/* The ring the firmware logs to, after a 128-byte header */
struct log_header {
	u32 head;
	u32 size;
	u32 reserved0[14];
	u32 tail;
	u32 dropped;
	u32 reserved1[14];
} __packed;

struct log_entry {
	s16 code;
	u16 length;
	u64 timestamp;
	u16 crc16;
} __packed;

/* Copy @len bytes out of the ring from its head, wrapping */
static void log_copy(struct log_header *log, u32 size, void *dst, u32 len)
{
	u32 first = min(len, size - log->head);
	u8 *ring = (u8 *)(log + 1);

	memcpy(dst, ring + log->head, first);
	memcpy(dst + first, ring, len - first);
	log->head = (log->head + len) % size;
}

/**
 * gcip_log_init() - make a ring the firmware can log to
 * @log: the ring, its header first
 * @size: its size, header included
 */
void gcip_log_init(void *log, size_t size)
{
	struct log_header *hdr = log;

	memset(hdr, 0, sizeof(*hdr));
	hdr->size = size;
}
EXPORT_SYMBOL_GPL(gcip_log_init);

/**
 * gcip_log_print() - print what the firmware logged since last time
 * @dev: the coprocessor
 * @log: the log, its header first
 * @size: its size, header included
 * @who: what to prefix the lines with
 */
void gcip_log_print(struct device *dev, void *log, size_t size, const char *who)
{
	struct log_header *hdr = log;
	struct log_entry entry;
	char text[256];
	u32 ring;

	ring = size - sizeof(*hdr);

	while (hdr->head != hdr->tail && hdr->head < ring && hdr->tail < ring) {
		log_copy(hdr, ring, &entry, sizeof(entry));
		if (!entry.length || entry.length > ring - sizeof(entry)) {
			hdr->head = hdr->tail;
			break;
		}
		if (entry.length >= sizeof(text)) {
			hdr->head = (hdr->head + entry.length) % ring;
			continue;
		}
		log_copy(hdr, ring, text, entry.length);
		text[entry.length] = '\0';
		dev_info(dev, "%s: %s", who, strim(text));
	}
}
EXPORT_SYMBOL_GPL(gcip_log_print);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Firmware interface of Google's coprocessors");
MODULE_LICENSE("GPL");
