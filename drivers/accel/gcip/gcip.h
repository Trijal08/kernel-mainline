/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * What the firmware of Google's coprocessors (the EdgeTPU, the GXP DSP) has
 * in common: signed images with an image config, the kernel control
 * interface's (KCI) messages, and the ring the firmware logs to.
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __GCIP_H__
#define __GCIP_H__

#include <linux/bits.h>
#include <linux/pm_qos.h>
#include <linux/sizes.h>
#include <linux/types.h>

struct clk;
struct device;
struct devfreq;
struct firmware;

/* KCI commands */
#define GCIP_KCI_MAP_LOG_BUFFER		2
#define GCIP_KCI_MAP_TRACE_BUFFER	5
#define GCIP_KCI_SHUTDOWN		7
#define GCIP_KCI_EXCHANGE_INFO		11
#define GCIP_KCI_ALLOCATE_VMBOX		15
#define GCIP_KCI_RELEASE_VMBOX		16
#define GCIP_KCI_SET_DEVICE_PROPERTIES	22
#define GCIP_KCI_RKCI_ACK		256

/*
 * A response with this bit in its sequence number is a request from the
 * firmware
 */
#define GCIP_KCI_RKCI			BIT_ULL(63)
/* The firmware asks for minimum bus rates: INT and MIF in MHz, or all ones */
#define GCIP_RKCI_PM_QOS_BTS		3

struct gcip_kci_cmd {
	u64 seq;
	u16 code;
	u16 reserved[3];
	u64 addr;
	u32 size;
	u32 flags;
} __packed;

struct gcip_kci_resp {
	u64 seq;
	u16 code;
	u16 value;
	u32 retval;
} __packed;

/* What the firmware reports for GCIP_KCI_EXCHANGE_INFO */
struct gcip_fw_info {
	u64 build_time;
	u32 flavor;
	u32 changelist;
	u32 spare[10];
} __packed;

/* The firmware flavors: bootloader, test, production, custom */
#define GCIP_FW_FLAVOR_MAX		4

/**
 * gcip_queue_inc() - the circular-queue index after @index
 * @index: an index, with its wrap bit
 * @size: elements in the queue
 * @wrap: the wrap bit, which tells a full queue from an empty one
 */
static inline u32 gcip_queue_inc(u32 index, u32 size, u32 wrap)
{
	u32 next = (index & (wrap - 1)) + 1;

	return next >= size ? (index & wrap) ^ wrap : (index & wrap) | next;
}

/*
 * Signed images: a 4 KiB header the GSA checks the body against, then the body
 */
#define GCIP_IMAGE_HEADER_SIZE		SZ_4K

/**
 * struct gcip_image - what an image's header says
 * @body: the body
 * @size: its size
 * @base: where it runs
 * @max_size: the most it may take there
 * @versions: its version and those of its interfaces
 * @config: the image config, for fields of one coprocessor's own
 */
struct gcip_image {
	const u8 *body;
	size_t size;
	u32 base;
	u32 max_size;
	u32 versions[4];
	const u8 *config;
};

int gcip_image_parse(const struct firmware *fw, u32 magic,
		     struct gcip_image *img);

/**
 * struct gcip_bus - the bus rates a coprocessor's firmware asks for
 * @mif: the memory bus, if the device votes on it
 * @mif_req: that vote
 * @int_clk: the interconnect clock its traffic runs on, if it can vote
 * @int_idle: that clock's rate when the firmware asks for nothing
 */
struct gcip_bus {
	struct devfreq *mif;
	struct dev_pm_qos_request mif_req;
	struct clk *int_clk;
	unsigned long int_idle;
};

int gcip_bus_init(struct device *dev, struct gcip_bus *bus);
void gcip_bus_set(struct gcip_bus *bus, s32 int_khz, s32 mif_khz);
void gcip_bus_rkci(struct gcip_bus *bus, u32 value);

void gcip_log_init(void *log, size_t size);
void gcip_log_print(struct device *dev, void *log, size_t size,
		    const char *who);

#endif /* __GCIP_H__ */
