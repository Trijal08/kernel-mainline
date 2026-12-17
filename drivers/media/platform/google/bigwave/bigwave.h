/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google BigWave video decoder
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#ifndef _BIGWAVE_H_
#define _BIGWAVE_H_

#include <linux/clk.h>
#include <linux/interconnect.h>
#include <linux/mutex.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>

#include "bigwave-av1-cdf.h"

/* All that can be referred to, and the one being decoded */
#define BIGWAVE_AV1_NUM_FRAMES		(V4L2_AV1_TOTAL_REFS_PER_FRAME + 1)

struct bigwave_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	/* Serializes ioctls and the queues */
	struct mutex vdev_lock;
	void __iomem *regs;
	struct clk *clk;
	struct icc_path *memory;
	u32 memory_bw;
	struct delayed_work watchdog_work;
};

struct bigwave_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	unsigned long attrs;
};

struct bigwave_av1_ctrls {
	const struct v4l2_ctrl_av1_sequence *sequence;
	const struct v4l2_ctrl_av1_tile_group_entry *tile_group_entry;
	const struct v4l2_ctrl_av1_frame *frame;
	const struct v4l2_ctrl_av1_film_grain *film_grain;
};

/**
 * struct bigwave_av1_frame - what is kept of a frame for later ones
 *
 * @rec:		The compressed picture, its index and its motion vectors.
 * @cdf:		The probabilities it ended with.
 * @index_offset:	Where the index is.
 * @mvs_offset:		Where the motion vectors and the map of segments are.
 * @timestamp:		By which it is found.
 * @used:		Whether there is a frame in here.
 * @intra:		Whether it has no motion vectors.
 * @compressed:		Whether the picture really is compressed.
 * @width:		Upscaled width.
 * @height:		Height.
 * @mi_cols:		Width before upscaling, in units of four pixels.
 * @mi_rows:		Height, in units of four pixels.
 * @order_hint:		Its place in the order of display.
 * @order_hints:	Those of its own references.
 */
struct bigwave_av1_frame {
	struct bigwave_buf rec;
	struct bigwave_buf cdf;
	size_t index_offset;
	size_t mvs_offset;
	u64 timestamp;
	bool used;
	bool intra;
	bool compressed;
	u32 width;
	u32 height;
	u32 mi_cols;
	u32 mi_rows;
	u32 order_hint;
	u32 order_hints[V4L2_AV1_TOTAL_REFS_PER_FRAME];
};

/**
 * struct bigwave_av1_ctx - state of the AV1 decoder
 *
 * @ctrls:		Controls of the frame being decoded.
 * @frames:		Everything that may be a reference, and the current frame.
 * @refs:		The references of the current frame, in their order.
 * @primary:		The one that the current frame inherits from, if any.
 * @cur:		The current frame.
 * @regs:		What will be written to the registers.
 * @cdf_default:	Probabilities for frames that do not inherit any.
 * @cdf_unused:		Where they go if the stream does not want them kept.
 * @tile_info:		Size and position of the tiles.
 * @tile_cols:		Used along the edges of tile columns.
 * @lines:		Used along the edges of tiles.
 * @ref_table:		Further description of the references.
 * @global_model:	Global motion.
 * @film_grain:		Film grain.
 */
struct bigwave_av1_ctx {
	struct bigwave_av1_ctrls ctrls;
	struct bigwave_av1_frame frames[BIGWAVE_AV1_NUM_FRAMES];
	struct bigwave_av1_frame *refs[V4L2_AV1_REFS_PER_FRAME];
	struct bigwave_av1_frame *primary;
	struct bigwave_av1_frame *cur;
	u32 *regs;
	struct bigwave_buf cdf_default;
	struct bigwave_buf cdf_unused;
	struct bigwave_buf tile_info;
	struct bigwave_buf tile_cols;
	struct bigwave_buf lines;
	struct bigwave_buf ref_table;
	struct bigwave_buf global_model;
	struct bigwave_buf film_grain;
};

struct bigwave_ctx {
	struct v4l2_fh fh;
	struct bigwave_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;
	struct v4l2_pix_format_mplane coded_fmt;
	struct v4l2_pix_format_mplane decoded_fmt;
	int bit_depth;
	struct bigwave_av1_ctx av1;
};

/*
 * Round2() of the AV1 specification. Halves always go up, while
 * DIV_ROUND_CLOSEST() would take those of negative numbers down.
 */
static inline s64 bigwave_av1_round2(s64 val, unsigned int n)
{
	return n ? (val + (1LL << (n - 1))) >> n : val;
}

static inline struct bigwave_ctx *file_to_bigwave_ctx(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct bigwave_ctx, fh);
}

static inline void *bigwave_get_ctrl(struct bigwave_ctx *ctx, u32 id)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl, id);

	return ctrl ? ctrl->p_cur.p : NULL;
}

void bigwave_start(struct bigwave_ctx *ctx, const u32 *regs, u32 pixels);

int bigwave_av1_init(struct bigwave_ctx *ctx);
void bigwave_av1_exit(struct bigwave_ctx *ctx);
int bigwave_av1_run(struct bigwave_ctx *ctx);

#endif /* _BIGWAVE_H_ */
