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

/*
 * A tile is no wider than 8 superblocks, so there are at most 8 for 4096 pixels
 */
#define BIGWAVE_ENC_MAX_TILES		8
#define BIGWAVE_ENC_MAX_WIDTH		4096

/* All that can be referred to, and the one being decoded */
#define BIGWAVE_AV1_NUM_FRAMES		(V4L2_AV1_TOTAL_REFS_PER_FRAME + 1)

/**
 * struct bigwave_perf - a clock rate and memory bandwidth for a workload
 * @pixels:	pixels a second that this rate keeps up with
 * @rate:	clock rate in Hz
 * @avg:	average memory bandwidth in kB/s
 * @peak:	peak memory bandwidth in kB/s
 */
struct bigwave_perf {
	u32 pixels;
	unsigned long rate;
	u32 avg;
	u32 peak;
};

/**
 * struct bigwave_variant - what differs between SoCs
 * @perf:	rates and bandwidths, by increasing workload; the last for any
 * @num_perf:	number of @perf entries
 */
struct bigwave_variant {
	const struct bigwave_perf *perf;
	unsigned int num_perf;
};

struct bigwave_dev {
	struct device *dev;
	const struct bigwave_variant *variant;
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct video_device enc_vdev;
	struct v4l2_m2m_dev *m2m_dev;
	/* Serializes ioctls and the queues */
	struct mutex vdev_lock;
	void __iomem *regs;
	struct clk *clk;
	struct icc_path *memory;
	u32 memory_bw;
	struct delayed_work watchdog_work;
	u32 irq_status;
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
 * @rec:           The compressed picture, its index and its motion vectors.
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
 * @frames:                Everything that may be a reference, and the current
 * frame.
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

/**
 * struct bigwave_enc_slot - a frame the encoder may refer to
 *
 * @rec:		The reconstructed picture.
 * @index:		The index of its compressed lines.
 * @mvs:		Its motion vectors.
 * @info:		What else is kept of its blocks.
 * @intra:		Whether it has no motion vectors.
 */
struct bigwave_enc_slot {
	struct bigwave_buf rec;
	struct bigwave_buf index;
	struct bigwave_buf mvs;
	struct bigwave_buf info;
	bool intra;
};

/**
 * struct bigwave_av1_enc - state of the AV1 encoder
 *
 * @slots:		The frame being encoded and the one before.
 * @cdfs:		Probabilities, one set going in and one coming out.
 * @stats:		Statistics it writes, which nobody reads.
 * @zero:		Read but never written, and always zero.
 * @tile_cols:		Used along the edges of tile columns.
 * @lines:		Used along the edges of tiles.
 * @ref_table:		Further description of the reference.
 * @regs:		What will be written to the registers.
 * @frame_num:		Frames encoded since the last key frame.
 * @order_hint:		Its place in the order of display.
 * @qidx:		Quantizer index of the frame being encoded.
 * @qidx_inter:		Where rate control has got to for inter frames.
 * @key:		Whether the frame being encoded is a key frame.
 * @tile_cols_log2:	How tiles are signaled.
 * @num_tiles:		How many columns of tiles there are.
 * @tile_start:		Where each begins, in superblocks.
 * @uniform:		Whether that comes out of uniform spacing.
 * @header_len:		What comes before the tiles in the coded buffer.
 * @size_pos:		Where in that the size of the frame OBU goes.
 * @tile_sizes:		What the hardware said it wrote for each tile.
 */
struct bigwave_av1_enc {
	struct bigwave_enc_slot slots[2];
	struct bigwave_buf cdfs[2];
	struct bigwave_buf stats;
	struct bigwave_buf zero;
	struct bigwave_buf tile_cols;
	struct bigwave_buf lines;
	struct bigwave_buf ref_table;
	u32 *regs;
	u32 frame_num;
	u32 order_hint;
	u32 qidx;
	u32 qidx_inter;
	bool key;
	u32 tile_cols_log2;
	u32 num_tiles;
	u32 tile_start[BIGWAVE_ENC_MAX_TILES + 1];
	bool uniform;
	u32 header_len;
	u32 size_pos;
	u32 tile_sizes[BIGWAVE_ENC_MAX_TILES];
};

/**
 * struct bigwave_enc_params - what the controls ask of the encoder
 *
 * @rc_mode:		One of enum v4l2_mpeg_video_bitrate_mode.
 * @bitrate:		Bits a second.
 * @quality:		From 1, the worst, to 100.
 * @gop_size:              Frames from one key frame to the next, 0 for only the
 * first.
 * @force_key:		Whether the next frame has to be a key frame.
 * @fps_num:		Frames a second, numerator,
 * @fps_den:		and denominator.
 */
struct bigwave_enc_params {
	u32 rc_mode;
	u32 bitrate;
	u32 quality;
	u32 gop_size;
	bool force_key;
	u32 fps_num;
	u32 fps_den;
};

struct bigwave_ctx {
	struct v4l2_fh fh;
	struct bigwave_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;
	struct v4l2_pix_format_mplane coded_fmt;
	struct v4l2_pix_format_mplane decoded_fmt;
	int bit_depth;
	bool is_encoder;
	u32 sequence_out;
	u32 sequence_cap;
	struct bigwave_enc_params params;
	union {
		struct bigwave_av1_ctx av1;
		struct bigwave_av1_enc enc;
	};
};

/*
 * Round2() of the AV1 specification, which rounds halves up for negative
 * numbers too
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
int bigwave_alloc(struct bigwave_dev *bw, struct bigwave_buf *buf, size_t size,
		  unsigned long attrs);
void bigwave_free(struct bigwave_dev *bw, struct bigwave_buf *buf);

int bigwave_enc_register(struct bigwave_dev *bw);
void bigwave_enc_unregister(struct bigwave_dev *bw);
void bigwave_enc_device_run(struct bigwave_ctx *ctx);
void bigwave_enc_job_done(struct bigwave_ctx *ctx, bool ok);

int bigwave_av1_enc_init(struct bigwave_ctx *ctx);
void bigwave_av1_enc_exit(struct bigwave_ctx *ctx);
int bigwave_av1_enc_run(struct bigwave_ctx *ctx, struct vb2_v4l2_buffer *src,
			struct vb2_v4l2_buffer *dst);
int bigwave_av1_enc_done(struct bigwave_ctx *ctx, struct vb2_v4l2_buffer *dst);

int bigwave_av1_init(struct bigwave_ctx *ctx);
void bigwave_av1_exit(struct bigwave_ctx *ctx);
int bigwave_av1_run(struct bigwave_ctx *ctx);

#endif /* _BIGWAVE_H_ */
