// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google BigWave AV1 decoding
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * References are kept compressed, in a way that only the hardware knows. What
 * it has decoded is written a second time, with film grain, for everyone else.
 *
 * Warped motion and super-resolution are from the Rockchip VPU981 decoder:
 * Copyright (c) 2023, Collabora
 */

#include <linux/bitops.h>
#include <linux/dma-mapping.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <media/videobuf2-dma-contig.h>

#include "bigwave.h"
#include "bigwave-av1-grain.h"
#include "bigwave-regs.h"

#define AV1_PRIMARY_REF_NONE		7
#define AV1_REF_SCALE_SHIFT		14
#define AV1_MAX_TILES			128
#define AV1_MFMV_STACK_SIZE		3

/* Memory is taken by the 64x64 block, whatever size the superblocks have */
#define BIGWAVE_SB_DIM			64
#define BIGWAVE_REC_SB_SIZE		8576
#define BIGWAVE_INDEX_SB_SIZE		16
#define BIGWAVE_MVS_SB_SIZE		1024
#define BIGWAVE_TILE_COL_SB_SIZE	2560

#define BIGWAVE_CDF_SIZE		SZ_16K
#define BIGWAVE_STREAM_ALIGN		32

/*
 * Tiles are described by their size in superblocks, in two bytes each, and by
 * where they begin and end in the stream.
 */
#define BIGWAVE_TILE_INFO_POS		0x100
#define BIGWAVE_TILE_INFO_END		0x500
#define BIGWAVE_TILE_INFO_SIZE		0x520

/*
 * What is needed above and left of a tile if there is more than one. These are
 * the sizes that downstream has, for frames that are up to this wide. Wider ones
 * get more in proportion.
 */
#define BIGWAVE_LINES_WIDTH		4096
#define BIGWAVE_LINE0			0
#define BIGWAVE_LINE8			0x0c0000
#define BIGWAVE_LINE1			0xa40000
#define BIGWAVE_LINE2			0xb00000
#define BIGWAVE_LINE5			0xb80000
#define BIGWAVE_LINE3			0xb90000
#define BIGWAVE_LINE4			0xb92000
#define BIGWAVE_LINE6			0xb9a000
#define BIGWAVE_LINES_SIZE		0xb9c000

/*
 * References are compressed with codes for the likeliest of eight modes, three
 * bits for each of them. Downstream orders them by how often they came up in
 * the frames before. Any order will do, as long as it is the same when the
 * frame is read.
 */
#define BIGWAVE_REC_ORDER_Y		0xfa831a
#define BIGWAVE_REC_ORDER_C		0xfac611

#define SUPERRES_NUM			8
#define SUPERRES_DENOM_MIN		(SUPERRES_NUM + 1)
#define SUPERRES_SUBPEL_BITS		14
#define SUPERRES_EXTRA_BITS		(SUPERRES_SUBPEL_BITS - 6)

#define DIV_LUT_PREC_BITS		14
#define DIV_LUT_BITS			8
#define WARP_PARAM_REDUCE_BITS		6
#define WARPEDMODEL_PREC_BITS		16

struct bigwave_av1_superres {
	bool is_scaled;
	int luma_step;
	int chroma_step;
	int init_luma_subpel_x;
	int init_chroma_subpel_x;
};

static const short div_lut[BIT(DIV_LUT_BITS) + 1] = {
	16384, 16320, 16257, 16194, 16132, 16070, 16009, 15948, 15888, 15828, 15768,
	15709, 15650, 15592, 15534, 15477, 15420, 15364, 15308, 15252, 15197, 15142,
	15087, 15033, 14980, 14926, 14873, 14821, 14769, 14717, 14665, 14614, 14564,
	14513, 14463, 14413, 14364, 14315, 14266, 14218, 14170, 14122, 14075, 14028,
	13981, 13935, 13888, 13843, 13797, 13752, 13707, 13662, 13618, 13574, 13530,
	13487, 13443, 13400, 13358, 13315, 13273, 13231, 13190, 13148, 13107, 13066,
	13026, 12985, 12945, 12906, 12866, 12827, 12788, 12749, 12710, 12672, 12633,
	12596, 12558, 12520, 12483, 12446, 12409, 12373, 12336, 12300, 12264, 12228,
	12193, 12157, 12122, 12087, 12053, 12018, 11984, 11950, 11916, 11882, 11848,
	11815, 11782, 11749, 11716, 11683, 11651, 11619, 11586, 11555, 11523, 11491,
	11460, 11429, 11398, 11367, 11336, 11305, 11275, 11245, 11215, 11185, 11155,
	11125, 11096, 11067, 11038, 11009, 10980, 10951, 10923, 10894, 10866, 10838,
	10810, 10782, 10755, 10727, 10700, 10673, 10645, 10618, 10592, 10565, 10538,
	10512, 10486, 10460, 10434, 10408, 10382, 10356, 10331, 10305, 10280, 10255,
	10230, 10205, 10180, 10156, 10131, 10107, 10082, 10058, 10034, 10010, 9986,
	9963,  9939,  9916,  9892,  9869,  9846,  9823,  9800,  9777,  9754,  9732,
	9709,  9687,  9664,  9642,  9620,  9598,  9576,  9554,  9533,  9511,  9489,
	9468,  9447,  9425,  9404,  9383,  9362,  9341,  9321,  9300,  9279,  9259,
	9239,  9218,  9198,  9178,  9158,  9138,  9118,  9098,  9079,  9059,  9039,
	9020,  9001,  8981,  8962,  8943,  8924,  8905,  8886,  8867,  8849,  8830,
	8812,  8793,  8775,  8756,  8738,  8720,  8702,  8684,  8666,  8648,  8630,
	8613,  8595,  8577,  8560,  8542,  8525,  8508,  8490,  8473,  8456,  8439,
	8422,  8405,  8389,  8372,  8355,  8339,  8322,  8306,  8289,  8273,  8257,
	8240,  8224,  8208,  8192,
};

static bool bigwave_av1_is_intra(const struct v4l2_ctrl_av1_frame *frame)
{
	return frame->frame_type == V4L2_AV1_KEY_FRAME ||
	       frame->frame_type == V4L2_AV1_INTRA_ONLY_FRAME;
}

static int bigwave_av1_get_relative_dist(const struct v4l2_ctrl_av1_sequence *sequence,
					 int a, int b)
{
	if (!sequence->order_hint_bits)
		return 0;

	return sign_extend32(a - b, sequence->order_hint_bits - 1);
}

static s64 bigwave_av1_round2_signed(s64 val, unsigned int n)
{
	return val < 0 ? -bigwave_av1_round2(-val, n) : bigwave_av1_round2(val, n);
}

static int bigwave_av1_resolve_divisor(u32 d, unsigned int *shift)
{
	unsigned int msb = ilog2(d);
	u32 e = d - BIT(msb);
	u32 f;

	if (msb > DIV_LUT_BITS)
		f = bigwave_av1_round2(e, msb - DIV_LUT_BITS);
	else
		f = e << (DIV_LUT_BITS - msb);

	*shift = msb + DIV_LUT_PREC_BITS;

	return div_lut[f];
}

static int bigwave_av1_reduce_warp_param(s64 param)
{
	return DIV_ROUND_CLOSEST((int)clamp(param, S16_MIN, S16_MAX),
				 1 << WARP_PARAM_REDUCE_BITS) * (1 << WARP_PARAM_REDUCE_BITS);
}

/* The setup shear process of the specification */
static void bigwave_av1_get_shear_params(const s32 *mat, int *alpha, int *beta,
					 int *gamma, int *delta)
{
	const int one = 1 << WARPEDMODEL_PREC_BITS;
	unsigned int shift;
	s64 y, v;

	*alpha = 0;
	*beta = 0;
	*gamma = 0;
	*delta = 0;

	if (mat[2] <= 0)
		return;

	y = bigwave_av1_resolve_divisor(mat[2], &shift);

	*alpha = bigwave_av1_reduce_warp_param((s64)mat[2] - one);
	*beta = bigwave_av1_reduce_warp_param(mat[3]);
	v = bigwave_av1_round2_signed((s64)mat[4] * one * y, shift);
	*gamma = bigwave_av1_reduce_warp_param(v);
	v = bigwave_av1_round2_signed((s64)mat[3] * mat[4] * y, shift);
	*delta = bigwave_av1_reduce_warp_param(mat[5] - one - v);
}

static bool bigwave_av1_is_lossless(const struct v4l2_ctrl_av1_frame *frame)
{
	const struct v4l2_av1_segmentation *segmentation = &frame->segmentation;
	const struct v4l2_av1_quantization *quantization = &frame->quantization;
	int i;

	for (i = 0; i < V4L2_AV1_MAX_SEGMENTS; i++) {
		int qindex = quantization->base_q_idx;

		if (segmentation->feature_enabled[i] &
		    V4L2_AV1_SEGMENT_FEATURE_ENABLED(V4L2_AV1_SEG_LVL_ALT_Q)) {
			qindex += segmentation->feature_data[i][V4L2_AV1_SEG_LVL_ALT_Q];
		}
		qindex = clamp(qindex, 0, 255);

		if (qindex ||
		    quantization->delta_q_y_dc ||
		    quantization->delta_q_u_dc ||
		    quantization->delta_q_u_ac ||
		    quantization->delta_q_v_dc ||
		    quantization->delta_q_v_ac)
			return false;
	}
	return true;
}

static int bigwave_av1_superres_step(int from, int to)
{
	return DIV_ROUND_CLOSEST(from << SUPERRES_SUBPEL_BITS, to);
}

static int bigwave_av1_superres_subpel_x(int from, int to, int step)
{
	int err = to * step - (from << SUPERRES_SUBPEL_BITS);
	int x = (-((to - from) << (SUPERRES_SUBPEL_BITS - 1)) + to / 2) / to;

	return (x + (1 << (SUPERRES_EXTRA_BITS - 1)) - err / 2) &
	       GENMASK(SUPERRES_SUBPEL_BITS - 1, 0);
}

static void bigwave_av1_get_superres(const struct v4l2_ctrl_av1_frame *frame,
				     struct bigwave_av1_superres *sr)
{
	int to = frame->upscaled_width;
	int from = to;

	if (frame->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES)
		from = max(DIV_ROUND_CLOSEST(to * SUPERRES_NUM, frame->superres_denom),
			   min(16, to));

	sr->is_scaled = from != to;
	if (!sr->is_scaled) {
		/* As downstream leaves them, they are not used */
		sr->luma_step = SUPERRES_SUBPEL_BITS;
		sr->chroma_step = SUPERRES_SUBPEL_BITS;
		sr->init_luma_subpel_x = 0;
		sr->init_chroma_subpel_x = 0;
		return;
	}

	sr->luma_step = bigwave_av1_superres_step(from, to);
	sr->init_luma_subpel_x = bigwave_av1_superres_subpel_x(from, to, sr->luma_step);

	from = DIV_ROUND_UP(from, 2);
	to = DIV_ROUND_UP(to, 2);
	sr->chroma_step = bigwave_av1_superres_step(from, to);
	sr->init_chroma_subpel_x = bigwave_av1_superres_subpel_x(from, to, sr->chroma_step);
}

static void bigwave_set(u32 *words, struct bigwave_field field, u32 val)
{
	u32 *word = words + field.pos / 32;
	unsigned int shift = field.pos % 32;
	u64 mask = GENMASK_ULL(field.width - 1, 0) << shift;
	u64 bits = ((u64)val << shift) & mask;

	word[0] = (word[0] & ~lower_32_bits(mask)) | lower_32_bits(bits);
	if (upper_32_bits(mask))
		word[1] = (word[1] & ~upper_32_bits(mask)) | upper_32_bits(bits);
}

static void bigwave_set_addr(u32 *regs, unsigned int reg, dma_addr_t addr)
{
	regs[reg - 1] = upper_32_bits(addr);
	regs[reg] = lower_32_bits(addr);
}

static int bigwave_alloc(struct bigwave_dev *bw, struct bigwave_buf *buf,
			 size_t size, unsigned long attrs)
{
	size = PAGE_ALIGN(size);
	if (buf->cpu && buf->size >= size)
		return 0;

	if (buf->cpu)
		dma_free_attrs(bw->dev, buf->size, buf->cpu, buf->dma, buf->attrs);

	buf->attrs = attrs;
	buf->size = size;
	buf->cpu = dma_alloc_attrs(bw->dev, size, &buf->dma, GFP_KERNEL, attrs);

	return buf->cpu ? 0 : -ENOMEM;
}

static void bigwave_free(struct bigwave_dev *bw, struct bigwave_buf *buf)
{
	if (buf->cpu)
		dma_free_attrs(bw->dev, buf->size, buf->cpu, buf->dma, buf->attrs);
	buf->cpu = NULL;
}

void bigwave_av1_exit(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	struct bigwave_dev *bw = ctx->dev;
	int i;

	for (i = 0; i < ARRAY_SIZE(hw->frames); i++) {
		bigwave_free(bw, &hw->frames[i].rec);
		bigwave_free(bw, &hw->frames[i].cdf);
		hw->frames[i].used = false;
	}

	bigwave_free(bw, &hw->cdf_default);
	bigwave_free(bw, &hw->cdf_unused);
	bigwave_free(bw, &hw->tile_info);
	bigwave_free(bw, &hw->tile_cols);
	bigwave_free(bw, &hw->lines);
	bigwave_free(bw, &hw->ref_table);
	bigwave_free(bw, &hw->global_model);
	bigwave_free(bw, &hw->film_grain);

	kfree(hw->regs);
	hw->regs = NULL;
}

int bigwave_av1_init(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	struct bigwave_dev *bw = ctx->dev;

	memset(hw, 0, sizeof(*hw));

	hw->regs = kcalloc(BIGWAVE_NUM_REGS, sizeof(*hw->regs), GFP_KERNEL);
	if (!hw->regs ||
	    bigwave_alloc(bw, &hw->cdf_default, BIGWAVE_CDF_SIZE, 0) ||
	    bigwave_alloc(bw, &hw->cdf_unused, BIGWAVE_CDF_SIZE, 0) ||
	    bigwave_alloc(bw, &hw->tile_info, BIGWAVE_TILE_INFO_SIZE, 0) ||
	    bigwave_alloc(bw, &hw->ref_table, BIGWAVE_REF_TABLE_SIZE, 0) ||
	    bigwave_alloc(bw, &hw->global_model, PAGE_SIZE, 0) ||
	    bigwave_alloc(bw, &hw->film_grain,
			  sizeof(struct bigwave_av1_film_grain), 0)) {
		bigwave_av1_exit(ctx);
		return -ENOMEM;
	}

	return 0;
}

static struct bigwave_av1_frame *
bigwave_find_frame(struct bigwave_av1_ctx *hw, u64 timestamp)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(hw->frames); i++)
		if (hw->frames[i].used && hw->frames[i].timestamp == timestamp)
			return &hw->frames[i];

	return NULL;
}

static struct bigwave_av1_frame *bigwave_av1_find_ref(struct bigwave_av1_ctx *hw, u8 ref)
{
	const struct v4l2_ctrl_av1_frame *frame = hw->ctrls.frame;
	s8 idx;

	if (ref >= V4L2_AV1_REFS_PER_FRAME)
		return NULL;

	idx = frame->ref_frame_idx[ref];
	if (idx < 0 || idx >= V4L2_AV1_TOTAL_REFS_PER_FRAME)
		return NULL;

	return bigwave_find_frame(hw, frame->reference_frame_ts[idx]);
}

/* A frame that nothing refers to any longer makes place for the new one. */
static struct bigwave_av1_frame *
bigwave_new_frame(struct bigwave_ctx *ctx, u64 timestamp)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_frame *frame = hw->ctrls.frame;
	struct bigwave_av1_frame *cur = NULL;
	unsigned int sb_cols, sb_rows;
	size_t rec_size, index_size;
	int i, j;

	for (i = 0; i < ARRAY_SIZE(hw->frames); i++) {
		struct bigwave_av1_frame *f = &hw->frames[i];
		bool used = false;

		for (j = 0; j < V4L2_AV1_TOTAL_REFS_PER_FRAME; j++)
			used |= f->used && f->timestamp == frame->reference_frame_ts[j];

		f->used = used && f->timestamp != timestamp;
		if (!f->used && !cur)
			cur = f;
	}

	if (!cur)
		return ERR_PTR(-EINVAL);

	cur->width = frame->upscaled_width;
	cur->height = frame->frame_height_minus_1 + 1;
	cur->mi_cols = 2 * DIV_ROUND_UP(frame->frame_width_minus_1 + 1, 8);
	cur->mi_rows = 2 * DIV_ROUND_UP(cur->height, 8);
	cur->timestamp = timestamp;
	cur->intra = bigwave_av1_is_intra(frame);
	/* A frame that blocks are copied from meanwhile is stored as it is */
	cur->compressed = !(frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC);
	cur->order_hint = frame->order_hint;
	memcpy(cur->order_hints, frame->order_hints, sizeof(cur->order_hints));

	sb_cols = DIV_ROUND_UP(cur->width, BIGWAVE_SB_DIM);
	sb_rows = DIV_ROUND_UP(cur->height, BIGWAVE_SB_DIM);
	rec_size = PAGE_ALIGN(sb_cols * sb_rows * BIGWAVE_REC_SB_SIZE);
	index_size = PAGE_ALIGN(ALIGN(sb_cols * BIGWAVE_INDEX_SB_SIZE, 64) * sb_rows);
	cur->index_offset = rec_size;
	cur->mvs_offset = rec_size + index_size;

	if (bigwave_alloc(ctx->dev, &cur->rec,
			  cur->mvs_offset + sb_cols * sb_rows * BIGWAVE_MVS_SB_SIZE,
			  DMA_ATTR_NO_KERNEL_MAPPING) ||
	    bigwave_alloc(ctx->dev, &cur->cdf, BIGWAVE_CDF_SIZE, 0))
		return ERR_PTR(-ENOMEM);

	cur->used = true;

	return cur;
}

static int bigwave_av1_prepare_run(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	struct bigwave_av1_ctrls *ctrls = &hw->ctrls;
	const struct v4l2_ctrl_av1_frame *frame;
	const struct v4l2_av1_tile_info *tile_info;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	unsigned int num_tiles, bpp, i;
	struct v4l2_ctrl *tge;

	ctrls->sequence = bigwave_get_ctrl(ctx, V4L2_CID_STATELESS_AV1_SEQUENCE);
	ctrls->frame = bigwave_get_ctrl(ctx, V4L2_CID_STATELESS_AV1_FRAME);
	ctrls->film_grain = bigwave_get_ctrl(ctx, V4L2_CID_STATELESS_AV1_FILM_GRAIN);
	tge = v4l2_ctrl_find(&ctx->ctrl_hdl, V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY);
	if (WARN_ON(!ctrls->sequence || !ctrls->frame || !ctrls->film_grain || !tge))
		return -EINVAL;

	ctrls->tile_group_entry = tge->p_cur.p;
	frame = ctrls->frame;

	/* It may have changed after the buffers were set up */
	if (ctrls->sequence->bit_depth != ctx->bit_depth)
		return -EINVAL;

	/* Every tile needs an entry, and a place in the table */
	tile_info = &frame->tile_info;
	num_tiles = tile_info->tile_cols * tile_info->tile_rows;
	if (!num_tiles || num_tiles > tge->elems || num_tiles > AV1_MAX_TILES)
		return -EINVAL;

	for (i = 0; i < num_tiles; i++) {
		const struct v4l2_ctrl_av1_tile_group_entry *entry =
			&ctrls->tile_group_entry[i];

		if (size_add(entry->tile_offset, entry->tile_size) >
		    vb2_plane_size(&src->vb2_buf, 0))
			return -EINVAL;
	}

	/*
	 * How far it is from one line to the next cannot be told. It is the
	 * width, rounded up, so the frame has to match the buffer.
	 */
	bpp = ctx->bit_depth > 8 ? 2 : 1;
	if ((frame->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES) &&
	    frame->superres_denom < SUPERRES_DENOM_MIN)
		return -EINVAL;

	if (!frame->upscaled_width ||
	    ALIGN(frame->upscaled_width, BIGWAVE_SB_DIM) * bpp !=
	    ctx->decoded_fmt.plane_fmt[0].bytesperline ||
	    frame->frame_height_minus_1 >= ctx->decoded_fmt.height ||
	    frame->frame_width_minus_1 >= frame->upscaled_width)
		return -EINVAL;

	memset(hw->refs, 0, sizeof(hw->refs));
	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME && !bigwave_av1_is_intra(frame); i++) {
		hw->refs[i] = bigwave_av1_find_ref(hw, i);
		if (!hw->refs[i])
			return -EINVAL;
	}

	/* This is also possible without any other reference */
	hw->primary = NULL;
	if (frame->primary_ref_frame != AV1_PRIMARY_REF_NONE) {
		hw->primary = bigwave_av1_find_ref(hw, frame->primary_ref_frame);
		if (!hw->primary)
			return -EINVAL;
	}

	hw->cur = bigwave_new_frame(ctx, src->vb2_buf.timestamp);
	if (IS_ERR(hw->cur))
		return PTR_ERR(hw->cur);

	/* Blocks are copied from the frame itself, as if it was a reference */
	if (frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC)
		for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
			hw->refs[i] = hw->cur;

	return 0;
}

static int bigwave_dist(struct bigwave_av1_ctx *hw, int a, int b)
{
	return bigwave_av1_get_relative_dist(hw->ctrls.sequence, a, b);
}

static void bigwave_av1_set_constants(struct bigwave_av1_ctx *hw)
{
	u32 *regs = hw->regs;

	/*
	 * These are what downstream always writes, for reasons it does not
	 * tell.
	 */
	regs[2] = BIGWAVE_STATUS_AV1 | BIGWAVE_STATUS_DECODE;
	regs[9] = 0x3e0;
	regs[169] = 6;
	regs[186] = 0x6cac0000;
	regs[187] = 5;
	regs[274] = 0x10000;
	regs[275] = 1;
	regs[283] = 4;
	regs[289] = 0x3c000000;
	regs[305] = 0x04000000;
	regs[530] = 0x40004;
}

static void bigwave_av1_set_parameters(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_sequence *sequence = hw->ctrls.sequence;
	const struct v4l2_ctrl_av1_frame *frame = hw->ctrls.frame;
	const struct v4l2_av1_quantization *quant = &frame->quantization;
	bool intra = bigwave_av1_is_intra(frame);
	bool qmatrix = quant->flags & V4L2_AV1_QUANTIZATION_FLAG_USING_QMATRIX;
	u32 sflags = sequence->flags;
	u32 fflags = frame->flags;
	u32 *regs = hw->regs;
	int tx_mode, i;

	bigwave_set(regs, bw_inter_0, !intra);
	bigwave_set(regs, bw_inter_1, !intra);
	bigwave_set(regs, bw_high_bitdepth, ctx->bit_depth > 8);

	bigwave_set(regs, bw_use_128x128_superblock,
		    !!(sflags & V4L2_AV1_SEQUENCE_FLAG_USE_128X128_SUPERBLOCK));
	bigwave_set(regs, bw_filter_intra,
		    !!(sflags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_FILTER_INTRA));
	bigwave_set(regs, bw_intra_edge_filter,
		    !!(sflags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_INTRA_EDGE_FILTER));
	bigwave_set(regs, bw_interintra_compound,
		    !!(sflags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_INTERINTRA_COMPOUND));
	bigwave_set(regs, bw_masked_compound,
		    !!(sflags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_MASKED_COMPOUND));
	bigwave_set(regs, bw_dual_filter,
		    !!(sflags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_DUAL_FILTER));
	bigwave_set(regs, bw_jnt_comp, !!(sflags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_JNT_COMP));
	bigwave_set(regs, bw_mono_chrome, !!(sflags & V4L2_AV1_SEQUENCE_FLAG_MONO_CHROME));

	bigwave_set(regs, bw_show_frame, !!(fflags & V4L2_AV1_FRAME_FLAG_SHOW_FRAME));
	bigwave_set(regs, bw_disable_cdf_update,
		    !!(fflags & V4L2_AV1_FRAME_FLAG_DISABLE_CDF_UPDATE));
	bigwave_set(regs, bw_screen_content_tools,
		    !!(fflags & V4L2_AV1_FRAME_FLAG_ALLOW_SCREEN_CONTENT_TOOLS));
	bigwave_set(regs, bw_intrabc, !!(fflags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC));
	bigwave_set(regs, bw_reduced_tx_set, !!(fflags & V4L2_AV1_FRAME_FLAG_REDUCED_TX_SET));

	if (!intra) {
		bigwave_set(regs, bw_force_integer_mv,
			    (fflags & V4L2_AV1_FRAME_FLAG_ALLOW_SCREEN_CONTENT_TOOLS) &&
			    (fflags & V4L2_AV1_FRAME_FLAG_FORCE_INTEGER_MV));
		bigwave_set(regs, bw_high_precision_mv,
			    !!(fflags & V4L2_AV1_FRAME_FLAG_ALLOW_HIGH_PRECISION_MV));
		bigwave_set(regs, bw_motion_mode_switchable,
			    !!(fflags & V4L2_AV1_FRAME_FLAG_IS_MOTION_MODE_SWITCHABLE));
		bigwave_set(regs, bw_use_ref_frame_mvs,
			    !!(fflags & V4L2_AV1_FRAME_FLAG_USE_REF_FRAME_MVS));
		bigwave_set(regs, bw_allow_warped_motion,
			    !!(fflags & V4L2_AV1_FRAME_FLAG_ALLOW_WARPED_MOTION));
		bigwave_set(regs, bw_reference_select,
			    !!(fflags & V4L2_AV1_FRAME_FLAG_REFERENCE_SELECT));
		bigwave_set(regs, bw_interpolation_filter, frame->interpolation_filter);
		bigwave_set(regs, bw_skip_mode,
			    !!(fflags & V4L2_AV1_FRAME_FLAG_SKIP_MODE_PRESENT));
		for (i = 0; i < 2; i++)
			bigwave_set(regs, bw_skip_mode_ref(i), frame->skip_mode_frame[i] ?: 1);
	}

	switch (frame->tx_mode) {
	case V4L2_AV1_TX_MODE_ONLY_4X4:
		tx_mode = 0;
		break;
	case V4L2_AV1_TX_MODE_SELECT:
		tx_mode = 4;
		break;
	default:
		tx_mode = 3;
		break;
	}
	bigwave_set(regs, bw_tx_mode, tx_mode);
	bigwave_set(regs, bw_lossless, bigwave_av1_is_lossless(frame));

	bigwave_set(regs, bw_base_q_idx, quant->base_q_idx);
	bigwave_set(regs, bw_delta_q_y_dc, quant->delta_q_y_dc);
	bigwave_set(regs, bw_delta_q_u_dc, quant->delta_q_u_dc);
	bigwave_set(regs, bw_delta_q_u_ac, quant->delta_q_u_ac);
	bigwave_set(regs, bw_delta_q_v_dc, quant->delta_q_v_dc);
	bigwave_set(regs, bw_delta_q_v_ac, quant->delta_q_v_ac);
	bigwave_set(regs, bw_qm_y, qmatrix ? quant->qm_y : 15);
	bigwave_set(regs, bw_qm_u, qmatrix ? quant->qm_u : 15);
	bigwave_set(regs, bw_qm_v, qmatrix ? quant->qm_v : 15);
	bigwave_set(regs, bw_delta_q_present,
		    !!(quant->flags & V4L2_AV1_QUANTIZATION_FLAG_DELTA_Q_PRESENT));
	bigwave_set(regs, bw_delta_q_res, quant->delta_q_res);
}

static void bigwave_av1_set_dimensions(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_frame *frame = hw->ctrls.frame;
	const struct bigwave_av1_frame *cur = hw->cur;
	struct bigwave_av1_superres sr;
	u32 *regs = hw->regs;

	bigwave_set(regs, bw_mi_cols_0, cur->mi_cols);
	bigwave_set(regs, bw_mi_cols_1, cur->mi_cols);
	bigwave_set(regs, bw_mi_rows_0, cur->mi_rows);
	bigwave_set(regs, bw_mi_rows_1, cur->mi_rows);
	bigwave_set(regs, bw_mi_rows_2, cur->mi_rows);
	bigwave_set(regs, bw_pad_width, -(frame->frame_width_minus_1 + 1));
	bigwave_set(regs, bw_pad_height, -cur->height);

	bigwave_av1_get_superres(frame, &sr);
	bigwave_set(regs, bw_upscaled_width, frame->upscaled_width);
	bigwave_set(regs, bw_superres_enable, sr.is_scaled);
	if (frame->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES)
		bigwave_set(regs, bw_superres_denom_minus9,
			    frame->superres_denom - SUPERRES_DENOM_MIN);
	bigwave_set(regs, bw_superres_luma_step, sr.luma_step);
	bigwave_set(regs, bw_superres_chroma_step, sr.chroma_step);
	bigwave_set(regs, bw_superres_luma_subpel_x, sr.init_luma_subpel_x);
	bigwave_set(regs, bw_superres_chroma_subpel_x, sr.init_chroma_subpel_x);
}

/* Only AV1 that has more than one tile needs these. */
static int bigwave_av1_set_tile_bufs(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	unsigned int sb_rows = DIV_ROUND_UP(hw->cur->height, BIGWAVE_SB_DIM);
	unsigned int scale = DIV_ROUND_UP(max(hw->cur->width, hw->cur->height),
					  BIGWAVE_LINES_WIDTH);
	dma_addr_t lines;
	u32 *regs = hw->regs;
	int ret;

	ret = bigwave_alloc(ctx->dev, &hw->lines, scale * BIGWAVE_LINES_SIZE,
			    DMA_ATTR_NO_KERNEL_MAPPING);
	if (ret)
		return ret;

	ret = bigwave_alloc(ctx->dev, &hw->tile_cols, sb_rows * BIGWAVE_TILE_COL_SB_SIZE,
			    DMA_ATTR_NO_KERNEL_MAPPING);
	if (ret)
		return ret;

	bigwave_set_addr(regs, BW_ADDR_TILE_COL_OUT, hw->tile_cols.dma);
	bigwave_set_addr(regs, BW_ADDR_TILE_COL_IN, hw->tile_cols.dma);

	lines = hw->lines.dma;
	bigwave_set_addr(regs, BW_ADDR_LINE0, lines + scale * BIGWAVE_LINE0);
	bigwave_set_addr(regs, BW_ADDR_LINE1, lines + scale * BIGWAVE_LINE1);
	bigwave_set_addr(regs, BW_ADDR_LINE2, lines + scale * BIGWAVE_LINE2);
	bigwave_set_addr(regs, BW_ADDR_LINE3, lines + scale * BIGWAVE_LINE3);
	bigwave_set_addr(regs, BW_ADDR_LINE4, lines + scale * BIGWAVE_LINE4);
	bigwave_set_addr(regs, BW_ADDR_LINE5, lines + scale * BIGWAVE_LINE5);
	bigwave_set_addr(regs, BW_ADDR_LINE6, lines + scale * BIGWAVE_LINE6);
	bigwave_set_addr(regs, BW_ADDR_LINE7, lines + scale * BIGWAVE_LINE0);
	bigwave_set_addr(regs, BW_ADDR_LINE8, lines + scale * BIGWAVE_LINE8);
	bigwave_set_addr(regs, BW_ADDR_LINE9, lines + scale * BIGWAVE_LINE8);

	return 0;
}

static int bigwave_av1_set_tiles(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_tile_group_entry *entry = hw->ctrls.tile_group_entry;
	const struct v4l2_av1_tile_info *info = &hw->ctrls.frame->tile_info;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	unsigned int cols = info->tile_cols, rows = info->tile_rows;
	unsigned int context_col = info->context_update_tile_id % cols;
	unsigned int context_row = info->context_update_tile_id / cols;
	unsigned int x, y, n, offset;
	u32 start = U32_MAX, end = 0;
	u8 *size = hw->tile_info.cpu;
	__le32 *pos = hw->tile_info.cpu + BIGWAVE_TILE_INFO_POS;
	dma_addr_t stream;
	u32 *regs = hw->regs;

	for (n = 0; n < cols * rows; n++) {
		start = min(start, entry[n].tile_offset);
		end = max(end, entry[n].tile_offset + entry[n].tile_size);
	}

	/* With more than one, the first is preceded by its size, which is read */
	if (cols * rows > 1) {
		if (start < info->tile_size_bytes)
			return -EINVAL;
		start -= info->tile_size_bytes;
	}

	memset(hw->tile_info.cpu, 0, hw->tile_info.size);
	memset(hw->tile_info.cpu + BIGWAVE_TILE_INFO_END, 0xff,
	       BIGWAVE_TILE_INFO_SIZE - BIGWAVE_TILE_INFO_END);

	/* Down the columns first */
	for (x = 0; x < cols; x++) {
		for (y = 0; y < rows; y++) {
			const struct v4l2_ctrl_av1_tile_group_entry *e =
				&entry[y * cols + x];

			*size++ = info->width_in_sbs_minus_1[x] + 1;
			*size++ = info->height_in_sbs_minus_1[y] + 1;
			*pos++ = cpu_to_le32(e->tile_offset - start);
			*pos++ = cpu_to_le32(e->tile_offset - start + e->tile_size);
		}
	}

	stream = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0) + start;
	offset = stream % BIGWAVE_STREAM_ALIGN;
	bigwave_set_addr(regs, BW_ADDR_STREAM, stream - offset);
	bigwave_set(regs, bw_stream_offset, offset);
	bigwave_set(regs, bw_stream_len, end - start + offset);

	bigwave_set_addr(regs, BW_ADDR_TILE_INFO, hw->tile_info.dma);
	bigwave_set(regs, bw_tile_cols, cols);
	bigwave_set(regs, bw_tile_rows, rows);
	bigwave_set(regs, bw_tile_cols_log2, order_base_2(cols));
	bigwave_set(regs, bw_context_tile, context_col * rows + context_row);
	bigwave_set(regs, bw_context_tile_in_first_col, !context_col);

	if (cols * rows == 1) {
		bigwave_set(regs, bw_tile_size_mag, 3);
		return 0;
	}

	bigwave_set(regs, bw_tile_enable, 1);
	bigwave_set(regs, bw_tile_size_mag, info->tile_size_bytes - 1);

	return bigwave_av1_set_tile_bufs(ctx);
}

static void bigwave_av1_set_segmentation(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_av1_segmentation *seg = &hw->ctrls.frame->segmentation;
	const struct bigwave_av1_frame *primary = hw->primary;
	u32 *regs = hw->regs;
	int i, j;

	if (!(seg->flags & V4L2_AV1_SEGMENTATION_FLAG_ENABLED))
		return;

	bigwave_set(regs, bw_seg_enable, 1);
	bigwave_set(regs, bw_seg_update_map,
		    !!(seg->flags & V4L2_AV1_SEGMENTATION_FLAG_UPDATE_MAP));
	bigwave_set(regs, bw_seg_temporal_update,
		    !!(seg->flags & V4L2_AV1_SEGMENTATION_FLAG_TEMPORAL_UPDATE));
	bigwave_set(regs, bw_seg_id_pre_skip,
		    !!(seg->flags & V4L2_AV1_SEGMENTATION_FLAG_SEG_ID_PRE_SKIP));
	bigwave_set(regs, bw_seg_last_active, seg->last_active_seg_id);

	/* The map of a frame is stored with its motion vectors */
	if (primary && primary->mi_cols == hw->cur->mi_cols &&
	    primary->mi_rows == hw->cur->mi_rows) {
		bigwave_set(regs, bw_seg_use_prev_map, 1);
		bigwave_set_addr(regs, BW_ADDR_SEGMENT_MAP,
				 primary->rec.dma + primary->mvs_offset);
	}

	for (i = 0; i < V4L2_AV1_MAX_SEGMENTS; i++) {
		s16 data[V4L2_AV1_SEG_LVL_MAX] = { };

		for (j = 0; j < V4L2_AV1_SEG_LVL_MAX; j++)
			if (seg->feature_enabled[i] & V4L2_AV1_SEGMENT_FEATURE_ENABLED(j))
				data[j] = seg->feature_data[i][j];

		bigwave_set(regs, bw_seg_quant(i), min(abs(data[V4L2_AV1_SEG_LVL_ALT_Q]), 255));
		bigwave_set(regs, bw_seg_quant_sign(i), data[V4L2_AV1_SEG_LVL_ALT_Q] < 0);

		/* vertical and horizontal edges of luma, and both planes of chroma */
		for (j = 0; j < 4; j++)
			bigwave_set(regs, bw_seg_lf(j, i),
				    clamp(data[V4L2_AV1_SEG_LVL_ALT_LF_Y_V + j], -63, 63));

		if (bigwave_av1_is_intra(hw->ctrls.frame))
			continue;

		if (seg->feature_enabled[i] &
		    V4L2_AV1_SEGMENT_FEATURE_ENABLED(V4L2_AV1_SEG_LVL_REF_FRAME))
			bigwave_set(regs, bw_seg_ref(i), data[V4L2_AV1_SEG_LVL_REF_FRAME] + 1);
		bigwave_set(regs, bw_seg_skip(i),
			    !!(seg->feature_enabled[i] &
			       V4L2_AV1_SEGMENT_FEATURE_ENABLED(V4L2_AV1_SEG_LVL_REF_SKIP)));
		bigwave_set(regs, bw_seg_globalmv(i),
			    !!(seg->feature_enabled[i] &
			       V4L2_AV1_SEGMENT_FEATURE_ENABLED(V4L2_AV1_SEG_LVL_REF_GLOBALMV)));
	}
}

static void bigwave_av1_set_filters(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_frame *frame = hw->ctrls.frame;
	const struct v4l2_av1_loop_filter *lf = &frame->loop_filter;
	const struct v4l2_av1_loop_restoration *lr = &frame->loop_restoration;
	const struct v4l2_av1_cdef *cdef = &frame->cdef;
	bool lossless = bigwave_av1_is_lossless(frame);
	bool intrabc = frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC;
	u32 *regs = hw->regs;
	int i;

	bigwave_set(regs, bw_lf_disable, !lf->level[0] && !lf->level[1]);
	bigwave_set(regs, bw_lf_sharpness, lf->sharpness);
	bigwave_set(regs, bw_lf_level_shift, lf->level[0] >> 5);
	for (i = 0; i < ARRAY_SIZE(lf->level); i++)
		bigwave_set(regs, bw_lf_level(i), lf->level[i]);

	if ((lf->flags & V4L2_AV1_LOOP_FILTER_FLAG_DELTA_ENABLED) && !lossless && !intrabc) {
		for (i = 0; i < ARRAY_SIZE(lf->ref_deltas); i++)
			bigwave_set(regs, bw_lf_ref_delta(i), lf->ref_deltas[i]);
		for (i = 0; i < ARRAY_SIZE(lf->mode_deltas); i++)
			bigwave_set(regs, bw_lf_mode_delta(i), lf->mode_deltas[i]);
	}

	bigwave_set(regs, bw_delta_lf_present,
		    !!(lf->flags & V4L2_AV1_LOOP_FILTER_FLAG_DELTA_LF_PRESENT));
	bigwave_set(regs, bw_delta_lf_multi,
		    !!(lf->flags & V4L2_AV1_LOOP_FILTER_FLAG_DELTA_LF_MULTI));
	bigwave_set(regs, bw_delta_lf_res, lf->delta_lf_res);

	/*
	 * References are read in another way if this stage was off when they
	 * were written. It does nothing without strengths, so leave it on.
	 */
	bigwave_set(regs, bw_cdef_enable, 1);
	if ((hw->ctrls.sequence->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_CDEF) &&
	    !lossless && !intrabc) {
		bigwave_set(regs, bw_cdef_damping, cdef->damping_minus_3);
		bigwave_set(regs, bw_cdef_bits, cdef->bits);
		for (i = 0; i < BIT(cdef->bits & 3); i++) {
			u8 y_sec = cdef->y_sec_strength[i];
			u8 uv_sec = cdef->uv_sec_strength[i];

			/* Three stands for four in the stream, and here */
			bigwave_set(regs, bw_cdef_y_pri(i), cdef->y_pri_strength[i]);
			bigwave_set(regs, bw_cdef_y_sec(i), y_sec == 4 ? 3 : y_sec);
			bigwave_set(regs, bw_cdef_uv_pri(i), cdef->uv_pri_strength[i]);
			bigwave_set(regs, bw_cdef_uv_sec(i), uv_sec == 4 ? 3 : uv_sec);
		}
	}

	if (lr->flags & V4L2_AV1_LOOP_RESTORATION_FLAG_USES_LR) {
		for (i = 0; i < V4L2_AV1_NUM_PLANES_MAX; i++) {
			bigwave_set(regs, bw_lr_type(i), lr->frame_restoration_type[i]);
			bigwave_set(regs, bw_lr_unit_size(i),
				    1 + lr->lr_unit_shift - (i ? lr->lr_uv_shift : 0));
		}
	} else {
		for (i = 0; i < V4L2_AV1_NUM_PLANES_MAX; i++)
			bigwave_set(regs, bw_lr_unit_size(i), 3);
	}
}

static void bigwave_av1_set_global_model(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_av1_global_motion *gm = &hw->ctrls.frame->global_motion;
	void *dst = hw->global_model.cpu;
	int i, j;

	for (i = V4L2_AV1_REF_LAST_FRAME; i <= V4L2_AV1_REF_ALTREF_FRAME; i++) {
		int alpha, beta, gamma, delta;

		for (j = 0; j < 6; j++, dst += 4)
			put_unaligned_le32(gm->params[i][j], dst);

		bigwave_av1_get_shear_params(gm->params[i], &alpha, &beta, &gamma, &delta);
		put_unaligned_le16(alpha, dst);
		put_unaligned_le16(beta, dst + 2);
		put_unaligned_le16(gamma, dst + 4);
		put_unaligned_le16(delta, dst + 6);
		dst += 8;

		if (!bigwave_av1_is_intra(hw->ctrls.frame))
			bigwave_set(hw->regs, bw_global_motion_type(i - 1), gm->type[i]);
	}

	bigwave_set_addr(hw->regs, BW_ADDR_GLOBAL_MODEL, hw->global_model.dma);
}

/* Whether a reference can tell how things move, and what it has to say. */
static bool bigwave_add_mfmv(struct bigwave_av1_ctx *hw, int ref,
			     unsigned int *num)
{
	const struct bigwave_av1_frame *f = hw->refs[ref - 1];
	u32 *regs = hw->regs;
	int i;

	if (f->intra || f->mi_cols != hw->cur->mi_cols || f->mi_rows != hw->cur->mi_rows)
		return false;

	bigwave_set(regs, bw_mfmv_enable(*num), 1);
	bigwave_set(regs, bw_mfmv_ref(*num), ref);
	bigwave_set_addr(regs, BW_ADDR_MFMV(*num), f->rec.dma + f->mvs_offset);
	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
		bigwave_set(regs, bw_mfmv_dist(*num, i),
			    bigwave_dist(hw, f->order_hint, f->order_hints[i + 1]));
	(*num)++;

	return true;
}

/* As in the motion field estimation process of the specification. */
static void bigwave_av1_set_mfmv(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	struct bigwave_av1_frame **refs = hw->refs;
	u32 order_hint = hw->cur->order_hint;
	int ref, left = AV1_MFMV_STACK_SIZE - 1;
	unsigned int num = 0;

	if (!(hw->ctrls.frame->flags & V4L2_AV1_FRAME_FLAG_USE_REF_FRAME_MVS) ||
	    !hw->ctrls.sequence->order_hint_bits)
		return;

	if (refs[V4L2_AV1_REF_LAST_FRAME - 1]->order_hints[V4L2_AV1_REF_ALTREF_FRAME] !=
	    refs[V4L2_AV1_REF_GOLDEN_FRAME - 1]->order_hint)
		bigwave_add_mfmv(hw, V4L2_AV1_REF_LAST_FRAME, &num);

	for (ref = V4L2_AV1_REF_BWDREF_FRAME; ref <= V4L2_AV1_REF_ALTREF_FRAME; ref++)
		if (left && bigwave_dist(hw, refs[ref - 1]->order_hint, order_hint) > 0 &&
		    bigwave_add_mfmv(hw, ref, &num))
			left--;

	if (left)
		bigwave_add_mfmv(hw, V4L2_AV1_REF_LAST2_FRAME, &num);
}

static void bigwave_av1_set_references(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_frame *frame = hw->ctrls.frame;
	u32 width = frame->frame_width_minus_1 + 1;
	const struct bigwave_av1_frame *cur = hw->cur;
	bool intrabc = frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC;
	bool scaled = false, resized = false;
	u32 *regs = hw->regs;
	u32 *table = hw->ref_table.cpu;
	int i;

	if (bigwave_av1_is_intra(frame) && !intrabc)
		return;

	/* Again what downstream writes, which depends on nothing else */
	memset(table, 0, BIGWAVE_REF_TABLE_SIZE);
	bigwave_set(table, bwt_head_lo, 0x00000400);
	bigwave_set(table, bwt_head_hi, 0x08c80000);
	bigwave_set(table, bwt_tail0, 0x1edb0000);
	bigwave_set(table, bwt_tail1, intrabc ? 0x00200008 : 0x00000008);
	bigwave_set(table, bwt_high_bitdepth, ctx->bit_depth > 8);

	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		const struct bigwave_av1_frame *ref = hw->refs[i];
		dma_addr_t index = ref->rec.dma + ref->index_offset;
		int dist = bigwave_dist(hw, cur->order_hint, ref->order_hint);

		bigwave_set_addr(regs, BW_ADDR_REF(i), ref->rec.dma);
		bigwave_set_addr(regs, BW_ADDR_REF_INDEX_Y(i), index);
		bigwave_set_addr(regs, BW_ADDR_REF_INDEX_C(i), index);

		bigwave_set(regs, bw_ref_width(i), ref->width);
		bigwave_set(regs, bw_ref_height(i), ref->height);
		bigwave_set(regs, bw_ref_scale_x(i),
			    DIV_ROUND_CLOSEST(ref->width << AV1_REF_SCALE_SHIFT, width));
		bigwave_set(regs, bw_ref_scale_y(i),
			    DIV_ROUND_CLOSEST(ref->height << AV1_REF_SCALE_SHIFT, cur->height));
		scaled |= ref->width != width || ref->height != cur->height;
		resized |= ref->width != cur->width || ref->height != cur->height;

		bigwave_set(regs, bw_ref_dist(i), dist);
		bigwave_set(regs, bw_ref_dist_neg(i), -dist);
		bigwave_set(regs, bw_ref_sign_bias(i), dist < 0);

		if (ref->compressed)
			bigwave_set(table, bwt_ref_compressed(i), BIGWAVE_REF_COMPRESSED);
		bigwave_set(table, bwt_ref(i), lower_32_bits(ref->rec.dma));
		bigwave_set(table, bwt_ref_width(i), ALIGN(ref->width, 8));
		bigwave_set(table, bwt_ref_height(i), ALIGN(ref->height, 8));
		bigwave_set(table, bwt_ref_cb_width(i), ALIGN(ref->width, 8) / 2);
		bigwave_set(table, bwt_ref_cb_height(i), ALIGN(ref->height, 8) / 2);
		bigwave_set(table, bwt_ref_cr_width(i), ALIGN(ref->width, 8) / 2);
		bigwave_set(table, bwt_ref_cr_height(i), ALIGN(ref->height, 8) / 2);

		/* All are the same frame, and one is enough for the rest */
		if (intrabc && i)
			continue;

		bigwave_set(table, bwt_ref_index(i), lower_32_bits(index));
		bigwave_set(table, bwt_ref_order_y(i), BIGWAVE_REC_ORDER_Y);
		bigwave_set(table, bwt_ref_order_cb(i), BIGWAVE_REC_ORDER_C);
		bigwave_set(table, bwt_ref_order_cr(i), BIGWAVE_REC_ORDER_C);
	}

	bigwave_set(regs, bw_ref_scaled, scaled);
	bigwave_set(regs, bw_ref_resized, resized);
	bigwave_set_addr(regs, BW_ADDR_REF_TABLE, hw->ref_table.dma);

	bigwave_av1_set_mfmv(ctx);
}

/*
 * The probabilities that a frame ends with are written for the ones after it to
 * start from, in the very place where those will look for them.
 */
static void bigwave_av1_set_cdfs(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_frame *frame = hw->ctrls.frame;
	const struct bigwave_av1_frame *primary = hw->primary;
	const struct bigwave_buf *in = primary ? &primary->cdf : &hw->cdf_default;
	const struct bigwave_buf *out = &hw->cur->cdf;

	if (!primary)
		bigwave_av1_init_cdfs(hw->cdf_default.cpu, frame->quantization.base_q_idx);

	/* If they are not to be kept, the next ones start from the same */
	if (frame->flags & V4L2_AV1_FRAME_FLAG_DISABLE_FRAME_END_UPDATE_CDF) {
		memcpy(hw->cur->cdf.cpu, in->cpu, BIGWAVE_CDF_SIZE);
		out = &hw->cdf_unused;
	}

	bigwave_set_addr(hw->regs, BW_ADDR_CDF_IN, in->dma);
	bigwave_set_addr(hw->regs, BW_ADDR_CDF_OUT, out->dma);
}

static int bigwave_av1_set_film_grain(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	const struct v4l2_ctrl_av1_film_grain *fg = hw->ctrls.film_grain;
	bool from_luma = fg->flags & V4L2_AV1_FILM_GRAIN_FLAG_CHROMA_SCALING_FROM_LUMA;
	u32 *regs = hw->regs;
	int ret;

	if (!(fg->flags & V4L2_AV1_FILM_GRAIN_FLAG_APPLY_GRAIN))
		return 0;

	ret = bigwave_av1_fill_film_grain(hw->film_grain.cpu, fg, ctx->bit_depth);
	if (ret)
		return ret;

	bigwave_set_addr(regs, BW_ADDR_FILM_GRAIN, hw->film_grain.dma);
	bigwave_set(regs, bw_apply_grain, 1);
	bigwave_set(regs, bw_num_y_points_b, fg->num_y_points > 0);
	bigwave_set(regs, bw_num_cb_points_b, fg->num_cb_points > 0);
	bigwave_set(regs, bw_num_cr_points_b, fg->num_cr_points > 0);
	bigwave_set(regs, bw_scaling_shift, fg->grain_scaling_minus_8 + 8);
	bigwave_set(regs, bw_chroma_scaling_from_luma, from_luma);
	if (from_luma) {
		bigwave_set(regs, bw_cb_luma_mult, 64);
		bigwave_set(regs, bw_cr_luma_mult, 64);
	} else {
		bigwave_set(regs, bw_cb_mult, fg->cb_mult - 128);
		bigwave_set(regs, bw_cb_luma_mult, fg->cb_luma_mult - 128);
		bigwave_set(regs, bw_cb_offset, fg->cb_offset - 256);
		bigwave_set(regs, bw_cr_mult, fg->cr_mult - 128);
		bigwave_set(regs, bw_cr_luma_mult, fg->cr_luma_mult - 128);
		bigwave_set(regs, bw_cr_offset, fg->cr_offset - 256);
	}
	bigwave_set(regs, bw_overlap, !!(fg->flags & V4L2_AV1_FILM_GRAIN_FLAG_OVERLAP));
	bigwave_set(regs, bw_clip_to_restricted_range,
		    !!(fg->flags & V4L2_AV1_FILM_GRAIN_FLAG_CLIP_TO_RESTRICTED_RANGE));
	bigwave_set(regs, bw_random_seed, fg->grain_seed);

	return 0;
}

static void bigwave_av1_set_output(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	dma_addr_t luma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	size_t size = ctx->decoded_fmt.plane_fmt[0].bytesperline * ctx->decoded_fmt.height;
	dma_addr_t index = hw->cur->rec.dma + hw->cur->index_offset;
	u32 *regs = hw->regs;

	bigwave_set_addr(regs, BW_ADDR_REC, hw->cur->rec.dma);
	bigwave_set_addr(regs, BW_ADDR_REC_INDEX_Y, index);
	bigwave_set_addr(regs, BW_ADDR_REC_INDEX_C, index);
	bigwave_set_addr(regs, BW_ADDR_MVS, hw->cur->rec.dma + hw->cur->mvs_offset);
	bigwave_set(regs, bw_rec_order_lo, BIGWAVE_REC_ORDER_Y);
	bigwave_set(regs, bw_rec_order_hi, BIGWAVE_REC_ORDER_C);

	bigwave_set(regs, bw_output_enable, 1);
	bigwave_set(regs, bw_output_format,
		    ctx->bit_depth > 8 ? BIGWAVE_OUTPUT_P010 : BIGWAVE_OUTPUT_NV12);
	bigwave_set_addr(regs, BW_ADDR_OUT_Y, luma);
	bigwave_set_addr(regs, BW_ADDR_OUT_CB, luma + size);
	bigwave_set_addr(regs, BW_ADDR_OUT_CR, luma + size + size / 4);
}

int bigwave_av1_run(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_ctx *hw = &ctx->av1;
	int ret;

	hw->cur = NULL;
	ret = bigwave_av1_prepare_run(ctx);
	if (ret)
		goto err_forget_frame;

	memset(hw->regs, 0, BIGWAVE_NUM_REGS * sizeof(*hw->regs));
	bigwave_av1_set_constants(hw);
	bigwave_av1_set_parameters(ctx);
	bigwave_av1_set_dimensions(ctx);
	bigwave_av1_set_segmentation(ctx);
	bigwave_av1_set_filters(ctx);
	bigwave_av1_set_global_model(ctx);
	bigwave_av1_set_references(ctx);
	bigwave_av1_set_cdfs(ctx);
	bigwave_av1_set_output(ctx);
	ret = bigwave_av1_set_tiles(ctx);
	if (ret)
		goto err_forget_frame;

	ret = bigwave_av1_set_film_grain(ctx);
	if (ret)
		goto err_forget_frame;

	bigwave_start(ctx, hw->regs, hw->cur->width * hw->cur->height);

	return 0;

err_forget_frame:
	if (!IS_ERR_OR_NULL(hw->cur))
		hw->cur->used = false;
	hw->cur = NULL;
	return ret;
}
