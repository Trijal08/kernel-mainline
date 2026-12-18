// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google BigWave AV1 encoder
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The hardware turns a picture into the tiles of an AV1 frame, given the same
 * description of the frame the decoder takes, and the frame before it. It does
 * not write the headers, so they are written here, in front of where it is
 * told to put the tiles. Each frame refers to the one before it only, and none
 * is held back, so frames come out in the order they go in.
 */

#include <linux/align.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <media/videobuf2-dma-contig.h>

#include "bigwave.h"
#include "bigwave-regs.h"
#include "bigwave-av1-cdf.h"

struct bigwave_enc_default {
	u16 reg;
	u32 key;
	u32 inter1;
	u32 inter;
};

struct bigwave_enc_mask {
	u16 reg;
	u32 key_mask;
	u32 key;
	u32 inter_mask;
	u32 inter;
};

struct bigwave_enc_cdf_copy {
	u16 to;
	u16 from;
	u8 len;
	s16 to_stride;
	s16 from_stride;
	u16 count;
};

#include "bigwave-av1-enc-tables.h"

#define BIGWAVE_ENC_CDF_SIZE		SZ_16K
#define BIGWAVE_ENC_SB_SIZE		64
/* Most the headers can take: the OBUs before the tiles, and a padding OBU */
#define BIGWAVE_ENC_HEADER_MAX		256
/*
 * Where the tiles go has to be aligned like this, or the hardware writes
 * elsewhere. It leaves a gap of 4 bytes there, for the size of the first tile.
 */
#define BIGWAVE_ENC_STREAM_ALIGN	128
#define BIGWAVE_ENC_TILE_GAP		4

/* Order in which reconstructed frames are compressed, as the decoder's */
#define BIGWAVE_ENC_REC_ORDER_Y		0xfa831a
#define BIGWAVE_ENC_REC_ORDER_C		0xfac611
#define bwe_rec_order_y			BW(249, 5, 24)
#define bwe_rec_order_c			BW(249, 29, 24)

/* Below this, motion vectors have eighths of pixels as downstream has them */
#define BIGWAVE_ENC_HIGH_PRECISION_MV_QIDX	160

/* The quality of the segments, relative to that of the frame */
static const s8 bigwave_enc_seg_delta[8] = { 0, 5, 10, 15, 20, -15, -10, -5 };

enum {
	OBU_SEQUENCE_HEADER = 1,
	OBU_TEMPORAL_DELIMITER = 2,
	OBU_FRAME = 6,
	OBU_PADDING = 15,
};

/* ---- headers ---- */

struct bigwave_bits {
	u8 *buf;
	u32 pos;
};

static void bigwave_put(struct bigwave_bits *b, u32 val, unsigned int n)
{
	while (n--) {
		u8 *byte = &b->buf[b->pos / 8];
		u8 bit = 0x80 >> (b->pos % 8);

		if (!(b->pos % 8))
			*byte = 0;
		if (val >> n & 1)
			*byte |= bit;
		b->pos++;
	}
}

/* su(n) of the specification */
static void bigwave_put_su(struct bigwave_bits *b, int val, unsigned int n)
{
	bigwave_put(b, val & GENMASK(n - 1, 0), n);
}

/* ns(n): a value below n, in fewer bits for the small ones */
static void bigwave_put_ns(struct bigwave_bits *b, u32 val, u32 n)
{
	unsigned int w = fls(n);
	u32 m = BIT(w) - n;

	if (val < m) {
		bigwave_put(b, val, w - 1);
	} else {
		bigwave_put(b, (val + m) >> 1, w - 1);
		bigwave_put(b, (val + m) & 1, 1);
	}
}

static void bigwave_byte_align(struct bigwave_bits *b)
{
	while (b->pos % 8)
		bigwave_put(b, 0, 1);
}

static void bigwave_trailing_bits(struct bigwave_bits *b)
{
	bigwave_put(b, 1, 1);
	bigwave_byte_align(b);
}

/* Levels of the specification by picture size and samples a second */
static const struct {
	u32 pic_size;
	u16 width;
	u16 height;
	u64 rate;
} bigwave_av1_levels[] = {
	{   147456,  2048, 1152,    4423680 },	/* 2.0 */
	{   278784,  2816, 1584,    8363520 },	/* 2.1 */
	{        0,     0,    0,          0 },
	{        0,     0,    0,          0 },
	{   665856,  4352, 2448,   19975680 },	/* 3.0 */
	{  1065024,  5504, 3096,   31950720 },	/* 3.1 */
	{        0,     0,    0,          0 },
	{        0,     0,    0,          0 },
	{  2359296,  6144, 3456,   70778880 },	/* 4.0 */
	{  2359296,  6144, 3456,  141557760 },	/* 4.1 */
	{        0,     0,    0,          0 },
	{        0,     0,    0,          0 },
	{  8912896,  8192, 4352,  267386880 },	/* 5.0 */
	{  8912896,  8192, 4352,  534773760 },	/* 5.1 */
	{  8912896,  8192, 4352, 1069547520 },	/* 5.2 */
};

static u32 bigwave_av1_level(u32 width, u32 height, const struct bigwave_enc_params *p)
{
	u64 rate = DIV_ROUND_UP_ULL((u64)width * height * p->fps_num, p->fps_den);
	int i;

	for (i = 0; i < ARRAY_SIZE(bigwave_av1_levels); i++)
		if (bigwave_av1_levels[i].pic_size &&
		    width * height <= bigwave_av1_levels[i].pic_size &&
		    width <= bigwave_av1_levels[i].width &&
		    height <= bigwave_av1_levels[i].height &&
		    rate <= bigwave_av1_levels[i].rate)
			return i;

	/* As large as it gets, with no limits */
	return 31;
}

static bool bigwave_enc_hbd(const struct bigwave_ctx *ctx)
{
	return ctx->decoded_fmt.pixelformat == V4L2_PIX_FMT_P010;
}

static u32 bigwave_enc_seq_header(struct bigwave_ctx *ctx, u8 *out)
{
	u32 width = ctx->decoded_fmt.width, height = ctx->decoded_fmt.height;
	struct bigwave_bits b = { out, 0 };
	unsigned int wbits = fls(width - 1) ?: 1, hbits = fls(height - 1) ?: 1;
	u32 level = bigwave_av1_level(width, height, &ctx->params);

	bigwave_put(&b, 0, 3);		/* seq_profile: main */
	bigwave_put(&b, 0, 1);		/* still_picture */
	bigwave_put(&b, 0, 1);		/* reduced_still_picture_header */
	bigwave_put(&b, 0, 1);		/* timing_info_present_flag */
	bigwave_put(&b, 0, 1);		/* initial_display_delay_present_flag */
	bigwave_put(&b, 0, 5);		/* operating_points_cnt_minus_1 */
	bigwave_put(&b, 0, 12);		/* operating_point_idc[0] */
	bigwave_put(&b, level, 5);	/* seq_level_idx[0] */
	if (level > 7)
		bigwave_put(&b, 0, 1);	/* seq_tier[0] */
	bigwave_put(&b, wbits - 1, 4);
	bigwave_put(&b, hbits - 1, 4);
	bigwave_put(&b, width - 1, wbits);
	bigwave_put(&b, height - 1, hbits);
	bigwave_put(&b, 0, 1);		/* frame_id_numbers_present_flag */
	bigwave_put(&b, 0, 1);		/* use_128x128_superblock */
	bigwave_put(&b, 1, 1);		/* enable_filter_intra */
	bigwave_put(&b, 0, 1);		/* enable_intra_edge_filter */
	bigwave_put(&b, 0, 1);		/* enable_interintra_compound */
	bigwave_put(&b, 0, 1);		/* enable_masked_compound */
	bigwave_put(&b, 0, 1);		/* enable_warped_motion */
	bigwave_put(&b, 0, 1);		/* enable_dual_filter */
	bigwave_put(&b, 1, 1);		/* enable_order_hint */
	bigwave_put(&b, 0, 1);		/* enable_jnt_comp */
	bigwave_put(&b, 1, 1);		/* enable_ref_frame_mvs */
	bigwave_put(&b, 1, 1);		/* seq_choose_screen_content_tools */
	bigwave_put(&b, 1, 1);		/* seq_choose_integer_mv */
	bigwave_put(&b, 7, 3);		/* order_hint_bits_minus_1 */
	bigwave_put(&b, 0, 1);		/* enable_superres */
	bigwave_put(&b, 1, 1);		/* enable_cdef */
	bigwave_put(&b, 0, 1);		/* enable_restoration */
	bigwave_put(&b, bigwave_enc_hbd(ctx), 1);	/* high_bitdepth */
	bigwave_put(&b, 0, 1);		/* mono_chrome */
	bigwave_put(&b, 0, 1);		/* color_description_present_flag */
	bigwave_put(&b, 0, 1);		/* color_range */
	bigwave_put(&b, 0, 2);		/* chroma_sample_position */
	bigwave_put(&b, 1, 1);		/* separate_uv_delta_q */
	bigwave_put(&b, 0, 1);		/* film_grain_params_present */
	bigwave_trailing_bits(&b);

	return b.pos / 8;
}

/* The strength of the loop filter and of CDEF, as downstream picks them */
static void bigwave_enc_filters(u32 qidx, bool key, u32 *lf, u32 *damping, u32 *strength)
{
	int level;

	if (qidx < 48)
		level = max((int)qidx - 16, 0) >> 2;
	else
		level = ((bigwave_av1_ac_q[qidx] * 20723 + 1015158 + BIT(17)) >> 18) - (key ? 4 : 0);

	*lf = clamp(level, 0, 63);
	*damping = qidx >> 6;
	*strength = qidx < 32 ? 0 : qidx < 64 ? 1 : 2;
}

static u32 bigwave_enc_refresh_slot(u32 frame_num)
{
	return 1 + (frame_num - 1) % 7;
}

static u32 bigwave_enc_frame_header(struct bigwave_ctx *ctx, u8 *out)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 width = ctx->decoded_fmt.width, height = ctx->decoded_fmt.height;
	u32 sb_cols = DIV_ROUND_UP(width, BIGWAVE_ENC_SB_SIZE);
	u32 sb_rows = DIV_ROUND_UP(height, BIGWAVE_ENC_SB_SIZE);
	u32 min_cols = order_base_2(DIV_ROUND_UP(sb_cols, 64));
	u32 max_cols = order_base_2(min(sb_cols, 64U));
	u32 max_rows = order_base_2(min(sb_rows, 64U));
	struct bigwave_bits b = { out, 0 };
	u32 lf, damping, strength;
	int i, j;

	bigwave_enc_filters(enc->qidx, enc->key, &lf, &damping, &strength);

	bigwave_put(&b, 0, 1);			/* show_existing_frame */
	bigwave_put(&b, enc->key ? 0 : 1, 2);	/* frame_type */
	bigwave_put(&b, 1, 1);			/* show_frame */
	if (!enc->key)
		bigwave_put(&b, 0, 1);		/* error_resilient_mode */
	bigwave_put(&b, 0, 1);			/* disable_cdf_update */
	bigwave_put(&b, 1, 1);			/* allow_screen_content_tools */
	bigwave_put(&b, 0, 1);			/* force_integer_mv */
	bigwave_put(&b, 0, 1);			/* frame_size_override_flag */
	bigwave_put(&b, enc->order_hint & 0xff, 8);
	if (!enc->key) {
		/* The previous frame, which all seven refer to */
		u32 ref = enc->frame_num > 1 ? bigwave_enc_refresh_slot(enc->frame_num - 1) : 0;

		bigwave_put(&b, 0, 3);		/* primary_ref_frame */
		bigwave_put(&b, BIT(bigwave_enc_refresh_slot(enc->frame_num)), 8);
		bigwave_put(&b, 0, 1);		/* frame_refs_short_signaling */
		for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
			bigwave_put(&b, ref, 3);	/* ref_frame_idx */
		bigwave_put(&b, 0, 1);		/* render_and_frame_size_different */
		bigwave_put(&b, enc->qidx < BIGWAVE_ENC_HIGH_PRECISION_MV_QIDX, 1);
		bigwave_put(&b, 1, 1);		/* is_filter_switchable */
		bigwave_put(&b, 0, 1);		/* is_motion_mode_switchable */
		/* The hardware projects the motion of a reference that has some */
		bigwave_put(&b, enc->frame_num > 1, 1);	/* use_ref_frame_mvs */
	} else {
		bigwave_put(&b, 0, 1);		/* render_and_frame_size_different */
		bigwave_put(&b, 0, 1);		/* allow_intrabc */
	}
	bigwave_put(&b, 0, 1);			/* disable_frame_end_update_cdf */

	/* tile_info() */
	bigwave_put(&b, enc->uniform, 1);
	if (enc->uniform) {
		for (i = min_cols; i < max_cols; i++) {
			bigwave_put(&b, i < enc->tile_cols_log2, 1);
			if (i >= enc->tile_cols_log2)
				break;
		}
		if (max_rows)
			bigwave_put(&b, 0, 1);	/* increment_tile_rows_log2 */
	} else {
		u32 widest = 0;

		for (i = 0; i < enc->num_tiles; i++) {
			u32 size = enc->tile_start[i + 1] - enc->tile_start[i];

			bigwave_put_ns(&b, size - 1, min(sb_cols - enc->tile_start[i], 64U));
			widest = max(widest, size);
		}
		/* A single row, as the frame is smaller than a tile can be */
		bigwave_put_ns(&b, sb_rows - 1, min(sb_rows, max(sb_cols * sb_rows / widest, 1U)));
	}
	if (enc->tile_cols_log2) {
		/* The hardware keeps the probabilities of the last */
		bigwave_put(&b, enc->num_tiles - 1, enc->tile_cols_log2);
		bigwave_put(&b, 3, 2);		/* tile_size_bytes_minus_1 */
	}

	/* quantization_params() */
	bigwave_put(&b, enc->qidx, 8);
	bigwave_put(&b, 0, 1);			/* DeltaQYDc */
	bigwave_put(&b, 0, 1);			/* diff_uv_delta */
	bigwave_put(&b, 0, 1);			/* DeltaQUDc */
	bigwave_put(&b, 0, 1);			/* DeltaQUAc */
	bigwave_put(&b, 0, 1);			/* using_qmatrix */

	/* segmentation_params() */
	bigwave_put(&b, 1, 1);			/* segmentation_enabled */
	if (!enc->key) {
		bigwave_put(&b, 1, 1);		/* segmentation_update_map */
		bigwave_put(&b, 0, 1);		/* segmentation_temporal_update */
		bigwave_put(&b, 1, 1);		/* segmentation_update_data */
	}
	for (i = 0; i < V4L2_AV1_MAX_SEGMENTS; i++)
		for (j = 0; j < V4L2_AV1_SEG_LVL_MAX; j++) {
			bool on = j == V4L2_AV1_SEG_LVL_ALT_Q && bigwave_enc_seg_delta[i];

			bigwave_put(&b, on, 1);
			if (on)
				bigwave_put_su(&b, bigwave_enc_seg_delta[i], 9);
		}

	if (enc->qidx)
		bigwave_put(&b, 0, 1);		/* delta_q_present */

	/* loop_filter_params() */
	bigwave_put(&b, lf, 6);
	bigwave_put(&b, lf, 6);
	if (lf) {
		bigwave_put(&b, lf, 6);
		bigwave_put(&b, lf, 6);
	}
	bigwave_put(&b, 0, 3);			/* loop_filter_sharpness */
	bigwave_put(&b, 1, 1);			/* loop_filter_delta_enabled */
	bigwave_put(&b, 0, 1);			/* loop_filter_delta_update */

	/* cdef_params() */
	bigwave_put(&b, damping, 2);
	bigwave_put(&b, 0, 2);			/* cdef_bits */
	bigwave_put(&b, strength, 4);		/* cdef_y_pri_strength[0] */
	bigwave_put(&b, 0, 2);			/* cdef_y_sec_strength[0] */
	bigwave_put(&b, strength, 4);		/* cdef_uv_pri_strength[0] */
	bigwave_put(&b, 0, 2);			/* cdef_uv_sec_strength[0] */

	bigwave_put(&b, 1, 1);			/* tx_mode_select */
	if (!enc->key)
		bigwave_put(&b, 0, 1);		/* reference_select */
	bigwave_put(&b, 1, 1);			/* reduced_tx_set */
	if (!enc->key)
		for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
			bigwave_put(&b, 0, 1);	/* is_global */
	bigwave_byte_align(&b);

	/* tile_group_obu() */
	if (enc->num_tiles > 1) {
		bigwave_put(&b, 0, 1);		/* tile_start_and_end_present_flag */
		bigwave_byte_align(&b);
	}

	return b.pos / 8;
}

static u32 bigwave_put_obu(u8 *out, u32 type, const u8 *payload, u32 size)
{
	out[0] = type << 3 | BIT(1);	/* obu_has_size_field */
	out[1] = size;			/* all of these are short */
	if (size)
		memcpy(out + 2, payload, size);

	return size + 2;
}

/*
 * Write what comes before the tiles, ending where the hardware begins to write.
 * It leaves 4 bytes there before the first tile, as before every other one,
 * for its size.
 */
static void bigwave_enc_headers(struct bigwave_ctx *ctx, u8 *out)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u8 buf[BIGWAVE_ENC_HEADER_MAX / 2], frame[BIGWAVE_ENC_HEADER_MAX / 2];
	u32 len = 0, size, fh, pad, end;

	len += bigwave_put_obu(out + len, OBU_TEMPORAL_DELIMITER, NULL, 0);
	if (enc->key) {
		size = bigwave_enc_seq_header(ctx, buf);
		len += bigwave_put_obu(out + len, OBU_SEQUENCE_HEADER, buf, size);
	}

	fh = bigwave_enc_frame_header(ctx, frame);
	/* OBU header, and a size in 4 bytes that is filled in once known */
	end = len + 1 + 4 + fh;
	pad = -end & (BIGWAVE_ENC_STREAM_ALIGN - 1);
	if (pad) {
		/* A padding OBU takes its header, its size and trailing bits */
		if (pad < 3)
			pad += BIGWAVE_ENC_STREAM_ALIGN;
		out[len++] = OBU_PADDING << 3 | BIT(1);
		out[len++] = pad - 2;
		memset(out + len, 0, pad - 3);
		len += pad - 3;
		out[len++] = 0x80;
	}

	out[len++] = OBU_FRAME << 3 | BIT(1);
	enc->size_pos = len;
	len += 4;
	memcpy(out + len, frame, fh);
	enc->header_len = len + fh;
}

/* ---- probabilities ---- */

/* Those the encoder starts a key frame with: the decoder's, laid out otherwise */
static void bigwave_enc_init_cdfs(struct bigwave_ctx *ctx, u16 *out, u32 qidx)
{
	struct bigwave_av1_cdfs *dec;
	const u16 *from;
	int i, k;

	dec = kzalloc_obj(*dec);
	if (WARN_ON(!dec))
		return;

	bigwave_av1_init_cdfs(dec, qidx);
	from = (const u16 *)dec;
	memset(out, 0, BIGWAVE_ENC_CDF_SIZE);
	for (i = 0; i < ARRAY_SIZE(bigwave_enc_cdf_map); i++) {
		const struct bigwave_enc_cdf_copy *c = &bigwave_enc_cdf_map[i];

		for (k = 0; k < c->count; k++)
			memcpy(out + c->to + k * c->to_stride,
			       from + c->from + k * c->from_stride, c->len * 2);
	}
	kfree(dec);
}

/* ---- rate control ---- */

static u32 bigwave_enc_target_bits(const struct bigwave_enc_params *p)
{
	return div_u64((u64)p->bitrate * p->fps_den, max(p->fps_num, 1U));
}

/*
 * The lowest segment is 15 below the frame's quantizer, and a segment at 0
 * would be lossless, which the hardware does not code.
 */
#define BIGWAVE_ENC_MIN_QIDX		16U

static u32 bigwave_enc_pick_qidx(struct bigwave_ctx *ctx)
{
	const struct bigwave_enc_params *p = &ctx->params;
	struct bigwave_av1_enc *enc = &ctx->enc;

	if (p->rc_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ)
		return clamp((100 - p->quality) * 255 / 99, BIGWAVE_ENC_MIN_QIDX, 255U);

	/* Key frames are worth more bits, as the frames after them build on them */
	return enc->key ? max_t(int, enc->qidx_inter - 24, BIGWAVE_ENC_MIN_QIDX) :
			  enc->qidx_inter;
}

/*
 * Move the quantizer of inter frames by how far the last frame was from its
 * share of the bitrate, a little at a time for variable bitrates.
 */
static void bigwave_enc_rate_control(struct bigwave_ctx *ctx, u32 bytes)
{
	const struct bigwave_enc_params *p = &ctx->params;
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 target = bigwave_enc_target_bits(p);
	u32 ratio;
	int step;

	if (p->rc_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ || !target)
		return;

	/* A key frame is meant to be larger, by about this much */
	if (enc->key)
		target *= 4;

	/* In sixteenths of the target, with a little slack either way */
	ratio = min_t(u64, div_u64((u64)bytes * 8 * 16, target), 64);
	if (ratio > 17 || ratio < 15)
		step = clamp(((int)ratio - 16) * 3 / 2, -24, 24);
	else
		step = 0;
	if (p->rc_mode == V4L2_MPEG_VIDEO_BITRATE_MODE_VBR)
		step = clamp(step, -6, 6);

	enc->qidx_inter = clamp_t(int, enc->qidx_inter + step, BIGWAVE_ENC_MIN_QIDX, 255);
}

/* ---- registers ---- */

/* How large a frame is, which downstream tunes some fields by */
static int bigwave_enc_size_class(u32 pixels)
{
	static const u32 limits[] = { 307200, 921600, 2073600, 8294400 };
	int i;

	for (i = 0; i < ARRAY_SIZE(limits); i++)
		if (pixels < limits[i])
			break;

	return i;
}

/*
 * Fields that downstream sets to a fraction of the DC quantizer, which depends
 * on how large the frame is and whether it is a key frame. What they are for
 * is not known.
 */
static const struct {
	u8 num;
	u8 den;
} bigwave_enc_dc_fractions[5][2][5] = {
	{ { {1, 3}, {1, 12}, {36, 11}, {4, 1}, {6, 5} },
	  { {1, 3}, {1, 12}, {4, 5}, {3, 5}, {3, 4} } },
	{ { {1, 3}, {1, 12}, {36, 7}, {36, 5}, {18, 7} },
	  { {1, 3}, {1, 12}, {6, 5}, {12, 5}, {3, 5} } },
	{ { {1, 2}, {1, 14}, {6, 1}, {6, 1}, {18, 13} },
	  { {1, 2}, {1, 14}, {6, 5}, {24, 25}, {3, 5} } },
	{ { {1, 8}, {1, 7}, {18, 1}, {18, 1}, {9, 7} },
	  { {1, 8}, {1, 7}, {2, 1}, {15, 4}, {3, 10} } },
	{ { {1, 6}, {1, 9}, {12, 1}, {12, 1}, {18, 11} },
	  { {1, 6}, {1, 9}, {18, 5}, {36, 7}, {3, 5} } },
};

static void bigwave_enc_set_quantizer(struct bigwave_ctx *ctx, u32 *regs)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 width = ctx->decoded_fmt.width, height = ctx->decoded_fmt.height;
	static const struct bigwave_field dc_fields[] = {
		bwe_r219, bwe_r220, bwe_r247_hi, bwe_r248, bwe_r247_lo,
	};
	u32 q = enc->qidx, dc = bigwave_av1_dc_q[q];
	/* What libaom takes for the weight of distortion against rate */
	u32 lambda = 88 * dc * dc / 24;
	u32 lf, damping, strength;
	int i, c = bigwave_enc_size_class(width * height);

	if (q < 13)
		lambda = lambda * (23 - q) / 10;

	for (i = 0; i < V4L2_AV1_MAX_SEGMENTS; i++)
		bigwave_set(regs, bw_seg_quant(i), clamp((int)q + bigwave_enc_seg_delta[i], 0, 255));

	for (i = 0; i < ARRAY_SIZE(dc_fields); i++) {
		u32 val = dc * bigwave_enc_dc_fractions[c][!enc->key][i].num /
			  bigwave_enc_dc_fractions[c][!enc->key][i].den;

		bigwave_set(regs, dc_fields[i], min(val, BIT(dc_fields[i].width) - 1));
	}
	bigwave_set(regs, bwe_r222, dc / 4);
	bigwave_set(regs, bwe_r242, 3 * dc);
	bigwave_set(regs, bwe_lambda0, lambda);
	bigwave_set(regs, bwe_lambda1, lambda);
	bigwave_set(regs, bwe_lambda2, lambda);
	bigwave_set(regs, bwe_lambda_x2, 2 * lambda);
	bigwave_set(regs, bw_high_precision_mv, q < BIGWAVE_ENC_HIGH_PRECISION_MV_QIDX);
	bigwave_set(regs, bwe_r246_flags, enc->key ? 1 : 4);
	bigwave_set(regs, bwe_r229_qbucket, (q >> 4) + 1);
	bigwave_set(regs, bwe_r303_hi, max((int)q - 90, 0));
	bigwave_set(regs, bwe_r303_lo, max((int)q - 90, 0) >> 4);
	bigwave_set(regs, bwe_r525, 2 * (q >> 4) + (enc->key ? 3 : 2));
	if (enc->key) {
		bigwave_set(regs, bwe_r230, min((5 * dc) >> 10, 1U));
	} else {
		bigwave_set(regs, bwe_r299, clamp((7 * dc) >> 4, 6U, 512U));
		bigwave_set(regs, bwe_r527, clamp((7 * dc) >> 2, 26U, 2048U));
		bigwave_set(regs, bwe_r229_dc, (7 * dc) >> 2);
		bigwave_set(regs, bwe_lambda_inter, lambda);
	}

	bigwave_enc_filters(q, enc->key, &lf, &damping, &strength);
	for (i = 0; i < 4; i++)
		bigwave_set(regs, bw_lf_level(i), lf);
	bigwave_set(regs, bw_lf_level_shift, lf >= 32);
	bigwave_set(regs, bw_cdef_damping, damping);
	bigwave_set(regs, bw_cdef_y_pri(0), strength);
	bigwave_set(regs, bw_cdef_uv_pri(0), strength);

	bigwave_set(regs, bwe_target_bits,
		    min(bigwave_enc_target_bits(&ctx->params), BIT(bwe_target_bits.width) - 1));
}

static void bigwave_enc_set_size(struct bigwave_ctx *ctx, u32 *regs)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 width = ctx->decoded_fmt.width, height = ctx->decoded_fmt.height;
	u32 sb_cols = DIV_ROUND_UP(width, BIGWAVE_ENC_SB_SIZE);
	u32 sb_rows = DIV_ROUND_UP(height, BIGWAVE_ENC_SB_SIZE);
	u32 row64 = ctx->decoded_fmt.plane_fmt[0].bytesperline / 64;
	bool hbd = bigwave_enc_hbd(ctx);
	int i;

	bigwave_set(regs, bwe_small_frame, width * height <= 1280 * 720);
	bigwave_set(regs, bwe_width_al8_0, ALIGN(width, 8));
	bigwave_set(regs, bwe_width_al8_1, ALIGN(width, 8));
	bigwave_set(regs, bwe_width_al8_2, ALIGN(width, 8));
	bigwave_set(regs, bwe_height_al8_0, ALIGN(height, 8));
	bigwave_set(regs, bwe_height_al8_1, ALIGN(height, 8));
	bigwave_set(regs, bwe_height_al8_2, ALIGN(height, 8));
	bigwave_set(regs, bwe_width0, width);
	bigwave_set(regs, bwe_width1, width);
	bigwave_set(regs, bwe_width2, width);
	bigwave_set(regs, bwe_height0, height);
	bigwave_set(regs, bwe_height1, height);
	bigwave_set(regs, bwe_height2, height);
	bigwave_set(regs, bwe_row64_0, row64);
	bigwave_set(regs, bwe_row64_1, row64);
	bigwave_set(regs, bwe_row64_2, row64);
	bigwave_set(regs, bwe_row64_minus_1_0, row64 - 1);
	bigwave_set(regs, bwe_row64_minus_1_1, row64 - 1);
	bigwave_set(regs, bwe_row64_minus_1_2, row64 - 1);
	bigwave_set(regs, bwe_sb_cols, sb_cols);
	bigwave_set(regs, bw_high_bitdepth, hbd);
	bigwave_set(regs, bwe_depth_stages,
		    hbd ? BWE_DEPTH_STAGES_10BIT : BWE_DEPTH_STAGES_8BIT);
	if (!enc->key) {
		bigwave_set(regs, bwe_cols8, DIV_ROUND_UP(width, 8));
		bigwave_set(regs, bwe_rows8, DIV_ROUND_UP(height, 8));
	}

	for (i = 1; i < BIGWAVE_ENC_MAX_TILES; i++)
		bigwave_set(regs, bwe_tile_start(i), i < enc->num_tiles ? enc->tile_start[i] : 0);
	bigwave_set(regs, bw_tile_cols, enc->num_tiles);
	bigwave_set(regs, bwe_multi_tile, enc->num_tiles > 1);
	bigwave_set(regs, bwe_tiles_x2_sb_rows, 2 * enc->num_tiles * sb_rows);

	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
		bigwave_set(regs, bwe_area4096(i), (width * height) >> 12);
	/* In 8x8 blocks of 8 bits, so twice as many for 16-bit samples */
	bigwave_set(regs, bwe_blocks8, enc->key ? 0 :
		    BWE_BLOCKS8_INTER | (DIV_ROUND_UP(width, 8) * DIV_ROUND_UP(height, 8) << hbd));

	/* Larger frames have tuning of their own, whatever the depth */
	if (width * height > 1280 * 720)
		for (i = 0; i < ARRAY_SIZE(bigwave_enc_large); i++) {
			const struct bigwave_enc_mask *m = &bigwave_enc_large[i];
			u32 mask = enc->key ? m->key_mask : m->inter_mask;

			regs[m->reg] = (regs[m->reg] & ~mask) | (enc->key ? m->key : m->inter);
		}
}

static void bigwave_enc_set_reference(struct bigwave_ctx *ctx, u32 *regs,
				      const struct bigwave_enc_slot *ref)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 width = ALIGN(ctx->decoded_fmt.width, 8), height = ALIGN(ctx->decoded_fmt.height, 8);
	u32 *table = enc->ref_table.cpu;
	int i;

	memset(table, 0, BIGWAVE_REF_TABLE_SIZE);
	bigwave_set(table, bwt_head_lo, 0x00000c00);
	bigwave_set(table, bwt_head_hi, 0x08c80000);
	bigwave_set(table, bwt_tail0, 0x1edb0000);
	bigwave_set_addr(regs, BW_ADDR_REF_TABLE, enc->ref_table.dma);
	if (enc->key)
		return;

	bigwave_set_addr(regs, BW_ADDR_REF(0), ref->rec.dma);
	bigwave_set_addr(regs, BWE_ADDR_REF_MVS(0), ref->mvs.dma);
	bigwave_set_addr(regs, BWE_ADDR_REF_MVS(1), ref->mvs.dma);
	bigwave_set_addr(regs, BWE_ADDR_REF_INFO, ref->info.dma);

	/* The same frame for all seven */
	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		bigwave_set(table, bwt_ref_compressed(i), BIGWAVE_REF_COMPRESSED);
		bigwave_set(table, bwt_ref(i), lower_32_bits(ref->rec.dma));
		bigwave_set(table, bwt_ref_index(i), lower_32_bits(ref->index.dma));
		bigwave_set(table, bwt_ref_width(i), width);
		bigwave_set(table, bwt_ref_height(i), height);
		bigwave_set(table, bwt_ref_cb_width(i), width / 2);
		bigwave_set(table, bwt_ref_cb_height(i), height / 2);
		bigwave_set(table, bwt_ref_cr_width(i), width / 2);
		bigwave_set(table, bwt_ref_cr_height(i), height / 2);
		bigwave_set(table, bwt_ref_order_y(i), BIGWAVE_ENC_REC_ORDER_Y);
		bigwave_set(table, bwt_ref_order_cb(i), BIGWAVE_ENC_REC_ORDER_C);
		bigwave_set(table, bwt_ref_order_cr(i), BIGWAVE_ENC_REC_ORDER_C);
	}
	bigwave_set(table, bwt_high_bitdepth, bigwave_enc_hbd(ctx));
}

/* ---- buffers ---- */

static void bigwave_enc_free(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	struct bigwave_dev *bw = ctx->dev;
	int i;

	for (i = 0; i < ARRAY_SIZE(enc->slots); i++) {
		bigwave_free(bw, &enc->slots[i].rec);
		bigwave_free(bw, &enc->slots[i].index);
		bigwave_free(bw, &enc->slots[i].mvs);
		bigwave_free(bw, &enc->slots[i].info);
	}
	for (i = 0; i < ARRAY_SIZE(enc->cdfs); i++)
		bigwave_free(bw, &enc->cdfs[i]);
	bigwave_free(bw, &enc->stats);
	bigwave_free(bw, &enc->zero);
	bigwave_free(bw, &enc->tile_cols);
	bigwave_free(bw, &enc->lines);
	bigwave_free(bw, &enc->ref_table);
	kfree(enc->regs);
	enc->regs = NULL;
}

void bigwave_av1_enc_exit(struct bigwave_ctx *ctx)
{
	bigwave_enc_free(ctx);
}

/* Sizes per superblock, from what downstream allocates */
#define BIGWAVE_ENC_REC_SB_SIZE		12288
#define BIGWAVE_ENC_INDEX_SB_SIZE	32
#define BIGWAVE_ENC_MVS_SB_SIZE		512
#define BIGWAVE_ENC_INFO_SB_SIZE	128
#define BIGWAVE_ENC_TILE_COL_SB_SIZE	1024

int bigwave_av1_enc_init(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	struct bigwave_dev *bw = ctx->dev;
	u32 sb_cols = DIV_ROUND_UP(ctx->decoded_fmt.width, BIGWAVE_ENC_SB_SIZE);
	u32 sb_rows = DIV_ROUND_UP(ctx->decoded_fmt.height, BIGWAVE_ENC_SB_SIZE);
	u32 sbs = sb_cols * sb_rows;
	unsigned long nomap = DMA_ATTR_NO_KERNEL_MAPPING;
	int i, ret = 0;

	memset(enc, 0, sizeof(*enc));
	enc->regs = kcalloc(BIGWAVE_NUM_REGS + 3, sizeof(*enc->regs), GFP_KERNEL);
	if (!enc->regs)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(enc->slots) && !ret; i++) {
		struct bigwave_enc_slot *s = &enc->slots[i];

		ret = bigwave_alloc(bw, &s->rec, sbs * BIGWAVE_ENC_REC_SB_SIZE + SZ_32K, nomap) ?:
		      bigwave_alloc(bw, &s->index, sbs * BIGWAVE_ENC_INDEX_SB_SIZE + SZ_4K, nomap) ?:
		      bigwave_alloc(bw, &s->mvs, sbs * BIGWAVE_ENC_MVS_SB_SIZE + SZ_4K, nomap) ?:
		      bigwave_alloc(bw, &s->info, sbs * BIGWAVE_ENC_INFO_SB_SIZE + SZ_4K, nomap);
	}
	for (i = 0; i < ARRAY_SIZE(enc->cdfs) && !ret; i++)
		ret = bigwave_alloc(bw, &enc->cdfs[i], BIGWAVE_ENC_CDF_SIZE, 0);
	ret = ret ?:
	      bigwave_alloc(bw, &enc->stats, sbs * BIGWAVE_ENC_INDEX_SB_SIZE + SZ_4K, nomap) ?:
	      bigwave_alloc(bw, &enc->zero, sbs * BIGWAVE_ENC_INDEX_SB_SIZE + SZ_4K, 0) ?:
	      bigwave_alloc(bw, &enc->tile_cols,
			    sb_cols * BIGWAVE_ENC_TILE_COL_SB_SIZE + SZ_4K, 0) ?:
	      bigwave_alloc(bw, &enc->lines, BWE_LINES_SIZE + BWE_LINES3_SIZE, 0) ?:
	      bigwave_alloc(bw, &enc->ref_table, BIGWAVE_REF_TABLE_SIZE, 0);
	if (ret) {
		bigwave_enc_free(ctx);
		return ret;
	}

	/* The hardware reads these as they are */
	memset(enc->zero.cpu, 0, enc->zero.size);
	memset(enc->tile_cols.cpu, 0, enc->tile_cols.size);
	memset(enc->lines.cpu, 0, enc->lines.size);

	enc->qidx_inter = 128;

	return 0;
}

/* Tiles of at most 8 superblocks, as even as they can be */
static void bigwave_enc_set_tiles(struct bigwave_ctx *ctx)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 sb_cols = DIV_ROUND_UP(ctx->decoded_fmt.width, BIGWAVE_ENC_SB_SIZE);
	u32 n = DIV_ROUND_UP(sb_cols, 8), width, i;

	enc->num_tiles = n;
	enc->tile_cols_log2 = order_base_2(n);
	width = DIV_ROUND_UP(sb_cols, BIT(enc->tile_cols_log2));
	enc->uniform = DIV_ROUND_UP(sb_cols, width) == n && width <= 8;
	for (i = 0; i <= n; i++)
		enc->tile_start[i] = enc->uniform ? min(i * width, sb_cols) :
				     i * (sb_cols / n) + max_t(int, i - (n - sb_cols % n), 0);
}

static bool bigwave_enc_is_key(struct bigwave_ctx *ctx)
{
	struct bigwave_enc_params *p = &ctx->params;
	struct bigwave_av1_enc *enc = &ctx->enc;

	return !enc->frame_num || p->force_key || (p->gop_size && enc->frame_num >= p->gop_size);
}

int bigwave_av1_enc_run(struct bigwave_ctx *ctx, struct vb2_v4l2_buffer *src,
			struct vb2_v4l2_buffer *dst)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 width = ctx->decoded_fmt.width, height = ctx->decoded_fmt.height;
	u32 stride = ctx->decoded_fmt.plane_fmt[0].bytesperline;
	dma_addr_t in = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t out = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	size_t out_size = vb2_plane_size(&dst->vb2_buf, 0);
	struct bigwave_enc_slot *cur, *ref;
	u8 *coded = vb2_plane_vaddr(&dst->vb2_buf, 0);
	u32 *regs = enc->regs;
	dma_addr_t start, end;
	int i;

	if (!coded || out_size < BIGWAVE_ENC_HEADER_MAX + 2 * SZ_4K)
		return -EINVAL;

	enc->key = bigwave_enc_is_key(ctx);
	if (enc->key) {
		enc->frame_num = 0;
		enc->order_hint = 0;
		ctx->params.force_key = false;
	}
	enc->qidx = bigwave_enc_pick_qidx(ctx);
	cur = &enc->slots[enc->frame_num & 1];
	ref = &enc->slots[!(enc->frame_num & 1)];

	bigwave_enc_set_tiles(ctx);
	bigwave_enc_headers(ctx, coded);

	memset(regs, 0, (BIGWAVE_NUM_REGS + 3) * sizeof(*regs));
	for (i = 0; i < ARRAY_SIZE(bigwave_enc_defaults); i++) {
		const struct bigwave_enc_default *d = &bigwave_enc_defaults[i];

		/* The first inter frame refers to one without motion vectors */
		regs[d->reg] = enc->key ? d->key : ref->intra ? d->inter1 : d->inter;
	}

	bigwave_enc_set_quantizer(ctx, regs);
	bigwave_enc_set_size(ctx, regs);
	bigwave_set(regs, bwe_rec_order_y, BIGWAVE_ENC_REC_ORDER_Y);
	bigwave_set(regs, bwe_rec_order_c, BIGWAVE_ENC_REC_ORDER_C);

	if (enc->key)
		bigwave_enc_init_cdfs(ctx, enc->cdfs[1].cpu, enc->qidx);

	start = out + enc->header_len;
	end = out + out_size - SZ_4K;
	bigwave_set_addr(regs, BW_ADDR_STREAM, start);
	bigwave_set_addr(regs, BWE_ADDR_STREAM_END, end);
	bigwave_set(regs, bwe_stream_space, (end - start) / 128);

	bigwave_set_addr(regs, BWE_ADDR_INPUT_Y, in);
	bigwave_set_addr(regs, BWE_ADDR_INPUT_C, in + stride * height);
	bigwave_set_addr(regs, BWE_ADDR_INPUT_C_INTERLEAVED, (in + stride * height) | 1);
	bigwave_set_addr(regs, BW_ADDR_REC, cur->rec.dma);
	bigwave_set_addr(regs, BW_ADDR_REC_INDEX_C, cur->index.dma);
	bigwave_set_addr(regs, BW_ADDR_MVS, cur->mvs.dma);
	bigwave_set_addr(regs, BWE_ADDR_INFO, cur->info.dma);
	bigwave_set_addr(regs, BW_ADDR_CDF_IN, enc->cdfs[1].dma);
	bigwave_set_addr(regs, BW_ADDR_CDF_OUT, enc->cdfs[0].dma);
	bigwave_set_addr(regs, BWE_ADDR_STATS, enc->stats.dma);
	bigwave_set_addr(regs, BWE_ADDR_ZERO0, enc->zero.dma);
	bigwave_set_addr(regs, BWE_ADDR_ZERO1, enc->zero.dma);
	bigwave_set_addr(regs, BWE_ADDR_ZERO2, enc->zero.dma);
	bigwave_set_addr(regs, BWE_ADDR_ZERO3, enc->zero.dma);
	bigwave_set_addr(regs, BW_ADDR_TILE_COL_OUT, enc->tile_cols.dma);
	bigwave_set_addr(regs, BW_ADDR_TILE_COL_IN, enc->tile_cols.dma);
	bigwave_set_addr(regs, BWE_ADDR_LINES0, enc->lines.dma);
	bigwave_set_addr(regs, BWE_ADDR_LINES1, enc->lines.dma + BWE_LINES1_OFFSET);
	bigwave_set_addr(regs, BWE_ADDR_LINES2, enc->lines.dma + BWE_LINES2_OFFSET);
	bigwave_set_addr(regs, BWE_ADDR_LINES3, enc->lines.dma + BWE_LINES_SIZE);
	bigwave_enc_set_reference(ctx, regs, ref);

	bigwave_start(ctx, regs, width * height);

	return 0;
}

/* Put the sizes of the tiles where the hardware left room for them */
static u32 bigwave_enc_finish_tiles(struct bigwave_ctx *ctx, u8 *coded)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	u32 pos = enc->header_len, i;

	for (i = 0; i < enc->num_tiles; i++) {
		u32 size = enc->tile_sizes[i];

		if (i < enc->num_tiles - 1) {
			put_unaligned_le32(size - 1, coded + pos);
			pos += BIGWAVE_ENC_TILE_GAP + size;
		} else {
			/* The last tile has no size, yet a gap was left for it */
			memmove(coded + pos, coded + pos + BIGWAVE_ENC_TILE_GAP, size);
			pos += size;
		}
	}

	return pos;
}

int bigwave_av1_enc_done(struct bigwave_ctx *ctx, struct vb2_v4l2_buffer *dst)
{
	struct bigwave_av1_enc *enc = &ctx->enc;
	struct bigwave_dev *bw = ctx->dev;
	u8 *coded = vb2_plane_vaddr(&dst->vb2_buf, 0);
	u32 sizes[BIGWAVE_ENC_TILE_SIZE_REGS + 1] = {};
	u32 end, obu, i;

	for (i = 0; i < BIGWAVE_ENC_TILE_SIZE_REGS; i++)
		sizes[i] = readl(bw->regs + (BIGWAVE_REG_ENC_TILE_SIZES + i) * 4);
	/* A single tile gets the whole register */
	if (enc->num_tiles == 1)
		enc->tile_sizes[0] = sizes[0];
	else
		for (i = 0; i < enc->num_tiles; i++)
			enc->tile_sizes[i] = bigwave_get(sizes, bwe_tile_size(i));

	end = bigwave_enc_finish_tiles(ctx, coded);
	if (end > vb2_plane_size(&dst->vb2_buf, 0))
		return -ENOSPC;

	/* The frame OBU runs from after its size to the end */
	obu = end - enc->size_pos - 4;
	coded[enc->size_pos] = 0x80 | (obu & 0x7f);
	coded[enc->size_pos + 1] = 0x80 | ((obu >> 7) & 0x7f);
	coded[enc->size_pos + 2] = 0x80 | ((obu >> 14) & 0x7f);
	coded[enc->size_pos + 3] = (obu >> 21) & 0x7f;

	vb2_set_plane_payload(&dst->vb2_buf, 0, end);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME);
	dst->flags |= enc->key ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;

	bigwave_enc_rate_control(ctx, end);

	/* What came out of this frame goes into the next */
	swap(enc->cdfs[0], enc->cdfs[1]);
	enc->slots[enc->frame_num & 1].intra = enc->key;
	enc->frame_num++;
	enc->order_hint++;

	return 0;
}
