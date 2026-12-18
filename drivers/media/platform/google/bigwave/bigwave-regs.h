/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google BigWave registers
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The codec, as the downstream kernel calls it, takes the description of a
 * frame as one long string of bits. Fields follow each other without regard to
 * the registers, so that they may begin in one and end in the next. There is no
 * documentation. All of this was found by watching what changes along with the
 * headers of a stream.
 */

#ifndef _BIGWAVE_REGS_H_
#define _BIGWAVE_REGS_H_

#include <linux/bits.h>
#include <linux/types.h>
#include <linux/wordpart.h>

/* Those from 533 on read as all ones */
#define BIGWAVE_NUM_REGS			533

#define BIGWAVE_REG_ID				0x000
#define BIGWAVE_REG_CONFIG			0x004
#define BIGWAVE_REG_STATUS			0x008
#define BIGWAVE_STATUS_ENABLE			BIT(0)
#define BIGWAVE_STATUS_DECODE			BIT(1)
#define BIGWAVE_STATUS_TIMEOUT			BIT(2)
#define BIGWAVE_STATUS_BUS_ERROR		BIT(3)
#define BIGWAVE_STATUS_FRAME_READY		BIT(4)
#define BIGWAVE_STATUS_DEC_ERROR		BIT(5)
#define BIGWAVE_STATUS_IRQ			BIT(6)
#define BIGWAVE_STATUS_IRQ_MASK			GENMASK(6, 2)
#define BIGWAVE_STATUS_CODING_MODE		GENMASK(22, 21)
/* AV1, and what is always set along with it */
#define BIGWAVE_STATUS_AV1			0x00243800

/**
 * struct bigwave_field - where a value goes
 *
 * @pos:	Its first bit, counted from the start of the registers.
 * @width:	How many bits there are.
 */
struct bigwave_field {
	u16 pos;
	u8 width;
};

#define BW(_reg, _bit, _width) \
	((struct bigwave_field) { .pos = (_reg) * 32 + (_bit), .width = (_width) })

static inline void bigwave_set(u32 *words, struct bigwave_field field, u32 val)
{
	u32 *word = words + field.pos / 32;
	unsigned int shift = field.pos % 32;
	u64 mask = GENMASK_ULL(field.width - 1, 0) << shift;
	u64 bits = ((u64)val << shift) & mask;

	word[0] = (word[0] & ~lower_32_bits(mask)) | lower_32_bits(bits);
	if (upper_32_bits(mask))
		word[1] = (word[1] & ~upper_32_bits(mask)) | upper_32_bits(bits);
}

static inline u32 bigwave_get(const u32 *words, struct bigwave_field field)
{
	const u32 *word = words + field.pos / 32;
	unsigned int shift = field.pos % 32;
	u64 bits = word[0];

	if (shift + field.width > 32)
		bits |= (u64)word[1] << 32;

	return (bits >> shift) & GENMASK_ULL(field.width - 1, 0);
}

static inline void bigwave_set_addr(u32 *regs, unsigned int reg, dma_addr_t addr)
{
	regs[reg - 1] = upper_32_bits(addr);
	regs[reg] = lower_32_bits(addr);
}

/* Addresses have 64 bits, with the upper half first */
#define BW_ADDR_STREAM				17
/* First three, then the other four */
#define BW_ADDR_REF(i)				((i) < 3 ? 31 + 6 * (i) : 125 + 6 * ((i) - 3))
#define BW_ADDR_REF_INDEX_Y(i)			(BW_ADDR_REF(i) + 2)
#define BW_ADDR_REF_INDEX_C(i)			(BW_ADDR_REF(i) + 4)
#define BW_ADDR_REC				49
#define BW_ADDR_REC_INDEX_Y			51
#define BW_ADDR_REC_INDEX_C			59
#define BW_ADDR_CDF_OUT				61
#define BW_ADDR_CDF_IN				63
/* Written to one, and read from the other */
#define BW_ADDR_TILE_COL_OUT			65
#define BW_ADDR_TILE_COL_IN			67
#define BW_ADDR_MFMV(i)				((i) ? 151 + 2 * (i) : 69)
#define BW_ADDR_MVS				71
#define BW_ADDR_TILE_INFO			79
#define BW_ADDR_LINE0				81
#define BW_ADDR_LINE1				95
#define BW_ADDR_GLOBAL_MODEL			99
#define BW_ADDR_OUT_Y				101
#define BW_ADDR_OUT_CB				103
#define BW_ADDR_OUT_CR				105
#define BW_ADDR_LINE2				107
#define BW_ADDR_LINE3				109
#define BW_ADDR_LINE4				111
#define BW_ADDR_LINE5				117
#define BW_ADDR_LINE6				119
#define BW_ADDR_REF_TABLE			123
#define BW_ADDR_FILM_GRAIN			149
#define BW_ADDR_SEGMENT_MAP			157
#define BW_ADDR_LINE7				163
#define BW_ADDR_LINE8				165
#define BW_ADDR_LINE9				167

#define bw_seg_enable				BW(2, 14, 1)
#define bw_seg_update_map			BW(2, 15, 1)
#define bw_seg_temporal_update			BW(2, 16, 1)

#define bw_output_enable			BW(3, 20, 1)
#define bw_output_format			BW(3, 21, 3)
#define BIGWAVE_OUTPUT_NV12			2
#define BIGWAVE_OUTPUT_P010			5

#define bw_context_tile_in_first_col		BW(186, 13, 1)
#define bw_mi_cols_0				BW(188, 11, 14)
#define bw_mi_rows_0				BW(188, 25, 14)
#define bw_inter_0				BW(198, 19, 1)

#define bw_delta_q_y_dc				BW(203, 14, 7)
#define bw_delta_q_u_dc				BW(203, 21, 7)
#define bw_delta_q_u_ac				BW(203, 28, 7)
#define bw_seg_quant(i)				BW(204, 3 + 8 * (i), 8)

#define bw_lf_level_shift			BW(208, 4, 1)
#define bw_lf_mode_delta(i)			BW(208, 5 + 7 * (i), 7)
#define bw_lf_ref_delta(i)			((i) < 4 ? BW(208, 19 + 7 * (i), 7) : \
							   BW(340, 14 + 7 * ((i) - 4), 7))
#define bw_lf_disable				BW(209, 17, 1)
#define bw_lf_sharpness				BW(209, 18, 3)

#define bw_ref_dims_pos(i)			((i) < 3 ? 209 * 32 + 21 + 28 * (i) : \
							   313 * 32 + 25 + 28 * ((i) - 3))
#define bw_ref_width(i)				BW(0, bw_ref_dims_pos(i), 14)
#define bw_ref_height(i)			BW(0, bw_ref_dims_pos(i) + 14, 14)
#define bw_ref_scale_pos(i)			((i) == 0 ? 212 * 32 + 10 : \
						 (i) < 3 ? 280 * 32 + 15 + 32 * ((i) - 1) : \
							   317 * 32 + 9 + 32 * ((i) - 3))
#define bw_ref_scale_x(i)			BW(0, bw_ref_scale_pos(i), 16)
#define bw_ref_scale_y(i)			BW(0, bw_ref_scale_pos(i) + 16, 16)
#define bw_ref_scaled				BW(212, 9, 1)

#define bw_reference_select			BW(216, 19, 1)
#define bw_high_precision_mv			BW(217, 1, 1)
#define bw_use_ref_frame_mvs			BW(217, 2, 1)
#define bw_tx_mode				BW(217, 3, 3)
#define bw_lossless				BW(217, 6, 1)
#define bw_interpolation_filter			BW(217, 7, 3)

#define bw_rec_order_lo				BW(249, 5, 24)
#define bw_rec_order_hi				BW(249, 29, 24)

#define bw_pad_width				BW(270, 6, 3)
#define bw_pad_height				BW(270, 9, 3)

#define bw_seg_ref(i)				BW(277, 26 + 4 * (i), 4)
#define bw_seg_skip(i)				BW(278, 26 + (i), 1)
#define bw_stream_offset			BW(279, 2, 5)
#define bw_stream_len				BW(279, 7, 25)
#define bw_high_bitdepth			BW(280, 7, 1)
#define bw_tile_cols_log2			BW(280, 8, 3)
#define bw_tile_enable				BW(280, 14, 1)

#define bw_tile_size_mag			BW(289, 30, 2)
#define bw_reduced_tx_set			BW(290, 0, 1)
#define bw_screen_content_tools			BW(290, 1, 1)
#define bw_intrabc				BW(290, 2, 1)
#define bw_force_integer_mv			BW(290, 3, 1)
#define bw_base_q_idx				BW(290, 9, 8)

#define bw_mi_rows_1				BW(298, 10, 14)
#define bw_mi_cols_1				BW(298, 26, 14)
#define bw_mi_rows_2				BW(299, 8, 14)

#define bw_qm_y					BW(304, 18, 4)
#define bw_qm_u					BW(304, 22, 4)
#define bw_qm_v					BW(304, 26, 4)
#define bw_mono_chrome				BW(304, 31, 1)

#define bw_tile_cols				BW(305, 0, 7)
#define bw_tile_rows				BW(305, 7, 7)
#define bw_context_tile				BW(305, 14, 7)
#define bw_seg_quant_sign(i)			BW(305, 29 + (i), 1)
#define bw_delta_q_present			BW(306, 6, 1)
#define bw_delta_q_res				BW(306, 7, 2)
#define bw_interintra_compound			BW(306, 9, 1)
#define bw_masked_compound			BW(306, 10, 1)
#define bw_global_motion_type(i)		BW(306, 11 + 2 * (i), 2)

#define bw_ref_resized				BW(321, 6, 1)
#define bw_inter_1				BW(321, 7, 1)
/* Whether a reference is ahead of the frame */
#define bw_ref_sign_bias(i)			((i) < 3 ? BW(216, 30 + (i), 1) : \
							   BW(321, 6 + (i), 1))
#define bw_show_frame				BW(321, 13, 1)
#define bw_dual_filter				BW(321, 14, 1)
#define bw_jnt_comp				BW(321, 15, 1)
#define bw_cdef_enable				BW(321, 16, 1)
#define bw_delta_q_v_dc				BW(321, 17, 7)
#define bw_delta_q_v_ac				BW(321, 24, 7)
#define bw_intra_edge_filter			BW(321, 31, 1)

#define bw_filter_intra				BW(322, 0, 1)
#define bw_lf_level(i)				BW(322, 1 + 6 * (i), 6)
/* vertical and horizontal edges of luma, then both planes of chroma */
#define bw_seg_lf(feature, i)			BW(322, 25 + 56 * (feature) + 7 * (i), 7)
#define bw_seg_globalmv(i)			BW(329, 25 + (i), 1)

#define bw_delta_lf_present			BW(330, 1, 1)
#define bw_delta_lf_multi			BW(330, 2, 1)
#define bw_delta_lf_res				BW(330, 3, 2)
#define bw_motion_mode_switchable		BW(330, 5, 1)
#define bw_mfmv_enable(i)			BW(330, 6 + (i), 1)
#define bw_seg_use_prev_map			BW(330, 9, 1)
/* from a reference to the frame, and from the frame to a reference */
#define bw_ref_dist(i)				BW(330, 10 + 9 * (i), 9)
#define bw_ref_dist_neg(i)			BW(332, 9 + 9 * (i), 9)
#define bw_mfmv_ref(i)				BW(334, 8 + 3 * (i), 3)
#define bw_mfmv_dist(i, j)			BW(334, 17 + 9 * (7 * (i) + (j)), 9)

#define bw_cdef_damping				BW(341, 10, 2)
#define bw_cdef_bits				BW(341, 12, 2)
#define bw_cdef_y_pri(i)			BW(341, 14 + 4 * (i), 4)
#define bw_cdef_y_sec(i)			BW(342, 14 + 2 * (i), 2)
#define bw_cdef_uv_pri(i)			BW(342, 30 + 4 * (i), 4)
#define bw_cdef_uv_sec(i)			BW(343, 30 + 2 * (i), 2)

#define bw_superres_enable			BW(344, 14, 1)
#define bw_superres_denom_minus9		BW(344, 15, 3)
#define bw_upscaled_width			BW(344, 18, 14)
#define bw_superres_luma_step			BW(345, 0, 14)
#define bw_superres_chroma_step			BW(345, 14, 14)
#define bw_superres_luma_subpel_x		BW(345, 28, 14)
#define bw_superres_chroma_subpel_x		BW(346, 10, 14)

#define bw_lr_type(i)				BW(346, 24 + 2 * (i), 2)
#define bw_lr_unit_size(i)			BW(346, 30 + 2 * (i), 2)

#define bw_apply_grain				BW(347, 5, 1)
#define bw_num_y_points_b			BW(347, 6, 1)
#define bw_num_cb_points_b			BW(347, 7, 1)
#define bw_num_cr_points_b			BW(347, 8, 1)
#define bw_scaling_shift			BW(347, 9, 4)
#define bw_cb_mult				BW(347, 13, 8)
#define bw_cb_luma_mult				BW(347, 21, 8)
#define bw_cb_offset				BW(347, 29, 9)
#define bw_cr_mult				BW(348, 6, 8)
#define bw_cr_luma_mult				BW(348, 14, 8)
#define bw_cr_offset				BW(348, 22, 9)
#define bw_overlap				BW(348, 31, 1)
#define bw_clip_to_restricted_range		BW(349, 0, 1)
#define bw_chroma_scaling_from_luma		BW(349, 1, 1)
#define bw_random_seed				BW(349, 2, 16)

#define bw_skip_mode				BW(349, 18, 1)
#define bw_skip_mode_ref(i)			BW(349, 19 + 4 * (i), 4)
#define bw_disable_cdf_update			BW(349, 27, 1)
#define bw_seg_id_pre_skip			BW(349, 28, 1)
#define bw_seg_last_active			BW(349, 29, 3)
#define bw_use_128x128_superblock		BW(350, 0, 1)
#define bw_allow_warped_motion			BW(350, 1, 1)

/*
 * A table in memory tells about the references once more. Here the fields are
 * counted from its start. Sizes are those of all seven, and then those of their
 * chroma planes.
 */
#define bwt_head_lo				BW(0, 0, 32)
#define bwt_head_hi				BW(1, 0, 32)
/* Two bits for each, with others between them */
#define bwt_ref_compressed(i)			BW(0, 18 + 5 * (i), 3)
#define BIGWAVE_REF_COMPRESSED			5
#define bwt_ref(i)				BW(5 + 2 * (i), 0, 32)
#define bwt_ref_index(i)			BW(65 + 2 * (i), 0, 32)
#define bwt_ref_width(i)			BW(124, 28 * (i), 14)
#define bwt_ref_height(i)			BW(124, 28 * (i) + 14, 14)
#define bwt_ref_cb_width(i)			BW(124, 196 + 26 * (i), 13)
#define bwt_ref_cb_height(i)			BW(124, 196 + 26 * (i) + 13, 13)
#define bwt_ref_cr_width(i)			bwt_ref_cb_width((i) + 7)
#define bwt_ref_cr_height(i)			bwt_ref_cb_height((i) + 7)
#define bwt_ref_order_y(i)			BW(141, 16 + 72 * (i), 24)
#define bwt_ref_order_cb(i)			BW(141, 16 + 72 * (i) + 24, 24)
#define bwt_ref_order_cr(i)			BW(141, 16 + 72 * (i) + 48, 24)
#define bwt_tail0				BW(177, 0, 32)
#define bwt_high_bitdepth			BW(179, 31, 1)
#define bwt_tail1				BW(180, 0, 32)
#define BIGWAVE_REF_TABLE_SIZE			(181 * 4)

/*
 * The encoder takes the same string of bits, with the fields of the decoder
 * where it has them, and those below besides. Where a field is named after its
 * register, nothing more is known of it than what downstream puts in it.
 */
#define BIGWAVE_ENC_STATUS_DONE			(BIGWAVE_STATUS_FRAME_READY | BIGWAVE_STATUS_IRQ)
/* From 172 on, what was written of each tile, in 24 bits each */
#define BIGWAVE_REG_ENC_TILE_SIZES		172
#define BIGWAVE_ENC_TILE_SIZE_REGS		6
#define bwe_tile_size(i)			BW(0, 24 * (i), 24)
#define BWE_ADDR_REF_INFO			81
#define BWE_ADDR_INFO				95
#define BWE_ADDR_REF_MVS(i)			((i) ? 153 : 69)
#define BWE_ADDR_INPUT_Y			53
#define BWE_ADDR_INPUT_C			55
#define BWE_ADDR_INPUT_C_INTERLEAVED		57
#define BWE_ADDR_STATS				19
#define BWE_ADDR_ZERO0				29
#define BWE_ADDR_ZERO1				97
#define BWE_ADDR_ZERO2				159
#define BWE_ADDR_ZERO3				161
#define BWE_ADDR_LINES0				109
#define BWE_ADDR_LINES1				111
#define BWE_ADDR_LINES2				119
#define BWE_ADDR_LINES3				163
#define BWE_LINES1_OFFSET			0x2000
#define BWE_LINES2_OFFSET			0x8000
#define BWE_LINES_SIZE				0xa000
#define BWE_LINES3_SIZE				0xc0000
/* Where it may write no further, which keeps a page for itself */
#define BWE_ADDR_STREAM_END			515

#define bwe_small_frame				BW(3, 27, 1)
#define bwe_stream_space			BW(10, 18, 20)
#define bwe_width_al8_0				BW(185, 31, 14)
#define bwe_width_al8_1				BW(188, 9, 14)
#define bwe_width_al8_2				BW(298, 24, 13)
#define bwe_height_al8_0			BW(188, 23, 14)
#define bwe_height_al8_1			BW(298, 8, 13)
#define bwe_height_al8_2			BW(299, 6, 12)
#define bwe_width0				BW(189, 5, 14)
#define bwe_width1				BW(190, 1, 14)
#define bwe_width2				BW(344, 18, 14)
#define bwe_height0				BW(189, 19, 13)
#define bwe_height1				BW(190, 15, 13)
#define bwe_height2				BW(297, 4, 13)
/* Source rows in units of 64 bytes, and that less one */
#define bwe_row64_0				BW(199, 4, 8)
#define bwe_row64_1				BW(199, 20, 8)
#define bwe_row64_2				BW(200, 4, 8)
#define bwe_row64_minus_1_0			BW(300, 15, 7)
#define bwe_row64_minus_1_1			BW(301, 2, 7)
#define bwe_row64_minus_1_2			BW(301, 21, 7)
#define bwe_sb_cols				BW(296, 28, 8)
/* The depth of the stages that take the source, for bw_high_bitdepth */
#define bwe_depth_stages			BW(297, 18, 4)
#define BWE_DEPTH_STAGES_8BIT			0x1
#define BWE_DEPTH_STAGES_10BIT			0xf
#define bwe_cols8				BW(209, 24, 10)
#define bwe_rows8				BW(210, 6, 10)
#define bwe_tile_start(i)			BW(213, 10 + 7 * ((i) - 1), 7)
#define bwe_tiles_x2_sb_rows			BW(445, 0, 28)
#define bwe_area4096(i)				BW(383 + 4 * (i), 0, 12)
#define bwe_blocks8				BW(419, 0, 27)
#define BWE_BLOCKS8_INTER			BIT(26)
#define bwe_multi_tile				BW(321, 31, 1)

#define bwe_lambda0				BW(221, 10, 23)
#define bwe_lambda1				BW(227, 13, 23)
#define bwe_lambda2				BW(531, 29, 23)
#define bwe_lambda_inter			BW(228, 13, 23)
#define bwe_lambda_x2				BW(524, 16, 24)
#define bwe_r219				BW(219, 10, 9)
#define bwe_r220				BW(220, 10, 7)
#define bwe_r222				BW(222, 10, 9)
#define bwe_r242				BW(242, 10, 12)
#define bwe_r247_hi				BW(247, 16, 14)
#define bwe_r247_lo				BW(247, 0, 11)
#define bwe_r248				BW(248, 1, 14)
#define bwe_r246_flags				BW(246, 28, 3)
#define bwe_r230				BW(230, 0, 5)
#define bwe_r299				BW(299, 22, 10)
#define bwe_r527				BW(527, 1, 12)
#define bwe_r229_qbucket			BW(229, 17, 5)
#define bwe_r229_dc				BW(229, 25, 12)
#define bwe_r303_lo				BW(303, 0, 4)
#define bwe_r303_hi				BW(303, 5, 8)
#define bwe_r525				BW(525, 21, 6)
#define bwe_target_bits				BW(264, 6, 19)

#endif /* _BIGWAVE_REGS_H_ */
