/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ISPFE back-end PDMA recipe for the ultrawide camera of the Pixel 8 (Sony
 * IMX386) in its 2016x1136 mode, without phase detection.
 *
 * There is no capture of this camera.  This is the recipe for the main camera
 * of the Pixel 9 Pro at the same size, with these changes:
 *
 *  - What exynos-ispfe-pdma-program-shiba-uw.h leaves out for a camera without
 *    phase detection is left out here too.  The commands that are left are the
 *    same ones, so its inputs and relocations serve this recipe as well.
 *  - The black level, the gains, the noise model and the colour matrix are
 *    those of that recipe, not of the main camera.
 *
 * Everything that depends on the size of the picture, such as the grids of the
 * statistics, is as captured.  Only the payloads that are in neither of the
 * other recipes are here.
 */
#ifndef __EXYNOS_ISPFE_PDMA_PROGRAM_SHIBA_UW_FHD_H__
#define __EXYNOS_ISPFE_PDMA_PROGRAM_SHIBA_UW_FHD_H__

#include "exynos-ispfe-pdma.h"
#include "exynos-ispfe-pdma-program-caimito-rear-fhd.h"
#include "exynos-ispfe-pdma-program-caimito-uw.h"
#include "exynos-ispfe-pdma-program-shiba-uw.h"

#define ISPFE_PDMA_SHIBA_UW_FHD_RECIPE_BYTES		0x1410
#define ISPFE_PDMA_SHIBA_UW_FHD_BLOCKS_BYTES		0x7000

/* command 3, grouped-write */
static const u8 ispfe_pdma_shiba_uw_fhd_payload_03[0x48] = {
	0x00, 0x77, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x79, 0x03, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x04, 0x79, 0x03, 0x00, 0xe0, 0x07, 0x70, 0x04,
	0x00, 0x7b, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x70, 0x03, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x0c, 0x70, 0x03, 0x00, 0x8d, 0x01, 0x00, 0x00,
	0x00, 0x7a, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x7b, 0x03, 0x00,
	0x03, 0x00, 0x00, 0x00, 0x28, 0x70, 0x03, 0x00, 0x01, 0x00, 0x00, 0x00,
};

/* command 9, inline-burst, lmp/dpc_config */
static const u8 ispfe_pdma_shiba_uw_fhd_payload_09[0x5c] = {
	0x31, 0x03, 0x7a, 0x20, 0xd1, 0x00, 0xf2, 0x00, 0x45, 0x07, 0xa9, 0x00,
	0x45, 0x05, 0xa9, 0x00, 0x24, 0x08, 0x30, 0x75, 0x2f, 0x00, 0x00, 0x00,
	0x20, 0x03, 0x00, 0x00, 0x9a, 0x02, 0x00, 0x00, 0x9a, 0x02, 0x76, 0x00,
	0x00, 0x00, 0x80, 0x00, 0xb5, 0x00, 0x00, 0x01, 0x6a, 0x01, 0x00, 0x02,
	0xd4, 0x02, 0x00, 0x04, 0xa8, 0x05, 0x00, 0x08, 0x50, 0x0b, 0x80, 0x00,
	0x35, 0x00, 0x4b, 0x00, 0x6a, 0x00, 0x96, 0x00, 0xd4, 0x00, 0x2c, 0x01,
	0xa8, 0x01, 0x58, 0x02, 0x50, 0x03, 0xaf, 0x04, 0xe0, 0x07, 0x70, 0x04,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const struct ispfe_pdma_cmd ispfe_pdma_shiba_uw_fhd_recipe[] = {
	/* 0x00000  select-block */
	{ .op = ISPFE_PDMA_SELECT_BLOCK, .reg = 0x00000000 },
	/* 0x00008  grouped-write */
	{ .op = ISPFE_PDMA_GROUPED_WRITE, .payload = ispfe_pdma_caimito_rear_fhd_payload_01,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_01) },
	/* 0x0006c  inline-burst, fc/bin_ctx | fc/control */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00037500,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_02,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_02) },
	/* 0x00184  grouped-write */
	{ .op = ISPFE_PDMA_GROUPED_WRITE, .payload = ispfe_pdma_shiba_uw_fhd_payload_03,
	  .len = sizeof(ispfe_pdma_shiba_uw_fhd_payload_03) },
	/* 0x001f0  inline-burst, lmp/linearization */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x000546a8,
	  .payload = ispfe_pdma_caimito_uw_payload_04,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_04) },
	/* 0x001fc  indirect-burst, lmp/linearization_lut */
	{ .op = ISPFE_PDMA_INDIRECT_BURST, .reg = 0x000695fc,
	  .buffer = ISPFE_BUF_INPUT(0), .len = 0x0410 },
	/* 0x00210  inline-burst, lmp/blc_config */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x000546ac,
	  .payload = ispfe_pdma_caimito_uw_payload_06,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_06) },
	/* 0x00224  inline-burst, lmp/dg_config */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x000546b8,
	  .payload = ispfe_pdma_caimito_uw_payload_07,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_07) },
	/* 0x00240  inline-burst, lmp/greenimbalance */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x000546cc,
	  .payload = ispfe_pdma_caimito_uw_payload_08,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_08) },
	/* 0x002a0  inline-burst, lmp/dpc_config */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054724,
	  .payload = ispfe_pdma_shiba_uw_fhd_payload_09,
	  .len = sizeof(ispfe_pdma_shiba_uw_fhd_payload_09) },
	/* 0x00304  inline-burst, lmp/lsc_config */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054780,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_10,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_10) },
	/* 0x00340  indirect-burst, lmp/lsc_lut */
	{ .op = ISPFE_PDMA_INDIRECT_BURST, .reg = 0x0006a02c,
	  .buffer = ISPFE_BUF_INPUT(1), .len = 0x1ce0 },
	/* 0x00354  inline-burst, lmp/lsc_stats */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x000547b4,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_12,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_12) },
	/* 0x00390  inline-burst, lmp/awb_stats */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x000547e8,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_13,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_13) },
	/* 0x003cc  inline-burst, lmp/histogram */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x0005481c,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_14,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_14) },
	/* 0x00428  indirect-burst, lmp/histogram_lut */
	{ .op = ISPFE_PDMA_INDIRECT_BURST, .reg = 0x0006c8b8,
	  .buffer = ISPFE_BUF_INPUT(2), .len = 0x0400 },
	/* 0x0043c  inline-burst, lmp/post_lsc_ae_stats */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054870,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_16,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_16) },
	/* 0x0046c  inline-burst, lmp/flicker_stats */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054898,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_17,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_17) },
	/* 0x00630  inline-burst, lmp/motion_metering */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054a50,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_20,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_20) },
	/* 0x0067c  inline-burst, lmp/mm_wbg | lmp/wbg */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054a38,
	  .payload = ispfe_pdma_caimito_uw_payload_21,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_21) },
	/* 0x0069c  inline-burst, lmp/alsc_wbg */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054a94,
	  .payload = ispfe_pdma_caimito_uw_payload_22,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_22) },
	/* 0x006bc  inline-burst, lmp/demosaic */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054aac,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_23,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_23) },
	/* 0x006d4  inline-burst, lmp/dds */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054abc,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_24,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_24) },
	/* 0x006ec  inline-burst, lmp/hlr_config */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054acc,
	  .payload = ispfe_pdma_caimito_uw_payload_25,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_25) },
	/* 0x00738  inline-burst, lmp/ccm */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054b10,
	  .payload = ispfe_pdma_caimito_uw_payload_26,
	  .len = sizeof(ispfe_pdma_caimito_uw_payload_26) },
	/* 0x0075c  inline-burst, lmp/gtm */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054b2c,
	  .payload = NULL, .len = 0x0004 },
	/* 0x00780  inline-burst, lmp/gamma */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054b34,
	  .payload = NULL, .len = 0x0004 },
	/* 0x007a4  inline-burst, lmp/csc */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054b3c,
	  .payload = NULL, .len = 0x0028 },
	/* 0x007d4  inline-burst, lmp/rgb_dg */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054b64,
	  .payload = NULL, .len = 0x0004 },
	/* 0x007e8  inline-burst, lmp/rgb_scaler */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054b70,
	  .payload = NULL, .len = 0x0020 },
	/* 0x00810  indirect-burst, lmp/rgb_scaler_lut */
	{ .op = ISPFE_PDMA_INDIRECT_BURST, .reg = 0x00069d0c,
	  .buffer = ISPFE_BUF_INPUT(3), .len = 0x0100 },
	/* 0x00824  inline-burst, lmp/rgb_tapout */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054c94,
	  .payload = NULL, .len = 0x0020 },
	/* 0x0084c  inline-burst, lmp/scaler */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054b90,
	  .payload = NULL, .len = 0x0004 },
	/* 0x008d4  inline-burst, lmp/output_formatter */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054bd4,
	  .payload = NULL, .len = 0x0040 },
	/* 0x0091c  inline-burst, lmp/output_formatter */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054c14,
	  .payload = NULL, .len = 0x0040 },
	/* 0x00964  inline-burst, lmp/output_formatter */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054c54,
	  .payload = NULL, .len = 0x0040 },
	/* 0x00afc  inline-burst, lmp/lightness */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054df4,
	  .payload = NULL, .len = 0x0004 },
	/* 0x00b40  inline-burst, lmp/alignment_formatter */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054e28,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_47,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_47) },
	/* 0x00bd0  inline-burst, lmp/gaussian_layer */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054eb0,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_48,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_48) },
	/* 0x00c2c  indirect-burst, lmp/alignment_formatter_lut */
	{ .op = ISPFE_PDMA_INDIRECT_BURST, .reg = 0x0006beb0,
	  .buffer = ISPFE_BUF_INPUT(4), .len = 0x0104 },
	/* 0x00c40  indirect-burst, lmp/alignment_formatter_drc_lut */
	{ .op = ISPFE_PDMA_INDIRECT_BURST, .reg = 0x0006bfb4,
	  .buffer = ISPFE_BUF_INPUT(5), .len = 0x0104 },
	/* 0x00c54  inline-burst, lmp/bayer_downscale */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054f04,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_51,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_51) },
	/* 0x00c7c  inline-burst, lmp/bayer_gamma0 */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054f24,
	  .payload = NULL, .len = 0x0008 },
	/* 0x00c8c  inline-burst, lmp/bayer_gamma1 */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054f2c,
	  .payload = NULL, .len = 0x0008 },
	/* 0x00c9c  inline-burst, lmp/bayer_output_formatter0 */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054f34,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_54,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_54) },
	/* 0x00cb0  inline-burst, lmp/bayer_output_formatter1 */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054f7c,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_55,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_55) },
	/* 0x00cc4  inline-burst, lmp/bayer_output0_wdma_csrs */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054f40,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_56,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_56) },
	/* 0x00d08  inline-burst, lmp/bayer_output1_wdma_csrs */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054f88,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_57,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_57) },
	/* 0x00d4c  inline-burst, lmp/status_queue */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00054fc4,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_58,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_58) },
	/* 0x00d60  inline-burst, lmp/frame_config */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x0005467c,
	  .payload = ispfe_pdma_caimito_rear_fhd_payload_59,
	  .len = sizeof(ispfe_pdma_caimito_rear_fhd_payload_59) },
	/* 0x00d94  inline-burst, lmp/batch_mode_bayer_size |
	 * lmp/batch_mode_config
	 */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00055130,
	  .payload = NULL, .len = 0x0008 },
	/* 0x00da4  inline-burst, lmp/batch_mode_bayer_config |
	 * lmp/batch_mode_bayer_config_offset
	 */
	{ .op = ISPFE_PDMA_INLINE_BURST, .reg = 0x00055140,
	  .payload = NULL, .len = 0x0aa0 },
	/* 0x0196c  grouped-write */
	{ .op = ISPFE_PDMA_GROUPED_WRITE, .payload = ispfe_pdma_shiba_uw_payload_67,
	  .len = sizeof(ispfe_pdma_shiba_uw_payload_67) },
};

#endif /* __EXYNOS_ISPFE_PDMA_PROGRAM_SHIBA_UW_FHD_H__ */
