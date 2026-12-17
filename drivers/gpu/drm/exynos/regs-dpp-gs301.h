/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Display pre-processor registers of the Google Tensor "gs301" family.
 *
 * Copyright (c) 2021 Samsung Electronics Co., Ltd.
 */

#ifndef _REGS_DPP_GS301_H_
#define _REGS_DPP_GS301_H_

#include <linux/bits.h>

/* DPP: format conversion, colour space conversion and scaling */
#define ZP_IO_CON			0x0038
#define ZP_IO_ALPHA_PER_PIXEL		BIT(7)
#define ZP_IO_TEN_BPC			BIT(6)
#define ZP_IO_FORMAT_MASK		GENMASK(2, 0)
#define ZP_IO_FORMAT_ARGB8888		0
#define ZP_IO_FORMAT_ARGB8101010	1
#define ZP_IO_FORMAT_YUV420_8P		2
#define ZP_IO_FORMAT_YUV420_P010	3
#define ZP_IO_FORMAT_YUV422_8P		5

#define ZP_IMG_SIZE			0x003c
#define ZP_CSC_CON			0x0040
#define ZP_CSC_TYPE_MASK		GENMASK(3, 2)
#define ZP_CSC_TYPE_BT601		0
#define ZP_CSC_TYPE_BT709		1
#define ZP_CSC_TYPE_BT2020		2
#define ZP_CSC_RANGE_FULL		BIT(1)

#define ZP_SCL_CTRL			0x0080
#define ZP_SCL_COEF_SEL_MASK		GENMASK(5, 4)
#define ZP_SCL_ENABLE			BIT(0)
#define ZP_SCL_SCALED_SIZE		0x0084
#define ZP_SCL_H_RATIO			0x0088
#define ZP_SCL_V_RATIO			0x008c
#define ZP_SCL_HPOSITION		0x0090
#define ZP_SCL_VPOSITION		0x0094

/* every size register: height in the top half, width in the bottom */
#define ZP_SIZE(_w, _h)			((_h) << 16 | (_w))

/* Scaler coefficients: four banks, shared by the channels of a fetch block */
#define ZP_V_COEF(_bank, _phase, _tap)	\
	(0x1000 * (_bank) + 0x00 + (_phase) * 0x4 + (_tap) * 0x24)
#define ZP_H_COEF(_bank, _phase, _tap)	\
	(0x1000 * (_bank) + 0x90 + (_phase) * 0x4 + (_tap) * 0x24)

/* SRAM controller: line buffers, sized by what the channel is asked to do */
#define ZP_SRAMC_MODE			0x0010
#define ZP_SRAMC_SCL_ALPHA		BIT(13)
#define ZP_SRAMC_SCL			BIT(12)
#define ZP_SRAMC_COMP			BIT(8)
#define ZP_SRAMC_ROT			BIT(4)
#define ZP_SRAMC_YUV422			BIT(2)
#define ZP_SRAMC_FORMAT_MASK		GENMASK(1, 0)
#define ZP_SRAMC_FORMAT_RGB32		0
#define ZP_SRAMC_FORMAT_RGB16		1
#define ZP_SRAMC_FORMAT_YUV8		2
#define ZP_SRAMC_FORMAT_YUV10		3
#define ZP_SRAMC_DST_POSITION		0x0014

/* HDR common: sits after the scaler and needs its output described */
#define ZP_HDRC_IO_CON			0x000c
#define ZP_HDRC_SIZE			0x0020

/*
 * HDR: decodes a transfer function, maps the gamut and encodes for the panel.
 *
 * In between, light is a 16-bit float with eleven bits of mantissa and no sign,
 * where full brightness is 0xc000. The encoder only looks at the top 14 bits.
 */
#define ZP_HDR_CON			0x0000
#define ZP_HDR_OETF_EN			BIT(28)
#define ZP_HDR_GM_EN			BIT(20)
#define ZP_HDR_EOTF_EN			BIT(16)
#define ZP_HDR_EN			BIT(0)
/* multiplies what is decoded: the same kind of float, with 1.0 at 0x8000 */
#define ZP_HDR_EOTF_SCALER		0x0004
#define ZP_HDR_SCALER_ONE		0x8000
#define ZP_HDR_MANTISSA_BITS		11
#define ZP_HDR_FLOAT_ONE		0xc000
/* tables, two entries to a register */
#define ZP_HDR_EOTF_IN(_n)		(0x0010 + (_n) * 4)
#define ZP_HDR_EOTF_OUT(_n)		(0x0060 + (_n) * 4)
#define ZP_HDR_EOTF_POINTS		40
/* a sign on top of the same kind of float, with 1.0 at 0x7800 */
#define ZP_HDR_GM_NEGATIVE		BIT(15)
#define ZP_HDR_GM_MAX			0x7fffU
#define ZP_HDR_GM_BIAS			15
#define ZP_HDR_GM_COEFF(_n)		(0x00b0 + (_n) * 4)
#define ZP_HDR_GM_OFFSET(_n)		(0x00d4 + (_n) * 4)
#define ZP_HDR_OETF_IN(_n)		(0x01bc + (_n) * 4)
#define ZP_HDR_OETF_OUT(_n)		(0x021c + (_n) * 4)
#define ZP_HDR_OETF_POINTS		48

#endif /* _REGS_DPP_GS301_H_ */
