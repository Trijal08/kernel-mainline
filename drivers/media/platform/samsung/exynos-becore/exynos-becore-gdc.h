/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The camera back end's GDC (geometric distortion correction) processor: its
 * register map, as found in Google Tensor G4 (gs401).
 *
 * There is no public documentation. The command queue, interrupt and DMA
 * registers are those of the camera back end's other processors, which share
 * this register frame (drivers/media/platform/samsung/exynos-becore); the
 * interrupt bits are named by the vendor's camera stack; the warp registers
 * were measured on the hardware. Values the vendor writes whose meaning is
 * not known are written as the vendor writes them, and named for where they
 * go rather than for what they might do.
 */

#ifndef __EXYNOS_BECORE_GDC_H__
#define __EXYNOS_BECORE_GDC_H__

#include <linux/bits.h>

struct gdc_device;
struct platform_device;

/* Leaves @out as it is if there is no GDC */
int becore_gdc_init(struct platform_device *pdev, struct gdc_device **out);
void becore_gdc_suspend(struct gdc_device *gdc);
void becore_gdc_resume(struct gdc_device *gdc);

/* Control, shared with the back end's processors */
#define GDC_GLOBAL_ENABLE		0x0000
#define GDC_GLOBAL_ENABLE_CLEAR		0x0008
#define GDC_SW_RESET			0x0010
#define GDC_SET_CTRL			0x0030
#define GDC_FRO_GLOBAL_ENABLE		0x006c
#define GDC_FRO_GLOBAL_ENABLE_ALL	0xffff
#define GDC_CTRL_0080			0x0080
#define GDC_CTRL_0084			0x0084

/* Command queue */
#define GDC_CMDQ_QUE_CMD_L		0x0400
#define GDC_CMDQ_QUE_CMD_M		0x0404
#define GDC_CMDQ_QUE_CMD_H		0x0408
#define GDC_CMDQ_QUE_CMD_START		0x040c
#define GDC_CMDQ_ADD_TO_QUEUE_0		0x0484
#define GDC_CMDQ_04A0			0x04a0
#define GDC_CMDQ_04A4			0x04a4
#define GDC_CMDQ_INT_ENABLE		0x04f4
#define GDC_CMDQ_INT_STATUS		0x04f8
#define GDC_CMDQ_INT_CLEAR		0x04fc
#define GDC_CMDQ_ENABLE			0x0500
#define GDC_CTRL_0664			0x0664

/* QUE_CMD_M: the program's header count, in the queue's only mode */
#define GDC_CMDQ_MODE			0x9000
#define GDC_CMDQ_QUE_CMD_H_VAL		0xff

/*
 * A header streams its sixteen payload words, in order, into one register:
 * the vendor's mode 0xb, with the type map it always writes.
 */
#define GDC_CMDQ_HDR_STREAM		0x000b0000
#define GDC_CMDQ_HDR_TYPE_MAP		0x55555555
#define GDC_CMDQ_HDR_WORDS		16

/* Interrupt 0, with the bits the vendor's camera stack names */
#define GDC_INT0_ENABLE			0x0804
#define GDC_INT0_STATUS			0x0808
#define GDC_INT0_CLEAR			0x080c
#define GDC_INT0_FRAME_END		BIT(1)
#define GDC_INT0_CMDQ_HOLD		BIT(2)
#define GDC_INT0_ERRORS			GENMASK(29, 10)
#define GDC_INT1_ENABLE			0x0814
#define GDC_INT1_VOTF_LOST_FLUSH	BIT(0)

#define GDC_STAT_RDMACL_EN		0x1600

/* Input (RDMA) and output (WDMA) DMA, laid out as the back end's MCSC input */
#define GDC_RDMA			0x1800
#define GDC_WDMA			0x1a00
#define GDC_DMA_ENABLE			0x00
#define GDC_DMA_COMP			0x04	/* 0: linear */
#define GDC_DMA_FORMAT			0x10
#define GDC_DMA_LOSSY			0x18
#define GDC_DMA_WIDTH			0x20
#define GDC_DMA_HEIGHT			0x24
#define GDC_DMA_STRIDE1			0x28
#define GDC_DMA_STRIDE2			0x2c
#define GDC_DMA_VOTF			0x3c
#define GDC_DMA_BUSINFO			0x4c
#define GDC_DMA_PLANE1			0x50
#define GDC_DMA_PLANE2			0x90

/* The back end's data formats: two planes of 4:2:0, 8 or 16 bits a sample */
#define GDC_DMA_FORMAT_YUV420_8BIT	0x0800
#define GDC_DMA_FORMAT_YUV420_16BIT	0x2000

/* Warp core */
#define GDC_CORE_CTRL			0x1c00
#define GDC_CORE_CTRL_VAL		0xb
#define GDC_CORE_MODE			0x1c04
#define GDC_CORE_MODE_LINEAR		0x2	/* bit 8 is set for compressed frames */
#define GDC_CORE_1C08			0x1c08
#define GDC_CORE_IN_SIZE		0x1c14
#define GDC_CORE_OUT_SIZE		0x1c18
#define GDC_CORE_IN_OFFSET		0x1c1c
#define GDC_CORE_SIZE			0x1c20
#define GDC_CORE_OFFSET			0x1c24
#define GDC_CORE_SIZE_VAL(w, h)		((h) << 16 | (w))
/*
 * The grid's pitch, as the reciprocal of a cell's size in Q20: the low half
 * is 64 cells across the frame, the high half 48 down it -- the hardware
 * spaces rows at three quarters of what this says, so 48 is what puts 64
 * rows down the frame.
 */
#define GDC_CORE_GRID_SCALE		0x1c30
#define GDC_CORE_GRID_SCALE_FRAC	20
#define GDC_CORE_GRID_CELLS_X		64
#define GDC_CORE_GRID_CELLS_Y_REG	48
#define GDC_CORE_1C34			0x1c34
#define GDC_CORE_1C34_VAL		0x44
#define GDC_CORE_1C38			0x1c38
#define GDC_CORE_1C40			0x1c40
#define GDC_CORE_1C40_VAL		0x20002000
#define GDC_CORE_1C44			0x1c44
#define GDC_CORE_1C44_VAL		0x22
/* The range samples are clamped to, maximum in the high half */
#define GDC_CORE_CLAMP_LUMA		0x1c4c
#define GDC_CORE_CLAMP_CHROMA		0x1c50
#define GDC_CORE_CLAMP(max)		((max) << 16)
#define GDC_CORE_1C60			0x1c60
#define GDC_CORE_1C64			0x1c64
#define GDC_CORE_1C68			0x1c68
#define GDC_CORE_1C6X_VAL		0x37

/*
 * The grid: the displacements of 65 x 65 vertices, each axis streamed into a
 * port of its own, row by row; the port moves on by itself. The queue streams
 * sixteen words at a time, which leaves the last vertex over. A displacement
 * is in units of 1/65536 of a cell's width, on both axes.
 */
#define GDC_GRID_X_INDEX0		0x1ce0
#define GDC_GRID_X_INDEX1		0x1ce4
#define GDC_GRID_X_PORT			0x1ce8
#define GDC_GRID_Y_INDEX0		0x1cf0
#define GDC_GRID_Y_INDEX1		0x1cf4
#define GDC_GRID_Y_PORT			0x1cf8
#define GDC_GRID_VERTICES		65
#define GDC_GRID_WORDS			4224
#define GDC_GRID_UNIT_SHIFT		16

#endif /* __EXYNOS_BECORE_GDC_H__ */
