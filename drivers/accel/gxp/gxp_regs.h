/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google GXP: registers, and where things are in the MCU's carveout
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 */
#ifndef __GXP_REGS_H__
#define __GXP_REGS_H__

#include <linux/bits.h>

/* Mailbox blocks */
#define MBOX_INTGR0			0x20	/* interrupt to the MCU */
#define MBOX_INTCR1			0x44	/* clears interrupts from the MCU */
#define MBOX_INTMSR1			0x50	/* interrupts from the MCU */
#define   MBOX_INT_DOORBELL		BIT(0)
#define MBOX_STATUS			0x80
#define MBOX_DESCRIPTOR_ADDR		0x84
#define MBOX_CMD_TAIL_RESP_HEAD		0x88	/* the host's indices */
#define   MBOX_CMD_TAIL			GENMASK(31, 16)
#define   MBOX_RESP_HEAD		GENMASK(15, 0)
#define MBOX_CMD_HEAD_RESP_TAIL		0x8c	/* the MCU's */
#define   MBOX_CMD_HEAD			GENMASK(31, 16)
#define   MBOX_RESP_TAIL		GENMASK(15, 0)

/* The block, from its base: the LPM's power state machines (PSMs) */
#define GXP_LPM_IMEM(i)			(0x40800 + 4 * (i))
#define GXP_PSM(p)			(0x41000 + 0x1000 * (p))
#define GXP_PSM_DMEM(p, i)		(GXP_PSM(p) + 0x600 + 4 * (i))
#define GXP_PSM_ENABLE_STATE(p, s)	(GXP_PSM(p) + 0x080 + 0x100 * (s))
#define GXP_PSM_CFG(p)			(GXP_PSM(p) + 0x680)
#define   GXP_PSM_CFG_SW		BIT(0)
#define   GXP_PSM_CFG_TARGET		GENMASK(3, 2)
#define GXP_PSM_START(p)		(GXP_PSM(p) + 0x684)
#define GXP_PSM_STATUS(p)		(GXP_PSM(p) + 0x688)
#define   GXP_PSM_STATE			GENMASK(3, 0)
#define   GXP_PSM_VALID			BIT(4)
#define   GXP_PSM_DONE			BIT(7)
/* PSMs 0-2 are the cores' */
#define GXP_PSM_MCU			3
#define GXP_PSM_TOP			4
/* PSM states */
#define GXP_PS_ACTIVE			0
#define GXP_PS_GATED			3

#define GXP_DOORBELL_CLEAR(n)		(0xc0000 + 0x1000 * (n) + 0x8)
/* A timer comparator the MCU keeps its boot progress in */
#define GXP_MCU_BOOT_STAGE		0x97000

/* The clock controller: the PLL and NOC muxes, normal rather than slow */
#define GXP_CMU_PLL_AUR			0x100
#define GXP_CMU_NOC_USER		0x610
#define   GXP_CMU_MUX_NORMAL		0x10

/* The system registers: shareability of the two memory ports, from its offset */
#define GXP_SHAREABLE			0x3001

/* The MCU's carveout: its image, a part only the GSA reaches, then shared data */
#define GXP_MCU_DATA			0x200000
#define GXP_MCU_SHARED			GXP_MCU_DATA
#define GXP_MCU_SHARED_SIZE		0x80000
#define GXP_MCU_LOG			0x280000
#define GXP_MCU_LOG_SIZE		0x10000
#define GXP_MCU_TRACE			0x290000
#define GXP_MCU_TRACE_SIZE		0x40000
#define GXP_MCU_UCI_CMD			0x2d0000
#define GXP_MCU_UCI_RESP		0x2e0000
#define GXP_MCU_UCI_DESC		0x2e8000
#define GXP_MCU_KCI_CMD			0x2e9000
#define GXP_MCU_KCI_RESP		0x2f1000
#define GXP_MCU_KCI_DESC		0x2f5000
#define GXP_MCU_KCI_DATA		0x2f6000
#define GXP_MCU_KCI_DATA_SIZE		0x1000
/* Where the MCU writes its state when it crashes */
#define GXP_MCU_DUMP			0x300000
#define GXP_MCU_DUMP_SIZE		0x20000
/* The additional info of clients' commands, a slot each */
#define GXP_MCU_UCI_INFO		0x320000
#define GXP_MCU_UCI_INFO_SLOT		0x100
#define GXP_MCU_DATA_END		0x328000

/*
 * The memory the MCU shares with the cores is cut in slices, one per client;
 * the end of it describes the system to the cores.
 */
#define GXP_SHARED_SLICE_SIZE		0x8000
#define GXP_SHARED_SLICES		15
#define GXP_SHARED_SYS_CFG		(GXP_MCU_SHARED + GXP_MCU_SHARED_SIZE - 0x2000)

/* Where clients' address spaces have what the cores' firmware needs */
#define GXP_IOVA_CORE_FW		0xfa000000
#define GXP_IOVA_CORE_CFG		0xfac10000
#define GXP_IOVA_CORE_CFG_SIZE		0x6000
#define GXP_IOVA_VD_CFG			0xfac18000
#define GXP_IOVA_SYS_CFG		0xfac20000

/* SSMTs */
#define SSMT_CFG			0x4
#define   SSMT_CFG_CLIENT		1
#define SSMT_READ_VID(sid)		(0x1000 + 4 * (sid))
#define SSMT_WRITE_VID(sid)		(0x1200 + 4 * (sid))
#define   SSMT_VID_BYPASS		BIT(31)
#define GXP_MCU_BOOT_MODE		0x3ff000
#define   GXP_MCU_BOOT_NORMAL		0
#define GXP_MCU_DUMP_CONFIG		0x3ff004
#define GXP_MCU_SIZE			0x400000

#endif /* __GXP_REGS_H__ */
