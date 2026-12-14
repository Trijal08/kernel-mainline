// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2014 Broadcom Corporation
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/firmware.h>
#include <linux/pci.h>
#include <linux/vmalloc.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/bcma/bcma.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/kthread.h>
#include <linux/io.h>
#include <linux/random.h>
#include <linux/unaligned.h>

#include <soc.h>
#include <chipcommon.h>
#include <brcmu_utils.h>
#include <brcmu_wifi.h>
#include <brcm_hw_ids.h>

/* Custom brcmf_err() that takes bus arg and passes it further */
#define brcmf_err(bus, fmt, ...)					\
	do {								\
		if (IS_ENABLED(CONFIG_BRCMDBG) ||			\
		    IS_ENABLED(CONFIG_BRCM_TRACING) ||			\
		    net_ratelimit())					\
			__brcmf_err(bus, __func__, fmt, ##__VA_ARGS__);	\
	} while (0)

#include "debug.h"
#include "bus.h"
#include "commonring.h"
#include "msgbuf.h"
#include "pcie.h"
#include "firmware.h"
#include "chip.h"
#include "core.h"
#include "common.h"
#include "fwil.h"


enum brcmf_pcie_state {
	BRCMFMAC_PCIE_STATE_DOWN,
	BRCMFMAC_PCIE_STATE_UP
};

BRCMF_FW_DEF(43602, "brcmfmac43602-pcie");
BRCMF_FW_DEF(4350, "brcmfmac4350-pcie");
BRCMF_FW_DEF(4350C, "brcmfmac4350c2-pcie");
BRCMF_FW_CLM_DEF(4355, "brcmfmac4355-pcie");
BRCMF_FW_CLM_DEF(4355C1, "brcmfmac4355c1-pcie");
BRCMF_FW_CLM_DEF(4356, "brcmfmac4356-pcie");
BRCMF_FW_CLM_DEF(43570, "brcmfmac43570-pcie");
BRCMF_FW_DEF(4358, "brcmfmac4358-pcie");
BRCMF_FW_DEF(4359, "brcmfmac4359-pcie");
BRCMF_FW_DEF(4359C, "brcmfmac4359c-pcie");
BRCMF_FW_CLM_DEF(4364B2, "brcmfmac4364b2-pcie");
BRCMF_FW_CLM_DEF(4364B3, "brcmfmac4364b3-pcie");
BRCMF_FW_DEF(4365B, "brcmfmac4365b-pcie");
BRCMF_FW_DEF(4365C, "brcmfmac4365c-pcie");
BRCMF_FW_DEF(4366B, "brcmfmac4366b-pcie");
BRCMF_FW_DEF(4366C, "brcmfmac4366c-pcie");
BRCMF_FW_DEF(4371, "brcmfmac4371-pcie");
BRCMF_FW_CLM_DEF(43752, "brcmfmac43752-pcie");
BRCMF_FW_CLM_DEF(4377B3, "brcmfmac4377b3-pcie");
BRCMF_FW_CLM_DEF(4378B1, "brcmfmac4378b1-pcie");
BRCMF_FW_CLM_DEF(4378B3, "brcmfmac4378b3-pcie");
BRCMF_FW_CLM_DEF(4387C2, "brcmfmac4387c2-pcie");
BRCMF_FW_CLM_DEF(4388B0, "brcmfmac4388b0-pcie");
BRCMF_FW_CLM_DEF(4388C0, "brcmfmac4388c0-pcie");
BRCMF_FW_CLM_DEF(4390B1, "brcmfmac4390b1-pcie");
BRCMF_FW_CLM_DEF(54591, "brcmfmac54591-pcie");

/* firmware config files */
MODULE_FIRMWARE(BRCMF_FW_DEFAULT_PATH "brcmfmac*-pcie.txt");
MODULE_FIRMWARE(BRCMF_FW_DEFAULT_PATH "brcmfmac*-pcie.*.txt");

/* per-board firmware binaries */
MODULE_FIRMWARE(BRCMF_FW_DEFAULT_PATH "brcmfmac*-pcie.*.bin");
MODULE_FIRMWARE(BRCMF_FW_DEFAULT_PATH "brcmfmac*-pcie.*.clm_blob");
MODULE_FIRMWARE(BRCMF_FW_DEFAULT_PATH "brcmfmac*-pcie.*.txcap_blob");

static const struct brcmf_firmware_mapping brcmf_pcie_fwnames[] = {
	BRCMF_FW_ENTRY(BRCM_CC_43602_CHIP_ID, 0xFFFFFFFF, 43602),
	BRCMF_FW_ENTRY(BRCM_CC_43465_CHIP_ID, 0xFFFFFFF0, 4366C),
	BRCMF_FW_ENTRY(BRCM_CC_4350_CHIP_ID, 0x000000FF, 4350C),
	BRCMF_FW_ENTRY(BRCM_CC_4350_CHIP_ID, 0xFFFFFF00, 4350),
	BRCMF_FW_ENTRY(BRCM_CC_43525_CHIP_ID, 0xFFFFFFF0, 4365C),
	BRCMF_FW_ENTRY(BRCM_CC_4355_CHIP_ID, 0x000007FF, 4355),
	BRCMF_FW_ENTRY(BRCM_CC_4355_CHIP_ID, 0x00002000, 54591),
	BRCMF_FW_ENTRY(BRCM_CC_4355_CHIP_ID, 0xFFFFF800, 4355C1), /* rev ID 12/C2 seen */
	BRCMF_FW_ENTRY(BRCM_CC_4356_CHIP_ID, 0xFFFFFFFF, 4356),
	BRCMF_FW_ENTRY(BRCM_CC_43567_CHIP_ID, 0xFFFFFFFF, 43570),
	BRCMF_FW_ENTRY(BRCM_CC_43569_CHIP_ID, 0xFFFFFFFF, 43570),
	BRCMF_FW_ENTRY(BRCM_CC_43570_CHIP_ID, 0xFFFFFFFF, 43570),
	BRCMF_FW_ENTRY(BRCM_CC_4358_CHIP_ID, 0xFFFFFFFF, 4358),
	BRCMF_FW_ENTRY(BRCM_CC_4359_CHIP_ID, 0x000001FF, 4359),
	BRCMF_FW_ENTRY(BRCM_CC_4359_CHIP_ID, 0xFFFFFE00, 4359C),
	BRCMF_FW_ENTRY(BRCM_CC_4364_CHIP_ID, 0x0000000F, 4364B2), /* 3 */
	BRCMF_FW_ENTRY(BRCM_CC_4364_CHIP_ID, 0xFFFFFFF0, 4364B3), /* 4 */
	BRCMF_FW_ENTRY(BRCM_CC_4365_CHIP_ID, 0x0000000F, 4365B),
	BRCMF_FW_ENTRY(BRCM_CC_4365_CHIP_ID, 0xFFFFFFF0, 4365C),
	BRCMF_FW_ENTRY(BRCM_CC_4366_CHIP_ID, 0x0000000F, 4366B),
	BRCMF_FW_ENTRY(BRCM_CC_4366_CHIP_ID, 0xFFFFFFF0, 4366C),
	BRCMF_FW_ENTRY(BRCM_CC_43664_CHIP_ID, 0xFFFFFFF0, 4366C),
	BRCMF_FW_ENTRY(BRCM_CC_43666_CHIP_ID, 0xFFFFFFF0, 4366C),
	BRCMF_FW_ENTRY(BRCM_CC_4371_CHIP_ID, 0xFFFFFFFF, 4371),
	BRCMF_FW_ENTRY(BRCM_CC_43752_CHIP_ID, 0xFFFFFFFF, 43752),
	BRCMF_FW_ENTRY(BRCM_CC_4377_CHIP_ID, 0xFFFFFFFF, 4377B3), /* revision ID 4 */
	BRCMF_FW_ENTRY(BRCM_CC_4378_CHIP_ID, 0x0000000F, 4378B1), /* revision ID 3 */
	BRCMF_FW_ENTRY(BRCM_CC_4378_CHIP_ID, 0xFFFFFFE0, 4378B3), /* revision ID 5 */
	BRCMF_FW_ENTRY(BRCM_CC_4387_CHIP_ID, 0xFFFFFFFF, 4387C2), /* revision ID 7 */
	BRCMF_FW_ENTRY(BRCM_CC_4388_CHIP_ID, 0x0000000F, 4388B0),
	BRCMF_FW_ENTRY(BRCM_CC_4388_CHIP_ID, 0xFFFFFFF0, 4388C0), /* revision ID 4 */
	BRCMF_FW_ENTRY(BRCM_CC_4390_CHIP_ID, 0xFFFFFFE0, 4390B1), /* revision ID 5 */
};

#define BRCMF_PCIE_FW_UP_TIMEOUT		5000 /* msec */

#define BRCMF_PCIE_REG_MAP_SIZE			(32 * 1024)

/* backplane addres space accessed by BAR0 */
#define	BRCMF_PCIE_BAR0_WINDOW			0x80
#define BRCMF_PCIE_BAR0_REG_SIZE		0x1000
#define	BRCMF_PCIE_BAR0_WRAPPERBASE		0x70

/* backplane address space accessed by BAR1 (the TCM BAR); used to slide the
 * window when the device RAM does not fit within a single BAR1 mapping.
 */
#define	BRCMF_PCIE_BAR1_WINDOW			0x84

#define BRCMF_PCIE_BAR0_WRAPBASE_DMP_OFFSET	0x1000
#define BRCMF_PCIE_BARO_PCIE_ENUM_OFFSET	0x2000

#define BRCMF_PCIE_ARMCR4REG_BANKIDX		0x40
#define BRCMF_PCIE_ARMCR4REG_BANKPDA		0x4C

#define BRCMF_PCIE_REG_INTSTATUS		0x90
#define BRCMF_PCIE_REG_INTMASK			0x94
#define BRCMF_PCIE_REG_SBMBX			0x98

#define BRCMF_PCIE_REG_LINK_STATUS_CTRL		0xBC

#define BRCMF_PCIE_PCIE2REG_INTMASK		0x24
#define BRCMF_PCIE_PCIE2REG_MAILBOXINT		0x48
#define BRCMF_PCIE_PCIE2REG_MAILBOXMASK		0x4C
#define BRCMF_PCIE_PCIE2REG_CONFIGADDR		0x120
#define BRCMF_PCIE_PCIE2REG_CONFIGDATA		0x124
#define BRCMF_PCIE_PCIE2REG_H2D_MAILBOX_0	0x140
#define BRCMF_PCIE_PCIE2REG_H2D_MAILBOX_1	0x144

#define BRCMF_PCIE_64_PCIE2REG_INTMASK		0xC14
#define BRCMF_PCIE_64_PCIE2REG_MAILBOXINT	0xC30
#define BRCMF_PCIE_64_PCIE2REG_MAILBOXMASK	0xC34
#define BRCMF_PCIE_64_PCIE2REG_H2D_MAILBOX_0	0xA20
#define BRCMF_PCIE_64_PCIE2REG_H2D_MAILBOX_1	0xA24

#define BRCMF_PCIE2_INTA			0x01
#define BRCMF_PCIE2_INTB			0x02

#define BRCMF_PCIE_INT_0			0x01
#define BRCMF_PCIE_INT_1			0x02
#define BRCMF_PCIE_INT_DEF			(BRCMF_PCIE_INT_0 | \
						 BRCMF_PCIE_INT_1)

#define BRCMF_PCIE_MB_INT_FN0_0			0x0100
#define BRCMF_PCIE_MB_INT_FN0_1			0x0200
#define	BRCMF_PCIE_MB_INT_D2H0_DB0		0x10000
#define	BRCMF_PCIE_MB_INT_D2H0_DB1		0x20000
#define	BRCMF_PCIE_MB_INT_D2H1_DB0		0x40000
#define	BRCMF_PCIE_MB_INT_D2H1_DB1		0x80000
#define	BRCMF_PCIE_MB_INT_D2H2_DB0		0x100000
#define	BRCMF_PCIE_MB_INT_D2H2_DB1		0x200000
#define	BRCMF_PCIE_MB_INT_D2H3_DB0		0x400000
#define	BRCMF_PCIE_MB_INT_D2H3_DB1		0x800000

#define BRCMF_PCIE_MB_INT_FN0			(BRCMF_PCIE_MB_INT_FN0_0 | \
						 BRCMF_PCIE_MB_INT_FN0_1)
#define BRCMF_PCIE_MB_INT_D2H_DB		(BRCMF_PCIE_MB_INT_D2H0_DB0 | \
						 BRCMF_PCIE_MB_INT_D2H0_DB1 | \
						 BRCMF_PCIE_MB_INT_D2H1_DB0 | \
						 BRCMF_PCIE_MB_INT_D2H1_DB1 | \
						 BRCMF_PCIE_MB_INT_D2H2_DB0 | \
						 BRCMF_PCIE_MB_INT_D2H2_DB1 | \
						 BRCMF_PCIE_MB_INT_D2H3_DB0 | \
						 BRCMF_PCIE_MB_INT_D2H3_DB1)

#define	BRCMF_PCIE_64_MB_INT_D2H0_DB0		0x1
#define	BRCMF_PCIE_64_MB_INT_D2H0_DB1		0x2
#define	BRCMF_PCIE_64_MB_INT_D2H1_DB0		0x4
#define	BRCMF_PCIE_64_MB_INT_D2H1_DB1		0x8
#define	BRCMF_PCIE_64_MB_INT_D2H2_DB0		0x10
#define	BRCMF_PCIE_64_MB_INT_D2H2_DB1		0x20
#define	BRCMF_PCIE_64_MB_INT_D2H3_DB0		0x40
#define	BRCMF_PCIE_64_MB_INT_D2H3_DB1		0x80
#define	BRCMF_PCIE_64_MB_INT_D2H4_DB0		0x100
#define	BRCMF_PCIE_64_MB_INT_D2H4_DB1		0x200
#define	BRCMF_PCIE_64_MB_INT_D2H5_DB0		0x400
#define	BRCMF_PCIE_64_MB_INT_D2H5_DB1		0x800
#define	BRCMF_PCIE_64_MB_INT_D2H6_DB0		0x1000
#define	BRCMF_PCIE_64_MB_INT_D2H6_DB1		0x2000
#define	BRCMF_PCIE_64_MB_INT_D2H7_DB0		0x4000
#define	BRCMF_PCIE_64_MB_INT_D2H7_DB1		0x8000

#define BRCMF_PCIE_64_MB_INT_D2H_DB		(BRCMF_PCIE_64_MB_INT_D2H0_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H0_DB1 | \
						 BRCMF_PCIE_64_MB_INT_D2H1_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H1_DB1 | \
						 BRCMF_PCIE_64_MB_INT_D2H2_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H2_DB1 | \
						 BRCMF_PCIE_64_MB_INT_D2H3_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H3_DB1 | \
						 BRCMF_PCIE_64_MB_INT_D2H4_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H4_DB1 | \
						 BRCMF_PCIE_64_MB_INT_D2H5_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H5_DB1 | \
						 BRCMF_PCIE_64_MB_INT_D2H6_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H6_DB1 | \
						 BRCMF_PCIE_64_MB_INT_D2H7_DB0 | \
						 BRCMF_PCIE_64_MB_INT_D2H7_DB1)

#define BRCMF_PCIE_SHARED_VERSION_7		7
#define BRCMF_PCIE_SHARED_VERSION_9		9
#define BRCMF_PCIE_MIN_SHARED_VERSION		5
#define BRCMF_PCIE_MAX_SHARED_VERSION		BRCMF_PCIE_SHARED_VERSION_9
#define BRCMF_PCIE_SHARED_VERSION_MASK		0x00FF
#define BRCMF_PCIE_SHARED_DMA_INDEX		0x10000
#define BRCMF_PCIE_SHARED_DMA_2B_IDX		0x100000
#define BRCMF_PCIE_SHARED_USE_MAILBOX		0x2000000
#define BRCMF_PCIE_SHARED_TIMESTAMP_DB0		0x8000000
#define BRCMF_PCIE_SHARED_HOSTRDY_DB1		0x10000000
#define BRCMF_PCIE_SHARED_NO_OOB_DW		0x20000000
#define BRCMF_PCIE_SHARED_INBAND_DS		0x40000000
#define BRCMF_PCIE_SHARED_DAR			0x80000000

#define BRCMF_PCIE_SHARED2_EXTENDED_TRAP_DATA	0x1
#define BRCMF_PCIE_SHARED2_TXSTATUS_METADATA	0x2
#define BRCMF_PCIE_SHARED2_BT_LOGGING		0x4
#define BRCMF_PCIE_SHARED2_SNAPSHOT_UPLOAD	0x8
#define BRCMF_PCIE_SHARED2_SUBMIT_COUNT_WAR	0x10
#define BRCMF_PCIE_SHARED2_FAST_DELETE_RING	0x20
#define BRCMF_PCIE_SHARED2_EVTBUF_MAX_MASK	0xC0
#define BRCMF_PCIE_SHARED2_PKT_TX_STATUS	0x100
#define BRCMF_PCIE_SHARED2_FW_SMALL_MEMDUMP	0x200
#define BRCMF_PCIE_SHARED2_FW_HC_ON_TRAP	0x400
#define BRCMF_PCIE_SHARED2_TXPOST_EXT		0x00400000
#define BRCMF_PCIE_SHARED2_HSCB			0x800
#define BRCMF_PCIE_SHARED2_EDL_RING		0x1000
#define BRCMF_PCIE_SHARED2_DEBUG_BUF_DEST	0x2000
#define BRCMF_PCIE_SHARED2_PCIE_ENUM_RESET_FLR	0x4000
#define BRCMF_PCIE_SHARED2_PKT_TIMESTAMP	0x8000
#define BRCMF_PCIE_SHARED2_HP2P			0x10000
#define BRCMF_PCIE_SHARED2_HWA			0x20000
#define BRCMF_PCIE_SHARED2_TRAP_ON_HOST_DB7	0x40000
#define BRCMF_PCIE_SHARED2_DURATION_SCALE	0x100000
#define BRCMF_PCIE_SHARED2_D2H_D11_TX_STATUS	0x40000000
#define BRCMF_PCIE_SHARED2_H2D_D11_TX_STATUS	0x80000000

#define BRCMF_PCIE_FLAGS_HTOD_SPLIT		0x4000
#define BRCMF_PCIE_FLAGS_DTOH_SPLIT		0x8000

#define BRCMF_HOSTCAP_PCIEAPI_VERSION_MASK	0x000000FF
#define BRCMF_HOSTCAP_H2D_VALID_PHASE		0x00000100
#define BRCMF_HOSTCAP_H2D_ENABLE_TRAP_ON_BADPHASE	0x00000200
#define BRCMF_HOSTCAP_H2D_ENABLE_HOSTRDY	0x400
#define BRCMF_HOSTCAP_DB0_TIMESTAMP		0x800
#define BRCMF_HOSTCAP_DS_NO_OOB_DW		0x1000
#define BRCMF_HOSTCAP_DS_INBAND_DW		0x2000
#define BRCMF_HOSTCAP_H2D_IDMA			0x4000
#define BRCMF_HOSTCAP_H2D_IFRM			0x8000
#define BRCMF_HOSTCAP_H2D_DAR			0x10000
#define BRCMF_HOSTCAP_EXTENDED_TRAP_DATA	0x20000
#define BRCMF_HOSTCAP_TXSTATUS_METADATA		0x40000
#define BRCMF_HOSTCAP_BT_LOGGING		0x80000
#define BRCMF_HOSTCAP_SNAPSHOT_UPLOAD		0x100000
#define BRCMF_HOSTCAP_FAST_DELETE_RING		0x200000
#define BRCMF_HOSTCAP_PKT_TXSTATUS		0x400000
#define BRCMF_HOSTCAP_UR_FW_NO_TRAP		0x800000
#define BRCMF_HOSTCAP_HSCB			0x2000000
#define BRCMF_HOSTCAP_EXT_TRAP_DBGBUF		0x4000000
#define BRCMF_HOSTCAP_TXPOST_EXT		0x8000000
#define BRCMF_HOSTCAP_EDL_RING			0x10000000
#define BRCMF_HOSTCAP_PKT_TIMESTAMP		0x20000000
#define BRCMF_HOSTCAP_PKT_HP2P			0x40000000
#define BRCMF_HOSTCAP_HWA			0x80000000
#define BRCMF_HOSTCAP2_DURATION_SCALE_MASK	0x3F

#define BRCMF_SHARED_FLAGS_OFFSET		0
#define BRCMF_SHARED_MAX_RXBUFPOST_OFFSET	34
#define BRCMF_SHARED_RING_BASE_OFFSET		52
#define BRCMF_SHARED_RX_DATAOFFSET_OFFSET	36
#define BRCMF_SHARED_CONSOLE_ADDR_OFFSET	20
#define BRCMF_SHARED_HTOD_MB_DATA_ADDR_OFFSET	40
#define BRCMF_SHARED_DTOH_MB_DATA_ADDR_OFFSET	44
#define BRCMF_SHARED_RING_INFO_ADDR_OFFSET	48
#define BRCMF_SHARED_HOST_SCB_ADDR_OFFSET	64
#define BRCMF_SHARED_HOST_SCB_SIZE_OFFSET	72
#define BRCMF_SHARED_DMA_SCRATCH_LEN_OFFSET	52
#define BRCMF_SHARED_DMA_SCRATCH_ADDR_OFFSET	56
#define BRCMF_SHARED_DMA_RINGUPD_LEN_OFFSET	64
#define BRCMF_SHARED_DMA_RINGUPD_ADDR_OFFSET	68
#define BRCMF_SHARED_FLAGS2_OFFSET		80
#define BRCMF_SHARED_HOST_CAP_OFFSET		84
#define BRCMF_SHARED_FLAGS3_OFFSET		108
#define BRCMF_SHARED_HOST_CAP2_OFFSET		112
#define BRCMF_SHARED_HOST_CAP3_OFFSET		116

/* host_cap3: acknowledge the device-advertised extended TX work-item tag */
#define BRCMF_PCIE_SHARED_HOST_CAP3_TXPOST_EXT	0x00000008

/* pcie_aggr_sh_t (HOSTCAP_AGGR, ipc v9+): an 8-byte sub-structure that follows
 * host_cap3 (116) + etd_addr (120) + device_txpost_ext_tags_bitmask (124) +
 * ewp_info_addr (128) in pciedev_shared_t. Dongle-internal pointers are 32-bit
 * in this build (proven by flags3@108 / host_cap3@116 matching the layout), so
 * aggr_sh_info lands at 132. Verified further at runtime by sanity-checking the
 * flags byte against the four valid AGGR bits.
 *   +132 u8 flags       (dongle: supported aggregated work items)
 *   +133 u8 hostcap     (host:   requested aggregated work items)
 *   +134 u8 txpost_max  (host fills; unused here)
 *   +135 u8 rxpost_max  (host fills; unused here)
 *   +136 u8 txcpl_max   (dongle fills)
 *   +137 u8 rxcpl_max   (dongle fills)
 */
#define BRCMF_SHARED_AGGR_FLAGS_OFFSET		132
#define BRCMF_SHARED_AGGR_MAX_OFFSET		136
#define BRCMF_PCIE_AGGR_TXPOST			0x01
#define BRCMF_PCIE_AGGR_RXPOST			0x02
#define BRCMF_PCIE_AGGR_TXCPL			0x04
#define BRCMF_PCIE_AGGR_RXCPL			0x08
#define BRCMF_PCIE_AGGR_ALL			0x0f
/* Ceilings for the dongle-reported per-item aggregation counts (head + one ext
 * slot): TXCPL 4+6, RXCPL 2+5. A value outside this range means we misread the
 * struct offset -- do not enable. */
#define BRCMF_PCIE_AGGR_TXCPL_MAX		10
#define BRCMF_PCIE_AGGR_RXCPL_MAX		7

/* ChipCommon SR power-request: hard-vote the PCIe/ARM power domains awake as a
 * fallback when no out-of-band WL_DEV_WAKE GPIO is available.
 */
#define BRCMF_CHIPCREG_POWERCONTROL		0x1e8
#define BRCMF_SRPWR_REQON_DMN0_DMN1		0x00000300
/* REQON field (bits 8..) for domains 0..6: PCIE, ARM, MAC-Aux, MAC-Main,
 * MAC-Scan, BT, SAQM -- i.e. SRPWR_DMN_ALL for BCM4390.
 */
#define BRCMF_SRPWR_REQON_ALL			0x00007F00

#define BRCMF_RING_H2D_RING_COUNT_OFFSET	0
#define BRCMF_RING_D2H_RING_COUNT_OFFSET	1
#define BRCMF_RING_H2D_RING_MEM_OFFSET		4
#define BRCMF_RING_H2D_RING_STATE_OFFSET	8

#define BRCMF_RING_MEM_BASE_ADDR_OFFSET		8
#define BRCMF_RING_MAX_ITEM_OFFSET		4
#define BRCMF_RING_LEN_ITEMS_OFFSET		6
#define BRCMF_RING_MEM_SZ			16
#define BRCMF_RING_STATE_SZ			8

#define BRCMF_DEF_MAX_RXBUFPOST			255

#define BRCMF_CONSOLE_BUFADDR_OFFSET		8
#define BRCMF_CONSOLE_BUFSIZE_OFFSET		12
#define BRCMF_CONSOLE_WRITEIDX_OFFSET		16

#define BRCMF_DMA_D2H_SCRATCH_BUF_LEN		8
#define BRCMF_DMA_D2H_RINGUPD_BUF_LEN		1024

#define BRCMF_D2H_DEV_D3_ACK			0x00000001
#define BRCMF_D2H_DEV_DS_ENTER_REQ		0x00000002
#define BRCMF_D2H_DEV_DS_EXIT_NOTE		0x00000004
#define BRCMF_D2H_DEV_FWHALT			0x10000000

#define BRCMF_H2D_HOST_D3_INFORM		0x00000001
#define BRCMF_H2D_HOST_DS_ACK			0x00000002
#define BRCMF_H2D_HOST_DS_NAK			0x00000004
#define BRCMF_H2D_HOST_D0_INFORM_IN_USE		0x00000008
#define BRCMF_H2D_HOST_D0_INFORM		0x00000010
/* In-band device-wake (PCIE_INB_DW). Asserting DEVICE_WAKE via the H2D mailbox
 * keeps the dongle out of autonomous deep sleep while the host is active; the
 * firmware advertises INBAND_DS in the shared flags and expects this handshake.
 * Values match the vendor bcmdhd H2DMB_DS_* (bcmpcie.h). */
#define BRCMF_H2D_HOST_DS_ACTIVE		0x00000020
#define BRCMF_H2D_HOST_DS_DEVICE_WAKE		0x00000040

#define BRCMF_PCIE_MBDATA_TIMEOUT		msecs_to_jiffies(2000)

#define BRCMF_PCIE_CFGREG_STATUS_CMD		0x4
#define BRCMF_PCIE_CFGREG_PM_CSR		0x4C
#define BRCMF_PCIE_CFGREG_MSI_CAP		0x58
#define BRCMF_PCIE_CFGREG_MSI_ADDR_L		0x5C
#define BRCMF_PCIE_CFGREG_MSI_ADDR_H		0x60
#define BRCMF_PCIE_CFGREG_MSI_DATA		0x64
#define BRCMF_PCIE_CFGREG_LINK_STATUS_CTRL	0xBC
#define BRCMF_PCIE_CFGREG_LINK_STATUS_CTRL2	0xDC
#define BRCMF_PCIE_CFGREG_RBAR_CTRL		0x228
#define BRCMF_PCIE_CFGREG_PML1_SUB_CTRL1	0x248
#define BRCMF_PCIE_CFGREG_REG_BAR2_CONFIG	0x4E0
#define BRCMF_PCIE_CFGREG_REG_BAR3_CONFIG	0x4F4
#define BRCMF_PCIE_CFGREG_TLCNTRL_5		0x814
#define BRCMF_PCIE_LINK_STATUS_CTRL_ASPM_ENAB	3

/* Magic number at a magic location to find RAM size */
#define BRCMF_RAMSIZE_MAGIC			0x534d4152	/* SMAR */
#define BRCMF_RAMSIZE_OFFSET			0x6c


struct brcmf_pcie_console {
	u32 base_addr;
	u32 buf_addr;
	u32 bufsize;
	u32 read_idx;
	u8 log_str[256];
	u8 log_idx;
};

struct brcmf_pcie_shared_info {
	u32 tcm_base_address;
	u32 flags;
	u32 flags2;
	u32 flags3;
	struct brcmf_pcie_ringbuf *commonrings[BRCMF_NROF_COMMON_MSGRINGS];
	struct brcmf_pcie_ringbuf *flowrings;
	u16 max_rxbufpost;
	u16 max_flowrings;
	u16 max_submissionrings;
	u16 max_completionrings;
	u32 rx_dataoffset;
	u32 htod_mb_data_addr;
	u32 dtoh_mb_data_addr;
	u32 ring_info_addr;
	struct brcmf_pcie_console console;
	void *scratch;
	dma_addr_t scratch_dmahandle;
	void *ringupd;
	dma_addr_t ringupd_dmahandle;
	u8 version;
	bool mb_via_ctl;
	/* HOSTCAP_AGGR negotiation result (pcie_aggr_sh_t at shared+132) */
	bool aggr_enab;
	u8 aggr_txcpl_max;
	u8 aggr_rxcpl_max;
};

#define BRCMF_OTP_MAX_PARAM_LEN 16

struct brcmf_otp_params {
	char module[BRCMF_OTP_MAX_PARAM_LEN];
	char vendor[BRCMF_OTP_MAX_PARAM_LEN];
	char version[BRCMF_OTP_MAX_PARAM_LEN];
	bool valid;
};

struct brcmf_pciedev_info {
	enum brcmf_pcie_state state;
	bool in_irq;
	struct pci_dev *pdev;
	char fw_name[BRCMF_FW_NAME_LEN];
	char sig_name[BRCMF_FW_NAME_LEN];
	char nvram_name[BRCMF_FW_NAME_LEN];
	char clm_name[BRCMF_FW_NAME_LEN];
	char txcap_name[BRCMF_FW_NAME_LEN];
	const struct firmware *clm_fw;
	const struct firmware *txcap_fw;
	const struct brcmf_pcie_reginfo *reginfo;
	void __iomem *regs;
	void __iomem *tcm;
	u32 fw_size;
	bool skip_reset_vector;
	u32 tcm_size;
	u32 tcm_bar_win;
	bool tcm_bar_switch;
	u32 ram_base;
	u32 ram_size;
	struct brcmf_chip *ci;
	u32 coreid;
	struct brcmf_pcie_shared_info shared;
	wait_queue_head_t mbdata_resp_wait;
	bool mbdata_completed;
	bool irq_allocated;
	bool irq_ready;
	bool have_msi;
	bool wowl_enabled;
	u8 dma_idx_sz;
	void *idxbuf;
	u32 idxbuf_sz;
	dma_addr_t idxbuf_dmahandle;
	void *host_scb_buf;
	u32 host_scb_size;
	dma_addr_t host_scb_dmahandle;
	u16 (*read_ptr)(struct brcmf_pciedev_info *devinfo, u32 mem_offset);
	void (*write_ptr)(struct brcmf_pciedev_info *devinfo, u32 mem_offset,
			  u16 value);
	struct brcmf_mp_device *settings;
	struct brcmf_otp_params otp;
	bool fwseed;
	struct delayed_work poll_work;
	bool poll_active;
	/* Serializes brcmf_proto_msgbuf_rx_trigger between the MSI isr thread and
	 * the poll worker, which runs alongside MSI as a missed-doorbell safety
	 * net; without it the two contexts race on the D2H ring read pointers. */
	struct mutex rx_lock;
	int oob_irq;
	struct gpio_desc *dev_wake_gpio;
#ifdef DEBUG
	u32 console_interval;
	bool console_active;
	struct timer_list timer;
#endif
};

struct brcmf_pcie_ringbuf {
	struct brcmf_commonring commonring;
	dma_addr_t dma_handle;
	u32 w_idx_addr;
	u32 r_idx_addr;
	struct brcmf_pciedev_info *devinfo;
	u8 id;
};

/**
 * struct brcmf_pcie_dhi_ringinfo - dongle/host interface shared ring info
 *
 * @ringmem: dongle memory pointer to ring memory location
 * @h2d_w_idx_ptr: h2d ring write indices dongle memory pointers
 * @h2d_r_idx_ptr: h2d ring read indices dongle memory pointers
 * @d2h_w_idx_ptr: d2h ring write indices dongle memory pointers
 * @d2h_r_idx_ptr: d2h ring read indices dongle memory pointers
 * @h2d_w_idx_hostaddr: h2d ring write indices host memory pointers
 * @h2d_r_idx_hostaddr: h2d ring read indices host memory pointers
 * @d2h_w_idx_hostaddr: d2h ring write indices host memory pointers
 * @d2h_r_idx_hostaddr: d2h ring reaD indices host memory pointers
 * @max_flowrings: maximum number of tx flow rings supported.
 * @max_submissionrings: maximum number of submission rings(h2d) supported.
 * @max_completionrings: maximum number of completion rings(d2h) supported.
 */
struct brcmf_pcie_dhi_ringinfo {
	__le32			ringmem;
	__le32			h2d_w_idx_ptr;
	__le32			h2d_r_idx_ptr;
	__le32			d2h_w_idx_ptr;
	__le32			d2h_r_idx_ptr;
	struct msgbuf_buf_addr	h2d_w_idx_hostaddr;
	struct msgbuf_buf_addr	h2d_r_idx_hostaddr;
	struct msgbuf_buf_addr	d2h_w_idx_hostaddr;
	struct msgbuf_buf_addr	d2h_r_idx_hostaddr;
	__le16			max_flowrings;
	__le16			max_submissionrings;
	__le16			max_completionrings;
};

static const u32 brcmf_ring_max_item[BRCMF_NROF_COMMON_MSGRINGS] = {
	BRCMF_H2D_MSGRING_CONTROL_SUBMIT_MAX_ITEM,
	BRCMF_H2D_MSGRING_RXPOST_SUBMIT_MAX_ITEM,
	BRCMF_D2H_MSGRING_CONTROL_COMPLETE_MAX_ITEM,
	BRCMF_D2H_MSGRING_TX_COMPLETE_MAX_ITEM,
	BRCMF_D2H_MSGRING_RX_COMPLETE_MAX_ITEM
};

static const u32 brcmf_ring_itemsize_pre_v7[BRCMF_NROF_COMMON_MSGRINGS] = {
	BRCMF_H2D_MSGRING_CONTROL_SUBMIT_ITEMSIZE,
	BRCMF_H2D_MSGRING_RXPOST_SUBMIT_ITEMSIZE,
	BRCMF_D2H_MSGRING_CONTROL_COMPLETE_ITEMSIZE,
	BRCMF_D2H_MSGRING_TX_COMPLETE_ITEMSIZE_PRE_V7,
	BRCMF_D2H_MSGRING_RX_COMPLETE_ITEMSIZE_PRE_V7
};

static const u32 brcmf_ring_itemsize[BRCMF_NROF_COMMON_MSGRINGS] = {
	BRCMF_H2D_MSGRING_CONTROL_SUBMIT_ITEMSIZE,
	BRCMF_H2D_MSGRING_RXPOST_SUBMIT_ITEMSIZE,
	BRCMF_D2H_MSGRING_CONTROL_COMPLETE_ITEMSIZE,
	BRCMF_D2H_MSGRING_TX_COMPLETE_ITEMSIZE,
	BRCMF_D2H_MSGRING_RX_COMPLETE_ITEMSIZE
};

struct brcmf_pcie_reginfo {
	u32 intmask;
	u32 mailboxint;
	u32 mailboxmask;
	u32 int_d2h_db;
	u32 int_fn0;
};

static const struct brcmf_pcie_reginfo brcmf_reginfo_default = {
	.intmask = BRCMF_PCIE_PCIE2REG_INTMASK,
	.mailboxint = BRCMF_PCIE_PCIE2REG_MAILBOXINT,
	.mailboxmask = BRCMF_PCIE_PCIE2REG_MAILBOXMASK,
	.int_d2h_db = BRCMF_PCIE_MB_INT_D2H_DB,
	.int_fn0 = BRCMF_PCIE_MB_INT_FN0,
};

static const struct brcmf_pcie_reginfo brcmf_reginfo_64 = {
	.intmask = BRCMF_PCIE_64_PCIE2REG_INTMASK,
	.mailboxint = BRCMF_PCIE_64_PCIE2REG_MAILBOXINT,
	.mailboxmask = BRCMF_PCIE_64_PCIE2REG_MAILBOXMASK,
	.int_d2h_db = BRCMF_PCIE_64_MB_INT_D2H_DB,
	.int_fn0 = 0,
};

static void brcmf_pcie_setup(struct device *dev, int ret,
			     struct brcmf_fw_request *fwreq);
static struct brcmf_fw_request *
brcmf_pcie_prepare_fw_request(struct brcmf_pciedev_info *devinfo);
static void
brcmf_pcie_fwcon_timer(struct brcmf_pciedev_info *devinfo, bool active);
static void brcmf_pcie_debugfs_create(struct device *dev);

static u16
brcmf_pcie_read_reg16(struct brcmf_pciedev_info *devinfo, u32 reg_offset)
{
	void __iomem *address = devinfo->regs + reg_offset;

	return ioread16(address);
}

static u32
brcmf_pcie_read_reg32(struct brcmf_pciedev_info *devinfo, u32 reg_offset)
{
	void __iomem *address = devinfo->regs + reg_offset;

	return (ioread32(address));
}


static void
brcmf_pcie_write_reg32(struct brcmf_pciedev_info *devinfo, u32 reg_offset,
		       u32 value)
{
	void __iomem *address = devinfo->regs + reg_offset;

	iowrite32(value, address);
}

static u32
brcmf_pcie_read_pcie32(struct brcmf_pciedev_info *devinfo, u32 reg_offset)
{
	return brcmf_pcie_read_reg32(devinfo, 0x2000 + reg_offset);
}


static void
brcmf_pcie_write_pcie32(struct brcmf_pciedev_info *devinfo, u32 reg_offset,
		       u32 value)
{
	brcmf_pcie_write_reg32(devinfo, 0x2000 + reg_offset, value);
}

/* Program the BAR1 (TCM) backplane window so that the device backplane byte
 * address @mem_offset becomes reachable, and return the mapped iomem address.
 * On chips whose RAM fits within a single BAR1 mapping (tcm_bar_switch ==
 * false) the window is fixed and this is a plain offset.
 *
 * TODO: serialise the window against concurrent TCM access from the runtime
 * data path; today only the single-threaded firmware-download/attach paths
 * exercise window switching.
 */
static void __iomem *
brcmf_pcie_tcm_addr(struct brcmf_pciedev_info *devinfo, u32 mem_offset)
{
	if (devinfo->tcm_bar_switch) {
		u32 win = mem_offset & ~(devinfo->tcm_size - 1);

		if (win != devinfo->tcm_bar_win) {
			pci_write_config_dword(devinfo->pdev,
					       BRCMF_PCIE_BAR1_WINDOW, win);
			devinfo->tcm_bar_win = win;
		}
		mem_offset -= win;
	}
	return devinfo->tcm + mem_offset;
}


static u8
brcmf_pcie_read_tcm8(struct brcmf_pciedev_info *devinfo, u32 mem_offset)
{
	return ioread8(brcmf_pcie_tcm_addr(devinfo, mem_offset));
}


static u16
brcmf_pcie_read_tcm16(struct brcmf_pciedev_info *devinfo, u32 mem_offset)
{
	return ioread16(brcmf_pcie_tcm_addr(devinfo, mem_offset));
}


static void
brcmf_pcie_write_tcm16(struct brcmf_pciedev_info *devinfo, u32 mem_offset,
		       u16 value)
{
	iowrite16(value, brcmf_pcie_tcm_addr(devinfo, mem_offset));
}


static u16
brcmf_pcie_read_idx(struct brcmf_pciedev_info *devinfo, u32 mem_offset)
{
	u16 *address = devinfo->idxbuf + mem_offset;

	return (*(address));
}


static void
brcmf_pcie_write_idx(struct brcmf_pciedev_info *devinfo, u32 mem_offset,
		     u16 value)
{
	u16 *address = devinfo->idxbuf + mem_offset;

	*(address) = value;
}


static u32
brcmf_pcie_read_tcm32(struct brcmf_pciedev_info *devinfo, u32 mem_offset)
{
	return ioread32(brcmf_pcie_tcm_addr(devinfo, mem_offset));
}


static void
brcmf_pcie_write_tcm32(struct brcmf_pciedev_info *devinfo, u32 mem_offset,
		       u32 value)
{
	iowrite32(value, brcmf_pcie_tcm_addr(devinfo, mem_offset));
}


static u32
brcmf_pcie_read_ram32(struct brcmf_pciedev_info *devinfo, u32 mem_offset)
{
	return brcmf_pcie_read_tcm32(devinfo, devinfo->ci->rambase + mem_offset);
}


static void
brcmf_pcie_write_ram32(struct brcmf_pciedev_info *devinfo, u32 mem_offset,
		       u32 value)
{
	brcmf_pcie_write_tcm32(devinfo, devinfo->ci->rambase + mem_offset, value);
}


/* Copy a block to/from device TCM, splitting at BAR1 window boundaries so a
 * transfer that spans more than one window is moved one window at a time.
 */
static void
brcmf_pcie_copy_mem(struct brcmf_pciedev_info *devinfo, u32 mem_offset,
		    void *buf, u32 len, bool to_dev)
{
	void __iomem *address;
	u32 chunk;

	while (len) {
		address = brcmf_pcie_tcm_addr(devinfo, mem_offset);
		chunk = len;
		if (devinfo->tcm_bar_switch) {
			u32 avail = devinfo->tcm_size -
				    (mem_offset & (devinfo->tcm_size - 1));

			if (chunk > avail)
				chunk = avail;
		}
		if (to_dev)
			memcpy_toio(address, buf, chunk);
		else
			memcpy_fromio(buf, address, chunk);
		mem_offset += chunk;
		buf += chunk;
		len -= chunk;
	}
}


static void
brcmf_pcie_copy_dev_tomem(struct brcmf_pciedev_info *devinfo, u32 mem_offset,
			  void *dstaddr, u32 len)
{
	brcmf_pcie_copy_mem(devinfo, mem_offset, dstaddr, len, false);
}


#define READCC32(devinfo, reg) brcmf_pcie_read_reg32(devinfo, \
		CHIPCREGOFFS(reg))
#define WRITECC32(devinfo, reg, value) brcmf_pcie_write_reg32(devinfo, \
		CHIPCREGOFFS(reg), value)


static void
brcmf_pcie_select_core(struct brcmf_pciedev_info *devinfo, u16 coreid)
{
	const struct pci_dev *pdev = devinfo->pdev;
	struct brcmf_bus *bus = dev_get_drvdata(&pdev->dev);
	struct brcmf_core *core;
	u32 bar0_win;

	core = brcmf_chip_get_core(devinfo->ci, coreid);
	if (core) {
		bar0_win = core->base;
		pci_write_config_dword(pdev, BRCMF_PCIE_BAR0_WINDOW, bar0_win);
		if (pci_read_config_dword(pdev, BRCMF_PCIE_BAR0_WINDOW,
					  &bar0_win) == 0) {
			if (bar0_win != core->base) {
				bar0_win = core->base;
				pci_write_config_dword(pdev,
						       BRCMF_PCIE_BAR0_WINDOW,
						       bar0_win);
			}
		}
	} else {
		brcmf_err(bus, "Unsupported core selected %x\n", coreid);
	}
}


static void brcmf_pcie_reset_device(struct brcmf_pciedev_info *devinfo)
{
	struct brcmf_core *core;
	static const u16 cfg_offset[] = {
		BRCMF_PCIE_CFGREG_STATUS_CMD,
		BRCMF_PCIE_CFGREG_PM_CSR,
		BRCMF_PCIE_CFGREG_MSI_CAP,
		BRCMF_PCIE_CFGREG_MSI_ADDR_L,
		BRCMF_PCIE_CFGREG_MSI_ADDR_H,
		BRCMF_PCIE_CFGREG_MSI_DATA,
		BRCMF_PCIE_CFGREG_LINK_STATUS_CTRL2,
		BRCMF_PCIE_CFGREG_RBAR_CTRL,
		BRCMF_PCIE_CFGREG_PML1_SUB_CTRL1,
		BRCMF_PCIE_CFGREG_REG_BAR2_CONFIG,
		BRCMF_PCIE_CFGREG_REG_BAR3_CONFIG
	};
	u32 i;
	u32 val;
	u32 lsc;

	if (!devinfo->ci)
		return;

	/* Disable ASPM */
	brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);
	pci_read_config_dword(devinfo->pdev, BRCMF_PCIE_REG_LINK_STATUS_CTRL,
			      &lsc);
	val = lsc & (~BRCMF_PCIE_LINK_STATUS_CTRL_ASPM_ENAB);
	pci_write_config_dword(devinfo->pdev, BRCMF_PCIE_REG_LINK_STATUS_CTRL,
			       val);

	/* Watchdog reset */
	brcmf_pcie_select_core(devinfo, BCMA_CORE_CHIPCOMMON);
	core = brcmf_chip_get_chipcommon(devinfo->ci);

	if (core->rev >= 65) {
		u32 mask = CC_WD_SSRESET_PCIE_F0_EN;

		core = brcmf_chip_get_core(devinfo->ci, BCMA_CORE_PCIE2);
		if (core->rev < 66)
			mask |= CC_WD_SSRESET_PCIE_ALL_FN_EN;

		val = READCC32(devinfo, watchdog);
		val &= ~CC_WD_ENABLE_MASK;
		val |= mask;
		WRITECC32(devinfo, watchdog, val);
		val &= ~CC_WD_COUNTER_MASK;
		val |= 4;
		WRITECC32(devinfo, watchdog, val);
		msleep(10);
		val = READCC32(devinfo, intstatus);
		val |= mask;
		WRITECC32(devinfo, intstatus, val);
	} else {
		WRITECC32(devinfo, watchdog, 4);
		msleep(100);
	}

	/* Restore ASPM */
	brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);
	pci_write_config_dword(devinfo->pdev, BRCMF_PCIE_REG_LINK_STATUS_CTRL,
			       lsc);

	core = brcmf_chip_get_core(devinfo->ci, BCMA_CORE_PCIE2);
	if (core->rev <= 13) {
		for (i = 0; i < ARRAY_SIZE(cfg_offset); i++) {
			brcmf_pcie_write_pcie32(devinfo,
					       BRCMF_PCIE_PCIE2REG_CONFIGADDR,
					       cfg_offset[i]);
			val = brcmf_pcie_read_pcie32(devinfo,
				BRCMF_PCIE_PCIE2REG_CONFIGDATA);
			brcmf_dbg(PCIE, "config offset 0x%04x, value 0x%04x\n",
				  cfg_offset[i], val);
			brcmf_pcie_write_pcie32(devinfo,
					       BRCMF_PCIE_PCIE2REG_CONFIGDATA,
					       val);
		}
	}
}


static void brcmf_pcie_attach(struct brcmf_pciedev_info *devinfo)
{
	u32 config;

	/* BAR1 window may not be sized properly */
	brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);
	brcmf_pcie_write_pcie32(devinfo, BRCMF_PCIE_PCIE2REG_CONFIGADDR, 0x4e0);
	config = brcmf_pcie_read_pcie32(devinfo, BRCMF_PCIE_PCIE2REG_CONFIGDATA);
	brcmf_pcie_write_pcie32(devinfo, BRCMF_PCIE_PCIE2REG_CONFIGDATA, config);

	device_wakeup_enable(&devinfo->pdev->dev);
}


static int brcmf_pcie_enter_download_state(struct brcmf_pciedev_info *devinfo)
{
	if (devinfo->ci->chip == BRCM_CC_43602_CHIP_ID) {
		brcmf_pcie_select_core(devinfo, BCMA_CORE_ARM_CR4);
		brcmf_pcie_write_reg32(devinfo, BRCMF_PCIE_ARMCR4REG_BANKIDX,
				       5);
		brcmf_pcie_write_reg32(devinfo, BRCMF_PCIE_ARMCR4REG_BANKPDA,
				       0);
		brcmf_pcie_write_reg32(devinfo, BRCMF_PCIE_ARMCR4REG_BANKIDX,
				       7);
		brcmf_pcie_write_reg32(devinfo, BRCMF_PCIE_ARMCR4REG_BANKPDA,
				       0);
	}

	/* Ensure all IRQs are masked so the firmware doesn't get
	 * a hostready notification too early.
	 */

	brcmf_pcie_write_pcie32(devinfo, devinfo->reginfo->mailboxmask, 0);
	brcmf_pcie_write_pcie32(devinfo, devinfo->reginfo->mailboxint,
				0xffffffff);

	pci_write_config_dword(devinfo->pdev, BRCMF_PCIE_REG_INTMASK, 0);

	brcmf_pcie_write_pcie32(devinfo, BRCMF_PCIE_PCIE2REG_CONFIGADDR,
				BRCMF_PCIE_CFGREG_TLCNTRL_5);
	brcmf_pcie_write_pcie32(devinfo, BRCMF_PCIE_PCIE2REG_CONFIGDATA,
				0xffffffff);
	return 0;
}


static int brcmf_pcie_exit_download_state(struct brcmf_pciedev_info *devinfo,
					  u32 resetintr)
{
	struct brcmf_core *core;

	if (devinfo->ci->chip == BRCM_CC_43602_CHIP_ID) {
		core = brcmf_chip_get_core(devinfo->ci, BCMA_CORE_INTERNAL_MEM);
		brcmf_chip_resetcore(core, 0, 0, 0);
	}

	if (!brcmf_chip_set_active(devinfo->ci, resetintr))
		return -EIO;
	return 0;
}


/* DBG deep-sleep instrumentation: does the firmware actually request DS during
 * the wedge, and is our mailbox handshake the gate? */
static u32 brcmf_dbg_dsreq, brcmf_dbg_dsexit, brcmf_dbg_mbwait, brcmf_dbg_d3ack;

/* Fast RX-DMA-stall recovery. Under sustained download the firmware parks its RX
 * DMA (RxCpl write index frozen) while it still holds thousands of host RX
 * buffers -- not starvation, not torn completions, not deep sleep, no trap. It
 * self-heals ~50-80s later via its own RX-DMA-stall health-check ring reinit.
 * rx_recover re-arms the datapath from the host the moment the poll worker sees
 * the stall (re-ring HOSTREADY + the RXPOST WR and RxCpl RD doorbells) so RX
 * resumes in ms instead. The value is the poll-worker stall count (~2ms each) at
 * which to first kick; 0 = off. */
static int brcmf_rx_recover;
module_param_named(rx_recover, brcmf_rx_recover, int, 0644);
MODULE_PARM_DESC(rx_recover, "Fast RX-DMA-stall recovery: poll-worker stall-count trigger (~2ms/count) to re-arm the datapath, 0=off (default)");
static u32 brcmf_dbg_recover;

static int
brcmf_pcie_send_mb_data(struct brcmf_pciedev_info *devinfo, u32 htod_mb_data)
{
	struct brcmf_pcie_shared_info *shared;
	struct brcmf_core *core;
	u32 addr;
	u32 cur_htod_mb_data;
	u32 i;

	shared = &devinfo->shared;

	if (shared->mb_via_ctl) {
		struct pci_dev *pdev = devinfo->pdev;
		struct brcmf_bus *bus = dev_get_drvdata(&pdev->dev);
		int ret;

		ret = brcmf_msgbuf_h2d_mb_write(bus->drvr, htod_mb_data);
		if (ret < 0)
			brcmf_err(bus, "Failed to send H2D mailbox data (%d)\n",
				  ret);
		return ret;
	}

	addr = shared->htod_mb_data_addr;
	cur_htod_mb_data = brcmf_pcie_read_tcm32(devinfo, addr);

	if (cur_htod_mb_data != 0)
		brcmf_dbg(PCIE, "MB transaction is already pending 0x%04x\n",
			  cur_htod_mb_data);

	/* Wait briefly for the firmware to consume any previous mailbox word, then
	 * write anyway. The old code slept up to 1 second here; that is fatal for
	 * the deep-sleep NAK. The BCM4390 firmware autonomously requests deep sleep
	 * (D2H_DEV_DS_ENTER_REQ) and suspends ALL D2H completion submission (both RX
	 * and TX rings) until the host answers. Riding a 1s busy-wait made every
	 * such request stall the whole datapath for up to a second while the
	 * firmware stayed alive -- the sustained-download wedge, which "recovered"
	 * only when the late NAK finally landed. During active traffic the only
	 * unconsumed word is a stale DS NAK, so overwriting it with our new word is
	 * safe; bound the wait to a couple of milliseconds so the NAK is prompt. */
	i = 0;
	while (cur_htod_mb_data != 0) {
		usleep_range(50, 100);
		if (++i > 20)
			break;
		cur_htod_mb_data = brcmf_pcie_read_tcm32(devinfo, addr);
	}
	brcmf_dbg_mbwait += i;

	brcmf_pcie_write_tcm32(devinfo, addr, htod_mb_data);
	pci_write_config_dword(devinfo->pdev, BRCMF_PCIE_REG_SBMBX, 1);

	/* Send mailbox interrupt twice as a hardware workaround */
	core = brcmf_chip_get_core(devinfo->ci, BCMA_CORE_PCIE2);
	if (core->rev <= 13)
		pci_write_config_dword(devinfo->pdev, BRCMF_PCIE_REG_SBMBX, 1);

	return 0;
}

static void brcmf_pcie_handle_mb_data(struct brcmf_pciedev_info *devinfo, u32 data)
{
	brcmf_dbg(PCIE, "D2H_MB_DATA: 0x%04x\n", data);
	if (data & BRCMF_D2H_DEV_DS_ENTER_REQ)  {
		/* Refuse deep sleep. brcmfmac does not implement the vendor
		 * driver's inband deep-sleep worker (which refcounts host
		 * activity and only acks when idle), so acking here lets the
		 * dongle power down its cores mid-traffic. On the BCM4390 that
		 * races the D11/SAQM DVFS transition against an in-flight TX
		 * aggregate and traps txq_hw_fill. Nak instead to keep the
		 * device awake, as the vendor driver does whenever the host is
		 * active.
		 */
		brcmf_dbg(PCIE, "D2H_MB_DATA: DEEP SLEEP REQ\n");
		brcmf_dbg_dsreq++;
		brcmf_pcie_send_mb_data(devinfo, BRCMF_H2D_HOST_DS_NAK);
	}
	if (data & BRCMF_D2H_DEV_DS_EXIT_NOTE) {
		brcmf_dbg(PCIE, "D2H_MB_DATA: DEEP SLEEP EXIT\n");
		brcmf_dbg_dsexit++;
	}
	if (data & BRCMF_D2H_DEV_D3_ACK) {
		brcmf_dbg_d3ack++;
		brcmf_dbg(PCIE, "D2H_MB_DATA: D3 ACK\n");
		devinfo->mbdata_completed = true;
		wake_up(&devinfo->mbdata_resp_wait);
	}
	if (data & BRCMF_D2H_DEV_FWHALT) {
		brcmf_dbg(PCIE, "D2H_MB_DATA: FW HALT\n");
		brcmf_fw_crashed(&devinfo->pdev->dev);
	}
}


static void brcmf_pcie_poll_mb_data(struct brcmf_pciedev_info *devinfo)
{
	struct brcmf_pcie_shared_info *shared;
	u32 addr;
	u32 dtoh_mb_data;

	shared = &devinfo->shared;
	addr = shared->dtoh_mb_data_addr;
	dtoh_mb_data = brcmf_pcie_read_tcm32(devinfo, addr);

	if (!dtoh_mb_data)
		return;

	brcmf_pcie_write_tcm32(devinfo, addr, 0);

	brcmf_pcie_handle_mb_data(devinfo, dtoh_mb_data);
}


static void brcmf_pcie_d2h_mb_rx(struct device *dev, u32 data)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *buspub = bus_if->bus_priv.pcie;

	brcmf_pcie_handle_mb_data(buspub->devinfo, data);
}


static void brcmf_pcie_bus_console_init(struct brcmf_pciedev_info *devinfo)
{
	struct brcmf_pcie_shared_info *shared;
	struct brcmf_pcie_console *console;
	u32 addr;

	shared = &devinfo->shared;
	console = &shared->console;
	addr = shared->tcm_base_address + BRCMF_SHARED_CONSOLE_ADDR_OFFSET;
	console->base_addr = brcmf_pcie_read_tcm32(devinfo, addr);

	addr = console->base_addr + BRCMF_CONSOLE_BUFADDR_OFFSET;
	console->buf_addr = brcmf_pcie_read_tcm32(devinfo, addr);
	addr = console->base_addr + BRCMF_CONSOLE_BUFSIZE_OFFSET;
	console->bufsize = brcmf_pcie_read_tcm32(devinfo, addr);

	brcmf_dbg(FWCON, "Console: base %x, buf %x, size %d\n",
		  console->base_addr, console->buf_addr, console->bufsize);
}

/**
 * brcmf_pcie_bus_console_read - reads firmware messages
 *
 * @devinfo: pointer to the device data structure
 * @error: specifies if error has occurred (prints messages unconditionally)
 */
static void brcmf_pcie_bus_console_read(struct brcmf_pciedev_info *devinfo,
					bool error)
{
	struct pci_dev *pdev = devinfo->pdev;
	struct brcmf_bus *bus = dev_get_drvdata(&pdev->dev);
	struct brcmf_pcie_console *console;
	u32 addr;
	u8 ch;
	u32 newidx;

	if (!error && !BRCMF_FWCON_ON())
		return;

	console = &devinfo->shared.console;
	if (!console->base_addr)
		return;
	addr = console->base_addr + BRCMF_CONSOLE_WRITEIDX_OFFSET;
	newidx = brcmf_pcie_read_tcm32(devinfo, addr);
	while (newidx != console->read_idx) {
		addr = console->buf_addr + console->read_idx;
		ch = brcmf_pcie_read_tcm8(devinfo, addr);
		console->read_idx++;
		if (console->read_idx == console->bufsize)
			console->read_idx = 0;
		if (ch == '\r')
			continue;
		console->log_str[console->log_idx] = ch;
		console->log_idx++;
		if ((ch != '\n') &&
		    (console->log_idx == (sizeof(console->log_str) - 2))) {
			ch = '\n';
			console->log_str[console->log_idx] = ch;
			console->log_idx++;
		}
		if (ch == '\n') {
			console->log_str[console->log_idx] = 0;
			if (error)
				__brcmf_err(bus, __func__, "CONSOLE: %s",
					    console->log_str);
			else
				pr_info("CONSOLE: %s", console->log_str);
			console->log_idx = 0;
		}
	}
}


static void brcmf_pcie_intr_disable(struct brcmf_pciedev_info *devinfo)
{
	brcmf_pcie_write_pcie32(devinfo, devinfo->reginfo->mailboxmask, 0);

	devinfo->irq_ready = false;
}


static void brcmf_pcie_intr_enable(struct brcmf_pciedev_info *devinfo)
{
	brcmf_pcie_write_pcie32(devinfo, devinfo->reginfo->mailboxmask,
			       devinfo->reginfo->int_d2h_db |
			       devinfo->reginfo->int_fn0);

	devinfo->irq_ready = true;
}

static void brcmf_pcie_hostready(struct brcmf_pciedev_info *devinfo)
{
	if (devinfo->shared.flags & BRCMF_PCIE_SHARED_HOSTRDY_DB1) {
		if (devinfo->shared.flags & BRCMF_PCIE_SHARED_DAR)
			brcmf_pcie_write_pcie32(devinfo, BRCMF_PCIE_64_PCIE2REG_H2D_MAILBOX_1, 1);
		else
			brcmf_pcie_write_pcie32(devinfo, BRCMF_PCIE_PCIE2REG_H2D_MAILBOX_1, 1);
	}
}

static irqreturn_t brcmf_pcie_quick_check_isr(int irq, void *arg)
{
	struct brcmf_pciedev_info *devinfo = (struct brcmf_pciedev_info *)arg;

	if (brcmf_pcie_read_pcie32(devinfo, devinfo->reginfo->mailboxint)) {
		brcmf_pcie_intr_disable(devinfo);
		brcmf_dbg(PCIE, "Enter\n");
		return IRQ_WAKE_THREAD;
	}

	/* mailboxint is cleared by the firmware in MSI mode */
	if (devinfo->have_msi)
		return IRQ_WAKE_THREAD;

	return IRQ_NONE;
}


static irqreturn_t brcmf_pcie_isr_thread(int irq, void *arg)
{
	struct brcmf_pciedev_info *devinfo = (struct brcmf_pciedev_info *)arg;
	u32 status;

	devinfo->in_irq = true;
	status = brcmf_pcie_read_pcie32(devinfo, devinfo->reginfo->mailboxint);
	brcmf_dbg(PCIE, "Enter %x\n", status);
	if (status) {
		brcmf_pcie_write_pcie32(devinfo, devinfo->reginfo->mailboxint,
				       status);
		if (status & devinfo->reginfo->int_fn0) {
			/* serialize the mailbox read-modify-write against the
			 * poll-worker safety net (see rx_lock / poll_worker) */
			mutex_lock(&devinfo->rx_lock);
			brcmf_pcie_poll_mb_data(devinfo);
			mutex_unlock(&devinfo->rx_lock);
		}
	}
	if (devinfo->have_msi || status & devinfo->reginfo->int_d2h_db) {
		if (devinfo->state == BRCMFMAC_PCIE_STATE_UP && devinfo->irq_ready) {
			/* rx_lock serializes against the poll-worker safety net so
			 * the two never advance the same D2H ring read pointer. */
			mutex_lock(&devinfo->rx_lock);
			brcmf_proto_msgbuf_rx_trigger(&devinfo->pdev->dev);
			mutex_unlock(&devinfo->rx_lock);
		}
	}

	brcmf_pcie_bus_console_read(devinfo, false);
	if (devinfo->state == BRCMFMAC_PCIE_STATE_UP)
		brcmf_pcie_intr_enable(devinfo);
	devinfo->in_irq = false;
	return IRQ_HANDLED;
}


static int brcmf_pcie_request_irq(struct brcmf_pciedev_info *devinfo)
{
	struct pci_dev *pdev = devinfo->pdev;
	struct brcmf_bus *bus = dev_get_drvdata(&pdev->dev);

	brcmf_pcie_intr_disable(devinfo);

	brcmf_dbg(PCIE, "Enter\n");

	devinfo->have_msi = pci_enable_msi(pdev) >= 0;
	if (devinfo->have_msi)
		brcmf_dbg(PCIE, "MSI enabled\n");

	if (request_threaded_irq(pdev->irq, brcmf_pcie_quick_check_isr,
				 brcmf_pcie_isr_thread, IRQF_SHARED,
				 "brcmf_pcie_intr", devinfo)) {
		pci_disable_msi(pdev);
		brcmf_err(bus, "Failed to request IRQ %d\n", pdev->irq);
		return -EIO;
	}
	devinfo->irq_allocated = true;
	return 0;
}


static void brcmf_pcie_release_irq(struct brcmf_pciedev_info *devinfo)
{
	struct pci_dev *pdev = devinfo->pdev;
	struct brcmf_bus *bus = dev_get_drvdata(&pdev->dev);
	u32 status;
	u32 count;

	if (!devinfo->irq_allocated)
		return;

	brcmf_pcie_intr_disable(devinfo);
	free_irq(pdev->irq, devinfo);
	pci_disable_msi(pdev);

	msleep(50);
	count = 0;
	while ((devinfo->in_irq) && (count < 20)) {
		msleep(50);
		count++;
	}
	if (devinfo->in_irq)
		brcmf_err(bus, "Still in IRQ (processing) !!!\n");

	status = brcmf_pcie_read_pcie32(devinfo, devinfo->reginfo->mailboxint);
	brcmf_pcie_write_pcie32(devinfo, devinfo->reginfo->mailboxint, status);

	devinfo->irq_allocated = false;
}


static int brcmf_pcie_ring_mb_write_rptr(void *ctx)
{
	struct brcmf_pcie_ringbuf *ring = (struct brcmf_pcie_ringbuf *)ctx;
	struct brcmf_pciedev_info *devinfo = ring->devinfo;
	struct brcmf_commonring *commonring = &ring->commonring;
	u32 rd_db;

	if (devinfo->state != BRCMFMAC_PCIE_STATE_UP)
		return -EIO;

	brcmf_dbg(PCIE, "W r_ptr %d (%d), ring %d\n", commonring->r_ptr,
		  commonring->w_ptr, ring->id);

	devinfo->write_ptr(devinfo, ring->r_idx_addr, commonring->r_ptr);

	/* Ring the D2H read-pointer doorbell so the firmware learns the host has
	 * drained these completions and can recycle the associated lbufs -- the
	 * shared-pool recycling the vendor DHD does via DHD_RDPTR_UPDATE_H2D_DB.
	 * In DMA-index mode the firmware does not re-read the host read index
	 * until doorbelled; without this the pool slowly starves under sustained
	 * RX and the datapath wedges. wmb() so the r_idx store lands before the
	 * MMIO doorbell that tells the firmware to consume it. */
	wmb();
	rd_db = 0xDD000000 | ((u32)ring->id << 16) | (commonring->r_ptr & 0xffff);
	if (devinfo->shared.flags & BRCMF_PCIE_SHARED_DAR)
		brcmf_pcie_write_pcie32(devinfo,
					BRCMF_PCIE_64_PCIE2REG_H2D_MAILBOX_0,
					rd_db);
	else
		brcmf_pcie_write_pcie32(devinfo,
					BRCMF_PCIE_PCIE2REG_H2D_MAILBOX_0,
					rd_db);

	return 0;
}


static int brcmf_pcie_ring_mb_write_wptr(void *ctx)
{
	struct brcmf_pcie_ringbuf *ring = (struct brcmf_pcie_ringbuf *)ctx;
	struct brcmf_pciedev_info *devinfo = ring->devinfo;
	struct brcmf_commonring *commonring = &ring->commonring;

	if (devinfo->state != BRCMFMAC_PCIE_STATE_UP)
		return -EIO;

	brcmf_dbg(PCIE, "W w_ptr %d (%d), ring %d\n", commonring->w_ptr,
		  commonring->r_ptr, ring->id);

	devinfo->write_ptr(devinfo, ring->w_idx_addr, commonring->w_ptr);

	return 0;
}


static int brcmf_pcie_ring_mb_ring_bell(void *ctx)
{
	struct brcmf_pcie_ringbuf *ring = (struct brcmf_pcie_ringbuf *)ctx;
	struct brcmf_pciedev_info *devinfo = ring->devinfo;
	u32 wr_db;

	if (devinfo->state != BRCMFMAC_PCIE_STATE_UP)
		return -EIO;

	brcmf_dbg(PCIE, "RING !\n");
	/* Encode the ring index and write pointer in the H2D doorbell, matching
	 * the vendor DHD_WRPTR_UPDATE_H2D_DB_MAGIC (0xFF | idx<<16 | wr) used on
	 * the non-IDMA DMA-index path this firmware runs. The write pointer is
	 * also placed in the host idxbuf by write_wptr, but under sustained RX the
	 * firmware's read of that idxbuf can lag, so it under-counts the RX buffers
	 * we posted and drops an incoming MPDU -- the first A-MPDU reorder hole
	 * that snowballs into the datapath wedge. Passing the write pointer in the
	 * doorbell itself (fresh via MMIO, no idxbuf coherency race) keeps the
	 * firmware's ring view exact. A bare doorbell value (the old "just use 1")
	 * left the firmware to rely solely on the lagging idxbuf. */
	wr_db = 0xFF000000 | ((u32)ring->id << 16) |
		(ring->commonring.w_ptr & 0xffff);
	if (devinfo->shared.flags & BRCMF_PCIE_SHARED_DAR)
		brcmf_pcie_write_pcie32(devinfo,
					BRCMF_PCIE_64_PCIE2REG_H2D_MAILBOX_0, wr_db);
	else
		brcmf_pcie_write_pcie32(devinfo,
					BRCMF_PCIE_PCIE2REG_H2D_MAILBOX_0, wr_db);

	return 0;
}


static int brcmf_pcie_ring_mb_update_rptr(void *ctx)
{
	struct brcmf_pcie_ringbuf *ring = (struct brcmf_pcie_ringbuf *)ctx;
	struct brcmf_pciedev_info *devinfo = ring->devinfo;
	struct brcmf_commonring *commonring = &ring->commonring;

	if (devinfo->state != BRCMFMAC_PCIE_STATE_UP)
		return -EIO;

	commonring->r_ptr = devinfo->read_ptr(devinfo, ring->r_idx_addr);

	brcmf_dbg(PCIE, "R r_ptr %d (%d), ring %d\n", commonring->r_ptr,
		  commonring->w_ptr, ring->id);

	return 0;
}


static int brcmf_pcie_ring_mb_update_wptr(void *ctx)
{
	struct brcmf_pcie_ringbuf *ring = (struct brcmf_pcie_ringbuf *)ctx;
	struct brcmf_pciedev_info *devinfo = ring->devinfo;
	struct brcmf_commonring *commonring = &ring->commonring;

	if (devinfo->state != BRCMFMAC_PCIE_STATE_UP)
		return -EIO;

	commonring->w_ptr = devinfo->read_ptr(devinfo, ring->w_idx_addr);

	brcmf_dbg(PCIE, "R w_ptr %d (%d), ring %d\n", commonring->w_ptr,
		  commonring->r_ptr, ring->id);

	return 0;
}


static void *
brcmf_pcie_init_dmabuffer_for_device(struct brcmf_pciedev_info *devinfo,
				     u32 size, u32 tcm_dma_phys_addr,
				     dma_addr_t *dma_handle)
{
	void *ring;
	u64 address;

	ring = dma_alloc_coherent(&devinfo->pdev->dev, size, dma_handle,
				  GFP_KERNEL);
	if (!ring)
		return NULL;

	address = (u64)*dma_handle;
	brcmf_pcie_write_tcm32(devinfo, tcm_dma_phys_addr,
			       address & 0xffffffff);
	brcmf_pcie_write_tcm32(devinfo, tcm_dma_phys_addr + 4, address >> 32);

	return (ring);
}


static struct brcmf_pcie_ringbuf *
brcmf_pcie_alloc_dma_and_ring(struct brcmf_pciedev_info *devinfo, u32 ring_id,
			      u32 tcm_ring_phys_addr)
{
	void *dma_buf;
	dma_addr_t dma_handle;
	struct brcmf_pcie_ringbuf *ring;
	u32 size;
	u32 addr;
	const u32 *ring_itemsize_array;

	if (devinfo->shared.version < BRCMF_PCIE_SHARED_VERSION_7)
		ring_itemsize_array = brcmf_ring_itemsize_pre_v7;
	else
		ring_itemsize_array = brcmf_ring_itemsize;

	size = brcmf_ring_max_item[ring_id] * ring_itemsize_array[ring_id];
	dma_buf = brcmf_pcie_init_dmabuffer_for_device(devinfo, size,
			tcm_ring_phys_addr + BRCMF_RING_MEM_BASE_ADDR_OFFSET,
			&dma_handle);
	if (!dma_buf)
		return NULL;

	addr = tcm_ring_phys_addr + BRCMF_RING_MAX_ITEM_OFFSET;
	brcmf_pcie_write_tcm16(devinfo, addr, brcmf_ring_max_item[ring_id]);
	addr = tcm_ring_phys_addr + BRCMF_RING_LEN_ITEMS_OFFSET;
	brcmf_pcie_write_tcm16(devinfo, addr, ring_itemsize_array[ring_id]);

	ring = kzalloc_obj(*ring);
	if (!ring) {
		dma_free_coherent(&devinfo->pdev->dev, size, dma_buf,
				  dma_handle);
		return NULL;
	}
	brcmf_commonring_config(&ring->commonring, brcmf_ring_max_item[ring_id],
				ring_itemsize_array[ring_id], dma_buf);
	ring->dma_handle = dma_handle;
	ring->devinfo = devinfo;
	brcmf_commonring_register_cb(&ring->commonring,
				     brcmf_pcie_ring_mb_ring_bell,
				     brcmf_pcie_ring_mb_update_rptr,
				     brcmf_pcie_ring_mb_update_wptr,
				     brcmf_pcie_ring_mb_write_rptr,
				     brcmf_pcie_ring_mb_write_wptr, ring);

	return (ring);
}


static void brcmf_pcie_release_ringbuffer(struct device *dev,
					  struct brcmf_pcie_ringbuf *ring)
{
	void *dma_buf;
	u32 size;

	if (!ring)
		return;

	dma_buf = ring->commonring.buf_addr;
	if (dma_buf) {
		size = ring->commonring.depth * ring->commonring.item_len;
		dma_free_coherent(dev, size, dma_buf, ring->dma_handle);
	}
	kfree(ring);
}


static void brcmf_pcie_release_ringbuffers(struct brcmf_pciedev_info *devinfo)
{
	u32 i;

	for (i = 0; i < BRCMF_NROF_COMMON_MSGRINGS; i++) {
		brcmf_pcie_release_ringbuffer(&devinfo->pdev->dev,
					      devinfo->shared.commonrings[i]);
		devinfo->shared.commonrings[i] = NULL;
	}
	kfree(devinfo->shared.flowrings);
	devinfo->shared.flowrings = NULL;
	if (devinfo->idxbuf) {
		dma_free_coherent(&devinfo->pdev->dev,
				  devinfo->idxbuf_sz,
				  devinfo->idxbuf,
				  devinfo->idxbuf_dmahandle);
		devinfo->idxbuf = NULL;
	}
}


static int brcmf_pcie_init_ringbuffers(struct brcmf_pciedev_info *devinfo)
{
	struct brcmf_bus *bus = dev_get_drvdata(&devinfo->pdev->dev);
	struct brcmf_pcie_ringbuf *ring;
	struct brcmf_pcie_ringbuf *rings;
	u32 d2h_w_idx_ptr;
	u32 d2h_r_idx_ptr;
	u32 h2d_w_idx_ptr;
	u32 h2d_r_idx_ptr;
	u32 ring_mem_ptr;
	u32 i;
	u64 address;
	u32 bufsz;
	u8 idx_offset;
	struct brcmf_pcie_dhi_ringinfo ringinfo;
	u16 max_flowrings;
	u16 max_submissionrings;
	u16 max_completionrings;

	brcmf_pcie_copy_mem(devinfo, devinfo->shared.ring_info_addr, &ringinfo,
			    sizeof(ringinfo), false);
	if (devinfo->shared.version >= 6) {
		max_submissionrings = le16_to_cpu(ringinfo.max_submissionrings);
		max_flowrings = le16_to_cpu(ringinfo.max_flowrings);
		max_completionrings = le16_to_cpu(ringinfo.max_completionrings);
	} else {
		max_submissionrings = le16_to_cpu(ringinfo.max_flowrings);
		max_flowrings = max_submissionrings -
				BRCMF_NROF_H2D_COMMON_MSGRINGS;
		max_completionrings = BRCMF_NROF_D2H_COMMON_MSGRINGS;
	}
	if (max_flowrings > 512) {
		brcmf_err(bus, "invalid max_flowrings(%d)\n", max_flowrings);
		return -EIO;
	}

	if (devinfo->dma_idx_sz != 0) {
		bufsz = (max_submissionrings + max_completionrings) *
			devinfo->dma_idx_sz * 2;
		devinfo->idxbuf = dma_alloc_coherent(&devinfo->pdev->dev, bufsz,
						     &devinfo->idxbuf_dmahandle,
						     GFP_KERNEL);
		if (!devinfo->idxbuf)
			devinfo->dma_idx_sz = 0;
	}

	if (devinfo->dma_idx_sz == 0) {
		d2h_w_idx_ptr = le32_to_cpu(ringinfo.d2h_w_idx_ptr);
		d2h_r_idx_ptr = le32_to_cpu(ringinfo.d2h_r_idx_ptr);
		h2d_w_idx_ptr = le32_to_cpu(ringinfo.h2d_w_idx_ptr);
		h2d_r_idx_ptr = le32_to_cpu(ringinfo.h2d_r_idx_ptr);
		idx_offset = sizeof(u32);
		devinfo->write_ptr = brcmf_pcie_write_tcm16;
		devinfo->read_ptr = brcmf_pcie_read_tcm16;
		brcmf_dbg(PCIE, "Using TCM indices\n");
	} else {
		memset(devinfo->idxbuf, 0, bufsz);
		devinfo->idxbuf_sz = bufsz;
		idx_offset = devinfo->dma_idx_sz;
		devinfo->write_ptr = brcmf_pcie_write_idx;
		devinfo->read_ptr = brcmf_pcie_read_idx;

		h2d_w_idx_ptr = 0;
		address = (u64)devinfo->idxbuf_dmahandle;
		ringinfo.h2d_w_idx_hostaddr.low_addr =
			cpu_to_le32(address & 0xffffffff);
		ringinfo.h2d_w_idx_hostaddr.high_addr =
			cpu_to_le32(address >> 32);

		h2d_r_idx_ptr = h2d_w_idx_ptr +
				max_submissionrings * idx_offset;
		address += max_submissionrings * idx_offset;
		ringinfo.h2d_r_idx_hostaddr.low_addr =
			cpu_to_le32(address & 0xffffffff);
		ringinfo.h2d_r_idx_hostaddr.high_addr =
			cpu_to_le32(address >> 32);

		d2h_w_idx_ptr = h2d_r_idx_ptr +
				max_submissionrings * idx_offset;
		address += max_submissionrings * idx_offset;
		ringinfo.d2h_w_idx_hostaddr.low_addr =
			cpu_to_le32(address & 0xffffffff);
		ringinfo.d2h_w_idx_hostaddr.high_addr =
			cpu_to_le32(address >> 32);

		d2h_r_idx_ptr = d2h_w_idx_ptr +
				max_completionrings * idx_offset;
		address += max_completionrings * idx_offset;
		ringinfo.d2h_r_idx_hostaddr.low_addr =
			cpu_to_le32(address & 0xffffffff);
		ringinfo.d2h_r_idx_hostaddr.high_addr =
			cpu_to_le32(address >> 32);

		brcmf_pcie_copy_mem(devinfo, devinfo->shared.ring_info_addr,
				    &ringinfo, sizeof(ringinfo), true);
		brcmf_dbg(PCIE, "Using host memory indices\n");
	}

	ring_mem_ptr = le32_to_cpu(ringinfo.ringmem);

	for (i = 0; i < BRCMF_NROF_H2D_COMMON_MSGRINGS; i++) {
		ring = brcmf_pcie_alloc_dma_and_ring(devinfo, i, ring_mem_ptr);
		if (!ring)
			goto fail;
		ring->w_idx_addr = h2d_w_idx_ptr;
		ring->r_idx_addr = h2d_r_idx_ptr;
		ring->id = i;
		devinfo->shared.commonrings[i] = ring;

		h2d_w_idx_ptr += idx_offset;
		h2d_r_idx_ptr += idx_offset;
		ring_mem_ptr += BRCMF_RING_MEM_SZ;
	}

	for (i = BRCMF_NROF_H2D_COMMON_MSGRINGS;
	     i < BRCMF_NROF_COMMON_MSGRINGS; i++) {
		ring = brcmf_pcie_alloc_dma_and_ring(devinfo, i, ring_mem_ptr);
		if (!ring)
			goto fail;
		ring->w_idx_addr = d2h_w_idx_ptr;
		ring->r_idx_addr = d2h_r_idx_ptr;
		ring->id = i;
		devinfo->shared.commonrings[i] = ring;

		d2h_w_idx_ptr += idx_offset;
		d2h_r_idx_ptr += idx_offset;
		ring_mem_ptr += BRCMF_RING_MEM_SZ;
	}

	devinfo->shared.max_flowrings = max_flowrings;
	devinfo->shared.max_submissionrings = max_submissionrings;
	devinfo->shared.max_completionrings = max_completionrings;
	rings = kzalloc_objs(*ring, max_flowrings);
	if (!rings)
		goto fail;

	brcmf_dbg(PCIE, "Nr of flowrings is %d\n", max_flowrings);

	for (i = 0; i < max_flowrings; i++) {
		ring = &rings[i];
		ring->devinfo = devinfo;
		ring->id = i + BRCMF_H2D_MSGRING_FLOWRING_IDSTART;
		brcmf_commonring_register_cb(&ring->commonring,
					     brcmf_pcie_ring_mb_ring_bell,
					     brcmf_pcie_ring_mb_update_rptr,
					     brcmf_pcie_ring_mb_update_wptr,
					     brcmf_pcie_ring_mb_write_rptr,
					     brcmf_pcie_ring_mb_write_wptr,
					     ring);
		ring->w_idx_addr = h2d_w_idx_ptr;
		ring->r_idx_addr = h2d_r_idx_ptr;
		h2d_w_idx_ptr += idx_offset;
		h2d_r_idx_ptr += idx_offset;
	}
	devinfo->shared.flowrings = rings;

	return 0;

fail:
	brcmf_err(bus, "Allocating ring buffers failed\n");
	brcmf_pcie_release_ringbuffers(devinfo);
	return -ENOMEM;
}


static void
brcmf_pcie_release_scratchbuffers(struct brcmf_pciedev_info *devinfo)
{
	if (devinfo->shared.scratch) {
		dma_free_coherent(&devinfo->pdev->dev,
				  BRCMF_DMA_D2H_SCRATCH_BUF_LEN,
				  devinfo->shared.scratch,
				  devinfo->shared.scratch_dmahandle);
		devinfo->shared.scratch = NULL;
	}
	if (devinfo->shared.ringupd) {
		dma_free_coherent(&devinfo->pdev->dev,
				  BRCMF_DMA_D2H_RINGUPD_BUF_LEN,
				  devinfo->shared.ringupd,
				  devinfo->shared.ringupd_dmahandle);
		devinfo->shared.ringupd = NULL;
	}
}

static int brcmf_pcie_init_scratchbuffers(struct brcmf_pciedev_info *devinfo)
{
	struct brcmf_bus *bus = dev_get_drvdata(&devinfo->pdev->dev);
	u64 address;
	u32 addr;

	devinfo->shared.scratch =
		dma_alloc_coherent(&devinfo->pdev->dev,
				   BRCMF_DMA_D2H_SCRATCH_BUF_LEN,
				   &devinfo->shared.scratch_dmahandle,
				   GFP_KERNEL);
	if (!devinfo->shared.scratch)
		goto fail;

	addr = devinfo->shared.tcm_base_address +
	       BRCMF_SHARED_DMA_SCRATCH_ADDR_OFFSET;
	address = (u64)devinfo->shared.scratch_dmahandle;
	brcmf_pcie_write_tcm32(devinfo, addr, address & 0xffffffff);
	brcmf_pcie_write_tcm32(devinfo, addr + 4, address >> 32);
	addr = devinfo->shared.tcm_base_address +
	       BRCMF_SHARED_DMA_SCRATCH_LEN_OFFSET;
	brcmf_pcie_write_tcm32(devinfo, addr, BRCMF_DMA_D2H_SCRATCH_BUF_LEN);

	devinfo->shared.ringupd =
		dma_alloc_coherent(&devinfo->pdev->dev,
				   BRCMF_DMA_D2H_RINGUPD_BUF_LEN,
				   &devinfo->shared.ringupd_dmahandle,
				   GFP_KERNEL);
	if (!devinfo->shared.ringupd)
		goto fail;

	addr = devinfo->shared.tcm_base_address +
	       BRCMF_SHARED_DMA_RINGUPD_ADDR_OFFSET;
	address = (u64)devinfo->shared.ringupd_dmahandle;
	brcmf_pcie_write_tcm32(devinfo, addr, address & 0xffffffff);
	brcmf_pcie_write_tcm32(devinfo, addr + 4, address >> 32);
	addr = devinfo->shared.tcm_base_address +
	       BRCMF_SHARED_DMA_RINGUPD_LEN_OFFSET;
	brcmf_pcie_write_tcm32(devinfo, addr, BRCMF_DMA_D2H_RINGUPD_BUF_LEN);
	return 0;

fail:
	brcmf_err(bus, "Allocating scratch buffers failed\n");
	brcmf_pcie_release_scratchbuffers(devinfo);
	return -ENOMEM;
}


static void brcmf_pcie_down(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *pcie_bus_dev = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = pcie_bus_dev->devinfo;

	if (devinfo->poll_active) {
		devinfo->poll_active = false;
		cancel_delayed_work_sync(&devinfo->poll_work);
	}

	brcmf_pcie_fwcon_timer(devinfo, false);
}

/* Fallback for platforms where no usable interrupt is wired: poll the D2H
 * completion rings so the message-buffer protocol still makes progress.
 * Only armed when MSI is unavailable (see brcmf_pcie_preinit); with MSI the
 * interrupt thread drains the rings and this worker must not run alongside
 * it, or the two contexts race on the ring read pointer.
 */
static void brcmf_pcie_poll_worker(struct work_struct *work)
{
	struct brcmf_pciedev_info *devinfo =
		container_of(to_delayed_work(work),
			     struct brcmf_pciedev_info, poll_work);

	if (!devinfo->poll_active || devinfo->state != BRCMFMAC_PCIE_STATE_UP)
		return;

	/* Serialize against the MSI isr thread (see rx_lock). Poll the H2D/D2H
	 * mailbox too: the firmware's deep-sleep DS_ENTER_REQ arrives via the fn0
	 * mailbox interrupt, which can be missed under the same edge-triggered-MSI
	 * hole as the ring doorbell. If it is missed the host never NAKs it, the
	 * device powers down mid-traffic, and all DMA (both D2H completion rings)
	 * freezes until it is forced awake -- the ~16s datapath stall. Draining the
	 * mailbox here guarantees the NAK goes out within 2ms and the device stays
	 * awake while the host is active. */
	mutex_lock(&devinfo->rx_lock);
	brcmf_pcie_poll_mb_data(devinfo);
	brcmf_proto_msgbuf_rx_trigger(&devinfo->pdev->dev);

	/* DBG: detect the silent D2H stall and dump both completion rings'
	 * dongle-side write index and host-side read index so we can tell a
	 * "firmware believes ring full (stale read idx)" wedge apart from a
	 * "firmware stopped submitting on an empty ring (resource starvation)"
	 * wedge. Only fires after we have recently seen the RX write index move
	 * (real traffic) so an idle link does not spam. */
	{
		static u32 dbg_last_rxw, dbg_stall, dbg_active;
		struct brcmf_pcie_ringbuf *rxr =
			devinfo->shared.commonrings[BRCMF_NROF_COMMON_MSGRINGS - 1];
		struct brcmf_pcie_ringbuf *txr =
			devinfo->shared.commonrings[BRCMF_NROF_COMMON_MSGRINGS - 2];
		/* commonrings[1] == H2D RXPOST submit (see brcmf_ring_max_item[]) */
		struct brcmf_pcie_ringbuf *rxp =
			devinfo->shared.commonrings[1];

		if (rxr && txr && rxp) {
			u32 rxw = devinfo->read_ptr(devinfo, rxr->w_idx_addr);

			if (rxw != dbg_last_rxw) {
				dbg_last_rxw = rxw;
				dbg_stall = 0;
				dbg_active = 400;	/* ~0.8s of "was active" */
			} else if (dbg_active) {
				dbg_stall++;
				dbg_active--;
				if (dbg_stall == 25 || dbg_stall == 500 ||
				    dbg_stall == 2000) {
					u32 rxr_r = devinfo->read_ptr(devinfo,
							rxr->r_idx_addr);
					u32 txw = devinfo->read_ptr(devinfo,
							txr->w_idx_addr);
					u32 txr_r = devinfo->read_ptr(devinfo,
							txr->r_idx_addr);
					/* RXPOST: host_w = buffers the host posted,
					 * fw_r = buffers the firmware consumed.
					 * avail = buffers currently handed to the
					 * dongle. host_w==fw_r => firmware starved;
					 * host_w>>fw_r => firmware stuck WITH buffers
					 * (reorder / RX-DMA park, not starvation). */
					u32 rxp_w = devinfo->read_ptr(devinfo,
							rxp->w_idx_addr);
					u32 rxp_r = devinfo->read_ptr(devinfo,
							rxp->r_idx_addr);

					brcmf_dbg(PCIE,
						  "DBG WEDGE stall=%u: RX fw_w=%u mem_r=%u | RXPOST host_w=%u fw_r=%u avail=%u | TX fw_w=%u mem_r=%u | dsreq=%u dsexit=%u d3ack=%u mbwait=%u\n",
						dbg_stall, rxw, rxr_r,
						rxp_w, rxp_r,
						(rxp_w - rxp_r) & 0xffff,
						txw, txr_r,
						brcmf_dbg_dsreq, brcmf_dbg_dsexit,
						brcmf_dbg_d3ack, brcmf_dbg_mbwait);
				}

				/* Fast recovery: re-arm the datapath while the
				 * firmware's RX write index is frozen, so RX
				 * resumes without the ~50-80s firmware reinit.
				 * Re-ring HOSTREADY + the RXPOST WR and RxCpl RD
				 * doorbells (current indices) once at the trigger,
				 * then every ~100ms while still stalled. */
				if (brcmf_rx_recover &&
				    (dbg_stall == brcmf_rx_recover ||
				     (dbg_stall > brcmf_rx_recover &&
				      dbg_stall % 50 == 0))) {
					u32 db;

					brcmf_pcie_hostready(devinfo);
					db = 0xFF000000 | ((u32)rxp->id << 16) |
					     (rxp->commonring.w_ptr & 0xffff);
					if (devinfo->shared.flags &
					    BRCMF_PCIE_SHARED_DAR)
						brcmf_pcie_write_pcie32(devinfo,
							BRCMF_PCIE_64_PCIE2REG_H2D_MAILBOX_0, db);
					else
						brcmf_pcie_write_pcie32(devinfo,
							BRCMF_PCIE_PCIE2REG_H2D_MAILBOX_0, db);
					db = 0xDD000000 | ((u32)rxr->id << 16) |
					     (rxr->commonring.r_ptr & 0xffff);
					if (devinfo->shared.flags &
					    BRCMF_PCIE_SHARED_DAR)
						brcmf_pcie_write_pcie32(devinfo,
							BRCMF_PCIE_64_PCIE2REG_H2D_MAILBOX_0, db);
					else
						brcmf_pcie_write_pcie32(devinfo,
							BRCMF_PCIE_PCIE2REG_H2D_MAILBOX_0, db);
					brcmf_dbg_recover++;
					if (dbg_stall == brcmf_rx_recover)
						dev_err(&devinfo->pdev->dev,
							"DBG RECOVER kick #%u at stall=%u\n",
							brcmf_dbg_recover, dbg_stall);
				}
			}
		}
	}
	mutex_unlock(&devinfo->rx_lock);

	schedule_delayed_work(&devinfo->poll_work, msecs_to_jiffies(2));
}

static int brcmf_pcie_preinit(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *buspub = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = buspub->devinfo;
	u32 val;

	brcmf_dbg(PCIE, "Enter\n");

	/* Hold every save/restore power domain up, the way the vendor driver
	 * does (si_srpwr_request with SRPWR_DMN_ALL). The firmware otherwise
	 * power-collapses the SAQM (D11 TX scheduler, domain 6) during a DVFS
	 * voltage transition; if txq_hw_fill touches the SAQM mid-collapse it
	 * dereferences NULL (dfar 0, r3 0) and traps -- which happens within
	 * seconds of any real TX (apk update, a download). The earlier
	 * DMN0/DMN1-only request left the MAC/SAQM domains free to collapse.
	 */
	brcmf_pcie_select_core(devinfo, BCMA_CORE_CHIPCOMMON);
	val = brcmf_pcie_read_reg32(devinfo, BRCMF_CHIPCREG_POWERCONTROL);
	brcmf_pcie_write_reg32(devinfo, BRCMF_CHIPCREG_POWERCONTROL,
			       val | BRCMF_SRPWR_REQON_ALL);
	dev_info(&devinfo->pdev->dev, "DBG SRPWR-all 0x1e8: 0x%08x -> 0x%08x\n",
		 val, brcmf_pcie_read_reg32(devinfo,
					    BRCMF_CHIPCREG_POWERCONTROL));
	brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);

	brcmf_pcie_intr_enable(devinfo);
	brcmf_pcie_hostready(devinfo);

	/* Run the completion-ring poll worker as a safety net alongside MSI.
	 * MSI is edge-triggered: under sustained high-throughput RX the BCM4390
	 * firmware can enqueue a D2H completion while the isr thread is mid-drain
	 * (or a doorbell lands in the brief intr-disabled window) without
	 * re-signaling, so that completion is never serviced and RX silently
	 * stalls -- 0 Mbps with no trap -- until the watchdog reset, which does
	 * not recover the datapath. Reproduced at ~480-595 Mbps within ~10-20s.
	 * A 2ms poll of the D2H rings catches any missed doorbell; rx_lock
	 * serializes it against the isr thread so the two never advance the same
	 * ring read pointer (the reason this used to be gated on !have_msi).
	 */
	if (!devinfo->poll_active) {
		devinfo->poll_active = true;
		INIT_DELAYED_WORK(&devinfo->poll_work, brcmf_pcie_poll_worker);
		schedule_delayed_work(&devinfo->poll_work, 0);
	}

	return 0;
}

static int brcmf_pcie_tx(struct device *dev, struct sk_buff *skb)
{
	return 0;
}


static int brcmf_pcie_tx_ctlpkt(struct device *dev, unsigned char *msg,
				uint len)
{
	return 0;
}


static int brcmf_pcie_rx_ctlpkt(struct device *dev, unsigned char *msg,
				uint len)
{
	return 0;
}


static void brcmf_pcie_wowl_config(struct device *dev, bool enabled)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *buspub = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = buspub->devinfo;

	brcmf_dbg(PCIE, "Configuring WOWL, enabled=%d\n", enabled);
	devinfo->wowl_enabled = enabled;
}


static size_t brcmf_pcie_get_ramsize(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *buspub = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = buspub->devinfo;

	return devinfo->ci->ramsize - devinfo->ci->srsize;
}


static int brcmf_pcie_get_memdump(struct device *dev, void *data, size_t len)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *buspub = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = buspub->devinfo;

	brcmf_dbg(PCIE, "dump at 0x%08X: len=%zu\n", devinfo->ci->rambase, len);
	brcmf_pcie_copy_dev_tomem(devinfo, devinfo->ci->rambase, data, len);
	return 0;
}

static int brcmf_pcie_get_blob(struct device *dev, const struct firmware **fw,
			       enum brcmf_blob_type type)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *buspub = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = buspub->devinfo;

	switch (type) {
	case BRCMF_BLOB_CLM:
		*fw = devinfo->clm_fw;
		devinfo->clm_fw = NULL;
		break;
	case BRCMF_BLOB_TXCAP:
		*fw = devinfo->txcap_fw;
		devinfo->txcap_fw = NULL;
		break;
	default:
		return -ENOENT;
	}

	if (!*fw)
		return -ENOENT;

	return 0;
}

static int brcmf_pcie_reset(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pciedev *buspub = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = buspub->devinfo;
	struct brcmf_fw_request *fwreq;
	int err;

	brcmf_pcie_intr_disable(devinfo);
	/* intr_disable stops new interrupts but not an in-flight threaded-IRQ RX
	 * handler; wait for it so brcmf_detach -> brcmf_net_detach can tear down
	 * per-interface state (e.g. gro_cells) without racing brcmf_netif_rx. */
	synchronize_irq(devinfo->pdev->irq);

	brcmf_pcie_bus_console_read(devinfo, true);

	brcmf_detach(dev);

	brcmf_pcie_release_irq(devinfo);
	brcmf_pcie_release_scratchbuffers(devinfo);
	brcmf_pcie_release_ringbuffers(devinfo);
	brcmf_pcie_reset_device(devinfo);

	fwreq = brcmf_pcie_prepare_fw_request(devinfo);
	if (!fwreq) {
		dev_err(dev, "Failed to prepare FW request\n");
		return -ENOMEM;
	}

	err = brcmf_fw_get_firmwares(dev, fwreq, brcmf_pcie_setup);
	if (err) {
		dev_err(dev, "Failed to prepare FW request\n");
		kfree(fwreq);
	}

	return err;
}

static const struct brcmf_bus_ops brcmf_pcie_bus_ops = {
	.preinit = brcmf_pcie_preinit,
	.txdata = brcmf_pcie_tx,
	.stop = brcmf_pcie_down,
	.txctl = brcmf_pcie_tx_ctlpkt,
	.rxctl = brcmf_pcie_rx_ctlpkt,
	.wowl_config = brcmf_pcie_wowl_config,
	.get_ramsize = brcmf_pcie_get_ramsize,
	.get_memdump = brcmf_pcie_get_memdump,
	.get_blob = brcmf_pcie_get_blob,
	.reset = brcmf_pcie_reset,
	.debugfs_create = brcmf_pcie_debugfs_create,
	.d2h_mb_rx = brcmf_pcie_d2h_mb_rx,
};


static void
brcmf_pcie_adjust_ramsize(struct brcmf_pciedev_info *devinfo, u8 *data,
			  u32 data_len)
{
	__le32 *field;
	u32 newsize;

	if (data_len < BRCMF_RAMSIZE_OFFSET + 8)
		return;

	field = (__le32 *)&data[BRCMF_RAMSIZE_OFFSET];
	if (le32_to_cpup(field) != BRCMF_RAMSIZE_MAGIC)
		return;
	field++;
	newsize = le32_to_cpup(field);

	brcmf_dbg(PCIE, "Found ramsize info in FW, adjusting to 0x%x\n",
		  newsize);
	devinfo->ci->ramsize = newsize;
}


/* HOSTCAP_AGGR: let the dongle pack many D2H completions per ring slot so it
 * recycles its lbuf/fragpool buffers fast enough to keep the shared packet pool
 * healthy under sustained RX -- the pool whose starvation trips the firmware's
 * txq_hw_fill assert with full A-MSDU enabled. 0=off, 1=probe/log the dongle's
 * advertised caps but do not enable, 2=enable TXCPL|RXCPL completion
 * aggregation. Kept behind a param so a warm reload can instantly fall back. */
static int brcmf_pcie_aggr_mode = 1;
module_param_named(aggr, brcmf_pcie_aggr_mode, int, 0644);
MODULE_PARM_DESC(aggr,
		 "BCM Wi-Fi aggregated D2H completions: 0=off, 1=probe-only, 2=enable TXCPL|RXCPL");

/* Extra host_cap / host_cap2 bits to OR in at firmware-up (sweep/bisect the
 * vendor capability handshake vs the amsdu txq_hw_fill trap). */
static int brcmf_pcie_host_cap_or;
module_param_named(host_cap_or, brcmf_pcie_host_cap_or, int, 0644);
MODULE_PARM_DESC(host_cap_or, "Extra bits OR'd into host_cap (hex via 0x..)");
static int brcmf_pcie_host_cap2_or;
module_param_named(host_cap2_or, brcmf_pcie_host_cap2_or, int, 0644);
MODULE_PARM_DESC(host_cap2_or, "Extra bits OR'd into host_cap2");

static int
brcmf_pcie_init_share_ram_info(struct brcmf_pciedev_info *devinfo,
			       u32 sharedram_addr)
{
	struct brcmf_bus *bus = dev_get_drvdata(&devinfo->pdev->dev);
	struct brcmf_pcie_shared_info *shared;
	u32 host_cap;
	u32 host_cap2;
	u32 addr;
	u32 i;

	shared = &devinfo->shared;
	shared->tcm_base_address = sharedram_addr;

	shared->flags = brcmf_pcie_read_tcm32(devinfo, sharedram_addr +
	                                      BRCMF_SHARED_FLAGS_OFFSET);

	shared->version = (u8)(shared->flags & BRCMF_PCIE_SHARED_VERSION_MASK);
	brcmf_dbg(PCIE, "PCIe protocol version %d\n", shared->version);
	if ((shared->version > BRCMF_PCIE_MAX_SHARED_VERSION) ||
	    (shared->version < BRCMF_PCIE_MIN_SHARED_VERSION)) {
		brcmf_err(bus, "Unsupported PCIE version %d\n",
			  shared->version);
		return -EINVAL;
	}

	/* check firmware support dma indicies */
	if (shared->flags & BRCMF_PCIE_SHARED_DMA_INDEX) {
		if (shared->flags & BRCMF_PCIE_SHARED_DMA_2B_IDX)
			devinfo->dma_idx_sz = sizeof(u16);
		else
			devinfo->dma_idx_sz = sizeof(u32);
	}

	addr = sharedram_addr + BRCMF_SHARED_MAX_RXBUFPOST_OFFSET;
	shared->max_rxbufpost = brcmf_pcie_read_tcm16(devinfo, addr);
	if (shared->max_rxbufpost == 0)
		shared->max_rxbufpost = BRCMF_DEF_MAX_RXBUFPOST;

	addr = sharedram_addr + BRCMF_SHARED_RX_DATAOFFSET_OFFSET;
	shared->rx_dataoffset = brcmf_pcie_read_tcm32(devinfo, addr);

	addr = sharedram_addr + BRCMF_SHARED_HTOD_MB_DATA_ADDR_OFFSET;
	shared->htod_mb_data_addr = brcmf_pcie_read_tcm32(devinfo, addr);

	addr = sharedram_addr + BRCMF_SHARED_DTOH_MB_DATA_ADDR_OFFSET;
	shared->dtoh_mb_data_addr = brcmf_pcie_read_tcm32(devinfo, addr);

	/* Some firmwares (e.g. the BCM4390) publish the shared-structure
	 * address before they have finished populating it, so the ring-info
	 * pointer can still be zero here. Poll until it points into device RAM
	 * rather than racing the dongle.
	 */
	addr = sharedram_addr + BRCMF_SHARED_RING_INFO_ADDR_OFFSET;
	for (i = 0; i < 100; i++) {
		shared->ring_info_addr = brcmf_pcie_read_tcm32(devinfo, addr);
		if (shared->ring_info_addr >= devinfo->ci->rambase &&
		    shared->ring_info_addr < devinfo->ci->rambase +
					     devinfo->ci->ramsize)
			break;
		usleep_range(1000, 2000);
	}

	brcmf_dbg(PCIE, "max rx buf post %d, rx dataoffset %d\n",
		  shared->max_rxbufpost, shared->rx_dataoffset);

	brcmf_pcie_bus_console_init(devinfo);
	brcmf_pcie_bus_console_read(devinfo, false);

	/* Features added in revision 6 follow */
	if (shared->version < 6)
		return 0;

	shared->flags2 = brcmf_pcie_read_tcm32(devinfo, sharedram_addr +
	                                       BRCMF_SHARED_FLAGS2_OFFSET);
	shared->flags3 = brcmf_pcie_read_tcm32(devinfo, sharedram_addr +
	                                       BRCMF_SHARED_FLAGS3_OFFSET);

	/* Check which mailbox mechanism to use */
	if (!(shared->flags & BRCMF_PCIE_SHARED_USE_MAILBOX))
		shared->mb_via_ctl = true;

	/* Update host support flags */
	host_cap = shared->version;
	host_cap2 = 0;

	if (shared->flags & BRCMF_PCIE_SHARED_HOSTRDY_DB1)
		host_cap |= BRCMF_HOSTCAP_H2D_ENABLE_HOSTRDY;

	if (shared->flags & BRCMF_PCIE_SHARED_DAR)
		host_cap |= BRCMF_HOSTCAP_H2D_DAR;

	/* Disable DS: this is not currently properly supported */
	host_cap |= BRCMF_HOSTCAP_DS_NO_OOB_DW;
	/* Advertise UR-no-trap so the firmware handles a transient buffer
	 * underrun gracefully instead of trapping (matches the vendor driver).
	 */
	host_cap |= BRCMF_HOSTCAP_UR_FW_NO_TRAP;

	/* Mainline already writes the extended txpost work-item layout
	 * (msgbuf_tx_msghdr carries the ext_flags/rate/ext_tags tail), but never
	 * told the firmware to interpret it as extended. When the firmware
	 * advertises extended txpost support, advertise it back so the SAQM
	 * txq_hw_fill path reads our items as extended -- host_cap3 stays 0 (no
	 * optional tags), matching the vendor's STA config.
	 */
	/* TEST: do NOT advertise HOSTCAP_TXPOST_EXT. This makes the SAQM
	 * txq_hw_fill path read our 64-byte work items with the BASIC layout
	 * (base fields only, tail ignored) instead of the extended layout whose
	 * ext_flags/rate/cso/aggr fields we leave zero. The item size stays 64,
	 * so the flowring stride is unchanged. Probing whether the extended
	 * descriptor build is the source of the deterministic first-MPDU
	 * consistency assert (txq_hw_fill+0x592).
	 */
	if (0 && (shared->flags2 & BRCMF_PCIE_SHARED2_TXPOST_EXT))
		host_cap |= BRCMF_HOSTCAP_TXPOST_EXT;

	/* Host SCB offload (HSCB): when the firmware advertises it, hand it a
	 * block of host DMA memory to hold station control blocks. This moves
	 * the SCB storage out of the dongle's on-chip RAM, leaving more of it
	 * for the firmware's packet (lbuf) pool -- the pool that otherwise
	 * drains under sustained TX and trips the txq_hw_fill assert. The
	 * vendor driver (dhd_alloc_host_scbs) does exactly this. The buffer is
	 * kept across a warm reset; only the address is re-published each setup.
	 */
	if (shared->flags2 & BRCMF_PCIE_SHARED2_HSCB) {
		u32 scb_size;

		scb_size = brcmf_pcie_read_tcm32(devinfo, sharedram_addr +
						 BRCMF_SHARED_HOST_SCB_SIZE_OFFSET);
		if (scb_size && devinfo->host_scb_buf &&
		    devinfo->host_scb_size < scb_size) {
			dma_free_coherent(&devinfo->pdev->dev,
					  devinfo->host_scb_size,
					  devinfo->host_scb_buf,
					  devinfo->host_scb_dmahandle);
			devinfo->host_scb_buf = NULL;
		}
		if (scb_size && !devinfo->host_scb_buf) {
			devinfo->host_scb_buf =
				dma_alloc_coherent(&devinfo->pdev->dev, scb_size,
						   &devinfo->host_scb_dmahandle,
						   GFP_KERNEL);
			if (devinfo->host_scb_buf)
				devinfo->host_scb_size = scb_size;
		}
		if (devinfo->host_scb_buf) {
			u64 addr = (u64)devinfo->host_scb_dmahandle;

			brcmf_pcie_write_tcm32(devinfo, sharedram_addr +
				BRCMF_SHARED_HOST_SCB_ADDR_OFFSET,
				(u32)(addr & 0xffffffff));
			brcmf_pcie_write_tcm32(devinfo, sharedram_addr +
				BRCMF_SHARED_HOST_SCB_ADDR_OFFSET + 4,
				(u32)(addr >> 32));
			host_cap |= BRCMF_HOSTCAP_HSCB;
		}
	}

	/* Sweep knobs: OR extra bits into host_cap/host_cap2 at load so the
	 * vendor's full capability handshake (VALID_PHASE, EXTENDED_TRAP_DATA,
	 * INBAND_DW, PTM, TRAP_ON_BAD_RECOVERY, ...) can be matched and bisected
	 * on-device without a rebuild, while chasing the amsdu txq_hw_fill trap. */
	host_cap |= (u32)brcmf_pcie_host_cap_or;
	host_cap2 |= (u32)brcmf_pcie_host_cap2_or;
	dev_info(&devinfo->pdev->dev,
		 "DBG host_cap=0x%08x host_cap2=0x%08x (or=0x%x/0x%x)\n",
		 host_cap, host_cap2, brcmf_pcie_host_cap_or,
		 brcmf_pcie_host_cap2_or);

	brcmf_pcie_write_tcm32(devinfo, sharedram_addr +
			       BRCMF_SHARED_HOST_CAP_OFFSET, host_cap);
	brcmf_pcie_write_tcm32(devinfo, sharedram_addr +
			       BRCMF_SHARED_HOST_CAP2_OFFSET, host_cap2);

	/* host_cap3 advertises which optional txpost extended tags the host
	 * supplies. Bit 3 (0x8) is Active Radiotap, NOT a generic "enable
	 * extended txpost" flag as previously assumed: setting it makes the
	 * firmware run the ART txpost path and expect a radiotap tag in every TX
	 * work item (which the host never writes -> txq_hw_fill NULL-derefs) and
	 * stream raw 802.11 frames up to a monitor interface we do not have. The
	 * vendor driver leaves host_cap3 at 0 for a normal STA (ART is a
	 * user-enabled sniffer feature, off by default). Advertise no extended
	 * tags.
	 */
	if (shared->version >= 8)
		brcmf_pcie_write_tcm32(devinfo, sharedram_addr +
				       BRCMF_SHARED_HOST_CAP3_OFFSET, 0);

	/* DBG: dump the negotiated shared-info / host_cap words so the version,
	 * host capabilities and extended-TX (host_cap3) handshake are visible.
	 */
	dev_info(&devinfo->pdev->dev,
		 "DBG shared: version=%u flags=0x%08x flags2=0x%08x host_cap=0x%08x host_cap3=0x%08x\n",
		 shared->version, shared->flags, shared->flags2, host_cap,
		 brcmf_pcie_read_tcm32(devinfo, sharedram_addr +
				       BRCMF_SHARED_HOST_CAP3_OFFSET));

	/* HOSTCAP_AGGR: negotiate aggregated D2H completions via pcie_aggr_sh_t.
	 * The dongle publishes the aggregation classes it supports in the flags
	 * byte (@132); the host writes back the subset it wants in the hostcap
	 * byte (@133). Packing many completions per ring slot lets the firmware
	 * recycle its lbufs far faster, keeping the shared packet pool healthy
	 * under sustained RX -- the pool whose starvation trips the txq_hw_fill
	 * assert with full A-MSDU. We request TXCPL|RXCPL (D2H completion
	 * aggregation); the vendor also aggregates RXPOST, which is a separate
	 * host-side change left for later. Only on ipc v9+.
	 */
	shared->aggr_enab = false;
	shared->aggr_txcpl_max = 0;
	shared->aggr_rxcpl_max = 0;
	if (brcmf_pcie_aggr_mode &&
	    shared->version >= BRCMF_PCIE_SHARED_VERSION_9) {
		u32 aggr0 = brcmf_pcie_read_tcm32(devinfo, sharedram_addr +
						  BRCMF_SHARED_AGGR_FLAGS_OFFSET);
		u32 aggr1 = brcmf_pcie_read_tcm32(devinfo, sharedram_addr +
						  BRCMF_SHARED_AGGR_MAX_OFFSET);
		u8 fw_flags = aggr0 & 0xff;
		u8 txcpl_max = aggr1 & 0xff;
		u8 rxcpl_max = (aggr1 >> 8) & 0xff;

		/* Gate on a sane offset: the dongle's advertised flags must be a
		 * nonzero subset of the four AGGR bits, and the reported per-item
		 * maxima must be within the head+ext capacity. Any violation
		 * means we are reading the wrong struct offset -- do not write. */
		if (fw_flags && !(fw_flags & ~BRCMF_PCIE_AGGR_ALL) &&
		    txcpl_max && txcpl_max <= BRCMF_PCIE_AGGR_TXCPL_MAX &&
		    rxcpl_max && rxcpl_max <= BRCMF_PCIE_AGGR_RXCPL_MAX) {
			u8 want = fw_flags &
				  (BRCMF_PCIE_AGGR_TXCPL | BRCMF_PCIE_AGGR_RXCPL);

			if (brcmf_pcie_aggr_mode >= 2 && want) {
				/* set only the hostcap byte (byte 1), preserving
				 * the dongle flags and the host-filled *_max
				 * bytes in the same word */
				aggr0 = (aggr0 & ~0x0000ff00u) |
					((u32)want << 8);
				brcmf_pcie_write_tcm32(devinfo, sharedram_addr +
					BRCMF_SHARED_AGGR_FLAGS_OFFSET, aggr0);
				shared->aggr_enab = true;
				shared->aggr_txcpl_max = txcpl_max;
				shared->aggr_rxcpl_max = rxcpl_max;
				dev_info(&devinfo->pdev->dev,
					 "aggr: enabled hostcap=0x%02x (txcpl_max=%u rxcpl_max=%u)\n",
					 want, txcpl_max, rxcpl_max);
			}
		} else {
			dev_info(&devinfo->pdev->dev,
				 "aggr: fw_flags 0x%02x / maxes %u,%u fail the offset sanity check -- not enabling\n",
				 fw_flags, txcpl_max, rxcpl_max);
		}
	}

	return 0;
}

struct brcmf_rtlv_footer {
	__le32 length;
	__le32 magic;
};

/** struct brcmf_fw_memmap_region - start/end of memory regions for chip
 */
struct brcmf_fw_memmap_region {
	u32 start;
	u32 end;
};

/** struct brcmf_fw_memmap
 *
 * @reset_vec - Reset vector - read only
 * @int_vec - copied from ram, jumps here on success
 * @rom - bootloader at rom start
 * @mmap - struct/memory map written by host
 * @vstatus - verification status
 * @fw - firmware
 * @sig - firwmare signature
 * @heap - region for heap allocations
 * @stack - region for stack allocations
 * @prng - PRNG data, may be 0 length
 * @nvram - NVRAM data
 */
struct brcmf_fw_memmap {
	struct brcmf_fw_memmap_region reset_vec;
	struct brcmf_fw_memmap_region int_vec;
	struct brcmf_fw_memmap_region rom;
	struct brcmf_fw_memmap_region mmap;
	struct brcmf_fw_memmap_region vstatus;
	struct brcmf_fw_memmap_region fw;
	struct brcmf_fw_memmap_region sig;
	struct brcmf_fw_memmap_region heap;
	struct brcmf_fw_memmap_region stack;
	struct brcmf_fw_memmap_region prng;
	struct brcmf_fw_memmap_region nvram;
};

#define BRCMF_BL_HEAP_START_GAP		0x1000
#define BRCMF_BL_HEAP_SIZE		0x10000
#define BRCMF_RANDOM_SEED_MAGIC		0xfeedc0de
#define BRCMF_RANDOM_SEED_LENGTH	0x100
#define BRCMF_FW_SIG_MAGIC		0xfeedfe51
#define BRCMF_NVRAM_SIG_MAGIC		0xfeedfe52
#define BRCMF_MEMMAP_MAGIC		0xfeedfe53
#define BRCMF_VSTATUS_MAGIC		0xfeedfe54
#define BRCMF_VSTATUS_SIZE		0x28
#define BRCMF_END_MAGIC			0xfeed0e2d

static int brcmf_alloc_rtlv(struct brcmf_pciedev_info *devinfo, u32 *address, u32 type, u32 length)
{
	struct brcmf_bus *bus = dev_get_drvdata(&devinfo->pdev->dev);
	u32 fw_top = devinfo->ci->rambase + devinfo->fw_size;
	u32 ram_start = ALIGN(fw_top + BRCMF_BL_HEAP_START_GAP, 4);
	u32 ram_end = ram_start + BRCMF_BL_HEAP_SIZE;
	u32 start_addr;
	struct brcmf_rtlv_footer footer = {
		.magic = type,
	};

	length = ALIGN(length, 4);
	start_addr = *address - length - sizeof(struct brcmf_rtlv_footer);

	if (length > 0xffff || start_addr > *address || start_addr < ram_end) {
		brcmf_err(bus, "failed to allocate 0x%x bytes for rTLV type 0x%x\n",
			  length, type);
		return -ENOMEM;
	}

	/* Random seed does not use the length check code */
	if (type == BRCMF_RANDOM_SEED_MAGIC)
		footer.length = length;
	else
		footer.length = length | ((length ^ 0xffff) << 16);

	brcmf_pcie_copy_mem(devinfo, *address - sizeof(struct brcmf_rtlv_footer),
			    &footer, sizeof(struct brcmf_rtlv_footer), true);

	*address = start_addr;

	return 0;
}

static noinline_for_stack int
brcmf_pcie_add_random_seed(struct brcmf_pciedev_info *devinfo, u32 *address)
{
	int err;
	u8 randbuf[BRCMF_RANDOM_SEED_LENGTH];

	err = brcmf_alloc_rtlv(devinfo, address,
			       BRCMF_RANDOM_SEED_MAGIC, BRCMF_RANDOM_SEED_LENGTH);
	if (err)
		return err;

	/* Some Apple chips/firmwares expect a buffer of random
	 * data to be present before NVRAM
	 */
	brcmf_dbg(PCIE, "Download random seed\n");

	get_random_bytes(randbuf, BRCMF_RANDOM_SEED_LENGTH);
	brcmf_pcie_copy_mem(devinfo, *address, randbuf, BRCMF_RANDOM_SEED_LENGTH,
			    true);

	return 0;
}

static int brcmf_pcie_add_signature(struct brcmf_pciedev_info *devinfo,
				    u32 *address, const struct firmware *fwsig)
{
	int err;
	struct brcmf_fw_memmap memmap;

	brcmf_dbg(PCIE, "Download firmware signature\n");

	memset(&memmap, 0, sizeof(memmap));

	memmap.sig.end = *address;
	err = brcmf_alloc_rtlv(devinfo, address, BRCMF_FW_SIG_MAGIC, fwsig->size);
	if (err)
		return err;
	memmap.sig.start = *address;

	memmap.vstatus.end = *address;
	err = brcmf_alloc_rtlv(devinfo, address, BRCMF_VSTATUS_MAGIC, BRCMF_VSTATUS_SIZE);
	if (err)
		return err;
	memmap.vstatus.start = *address;

	err = brcmf_alloc_rtlv(devinfo, address, BRCMF_MEMMAP_MAGIC, sizeof(memmap));
	if (err)
		return err;

	memmap.fw.start = devinfo->ci->rambase;
	memmap.fw.end = memmap.fw.start + devinfo->fw_size;
	memmap.heap.start = ALIGN(memmap.fw.end + BRCMF_BL_HEAP_START_GAP, 4);
	memmap.heap.end = memmap.heap.start + BRCMF_BL_HEAP_SIZE;

	if (memmap.heap.end > *address)
		return -ENOMEM;

	memcpy_toio(devinfo->tcm + memmap.sig.start, fwsig->data, fwsig->size);
	memset_io(devinfo->tcm + memmap.vstatus.start, 0, BRCMF_VSTATUS_SIZE);
	memcpy_toio(devinfo->tcm + *address, &memmap, sizeof(memmap));

	err = brcmf_alloc_rtlv(devinfo, address, BRCMF_END_MAGIC, 0);
	if (err)
		return err;

	devinfo->skip_reset_vector = true;

	return 0;
}

static int brcmf_pcie_populate_footers(struct brcmf_pciedev_info *devinfo,
				       u32 *address, const struct firmware *fwsig)
{
	int err;

	/* We only do this for Apple firmwares. If any other
	 * production firmwares are found to need this, the condition
	 * needs to be adjusted.
	 */
	if (!devinfo->fwseed)
		return 0;

	err = brcmf_pcie_add_random_seed(devinfo, address);
	if (err)
		return err;

	if (fwsig) {
		err = brcmf_pcie_add_signature(devinfo, address, fwsig);
		if (err)
			return err;
	}

	return 0;
}

static void brcmf_pcie_init_tcm_window(struct brcmf_pciedev_info *devinfo)
{
	u32 ramstart = devinfo->ci->rambase;
	u32 ramend = ramstart + devinfo->ci->ramsize - 1;
	u32 mask = devinfo->tcm_size - 1;

	/* If the device RAM spans more than one BAR1 window, the TCM accessors
	 * must slide the window to reach all of it.
	 */
	if ((ramstart & ~mask) != (ramend & ~mask)) {
		devinfo->tcm_bar_switch = true;
		devinfo->tcm_bar_win = 0;
		pci_write_config_dword(devinfo->pdev, BRCMF_PCIE_BAR1_WINDOW, 0);
		brcmf_dbg(PCIE, "BAR1 window sliding enabled: ram 0x%x-0x%x win 0x%x\n",
			  ramstart, ramend, devinfo->tcm_size);
	}
}

static int brcmf_pcie_download_fw_nvram(struct brcmf_pciedev_info *devinfo,
					const struct firmware *fw,
					const struct firmware *fwsig,
					void *nvram, u32 nvram_len)
{
	struct brcmf_bus *bus = dev_get_drvdata(&devinfo->pdev->dev);
	u32 sharedram_addr;
	u32 sharedram_addr_written;
	u32 loop_counter;
	int err;
	u32 address;
	u32 resetintr;
	u32 i, st;

	brcmf_dbg(PCIE, "Halt ARM.\n");
	err = brcmf_pcie_enter_download_state(devinfo);
	if (err)
		return err;

	brcmf_dbg(PCIE, "Download FW %s\n", devinfo->fw_name);
	brcmf_pcie_copy_mem(devinfo, devinfo->ci->rambase,
			    (void *)fw->data, fw->size, true);

	resetintr = get_unaligned_le32(fw->data);
	devinfo->fw_size = fw->size;
	release_firmware(fw);

	/* reset last 4 bytes of RAM address. to be used for shared
	 * area. This identifies when FW is running
	 */
	brcmf_pcie_write_ram32(devinfo, devinfo->ci->ramsize - 4, 0);

	address = devinfo->ci->rambase + devinfo->ci->ramsize;

	if (nvram) {
		brcmf_dbg(PCIE, "Download NVRAM %s\n", devinfo->nvram_name);
		address -= nvram_len;
		brcmf_pcie_copy_mem(devinfo, address, nvram, nvram_len, true);
		brcmf_fw_nvram_free(nvram);

		err = brcmf_pcie_populate_footers(devinfo, &address, fwsig);
		if (err)
			brcmf_err(bus, "failed to populate firmware footers err=%d\n", err);
	} else {
		brcmf_dbg(PCIE, "No matching NVRAM file found %s\n",
			  devinfo->nvram_name);
	}

	release_firmware(fwsig);

	/* Clear free TCM. This isn't really necessary, but it
	 * makes debugging memory dumps a lot easier since we
	 * don't get a bunch of junk filling up the free space.
	 * Skip it when the BAR1 window slides: the free region can span more
	 * than one window and a plain memset_io would run off the mapping.
	 */
	if (!devinfo->tcm_bar_switch)
		memset_io(devinfo->tcm + devinfo->ci->rambase + devinfo->fw_size,
			  0, address - devinfo->fw_size - devinfo->ci->rambase);

	sharedram_addr_written = brcmf_pcie_read_ram32(devinfo,
						       devinfo->ci->ramsize -
						       4);
	brcmf_dbg(PCIE, "Bring ARM in running state\n");
	err = brcmf_pcie_exit_download_state(devinfo, resetintr);
	if (err)
		return err;

	/* Newer firmwares publish the shared-structure address before they
	 * have finished writing the structure, and ring a doorbell once they
	 * are fully booted. Wait for that boot doorbell (the same signal the
	 * vendor driver waits on as a boot interrupt) so the shared structure
	 * is complete before it is read.
	 */
	if (devinfo->reginfo == &brcmf_reginfo_64) {
		brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);
		for (i = 0; i < BRCMF_PCIE_FW_UP_TIMEOUT / 20; i++) {
			st = brcmf_pcie_read_reg32(devinfo,
						   devinfo->reginfo->mailboxint);
			if (st) {
				brcmf_pcie_write_reg32(devinfo,
						devinfo->reginfo->mailboxint,
						st);
				brcmf_dbg(PCIE, "FW boot doorbell after %u ms\n",
					  i * 20);
				break;
			}
			msleep(20);
		}
	}

	brcmf_dbg(PCIE, "Wait for FW init\n");
	sharedram_addr = sharedram_addr_written;
	loop_counter = BRCMF_PCIE_FW_UP_TIMEOUT / 50;
	while ((sharedram_addr == sharedram_addr_written) && (loop_counter)) {
		msleep(50);
		sharedram_addr = brcmf_pcie_read_ram32(devinfo,
						       devinfo->ci->ramsize -
						       4);
		loop_counter--;
	}
	if (sharedram_addr == sharedram_addr_written) {
		brcmf_err(bus, "FW failed to initialize\n");
		return -ENODEV;
	}
	if (sharedram_addr < devinfo->ci->rambase ||
	    sharedram_addr >= devinfo->ci->rambase + devinfo->ci->ramsize) {
		brcmf_err(bus, "Invalid shared RAM address 0x%08x\n",
			  sharedram_addr);
		return -ENODEV;
	}
	brcmf_dbg(PCIE, "Shared RAM addr: 0x%08x\n", sharedram_addr);

	return (brcmf_pcie_init_share_ram_info(devinfo, sharedram_addr));
}


static int brcmf_pcie_get_resource(struct brcmf_pciedev_info *devinfo)
{
	struct pci_dev *pdev = devinfo->pdev;
	struct brcmf_bus *bus = dev_get_drvdata(&pdev->dev);
	int err;
	phys_addr_t  bar0_addr, bar1_addr;
	ulong bar1_size;

	err = pci_enable_device(pdev);
	if (err) {
		brcmf_err(bus, "pci_enable_device failed err=%d\n", err);
		return err;
	}

	pci_set_master(pdev);

	/* Perform a PCIe function level reset before any chip access, mirroring
	 * the vendor driver's flr_or_pwr_toggle() at attach. The dongle retains
	 * PCIe-function state (msgring producer/consumer indices, MSI generation
	 * state, mailbox interrupt masks) across an rmmod/modprobe or a warm
	 * reboot; downloading firmware into that dirty state makes the dongle
	 * fail to initialize ("FW failed to initialize") and can leave MSI
	 * delivery wedged so the data path silently falls back to polling. An
	 * FLR returns the function to a clean state, letting firmware re-download
	 * and MSI work again without a cold power cycle. Called *_locked because
	 * the PCI core already holds the device lock during ->probe.
	 */
	err = pci_reset_function_locked(pdev);
	if (err)
		brcmf_err(bus, "PCIe FLR failed (err=%d), continuing\n", err);

	/* Bar-0 mapped address */
	bar0_addr = pci_resource_start(pdev, 0);
	/* Bar-1 mapped address */
	bar1_addr = pci_resource_start(pdev, 2);
	/* read Bar-1 mapped memory range */
	bar1_size = pci_resource_len(pdev, 2);
	if ((bar1_size == 0) || (bar1_addr == 0)) {
		brcmf_err(bus, "BAR1 Not enabled, device size=%ld, addr=%#016llx\n",
			  bar1_size, (unsigned long long)bar1_addr);
		return -EINVAL;
	}

	devinfo->regs = ioremap(bar0_addr, BRCMF_PCIE_REG_MAP_SIZE);
	devinfo->tcm = ioremap(bar1_addr, bar1_size);
	devinfo->tcm_size = bar1_size;
	devinfo->tcm_bar_win = 0;
	devinfo->tcm_bar_switch = false;

	if (!devinfo->regs || !devinfo->tcm) {
		brcmf_err(bus, "ioremap() failed (%p,%p)\n", devinfo->regs,
			  devinfo->tcm);
		return -EINVAL;
	}
	brcmf_dbg(PCIE, "Phys addr : reg space = %p base addr %#016llx\n",
		  devinfo->regs, (unsigned long long)bar0_addr);
	brcmf_dbg(PCIE, "Phys addr : mem space = %p base addr %#016llx size 0x%x\n",
		  devinfo->tcm, (unsigned long long)bar1_addr,
		  (unsigned int)bar1_size);

	return 0;
}


static void brcmf_pcie_release_resource(struct brcmf_pciedev_info *devinfo)
{
	if (devinfo->tcm)
		iounmap(devinfo->tcm);
	if (devinfo->regs)
		iounmap(devinfo->regs);

	pci_disable_device(devinfo->pdev);
}


static u32 brcmf_pcie_buscore_prep_addr(const struct pci_dev *pdev, u32 addr)
{
	u32 ret_addr;

	ret_addr = addr & (BRCMF_PCIE_BAR0_REG_SIZE - 1);
	addr &= ~(BRCMF_PCIE_BAR0_REG_SIZE - 1);
	pci_write_config_dword(pdev, BRCMF_PCIE_BAR0_WINDOW, addr);

	return ret_addr;
}


static u32 brcmf_pcie_buscore_read32(void *ctx, u32 addr)
{
	struct brcmf_pciedev_info *devinfo = (struct brcmf_pciedev_info *)ctx;

	addr = brcmf_pcie_buscore_prep_addr(devinfo->pdev, addr);
	return brcmf_pcie_read_reg32(devinfo, addr);
}


static void brcmf_pcie_buscore_write32(void *ctx, u32 addr, u32 value)
{
	struct brcmf_pciedev_info *devinfo = (struct brcmf_pciedev_info *)ctx;

	addr = brcmf_pcie_buscore_prep_addr(devinfo->pdev, addr);
	brcmf_pcie_write_reg32(devinfo, addr, value);
}


static int brcmf_pcie_buscoreprep(void *ctx)
{
	return brcmf_pcie_get_resource(ctx);
}


static int brcmf_pcie_buscore_reset(void *ctx, struct brcmf_chip *chip)
{
	struct brcmf_pciedev_info *devinfo = (struct brcmf_pciedev_info *)ctx;
	struct brcmf_core *core;
	u32 val, reg;

	devinfo->ci = chip;
	brcmf_pcie_reset_device(devinfo);

	/* reginfo is not ready yet */
	core = brcmf_chip_get_core(chip, BCMA_CORE_PCIE2);
	if (core->rev >= 64)
		reg = BRCMF_PCIE_64_PCIE2REG_MAILBOXINT;
	else
		reg = BRCMF_PCIE_PCIE2REG_MAILBOXINT;

	val = brcmf_pcie_read_pcie32(devinfo, reg);
	if (val != 0xffffffff)
		brcmf_pcie_write_pcie32(devinfo, reg, val);

	return 0;
}


static void brcmf_pcie_buscore_activate(void *ctx, struct brcmf_chip *chip,
					u32 rstvec)
{
	struct brcmf_pciedev_info *devinfo = (struct brcmf_pciedev_info *)ctx;

	if (!devinfo->skip_reset_vector)
		brcmf_pcie_write_tcm32(devinfo, 0, rstvec);
}


static const struct brcmf_buscore_ops brcmf_pcie_buscore_ops = {
	.prepare = brcmf_pcie_buscoreprep,
	.reset = brcmf_pcie_buscore_reset,
	.activate = brcmf_pcie_buscore_activate,
	.read32 = brcmf_pcie_buscore_read32,
	.write32 = brcmf_pcie_buscore_write32,
};

#define BRCMF_OTP_SYS_VENDOR	0x15
#define BRCMF_OTP_BRCM_CIS	0x80

#define BRCMF_OTP_VENDOR_HDR	0x00000008

static int
brcmf_pcie_parse_otp_sys_vendor(struct brcmf_pciedev_info *devinfo,
				u8 *data, size_t size)
{
	int idx = 4;
	const char *chip_params;
	const char *board_params;
	const char *p;

	/* 4-byte header and two empty strings */
	if (size < 6)
		return -EINVAL;

	if (get_unaligned_le32(data) != BRCMF_OTP_VENDOR_HDR)
		return -EINVAL;

	chip_params = &data[idx];

	/* Skip first string, including terminator */
	idx += strnlen(chip_params, size - idx) + 1;
	if (idx >= size)
		return -EINVAL;

	board_params = &data[idx];

	/* Skip to terminator of second string */
	idx += strnlen(board_params, size - idx);
	if (idx >= size)
		return -EINVAL;

	/* At this point both strings are guaranteed NUL-terminated */
	brcmf_dbg(PCIE, "OTP: chip_params='%s' board_params='%s'\n",
		  chip_params, board_params);

	p = skip_spaces(board_params);
	while (*p) {
		char tag = *p++;
		const char *end;
		size_t len;

		if (*p++ != '=') /* implicit NUL check */
			return -EINVAL;

		/* *p might be NUL here, if so end == p and len == 0 */
		end = strchrnul(p, ' ');
		len = end - p;

		/* leave 1 byte for NUL in destination string */
		if (len > (BRCMF_OTP_MAX_PARAM_LEN - 1))
			return -EINVAL;

		/* Copy len characters plus a NUL terminator */
		switch (tag) {
		case 'M':
			strscpy(devinfo->otp.module, p, len + 1);
			break;
		case 'V':
			strscpy(devinfo->otp.vendor, p, len + 1);
			break;
		case 'm':
			strscpy(devinfo->otp.version, p, len + 1);
			break;
		}

		/* Skip to next arg, if any */
		p = skip_spaces(end);
	}

	brcmf_dbg(PCIE, "OTP: module=%s vendor=%s version=%s\n",
		  devinfo->otp.module, devinfo->otp.vendor,
		  devinfo->otp.version);

	if (!devinfo->otp.module[0] ||
	    !devinfo->otp.vendor[0] ||
	    !devinfo->otp.version[0])
		return -EINVAL;

	devinfo->otp.valid = true;
	return 0;
}

static int
brcmf_pcie_parse_otp(struct brcmf_pciedev_info *devinfo, u8 *otp, size_t size)
{
	int p = 0;
	int ret = -EINVAL;

	brcmf_dbg(PCIE, "parse_otp size=%zd\n", size);

	while (p < (size - 1)) {
		u8 type = otp[p];
		u8 length = otp[p + 1];

		if (type == 0)
			break;

		if ((p + 2 + length) > size)
			break;

		switch (type) {
		case BRCMF_OTP_SYS_VENDOR:
			brcmf_dbg(PCIE, "OTP @ 0x%x (%d): SYS_VENDOR\n",
				  p, length);
			ret = brcmf_pcie_parse_otp_sys_vendor(devinfo,
							      &otp[p + 2],
							      length);
			break;
		case BRCMF_OTP_BRCM_CIS:
			brcmf_dbg(PCIE, "OTP @ 0x%x (%d): BRCM_CIS\n",
				  p, length);
			break;
		default:
			brcmf_dbg(PCIE, "OTP @ 0x%x (%d): Unknown type 0x%x\n",
				  p, length, type);
			break;
		}

		p += 2 + length;
	}

	return ret;
}

static int brcmf_pcie_read_otp(struct brcmf_pciedev_info *devinfo)
{
	const struct pci_dev *pdev = devinfo->pdev;
	struct brcmf_bus *bus = dev_get_drvdata(&pdev->dev);
	u32 coreid, base, words, idx, sromctl;
	u16 *otp;
	struct brcmf_core *core;
	int ret;

	switch (devinfo->ci->chip) {
	case BRCM_CC_4355_CHIP_ID:
		coreid = BCMA_CORE_CHIPCOMMON;
		base = 0x8c0;
		words = 0xb2;
		break;
	case BRCM_CC_4364_CHIP_ID:
		coreid = BCMA_CORE_CHIPCOMMON;
		base = 0x8c0;
		words = 0x1a0;
		break;
	case BRCM_CC_4377_CHIP_ID:
	case BRCM_CC_4378_CHIP_ID:
		coreid = BCMA_CORE_GCI;
		base = 0x1120;
		words = 0x170;
		break;
	case BRCM_CC_4387_CHIP_ID:
		coreid = BCMA_CORE_GCI;
		base = 0x113c;
		words = 0x170;
		break;
	case BRCM_CC_4388_CHIP_ID:
		coreid = BCMA_CORE_GCI;
		base = 0x115c;
		words = 0x150;
		break;
	default:
		/* OTP not supported on this chip */
		return 0;
	}

	core = brcmf_chip_get_core(devinfo->ci, coreid);
	if (!core) {
		brcmf_err(bus, "No OTP core\n");
		return -ENODEV;
	}

	if (coreid == BCMA_CORE_CHIPCOMMON) {
		/* Chips with OTP accessed via ChipCommon need additional
		 * handling to access the OTP
		 */
		brcmf_pcie_select_core(devinfo, coreid);
		sromctl = READCC32(devinfo, sromcontrol);

		if (!(sromctl & BCMA_CC_SROM_CONTROL_OTP_PRESENT)) {
			/* Chip lacks OTP, try without it... */
			brcmf_err(bus,
				  "OTP unavailable, using default firmware\n");
			return 0;
		}

		/* Map OTP to shadow area */
		WRITECC32(devinfo, sromcontrol,
			  sromctl | BCMA_CC_SROM_CONTROL_OTPSEL);
	}

	otp = kzalloc_objs(u16, words);
	if (!otp)
		return -ENOMEM;

	/* Map bus window to SROM/OTP shadow area in core */
	base = brcmf_pcie_buscore_prep_addr(devinfo->pdev, base + core->base);

	brcmf_dbg(PCIE, "OTP data:\n");
	for (idx = 0; idx < words; idx++) {
		otp[idx] = brcmf_pcie_read_reg16(devinfo, base + 2 * idx);
		brcmf_dbg(PCIE, "[%8x] 0x%04x\n", base + 2 * idx, otp[idx]);
	}

	if (coreid == BCMA_CORE_CHIPCOMMON) {
		brcmf_pcie_select_core(devinfo, coreid);
		WRITECC32(devinfo, sromcontrol, sromctl);
	}

	ret = brcmf_pcie_parse_otp(devinfo, (u8 *)otp, 2 * words);
	kfree(otp);

	return ret;
}

static irqreturn_t brcmf_pcie_oob_isr(int irq, void *arg)
{
	/* Out-of-band device-to-host wake.  For now this only acknowledges the
	 * interrupt so it can be observed in /proc/interrupts; a later change
	 * will service the D2H completion rings from here and retire the poll
	 * worker.
	 */
	return IRQ_HANDLED;
}

/* The BCM4390 endpoint has no device tree node of its own, so its out-of-band
 * WL_HOST_WAKE / WL_DEV_WAKE GPIOs are described on the PCIe host-controller
 * node.  Reach that node through the host bridge.
 */
static struct device_node *
brcmf_pcie_host_ctrl_node(struct brcmf_pciedev_info *devinfo)
{
	struct pci_host_bridge *bridge = pci_find_host_bridge(devinfo->pdev->bus);

	if (bridge && bridge->dev.parent)
		return bridge->dev.parent->of_node;
	return NULL;
}

/* Register the out-of-band WL_HOST_WAKE interrupt.  The dongle raises this
 * line when it has device-to-host work, as it has no usable in-band D2H
 * doorbell.  The handler currently only acknowledges the interrupt; a later
 * change will service the completion rings from here and drop the poll worker.
 */
static void brcmf_pcie_setup_oob_wake(struct brcmf_pciedev_info *devinfo)
{
	struct pci_dev *pdev = devinfo->pdev;
	struct device_node *np = brcmf_pcie_host_ctrl_node(devinfo);
	struct gpio_desc *desc;
	int irq, err;

	devinfo->oob_irq = -1;
	devinfo->dev_wake_gpio = NULL;
	if (!np)
		return;

	/* WL_DEV_WAKE: assert it (drive high) so the dongle stays awake through
	 * this soft out-of-band request rather than by pinning its power domain
	 * with the ChipCommon SR power vote.  Leaving the domain for the firmware
	 * to manage lets its DVFS scale freely, avoiding the txq_hw_fill trap at
	 * the DVFS voltage transition.
	 */
	desc = devm_fwnode_gpiod_get(&pdev->dev, of_fwnode_handle(np),
				     "device-wake", GPIOD_OUT_HIGH, "wl_dev_wake");
	if (!IS_ERR(desc)) {
		devinfo->dev_wake_gpio = desc;
		dev_info(&pdev->dev, "WL_DEV_WAKE asserted (out-of-band)\n");
	} else {
		brcmf_dbg(PCIE, "no WL_DEV_WAKE gpio (%ld)\n", PTR_ERR(desc));
	}

	desc = devm_fwnode_gpiod_get(&pdev->dev, of_fwnode_handle(np),
				     "host-wake", GPIOD_IN, "wl_host_wake");
	if (IS_ERR(desc)) {
		brcmf_dbg(PCIE, "no WL_HOST_WAKE gpio (%ld)\n", PTR_ERR(desc));
		return;
	}

	irq = gpiod_to_irq(desc);
	if (irq < 0) {
		dev_warn(&pdev->dev, "WL_HOST_WAKE gpiod_to_irq failed: %d\n",
			 irq);
		return;
	}

	err = devm_request_irq(&pdev->dev, irq, brcmf_pcie_oob_isr,
			       IRQF_TRIGGER_RISING, "brcmf_wl_host_wake",
			       devinfo);
	if (err) {
		dev_warn(&pdev->dev, "WL_HOST_WAKE irq %d request failed: %d\n",
			 irq, err);
		return;
	}

	devinfo->oob_irq = irq;
	dev_info(&pdev->dev, "WL_HOST_WAKE out-of-band irq %d registered\n",
		 irq);
}

#define BRCMF_PCIE_FW_CODE	0
#define BRCMF_PCIE_FW_NVRAM	1
#define BRCMF_PCIE_FW_CLM	2
#define BRCMF_PCIE_FW_TXCAP	3
#define BRCMF_PCIE_FW_SIG	4

/* PCIe LTR latency is encoded as a scale (a ns multiplier) plus a 10-bit
 * value.  The firmware's bus:ltr_active_lat reports this encoded form; the
 * endpoint's L1SS Control-1 register carries the LTR_L1.2 threshold in the
 * same scale/value form at different bit positions.
 */
static const u32 brcmf_pcie_ltr_scale_ns[] = {
	1, 32, 1024, 32768, 1048576, 33554432,
};

#define BRCMF_LTR_LAT_VALUE_MASK	0x000003ff
#define BRCMF_LTR_LAT_VALUE_SHIFT	0
#define BRCMF_LTR_LAT_SCALE_MASK	0x00001c00
#define BRCMF_LTR_LAT_SCALE_SHIFT	10
#define BRCMF_LTR_THRESH_VALUE_MASK	0x03ff0000
#define BRCMF_LTR_THRESH_VALUE_SHIFT	16
#define BRCMF_LTR_THRESH_SCALE_MASK	0xe0000000
#define BRCMF_LTR_THRESH_SCALE_SHIFT	29

static u32 brcmf_pcie_ltr_decode_ns(u32 raw, u32 val_mask, u32 val_shift,
				    u32 scale_mask, u32 scale_shift)
{
	u32 scale = (raw & scale_mask) >> scale_shift;
	u32 value = (raw & val_mask) >> val_shift;

	if (scale >= ARRAY_SIZE(brcmf_pcie_ltr_scale_ns))
		return 0;
	return brcmf_pcie_ltr_scale_ns[scale] * value;
}

/* L1SS/LTR parameters for the BCM Wi-Fi link, ported from the vendor host
 * controller (pcie-exynos-rc.c, EP_BCM_WIFI branch of exynos_pcie_rc_set_l1ss).
 * The pre-computed field values match the vendor's #defines.
 */
#define BRCMF_L1SS_TPOWERON_200US	0x000000a1	/* Ctl2: T_POWER_ON 200us */
#define BRCMF_L1SS_LTR_L12_TH		0x40a00000	/* Ctl1: LTR_L1.2 thr 160us (scale 1024ns x 160) */
#define BRCMF_L1SS_CM_RESTORE_RC	0x00002000	/* Ctl1: CommonModeRestoreTime 32 (RC) */
#define BRCMF_L1SS_CM_RESTORE_EP	0x00000a00	/* Ctl1: CommonModeRestoreTime 10 (EP) */
#define BRCMF_LTR_LATENCY_3MS		0x10031003	/* LTR max snoop/no-snoop = 3ms */
#define BRCMF_PCIE_L1_SUBSTATES_OFF	0xb44		/* DWC RC L1.2 substate timer */
#define BRCMF_PCIE_L1_SUB_VAL		0x000000ea
/* Enable ASPM L1.1+L1.2 only, NOT the PCI-PM (D-state) L1 substates. If we also
 * enabled PCIPM L1.2, a firmware trap that drops the device into D3 would take
 * the link to D3cold and it could not be woken by a warm reload -- only a power
 * cycle. ASPM-only keeps the dongle in D0, so a trap stays reload-recoverable. */
#define BRCMF_L1SS_ASPM_ENABLE		(PCI_L1SS_CTL1_ASPM_L1_1 | PCI_L1SS_CTL1_ASPM_L1_2)

/* Wi-Fi PCIe L1 power-management mode (module param "l1ss"):
 *   0 = off (mainline baseline; the txq_hw_fill trap will occur under load)
 *   1 = LTR + L1.2-threshold config only, link stays in L0 (cannot wedge)
 *   2 = full L1SS + ASPM-L1 enable (the link actually enters L1.1/L1.2)
 * Start at 1: the dongle's LTR-triggered DVFS compares its active latency
 * against the L1.2 threshold, which mainline leaves at 0; just programming a
 * real threshold may stop the ramp without ever entering a low-power link
 * state (and thus without the L1.2-exit risk).  Escalate to 2 live via
 * /sys/module/brcmfmac/parameters/l1ss + a warm reload if 1 is insufficient.
 */
/* Default OFF. Enabling PCIe L1 substates (mode 2) let the dongle's LTR-gated
 * on-chip DVFS ramp under sustained 5/6 GHz load; the resulting clock
 * transitions destabilised the radio and tripped a firmware "PHY FATAL Error"
 * (Slice2, wl2) after ~40-100s, and the L1-entry/exit latency also collapsed
 * throughput (~9 MB/s vs ~76 MB/s with L1SS off). The stock build never enabled
 * L1SS. Keep it off for a stable, full-rate link; the param remains for power
 * experiments once the LTR/DVFS timing is understood. */
static int brcmf_pcie_l1ss_mode;
module_param_named(l1ss, brcmf_pcie_l1ss_mode, int, 0644);
MODULE_PARM_DESC(l1ss,
		 "BCM Wi-Fi PCIe L1 power mgmt: 0=off (default), 1=LTR/threshold config only, 2=full L1SS+ASPM-L1");

/* Clear any L1SS/ASPM-L1 the previous incarnation left on the root port.
 * ASPM L1 on the RC survives a module reload; if a mode-2 attempt wedged the
 * link, leaving it set makes the next probe fail (D3cold-can't-exit).  Run this
 * at probe entry so a warm reload always starts from a clean, L0 link. */
static void brcmf_pcie_reset_rc_l1ss(struct pci_dev *ep)
{
	struct pci_dev *rc = pci_upstream_bridge(ep);
	int rc_l1ss;
	u32 ctl1;

	if (!rc)
		return;
	pcie_capability_clear_word(rc, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_ASPMC);
	rc_l1ss = pci_find_ext_capability(rc, PCI_EXT_CAP_ID_L1SS);
	if (rc_l1ss) {
		pci_read_config_dword(rc, rc_l1ss + PCI_L1SS_CTL1, &ctl1);
		pci_write_config_dword(rc, rc_l1ss + PCI_L1SS_CTL1,
				       ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
	}
}

/* Tear down ASPM L1 / L1SS on BOTH ends while the endpoint is still up (D0,
 * accessible). Called from remove() before we release the device: if the ASPM
 * L1 that brcmf_pcie_enable_l1ss() turned on is left set, the now-driverless
 * endpoint enters L1SS and drops to D3cold, and a subsequent warm reload's
 * probe cannot wake it ("Unable to change power state from D3cold to D0").
 * Clearing the endpoint side here is the piece reset_rc_l1ss() (probe entry,
 * RC only) cannot do once the endpoint is already asleep. */
static void brcmf_pcie_disable_l1ss(struct pci_dev *ep)
{
	int l1ss;
	u32 ctl1;

	pcie_capability_clear_word(ep, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_ASPMC);
	l1ss = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_L1SS);
	if (l1ss) {
		pci_read_config_dword(ep, l1ss + PCI_L1SS_CTL1, &ctl1);
		pci_write_config_dword(ep, l1ss + PCI_L1SS_CTL1,
				       ctl1 & ~PCI_L1SS_CTL1_L1SS_MASK);
	}
	/* and the root port */
	brcmf_pcie_reset_rc_l1ss(ep);
}

/* Enable L1 PM substates / LTR / ASPM-L1 on the Wi-Fi link, once the firmware
 * is up.  On the vendor stack the Wi-Fi driver drives this at bus-up (calling
 * the host controller's exynos_pcie_rc_l1ss_ctrl) rather than the controller
 * itself, because this Synopsys PHY only leaves L1 reliably once the device is
 * running.  We replicate the vendor sequence here, programming both the
 * endpoint and its upstream root port through the generic PCI accessors, in two
 * gated stages so a failure can never wedge the link:
 *   Stage 1 (mode >= 1): LTR + L1.2 threshold + CLKREQ#/common-clock config,
 *     NO L1SS-enable bits and NO ASPM L1 -> the link stays in L0.
 *   Stage 2 (mode >= 2): only if the endpoint actually took the Stage-1 config
 *     (its firmware manages its own config space and may overwrite host writes),
 *     flip the L1SS-enable bits + ASPM L1 so the link enters L1.1/L1.2.
 * The key element for the txq_hw_fill trap is the LTR_L1.2 threshold: mainline
 * leaves it 0, so the firmware's reported LTR active latency is never below it,
 * the dongle never settles low, and its LTR-triggered DVFS ramp (every trap
 * logs dvfs 0->1, reason WL_DVFS_REASON_LTR_ACTIVE) corrupts the SAQM TX
 * descriptors under sustained throughput.
 */
static void brcmf_pcie_enable_l1ss(struct brcmf_pciedev_info *devinfo)
{
	struct brcmf_bus *bus = dev_get_drvdata(&devinfo->pdev->dev);
	struct pci_dev *ep = devinfo->pdev;
	struct pci_dev *rc = pci_upstream_bridge(ep);
	int ep_l1ss, ep_ltr, rc_l1ss;
	u32 rc_ctl1, ep_ctl1;
	u16 ep_lnkctl;

	if (brcmf_pcie_l1ss_mode == 0)
		return;
	if (!rc) {
		bphy_err(bus->drvr, "L1SS: no upstream root port\n");
		return;
	}

	ep_l1ss = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_L1SS);
	ep_ltr = pci_find_ext_capability(ep, PCI_EXT_CAP_ID_LTR);
	rc_l1ss = pci_find_ext_capability(rc, PCI_EXT_CAP_ID_L1SS);
	if (!ep_l1ss || !rc_l1ss) {
		bphy_err(bus->drvr, "L1SS: cap not found (ep=%d rc=%d)\n",
			 ep_l1ss, rc_l1ss);
		return;
	}

	/* --- Stage 1: config only, NO enable bits, NO ASPM L1 (link stays L0) --- */

	/* root complex */
	pci_write_config_dword(rc, BRCMF_PCIE_L1_SUBSTATES_OFF,
			       BRCMF_PCIE_L1_SUB_VAL);
	pci_write_config_dword(rc, rc_l1ss + PCI_L1SS_CTL2,
			       BRCMF_L1SS_TPOWERON_200US);
	pcie_capability_set_word(rc, PCI_EXP_DEVCTL2, PCI_EXP_DEVCTL2_LTR_EN);
	pci_read_config_dword(rc, rc_l1ss + PCI_L1SS_CTL1, &rc_ctl1);
	rc_ctl1 &= ~(PCI_L1SS_CTL1_LTR_L12_TH_VALUE | PCI_L1SS_CTL1_LTR_L12_TH_SCALE |
		     PCI_L1SS_CTL1_CM_RESTORE_TIME | PCI_L1SS_CTL1_L1SS_MASK);
	rc_ctl1 |= BRCMF_L1SS_LTR_L12_TH | BRCMF_L1SS_CM_RESTORE_RC;
	pci_write_config_dword(rc, rc_l1ss + PCI_L1SS_CTL1, rc_ctl1);
	pcie_capability_set_word(rc, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_CCC);

	/* endpoint */
	pci_write_config_dword(ep, ep_l1ss + PCI_L1SS_CTL2,
			       BRCMF_L1SS_TPOWERON_200US);
	if (ep_ltr)
		pci_write_config_dword(ep, ep_ltr + PCI_LTR_MAX_SNOOP_LAT,
				       BRCMF_LTR_LATENCY_3MS);
	pcie_capability_set_word(ep, PCI_EXP_DEVCTL2, PCI_EXP_DEVCTL2_LTR_EN);
	pci_read_config_dword(ep, ep_l1ss + PCI_L1SS_CTL1, &ep_ctl1);
	ep_ctl1 &= ~(PCI_L1SS_CTL1_LTR_L12_TH_VALUE | PCI_L1SS_CTL1_LTR_L12_TH_SCALE |
		     PCI_L1SS_CTL1_CM_RESTORE_TIME | PCI_L1SS_CTL1_L1SS_MASK);
	ep_ctl1 |= BRCMF_L1SS_LTR_L12_TH | BRCMF_L1SS_CM_RESTORE_EP;
	pci_write_config_dword(ep, ep_l1ss + PCI_L1SS_CTL1, ep_ctl1);
	pcie_capability_set_word(ep, PCI_EXP_LNKCTL,
				 PCI_EXP_LNKCTL_CLKREQ_EN | PCI_EXP_LNKCTL_CCC);

	/* Verify the endpoint took the config (its fw owns its config space). */
	pci_read_config_dword(ep, ep_l1ss + PCI_L1SS_CTL1, &ep_ctl1);
	pcie_capability_read_word(ep, PCI_EXP_LNKCTL, &ep_lnkctl);
	bphy_err(bus->drvr,
		 "L1SS(mode %d): EP CTL1=0x%08x LNKCTL=0x%04x thr=%u ns; RC thr set\n",
		 brcmf_pcie_l1ss_mode, ep_ctl1, ep_lnkctl,
		 brcmf_pcie_ltr_decode_ns(ep_ctl1, BRCMF_LTR_THRESH_VALUE_MASK,
					  BRCMF_LTR_THRESH_VALUE_SHIFT,
					  BRCMF_LTR_THRESH_SCALE_MASK,
					  BRCMF_LTR_THRESH_SCALE_SHIFT));

	if (brcmf_pcie_l1ss_mode < 2)
		return;

	/* --- Stage 2: enable real L1 entry, but only if the endpoint kept the
	 * Stage-1 config (threshold + CLKREQ#). Without CLKREQ# on the endpoint,
	 * entering L1.2 would wedge the link on exit. --- */
	if (!(ep_ctl1 & (PCI_L1SS_CTL1_LTR_L12_TH_VALUE | PCI_L1SS_CTL1_LTR_L12_TH_SCALE)) ||
	    !(ep_lnkctl & PCI_EXP_LNKCTL_CLKREQ_EN)) {
		bphy_err(bus->drvr,
			 "L1SS: endpoint config did not stick - NOT enabling L1 entry (link stays L0)\n");
		return;
	}

	pci_read_config_dword(rc, rc_l1ss + PCI_L1SS_CTL1, &rc_ctl1);
	pci_write_config_dword(rc, rc_l1ss + PCI_L1SS_CTL1,
			       rc_ctl1 | BRCMF_L1SS_ASPM_ENABLE);
	pci_write_config_dword(ep, ep_l1ss + PCI_L1SS_CTL1,
			       ep_ctl1 | BRCMF_L1SS_ASPM_ENABLE);
	pcie_capability_clear_and_set_word(rc, PCI_EXP_LNKCTL,
					   PCI_EXP_LNKCTL_ASPMC,
					   PCI_EXP_LNKCTL_ASPM_L1);
	pcie_capability_clear_and_set_word(ep, PCI_EXP_LNKCTL,
					   PCI_EXP_LNKCTL_ASPMC,
					   PCI_EXP_LNKCTL_ASPM_L1);
	bphy_err(bus->drvr, "L1SS: full L1SS + ASPM-L1 enabled\n");
}

static void brcmf_pcie_setup(struct device *dev, int ret,
			     struct brcmf_fw_request *fwreq)
{
	const struct firmware *fw, *fwsig;
	void *nvram;
	struct brcmf_bus *bus;
	struct brcmf_pciedev *pcie_bus_dev;
	struct brcmf_pciedev_info *devinfo;
	struct brcmf_commonring **flowrings;
	u32 i, nvram_len;

	bus = dev_get_drvdata(dev);
	pcie_bus_dev = bus->bus_priv.pcie;
	devinfo = pcie_bus_dev->devinfo;

	/* check firmware loading result */
	if (ret)
		goto fail;

	brcmf_pcie_attach(devinfo);

	fw = fwreq->items[BRCMF_PCIE_FW_CODE].binary;
	fwsig = fwreq->items[BRCMF_PCIE_FW_SIG].binary;
	nvram = fwreq->items[BRCMF_PCIE_FW_NVRAM].nv_data.data;
	nvram_len = fwreq->items[BRCMF_PCIE_FW_NVRAM].nv_data.len;
	devinfo->clm_fw = fwreq->items[BRCMF_PCIE_FW_CLM].binary;
	devinfo->txcap_fw = fwreq->items[BRCMF_PCIE_FW_TXCAP].binary;
	kfree(fwreq);

	ret = brcmf_chip_get_raminfo(devinfo->ci);
	if (ret) {
		brcmf_err(bus, "Failed to get RAM info\n");
		release_firmware(fw);
		release_firmware(fwsig);
		brcmf_fw_nvram_free(nvram);
		goto fail;
	}

	/* Some of the firmwares have the size of the memory of the device
	 * defined inside the firmware. This is because part of the memory in
	 * the device is shared and the devision is determined by FW. Parse
	 * the firmware and adjust the chip memory size now.
	 */
	brcmf_pcie_adjust_ramsize(devinfo, (u8 *)fw->data, fw->size);

	/* Newer firmwares will signal firmware boot via MSI, so make sure we
	 * initialize that upfront.
	 */
	brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);
	ret = brcmf_pcie_request_irq(devinfo);
	if (ret)
		goto fail;

	/* Enable BAR1 window sliding once RAM base/size are known. */
	brcmf_pcie_init_tcm_window(devinfo);

	ret = brcmf_pcie_download_fw_nvram(devinfo, fw, fwsig, nvram, nvram_len);
	if (ret)
		goto fail;

	devinfo->state = BRCMFMAC_PCIE_STATE_UP;

	ret = brcmf_pcie_init_ringbuffers(devinfo);
	if (ret)
		goto fail;

	ret = brcmf_pcie_init_scratchbuffers(devinfo);
	if (ret)
		goto fail;

	brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);

	brcmf_pcie_setup_oob_wake(devinfo);

	/* hook the commonrings in the bus structure. */
	for (i = 0; i < BRCMF_NROF_COMMON_MSGRINGS; i++)
		bus->msgbuf->commonrings[i] =
				&devinfo->shared.commonrings[i]->commonring;

	flowrings = kzalloc_objs(*flowrings, devinfo->shared.max_flowrings);
	if (!flowrings)
		goto fail;

	for (i = 0; i < devinfo->shared.max_flowrings; i++)
		flowrings[i] = &devinfo->shared.flowrings[i].commonring;
	bus->msgbuf->flowrings = flowrings;

	bus->msgbuf->rx_dataoffset = devinfo->shared.rx_dataoffset;
	bus->msgbuf->max_rxbufpost = devinfo->shared.max_rxbufpost;
	bus->msgbuf->max_flowrings = devinfo->shared.max_flowrings;
	bus->msgbuf->aggr_enab = devinfo->shared.aggr_enab;
	bus->msgbuf->aggr_txcpl_max = devinfo->shared.aggr_txcpl_max;
	bus->msgbuf->aggr_rxcpl_max = devinfo->shared.aggr_rxcpl_max;

	init_waitqueue_head(&devinfo->mbdata_resp_wait);

	ret = brcmf_attach(&devinfo->pdev->dev);
	if (ret)
		goto fail;

	/* Firmware is up: program the Wi-Fi link's L1 power management (LTR +
	 * L1.2 threshold, and optionally L1SS/ASPM-L1 entry). Gated + staged so
	 * it cannot wedge the link -- see brcmf_pcie_enable_l1ss(). */
	brcmf_pcie_enable_l1ss(devinfo);

	brcmf_pcie_bus_console_read(devinfo, false);

	brcmf_pcie_fwcon_timer(devinfo, true);

	return;

fail:
	if (devinfo->poll_active) {
		devinfo->poll_active = false;
		cancel_delayed_work_sync(&devinfo->poll_work);
	}
	brcmf_err(bus, "Dongle setup failed\n");
	brcmf_pcie_bus_console_read(devinfo, true);
	brcmf_fw_crashed(dev);
	device_release_driver(dev);
}

static struct brcmf_fw_request *
brcmf_pcie_prepare_fw_request(struct brcmf_pciedev_info *devinfo)
{
	struct brcmf_fw_request *fwreq;
	struct brcmf_fw_name fwnames[] = {
		{ ".bin", devinfo->fw_name },
		{ ".txt", devinfo->nvram_name },
		{ ".clm_blob", devinfo->clm_name },
		{ ".txcap_blob", devinfo->txcap_name },
		{ ".sig", devinfo->sig_name },
	};

	fwreq = brcmf_fw_alloc_request(devinfo->ci->chip, devinfo->ci->chiprev,
				       brcmf_pcie_fwnames,
				       ARRAY_SIZE(brcmf_pcie_fwnames),
				       fwnames, ARRAY_SIZE(fwnames));
	if (!fwreq)
		return NULL;

	fwreq->items[BRCMF_PCIE_FW_CODE].type = BRCMF_FW_TYPE_BINARY;
	fwreq->items[BRCMF_PCIE_FW_SIG].type = BRCMF_FW_TYPE_BINARY;
	fwreq->items[BRCMF_PCIE_FW_SIG].flags = BRCMF_FW_REQF_OPTIONAL;
	fwreq->items[BRCMF_PCIE_FW_NVRAM].type = BRCMF_FW_TYPE_NVRAM;
	fwreq->items[BRCMF_PCIE_FW_NVRAM].flags = BRCMF_FW_REQF_OPTIONAL;
	fwreq->items[BRCMF_PCIE_FW_CLM].type = BRCMF_FW_TYPE_BINARY;
	fwreq->items[BRCMF_PCIE_FW_CLM].flags = BRCMF_FW_REQF_OPTIONAL;
	fwreq->items[BRCMF_PCIE_FW_TXCAP].type = BRCMF_FW_TYPE_BINARY;
	fwreq->items[BRCMF_PCIE_FW_TXCAP].flags = BRCMF_FW_REQF_OPTIONAL;
	/* NVRAM reserves PCI domain 0 for Broadcom's SDK faked bus */
	fwreq->domain_nr = pci_domain_nr(devinfo->pdev->bus) + 1;
	fwreq->bus_nr = devinfo->pdev->bus->number;

	/* Apple platforms with fancy firmware/NVRAM selection */
	if (devinfo->settings->board_type &&
	    devinfo->settings->antenna_sku &&
	    devinfo->otp.valid) {
		const struct brcmf_otp_params *otp = &devinfo->otp;
		struct device *dev = &devinfo->pdev->dev;
		const char **bt = fwreq->board_types;

		brcmf_dbg(PCIE, "Apple board: %s\n",
			  devinfo->settings->board_type);

		/* Example: apple,shikoku-RASP-m-6.11-X3 */
		bt[0] = devm_kasprintf(dev, GFP_KERNEL, "%s-%s-%s-%s-%s",
				       devinfo->settings->board_type,
				       otp->module, otp->vendor, otp->version,
				       devinfo->settings->antenna_sku);
		bt[1] = devm_kasprintf(dev, GFP_KERNEL, "%s-%s-%s-%s",
				       devinfo->settings->board_type,
				       otp->module, otp->vendor, otp->version);
		bt[2] = devm_kasprintf(dev, GFP_KERNEL, "%s-%s-%s",
				       devinfo->settings->board_type,
				       otp->module, otp->vendor);
		bt[3] = devm_kasprintf(dev, GFP_KERNEL, "%s-%s",
				       devinfo->settings->board_type,
				       otp->module);
		bt[4] = devm_kasprintf(dev, GFP_KERNEL, "%s-%s",
				       devinfo->settings->board_type,
				       devinfo->settings->antenna_sku);
		bt[5] = devinfo->settings->board_type;

		if (!bt[0] || !bt[1] || !bt[2] || !bt[3] || !bt[4]) {
			kfree(fwreq);
			return NULL;
		}
	} else {
		brcmf_dbg(PCIE, "Board: %s\n", devinfo->settings->board_type);
		fwreq->board_types[0] = devinfo->settings->board_type;
	}

	return fwreq;
}

#ifdef DEBUG
static void
brcmf_pcie_fwcon_timer(struct brcmf_pciedev_info *devinfo, bool active)
{
	if (!active) {
		if (devinfo->console_active) {
			timer_delete_sync(&devinfo->timer);
			devinfo->console_active = false;
		}
		return;
	}

	/* don't start the timer */
	if (devinfo->state != BRCMFMAC_PCIE_STATE_UP ||
	    !devinfo->console_interval || !BRCMF_FWCON_ON())
		return;

	if (!devinfo->console_active) {
		devinfo->timer.expires = jiffies + devinfo->console_interval;
		add_timer(&devinfo->timer);
		devinfo->console_active = true;
	} else {
		/* Reschedule the timer */
		mod_timer(&devinfo->timer, jiffies + devinfo->console_interval);
	}
}

static void
brcmf_pcie_fwcon(struct timer_list *t)
{
	struct brcmf_pciedev_info *devinfo = timer_container_of(devinfo, t,
								timer);

	if (!devinfo->console_active)
		return;

	brcmf_pcie_bus_console_read(devinfo, false);

	/* Reschedule the timer if console interval is not zero */
	mod_timer(&devinfo->timer, jiffies + devinfo->console_interval);
}

static int brcmf_pcie_console_interval_get(void *data, u64 *val)
{
	struct brcmf_pciedev_info *devinfo = data;

	*val = devinfo->console_interval;

	return 0;
}

static int brcmf_pcie_console_interval_set(void *data, u64 val)
{
	struct brcmf_pciedev_info *devinfo = data;

	if (val > MAX_CONSOLE_INTERVAL)
		return -EINVAL;

	devinfo->console_interval = val;

	if (!val && devinfo->console_active)
		brcmf_pcie_fwcon_timer(devinfo, false);
	else if (val)
		brcmf_pcie_fwcon_timer(devinfo, true);

	return 0;
}

DEFINE_SIMPLE_ATTRIBUTE(brcmf_pcie_console_interval_fops,
			brcmf_pcie_console_interval_get,
			brcmf_pcie_console_interval_set,
			"%llu\n");

/* The window below rambase is the dongle's mask ROM. Read it a chunk at a
 * time with *ppos as the backplane address so the whole region streams out
 * under dd/cat. Read-only on purpose: writing the backplane out from under
 * running firmware would be a good way to lose the device.
 */
#define BRCMF_ROMDUMP_CHUNK	(64 * 1024)

static ssize_t brcmf_pcie_romdump_read(struct file *f, char __user *buf,
				       size_t count, loff_t *ppos)
{
	struct brcmf_pciedev_info *devinfo = f->private_data;
	u32 romend;
	void *tmp;
	int err;

	if (!devinfo || !devinfo->ci)
		return -ENODEV;

	romend = devinfo->ci->rambase;
	if (!romend || *ppos < 0 || *ppos >= romend)
		return 0;

	if (count > romend - (u32)*ppos)
		count = romend - (u32)*ppos;
	if (count > BRCMF_ROMDUMP_CHUNK)
		count = BRCMF_ROMDUMP_CHUNK;

	tmp = vzalloc(count);
	if (!tmp)
		return -ENOMEM;

	brcmf_pcie_copy_dev_tomem(devinfo, (u32)*ppos, tmp, count);
	err = copy_to_user(buf, tmp, count);
	vfree(tmp);
	if (err)
		return -EFAULT;

	*ppos += count;
	return count;
}

static const struct file_operations brcmf_pcie_romdump_fops = {
	.owner		= THIS_MODULE,
	.open		= simple_open,
	.read		= brcmf_pcie_romdump_read,
	.llseek		= default_llseek,
};

static void brcmf_pcie_debugfs_create(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pub *drvr = bus_if->drvr;
	struct brcmf_pciedev *pcie_bus_dev = bus_if->bus_priv.pcie;
	struct brcmf_pciedev_info *devinfo = pcie_bus_dev->devinfo;
	struct dentry *dentry = brcmf_debugfs_get_devdir(drvr);

	if (IS_ERR_OR_NULL(dentry))
		return;

	devinfo->console_interval = BRCMF_CONSOLE;

	debugfs_create_file("console_interval", 0644, dentry, devinfo,
			    &brcmf_pcie_console_interval_fops);

	debugfs_create_file("romdump", 0400, dentry, devinfo,
			    &brcmf_pcie_romdump_fops);
}

#else
void brcmf_pcie_fwcon_timer(struct brcmf_pciedev_info *devinfo, bool active)
{
}

static void brcmf_pcie_debugfs_create(struct device *dev)
{
}
#endif

struct brcmf_pcie_drvdata {
	enum brcmf_fwvendor vendor;
	bool fw_seed;
};

enum {
	BRCMF_DRVDATA_CYW,
	BRCMF_DRVDATA_BCA,
	BRCMF_DRVDATA_WCC,
	BRCMF_DRVDATA_WCC_SEED,
};

static const struct brcmf_pcie_drvdata drvdata[] = {
	[BRCMF_DRVDATA_CYW] = {
		.vendor = BRCMF_FWVENDOR_CYW,
		.fw_seed = false,
	},
	[BRCMF_DRVDATA_BCA] = {
		.vendor = BRCMF_FWVENDOR_BCA,
		.fw_seed = false,
	},
	[BRCMF_DRVDATA_WCC] = {
		.vendor = BRCMF_FWVENDOR_WCC,
		.fw_seed = false,
	},
	[BRCMF_DRVDATA_WCC_SEED] = {
		.vendor = BRCMF_FWVENDOR_WCC,
		.fw_seed = true,
	},
};

/* Forward declaration for pci_match_id() call */
static const struct pci_device_id brcmf_pcie_devid_table[];

static int
brcmf_pcie_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	int ret;
	struct brcmf_fw_request *fwreq;
	struct brcmf_pciedev_info *devinfo;
	struct brcmf_pciedev *pcie_bus_dev;
	struct brcmf_core *core;
	struct brcmf_bus *bus;

	if (!id) {
		id = pci_match_id(brcmf_pcie_devid_table, pdev);
		if (!id) {
			pci_err(pdev, "Error could not find pci_device_id for %x:%x\n", pdev->vendor, pdev->device);
			return -ENODEV;
		}
	}

	brcmf_dbg(PCIE, "Enter %x:%x\n", pdev->vendor, pdev->device);

	/* Clear any L1SS/ASPM-L1 a prior incarnation left on the root port before
	 * we touch the device -- otherwise a wedged link from a previous attempt
	 * makes this probe fail (D3cold-can't-exit). */
	brcmf_pcie_reset_rc_l1ss(pdev);

	/* The device consumes 64-bit DMA addresses -- see
	 * brcmf_pcie_init_dmabuffer_for_device(), which writes the high half to
	 * tcm_dma_phys_addr + 4. Without asking for a 64-bit mask the PCI default
	 * of 32 bits applies, and on a platform whose memory all lives above 4G
	 * every coherent allocation fails.
	 */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(64));
	if (ret)
		ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret) {
		pci_err(pdev, "no usable DMA mask\n");
		return ret;
	}

	ret = -ENOMEM;
	devinfo = kzalloc_obj(*devinfo);
	if (devinfo == NULL)
		return ret;

	devinfo->pdev = pdev;
	mutex_init(&devinfo->rx_lock);
	pcie_bus_dev = NULL;
	devinfo->ci = brcmf_chip_attach(devinfo, pdev->device,
					&brcmf_pcie_buscore_ops);
	if (IS_ERR(devinfo->ci)) {
		ret = PTR_ERR(devinfo->ci);
		devinfo->ci = NULL;
		goto fail;
	}

	/* RAM base/size are known now; enable BAR1 window sliding before any
	 * TCM access (firmware download or a fail-path memory dump) so large
	 * device RAM is reachable.
	 */
	brcmf_pcie_init_tcm_window(devinfo);

	core = brcmf_chip_get_core(devinfo->ci, BCMA_CORE_PCIE2);
	if (core->rev >= 64)
		devinfo->reginfo = &brcmf_reginfo_64;
	else
		devinfo->reginfo = &brcmf_reginfo_default;

	pcie_bus_dev = kzalloc_obj(*pcie_bus_dev);
	if (pcie_bus_dev == NULL) {
		ret = -ENOMEM;
		goto fail;
	}

	devinfo->settings = brcmf_get_module_param(&devinfo->pdev->dev,
						   BRCMF_BUSTYPE_PCIE,
						   devinfo->ci->chip,
						   devinfo->ci->chiprev);
	if (!devinfo->settings) {
		ret = -ENOMEM;
		goto fail;
	}
	ret = PTR_ERR_OR_ZERO(devinfo->settings);
	if (ret < 0)
		goto fail;

	bus = kzalloc_obj(*bus);
	if (!bus) {
		ret = -ENOMEM;
		goto fail;
	}
	mutex_init(&bus->bus_reset_lock);
	bus->msgbuf = kzalloc_obj(*bus->msgbuf);
	if (!bus->msgbuf) {
		ret = -ENOMEM;
		kfree(bus);
		goto fail;
	}

	/* hook it all together. */
	pcie_bus_dev->devinfo = devinfo;
	pcie_bus_dev->bus = bus;
	bus->dev = &pdev->dev;
	bus->bus_priv.pcie = pcie_bus_dev;
	bus->ops = &brcmf_pcie_bus_ops;
	bus->proto_type = BRCMF_PROTO_MSGBUF;
	bus->chip = devinfo->coreid;
	bus->wowl_supported = pci_pme_capable(pdev, PCI_D3hot);
	bus->fwvid = drvdata[id->driver_data].vendor;
	devinfo->fwseed = drvdata[id->driver_data].fw_seed;
	dev_set_drvdata(&pdev->dev, bus);

	ret = brcmf_alloc(&devinfo->pdev->dev, devinfo->settings);
	if (ret)
		goto fail_bus;

	/* otp read operation */
	switch (bus->fwvid) {
	case BRCMF_FWVENDOR_WCC:
	case BRCMF_FWVENDOR_BCA:
		ret = brcmf_pcie_read_otp(devinfo);
		if (ret) {
			brcmf_err(bus, "failed to parse OTP\n");
			goto fail_brcmf;
		}
		break;
	case BRCMF_FWVENDOR_CYW:
	default:
		break;
	}

#ifdef DEBUG
	/* Set up the fwcon timer */
	timer_setup(&devinfo->timer, brcmf_pcie_fwcon, 0);
#endif

	fwreq = brcmf_pcie_prepare_fw_request(devinfo);
	if (!fwreq) {
		ret = -ENOMEM;
		goto fail_brcmf;
	}

	ret = brcmf_fw_get_firmwares(bus->dev, fwreq, brcmf_pcie_setup);
	if (ret < 0) {
		kfree(fwreq);
		goto fail_brcmf;
	}
	return 0;

fail_brcmf:
	brcmf_free(&devinfo->pdev->dev);
fail_bus:
	kfree(bus->msgbuf);
	kfree(bus);
fail:
	brcmf_err(NULL, "failed %x:%x\n", pdev->vendor, pdev->device);
	brcmf_pcie_release_resource(devinfo);
	if (devinfo->ci)
		brcmf_chip_detach(devinfo->ci);
	if (devinfo->settings)
		brcmf_release_module_param(devinfo->settings);
	kfree(pcie_bus_dev);
	kfree(devinfo);
	return ret;
}


static void
brcmf_pcie_remove(struct pci_dev *pdev)
{
	struct brcmf_pciedev_info *devinfo;
	struct brcmf_bus *bus;

	brcmf_dbg(PCIE, "Enter\n");

	bus = dev_get_drvdata(&pdev->dev);
	if (bus == NULL)
		return;

	devinfo = bus->bus_priv.pcie->devinfo;

	/* Leave the link in plain L0 before releasing the device, so ASPM L1 is
	 * not left enabled on the driverless endpoint (which would drop it to
	 * D3cold and break the next warm reload's probe). */
	brcmf_pcie_disable_l1ss(pdev);

	brcmf_pcie_bus_console_read(devinfo, false);
	brcmf_pcie_fwcon_timer(devinfo, false);

	devinfo->state = BRCMFMAC_PCIE_STATE_DOWN;
	if (devinfo->poll_active) {
		devinfo->poll_active = false;
		cancel_delayed_work_sync(&devinfo->poll_work);
	}
	if (devinfo->ci)
		brcmf_pcie_intr_disable(devinfo);
	/* Wait for any in-flight threaded-IRQ RX handler before tearing down
	 * per-interface state (gro_cells) in brcmf_detach -> brcmf_net_detach,
	 * so brcmf_netif_rx cannot race gro_cells_destroy (use-after-free). */
	synchronize_irq(pdev->irq);

	if (devinfo->irq_allocated)
		synchronize_irq(pdev->irq);

	brcmf_bus_cancel_reset_work(bus);

	brcmf_detach(&pdev->dev);
	brcmf_free(&pdev->dev);

	kfree(bus->bus_priv.pcie);
	kfree(bus->msgbuf->flowrings);
	kfree(bus->msgbuf);
	kfree(bus);

	brcmf_pcie_release_irq(devinfo);
	brcmf_pcie_release_scratchbuffers(devinfo);
	brcmf_pcie_release_ringbuffers(devinfo);
	if (devinfo->host_scb_buf) {
		dma_free_coherent(&devinfo->pdev->dev, devinfo->host_scb_size,
				  devinfo->host_scb_buf,
				  devinfo->host_scb_dmahandle);
		devinfo->host_scb_buf = NULL;
	}
	brcmf_pcie_reset_device(devinfo);
	brcmf_pcie_release_resource(devinfo);
	release_firmware(devinfo->clm_fw);
	release_firmware(devinfo->txcap_fw);

	if (devinfo->ci)
		brcmf_chip_detach(devinfo->ci);
	if (devinfo->settings)
		brcmf_release_module_param(devinfo->settings);

	kfree(devinfo);
	dev_set_drvdata(&pdev->dev, NULL);
}


#ifdef CONFIG_PM


static int brcmf_pcie_pm_enter_D3(struct device *dev)
{
	struct brcmf_pciedev_info *devinfo;
	struct brcmf_bus *bus;

	brcmf_dbg(PCIE, "Enter\n");

	/* A failed re-probe on an earlier resume leaves no bus behind. */
	bus = dev_get_drvdata(dev);
	if (!bus)
		return 0;
	devinfo = bus->bus_priv.pcie->devinfo;

	brcmf_pcie_fwcon_timer(devinfo, false);
	brcmf_bus_change_state(bus, BRCMF_BUS_DOWN);

	devinfo->mbdata_completed = false;
	brcmf_pcie_send_mb_data(devinfo, BRCMF_H2D_HOST_D3_INFORM);

	wait_event_timeout(devinfo->mbdata_resp_wait, devinfo->mbdata_completed,
			   BRCMF_PCIE_MBDATA_TIMEOUT);
	if (!devinfo->mbdata_completed) {
		if (devinfo->wowl_enabled) {
			brcmf_err(bus, "Timeout on response for entering D3 substate\n");
			brcmf_bus_change_state(bus, BRCMF_BUS_UP);
			return -EIO;
		}

		brcmf_dbg(PCIE, "No D3 ACK, continuing to power the device off\n");
	}

	devinfo->state = BRCMFMAC_PCIE_STATE_DOWN;

	return 0;
}


static int brcmf_pcie_pm_leave_D3(struct device *dev)
{
	struct brcmf_pciedev_info *devinfo;
	struct brcmf_bus *bus;
	struct pci_dev *pdev;
	u32 intmask;
	int err;

	brcmf_dbg(PCIE, "Enter\n");

	bus = dev_get_drvdata(dev);
	if (!bus)
		return 0;
	devinfo = bus->bus_priv.pcie->devinfo;
	brcmf_dbg(PCIE, "Enter, dev=%p, bus=%p\n", dev, bus);

	/*
	 * Check if device is still up and running, if so we are ready.  An
	 * all-ones read is an unreachable device, not a live one: taking the
	 * hot path on it leaves every later firmware command timing out.
	 */
	intmask = brcmf_pcie_read_pcie32(devinfo, devinfo->reginfo->intmask);
	if (intmask != 0 && intmask != 0xffffffff) {
		brcmf_dbg(PCIE, "Try to wakeup device....\n");
		/* Set the device up, so we can write the MB data message in ring mode */
		devinfo->state = BRCMFMAC_PCIE_STATE_UP;
		if (brcmf_pcie_send_mb_data(devinfo, BRCMF_H2D_HOST_D0_INFORM))
			goto cleanup;
		brcmf_dbg(PCIE, "Hot resume, continue....\n");
		brcmf_pcie_select_core(devinfo, BCMA_CORE_PCIE2);
		brcmf_bus_change_state(bus, BRCMF_BUS_UP);
		brcmf_pcie_intr_enable(devinfo);
		brcmf_pcie_hostready(devinfo);
		brcmf_pcie_fwcon_timer(devinfo, true);
		return 0;
	}

cleanup:
	devinfo->state = BRCMFMAC_PCIE_STATE_DOWN;
	brcmf_chip_detach(devinfo->ci);
	devinfo->ci = NULL;
	pdev = devinfo->pdev;
	brcmf_pcie_remove(pdev);

	err = brcmf_pcie_probe(pdev, NULL);
	if (err)
		__brcmf_err(NULL, __func__, "probe after resume failed, err=%d\n", err);

	return err;
}


static const struct dev_pm_ops brcmf_pciedrvr_pm = {
	.suspend = brcmf_pcie_pm_enter_D3,
	.resume = brcmf_pcie_pm_leave_D3,
	.freeze = brcmf_pcie_pm_enter_D3,
	.restore = brcmf_pcie_pm_leave_D3,
};


#endif /* CONFIG_PM */


#define BRCMF_PCIE_DEVICE(dev_id, fw_vend) \
	{ \
		PCI_DEVICE(BRCM_PCIE_VENDOR_ID_BROADCOM, (dev_id)), \
		.class = PCI_CLASS_NETWORK_OTHER << 8, \
		.class_mask = 0xffff00, \
		.driver_data = BRCMF_DRVDATA_ ## fw_vend, \
	}
#define BRCMF_PCIE_DEVICE_SUB(dev_id, subvend, subdev, fw_vend) \
	{ \
		PCI_DEVICE_SUB(BRCM_PCIE_VENDOR_ID_BROADCOM, (dev_id), \
			       (subvend), (subdev)), \
		.class = PCI_CLASS_NETWORK_OTHER << 8, \
		.class_mask = 0xffff00, \
		.driver_data = BRCMF_DRVDATA_ ## fw_vend, \
	}

static const struct pci_device_id brcmf_pcie_devid_table[] = {
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4350_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE_SUB(0x4355, BRCM_PCIE_VENDOR_ID_BROADCOM, 0x4355, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4354_RAW_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4355_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4356_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43567_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43570_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43570_RAW_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4358_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4359_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43602_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43602_2G_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43602_5G_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43602_RAW_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4364_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4365_DEVICE_ID, BCA),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4365_2G_DEVICE_ID, BCA),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4365_5G_DEVICE_ID, BCA),
	BRCMF_PCIE_DEVICE_SUB(0x4365, BRCM_PCIE_VENDOR_ID_BROADCOM, 0x4365, BCA),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4366_DEVICE_ID, BCA),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4366_2G_DEVICE_ID, BCA),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4366_5G_DEVICE_ID, BCA),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4371_DEVICE_ID, WCC),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43596_DEVICE_ID, CYW),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4377_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4378_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4387_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4388_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_4390_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(BRCM_PCIE_43752_DEVICE_ID, WCC_SEED),
	BRCMF_PCIE_DEVICE(CY_PCIE_54591_DEVICE_ID, CYW),
	{ /* end: all zeroes */ }
};


MODULE_DEVICE_TABLE(pci, brcmf_pcie_devid_table);


static struct pci_driver brcmf_pciedrvr = {
	.name = KBUILD_MODNAME,
	.id_table = brcmf_pcie_devid_table,
	.probe = brcmf_pcie_probe,
	.remove = brcmf_pcie_remove,
#ifdef CONFIG_PM
	.driver.pm = &brcmf_pciedrvr_pm,
#endif
	.driver.coredump = brcmf_dev_coredump,
};


int brcmf_pcie_register(void)
{
	brcmf_dbg(PCIE, "Enter\n");
	return pci_register_driver(&brcmf_pciedrvr);
}


void brcmf_pcie_exit(void)
{
	brcmf_dbg(PCIE, "Enter\n");
	pci_unregister_driver(&brcmf_pciedrvr);
}
