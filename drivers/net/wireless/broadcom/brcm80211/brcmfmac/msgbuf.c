// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2014 Broadcom Corporation
 */

/*******************************************************************************
 * Communicates with the dongle by using dcmd codes.
 * For certain dcmd codes, the dongle interprets string data from the host.
 ******************************************************************************/

#include <linux/types.h>
#include <linux/netdevice.h>
#include <linux/kthread.h>
#include <linux/etherdevice.h>

#include <brcmu_utils.h>
#include <brcmu_wifi.h>

#include <linux/moduleparam.h>
#include "core.h"
#include "debug.h"
#include "proto.h"
#include "msgbuf.h"

/* Sweep override for the posted-RX-buffer ceiling (amsdu trap investigation);
 * 0 = use the driver-computed value. */
static int brcmf_msgbuf_rxbufpost_max;
module_param_named(rxbufpost_max, brcmf_msgbuf_rxbufpost_max, int, 0644);
MODULE_PARM_DESC(rxbufpost_max, "Override max posted RX buffers (0=auto)");
#include "commonring.h"
#include "flowring.h"
#include "bus.h"
#include "tracepoint.h"


#define MSGBUF_IOCTL_RESP_TIMEOUT		msecs_to_jiffies(2000)

#define MSGBUF_TYPE_GEN_STATUS			0x1
#define MSGBUF_TYPE_RING_STATUS			0x2
#define MSGBUF_TYPE_FLOW_RING_CREATE		0x3
#define MSGBUF_TYPE_FLOW_RING_CREATE_CMPLT	0x4
#define MSGBUF_TYPE_FLOW_RING_DELETE		0x5
#define MSGBUF_TYPE_FLOW_RING_DELETE_CMPLT	0x6
#define MSGBUF_TYPE_FLOW_RING_FLUSH		0x7
#define MSGBUF_TYPE_FLOW_RING_FLUSH_CMPLT	0x8
#define MSGBUF_TYPE_IOCTLPTR_REQ		0x9
#define MSGBUF_TYPE_IOCTLPTR_REQ_ACK		0xA
#define MSGBUF_TYPE_IOCTLRESP_BUF_POST		0xB
#define MSGBUF_TYPE_IOCTL_CMPLT			0xC
#define MSGBUF_TYPE_EVENT_BUF_POST		0xD
#define MSGBUF_TYPE_WL_EVENT			0xE
#define MSGBUF_TYPE_TX_POST			0xF
#define MSGBUF_TYPE_TX_STATUS			0x10
#define MSGBUF_TYPE_RXBUF_POST			0x11
#define MSGBUF_TYPE_RX_CMPLT			0x12
#define MSGBUF_TYPE_LPBK_DMAXFER		0x13
#define MSGBUF_TYPE_LPBK_DMAXFER_CMPLT		0x14
#define MSGBUF_TYPE_FLOW_RING_RESUME		0x15
#define MSGBUF_TYPE_FLOW_RING_RESUME_CMPLT	0x16
#define MSGBUF_TYPE_FLOW_RING_SUSPEND		0x17
#define MSGBUF_TYPE_FLOW_RING_SUSPEND_CMPLT	0x18
#define MSGBUF_TYPE_INFO_BUF_POST		0x19
#define MSGBUF_TYPE_INFO_BUF_CMPLT		0x1A
#define MSGBUF_TYPE_H2D_RING_CREATE		0x1B
#define MSGBUF_TYPE_D2H_RING_CREATE		0x1C
#define MSGBUF_TYPE_H2D_RING_CREATE_CMPLT	0x1D
#define MSGBUF_TYPE_D2H_RING_CREATE_CMPLT	0x1E
#define MSGBUF_TYPE_H2D_RING_CONFIG		0x1F
#define MSGBUF_TYPE_D2H_RING_CONFIG		0x20
#define MSGBUF_TYPE_H2D_RING_CONFIG_CMPLT	0x21
#define MSGBUF_TYPE_D2H_RING_CONFIG_CMPLT	0x22
#define MSGBUF_TYPE_H2D_MAILBOX_DATA		0x23
#define MSGBUF_TYPE_D2H_MAILBOX_DATA		0x24
#define MSGBUF_TYPE_TIMSTAMP_BUFPOST		0x25
#define MSGBUF_TYPE_HOSTTIMSTAMP		0x26
#define MSGBUF_TYPE_HOSTTIMSTAMP_CMPLT		0x27
#define MSGBUF_TYPE_FIRMWARE_TIMESTAMP		0x28
#define MSGBUF_TYPE_SNAPSHOT_UPLOAD		0x29
#define MSGBUF_TYPE_SNAPSHOT_CMPLT		0x2A
#define MSGBUF_TYPE_H2D_RING_DELETE		0x2B
#define MSGBUF_TYPE_D2H_RING_DELETE		0x2C
#define MSGBUF_TYPE_H2D_RING_DELETE_CMPLT	0x2D
#define MSGBUF_TYPE_D2H_RING_DELETE_CMPLT	0x2E
/* Aggregated D2H completion work items (HOSTCAP_AGGR). One ring slot packs many
 * completions: a "head" slot carries the aggregate headers + the first items,
 * and (for larger bursts) one or more "ext" slots carry only items. Detected on
 * the head slot's msgtype; ext slots have no msgtype and are never dispatched
 * directly. See pcie_aggr_sh_t / host_{rxbuf,txbuf}_cmpl_aggr in the BCM4390
 * bcmmsgbuf.h. */
#define MSGBUF_TYPE_TX_STATUS_AGGR		0x30
#define MSGBUF_TYPE_RX_CMPLT_AGGR		0x32

/* Items packed per aggregated-completion slot (vendor bcmmsgbuf.h). The head
 * slot spends 8 bytes on the two aggregate headers; ext slots are all items. */
#define BRCMF_TXCPL_AGGR_CNT		4	/* u32 request_id in the head */
#define BRCMF_TXCPL_AGGR_CNT_EXT	6	/* u32 request_id per ext slot */
#define BRCMF_RXCPL_AGGR_CNT		2	/* rx items in the head */
#define BRCMF_RXCPL_AGGR_CNT_EXT	5	/* rx items per ext slot */

#define NR_TX_PKTIDS				2048
/* The firmware audits every host packet id against a per-ring map and traps
 * (osl_sys_halt) on anything outside it. There are separate maps: control
 * posts (ioctl-response and event buffers, on the control submit ring) are
 * audited against a 1024-id map, while rx-data posts (on the rxpost ring) are
 * audited against a much larger 8192-id map. The rx control pool therefore
 * must not exceed 1024 ids; the dedicated rx-data pool below may grow to 8192.
 */
#define NR_RX_PKTIDS				1024
/* Upper bound of the firmware's rx-data host-pktid audit map. The dedicated
 * rx-data pool is sized to what the firmware advertises in max_rxbufpost, but
 * never beyond this (handing back a larger id traps the dongle).
 */
#define BRCMF_RXDATA_PKTID_MAP_MAX		8192
/* Upper bound on RX buffers kept posted to the dongle. The BCM4390 firmware
 * advertises a large max_rxbufpost (~6783) and the vendor DHD posts exactly that
 * -- its V3 RXPOST ring is 8192 deep (H2DRING_RXPOST_SIZE_V3) and it never
 * clamps the advertised value down. Host RX buffers are the *sink* the dongle
 * DMAs received frames into; posting too FEW leaves the dongle holding frames in
 * its shared lbuf/packet pool waiting for a free RXPOST slot, which drains that
 * pool until a concurrent TX A-MPDU cannot allocate alfrag chunks and the
 * firmware traps in txq_hw_fill. So match the vendor: post the full advertised
 * depth, bounded only by the RXPOST ring size (8192) and the rx-data pktid map
 * (also 8192). An earlier 2048 cap here under-posted and is what let the pool
 * starve under sustained A-MSDU download. */
#define BRCMF_MSGBUF_MAX_RXBUFPOST		BRCMF_H2D_MSGRING_RXPOST_SUBMIT_MAX_ITEM

#define BRCMF_IOCTL_REQ_PKTID			0xFFFE

#define BRCMF_MSGBUF_MAX_PKT_SIZE		2048
/* Depth of the pre-filled RX skb reserve (see struct brcmf_msgbuf::rxpool_q).
 * A flat target like the vendor DHD RX_PKT_POOL (MAX_RX_PKT_POOL=1024), not
 * derived from max_rxbufpost; ~2MB of 2048-byte skbs. */
#define BRCMF_MSGBUF_RXPOOL_MAX			1024
#define BRCMF_MSGBUF_MAX_CTL_PKT_SIZE           8192
#define BRCMF_MSGBUF_RXBUFPOST_THRESHOLD	32
#define BRCMF_MSGBUF_MAX_IOCTLRESPBUF_POST	8
#define BRCMF_MSGBUF_MAX_EVENTBUF_POST		8

#define BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_3	0x01
#define BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_11	0x02
#define BRCMF_MSGBUF_PKT_FLAGS_FRAME_MASK	0x07
#define BRCMF_MSGBUF_PKT_FLAGS_PRIO_SHIFT	5

#define BRCMF_MSGBUF_TX_FLUSH_CNT1		32
#define BRCMF_MSGBUF_TX_FLUSH_CNT2		96

#define BRCMF_MSGBUF_DELAY_TXWORKER_THRS	96
#define BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS	32
#define BRCMF_MSGBUF_UPDATE_RX_PTR_THRS		48

#define BRCMF_MAX_TXSTATUS_WAIT_RETRIES		10

struct msgbuf_common_hdr {
	u8				msgtype;
	u8				ifidx;
	u8				flags;
	u8				rsvd0;
	__le32				request_id;
};

struct msgbuf_ioctl_req_hdr {
	struct msgbuf_common_hdr	msg;
	__le32				cmd;
	__le16				trans_id;
	__le16				input_buf_len;
	__le16				output_buf_len;
	__le16				rsvd0[3];
	struct msgbuf_buf_addr		req_buf_addr;
	__le32				rsvd1[2];
};

struct msgbuf_tx_msghdr {
	struct msgbuf_common_hdr	msg;
	u8				txhdr[ETH_HLEN];
	u8				flags;
	u8				seg_cnt;
	struct msgbuf_buf_addr		metadata_buf_addr;
	struct msgbuf_buf_addr		data_buf_addr;
	__le16				metadata_buf_len;
	__le16				data_len;
	/* extended tx work-item tail required by firmware that advertises
	 * the extended txpost layout; left zero when the optional rate
	 * override and checksum-offload features are unused.
	 */
	u8				ext_flags;
	u8				scale_factor;
	u8				rate;
	u8				exp_time;
	/* host_txbuf_post_v3 tail: CSO info + aggregation fields. All zero for a
	 * normal STA (no checksum offload, no host-side aggregation). The
	 * firmware's txq_hw_fill reads these at fixed offsets, so the work item
	 * MUST be exactly 64 bytes -- the earlier 32-byte "radiotap reserve"
	 * made it 80, which misaligned every item past the first in the flowring
	 * and crashed txq_hw_fill on any sustained TX.
	 */
	u8				cso_ver;
	u8				cso_pkt_csum_type;
	u8				cso_nwk_hdr_len;
	u8				cso_trans_hdr_len;
	u8				aggr_flags;
	u8				num_aggr_pkts;
	__le16				tot_aggr_len;
	__le16				aggr_buf_offset;
	u8				pad[6];
};

struct msgbuf_rx_bufpost {
	struct msgbuf_common_hdr	msg;
	__le16				metadata_buf_len;
	__le16				data_buf_len;
	__le32				rsvd0;
	struct msgbuf_buf_addr		metadata_buf_addr;
	struct msgbuf_buf_addr		data_buf_addr;
};

struct msgbuf_rx_ioctl_resp_or_event {
	struct msgbuf_common_hdr	msg;
	__le16				host_buf_len;
	__le16				rsvd0[3];
	struct msgbuf_buf_addr		host_buf_addr;
	__le32				rsvd1[4];
};

struct msgbuf_completion_hdr {
	__le16				status;
	__le16				flow_ring_id;
};

/* Data struct for the MSGBUF_TYPE_GEN_STATUS */
struct msgbuf_gen_status {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				write_idx;
	__le32				rsvd0[3];
};

/* Data struct for the MSGBUF_TYPE_RING_STATUS */
struct msgbuf_ring_status {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				write_idx;
	__le16				rsvd0[5];
};

struct msgbuf_rx_event {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				event_data_len;
	__le16				seqnum;
	__le16				rsvd0[4];
};

struct msgbuf_ioctl_resp_hdr {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				resp_len;
	__le16				trans_id;
	__le32				cmd;
	__le32				rsvd0;
};

struct msgbuf_tx_status {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				metadata_len;
	__le16				tx_status;
};

struct msgbuf_rx_complete {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le16				metadata_len;
	__le16				data_len;
	__le16				data_offset;
	__le16				flags;
	__le32				rx_status_0;
	__le32				rx_status_1;
	__le32				rsvd0;
};

/* Aggregated-completion wire format (HOSTCAP_AGGR). All fields are naturally
 * aligned, so these lay out identically packed to the vendor structs. */
struct msgbuf_aggr_hdr {		/* cmn_aggr_msg_hdr_t, 4 bytes */
	u8				msgtype;
	u8				aggr_cnt;	/* total items in this burst */
	u8				flags;		/* flags / phase */
	u8				epoch;		/* seqnum (unused: wr-idx sync) */
};

struct msgbuf_compl_aggr_hdr {		/* compl_aggr_msg_hdr_t, 4 bytes */
	u8				if_id;
	s8				status;
	__le16				ring_id;
};

struct msgbuf_rx_cmpl_item {		/* host_rxbuf_cmpl_item_t, 8 bytes */
	u8				data_offset;
	u8				flags;
	__le16				data_len;
	__le32				request_id;
};

struct msgbuf_rx_complete_aggr {	/* head slot, host_rxbuf_cmpl_aggr_t */
	struct msgbuf_aggr_hdr		aggr;
	struct msgbuf_compl_aggr_hdr	compl_aggr;
	struct msgbuf_rx_cmpl_item	item[BRCMF_RXCPL_AGGR_CNT];
};

struct msgbuf_rx_complete_aggr_ext {	/* ext slot, host_rxbuf_cmpl_aggr_ext_t */
	struct msgbuf_rx_cmpl_item	item[BRCMF_RXCPL_AGGR_CNT_EXT];
};

struct msgbuf_tx_status_aggr {		/* head slot, host_txbuf_cmpl_aggr_t */
	struct msgbuf_aggr_hdr		aggr;
	struct msgbuf_compl_aggr_hdr	compl_aggr;
	__le32				request_id[BRCMF_TXCPL_AGGR_CNT];
};

struct msgbuf_tx_status_aggr_ext {	/* ext slot, host_txbuf_cmpl_aggr_ext_t */
	__le32				request_id[BRCMF_TXCPL_AGGR_CNT_EXT];
};

struct msgbuf_tx_flowring_create_req {
	struct msgbuf_common_hdr	msg;
	u8				da[ETH_ALEN];
	u8				sa[ETH_ALEN];
	u8				tid;
	u8				if_flags;
	__le16				flow_ring_id;
	u8				tc;
	u8				priority;
	__le16				int_vector;
	__le16				max_items;
	__le16				len_item;
	struct msgbuf_buf_addr		flow_ring_addr;
};

struct msgbuf_tx_flowring_delete_req {
	struct msgbuf_common_hdr	msg;
	__le16				flow_ring_id;
	__le16				reason;
	__le32				rsvd0[7];
};

struct msgbuf_flowring_create_resp {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				rsvd0[3];
};

struct msgbuf_flowring_delete_resp {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				rsvd0[3];
};

struct msgbuf_flowring_flush_resp {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				rsvd0[3];
};

struct msgbuf_h2d_mailbox_data {
	struct msgbuf_common_hdr	msg;
	__le32				data;
	__le32				rsvd0[7];
};

struct msgbuf_d2h_mailbox_data {
	struct msgbuf_common_hdr	msg;
	struct msgbuf_completion_hdr	compl_hdr;
	__le32				data;
	__le32				rsvd0[2];
};

struct brcmf_msgbuf_work_item {
	struct list_head queue;
	u32 flowid;
	int ifidx;
	u8 sa[ETH_ALEN];
	u8 da[ETH_ALEN];
};

struct brcmf_msgbuf {
	struct brcmf_pub *drvr;

	struct brcmf_commonring **commonrings;
	struct brcmf_commonring **flowrings;
	dma_addr_t *flowring_dma_handle;

	u16 max_flowrings;
	u16 max_submissionrings;
	u16 max_completionrings;

	u16 rx_dataoffset;
	u32 max_rxbufpost;
	u16 rx_metadata_offset;
	u32 rxbufpost;

	/* HOSTCAP_AGGR: the dongle packs several TX/RX completions into one D2H
	 * ring slot. Negotiated at firmware-up in the PCIe layer and handed over
	 * via brcmf_bus_msgbuf; when set, the completion drain understands the
	 * aggregated msgtypes (0x30/0x32). */
	bool aggr_enab;

	/* Pre-filled RX skb reserve, refilled off the hot path by rxpool_thread.
	 * Used as the backstop when the inline GFP_ATOMIC skb alloc in
	 * brcmf_msgbuf_rxbuf_data_post() fails under memory pressure, so RX buffer
	 * re-posting never stalls and the dongle's shared packet pool cannot
	 * starve (a starved pool trips the firmware's txq_hw_fill assert under
	 * sustained load). Mirrors the vendor DHD RX_PKT_POOL. sk_buff_head
	 * carries its own spinlock; the thread only touches this list, never the
	 * lock-free single-writer RXPOST commonring. */
	struct sk_buff_head rxpool_q;
	u32 rxpool_max;
	u16 rxpool_bufsz;
	struct task_struct *rxpool_thread;
	wait_queue_head_t rxpool_wq;
	atomic_t rxpool_kick;

	u32 max_ioctlrespbuf;
	u32 cur_ioctlrespbuf;
	u32 max_eventbuf;
	u32 cur_eventbuf;

	void *ioctbuf;
	dma_addr_t ioctbuf_handle;
	u32 ioctbuf_phys_hi;
	u32 ioctbuf_phys_lo;
	int ioctl_resp_status;
	u32 ioctl_resp_ret_len;
	u32 ioctl_resp_pktid;

	u16 data_seq_no;
	u16 ioctl_seq_no;
	u32 reqid;
	wait_queue_head_t ioctl_resp_wait;
	bool ctl_completed;

	struct brcmf_msgbuf_pktids *tx_pktids;
	struct brcmf_msgbuf_pktids *rx_pktids;
	struct brcmf_msgbuf_pktids *rxdata_pktids;
	struct brcmf_flowring *flow;

	struct workqueue_struct *txflow_wq;
	struct work_struct txflow_work;
	unsigned long *flow_map;
	unsigned long *txstatus_done_map;

	struct work_struct flowring_work;
	spinlock_t flowring_work_lock;
	struct list_head work_queue;
};

struct brcmf_msgbuf_pktid {
	atomic_t  allocated;
	u16 data_offset;
	struct sk_buff *skb;
	dma_addr_t physaddr;
};

struct brcmf_msgbuf_pktids {
	u32 array_size;
	u32 last_allocated_idx;
	enum dma_data_direction direction;
	struct brcmf_msgbuf_pktid *array;
};

static void brcmf_msgbuf_rxbuf_ioctlresp_post(struct brcmf_msgbuf *msgbuf);


static struct brcmf_msgbuf_pktids *
brcmf_msgbuf_init_pktids(u32 nr_array_entries,
			 enum dma_data_direction direction)
{
	struct brcmf_msgbuf_pktid *array;
	struct brcmf_msgbuf_pktids *pktids;

	/* The rx-data pool can hold thousands of entries; use kvcalloc so a
	 * large pool does not depend on a high-order contiguous allocation.
	 * The array is host bookkeeping only (it is never DMA'd), so virtually
	 * contiguous memory is fine.
	 */
	array = kvcalloc(nr_array_entries, sizeof(*array), GFP_KERNEL);
	if (!array)
		return NULL;

	pktids = kzalloc_obj(*pktids);
	if (!pktids) {
		kfree(array);
		return NULL;
	}
	pktids->array = array;
	pktids->array_size = nr_array_entries;
	pktids->direction = direction;

	return pktids;
}


static int
brcmf_msgbuf_alloc_pktid(struct device *dev,
			 struct brcmf_msgbuf_pktids *pktids,
			 struct sk_buff *skb, u16 data_offset,
			 dma_addr_t *physaddr, u32 *idx)
{
	struct brcmf_msgbuf_pktid *array;
	u32 count;

	array = pktids->array;

	*physaddr = dma_map_single(dev, skb->data + data_offset,
				   skb->len - data_offset, pktids->direction);

	if (dma_mapping_error(dev, *physaddr)) {
		brcmf_err("dma_map_single failed !!\n");
		return -ENOMEM;
	}

	*idx = pktids->last_allocated_idx;

	count = 0;
	do {
		(*idx)++;
		if (*idx == pktids->array_size)
			/* Skip index 0: the dongle reserves packet id 0 as
			 * an invalid id and traps if it is ever handed back
			 * one on the wire. This only bites once more than
			 * array_size buffers have been posted (e.g. the large
			 * max_rxbufpost advertised by BCM4390 firmware), but
			 * the id is invalid for every chip.
			 */
			*idx = 1;
		if (array[*idx].allocated.counter == 0)
			if (atomic_cmpxchg(&array[*idx].allocated, 0, 1) == 0)
				break;
		count++;
	} while (count < pktids->array_size);

	if (count == pktids->array_size) {
		dma_unmap_single(dev, *physaddr, skb->len - data_offset,
				 pktids->direction);
		return -ENOMEM;
	}

	array[*idx].data_offset = data_offset;
	array[*idx].physaddr = *physaddr;
	array[*idx].skb = skb;

	pktids->last_allocated_idx = *idx;

	return 0;
}


static struct sk_buff *
brcmf_msgbuf_get_pktid(struct device *dev, struct brcmf_msgbuf_pktids *pktids,
		       u32 idx)
{
	struct brcmf_msgbuf_pktid *pktid;
	struct sk_buff *skb;

	if (idx >= pktids->array_size) {
		brcmf_err("Invalid packet id %d (max %d)\n", idx,
			  pktids->array_size);
		return NULL;
	}
	if (pktids->array[idx].allocated.counter) {
		pktid = &pktids->array[idx];
		dma_unmap_single(dev, pktid->physaddr,
				 pktid->skb->len - pktid->data_offset,
				 pktids->direction);
		skb = pktid->skb;
		pktid->allocated.counter = 0;
		return skb;
	} else {
		brcmf_err("Invalid packet id %d (not in use)\n", idx);
	}

	return NULL;
}


static void
brcmf_msgbuf_release_array(struct device *dev,
			   struct brcmf_msgbuf_pktids *pktids)
{
	struct brcmf_msgbuf_pktid *array;
	struct brcmf_msgbuf_pktid *pktid;
	u32 count;

	array = pktids->array;
	count = 0;
	do {
		if (array[count].allocated.counter) {
			pktid = &array[count];
			dma_unmap_single(dev, pktid->physaddr,
					 pktid->skb->len - pktid->data_offset,
					 pktids->direction);
			brcmu_pkt_buf_free_skb(pktid->skb);
		}
		count++;
	} while (count < pktids->array_size);

	kvfree(array);
	kfree(pktids);
}


static void brcmf_msgbuf_release_pktids(struct brcmf_msgbuf *msgbuf)
{
	if (msgbuf->rx_pktids)
		brcmf_msgbuf_release_array(msgbuf->drvr->bus_if->dev,
					   msgbuf->rx_pktids);
	if (msgbuf->rxdata_pktids)
		brcmf_msgbuf_release_array(msgbuf->drvr->bus_if->dev,
					   msgbuf->rxdata_pktids);
	if (msgbuf->tx_pktids)
		brcmf_msgbuf_release_array(msgbuf->drvr->bus_if->dev,
					   msgbuf->tx_pktids);
}


static int brcmf_msgbuf_tx_ioctl(struct brcmf_pub *drvr, int ifidx,
				 uint cmd, void *buf, uint len)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	struct msgbuf_ioctl_req_hdr *request;
	u16 buf_len;
	void *ret_ptr;
	int err;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		return -ENOMEM;
	}

	msgbuf->reqid++;

	request = (struct msgbuf_ioctl_req_hdr *)ret_ptr;
	request->msg.msgtype = MSGBUF_TYPE_IOCTLPTR_REQ;
	request->msg.ifidx = (u8)ifidx;
	request->msg.flags = 0;
	request->msg.request_id = cpu_to_le32(BRCMF_IOCTL_REQ_PKTID);
	request->cmd = cpu_to_le32(cmd);
	request->output_buf_len = cpu_to_le16(len);
	request->trans_id = cpu_to_le16(msgbuf->reqid);

	buf_len = min_t(u16, len, BRCMF_TX_IOCTL_MAX_MSG_SIZE);
	request->input_buf_len = cpu_to_le16(buf_len);
	request->req_buf_addr.high_addr = cpu_to_le32(msgbuf->ioctbuf_phys_hi);
	request->req_buf_addr.low_addr = cpu_to_le32(msgbuf->ioctbuf_phys_lo);
	if (buf)
		memcpy(msgbuf->ioctbuf, buf, buf_len);
	else
		memset(msgbuf->ioctbuf, 0, buf_len);

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);

	return err;
}


static int brcmf_msgbuf_ioctl_resp_wait(struct brcmf_msgbuf *msgbuf)
{
	return wait_event_timeout(msgbuf->ioctl_resp_wait,
				  msgbuf->ctl_completed,
				  MSGBUF_IOCTL_RESP_TIMEOUT);
}


static void brcmf_msgbuf_ioctl_resp_wake(struct brcmf_msgbuf *msgbuf)
{
	msgbuf->ctl_completed = true;
	wake_up(&msgbuf->ioctl_resp_wait);
}


static int brcmf_msgbuf_query_dcmd(struct brcmf_pub *drvr, int ifidx,
				   uint cmd, void *buf, uint len, int *fwerr)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct sk_buff *skb = NULL;
	int timeout;
	int err;

	brcmf_dbg(MSGBUF, "ifidx=%d, cmd=%d, len=%d\n", ifidx, cmd, len);
	*fwerr = 0;
	msgbuf->ctl_completed = false;
	err = brcmf_msgbuf_tx_ioctl(drvr, ifidx, cmd, buf, len);
	if (err)
		return err;

	timeout = brcmf_msgbuf_ioctl_resp_wait(msgbuf);
	if (!timeout) {
		bphy_err(drvr, "Timeout on response for query command\n");
		return -EIO;
	}

	skb = brcmf_msgbuf_get_pktid(msgbuf->drvr->bus_if->dev,
				     msgbuf->rx_pktids,
				     msgbuf->ioctl_resp_pktid);
	if (msgbuf->ioctl_resp_ret_len != 0) {
		if (!skb)
			return -EBADF;

		memcpy(buf, skb->data, (len < msgbuf->ioctl_resp_ret_len) ?
				       len : msgbuf->ioctl_resp_ret_len);
	}
	brcmu_pkt_buf_free_skb(skb);

	*fwerr = msgbuf->ioctl_resp_status;
	return 0;
}


static int brcmf_msgbuf_set_dcmd(struct brcmf_pub *drvr, int ifidx,
				 uint cmd, void *buf, uint len, int *fwerr)
{
	return brcmf_msgbuf_query_dcmd(drvr, ifidx, cmd, buf, len, fwerr);
}


static int brcmf_msgbuf_hdrpull(struct brcmf_pub *drvr, bool do_fws,
				struct sk_buff *skb, struct brcmf_if **ifp)
{
	return -ENODEV;
}

static void brcmf_msgbuf_rxreorder(struct brcmf_if *ifp, struct sk_buff *skb)
{
}

static void
brcmf_msgbuf_remove_flowring(struct brcmf_msgbuf *msgbuf, u16 flowid)
{
	u32 dma_sz;
	void *dma_buf;

	brcmf_dbg(MSGBUF, "Removing flowring %d\n", flowid);

	dma_sz = BRCMF_H2D_TXFLOWRING_MAX_ITEM * BRCMF_H2D_TXFLOWRING_ITEMSIZE;
	dma_buf = msgbuf->flowrings[flowid]->buf_addr;
	dma_free_coherent(msgbuf->drvr->bus_if->dev, dma_sz, dma_buf,
			  msgbuf->flowring_dma_handle[flowid]);

	brcmf_flowring_delete(msgbuf->flow, flowid);
}

static bool brcmf_msgbuf_get_flowid(struct brcmf_msgbuf *msgbuf,
				    u16 flow_ring_id, u16 *flowid)
{
	u32 id = flow_ring_id;

	if (id < BRCMF_H2D_MSGRING_FLOWRING_IDSTART) {
		bphy_err(msgbuf->drvr, "invalid flowring id %u\n",
			 flow_ring_id);
		return false;
	}

	id -= BRCMF_H2D_MSGRING_FLOWRING_IDSTART;
	if (id >= msgbuf->max_flowrings) {
		bphy_err(msgbuf->drvr, "invalid flowring id %u\n",
			 flow_ring_id);
		return false;
	}

	*flowid = id;
	return true;
}


static struct brcmf_msgbuf_work_item *
brcmf_msgbuf_dequeue_work(struct brcmf_msgbuf *msgbuf)
{
	struct brcmf_msgbuf_work_item *work = NULL;
	ulong flags;

	spin_lock_irqsave(&msgbuf->flowring_work_lock, flags);
	if (!list_empty(&msgbuf->work_queue)) {
		work = list_first_entry(&msgbuf->work_queue,
					struct brcmf_msgbuf_work_item, queue);
		list_del(&work->queue);
	}
	spin_unlock_irqrestore(&msgbuf->flowring_work_lock, flags);

	return work;
}


static u32
brcmf_msgbuf_flowring_create_worker(struct brcmf_msgbuf *msgbuf,
				    struct brcmf_msgbuf_work_item *work)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_tx_flowring_create_req *create;
	struct brcmf_commonring *commonring;
	void *ret_ptr;
	u32 flowid;
	void *dma_buf;
	u32 dma_sz;
	u64 address;
	int err;

	flowid = work->flowid;
	dma_sz = BRCMF_H2D_TXFLOWRING_MAX_ITEM * BRCMF_H2D_TXFLOWRING_ITEMSIZE;
	dma_buf = dma_alloc_coherent(msgbuf->drvr->bus_if->dev, dma_sz,
				     &msgbuf->flowring_dma_handle[flowid],
				     GFP_KERNEL);
	if (!dma_buf) {
		bphy_err(drvr, "dma_alloc_coherent failed\n");
		brcmf_flowring_delete(msgbuf->flow, flowid);
		return BRCMF_FLOWRING_INVALID_ID;
	}

	brcmf_commonring_config(msgbuf->flowrings[flowid],
				BRCMF_H2D_TXFLOWRING_MAX_ITEM,
				BRCMF_H2D_TXFLOWRING_ITEMSIZE, dma_buf);

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return BRCMF_FLOWRING_INVALID_ID;
	}

	create = (struct msgbuf_tx_flowring_create_req *)ret_ptr;
	/* The control-submit ring slot is reused across messages, so zero the
	 * whole work item before filling it. The dongle reads if_flags/tc/
	 * priority/int_vector from this request to program the flowring's
	 * hardware TX DMA; leaving them as stale ring bytes makes it
	 * mis-configure the queue and PSM-assert TXDMA_QMISS on the first
	 * frame. The vendor bcmdhd driver likewise zeroes these (if_flags=0).
	 */
	memset(create, 0, sizeof(*create));
	create->msg.msgtype = MSGBUF_TYPE_FLOW_RING_CREATE;
	create->msg.ifidx = work->ifidx;
	create->msg.request_id = 0;
	create->tid = brcmf_flowring_tid(msgbuf->flow, flowid);
	create->flow_ring_id = cpu_to_le16(flowid +
					   BRCMF_H2D_MSGRING_FLOWRING_IDSTART);
	memcpy(create->sa, work->sa, ETH_ALEN);
	memcpy(create->da, work->da, ETH_ALEN);
	address = (u64)msgbuf->flowring_dma_handle[flowid];
	create->flow_ring_addr.high_addr = cpu_to_le32(address >> 32);
	create->flow_ring_addr.low_addr = cpu_to_le32(address & 0xffffffff);
	create->max_items = cpu_to_le16(BRCMF_H2D_TXFLOWRING_MAX_ITEM);
	create->len_item = cpu_to_le16(BRCMF_H2D_TXFLOWRING_ITEMSIZE);

	brcmf_dbg(MSGBUF, "Send Flow Create Req flow ID %d for peer %pM prio %d ifindex %d\n",
		  flowid, work->da, create->tid, work->ifidx);

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);
	if (err) {
		bphy_err(drvr, "Failed to write commonring\n");
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return BRCMF_FLOWRING_INVALID_ID;
	}

	return flowid;
}


static void brcmf_msgbuf_flowring_worker(struct work_struct *work)
{
	struct brcmf_msgbuf *msgbuf;
	struct brcmf_msgbuf_work_item *create;

	msgbuf = container_of(work, struct brcmf_msgbuf, flowring_work);

	while ((create = brcmf_msgbuf_dequeue_work(msgbuf))) {
		brcmf_msgbuf_flowring_create_worker(msgbuf, create);
		kfree(create);
	}
}


static u32 brcmf_msgbuf_flowring_create_prio(struct brcmf_msgbuf *msgbuf,
					     int ifidx, u8 *sa, u8 *da, u8 prio)
{
	struct brcmf_msgbuf_work_item *create;
	u32 flowid;
	ulong flags;

	create = kzalloc_obj(*create, GFP_ATOMIC);
	if (create == NULL)
		return BRCMF_FLOWRING_INVALID_ID;

	flowid = brcmf_flowring_create(msgbuf->flow, da, prio, ifidx);
	if (flowid == BRCMF_FLOWRING_INVALID_ID) {
		kfree(create);
		return flowid;
	}

	create->flowid = flowid;
	create->ifidx = ifidx;
	memcpy(create->sa, sa, ETH_ALEN);
	memcpy(create->da, da, ETH_ALEN);

	spin_lock_irqsave(&msgbuf->flowring_work_lock, flags);
	list_add_tail(&create->queue, &msgbuf->work_queue);
	spin_unlock_irqrestore(&msgbuf->flowring_work_lock, flags);
	schedule_work(&msgbuf->flowring_work);

	return flowid;
}

static u32 brcmf_msgbuf_flowring_create(struct brcmf_msgbuf *msgbuf, int ifidx,
					struct sk_buff *skb)
{
	struct ethhdr *eh = (struct ethhdr *)(skb->data);
	u32 flowid;
	u8 prio;

	flowid = brcmf_msgbuf_flowring_create_prio(msgbuf, ifidx, eh->h_source,
						   eh->h_dest, skb->priority);

	/* Pre-create a flow ring for every other 802.1d priority to this peer.
	 * The BCM4390 firmware originates frames itself - notably its offloaded
	 * supplicant's group-key handshake, transmitted on the Voice AC - soon
	 * after association, and steers every frame to the AQM fifo matching its
	 * raw 802.1d priority. If the host has not posted that fifo's DMA ring
	 * the MAC asserts a fatal TXDMA_QMISS. Posting all eight priority rings
	 * on the first transmit (which happens at link-up, before the firmware
	 * originates those frames) guarantees the rings exist, rather than
	 * relying on host traffic happening to use each priority in time.
	 */
	for (prio = 0; prio < 8; prio++) {
		if (prio == skb->priority)
			continue;
		if (brcmf_flowring_lookup(msgbuf->flow, eh->h_dest, prio,
					  ifidx) == BRCMF_FLOWRING_INVALID_ID)
			brcmf_msgbuf_flowring_create_prio(msgbuf, ifidx,
							  eh->h_source,
							  eh->h_dest, prio);
	}

	return flowid;
}


static void brcmf_msgbuf_txflow(struct brcmf_msgbuf *msgbuf, u16 flowid)
{
	struct brcmf_flowring *flow = msgbuf->flow;
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct brcmf_commonring *commonring;
	void *ret_ptr;
	u32 count;
	struct sk_buff *skb;
	dma_addr_t physaddr;
	u32 pktid;
	struct msgbuf_tx_msghdr *tx_msghdr;
	u64 address;

	commonring = msgbuf->flowrings[flowid];
	if (!brcmf_commonring_write_available(commonring))
		return;

	brcmf_commonring_lock(commonring);

	count = BRCMF_MSGBUF_TX_FLUSH_CNT2 - BRCMF_MSGBUF_TX_FLUSH_CNT1;
	while (brcmf_flowring_qlen(flow, flowid)) {
		skb = brcmf_flowring_dequeue(flow, flowid);
		if (skb == NULL) {
			bphy_err(drvr, "No SKB, but qlen %d\n",
				 brcmf_flowring_qlen(flow, flowid));
			break;
		}
		skb_orphan(skb);
		/* The work item carries a single data_buf_addr that is DMA
		 * mapped with dma_map_single() below, which only covers the
		 * linear part of the skb. A non-linear skb (paged frags) would
		 * leave its frags unmapped and hand the dongle adjacent garbage,
		 * corrupting the frame it aggregates and tripping the firmware's
		 * txq_hw_fill assert under load. Flatten the skb first; the
		 * vendor driver likewise rejects frag'd tx skbs.
		 */
		if (skb_linearize(skb)) {
			bphy_err(drvr, "skb_linearize failed, dropping tx\n");
			brcmu_pkt_buf_free_skb(skb);
			continue;
		}
		if (brcmf_msgbuf_alloc_pktid(msgbuf->drvr->bus_if->dev,
					     msgbuf->tx_pktids, skb, ETH_HLEN,
					     &physaddr, &pktid)) {
			brcmf_flowring_reinsert(flow, flowid, skb);
			bphy_err(drvr, "No PKTID available !!\n");
			break;
		}
		ret_ptr = brcmf_commonring_reserve_for_write(commonring);
		if (!ret_ptr) {
			brcmf_msgbuf_get_pktid(msgbuf->drvr->bus_if->dev,
					       msgbuf->tx_pktids, pktid);
			brcmf_flowring_reinsert(flow, flowid, skb);
			break;
		}
		count++;

		tx_msghdr = (struct msgbuf_tx_msghdr *)ret_ptr;

		memset(tx_msghdr, 0, sizeof(*tx_msghdr));
		tx_msghdr->msg.msgtype = MSGBUF_TYPE_TX_POST;
		/* request_id == pktid verbatim, matching bcmdhd (no +1 offset);
		 * the allocator never hands out pktid 0 so it stays nonzero.
		 */
		tx_msghdr->msg.request_id = cpu_to_le32(pktid);
		tx_msghdr->msg.ifidx = brcmf_flowring_ifidx_get(flow, flowid);
		tx_msghdr->flags = BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_3;
		tx_msghdr->flags |= (skb->priority & 0x07) <<
				    BRCMF_MSGBUF_PKT_FLAGS_PRIO_SHIFT;
		tx_msghdr->seg_cnt = 1;
		memcpy(tx_msghdr->txhdr, skb->data, ETH_HLEN);
		tx_msghdr->data_len = cpu_to_le16(skb->len - ETH_HLEN);
		address = (u64)physaddr;
		tx_msghdr->data_buf_addr.high_addr = cpu_to_le32(address >> 32);
		tx_msghdr->data_buf_addr.low_addr =
			cpu_to_le32(address & 0xffffffff);
		tx_msghdr->metadata_buf_len = 0;
		tx_msghdr->metadata_buf_addr.high_addr = 0;
		tx_msghdr->metadata_buf_addr.low_addr = 0;
		atomic_inc(&commonring->outstanding_tx);
		if (count >= BRCMF_MSGBUF_TX_FLUSH_CNT2) {
			brcmf_commonring_write_complete(commonring);
			count = 0;
		}
	}
	if (count)
		brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);
}


static void brcmf_msgbuf_txflow_worker(struct work_struct *worker)
{
	struct brcmf_msgbuf *msgbuf;
	u32 flowid;

	msgbuf = container_of(worker, struct brcmf_msgbuf, txflow_work);
	for_each_set_bit(flowid, msgbuf->flow_map, msgbuf->max_flowrings) {
		clear_bit(flowid, msgbuf->flow_map);
		brcmf_msgbuf_txflow(msgbuf, flowid);
	}
}


static int brcmf_msgbuf_schedule_txdata(struct brcmf_msgbuf *msgbuf, u32 flowid,
					bool force)
{
	struct brcmf_commonring *commonring;

	set_bit(flowid, msgbuf->flow_map);
	commonring = msgbuf->flowrings[flowid];
	if ((force) || (atomic_read(&commonring->outstanding_tx) <
			BRCMF_MSGBUF_DELAY_TXWORKER_THRS))
		queue_work(msgbuf->txflow_wq, &msgbuf->txflow_work);

	return 0;
}


static int brcmf_msgbuf_tx_queue_data(struct brcmf_pub *drvr, int ifidx,
				      struct sk_buff *skb)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_flowring *flow = msgbuf->flow;
	struct ethhdr *eh = (struct ethhdr *)(skb->data);
	u32 flowid;
	u32 queue_count;
	bool force;

	flowid = brcmf_flowring_lookup(flow, eh->h_dest, skb->priority, ifidx);
	if (flowid == BRCMF_FLOWRING_INVALID_ID) {
		flowid = brcmf_msgbuf_flowring_create(msgbuf, ifidx, skb);
		if (flowid == BRCMF_FLOWRING_INVALID_ID) {
			return -ENOMEM;
		} else {
			brcmf_flowring_enqueue(flow, flowid, skb);
			return 0;
		}
	}
	queue_count = brcmf_flowring_enqueue(flow, flowid, skb);
	force = ((queue_count % BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS) == 0);
	brcmf_msgbuf_schedule_txdata(msgbuf, flowid, force);

	return 0;
}


static void
brcmf_msgbuf_configure_addr_mode(struct brcmf_pub *drvr, int ifidx,
				 enum proto_addr_mode addr_mode)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;

	brcmf_flowring_configure_addr_mode(msgbuf->flow, ifidx, addr_mode);
}


static void
brcmf_msgbuf_delete_peer(struct brcmf_pub *drvr, int ifidx, u8 peer[ETH_ALEN])
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;

	brcmf_flowring_delete_peer(msgbuf->flow, ifidx, peer);
}


static void
brcmf_msgbuf_add_tdls_peer(struct brcmf_pub *drvr, int ifidx, u8 peer[ETH_ALEN])
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;

	brcmf_flowring_add_tdls_peer(msgbuf->flow, ifidx, peer);
}


static void
brcmf_msgbuf_process_ioctl_complete(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct msgbuf_ioctl_resp_hdr *ioctl_resp;
	u32 pktid;
	u16 trans_id;

	ioctl_resp = (struct msgbuf_ioctl_resp_hdr *)buf;
	pktid = le32_to_cpu(ioctl_resp->msg.request_id);
	trans_id = le16_to_cpu(ioctl_resp->trans_id);

	/* Replenish the consumed ioctl-response buffer regardless. */
	if (msgbuf->cur_ioctlrespbuf)
		msgbuf->cur_ioctlrespbuf--;
	brcmf_msgbuf_rxbuf_ioctlresp_post(msgbuf);

	/* The driver only ever has one ioctl outstanding. A completion whose
	 * transaction id does not match the request in flight is stale (e.g.
	 * a late response to a command that already timed out); waking the
	 * waiter with it would hand back the wrong status. Drop it and free
	 * its response buffer.
	 */
	if (trans_id != (u16)msgbuf->reqid) {
		struct sk_buff *skb;

		bphy_err(msgbuf->drvr,
			 "stale ioctl resp cmd=%u trans_id=%u want=%u\n",
			 le32_to_cpu(ioctl_resp->cmd), trans_id,
			 (u16)msgbuf->reqid);
		skb = brcmf_msgbuf_get_pktid(msgbuf->drvr->bus_if->dev,
					     msgbuf->rx_pktids, pktid);
		if (skb)
			brcmu_pkt_buf_free_skb(skb);
		return;
	}

	msgbuf->ioctl_resp_status =
			(s16)le16_to_cpu(ioctl_resp->compl_hdr.status);
	msgbuf->ioctl_resp_ret_len = le16_to_cpu(ioctl_resp->resp_len);
	msgbuf->ioctl_resp_pktid = pktid;

	brcmf_msgbuf_ioctl_resp_wake(msgbuf);
}


static void
brcmf_msgbuf_tx_done(struct brcmf_msgbuf *msgbuf, u32 pktid, u16 flowid,
		     u8 ifidx)
{
	struct brcmf_commonring *commonring;
	struct sk_buff *skb;

	skb = brcmf_msgbuf_get_pktid(msgbuf->drvr->bus_if->dev,
				     msgbuf->tx_pktids, pktid);
	if (!skb)
		return;

	/* Callers hand us a flowring index already biased down by
	 * BRCMF_H2D_MSGRING_FLOWRING_IDSTART, so an id below that start has
	 * wrapped and is caught here too.  Reclaim the packet id first, then
	 * validate, so a bogus id costs neither the skb nor a pool slot.
	 */
	if (flowid >= msgbuf->max_flowrings) {
		bphy_err(msgbuf->drvr, "tx status for invalid flowid %u\n",
			 flowid);
		brcmf_txfinalize(brcmf_get_ifp(msgbuf->drvr, ifidx), skb,
				 false);
		return;
	}

	set_bit(flowid, msgbuf->txstatus_done_map);
	commonring = msgbuf->flowrings[flowid];
	atomic_dec(&commonring->outstanding_tx);

	brcmf_txfinalize(brcmf_get_ifp(msgbuf->drvr, ifidx), skb, true);
}

static void
brcmf_msgbuf_process_txstatus(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct msgbuf_tx_status *tx_status = (struct msgbuf_tx_status *)buf;
	u16 flowid = le16_to_cpu(tx_status->compl_hdr.flow_ring_id);

	flowid -= BRCMF_H2D_MSGRING_FLOWRING_IDSTART;
	brcmf_msgbuf_tx_done(msgbuf, le32_to_cpu(tx_status->msg.request_id),
			     flowid, tx_status->msg.ifidx);
}

/* MSGBUF_TYPE_TX_STATUS_AGGR: one head slot carries the flowring/if context and
 * up to BRCMF_TXCPL_AGGR_CNT request_ids; larger bursts continue in ext slots
 * (BRCMF_TXCPL_AGGR_CNT_EXT ids each). Returns the number of ring slots the
 * burst consumed (>=1), so the drain loop advances the read pointer correctly.
 * @avail bounds how many contiguous slots the caller has; a burst that would
 * exceed it (a ring-wrap straddle the firmware is not expected to emit) is
 * truncated rather than read out of bounds. */
static u16
brcmf_msgbuf_process_txstatus_aggr(struct brcmf_msgbuf *msgbuf, void *buf,
				   u16 avail, u16 item_len)
{
	struct msgbuf_tx_status_aggr *head = (struct msgbuf_tx_status_aggr *)buf;
	struct msgbuf_tx_status_aggr_ext *ext;
	u8 pending = head->aggr.aggr_cnt;
	u8 ifidx = head->compl_aggr.if_id;
	u16 flowid = le16_to_cpu(head->compl_aggr.ring_id);
	u16 consumed = 1;
	u8 n, j;

	if (!pending)
		return 1;
	flowid -= BRCMF_H2D_MSGRING_FLOWRING_IDSTART;

	n = min_t(u8, pending, BRCMF_TXCPL_AGGR_CNT);
	for (j = 0; j < n; j++)
		brcmf_msgbuf_tx_done(msgbuf, le32_to_cpu(head->request_id[j]),
				     flowid, ifidx);
	pending -= n;

	while (pending) {
		if (consumed >= avail) {
			bphy_err(msgbuf->drvr,
				 "txstatus aggr burst straddles ring end (%u left)\n",
				 pending);
			break;
		}
		ext = (struct msgbuf_tx_status_aggr_ext *)
			((u8 *)buf + (size_t)consumed * item_len);
		n = min_t(u8, pending, BRCMF_TXCPL_AGGR_CNT_EXT);
		for (j = 0; j < n; j++)
			brcmf_msgbuf_tx_done(msgbuf,
					     le32_to_cpu(ext->request_id[j]),
					     flowid, ifidx);
		pending -= n;
		consumed++;
	}

	return consumed;
}


/* Refill the RX skb reserve up to rxpool_max, off the RX hot path. Runs in its
 * own kthread so it can allocate with GFP_KERNEL (sleep/compact) without ever
 * stalling the RX-completion drain. It only touches the rxpool_q list -- never
 * the msgbuf rings -- so the lock-free single-writer RXPOST ring is unaffected.
 */
static int brcmf_msgbuf_rxpool_thread(void *data)
{
	struct brcmf_msgbuf *msgbuf = data;
	struct sk_buff *skb;
	int attempts;

	while (!kthread_should_stop()) {
		wait_event_interruptible(msgbuf->rxpool_wq,
					 atomic_xchg(&msgbuf->rxpool_kick, 0) ||
					 kthread_should_stop());
		if (kthread_should_stop())
			break;

		attempts = 0;
		while (skb_queue_len(&msgbuf->rxpool_q) < msgbuf->rxpool_max) {
			skb = __netdev_alloc_skb(NULL, msgbuf->rxpool_bufsz,
						 GFP_KERNEL);
			if (!skb) {
				if (++attempts >= 10)
					break;
				msleep(500);
				continue;
			}
			/* match brcmu_pkt_buf_get_skb() layout exactly */
			skb_put(skb, msgbuf->rxpool_bufsz);
			skb->priority = 0;
			skb_queue_tail(&msgbuf->rxpool_q, skb);
		}
	}
	skb_queue_purge(&msgbuf->rxpool_q);
	return 0;
}

static int brcmf_msgbuf_rxpool_init(struct brcmf_msgbuf *msgbuf)
{
	skb_queue_head_init(&msgbuf->rxpool_q);
	init_waitqueue_head(&msgbuf->rxpool_wq);
	atomic_set(&msgbuf->rxpool_kick, 0);
	msgbuf->rxpool_max = BRCMF_MSGBUF_RXPOOL_MAX;
	msgbuf->rxpool_bufsz = BRCMF_MSGBUF_MAX_PKT_SIZE;
	msgbuf->rxpool_thread = kthread_run(brcmf_msgbuf_rxpool_thread, msgbuf,
					    "brcmf_rxpool");
	if (IS_ERR(msgbuf->rxpool_thread)) {
		msgbuf->rxpool_thread = NULL;
		return -ENOMEM;
	}
	/* warm the reserve before the first data_fill */
	atomic_set(&msgbuf->rxpool_kick, 1);
	wake_up(&msgbuf->rxpool_wq);
	return 0;
}

static void brcmf_msgbuf_rxpool_deinit(struct brcmf_msgbuf *msgbuf)
{
	if (msgbuf->rxpool_thread) {
		kthread_stop(msgbuf->rxpool_thread);
		msgbuf->rxpool_thread = NULL;
	}
	skb_queue_purge(&msgbuf->rxpool_q);
}

static u32 brcmf_msgbuf_rxbuf_data_post(struct brcmf_msgbuf *msgbuf, u32 count)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct brcmf_commonring *commonring;
	void *ret_ptr;
	struct sk_buff *skb;
	u16 alloced;
	u32 pktlen;
	dma_addr_t physaddr;
	struct msgbuf_rx_bufpost *rx_bufpost;
	u64 address;
	u32 pktid;
	u32 i;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_RXPOST_SUBMIT];
	ret_ptr = brcmf_commonring_reserve_for_write_multiple(commonring,
							      count,
							      &alloced);
	if (!ret_ptr) {
		brcmf_dbg(MSGBUF, "Failed to reserve space in commonring\n");
		return 0;
	}

	for (i = 0; i < alloced; i++) {
		rx_bufpost = (struct msgbuf_rx_bufpost *)ret_ptr;
		memset(rx_bufpost, 0, sizeof(*rx_bufpost));

		skb = brcmu_pkt_buf_get_skb(BRCMF_MSGBUF_MAX_PKT_SIZE);
		if (!skb) {
			/* GFP_ATOMIC alloc failed (memory pressure): take a
			 * pre-allocated skb from the reserve so the re-post does
			 * not stall and the dongle's packet pool cannot starve.
			 * Kick the thread to top the reserve back up. */
			skb = skb_dequeue(&msgbuf->rxpool_q);
			if (skb) {
				atomic_set(&msgbuf->rxpool_kick, 1);
				wake_up(&msgbuf->rxpool_wq);
			}
		}

		if (skb == NULL) {
			bphy_err(drvr, "Failed to alloc SKB\n");
			brcmf_commonring_write_cancel(commonring, alloced - i);
			break;
		}

		pktlen = skb->len;
		if (brcmf_msgbuf_alloc_pktid(msgbuf->drvr->bus_if->dev,
					     msgbuf->rxdata_pktids, skb, 0,
					     &physaddr, &pktid)) {
			dev_kfree_skb_any(skb);
			bphy_err(drvr, "No PKTID available !!\n");
			brcmf_commonring_write_cancel(commonring, alloced - i);
			break;
		}

		if (msgbuf->rx_metadata_offset) {
			address = (u64)physaddr;
			rx_bufpost->metadata_buf_len =
				cpu_to_le16(msgbuf->rx_metadata_offset);
			rx_bufpost->metadata_buf_addr.high_addr =
				cpu_to_le32(address >> 32);
			rx_bufpost->metadata_buf_addr.low_addr =
				cpu_to_le32(address & 0xffffffff);

			skb_pull(skb, msgbuf->rx_metadata_offset);
			pktlen = skb->len;
			physaddr += msgbuf->rx_metadata_offset;
		}
		rx_bufpost->msg.msgtype = MSGBUF_TYPE_RXBUF_POST;
		rx_bufpost->msg.request_id = cpu_to_le32(pktid);

		address = (u64)physaddr;
		rx_bufpost->data_buf_len = cpu_to_le16((u16)pktlen);
		rx_bufpost->data_buf_addr.high_addr =
			cpu_to_le32(address >> 32);
		rx_bufpost->data_buf_addr.low_addr =
			cpu_to_le32(address & 0xffffffff);

		ret_ptr += brcmf_commonring_len_item(commonring);
	}

	if (i)
		brcmf_commonring_write_complete(commonring);

	return i;
}


static void
brcmf_msgbuf_rxbuf_data_fill(struct brcmf_msgbuf *msgbuf)
{
	u32 fillbufs;
	u32 retcount;

	fillbufs = msgbuf->max_rxbufpost - msgbuf->rxbufpost;

	while (fillbufs) {
		retcount = brcmf_msgbuf_rxbuf_data_post(msgbuf, fillbufs);
		if (!retcount)
			break;
		msgbuf->rxbufpost += retcount;
		fillbufs -= retcount;
	}
}


static void
brcmf_msgbuf_update_rxbufpost_count(struct brcmf_msgbuf *msgbuf, u16 rxcnt)
{
	msgbuf->rxbufpost -= rxcnt;
	if (msgbuf->rxbufpost <= (msgbuf->max_rxbufpost -
				  BRCMF_MSGBUF_RXBUFPOST_THRESHOLD)) {
		/* refill the reserve concurrently with this burst of reposts */
		atomic_set(&msgbuf->rxpool_kick, 1);
		wake_up(&msgbuf->rxpool_wq);
		brcmf_msgbuf_rxbuf_data_fill(msgbuf);
	}
	{
		/* DBG: how low does the posted-buffer count get under load? A
		 * drop toward 0 means the host re-post can't keep up (drain-rate
		 * bottleneck); staying near max means the pool starves elsewhere. */
		static u32 dbg_min = 0xffffffff;

		if (msgbuf->rxbufpost < dbg_min) {
			dbg_min = msgbuf->rxbufpost;
			if (dbg_min < msgbuf->max_rxbufpost / 2)
				bphy_err(msgbuf->drvr,
					 "DBG rxbufpost min=%u (max=%u)\n",
					 dbg_min, msgbuf->max_rxbufpost);
		}
	}
}


static u32
brcmf_msgbuf_rxbuf_ctrl_post(struct brcmf_msgbuf *msgbuf, bool event_buf,
			     u32 count)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct brcmf_commonring *commonring;
	void *ret_ptr;
	struct sk_buff *skb;
	u16 alloced;
	u32 pktlen;
	dma_addr_t physaddr;
	struct msgbuf_rx_ioctl_resp_or_event *rx_bufpost;
	u64 address;
	u32 pktid;
	u32 i;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write_multiple(commonring,
							      count,
							      &alloced);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		return 0;
	}

	for (i = 0; i < alloced; i++) {
		rx_bufpost = (struct msgbuf_rx_ioctl_resp_or_event *)ret_ptr;
		memset(rx_bufpost, 0, sizeof(*rx_bufpost));

		skb = brcmu_pkt_buf_get_skb(BRCMF_MSGBUF_MAX_CTL_PKT_SIZE);

		if (skb == NULL) {
			bphy_err(drvr, "Failed to alloc SKB\n");
			brcmf_commonring_write_cancel(commonring, alloced - i);
			break;
		}

		pktlen = skb->len;
		if (brcmf_msgbuf_alloc_pktid(msgbuf->drvr->bus_if->dev,
					     msgbuf->rx_pktids, skb, 0,
					     &physaddr, &pktid)) {
			dev_kfree_skb_any(skb);
			bphy_err(drvr, "No PKTID available !!\n");
			brcmf_commonring_write_cancel(commonring, alloced - i);
			break;
		}
		if (event_buf)
			rx_bufpost->msg.msgtype = MSGBUF_TYPE_EVENT_BUF_POST;
		else
			rx_bufpost->msg.msgtype =
				MSGBUF_TYPE_IOCTLRESP_BUF_POST;
		rx_bufpost->msg.request_id = cpu_to_le32(pktid);

		address = (u64)physaddr;
		rx_bufpost->host_buf_len = cpu_to_le16((u16)pktlen);
		rx_bufpost->host_buf_addr.high_addr =
			cpu_to_le32(address >> 32);
		rx_bufpost->host_buf_addr.low_addr =
			cpu_to_le32(address & 0xffffffff);

		ret_ptr += brcmf_commonring_len_item(commonring);
	}

	if (i)
		brcmf_commonring_write_complete(commonring);

	brcmf_commonring_unlock(commonring);

	return i;
}


static void brcmf_msgbuf_rxbuf_ioctlresp_post(struct brcmf_msgbuf *msgbuf)
{
	u32 count;

	count = msgbuf->max_ioctlrespbuf - msgbuf->cur_ioctlrespbuf;
	count = brcmf_msgbuf_rxbuf_ctrl_post(msgbuf, false, count);
	msgbuf->cur_ioctlrespbuf += count;
}


static void brcmf_msgbuf_rxbuf_event_post(struct brcmf_msgbuf *msgbuf)
{
	u32 count;

	count = msgbuf->max_eventbuf - msgbuf->cur_eventbuf;
	count = brcmf_msgbuf_rxbuf_ctrl_post(msgbuf, true, count);
	msgbuf->cur_eventbuf += count;
}


static void brcmf_msgbuf_process_event(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_rx_event *event;
	u32 idx;
	u16 buflen;
	struct sk_buff *skb;
	struct brcmf_if *ifp;

	event = (struct msgbuf_rx_event *)buf;
	idx = le32_to_cpu(event->msg.request_id);
	buflen = le16_to_cpu(event->event_data_len);

	if (msgbuf->cur_eventbuf)
		msgbuf->cur_eventbuf--;
	brcmf_msgbuf_rxbuf_event_post(msgbuf);

	skb = brcmf_msgbuf_get_pktid(msgbuf->drvr->bus_if->dev,
				     msgbuf->rx_pktids, idx);
	if (!skb)
		return;

	if (msgbuf->rx_dataoffset)
		skb_pull(skb, msgbuf->rx_dataoffset);

	skb_trim(skb, buflen);

	ifp = brcmf_get_ifp(msgbuf->drvr, event->msg.ifidx);
	if (!ifp || !ifp->ndev) {
		bphy_err(drvr, "Received pkt for invalid ifidx %d\n",
			 event->msg.ifidx);
		goto exit;
	}

	skb->protocol = eth_type_trans(skb, ifp->ndev);

	brcmf_fweh_process_skb(ifp->drvr, skb, 0, GFP_KERNEL);

exit:
	brcmu_pkt_buf_free_skb(skb);
}


static void
brcmf_msgbuf_rx_deliver(struct brcmf_msgbuf *msgbuf, u32 pktid, u16 data_offset,
			u16 data_len, u16 flags, u8 ifidx)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct sk_buff *skb;
	struct brcmf_if *ifp;

	skb = brcmf_msgbuf_get_pktid(msgbuf->drvr->bus_if->dev,
				     msgbuf->rxdata_pktids, pktid);
	if (!skb)
		return;

	if (data_offset)
		skb_pull(skb, data_offset);
	else if (msgbuf->rx_dataoffset)
		skb_pull(skb, msgbuf->rx_dataoffset);

	skb_trim(skb, data_len);

	if ((flags & BRCMF_MSGBUF_PKT_FLAGS_FRAME_MASK) ==
	    BRCMF_MSGBUF_PKT_FLAGS_FRAME_802_11) {
		ifp = msgbuf->drvr->mon_if;

		if (!ifp) {
			bphy_err(drvr, "Received unexpected monitor pkt\n");
			brcmu_pkt_buf_free_skb(skb);
			return;
		}

		brcmf_netif_mon_rx(ifp, skb);
		return;
	}

	ifp = brcmf_get_ifp(msgbuf->drvr, ifidx);
	if (!ifp || !ifp->ndev) {
		bphy_err(drvr, "Received pkt for invalid ifidx %d\n", ifidx);
		brcmu_pkt_buf_free_skb(skb);
		return;
	}

	skb->protocol = eth_type_trans(skb, ifp->ndev);
	brcmf_netif_rx(ifp, skb);
}

static void
brcmf_msgbuf_process_rx_complete(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct msgbuf_rx_complete *rx_complete = (struct msgbuf_rx_complete *)buf;

	brcmf_msgbuf_update_rxbufpost_count(msgbuf, 1);
	brcmf_msgbuf_rx_deliver(msgbuf,
				le32_to_cpu(rx_complete->msg.request_id),
				le16_to_cpu(rx_complete->data_offset),
				le16_to_cpu(rx_complete->data_len),
				le16_to_cpu(rx_complete->flags),
				rx_complete->msg.ifidx);
}

/* MSGBUF_TYPE_RX_CMPLT_AGGR: one head slot carries the interface context and up
 * to BRCMF_RXCPL_AGGR_CNT compact rx items; larger bursts continue in ext slots
 * (BRCMF_RXCPL_AGGR_CNT_EXT items each). Returns the number of ring slots the
 * burst consumed (>=1). @avail bounds the contiguous slots available; see
 * brcmf_msgbuf_process_txstatus_aggr for the truncation contract. */
static u16
brcmf_msgbuf_process_rx_complete_aggr(struct brcmf_msgbuf *msgbuf, void *buf,
				      u16 avail, u16 item_len)
{
	struct msgbuf_rx_complete_aggr *head =
		(struct msgbuf_rx_complete_aggr *)buf;
	struct msgbuf_rx_complete_aggr_ext *ext;
	struct msgbuf_rx_cmpl_item *it;
	u8 pending = head->aggr.aggr_cnt;
	u8 ifidx = head->compl_aggr.if_id;
	u16 consumed = 1;
	u16 delivered = 0;
	u8 n, j;

	if (!pending)
		return 1;

	n = min_t(u8, pending, BRCMF_RXCPL_AGGR_CNT);
	for (j = 0; j < n; j++) {
		it = &head->item[j];
		brcmf_msgbuf_rx_deliver(msgbuf, le32_to_cpu(it->request_id),
					it->data_offset,
					le16_to_cpu(it->data_len),
					it->flags, ifidx);
	}
	pending -= n;
	delivered += n;

	while (pending) {
		if (consumed >= avail) {
			bphy_err(msgbuf->drvr,
				 "rxcpl aggr burst straddles ring end (%u left)\n",
				 pending);
			break;
		}
		ext = (struct msgbuf_rx_complete_aggr_ext *)
			((u8 *)buf + (size_t)consumed * item_len);
		n = min_t(u8, pending, BRCMF_RXCPL_AGGR_CNT_EXT);
		for (j = 0; j < n; j++) {
			it = &ext->item[j];
			brcmf_msgbuf_rx_deliver(msgbuf,
						le32_to_cpu(it->request_id),
						it->data_offset,
						le16_to_cpu(it->data_len),
						it->flags, ifidx);
		}
		pending -= n;
		delivered += n;
		consumed++;
	}

	/* one posted rx buffer was consumed per delivered packet */
	brcmf_msgbuf_update_rxbufpost_count(msgbuf, delivered);
	return consumed;
}

static void brcmf_msgbuf_process_gen_status(struct brcmf_msgbuf *msgbuf,
					    void *buf)
{
	struct msgbuf_gen_status *gen_status = buf;
	struct brcmf_pub *drvr = msgbuf->drvr;
	int err;

	err = le16_to_cpu(gen_status->compl_hdr.status);
	if (err)
		bphy_err(drvr, "Firmware reported general error: %d\n", err);
}

static void brcmf_msgbuf_process_ring_status(struct brcmf_msgbuf *msgbuf,
					     void *buf)
{
	struct msgbuf_ring_status *ring_status = buf;
	struct brcmf_pub *drvr = msgbuf->drvr;
	int err;

	err = le16_to_cpu(ring_status->compl_hdr.status);
	if (err) {
		int ring = le16_to_cpu(ring_status->compl_hdr.flow_ring_id);

		bphy_err(drvr, "Firmware reported ring %d error: %d\n", ring,
			 err);
	}
}

static void
brcmf_msgbuf_process_flow_ring_create_response(struct brcmf_msgbuf *msgbuf,
					       void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_flowring_create_resp *flowring_create_resp;
	u16 status;
	u16 flowid;
	u16 flow_ring_id;

	flowring_create_resp = (struct msgbuf_flowring_create_resp *)buf;

	flow_ring_id = le16_to_cpu(flowring_create_resp->compl_hdr.flow_ring_id);
	status =  le16_to_cpu(flowring_create_resp->compl_hdr.status);

	if (!brcmf_msgbuf_get_flowid(msgbuf, flow_ring_id, &flowid))
		return;

	if (status) {
		bphy_err(drvr, "Flowring creation failed, code %d\n", status);
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return;
	}
	brcmf_dbg(MSGBUF, "Flowring %d Create response status %d\n", flowid,
		  status);

	brcmf_flowring_open(msgbuf->flow, flowid);

	brcmf_msgbuf_schedule_txdata(msgbuf, flowid, true);
}


static void
brcmf_msgbuf_process_flow_ring_delete_response(struct brcmf_msgbuf *msgbuf,
					       void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_flowring_delete_resp *flowring_delete_resp;
	u16 status;
	u16 flowid;
	u16 flow_ring_id;

	flowring_delete_resp = (struct msgbuf_flowring_delete_resp *)buf;

	flow_ring_id = le16_to_cpu(flowring_delete_resp->compl_hdr.flow_ring_id);
	status =  le16_to_cpu(flowring_delete_resp->compl_hdr.status);

	if (!brcmf_msgbuf_get_flowid(msgbuf, flow_ring_id, &flowid))
		return;

	if (status) {
		bphy_err(drvr, "Flowring deletion failed, code %d\n", status);
		brcmf_flowring_delete(msgbuf->flow, flowid);
		return;
	}
	brcmf_dbg(MSGBUF, "Flowring %d Delete response status %d\n", flowid,
		  status);

	brcmf_msgbuf_remove_flowring(msgbuf, flowid);
}


static void brcmf_msgbuf_process_d2h_mailbox_data(struct brcmf_msgbuf *msgbuf,
						  void *buf)
{
	struct msgbuf_d2h_mailbox_data *d2h_mb_data = buf;
	struct brcmf_pub *drvr = msgbuf->drvr;

	brcmf_bus_d2h_mb_rx(drvr->bus_if, le32_to_cpu(d2h_mb_data->data));
}


static void brcmf_msgbuf_process_msgtype(struct brcmf_msgbuf *msgbuf, void *buf)
{
	struct brcmf_pub *drvr = msgbuf->drvr;
	struct msgbuf_common_hdr *msg;

	msg = (struct msgbuf_common_hdr *)buf;
	switch (msg->msgtype) {
	case MSGBUF_TYPE_GEN_STATUS:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_GEN_STATUS\n");
		brcmf_msgbuf_process_gen_status(msgbuf, buf);
		break;
	case MSGBUF_TYPE_RING_STATUS:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_RING_STATUS\n");
		brcmf_msgbuf_process_ring_status(msgbuf, buf);
		break;
	case MSGBUF_TYPE_FLOW_RING_CREATE_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_FLOW_RING_CREATE_CMPLT\n");
		brcmf_msgbuf_process_flow_ring_create_response(msgbuf, buf);
		break;
	case MSGBUF_TYPE_FLOW_RING_DELETE_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_FLOW_RING_DELETE_CMPLT\n");
		brcmf_msgbuf_process_flow_ring_delete_response(msgbuf, buf);
		break;
	case MSGBUF_TYPE_IOCTLPTR_REQ_ACK:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_IOCTLPTR_REQ_ACK\n");
		break;
	case MSGBUF_TYPE_IOCTL_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_IOCTL_CMPLT\n");
		brcmf_msgbuf_process_ioctl_complete(msgbuf, buf);
		break;
	case MSGBUF_TYPE_WL_EVENT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_WL_EVENT\n");
		brcmf_msgbuf_process_event(msgbuf, buf);
		break;
	case MSGBUF_TYPE_TX_STATUS:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_TX_STATUS\n");
		brcmf_msgbuf_process_txstatus(msgbuf, buf);
		break;
	case MSGBUF_TYPE_RX_CMPLT:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_RX_CMPLT\n");
		brcmf_msgbuf_process_rx_complete(msgbuf, buf);
		break;
	case MSGBUF_TYPE_D2H_MAILBOX_DATA:
		brcmf_dbg(MSGBUF, "MSGBUF_TYPE_D2H_MAILBOX_DATA\n");
		brcmf_msgbuf_process_d2h_mailbox_data(msgbuf, buf);
		break;
	default:
		bphy_err(drvr, "Unsupported msgtype %d\n", msg->msgtype);
		break;
	}
}


static void brcmf_msgbuf_process_rx(struct brcmf_msgbuf *msgbuf,
				    struct brcmf_commonring *commonring)
{
	void *buf;
	u16 count;
	u16 processed;
	u16 item_len;

again:
	buf = brcmf_commonring_get_read_ptr(commonring, &count);
	if (buf == NULL)
		return;

	item_len = brcmf_commonring_len_item(commonring);
	processed = 0;
	while (count) {
		void *msg = buf + msgbuf->rx_dataoffset;
		u16 consumed = 1;

		/* With HOSTCAP_AGGR the dongle may pack several completions into
		 * one or more contiguous ring slots (the head slot's msgtype
		 * flags the burst). get_read_ptr never returns a run that spans
		 * the ring wrap, so a whole burst is always contiguous here and
		 * @count bounds how far the aggr handler may walk. */
		if (msgbuf->aggr_enab &&
		    ((struct msgbuf_common_hdr *)msg)->msgtype ==
		    MSGBUF_TYPE_RX_CMPLT_AGGR)
			consumed = brcmf_msgbuf_process_rx_complete_aggr(msgbuf,
					msg, count, item_len);
		else if (msgbuf->aggr_enab &&
			 ((struct msgbuf_common_hdr *)msg)->msgtype ==
			 MSGBUF_TYPE_TX_STATUS_AGGR)
			consumed = brcmf_msgbuf_process_txstatus_aggr(msgbuf,
					msg, count, item_len);
		else
			brcmf_msgbuf_process_msgtype(msgbuf, msg);

		buf += (size_t)consumed * item_len;
		processed += consumed;
		count -= consumed;
		if (processed >= BRCMF_MSGBUF_UPDATE_RX_PTR_THRS) {
			brcmf_commonring_read_complete(commonring, processed);
			processed = 0;
		}
	}
	if (processed)
		brcmf_commonring_read_complete(commonring, processed);

	if (commonring->r_ptr == 0)
		goto again;
}


int brcmf_proto_msgbuf_rx_trigger(struct device *dev)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(dev);
	struct brcmf_pub *drvr = bus_if->drvr;
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	void *buf;
	u32 flowid;
	int qlen;

	buf = msgbuf->commonrings[BRCMF_D2H_MSGRING_RX_COMPLETE];
	brcmf_msgbuf_process_rx(msgbuf, buf);
	buf = msgbuf->commonrings[BRCMF_D2H_MSGRING_TX_COMPLETE];
	brcmf_msgbuf_process_rx(msgbuf, buf);
	buf = msgbuf->commonrings[BRCMF_D2H_MSGRING_CONTROL_COMPLETE];
	brcmf_msgbuf_process_rx(msgbuf, buf);

	for_each_set_bit(flowid, msgbuf->txstatus_done_map,
			 msgbuf->max_flowrings) {
		clear_bit(flowid, msgbuf->txstatus_done_map);
		commonring = msgbuf->flowrings[flowid];
		qlen = brcmf_flowring_qlen(msgbuf->flow, flowid);
		if ((qlen > BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS) ||
		    ((qlen) && (atomic_read(&commonring->outstanding_tx) <
				BRCMF_MSGBUF_TRICKLE_TXWORKER_THRS)))
			brcmf_msgbuf_schedule_txdata(msgbuf, flowid, true);
	}

	return 0;
}


void brcmf_msgbuf_delete_flowring(struct brcmf_pub *drvr, u16 flowid)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct msgbuf_tx_flowring_delete_req *delete;
	struct brcmf_commonring *commonring;
	struct brcmf_commonring *commonring_del = msgbuf->flowrings[flowid];
	struct brcmf_flowring *flow = msgbuf->flow;
	void *ret_ptr;
	u8 ifidx;
	int err;
	int retry = BRCMF_MAX_TXSTATUS_WAIT_RETRIES;

	/* make sure it is not in txflow */
	brcmf_commonring_lock(commonring_del);
	flow->rings[flowid]->status = RING_CLOSING;
	brcmf_commonring_unlock(commonring_del);

	/* wait for commonring txflow finished */
	while (retry && atomic_read(&commonring_del->outstanding_tx)) {
		usleep_range(5000, 10000);
		retry--;
	}
	if (!retry) {
		brcmf_err("timed out waiting for txstatus\n");
		atomic_set(&commonring_del->outstanding_tx, 0);
	}

	/* no need to submit if firmware can not be reached */
	if (drvr->bus_if->state != BRCMF_BUS_UP) {
		brcmf_dbg(MSGBUF, "bus down, flowring will be removed\n");
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return;
	}

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "FW unaware, flowring will be removed !!\n");
		brcmf_commonring_unlock(commonring);
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
		return;
	}

	delete = (struct msgbuf_tx_flowring_delete_req *)ret_ptr;

	ifidx = brcmf_flowring_ifidx_get(msgbuf->flow, flowid);

	delete->msg.msgtype = MSGBUF_TYPE_FLOW_RING_DELETE;
	delete->msg.ifidx = ifidx;
	delete->msg.request_id = 0;

	delete->flow_ring_id = cpu_to_le16(flowid +
					   BRCMF_H2D_MSGRING_FLOWRING_IDSTART);
	delete->reason = 0;

	brcmf_dbg(MSGBUF, "Send Flow Delete Req flow ID %d, ifindex %d\n",
		  flowid, ifidx);

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);
	if (err) {
		bphy_err(drvr, "Failed to submit RING_DELETE, flowring will be removed\n");
		brcmf_msgbuf_remove_flowring(msgbuf, flowid);
	}
}


int brcmf_msgbuf_h2d_mb_write(struct brcmf_pub *drvr, u32 data)
{
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	struct msgbuf_h2d_mailbox_data *request;
	void *ret_ptr;
	int err;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	brcmf_commonring_lock(commonring);
	ret_ptr = brcmf_commonring_reserve_for_write(commonring);
	if (!ret_ptr) {
		bphy_err(drvr, "Failed to reserve space in commonring\n");
		brcmf_commonring_unlock(commonring);
		return -ENOMEM;
	}

	request = (struct msgbuf_h2d_mailbox_data *)ret_ptr;
	request->msg.msgtype = MSGBUF_TYPE_H2D_MAILBOX_DATA;
	request->msg.ifidx = -1;
	request->msg.flags = 0;
	request->msg.request_id = 0;
	request->data = data;

	err = brcmf_commonring_write_complete(commonring);
	brcmf_commonring_unlock(commonring);

	return err;
}


#ifdef DEBUG
static int brcmf_msgbuf_stats_read(struct seq_file *seq, void *data)
{
	struct brcmf_bus *bus_if = dev_get_drvdata(seq->private);
	struct brcmf_pub *drvr = bus_if->drvr;
	struct brcmf_msgbuf *msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
	struct brcmf_commonring *commonring;
	u16 i;
	struct brcmf_flowring_ring *ring;
	struct brcmf_flowring_hash *hash;

	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_CONTROL_SUBMIT];
	seq_printf(seq, "h2d_ctl_submit: rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_H2D_MSGRING_RXPOST_SUBMIT];
	seq_printf(seq, "h2d_rx_submit:  rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_D2H_MSGRING_CONTROL_COMPLETE];
	seq_printf(seq, "d2h_ctl_cmplt:  rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_D2H_MSGRING_TX_COMPLETE];
	seq_printf(seq, "d2h_tx_cmplt:   rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);
	commonring = msgbuf->commonrings[BRCMF_D2H_MSGRING_RX_COMPLETE];
	seq_printf(seq, "d2h_rx_cmplt:   rp %4u, wp %4u, depth %4u\n",
		   commonring->r_ptr, commonring->w_ptr, commonring->depth);

	seq_printf(seq, "\nh2d_flowrings: depth %u\n",
		   BRCMF_H2D_TXFLOWRING_MAX_ITEM);
	seq_puts(seq, "Active flowrings:\n");
	for (i = 0; i < msgbuf->flow->nrofrings; i++) {
		if (!msgbuf->flow->rings[i])
			continue;
		ring = msgbuf->flow->rings[i];
		if (ring->status != RING_OPEN)
			continue;
		commonring = msgbuf->flowrings[i];
		hash = &msgbuf->flow->hash[ring->hash_id];
		seq_printf(seq, "id %3u: rp %4u, wp %4u, qlen %4u, blocked %u\n"
				"        ifidx %u, fifo %u, da %pM\n",
				i, commonring->r_ptr, commonring->w_ptr,
				skb_queue_len(&ring->skblist), ring->blocked,
				hash->ifidx, hash->fifo, hash->mac);
	}

	return 0;
}
#else
static int brcmf_msgbuf_stats_read(struct seq_file *seq, void *data)
{
	return 0;
}
#endif

static void brcmf_msgbuf_debugfs_create(struct brcmf_pub *drvr)
{
	brcmf_debugfs_add_entry(drvr, "msgbuf_stats", brcmf_msgbuf_stats_read);
}

int brcmf_proto_msgbuf_attach(struct brcmf_pub *drvr)
{
	struct brcmf_bus_msgbuf *if_msgbuf;
	struct brcmf_msgbuf *msgbuf;
	u64 address;
	u32 count;

	if_msgbuf = drvr->bus_if->msgbuf;

	if (if_msgbuf->max_flowrings >= BRCMF_FLOWRING_HASHSIZE) {
		bphy_err(drvr, "driver not configured for this many flowrings %d\n",
			 if_msgbuf->max_flowrings);
		if_msgbuf->max_flowrings = BRCMF_FLOWRING_HASHSIZE - 1;
	}

	msgbuf = kzalloc_obj(*msgbuf);
	if (!msgbuf)
		goto fail;

	msgbuf->txflow_wq = create_singlethread_workqueue("msgbuf_txflow");
	if (msgbuf->txflow_wq == NULL) {
		bphy_err(drvr, "workqueue creation failed\n");
		goto fail;
	}
	INIT_WORK(&msgbuf->txflow_work, brcmf_msgbuf_txflow_worker);
	count = BITS_TO_LONGS(if_msgbuf->max_flowrings);
	count = count * sizeof(unsigned long);
	msgbuf->flow_map = kzalloc(count, GFP_KERNEL);
	if (!msgbuf->flow_map)
		goto fail;

	msgbuf->txstatus_done_map = kzalloc(count, GFP_KERNEL);
	if (!msgbuf->txstatus_done_map)
		goto fail;

	msgbuf->drvr = drvr;
	msgbuf->ioctbuf = dma_alloc_coherent(drvr->bus_if->dev,
					     BRCMF_TX_IOCTL_MAX_MSG_SIZE,
					     &msgbuf->ioctbuf_handle,
					     GFP_KERNEL);
	if (!msgbuf->ioctbuf)
		goto fail;
	address = (u64)msgbuf->ioctbuf_handle;
	msgbuf->ioctbuf_phys_hi = address >> 32;
	msgbuf->ioctbuf_phys_lo = address & 0xffffffff;

	drvr->proto->hdrpull = brcmf_msgbuf_hdrpull;
	drvr->proto->query_dcmd = brcmf_msgbuf_query_dcmd;
	drvr->proto->set_dcmd = brcmf_msgbuf_set_dcmd;
	drvr->proto->tx_queue_data = brcmf_msgbuf_tx_queue_data;
	drvr->proto->configure_addr_mode = brcmf_msgbuf_configure_addr_mode;
	drvr->proto->delete_peer = brcmf_msgbuf_delete_peer;
	drvr->proto->add_tdls_peer = brcmf_msgbuf_add_tdls_peer;
	drvr->proto->rxreorder = brcmf_msgbuf_rxreorder;
	drvr->proto->debugfs_create = brcmf_msgbuf_debugfs_create;
	drvr->proto->pd = msgbuf;

	init_waitqueue_head(&msgbuf->ioctl_resp_wait);

	msgbuf->commonrings =
		(struct brcmf_commonring **)if_msgbuf->commonrings;
	msgbuf->flowrings = (struct brcmf_commonring **)if_msgbuf->flowrings;
	msgbuf->max_flowrings = if_msgbuf->max_flowrings;
	msgbuf->flowring_dma_handle =
		kzalloc_objs(*msgbuf->flowring_dma_handle,
			     msgbuf->max_flowrings);
	if (!msgbuf->flowring_dma_handle)
		goto fail;

	msgbuf->rx_dataoffset = if_msgbuf->rx_dataoffset;
	msgbuf->max_rxbufpost = if_msgbuf->max_rxbufpost;
	msgbuf->aggr_enab = if_msgbuf->aggr_enab;
	if (msgbuf->aggr_enab)
		bphy_err(drvr,
			 "DBG aggr: enabled (txcpl_max=%u rxcpl_max=%u) -- aggregated D2H completions active\n",
			 if_msgbuf->aggr_txcpl_max, if_msgbuf->aggr_rxcpl_max);

	msgbuf->max_ioctlrespbuf = BRCMF_MSGBUF_MAX_IOCTLRESPBUF_POST;
	msgbuf->max_eventbuf = BRCMF_MSGBUF_MAX_EVENTBUF_POST;

	/* rx-data buffers get their own packet-id pool, separate from the
	 * control (event + ioctl-response) pool. The firmware audits the two
	 * against different maps -- rx-data against an 8192-id map, control
	 * against a 1024-id map -- so a large rx-data fill can no longer starve
	 * the control posts (which it did when both shared the NR_RX_PKTIDS
	 * pool, forcing rx-data down to half the pool and starving the dongle's
	 * rx, draining its lbuf pool until A-MPDU TX trapped in txq_hw_fill).
	 * Size the rx-data pool to what the firmware advertises in
	 * max_rxbufpost, bounded by its audit-map limit (id 0 stays reserved).
	 */
	if (msgbuf->max_rxbufpost > BRCMF_MSGBUF_MAX_RXBUFPOST)
		msgbuf->max_rxbufpost = BRCMF_MSGBUF_MAX_RXBUFPOST;
	/* Sweep override: force the posted-RX-buffer ceiling from a module param
	 * to test whether under/over-posting changes the dongle's pool floor
	 * (the amsdu txq_hw_fill trap). 0 = use the value computed above. */
	if (brcmf_msgbuf_rxbufpost_max > 0 &&
	    msgbuf->max_rxbufpost > brcmf_msgbuf_rxbufpost_max)
		msgbuf->max_rxbufpost = brcmf_msgbuf_rxbufpost_max;

	bphy_err(drvr, "DBG rxpool: advertised max_rxbufpost=%u -> using %u; RXPOST_ring=%d pktid_map=%d thresh=%d\n",
		 if_msgbuf->max_rxbufpost, msgbuf->max_rxbufpost,
		 BRCMF_H2D_MSGRING_RXPOST_SUBMIT_MAX_ITEM,
		 BRCMF_RXDATA_PKTID_MAP_MAX, BRCMF_MSGBUF_RXBUFPOST_THRESHOLD);

	msgbuf->tx_pktids = brcmf_msgbuf_init_pktids(NR_TX_PKTIDS,
						     DMA_TO_DEVICE);
	if (!msgbuf->tx_pktids)
		goto fail;
	msgbuf->rx_pktids = brcmf_msgbuf_init_pktids(NR_RX_PKTIDS,
						     DMA_BIDIRECTIONAL);
	if (!msgbuf->rx_pktids)
		goto fail;
	/* Size the rx-data packet-id pool to the firmware's full audit map, not
	 * to max_rxbufpost+1. The BCM4390 firmware asks the host to keep 6783 rx
	 * buffers posted; sizing the pool to exactly that leaves zero free ids, so
	 * whenever a refill races the completion that frees an id, the allocator
	 * hits "No PKTID available", drops the post, and the firmware runs short of
	 * rx buffers -- it then holds its shared lbuf pool, starving it until a
	 * concurrent A-MPDU trips the txq_hw_fill pool-guard assert. Posting is
	 * capped at max_rxbufpost, so a full 8192-id pool always keeps >1000 ids
	 * free and the exhaustion can never happen. Id 0 stays reserved.
	 */
	msgbuf->rxdata_pktids = brcmf_msgbuf_init_pktids(BRCMF_RXDATA_PKTID_MAP_MAX,
							 DMA_FROM_DEVICE);
	if (!msgbuf->rxdata_pktids)
		goto fail;

	msgbuf->flow = brcmf_flowring_attach(drvr->bus_if->dev,
					     if_msgbuf->max_flowrings);
	if (!msgbuf->flow)
		goto fail;

	/* Start the RX skb reserve + its refill thread before the first fill so
	 * the pool can back up RX reposting under memory pressure. Not fatal if
	 * it fails to start -- the inline atomic alloc path still works. */
	brcmf_msgbuf_rxpool_init(msgbuf);

	brcmf_dbg(MSGBUF, "Feeding buffers, rx data %d, rx event %d, rx ioctl resp %d\n",
		  msgbuf->max_rxbufpost, msgbuf->max_eventbuf,
		  msgbuf->max_ioctlrespbuf);
	count = 0;
	do {
		brcmf_msgbuf_rxbuf_data_fill(msgbuf);
		if (msgbuf->max_rxbufpost != msgbuf->rxbufpost)
			msleep(10);
		else
			break;
		count++;
	} while (count < 10);
	brcmf_msgbuf_rxbuf_event_post(msgbuf);
	brcmf_msgbuf_rxbuf_ioctlresp_post(msgbuf);

	INIT_WORK(&msgbuf->flowring_work, brcmf_msgbuf_flowring_worker);
	spin_lock_init(&msgbuf->flowring_work_lock);
	INIT_LIST_HEAD(&msgbuf->work_queue);

	return 0;

fail:
	if (msgbuf) {
		kfree(msgbuf->flow_map);
		kfree(msgbuf->txstatus_done_map);
		brcmf_msgbuf_release_pktids(msgbuf);
		kfree(msgbuf->flowring_dma_handle);
		if (msgbuf->ioctbuf)
			dma_free_coherent(drvr->bus_if->dev,
					  BRCMF_TX_IOCTL_MAX_MSG_SIZE,
					  msgbuf->ioctbuf,
					  msgbuf->ioctbuf_handle);
		if (msgbuf->txflow_wq)
			destroy_workqueue(msgbuf->txflow_wq);
		kfree(msgbuf);
	}
	return -ENOMEM;
}


void brcmf_proto_msgbuf_detach(struct brcmf_pub *drvr)
{
	struct brcmf_msgbuf *msgbuf;
	struct brcmf_msgbuf_work_item *work;

	brcmf_dbg(TRACE, "Enter\n");
	if (drvr->proto->pd) {
		msgbuf = (struct brcmf_msgbuf *)drvr->proto->pd;
		brcmf_msgbuf_rxpool_deinit(msgbuf);
		cancel_work_sync(&msgbuf->flowring_work);
		while (!list_empty(&msgbuf->work_queue)) {
			work = list_first_entry(&msgbuf->work_queue,
						struct brcmf_msgbuf_work_item,
						queue);
			list_del(&work->queue);
			kfree(work);
		}
		kfree(msgbuf->flow_map);
		kfree(msgbuf->txstatus_done_map);
		if (msgbuf->txflow_wq)
			destroy_workqueue(msgbuf->txflow_wq);

		brcmf_flowring_detach(msgbuf->flow);
		dma_free_coherent(drvr->bus_if->dev,
				  BRCMF_TX_IOCTL_MAX_MSG_SIZE,
				  msgbuf->ioctbuf, msgbuf->ioctbuf_handle);
		brcmf_msgbuf_release_pktids(msgbuf);
		kfree(msgbuf->flowring_dma_handle);
		kfree(msgbuf);
		drvr->proto->pd = NULL;
	}
}
