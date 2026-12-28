// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 network interfaces
 *
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 *
 * The modem has a channel for each PDP context, and these are the links of the
 * WWAN device. The packets of all of them share a few queues in memory, whose
 * descriptors have the channel.
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/rcupdate.h>
#include <linux/rtnetlink.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/wwan.h>
#include <net/pkt_sched.h>

#include "s5xxx.h"

#define S5XXX_DEFAULT_LINK	0

/* Where the modem sees the memory with the queues */
#define PKTPROC_CP_BASE		0x20000000

/* Each queue has these words, of which the modem owns QUEUE_REAR */
#define QUEUE_DESC_ADDR		0x00
#define QUEUE_NUM_DESC		0x04
#define QUEUE_BUF_ADDR		0x08
#define QUEUE_FORE		0x0c
#define QUEUE_REAR		0x10
#define QUEUE_SIZE		0x14

#define DL_INFO			0x0000000
#define  DL_INFO_NUM_QUEUES	GENMASK(3, 0)
#define  DL_INFO_MODE		GENMASK(5, 4)
#define  DL_INFO_MODE_BUFFERS	1
#define  DL_INFO_MAX_PACKET	GENMASK(23, 8)
#define DL_QUEUE(q)		(DL_INFO + 0x4 + (q) * QUEUE_SIZE)
#define DL_DESCS		0x0001000
#define DL_BUFS			0x0100000
#define DL_NUM_DESC		3456
#define DL_BUF_SIZE		SZ_2K
#define DL_MAX_PACKET		1584

#define DL_DESC_SIZE		0x10
#define DL_DESC_ADDR		0x00
#define DL_DESC_CTRL		0x04
#define  DL_DESC_RING_START	BIT(15)
#define  DL_DESC_RING_END	BIT(11)
#define DL_DESC_LEN		0x08
#define DL_DESC_CHANNEL		0x0e

#define UL_INFO			0x1c00000
#define  UL_INFO_NUM_QUEUES	GENMASK(3, 0)
#define  UL_INFO_NO_END_BIT	BIT(24)		/* written by the modem */
#define UL_QUEUE(q)		(UL_INFO + 0x8 + (q) * QUEUE_SIZE)
#define UL_DESCS		0x1c01000
#define UL_BUFS			0x1c90000

/* The first queue has priority and smaller buffers, but is not used */
#define UL_NUM_QUEUES		2
#define UL_PRIO_NUM_DESC	1760
#define UL_PRIO_BUF_SIZE	SZ_1K
#define UL_NUM_DESC		880
#define UL_BUF_SIZE		SZ_2K
#define UL_QUEUE_DESCS		(UL_DESCS + UL_PRIO_NUM_DESC * UL_DESC_SIZE)
#define UL_QUEUE_BUFS		(UL_BUFS + UL_PRIO_NUM_DESC * UL_PRIO_BUF_SIZE)

#define UL_DESC_SIZE		0x20
#define UL_DESC_LEN		0x00
#define UL_DESC_TOTAL_LEN	0x04
#define UL_DESC_ADDR		0x08
#define UL_DESC_END		0x10
#define UL_DESC_CHANNEL		0x14
#define  UL_DESC_CHANNEL_MASK	GENMASK(15, 8)

/* The modem reads that much more than the packet */
#define UL_PADDING		76

/**
 * struct s5xxx_link - private data of a network interface
 * @sm:		modem
 * @netdev:	network interface
 * @id:		link id, which is the index of the channel
 */
struct s5xxx_link {
	struct s5xxx_modem *sm;
	struct net_device *netdev;
	u32 id;
};

static void s5xxx_dl_arm(struct s5xxx_modem *sm, unsigned int q, u32 pos)
{
	u32 slot = q * DL_NUM_DESC + pos;
	void __iomem *desc;
	u32 ctrl = 0;

	desc = sm->pktproc + DL_DESCS + slot * DL_DESC_SIZE;
	if (pos == 0)
		ctrl |= DL_DESC_RING_START;
	if (pos == DL_NUM_DESC - 1)
		ctrl |= DL_DESC_RING_END;

	writel(PKTPROC_CP_BASE + DL_BUFS + slot * DL_BUF_SIZE,
	       desc + DL_DESC_ADDR);
	writel(ctrl, desc + DL_DESC_CTRL);
}

static void s5xxx_write_queue(void __iomem *queue, u32 descs, u32 num_desc,
			      u32 bufs, u32 fore)
{
	writel(PKTPROC_CP_BASE + descs, queue + QUEUE_DESC_ADDR);
	writel(num_desc, queue + QUEUE_NUM_DESC);
	writel(PKTPROC_CP_BASE + bufs, queue + QUEUE_BUF_ADDR);
	writel(fore, queue + QUEUE_FORE);
	writel(0, queue + QUEUE_REAR);
}

/* Prepare the queues, before the modem boots */
void s5xxx_net_setup_rings(struct s5xxx_modem *sm)
{
	unsigned int q;
	u32 i;

	memset_io(sm->pktproc + DL_INFO, 0, SZ_4K);
	memset_io(sm->pktproc + UL_INFO, 0, SZ_4K);
	memset_io(sm->pktproc + DL_DESCS, 0,
		  S5XXX_NUM_DL_QUEUES * DL_NUM_DESC * DL_DESC_SIZE);

	for (q = 0; q < S5XXX_NUM_DL_QUEUES; q++) {
		sm->dl_pos[q] = 0;
		for (i = 0; i < DL_NUM_DESC; i++)
			s5xxx_dl_arm(sm, q, i);
	}
}

/* Tell the modem about the queues, when it asks for that */
void s5xxx_net_publish_rings(struct s5xxx_modem *sm)
{
	unsigned int q;

	for (q = 0; q < S5XXX_NUM_DL_QUEUES; q++)
		s5xxx_write_queue(sm->pktproc + DL_QUEUE(q),
				  DL_DESCS + q * DL_NUM_DESC * DL_DESC_SIZE,
				  DL_NUM_DESC,
				  DL_BUFS + q * DL_NUM_DESC * DL_BUF_SIZE,
				  DL_NUM_DESC - 1);
	writel(FIELD_PREP(DL_INFO_NUM_QUEUES, S5XXX_NUM_DL_QUEUES) |
	       FIELD_PREP(DL_INFO_MODE, DL_INFO_MODE_BUFFERS) |
	       FIELD_PREP(DL_INFO_MAX_PACKET, DL_MAX_PACKET),
	       sm->pktproc + DL_INFO);

	s5xxx_write_queue(sm->pktproc + UL_QUEUE(0), UL_DESCS,
			  UL_PRIO_NUM_DESC, UL_BUFS, 0);
	s5xxx_write_queue(sm->pktproc + UL_QUEUE(1), UL_QUEUE_DESCS,
			  UL_NUM_DESC, UL_QUEUE_BUFS, 0);
	writel(FIELD_PREP(UL_INFO_NUM_QUEUES, UL_NUM_QUEUES),
	       sm->pktproc + UL_INFO);
}

/* The modem has read the information about the queues, and added its own */
void s5xxx_net_start(struct s5xxx_modem *sm)
{
	void __iomem *queue = sm->pktproc + UL_QUEUE(1);

	spin_lock_bh(&sm->ul_lock);
	sm->ul_end_bit = !(readl(sm->pktproc + UL_INFO) & UL_INFO_NO_END_BIT);
	sm->ul_pos = 0;
	writel(0, queue + QUEUE_FORE);
	writel(0, queue + QUEUE_REAR);
	sm->ul_active = true;
	spin_unlock_bh(&sm->ul_lock);

	napi_enable(&sm->napi);
}

void s5xxx_net_stop(struct s5xxx_modem *sm)
{
	if (!sm->ul_active)
		return;

	spin_lock_bh(&sm->ul_lock);
	sm->ul_active = false;
	spin_unlock_bh(&sm->ul_lock);

	napi_disable(&sm->napi);
}

/* The caller holds the RCU read lock */
static struct s5xxx_link *s5xxx_link_find(struct s5xxx_modem *sm, u8 ch)
{
	if (ch < S5XXX_CH_PDP0 || ch >= S5XXX_CH_PDP0 + S5XXX_NUM_LINKS)
		return NULL;

	return rcu_dereference(sm->links[ch - S5XXX_CH_PDP0]);
}

/* Returns an error if there is no interface for the channel */
int s5xxx_net_rx(struct s5xxx_modem *sm, struct napi_struct *napi, u8 ch,
		 struct sk_buff *skb)
{
	struct s5xxx_link *link;
	struct net_device *dev;

	guard(rcu)();

	link = s5xxx_link_find(sm, ch);
	if (!link)
		return -ENODEV;
	dev = link->netdev;

	if (!netif_running(dev)) {
		local_bh_disable();
		dev_dstats_rx_dropped(dev);
		local_bh_enable();
		kfree_skb(skb);
		return 0;
	}

	skb->dev = dev;
	skb->protocol = skb->data[0] >> 4 == 6 ? htons(ETH_P_IPV6) :
						   htons(ETH_P_IP);
	skb_reset_mac_header(skb);
	local_bh_disable();
	dev_dstats_rx_add(dev, skb->len);
	local_bh_enable();

	if (napi)
		napi_gro_receive(napi, skb);
	else
		netif_rx(skb);

	return 0;
}

/* Count a packet that could not be received, if @ch has an interface */
void s5xxx_net_rx_lost(struct s5xxx_modem *sm, u8 ch)
{
	struct s5xxx_link *link;

	guard(rcu)();

	link = s5xxx_link_find(sm, ch);
	if (!link)
		return;

	local_bh_disable();
	dev_dstats_rx_dropped(link->netdev);
	local_bh_enable();
}

static void s5xxx_dl_packet(struct s5xxx_modem *sm, struct napi_struct *napi,
			    u32 slot)
{
	void __iomem *desc = sm->pktproc + DL_DESCS + slot * DL_DESC_SIZE;
	u8 ch = readb(desc + DL_DESC_CHANNEL);
	u16 len = readw(desc + DL_DESC_LEN);
	struct sk_buff *skb;

	if (!len || len > DL_MAX_PACKET) {
		dev_err_ratelimited(sm->dev, "Invalid packet length %u\n", len);
		s5xxx_net_rx_lost(sm, ch);
		return;
	}

	skb = napi_alloc_skb(napi, len);
	if (!skb) {
		s5xxx_net_rx_lost(sm, ch);
		return;
	}

	memcpy_fromio(skb_put(skb, len),
		      sm->pktproc + DL_BUFS + slot * DL_BUF_SIZE, len);
	if (s5xxx_net_rx(sm, napi, ch, skb))
		kfree_skb(skb);
}

static int s5xxx_dl_poll_queue(struct s5xxx_modem *sm, struct napi_struct *napi,
			       unsigned int q, int budget)
{
	void __iomem *queue = sm->pktproc + DL_QUEUE(q);
	u32 rear = readl(queue + QUEUE_REAR);
	u32 pos = sm->dl_pos[q];
	int done;

	if (rear >= DL_NUM_DESC) {
		dev_err_ratelimited(sm->dev, "Invalid queue pointer %#x\n",
				    rear);
		return 0;
	}

	/* Read the descriptors after the pointer */
	rmb();

	for (done = 0; pos != rear && done < budget; done++) {
		s5xxx_dl_packet(sm, napi, q * DL_NUM_DESC + pos);
		s5xxx_dl_arm(sm, q, pos);
		pos = (pos + 1) % DL_NUM_DESC;
	}

	if (done) {
		sm->dl_pos[q] = pos;

		/* Finish the reads of the packets before giving them back */
		mb();
		writel((pos + DL_NUM_DESC - 1) % DL_NUM_DESC,
		       queue + QUEUE_FORE);
	}

	return done;
}

static int s5xxx_dl_poll(struct napi_struct *napi, int budget)
{
	struct s5xxx_modem *sm = container_of(napi, struct s5xxx_modem, napi);
	unsigned int q;
	int done = 0;

	for (q = 0; q < S5XXX_NUM_DL_QUEUES && done < budget; q++) {
		done += s5xxx_dl_poll_queue(sm, napi, sm->dl_next,
					    budget - done);
		sm->dl_next = (sm->dl_next + 1) % S5XXX_NUM_DL_QUEUES;
	}

	if (done && done < budget) {
		/* Publish FORE before checking for packets that came since */
		mb();
		for (q = 0; q < S5XXX_NUM_DL_QUEUES; q++) {
			u32 rear = readl(sm->pktproc + DL_QUEUE(q) +
					 QUEUE_REAR);

			if (rear < DL_NUM_DESC && rear != sm->dl_pos[q])
				return budget;
		}
	}

	if (done < budget)
		napi_complete_done(napi, done);

	return done;
}

/* Pass all packets to the modem that have been queued so far */
static void s5xxx_ul_flush(struct s5xxx_modem *sm)
{
	u32 last = (sm->ul_pos + UL_NUM_DESC - 1) % UL_NUM_DESC;
	void __iomem *queue = sm->pktproc + UL_QUEUE(1);

	lockdep_assert_held(&sm->ul_lock);

	if (readl(queue + QUEUE_FORE) == sm->ul_pos)
		return;

	if (sm->ul_end_bit)
		writel(1, sm->pktproc + UL_QUEUE_DESCS + last * UL_DESC_SIZE +
		       UL_DESC_END);

	/* The modem must see the descriptors before the pointer */
	wmb();
	writel(sm->ul_pos, queue + QUEUE_FORE);
	s5xxx_send_msg(sm, S5XXX_MSG_VALID | S5XXX_MSG_SEND_RAW);
}

/* How far the driver has written and the modem has read, in descriptors */
void s5xxx_net_tx_ptrs(struct s5xxx_modem *sm, u32 *head, u32 *tail)
{
	void __iomem *queue = sm->pktproc + UL_QUEUE(1);

	*head = readl(queue + QUEUE_FORE);
	*tail = readl(queue + QUEUE_REAR);
}

/* Does not take ul_lock, as the uplink takes db_lock while it has that one */
bool s5xxx_net_tx_pending(struct s5xxx_modem *sm)
{
	u32 head;
	u32 tail;

	if (!READ_ONCE(sm->ul_active))
		return false;

	s5xxx_net_tx_ptrs(sm, &head, &tail);

	return head != tail;
}

static int s5xxx_ul_queue(struct s5xxx_modem *sm, u8 ch,
			  const struct sk_buff *skb)
{
	u32 rear = readl(sm->pktproc + UL_QUEUE(1) + QUEUE_REAR);
	u32 buf = UL_QUEUE_BUFS + sm->ul_pos * UL_BUF_SIZE;
	void __iomem *desc = sm->pktproc + UL_QUEUE_DESCS +
			     sm->ul_pos * UL_DESC_SIZE;
	u32 len = skb->len + UL_PADDING;

	lockdep_assert_held(&sm->ul_lock);

	if (!sm->ul_active || len > UL_BUF_SIZE)
		return -EINVAL;
	if (rear >= UL_NUM_DESC) {
		dev_err_ratelimited(sm->dev, "Invalid uplink pointer %#x\n",
				    rear);
		return -EIO;
	}
	s5xxx_tx_progress(sm, &sm->ul_stall, rear);
	if (!s5xxx_ring_space(UL_NUM_DESC, sm->ul_pos, rear))
		return -ENOSPC;

	memcpy_toio(sm->pktproc + buf, skb->data, skb->len);
	memset_io(sm->pktproc + buf + skb->len, 0, UL_PADDING);
	memset_io(desc, 0, UL_DESC_SIZE);
	writel(len, desc + UL_DESC_LEN);
	writel(len, desc + UL_DESC_TOTAL_LEN);
	writel(PKTPROC_CP_BASE + buf, desc + UL_DESC_ADDR);
	writel(FIELD_PREP(UL_DESC_CHANNEL_MASK, ch), desc + UL_DESC_CHANNEL);

	sm->ul_pos = (sm->ul_pos + 1) % UL_NUM_DESC;

	return 0;
}

/* Nothing would wake a stopped queue, so drop packets when it is full */
static netdev_tx_t s5xxx_link_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct s5xxx_link *link = wwan_netdev_drvpriv(dev);
	struct s5xxx_modem *sm = link->sm;
	int ret;

	spin_lock(&sm->ul_lock);
	ret = s5xxx_ul_queue(sm, S5XXX_CH_PDP0 + link->id, skb);
	if (sm->ul_active && (ret || !netdev_xmit_more()))
		s5xxx_ul_flush(sm);
	spin_unlock(&sm->ul_lock);

	if (ret) {
		dev_dstats_tx_dropped(dev);
		dev_kfree_skb_any(skb);
	} else {
		dev_dstats_tx_add(dev, skb->len);
		dev_consume_skb_any(skb);
	}

	return NETDEV_TX_OK;
}

static int s5xxx_link_open(struct net_device *dev)
{
	netif_start_queue(dev);

	return 0;
}

static int s5xxx_link_stop(struct net_device *dev)
{
	netif_stop_queue(dev);

	return 0;
}

static const struct net_device_ops s5xxx_link_netdev_ops = {
	.ndo_open = s5xxx_link_open,
	.ndo_stop = s5xxx_link_stop,
	.ndo_start_xmit = s5xxx_link_xmit,
};

static void s5xxx_link_setup(struct net_device *dev)
{
	dev->netdev_ops = &s5xxx_link_netdev_ops;
	dev->type = ARPHRD_RAWIP;
	dev->flags = IFF_POINTOPOINT | IFF_NOARP;
	dev->mtu = ETH_DATA_LEN;
	dev->min_mtu = ETH_MIN_MTU;
	dev->max_mtu = ETH_DATA_LEN;
	dev->tx_queue_len = DEFAULT_TX_QUEUE_LEN;
	dev->pcpu_stat_type = NETDEV_PCPU_STAT_DSTATS;
	dev->needs_free_netdev = true;
}

static int s5xxx_link_newlink(void *ctxt, struct net_device *dev, u32 if_id,
			      struct netlink_ext_ack *extack)
{
	struct s5xxx_link *link = wwan_netdev_drvpriv(dev);
	struct s5xxx_modem *sm = ctxt;
	int ret;

	if (if_id >= S5XXX_NUM_LINKS) {
		NL_SET_ERR_MSG(extack, "Link ID is out of range");
		return -EINVAL;
	}

	if (rtnl_dereference(sm->links[if_id])) {
		NL_SET_ERR_MSG(extack, "Link ID is already in use");
		return -EBUSY;
	}

	link->sm = sm;
	link->netdev = dev;
	link->id = if_id;

	ret = register_netdevice(dev);
	if (ret)
		return ret;

	rcu_assign_pointer(sm->links[if_id], link);

	return 0;
}

static void s5xxx_link_dellink(void *ctxt, struct net_device *dev,
			       struct list_head *head)
{
	struct s5xxx_link *link = wwan_netdev_drvpriv(dev);

	RCU_INIT_POINTER(link->sm->links[link->id], NULL);

	/* The core waits for the readers when it unregisters the devices */
	unregister_netdevice_queue(dev, head);
}

static const struct wwan_ops s5xxx_wwan_ops = {
	.priv_size = sizeof(struct s5xxx_link),
	.setup = s5xxx_link_setup,
	.newlink = s5xxx_link_newlink,
	.dellink = s5xxx_link_dellink,
};

int s5xxx_net_register(struct s5xxx_modem *sm)
{
	int ret;

	/* The WWAN core creates the default link */
	ret = wwan_register_ops(sm->dev, &s5xxx_wwan_ops, sm,
				S5XXX_DEFAULT_LINK);
	if (ret) {
		dev_err(sm->dev, "Failed to register WWAN ops: %d\n", ret);
		return ret;
	}
	sm->net_registered = true;

	return 0;
}

void s5xxx_net_unregister(struct s5xxx_modem *sm)
{
	if (!sm->net_registered)
		return;

	wwan_unregister_ops(sm->dev);
	sm->net_registered = false;
}

int s5xxx_net_init(struct s5xxx_modem *sm)
{
	spin_lock_init(&sm->ul_lock);

	/* All links share the queues, so NAPI needs a device of its own */
	sm->napi_dev = alloc_netdev_dummy(0);
	if (!sm->napi_dev)
		return -ENOMEM;

	netif_napi_add(sm->napi_dev, &sm->napi, s5xxx_dl_poll);

	return 0;
}

void s5xxx_net_exit(struct s5xxx_modem *sm)
{
	netif_napi_del(&sm->napi);
	free_netdev(sm->napi_dev);
}
