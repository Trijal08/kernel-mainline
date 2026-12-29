// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 message rings
 *
 * Copyright (C) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 *
 * The shared memory has two pairs of byte rings. "FMT" is small and carries the
 * control protocols, "RAW" carries everything else. Several channels share
 * them. The channel field in the header of a frame tells which protocol the
 * frame carries.
 */

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/build_bug.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/sizes.h>

#include "s5xxx.h"
#include "s5xxx_trace.h"

/* The modem does not tell when it has read something, so look regularly */
#define TX_POLL_MS		20
#define TX_TIMEOUT_MS		2000

#define BOOT_ACK_TIMEOUT_US	(10 * USEC_PER_SEC)

#define TX_HEAD			0x0
#define TX_TAIL			0x4
#define RX_HEAD			0x8
#define RX_TAIL			0xc

/**
 * struct s5xxx_ring_conf - location of a pair of rings
 * @ptrs:	offset of the four ring pointers
 * @tx:		offset of the ring to the modem
 * @tx_size:	its size
 * @rx:		offset of the ring from the modem
 * @rx_size:	its size
 * @send:	message that tells the other side about new frames
 * @req_ack:	message by which the modem asks for an acknowledgment
 * @res_ack:	the acknowledgment
 */
struct s5xxx_ring_conf {
	u32 ptrs;
	u32 tx;
	u32 tx_size;
	u32 rx;
	u32 rx_size;
	u32 send;
	u32 req_ack;
	u32 res_ack;
};

static const struct s5xxx_ring_conf s5xxx_ring_confs[S5XXX_NUM_RINGS] = {
	[S5XXX_RING_FMT] = {
		.ptrs = S5XXX_IPC_RING_PTRS,
		.tx = 0x1000,
		.tx_size = SZ_4K,
		.rx = 0x2000,
		.rx_size = SZ_4K,
		.send = S5XXX_MSG_SEND_FMT,
		.req_ack = S5XXX_MSG_REQ_ACK_FMT,
		.res_ack = S5XXX_MSG_RES_ACK_FMT,
	},
	[S5XXX_RING_RAW] = {
		.ptrs = S5XXX_IPC_RING_PTRS + 0x10,
		.tx = 0x3000,
		.tx_size = 0x1fd000,
		.rx = 0x200000,
		.rx_size = SZ_2M,
		.send = S5XXX_MSG_SEND_RAW,
		.req_ack = S5XXX_MSG_REQ_ACK_RAW,
		.res_ack = S5XXX_MSG_RES_ACK_RAW,
	},
};

/* linux/circ_buf.h needs a power of two */
u32 s5xxx_ring_space(u32 size, u32 head, u32 tail)
{
	return head >= tail ? size - (head - tail) - 1 : tail - head - 1;
}

static u32 s5xxx_ring_read_ptr(struct s5xxx_ring *ring, u32 ptr)
{
	return readl(ring->sm->ipc + ring->conf->ptrs + ptr);
}

static void s5xxx_ring_write_ptr(struct s5xxx_ring *ring, u32 ptr, u32 val)
{
	/* Finish the reads and writes of the data before passing it on */
	mb();
	writel(val, ring->sm->ipc + ring->conf->ptrs + ptr);
}

static u32 s5xxx_ring_copy_to(struct s5xxx_ring *ring, u32 pos,
			      const void *data, u32 len)
{
	void __iomem *base = ring->sm->ipc + ring->conf->tx;
	u32 size = ring->conf->tx_size;
	u32 first;

	first = min(len, size - pos);

	memcpy_toio(base + pos, data, first);
	memcpy_toio(base, data + first, len - first);

	return (pos + len) % size;
}

static u32 s5xxx_ring_copy_from(struct s5xxx_ring *ring, u32 pos, void *data,
				u32 len)
{
	void __iomem *base = ring->sm->ipc + ring->conf->rx;
	u32 size = ring->conf->rx_size;
	u32 first;

	first = min(len, size - pos);

	memcpy_fromio(data, base + pos, first);
	memcpy_fromio(data + first, base, len - first);

	return (pos + len) % size;
}

/* The modem can write to the head as well, so check both */
static int s5xxx_ring_tx_pos(struct s5xxx_ring *ring, u32 len, u32 *pos)
{
	u32 head = s5xxx_ring_read_ptr(ring, TX_HEAD);
	u32 tail = s5xxx_ring_read_ptr(ring, TX_TAIL);
	u32 size = ring->conf->tx_size;

	if (head >= size || tail >= size)
		return -EIO;
	s5xxx_tx_progress(ring->sm, &ring->stall, tail);
	if (s5xxx_ring_space(size, head, tail) < len)
		return -EAGAIN;

	*pos = head;

	return 0;
}

static bool s5xxx_ring_has_space(struct s5xxx_ring *ring, u32 len)
{
	u32 pos;

	return !s5xxx_is_ready(ring->sm) ||
	       s5xxx_ring_tx_pos(ring, len, &pos) != -EAGAIN;
}

static int s5xxx_ring_write(struct s5xxx_ring *ring, u8 ch, u8 ch_seq, u16 cfg,
			    const void *data, u32 len)
{
	static const u8 zeros[S5XXX_FRAME_ALIGN];
	struct s5xxx_frame_hdr hdr = {
		.sync = cpu_to_le16(S5XXX_FRAME_SYNC),
		.seq = cpu_to_le16(ring->seq),
		.cfg = cpu_to_le16(cfg),
		.len = cpu_to_le16(sizeof(hdr) + len),
		.ch = ch,
		.ch_seq = ch_seq,
	};
	u32 frame_len = ALIGN(sizeof(hdr) + len, S5XXX_FRAME_ALIGN);
	u32 pos;
	int ret;

	lockdep_assert_held(&ring->tx_lock);

	ret = s5xxx_ring_tx_pos(ring, frame_len, &pos);
	if (ret)
		return ret;

	pos = s5xxx_ring_copy_to(ring, pos, &hdr, sizeof(hdr));
	pos = s5xxx_ring_copy_to(ring, pos, data, len);
	pos = s5xxx_ring_copy_to(ring, pos, zeros,
				 frame_len - sizeof(hdr) - len);
	s5xxx_ring_write_ptr(ring, TX_HEAD, pos);
	ring->seq++;

	return 0;
}

/* Send one frame, or return -EAGAIN if there is no space for it */
int s5xxx_ring_send(struct s5xxx_ring *ring, u8 ch, u8 *seq, u16 cfg,
		    const void *data, u32 len)
{
	int ret;

	mutex_lock(&ring->tx_lock);
	ret = s5xxx_ring_write(ring, ch, *seq + 1, cfg, data, len);
	if (!ret)
		(*seq)++;
	mutex_unlock(&ring->tx_lock);

	if (!ret)
		trace_s5xxx_tx(ring->sm->dev, ch, cfg, data, len);

	/* A full ring can mean that the modem missed the last message. */
	if (!ret || ret == -EAGAIN)
		s5xxx_send_msg(ring->sm, S5XXX_MSG_VALID | ring->conf->send);

	return ret;
}

/* The bootloader answers each frame with one frame, @reply or an error */
int s5xxx_ring_send_boot(struct s5xxx_ring *ring, u8 *seq, const void *data,
			 u32 len, u32 reply, bool doorbell)
{
	u32 tail = s5xxx_ring_read_ptr(ring, RX_HEAD);
	struct s5xxx_frame_hdr hdr;
	u32 size = ring->conf->rx_size;
	u32 frame_len;
	__le32 val;
	u32 avail;
	u32 head;
	u32 pos;
	int ret;

	if (tail >= size)
		return -EIO;
	s5xxx_ring_write_ptr(ring, RX_TAIL, tail);

	mutex_lock(&ring->tx_lock);
	ret = s5xxx_ring_write(ring, S5XXX_CH_BOOT, *seq, S5XXX_FRAME_SINGLE,
			       data, len);
	mutex_unlock(&ring->tx_lock);
	if (ret)
		return ret;
	(*seq)++;

	if (doorbell) {
		ret = s5xxx_ring_doorbell(ring->sm, S5XXX_DB_MSG);
		if (ret)
			return ret;
	}

	ret = read_poll_timeout(s5xxx_ring_read_ptr, head, head != tail, 100,
				BOOT_ACK_TIMEOUT_US, false, ring, RX_HEAD);
	if (ret)
		return ret;

	if (head >= size)
		return -EIO;

	avail = size - 1 - s5xxx_ring_space(size, head, tail);
	if (avail < sizeof(hdr) + sizeof(val))
		return -EPROTO;

	/* Read the data after the pointer */
	rmb();
	pos = s5xxx_ring_copy_from(ring, tail, &hdr, sizeof(hdr));
	frame_len = le16_to_cpu(hdr.len);
	if (frame_len < sizeof(hdr) + sizeof(val) ||
	    ALIGN(frame_len, S5XXX_FRAME_ALIGN) > avail)
		return -EPROTO;

	s5xxx_ring_copy_from(ring, pos, &val, sizeof(val));
	if (le16_to_cpu(hdr.sync) != S5XXX_FRAME_SYNC ||
	    hdr.ch != S5XXX_CH_BOOT) {
		dev_err(ring->sm->dev,
			"Invalid reply, sync %#x on channel %#x\n",
			le16_to_cpu(hdr.sync), hdr.ch);
		return -EPROTO;
	}

	if (le32_to_cpu(val) != reply) {
		dev_err(ring->sm->dev, "Bootloader sent %#x instead of %#x\n",
			le32_to_cpu(val), reply);
		return -EPROTO;
	}
	s5xxx_ring_write_ptr(ring, RX_TAIL, head);

	return 0;
}

static int s5xxx_ring_send_wait(struct s5xxx_ring *ring,
				struct s5xxx_port *port, u16 cfg,
				const void *data, u32 len)
{
	u32 frame_len = ALIGN(sizeof(struct s5xxx_frame_hdr) + len,
			      S5XXX_FRAME_ALIGN);
	unsigned long timeout = jiffies + msecs_to_jiffies(TX_TIMEOUT_MS);
	int ret;

	while (s5xxx_is_ready(ring->sm)) {
		ret = s5xxx_ring_send(ring, s5xxx_port_channel(port),
				      &port->seq, cfg, data, len);
		if (ret != -EAGAIN)
			return ret;
		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;
		wait_event_timeout(ring->tx_wait,
				   s5xxx_ring_has_space(ring, frame_len),
				   msecs_to_jiffies(TX_POLL_MS));
	}

	return -ENODEV;
}

/* Send a message, in fragments if it is longer than the port's frames */
static int s5xxx_ring_send_skb(struct s5xxx_ring *ring, struct s5xxx_port *port,
			       const struct sk_buff *skb)
{
	u16 flags = S5XXX_FRAME_FIRST;
	unsigned int pos = 0;
	unsigned int left;
	unsigned int len;
	u16 cfg;
	int ret;

	if (skb->len <= s5xxx_port_frame_size(port))
		return s5xxx_ring_send_wait(ring, port, S5XXX_FRAME_SINGLE,
					    skb->data, skb->len);

	port->frag_id = (port->frag_id + 1) % S5XXX_FRAG_IDS;

	for (left = DIV_ROUND_UP(skb->len, S5XXX_FRAG_SIZE); left--;
	     pos += len) {
		len = min_t(u32, skb->len - pos, S5XXX_FRAG_SIZE);
		if (!left)
			flags = S5XXX_FRAME_LAST;
		cfg = FIELD_PREP(S5XXX_FRAME_ID, port->frag_id) |
		      FIELD_PREP(S5XXX_FRAME_LEFT, left) | flags;

		ret = s5xxx_ring_send_wait(ring, port, cfg, skb->data + pos,
					   len);
		if (ret)
			return ret;
		flags = 0;
	}

	return 0;
}

struct s5xxx_skb_cb {
	struct s5xxx_port *port;
};

#define S5XXX_SKB_CB(skb)	((struct s5xxx_skb_cb *)(skb)->cb)

/* A long message can fill the whole FMT ring, so send them in order */
static void s5xxx_ring_tx_work(struct work_struct *work)
{
	struct s5xxx_ring *ring =
		container_of(work, struct s5xxx_ring, tx_work);
	struct s5xxx_modem *sm = ring->sm;
	struct s5xxx_port *port;
	struct sk_buff *skb;
	int ret;

	while (s5xxx_is_ready(sm) && (skb = skb_dequeue(&ring->txq))) {
		port = S5XXX_SKB_CB(skb)->port;

		s5xxx_mark_busy(sm);
		ret = s5xxx_ring_send_skb(ring, port, skb);
		if (ret) {
			dev_err_ratelimited(sm->dev,
					    "Failed to send %u bytes on channel %#x: %d\n",
					    skb->len, s5xxx_port_channel(port),
					    ret);
			kfree_skb(skb);
		} else {
			consume_skb(skb);
		}
		s5xxx_port_tx_done(port);
	}
}

int s5xxx_ring_queue(struct s5xxx_ring *ring, struct s5xxx_port *port,
		     struct sk_buff *skb)
{
	BUILD_BUG_ON(sizeof(struct s5xxx_skb_cb) > sizeof(skb->cb));

	if (!s5xxx_is_ready(ring->sm))
		return -ENODEV;

	S5XXX_SKB_CB(skb)->port = port;
	skb_queue_tail(&ring->txq, skb);
	queue_work(system_freezable_wq, &ring->tx_work);

	return 0;
}

/* How far the driver has written and the modem has read, in bytes */
void s5xxx_ring_tx_ptrs(struct s5xxx_ring *ring, u32 *head, u32 *tail)
{
	*head = s5xxx_ring_read_ptr(ring, TX_HEAD);
	*tail = s5xxx_ring_read_ptr(ring, TX_TAIL);
}

/* Whether there is something that the modem has not read yet */
bool s5xxx_ring_pending(struct s5xxx_ring *ring)
{
	u32 head;
	u32 tail;

	s5xxx_ring_tx_ptrs(ring, &head, &tail);

	return !skb_queue_empty(&ring->txq) || head != tail;
}

static void s5xxx_ring_deliver(struct s5xxx_ring *ring,
			       const struct s5xxx_frame_hdr *hdr,
			       struct sk_buff *skb)
{
	struct s5xxx_modem *sm = ring->sm;
	u16 cfg = le16_to_cpu(hdr->cfg);
	struct s5xxx_port *port;

	trace_s5xxx_rx(sm->dev, hdr->ch, cfg, skb->data, skb->len);

	if (hdr->ch == S5XXX_CH_GNSS_BOOT) {
		s5xxx_gnss_rx(sm, skb);
		consume_skb(skb);
		return;
	}

	port = s5xxx_port_find(sm, hdr->ch);
	if (port) {
		s5xxx_port_rx(port, cfg, skb);
		return;
	}

	/* Some packets come this way and not through the packet queues */
	if (!s5xxx_net_rx(sm, NULL, hdr->ch, skb))
		return;

	dev_dbg_ratelimited(sm->dev, "%u bytes on unused channel %#x\n",
			    skb->len, hdr->ch);
	kfree_skb(skb);
}

/* There is no memory for a frame, so tell those who wait for it */
static void s5xxx_ring_lost(struct s5xxx_ring *ring,
			    const struct s5xxx_frame_hdr *hdr)
{
	struct s5xxx_port *port;

	if (hdr->ch == S5XXX_CH_GNSS_BOOT) {
		s5xxx_gnss_rx(ring->sm, NULL);
		return;
	}

	port = s5xxx_port_find(ring->sm, hdr->ch);
	if (port)
		s5xxx_port_rx(port, le16_to_cpu(hdr->cfg), NULL);
	else
		s5xxx_net_rx_lost(ring->sm, hdr->ch);
}

/* Handle the messages S5XXX_MSG_SEND_* and S5XXX_MSG_REQ_ACK_* */
void s5xxx_ring_rx(struct s5xxx_ring *ring, u32 msgs)
{
	u32 head = s5xxx_ring_read_ptr(ring, RX_HEAD);
	u32 tail = s5xxx_ring_read_ptr(ring, RX_TAIL);
	struct device *dev = ring->sm->dev;
	u32 size = ring->conf->rx_size;
	struct s5xxx_frame_hdr hdr;
	struct sk_buff *skb;
	u32 avail;
	u32 len;
	u32 pos;

	wake_up_all(&ring->tx_wait);

	if (head >= size || tail >= size) {
		dev_err_ratelimited(dev, "Invalid ring pointers %#x, %#x\n",
				    head, tail);
		return;
	}

	/* Read the data after the pointer */
	rmb();

	while (head != tail) {
		avail = size - 1 - s5xxx_ring_space(size, head, tail);
		if (avail < sizeof(hdr))
			break;

		pos = s5xxx_ring_copy_from(ring, tail, &hdr, sizeof(hdr));
		len = le16_to_cpu(hdr.len);

		/* The rest of a frame with an impossible length never comes */
		if (le16_to_cpu(hdr.sync) != S5XXX_FRAME_SYNC ||
		    len < sizeof(hdr) ||
		    ALIGN(len, S5XXX_FRAME_ALIGN) >= size) {
			dev_err_ratelimited(dev,
					    "Invalid frame, lost %u bytes\n",
					    avail);
			tail = head;
			break;
		}

		if (ALIGN(len, S5XXX_FRAME_ALIGN) > avail)
			break;
		tail = (tail + ALIGN(len, S5XXX_FRAME_ALIGN)) % size;

		len -= sizeof(hdr);
		if (!len)
			continue;

		skb = alloc_skb(len, GFP_KERNEL);
		if (!skb) {
			s5xxx_ring_lost(ring, &hdr);
			continue;
		}

		s5xxx_ring_copy_from(ring, pos, skb_put(skb, len), len);
		s5xxx_ring_deliver(ring, &hdr, skb);
	}

	s5xxx_ring_write_ptr(ring, RX_TAIL, tail);

	/* Without data, an earlier call can have read it already */
	if (msgs & ring->conf->req_ack)
		s5xxx_send_msg(ring->sm, S5XXX_MSG_VALID | ring->conf->res_ack);
}

/* Empty the rings and tell the modem that they can be used */
void s5xxx_rings_reset(struct s5xxx_modem *sm, u32 magic)
{
	writel(0, sm->ipc + S5XXX_IPC_MAGIC);
	writel(0, sm->ipc + S5XXX_IPC_ACCESS);
	memset_io(sm->ipc + S5XXX_IPC_RING_PTRS, 0, S5XXX_IPC_RING_PTRS_SIZE);
	writel(magic, sm->ipc + S5XXX_IPC_MAGIC);
	writel(1, sm->ipc + S5XXX_IPC_ACCESS);
}

/* Called when s5xxx_is_ready() is no longer true, which stops the work */
void s5xxx_rings_stop(struct s5xxx_modem *sm)
{
	int i;

	for (i = 0; i < S5XXX_NUM_RINGS; i++) {
		wake_up_all(&sm->rings[i].tx_wait);
		cancel_work_sync(&sm->rings[i].tx_work);
		skb_queue_purge(&sm->rings[i].txq);
		sm->rings[i].seq = 0;
	}
}

void s5xxx_rings_init(struct s5xxx_modem *sm)
{
	int i;

	for (i = 0; i < S5XXX_NUM_RINGS; i++) {
		struct s5xxx_ring *ring = &sm->rings[i];

		ring->sm = sm;
		ring->conf = &s5xxx_ring_confs[i];
		mutex_init(&ring->tx_lock);
		skb_queue_head_init(&ring->txq);
		init_waitqueue_head(&ring->tx_wait);
		INIT_WORK(&ring->tx_work, s5xxx_ring_tx_work);
	}
}
