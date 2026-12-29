// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 WWAN ports
 *
 * Copyright (C) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/pm_wakeup.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <linux/wwan.h>

#include "s5xxx.h"

#define PORT_TX_QUEUE_LEN	16

/* Messages to keep for a closed port */
#define PORT_RX_BACKLOG		64

/* Delay of the scan for messages that were read, which can also run later */
#define PORT_RX_REAP_MS		MSEC_PER_SEC

/*
 * Limits for the memory of the messages that wait for a reader, with the
 * overhead of their buffers. Only the diagnostic log has long bursts.
 */
#define PORT_RX_MAX_BYTES	SZ_8M
#define PORT_RX_MAX_BYTES_DM	SZ_16M

/* Time for user space to read a message that must stop the system sleep */
#define PORT_RX_WAKE_MS		500

/* A SIT message starts with its type, a reserved byte and its ID */
#define SIT_HDR_SIZE		8
#define SIT_TYPE_INDICATION	2

/* Leave space to distinguish a full ring from an empty one. */
#define FMT_FRAME_SIZE		(SZ_4K - sizeof(struct s5xxx_frame_hdr) - \
				 S5XXX_FRAME_ALIGN)

/**
 * struct s5xxx_port_conf - properties of a port
 * @ch:		channel
 * @type:	type of the WWAN port
 * @ring:	ring that carries the channel
 * @frame_size:	longest message that is sent in one frame
 */
struct s5xxx_port_conf {
	u8 ch;
	enum wwan_port_type type;
	enum s5xxx_ring_id ring;
	u16 frame_size;
};

#define OEM_IPC_PORT(n) \
	{ S5XXX_CH_OEM0 + (n), WWAN_PORT_OEM_IPC, S5XXX_RING_FMT, \
	  S5XXX_FRAG_SIZE }

static const struct s5xxx_port_conf s5xxx_port_confs[S5XXX_NUM_PORTS] = {
	{ S5XXX_CH_AT, WWAN_PORT_AT, S5XXX_RING_RAW, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_SIT0, WWAN_PORT_SIT, S5XXX_RING_FMT, FMT_FRAME_SIZE },
	{ S5XXX_CH_SIT0 + 1, WWAN_PORT_SIT, S5XXX_RING_FMT, FMT_FRAME_SIZE },
	{ S5XXX_CH_RFS, WWAN_PORT_RFS, S5XXX_RING_RAW, SZ_4K },
	OEM_IPC_PORT(0),
	OEM_IPC_PORT(1),
	OEM_IPC_PORT(2),
	OEM_IPC_PORT(3),
	OEM_IPC_PORT(4),
	OEM_IPC_PORT(5),
	OEM_IPC_PORT(6),
	OEM_IPC_PORT(7),
	{ S5XXX_CH_OEM_TEST, WWAN_PORT_OEM_IPC, S5XXX_RING_RAW,
	  S5XXX_FRAG_SIZE },
	{ S5XXX_CH_DM, WWAN_PORT_DM, S5XXX_RING_RAW, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_LOOPBACK, WWAN_PORT_LOOPBACK, S5XXX_RING_RAW,
	  S5XXX_FRAG_SIZE },
	{ S5XXX_CH_RCS0, WWAN_PORT_RCS, S5XXX_RING_RAW, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_RCS0 + 1, WWAN_PORT_RCS, S5XXX_RING_RAW, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_WFC0, WWAN_PORT_WFC, S5XXX_RING_FMT, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_WFC0 + 1, WWAN_PORT_WFC, S5XXX_RING_RAW, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_GNSS, WWAN_PORT_GNSS_DUMP, S5XXX_RING_RAW, S5XXX_FRAG_SIZE },
};

struct s5xxx_port *s5xxx_port_find(struct s5xxx_modem *sm, u8 ch)
{
	int i;

	for (i = 0; i < S5XXX_NUM_PORTS; i++)
		if (sm->ports[i].conf->ch == ch)
			return &sm->ports[i];

	return NULL;
}

u8 s5xxx_port_channel(struct s5xxx_port *port)
{
	return port->conf->ch;
}

u32 s5xxx_port_frame_size(struct s5xxx_port *port)
{
	return port->conf->frame_size;
}

static int s5xxx_port_start(struct wwan_port *wwan)
{
	struct s5xxx_port *port = wwan_port_get_drvdata(wwan);

	guard(mutex)(&port->lock);
	port->wwan = wwan;
	port->opened = true;
	schedule_delayed_work(&port->rx_work,
			      msecs_to_jiffies(PORT_RX_REAP_MS));
	if (port->conf->type == WWAN_PORT_RFS)
		complete_all(&port->sm->opened);

	return 0;
}

static void s5xxx_port_stop(struct wwan_port *wwan)
{
	struct s5xxx_port *port = wwan_port_get_drvdata(wwan);

	guard(mutex)(&port->lock);
	port->opened = false;

	/* The WWAN core frees all of these after this */
	skb_queue_splice_tail_init(&port->rx_queued, &port->rx_closed);
	mod_delayed_work(system_percpu_wq, &port->rx_work,
			 msecs_to_jiffies(PORT_RX_REAP_MS));
}

static int s5xxx_port_tx(struct wwan_port *wwan, struct sk_buff *skb)
{
	struct s5xxx_port *port = wwan_port_get_drvdata(wwan);
	u32 max = port->conf->frame_size;
	int ret;

	if (port->conf->ring == S5XXX_RING_FMT)
		max = S5XXX_FRAGS_MAX * S5XXX_FRAG_SIZE;
	if (!skb->len || skb->len > max)
		return -EMSGSIZE;

	scoped_guard(mutex, &port->lock) {
		if (port->tx_queued == PORT_TX_QUEUE_LEN)
			return -EAGAIN;
		if (++port->tx_queued == PORT_TX_QUEUE_LEN)
			wwan_port_txoff(wwan);
	}

	ret = s5xxx_ring_queue(&port->sm->rings[port->conf->ring], port, skb);
	if (ret)
		s5xxx_port_tx_done(port);

	return ret;
}

void s5xxx_port_tx_done(struct s5xxx_port *port)
{
	guard(mutex)(&port->lock);
	if (port->tx_queued-- == PORT_TX_QUEUE_LEN)
		wwan_port_txon(port->wwan);
}

static const struct wwan_port_ops s5xxx_port_ops = {
	.start = s5xxx_port_start,
	.stop = s5xxx_port_stop,
	.tx = s5xxx_port_tx,
};

/*
 * Each fragment carries the number of fragments left in the message, which has
 * to be 0 for the one with S5XXX_FRAME_LAST, and only for that one. A new
 * message can have the ID of one that is not complete. An error pointer drops
 * the rest of a message.
 */
static struct sk_buff *s5xxx_port_rx_frag(struct s5xxx_port *port, u16 cfg,
					  struct sk_buff *skb)
{
	unsigned int left = FIELD_GET(S5XXX_FRAME_LEFT, cfg);
	unsigned int id = FIELD_GET(S5XXX_FRAME_ID, cfg);
	struct sk_buff **slot = &port->rx_frags[id];
	bool last = cfg & S5XXX_FRAME_LAST;
	struct sk_buff *msg = *slot;

	/* Start over, or drop the rest if the start or a part is missing */
	if (cfg & S5XXX_FRAME_FIRST || !msg || left + 1 != port->rx_left[id]) {
		if (!IS_ERR(msg))
			kfree_skb(msg);
		msg = cfg & S5XXX_FRAME_FIRST ? NULL : ERR_PTR(-EPROTO);
	}
	port->rx_left[id] = left;

	if (!skb || last != !left) {
		if (!IS_ERR(msg))
			kfree_skb(msg);
		msg = ERR_PTR(skb ? -EPROTO : -ENOMEM);
	} else if (!msg) {
		msg = alloc_skb((left + 1) *
				max_t(u32, skb->len, S5XXX_FRAG_SIZE),
				GFP_KERNEL);
		if (!msg)
			msg = ERR_PTR(-ENOMEM);
	}

	if (!IS_ERR(msg)) {
		if (skb->len <= skb_tailroom(msg)) {
			skb_put_data(msg, skb->data, skb->len);
		} else {
			kfree_skb(msg);
			msg = ERR_PTR(-EMSGSIZE);
		}
	}
	consume_skb(skb);

	if (!last) {
		*slot = msg;
		return NULL;
	}
	*slot = NULL;

	if (IS_ERR(msg)) {
		dev_warn_ratelimited(port->sm->dev,
				     "Dropped a message on channel %#x\n",
				     port->conf->ch);
		return NULL;
	}

	return msg;
}

/*
 * The WWAN core frees a message once it is read, and then the clone is alone.
 * With several readers this does not have to be the first one. The interrupt
 * thread still stops at the first one of @list that is in use, and only the
 * work looks at @all of them.
 */
static void s5xxx_port_rx_reap(struct s5xxx_port *port,
			       struct sk_buff_head *list, bool all)
{
	struct sk_buff *skb;
	struct sk_buff *tmp;

	lockdep_assert_held(&port->lock);

	skb_queue_walk_safe(list, skb, tmp) {
		if (skb_cloned(skb)) {
			if (!all)
				break;
			continue;
		}

		__skb_unlink(skb, list);
		port->rx_bytes -= skb->truesize;
		consume_skb(skb);
	}
}

static void s5xxx_port_rx_work(struct work_struct *work)
{
	struct s5xxx_port *port = container_of(to_delayed_work(work),
					       struct s5xxx_port, rx_work);
	bool closing;

	guard(mutex)(&port->lock);

	/* Look once more after the last one, for those that came meanwhile */
	closing = !skb_queue_empty(&port->rx_closed);
	s5xxx_port_rx_reap(port, &port->rx_closed, true);
	s5xxx_port_rx_reap(port, &port->rx_queued, true);

	/* Nobody reads from a closed port */
	if (closing || (port->opened && !skb_queue_empty(&port->rx_queued)))
		schedule_delayed_work(&port->rx_work,
				      msecs_to_jiffies(PORT_RX_REAP_MS));
}

static bool s5xxx_port_rx_full(struct s5xxx_port *port, unsigned int size)
{
	unsigned int max = port->conf->type == WWAN_PORT_DM ?
			   PORT_RX_MAX_BYTES_DM : PORT_RX_MAX_BYTES;

	return port->rx_bytes + size > max ||
	       (!port->opened &&
		skb_queue_len(&port->rx_queued) >= PORT_RX_BACKLOG);
}

/*
 * Whether the system must not go to sleep before user space has seen this, as
 * for a call or a text. An answer is only for a program that has asked, and
 * some indications come all the time without anybody waiting for them. The other
 * channels are for files, logs and data.
 */
static bool s5xxx_port_rx_wakes(struct s5xxx_port *port,
				const struct sk_buff *skb)
{
	if (port->conf->type != WWAN_PORT_SIT || skb->len < SIT_HDR_SIZE ||
	    skb->data[0] != SIT_TYPE_INDICATION)
		return false;

	switch (get_unaligned_le16(skb->data + 2)) {
	case 0x000d:	/* emergency numbers */
	case 0x0303:	/* SIM toolkit, from the SIM itself */
	case 0x0306:
	case 0x0604:	/* data connections */
	case 0x070e:	/* serving network */
	case 0x0720:	/* access barring */
	case 0x0742:	/* physical channels */
	case 0x074a:	/* refused by the network, comes with every try */
	case 0x074b:	/* access barring */
	case 0x0905:	/* network time */
	case 0x0906:	/* signal strength */
	case 0x0945:	/* sent when the radio goes idle */
	case 0x0c14:	/* location service is ready */
		return false;
	default:
		return true;
	}
}

static bool s5xxx_port_rx_queue(struct s5xxx_port *port, struct sk_buff *skb)
{
	struct sk_buff *clone;

	guard(mutex)(&port->lock);
	if (!port->wwan)
		return false;

	if (s5xxx_port_rx_full(port, skb->truesize)) {
		s5xxx_port_rx_reap(port, &port->rx_closed, false);
		s5xxx_port_rx_reap(port, &port->rx_queued, false);
	}
	if (s5xxx_port_rx_full(port, skb->truesize)) {
		if (port->opened)
			dev_warn_ratelimited(port->sm->dev,
					     "Channel %#x is full\n",
					     port->conf->ch);
		return false;
	}

	clone = skb_clone(skb, GFP_KERNEL);
	if (!clone)
		return false;

	__skb_queue_tail(&port->rx_queued, clone);
	port->rx_bytes += clone->truesize;

	/* First the event, or a reader could be done before it is counted */
	if (port->opened && s5xxx_port_rx_wakes(port, skb))
		pm_wakeup_dev_event(port->sm->dev, PORT_RX_WAKE_MS, false);

	wwan_port_rx(port->wwan, skb);
	if (port->opened)
		schedule_delayed_work(&port->rx_work,
				      msecs_to_jiffies(PORT_RX_REAP_MS));

	return true;
}

void s5xxx_port_rx(struct s5xxx_port *port, u16 cfg, struct sk_buff *skb)
{
	/* These come in long bursts, do not let the link go down in between */
	if (port->conf->type == WWAN_PORT_OEM_IPC)
		s5xxx_mark_busy(port->sm);

	if (port->conf->ring == S5XXX_RING_FMT &&
	    (cfg & S5XXX_FRAME_SINGLE) != S5XXX_FRAME_SINGLE)
		skb = s5xxx_port_rx_frag(port, cfg, skb);

	if (!skb)
		return;

	if (!s5xxx_port_rx_queue(port, skb))
		kfree_skb(skb);
}

int s5xxx_ports_register(struct s5xxx_modem *sm)
{
	int i;

	for (i = 0; i < S5XXX_NUM_PORTS; i++) {
		struct s5xxx_port *port = &sm->ports[i];
		struct wwan_port *wwan;

		wwan = wwan_create_port(sm->dev, port->conf->type,
					&s5xxx_port_ops, NULL, port);
		if (IS_ERR(wwan)) {
			dev_err(sm->dev,
				"Failed to create port for channel %#x: %pe\n",
				port->conf->ch, wwan);
			return PTR_ERR(wwan);
		}

		guard(mutex)(&port->lock);
		port->wwan = wwan;
	}

	return 0;
}

/* Called with the interrupt disabled and the work of the rings stopped */
void s5xxx_ports_unregister(struct s5xxx_modem *sm)
{
	int id;
	int i;

	for (i = 0; i < S5XXX_NUM_PORTS; i++) {
		struct s5xxx_port *port = &sm->ports[i];

		if (port->wwan)
			wwan_remove_port(port->wwan);
		cancel_delayed_work_sync(&port->rx_work);
		port->wwan = NULL;
		port->seq = 0;
		__skb_queue_purge(&port->rx_closed);
		__skb_queue_purge(&port->rx_queued);
		port->rx_bytes = 0;
		port->opened = false;
		port->tx_queued = 0;

		for (id = 0; id < S5XXX_FRAG_IDS; id++) {
			if (!IS_ERR(port->rx_frags[id]))
				kfree_skb(port->rx_frags[id]);
			port->rx_frags[id] = NULL;
		}
	}
}

void s5xxx_ports_init(struct s5xxx_modem *sm)
{
	int i;

	for (i = 0; i < S5XXX_NUM_PORTS; i++) {
		mutex_init(&sm->ports[i].lock);
		__skb_queue_head_init(&sm->ports[i].rx_queued);
		__skb_queue_head_init(&sm->ports[i].rx_closed);
		INIT_DEFERRABLE_WORK(&sm->ports[i].rx_work,
				     s5xxx_port_rx_work);
		sm->ports[i].sm = sm;
		sm->ports[i].conf = &s5xxx_port_confs[i];
	}
}
