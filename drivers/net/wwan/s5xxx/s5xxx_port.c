// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos Modem 5300/5400 WWAN ports
 *
 * Copyright (c) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (c) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/sizes.h>
#include <linux/wwan.h>

#include "s5xxx.h"

/* Messages of a port that can wait before user space has to */
#define PORT_TX_QUEUE_LEN	16

/* Messages to keep for a port that is not open */
#define PORT_RX_BACKLOG		64

/* The FMT ring limits the frames. One frame of it can fill it. */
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

/*
 * The modem rejects SIT messages in fragments unless they are longer than the
 * ring, but with OEM messages it requires them.
 */
static const struct s5xxx_port_conf s5xxx_port_confs[S5XXX_NUM_PORTS] = {
	{ S5XXX_CH_AT, WWAN_PORT_AT, S5XXX_RING_RAW, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_SIT0, WWAN_PORT_SIT, S5XXX_RING_FMT, FMT_FRAME_SIZE },
	{ S5XXX_CH_SIT0 + 1, WWAN_PORT_SIT, S5XXX_RING_FMT, FMT_FRAME_SIZE },
	{ S5XXX_CH_RFS, WWAN_PORT_RFS, S5XXX_RING_RAW, SZ_4K },
	{ S5XXX_CH_OEM0, WWAN_PORT_OEM_IPC, S5XXX_RING_FMT, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_OEM0 + 1, WWAN_PORT_OEM_IPC, S5XXX_RING_FMT, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_OEM0 + 2, WWAN_PORT_OEM_IPC, S5XXX_RING_FMT, S5XXX_FRAG_SIZE },
	{ S5XXX_CH_OEM0 + 3, WWAN_PORT_OEM_IPC, S5XXX_RING_FMT, S5XXX_FRAG_SIZE },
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

	/* This can come before wwan_create_port() has returned */
	port->wwan = wwan;
	WRITE_ONCE(port->opened, true);
	if (port->conf->type == WWAN_PORT_RFS)
		complete_all(&port->sm->opened);

	return 0;
}

static void s5xxx_port_stop(struct wwan_port *wwan)
{
	struct s5xxx_port *port = wwan_port_get_drvdata(wwan);

	port->backlog = 0;
	WRITE_ONCE(port->opened, false);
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

	if (atomic_inc_return(&port->tx_queued) >= PORT_TX_QUEUE_LEN)
		wwan_port_txoff(wwan);

	ret = s5xxx_ring_queue(&port->sm->rings[port->conf->ring], port, skb);
	if (ret)
		s5xxx_port_tx_done(port);

	return ret;
}

void s5xxx_port_tx_done(struct s5xxx_port *port)
{
	if (atomic_dec_return(&port->tx_queued) < PORT_TX_QUEUE_LEN)
		wwan_port_txon(port->wwan);
}

static const struct wwan_port_ops s5xxx_port_ops = {
	.start = s5xxx_port_start,
	.stop = s5xxx_port_stop,
	.tx = s5xxx_port_tx,
};

/*
 * Add a fragment to its message, and return the message when it is complete.
 *
 * The first fragment tells how many follow. If the message has to be dropped,
 * an error pointer takes its place until its last fragment has come.
 */
static struct sk_buff *s5xxx_port_rx_frag(struct s5xxx_port *port, u16 cfg,
					  struct sk_buff *skb)
{
	struct sk_buff **slot = &port->rx_frags[FIELD_GET(S5XXX_FRAME_ID, cfg)];
	bool last = cfg & S5XXX_FRAME_LAST;
	struct sk_buff *msg = *slot;

	if (!msg && !last) {
		msg = alloc_skb((FIELD_GET(S5XXX_FRAME_LEFT, cfg) + 1) *
				max_t(u32, skb->len, S5XXX_FRAG_SIZE),
				GFP_KERNEL);
		if (!msg)
			msg = ERR_PTR(-ENOMEM);
	}

	if (!IS_ERR_OR_NULL(msg)) {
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

	if (IS_ERR_OR_NULL(msg)) {
		dev_warn_ratelimited(port->sm->dev,
				     "dropped a message on channel %#x\n",
				     port->conf->ch);
		return NULL;
	}

	return msg;
}

void s5xxx_port_rx(struct s5xxx_port *port, u16 cfg, struct sk_buff *skb)
{
	/* These come in long bursts, don't let the link go down in between */
	if (port->conf->type == WWAN_PORT_OEM_IPC)
		s5xxx_mark_busy(port->sm);

	if (port->conf->ring == S5XXX_RING_FMT &&
	    (cfg & S5XXX_FRAME_SINGLE) != S5XXX_FRAME_SINGLE) {
		skb = s5xxx_port_rx_frag(port, cfg, skb);
		if (!skb)
			return;
	}

	if (!port->wwan ||
	    (!READ_ONCE(port->opened) && port->backlog++ >= PORT_RX_BACKLOG)) {
		kfree_skb(skb);
		return;
	}

	wwan_port_rx(port->wwan, skb);
}

void s5xxx_ports_register(struct s5xxx_modem *sm)
{
	int i;

	for (i = 0; i < S5XXX_NUM_PORTS; i++) {
		struct s5xxx_port *port = &sm->ports[i];
		struct wwan_port *wwan;

		wwan = wwan_create_port(sm->dev, port->conf->type,
					&s5xxx_port_ops, NULL, port);
		if (IS_ERR(wwan)) {
			dev_err(sm->dev, "failed to create port for channel %#x: %pe\n",
				port->conf->ch, wwan);
			continue;
		}
		port->wwan = wwan;
	}
}

/* Called with the interrupt disabled and the work of the rings stopped */
void s5xxx_ports_unregister(struct s5xxx_modem *sm)
{
	int i, id;

	for (i = 0; i < S5XXX_NUM_PORTS; i++) {
		struct s5xxx_port *port = &sm->ports[i];

		if (port->wwan)
			wwan_remove_port(port->wwan);
		port->wwan = NULL;
		port->seq = 0;
		port->backlog = 0;
		port->opened = false;
		atomic_set(&port->tx_queued, 0);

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
		sm->ports[i].sm = sm;
		sm->ports[i].conf = &s5xxx_port_confs[i];
	}
}
