/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung Exynos Modem 5300/5400 PCIe driver
 *
 * Copyright (C) 2025 Steffen Deusch <steffen@deusch.me>
 * Copyright (C) 2025-2026 Trijal Saha <trijalsaha2012@gmail.com>
 * Copyright (C) 2026 Luka Gejak <luka.gejak@linux.dev>
 */

#ifndef __S5XXX_H__
#define __S5XXX_H__

#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/reset-controller.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

struct device;
struct firmware;
struct gpio_desc;
struct pci_dev;
struct pci_saved_state;
struct reset_control;
struct wwan_port;

/* The shared memory for messages. All of it is written little endian. */
#define S5XXX_IPC_MAGIC			0x000
#define  S5XXX_IPC_MAGIC_BOOT		0xbdbd
#define  S5XXX_IPC_MAGIC_RUN		0xaa
#define S5XXX_IPC_ACCESS		0x004
#define S5XXX_IPC_RING_PTRS		0x008
#define S5XXX_IPC_RING_PTRS_SIZE	0x020
#define S5XXX_IPC_SRINFO_OFFSET		0x064
#define S5XXX_IPC_CAP_OFFSET		0x070
#define S5XXX_IPC_CAP			0x0a0	/* AP and modem words, twice */
#define S5XXX_IPC_CAP_SIZE		0x010
#define  S5XXX_CAP_UL_PKTPROC		BIT(0)
#define  S5XXX_CAP_EXT_CHANNELS		BIT(1)
#define S5XXX_IPC_AP2CP_MSG		0x800
#define S5XXX_IPC_CP2AP_MSG		0x804
#define  S5XXX_MSG_VALID		BIT(7)
#define  S5XXX_MSG_CMD			BIT(6)
#define  S5XXX_MSG_CMD_MASK		GENMASK(5, 0)
#define  S5XXX_MSG_SEND_RAW		BIT(0)
#define  S5XXX_MSG_SEND_FMT		BIT(1)
#define  S5XXX_MSG_RES_ACK_RAW		BIT(2)
#define  S5XXX_MSG_RES_ACK_FMT		BIT(3)
#define  S5XXX_MSG_REQ_ACK_RAW		BIT(4)
#define  S5XXX_MSG_REQ_ACK_FMT		BIT(5)
#define S5XXX_IPC_AP2CP_STATUS		0x808
#define  S5XXX_STATUS_AP_ONLINE		BIT(1)
#define  S5XXX_STATUS_AP_ACTIVE		BIT(5)
#define  S5XXX_STATUS_LINK_SLEEP	BIT(14)
#define S5XXX_IPC_CP2AP_STATUS		0x80c
#define S5XXX_IPC_AP2CP_TIME		0x824
#define  S5XXX_TIME_SEC			GENMASK(31, 20)
#define  S5XXX_TIME_USEC		GENMASK(19, 0)
#define S5XXX_IPC_HANDOVER		0x82c
#define S5XXX_IPC_HANDOVER_SIZE		161U
#define S5XXX_IPC_BOOT_IMAGE		0x10000
#define S5XXX_IPC_SRINFO		0x400000
#define S5XXX_IPC_GNSS			0x800000
#define S5XXX_IPC_GNSS_SIZE		0x400000

/* Commands, with S5XXX_MSG_VALID and S5XXX_MSG_CMD */
#define S5XXX_CMD_INIT_START		0x01	/* from the modem */
#define S5XXX_CMD_INIT_END		0x02
#define S5XXX_CMD_CRASH_RESET		0x07	/* from the modem */
#define S5XXX_CMD_PHONE_START		0x08	/* from the modem */
#define S5XXX_CMD_CRASH_EXIT		0x09	/* from the modem */
#define S5XXX_CMD_PIF_INIT_DONE		0x0d

/* The boot status, which the modem writes next to its MSI address */
#define S5XXX_BOOT_ERR_REPORT		0x08
#define S5XXX_BOOT_STAGE		0x10
#define  S5XXX_BOOT_STAGE_BL1_DONE	0x3fff
#define  S5XXX_BOOT_STAGE_DONE		0xffff
#define S5XXX_BOOT_IMG_ADDR_LO		0x14
#define S5XXX_BOOT_IMG_ADDR_HI		0x18
#define S5XXX_BOOT_IMG_SIZE		0x1c
#define S5XXX_BOOT_STATUS_START		0x20
#define S5XXX_BOOT_STATUS_END		0x44

/* Doorbell register in BAR 0 */
#define S5XXX_DB_MSG			(BIT(16) | 0x0)
#define S5XXX_DB_LINK_ACK		(BIT(16) | 0xe)

/* Channels */
#define S5XXX_CH_AT			0x15
#define S5XXX_CH_RFS			0x29
#define S5XXX_CH_DM			0x51
#define S5XXX_CH_LOOPBACK		0x52
#define S5XXX_CH_RCS0			0x5b
#define S5XXX_CH_WFC0			0x5d
#define S5XXX_CH_OEM0			0x81
#define S5XXX_CH_OEM_TEST		0x89
#define S5XXX_CH_PDP0			0xb5
#define S5XXX_CH_GNSS			0xef
#define S5XXX_CH_GNSS_BOOT		0xf0
#define S5XXX_CH_BOOT			0xf1
#define S5XXX_CH_SIT0			0xf5

#define S5XXX_NUM_PORTS			20
#define S5XXX_NUM_LINKS			31
#define S5XXX_NUM_DL_QUEUES		4

/* Size of the shared memory for IP packets, the modem expects this layout */
#define S5XXX_PKTPROC_SIZE		SZ_32M

/**
 * struct s5xxx_frame_hdr - header of each frame in the message rings
 * @sync:	S5XXX_FRAME_SYNC
 * @seq:	frame counter of the ring
 * @cfg:	whether this is a whole message or a fragment of one
 * @len:	length of the frame, with this header
 * @ch:		channel
 * @ch_seq:	frame counter of the channel
 * @reserved:	zero
 *
 * Frames are padded to a multiple of S5XXX_FRAME_ALIGN bytes.
 */
struct s5xxx_frame_hdr {
	__le16 sync;
	__le16 seq;
	__le16 cfg;
	__le16 len;
	u8 ch;
	u8 ch_seq;
	__le16 reserved;
};

static_assert(sizeof(struct s5xxx_frame_hdr) == 12);

#define S5XXX_FRAME_SYNC		0xabcd
#define S5XXX_FRAME_FIRST		BIT(15)
#define S5XXX_FRAME_LAST		BIT(14)
#define S5XXX_FRAME_SINGLE		(S5XXX_FRAME_FIRST | S5XXX_FRAME_LAST)
#define S5XXX_FRAME_ID			GENMASK(13, 8)
#define S5XXX_FRAME_LEFT		GENMASK(7, 0)
#define S5XXX_FRAME_ALIGN		8

/* Payload of a frame that is a fragment, and fragments in a message */
#define S5XXX_FRAG_SIZE			(2048 - sizeof(struct s5xxx_frame_hdr))
#define S5XXX_FRAGS_MAX			256
#define S5XXX_FRAG_IDS			64

enum s5xxx_state {
	S5XXX_STATE_OFF,	/* not running */
	S5XXX_STATE_BOOT,
	S5XXX_STATE_READY,	/* waits for INIT_END, the rings are in use */
	S5XXX_STATE_ONLINE,
	S5XXX_STATE_CRASHED,	/* about to be booted again */
};

struct s5xxx_modem;

enum s5xxx_file {
	S5XXX_FILE_MODEM,
	S5XXX_FILE_HANDOVER,
	S5XXX_FILE_NV_NORMAL,
	S5XXX_FILE_NV_PROTECTED,
	S5XXX_FILE_REPLAY,
	S5XXX_FILE_GNSS,
	S5XXX_FILE_GNSS_CONFIG,
	S5XXX_FILE_RF_CONFIG,
	S5XXX_NUM_FILES
};

/**
 * struct s5xxx_section - firmware image that the bootloader loads
 * @name:	name in the table of contents, NULL for the table itself
 * @file:	file with the image, by default it is in the main one
 * @verify:	the bootloader wants to be told the checksum
 * @optional:	send zeros if there is no file, or for the rest of a short one
 */
struct s5xxx_section {
	const char *name;
	enum s5xxx_file file;
	bool verify;
	bool optional;
};

/**
 * struct s5xxx_variant - differences between the modems
 * @files:		names of the firmware files, by &enum s5xxx_file
 * @sections:		firmware images in the order of loading
 * @num_sections:	number of @sections
 * @bl1_size:		size of the first of the two images that the boot ROM
 *			loads, or 0 if it loads only one
 * @doorbell:		offset of the doorbell register in its BAR
 */
struct s5xxx_variant {
	const char * const *files;
	const struct s5xxx_section *sections;
	unsigned int num_sections;
	size_t bl1_size;
	u32 doorbell;
};

enum s5xxx_ring_id {
	S5XXX_RING_FMT,
	S5XXX_RING_RAW,
	S5XXX_NUM_RINGS,
};

struct s5xxx_ring_conf;

/**
 * struct s5xxx_stall - progress of the modem in one queue
 * @pending:	it had something to read at the last check, and the driver has
 *		not seen any progress since
 * @tail:	how far it had read
 * @since:	when it was first seen there, in jiffies
 */
struct s5xxx_stall {
	bool pending;
	u32 tail;
	unsigned long since;
};

/**
 * struct s5xxx_ring - pair of byte rings that carry messages
 * @sm:		modem
 * @conf:	where the ring is in the shared memory
 * @tx_lock:	protects the producer side
 * @seq:	frame counter
 * @txq:	messages that wait for space in the ring
 * @tx_work:	moves messages from @txq to the ring
 * @tx_wait:	woken when the modem may have made space
 * @stall:	progress of the modem, protected by the lock of the link
 */
struct s5xxx_ring {
	struct s5xxx_modem *sm;
	const struct s5xxx_ring_conf *conf;
	struct mutex tx_lock; /* serializes ring producers */
	u16 seq;
	struct sk_buff_head txq;
	struct work_struct tx_work;
	wait_queue_head_t tx_wait;
	struct s5xxx_stall stall;
};

struct s5xxx_port_conf;

/**
 * struct s5xxx_port - channel with a WWAN port
 * @sm:		modem
 * @conf:	channel and properties of the port
 * @lock:	serializes port access and queue accounting
 * @wwan:	WWAN port while registered
 * @seq:	frame counter
 * @frag_id:	id of the last message sent in fragments
 * @tx_queued:	messages in the queue of the ring, and the one that its work has
 *		taken off the queue until it is sent
 * @opened:	whether user space has the port open
 * @rx_queued:	clones of the messages that user space may not have read
 * @rx_closed:	all clones that were left when the port was last closed, of which
 *		some messages can have been read
 * @rx_bytes:	memory used by both
 * @rx_work:	frees the clones of the messages that were read
 * @rx_frags:	messages of which the last fragment is missing, by id
 * @rx_left:	fragments that were left after the last one, by id
 */
struct s5xxx_port {
	struct s5xxx_modem *sm;
	const struct s5xxx_port_conf *conf;
	struct mutex lock; /* port state and queue depth */
	struct wwan_port *wwan;
	u8 seq;
	u8 frag_id;
	unsigned int tx_queued;
	bool opened;
	struct sk_buff_head rx_queued;
	struct sk_buff_head rx_closed;
	unsigned int rx_bytes;
	struct delayed_work rx_work;
	struct sk_buff *rx_frags[S5XXX_FRAG_IDS];
	u8 rx_left[S5XXX_FRAG_IDS];
};

struct s5xxx_link;

/**
 * struct s5xxx_modem - driver data
 * @dev:		device
 * @pdev:		PCI device
 * @variant:		properties of the modem
 * @modem_reset:	power cycles the modem
 * @dump_reset:		makes the bootloader report a crash, optional
 * @ap2cp_active:	tells the modem that the system is not asleep
 * @ap2cp_wakeup:	tells the modem to keep the link
 * @cp2ap_active:	whether the modem runs
 * @cp2ap_wakeup:	whether the modem wants the link
 * @wake_masked:	wake IRQ needs rearming
 * @wakeup_irq:		interrupt of @cp2ap_wakeup
 * @doorbell:		doorbell register
 * @ipc:		shared memory for messages
 * @ipc_phys:		its address
 * @boot:		shared memory with the boot status
 * @pktproc:		shared memory for IP packets
 * @d3cold_delay:	original PCI delay
 * @bridge_cfg:		config space of the root port
 * @pdev_cfg:		config space of the modem, which it loses with the link
 * @state:		see enum s5xxx_state
 * @boot_work:		boots the modem, also after a crash
 * @boot_tried:		the modem has to be reset before the next boot
 * @retry_delay:	delay of the next retry, in milliseconds
 * @boot_seq:		counter of the frames to the bootloader
 * @boot_crashed:	the firmware crashed before the modem was ready
 * @restarted:		the modem is booted again, but has not crashed
 * @online_since:	when the modem came online, in jiffies
 * @started:		the modem has sent PHONE_START, or has crashed before
 * @opened:		user space has opened the port for files, or the modem
 *			crashed before it was online
 * @irq_cmds:		commands for the interrupt thread
 * @irq_msgs:		other messages for the interrupt thread
 * @pci_reset:		the PCI core resets the modem and holds the config locks
 * @link_lock:		serializes getting and putting @link_ref
 * @link_ref:		holds a runtime PM reference, for the boot or the modem
 * @db_lock:		protects the doorbell and link flags
 * @link_up:		the link can be used
 * @pending_cmd:	command that the modem has not been told yet, or 0
 * @pending_msgs:	other messages that it has not been told yet, or 0
 * @db_deadline:	when the pending messages must have been sent, in jiffies
 * @link_armed:		the modem has had the link down since it booted
 * @relink_errors:	failed attempts to get the link back
 * @stalled:		the modem has not read everything, but does not want
 *			the link
 * @stall_told:		when that was first seen or the last try to tell it
 *			again, in jiffies
 * @ul_stall:		progress of the modem in the uplink queue
 * @busy_until:		keep the link until then, in jiffies
 * @pm_work:		gets or puts @link_ref as the modem asks
 * @rings:		message rings
 * @ports:		channels with a WWAN port
 * @napi_dev:		device for @napi
 * @napi:		polls the downlink
 * @links:		network interfaces
 * @net_registered:	the interfaces can be created
 * @dl_next:		first downlink queue to poll
 * @dl_pos:		next descriptor to read, by queue
 * @ul_lock:		protects the uplink queue and its state
 * @ul_pos:		next descriptor to fill
 * @ul_active:		the modem takes packets
 * @ul_end_bit:		the modem wants the last descriptor to be marked
 * @gnss_lock:		serializes booting the GNSS receiver
 * @gnss_rcdev:		resets, and thereby boots, the GNSS receiver
 * @gnss_seq:		sequence number of the last command, not in the reply
 * @gnss_booted:	the last boot of the receiver succeeded, cleared when
 *			its reset is asserted or the modem is stopped
 * @gnss_pending:	a command timed out, so wait for its reply first
 * @gnss_late:		commands without a reply, since the last one that shows
 *			that the replies match the commands
 * @gnss_restart:	restart the receiver after modem recovery
 * @gnss_tries:		failed attempts to do that since the modem booted
 * @gnss_work:		restarts the receiver
 * @gnss_reply:		reply received, or the modem crashed
 * @gnss_rx_lock:	protects @gnss_waiting, @gnss_late and the reply
 * @gnss_waiting:	a reply to @gnss_cmd is accepted, also while the command
 *			waits for the ring
 * @gnss_error:		-ENOMEM if the reply was lost, -EPROTO if it is not
 *			valid, or 0
 * @gnss_cmd:		low byte of the last command, which the reply repeats
 * @gnss_status:	status in that reply
 * @gnss_boots:		number of earlier boots of the receiver in that reply
 */
struct s5xxx_modem {
	struct device *dev;
	struct pci_dev *pdev;
	const struct s5xxx_variant *variant;

	struct reset_control *modem_reset;
	struct reset_control *dump_reset;
	struct gpio_desc *ap2cp_active;
	struct gpio_desc *ap2cp_wakeup;
	struct gpio_desc *cp2ap_active;
	struct gpio_desc *cp2ap_wakeup;
	bool wake_masked;
	int wakeup_irq;

	void __iomem *doorbell;
	void __iomem *ipc;
	phys_addr_t ipc_phys;
	void __iomem *boot;
	void __iomem *pktproc;

	unsigned int d3cold_delay;
	struct pci_saved_state *bridge_cfg;
	struct pci_saved_state *pdev_cfg;

	enum s5xxx_state state;
	struct delayed_work boot_work;
	bool boot_tried;
	unsigned int retry_delay;
	u8 boot_seq;
	bool boot_crashed;
	bool restarted;
	unsigned long online_since;
	struct completion started;
	struct completion opened;
	DECLARE_BITMAP(irq_cmds, S5XXX_MSG_CMD_MASK + 1);
	atomic_t irq_msgs;

	bool pci_reset;
	/* Serializes the changes of link_ref and of its reference */
	struct mutex link_lock;
	bool link_ref;
	/* Protects the doorbell and the state of the link */
	spinlock_t db_lock;
	bool link_up;
	u32 pending_cmd;
	u32 pending_msgs;
	unsigned long db_deadline;
	bool link_armed;
	unsigned int relink_errors;
	bool stalled;
	unsigned long stall_told;
	struct s5xxx_stall ul_stall;
	unsigned long busy_until;
	struct delayed_work pm_work;

	struct s5xxx_ring rings[S5XXX_NUM_RINGS];
	struct s5xxx_port ports[S5XXX_NUM_PORTS];

	struct net_device *napi_dev;
	struct napi_struct napi;
	struct s5xxx_link __rcu *links[S5XXX_NUM_LINKS];
	bool net_registered;
	unsigned int dl_next;
	u32 dl_pos[S5XXX_NUM_DL_QUEUES];
	/* Protects the uplink queue */
	spinlock_t ul_lock;
	u32 ul_pos;
	bool ul_active;
	bool ul_end_bit;

	/* Serializes booting the receiver */
	struct mutex gnss_lock;
	struct reset_controller_dev gnss_rcdev;
	u8 gnss_seq;
	bool gnss_booted;
	bool gnss_pending;
	unsigned int gnss_late;
	bool gnss_restart;
	unsigned int gnss_tries;
	struct delayed_work gnss_work;
	struct completion gnss_reply;
	/* Protects the reply and what it is compared with */
	spinlock_t gnss_rx_lock;
	bool gnss_waiting;
	int gnss_error;
	u8 gnss_cmd;
	u8 gnss_status;
	u8 gnss_boots;
};

static inline bool s5xxx_is_ready(struct s5xxx_modem *sm)
{
	enum s5xxx_state state = READ_ONCE(sm->state);

	return state == S5XXX_STATE_READY || state == S5XXX_STATE_ONLINE;
}

/* s5xxx_pci.c */
void s5xxx_crashed(struct s5xxx_modem *sm, const char *reason);
void s5xxx_restart(struct s5xxx_modem *sm);

/* s5xxx_boot.c */
extern const struct s5xxx_variant s5300_variant;
extern const struct s5xxx_variant s5400_variant;

int s5xxx_boot(struct s5xxx_modem *sm);
int s5xxx_coredump(struct s5xxx_modem *sm);
int s5xxx_read_file(struct s5xxx_modem *sm, enum s5xxx_file file, void *buf,
		    size_t size, size_t offset);
int s5xxx_request_optional(struct s5xxx_modem *sm, enum s5xxx_file file,
			   const struct firmware **fw);

/* s5xxx_pm.c */
extern const struct dev_pm_ops s5xxx_pm_ops;

bool s5xxx_link_get_if_up(struct s5xxx_modem *sm);
void s5xxx_link_put(struct s5xxx_modem *sm);
int s5xxx_link_renew(struct s5xxx_modem *sm);
int s5xxx_reset(struct s5xxx_modem *sm, struct reset_control *reset);
int s5xxx_ring_doorbell(struct s5xxx_modem *sm, u32 val);
void s5xxx_send_msg(struct s5xxx_modem *sm, u32 msg);
void s5xxx_mark_busy(struct s5xxx_modem *sm);
void s5xxx_tx_progress(struct s5xxx_modem *sm, struct s5xxx_stall *stall,
		       u32 tail);
void s5xxx_pm_enable(struct s5xxx_modem *sm);
int s5xxx_pm_init(struct s5xxx_modem *sm);
int s5xxx_pm_start(struct s5xxx_modem *sm);
void s5xxx_pm_delay_suspend(struct s5xxx_modem *sm);
void s5xxx_pm_stop(struct s5xxx_modem *sm);
void s5xxx_pm_reset(struct s5xxx_modem *sm);

/* s5xxx_ring.c */
u32 s5xxx_ring_space(u32 size, u32 head, u32 tail);
int s5xxx_ring_send(struct s5xxx_ring *ring, u8 ch, u8 *seq, u16 cfg,
		    const void *data, u32 len);
int s5xxx_ring_send_boot(struct s5xxx_ring *ring, u8 *seq, const void *data,
			 u32 len, u32 reply, bool doorbell);
int s5xxx_ring_queue(struct s5xxx_ring *ring, struct s5xxx_port *port,
		     struct sk_buff *skb);
bool s5xxx_ring_pending(struct s5xxx_ring *ring);
void s5xxx_ring_tx_ptrs(struct s5xxx_ring *ring, u32 *head, u32 *tail);
void s5xxx_ring_rx(struct s5xxx_ring *ring, u32 msgs);
void s5xxx_rings_reset(struct s5xxx_modem *sm, u32 magic);
void s5xxx_rings_stop(struct s5xxx_modem *sm);
void s5xxx_rings_init(struct s5xxx_modem *sm);

/* s5xxx_port.c */
struct s5xxx_port *s5xxx_port_find(struct s5xxx_modem *sm, u8 ch);
u32 s5xxx_port_frame_size(struct s5xxx_port *port);
u8 s5xxx_port_channel(struct s5xxx_port *port);
void s5xxx_port_rx(struct s5xxx_port *port, u16 cfg, struct sk_buff *skb);
void s5xxx_port_tx_done(struct s5xxx_port *port);
void s5xxx_ports_init(struct s5xxx_modem *sm);
int s5xxx_ports_register(struct s5xxx_modem *sm);
void s5xxx_ports_unregister(struct s5xxx_modem *sm);

/* s5xxx_netdev.c */
void s5xxx_net_setup_rings(struct s5xxx_modem *sm);
void s5xxx_net_publish_rings(struct s5xxx_modem *sm);
void s5xxx_net_start(struct s5xxx_modem *sm);
void s5xxx_net_stop(struct s5xxx_modem *sm);
bool s5xxx_net_tx_pending(struct s5xxx_modem *sm);
void s5xxx_net_tx_ptrs(struct s5xxx_modem *sm, u32 *head, u32 *tail);
int s5xxx_net_rx(struct s5xxx_modem *sm, struct napi_struct *napi, u8 ch,
		 struct sk_buff *skb);
void s5xxx_net_rx_lost(struct s5xxx_modem *sm, u8 ch);
int s5xxx_net_register(struct s5xxx_modem *sm);
void s5xxx_net_unregister(struct s5xxx_modem *sm);
int s5xxx_net_init(struct s5xxx_modem *sm);
void s5xxx_net_exit(struct s5xxx_modem *sm);

/* s5xxx_gnss.c */
int s5xxx_gnss_init(struct s5xxx_modem *sm);
void s5xxx_gnss_restart(struct s5xxx_modem *sm);
void s5xxx_gnss_stop(struct s5xxx_modem *sm);
void s5xxx_gnss_rx(struct s5xxx_modem *sm, const struct sk_buff *skb);

#endif /* __S5XXX_H__ */
