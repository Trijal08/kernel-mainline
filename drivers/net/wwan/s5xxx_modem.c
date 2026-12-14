// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos s5300/s5400 modem PCIe boot driver (Google Tensor boards).
 *
 * Bring-up scope: boots the CP to its ONLINE state and answers the shared
 * memory command handshake.  No IPC ports or data path yet -- those follow
 * once the boot handshake is hardware-proven.  The protocol is ported from
 * the downstream GPL cpif driver (google-modules/radio/samsung/s5300,
 * modem_ctrl_s5100.c start_normal_boot()/link_device.c command handlers).
 *
 * Boot flow (all steps observed on downstream hardware traces):
 *  1. The RC driver has already rail-cycled the CP and trained the link; the
 *     mask ROM enumerates as 144d:a5a5 and parks in WAIT_DOORBELL.
 *  2. Move the RC's MSI target into the MSI carveout, allocate the EP's MSI
 *     vectors (the ROM reads the MSI capability address and DMA-writes its
 *     boot progress at fixed offsets above it).
 *  3. Stage the boot image ("BOOT" TOC entry of the factory modem.bin) at
 *     IPC-carveout+0x10000 and drive it in through the two s5400 mask-ROM
 *     doorbell stages: BL1 (first 0xb400 bytes) to boot_stage BL1_DONE, then
 *     the bootloader remainder to DONE.  The CP verifies each image internally
 *     -- no AP-side security call.
 *  4. Bounce the link (vendor s5100_poweroff_pcie/poweron_pcie): drop it,
 *     wait for CP2AP_WAKEUP, relink at Gen3 and restore EP config.
 *  5. Stream the remaining firmware sections (TOC, PSP, MAIN, APM, VSS,
 *     DBGCORE, then device NV/RF) into the NORM_RAW ring as SIT-framed std_dl
 *     frames; the cold CP's bootloader drains them into its DRAM.  (A warm CP
 *     that kept MAIN resident skips this and announces itself immediately.)
 *  6. Answer the shared-memory command handshake the CP then raises:
 *     INIT_START -> PIF_INIT_DONE, PHONE_START -> (queue init) INIT_END, ONLINE.
 */

#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/vmalloc.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pcie-zumapro.h>
#include <linux/pm_wakeirq.h>
#include <linux/suspend.h>
#include <linux/reset.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/timekeeping.h>
#include <linux/slab.h>
#include <linux/sprintf.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/wwan.h>

#define S5XXX_PCI_VENDOR_ID		0x144d
#define S5XXX_PCI_DEVICE_ID		0xa5a5

/*
 * MSI capability offset in the mask ROM's config space (DesignWare EP
 * default; downstream hardcodes it, print_msi_register()).
 */
#define S5XXX_ROM_MSI_CAP		0x50

/*
 * The 4K MSI carveout doubles as the boot status block (downstream
 * modem_ctrl.h struct msi_reg_type).  Offset 0 is the MSI termination
 * address; the fields above it are plain DMA targets.
 */
#define S5XXX_MSI_ERR_REPORT		0x08
#define S5XXX_MSI_BOOT_STAGE		0x10
#define S5XXX_MSI_IMG_ADDR_LO		0x14
#define S5XXX_MSI_IMG_ADDR_HI		0x18
#define S5XXX_MSI_IMG_SIZE		0x1c
#define S5XXX_MSI_OTP_VERSION		0x20
/* s5400 diagnostic fields (vendor struct msi_reg_type). */
#define S5XXX_MSI_FLAG_CAFE		0x30	/* CP-alive marker */
#define S5XXX_MSI_SUB_BOOT_STAGE	0x34
#define S5XXX_MSI_DB_LOOP_CNT		0x38
#define S5XXX_MSI_DB_RECEIVED		0x3c
#define S5XXX_MSI_BOOT_SIZE		0x40

/*
 * The mask ROM only tolerates MME=2 (exactly four vectors); MAIN raises
 * INIT_START on MSI message-data base 4, so the RC reserves vectors 0-3 first
 * (zumapro_pcie_reserve_msi_base) and the modem's four land at base 4.
 */
#define S5XXX_MSI_VECTORS		4

/*
 * boot_stage completion masks (vendor modem_ctrl.h).  The s5400 mask ROM boots
 * in two doorbell stages: it reports BL1_DOWNLOAD_DONE (bits 0..13, 0x3fff)
 * after the first boot image and DONE (bits 0..15, 0xffff) after the second.
 * The s5300 ROM takes the BOOT section in one go and 0x3fff is its DONE value,
 * so the difference is expressed per variant rather than baked in here.
 */
#define S5XXX_BOOT_STAGE_BL1_DONE	0x3fff
#define S5XXX_BOOT_STAGE_DONE		0xffff

/*
 * The BOOT section is split into the two doorbell images at a fixed point
 * (vendor cbd: BL1 = first 0xb400 bytes, bootloader = the remainder).  Both
 * are staged into the same boot slot; only the published size differs.
 */
#define S5XXX_BL1_IMG_SIZE		0xb400

/*
 * One std_dl stage of the cold-boot download.  Which sections a CP wants, and
 * in what order, differs per device, so the list is part of the variant (the
 * tables are further down, next to the download loop that walks them).
 */
struct s5xxx_dl_sec {
	const char	*toc_name;	/* NULL = the raw TOC table */
	const char	*fw_name;	/* non-NULL = request_firmware, variant-relative */
	bool		verify;		/* send the CRC-verify frame (MAIN) */
	/*
	 * A section the CP tolerates being empty.  The stage is still sent (the
	 * download server counts stages and will not launch MAIN until it has
	 * them all) -- only its contents may be absent.
	 */
	bool		optional;
	/*
	 * Stream exactly the length the TOC declares, zero-padding or clamping
	 * the staged file to it, rather than sending the file's own size.
	 */
	bool		pad_to_toc;
};

/*
 * Per-device differences.  Everything else -- the MSI status block, the TOC
 * layout, the SIT download protocol, the command handshake -- is common to the
 * family, so a variant carries only the mask-ROM boot shape, the directory its
 * firmware is packaged under, and the set of sections a cold CP expects.
 */
struct s5xxx_variant {
	const char	*fw_dir;		/* google/<fw_dir>/... */
	/* GNSS header policy that differs per board; see s5xxx_gnss_hdr_cfg. */
	u32		gnss_mems_cfg;
	u16		gnss_const_cfg;
	bool		two_stage_boot;	/* mask ROM wants BL1 then bootloader */
	u32		bl1_done;	/* boot_stage after the first image */
	u32		boot_done;	/* boot_stage once the ROM is finished */
	size_t		bl1_size;	/* split point of the BOOT section */
	const struct s5xxx_dl_sec *dl_secs;
	size_t		n_dl_secs;
};

/*
 * IPC region layout (downstream create_legacy_link_device() with tegu's DT
 * offsets, and the DRAM_V1 control-message words).
 */
#define S5XXX_IPC_MAGIC			0x00
#define S5XXX_IPC_ACCESS		0x04
#define S5XXX_IPC_Q_HEAD_TAIL		0x08	/* 8 words: FMT/RAW head+tail */
#define S5XXX_IPC_Q_WORDS		8
#define S5XXX_IPC_SRINFO_OFS_PTR	0x64
#define S5XXX_IPC_CAP_OFS_PTR		0x70
#define S5XXX_IPC_CAP_BASE		0xa0
#define S5XXX_IPC_CAP_WORDS		4	/* AP cap x2, CP cap x2 */
#define S5XXX_IPC_CAP_AP0		(S5XXX_IPC_CAP_BASE + 0x0)
#define S5XXX_IPC_CAP_AP1		(S5XXX_IPC_CAP_BASE + 0x8)
/*
 * AP capability part 0 (downstream set_ap_capabilities()), published at
 * INIT_START before PIF_INIT_DONE.  Bit0 PKTPROC_UL, bit1 CH_EXTENSION
 * (modem_v1.h).  CH_EXTENSION is a no-op on the AP side (pure protocol-format
 * flag); PKTPROC_UL is the only bit that arms real memory (pktproc_init_ul).
 * Stock publishes 0x3 (its info_region reads ap_capability[0]:0x00000003),
 * because it implements the uplink pktproc rings; this driver carries uplink on
 * the legacy RAW ring instead.  The gate that actually lets MAIN arm its
 * runtime IPC is the DL pktproc info region (below), NOT this word.
 */
#define S5XXX_AP_CAPABILITY_0		0x3

/*
 * Downlink pktproc info region (downstream pktproc_init(), link_rx_pktproc.c).
 * This is a pktproc-class CP: at INIT_START the vendor publishes a
 * struct pktproc_info_v2 at pktproc_base + info_rgn_offset describing where the
 * CP DMAs downlink packets.  MAIN reads it to finish its runtime-IPC bring-up;
 * with the region left zero MAIN never arms and never services the legacy
 * FMT/RAW control rings (AT/SIT/RFS) -- the "reaches ONLINE but the rings stay
 * dead" symptom.  We publish a minimal-but-valid single-queue DL region pointing
 * into the reserved pktproc carveout so MAIN arms; we do not consume DL data
 * (control channels ride the legacy rings, only rmnet uses pktproc).
 *
 * All CP-visible pointers use the CP aperture base (pktproc_cp_base), which the
 * CP's outbound path maps back onto the same physical carveout the AP maps at
 * pktproc_phys.  Values/offsets are the komodo s5400 DT (fdt.dts modem node).
 */
/*
 * Geometry taken verbatim from the vendor cpif boot log (cpif_full.txt
 * pktproc_create / pktproc_create_ul).  DL info at pktproc base, UL info at
 * base + 0x1c00000 (the cp_rmem_1 carveout holds both).  All *_PBASE values are
 * the CP aperture view (pktproc_cp_base + offset).
 */
#define S5XXX_PKTPROC_CP_BASE		0x20000000	/* pktproc_cp_base */
#define S5XXX_PKTPROC_DESC_SKTBUF_SZ	16		/* sizeof(pktproc_desc_sktbuf) */
#define S5XXX_PKTPROC_DESC_UL_SZ	32		/* sizeof(pktproc_desc_ul) */

/* DL: 4 queues, sktbuf, true_packet_size 2048, 3456 desc/queue */
#define S5XXX_PKTPROC_DL_INFO_OFS	0x0
#define S5XXX_PKTPROC_DL_DESC_OFS	0x1000
#define S5XXX_PKTPROC_DL_BUFF_OFS	0x100000
#define S5XXX_PKTPROC_DL_MAX_PKT	0x630		/* 1584 */
#define S5XXX_PKTPROC_DL_TRUE_PKT	2048
#define S5XXX_PKTPROC_DL_DESC_MODE	1		/* DESC_MODE_SKTBUF */
#define S5XXX_PKTPROC_DL_NUM_QUEUE	4
#define S5XXX_PKTPROC_DL_NUM_DESC	3456
#define S5XXX_PKTPROC_DL_Q_DESC_SZ	(S5XXX_PKTPROC_DL_NUM_DESC * \
					 S5XXX_PKTPROC_DESC_SKTBUF_SZ)	/* 0xd800 */
#define S5XXX_PKTPROC_DL_Q_BUFF_SZ	(S5XXX_PKTPROC_DL_NUM_DESC * \
					 S5XXX_PKTPROC_DL_TRUE_PKT)	/* 0x6c0000 */

/* UL: 2 queues, 32-byte descriptors, into the second carveout at base+0x1c00000 */
#define S5XXX_PKTPROC_UL_INFO_OFS	0x1c00000
#define S5XXX_PKTPROC_UL_DESC_OFS	0x1c01000
#define S5XXX_PKTPROC_UL_BUFF_OFS	0x1c90000
#define S5XXX_PKTPROC_UL_MAX_PKT	2048
#define S5XXX_PKTPROC_UL_NUM_QUEUE	2
#define S5XXX_PKTPROC_UL_Q0_NUM_DESC	1760
#define S5XXX_PKTPROC_UL_Q1_NUM_DESC	880
#define S5XXX_PKTPROC_UL_Q0_MAX_PKT	1024	/* q0 (HIPRIO) buffer stride */
#define S5XXX_PKTPROC_UL_TXQ		1	/* NORM queue (q1) carries PS data */

/* DL sktbuf control byte (desc byte 5): ring-boundary markers. */
#define S5XXX_PKTPROC_CTRL_HEAD		0x80
#define S5XXX_PKTPROC_CTRL_RINGEND	0x08

/*
 * UL descriptor: last_desc ownership (UL info word0 bit24, CP-written) and the
 * CP DMA padding the komodo DT mandates (pktproc_ul_padding_required=1).
 */
#define S5XXX_PKTPROC_END_BIT_AP	0
#define S5XXX_PKTPROC_UL_CP_PADDING	76

/*
 * First PDP (raw-IP data) channel.  With CH_EXTENSION advertised (ap_cap bit1)
 * the CP keys PS data on the extended id EXYNOS_CH_EX_ID_PDP_0 (181); the legacy
 * id would be 1.  Keep ap_cap bit1 set or this must change.
 */
#define S5XXX_CH_PDP_FIRST		0xb5
/*
 * The CP keys PS data on a channel per PDP context, EXYNOS_CH_EX_ID_PDP_0 (181)
 * through +29 (210), one raw-IP interface each: a context's channel is what
 * picks its interface, and a modem stack selects the interface for a context by
 * name.  So the netdevs are keyed on the channel rather than on the pktproc DL
 * queue that happened to carry the packet -- any queue can deliver any channel,
 * and a second APN lands on a channel no queue index would have reached.
 */
#define S5XXX_PDP_CH_COUNT		30
#define S5XXX_PDP_CH_LAST		(S5XXX_CH_PDP_FIRST + S5XXX_PDP_CH_COUNT - 1)
#define S5XXX_IPC_AP2CP_MSG		0x800
#define S5XXX_IPC_CP2AP_MSG		0x804
#define S5XXX_IPC_AP2CP_STATUS		0x808
/*
 * The AP's monotonic clock, which the CP reads to align its own log timestamps
 * with the AP's.  Downstream publishes it immediately before each
 * AP2CP_PDA_ACTIVE transition: seconds within the hour in the upper 12 bits,
 * microseconds in the lower 20.
 */
#define S5XXX_IPC_AP2CP_KERNELTIME	0x824
#define S5XXX_KERNELTIME_SEC_SHIFT	20
#define S5XXX_IPC_CP2AP_STATUS		0x80c
/*
 * The one runtime payload of cp2ap_status (downstream shmem_tx_state_handler):
 * the CP asks the AP to stop feeding it uplink while its ingress quiesces, and
 * to resume afterwards.  Only the PKTPROC UL path is gated -- the legacy
 * FMT/RAW rings are CP-paced and stay open.
 */
#define S5XXX_CP2AP_FLOWCTL		BIT(2)
/*
 * Handover block (downstream ap2cp_handover_block_info = <0x02 0x82c>): a
 * 161-byte struct t_handover_block_info the AP stages before BL1, carrying the
 * modem's HW/RF configuration (project/revision/rf_config/rf_sub...), the two
 * IMEIs and the CP signature.  MAIN reads it to configure itself; with the
 * region left zero it reaches ONLINE but never arms its runtime IPC.  Loaded
 * from firmware (device-specific: IMEIs + signature), staged in
 * s5xxx_init_control_messages().  cbd sends it via IOCTL_HANDOVER_BLOCK_INFO.
 */
#define S5XXX_IPC_HANDOVER_OFS		0x82c
#define S5XXX_HANDOVER_SIZE		161
#define S5XXX_HANDOVER_FW		"cp_handover.bin"
/*
 * The handover block is assembled at runtime rather than staged whole, so the
 * per-unit secrets never sit in an image: the HW/RF config words (bytes 0..63)
 * come from the resolved hwcfg digest (struct s5xxx_hwcfg), the two IMEIs (bytes
 * 64..95) from the bootloader-populated /chosen/config, and the 64-byte CP
 * signature (bytes 96..159) from the cpsha file (a trailing NUL completes
 * cpsig[65]).  cp_handover.bin is the fallback if any source is unavailable.
 */
#define S5XXX_HANDOVER_IMEI_OFS		64
#define S5XXX_HANDOVER_CPSIG_OFS	96
#define S5XXX_CPSHA_FW			"persist/modem/cpsha"
/*
 * Everything the CP needs beyond modem.bin is staged under a fixed name and
 * prepared outside the kernel: the resolved HW/RF identifiers (hwcfg.bin, see
 * struct s5xxx_hwcfg), the RF calibration image picked for this unit and already
 * decompressed (rf_cfg.bin), and the replay archive packed from the live
 * modem_userdata (replay_region.bin).  Selecting, decompressing and packing
 * those is not a kernel's job -- it just loads them.
 *
 * NOTE: MAIN rejects a STALE replay archive and then self-disables a few seconds
 * after ONLINE without ever servicing the IPC rings, so whatever stages
 * replay_region.bin must repack it from the live modem_userdata, not ship a
 * build-time copy that can go stale.
 */
#define S5XXX_HWCFG_FW			"hwcfg.bin"
#define S5XXX_RF_CFG_FW			"rf_cfg.bin"
#define S5XXX_REPLAY_FW			"replay_region.bin"

/*
 * The GNSS receiver (a KEPLER core alongside the CP, driven over its own SPI
 * bus by drivers/gnss/kepler.c) executes from the SHMEM_GNSS_FW window at the
 * top of the CP shared-memory carveout -- the 4 MB above the 8 MB of IPC.
 * Nothing but the AP writes it, and the CP does not read it until the receiver
 * is started, which is why the vendor stack stages it from user space (gnssd's
 * IOCTL_LOAD_GNSS_IMAGE on /dev/umts_ipc0) once the CP is up.  Do it in-kernel
 * at the same point instead, so the receiver needs no proprietary helper.
 */
#define S5XXX_GNSS_FW			"kepler.bin"
#define S5XXX_GNSS_FW_OFFSET		0x800000
#define S5XXX_GNSS_FW_SIZE		0x400000
/*
 * ap2cp_united_status ds_det field: how many SIMs the AP tells the CP it has
 * (downstream sbi_ds_det_mask=0x3, sbi_ds_det_pos=14, from
 * zuma-cp-s5300-sit.dtsi).
 *
 * Stock publishes 1, i.e. 0x4000, which is what this driver sends.  Worth
 * spelling out because stock's own sysfs invites the opposite conclusion:
 * /sys/devices/platform/cpif/sim/ds_detect reads 2 on this phone, but that is
 * downstream's module parameter, not the word it wrote.  The published word is
 * in the same sysfs tree -- info_region prints
 * get_ctrl_msg(&mld->ap2cp_united_status), a live read of shared memory -- and
 * on stock it reads 0x00004000.
 *
 * 2 (0x8000) was tried on hardware: the CP reaches ONLINE and crashes about a
 * second later (CP2AP_PHONE_ACTIVE drops, cp2ap 0xc8), every boot, and it does
 * so without ever touching a channel this driver has not published, so it is
 * not a missing port.  It is the CP refusing a configuration stock never sends.
 *
 * Load-bearing beyond the SIM count: with ds_det=0 the CP never runs its
 * deep-sleep link handshake, so after MAIN loads it never takes a link-up ISR
 * to arm its runtime IPC and the FMT/RAW control queues are never drained.
 * Non-zero makes the CP cycle CP2AP_WAKEUP; each wake relink (s5xxx_pm_work)
 * re-arms MAIN's IPC.  Published in s5xxx_init_control_messages().
 */
#define S5XXX_IPC_DS_DET		(1u << 14)		/* 0x4000, what stock publishes */

/*
 * The other two ap2cp_united_status fields downstream publishes from
 * start_normal_boot(), both literal 1 (modem_ctrl_s5000ap.c):
 *
 *   sbi_ap_status   pos 1, mask 0xf -- the AP's own state, 1 = online
 *   sbi_pda_active  pos 5, mask 0x1 -- the AP is awake
 *
 * Masks and positions from zuma-cp-s5300-sit.dtsi.  Downstream also keeps
 * ap_status up to date across its PM transitions; this driver publishes the
 * boot value only, which is what the CP reads before it brings its IPC up.
 */
#define S5XXX_IPC_AP_STATUS_ONLINE	(1u << 1)		/* 0x2 */
#define S5XXX_IPC_PDA_ACTIVE		(1u << 5)		/* 0x20 */

/*
 * The CP's boot log: plain text the bootloader leaves in shared memory, as a
 * 4-byte little-endian length followed by the string.  It is the only log this
 * CP produces that needs nothing else to be working -- the DM channel is
 * silent, SELFLOG is refused while the CP's DM state is 0, and the vendor
 * logging HAL is not on this build at all (its AIDL stub has no service behind
 * it), so none of the usual routes exist.  Offsets are the vendor driver's
 * SHMEM_BOOTLOG_* (link_device_memory.h): base 0xc00, 0x1ff bytes, text at +4.
 */
#define S5XXX_IPC_BOOTLOG_OFFSET	0xc00
#define S5XXX_IPC_BOOTLOG_SIZE		0x1ff
#define S5XXX_IPC_BOOTLOG_TEXT		0x4

#define S5XXX_IPC_SRINFO_OFFSET		0x400000
#define S5XXX_IPC_SRINFO_SIZE		0x300000
#define S5XXX_IPC_MAGIC_VALUE		0xaa	/* SIT protocol magic */

/* Interrupt-word encoding (downstream link_device_memory.h). */
#define S5XXX_INT_VALID			BIT(7)
#define S5XXX_CMD_VALID			BIT(6)
#define S5XXX_CMD_MASK			GENMASK(5, 0)
#define S5XXX_CMD(x)			(S5XXX_INT_VALID | S5XXX_CMD_VALID | (x))
#define S5XXX_CMD_INIT_START		0x1
#define S5XXX_CMD_INIT_END		0x2
#define S5XXX_CMD_CRASH_RESET		0x7
#define S5XXX_CMD_PHONE_START		0x8
#define S5XXX_CMD_CRASH_EXIT		0x9
#define S5XXX_CMD_PIF_INIT_DONE		0xd

/*
 * Runtime data-notification masks in ap2cp/cp2ap_msg (downstream
 * link_device_memory.h): once ONLINE the CP raises these (with INT_VALID, no
 * CMD_VALID) to say a ring has data, and the AP ORs them when it sends a frame.
 */
#define S5XXX_INT_SEND_FMT		BIT(1)	/* MASK_SEND_FMT: FMT ring */
#define S5XXX_INT_SEND_RAW		BIT(0)	/* MASK_SEND_RAW: NORM_RAW ring */
#define S5XXX_INT_REQ_ACK_FMT		0x0020	/* CP wants the AP to ack an FMT rx */
#define S5XXX_INT_RES_ACK_FMT		0x0008	/* AP's ack that it drained an FMT rx */
#define S5XXX_INT_REQ_ACK_RAW		0x0010	/* CP wants the AP to ack a RAW rx */
#define S5XXX_INT_RES_ACK_RAW		0x0004	/* AP's ack that it drained a RAW rx */

/*
 * Exynos link-header channel IDs (downstream exynos-cpif.h).  Runtime control
 * channels are multiplexed over the shared rings and demuxed by the ch_id byte
 * in the 12-byte header: FMT (245) = umts_ipc0 RIL control on the FMT ring;
 * AT (21, EXYNOS_CH_ID_BT_DUN) = umts_router AT commands on the NORM_RAW ring.
 */
#define S5XXX_CH_FMT			245
/*
 * The CP runs two logical SIT control channels over that ring, umts_ipc0 (245)
 * and umts_ipc1 (246), and a RIL opens both: the second carries the requests
 * the first is busy blocking on, so a stack that only finds wwan0sit0 stalls
 * partway through modem init.  They are consecutive from S5XXX_CH_FMT, so the
 * ports come up in channel order as wwan0sit0 and wwan0sit1.
 */
#define S5XXX_SIT_PORTS			2
#define S5XXX_CH_AT			21
/*
 * RFS file channel (EXYNOS_CH_ID_RFS_0, umts_rfs0) on the NORM_RAW ring: once
 * ONLINE the modem pulls its carrier config and persists NV over it, and rejects
 * SETUP_DATA_CALL ("no carrier config") until an AP-side RFS server answers.
 */
#define S5XXX_CH_RFS			0x29
#define S5XXX_RFS_MAX			SZ_4K

/*
 * In-kernel RFS server: after attach the CP OPENs + READs its carrier config
 * (path-whitelisted to carrierconfig/) and its NV files over the RFS channel,
 * chunk by chunk with an ack ping-pong.  We answer them from firmware (the
 * carrierconfig tree + the efs NV) rather than forwarding to a userspace daemon.
 * Framing (RE'd from downstream rfsd): u16 cmd, u16 token, u32 payload_len, then
 * the payload.  Every request MUST be answered or the CP stalls its IPC.
 */
#define S5XXX_CC_DIR			"carrierconfig"

/* Doorbell values: bit 16 triggers, low bits select the mailbox index. */
#define S5XXX_DB_TRIGGER		BIT(16)
#define S5XXX_DB_MSG			(S5XXX_DB_TRIGGER | 0x0)	/* int_ap2cp_msg */
#define S5XXX_DB_LINK_ACK		(S5XXX_DB_TRIGGER | 0xe)	/* pcie_link_ack */

/* PBL lands at IPC base + this offset (round_up(raw buffer offset, 64K)). */
#define S5XXX_BOOT_IMG_OFFSET		0x10000

/* boot_stage / CP2AP_WAKEUP polling, downstream check_cp_status(). */
#define S5XXX_POLL_INTERVAL_MS		20
#define S5XXX_POLL_COUNT		200
#define S5XXX_POLL_INTERVAL_US		(S5XXX_POLL_INTERVAL_MS * 1000)
#define S5XXX_POLL_TIMEOUT_US		(S5XXX_POLL_COUNT * S5XXX_POLL_INTERVAL_US)

/* PHONE_START handshake timeout, downstream MIF_INIT_TIMEOUT. */
#define S5XXX_INIT_TIMEOUT		(15 * HZ)

/*
 * How long to wait, after the control ports are published, for user space to
 * open one before releasing the CP anyway.
 *
 * INIT_END is what takes the CP ONLINE, and the first thing it does there is
 * ask the AP for things only user space can answer: its carrier configuration
 * over the RFS channel, and the GEMS requests on oem_ipc3 whose queue overflows
 * into an assert if they go unanswered.  Those requests used to arrive before
 * the ports they need existed -- s5xxx_online() publishes them after the
 * handshake completes -- so they were asked into a void every boot.  A CP that
 * never got its carrier configuration keeps no URSP rules, which costs it every
 * PDN but the one it attached with.
 *
 * Short on purpose: the CP has its own patience for INIT_END, and expiring here
 * is not a failure.  It releases the CP exactly as before, which is a modem
 * that works with no daemon installed at all -- the AT port included.
 */
#define S5XXX_LISTENER_TIMEOUT		(2 * HZ)

/*
 * Shared-memory IPC arming + the NORM_RAW boot-download ring (vendor
 * init_legacy_link / xmit_to_legacy_link).  The CP polls the SIT boot magic
 * at IPC+0 to recognise the region and MEM_ACCESS gates AP visibility.  On a
 * cold CP (DRAM wiped by the rail-cycle) the bootloader has no resident MAIN,
 * so after the boot bounce the AP streams the remaining firmware sections into
 * this ring; the CP polls txq.head and drains autonomously -- no doorbell.
 * Offsets are the komodo DT legacy_raw_* values (fdt.dts cpif node).
 */
#define S5XXX_IPC_MEM_ACCESS		0x04
#define S5XXX_SHM_BOOT_MAGIC		0xbdbd		/* SIT boot magic at IPC+0 */
#define S5XXX_RAW_TXQ_HEAD		0x18		/* AP advances */
#define S5XXX_RAW_TXQ_TAIL		0x1c		/* CP advances (drain) */
#define S5XXX_RAW_RXQ_HEAD		0x20		/* CP advances (ack) */
#define S5XXX_RAW_RXQ_TAIL		0x24		/* AP advances */
#define S5XXX_RAW_TXQ_BUFF		0x3000
#define S5XXX_RAW_TXQ_SIZE		0x1fd000
#define S5XXX_RAW_RXQ_BUFF		0x200000
#define S5XXX_RAW_RXQ_SIZE		0x200000
/*
 * Legacy FMT queue (DT legacy_fmt_*): the runtime SIT control channel
 * (umts_ipc0, ch 0xF5).  head/tail block at IPC+0x08 (TXQ head/tail then RXQ
 * head/tail); the FMT buffers start at IPC+0x1000 (legacy_fmt_buffer_offset) --
 * TX buffer at 0x1000, RX buffer at 0x1000+txq_size=0x2000, both 4K.  The CP
 * gates its secondary channels (umts_router AT on the RAW ring) on this control
 * plane being alive and its REQ_ACK_FMT round-trips answered.
 */
#define S5XXX_FMT_TXQ_HEAD		0x08		/* AP advances */
#define S5XXX_FMT_TXQ_TAIL		0x0c		/* CP advances (drain) */
#define S5XXX_FMT_RXQ_HEAD		0x10		/* CP advances */
#define S5XXX_FMT_RXQ_TAIL		0x14		/* AP advances */
#define S5XXX_FMT_TXQ_BUFF		0x1000
#define S5XXX_FMT_TXQ_SIZE		0x1000
#define S5XXX_FMT_RXQ_BUFF		0x2000
#define S5XXX_FMT_RXQ_SIZE		0x1000

/* Exynos SIT link header (12B) + Samsung std_dl download header (12B). */
#define S5XXX_SIT_HDR			12
#define S5XXX_SIT_SYNC			0xabcd
#define S5XXX_SIT_CFG_SINGLE		0xc000		/* EXYNOS_SINGLE_MASK<<8 */
/*
 * The link header's cfg field also describes one app message split across
 * frames: START on the first, LAST on the final one, a six-bit id shared by
 * all of them so the far side can tell concurrent messages apart, and in the
 * low byte a count of the fragments still to come.  A frame carrying both
 * START and LAST is the SINGLE case above.
 *
 * The CP frames this way when it has more to say than one frame's 2036-byte
 * payload holds, so the receive path has to reassemble.  Without that, a
 * userspace daemon is handed each fragment as though it were a whole message.
 *
 * How much goes in one frame is a property of the channel, not of the ring.
 *
 * On the SIT control channels the transmit direction deliberately does NOT
 * split what would fit: that CP is validated against one oversized single
 * frame, and reframing those as spec-shaped multi-frames breaks the boot uecap
 * exchange and with it LTE attach, a result the sibling s5300 driver records
 * from hardware.  Only a message too large for the ring falls back to
 * fragments, where the alternative is refusing it outright.
 *
 * On the oem channels the opposite holds, and stock is the proof.  Captured
 * from komodo's own Android answering a byte-identical carrier-config read
 * (ap_plmn_mapping.binarypb, 2975 bytes, block_size 4000): it replies with
 * frames of 2036 and 957 bytes -- one logical message across two link frames,
 * the first declaring 2970 bytes of data while carrying 2036 -- and the CP
 * asks once.  Answering the same request as one 4033-byte frame instead makes
 * the CP re-read the same files without end: 61 requests for that one file in
 * 54 seconds, 26x stock's volume through a 4 KiB ring, which is what starves
 * the control channels and hangs the CP.  So the oem channels fragment at one
 * frame, exactly as stock does.  Writers competing for a ring barely
 * larger than one of their messages are kept in order by the admission queue
 * in s5xxx_fmt_tx_frame() instead, which costs a writer a wait rather than
 * changing the shape of what the CP receives.
 */
#define S5XXX_SIT_CFG_MULTI_START	BIT(15)
#define S5XXX_SIT_CFG_MULTI_LAST	BIT(14)
#define S5XXX_SIT_CFG_MULTI_ID_MASK	GENMASK(13, 8)
#define S5XXX_SIT_CFG_MULTI_ID_SHIFT	8
#define S5XXX_SIT_CFG_MULTI_ID_MAX	(S5XXX_SIT_CFG_MULTI_ID_MASK >> \
					 S5XXX_SIT_CFG_MULTI_ID_SHIFT)
#define S5XXX_SIT_CFG_MULTI_LEFT	GENMASK(7, 0)

/* Payload of one fragment, and the most fragments the countdown can describe. */
#define S5XXX_FMT_FRAME_PAYLOAD		(SZ_2K - S5XXX_SIT_HDR)
#define S5XXX_FMT_FRAGS_MAX		256
#define S5XXX_FMT_MSG_MAX		(S5XXX_FMT_FRAGS_MAX * \
					 S5XXX_FMT_FRAME_PAYLOAD)
/*
 * Ceiling on a reassembled message.  The buffer for one is allocated in the
 * hard IRQ handler out of the atomic pool, so the 509 KiB the countdown allows
 * is not something to take on trust; bound it to an order-3 allocation, which
 * is still far above the few KiB the CP's own messages run to.  A START
 * claiming more than this is dropped with a log, which is the signal to raise
 * it rather than something to debug blind.
 */
#define S5XXX_FMT_RX_MSG_MAX		SZ_32K

/*
 * How long a writer waits for the CP to drain the ring, and how often it looks.
 * The CP advances the FMT tail without an MSI, so a sleep that only wakes on
 * the interrupt can miss the drain entirely and fail a write that would have
 * gone through; poll, and re-ring SEND_FMT each time so a lost notification
 * cannot strand the frame already sitting in the ring.
 */
#define S5XXX_FMT_TX_POLL_MS		20
#define S5XXX_FMT_TX_TIMEOUT_MS		2000

/*
 * OEM/GEMS channel (downstream io-device oem_ipc, an IPC_FMT multi-channel iod
 * based at EXYNOS_CH_ID_OEM_0 = 0x81, so oem_ipc1 = 0x82) transported on the
 * legacy FMT ring post-ONLINE -- same frame shape as the SIT control channel,
 * only the channel byte differs.  The CP streams UE-capability-config file
 * requests here; left unanswered its internal LTE-RRC message queue overflows
 * and the modem asserts (PAL_QUEUE_FULL).  A userspace daemon answers it over
 * the WWAN_PORT_OEM char port.  Payloads are capped so header+payload+pad still
 * fit one ring slot with the circ one-slot gap; both FMT writers share the cap.
 */
#define S5XXX_CH_OEM			0x82	/* EXYNOS_CH_ID_OEM_0 + 1 (oem_ipc1) */

/*
 * The CP's two other OEM channels, same transport and frame shape, different
 * owners downstream: oem_ipc0 (0x81) is the vendor.google.radioext HAL's
 * RF-coexistence indications, oem_ipc3 (0x84) is shared_modem_platform's GEMS
 * "GIPC" services (the CP's own temperature sensors and modem statistics).
 * 0x84 carries requests -- downstream acks each one, and here two of them at
 * ONLINE+2.66s go unanswered and the CP asserts 1.28s later, every boot.
 */
#define S5XXX_CH_OEM0			0x81
#define S5XXX_CH_OEM3			0x84

/*
 * The rest of the CP's char channels, from downstream's iodevs list
 * (zuma-cp-s5300-sit.dtsi).  Nothing in this driver drives them; they are
 * published so a daemon can, and so a frame on one is delivered rather than
 * dropped.  The CP uses 0x83 on stock -- the modem_ml_svc_sit service
 * registering mmWave beam-prediction models -- and that frame had nowhere to go
 * here.
 *
 * iod,format picks the ring: IPC_FMT ones join the OEM table below, IPC_RAW
 * ones the raw table.  oem_ipc is declared ch 129 with ch_count 8, so the whole
 * 0x81..0x88 range is one multi-channel iod.
 */
#define S5XXX_CH_OEM_LAST		0x88	/* oem_ipc7, EXYNOS_CH_ID_OEM_7 */
#define S5XXX_CH_RCS0			0x5b	/* 91, umts_rcs0,     IPC_FMT */
#define S5XXX_CH_WFS0			0x5d	/* 93, umts_wfc0,     IPC_FMT */
#define S5XXX_CH_CPLOG			0x51	/* 81, umts_dm0,      IPC_RAW */
#define S5XXX_CH_LOOPBACK		0x52	/* 82, umts_loopback, IPC_RAW */
#define S5XXX_CH_RCS1			0x5c	/* 92, umts_rcs1,     IPC_RAW */
#define S5XXX_CH_WFS1			0x5e	/* 94, umts_wfc1,     IPC_RAW */
#define S5XXX_CH_OEM_TEST		0x89	/* 137, oem_test,     IPC_RAW */

/* FMT-ring char ports: oem_ipc0..7, then rcs0 and wfc0. */
#define S5XXX_OEM_PORTS			10
/* NORM_RAW-ring char ports: dm0, loopback, rcs1, wfc1, oem_test. */
#define S5XXX_RAW_PORTS			5

/*
 * The GNSS receiver is booted by the CP, not by us: once its firmware is in
 * the shared window (see S5XXX_GNSS_FW), the CP starts it in response to this
 * RAW channel -- the vendor's gnss_boot io_device.  Plain passthrough, so the
 * channel is exposed as a port and the boot conversation is left to user space.
 */
/*
 * Consecutive failed relinks before the CP is declared dead.  Ten is what
 * downstream allows before forcing a CP crash, and each relink already makes
 * its own training attempts.  Reaching it stops further relinks until something
 * resets the CP, which is what clears the count -- unlike downstream, nothing
 * here clears sm->online on a crash, so the count is what has to hold the
 * storm off.
 */
#define S5XXX_RELINK_FAIL_LIMIT		10

#define S5XXX_CH_GNSS_BOOT		0xf0
/*
 * The receiver's second channel.  Downstream calls it gnss_dump and it does
 * carry the receiver's account of itself -- OSP-encoded diagnostics with
 * embedded text: calibration tables, state transitions, the configuration it
 * believes it was given, about 1.6 MB of it across a stock boot.  But it is not
 * only a log: the aiding goes up it too, as encrypted SGEE blobs, so it is
 * bidirectional and belongs to the receiver's normal operation rather than to
 * debugging.  Frames are BETP, same as the boot channel.
 *
 * Exposed as a second WWAN_PORT_GNSS port, so it names as gnss1 beside the
 * boot channel's gnss0, rather than as a port type of its own: the type already
 * means "a CP link channel to the GNSS receiver", which is what both are.
 */
#define S5XXX_CH_GNSS_DUMP		0xef
#define S5XXX_GNSS_DUMP_MAX		SZ_4K
#define S5XXX_FMT_MAX			(S5XXX_FMT_TXQ_SIZE - S5XXX_SIT_HDR - 8)
#define S5XXX_SIT_CH_BOOT		0xf1		/* EXYNOS_CH_ID_BOOT */
#define S5XXX_DL_HDR			12
#define S5XXX_DL_CHUNK			0xc000		/* 49152-byte payload cap */
/*
 * std_dl control words: per-section start/end carry a tag; the standalone
 * finalise word (cbd emits 0xa400, CP acks 0xc400) tells the CP the image is
 * complete and to boot MAIN.
 */
#define S5XXX_DL_SEC_START(tag)		(0xa100 | ((tag) << 4))
#define S5XXX_DL_SEC_END(tag)		(0xa10d | ((tag) << 4))
#define S5XXX_DL_SEC_VERIFY(tag)	(0xa301 | ((tag) << 4))	/* CRC-verify */
#define S5XXX_DL_FINISH			0xa400


struct s5xxx_modem;

/*
 * One SIT control port.  Same shape as the OEM channels below and for the same
 * reason -- the port ops need to know which channel they are speaking on, and
 * the link-header sequence is counted per channel, not per ring.
 */
/*
 * One fragmented CP->AP message under construction, kept per six-bit fragment
 * id so two messages interleaved on a channel cannot run into each other.
 *
 * Fragments are copied straight into the skb they will be delivered in: the
 * WWAN core's read() copies skb->len bytes from skb->data, so a frag_list
 * would hand user space the first fragment and silently lose the rest.  Its
 * size comes from the countdown in the first fragment's cfg, which is a hint
 * from the CP and is treated as one -- a message that outgrows it is dropped.
 */
struct s5xxx_fmt_asm {
	struct sk_buff	*skb;	/* NULL when nothing is assembling for this id */
	bool		drop;	/* discarding until this id's final fragment */
};

/* Per-channel reassembly state, allocated only for the channels on the FMT ring. */
struct s5xxx_fmt_rx {
	struct s5xxx_fmt_asm	slot[S5XXX_SIT_CFG_MULTI_ID_MAX + 1];
};

struct s5xxx_sit_ch {
	struct s5xxx_modem	*sm;
	struct wwan_port	*port;
	u8			ch;
	u8			ch_seq;		/* per-channel link-header seq */
	u8			tx_frag_id;	/* id for the next split message */
	struct mutex		tx_msg_lock;	/* one message's fragments stay together */
	struct s5xxx_fmt_rx	*rx;
};

/* One OEM char port: the port ops need the channel, not just the modem. */
struct s5xxx_oem_ch {
	struct s5xxx_modem	*sm;
	struct wwan_port	*port;
	u8			ch;
	u8			ch_seq;		/* per-channel link-header seq */
	u8			tx_frag_id;	/* id for the next split message */
	struct mutex		tx_msg_lock;	/* one message's fragments stay together */
	struct s5xxx_fmt_rx	*rx;		/* NULL on the NORM_RAW channels */
	const char		*name;		/* downstream's node name, for logs */
};

struct s5xxx_modem {
	const struct s5xxx_variant *var;
	struct device		*dev;
	struct device		*rc_dev;
	/*
	 * Link and baseband resets the root complex offers.  The CP's
	 * bootloader drops the link part way through its boot and waits for
	 * the AP to bring it back, so the park and the retrain are separate
	 * halves of one reset with a CP2AP_WAKEUP wait in between.
	 */
	struct reset_control	*link_rst;
	struct reset_control	*cp_cold_rst;
	struct reset_control	*cp_dump_rst;
	struct pci_dev		*pdev;
	struct gpio_desc	*cp2ap_wakeup;
	struct gpio_desc	*cp_active;	/* CP2AP_PHONE_ACTIVE (crash detect) */
	struct gpio_desc	*cp_partial_rst; /* AP2CP_PARTIAL_RST_N (drive high) */

	phys_addr_t		ipc_phys;
	resource_size_t		ipc_size;
	void __iomem		*ipc;
	phys_addr_t		msi_phys;
	void __iomem		*msi;
	phys_addr_t		pktproc_phys;
	resource_size_t		pktproc_size;
	void __iomem		*pktproc;

	/*
	 * The root port.  Its memory window is what forwards the AOC's and the
	 * AP's accesses down to the CP, and a relink's controller reset drops
	 * it, so its config is saved once and restored after every bounce.
	 */
	struct pci_dev		*bridge;
	/*
	 * Known-good config of the endpoint and its root port, taken at boot
	 * while the link is up.  Every relink restores from these, not from
	 * pdev->saved_config_space: system suspend saves over that while the
	 * link is parked, which reads back all-ones from the endpoint and
	 * reset values from the root port, and pci_restore_state() empties it
	 * after one use anyway.
	 */
	struct pci_saved_state	*pdev_cfg;
	struct pci_saved_state	*bridge_cfg;
	void __iomem		*doorbell;

	const struct firmware	*pbl;
	size_t			boot_off;	/* BOOT section offset within pbl */
	size_t			boot_size;	/* BOOT section length */
	u16			frame_seq;	/* SIT frame counter (download) */
	u8			ch_seq;		/* SIT per-channel counter */
	u32			irq_count;	/* MSI interrupts seen (debug) */
	u32			last_cp2ap;	/* last CP2AP_MSG value (debug) */
	struct work_struct	boot_work;
	struct completion	init_done;
	/* Raised when user space opens a control port; see s5xxx_release_cp(). */
	struct completion	cp_release;
	spinlock_t		lock;	/* orders ap2cp_msg word + doorbell */
	bool			online;
	bool			ever_online;	/* reached ONLINE at least once */

	/*
	 * CP-driven runtime PCIe power management (post-ONLINE): the CP parks its
	 * link when idle and drives CP2AP_WAKEUP to ask for it back.  The relink
	 * sleeps, so it runs on an ordered workqueue off the wakeup IRQ.
	 */
	int			cp2ap_irq;
	int			cp_active_irq;	/* -1 when unavailable */
	struct workqueue_struct	*pm_wq;
	struct work_struct	pm_work;
	struct mutex		pcie_onoff_lock; /* serialises relink up/down */
	bool			pm_armed;	/* cp2ap_irq enabled (boot-seq guard) */
	bool			link_up;	/* RC link powered on (sm->lock) */
	bool			resume_recheck;	/* reconcile an RC-forced park (sm->lock) */
	unsigned int		relink_failures; /* consecutive failed relinks (pm_work only) */
	bool			db_reserved;	/* doorbell deferred to wake (sm->lock) */
	bool			cp_wants_up;	/* CP2AP_WAKEUP level latched at edge */
	bool			main_armed;	/* MAIN took a link-up ISR (services rings) */

	/* Runtime control channel: umts_router AT commands over the RAW ring. */
	struct wwan_port	*at_port;
	spinlock_t		tx_lock;	/* serialises RAW txq producers */
	u8			at_ch_seq;	/* per-channel header sequence */

	/*
	 * SIT control plane on the FMT ring (umts_ipc0/1, ch 245/246).  The CP
	 * gates its secondary channels on this being serviced + acked; exposed as
	 * ports so a userspace RIL can drive the modem init handshake.
	 */
	struct s5xxx_sit_ch	sit[S5XXX_SIT_PORTS];
	u16			fmt_frame_seq;	/* FMT SIT frame counter */

	/*
	 * The three OEM/GEMS channels (0x81/0x82/0x84) on the FMT ring, one
	 * WWAN_PORT_OEM char port each.  All post-ONLINE FMT writers (SIT + oem)
	 * share tx_lock and fmt_frame_seq via s5xxx_fmt_ring_tx(); fmt_tx_wq wakes
	 * a blocked oem writer when the CP drains the txq and frees ring space.
	 */
	struct s5xxx_oem_ch	oem[S5XXX_OEM_PORTS];
	struct s5xxx_oem_ch	raw[S5XXX_RAW_PORTS];

	/*
	 * Admission queue for the FMT ring, in arrival order.  The ring is
	 * 4 KiB and the CP's own replies on the oem channels run to nearly all
	 * of it, so a large frame only fits an empty ring -- and while it waits
	 * for one, every small SIT frame that fits the gap keeps the ring from
	 * ever emptying.  That livelock is what killed the CP: the GEMS reply
	 * timed out unsent and the CP asserted PAL_QUEUE_FULL.  So a writer
	 * that cannot fit queues here, and a newcomer that finds the queue
	 * occupied must queue behind it rather than take the gap.
	 *
	 * Each channel holds at most one place in it (@tx_msg_lock, taken for
	 * the whole of s5xxx_fmt_tx_msg()), so the queue is never longer than
	 * the number of FMT channels and no writer can push the CP's own reply
	 * back by more than one frame per other channel.  Without that cap a
	 * chatty service could keep the queue deep enough to time the reply out
	 * and assert the CP from user space, which is the same failure the
	 * queue exists to prevent.
	 */
	struct list_head	fmt_tx_queue;
	spinlock_t		fmt_tx_queue_lock;	/* guards fmt_tx_queue */
	struct dentry		*dbgfs;		/* dump-boot trigger */

	/*
	 * Capture of every app message crossing either ring, in the same
	 * container the downstream driver's dump uses so one parser reads both:
	 *
	 *   [u64 ts_ns][u16 len][u16 tag][len bytes of the message]
	 *
	 * @tag is (channel << 8) | direction, 0 for AP->CP and 1 for CP->AP.
	 * What is stored is the message itself: the 12-byte EXYNOS link header is
	 * where the channel and direction come from, so keeping it would be
	 * recording the same thing twice.
	 *
	 * The buffer is a ring of whole records: when the write cursor reaches
	 * the end it starts a new lap at offset 0 and drops the oldest records
	 * to make room, so what is kept is always the most recent traffic.
	 * Filling up and stopping instead -- which this did at first -- loses
	 * exactly the window anyone captures for, the one before the event.
	 *
	 * A record is never split across the wrap, so every reservation stays
	 * linear and a message can be copied straight out of a ring into it.
	 * @limit is where the previous lap stopped, i.e. where the unused slack
	 * at the end of the buffer begins; the dump is served oldest record
	 * first, so what user space reads is still the plain append-only stream
	 * the downstream dump is, whether a wrap has happened or not.
	 */
	struct s5xxx_capture {
		u8		*buf;
		size_t		size;
		size_t		head;		/* where the next record goes */
		size_t		tail;		/* oldest record kept */
		size_t		limit;		/* end of the previous lap */
		bool		wrapped;	/* head is on a lap below tail */
		u64		dropped;	/* records not recorded at all */
		u64		evicted;	/* records overwritten by a lap */
		unsigned int	readers;	/* dumps open; freezes the ring */
		bool		on;
		bool		frozen;		/* held at a CP crash */
		bool		gnss;		/* include the GNSS diagnostic stream */
		spinlock_t	lock;		/* also taken from the hard IRQ */
	} cap;
	wait_queue_head_t	fmt_tx_wq;
	unsigned long		fmt_busy_until;	/* inhibit park during an FMT transfer (jiffies) */

	/* RFS file channel (umts_rfs0, ch 0x29) on the NORM_RAW ring. */
	struct wwan_port	*rfs_port;
	/*
	 * Set while user space has the RFS port open. The in-kernel server is
	 * a fallback for when it does not: see the S5XXX_CH_RFS arm of the rx
	 * path.
	 */
	u8			rfs_ch_seq;	/* RFS per-channel sequence */

	/*
	 * GNSS receiver boot channel (gnss_boot, ch 0xf0) on the NORM_RAW ring.
	 * Exposed raw as a WWAN char port so the codeload sequence can be driven
	 * and observed from user space; once proven it moves back into the kernel.
	 */
	struct wwan_port	*gnss_port;
	u8			gnss_ch_seq;	/* GNSS per-channel sequence */
	struct wwan_port	*gnss_dump_port;
	u8			gnss_dump_ch_seq;
	/*
	 * The in-kernel codeload (s5xxx_gnss_codeload) runs before gnss_port
	 * exists and collects the CP's ch-0xf0 replies here; once the port is up
	 * the channel belongs to user space.
	 */
	struct completion	gnss_rsp;
	/* A codeload is running: boot-channel replies are its, not user space's */
	bool			gnss_codeload_active;
	struct mutex		gnss_codeload_lock;
	u8			gnss_rsp_buf[8];
	u8			gnss_rsp_len;

	/*
	 * PKTPROC data path: the raw-IP data netdevs (rmnet0..).  DL queue q is
	 * drained from the MSI handler and delivered to the netdev owning the lcid
	 * the CP tagged the descriptor with -- the queue is transport, not
	 * identity.  dl_fore is the AP's re-arm (buffers-available) pointer and
	 * dl_done its private consumer cursor, both per DL queue.  The UL NORM ring
	 * is fed by ndo_start_xmit on any interface, tagged with that interface's
	 * own channel; ul_done is the producer index, touched only under tx_lock.
	 */
	struct net_device	*ndev[S5XXX_PDP_CH_COUNT];
	bool			pdp_up;		/* netdevs registered (release/acquire) */
	u32			dl_fore[S5XXX_PKTPROC_DL_NUM_QUEUE];
	u32			dl_done[S5XXX_PKTPROC_DL_NUM_QUEUE];
	u32			ul_done;
	u16			ul_cp_quota;
	u8			ul_end_bit_owner;
	bool			ul_active;
	bool			tx_suspended;	/* CP TX flow control (cp2ap_status) */
	int			nvec;		/* MSI vectors actually allocated */
};

/*
 * Firmware lives under google/<variant>/, so paths are built per instance
 * rather than being compile-time constants.  Callers pass the name relative to
 * that directory (the S5XXX_*_FW defines above) and a scratch buffer, which
 * keeps the request_firmware() call sites readable.
 */
#define S5XXX_FW_PATH_MAX	96

static const char *s5xxx_fw_path(struct s5xxx_modem *sm, char *buf,
				 size_t len, const char *rel)
{
	scnprintf(buf, len, "google/%s/%s", sm->var->fw_dir, rel);
	return buf;
}




static void s5xxx_restore_ep_cfg(struct s5xxx_modem *sm)
{
	if (sm->pdev_cfg)
		pci_load_saved_state(sm->pdev, sm->pdev_cfg);
	pci_restore_state(sm->pdev);
}

static void s5xxx_restore_bridge_cfg(struct s5xxx_modem *sm)
{
	if (sm->bridge_cfg)
		pci_load_saved_state(sm->bridge, sm->bridge_cfg);
	pci_restore_state(sm->bridge);
}

/* Snapshot the known-good config; see struct s5xxx_modem::pdev_cfg. */
static void s5xxx_store_cfg(struct s5xxx_modem *sm)
{
	pci_save_state(sm->pdev);
	kfree(sm->pdev_cfg);
	sm->pdev_cfg = pci_store_saved_state(sm->pdev);
	pci_save_state(sm->bridge);
	kfree(sm->bridge_cfg);
	sm->bridge_cfg = pci_store_saved_state(sm->bridge);
}

/*
 * Ring the doorbell with the downstream retry shape: right after a (re)train
 * the EP's memory decode may not be settled yet, so an all-ones read-back
 * gets the command register and doorbell BAR repaired and the write retried
 * (downstream s51xx_pcie_send_doorbell_int() retries at 1 ms up to 100x;
 * keep it short here because the IPC path rings from hard-IRQ context).
 * Returns true if the write took.  If config space itself reads 0xffff the link
 * is *physically* down (the CP parked it): reprogramming BARs cannot revive that
 * and hammering it can wedge the CP, so bail and let the caller escalate to a
 * relink.
 */
static bool s5xxx_send_doorbell(struct s5xxx_modem *sm, u32 val)
{
	int try;
	u16 cmd;

	for (try = 0; try < 10; try++) {
		writel(val, sm->doorbell);
		if (readl(sm->doorbell) != 0xffffffff)
			return true;

		pci_read_config_word(sm->pdev, PCI_COMMAND, &cmd);
		if (cmd == 0xffff) {
			dev_dbg(sm->dev, "doorbell %#x: link down, need relink\n",
				val);
			return false;
		}
		if ((cmd & (PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)) !=
		    (PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER))
			pci_write_config_word(sm->pdev, PCI_COMMAND, cmd |
					      PCI_COMMAND_MEMORY |
					      PCI_COMMAND_MASTER);
		s5xxx_restore_ep_cfg(sm);
		s5xxx_restore_bridge_cfg(sm);
		udelay(100);
	}

	dev_err(sm->dev, "doorbell %#x kept reading back all-ones\n", val);
	return false;
}

/*
 * The ROM derives its boot-status DMA target from the MSI message address
 * registers; downstream re-drives them whenever they read back zero
 * (print_msi_register(): "MSI Message Reg == 0x0 - set MSI again!!!").
 */
static void s5xxx_verify_msi_target(struct s5xxx_modem *sm)
{
	u32 lo = 0;
	int try;

	for (try = 0; try < 5; try++) {
		pci_read_config_dword(sm->pdev,
				      sm->pdev->msi_cap + PCI_MSI_ADDRESS_LO,
				      &lo);
		if (lo == lower_32_bits(sm->msi_phys))
			return;
		dev_warn(sm->dev, "MSI address reads %#x, re-driving\n", lo);
		pci_restore_msi_state(sm->pdev);
	}

	/*
	 * Say which of the two it is, because they read identically here and
	 * point opposite ways.  Outside D0, or with MSI disabled, the core never
	 * issued the write at all -- __pci_write_msi_msg() skips the hardware
	 * for any non-D0 state -- so the endpoint is innocent and the fault is
	 * on this side.  In D0 with MSI enabled the write was issued and
	 * dropped, which is the half-alive ROM a warm reset of a running CP
	 * leaves behind.
	 */
	dev_err(sm->dev, "MSI address won't hold %pap (endpoint %s, msi %s)\n",
		&sm->msi_phys, pci_power_name(sm->pdev->current_state),
		sm->pdev->msi_enabled ? "enabled" : "disabled");
}

/*
 * Downstream pcie_send_ap2cp_irq(): stage the interrupt word, then ring the
 * doorbell -- but only while the link is up.  The word lives in AP DRAM the CP
 * DMAs, so it is always safe to stage; when the CP has parked the link (link_up
 * false, post-ONLINE runtime PM) defer the doorbell and nudge AP2CP_WAKEUP.  The
 * CP answers on CP2AP_WAKEUP, s5xxx_pm_work() relinks and flushes the reserved
 * doorbell.  During boot link_up stays true, so the INIT/PHONE handshake rings
 * immediately as before.
 */
static void s5xxx_send_ipc_irq(struct s5xxx_modem *sm, u32 val)
{
	bool wake = false;
	unsigned long flags;

	spin_lock_irqsave(&sm->lock, flags);
	writel(val, sm->ipc + S5XXX_IPC_AP2CP_MSG);
	if (sm->link_up && s5xxx_send_doorbell(sm, S5XXX_DB_MSG)) {
		sm->db_reserved = false;
	} else {
		/*
		 * The CP has parked (link_up already false) or the link is
		 * physically down despite link_up (doorbell read back all-ones,
		 * e.g. the CP dropped the link mid-transfer without the GPIO park
		 * handshake).  Either way clear link_up so s5xxx_pm_work() relinks,
		 * keep the doorbell reserved, and nudge AP2CP_WAKEUP so the CP
		 * answers on CP2AP_WAKEUP; the relink then flushes it.
		 */
		sm->link_up = false;
		sm->db_reserved = true;
		wake = true;
	}
	spin_unlock_irqrestore(&sm->lock, flags);

	if (wake) {
		dev_info(sm->dev,
			 "ctrl tx while parked: staged msg %#x, nudging AP2CP_WAKEUP (cp_active %d)\n",
			 val, sm->cp_active ?
			 gpiod_get_value(sm->cp_active) : -1);
		/*
		 * AP-initiated wake, mirroring downstream pcie_send_ap2cp_irq() ->
		 * s5100_try_gpio_cp_wakeup(): drive AP2CP_WAKEUP high and RETURN.  Do
		 * NOT relink here -- the parked CP has to bring its own PHY back up
		 * first, which it signals by raising CP2AP_WAKEUP.  Retraining before
		 * that ack parks the LTSSM in Polling (0x3).  The CP2AP_WAKEUP rising
		 * edge drives s5xxx_pm_work(), which relinks and flushes the reserved
		 * doorbell -- exactly the CP-initiated wake path.
		 */
		zumapro_pcie_modem_wake(sm->rc_dev);
	}
}

/*
 * Restore the endpoint config the boot bounce established (D0, forced doorbell
 * BAR0, open root-port memory window, MSI target) after a runtime relink -- the
 * same restore s5xxx_boot_work() runs after the boot-phase bounce, since
 * modem_link_up()'s host_init re-runs dw_pcie_setup_rc and resets the RC MSI
 * address.  MAIN rebuilds its own inbound doorbell decode on its link-up ISR;
 * this repairs the AP-side outbound routing the PERST cycle reset.
 */
static void s5xxx_relink_restore(struct s5xxx_modem *sm)
{
	pci_set_power_state(sm->pdev, PCI_D0);
	s5xxx_restore_ep_cfg(sm);
	pci_set_master(sm->pdev);
	zumapro_pcie_set_msi_target(sm->rc_dev, sm->msi_phys);
	s5xxx_restore_bridge_cfg(sm);
	s5xxx_verify_msi_target(sm);
}

#define S5XXX_PARK_SETTLE_MS	30
/* How long system-sleep prepare waits for a busy CP to park its link. */
#define S5XXX_PREPARE_PARK_MS	2000

/*
 * The CP idle-parks its PCIe link aggressively (CP2AP_WAKEUP low ~1 s after it
 * goes quiet).  An oem/GEMS file fetch, though, streams ~50 back-to-back 4 KB
 * chunks over the FMT ring, and each chunk fills the 4 KB ring -- so if the CP
 * parks between chunks the AP must PERST-relink for every one, which crawls and
 * thrashes the link.  Keep the link up for a short grace period after any FMT
 * traffic (a request delivered to userspace, or a frame we send) so the whole
 * transfer drains at L0; normal idle park resumes once it goes quiet.
 */
#define S5XXX_FMT_BUSY_MS	500
static inline void s5xxx_fmt_mark_busy(struct s5xxx_modem *sm)
{
	WRITE_ONCE(sm->fmt_busy_until, jiffies + msecs_to_jiffies(S5XXX_FMT_BUSY_MS));
}

/*
 * AP capability part 0, advertised at INIT_START (vendor komodo value).  Bit 0
 * (PKTPROC_UL) makes the CP DMA uplink from the UL pktproc rings and is the gate
 * that arms MAIN's runtime IPC, so it is only valid because we publish valid
 * DL/UL pktproc info regions; bit 1 is CH_EXTENSION.
 */
#define S5XXX_AP_CAP			0x3

/*
 * True while the CP still owes us: any legacy txq (FMT or RAW) with head != tail
 * is an AP->CP frame the CP has not yet consumed.  Mirrors downstream
 * check_mem_link_tx_pending() / check_legacy_tx_pending().  readl() only, so it
 * is safe to call under sm->lock.
 */
static bool s5xxx_tx_pending(struct s5xxx_modem *sm)
{
	return readl(sm->ipc + S5XXX_FMT_TXQ_HEAD) !=
			readl(sm->ipc + S5XXX_FMT_TXQ_TAIL) ||
	       readl(sm->ipc + S5XXX_RAW_TXQ_HEAD) !=
			readl(sm->ipc + S5XXX_RAW_TXQ_TAIL);
}

/*
 * Stop or wake the data interfaces' queues.  Only the netdevs are gated: the
 * legacy rings are CP-paced, so the control planes stay open while uplink is
 * held.  netif_stop_queue()/netif_wake_queue() are idempotent.
 */
static void s5xxx_pdp_flowctl(struct s5xxx_modem *sm, bool suspend)
{
	int i;

	for (i = 0; i < S5XXX_PDP_CH_COUNT; i++) {
		/* Snapshot: s5xxx_online() publishes these from process context. */
		struct net_device *ndev = READ_ONCE(sm->ndev[i]);

		if (!ndev)
			continue;
		if (suspend)
			netif_stop_queue(ndev);
		else
			netif_wake_queue(ndev);
	}
}

/*
 * MSI vector 1: the CP's cp2ap_status interrupt.  It carries the global TX
 * flow-control bit; the CP raises it to quiesce its ingress and clears it to
 * resume.  Edge-triggered against our own view so a repeated status write does
 * not churn every queue.
 */
static irqreturn_t s5xxx_tx_state_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;
	u32 status = readl(sm->ipc + S5XXX_IPC_CP2AP_STATUS);
	bool suspend = status & S5XXX_CP2AP_FLOWCTL;

	if (suspend == READ_ONCE(sm->tx_suspended))
		return IRQ_HANDLED;

	WRITE_ONCE(sm->tx_suspended, suspend);
	s5xxx_pdp_flowctl(sm, suspend);

	return IRQ_HANDLED;
}

/*
 * Reconcile the RC link power with what the CP asks for on CP2AP_WAKEUP,
 * mirroring downstream s5100_poweron_pcie()/s5100_poweroff_pcie() driven from
 * ap_wakeup_handler().  Runs on an ordered workqueue because the relink sleeps
 * (PHY power cycle + PERST retrain).  CP2AP_WAKEUP high = the CP wants the link
 * up (it woke, or answered our AP2CP_WAKEUP nudge); low = the CP has parked and
 * the link may drop to save power.  Uses our existing (boot-bounce) link_up/down
 * with the same D3hot save/restore the boot re-link uses.
 */
static void s5xxx_pm_work(struct work_struct *work)
{
	struct s5xxx_modem *sm = container_of(work, struct s5xxx_modem, pm_work);
	bool want_up = READ_ONCE(sm->cp_wants_up);
	unsigned long flags;
	bool recheck;

	/*
	 * Relink ONLY when the CP is actually asking for the link (CP2AP_WAKEUP
	 * high), mirroring downstream s5100_poweron_pcie()'s guard "skip pci power
	 * on: condition not met" when CP2AP_WAKEUP == 0 (modem_ctrl_s5100.c).  An
	 * AP-initiated tx while parked nudges AP2CP_WAKEUP and waits for the CP to
	 * answer with a CP2AP_WAKEUP rising edge, which re-enters this work with
	 * want_up=true; relinking before that answer trains into a dead endpoint
	 * (LTSSM parks in Polling, 0x3).  Re-check the live GPIO under the onoff
	 * lock in case the edge that queued us has already fallen again.
	 */
	mutex_lock(&sm->pcie_onoff_lock);

	/*
	 * First run after a system resume.  The root complex's suspend path may
	 * have parked a link the runtime worker had deferred parking, and it
	 * suppresses the link-down callback for that deliberate teardown -- so
	 * our cached link_up can be stale-true.  Reconcile against the hardware
	 * before deciding whether the CP's wake request needs a relink; without
	 * this the request is treated as already satisfied and never trains.
	 */
	spin_lock_irqsave(&sm->lock, flags);
	recheck = sm->resume_recheck;
	sm->resume_recheck = false;
	spin_unlock_irqrestore(&sm->lock, flags);

	if (recheck && sm->link_up && !pci_device_is_present(sm->pdev)) {
		spin_lock_irqsave(&sm->lock, flags);
		sm->link_up = false;
		spin_unlock_irqrestore(&sm->lock, flags);
		dev_dbg(sm->dev, "system resume: link was parked by the RC\n");
	}

	if (want_up && !sm->link_up &&
	    sm->relink_failures < S5XXX_RELINK_FAIL_LIMIT &&
	    gpiod_get_value_cansleep(sm->cp2ap_wakeup)) {
		if (reset_control_deassert(sm->link_rst) == 0) {
			s5xxx_relink_restore(sm);
			spin_lock_irqsave(&sm->lock, flags);
			sm->link_up = true;
			/*
			 * This is MAIN's link-up ISR: it (re)arms its runtime IPC
			 * here, so from now on the vendor tx-pending park debounce
			 * is meaningful (MAIN will actually drain in-flight tx).
			 */
			sm->main_armed = true;
			spin_unlock_irqrestore(&sm->lock, flags);
			sm->relink_failures = 0;
			dev_dbg(sm->dev, "CP wakeup: link up (MAIN armed)\n");
			/*
			 * Vendor s5100_poweron_pcie rings pcie_link_ack after every
			 * runtime relink, not only at boot. Without it the CP sits on
			 * the rx it woke the link for (responses, indications) until
			 * our next doorbell -- a slow SIM/SMS reply is then only seen
			 * on the AP's next request, after the caller timed out.
			 */
			if (sm->online)
				s5xxx_send_doorbell(sm, S5XXX_DB_LINK_ACK);
		} else {
			/*
			 * A CP can stay alive -- CP_ACTIVE and PS_HOLD high --
			 * and still stop answering AP2CP_WAKEUP and link
			 * training.  The crash IRQ never fires, so without a
			 * budget here every transmit queues another relink that
			 * fails identically, for as long as anything transmits,
			 * and the modem stays unusable until a reboot.
			 *
			 * Ten is what downstream allows before forcing a CP
			 * crash, and each relink already makes its own training
			 * attempts.  Past that, hand the CP to the recovery path
			 * the way the crash IRQ does: userspace sees it leave
			 * ONLINE and resets it, and the cleared flag stops
			 * further relinks from here.
			 */
			if (++sm->relink_failures < S5XXX_RELINK_FAIL_LIMIT) {
				dev_err(sm->dev, "CP wakeup: relink failed\n");
			} else {
				dev_err(sm->dev,
					"relink failed %u times, taking the CP offline\n",
					sm->relink_failures);
				WRITE_ONCE(sm->online, false);
			}
		}
	} else if (!want_up && sm->link_up) {
		bool park;

		/*
		 * Don't park while the CP still owes us -- port of downstream
		 * s5100_poweroff_pcie(force_off=false): settle, then abort the
		 * teardown if the CP re-asserted CP2AP_WAKEUP, an AP->CP frame is
		 * still un-drained (txq head != tail), or a doorbell is reserved.
		 * Tearing down (full PERST + PHY off) on the CP2AP_WAKEUP falling
		 * edge with a request in flight drops it -- the source of the
		 * control-channel flakiness.  A later falling edge retries the park;
		 * under ds_det=1 the CP cycles CP2AP_WAKEUP continuously, so the
		 * link is never stranded up (worst case power-only, never a hang).
		 *
		 * Read the (possibly sleeping) GPIO outside sm->lock; commit
		 * link_up=false only under the lock and only when actually parking,
		 * so a concurrent send either rings while the link is genuinely up
		 * or reserves once we've decided to tear down.
		 */
		msleep(S5XXX_PARK_SETTLE_MS);

		if (gpiod_get_value_cansleep(sm->cp2ap_wakeup)) {
			dev_info(sm->dev, "CP sleep: park deferred (CP re-asserted)\n");
		} else {
			spin_lock_irqsave(&sm->lock, flags);
			/*
			 * Until MAIN has taken its first link-up ISR (main_armed),
			 * it is NOT servicing the runtime rings -- so any AP->CP
			 * frames (e.g. ModemManager's port probes) will never drain
			 * and s5xxx_tx_pending() is permanently true.  Honouring the
			 * vendor tx-pending defer here would keep the link up forever
			 * and MAIN would never get the park->wake cycle that arms it.
			 * So before MAIN is armed, honour the CP's self-park request
			 * unconditionally; once armed, fall back to the vendor debounce
			 * (keep the link up for genuinely in-flight tx).
			 */
			park = !sm->main_armed ||
			       (!s5xxx_tx_pending(sm) && !sm->db_reserved &&
				time_after_eq(jiffies,
					      READ_ONCE(sm->fmt_busy_until)));
			if (park)
				sm->link_up = false;
			spin_unlock_irqrestore(&sm->lock, flags);

			if (park) {
				reset_control_assert(sm->link_rst);
				dev_dbg(sm->dev, "CP sleep: link down (parked)\n");
			}
		}
	}

	mutex_unlock(&sm->pcie_onoff_lock);

	spin_lock_irqsave(&sm->lock, flags);
	if (sm->db_reserved && sm->link_up &&
	    s5xxx_send_doorbell(sm, S5XXX_DB_MSG)) {
		/* Link is up -- delivered the doorbell a tx had reserved. */
		sm->db_reserved = false;
		spin_unlock_irqrestore(&sm->lock, flags);
	} else if (sm->db_reserved) {
		/*
		 * Either parked (link_up false) or the relink came back but the
		 * doorbell still read all-ones (link_up stale-true, physically
		 * down).  Clear link_up so the next wake actually relinks instead
		 * of retrying a dead BAR, and re-drive AP2CP_WAKEUP so the CP
		 * answers and the next pm_work flushes the still-reserved doorbell.
		 */
		sm->link_up = false;
		spin_unlock_irqrestore(&sm->lock, flags);
		zumapro_pcie_modem_wake(sm->rc_dev);
	} else {
		spin_unlock_irqrestore(&sm->lock, flags);
	}
}

static irqreturn_t s5xxx_cp2ap_wakeup_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;

	/*
	 * Latch the level: the CP pulses CP2AP_WAKEUP faster than the workqueue
	 * can read it, so reading the GPIO in pm_work misses a brief park.
	 * cp2ap_wakeup is a memory-mapped SoC GPIO, so gpiod_get_value never
	 * sleeps.
	 */
	int up = gpiod_get_value(sm->cp2ap_wakeup);

	/*
	 * Level-triggered with a polarity flip -- mask, re-arm on the level we are
	 * NOT in, unmask -- a port of downstream ap_wakeup_handler()
	 * (modem_ctrl_s5100.c), which registers this line IRQF_TRIGGER_LOW and
	 * calls irq_set_type(gpio_val ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH)
	 * between mif_disable_irq() and mif_enable_irq().
	 *
	 * This was double-edge (RISING | FALLING), and an edge is a transient you
	 * can lose: with IRQF_NO_AUTOEN, a CP2AP_WAKEUP that is **already high**
	 * when the line is armed raises no edge at all, so cp_wants_up stays false
	 * and s5xxx_pm_work() never relinks.  The CP then waits for a link the AP
	 * will never bring up while the AP waits for an edge that already
	 * happened: control messages strand in the FMT tx ring, every SIT command
	 * times out, and the 5s "ctrl tx while parked" nudge cannot help because
	 * AP2CP_WAKEUP is high from the first nudge, so it drives no new edge
	 * either.  Observed on hardware: 3328 bytes stranded, 35 consecutive SIT
	 * timeouts, cp_active still 1 (the CP never crashed).
	 *
	 * A level cannot be lost.  Arming for the opposite level cannot storm
	 * either: by construction it does not match the level just read, and if
	 * the line moved in between, the re-fire is a real transition.
	 */
	disable_irq_nosync(irq);
	irq_set_irq_type(irq, up ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH);
	enable_irq(irq);

	WRITE_ONCE(sm->cp_wants_up, up);
	dev_dbg_ratelimited(sm->dev, "CP2AP_WAKEUP irq: level %d\n", up);
	queue_work(sm->pm_wq, &sm->pm_work);
	return IRQ_HANDLED;
}

/*
 * CP2AP_PHONE_ACTIVE (gpa5-2): level 1 while the CP runs; the falling edge is
 * the CP crash indication (downstream cp_active_handler -> STATE_CRASH_EXIT).
 * Diagnosis only for now -- distinguishes "CP parked and deaf to the
 * AP2CP_WAKEUP nudge" (active still 1) from "CP died after ONLINE" (active 0).
 */
static irqreturn_t s5xxx_cp_active_irq(int irq, void *data)
{
	struct s5xxx_modem *sm = data;
	/* gpa5 alive-block GPIO: memory-mapped, never sleeps (see wakeup irq). */
	int up = gpiod_get_value(sm->cp_active);

	if (up) {
		dev_info(sm->dev, "CP2AP_PHONE_ACTIVE irq: level 1 (CP alive)\n");
	} else if (!sm->online) {
		/*
		 * A falling edge before the CP has reached ONLINE is just the boot
		 * reset (probe cold-cycles the CP, and the boot handshake bounces
		 * the link) -- not a crash.  The MSI words would only show the
		 * reset/mask-ROM state anyway.
		 */
		dev_info(sm->dev, "CP2AP_PHONE_ACTIVE irq: level 0 (CP resetting)\n");
	} else {
		/*
		 * Post-mortem: the CP dies too hard to send CMD_CRASH_EXIT, but
		 * its boot/err MSI words and the last cp2ap ctrl msg survive in
		 * AP DRAM -- the corpse's note.
		 */
		dev_err(sm->dev,
			"CP2AP_PHONE_ACTIVE irq: level 0 -- CP CRASHED (err %#x boot_stage %#x sub %#x cafe %#x cp2ap %#x irq #%u)\n",
			readl(sm->msi + S5XXX_MSI_ERR_REPORT),
			readl(sm->msi + S5XXX_MSI_BOOT_STAGE),
			readl(sm->msi + S5XXX_MSI_SUB_BOOT_STAGE),
			readl(sm->msi + S5XXX_MSI_FLAG_CAFE),
			readl(sm->ipc + S5XXX_IPC_CP2AP_MSG),
			sm->irq_count);
		/*
		 * Hold the capture where it is.  The records either side of
		 * this are the whole reason for having one, and the CP will
		 * not be adding any more -- left running, the ring laps and
		 * overwrites them long before anyone pulls the dump.
		 */
		if (READ_ONCE(sm->cap.on)) {
			WRITE_ONCE(sm->cap.on, false);
			WRITE_ONCE(sm->cap.frozen, true);
			dev_err(sm->dev, "SIT capture frozen at the crash\n");
		}
	}
	return IRQ_HANDLED;
}

/*
 * Downstream init_control_messages(): publish the srinfo and capability
 * offsets and zero the status/capability words before the CP boots.  The
 * AP capability words stay zero (tegu DT: ap_capability_0/1 = 0).
 */
static void s5xxx_pktproc_fill_desc(struct s5xxx_modem *sm);

/*
 * Resolved hardware configuration, staged as firmware.  The bootloader's CDT
 * identifiers and the vendor's RF config table are reduced to this fixed digest
 * at image-build time, so neither a CDT parse nor a config-table parser has to
 * live in the kernel.  No per-unit secrets are in here: the IMEIs still come
 * from /chosen/config and the CP signature from the cpsha firmware, both read at
 * runtime.
 */
#define S5XXX_HWCFG_MAGIC		0x57483553	/* "S5HW" */
#define S5XXX_HWCFG_VERSION		1

struct s5xxx_hwcfg {
	__le32	magic;
	__le32	version;
	__le32	platform;
	__le32	revision;	/* vendor config-table "hwinfo" */
	__le32	major;
	__le32	minor;
	__le32	rf_sku;		/* CDT modem_sku */
	__le32	modem_hw;
	__le32	rf_sub;
	__le32	rf_config;	/* vendor config-table "rfid" */
	__le32	product;
	__le32	board;		/* CDT stage */
	__le32	variant;
};

static int s5xxx_load_hwcfg(struct s5xxx_modem *sm, struct s5xxx_hwcfg *cfg)
{
	const struct firmware *fw;
	int ret;

	char path[S5XXX_FW_PATH_MAX];

	s5xxx_fw_path(sm, path, sizeof(path), S5XXX_HWCFG_FW);
	ret = request_firmware_direct(&fw, path, sm->dev);
	if (ret)
		return ret;

	if (fw->size != sizeof(*cfg)) {
		dev_warn(sm->dev, "%s is %zu bytes, want %zu\n", path,
			 fw->size, sizeof(*cfg));
		release_firmware(fw);
		return -EINVAL;
	}
	memcpy(cfg, fw->data, sizeof(*cfg));
	release_firmware(fw);

	if (le32_to_cpu(cfg->magic) != S5XXX_HWCFG_MAGIC ||
	    le32_to_cpu(cfg->version) != S5XXX_HWCFG_VERSION) {
		dev_warn(sm->dev, "%s: bad magic/version\n", path);
		return -EINVAL;
	}
	return 0;
}

static int s5xxx_build_handover(struct s5xxx_modem *sm, u8 *buf)
{
	char hpath[S5XXX_FW_PATH_MAX];
	const struct firmware *sha;
	struct device_node *cnode;
	struct s5xxx_hwcfg cfg;
	const void *imei;
	int ret, len;

	ret = s5xxx_load_hwcfg(sm, &cfg);
	if (ret)
		return ret;

	memset(buf, 0, S5XXX_HANDOVER_SIZE);
	put_unaligned_le32(1, buf + 0);					/* version */
	put_unaligned_le32(le32_to_cpu(cfg.platform),  buf + 4);	/* project_id */
	put_unaligned_le32(le32_to_cpu(cfg.revision),  buf + 8);
	put_unaligned_le32(le32_to_cpu(cfg.major),     buf + 12);
	put_unaligned_le32(le32_to_cpu(cfg.minor),     buf + 16);
	put_unaligned_le32(le32_to_cpu(cfg.rf_sku),    buf + 20);	/* modem_sku */
	put_unaligned_le32(le32_to_cpu(cfg.modem_hw),  buf + 24);
	/* cpinfo0..2 (28/32/36) are runtime flags; cbd left them 0 on this device */
	put_unaligned_le32(le32_to_cpu(cfg.rf_sub),    buf + 40);
	put_unaligned_le32(le32_to_cpu(cfg.rf_config), buf + 44);
	put_unaligned_le32(le32_to_cpu(cfg.product),   buf + 48);	/* reserved[0] */
	put_unaligned_le32(le32_to_cpu(cfg.board),     buf + 52);	/* reserved[1] */
	put_unaligned_le32(le32_to_cpu(cfg.variant),   buf + 56);	/* reserved[2] */
	/* reserved[3] (60) = 0 */

	cnode = of_find_node_by_path("/chosen/config");
	if (!cnode)
		return -ENOENT;
	imei = of_get_property(cnode, "imei1", &len);
	if (imei && len > 0)
		memcpy(buf + S5XXX_HANDOVER_IMEI_OFS, imei, min(len, 16));
	imei = of_get_property(cnode, "imei2", &len);
	if (imei && len > 0)
		memcpy(buf + S5XXX_HANDOVER_IMEI_OFS + 16, imei, min(len, 16));
	of_node_put(cnode);
	if (!buf[S5XXX_HANDOVER_IMEI_OFS])	/* imei1 is mandatory */
		return -ENODATA;

	/* cpsha is the 64-char hex CP signature; the trailing NUL is already set. */
	s5xxx_fw_path(sm, hpath, sizeof(hpath), S5XXX_CPSHA_FW);
	ret = request_firmware_direct(&sha, hpath, sm->dev);
	if (ret)
		return ret;
	if (sha->size < 64) {
		release_firmware(sha);
		return -EINVAL;
	}
	memcpy(buf + S5XXX_HANDOVER_CPSIG_OFS, sha->data, 64);
	release_firmware(sha);

	dev_info(sm->dev,
		 "built handover: platform %u product %u revision %u rf_config %u\n",
		 le32_to_cpu(cfg.platform), le32_to_cpu(cfg.product),
		 le32_to_cpu(cfg.revision), le32_to_cpu(cfg.rf_config));
	return 0;
}

static bool ds_det = true;
module_param(ds_det, bool, 0444);
MODULE_PARM_DESC(ds_det,
		 "let the CP idle-park the PCIe link post-ONLINE (0 pins it at L0)");

static void s5xxx_publish_kernel_time(struct s5xxx_modem *sm)
{
	struct timespec64 ts;
	u32 seconds, useconds;

	ktime_get_ts64(&ts);
	seconds = ts.tv_sec % 3600;
	useconds = ts.tv_nsec / NSEC_PER_USEC;
	writel((seconds << S5XXX_KERNELTIME_SEC_SHIFT) | useconds,
	       sm->ipc + S5XXX_IPC_AP2CP_KERNELTIME);
	dev_dbg(sm->dev, "AP2CP kernel time %u.%06u\n", seconds, useconds);
}

static void s5xxx_init_control_messages(struct s5xxx_modem *sm)
{
	const struct firmware *fw;
	char hpath[S5XXX_FW_PATH_MAX];
	u8 handover[S5XXX_HANDOVER_SIZE];
	int i;

	writel(S5XXX_IPC_SRINFO_OFFSET, sm->ipc + S5XXX_IPC_SRINFO_OFS_PTR);
	writel(S5XXX_IPC_CAP_BASE, sm->ipc + S5XXX_IPC_CAP_OFS_PTR);
	/*
	 * Message words included (downstream init_ctrl_msg() in power_on_cp):
	 * stale VALID bits from a previous boot must not be readable once the
	 * MSI handler is live.
	 */
	writel(0, sm->ipc + S5XXX_IPC_AP2CP_MSG);
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_MSG);
	/*
	 * ds_det=1 tells the CP to run its deep-sleep link PM: park the link
	 * when idle and ask for it back on CP2AP_WAKEUP (s5xxx_pm_work).
	 * ds_det=0 keeps the link pinned at L0 -- diagnostic for the
	 * post-ONLINE crash, and not what stock does.
	 *
	 * ap_status and pda_active go in the same word, as downstream's
	 * start_normal_boot() sets them: the AP telling the CP that it is
	 * online and awake before the CP arms its runtime IPC.
	 */
	writel((ds_det ? S5XXX_IPC_DS_DET : 0) | S5XXX_IPC_AP_STATUS_ONLINE |
		       S5XXX_IPC_PDA_ACTIVE,
	       sm->ipc + S5XXX_IPC_AP2CP_STATUS);
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_STATUS);
	for (i = 0; i < S5XXX_IPC_CAP_WORDS; i++)
		writel(0, sm->ipc + S5XXX_IPC_CAP_BASE + 4 * i);

	/*
	 * Stage the handover block (HW/RF config + IMEIs + signature) MAIN reads
	 * to configure itself -- the vendor's IOCTL_HANDOVER_BLOCK_INFO, which the
	 * bare boot handshake otherwise omits, leaving MAIN unable to arm.  Prefer
	 * building it from device sources (DT + cpsha); fall back to a pre-staged
	 * cp_handover.bin.  Absent both, warn and continue (like cbd) -- the modem
	 * still reaches ONLINE but may not service the rings.
	 */
	if (s5xxx_build_handover(sm, handover) == 0) {
		memcpy_toio(sm->ipc + S5XXX_IPC_HANDOVER_OFS, handover,
			    S5XXX_HANDOVER_SIZE);
		dev_info(sm->dev, "built handover block from device sources\n");
	} else if (s5xxx_fw_path(sm, hpath, sizeof(hpath), S5XXX_HANDOVER_FW),
		   request_firmware_direct(&fw, hpath, sm->dev) == 0) {
		if (fw->size == S5XXX_HANDOVER_SIZE) {
			memcpy_toio(sm->ipc + S5XXX_IPC_HANDOVER_OFS,
				    fw->data, fw->size);
			dev_info(sm->dev, "staged handover block (%zu bytes)\n",
				 fw->size);
		} else {
			dev_warn(sm->dev,
				 "%s wrong size %zu (want %d); skipping\n",
				 hpath, fw->size, S5XXX_HANDOVER_SIZE);
		}
		release_firmware(fw);
	} else {
		dev_warn(sm->dev,
			 "no handover block (DT/cpsha or %s); MAIN may not arm\n",
			 hpath);
	}

	/*
	 * Fill the pktproc DL descriptor rings here (process context, before BL1)
	 * -- 13.8k iomem writes, far too much for the INIT_START hard IRQ.  The
	 * small info-region headers are published later, at their vendor phases:
	 * DL at INIT_START, UL at PHONE_START.  Skipped entirely in ap_cap=0
	 * (pure-legacy Steffen-mode) boots.
	 */
	if (sm->pktproc)
		s5xxx_pktproc_fill_desc(sm);
}

/*
 * pktproc bring-up matched to the vendor sequence.  The vendor sets up the DL
 * rings at INIT_START (pktproc_init) and the UL rings at PHONE_START, inside the
 * capability handshake -- so we mirror that split.  Geometry is copied verbatim
 * from the vendor cpif boot log (4 DL queues sktbuf, 2 UL queues) so the CP DMAs
 * into exactly the layout it expects.  We do not move pktproc data (control
 * rides the legacy rings, only rmnet uses pktproc) -- the regions just have to
 * be valid so MAIN arms and the CP's DL/UL DMA lands in the reserved carveout.
 *
 * s5xxx_pktproc_fill_desc() does the heavy sktbuf-descriptor fill (13.8k iomem
 * writes) once at boot in process context; the two publish helpers write only
 * the small info-region headers + q_info, so they are safe to call from the
 * INIT_START / PHONE_START hard-IRQ handlers.
 */
static void s5xxx_pktproc_fill_desc(struct s5xxx_modem *sm)
{
	void __iomem *desc;
	u32 cp_buff;
	int q, j;

	if (!sm->pktproc)
		return;

	/* zero both info regions so a later publish writes onto clean state */
	memset_io(sm->pktproc + S5XXX_PKTPROC_DL_INFO_OFS, 0, SZ_4K);
	memset_io(sm->pktproc + S5XXX_PKTPROC_UL_INFO_OFS, 0, SZ_4K);

	/*
	 * DL sktbuf descriptors: cp_data_paddr is the low 36 bits of the first
	 * u64 (32-bit addr fits the low word).  Point each at its own
	 * true_packet_size slot so any CP downlink DMA lands in-carveout.
	 */
	for (q = 0; q < S5XXX_PKTPROC_DL_NUM_QUEUE; q++) {
		cp_buff = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_DL_BUFF_OFS +
			  q * S5XXX_PKTPROC_DL_Q_BUFF_SZ;
		desc = sm->pktproc + S5XXX_PKTPROC_DL_DESC_OFS +
		       q * S5XXX_PKTPROC_DL_Q_DESC_SZ;
		memset_io(desc, 0, S5XXX_PKTPROC_DL_Q_DESC_SZ);
		for (j = 0; j < S5XXX_PKTPROC_DL_NUM_DESC; j++) {
			void __iomem *d = desc + j * S5XXX_PKTPROC_DESC_SKTBUF_SZ;
			u32 ctrl = 0;

			/*
			 * Address in bytes 0-3; the control byte (byte 5) carries
			 * the ring-boundary markers, so a HEAD/RINGEND-aware CP arms
			 * the ring.  writel(ctrl << 8) lands ctrl in byte 5 and zeros
			 * paddr[35:32] (byte 4) and status (byte 6).
			 */
			if (j == 0)
				ctrl |= S5XXX_PKTPROC_CTRL_HEAD;
			if (j == S5XXX_PKTPROC_DL_NUM_DESC - 1)
				ctrl |= S5XXX_PKTPROC_CTRL_RINGEND;
			writel(cp_buff + j * S5XXX_PKTPROC_DL_TRUE_PKT, d);
			writel(ctrl << 8, d + 4);
		}
	}
}

/* DL info region (struct pktproc_info_v2), published at INIT_START. */
static void s5xxx_pktproc_publish_dl(struct s5xxx_modem *sm)
{
	void __iomem *info, *qinfo;
	u32 cp_desc, cp_buff, hdr;
	int q;

	if (!sm->pktproc) {
		dev_warn(sm->dev,
			 "no pktproc carveout; MAIN may reach ONLINE but not arm\n");
		return;
	}

	info = sm->pktproc + S5XXX_PKTPROC_DL_INFO_OFS;
	for (q = 0; q < S5XXX_PKTPROC_DL_NUM_QUEUE; q++) {
		cp_desc = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_DL_DESC_OFS +
			  q * S5XXX_PKTPROC_DL_Q_DESC_SZ;
		cp_buff = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_DL_BUFF_OFS +
			  q * S5XXX_PKTPROC_DL_Q_BUFF_SZ;
		/* q_info[q] at info + 4 (after the 4-byte header), 20 bytes each */
		qinfo = info + 4 + q * 20;
		writel(cp_desc, qinfo + 0);
		writel(S5XXX_PKTPROC_DL_NUM_DESC, qinfo + 4);
		writel(cp_buff, qinfo + 8);
		/*
		 * fore_ptr is the AP "buffers-available" pointer.  fill_desc armed
		 * all num_desc slots, so offer num_desc-1 (circ leaves one slot as
		 * the empty gap); the drain re-arms from here as the CP consumes.
		 */
		writel(S5XXX_PKTPROC_DL_NUM_DESC - 1, qinfo + 12);
		writel(0, qinfo + 16);		/* rear_ptr (CP producer) */
		sm->dl_fore[q] = S5XXX_PKTPROC_DL_NUM_DESC - 1;
		sm->dl_done[q] = 0;
	}
	/* header last: num_queues:4 | desc_mode:2 | irq_mode:2 | max_packet_size:16 */
	hdr = (S5XXX_PKTPROC_DL_NUM_QUEUE & 0xf) |
	      ((S5XXX_PKTPROC_DL_DESC_MODE & 0x3) << 4) |
	      ((0u & 0x3) << 6) |
	      ((S5XXX_PKTPROC_DL_MAX_PKT & 0xffff) << 8);
	writel(hdr, info);
	dev_info(sm->dev, "published DL pktproc: %d queues\n",
		 S5XXX_PKTPROC_DL_NUM_QUEUE);
}

/* UL info region (struct pktproc_info_ul), published at PHONE_START. */
static void s5xxx_pktproc_publish_ul(struct s5xxx_modem *sm)
{
	void __iomem *info, *qinfo;
	u32 cp_desc, cp_buff;
	int q, ndesc;

	if (!sm->pktproc)
		return;

	info = sm->pktproc + S5XXX_PKTPROC_UL_INFO_OFS;
	for (q = 0; q < S5XXX_PKTPROC_UL_NUM_QUEUE; q++) {
		/* vendor UL queue geometry (asymmetric), 32-byte descriptors */
		if (q == 0) {
			ndesc = S5XXX_PKTPROC_UL_Q0_NUM_DESC;
			cp_desc = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_UL_DESC_OFS;
			cp_buff = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_UL_BUFF_OFS;
		} else {
			ndesc = S5XXX_PKTPROC_UL_Q1_NUM_DESC;
			cp_desc = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_UL_DESC_OFS +
				  S5XXX_PKTPROC_UL_Q0_NUM_DESC *
				  S5XXX_PKTPROC_DESC_UL_SZ;
			cp_buff = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_UL_BUFF_OFS +
				  S5XXX_PKTPROC_UL_Q0_NUM_DESC *
				  S5XXX_PKTPROC_UL_Q0_MAX_PKT;
		}
		/*
		 * struct pktproc_info_ul: header u32 + cp_quota u32, then
		 * q_info_ul[] -> q_info[q] at info + 8 + q*20.
		 */
		qinfo = info + 8 + q * 20;
		writel(cp_desc, qinfo + 0);
		writel(ndesc, qinfo + 4);
		writel(cp_buff, qinfo + 8);
		writel(0, qinfo + 12);		/* fore_ptr (AP producer) */
		writel(0, qinfo + 16);		/* rear_ptr (CP consumer) */
	}
	/*
	 * Header: only num_queues is AP-owned (vendor create_ul writes just that).
	 * end_bit_owner (word0 bit24) and cp_quota (info + 4) are written by the CP
	 * once it sees the PKTPROC_UL capability and are read back at PHONE_START --
	 * do not write them here or the CP's values get clobbered.
	 */
	writel(S5XXX_PKTPROC_UL_NUM_QUEUE & 0xf, info);
	dev_info(sm->dev, "published UL pktproc: %d queues\n",
		 S5XXX_PKTPROC_UL_NUM_QUEUE);
}

/*
 * Downstream set_ap_capabilities(): publish the AP capability words at
 * INIT_START, before answering PIF_INIT_DONE, so the CP reads them as it comes
 * up.  Load-bearing: the CP only begins servicing the runtime IPC (the FMT/SIT
 * control channel and its unsolicited identity burst) once it sees a non-zero
 * AP capability; with the words left at zero the CP stays silent on FMT and the
 * SIT control port never round-trips.
 */
static void s5xxx_set_ap_capabilities(struct s5xxx_modem *sm)
{
	writel(S5XXX_AP_CAP, sm->ipc + S5XXX_IPC_CAP_AP0);
	writel(0, sm->ipc + S5XXX_IPC_CAP_AP1);
	dev_info(sm->dev, "AP capability part0 %#x, CP part0 %#x\n", S5XXX_AP_CAP,
		 readl(sm->ipc + S5XXX_IPC_CAP_BASE + 0x4));
}

/*
 * Drop whatever this channel was still assembling.  The CP that was sending it
 * is gone, so the fragments it owes will never arrive.
 */
static void s5xxx_fmt_rx_reset(struct s5xxx_fmt_rx *rx)
{
	int i;

	if (!rx)
		return;
	for (i = 0; i <= S5XXX_SIT_CFG_MULTI_ID_MAX; i++) {
		kfree_skb(rx->slot[i].skb);
		rx->slot[i].skb = NULL;
		rx->slot[i].drop = false;
	}
}

/*
 * Downstream init_legacy_link(), run from the PHONE_START handler: clear the
 * queue pointers, then advertise the magic and access-enable words.
 */
static void s5xxx_init_ipc_queues(struct s5xxx_modem *sm)
{
	u32 magic, access;
	int i;

	/*
	 * A rebooted CP starts un-flow-controlled; clear any stop the previous
	 * incarnation left behind so the surviving netdevs are not held down.
	 */
	WRITE_ONCE(sm->tx_suspended, false);
	s5xxx_pdp_flowctl(sm, false);

	sm->fmt_frame_seq = 0;
	for (i = 0; i < S5XXX_SIT_PORTS; i++) {
		sm->sit[i].ch_seq = 0;
		s5xxx_fmt_rx_reset(sm->sit[i].rx);
	}
	for (i = 0; i < S5XXX_OEM_PORTS; i++)
		s5xxx_fmt_rx_reset(sm->oem[i].rx);
	sm->at_ch_seq = 0;
	sm->rfs_ch_seq = 0;
	sm->gnss_dump_ch_seq = 0;

	writel(0, sm->ipc + S5XXX_IPC_MAGIC);
	writel(0, sm->ipc + S5XXX_IPC_ACCESS);
	for (i = 0; i < S5XXX_IPC_Q_WORDS; i++)
		writel(0, sm->ipc + S5XXX_IPC_Q_HEAD_TAIL + 4 * i);
	writel(S5XXX_IPC_MAGIC_VALUE, sm->ipc + S5XXX_IPC_MAGIC);
	writel(1, sm->ipc + S5XXX_IPC_ACCESS);

	magic = readl(sm->ipc + S5XXX_IPC_MAGIC);
	access = readl(sm->ipc + S5XXX_IPC_ACCESS);
	if (magic != S5XXX_IPC_MAGIC_VALUE || access != 1)
		dev_err(sm->dev, "IPC init readback failed: magic %#x access %u\n",
			magic, access);
}

/* --- runtime control channel: umts_router AT commands over the RAW ring --- */

static u32 s5xxx_circ_space(u32 size, u32 in, u32 out)
{
	return (in >= out) ? size - (in - out) - 1 : out - in - 1;
}

static u32 s5xxx_circ_usage(u32 size, u32 in, u32 out)
{
	return (in >= out) ? in - out : size - (out - in);
}

/* Copy @len bytes into the ring buffer at byte offset @off, wrapping at @size. */
static void s5xxx_circ_write(void __iomem *buff, u32 size, u32 off,
			     const void *src, u32 len)
{
	u32 first = min(len, size - off);

	memcpy_toio(buff + off, src, first);
	if (first < len)
		memcpy_toio(buff, src + first, len - first);
}

/* Copy @len bytes out of the ring buffer at byte offset @off, wrapping at @size. */
static void s5xxx_circ_read(void *dst, void __iomem *buff, u32 size, u32 off,
			    u32 len)
{
	u32 first = min(len, size - off);

	memcpy_fromio(dst, buff + off, first);
	if (first < len)
		memcpy_fromio(dst + first, buff, len - first);
}

/*
 * The two SIT transport rings.  NORM_RAW carries the AT and RFS control
 * channels (and the boot download); FMT carries the SIT control plane and the
 * oem/GEMS channel.  Every writer of a single link frame funnels through
 * s5xxx_ring_tx().
 */
struct s5xxx_txring {
	u32	buff;		/* ring data window (ipc offset) */
	u32	size;		/* ring size / wrap modulus */
	u32	head;		/* AP producer index register */
	u32	tail;		/* CP consumer index register */
	u32	int_flag;	/* ap2cp_msg SEND_* bit to raise */
};

static const struct s5xxx_txring s5xxx_raw_txring = {
	.buff = S5XXX_RAW_TXQ_BUFF, .size = S5XXX_RAW_TXQ_SIZE,
	.head = S5XXX_RAW_TXQ_HEAD, .tail = S5XXX_RAW_TXQ_TAIL,
	.int_flag = S5XXX_INT_SEND_RAW,
};

static const struct s5xxx_txring s5xxx_fmt_txring = {
	.buff = S5XXX_FMT_TXQ_BUFF, .size = S5XXX_FMT_TXQ_SIZE,
	.head = S5XXX_FMT_TXQ_HEAD, .tail = S5XXX_FMT_TXQ_TAIL,
	.int_flag = S5XXX_INT_SEND_FMT,
};


#define S5XXX_CAP_DEFAULT_SIZE	SZ_8M
#define S5XXX_CAP_REC_HDR	12

/*
 * Make @need bytes available contiguously at the write cursor: start a new lap
 * when the rest of the buffer is too short, and drop whole records at the tail
 * when the lap has caught up with them.  Each record carries its own length,
 * so the tail walks itself.
 *
 * Nothing is overwritten while a dump is open: a multi-megabyte pull takes long
 * enough that a lap underneath it would hand back a file torn at the oldest
 * end.  For that window the capture fills and counts what it drops instead,
 * which is the one case where losing the newest records is the right trade.
 *
 * Returns false only if the record could never fit the buffer, or if a reader
 * is holding the ring and it is full.
 */
static bool s5xxx_cap_room(struct s5xxx_capture *c, size_t need)
{
	if (need > c->size)
		return false;

	for (;;) {
		if (!c->wrapped) {
			if (c->size - c->head >= need)
				return true;
			if (c->readers)
				return false;
			c->limit = c->head;
			c->head = 0;
			c->wrapped = true;
			continue;
		}
		/* Wrapped, so the tail is what the cursor runs into. */
		if (c->tail - c->head >= need)
			return true;
		if (c->readers)
			return false;
		c->tail += S5XXX_CAP_REC_HDR +
			   get_unaligned_le16(c->buf + c->tail + 8);
		c->evicted++;
		if (c->tail >= c->limit) {
			/* Past the last record of that lap: one region again. */
			c->tail = 0;
			c->wrapped = false;
		}
	}
}

/*
 * Reserve a record and fill in its header, or return NULL if the capture is
 * off or the record cannot be made to fit.  Returns with cap.lock held on
 * success, because the payload is copied straight into the reservation by the
 * caller -- a message read from a ring goes there directly rather than through
 * a bounce buffer.
 */
static u8 *s5xxx_cap_reserve(struct s5xxx_modem *sm, u8 ch, bool rx, u32 len,
			     unsigned long *flags)
	__acquires(&sm->cap.lock)
{
	struct s5xxx_capture *c = &sm->cap;
	size_t need = S5XXX_CAP_REC_HDR + len;
	u8 *p;

	if (!READ_ONCE(c->on) || !len)
		return NULL;
	/*
	 * The receiver's diagnostic stream is most of what crosses this link
	 * -- measured at 89% of records, around 14KB/s -- and it is not what
	 * anyone opens this file for. Left in, it laps the buffer within minutes
	 * and the records worth having are gone before whatever was being chased
	 * ever happened. Keep it out unless it is the thing being chased.
	 */
	if ((ch == S5XXX_CH_GNSS_DUMP || ch == S5XXX_CH_GNSS_BOOT) &&
	    !READ_ONCE(c->gnss))
		return NULL;

	spin_lock_irqsave(&c->lock, *flags);
	if (!c->buf || !s5xxx_cap_room(c, need)) {
		if (c->buf)
			c->dropped++;
		spin_unlock_irqrestore(&c->lock, *flags);
		return NULL;
	}
	p = c->buf + c->head;
	put_unaligned_le64(ktime_get_boottime_ns(), p);
	put_unaligned_le16(len, p + 8);
	put_unaligned_le16(((u16)ch << 8) | (rx ? 1 : 0), p + 10);
	c->head += need;
	return p + S5XXX_CAP_REC_HDR;
}

/* One AP->CP message, already linear in @data. */
static void s5xxx_cap_tx(struct s5xxx_modem *sm, u8 ch, const u8 *data, u32 len)
{
	unsigned long flags;
	u8 *dst;

	dst = s5xxx_cap_reserve(sm, ch, false, len, &flags);
	if (!dst)
		return;
	memcpy(dst, data, len);
	spin_unlock_irqrestore(&sm->cap.lock, flags);
}

/* One CP->AP message, still in the ring at @off. */
static void s5xxx_cap_rx(struct s5xxx_modem *sm, u8 ch, void __iomem *buff,
			 u32 ring_size, u32 off, u32 len)
{
	unsigned long flags;
	u8 *dst;

	dst = s5xxx_cap_reserve(sm, ch, true, len, &flags);
	if (!dst)
		return;
	s5xxx_circ_read(dst, buff, ring_size, off, len);
	spin_unlock_irqrestore(&sm->cap.lock, flags);
}

/*
 * Frame one app message with the 12-byte EXYNOS link header for channel @ch,
 * push it into ring @r and signal the CP (ap2cp_msg SEND_* + doorbell).
 * Single-frame only.  @frame_seq (shared per ring) and the head RMW are
 * serialised by tx_lock; each caller owns its @ch_seq.  Returns @full_err on a
 * full ring so the caller picks -EAGAIN (drop) or -EBUSY (wait and retry).
 */
static int s5xxx_ring_tx(struct s5xxx_modem *sm, const struct s5xxx_txring *r,
			 u16 *frame_seq, u8 ch, u8 *ch_seq, u32 max,
			 const u8 *data, u32 len, int full_err, u16 cfg)
{
	u32 flen = ALIGN(S5XXX_SIT_HDR + len, 8);
	void __iomem *buff = sm->ipc + r->buff;
	unsigned long flags;
	u8 hdr[S5XXX_SIT_HDR];
	u32 in, out;

	if (len == 0 || len > max)
		return -EMSGSIZE;

	spin_lock_irqsave(&sm->tx_lock, flags);

	in = readl(sm->ipc + r->head);
	out = readl(sm->ipc + r->tail);
	if (in >= r->size || out >= r->size) {
		spin_unlock_irqrestore(&sm->tx_lock, flags);
		dev_err_ratelimited(sm->dev, "txq ptr oob (in %#x out %#x)\n",
				    in, out);
		return -EIO;
	}
	if (s5xxx_circ_space(r->size, in, out) < flen) {
		spin_unlock_irqrestore(&sm->tx_lock, flags);
		dev_info_ratelimited(sm->dev,
			     "txq full: ch %#x len %u in %#x out %#x space %u\n",
			     ch, len, in, out, s5xxx_circ_space(r->size, in, out));
		/*
		 * The ring is holding a frame the CP has not taken, so the CP
		 * owes us the space.  Every further send now short-circuits
		 * here without reaching the doorbell below, so if the original
		 * SEND_* went missing -- a later ap2cp_msg write clobbered it,
		 * or the notification was simply lost -- nothing ever tells the
		 * CP to drain and the ring stays wedged for good.  Re-assert it
		 * on the way out so a retrying writer keeps nudging the CP.
		 */
		s5xxx_send_ipc_irq(sm, S5XXX_INT_VALID | r->int_flag);
		return full_err;
	}

	put_unaligned_le16(S5XXX_SIT_SYNC, hdr + 0);
	put_unaligned_le16((*frame_seq)++, hdr + 2);
	put_unaligned_le16(cfg, hdr + 4);
	put_unaligned_le16(S5XXX_SIT_HDR + len, hdr + 6);
	hdr[8] = ch;
	hdr[9] = ++*ch_seq;
	hdr[10] = 0;
	hdr[11] = 0;

	s5xxx_circ_write(buff, r->size, in, hdr, S5XXX_SIT_HDR);
	s5xxx_circ_write(buff, r->size, (in + S5XXX_SIT_HDR) % r->size,
			 data, len);
	/* the CP polls the head; order the payload ahead of the advance */
	dma_wmb();
	writel((in + flen) % r->size, sm->ipc + r->head);

	spin_unlock_irqrestore(&sm->tx_lock, flags);

	s5xxx_cap_tx(sm, ch, data, len);
	s5xxx_send_ipc_irq(sm, S5XXX_INT_VALID | r->int_flag);
	return 0;
}

/* AT / control channels on the NORM_RAW ring; also the boot handshake path. */
static int s5xxx_ipc_tx(struct s5xxx_modem *sm, u8 ch, const u8 *data, u32 len)
{
	return s5xxx_ring_tx(sm, &s5xxx_raw_txring, &sm->frame_seq, ch,
			     &sm->at_ch_seq, 2048 - S5XXX_SIT_HDR, data, len,
			     -EAGAIN, S5XXX_SIT_CFG_SINGLE);
}

static int s5xxx_wwan_start(struct wwan_port *port)
{
	return 0;
}

static void s5xxx_wwan_stop(struct wwan_port *port)
{
}

static int s5xxx_wwan_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_modem *sm = wwan_port_get_drvdata(port);
	int ret;

	if (!sm->online)
		return -ENODEV;
	ret = s5xxx_ipc_tx(sm, S5XXX_CH_AT, skb->data, skb->len);
	if (ret) {
		dev_info(sm->dev, "AT tx failed: %d\n", ret);
		return ret;
	}
	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops s5xxx_wwan_ops = {
	.start	= s5xxx_wwan_start,
	.stop	= s5xxx_wwan_stop,
	.tx	= s5xxx_wwan_tx,
};

/*
 * GNSS receiver codeload over the gnss_boot channel (RAW ch 0xf0).  Once the
 * firmware image is staged in the shared window, this command sequence starts
 * the receiver: init/power/reset, two "load" commands that tell the CP the
 * image geometry, and a short chip-config train.  The image is a whole file at
 * shared-window offset 0; the CP reads seg0 (the whole file) and seg1 (its
 * header) from there.  The sequence was recovered by replaying a stock capture
 * and is firmware-agnostic -- the only per-image values are the two load sizes,
 * derived here from the file.  Runtime aiding (SGEE) and the CHRE/CHPP data
 * session are left to user space over this port and /dev/gnssN.
 */
#define S5XXX_GNSS_INIT		0x0201
#define S5XXX_GNSS_POWER_ON	0x0202
#define S5XXX_GNSS_ASSERT_RESET	0x0203
#define S5XXX_GNSS_RELEASE_RESET 0x0204
#define S5XXX_GNSS_LOAD		0x0e05
#define S5XXX_GNSS_BLC		0x0e09

/* The receiver state an INIT reply carries in its first payload byte. */
#define S5XXX_GNSS_STATE_OFF		0
#define S5XXX_GNSS_STATE_RUNNING	1
#define S5XXX_GNSS_STATE_RESET		2

/* BLC pairs: start the staged image, and tear a running receiver down. */
#define s5xxx_gnss_blc_start(sm)	s5xxx_gnss_blc((sm), 0x00020020, 0x60000001)
#define s5xxx_gnss_blc_teardown(sm)	s5xxx_gnss_blc((sm), 0x01020000, 0)

/*
 * Smallest header block the configuration below fits in.  The s5300 packages a
 * 912-byte header and the s5400 a 960-byte one, and every field written here
 * lives below 0x390, so one set of offsets covers both.
 */
#define S5XXX_GNSS_HDR_MIN		0x390
#define S5XXX_GNSS_HDR_MAX		SZ_8K

struct s5xxx_gnss_load_cmd {
	__le16	opcode;
	__le32	addr;
	__le32	reserved;
	__le32	size;
} __packed;

/* One boot-channel command, sent and paced against the CP's reply. */
static int s5xxx_gnss_cmd(struct s5xxx_modem *sm, const void *cmd, u32 len)
{
	int ret;

	reinit_completion(&sm->gnss_rsp);
	ret = s5xxx_ring_tx(sm, &s5xxx_raw_txring, &sm->frame_seq,
			    S5XXX_CH_GNSS_BOOT, &sm->gnss_ch_seq,
			    2048 - S5XXX_SIT_HDR, cmd, len, -EAGAIN, S5XXX_SIT_CFG_SINGLE);
	if (ret)
		return ret;
	/* Wait for the reply so commands are paced as the receiver expects;
	 * a non-zero status is informational (some replies are not "ok").
	 */
	wait_for_completion_timeout(&sm->gnss_rsp, msecs_to_jiffies(2000));
	return 0;
}

static int s5xxx_gnss_op(struct s5xxx_modem *sm, u16 opcode)
{
	__le16 cmd = cpu_to_le16(opcode);

	return s5xxx_gnss_cmd(sm, &cmd, sizeof(cmd));
}

static int s5xxx_gnss_load(struct s5xxx_modem *sm, u32 addr, u32 size)
{
	struct s5xxx_gnss_load_cmd cmd = {
		.opcode	= cpu_to_le16(S5XXX_GNSS_LOAD),
		.addr	= cpu_to_le32(addr),
		.size	= cpu_to_le32(size),
	};

	return s5xxx_gnss_cmd(sm, &cmd, sizeof(cmd));
}

static int s5xxx_gnss_blc(struct s5xxx_modem *sm, u32 field0, u32 arg)
{
	struct { __le16 op; __le32 field0; __le32 arg; __le32 pad; } __packed cmd = {
		.op	= cpu_to_le16(S5XXX_GNSS_BLC),
		.field0	= cpu_to_le32(field0),
		.arg	= cpu_to_le32(arg),
	};

	return s5xxx_gnss_cmd(sm, &cmd, sizeof(cmd));
}

/*
 * The board configuration the stock GNSS daemon writes into the firmware header
 * before staging it, from /vendor/etc/gnss/gps.cfg.
 *
 * kepler.bin ships defaults that the daemon overwrites, so staging the image
 * unmodified leaves the receiver with no RF misc control and no crystal type.
 * It is then silent on both of its channels -- no CHPP reply and no diagnostic
 * output -- which is what a mainline boot produced before this.
 *
 * Offsets are into the header block, which begins at file offset 4 and whose
 * first word is the block length -- the same base the stock parser indexes
 * from, so these match chip_config_parser() in gnssd one for one.  Only the
 * MEMS and constellation words differ per board, and those come from the
 * variant.
 *
 * Recovered by reversing gnssd (it is not stripped): lal_chipcfg_generate()
 * copies a 956-byte template and calls chip_config_parser(), which maps 317
 * gps.cfg keys onto this block.  There is no product-model field in it, and
 * `Chip_Configuration_Customer` is absent from komodo's gps.cfg, so both are
 * left at their template values.
 */
/*
 * The receiver's configuration block, as the vendor's gps.cfg describes it.
 *
 * Every key gps.cfg sets that lands in this block is a property on the GNSS
 * node, so a board states its own values rather than having them compiled in.
 * @def is what the key is on the Pixel 9 family, used when the node is silent;
 * entries with no default are left at whatever the image shipped.
 *
 * Offsets are into the block, whose first word is its own length, so they are
 * four higher than the offsets the vendor's parser reports.  An entry that
 * would run past the end is skipped: the s5300's 912-byte block stops short of
 * the last three.
 */
struct s5xxx_gnss_cfg {
	const char	*prop;
	u16		off;
	u8		width;
	bool		optional;	/* no default; only write if present */
	u32		def;
};

static const struct s5xxx_gnss_cfg s5xxx_gnss_cfgs[] = {
	{ "samsung,rf-misc-ctrl",		0x00c, 4, false, 0x80008001 },
	{ "samsung,aiding-configuration",	0x018, 4, false, 0x00020046 },
	{ "samsung,mems-data-configuration",	0x01c, 4, true },
	{ "samsung,gnss-const-constraint",	0x20e, 2, true },
	{ "samsung,ref-clk-control",		0x233, 1, false, 0x24 },
	{ "samsung,scheduling-enabled",		0x23c, 4, false, 1 },
	{ "samsung,dcxo-crystal-type",		0x257, 1, false, 1 },
	{ "samsung,path-delay-gps-2fx-cm",	0x29a, 2, false, 12378 },
	{ "samsung,path-delay-bds-4fx-cm",	0x30e, 2, false, 168 },
	{ "samsung,path-delay-l5-20fx-cm",	0x31c, 4, false, 105902 },
	{ "samsung,mailbox-disabled",		0x325, 1, false, 0 },
	{ "samsung,vdr-high-end-distance",	0x340, 4, false, 200 },
	{ "samsung,vdr-low-end-distance",	0x344, 4, false, 200 },
	{ "samsung,vdr-high-end-time",		0x348, 4, false, 20 },
	{ "samsung,vdr-low-end-time",		0x34c, 4, false, 20 },
	{ "samsung,ubsan-opt",			0x37d, 1, false, 2 },
	{ "samsung,ntn-option",			0x380, 4, false, 2 },
	{ "samsung,spi-option",			0x384, 4, false, 0 },
	{ "samsung,timemark-option",		0x38c, 1, false, 1 },
	{ "samsung,hibernate-monitor-en",	0x3ba, 1, false, 1 },
	{ "samsung,custom-nav-options",		0x3bb, 1, false, 1 },
	{ "samsung,cn0-filter-mode",		0x3bc, 1, false, 1 },
};

static void s5xxx_gnss_cfg_put(u8 *hdr, const struct s5xxx_gnss_cfg *c, u32 v)
{
	switch (c->width) {
	case 1:
		hdr[c->off] = v;
		break;
	case 2:
		put_unaligned_le16(v, hdr + c->off);
		break;
	default:
		put_unaligned_le32(v, hdr + c->off);
		break;
	}
}

static void s5xxx_gnss_hdr_cfg(struct s5xxx_modem *sm, u8 *hdr, u32 len)
{
	struct device_node *np;
	u32 flags, set, clr, v;
	int i;

	np = of_parse_phandle(sm->dev->of_node, "samsung,gnss", 0);

	/*
	 * Baseline divergence.  Stock does not configure kepler.bin's embedded
	 * block at all: gnssd carries its own copy and stages that, so every
	 * field gps.cfg never mentions still ends up at that copy's value
	 * rather than the image's.  These seven are the only ones where the
	 * two baselines disagree, so write them to match what stock stages.
	 * They are not gps.cfg keys, which is why they are not properties.
	 */
	put_unaligned_le32(2500, hdr + 0x004);		/* RefClkUncertainty */
	put_unaligned_le32(460800, hdr + 0x010);	/* UartBaudRate */
	put_unaligned_le32(0x28242c22, hdr + 0x020);	/* IspTestConfig */
	put_unaligned_le16(100, hdr + 0x32c);		/* Codephase_bias_prenav */
	put_unaligned_le32(0, hdr + 0x334);		/* RficResetGpio */
	put_unaligned_le16(0, hdr + 0x33a);		/* dvfs_static_config */
	hdr[0x37c] = 0;					/* mems_accel_gyro_type */

	/* The two the modem rather than the board decides, unless asked. */
	put_unaligned_le32(sm->var->gnss_mems_cfg, hdr + 0x01c);
	put_unaligned_le16(sm->var->gnss_const_cfg, hdr + 0x20e);

	for (i = 0; i < ARRAY_SIZE(s5xxx_gnss_cfgs); i++) {
		const struct s5xxx_gnss_cfg *c = &s5xxx_gnss_cfgs[i];

		if (c->off + c->width > len)
			continue;
		if (np && !of_property_read_u32(np, c->prop, &v))
			s5xxx_gnss_cfg_put(hdr, c, v);
		else if (!c->optional)
			s5xxx_gnss_cfg_put(hdr, c, c->def);
	}

	/*
	 * The feature word is the one place a key cannot simply be stored: the
	 * five FeatureCfg keys are bits in a word the image ships non-zero, and
	 * the two baselines do not even agree on it (kepler.bin 0x832, the
	 * daemon's copy 0x830).  So it is set and cleared rather than written:
	 * bit 0 SDL bypass and bit 10 Android measurement corrections on, bit 1
	 * MTPL off, leaving DVS and DFS as the image has them.
	 */
	set = BIT(0) | BIT(10);
	clr = BIT(1);
	if (np) {
		of_property_read_u32(np, "samsung,feature-cfg-set", &set);
		of_property_read_u32(np, "samsung,feature-cfg-clear", &clr);
	}
	flags = get_unaligned_le32(hdr + 0x02c);
	put_unaligned_le32((flags & ~clr) | set, hdr + 0x02c);

	of_node_put(np);
}

/* The receiver state the last INIT reply reported: opcode, length, payload. */
static u8 s5xxx_gnss_state(struct s5xxx_modem *sm)
{
	return sm->gnss_rsp_len >= 3 ? sm->gnss_rsp_buf[2]
				     : S5XXX_GNSS_STATE_OFF;
}

/*
 * Run the codeload for @fw.  @hdr4 is the u32 at file offset 4 (the header
 * block size); @fw_size is the whole file size.
 */
static void s5xxx_gnss_codeload(struct s5xxx_modem *sm, const u8 *fw,
				u32 fw_size, u32 hdr4)
{
	void __iomem *win = sm->ipc + S5XXX_GNSS_FW_OFFSET;
	u8 *hdr;
	u8 state;
	int i;

	hdr = kmemdup(fw + 4, hdr4, GFP_KERNEL);
	if (!hdr)
		return;
	s5xxx_gnss_hdr_cfg(sm, hdr, hdr4);

	for (i = 0; i < 3; i++)
		s5xxx_gnss_op(sm, S5XXX_GNSS_INIT);
	state = s5xxx_gnss_state(sm);

	/*
	 * The start path branches on that state, and getting it wrong is not
	 * recoverable: POWER_ON sent to a receiver that is already reset wedges
	 * it until the CP itself is rebooted.  A running receiver is torn down
	 * rather than powered on, and one that is already reset is staged to
	 * straight away.
	 */
	if (state == S5XXX_GNSS_STATE_RUNNING) {
		s5xxx_gnss_blc_teardown(sm);
		s5xxx_gnss_op(sm, S5XXX_GNSS_ASSERT_RESET);
		s5xxx_gnss_op(sm, S5XXX_GNSS_RELEASE_RESET);
		s5xxx_gnss_op(sm, S5XXX_GNSS_INIT);
		state = s5xxx_gnss_state(sm);
		if (state != S5XXX_GNSS_STATE_RESET)
			dev_warn(sm->dev, "GNSS state %u after reset, expected %u\n",
				 state, S5XXX_GNSS_STATE_RESET);
	} else if (state != S5XXX_GNSS_STATE_RESET) {
		s5xxx_gnss_op(sm, S5XXX_GNSS_POWER_ON);
		s5xxx_gnss_op(sm, S5XXX_GNSS_ASSERT_RESET);
		s5xxx_gnss_op(sm, S5XXX_GNSS_RELEASE_RESET);
	}

	/*
	 * Stage and describe, twice.  The second pass puts the configured header
	 * block at the window's base with the image's leading magic dropped;
	 * without it the window is not what the stock stack leaves behind.
	 */
	memcpy_toio(win, fw, fw_size);
	s5xxx_gnss_load(sm, 0, fw_size);
	memcpy_toio(win, hdr, hdr4);
	s5xxx_gnss_load(sm, 4, hdr4);

	/* Start the image, then the status reads that follow it in stock. */
	s5xxx_gnss_blc_start(sm);
	for (i = 0; i < 2; i++) {
		s5xxx_gnss_blc(sm, 0x00240000, 0);
		s5xxx_gnss_blc(sm, 0x00230000, 0);
		s5xxx_gnss_blc(sm, 0x00230000, 0);
	}
	kfree(hdr);
}

/*
 * gnss_boot char port (RAW ch 0xf0).  After the in-kernel codeload has started
 * the receiver, this exposes the channel raw so user space can drive the
 * runtime side; the CP's replies arrive as port reads.  The aiding upload is
 * not here -- it goes up the dump channel (gnss1) -- but the session control
 * the receiver expects after boot is.
 */
static int s5xxx_gnss_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_modem *sm = wwan_port_get_drvdata(port);
	int ret;

	if (!sm->online)
		return -ENODEV;
	ret = s5xxx_ring_tx(sm, &s5xxx_raw_txring, &sm->frame_seq,
			    S5XXX_CH_GNSS_BOOT, &sm->gnss_ch_seq,
			    2048 - S5XXX_SIT_HDR, skb->data, skb->len,
			    -EAGAIN, S5XXX_SIT_CFG_SINGLE);
	if (ret)
		return ret;
	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops s5xxx_gnss_ops = {
	.start	= s5xxx_wwan_start,
	.stop	= s5xxx_wwan_stop,
	.tx	= s5xxx_gnss_tx,
};

/* The dump channel's uplink: the encrypted SGEE aiding the receiver asks for. */
static int s5xxx_gnss_dump_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_modem *sm = wwan_port_get_drvdata(port);
	int ret;

	if (!sm->online)
		return -ENODEV;
	ret = s5xxx_ring_tx(sm, &s5xxx_raw_txring, &sm->frame_seq,
			    S5XXX_CH_GNSS_DUMP, &sm->gnss_dump_ch_seq,
			    S5XXX_GNSS_DUMP_MAX - S5XXX_SIT_HDR,
			    skb->data, skb->len, -EAGAIN, S5XXX_SIT_CFG_SINGLE);
	if (ret)
		return ret;
	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops s5xxx_gnss_dump_ops = {
	.start	= s5xxx_wwan_start,
	.stop	= s5xxx_wwan_stop,
	.tx	= s5xxx_gnss_dump_tx,
};

/* Free space (bytes) in the FMT txq; 0 if the CP left the pointers corrupt. */
static u32 s5xxx_fmt_txq_space(struct s5xxx_modem *sm)
{
	u32 in = readl(sm->ipc + S5XXX_FMT_TXQ_HEAD);
	u32 out = readl(sm->ipc + S5XXX_FMT_TXQ_TAIL);

	if (in >= S5XXX_FMT_TXQ_SIZE || out >= S5XXX_FMT_TXQ_SIZE)
		return 0;
	return s5xxx_circ_space(S5XXX_FMT_TXQ_SIZE, in, out);
}

/* One writer waiting for room on the FMT ring.  Lives on the writer's stack. */
struct s5xxx_fmt_waiter {
	struct list_head	node;
	u32			need;	/* bytes of ring the frame needs */
};

/* Nobody waiting, so a frame that fits can go straight out. */
static bool s5xxx_fmt_tx_queue_idle(struct s5xxx_modem *sm)
{
	unsigned long flags;
	bool idle;

	spin_lock_irqsave(&sm->fmt_tx_queue_lock, flags);
	idle = list_empty(&sm->fmt_tx_queue);
	spin_unlock_irqrestore(&sm->fmt_tx_queue_lock, flags);
	return idle;
}

static void s5xxx_fmt_tx_queue_add(struct s5xxx_modem *sm,
				   struct s5xxx_fmt_waiter *w, u32 need)
{
	unsigned long flags;

	w->need = need;
	spin_lock_irqsave(&sm->fmt_tx_queue_lock, flags);
	list_add_tail(&w->node, &sm->fmt_tx_queue);
	spin_unlock_irqrestore(&sm->fmt_tx_queue_lock, flags);
}

/*
 * Leave the queue, whether the frame went out or was given up on.  A waiter is
 * on a list and not holding a ticket, so abandoning the wait from anywhere in
 * the queue leaves no hole for the writers behind it.
 */
static void s5xxx_fmt_tx_queue_del(struct s5xxx_modem *sm,
				   struct s5xxx_fmt_waiter *w)
{
	unsigned long flags;

	spin_lock_irqsave(&sm->fmt_tx_queue_lock, flags);
	list_del(&w->node);
	spin_unlock_irqrestore(&sm->fmt_tx_queue_lock, flags);
	wake_up_all(&sm->fmt_tx_wq);	/* the next writer's turn */
}

/* First in the queue: the only writer allowed to claim ring space. */
static bool s5xxx_fmt_tx_turn(struct s5xxx_modem *sm,
			      struct s5xxx_fmt_waiter *w)
{
	unsigned long flags;
	bool first;

	spin_lock_irqsave(&sm->fmt_tx_queue_lock, flags);
	first = list_first_entry(&sm->fmt_tx_queue,
				 struct s5xxx_fmt_waiter, node) == w;
	spin_unlock_irqrestore(&sm->fmt_tx_queue_lock, flags);
	return first;
}

/* What the waiter sleeps on: its turn, with the room it asked for. */
static bool s5xxx_fmt_tx_ready(struct s5xxx_modem *sm,
			       struct s5xxx_fmt_waiter *w)
{
	return s5xxx_fmt_tx_turn(sm, w) && s5xxx_fmt_txq_space(sm) >= w->need;
}

/*
 * Frame one app message onto the FMT ring (SIT control plane at ch 0xF5 or the
 * oem/GEMS chardev at ch 0x82) and signal the CP (ap2cp_msg SEND_FMT + doorbell).
 * Both post-ONLINE FMT writers funnel through here, so the txq head RMW and the
 * shared fmt_frame_seq are serialised by tx_lock (shared with the RAW producers);
 * each caller owns its @ch_seq.  Returns -EBUSY on a full ring so the oem writer
 * can wait for space and retry; the SIT port just propagates it.
 */
static int s5xxx_fmt_ring_tx(struct s5xxx_modem *sm, u8 ch, u8 *ch_seq,
			     u32 max, const u8 *data, u32 len, u16 cfg)
{
	int ret;

	if (!READ_ONCE(sm->online))
		return -ENODEV;
	ret = s5xxx_ring_tx(sm, &s5xxx_fmt_txring, &sm->fmt_frame_seq, ch,
			    ch_seq, max, data, len, -EBUSY, cfg);
	if (!ret)
		s5xxx_fmt_mark_busy(sm);	/* keep the link up during the transfer */
	return ret;
}

/*
 * One link frame onto the FMT ring, waiting out a full ring in turn.
 *
 * The CP advances the FMT tail without an MSI, so a sleep that only ends on
 * the interrupt can sleep straight through the drain and fail a write that
 * would have gone through.  Poll instead, and let every retry go back through
 * s5xxx_fmt_ring_tx() so the full-ring path re-asserts SEND_FMT each time.
 *
 * A frame that does not fit joins the admission queue and only reaches for the
 * ring at the front of it.  That is what guarantees forward progress for a
 * frame the size of the ring: with everyone else queued behind, the CP's next
 * drain empties the ring instead of refilling it, so the frame goes out.  The
 * timeout is therefore measured from reaching the front, not from arrival -- a
 * frame that waited its turn still gets its full look at an empty ring.
 *
 * @interruptible is false for the fragments after the first of a split
 * message, which cannot be abandoned half-sent.
 */
static int s5xxx_fmt_tx_frame(struct s5xxx_modem *sm, u8 ch, u8 *ch_seq,
			      u16 cfg, const u8 *data, u32 len,
			      bool interruptible)
{
	u32 needed = round_up(S5XXX_SIT_HDR + len, 8);
	struct s5xxx_fmt_waiter w;
	unsigned long deadline = 0;
	int ret;

	/* Nobody is waiting, so there is nobody to get ahead of. */
	if (s5xxx_fmt_tx_queue_idle(sm)) {
		ret = s5xxx_fmt_ring_tx(sm, ch, ch_seq, S5XXX_FMT_MAX, data,
					len, cfg);
		if (ret != -EBUSY)
			return ret;
	}

	s5xxx_fmt_tx_queue_add(sm, &w, needed);
	for (;;) {
		if (s5xxx_fmt_tx_turn(sm, &w)) {
			if (!deadline)
				deadline = jiffies +
					msecs_to_jiffies(S5XXX_FMT_TX_TIMEOUT_MS);
			ret = s5xxx_fmt_ring_tx(sm, ch, ch_seq, S5XXX_FMT_MAX,
						data, len, cfg);
			if (ret != -EBUSY)
				break;
			if (time_after_eq(jiffies, deadline)) {
				ret = -ETIMEDOUT;
				break;
			}
		}
		if (interruptible) {
			ret = wait_event_interruptible_timeout(sm->fmt_tx_wq,
					s5xxx_fmt_tx_ready(sm, &w),
					msecs_to_jiffies(S5XXX_FMT_TX_POLL_MS));
			if (ret < 0)
				break;
		} else {
			wait_event_timeout(sm->fmt_tx_wq,
					   s5xxx_fmt_tx_ready(sm, &w),
					   msecs_to_jiffies(S5XXX_FMT_TX_POLL_MS));
		}
		ret = -EBUSY;
	}
	s5xxx_fmt_tx_queue_del(sm, &w);
	return ret;
}

/*
 * One app message onto the FMT ring.
 *
 * @single_max is the most this channel puts in one frame; beyond it the message
 * is split.  The SIT control channels pass S5XXX_FMT_MAX, so a message goes
 * whole whenever it fits the ring -- that CP is validated against exactly that
 * and comes apart when handed fragments instead.  The oem channels pass
 * S5XXX_FMT_FRAME_PAYLOAD, because stock fragments there and the CP re-reads
 * for ever if it does not.  Both are measured, not chosen; see the
 * S5XXX_SIT_CFG_MULTI_START comment.
 *
 * A signal part way through a split message cannot abort the write -- user
 * space would resend from the first fragment while the CP still held the
 * abandoned half -- so only the wait before the first fragment is
 * interruptible, and the fragments of one message are kept together by
 * @msg_lock.
 */
static int s5xxx_fmt_tx_msg(struct s5xxx_modem *sm, struct mutex *msg_lock,
			    u8 *frag_id, u8 ch, u8 *ch_seq, const u8 *data,
			    u32 len, u32 single_max)
{
	u32 frags, i, sent, flen, left;
	u16 cfg;
	u8 id;
	int ret = 0;

	if (!len)
		return -EINVAL;
	if (len > S5XXX_FMT_MSG_MAX)
		return -EMSGSIZE;

	/*
	 * @msg_lock covers the whole send, single frame or split, so a channel
	 * holds at most one place in the ring's admission queue and cannot push
	 * another channel's frame back by flooding it.  A split message needs
	 * the lock anyway, to keep its fragments together.
	 */
	if (mutex_lock_interruptible(msg_lock))
		return -ERESTARTSYS;

	if (len <= single_max) {
		ret = s5xxx_fmt_tx_frame(sm, ch, ch_seq, S5XXX_SIT_CFG_SINGLE,
					 data, len, true);
		goto out;
	}

	frags = DIV_ROUND_UP(len, S5XXX_FMT_FRAME_PAYLOAD);
	id = (++*frag_id) & S5XXX_SIT_CFG_MULTI_ID_MAX;

	for (i = 0, sent = 0, flen = 0; i < frags; i++, sent += flen) {
		flen = min_t(u32, len - sent, S5XXX_FMT_FRAME_PAYLOAD);
		left = frags - i - 1;
		/*
		 * Downstream marks every fragment but the last with START and
		 * the number still to come, and only the last with LAST; the
		 * receiver accumulates per id until it sees LAST.
		 */
		if (left)
			cfg = S5XXX_SIT_CFG_MULTI_START |
			      (id << S5XXX_SIT_CFG_MULTI_ID_SHIFT) | left;
		else
			cfg = S5XXX_SIT_CFG_MULTI_LAST |
			      (id << S5XXX_SIT_CFG_MULTI_ID_SHIFT);
		ret = s5xxx_fmt_tx_frame(sm, ch, ch_seq, cfg, data + sent, flen,
					 i == 0);
		if (ret)
			break;
	}

out:
	mutex_unlock(msg_lock);
	return ret;
}

static int s5xxx_ctrl_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_sit_ch *sc = wwan_port_get_drvdata(port);
	int ret;

	/*
	 * Block on a full FMT ring rather than returning -EBUSY: MM bursts the
	 * SET_DATA_PROFILE / SET_INITIAL_ATTACH_APN / SETUP_DATA_CALL frames
	 * back-to-back and the shallow FMT txq fills, which surfaced as
	 * "Sending command failed: Device or resource busy" on connect.
	 */
	ret = s5xxx_fmt_tx_msg(sc->sm, &sc->tx_msg_lock, &sc->tx_frag_id,
			       sc->ch, &sc->ch_seq, skb->data, skb->len,
			       S5XXX_FMT_MAX);
	if (ret)
		return ret;
	consume_skb(skb);
	return 0;
}

/*
 * A reader on any SIT control port is what the deferred INIT_END waits for: it
 * is the port the CP's own requests arrive on, and the one a RIL opens first.
 */
static int s5xxx_ctrl_start(struct wwan_port *port)
{
	struct s5xxx_sit_ch *sc = wwan_port_get_drvdata(port);

	complete_all(&sc->sm->cp_release);
	return s5xxx_wwan_start(port);
}

static const struct wwan_port_ops s5xxx_ctrl_ops = {
	.start	= s5xxx_ctrl_start,
	.stop	= s5xxx_wwan_stop,
	.tx	= s5xxx_ctrl_tx,
};

/* --- generic channel chardev (oem_ipc1 today) ---------------------------- */

/*
 * OEM/GEMS (ch 0x82) TX.  One write() is one app message that fills at most one
 * FMT ring slot; a full ring maps to -EAGAIN.  The WWAN core hands the whole
 * message as a single linear skb (default frag_len) and takes ownership only on
 * success, so consume the skb when the send lands and return the error (the core
 * frees it) otherwise -- the same contract as s5xxx_wwan_tx().
 */
static int s5xxx_oem_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_oem_ch *oc = wwan_port_get_drvdata(port);
	struct s5xxx_modem *sm = oc->sm;
	int ret;

	if (!sm->online)
		return -ENODEV;
	/*
	 * A message too large for one frame has to be split, and a split one
	 * cannot be abandoned half-sent, so it belongs on the blocking path
	 * only -- see s5xxx_fmt_tx_msg().  One frame here is the oem channels'
	 * own ceiling, not the ring's.
	 */
	if (skb->len > S5XXX_FMT_FRAME_PAYLOAD)
		return -EMSGSIZE;

	/*
	 * Non-blocking, so it cannot take a place in the admission queue -- but
	 * it must not step over one either, or it is the barging that starves a
	 * ring-sized frame.  Queue occupied is -EAGAIN, same as a full ring.
	 */
	if (!s5xxx_fmt_tx_queue_idle(sm))
		return -EAGAIN;
	ret = s5xxx_fmt_ring_tx(sm, oc->ch, &oc->ch_seq,
				S5XXX_FMT_FRAME_PAYLOAD, skb->data, skb->len,
				S5XXX_SIT_CFG_SINGLE);
	if (ret == -EBUSY)
		return -EAGAIN;
	if (ret)
		return ret;
	consume_skb(skb);
	return 0;
}

/*
 * Blocking TX: on a full ring block until the CP drains it (fmt_tx_wq, woken
 * from the IRQ handler) rather than dropping the frame.  The retry overwrites
 * @ret with the next send's status, so a positive wait return never leaks out.
 */
static int s5xxx_oem_tx_blocking(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_oem_ch *oc = wwan_port_get_drvdata(port);
	struct s5xxx_modem *sm = oc->sm;
	int ret;

	if (!sm->online)
		return -ENODEV;

	/*
	 * Waits for the CP to drain rather than dropping the frame.  The CP
	 * asserts over an unanswered request on these channels, so a frame that
	 * can still be delivered late is always worth more than an error.
	 */
	ret = s5xxx_fmt_tx_msg(sm, &oc->tx_msg_lock, &oc->tx_frag_id, oc->ch,
			       &oc->ch_seq, skb->data, skb->len,
			       S5XXX_FMT_FRAME_PAYLOAD);
	if (ret)
		return ret;
	consume_skb(skb);
	return 0;
}

static struct s5xxx_sit_ch *s5xxx_sit_lookup(struct s5xxx_modem *sm, u8 ch)
{
	int i;

	for (i = 0; i < S5XXX_SIT_PORTS; i++)
		if (sm->sit[i].ch == ch)
			return &sm->sit[i];
	return NULL;
}

static struct s5xxx_oem_ch *s5xxx_oem_lookup(struct s5xxx_modem *sm, u8 ch)
{
	int i;

	for (i = 0; i < S5XXX_OEM_PORTS; i++)
		if (sm->oem[i].ch == ch)
			return &sm->oem[i];
	return NULL;
}

static struct s5xxx_oem_ch *s5xxx_raw_lookup(struct s5xxx_modem *sm, u8 ch)
{
	int i;

	for (i = 0; i < S5XXX_RAW_PORTS; i++)
		if (sm->raw[i].ch == ch)
			return &sm->raw[i];
	return NULL;
}

/*
 * The NORM_RAW-ring char channels.  Same frame shape as the FMT ones, different
 * ring, and each keeps its own channel sequence -- the link header counts per
 * channel, not per ring.  Capped like RFS, the other raw char channel.
 */
static int s5xxx_raw_port_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_oem_ch *rc = wwan_port_get_drvdata(port);
	struct s5xxx_modem *sm = rc->sm;
	int ret;

	if (!sm->online)
		return -ENODEV;
	if (skb->len > S5XXX_RFS_MAX)
		return -EMSGSIZE;

	ret = s5xxx_ring_tx(sm, &s5xxx_raw_txring, &sm->frame_seq, rc->ch,
			    &rc->ch_seq, S5XXX_RFS_MAX, skb->data, skb->len,
			    -EAGAIN, S5XXX_SIT_CFG_SINGLE);
	if (ret)
		return ret;
	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops s5xxx_raw_port_ops = {
	.start	= s5xxx_wwan_start,
	.stop	= s5xxx_wwan_stop,
	.tx	= s5xxx_raw_port_tx,
};

static const struct wwan_port_ops s5xxx_oem_ops = {
	.start		= s5xxx_wwan_start,
	.stop		= s5xxx_wwan_stop,
	.tx		= s5xxx_oem_tx,
	.tx_blocking	= s5xxx_oem_tx_blocking,
};

/* RFS file channel (ch 0x29) on the NORM_RAW ring, its own per-channel seq. */
static int s5xxx_rfs_tx(struct s5xxx_modem *sm, const u8 *data, u32 len)
{
	return s5xxx_ring_tx(sm, &s5xxx_raw_txring, &sm->frame_seq, S5XXX_CH_RFS,
			     &sm->rfs_ch_seq, S5XXX_RFS_MAX, data, len,
			     -EAGAIN, S5XXX_SIT_CFG_SINGLE);
}

static int s5xxx_rfs_port_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct s5xxx_modem *sm = wwan_port_get_drvdata(port);
	int ret;

	if (!sm->online)
		return -ENODEV;
	ret = s5xxx_rfs_tx(sm, skb->data, skb->len);
	if (ret)
		return ret;
	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops s5xxx_rfs_ops = {
	.start	= s5xxx_wwan_start,
	.stop	= s5xxx_wwan_stop,
	.tx	= s5xxx_rfs_port_tx,
};


/*
 * Drain the NORM_RAW rx ring and demux each 12-byte-framed message on its header
 * channel id: the RFS file channel (ch 0x29) goes to the RFS port, umts_router
 * AT (ch 0x15) to the AT port; other channels are dropped.  If the CP asked for
 * a receive ack on ANY runtime raw frame (REQ_ACK_RAW) -- RFS or AT -- answer
 * with RES_ACK_RAW like the FMT path; the AT channel needs its receive ack as
 * much as RFS or the CP's AT response flow stalls.  Runs from the hard IRQ
 * (@intval is the cp2ap_msg sampled there; skbs GFP_ATOMIC), and bounds the
 * alloc against a corrupt CP length.
 */
/*
 * The netdev carrying PDP channel @ch, or NULL if @ch is not a data channel or
 * its interface does not exist.  READ_ONCE because the DL drain and the raw-ring
 * fallback both run in the hard IRQ, against s5xxx_online() publishing them.
 */
static struct net_device *s5xxx_pdp_ndev(struct s5xxx_modem *sm, u8 ch)
{
	if (ch < S5XXX_CH_PDP_FIRST || ch > S5XXX_PDP_CH_LAST)
		return NULL;
	return READ_ONCE(sm->ndev[ch - S5XXX_CH_PDP_FIRST]);
}

static void s5xxx_drain_raw_rxq(struct s5xxx_modem *sm, u32 intval)
{
	void __iomem *buff = sm->ipc + S5XXX_RAW_RXQ_BUFF;
	bool had_raw = false;
	u32 in, out;

	in = readl(sm->ipc + S5XXX_RAW_RXQ_HEAD);
	out = readl(sm->ipc + S5XXX_RAW_RXQ_TAIL);
	if (in >= S5XXX_RAW_RXQ_SIZE || out >= S5XXX_RAW_RXQ_SIZE) {
		dev_err_ratelimited(sm->dev, "raw rxq ptr oob (in %#x out %#x)\n",
				    in, out);
		return;
	}

	while (in != out) {
		u32 usage = s5xxx_circ_usage(S5XXX_RAW_RXQ_SIZE, in, out);
		u8 hdr[S5XXX_SIT_HDR];
		struct net_device *pdp;
		struct wwan_port *port;
		u32 flen, total, plen, max;
		u8 ch;

		if (usage < S5XXX_SIT_HDR)
			break;
		s5xxx_circ_read(hdr, buff, S5XXX_RAW_RXQ_SIZE, out, S5XXX_SIT_HDR);
		if (get_unaligned_le16(hdr) != S5XXX_SIT_SYNC) {
			dev_err_ratelimited(sm->dev, "raw rx bad sync %#x; flushing\n",
					    get_unaligned_le16(hdr));
			out = in;
			break;
		}
		flen = get_unaligned_le16(hdr + 6);	/* header + payload */
		total = ALIGN(flen, 8);
		if (flen < S5XXX_SIT_HDR || total > usage)
			break;			/* partial frame; wait for more */
		ch = hdr[8];
		plen = flen - S5XXX_SIT_HDR;
		s5xxx_cap_rx(sm, ch, buff, S5XXX_RAW_RXQ_SIZE,
			     (out + S5XXX_SIT_HDR) % S5XXX_RAW_RXQ_SIZE, plen);
		pdp = s5xxx_pdp_ndev(sm, ch);

		if (ch == S5XXX_CH_RFS) {
			had_raw = true;
			/*
			 * User space owns this protocol.  It has to: the CP writes
			 * its NV back over this channel and a driver cannot write
			 * files, and it pulls its carrier configuration over it as
			 * ordinary paths, which is policy the kernel has no business
			 * resolving.  The driver is transport only, like the OEM and
			 * GNSS channels.
			 *
			 * With no daemon listening the frames are dropped and the CP
			 * stalls its IPC, the same way it would for any other port
			 * nothing has opened.
			 */
			port = sm->rfs_port;
			max = S5XXX_RFS_MAX;
		} else if (ch == S5XXX_CH_AT) {
			port = sm->at_port;
			max = SZ_2K;
			had_raw = true;
		} else if (ch == S5XXX_CH_GNSS_BOOT) {
			had_raw = true;
			if (sm->gnss_port && !READ_ONCE(sm->gnss_codeload_active)) {
				/* Runtime: the channel belongs to user space. */
				port = sm->gnss_port;
				max = SZ_2K;
			} else {
				/* Boot: hand the reply to the in-kernel codeload. */
				u32 n = min_t(u32, plen,
					      sizeof(sm->gnss_rsp_buf));

				if (n) {
					s5xxx_circ_read(sm->gnss_rsp_buf, buff,
							S5XXX_RAW_RXQ_SIZE,
							(out + S5XXX_SIT_HDR) %
								S5XXX_RAW_RXQ_SIZE,
							n);
					sm->gnss_rsp_len = n;
					complete(&sm->gnss_rsp);
				}
				port = NULL;
				max = 0;
			}
		} else if (ch == S5XXX_CH_GNSS_DUMP) {
			port = sm->gnss_dump_port;
			max = S5XXX_GNSS_DUMP_MAX;
			had_raw = true;
		} else if (pdp) {
			/*
			 * PS data on the legacy ring rather than on pktproc.
			 * The CP uses this path for some contexts, and
			 * downstream's rx_multi_pdp accepts these channels here
			 * too; without it the packets are dropped as an unknown
			 * channel while the interface looks up and idle.
			 */
			had_raw = true;
			if (plen) {
				struct sk_buff *skb = netdev_alloc_skb(pdp, plen);

				if (skb) {
					s5xxx_circ_read(skb_put(skb, plen), buff,
							S5XXX_RAW_RXQ_SIZE,
							(out + S5XXX_SIT_HDR) %
								S5XXX_RAW_RXQ_SIZE,
							plen);
					skb->protocol =
						htons((skb->data[0] >> 4) == 6 ?
						      ETH_P_IPV6 : ETH_P_IP);
					skb_reset_mac_header(skb);
					skb_reset_network_header(skb);
					pdp->stats.rx_packets++;
					pdp->stats.rx_bytes += plen;
					netif_rx(skb);
				} else {
					pdp->stats.rx_dropped++;
				}
			}
			port = NULL;
			max = 0;
		} else if (s5xxx_raw_lookup(sm, ch)) {
			/*
			 * The other raw char channels downstream publishes --
			 * dm0, loopback, rcs1, wfc1, oem_test.  Transport only,
			 * like the OEM ones.
			 */
			struct s5xxx_oem_ch *rc = s5xxx_raw_lookup(sm, ch);

			had_raw = true;
			port = rc->port;
			max = S5XXX_RFS_MAX;
		} else {
			/*
			 * Nothing claims this channel.  Say so once in a while:
			 * a CP that is told something about the AP it does not
			 * get back -- a second SIM, say -- starts using channels
			 * this driver never published, and a silent drop here
			 * looks like a CP fault rather than a missing port.
			 */
			dev_warn_ratelimited(sm->dev,
					     "raw rx: no port for ch %#x payload %u\n",
					     ch, plen);
			port = NULL;
			max = 0;
		}

		if (port && plen && plen <= max) {
			struct sk_buff *skb = alloc_skb(plen, GFP_ATOMIC);

			if (skb) {
				s5xxx_circ_read(skb_put(skb, plen), buff,
						S5XXX_RAW_RXQ_SIZE,
						(out + S5XXX_SIT_HDR) %
							S5XXX_RAW_RXQ_SIZE, plen);
				wwan_port_rx(port, skb);
			} else {
				dev_warn_ratelimited(sm->dev,
						     "raw rx drop ch %#x payload %u\n",
						     ch, plen);
			}
		}
		out = (out + total) % S5XXX_RAW_RXQ_SIZE;
	}

	/* order the payload reads ahead of the tail advance the CP watches */
	dma_wmb();
	writel(out, sm->ipc + S5XXX_RAW_RXQ_TAIL);

	if (had_raw && (intval & S5XXX_INT_REQ_ACK_RAW))
		s5xxx_send_ipc_irq(sm, S5XXX_INT_VALID | S5XXX_INT_RES_ACK_RAW);
}

/*
 * Copy one channel frame's payload out of the FMT ring into an skb and queue it
 * for the chardev's reader (runs in the drain, hard IRQ: GFP_ATOMIC).  @out is
 * the byte offset of the frame's link header; the payload starts one header in.
 * The backlog is bounded so a daemon that never opens the node cannot exhaust
 * memory -- excess frames are dropped (a draining daemon never hits this).
 */
/*
 * Copy one FMT payload (its link header already parsed) out of the rxq ring into
 * an skb and hand it to @port.  Runs in the MSI hard-IRQ, so GFP_ATOMIC; a drop
 * on OOM is harmless (the CP re-requests).  The WWAN core owns rxq backpressure.
 */
/*
 * One FMT frame for a channel that has a reader.
 *
 * A SINGLE frame is a whole message and goes straight up.  Anything else is a
 * fragment: copy it into the message its id is building and hand that up when
 * the final one arrives.  Like downstream's gather_multi_frame_sit() this
 * accumulates per id until LAST rather than trusting the countdown, which is
 * only used to size the buffer; every way the stream can be wrong ends in a
 * dropped message and a log line, never a partial one delivered as whole.
 * The one case neither this nor downstream can see is a message whose first
 * fragment was missed, which is indistinguishable from a message starting.
 *
 * Runs in the hard IRQ, serialised with the rest of the drain and with the
 * reset in s5xxx_init_ipc_queues() by being on the same handler.
 */
static void s5xxx_fmt_rx_frame(struct s5xxx_modem *sm, struct s5xxx_fmt_rx *rx,
			       struct wwan_port *port, void __iomem *buff,
			       u32 out, u32 plen, u16 cfg, u8 ch)
{
	u32 off = (out + S5XXX_SIT_HDR) % S5XXX_FMT_RXQ_SIZE;
	struct s5xxx_fmt_asm *as;
	struct sk_buff *skb;
	bool last;
	u8 id;

	if (!rx || (cfg & S5XXX_SIT_CFG_SINGLE) == S5XXX_SIT_CFG_SINGLE) {
		if (!plen)
			return;
		skb = alloc_skb(plen, GFP_ATOMIC);
		if (!skb)
			return;
		s5xxx_circ_read(skb_put(skb, plen), buff, S5XXX_FMT_RXQ_SIZE,
				off, plen);
		wwan_port_rx(port, skb);
		return;
	}

	id = (cfg & S5XXX_SIT_CFG_MULTI_ID_MASK) >> S5XXX_SIT_CFG_MULTI_ID_SHIFT;
	last = cfg & S5XXX_SIT_CFG_MULTI_LAST;
	as = &rx->slot[id];

	if (as->drop) {
		as->drop = !last;	/* this id is usable again after LAST */
		return;
	}

	if (!as->skb) {
		u32 frags, want;

		if (last) {
			dev_warn_ratelimited(sm->dev,
				"fmt rx ch %#x id %u: final fragment with nothing assembling; dropped\n",
				ch, id);
			return;
		}
		frags = (cfg & S5XXX_SIT_CFG_MULTI_LEFT) + 1;
		want = frags * max_t(u32, plen, S5XXX_FMT_FRAME_PAYLOAD);
		if (want > S5XXX_FMT_RX_MSG_MAX) {
			dev_warn_ratelimited(sm->dev,
				"fmt rx ch %#x id %u: message of up to %u bytes over the %u cap; dropped\n",
				ch, id, want, (u32)S5XXX_FMT_RX_MSG_MAX);
			as->drop = true;
			return;
		}
		as->skb = alloc_skb(want, GFP_ATOMIC);
		if (!as->skb) {
			dev_warn_ratelimited(sm->dev,
				"fmt rx ch %#x id %u: cannot buffer %u bytes; dropped\n",
				ch, id, want);
			as->drop = true;
			return;
		}
	}

	if (plen > (u32)skb_tailroom(as->skb)) {
		dev_warn_ratelimited(sm->dev,
			"fmt rx ch %#x id %u: fragment of %u over %u left; dropped\n",
			ch, id, plen, (u32)skb_tailroom(as->skb));
		kfree_skb(as->skb);
		as->skb = NULL;
		as->drop = !last;
		return;
	}
	s5xxx_circ_read(skb_put(as->skb, plen), buff, S5XXX_FMT_RXQ_SIZE, off,
			plen);

	if (last) {
		skb = as->skb;
		as->skb = NULL;
		wwan_port_rx(port, skb);
	}
}

/*
 * Drain formatted IPC frames the CP left on the FMT rxq.  The CP routes several
 * IPC_FMT channels through this ring; ch 0xF5 is the SIT control port
 * (WWAN_PORT_SIT) and ch 0x82 is oem_ipc1 (/dev/umts_oem1).  Consume every frame
 * so the ring cannot stall, delivering 0xF5 to the SIT port and 0x82 to the oem
 * chardev and dropping the rest.  If the CP asked for a receive ack (REQ_ACK_FMT
 * in @intval, sampled in the hard IRQ), confirm with RES_ACK_FMT after advancing
 * the tail; the CP gates its secondary channels on that round-trip.  skbs are
 * GFP_ATOMIC.
 */
static void s5xxx_drain_fmt_rxq(struct s5xxx_modem *sm, u32 intval)
{
	void __iomem *buff = sm->ipc + S5XXX_FMT_RXQ_BUFF;
	bool had_data;
	u32 in, out;

	in = readl(sm->ipc + S5XXX_FMT_RXQ_HEAD);
	out = readl(sm->ipc + S5XXX_FMT_RXQ_TAIL);
	if (in >= S5XXX_FMT_RXQ_SIZE || out >= S5XXX_FMT_RXQ_SIZE) {
		dev_err_ratelimited(sm->dev, "fmt rxq ptr oob (in %#x out %#x)\n",
				    in, out);
		return;
	}
	had_data = (in != out);

	while (in != out) {
		u32 usage = s5xxx_circ_usage(S5XXX_FMT_RXQ_SIZE, in, out);
		struct s5xxx_oem_ch *oc;
		struct s5xxx_sit_ch *sc;
		u8 hdr[S5XXX_SIT_HDR];
		u32 flen, total, plen;
		u16 cfg;

		if (usage < S5XXX_SIT_HDR)
			break;
		s5xxx_circ_read(hdr, buff, S5XXX_FMT_RXQ_SIZE, out, S5XXX_SIT_HDR);
		if (get_unaligned_le16(hdr) != S5XXX_SIT_SYNC) {
			dev_err_ratelimited(sm->dev, "fmt rx bad sync %#x; flushing\n",
					    get_unaligned_le16(hdr));
			out = in;
			break;
		}
		cfg = get_unaligned_le16(hdr + 4);
		flen = get_unaligned_le16(hdr + 6);
		total = ALIGN(flen, 8);
		if (flen < S5XXX_SIT_HDR || total > usage)
			break;			/* partial frame; wait for more */
		plen = flen - S5XXX_SIT_HDR;

		s5xxx_cap_rx(sm, hdr[8], buff, S5XXX_FMT_RXQ_SIZE,
			     (out + S5XXX_SIT_HDR) % S5XXX_FMT_RXQ_SIZE, plen);

		oc = s5xxx_oem_lookup(sm, hdr[8]);
		sc = oc ? NULL : s5xxx_sit_lookup(sm, hdr[8]);
		if (oc) {
			if (oc->port)
				s5xxx_fmt_rx_frame(sm, oc->rx, oc->port, buff,
						   out, plen, cfg, hdr[8]);
			/*
			 * The CP opened an oem transaction and expects a
			 * (multi-frame) reply; keep the link up so it drains at L0.
			 */
			s5xxx_fmt_mark_busy(sm);
		} else if (!sc) {
			u8 dump[256];
			u32 n = min_t(u32, plen, sizeof(dump));

			dev_info(sm->dev, "fmt rxq unhandled ch %#x payload %u\n",
				 hdr[8], plen);
			if (n) {
				s5xxx_circ_read(dump, buff, S5XXX_FMT_RXQ_SIZE,
						(out + S5XXX_SIT_HDR) % S5XXX_FMT_RXQ_SIZE,
						n);
				print_hex_dump(KERN_INFO, "s5xxx fmt rx: ",
					       DUMP_PREFIX_OFFSET, 16, 1, dump, n,
					       false);
			}
		} else {
			/*
			 * Pairs with the smp_store_release() that publishes the
			 * port: this runs in the hard IRQ and can see a channel
			 * whose port is still being brought up.
			 */
			struct wwan_port *port = READ_ONCE(sc->port);

			dev_dbg_ratelimited(sm->dev,
					    "fmt rxq SIT ch %#x payload %u\n",
					    hdr[8], plen);
			if (port)
				s5xxx_fmt_rx_frame(sm, sc->rx, port, buff, out,
						   plen, cfg, hdr[8]);
		}
		out = (out + total) % S5XXX_FMT_RXQ_SIZE;
	}

	dma_wmb();
	writel(out, sm->ipc + S5XXX_FMT_RXQ_TAIL);

	if (had_data && (intval & S5XXX_INT_REQ_ACK_FMT))
		s5xxx_send_ipc_irq(sm, S5XXX_INT_VALID | S5XXX_INT_RES_ACK_FMT);
}

/*
 * PKTPROC data path.  The CP DMAs downlink PS packets into the DL sktbuf ring
 * and consumes uplink packets from the NORM UL ring; control traffic keeps
 * riding the legacy FMT/RAW rings.  DL is polled from the shared MSI-0 handler
 * (the CP's per-queue DL MSIs are the exclusive irq_mode vectors we do not
 * wire up); UL is driven by the rmnet0 netdev's ndo_start_xmit.
 */

/*
 * Drain filled DL sktbuf descriptors [done..rear) into skbs and re-arm the
 * freed slots.  No CP IOMMU on this SoC: the packet sits at
 * buff_vbase + true_packet_size*done, length from the descriptor; sniff the IP
 * version nibble and hand it to the raw-IP netdev.  Bounded by num_desc so a
 * garbled rear pointer cannot spin.  Runs in the MSI hard-IRQ once ONLINE.
 */
static void s5xxx_pktproc_dl_drain(struct s5xxx_modem *sm)
{
	void __iomem *info = sm->pktproc + S5XXX_PKTPROC_DL_INFO_OFS;
	u32 n = S5XXX_PKTPROC_DL_NUM_DESC;
	int q;

	/* Pairs with the release in s5xxx_register_netdev(). */
	if (!sm->pktproc || !smp_load_acquire(&sm->pdp_up))
		return;

	for (q = 0; q < S5XXX_PKTPROC_DL_NUM_QUEUE; q++) {
		void __iomem *qinfo = info + 4 + q * 20;
		void __iomem *descs = sm->pktproc + S5XXX_PKTPROC_DL_DESC_OFS +
				      q * S5XXX_PKTPROC_DL_Q_DESC_SZ;
		void __iomem *buff = sm->pktproc + S5XXX_PKTPROC_DL_BUFF_OFS +
				     q * S5XXX_PKTPROC_DL_Q_BUFF_SZ;
		u32 cp_buff = S5XXX_PKTPROC_CP_BASE + S5XXX_PKTPROC_DL_BUFF_OFS +
			      q * S5XXX_PKTPROC_DL_Q_BUFF_SZ;
		u32 rear = readl(qinfo + 16) % n;
		u32 done = sm->dl_done[q];
		u32 fore = sm->dl_fore[q];
		u32 space, guard, i;

		if (done == rear)
			continue;
		/* order the descriptor/buffer reads after the rear-ptr sample */
		dma_rmb();

		for (guard = 0; done != rear && guard < n; guard++) {
			void __iomem *d = descs +
					  done * S5XXX_PKTPROC_DESC_SKTBUF_SZ;
			u32 len = readl(d + 8) & 0xffff;	/* length @ byte 8 */
			u8 lcid = (readl(d + 12) >> 16) & 0xff;	/* lcid @ byte 14 */
			struct net_device *tgt = s5xxx_pdp_ndev(sm, lcid);
			struct sk_buff *skb;

			if (!tgt) {
				dev_warn_ratelimited(sm->dev,
					"DL q%d lcid %#x has no netdev\n",
					q, lcid);
				goto next;	/* still drain and re-arm */
			}
			dev_info_ratelimited(sm->dev,
				"DL q%d lcid %#x len %u -> %s\n",
				q, lcid, len, netdev_name(tgt));
			if (len == 0 || len > S5XXX_PKTPROC_DL_MAX_PKT) {
				tgt->stats.rx_length_errors++;
				goto next;
			}
			skb = netdev_alloc_skb(tgt, len);
			if (!skb) {
				tgt->stats.rx_dropped++;
				goto next;
			}
			memcpy_fromio(skb_put(skb, len),
				      buff + done * S5XXX_PKTPROC_DL_TRUE_PKT,
				      len);
			skb->protocol = htons((skb->data[0] >> 4) == 6 ?
					      ETH_P_IPV6 : ETH_P_IP);
			skb->dev = tgt;
			skb_reset_mac_header(skb);
			skb_reset_network_header(skb);
			tgt->stats.rx_packets++;
			tgt->stats.rx_bytes += len;
			netif_rx(skb);
next:
			done = (done + 1 == n) ? 0 : done + 1;
		}
		sm->dl_done[q] = done;

		/* Re-arm the freed slots: circ_space(n, fore, done). */
		space = s5xxx_circ_space(n, fore, done);
		for (i = 0; i < space; i++) {
			void __iomem *d = descs +
					  fore * S5XXX_PKTPROC_DESC_SKTBUF_SZ;
			u32 ctrl = 0;

			if (fore == 0)
				ctrl |= S5XXX_PKTPROC_CTRL_HEAD;
			if (fore == n - 1)
				ctrl |= S5XXX_PKTPROC_CTRL_RINGEND;
			writel(cp_buff + fore * S5XXX_PKTPROC_DL_TRUE_PKT, d);
			writel(ctrl << 8, d + 4);
			fore = (fore + 1 == n) ? 0 : fore + 1;
		}
		if (space) {
			sm->dl_fore[q] = fore;
			/* re-armed descriptors visible before the fore advance */
			dma_wmb();
			writel(fore, qinfo + 12);
		}
	}
}

/*
 * At PHONE_START: read the CP-written end_bit_owner (UL info word0 bit24) and
 * cp_quota (word1), reset the TX cursor and enable UL transmit -- but only once
 * PKTPROC_UL is advertised (ap_cap bit0); otherwise the CP does not consume the
 * ring and an up'd rmnet0 would ring spurious doorbells.
 */
static void s5xxx_pktproc_ul_activate(struct s5xxx_modem *sm)
{
	void __iomem *info = sm->pktproc + S5XXX_PKTPROC_UL_INFO_OFS;
	void __iomem *qinfo = info + 8 + S5XXX_PKTPROC_UL_TXQ * 20;
	unsigned long flags;

	if (!sm->pktproc)
		return;

	sm->ul_end_bit_owner = (readl(info) >> 24) & 1;
	sm->ul_cp_quota = readl(info + 4) & 0xffff;

	/*
	 * Reset the producer state under the transmit lock.  This runs from the
	 * hard IRQ on the CP's PHONE_START, against up to thirty netdevs each
	 * with its own transmit queue: without the lock a transmit can publish a
	 * descriptor into a ring whose pointers are being zeroed underneath it,
	 * and the CP walks a fore_ptr that does not describe what is there.
	 * Opening the gate last, inside the same section, publishes
	 * end_bit_owner to the transmit path along with it.
	 */
	spin_lock_irqsave(&sm->tx_lock, flags);
	sm->ul_done = 0;
	writel(0, qinfo + 12);		/* fore_ptr (AP producer) */
	writel(0, qinfo + 16);		/* rear_ptr (CP consumer) */
	sm->ul_active = !!sm->pktproc;
	spin_unlock_irqrestore(&sm->tx_lock, flags);

	dev_info(sm->dev, "pktproc UL %s: end_bit_owner=%u cp_quota=%u\n",
		 sm->ul_active ? "active" : "provisioned (UL cap withheld)",
		 sm->ul_end_bit_owner, sm->ul_cp_quota);
}

/*
 * Transmit one skb on the NORM UL queue (q1): copy into the ring buffer, write
 * the 32-byte descriptor, publish fore_ptr and ring the CP with SEND_DATA
 * (== SEND_RAW; the CP scans both rings on this bit).  Serialised on tx_lock, so
 * ul_done needs no extra protection.  Returns false when the ring is full or the
 * frame is oversized -- the caller drops.
 */
static bool s5xxx_pktproc_ul_xmit(struct s5xxx_modem *sm, struct sk_buff *skb,
				  u8 lcid, bool publish)
{
	void __iomem *info = sm->pktproc + S5XXX_PKTPROC_UL_INFO_OFS;
	void __iomem *qinfo = info + 8 + S5XXX_PKTPROC_UL_TXQ * 20;
	u32 n = S5XXX_PKTPROC_UL_Q1_NUM_DESC;
	u32 dsize = skb->len + S5XXX_PKTPROC_UL_CP_PADDING;
	u32 desc_base = S5XXX_PKTPROC_UL_DESC_OFS +
			S5XXX_PKTPROC_UL_Q0_NUM_DESC * S5XXX_PKTPROC_DESC_UL_SZ;
	u32 buff_base = S5XXX_PKTPROC_UL_BUFF_OFS +
			S5XXX_PKTPROC_UL_Q0_NUM_DESC * S5XXX_PKTPROC_UL_Q0_MAX_PKT;
	void __iomem *desc, *buf;
	u32 cp_buf, rear, slot;
	unsigned long flags;
	u8 last;

	if (dsize > S5XXX_PKTPROC_UL_MAX_PKT)
		return false;

	spin_lock_irqsave(&sm->tx_lock, flags);
	/*
	 * Under the lock, with the ring reset: a transmit that arrives while the
	 * CP is restarting sees the gate closed and bails, so the reset cannot
	 * land between a descriptor and the fore_ptr that hands it to the CP.
	 */
	if (!sm->ul_active) {
		spin_unlock_irqrestore(&sm->tx_lock, flags);
		return false;
	}
	slot = sm->ul_done;
	rear = readl(qinfo + 16) % n;	/* rear_ptr (CP consumer) */
	/* circ_space(n, fore=slot, rear): need at least one free descriptor. */
	if (s5xxx_circ_space(n, slot, rear) < 1) {
		spin_unlock_irqrestore(&sm->tx_lock, flags);
		return false;
	}

	desc = sm->pktproc + desc_base + slot * S5XXX_PKTPROC_DESC_UL_SZ;
	buf = sm->pktproc + buff_base + slot * S5XXX_PKTPROC_UL_MAX_PKT;
	cp_buf = S5XXX_PKTPROC_CP_BASE + buff_base +
		 slot * S5XXX_PKTPROC_UL_MAX_PKT;
	/*
	 * The end bit terminates a published batch, so only its last descriptor
	 * carries one: vendor pktproc_ul_update_fore_ptr() sets it at fore-1 and
	 * clears it on every enqueue.  Setting it on all of them leaves a stale
	 * end bit sitting at fore once the ring has lapped, which is what the
	 * CP walked into on 2026-08-31 -- both wedges ended with rear parked at
	 * exactly fore+1 and the CP servicing neither direction again.
	 */
	last = (publish && sm->ul_end_bit_owner == S5XXX_PKTPROC_END_BIT_AP) ? 1 : 0;

	memcpy_toio(buf, skb->data, skb->len);
	writel(dsize, desc + 0x0);		/* data_size (+CP_PADDING) */
	writel(dsize, desc + 0x4);		/* total_pkt_size */
	writel(cp_buf, desc + 0x8);		/* sktbuf_point[31:0] */
	writel(0, desc + 0xc);			/* sktbuf_point[35:32] + pbp */
	writel(last, desc + 0x10);		/* last_desc (bit0) */
	writel(lcid << 8, desc + 0x14);		/* lcid @ byte 21 */
	writel(0, desc + 0x18);
	writel(0, desc + 0x1c);

	slot = (slot + 1 == n) ? 0 : slot + 1;
	sm->ul_done = slot;
	if (!publish) {
		/* More skbs queued behind this one: leave fore_ptr alone and let
		 * the burst's last packet publish them all with one doorbell,
		 * the way the vendor's tx timer batches. */
		spin_unlock_irqrestore(&sm->tx_lock, flags);
		return true;
	}
	wmb();				/* descriptor + payload land before fore */
	writel(slot, qinfo + 12);	/* fore_ptr (AP producer) */
	spin_unlock_irqrestore(&sm->tx_lock, flags);

	dev_dbg_ratelimited(sm->dev, "UL lcid %#x len %u dsize %u\n",
			     lcid, skb->len, dsize);
	s5xxx_send_ipc_irq(sm, S5XXX_INT_VALID | S5XXX_INT_SEND_RAW);
	return true;
}

/*
 * Private area of a raw-IP data netdev: the PDP channel it carries.  Uplink is
 * tagged with that channel so the CP keys it to the same context downlink
 * arrived on.
 */
struct s5xxx_rmnet_priv {
	struct s5xxx_modem *sm;
	u8 ch;
};

static int s5xxx_ndo_open(struct net_device *ndev)
{
	netif_start_queue(ndev);
	return 0;
}

static int s5xxx_ndo_stop(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	return 0;
}

static netdev_tx_t s5xxx_ndo_start_xmit(struct sk_buff *skb,
					struct net_device *ndev)
{
	struct s5xxx_rmnet_priv *priv = netdev_priv(ndev);
	struct s5xxx_modem *sm = priv->sm;
	unsigned int len;

	/*
	 * CP-driven TX flow control: the CP asked for uplink silence, so hold the
	 * packet in the qdisc until it resumes rather than dropping it.  The
	 * re-check closes the race with a resume landing between the flag read
	 * and the queue stop.
	 */
	if (READ_ONCE(sm->tx_suspended)) {
		netif_stop_queue(ndev);
		if (READ_ONCE(sm->tx_suspended))
			return NETDEV_TX_BUSY;
		netif_wake_queue(ndev);
	}

	/*
	 * ul_xmit copies only the linear head; no scatter-gather feature is
	 * advertised, so this is a no-op today, but guard the invariant.
	 */
	if (skb_linearize(skb)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	len = skb->len;

	/* ul_active is tested under tx_lock inside ul_xmit, not here. */
	if (s5xxx_pktproc_ul_xmit(sm, skb, priv->ch, !netdev_xmit_more())) {
		ndev->stats.tx_packets++;
		ndev->stats.tx_bytes += len;
	} else {
		ndev->stats.tx_dropped++;
	}
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops s5xxx_netdev_ops = {
	.ndo_open	= s5xxx_ndo_open,
	.ndo_stop	= s5xxx_ndo_stop,
	.ndo_start_xmit	= s5xxx_ndo_start_xmit,
};

static void s5xxx_netdev_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &s5xxx_netdev_ops;
	ndev->type = ARPHRD_RAWIP;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->hard_header_len = 0;
	ndev->addr_len = 0;
	ndev->mtu = ETH_DATA_LEN;
	ndev->min_mtu = 68;
	ndev->max_mtu = ETH_DATA_LEN;
	ndev->tx_queue_len = 1000;
	ndev->needs_free_netdev = true;
}

/*
 * Register one raw-IP data netdev per PDP channel (rmnet0..rmnet29).  Called
 * from s5xxx_online: RX is gated on sm->pdp_up in the drain and TX on
 * sm->ul_active, so the interfaces appear exactly when the modem is ONLINE.
 * pktproc-off (legacy IPC) builds skip it -- there is no UL/DL ring to back it.
 *
 * The whole range comes up at once rather than on demand: there is no control
 * path for userspace to ask for an interface, and a modem stack picks the one
 * for a PDP context by name.  They are cheap while down.
 */
static void s5xxx_register_netdev(struct s5xxx_modem *sm)
{
	int i;

	if (!sm->pktproc || sm->ndev[0])
		return;

	/*
	 * Name each interface explicitly rather than letting "rmnet%d"
	 * enumerate.  The trailing index *is* the channel offset, and a bearer
	 * picks its interface by that name, so it must not slide if some other
	 * rmnet is already up -- which is exactly what %d allocation would do.
	 *
	 * An interface that will not register is logged and skipped. Thirty
	 * registrations are thirty chances to fail, and losing the whole set --
	 * or the rest of it -- over one name already taken would cost data
	 * contexts that have nothing to do with it. The slot stays NULL, which
	 * the uplink, both downlink demuxes and the flow-control walk all
	 * already handle.
	 */
	for (i = 0; i < S5XXX_PDP_CH_COUNT; i++) {
		struct s5xxx_rmnet_priv *priv;
		struct net_device *ndev;
		char name[IFNAMSIZ];
		int ret;

		snprintf(name, sizeof(name), "rmnet%d", i);
		ndev = alloc_netdev(sizeof(*priv), name, NET_NAME_PREDICTABLE,
				    s5xxx_netdev_setup);
		if (!ndev) {
			dev_err(sm->dev, "alloc_netdev(%s) failed\n", name);
			continue;
		}
		priv = netdev_priv(ndev);
		priv->sm = sm;
		priv->ch = S5XXX_CH_PDP_FIRST + i;
		SET_NETDEV_DEV(ndev, sm->dev);

		ret = register_netdev(ndev);
		if (ret) {
			dev_err(sm->dev, "register_netdev(%s): %d\n", name, ret);
			free_netdev(ndev);
			continue;
		}
		WRITE_ONCE(sm->ndev[i], ndev);
	}
	dev_info(sm->dev, "raw-IP data netdevs up (%s.. ch %#x..%#x)\n",
		 sm->ndev[0] ? netdev_name(sm->ndev[0]) : "none",
		 S5XXX_CH_PDP_FIRST, S5XXX_PDP_CH_LAST);

	/* Publish the interfaces before the drain may deliver into them. */
	smp_store_release(&sm->pdp_up, true);
}

/* Expose the runtime control channel once the CP is ONLINE (process context). */
static void s5xxx_online(struct s5xxx_modem *sm)
{
	int i;

	if (sm->at_port)
		return;

	/*
	 * The link is already up and MAIN is running -- do NOT bounce it here.
	 * The CP has not parked the link and is not in the wakeup handshake, so
	 * a PERST-driven retrain would never complete (the CP only re-trains
	 * once it has itself parked the link to L2 and raised CP2AP_WAKEUP).
	 * Instead hand the link to CP-driven runtime PM: with ds_det=1 published
	 * (s5xxx_init_control_messages) the CP runs its deep-sleep handshake --
	 * parking the link when idle and cycling CP2AP_WAKEUP -- and each wake
	 * relink (s5xxx_pm_work) re-arms MAIN's runtime IPC.  Just arm the wakeup
	 * IRQ; the link stays up until the CP first parks it.
	 */
	mutex_lock(&sm->pcie_onoff_lock);
	if (!sm->pm_armed) {
		/*
		 * Arm against the level the line is NOT in, so an already-raised
		 * CP2AP_WAKEUP is seen the moment the IRQ is enabled rather than
		 * waiting for an edge that has been and gone.  The request_irq()
		 * default (HIGH) covers the common case; this makes it explicit and
		 * correct when the CP asked for the link before we got here.
		 */
		int up = gpiod_get_value_cansleep(sm->cp2ap_wakeup);

		irq_set_irq_type(sm->cp2ap_irq,
				 up ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH);
		WRITE_ONCE(sm->cp_wants_up, up);
		enable_irq(sm->cp2ap_irq);
		sm->pm_armed = true;
		dev_info(sm->dev, "CP2AP_WAKEUP armed, level %d\n", up);
	}
	mutex_unlock(&sm->pcie_onoff_lock);

	if (sm->cp_active)
		dev_info(sm->dev, "CP2AP_PHONE_ACTIVE at ONLINE: %d\n",
			 gpiod_get_value_cansleep(sm->cp_active));
	/*
	 * boot_stage snapshot while alive: if it still reads "done" here but 0
	 * in the crash post-mortem, the CP re-entered its boot ROM (self-reset/
	 * watchdog); if it is already 0 here, MAIN zeroes it benignly at init.
	 */
	dev_info(sm->dev, "at ONLINE: boot_stage %#x sub %#x cafe %#x irq #%u\n",
		 readl(sm->msi + S5XXX_MSI_BOOT_STAGE),
		 readl(sm->msi + S5XXX_MSI_SUB_BOOT_STAGE),
		 readl(sm->msi + S5XXX_MSI_FLAG_CAFE), sm->irq_count);
	/*
	 * Runtime shared-mem control words vs the stock capture
	 * (~/Documents/claude-cpif-capture.rst): stock healthy = ap2cp_msg 0x82,
	 * cp2ap_msg 0x83, ap2cp_united 0x4000 (ds_det), cp2ap_united 0, cap ap
	 * 0x3 / cp 0x7.  Any mismatch here is a static-shmem lead for the +123ms
	 * self-reset; a full match means it's the dynamic bring-up we're missing.
	 */
	dev_info(sm->dev,
		 "at ONLINE shmem: ap2cp_msg %#x cp2ap_msg %#x ap2cp_united %#x cp2ap_united %#x | cap ap0 %#x cp0 %#x magic %#x access %#x\n",
		 readl(sm->ipc + S5XXX_IPC_AP2CP_MSG),
		 readl(sm->ipc + S5XXX_IPC_CP2AP_MSG),
		 readl(sm->ipc + S5XXX_IPC_AP2CP_STATUS),
		 readl(sm->ipc + 0x80c),
		 readl(sm->ipc + S5XXX_IPC_CAP_AP0),
		 readl(sm->ipc + S5XXX_IPC_CAP_BASE + 0x4),
		 readl(sm->ipc + S5XXX_IPC_MAGIC),
		 readl(sm->ipc + S5XXX_IPC_ACCESS));

	sm->at_port = wwan_create_port(sm->dev, WWAN_PORT_AT, &s5xxx_wwan_ops,
				       NULL, sm);
	if (IS_ERR(sm->at_port)) {
		dev_err(sm->dev, "failed to create AT port: %ld\n",
			PTR_ERR(sm->at_port));
		sm->at_port = NULL;
		return;
	}
	dev_info(sm->dev, "AT control port up (umts_router, ch %u)\n",
		 S5XXX_CH_AT);

	/*
	 * The SIT control plane (umts_ipc0/1, FMT ring, ch 245/246).  The CP
	 * services the secondary channels (umts_router AT) only once this control
	 * plane is driven and its REQ_ACK round-trips answered, so expose it for a
	 * userspace RIL to run the modem init handshake.  Registered in channel
	 * order, so they name as wwan0sit0 and wwan0sit1.
	 */
	for (i = 0; i < S5XXX_SIT_PORTS; i++) {
		struct s5xxx_sit_ch *sc = &sm->sit[i];
		struct wwan_port *port;

		port = wwan_create_port(sm->dev, WWAN_PORT_SIT, &s5xxx_ctrl_ops,
					NULL, sc);
		if (IS_ERR(port)) {
			dev_err(sm->dev, "failed to create SIT port %u: %ld\n",
				sc->ch, PTR_ERR(port));
			continue;
		}
		/*
		 * The FMT drain reads this pointer in the hard IRQ and
		 * dereferences it, so order the port's init ahead of the store.
		 */
		smp_store_release(&sc->port, port);
		dev_info(sm->dev, "SIT control port up (umts_ipc%d, ch %u)\n",
			 sc->ch - S5XXX_CH_FMT, sc->ch);
	}

	/*
	 * The RFS file port (umts_rfs0, ch 0x29 on the NORM_RAW ring): once ONLINE
	 * the modem pulls its carrier config and persists NV over it, and rejects
	 * SETUP_DATA_CALL until an AP-side RFS server answers.  Expose it so a
	 * userspace server can serve those file requests.
	 */
	sm->rfs_port = wwan_create_port(sm->dev, WWAN_PORT_RFS, &s5xxx_rfs_ops,
					NULL, sm);
	if (IS_ERR(sm->rfs_port)) {
		dev_err(sm->dev, "failed to create RFS port: %ld\n",
			PTR_ERR(sm->rfs_port));
		sm->rfs_port = NULL;
	} else {
		dev_info(sm->dev, "RFS file port up (umts_rfs0, ch %#x)\n",
			 S5XXX_CH_RFS);
	}

	/*
	 * The oem/GEMS channels on the FMT ring: post-ONLINE the CP streams
	 * UE-capability-config file requests on 0x82 and GEMS GIPC requests on
	 * 0x84, and asserts if they go unanswered.  A userspace daemon answers
	 * them over these ports; the kernel is transport only.  Ports come up in
	 * channel order, so they are wwan0oem0/1/2 for 0x81/0x82/0x84.
	 */
	for (i = 0; i < S5XXX_OEM_PORTS; i++) {
		struct s5xxx_oem_ch *oc = &sm->oem[i];
		struct wwan_port *port;

		port = wwan_create_port(sm->dev, WWAN_PORT_OEM, &s5xxx_oem_ops,
					NULL, oc);
		if (IS_ERR(port)) {
			dev_err(sm->dev, "failed to create OEM port %#x: %ld\n",
				oc->ch, PTR_ERR(port));
			continue;
		}
		oc->port = port;
		dev_info(sm->dev, "CP char port up (%s, ch %#x, FMT)\n",
			 oc->name, oc->ch);
	}
	for (i = 0; i < S5XXX_RAW_PORTS; i++) {
		struct s5xxx_oem_ch *rc = &sm->raw[i];
		struct wwan_port *port;

		port = wwan_create_port(sm->dev, WWAN_PORT_OEM,
					&s5xxx_raw_port_ops, NULL, rc);
		if (IS_ERR(port)) {
			dev_err(sm->dev, "failed to create raw port %#x: %ld\n",
				rc->ch, PTR_ERR(port));
			continue;
		}
		rc->port = port;
		dev_info(sm->dev, "CP char port up (%s, ch %#x, RAW)\n",
			 rc->name, rc->ch);
	}

	/*
	 * Everything the CP asks the AP for arrives on the ports above, so they
	 * are published before INIT_END releases it; the GNSS ports are not,
	 * because the in-kernel codeload owns ch 0xf0 until gnss_port exists.
	 */
}

/*
 * The GNSS ports and the data path, published after the codeload has run.
 * Creating gnss_port hands ch 0xf0 to user space -- the rx path routes to the
 * port as soon as it is non-NULL -- so the codeload would stop seeing its own
 * replies if this ran any earlier.
 */
static void s5xxx_publish_gnss(struct s5xxx_modem *sm)
{
	/*
	 * The GNSS boot channel (ch 0xf0), exposed raw for codeload development.
	 */
	sm->gnss_port = wwan_create_port(sm->dev, WWAN_PORT_GNSS, &s5xxx_gnss_ops,
					 NULL, sm);
	if (IS_ERR(sm->gnss_port)) {
		dev_err(sm->dev, "failed to create GNSS port: %ld\n",
			PTR_ERR(sm->gnss_port));
		sm->gnss_port = NULL;
	} else {
		dev_info(sm->dev, "GNSS boot port up (gnss_boot, ch %#x)\n",
			 S5XXX_CH_GNSS_BOOT);
	}

	/*
	 * The receiver's diagnostic-and-aiding channel.  Created after the boot
	 * port so the two name as gnss0 and gnss1 in channel order.
	 */
	sm->gnss_dump_port = wwan_create_port(sm->dev, WWAN_PORT_GNSS,
					      &s5xxx_gnss_dump_ops, NULL, sm);
	if (IS_ERR(sm->gnss_dump_port)) {
		dev_err(sm->dev, "failed to create GNSS dump port: %ld\n",
			PTR_ERR(sm->gnss_dump_port));
		sm->gnss_dump_port = NULL;
	} else {
		dev_info(sm->dev, "GNSS dump port up (gnss_dump, ch %#x)\n",
			 S5XXX_CH_GNSS_DUMP);
	}

	/*
	 * The raw-IP data path (rmnet0).  The CP DMAs downlink PS packets into the
	 * DL pktproc ring (drained from the MSI handler) and consumes uplink from
	 * the NORM UL ring; carrying real traffic still needs an active data call
	 * (SETUP_DATA_CALL over the SIT control plane) to assign an IP.
	 */
	s5xxx_register_netdev(sm);
}

static irqreturn_t s5xxx_irq_handler(int irq, void *data)
{
	struct s5xxx_modem *sm = data;
	u32 val, cmd;

	sm->irq_count++;
	val = readl(sm->ipc + S5XXX_IPC_CP2AP_MSG);
	/* Surface interrupt-value changes so post-bounce MSI liveness is visible. */
	if (val != sm->last_cp2ap) {
		dev_info(sm->dev, "IPC irq #%u: cp2ap %#x\n", sm->irq_count, val);
		sm->last_cp2ap = val;
	}
	/*
	 * Poll the DL pktproc ring on every MSI-0.  DL notifications are the
	 * exclusive irq_mode per-queue vectors we do not wire up and arrive as bare
	 * MSIs that need not set INT_VALID, so drain before the INT_VALID gate --
	 * otherwise a DL-only interrupt returns here having done nothing.
	 */
	if (sm->online)
		s5xxx_pktproc_dl_drain(sm);

	if (!(val & S5XXX_INT_VALID))
		return IRQ_HANDLED;

	if (!(val & S5XXX_CMD_VALID)) {
		/* Data notification (SEND_FMT/SEND_RAW), no command. */
		if (sm->online) {
			/*
			 * Both control planes and their REQ_ACK round-trips must be
			 * answered promptly, so drain + ack them here in the hard
			 * IRQ: the NORM_RAW ring (RFS files + umts_router AT) and
			 * the FMT ring (SIT control).
			 */
			s5xxx_drain_raw_rxq(sm, val);
			s5xxx_drain_fmt_rxq(sm, val);
			/*
			 * CP advancing the FMT txq tail frees space for the
			 * queued writers.  wake_up_all(), not the interruptible
			 * form: the fragments after the first of a split
			 * message wait uninterruptibly and would otherwise only
			 * ever be released by their poll timeout.
			 */
			wake_up_all(&sm->fmt_tx_wq);
		} else
			/* Boot: std_dl acks; consume so the CP keeps draining. */
			writel(readl(sm->ipc + S5XXX_RAW_RXQ_HEAD),
			       sm->ipc + S5XXX_RAW_RXQ_TAIL);
		return IRQ_HANDLED;
	}

	cmd = val & S5XXX_CMD_MASK;
	switch (cmd) {
	case S5XXX_CMD_INIT_START:
		dev_info(sm->dev, "CP INIT_START\n");
		if (sm->pktproc) {
			s5xxx_pktproc_publish_dl(sm);
			/*
			 * Provision the UL geometry here too, before the AP
			 * advertises PKTPROC_UL below: the CP consumes the UL rings
			 * as soon as it reads the capability, so q_info must be valid
			 * first.  The CP does not touch UL memory until the first TX
			 * doorbell, and it writes end_bit_owner/cp_quota afterwards
			 * (read back at PHONE_START by ul_activate).
			 */
			s5xxx_pktproc_publish_ul(sm);
		}
		s5xxx_set_ap_capabilities(sm);
		s5xxx_send_ipc_irq(sm, S5XXX_CMD(S5XXX_CMD_PIF_INIT_DONE));
		break;
	case S5XXX_CMD_PHONE_START:
		dev_info(sm->dev, "CP PHONE_START (AP cap %#x, CP cap %#x)\n",
			 readl(sm->ipc + S5XXX_IPC_CAP_AP0),
			 readl(sm->ipc + S5XXX_IPC_CAP_BASE + 0x4));
		if (!sm->online) {
			/*
			 * UL geometry was published at INIT_START; here just read
			 * back the CP-written end_bit_owner/cp_quota and enable TX.
			 */
			if (sm->pktproc)
				s5xxx_pktproc_ul_activate(sm);
			s5xxx_init_ipc_queues(sm);
			sm->online = true;
			sm->ever_online = true;
			/*
			 * INIT_END is deferred to s5xxx_release_cp(), which runs
			 * once the ports are published: it is what lets the CP
			 * start asking, and it cannot sleep here anyway.
			 */
		} else {
			/* Re-entrant PHONE_START just gets the INIT_END again. */
			s5xxx_send_ipc_irq(sm, S5XXX_CMD(S5XXX_CMD_INIT_END));
		}
		complete_all(&sm->init_done);
		break;
	case S5XXX_CMD_CRASH_RESET:
	case S5XXX_CMD_CRASH_EXIT:
		dev_err(sm->dev, "CP crash notification %#x (err_report %#x)\n",
			cmd, readl(sm->msi + S5XXX_MSI_ERR_REPORT));
		break;
	default:
		dev_warn(sm->dev, "unknown CP command %#x\n", cmd);
		break;
	}

	return IRQ_HANDLED;
}

/*
 * Force BAR0 to the doorbell page the downstream stack uses.  The write is
 * deliberately not 1M-aligned: whatever BAR0 size the current CP boot stage
 * exposes, the hardware aligns the value down to its own size, and the
 * doorbell register always decodes at bus address 0x14e60000 (downstream
 * pci_db_addr; its driver likewise programs this value into BAR0 and rings
 * that bus address through both boot phases).  Written behind the PCI core's
 * back (the core saw unassignable ROM BARs anyway); the modem never runs
 * with core-managed BARs downstream either.
 */
/*
 * Map the doorbell page.
 *
 * BAR0 is where it lives, and the PCI core has assigned and programmed it like
 * any other BAR -- see quirk_samsung_s5xxx_modem_bars(), which supplies the
 * sizes the mask ROM declines to report.  Nothing here may choose an address:
 * the audio coprocessor reaches this device through a translation table baked
 * into its signed firmware, so the layout is fixed platform ABI and the quirk
 * exists to reproduce it.
 */
static int s5xxx_setup_doorbell(struct s5xxx_modem *sm)
{
	struct pci_dev *pdev = sm->pdev;

	if (!pci_resource_len(pdev, 0))
		return dev_err_probe(sm->dev, -ENXIO,
				     "no doorbell BAR; is the PCI quirk present?\n");
	if (!pci_resource_start(pdev, 0))
		return dev_err_probe(sm->dev, -ENXIO,
				     "doorbell BAR sized but never assigned\n");

	sm->doorbell = devm_ioremap(sm->dev, pci_resource_start(pdev, 0),
				    SZ_4K);
	if (!sm->doorbell)
		return -ENOMEM;

	dev_info(sm->dev, "doorbell at %pR\n", pci_resource_n(pdev, 0));

	return 0;
}

static int s5xxx_poll_boot_stage(struct s5xxx_modem *sm, u32 target)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(sm->msi + S5XXX_MSI_BOOT_STAGE, val,
				 val == target, S5XXX_POLL_INTERVAL_US,
				 S5XXX_POLL_TIMEOUT_US);
	if (ret)
		dev_err(sm->dev,
			"boot_stage stuck at %#x (want %#x, err_report %#x)\n",
			val, target, readl(sm->msi + S5XXX_MSI_ERR_REPORT));
	return ret;
}

/*
 * Stage one BOOT sub-image into the boot slot, publish its address/size
 * through the MSI block and ring the message doorbell.  The vendor
 * set_cp_rom_boot_img() does exactly this for each of the two boot stages.
 */
static void s5xxx_send_boot_image(struct s5xxx_modem *sm, size_t off,
				  size_t size)
{
	memcpy_toio(sm->ipc + S5XXX_BOOT_IMG_OFFSET,
		    sm->pbl->data + off, size);
	writel(lower_32_bits(sm->ipc_phys + S5XXX_BOOT_IMG_OFFSET),
	       sm->msi + S5XXX_MSI_IMG_ADDR_LO);
	writel(upper_32_bits(sm->ipc_phys + S5XXX_BOOT_IMG_OFFSET),
	       sm->msi + S5XXX_MSI_IMG_ADDR_HI);
	writel(size, sm->msi + S5XXX_MSI_IMG_SIZE);

	/* The ROM reads the MSI target and image descriptor on the doorbell. */
	s5xxx_verify_msi_target(sm);
	s5xxx_send_doorbell(sm, S5XXX_DB_MSG);
}

static int s5xxx_poll_cp_wakeup(struct s5xxx_modem *sm)
{
	int val, ret;

	/*
	 * Fresh-vs-stale discriminator for the dump bounce.  link_down() drops
	 * AP2CP_WAKEUP (pci-exynos.c), which tells a live CP to re-handshake by
	 * dropping then re-raising CP2AP_WAKEUP.  If CP2AP_WAKEUP is ALREADY high
	 * on entry (link_down has had ms to let the CP react), the CP did not
	 * re-request -- the poll below then latches a stale high and the relink
	 * trains against a CP that is not re-handshaking (chase in-place decode,
	 * not the retrain).  If it is low here, the CP reacted and the poll
	 * catches the fresh rising edge (the retrain itself is the wall).
	 */
	dev_info(sm->dev, "CP2AP_WAKEUP on poll entry = %d (0=fresh re-request pending, 1=stale)\n",
		 gpiod_get_value_cansleep(sm->cp2ap_wakeup));

	ret = read_poll_timeout(gpiod_get_value_cansleep, val, val,
				S5XXX_POLL_INTERVAL_US, S5XXX_POLL_TIMEOUT_US,
				false, sm->cp2ap_wakeup);
	if (ret)
		dev_err(sm->dev, "CP2AP_WAKEUP never asserted after the re-link\n");
	return ret;
}

/*
 * The CP firmware ships as a factory image (modem.bin) led by a table of
 * contents: 32-byte records { name[12], offset, load_addr, size, crc, misc },
 * the first of which ("TOC") spans the table. Locate the first-stage
 * bootloader ("BOOT") within it, so firmware-name can point at the unmodified
 * vendor modem.bin. A file that is not a TOC (e.g. an already-extracted BOOT
 * blob) is staged whole.
 */
struct s5xxx_toc_entry {
	char	name[12];
	__le32	offset;
	__le32	load_addr;
	__le32	size;
	__le32	crc;
	__le32	misc;
};

static void s5xxx_find_boot(struct s5xxx_modem *sm)
{
	const struct firmware *fw = sm->pbl;
	const struct s5xxx_toc_entry *toc = (const void *)fw->data;
	size_t i, n;

	/* Default: the file is already the raw BOOT image. */
	sm->boot_off = 0;
	sm->boot_size = fw->size;

	/* A factory image begins with a "TOC" record; pull BOOT out of it. */
	if (fw->size < sizeof(*toc) || strncmp(toc[0].name, "TOC", 4))
		return;

	n = min_t(size_t, le32_to_cpu(toc[0].size) / sizeof(*toc), 64);
	for (i = 0; i < n; i++) {
		size_t off, size;

		if (strncmp(toc[i].name, "BOOT", 5))
			continue;
		off = le32_to_cpu(toc[i].offset);
		size = le32_to_cpu(toc[i].size);
		if (off <= fw->size && size <= fw->size - off) {
			sm->boot_off = off;
			sm->boot_size = size;
			dev_info(sm->dev,
				 "modem.bin TOC: BOOT at +%#zx, %#zx bytes\n",
				 off, size);
		}
		return;
	}
	dev_warn(sm->dev, "no BOOT entry in TOC; staging the whole image\n");
}

/*
 * The download server keys each std_dl stage off the TOC's `misc` field, so the
 * stage a section must be sent on is a property of the image, not of the
 * driver.  Report it when the image lists the section; a caller that gets
 * nothing back falls back to its position in the table (which is what the
 * s5400 factory image happens to want, its sections being in misc order).
 */
static bool s5xxx_find_stage(struct s5xxx_modem *sm, const char *name, u8 *stage)
{
	const struct firmware *fw = sm->pbl;
	const struct s5xxx_toc_entry *toc = (const void *)fw->data;
	size_t i, n;
	u32 misc;

	if (!name || fw->size < sizeof(*toc) || strncmp(toc[0].name, "TOC", 4))
		return false;
	n = min_t(size_t, le32_to_cpu(toc[0].size) / sizeof(*toc), 64);
	for (i = 0; i < n; i++) {
		if (strncmp(toc[i].name, name, sizeof(toc[i].name)))
			continue;
		misc = le32_to_cpu(toc[i].misc);
		if (!misc || misc > 0xff)
			return false;
		*stage = misc;
		return true;
	}
	return false;
}

/* Locate a TOC section by name; report its file offset, size and (opt) CRC. */
static bool s5xxx_find_section(struct s5xxx_modem *sm, const char *name,
			       size_t *off, size_t *size, u32 *crc)
{
	const struct firmware *fw = sm->pbl;
	const struct s5xxx_toc_entry *toc = (const void *)fw->data;
	size_t i, n, o, s;

	if (fw->size < sizeof(*toc) || strncmp(toc[0].name, "TOC", 4))
		return false;
	n = min_t(size_t, le32_to_cpu(toc[0].size) / sizeof(*toc), 64);
	for (i = 0; i < n; i++) {
		if (strncmp(toc[i].name, name, sizeof(toc[i].name)))
			continue;
		o = le32_to_cpu(toc[i].offset);
		s = le32_to_cpu(toc[i].size);
		if (!o || !s || o > fw->size || s > fw->size - o)
			return false;
		*off = o;
		*size = s;
		if (crc)
			*crc = le32_to_cpu(toc[i].crc);
		return true;
	}
	return false;
}

/*
 * Push one frame into the NORM_RAW TX ring.  Like the vendor write() this does
 * NOT wait for the CP to consume the frame -- the CP drains continuously by
 * polling txq.head (there is no doorbell).  The one thing it MUST do is keep the
 * CP's ack ring drained: the CP posts a std_dl ack per frame on the rxq and
 * stops consuming the txq once the rxq fills, so consuming acks (advancing
 * rxq.tail) is what keeps it moving.  We do that here while waiting for TX room
 * (and again in the IRQ handler / boot wait), which the old "wait on txq.tail
 * but drain the rxq only afterwards" pacing deadlocked against.
 */
static int s5xxx_ring_push(struct s5xxx_modem *sm, const void *buf, u32 len)
{
	u32 in, out, space, first, rxq0;
	int spins;

	for (spins = 100000; ; ) {
		/* Consume the CP's acks so it keeps draining the TX ring. */
		writel(readl(sm->ipc + S5XXX_RAW_RXQ_HEAD),
		       sm->ipc + S5XXX_RAW_RXQ_TAIL);

		in = readl(sm->ipc + S5XXX_RAW_TXQ_HEAD);
		out = readl(sm->ipc + S5XXX_RAW_TXQ_TAIL);
		space = (in >= out) ? S5XXX_RAW_TXQ_SIZE - (in - out) - 1
				    : out - in - 1;
		if (space >= len)
			break;
		/*
		 * A warm CP already has MAIN resident: instead of draining the
		 * boot ring it jumps straight to the IPC handshake and fires
		 * INIT_START..PHONE_START, completing init_done.  Stop pushing.
		 */
		if (completion_done(&sm->init_done))
			return -EALREADY;
		if (!spins--)
			return -ETIMEDOUT;
		usleep_range(100, 200);
	}

	rxq0 = readl(sm->ipc + S5XXX_RAW_RXQ_HEAD);

	first = min_t(u32, len, S5XXX_RAW_TXQ_SIZE - in);
	memcpy_toio(sm->ipc + S5XXX_RAW_TXQ_BUFF + in, buf, first);
	if (first < len)
		memcpy_toio(sm->ipc + S5XXX_RAW_TXQ_BUFF, buf + first,
			    len - first);
	/* order the payload ahead of the head update the CP polls */
	dma_wmb();
	in = (in + len) % S5XXX_RAW_TXQ_SIZE;
	writel(in, sm->ipc + S5XXX_RAW_TXQ_HEAD);

	/*
	 * Pace STRICTLY on the CP's per-frame ack, exactly like cbd (write one
	 * std_dl frame, then read its ack before writing the next).  Without
	 * this we run up to a whole ring ahead of the CP, overrun its frame
	 * pipeline and it faults partway through MAIN (err_report 0x20).  The CP
	 * posts one ack on the rxq per frame; wait for rxq.head to advance, then
	 * consume it.
	 */
	for (spins = 100000; spins--; ) {
		u32 rxq = readl(sm->ipc + S5XXX_RAW_RXQ_HEAD);

		if (rxq != rxq0) {
			writel(rxq, sm->ipc + S5XXX_RAW_RXQ_TAIL);
			return 0;
		}
		if (completion_done(&sm->init_done))
			return -EALREADY;
		usleep_range(50, 150);
	}
	return -ETIMEDOUT;
}

/* Fill the 12-byte SIT link header at the head of a frame. */
static void s5xxx_sit_header(struct s5xxx_modem *sm, u8 *f, u32 frame_len)
{
	put_unaligned_le16(S5XXX_SIT_SYNC, f + 0);
	put_unaligned_le16(sm->frame_seq++, f + 2);
	put_unaligned_le16(S5XXX_SIT_CFG_SINGLE, f + 4);
	put_unaligned_le16(frame_len, f + 6);
	f[8] = S5XXX_SIT_CH_BOOT;
	f[9] = sm->ch_seq++;
	f[10] = 0;
	f[11] = 0;
}

/* SIT-framed 4-byte std_dl control word (start/end of a section). */
static int s5xxx_send_ctrl(struct s5xxx_modem *sm, u8 *scratch, u32 word)
{
	u32 flen = S5XXX_SIT_HDR + 4;

	s5xxx_sit_header(sm, scratch, flen);
	put_unaligned_le32(word, scratch + S5XXX_SIT_HDR);
	memset(scratch + flen, 0, ALIGN(flen, 8) - flen);
	return s5xxx_ring_push(sm, scratch, ALIGN(flen, 8));
}

/* One std_dl data frame: SIT header + std_dl header + payload chunk, padded. */
static int s5xxx_send_chunk(struct s5xxx_modem *sm, u8 *scratch, u8 tag,
			    u32 total, u32 off, const u8 *payload, u32 plen)
{
	u32 flen = S5XXX_SIT_HDR + S5XXX_DL_HDR + plen;
	u8 *dl = scratch + S5XXX_SIT_HDR;

	s5xxx_sit_header(sm, scratch, flen);
	dl[0] = 0x0b | (tag << 4);
	dl[1] = 0xa1;
	put_unaligned_le16(plen + 8, dl + 2);
	put_unaligned_le32(total, dl + 4);
	put_unaligned_le32(off, dl + 8);
	memcpy(dl + S5XXX_DL_HDR, payload, plen);
	memset(scratch + flen, 0, ALIGN(flen, 8) - flen);
	return s5xxx_ring_push(sm, scratch, ALIGN(flen, 8));
}

/*
 * SIT-framed std_dl CRC-verify frame (8-byte payload: op, 0, CRC32).  cbd sends
 * this after MAIN's data and before its END word; without it the PBL never
 * validates MAIN and refuses to launch it (the CP stays stuck in BOOTING).
 */
static int s5xxx_send_verify(struct s5xxx_modem *sm, u8 *scratch, u8 tag,
			     u32 crc)
{
	u32 flen = S5XXX_SIT_HDR + 8;
	u8 *dl = scratch + S5XXX_SIT_HDR;

	s5xxx_sit_header(sm, scratch, flen);
	put_unaligned_le16(S5XXX_DL_SEC_VERIFY(tag), dl + 0);
	put_unaligned_le16(0, dl + 2);
	put_unaligned_le32(crc, dl + 4);
	memset(scratch + flen, 0, ALIGN(flen, 8) - flen);
	return s5xxx_ring_push(sm, scratch, ALIGN(flen, 8));
}

/*
 * Stream one firmware section (vendor std_dl framing): a start control word,
 * the chunked data frames, an optional CRC-verify frame (MAIN only), then an
 * end control word.  cbd brackets every section this way; the tag is the
 * sequential 1..N stream position, which the CP maps back to the section's TOC
 * entry (and thus its CP-DRAM load address).
 */
static int s5xxx_dl_section(struct s5xxx_modem *sm, u8 *scratch, u8 tag,
			    const u8 *data, u32 total, u32 verify_crc)
{
	u32 off = 0;
	int ret;

	ret = s5xxx_send_ctrl(sm, scratch, S5XXX_DL_SEC_START(tag));
	if (ret)
		return ret;

	while (off < total) {
		u32 plen = min_t(u32, total - off, S5XXX_DL_CHUNK);

		ret = s5xxx_send_chunk(sm, scratch, tag, total, off,
				       data + off, plen);
		if (ret)
			return ret;
		off += plen;
	}

	if (verify_crc) {
		ret = s5xxx_send_verify(sm, scratch, tag, verify_crc);
		if (ret)
			return ret;
	}

	return s5xxx_send_ctrl(sm, scratch, S5XXX_DL_SEC_END(tag));
}

static void s5xxx_dl_report(struct s5xxx_modem *sm, const char *what, int ret)
{
	dev_err(sm->dev,
		"%s stall %d: ring head %#x tail %#x rxq_head %#x | CP boot_stage %#x sub %#x err %#x cafe %#x\n",
		what, ret,
		readl(sm->ipc + S5XXX_RAW_TXQ_HEAD),
		readl(sm->ipc + S5XXX_RAW_TXQ_TAIL),
		readl(sm->ipc + S5XXX_RAW_RXQ_HEAD),
		readl(sm->msi + S5XXX_MSI_BOOT_STAGE),
		readl(sm->msi + S5XXX_MSI_SUB_BOOT_STAGE),
		readl(sm->msi + S5XXX_MSI_ERR_REPORT),
		readl(sm->msi + S5XXX_MSI_FLAG_CAFE));
}

/*
 * A cold CP's download server wants every std_dl stage its TOC lists, and the
 * stage number is the TOC `misc` field -- NOT a sequential 1..N.  Sending MAIN
 * on the wrong stage makes the CP load it to another section's DRAM address
 * (e.g. PSP's small window) and fault mid-stream (err_report 0x20), so the
 * stage is taken from the image whenever the image states it, and only falls
 * back to this table's order otherwise.  On the s5400 factory image the two
 * agree (hw-confirmed by cbd.trace):
 *   1 TOC   2 PSP   3 MAIN(+CRC)   4 APM   5 VSS   6 DBGCORE
 *   7 RF_CFG   8 NV_NORM   9 NV_PROT   10 REPLAY
 * which is why a driver that hardcoded the order worked on that part; an image
 * that orders its TOC differently now stages correctly on its own terms.
 * Only MAIN carries a CRC-verify frame (the PBL validates it before launch).
 *
 * fw_name entries are relative to the variant's firmware directory.
 */
static const struct s5xxx_dl_sec s5xxx_dl_secs_s5400[] = {
	{ .toc_name = NULL },					/* the TOC itself */
	{ .toc_name = "PSP" },
	{ .toc_name = "MAIN",    .verify = true },
	{ .toc_name = "APM" },
	{ .toc_name = "VSS" },
	{ .toc_name = "DBGCORE" },
	{ .toc_name = "RF_CFG",  .fw_name = S5XXX_RF_CFG_FW },
	{ .toc_name = "NV_NORM", .fw_name = "efs/nv_normal.bin" },
	{ .toc_name = "NV_PROT", .fw_name = "efs/nv_protected.bin" },
	{ .toc_name = "REPLAY",  .fw_name = S5XXX_REPLAY_FW,
	  .optional = true, .pad_to_toc = true },
};

/*
 * The s5300 wants a different, shorter set: no PSP, no DBGCORE and no RF_CFG,
 * and it takes VSS before APM.  Captured from a running device (the open
 * cbd-lite re-implementation of the vendor boot daemon, which streams
 * TOC(1) MAIN(2)+CRC VSS(3) APM(4) NV_NORM(5) NV_PROT(6) REPLAY(7) and then the
 * 0xa400 finish).  Feeding it the s5400 list would abort the download on the
 * first section its TOC does not carry.
 */
static const struct s5xxx_dl_sec s5xxx_dl_secs_s5300[] = {
	{ .toc_name = NULL },					/* the TOC itself */
	{ .toc_name = "MAIN",    .verify = true },
	{ .toc_name = "VSS" },
	{ .toc_name = "APM" },
	{ .toc_name = "NV_NORM", .fw_name = "efs/nv_normal.bin" },
	{ .toc_name = "NV_PROT", .fw_name = "efs/nv_protected.bin" },
	{ .toc_name = "REPLAY",  .fw_name = S5XXX_REPLAY_FW,
	  .optional = true, .pad_to_toc = true },
};

static const struct s5xxx_variant s5xxx_variant_s5300 = {
	.fw_dir		= "s5300",
	.gnss_mems_cfg	= 0x5,
	.gnss_const_cfg	= 0x602f,
	.two_stage_boot	= false,
	.boot_done	= S5XXX_BOOT_STAGE_BL1_DONE,
	.dl_secs	= s5xxx_dl_secs_s5300,
	.n_dl_secs	= ARRAY_SIZE(s5xxx_dl_secs_s5300),
};

static const struct s5xxx_variant s5xxx_variant_s5400 = {
	.fw_dir		= "s5400",
	.gnss_mems_cfg	= 0x25,
	.gnss_const_cfg	= 0x60ff,
	.two_stage_boot	= true,
	.bl1_done	= S5XXX_BOOT_STAGE_BL1_DONE,
	.boot_done	= S5XXX_BOOT_STAGE_DONE,
	.bl1_size	= S5XXX_BL1_IMG_SIZE,
	.dl_secs	= s5xxx_dl_secs_s5400,
	.n_dl_secs	= ARRAY_SIZE(s5xxx_dl_secs_s5400),
};

static int s5xxx_download_main(struct s5xxx_modem *sm)
{
	const struct s5xxx_toc_entry *toc = (const void *)sm->pbl->data;
	u8 *scratch;
	u32 stages_used;
	int i, ret = 0;

	/*
	 * Every stage below is cut from the factory image's table of contents, so
	 * a firmware-name pointing at a bare first-stage blob (a PBL-only
	 * cp_pbl.bin, which is enough to reach the mask-ROM doorbell but carries
	 * no sections) cannot serve a cold CP.  Say so rather than pushing the
	 * blob's first bytes as if they were a TOC.
	 */
	if (sm->pbl->size < sizeof(*toc) || strncmp(toc[0].name, "TOC", 4)) {
		dev_err(sm->dev,
			"cold CP needs the factory TOC image; firmware-name has no TOC\n");
		return -EINVAL;
	}

	scratch = kmalloc(S5XXX_SIT_HDR + S5XXX_DL_HDR + S5XXX_DL_CHUNK + 8,
			  GFP_KERNEL);
	if (!scratch)
		return -ENOMEM;

	/* The ring was armed in boot mode at boot_work() start; reset framing. */
	sm->frame_seq = 0;
	sm->ch_seq = 0;
	stages_used = 0;

	for (i = 0; i < (int)sm->var->n_dl_secs; i++) {
		const struct s5xxx_dl_sec *d = &sm->var->dl_secs[i];
		const struct firmware *fw = NULL;
		const char *name = d->toc_name ? d->toc_name : "TOC";
		char path[S5XXX_FW_PATH_MAX];
		void *padded = NULL;
		const u8 *data;
		size_t off = 0, size, toc_size = 0;
		bool in_toc = false;
		u32 crc = 0;
		u8 tag;

		/*
		 * Stage from the image; table order only as a fallback -- and
		 * also as the fallback when the image repeats a stage it has
		 * already used.  The s5400 factory TOC declares REPLAY misc=9,
		 * the same stage as NV_PROT, so honouring it verbatim streams
		 * two sections as stage 9 and never sends a stage 10.
		 */
		if (!s5xxx_find_stage(sm, d->toc_name, &tag) ||
		    (tag < 32 && (stages_used & BIT(tag)))) {
			if (tag < 32 && (stages_used & BIT(tag)))
				dev_info(sm->dev,
					 "%s: TOC repeats stage %u; using %d\n",
					 name, tag, i + 1);
			tag = i + 1;
		}
		if (tag < 32)
			stages_used |= BIT(tag);

		if (!d->toc_name) {
			/* Stage 1: the raw TOC table (first record spans it). */
			data = sm->pbl->data;
			size = le32_to_cpu(toc[0].size);
		} else if (d->fw_name) {
			/* RF_CFG / NV / REPLAY: a staged image. */
			in_toc = s5xxx_find_section(sm, d->toc_name, &off,
						   &toc_size, NULL);
			s5xxx_fw_path(sm, path, sizeof(path), d->fw_name);
			ret = request_firmware(&fw, path, sm->dev);
			if (ret) {
				if (!d->optional) {
					dev_err(sm->dev,
						"cold boot needs %s (tag %u): %d\n",
						path, tag, ret);
					goto done;
				}
				fw = NULL;
				ret = 0;
				/*
				 * Optional and absent.  If the TOC says how long the
				 * section is, send that many zero bytes -- the CP
				 * counts stages, so dropping one would leave it
				 * waiting forever.  Without a declared length there
				 * is nothing sensible to send, so skip it.
				 */
				if (!(d->pad_to_toc && in_toc)) {
					dev_warn(sm->dev,
						 "%s absent; skipping stage %u\n",
						 path, tag);
					continue;
				}
				dev_info(sm->dev,
					 "%s absent; sending an empty %#zx-byte %s\n",
					 path, toc_size, name);
			}

			if (d->pad_to_toc && in_toc) {
				/*
				 * The CP wants exactly the TOC-declared length here
				 * (REPLAY: it carries no TOC CRC, and the vendor
				 * daemon streams the declared size whatever the
				 * on-disk archive happens to be).
				 */
				padded = kvzalloc(toc_size, GFP_KERNEL);
				if (!padded) {
					ret = -ENOMEM;
					release_firmware(fw);
					goto done;
				}
				if (fw)
					memcpy(padded, fw->data,
					       min(fw->size, toc_size));
				data = padded;
				size = toc_size;
			} else {
				data = fw->data;
				size = fw->size;
			}
		} else if (s5xxx_find_section(sm, d->toc_name, &off, &size, &crc)) {
			/* MAIN/VSS/APM carried in modem.bin. */
			data = sm->pbl->data + off;
		} else {
			ret = dev_err_probe(sm->dev, -ENOENT,
					    "%s not in TOC\n", d->toc_name);
			goto done;
		}

		dev_info(sm->dev, "streaming %s (tag %u, %#zx bytes%s)\n",
			 name, tag, size, d->verify ? ", CRC-verified" : "");
		ret = s5xxx_dl_section(sm, scratch, tag, data, size,
				       d->verify ? crc : 0);
		kvfree(padded);
		if (fw)
			release_firmware(fw);
		if (ret == -EALREADY)
			goto online;
		if (ret) {
			s5xxx_dl_report(sm, name, ret);
			goto done;
		}
		/* Drain probe: after the first section, has the CP consumed it? */
		if (i == 0)
			dev_info(sm->dev,
				 "TOC pushed: ring head %#x tail %#x rxq_head %#x\n",
				 readl(sm->ipc + S5XXX_RAW_TXQ_HEAD),
				 readl(sm->ipc + S5XXX_RAW_TXQ_TAIL),
				 readl(sm->ipc + S5XXX_RAW_RXQ_HEAD));
	}

	/*
	 * All ten sections delivered: push the standalone std_dl finalise word
	 * (cbd's 0xa400, CP acks 0xc400 -- "image complete, boot MAIN"), then
	 * ring the msg doorbell.  The CP drains sections by polling and stops
	 * once it has them all, so unlike a section frame the finalise needs a
	 * nudge to wake the CP back up to consume it.  Non-fatal: whether or not
	 * it drains, fall through to wait for the INIT_START handshake.
	 */
	if (completion_done(&sm->init_done))
		goto online;
	dev_info(sm->dev, "download complete; sending boot command\n");
	{
		u32 in, flen = ALIGN(S5XXX_SIT_HDR + 4, 8);

		s5xxx_sit_header(sm, scratch, S5XXX_SIT_HDR + 4);
		put_unaligned_le32(S5XXX_DL_FINISH, scratch + S5XXX_SIT_HDR);
		memset(scratch + S5XXX_SIT_HDR + 4, 0, flen - (S5XXX_SIT_HDR + 4));

		in = readl(sm->ipc + S5XXX_RAW_TXQ_HEAD);
		memcpy_toio(sm->ipc + S5XXX_RAW_TXQ_BUFF + in, scratch, flen);
		dma_wmb();
		writel((in + flen) % S5XXX_RAW_TXQ_SIZE,
		       sm->ipc + S5XXX_RAW_TXQ_HEAD);

		/* Nudge the CP to process the completion / boot MAIN. */
		s5xxx_send_doorbell(sm, S5XXX_DB_MSG);

		for (i = 0; i < 500; i++) {
			if (readl(sm->ipc + S5XXX_RAW_TXQ_TAIL) ==
			    readl(sm->ipc + S5XXX_RAW_TXQ_HEAD))
				break;
			if (completion_done(&sm->init_done))
				goto online;
			usleep_range(1000, 2000);
		}
		dev_info(sm->dev,
			 "boot cmd: txq %#x/%#x rxq %#x/%#x cp2ap %#x (drained %s)\n",
			 readl(sm->ipc + S5XXX_RAW_TXQ_HEAD),
			 readl(sm->ipc + S5XXX_RAW_TXQ_TAIL),
			 readl(sm->ipc + S5XXX_RAW_RXQ_HEAD),
			 readl(sm->ipc + S5XXX_RAW_RXQ_TAIL),
			 readl(sm->ipc + S5XXX_IPC_CP2AP_MSG),
			 i < 500 ? "yes" : "no");
	}
	ret = 0;
	goto done;

online:
	dev_info(sm->dev, "CP online mid-stream; download done\n");
	ret = 0;
done:
	kfree(scratch);
	return ret;
}

/*
 * Drive AP2CP_PARTIAL_RST_N (cp-partial-rst-gpios, gpp21-6) HIGH = deasserted,
 * mirroring the vendor power_on_cp().  This active-low line is a partial-reset
 * request the CP samples; if we leave it floating/low MAIN takes it as "AP wants
 * a partial reset" and resets itself ~200 ms after ONLINE (a purely CP-internal
 * reset, seen with a bare online).  The descriptor is requested output-high at
 * probe; re-assert here so a warm reload also lands it high.
 */
static void s5xxx_drive_partial_rst(struct s5xxx_modem *sm)
{
	if (!sm->cp_partial_rst)
		return;
	gpiod_set_value_cansleep(sm->cp_partial_rst, 1);
}

/*
 * Stage the GNSS receiver's firmware into its shared-memory window.  Optional:
 * without it the receiver simply never starts, which does not affect the modem,
 * so a missing image is a note rather than an error.
 */
static void s5xxx_load_gnss_fw_locked(struct s5xxx_modem *sm);

/*
 * The codeload paces itself on the CP's boot-channel replies and branches on
 * the receiver state an INIT reply reports.  After boot those replies would go
 * to the user-space gnss_boot port instead, leaving the codeload to read a
 * stale state -- and POWER_ON sent to a receiver that is already reset wedges
 * it until the CP reboots.  Claim the replies for the duration.
 */
static void s5xxx_load_gnss_fw(struct s5xxx_modem *sm)
{
	mutex_lock(&sm->gnss_codeload_lock);
	WRITE_ONCE(sm->gnss_codeload_active, true);
	s5xxx_load_gnss_fw_locked(sm);
	WRITE_ONCE(sm->gnss_codeload_active, false);
	mutex_unlock(&sm->gnss_codeload_lock);
}

static void s5xxx_load_gnss_fw_locked(struct s5xxx_modem *sm)
{
	const struct firmware *fw;
	char path[S5XXX_FW_PATH_MAX];

	if (sm->ipc_size < S5XXX_GNSS_FW_OFFSET + S5XXX_GNSS_FW_SIZE)
		return;

	s5xxx_fw_path(sm, path, sizeof(path), S5XXX_GNSS_FW);
	if (request_firmware_direct(&fw, path, sm->dev)) {
		dev_info(sm->dev, "no %s; GNSS receiver will not start\n",
			 path);
		return;
	}

	if (fw->size > S5XXX_GNSS_FW_SIZE || fw->size < 8) {
		dev_warn(sm->dev, "%s bad size %zu; skipping\n",
			 path, fw->size);
	} else {
		/* seg1 size lives in the image header at offset 4. */
		u32 hdr4 = get_unaligned_le32(fw->data + 4);

		if (hdr4 < S5XXX_GNSS_HDR_MIN || hdr4 > S5XXX_GNSS_HDR_MAX ||
		    hdr4 > fw->size - 4) {
			dev_warn(sm->dev, "%s header block %u; skipping\n",
				 path, hdr4);
		} else {
			s5xxx_gnss_codeload(sm, fw->data, fw->size, hdr4);
			dev_info(sm->dev,
				 "staged GNSS firmware (%zu bytes) and ran the codeload\n",
				 fw->size);
		}
	}

	release_firmware(fw);
}

/*
 * Drive the mask ROM up to a running bootloader: clear the boot status words,
 * arm the shared-memory IPC region, then feed it the BOOT section.  Shared by
 * the normal boot and the dump boot, which differ only in what the ROM does
 * with it and in everything that happens afterwards.
 */
static int s5xxx_boot_bootloader(struct s5xxx_modem *sm)
{
	struct pci_dev *pdev = sm->pdev;
	size_t bl1_size, btl_off, btl_size;
	int ret, i, attempt;

	for (attempt = 0; ; attempt++) {
		/*
		 * Clear ALL of the vendor clear_boot_stage() MSI status fields,
		 * not just boot_stage: after a CP crash the bootloader leaves
		 * flag_cafe=0xcafe and sub_boot_stage=0x1fff behind, and the ROM
		 * reads them on the next boot -- a stale flag_cafe wedges the CP
		 * at INIT_START (it never advances to PHONE_START).  Only a true
		 * power-off cleared it before; clearing them here does the same.
		 */
		writel(0, sm->msi + S5XXX_MSI_BOOT_STAGE);
		writel(0, sm->msi + S5XXX_MSI_SUB_BOOT_STAGE);
		writel(0, sm->msi + S5XXX_MSI_FLAG_CAFE);
		writel(0, sm->msi + S5XXX_MSI_OTP_VERSION);
		writel(0, sm->msi + S5XXX_MSI_DB_LOOP_CNT);
		writel(0, sm->msi + S5XXX_MSI_DB_RECEIVED);
		writel(0, sm->msi + S5XXX_MSI_BOOT_SIZE);
		s5xxx_init_control_messages(sm);

		/*
		 * Arm the shared-memory IPC region up front (vendor
		 * init_legacy_link in link_start_normal_boot, before BL1): the
		 * CP polls the SIT boot magic at IPC+0 to recognise the region,
		 * and MEM_ACCESS gates AP visibility.  Both must be live before
		 * the bootloader hands over to MAIN and starts the post-bounce
		 * INIT_START handshake.
		 */
		writel(S5XXX_SHM_BOOT_MAGIC, sm->ipc + S5XXX_IPC_MAGIC);
		writel(1, sm->ipc + S5XXX_IPC_MEM_ACCESS);
		/*
		 * Zero every FMT+RAW queue head/tail word (vendor
		 * init_legacy_link clears them all before boot).  We had only
		 * cleared the RAW download ring, leaving the FMT queue pointers
		 * at their power-on 0xffffffff; the CP's IPC validation rejects
		 * that and never leaves the bootloader.
		 */
		for (i = 0; i < S5XXX_IPC_Q_WORDS; i++)
			writel(0, sm->ipc + S5XXX_IPC_Q_HEAD_TAIL + 4 * i);

		/* Config (forced BAR0, MSI cap) must survive the re-link. */
		s5xxx_store_cfg(sm);

		/*
		 * The s5400 mask ROM boots in two stages (vendor
		 * start_normal_boot_bl1() then start_normal_boot_bootloader()):
		 * the BOOT section is split, each half fed through the same boot
		 * slot with its own message doorbell.  Stage 1 (BL1, first
		 * var->bl1_size bytes) drives boot_stage to bl1_done; stage 2 (the
		 * remainder, the "bootloader") drives it to boot_done.  The s5300
		 * ROM takes the whole section in a single doorbell instead.
		 */
		if (sm->var->two_stage_boot) {
			bl1_size = min_t(size_t, sm->var->bl1_size, sm->boot_size);
			btl_off  = sm->boot_off + bl1_size;
			btl_size = sm->boot_size - bl1_size;

			dev_info(sm->dev, "BL1 download (%#zx bytes at %pap+%#x)\n",
				 bl1_size, &sm->ipc_phys, S5XXX_BOOT_IMG_OFFSET);
			s5xxx_send_boot_image(sm, sm->boot_off, bl1_size);
			ret = s5xxx_poll_boot_stage(sm, sm->var->bl1_done);
			if (!ret) {
				dev_info(sm->dev,
					 "BL1 up; bootloader download (%#zx bytes)\n",
					 btl_size);
				s5xxx_send_boot_image(sm, btl_off, btl_size);
				ret = s5xxx_poll_boot_stage(sm, sm->var->boot_done);
			}
		} else {
			dev_info(sm->dev, "boot download (%#zx bytes at %pap+%#x)\n",
				 sm->boot_size, &sm->ipc_phys,
				 S5XXX_BOOT_IMG_OFFSET);
			s5xxx_send_boot_image(sm, sm->boot_off, sm->boot_size);
			ret = s5xxx_poll_boot_stage(sm, sm->var->boot_done);
		}
		if (!ret)
			return 0;
		if (attempt >= 1)
			return ret;

		/*
		 * Boot wedged (boot_stage stuck, sometimes err_report 0xc) --
		 * escalate to a genuine CP power cycle (down to boot ROM) which
		 * also relinks, then restore the endpoint config the reset wiped
		 * (doorbell BAR0, MSI capability -- the ROM derives its
		 * boot-status DMA target from the MSI address registers) and
		 * retry the download once.
		 */
		dev_warn(sm->dev, "boot wedged; escalating to a CP power cycle\n");
		ret = reset_control_reset(sm->cp_cold_rst);
		if (ret) {
			dev_err(sm->dev, "post-power-cycle relink failed: %d\n",
				ret);
			return ret;
		}
		/*
		 * Re-sync the core's idea of the endpoint's power state before
		 * touching the MSI capability.  A crash caught while the CP had
		 * the link parked leaves the endpoint D3hot *in software*: the
		 * park quiesced it and cleared bus-master, and relink_restore()
		 * -- the only path back to D0 -- never ran, because the relink
		 * itself failed on the dying CP.  The power cycle above put the
		 * hardware back in D0, but until the core agrees the MSI target
		 * write is silently dropped and the ROM boots with a zero
		 * boot-status DMA target: every recovery attempt then sits at
		 * boot_stage 0 and the crash reason is never decoded.
		 */
		pci_set_power_state(pdev, PCI_D0);
		s5xxx_restore_ep_cfg(sm);
		pci_set_master(pdev);
		s5xxx_restore_bridge_cfg(sm);
		zumapro_pcie_set_msi_target(sm->rc_dev, sm->msi_phys);
		s5xxx_verify_msi_target(sm);
	}
}

/*
 * Dump-boot the CP and print the crash reason.
 *
 * The CP's crash record lives at IPC+0x400000 but is ENCODED, so reading it
 * after a crash yields high-entropy noise.  Resetting with AP2CP_DUMP_NOTI
 * latched makes the ROM start its minidump agent instead of a normal boot; the
 * agent rewrites that record in place as an ASCII SRINFO/JSON blob naming the
 * assert.  So: dump-reset, re-run the PBL download to get the agent running,
 * then read what it left behind.  Only the bootloader stage runs -- no MAIN, no
 * re-link -- which is why this leaves the modem down until the next rebind.
 *
 * Deliberately manual (debugfs), not wired to the crash IRQ: an automatic
 * dump-boot on every crash would fight the normal boot path for the link.
 */
#define S5XXX_SRINFO_DUMP_MAX	2048

static void s5xxx_link_diag(struct s5xxx_modem *sm, const char *tag)
{
	u32 lnkcap = 0;
	u16 lnksta = 0, lnkctl2 = 0;

	/*
	 * EP-side config space over the live link: what the PBL left the CP
	 * endpoint advertising/targeting.  Read at the two dump-boot moments that
	 * differ -- right after the dump warm-reset (link trains) vs right after
	 * the PBL reaches boot_stage DONE (link then refuses to retrain) -- so the
	 * prime suspect (the EP reconfiguring its own width/speed during the PBL
	 * run) can be diffed straight from the endpoint.  Module-only (sm->pdev),
	 * so it stays hot-swappable; RC-side LTSSM is already logged by the relink
	 * attempts and reads L0 at both trained moments anyway.
	 */
	pcie_capability_read_dword(sm->pdev, PCI_EXP_LNKCAP, &lnkcap);
	pcie_capability_read_word(sm->pdev, PCI_EXP_LNKSTA, &lnksta);
	pcie_capability_read_word(sm->pdev, PCI_EXP_LNKCTL2, &lnkctl2);
	dev_info(sm->dev,
		 "link_diag[%s]: EP LNKSTA %#x (CLS %u NLW %u) LNKCAP %#x (SLS %u MLW %u) LNKCTL2 %#x\n",
		 tag, lnksta, lnksta & PCI_EXP_LNKSTA_CLS,
		 (lnksta & PCI_EXP_LNKSTA_NLW) >> PCI_EXP_LNKSTA_NLW_SHIFT,
		 lnkcap, lnkcap & PCI_EXP_LNKCAP_SLS,
		 (lnkcap & PCI_EXP_LNKCAP_MLW) >> 4, lnkctl2);
}

static int s5xxx_dump_boot(struct s5xxx_modem *sm)
{
	const char *fw_name;
	u8 *buf;
	int ret, i;

	/* A reset is what earns the CP another relink budget. */
	sm->relink_failures = 0;

	if (sm->pbl)
		return -EBUSY;			/* a boot is already in flight */

	if (of_property_read_string(sm->dev->of_node, "firmware-name", &fw_name))
		fw_name = "tegu/cp_pbl.bin";
	ret = request_firmware(&sm->pbl, fw_name, sm->dev);
	if (ret) {
		dev_err(sm->dev, "dump boot: no %s: %d\n", fw_name, ret);
		return ret;
	}
	s5xxx_find_boot(sm);

	/*
	 * Quiesce runtime PM first (downstream start_dump_boot(): "do not handle
	 * cp2ap_wakeup irq during dump process").  Left armed, the wakeup IRQ
	 * races the dump boot for the link: pm_work relinks behind our back while
	 * the CP is still bringing its own PHY up, which parks the LTSSM in
	 * Polling and every retrain then fails with -110.
	 */
	mutex_lock(&sm->pcie_onoff_lock);
	if (sm->pm_armed) {
		disable_irq(sm->cp2ap_irq);
		sm->pm_armed = false;
	}
	mutex_unlock(&sm->pcie_onoff_lock);
	cancel_work_sync(&sm->pm_work);
	sm->link_up = true;

	dev_info(sm->dev, "dump boot: resetting the CP into minidump mode\n");
	ret = reset_control_reset(sm->cp_dump_rst);
	if (ret) {
		dev_err(sm->dev, "dump boot: reset/relink failed: %d\n", ret);
		goto out;
	}
	s5xxx_restore_ep_cfg(sm);
	pci_set_master(sm->pdev);
	s5xxx_restore_bridge_cfg(sm);
	zumapro_pcie_set_msi_target(sm->rc_dev, sm->msi_phys);
	s5xxx_link_diag(sm, "after-dump-reset");

	ret = s5xxx_boot_bootloader(sm);
	if (ret) {
		dev_err(sm->dev, "dump boot: bootloader did not come up: %d\n",
			ret);
		goto out;
	}
	s5xxx_link_diag(sm, "after-pbl-done");
	/*
	 * Bounce the PCIe link exactly as cpif start_dump_boot() does once the
	 * dump PBL reaches boot_stage DONE: poweroff -> wait CP2AP_WAKEUP ->
	 * poweron (s5100_poweroff_pcie / check_cp_status(false) /
	 * s5100_poweron_pcie in modem_ctrl_s5100.c).  The srinfo-decoding minidump
	 * agent runs in the stage the CP loads only AFTER this bounce, which is
	 * why the earlier no-bounce dump reached the PBL (srinfo head 03->09) but
	 * never decoded.  cpif source proves the dump-mode CP DOES re-request the
	 * link via CP2AP_WAKEUP -- but only after the AP powers the link down
	 * first (check_cp_status polls CP2AP_WAKEUP *after* poweroff); the earlier
	 * failed attempt waited without that ordering.  Reuse the proven
	 * normal-boot bounce primitives.
	 *
	 * Unlike the normal boot, do NOT ring LINK_ACK afterwards: cpif skips the
	 * link-ack doorbell while phone_state == CRASH_EXIT so the CP runs its
	 * minidump path instead of proceeding to MAIN (which would clobber the
	 * crash record).  A failed relink leaves the modem down (recoverable by
	 * rebind); with no LINK_ACK and a single attempt it cannot wedge the SoC.
	 */
	if (pci_set_power_state(sm->pdev, PCI_D3hot))
		dev_warn(sm->dev, "dump boot: could not D3hot before the bounce\n");
	dev_info(sm->dev,
		 "dump boot: PBL up (CP2AP_WAKEUP=%d); bouncing the link for the minidump agent\n",
		 gpiod_get_value_cansleep(sm->cp2ap_wakeup));
	ret = reset_control_assert(sm->link_rst);
	if (ret)
		goto out;
	ret = s5xxx_poll_cp_wakeup(sm);
	if (ret)
		goto out;
	ret = reset_control_deassert(sm->link_rst);
	if (ret) {
		dev_err(sm->dev, "dump boot: link re-establishment failed: %d\n",
			ret);
		goto out;
	}
	pci_set_power_state(sm->pdev, PCI_D0);
	s5xxx_restore_ep_cfg(sm);
	pci_set_master(sm->pdev);
	zumapro_pcie_set_msi_target(sm->rc_dev, sm->msi_phys);
	s5xxx_restore_bridge_cfg(sm);
	s5xxx_verify_msi_target(sm);

	buf = kmalloc(S5XXX_SRINFO_DUMP_MAX, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto out;
	}

	/* Poll for the decoded record for up to 30 s (60 x 500 ms). */
	for (i = 0; i < 60; i++) {
		memcpy_fromio(buf, sm->ipc + S5XXX_IPC_SRINFO_OFFSET, 8);
		if (!memcmp(buf, "SRINFO", 6)) {
			dev_info(sm->dev,
				 "dump boot: SRINFO magic after %d ms\n",
				 i * 500);
			break;
		}
		msleep(500);
	}
	if (i == 60)
		dev_info(sm->dev,
			 "dump boot: no SRINFO magic after 30 s (head follows)\n");

	memcpy_fromio(buf, sm->ipc + S5XXX_IPC_SRINFO_OFFSET,
		      S5XXX_SRINFO_DUMP_MAX);
	dev_info(sm->dev, "dump boot: srinfo record follows\n");
	print_hex_dump(KERN_INFO, "s5xxx srinfo: ", DUMP_PREFIX_OFFSET, 16, 1,
		       buf, S5XXX_SRINFO_DUMP_MAX, true);
	kfree(buf);
out:
	release_firmware(sm->pbl);
	sm->pbl = NULL;
	return ret;
}

/*
 * The CP boot log as text.  The length word is written by the CP, so treat it
 * as untrusted: anything that does not fit the buffer means "nothing useful
 * here" rather than a read past the region.
 */
static ssize_t s5xxx_bootlog_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct s5xxx_modem *sm = file->private_data;
	char buf[S5XXX_IPC_BOOTLOG_SIZE];
	u32 len;

	if (sm->ipc_size < S5XXX_IPC_BOOTLOG_OFFSET + S5XXX_IPC_BOOTLOG_SIZE)
		return -ENODEV;

	len = readl(sm->ipc + S5XXX_IPC_BOOTLOG_OFFSET);
	if (!len || len > S5XXX_IPC_BOOTLOG_SIZE - S5XXX_IPC_BOOTLOG_TEXT)
		return 0;

	memcpy_fromio(buf, sm->ipc + S5XXX_IPC_BOOTLOG_OFFSET +
			   S5XXX_IPC_BOOTLOG_TEXT, len);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

/*
 * The four ring cursors and the link state behind them, for catching a stalled
 * control plane in the act.
 *
 * A capture shows what crossed the link, not what is sitting in a ring waiting
 * to: a CP that has written its response and an AP that has not drained it
 * look exactly like a CP that has not answered.  rxq head != tail here says
 * which -- the CP's data is in the ring and the SEND_FMT that should have
 * brought us in never arrived.
 */
static void s5xxx_rings_one(struct seq_file *m, const char *name, u32 size,
			    u32 head_off, u32 tail_off, const char *what)
{
	struct s5xxx_modem *sm = m->private;
	u32 head = readl(sm->ipc + head_off);
	u32 tail = readl(sm->ipc + tail_off);

	seq_printf(m, "%-6s head %#08x tail %#08x %s %u of %#x\n", name, head,
		   tail, what,
		   (head < size && tail < size) ?
			   s5xxx_circ_usage(size, head, tail) : 0,
		   size);
}

static int s5xxx_rings_show(struct seq_file *m, void *v)
{
	struct s5xxx_modem *sm = m->private;
	unsigned long flags;
	bool link_up, db_reserved, main_armed;

	spin_lock_irqsave(&sm->lock, flags);
	link_up = sm->link_up;
	db_reserved = sm->db_reserved;
	main_armed = sm->main_armed;
	spin_unlock_irqrestore(&sm->lock, flags);

	seq_printf(m, "online %u link_up %u main_armed %u db_reserved %u fmt_busy %u\n",
		   READ_ONCE(sm->online) ? 1 : 0, link_up, main_armed, db_reserved,
		   time_before(jiffies, READ_ONCE(sm->fmt_busy_until)) ? 1 : 0);

	/*
	 * The rings live in the AP's reserved carveout, not across the link, so
	 * these reads are valid whether the link is up or parked -- which is the
	 * point: a stall with the link down is exactly what wants inspecting.
	 */
	s5xxx_rings_one(m, "fmt tx", S5XXX_FMT_TXQ_SIZE, S5XXX_FMT_TXQ_HEAD,
			S5XXX_FMT_TXQ_TAIL, "pending");
	s5xxx_rings_one(m, "fmt rx", S5XXX_FMT_RXQ_SIZE, S5XXX_FMT_RXQ_HEAD,
			S5XXX_FMT_RXQ_TAIL, "undrained");
	s5xxx_rings_one(m, "raw tx", S5XXX_RAW_TXQ_SIZE, S5XXX_RAW_TXQ_HEAD,
			S5XXX_RAW_TXQ_TAIL, "pending");
	s5xxx_rings_one(m, "raw rx", S5XXX_RAW_RXQ_SIZE, S5XXX_RAW_RXQ_HEAD,
			S5XXX_RAW_RXQ_TAIL, "undrained");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(s5xxx_rings);

/*
 * Holding the dump open stops the ring overwriting itself, so the file a reader
 * walks is consistent from the first byte to the last and the records it gains
 * while being read are only ever appended to its end.
 */
static int s5xxx_sitdump_open(struct inode *inode, struct file *file)
{
	struct s5xxx_modem *sm = inode->i_private;
	unsigned long flags;

	file->private_data = sm;
	spin_lock_irqsave(&sm->cap.lock, flags);
	sm->cap.readers++;
	spin_unlock_irqrestore(&sm->cap.lock, flags);
	return 0;
}

static int s5xxx_sitdump_release(struct inode *inode, struct file *file)
{
	struct s5xxx_modem *sm = file->private_data;
	unsigned long flags;

	spin_lock_irqsave(&sm->cap.lock, flags);
	sm->cap.readers--;
	spin_unlock_irqrestore(&sm->cap.lock, flags);
	return 0;
}

/*
 * The capture, as a plain file of records, oldest first.  A lap splits the
 * kept records into two regions of the buffer and this is where they are put
 * back in order, so nothing downstream of here has to know the ring exists.
 */
static ssize_t s5xxx_sitdump_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct s5xxx_modem *sm = file->private_data;
	struct s5xxx_capture *c = &sm->cap;
	size_t off[2], seg[2], pos, done = 0;
	unsigned long flags;
	int i;

	if (*ppos < 0)
		return -EINVAL;
	pos = *ppos;

	spin_lock_irqsave(&c->lock, flags);
	if (!c->buf) {
		spin_unlock_irqrestore(&c->lock, flags);
		return 0;
	}
	off[0] = c->tail;
	seg[0] = (c->wrapped ? c->limit : c->head) - c->tail;
	off[1] = 0;
	seg[1] = c->wrapped ? c->head : 0;
	spin_unlock_irqrestore(&c->lock, flags);

	for (i = 0; i < 2 && count; i++) {
		size_t n;

		if (pos >= seg[i]) {
			pos -= seg[i];
			continue;
		}
		n = min(count, seg[i] - pos);
		if (copy_to_user(buf + done, c->buf + off[i] + pos, n))
			return done ? (ssize_t)done : -EFAULT;
		done += n;
		count -= n;
		pos = 0;
	}
	*ppos += done;
	return done;
}

static const struct file_operations s5xxx_sitdump_fops = {
	.owner	 = THIS_MODULE,
	.open	 = s5xxx_sitdump_open,
	.release = s5xxx_sitdump_release,
	.read	 = s5xxx_sitdump_read,
	.llseek	 = default_llseek,
};

static ssize_t s5xxx_capture_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct s5xxx_modem *sm = file->private_data;
	struct s5xxx_capture *c = &sm->cap;
	unsigned long flags;
	size_t kept;
	char line[128];
	int n;

	spin_lock_irqsave(&c->lock, flags);
	kept = c->wrapped ? (c->limit - c->tail) + c->head : c->head - c->tail;
	n = scnprintf(line, sizeof(line),
		      "%u %zu %zu %llu gnss=%u evicted=%llu frozen=%u\n",
		      c->on ? 1 : 0, kept, c->size, c->dropped,
		      c->gnss ? 1 : 0, c->evicted, c->frozen ? 1 : 0);
	spin_unlock_irqrestore(&c->lock, flags);
	return simple_read_from_buffer(buf, count, ppos, line, n);
}

/*
 * Write 1 to start a capture and 0 to stop one.  Starting allocates the buffer
 * and discards whatever the last capture left, so a run always begins at
 * record zero; stopping keeps the buffer so the dump can still be read.  The
 * capture runs from probe, so this is for discarding a run or for picking one
 * up again after a CP crash froze it.
 */
static ssize_t s5xxx_capture_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	struct s5xxx_modem *sm = file->private_data;
	struct s5xxx_capture *c = &sm->cap;
	unsigned long flags;
	void *fresh = NULL;
	bool on;
	int ret;

	ret = kstrtobool_from_user(buf, count, &on);
	if (ret)
		return ret;

	/* Allocate outside the lock; the recorder runs in the hard IRQ. */
	if (on && !c->buf) {
		fresh = vmalloc(S5XXX_CAP_DEFAULT_SIZE);
		if (!fresh)
			return -ENOMEM;
	}

	spin_lock_irqsave(&c->lock, flags);
	if (on) {
		if (fresh && !c->buf) {
			c->buf = fresh;
			c->size = S5XXX_CAP_DEFAULT_SIZE;
			fresh = NULL;
		}
		c->head = 0;
		c->tail = 0;
		c->limit = 0;
		c->wrapped = false;
		c->dropped = 0;
		c->evicted = 0;
		c->frozen = false;
		WRITE_ONCE(c->on, true);
	} else {
		WRITE_ONCE(c->on, false);
	}
	spin_unlock_irqrestore(&c->lock, flags);

	vfree(fresh);
	dev_info(sm->dev, "SIT capture %s\n", on ? "started" : "stopped");
	return count;
}

/* Whether the capture also keeps the GNSS receiver's diagnostic stream. */
static ssize_t s5xxx_capture_gnss_write(struct file *file,
					const char __user *buf,
					size_t count, loff_t *ppos)
{
	struct s5xxx_modem *sm = file->private_data;
	bool on;
	int ret;

	ret = kstrtobool_from_user(buf, count, &on);
	if (ret)
		return ret;
	WRITE_ONCE(sm->cap.gnss, on);
	return count;
}

static const struct file_operations s5xxx_capture_gnss_fops = {
	.owner	= THIS_MODULE,
	.open	= simple_open,
	.write	= s5xxx_capture_gnss_write,
	.llseek	= default_llseek,
};

static const struct file_operations s5xxx_capture_fops = {
	.owner	= THIS_MODULE,
	.open	= simple_open,
	.read	= s5xxx_capture_read,
	.write	= s5xxx_capture_write,
	.llseek	= default_llseek,
};

static const struct file_operations s5xxx_bootlog_fops = {
	.owner	= THIS_MODULE,
	.open	= simple_open,
	.read	= s5xxx_bootlog_read,
	.llseek	= default_llseek,
};

/*
 * The whole srinfo region, raw, so it can be pulled off and searched without a
 * kernel build per hypothesis: the minidump agent's decoded record carries an
 * 8-byte magic somewhere in these 3 MB and is not necessarily at offset 0.
 */
static ssize_t s5xxx_srinfo_read(struct file *file, char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct s5xxx_modem *sm = file->private_data;
	size_t max = min_t(size_t, S5XXX_IPC_SRINFO_SIZE,
			   sm->ipc_size - S5XXX_IPC_SRINFO_OFFSET);
	ssize_t ret;
	void *buf;

	if (*ppos >= max)
		return 0;
	count = min_t(size_t, count, max - *ppos);
	count = min_t(size_t, count, SZ_64K);

	buf = kmalloc(count, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy_fromio(buf, sm->ipc + S5XXX_IPC_SRINFO_OFFSET + *ppos, count);
	ret = simple_read_from_buffer(ubuf, count, &(loff_t){ 0 }, buf, count);
	if (ret > 0)
		*ppos += ret;
	kfree(buf);
	return ret;
}

static const struct file_operations s5xxx_srinfo_fops = {
	.owner	= THIS_MODULE,
	.open	= simple_open,
	.read	= s5xxx_srinfo_read,
	.llseek	= default_llseek,
};

static int s5xxx_dump_boot_set(void *data, u64 val)
{
	struct s5xxx_modem *sm = data;

	if (!val)
		return 0;
	return s5xxx_dump_boot(sm);
}
DEFINE_DEBUGFS_ATTRIBUTE(s5xxx_dump_boot_fops, NULL, s5xxx_dump_boot_set,
			 "%llu\n");

/*
 * Send the INIT_END the PHONE_START handler deferred, once the control ports
 * exist and, if user space is quick enough, once one of them has a reader.
 * See S5XXX_LISTENER_TIMEOUT for why the wait is short and why expiring is
 * not an error.
 */
static void s5xxx_release_cp(struct s5xxx_modem *sm)
{
	if (!wait_for_completion_timeout(&sm->cp_release, S5XXX_LISTENER_TIMEOUT))
		dev_info(sm->dev,
			 "no control-port reader yet; releasing the CP anyway\n");

	s5xxx_send_ipc_irq(sm, S5XXX_CMD(S5XXX_CMD_INIT_END));
}

static void s5xxx_boot_work(struct work_struct *work)
{
	struct s5xxx_modem *sm = container_of(work, struct s5xxx_modem,
					      boot_work);
	struct pci_dev *pdev = sm->pdev;
	int ret;

	s5xxx_drive_partial_rst(sm);

	ret = s5xxx_boot_bootloader(sm);
	if (ret)
		goto out_fw;

	/* Clear boot_stage before the re-link (vendor clears it here too). */
	writel(0, sm->msi + S5XXX_MSI_BOOT_STAGE);
	dev_info(sm->dev,
		 "bootloader up (boot_stage done); re-establishing the link\n");

	/*
	 * Vendor start_normal_boot_bootloader(): after the bootloader the CP
	 * drops the PCIe link and re-requests it via CP2AP_WAKEUP.  Only a FULL
	 * teardown + re-establishment (pcie_poweroff -> pcie_poweron, NOT an
	 * in-place retrain) re-arms the CP's inbound DMA -- it will not read the
	 * MAIN image ring or raise INIT_START until the AP tears the link down,
	 * brings it back, restores the endpoint config and rings the link-ack.
	 * Mirror the vendor PM save/restore around the drop.
	 */
	if (pci_set_power_state(pdev, PCI_D3hot))
		dev_warn(sm->dev, "could not D3hot the CP before the re-link\n");
	ret = reset_control_assert(sm->link_rst);
	if (ret)
		goto out_fw;
	ret = s5xxx_poll_cp_wakeup(sm);
	if (ret)
		goto out_fw;
	ret = reset_control_deassert(sm->link_rst);
	if (ret) {
		dev_err(sm->dev, "link re-establishment failed: %d\n", ret);
		goto out_fw;
	}
	pci_set_power_state(pdev, PCI_D0);
	s5xxx_restore_ep_cfg(sm);
	pci_set_master(pdev);

	/*
	 * link_up()'s host_init re-ran dw_pcie_setup_rc, which reset the RC's MSI
	 * receive address back to its default page.  Re-drive it to the modem MSI
	 * carveout (vendor pcie_set_msi_ctrl_addr(), called right after
	 * pcie_poweron) so the CP's INIT_START MSI lands where we can see it --
	 * without this the CP drains the ring but its INIT_START notification is
	 * delivered to the wrong address and the handshake never completes.  Then
	 * re-open the bridge window and re-arm the endpoint-side MSI target.
	 */
	zumapro_pcie_set_msi_target(sm->rc_dev, sm->msi_phys);
	s5xxx_restore_bridge_cfg(sm);
	s5xxx_verify_msi_target(sm);

	/*
	 * Ring the PCIe link-ack doorbell the CP bootloader waits for (vendor
	 * s5100_poweron_pcie: intval_ap2cp_pcie_link_ack = 0x1000e, DT index 0xe
	 * -- a DIFFERENT doorbell from the boot-image msg doorbell) so it leaves
	 * the bootloader to read the MAIN ring and raise INIT_START.
	 */
	s5xxx_send_doorbell(sm, S5XXX_DB_LINK_ACK);

	/*
	 * The CP's DDR is self-powered, so a stale MAIN survives even the rail
	 * cycle and the bootloader happily re-runs it -- an instance that
	 * handshaked against the PREVIOUS session's rings.  It would drain our
	 * txq and answer nothing (an AT write is consumed, no reply).  So drop
	 * any handshake it raised mid-boot and always re-stream MAIN, so it
	 * re-runs INIT_START/PHONE_START against the rings we just cleared.
	 */
	reinit_completion(&sm->init_done);
	reinit_completion(&sm->cp_release);
	dev_info(sm->dev, "forcing a fresh MAIN download\n");

	/*
	 * Cold CP (MAIN not resident -- e.g. first boot after a full CP power
	 * loss): fall back to streaming the firmware sections into the NORM_RAW
	 * ring (cbd's post-bounce std_dl download).  Then wait again.
	 */
	dev_info(sm->dev, "no resident MAIN; streaming firmware to the CP\n");
	ret = s5xxx_download_main(sm);
	release_firmware(sm->pbl);
	sm->pbl = NULL;
	if (ret) {
		dev_err(sm->dev, "firmware download failed: %d\n", ret);
		return;
	}

	dev_info(sm->dev, "firmware streamed; waiting for CP INIT_START\n");
	/*
	 * The CP acks every boot frame into the RX ring; cbd consumes each ack
	 * (bootdump_read) as it goes, so by the end rxq.tail == rxq.head.  We
	 * blasted the frames without reading the acks, so drain the RX ring now
	 * -- the CP appears to gate "download accepted -> boot MAIN" on the AP
	 * having consumed them.  Keep draining while we wait, and log the CP's
	 * progress so a stuck handshake is visible.
	 */
	{
		int s;

		u32 fmt_dumped = 0;

		for (s = 0; s < 150; s++) {
			u32 fh = readl(sm->ipc + S5XXX_FMT_RXQ_HEAD);

			/*
			 * MSI-loss fallback: a deep (S5910 DCXO) cold cycle
			 * resets the CP's MSI capability, so its INIT_START /
			 * PHONE_START land in cp2ap_msg but no interrupt fires
			 * and we wedge.  Poll the command handler here so the
			 * handshake still completes; harmless when the MSI does
			 * fire (the handler no-ops on an already-processed cmd).
			 */
			s5xxx_irq_handler(0, sm);

			writel(readl(sm->ipc + S5XXX_RAW_RXQ_HEAD),
			       sm->ipc + S5XXX_RAW_RXQ_TAIL);
			/* If the CP posted an FMT control message, dump it once. */
			if (fh && fh != fmt_dumped) {
				u32 n = min_t(u32, fh, 64);

				print_hex_dump(KERN_INFO, "s5xxx fmt: ",
					       DUMP_PREFIX_OFFSET, 16, 1,
					       sm->ipc + S5XXX_FMT_RXQ_BUFF, n, false);
				fmt_dumped = fh;
			}
			if (completion_done(&sm->init_done))
				break;
			if (s % 10 == 0)
				dev_info(sm->dev,
					 "wait %ds: irq %u cp2ap %#x sub %#x txq %#x/%#x rxq %#x/%#x fmt %#x/%#x\n",
					 s / 10, sm->irq_count,
					 readl(sm->ipc + S5XXX_IPC_CP2AP_MSG),
					 readl(sm->msi + S5XXX_MSI_SUB_BOOT_STAGE),
					 readl(sm->ipc + S5XXX_RAW_TXQ_HEAD),
					 readl(sm->ipc + S5XXX_RAW_TXQ_TAIL),
					 readl(sm->ipc + S5XXX_RAW_RXQ_HEAD),
					 readl(sm->ipc + S5XXX_RAW_RXQ_TAIL),
					 fh, readl(sm->ipc + S5XXX_FMT_RXQ_TAIL));
			msleep(100);
		}
	}

	if (!completion_done(&sm->init_done)) {
		dev_err(sm->dev,
			"CP handshake timed out (cp2ap %#x boot_stage %#x sub %#x err %#x cafe %#x)\n",
			readl(sm->ipc + S5XXX_IPC_CP2AP_MSG),
			readl(sm->msi + S5XXX_MSI_BOOT_STAGE),
			readl(sm->msi + S5XXX_MSI_SUB_BOOT_STAGE),
			readl(sm->msi + S5XXX_MSI_ERR_REPORT),
			readl(sm->msi + S5XXX_MSI_FLAG_CAFE));
		return;
	}

	/*
	 * Publish the control ports, let user space attach, then release the CP.
	 * The GNSS codeload stays on the far side of the release, where it has
	 * always run, and its ports are published after it.
	 */
	s5xxx_online(sm);
	s5xxx_release_cp(sm);
	dev_info(sm->dev, "CP is ONLINE\n");
	s5xxx_load_gnss_fw(sm);
	s5xxx_publish_gnss(sm);
	return;

out_fw:
	release_firmware(sm->pbl);
	sm->pbl = NULL;
}

static int s5xxx_map_region(struct s5xxx_modem *sm, const char *name,
			    phys_addr_t *phys, resource_size_t *size,
			    void __iomem **map)
{
	struct device_node *np;
	struct reserved_mem *rmem;
	int idx;

	idx = of_property_match_string(sm->dev->of_node, "memory-region-names",
				       name);
	if (idx < 0)
		return idx;
	np = of_parse_phandle(sm->dev->of_node, "memory-region", idx);
	if (!np)
		return -ENOENT;
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return -ENOENT;

	*phys = rmem->base;
	if (size)
		*size = rmem->size;
	/*
	 * Non-cached: the CP reads the staged PBL and writes boot/IPC state
	 * by PCIe DMA, and the HSI1 IO-coherency plumbing is not set up yet.
	 */
	*map = devm_ioremap_wc(sm->dev, rmem->base, rmem->size);
	if (!*map)
		return -ENOMEM;

	return 0;
}

static int s5xxx_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct pci_host_bridge *bridge;
	struct s5xxx_modem *sm;
	const char *fw_name;
	u16 cmd;
	int ret, i;

	/*
	 * The root port carries the same 144d:a5a5 ID as the endpoint behind
	 * it, so this driver is offered both.  -ENODEV is how a PCI driver says
	 * "not mine" and leaves the device for the port driver.
	 */
	if (pci_pcie_type(pdev) != PCI_EXP_TYPE_ENDPOINT)
		return -ENODEV;

	sm = devm_kzalloc(dev, sizeof(*sm), GFP_KERNEL);
	if (!sm)
		return -ENOMEM;

	/*
	 * Which modem this is comes from the device tree, not the PCI ID: every
	 * variant's mask ROM enumerates as 144d:a5a5, and what differs is the
	 * boot shape and the firmware layout, which the board describes.
	 */
	sm->var = of_device_get_match_data(dev);
	if (!sm->var)
		return dev_err_probe(dev, -ENODEV,
				     "no modem variant for this endpoint\n");
	sm->dev = dev;
	sm->pdev = pdev;
	spin_lock_init(&sm->lock);
	spin_lock_init(&sm->tx_lock);
	spin_lock_init(&sm->cap.lock);
	/*
	 * Capture from the moment the driver is live rather than from whenever
	 * someone thinks to ask for it: the sequence worth having is the CP's
	 * boot and first attach, and that is over before a shell can be
	 * reached. Writing 1 to the control file restarts it from record zero.
	 */
	sm->cap.buf = vmalloc(S5XXX_CAP_DEFAULT_SIZE);
	if (sm->cap.buf) {
		sm->cap.size = S5XXX_CAP_DEFAULT_SIZE;
		sm->cap.on = true;
	} else {
		dev_warn(dev, "no buffer for the SIT capture\n");
	}
	mutex_init(&sm->pcie_onoff_lock);
	init_completion(&sm->init_done);
	init_completion(&sm->cp_release);
	init_completion(&sm->gnss_rsp);
	INIT_WORK(&sm->boot_work, s5xxx_boot_work);
	ret = devm_mutex_init(&pdev->dev, &sm->gnss_codeload_lock);
	if (ret)
		return ret;
	INIT_WORK(&sm->pm_work, s5xxx_pm_work);
	init_waitqueue_head(&sm->fmt_tx_wq);
	INIT_LIST_HEAD(&sm->fmt_tx_queue);
	spin_lock_init(&sm->fmt_tx_queue_lock);
	for (i = 0; i < S5XXX_OEM_PORTS; i++) {
		static const struct {
			u8 ch;
			const char *name;
		} fmt_chs[S5XXX_OEM_PORTS] = {
			{ S5XXX_CH_OEM0 + 0, "oem_ipc0" },
			{ S5XXX_CH_OEM0 + 1, "oem_ipc1" },
			{ S5XXX_CH_OEM0 + 2, "oem_ipc2" },
			{ S5XXX_CH_OEM0 + 3, "oem_ipc3" },
			{ S5XXX_CH_OEM0 + 4, "oem_ipc4" },
			{ S5XXX_CH_OEM0 + 5, "oem_ipc5" },
			{ S5XXX_CH_OEM0 + 6, "oem_ipc6" },
			{ S5XXX_CH_OEM0 + 7, "oem_ipc7" },
			{ S5XXX_CH_RCS0,     "rcs0" },
			{ S5XXX_CH_WFS0,     "wfc0" },
		};

		sm->oem[i].sm = sm;
		sm->oem[i].ch = fmt_chs[i].ch;
		sm->oem[i].name = fmt_chs[i].name;
		mutex_init(&sm->oem[i].tx_msg_lock);
		/* On the FMT ring, so the CP may fragment towards us. */
		sm->oem[i].rx = devm_kzalloc(dev, sizeof(*sm->oem[i].rx),
					     GFP_KERNEL);
		if (!sm->oem[i].rx)
			return -ENOMEM;
	}
	for (i = 0; i < S5XXX_RAW_PORTS; i++) {
		static const struct {
			u8 ch;
			const char *name;
		} raw_chs[S5XXX_RAW_PORTS] = {
			{ S5XXX_CH_CPLOG,    "dm0" },
			{ S5XXX_CH_LOOPBACK, "loopback" },
			{ S5XXX_CH_RCS1,     "rcs1" },
			{ S5XXX_CH_WFS1,     "wfc1" },
			{ S5XXX_CH_OEM_TEST, "oem_test" },
		};

		sm->raw[i].sm = sm;
		sm->raw[i].ch = raw_chs[i].ch;
		sm->raw[i].name = raw_chs[i].name;
		mutex_init(&sm->raw[i].tx_msg_lock);
		/* NORM_RAW: single-frame only, so no reassembly state. */
	}
	for (i = 0; i < S5XXX_SIT_PORTS; i++) {
		sm->sit[i].sm = sm;
		sm->sit[i].ch = S5XXX_CH_FMT + i;
		mutex_init(&sm->sit[i].tx_msg_lock);
		sm->sit[i].rx = devm_kzalloc(dev, sizeof(*sm->sit[i].rx),
					     GFP_KERNEL);
		if (!sm->sit[i].rx)
			return -ENOMEM;
	}
	sm->link_up = true;	/* boot handshake rings directly; PM arms at ONLINE */
	pci_set_drvdata(pdev, sm);

	/*
	 * The handful of root-complex hooks left take the controller's device.
	 * It is the host bridge's parent, so there is no phandle to follow and
	 * no question of whether it is bound: this driver only runs at all
	 * because that controller enumerated the endpoint.
	 */
	bridge = pci_find_host_bridge(pdev->bus);
	if (!bridge || !bridge->dev.parent)
		return dev_err_probe(dev, -ENODEV, "no host bridge\n");
	sm->rc_dev = bridge->dev.parent;

	/*
	 * The root port forwards everything the AP and the audio coprocessor
	 * send to this device, and a relink's controller reset drops its
	 * config.  Keep a copy of the state the core set up so each bounce can
	 * put it back, rather than rebuilding the window by hand.
	 */
	sm->bridge = pci_upstream_bridge(pdev);
	if (!sm->bridge)
		return dev_err_probe(dev, -ENODEV, "no upstream bridge\n");

	/*
	 * Take a copy of both ends while the core's assignment is still live in
	 * the hardware.  Everything from here on resets one or both: the CP
	 * power cycle below clears the endpoint's config space, and the relink
	 * inside it soft-resets the controller and takes the root port's window
	 * with it.  Restoring is how the assignment survives; nothing in this
	 * driver may reinvent it, because the audio coprocessor reaches the CP
	 * through the same addresses.
	 */
	pci_save_state(pdev);
	pci_save_state(sm->bridge);

	/*
	 * The root complex publishes these once its host is up, so asking for
	 * them is also how this driver waits for a controller that can carry
	 * the CP's mid-boot relink.
	 */
	sm->link_rst = devm_reset_control_get_exclusive(dev, "link");
	if (IS_ERR(sm->link_rst)) {
		ret = dev_err_probe(dev, PTR_ERR(sm->link_rst),
				    "no link reset\n");
		goto err_out;
	}
	sm->cp_cold_rst = devm_reset_control_get_exclusive(dev, "cp-cold");
	if (IS_ERR(sm->cp_cold_rst)) {
		ret = dev_err_probe(dev, PTR_ERR(sm->cp_cold_rst),
				    "no CP cold reset\n");
		goto err_out;
	}
	sm->cp_dump_rst = devm_reset_control_get_exclusive(dev, "cp-dump");
	if (IS_ERR(sm->cp_dump_rst)) {
		ret = dev_err_probe(dev, PTR_ERR(sm->cp_dump_rst),
				    "no CP dump reset\n");
		goto err_out;
	}


	sm->cp2ap_wakeup = devm_gpiod_get(dev, "cp2ap-wakeup", GPIOD_IN);
	if (IS_ERR(sm->cp2ap_wakeup)) {
		ret = dev_err_probe(dev, PTR_ERR(sm->cp2ap_wakeup),
				    "failed to get CP2AP_WAKEUP\n");
		goto err_out;
	}

	/* CP2AP_PHONE_ACTIVE crash monitor; optional (diagnosis only). */
	sm->cp_active = devm_gpiod_get_optional(dev, "cp2ap-active", GPIOD_IN);
	if (IS_ERR(sm->cp_active)) {
		ret = dev_err_probe(dev, PTR_ERR(sm->cp_active),
				    "failed to get CP2AP_PHONE_ACTIVE\n");
		goto err_out;
	}

	/*
	 * AP2CP_PARTIAL_RST_N: driven high (deasserted) so MAIN does not read it
	 * as a partial-reset request and self-reset after ONLINE.  Optional -- CPs
	 * that do not sample it (e.g. tegu s5300) simply omit the property.
	 */
	sm->cp_partial_rst = devm_gpiod_get_optional(dev, "cp-partial-rst",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sm->cp_partial_rst)) {
		ret = dev_err_probe(dev, PTR_ERR(sm->cp_partial_rst),
				    "failed to get AP2CP_PARTIAL_RST_N\n");
		goto err_out;
	}

	ret = s5xxx_map_region(sm, "ipc", &sm->ipc_phys, &sm->ipc_size,
			       &sm->ipc);
	if (ret) {
		dev_err_probe(dev, ret, "failed to map IPC carveout\n");
		goto err_out;
	}
	ret = s5xxx_map_region(sm, "msi", &sm->msi_phys, NULL, &sm->msi);
	if (ret) {
		dev_err_probe(dev, ret, "failed to map MSI carveout\n");
		goto err_out;
	}
	/*
	 * Optional: the pktproc carveout the CP DMAs downlink packets into.  We
	 * only publish a minimal DL info region here so MAIN arms its runtime IPC;
	 * a DT without it still boots (older overlays), MAIN just won't arm.
	 */
	if (s5xxx_map_region(sm, "pktproc", &sm->pktproc_phys, &sm->pktproc_size,
			     &sm->pktproc))
		dev_warn(dev, "no pktproc carveout mapped\n");

	if (of_property_read_string(dev->of_node, "firmware-name", &fw_name))
		fw_name = "tegu/cp_pbl.bin";
	ret = request_firmware(&sm->pbl, fw_name, dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to load %s\n", fw_name);
		goto err_out;
	}
	s5xxx_find_boot(sm);
	if (sm->boot_size > sm->ipc_size - S5XXX_BOOT_IMG_OFFSET) {
		ret = dev_err_probe(dev, -EFBIG, "PBL too large\n");
		goto err_fw;
	}

	dev_info(dev, "CP endpoint %s\n", pci_name(pdev));

	/*
	 * FULL CP power cycle (vendor gpio_power_offon_cp): genuinely powers the
	 * CP down and up so a crashed / self-reset MAIN is back in its boot ROM,
	 * then stream a fresh image.  A warm reset (CP_WRST pulse) cannot stop a
	 * running MAIN -- the fresh download then lands on it and wedges at
	 * INIT_START -- so the power cycle is the only path that always works,
	 * and it is what autoload needs anyway (on a real boot the CP is in its
	 * boot ROM, not a live endpoint).  The power cycle includes the relink,
	 * so there is no separate warm reset here.
	 */
	ret = reset_control_reset(sm->cp_cold_rst);
	if (ret)
		dev_warn(dev, "CP power cycle: no link (%d); continuing\n", ret);

	/*
	 * The cycle reset both ends.  Put the root port's window back before
	 * the endpoint's BARs, so that by the time anything is decoding there
	 * is something to forward it.
	 */
	s5xxx_restore_bridge_cfg(sm);
	s5xxx_restore_ep_cfg(sm);

	/*
	 * Downstream keeps every form of link PM off for the whole CP boot
	 * (L1SS only comes on from complete_normal_boot(), and its config
	 * accessors pin the link at L0 for each access).  The core enabled
	 * ASPM L1 at enumeration; take it back out before poking config
	 * space -- the mask ROM's config emulation has been seen returning
	 * garbled completions to rapid access bursts.
	 */
	pci_disable_link_state(sm->pdev, PCIE_LINK_STATE_L0S |
			       PCIE_LINK_STATE_L1 | PCIE_LINK_STATE_CLKPM);

	/* Before MSI allocation: the EP capability must carry the carveout. */
	ret = zumapro_pcie_set_msi_target(sm->rc_dev, sm->msi_phys);
	if (ret)
		goto err_fw;

	ret = s5xxx_setup_doorbell(sm);
	if (ret)
		goto err_fw;

	ret = pci_enable_device(sm->pdev);
	if (ret) {
		dev_err(dev, "pci_enable_device: %d\n", ret);
		goto err_fw;
	}
	pci_set_master(sm->pdev);
	/* MSE by hand: BAR0 is programmed behind the PCI core's back. */
	pci_read_config_word(sm->pdev, PCI_COMMAND, &cmd);
	pci_write_config_word(sm->pdev, PCI_COMMAND, cmd | PCI_COMMAND_MEMORY);

	/*
	 * The core caches the MSI capability offset at enumeration time; if
	 * the mask ROM exposed its capability list late, re-look it up so
	 * vector allocation does not fail on a stale zero.
	 */
	if (!sm->pdev->msi_cap) {
		sm->pdev->msi_cap = pci_find_capability(sm->pdev,
							PCI_CAP_ID_MSI);
		dev_warn(dev, "MSI capability re-lookup: %#x\n",
			 sm->pdev->msi_cap);
	}

	/*
	 * Dormant belt-and-braces: if the walk still comes up empty, probe
	 * the DW-default offset downstream hardcodes (print_msi_register())
	 * and install it directly, logging what the raw reads see.
	 */
	if (!sm->pdev->msi_cap) {
		u16 w40, w50, w52;
		u32 hdr;

		pci_read_config_word(sm->pdev, 0x40, &w40);
		pci_read_config_word(sm->pdev, S5XXX_ROM_MSI_CAP, &w50);
		pci_read_config_word(sm->pdev, S5XXX_ROM_MSI_CAP + 2, &w52);
		pci_read_config_dword(sm->pdev, S5XXX_ROM_MSI_CAP, &hdr);
		dev_warn(dev,
			 "MSI cap probe: w@0x40 %#06x w@0x50 %#06x w@0x52 %#06x dw@0x50 %#010x\n",
			 w40, w50, w52, hdr);
		if ((hdr & PCI_CAP_ID_MASK) == PCI_CAP_ID_MSI)
			sm->pdev->msi_cap = S5XXX_ROM_MSI_CAP;
	}

	/*
	 * Reserve the RC's own MSI vectors 0-3 so the modem's four vectors land
	 * at data base 4 (MME=2): MAIN raises INIT_START (and every MAIN-phase
	 * interrupt) on MSI message 4, which then lands on the endpoint's vector
	 * 0 where s5xxx_irq_handler() sees it.  Without this the CP drains the
	 * whole download but its INIT_START MSI is unrepresentable and the
	 * handshake never completes.
	 */
	ret = zumapro_pcie_reserve_msi_base(sm->rc_dev, S5XXX_MSI_VECTORS);
	if (ret) {
		dev_err(dev, "reserving MSI base failed: %d\n", ret);
		goto err_disable;
	}

	/*
	 * Request up to four vectors, but this mask ROM only advertises MMC=0
	 * (one vector capable), so we get exactly one -- and with vectors 0-3
	 * reserved above, that single vector lands at MSI message-data base 4,
	 * which is where MAIN raises INIT_START (and the ROM its boot acks).
	 * That is all bring-up needs; the TX/pktproc vectors come with the data
	 * path.  request_irq() below is on the first (only) allocated vector.
	 */
	ret = pci_alloc_irq_vectors(sm->pdev, 1, S5XXX_MSI_VECTORS,
				    PCI_IRQ_MSI);
	if (ret < 0) {
		dev_err(dev, "MSI alloc: %d (power state %d, msi_cap %#x)\n",
			ret, sm->pdev->current_state, sm->pdev->msi_cap);
		goto err_disable;
	}
	sm->nvec = ret;
	dev_info(dev, "%d MSI vector(s) (reserved base 4)\n", ret);

	/*
	 * Wipe the stale control words BEFORE the MSI handler goes live.  The
	 * IPC carveout is AP DRAM that survives a CP power cycle / module
	 * reload, so cp2ap_msg keeps the previous session's value (e.g. 0xc8 =
	 * PHONE_START).  The boot ROM's first MSI would then make the handler
	 * process that stale PHONE_START, prematurely set sm->online=true and
	 * run init_ipc_queues -- so the REAL post-download PHONE_START is
	 * skipped, the runtime IPC magic (0xAA) is never written over the boot
	 * magic (0xBDBD), and MAIN self-resets ~123 ms after ONLINE seeing
	 * boot-magic at runtime.  Clearing cp2ap_msg here is the fix.
	 */
	writel(0, sm->ipc + S5XXX_IPC_AP2CP_MSG);
	writel(0, sm->ipc + S5XXX_IPC_CP2AP_MSG);
	sm->online = false;

	ret = request_irq(pci_irq_vector(sm->pdev, 0), s5xxx_irq_handler, 0,
			  "s5xxx-ipc", sm);
	if (ret)
		goto err_vectors;

	/*
	 * Vector 1 is the CP's cp2ap_status TX flow-control interrupt.  A vector
	 * that is never requested stays disabled in iMSI-RX, so the CP's suspend
	 * request would be dropped at the RC and uplink would keep flowing into a
	 * quiescing modem.  This mask ROM advertises MMC=0, so only one vector is
	 * usually allocated and there is nothing to hook; take it when the part
	 * does give us more.
	 */
	if (sm->nvec > 1) {
		ret = request_irq(pci_irq_vector(sm->pdev, 1),
				  s5xxx_tx_state_irq, 0, "s5xxx-tx-state", sm);
		if (ret)
			goto err_irq0;
	} else {
		dev_info(dev, "one MSI vector: CP TX flow control not hooked\n");
	}

	/*
	 * CP-driven runtime PCIe PM: the CP toggles CP2AP_WAKEUP to ask for the
	 * link back (or announce it is parking).  Requested disabled (IRQF_NO_AUTOEN)
	 * -- the boot path still polls this GPIO for the mid-boot re-link -- and
	 * enabled once the CP reaches ONLINE (PHONE_START).  Ordered wq: relinks
	 * must not race.
	 */
	/*
	 * Freezable: wake IRQs are enabled before resume_early reopens the
	 * always-on HSI1 S2MPU, and relinking in that window lets the CP fault
	 * its first shared-memory DMA.  A worker queued while frozen reads the
	 * current GPIO level once it thaws, so no edge is lost.
	 */
	sm->pm_wq = alloc_ordered_workqueue("s5xxx-pm", WQ_FREEZABLE);
	if (!sm->pm_wq) {
		ret = -ENOMEM;
		goto err_irq;
	}
	/* Ordered wq for the in-kernel RFS server; stateful ack ping-pong. */
	sm->cp2ap_irq = gpiod_to_irq(sm->cp2ap_wakeup);
	if (sm->cp2ap_irq < 0) {
		ret = dev_err_probe(dev, sm->cp2ap_irq, "CP2AP_WAKEUP to irq\n");
		goto err_wq;
	}
	/*
	 * Level, not edge: see s5xxx_cp2ap_wakeup_irq().  Armed for HIGH so that a
	 * line the CP has already raised fires as soon as the IRQ is enabled; the
	 * handler flips the polarity from there.
	 */
	ret = request_irq(sm->cp2ap_irq, s5xxx_cp2ap_wakeup_irq,
			  IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN,
			  "s5xxx-cp2ap-wakeup", sm);
	if (ret) {
		dev_err(dev, "CP2AP_WAKEUP request_irq: %d\n", ret);
		goto err_wq;
	}

	/*
	 * The CP asks for the link on this line, and it has to be able to do so
	 * while the AP is asleep -- otherwise an incoming call or SMS waits for
	 * something else to wake us.  Hand the line to the PM core as this
	 * device's wake IRQ so it is armed and disarmed around each suspend,
	 * and so a level arriving mid-suspend aborts it, rather than arming it
	 * once at probe and leaving it armed for the lifetime of the driver.
	 */
	ret = devm_device_init_wakeup(dev);
	if (ret) {
		dev_err(dev, "CP2AP_WAKEUP init_wakeup: %d\n", ret);
		goto err_cp2ap_irq;
	}
	ret = devm_pm_set_wake_irq(dev, sm->cp2ap_irq);
	if (ret) {
		dev_err(dev, "CP2AP_WAKEUP set_wake_irq: %d\n", ret);
		goto err_cp2ap_irq;
	}

	/*
	 * Armed from the start (unlike the wakeup IRQ): logs the CP coming
	 * alive during boot and any crash after ONLINE.  Non-fatal if missing.
	 */
	sm->cp_active_irq = -1;
	if (sm->cp_active) {
		int irq = gpiod_to_irq(sm->cp_active);

		if (irq >= 0 && !request_irq(irq, s5xxx_cp_active_irq,
					     IRQF_TRIGGER_RISING |
					     IRQF_TRIGGER_FALLING,
					     "s5xxx-cp-active", sm))
			sm->cp_active_irq = irq;
		else
			dev_warn(dev, "CP2AP_PHONE_ACTIVE irq unavailable\n");
	}

	sm->dbgfs = debugfs_create_dir("s5xxx-modem", NULL);
	debugfs_create_file("dump_boot", 0200, sm->dbgfs, sm,
			    &s5xxx_dump_boot_fops);
	debugfs_create_file("bootlog", 0400, sm->dbgfs, sm, &s5xxx_bootlog_fops);
	debugfs_create_file("srinfo", 0400, sm->dbgfs, sm, &s5xxx_srinfo_fops);
	debugfs_create_file("capture", 0600, sm->dbgfs, sm, &s5xxx_capture_fops);
	debugfs_create_file("sitdump", 0400, sm->dbgfs, sm, &s5xxx_sitdump_fops);
	debugfs_create_file("rings", 0400, sm->dbgfs, sm, &s5xxx_rings_fops);
	debugfs_create_file("capture_gnss", 0200, sm->dbgfs, sm,
			    &s5xxx_capture_gnss_fops);

	/* The oem/GEMS port (ch 0x82) comes up with the other CP channels at ONLINE. */
	schedule_work(&sm->boot_work);

	return 0;

err_cp2ap_irq:
	free_irq(sm->cp2ap_irq, sm);
err_wq:
	destroy_workqueue(sm->pm_wq);
err_irq:
	if (sm->nvec > 1)
		free_irq(pci_irq_vector(sm->pdev, 1), sm);
err_irq0:
	free_irq(pci_irq_vector(sm->pdev, 0), sm);
err_vectors:
	pci_free_irq_vectors(sm->pdev);
err_disable:
	pci_disable_device(sm->pdev);
err_fw:
	release_firmware(sm->pbl);
err_out:
	return ret;
}

static void s5xxx_remove(struct pci_dev *pdev)
{
	struct s5xxx_modem *sm = pci_get_drvdata(pdev);
	int i;

	debugfs_remove_recursive(sm->dbgfs);
	/* The files are gone, so nothing can read the capture any more. */
	WRITE_ONCE(sm->cap.on, false);
	vfree(sm->cap.buf);
	sm->cap.buf = NULL;

	/*
	 * Quiesce runtime PM first: free_irq() stops new wakeup IRQs and waits for
	 * the in-flight handler, so cancel_work_sync() then flushes the last relink
	 * before the endpoint state it touches goes away.
	 */
	free_irq(sm->cp2ap_irq, sm);
	if (sm->cp_active_irq >= 0)
		free_irq(sm->cp_active_irq, sm);
	cancel_work_sync(&sm->pm_work);
	destroy_workqueue(sm->pm_wq);

	cancel_work_sync(&sm->boot_work);
	if (sm->nvec > 1)
		free_irq(pci_irq_vector(sm->pdev, 1), sm);
	free_irq(pci_irq_vector(sm->pdev, 0), sm);
	/* Main IRQ gone -> no more DL drains or RFS enqueues. */
	for (i = 0; i < S5XXX_PDP_CH_COUNT; i++)
		if (sm->ndev[i])
			unregister_netdev(sm->ndev[i]); /* needs_free_netdev frees it */
	if (sm->gnss_dump_port)
		wwan_remove_port(sm->gnss_dump_port);
	if (sm->gnss_port)
		wwan_remove_port(sm->gnss_port);
	for (i = 0; i < S5XXX_OEM_PORTS; i++)
		if (sm->oem[i].port)
			wwan_remove_port(sm->oem[i].port);
	for (i = 0; i < S5XXX_RAW_PORTS; i++)
		if (sm->raw[i].port)
			wwan_remove_port(sm->raw[i].port);
	if (sm->rfs_port)
		wwan_remove_port(sm->rfs_port);
	for (i = 0; i < S5XXX_SIT_PORTS; i++)
		if (sm->sit[i].port)
			wwan_remove_port(sm->sit[i].port);
	if (sm->at_port)
		wwan_remove_port(sm->at_port);
	/* Ports are gone, so nothing can deliver these; drop partial messages. */
	for (i = 0; i < S5XXX_SIT_PORTS; i++)
		s5xxx_fmt_rx_reset(sm->sit[i].rx);
	for (i = 0; i < S5XXX_OEM_PORTS; i++)
		s5xxx_fmt_rx_reset(sm->oem[i].rx);
	release_firmware(sm->pbl);
	kfree(sm->pdev_cfg);
	kfree(sm->bridge_cfg);
	pci_free_irq_vectors(sm->pdev);
	pci_disable_device(sm->pdev);
	put_device(sm->rc_dev);
}

/*
 * System sleep.  The CP has to be told, because it reads AP2CP_PDA_ACTIVE as
 * the AP's liveness: left high while we are suspended it keeps addressing an AP
 * and an HSI1 fabric that are gone, and drops out of ONLINE instead of waiting.
 *
 * Refuse to suspend while CP2AP_WAKEUP is high.  That means the CP still wants
 * the PCIe link, and taking it away mid-transaction is how the control plane
 * gets lost.  Downstream allows this during a tracked voice call, having an
 * in-kernel notion of call state; there is none here, so reject every high
 * level and let the suspend be retried once the CP parks.
 */
/*
 * Park the link ourselves once the CP has let go of it.  At runtime the pm
 * worker parks on the CP2AP_WAKEUP falling edge, but by system-sleep prepare
 * that worker is frozen, so a link the CP had only just released stayed up
 * until the root complex tore it down in its noirq phase -- after PDA_ACTIVE
 * had dropped -- and the CP answered that surprise teardown by raising
 * CP2AP_WAKEUP again, which aborted the suspend.  Take the same orderly path
 * the worker would, so the CP sees an ordinary idle park.
 */
static int s5xxx_park_for_sleep(struct s5xxx_modem *sm)
{
	unsigned long flags;
	bool park;
	int ret = 0;

	mutex_lock(&sm->pcie_onoff_lock);
	if (!sm->link_up)
		goto out;

	msleep(S5XXX_PARK_SETTLE_MS);
	if (gpiod_get_value_cansleep(sm->cp2ap_wakeup)) {
		ret = -EBUSY;
		goto out;
	}

	spin_lock_irqsave(&sm->lock, flags);
	park = !sm->main_armed || (!s5xxx_tx_pending(sm) && !sm->db_reserved);
	if (park)
		sm->link_up = false;
	spin_unlock_irqrestore(&sm->lock, flags);

	if (park)
		reset_control_assert(sm->link_rst);
	else
		ret = -EBUSY;	/* an AP->CP frame is still in flight */
out:
	mutex_unlock(&sm->pcie_onoff_lock);
	if (ret) {
		dev_dbg(sm->dev, "CP link busy, aborting system suspend\n");
		pm_wakeup_event(sm->dev, 0);
	}
	return ret;
}

static int s5xxx_prepare(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	/*
	 * Nor while the CP is booting or being recovered, as downstream's
	 * suspend_cp() refuses whenever a CP that has been powered is not
	 * ONLINE.  The boot worker bounces the link and is not frozen, so a
	 * suspend that starts under it races the root complex's park: on
	 * komodo that hung the late suspend phase outright.  A CP that never
	 * came up at all (no firmware, say) does not hold suspend off.
	 */
	if (work_busy(&sm->boot_work) ||
	    (READ_ONCE(sm->ever_online) && !READ_ONCE(sm->online))) {
		dev_dbg(dev, "CP not online, aborting system suspend\n");
		pm_wakeup_event(dev, 0);
		return -EBUSY;
	}

	/*
	 * Give a CP that is just finishing up a moment to park first.  Right
	 * before system sleep, ModemManager narrows the CP's indication filter
	 * (and other userspace may talk to it too), so the CP has usually just
	 * been woken to answer and still holds the link: it parks about a second
	 * after it goes quiet.  Refusing at once turned nearly every
	 * `systemctl suspend` into a failure, and unlike Android's autosleep
	 * nothing retries one.  Stop waiting as soon as a real wakeup event
	 * aborts the suspend anyway.
	 */
	if (gpiod_get_value_cansleep(sm->cp2ap_wakeup)) {
		unsigned long until = jiffies +
				      msecs_to_jiffies(S5XXX_PREPARE_PARK_MS);

		do {
			msleep(20);
		} while (gpiod_get_value_cansleep(sm->cp2ap_wakeup) &&
			 !pm_wakeup_pending() && time_before(jiffies, until));
	}

	if (!gpiod_get_value_cansleep(sm->cp2ap_wakeup))
		return s5xxx_park_for_sleep(sm);

	/*
	 * Report it as a wakeup event rather than failing a later callback:
	 * the core then aborts at its next checkpoint, before anything has
	 * suspended, and the count userspace reads reflects that the CP is why.
	 * Failing suspend_noirq() instead would abort only after every device
	 * had suspended and unwind all of them again.
	 */
	dev_dbg(dev, "CP requests PCIe, aborting system suspend\n");
	pm_wakeup_event(dev, 0);

	return -EBUSY;
}

static int s5xxx_suspend_noirq(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	s5xxx_publish_kernel_time(sm);
	return zumapro_pcie_modem_set_ap_active(sm->rc_dev, false);
}

static int s5xxx_resume_noirq(struct device *dev)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	unsigned long flags;
	int ret;

	s5xxx_publish_kernel_time(sm);
	ret = zumapro_pcie_modem_set_ap_active(sm->rc_dev, true);

	/*
	 * The work runs only once pm_wq thaws, i.e. after every device resume
	 * callback has completed and the S2MPU is open again.
	 */
	spin_lock_irqsave(&sm->lock, flags);
	sm->resume_recheck = true;
	spin_unlock_irqrestore(&sm->lock, flags);
	queue_work(sm->pm_wq, &sm->pm_work);

	return ret;
}

static const struct dev_pm_ops s5xxx_pm_ops = {
	.prepare = s5xxx_prepare,
	NOIRQ_SYSTEM_SLEEP_PM_OPS(s5xxx_suspend_noirq, s5xxx_resume_noirq)
};

static const struct of_device_id s5xxx_of_match[] = {
	{ .compatible = "samsung,s5300-modem", .data = &s5xxx_variant_s5300 },
	{ .compatible = "samsung,s5400-modem", .data = &s5xxx_variant_s5400 },
	{ },
};

/*
 * Quiesce on system shutdown/reboot: stop every worker and IRQ path that
 * could touch the CP link.  Rebooting with an active instance once panicked
 * in the shutdown path (an access to a dead CP link throws an SError on this
 * SoC), so with autoload enabled this hook is load-bearing.
 */
static void s5xxx_shutdown(struct pci_dev *pdev)
{
	struct s5xxx_modem *sm = pci_get_drvdata(pdev);
	unsigned long flags;
	int i;

	if (!sm)
		return;

	/*
	 * Stop rmnet TX from ringing the doorbell on a link about to die.  Under
	 * the transmit lock, so a transmit already inside ul_xmit finishes before
	 * the gate closes rather than publishing into a ring nobody will drain.
	 */
	spin_lock_irqsave(&sm->tx_lock, flags);
	sm->ul_active = false;
	spin_unlock_irqrestore(&sm->tx_lock, flags);
	for (i = 0; i < S5XXX_PDP_CH_COUNT; i++)
		if (sm->ndev[i])
			netif_tx_disable(sm->ndev[i]);

	free_irq(sm->cp2ap_irq, sm);
	if (sm->cp_active_irq >= 0)
		free_irq(sm->cp_active_irq, sm);
	cancel_work_sync(&sm->pm_work);
	cancel_work_sync(&sm->boot_work);
	if (sm->nvec > 1)
		free_irq(pci_irq_vector(sm->pdev, 1), sm);
	free_irq(pci_irq_vector(sm->pdev, 0), sm);
	dev_info(sm->dev, "quiesced for shutdown\n");
}

/*
 * Re-run the GNSS codeload on demand.
 *
 * The receiver can stop asserting its SPI ready line part way through a
 * session, and nothing in user space revives it: the CHPP transport then fails
 * every write with -ETIMEDOUT until the image is staged and started again.
 * That used to mean reloading this module, which takes the modem down with it.
 * Expose the codeload instead, so whoever owns the receiver can recover it by
 * itself -- kepler-gnssd pokes this before each attempt.
 *
 * Safe against a receiver that is still running: the codeload branches on the
 * state INIT reports and tears a live receiver down rather than powering it on.
 */
static ssize_t gnss_codeload_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct s5xxx_modem *sm = dev_get_drvdata(dev);

	if (!sm)
		return -ENODEV;
	if (!READ_ONCE(sm->online))
		return -EAGAIN;

	s5xxx_load_gnss_fw(sm);

	return count;
}
static DEVICE_ATTR_WO(gnss_codeload);

static struct attribute *s5xxx_attrs[] = {
	&dev_attr_gnss_codeload.attr,
	NULL,
};
ATTRIBUTE_GROUPS(s5xxx);

/*
 * Every variant's mask ROM enumerates as the same ID, so this table only says
 * "a Samsung modem endpoint"; which one it is comes from the device tree.
 */
static const struct pci_device_id s5xxx_pci_ids[] = {
	{ PCI_DEVICE(S5XXX_PCI_VENDOR_ID, S5XXX_PCI_DEVICE_ID) },
	{ }
};
MODULE_DEVICE_TABLE(pci, s5xxx_pci_ids);

static struct pci_driver s5xxx_driver = {
	.name		= "s5xxx-modem",
	.id_table	= s5xxx_pci_ids,
	.probe		= s5xxx_probe,
	.remove		= s5xxx_remove,
	.shutdown	= s5xxx_shutdown,
	.dev_groups	= s5xxx_groups,
	.driver	= {
		.of_match_table	= s5xxx_of_match,
		.pm		= pm_sleep_ptr(&s5xxx_pm_ops),
		/*
		 * Probe boots the CP: it stages the bootloader, bounces the
		 * link and waits out a shared-memory handshake, which is
		 * seconds of work.  Do not hold up the rest of the bus for it.
		 */
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_pci_driver(s5xxx_driver);

/* Firmware the driver loads; all of it is staged under a fixed name. */
/*
 * MODULE_FIRMWARE is a build-time list, so the per-variant directory cannot be
 * folded in the way the runtime paths are; name both families explicitly.
 */
#define S5XXX_MODULE_FIRMWARE(dir)					\
	MODULE_FIRMWARE("google/" dir "/" S5XXX_HANDOVER_FW);		\
	MODULE_FIRMWARE("google/" dir "/" S5XXX_CPSHA_FW);		\
	MODULE_FIRMWARE("google/" dir "/" S5XXX_HWCFG_FW);		\
	MODULE_FIRMWARE("google/" dir "/" S5XXX_RF_CFG_FW);		\
	MODULE_FIRMWARE("google/" dir "/" S5XXX_REPLAY_FW);		\
	MODULE_FIRMWARE("google/" dir "/efs/nv_normal.bin");		\
	MODULE_FIRMWARE("google/" dir "/efs/nv_protected.bin")

S5XXX_MODULE_FIRMWARE("s5300");
S5XXX_MODULE_FIRMWARE("s5400");

MODULE_DESCRIPTION("Samsung Exynos s5300/s5400 modem PCIe boot driver");
MODULE_LICENSE("GPL");
