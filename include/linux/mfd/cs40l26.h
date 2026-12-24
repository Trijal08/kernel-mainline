/* SPDX-License-Identifier: GPL-2.0
 *
 * CS40L26 Boosted Haptic Driver with Integrated DSP and Waveform Memory
 *
 * Copyright 2024 Cirrus Logic, Inc.
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * Modelled on the CS40L50 driver by James Ogletree <james.ogletree@cirrus.com>.
 * The two parts share the haptic programming model -- a Halo DSP holding a
 * waveform table, driven by writing a waveform index to a mailbox -- but not
 * the register map: CS40L26 places its control registers where CS35L41 does.
 */

#ifndef __MFD_CS40L26_H__
#define __MFD_CS40L26_H__

#include <linux/bits.h>
#include <linux/firmware/cirrus/cs_dsp.h>
#include <linux/workqueue.h>
#include <linux/gpio/consumer.h>
#include <linux/pm.h>
#include <linux/regmap.h>

/* Device identification */
#define CS40L26_DEVID			0x0
#define CS40L26_REVID			0x4
#define CS40L26_DEVID_MASK		GENMASK(23, 0)
#define CS40L26_REVID_MASK		GENMASK(7, 0)
#define CS40L26_DEVID_L26_A		0x40A260
#define CS40L26_DEVID_L26_B		0x40A26B
#define CS40L26_DEVID_L27_A		0x40A270
#define CS40L26_DEVID_L27_B		0x40A27B
#define CS40L26_REVID_A1		0xA1
#define CS40L26_REVID_B0		0xB0
#define CS40L26_REVID_B1		0xB1
#define CS40L26_REVID_B2		0xB2

/* Power management */
#define CS40L26_PWRMGT_CTL		0x2900
#define CS40L26_MEM_RDY			BIT(1)

/* Interrupts */
#define CS40L26_IRQ1_EINT_1		0x10010
#define CS40L26_IRQ1_EINT_2		0x10014
#define CS40L26_IRQ1_MASK_1		0x10110
#define CS40L26_IRQ1_MASK_2		0x10114

/* The firmware clears the mailbox to acknowledge a command */
#define CS40L26_DSP_VIRTUAL1_MBOX_1	0x13020

/* Mailbox commands */
#define CS40L26_PREVENT_HIBER		0x02000003
#define CS40L26_ALLOW_HIBER		0x02000004
#define CS40L26_SHUTDOWN		0x02000005
#define CS40L26_STOP_PLAYBACK		0x05000000

/* DSP */
#define CS40L26_XMEM_PACKED_0		0x2000000
#define CS40L26_SYS_INFO_ID		0x25E0000
#define CS40L26_XMEM_UNPACKED24_0	0x2800000
#define CS40L26_CORE_BASE		0x2B80000
#define CS40L26_CCM_CORE_CONTROL	0x2BC1000
#define CS40L26_YMEM_PACKED_0		0x2C00000
#define CS40L26_YMEM_UNPACKED24_0	0x3400000
#define CS40L26_PMEM_0			0x3800000

/* BIT(7) always has to be set, which cs_dsp_halo_start_core() does not do */
#define CS40L26_CCM_CORE_KILL		0x00000080
#define CS40L26_CCM_CORE_RESET		0x00000281

/* DSP state, as reported by the power management algorithm */
#define CS40L26_DSP_STATE_HIBERNATE	0
#define CS40L26_DSP_STATE_SHUTDOWN	1
#define CS40L26_DSP_STATE_STANDBY	2
#define CS40L26_DSP_STATE_ACTIVE	3
#define CS40L26_DSP_STATE_MASK		GENMASK(7, 0)
#define CS40L26_DSP_HALO_STATE_RUN	2

/* Timings */
#define CS40L26_RESET_PULSE_US		1500
#define CS40L26_CP_READY_US		6000
#define CS40L26_DSP_POLL_US		1000
#define CS40L26_DSP_TIMEOUT_COUNT	100
#define CS40L26_AUTOSUSPEND_MS		2000

/* The buzz generator of the firmware is used for FF_RUMBLE */
#define CS40L26_BUZZGEN_ALGO		0x4F202

/* Power-management algorithm: the DSP's own view of its power state */
#define CS40L26_PM_ALGO			0x1F206
#define CS40L26_PM_CUR_STATE_CTL	"PM_CUR_STATE"
#define CS40L26_PM_STATE_LOCKS_CTL	"PM_STATE_LOCKS"
#define CS40L26_DSP_STATE_STANDBY	2
#define CS40L26_DSP_STATE_ACTIVE	3
#define CS40L26_DSP_STATE_ATTEMPTS	5
#define CS40L26_DSP_LOCK3_WORD		2
#define CS40L26_DSP_LOCK3_MASK		BIT(1)
#define CS40L26_BUZZGEN_INDEX		0x1800081
#define CS40L26_BUZZGEN_FREQ_CTL	"BUZZ_EFFECTS2_BUZZ_FREQ"
#define CS40L26_BUZZGEN_LEVEL_CTL	"BUZZ_EFFECTS2_BUZZ_LEVEL"
#define CS40L26_BUZZGEN_DURATION_CTL	"BUZZ_EFFECTS2_BUZZ_DURATION"
/* The generator supports periods from 4 to 10 ms */
#define CS40L26_BUZZGEN_PERIOD_MIN	4
#define CS40L26_BUZZGEN_PERIOD_MAX	10
#define CS40L26_BUZZGEN_LEVEL_MAX	0xFF
/* The length is counted in units of four milliseconds */
#define CS40L26_BUZZGEN_MS_PER_UNIT	4
/* A request that names no length gets a click rather than an endless buzz */
#define CS40L26_BUZZGEN_MS_DFL		20

/* Firmware files */
#define CS40L26_FW			"cs40l26.wmfw"
#define CS40L26_WT			"cs40l26.bin"

/*
 * Variables of the ROM firmware, which are needed until the RAM firmware is
 * loaded
 */
struct cs40l26_rom_regs {
	u32 pm_cur_state;
	u32 dsp_halo_state;
};

struct cs40l26 {
	struct device *dev;
	struct regmap *regmap;
	/* Serialises firmware bring-up against the DSP's run state */
	struct mutex lock;
	struct cs_dsp dsp;
	struct gpio_desc *reset_gpio;
	const struct firmware *fw;
	const struct firmware *bin;
	const struct cs40l26_rom_regs *rom_regs;
	struct cs_dsp_coeff_ctl *buzz_freq;
	struct cs_dsp_coeff_ctl *buzz_level;
	struct cs_dsp_coeff_ctl *buzz_duration;
	struct cs_dsp_coeff_ctl *pm_cur_state;
	struct cs_dsp_coeff_ctl *pm_state_locks;
	/* Resets the part and reloads the firmware if it stops answering */
	struct work_struct recover_work;
	u32 devid;
	u32 revid;
};

int cs40l26_dsp_write(struct device *dev, struct regmap *regmap, u32 val);
int cs40l26_probe(struct cs40l26 *cs40l26);

extern const struct regmap_config cs40l26_regmap;
extern const struct dev_pm_ops cs40l26_pm_ops;

#endif /* __MFD_CS40L26_H__ */
