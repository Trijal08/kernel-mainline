// SPDX-License-Identifier: GPL-2.0-only
/*
 * Renesas (IDT) P9412 wireless power receiver
 *
 * Receives power from a Qi pad and hands it to a battery charger, which looks
 * at ONLINE and CURRENT_MAX of the power supply registered here. The charger
 * writes ONLINE to switch the receiver off while it uses another input. A write
 * to CURRENT_MAX is not a limit that stays: it means that the load was gone, so
 * start again from the lowest step and go up as with a new pad.
 *
 * Based on the driver by H0R1Z0N for the Pixel 7 Pro. The registers and the
 * order of the steps follow Google's p9221_charger driver.
 *
 * The chip lives on what it receives: without a pad it does not answer, and it
 * forgets all settings when the pad is gone. Left out on purpose are charging
 * other devices, the proprietary high power modes, and everything that writes
 * the memory of the chip.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

/* 16 bits, little endian, if not noted otherwise */
#define P9412_REG_CHIP_ID		0x00
#define P9412_REG_STATUS		0x34
#define P9412_REG_INT			0x36
#define P9412_REG_INT_ENABLE		0x38
#define P9412_REG_INT_CLEAR		0x3a
#define   P9412_INT_VOUT		BIT(7)
#define   P9412_INT_VRECT		BIT(6)
#define   P9412_INT_OVER_VOLTAGE	BIT(4)
#define   P9412_INT_OVER_CURRENT	BIT(3)
#define   P9412_INT_OVER_TEMP		BIT(2)
#define P9412_REG_END_POWER		0x3f	/* 8 bits */
#define   P9412_END_OVER_TEMP		0x03
#define   P9412_END_OVER_VOLTAGE	0x04
#define   P9412_END_OVER_CURRENT	0x05
#define P9412_REG_VOUT			0x42	/* mV */
#define P9412_REG_IOUT			0x44	/* mA */
#define P9412_REG_DIE_TEMP		0x46	/* degrees Celsius */
#define P9412_REG_MODE			0x4c	/* 8 bits */
#define   P9412_MODE_BPP		1
#define   P9412_MODE_EPP		2
#define P9412_REG_COMMAND		0x4e	/* 0 when done */
#define   P9412_COMMAND_CLEAR_INT	BIT(5)
#define   P9412_COMMAND_END_POWER	BIT(3)
#define P9412_REG_VOUT_SET		0x6c	/* 10 mV */
#define P9412_REG_FOD			0x70	/* 16 x 8 bits */
#define P9412_REG_Q_FACTOR		0x83	/* 8 bits */
#define P9412_REG_NEG_POWER		0x89	/* 8 bits, 500 mW */
#define P9412_REG_MIN_ON_TIME		0xd0	/* 8 bits */
#define   P9412_MIN_ON_TIME_40PCT	0x10
#define P9412_REG_MAX			0x1ff

#define P9412_CHIP_ID			0x9412
#define P9412_FOD_LEN			16

#define P9412_INT_USED			(P9412_INT_VOUT | P9412_INT_VRECT | \
					 P9412_INT_OVER_CURRENT | P9412_INT_OVER_TEMP)

/* What the charger may draw, on purpose below what the chip can do */
#define P9412_MAX_UA			700000
#define P9412_MAX_MW			5000
/* The same for a pad that promised at least 10 W, in steps of 500 mW */
#define P9412_10W_NEG_POWER		20
#define P9412_10W_MIN_MV		9000
#define P9412_10W_MAX_UA		1000000
#define P9412_10W_MAX_MW		10000
/* The pad cannot tell a coin from the device without the values of the board */
#define P9412_NO_FOD_UA			500000

/* A sudden load can end the transfer, so raise the current slowly */
#define P9412_START_UA			125000
#define P9412_STEP_UA			100000
#define P9412_STEP_MS			500

/* Most placements give this at once. More can be too much in the first seconds. */
#define P9412_SAFE_UA			500000
#define P9412_SETTLE_S			30
/*
 * In percent of the output voltage that is set. Below the first one there is no step
 * up to the safe current. Above that current, one step down below the second one.
 * Below the third one always go back to the first step.
 */
#define P9412_RAMP_VOUT			85
#define P9412_LOW_VOUT			90
#define P9412_COLLAPSED_VOUT		70
/* A device that is put down is still moved for so long */
#define P9412_MOVE_MS			2000
/* A transfer that ends this long after the last step did not end because of it */
#define P9412_TRY_MS			10000
/* A pad that held the current for this long is fine, so the device was lifted */
#define P9412_GOOD_MS			60000
/* So often in a row may a pad fail without a clear reason */
#define P9412_MAX_FAILS			4
/* A pad that stopped comes back after 1 to 3 s. Later it can be another one. */
#define P9412_AWAY_S			10

/* The values for EPP are for the higher voltages of that profile only */
#define P9412_EPP_FOD_MV		5500

/* So often may a pad be overloaded, each time with less */
#define P9412_MAX_TRIPS			3

#define P9412_MAX_VOUT_MV		14000
#define P9412_MAX_DIE_TEMP		80
/* No more current from the first one on, and less from the second, but not below this */
#define P9412_HOLD_DIE_TEMP		60
#define P9412_WARM_DIE_TEMP		65
#define P9412_WARM_UA			500000
/* How long the receiver stays off after a fault, or if the pad is of no use */
#define P9412_FAULT_MS			60000

#define P9412_POLL_MS			2000
/* The pad is gone if the chip does not answer for this long */
#define P9412_MISSING_MS		500
#define P9412_POWER_ON_MS		100
#define P9412_ID_TRIES			3
#define P9412_COMMAND_TRIES		5
#define P9412_END_POWER_TRIES		3
#define P9412_IRQ_MAX_PAUSE_MS		1000

/* What is known about the pad */
struct p9412_pad {
	int ceiling_ua;		/* more was too much, 0 without a limit */
	unsigned int fails;	/* without a clear reason, since the last step down */
	unsigned int start_fails;	/* in a row with the first step */
};

struct p9412 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	struct power_supply *psy;
	struct delayed_work work;
	int irq;
	u8 fod_bpp[P9412_FOD_LEN];
	u8 fod_epp[P9412_FOD_LEN];
	bool has_fod_bpp;
	bool has_fod_epp;
	u8 q_factor;
	bool blocked;		/* the charger uses another input */
	bool restart;		/* the charger wants to start again with less */
	int icl_ua;		/* CURRENT_MAX, 0 while offline */

	struct mutex lock;	/* protects the chip and what follows */
	bool powered;
	bool identified;
	bool dead;		/* another chip, never touch it again */
	bool paused;		/* after a fault, until resume_at */
	unsigned long resume_at;
	bool missing;		/* no answer since missing_since */
	unsigned long missing_since;
	unsigned long next_step;	/* the current stays until then */
	unsigned long stepped;	/* the last step up, or back to the first one */
	struct p9412_pad pad;
	unsigned int trips;	/* how often there was an over-current */
	int lost_ua;		/* the current when the input was lost, 0 if it was not */
	unsigned int lost_ms;	/* how long it had been that high */
	time64_t seen_at;	/* when the chip answered last, in seconds since boot */
	time64_t settled_at;	/* no more than P9412_SAFE_UA until then */
	bool will_restart;	/* the charger starts again without a failure */
	unsigned int irq_errors;
	bool fod_failed;
};

/*
 * What the charger may draw once the ramp is over. The mode and the negotiated
 * power (in steps of 500 mW) are those of the chip.
 */
static int p9412_max_current(unsigned int mode, unsigned int neg_power,
			     unsigned int vout_mv, bool has_fod)
{
	unsigned int max_ma = P9412_NO_FOD_UA / 1000;
	unsigned int max_mw = P9412_MAX_MW;

	/* The output is not on yet */
	if (!vout_mv)
		return P9412_START_UA;

	if (has_fod && (mode == P9412_MODE_BPP || mode == P9412_MODE_EPP))
		max_ma = P9412_MAX_UA / 1000;

	if (has_fod && mode == P9412_MODE_EPP && neg_power >= P9412_10W_NEG_POWER &&
	    vout_mv >= P9412_10W_MIN_MV) {
		max_ma = P9412_10W_MAX_UA / 1000;
		max_mw = P9412_10W_MAX_MW;
	}

	/* Leave 10 % of what the pad promised for the losses */
	if (mode == P9412_MODE_EPP && neg_power)
		max_mw = min(max_mw, neg_power * 450);

	return min(max_ma, max_mw * 1000 / vout_mv) * 1000;
}

/* One step less with each look at a warm chip, so that it does not have to stop */
static int p9412_warm_current(int now_ua, int max_ua, int temp)
{
	if (temp >= P9412_WARM_DIE_TEMP)
		return min(max_ua, max(now_ua - P9412_STEP_UA, P9412_WARM_UA));
	if (temp >= P9412_HOLD_DIE_TEMP)
		return min(max_ua, max(now_ua, P9412_WARM_UA));

	return max_ua;
}

/* The next step on the way up, while less is always taken at once */
static int p9412_ramp_current(int now_ua, int max_ua)
{
	return min(max_ua, now_ua ? now_ua + P9412_STEP_UA : P9412_START_UA);
}

/* The most that is tried again after this much was too much */
static int p9412_trip_current(int now_ua)
{
	return max(now_ua - P9412_STEP_UA, P9412_START_UA);
}

/* Also true while the output comes on or goes up to a new setting */
static bool p9412_vout_below(unsigned int vout_mv, unsigned int set_mv, unsigned int percent)
{
	return vout_mv * 100 < set_mv * percent;
}

/* No step up with a low output, and no more than the safe current at first */
static int p9412_pad_current(int now_ua, int max_ua, unsigned int vout_mv,
			     unsigned int set_mv, bool settled)
{
	if (p9412_vout_below(vout_mv, set_mv, now_ua < P9412_SAFE_UA ?
			     P9412_RAMP_VOUT : P9412_LOW_VOUT))
		max_ua = min(max_ua, max(now_ua, P9412_START_UA));
	if (!settled)
		max_ua = min(max_ua, P9412_SAFE_UA);

	return max_ua;
}

/*
 * Was it the current? Up to the safe one the device may still be moved into place,
 * and a transfer that ends also looks like a device that is lifted.
 */
static bool p9412_too_much(int now_ua, unsigned int held_ms, bool ended)
{
	if (now_ua > P9412_SAFE_UA)
		return !ended || held_ms < P9412_TRY_MS;

	return !ended && held_ms >= P9412_MOVE_MS;
}

/*
 * Stay one step lower if it was the current, or if this happens again and again.
 * Returns false if the pad cannot even hold the first step.
 */
static bool p9412_pad_failed(struct p9412_pad *pad, int now_ua, bool too_much)
{
	if (now_ua <= P9412_START_UA)
		return ++pad->start_fails < P9412_MAX_FAILS;

	pad->start_fails = 0;
	if (!too_much) {
		if (++pad->fails < P9412_MAX_FAILS)
			return true;
		/* On the way up this is not the current that the pad cannot hold */
		now_ua = max(now_ua, min_not_zero(pad->ceiling_ua, P9412_SAFE_UA));
	}

	pad->fails = 0;
	pad->ceiling_ua = p9412_trip_current(now_ua);
	return true;
}

/* The same for a transfer that ended, which costs nothing if it was good for long */
static bool p9412_pad_ended(struct p9412_pad *pad, int now_ua, unsigned int held_ms)
{
	if (held_ms >= P9412_GOOD_MS) {
		pad->fails = 0;
		pad->start_fails = 0;
		return true;
	}

	return p9412_pad_failed(pad, now_ua, p9412_too_much(now_ua, held_ms, true));
}

static int p9412_read16(struct p9412 *chip, unsigned int reg, u16 *val)
{
	__le16 raw;
	int ret;

	ret = regmap_bulk_read(chip->regmap, reg, &raw, sizeof(raw));
	if (ret)
		return ret;

	*val = le16_to_cpu(raw);
	return 0;
}

static int p9412_write16(struct p9412 *chip, unsigned int reg, u16 val)
{
	__le16 raw = cpu_to_le16(val);

	return regmap_bulk_write(chip->regmap, reg, &raw, sizeof(raw));
}

static int p9412_command(struct p9412 *chip, u16 command)
{
	u16 busy;
	int i, ret;

	for (i = 0; i < P9412_COMMAND_TRIES; i++) {
		ret = p9412_read16(chip, P9412_REG_COMMAND, &busy);
		if (ret)
			return ret;
		if (!busy)
			return p9412_write16(chip, P9412_REG_COMMAND, command);
		msleep(25);
	}

	return -EBUSY;
}

/* The line stays low until the command, clearing the bits is not enough */
static int p9412_clear_interrupts(struct p9412 *chip, u16 mask)
{
	int ret;

	ret = p9412_write16(chip, P9412_REG_INT_CLEAR, mask);
	if (ret)
		return ret;

	return p9412_command(chip, P9412_COMMAND_CLEAR_INT);
}

/*
 * The charger can write a property at any time, and its request must not wait
 * for a later run that takes the place of the one it started.
 */
static void p9412_queue(struct p9412 *chip, unsigned long delay)
{
	mod_delayed_work(system_freezable_wq, &chip->work, delay);
	if (READ_ONCE(chip->blocked) || READ_ONCE(chip->restart))
		mod_delayed_work(system_freezable_wq, &chip->work, 0);
}

static void p9412_forget_pad(struct p9412 *chip)
{
	chip->missing = false;
	chip->pad = (struct p9412_pad){};
	chip->lost_ua = 0;
	chip->trips = 0;
}

static void p9412_set_power(struct p9412 *chip, bool on)
{
	gpiod_set_value_cansleep(chip->enable_gpio, on);
	chip->powered = on;
	if (!on)
		p9412_forget_pad(chip);
}

static void p9412_set_current(struct p9412 *chip, int icl_ua)
{
	if (chip->icl_ua == icl_ua)
		return;

	if (!chip->icl_ua || !icl_ua)
		dev_dbg(chip->dev, "%s\n", icl_ua ? "online" : "offline");

	WRITE_ONCE(chip->icl_ua, icl_ua);
	power_supply_changed(chip->psy);
}

static void p9412_pause(struct p9412 *chip)
{
	p9412_set_current(chip, 0);
	p9412_set_power(chip, false);
	chip->paused = true;
	chip->resume_at = jiffies + msecs_to_jiffies(P9412_FAULT_MS);
	p9412_queue(chip, msecs_to_jiffies(P9412_FAULT_MS));
}

/* Go back to the first step, if it is beyond that, and wait before more is tried */
static void p9412_restart_ramp(struct p9412 *chip)
{
	if (chip->icl_ua > P9412_START_UA)
		p9412_set_current(chip, P9412_START_UA);
	chip->stepped = jiffies;
	chip->next_step = jiffies + msecs_to_jiffies(P9412_STEP_MS);
	chip->settled_at = ktime_get_boottime_seconds() + P9412_SETTLE_S;
}

/* Call this before the current is lowered */
static void p9412_input_lost(struct p9412 *chip)
{
	if (chip->lost_ua)
		return;

	chip->lost_ua = chip->icl_ua;
	chip->lost_ms = jiffies_to_msecs(jiffies - chip->stepped);
}

/* The pad stopped, or the device was lifted */
static void p9412_transfer_ended(struct p9412 *chip)
{
	struct p9412_pad pad;

	p9412_input_lost(chip);
	if (!chip->lost_ua)
		return;

	if (!p9412_pad_ended(&chip->pad, chip->lost_ua, chip->lost_ms)) {
		dev_dbg(chip->dev, "The pad cannot hold the first step\n");
		/* Do not try all the higher steps again after the pause */
		pad = chip->pad;
		p9412_pause(chip);
		chip->pad = pad;
	}
	chip->lost_ua = 0;
	/* The next pad starts with the first step anyway */
	chip->will_restart = false;
}

/*
 * The charger lost its input, even if the chip still answers, or it slept. What
 * that says about the pad is clear when the output comes back or the chip is gone.
 */
static void p9412_handle_restart(struct p9412 *chip)
{
	if (!READ_ONCE(chip->restart))
		return;

	if (!chip->will_restart && chip->icl_ua > P9412_START_UA)
		p9412_input_lost(chip);
	chip->will_restart = false;
	p9412_restart_ramp(chip);
	/* Not before the current is lower, see p9412_get_property() */
	smp_store_release(&chip->restart, false);
}

/*
 * Nothing else is known about another chip, so do not even clear its interrupt.
 * But a chip that loses its power in the middle of a transfer also gives a wrong
 * id, with ones in the place of what is missing, so read it more than once.
 */
static int p9412_identify(struct p9412 *chip)
{
	u16 id, last = 0;
	int i, ret;

	if (chip->identified)
		return 0;

	for (i = 0; i < P9412_ID_TRIES; i++) {
		if (i)
			msleep(20);

		ret = p9412_read16(chip, P9412_REG_CHIP_ID, &id);
		if (ret)
			return ret;
		if (id == P9412_CHIP_ID) {
			chip->identified = true;
			return 0;
		}
		if (id == U16_MAX || (i && id != last))
			return -ENXIO;
		last = id;
	}

	dev_err(chip->dev, "Unknown chip %#06x, not used\n", id);
	chip->dead = true;
	disable_irq_nosync(chip->irq);
	p9412_set_power(chip, false);
	return -ENODEV;
}

/* Tells a value that is too high from one that was read while the pad left */
static bool p9412_has_power(struct p9412 *chip)
{
	u16 id;

	return !p9412_read16(chip, P9412_REG_CHIP_ID, &id) && id == P9412_CHIP_ID;
}

/* End the transfer and stay away from the pad for a while */
static void p9412_fault(struct p9412 *chip, u8 reason, const char *what, int val)
{
	u16 status;
	int i;

	dev_err(chip->dev, "Stopped: %s (%d)\n", what, val);

	/* The charger should not draw anything when the power goes away */
	p9412_set_current(chip, 0);

	/* The pad may miss one. No answer means that it has stopped. */
	for (i = 0; i < P9412_END_POWER_TRIES; i++) {
		if (regmap_write(chip->regmap, P9412_REG_END_POWER, reason) ||
		    p9412_command(chip, P9412_COMMAND_END_POWER))
			break;
		/* Time to send it once, but the charger still gets this voltage */
		if (reason == P9412_END_OVER_VOLTAGE) {
			msleep(50);
			break;
		}
		msleep(500);
		if (READ_ONCE(chip->blocked) ||
		    p9412_read16(chip, P9412_REG_STATUS, &status))
			break;
	}

	p9412_pause(chip);
}

/*
 * Start again, but do not go as far as before while the device is on this pad.
 * Give up if that does not end it, or if it happens too often.
 */
static int p9412_over_current(struct p9412 *chip)
{
	int now_ua = chip->icl_ua;
	u16 status;
	int ret;

	chip->trips++;
	p9412_restart_ramp(chip);
	/*
	 * At the first step it is the output that came on and filled the capacitors
	 * behind it. That counts, but does not say anything about the pad. Above it
	 * this current was too much, whatever the restart made of it.
	 */
	if (now_ua > P9412_START_UA)
		chip->pad.ceiling_ua = p9412_trip_current(now_ua);

	/* The charger needs a moment to follow, and the chip to notice */
	msleep(50);
	ret = p9412_clear_interrupts(chip, P9412_INT_OVER_CURRENT);
	if (ret)
		return ret;
	msleep(50);
	ret = p9412_read16(chip, P9412_REG_STATUS, &status);
	if (ret)
		return ret;

	if (chip->trips < P9412_MAX_TRIPS && !(status & P9412_INT_OVER_CURRENT))
		return 0;
	if (!p9412_has_power(chip))
		return -ENXIO;

	p9412_fault(chip, P9412_END_OVER_CURRENT, "over-current, times", chip->trips);
	return 0;
}

/*
 * The enabled interrupts tell if the chip lost its settings, which also happens
 * when the device is lifted and put back between two polls. Set them last, so
 * that all of this is done again if a part of it failed.
 */
static int p9412_setup(struct p9412 *chip)
{
	u16 enabled;
	int ret;

	ret = p9412_read16(chip, P9412_REG_INT_ENABLE, &enabled);
	if (ret)
		return ret;
	if (enabled == P9412_INT_USED)
		return 0;

	/* Another pad may offer less, or more */
	if (ktime_get_boottime_seconds() - chip->seen_at > P9412_AWAY_S)
		p9412_forget_pad(chip);
	else
		p9412_transfer_ended(chip);
	if (chip->paused)
		return 0;
	p9412_restart_ramp(chip);

	if (chip->q_factor) {
		ret = regmap_write(chip->regmap, P9412_REG_Q_FACTOR, chip->q_factor);
		if (ret)
			return ret;
	}

	ret = p9412_clear_interrupts(chip, U16_MAX);
	if (ret)
		return ret;

	return p9412_write16(chip, P9412_REG_INT_ENABLE, P9412_INT_USED);
}

/*
 * Against voltage peaks in the coil with EPP, the value is from Google's driver.
 * Charging also works without it, so an error is only logged.
 */
static void p9412_set_min_on_time(struct p9412 *chip)
{
	unsigned int old;
	int ret;

	ret = regmap_read(chip->regmap, P9412_REG_MIN_ON_TIME, &old);
	if (!ret && old != P9412_MIN_ON_TIME_40PCT)
		ret = regmap_write(chip->regmap, P9412_REG_MIN_ON_TIME,
				   P9412_MIN_ON_TIME_40PCT);
	if (ret)
		dev_dbg(chip->dev, "Failed to set the minimum on-time: %d\n", ret);
}

/*
 * The chip reports the received power to the pad, corrected by these values of
 * the board, and the pad stops if too much of what it sends is missing. Return
 * whether the chip has them; if not, the next poll tries again.
 */
static bool p9412_set_fod(struct p9412 *chip, bool epp)
{
	const u8 *fod = epp ? chip->fod_epp : chip->fod_bpp;
	u8 now[P9412_FOD_LEN];

	if (epp ? !chip->has_fod_epp : !chip->has_fod_bpp)
		return false;

	if (!regmap_bulk_read(chip->regmap, P9412_REG_FOD, now, sizeof(now)) &&
	    !memcmp(now, fod, sizeof(now)))
		goto done;

	if (!regmap_bulk_write(chip->regmap, P9412_REG_FOD, fod, P9412_FOD_LEN) &&
	    !regmap_bulk_read(chip->regmap, P9412_REG_FOD, now, sizeof(now)) &&
	    !memcmp(now, fod, sizeof(now)))
		goto done;

	if (!chip->fod_failed)
		dev_warn(chip->dev, "Failed to set the FOD values, charging slowly\n");
	chip->fod_failed = true;
	return false;

done:
	chip->fod_failed = false;
	return true;
}

/* The pad needs a moment to follow the last step */
static void p9412_check_vout(struct p9412 *chip, unsigned int vout_mv, unsigned int set_mv)
{
	bool too_much;

	if (time_before(jiffies, chip->next_step))
		return;

	/* The output came back with less current, so the device was not lifted */
	if (chip->lost_ua && !p9412_vout_below(vout_mv, set_mv, P9412_RAMP_VOUT)) {
		too_much = p9412_too_much(chip->lost_ua, chip->lost_ms, false);
		p9412_pad_failed(&chip->pad, chip->lost_ua, too_much);
		chip->lost_ua = 0;
	}

	/*
	 * The same as a lost input, which the charger may not notice. Not right after a
	 * step, when the output may still go up from the voltage of BPP to that of EPP.
	 */
	if (chip->icl_ua > P9412_START_UA &&
	    time_after_eq(jiffies, chip->stepped + msecs_to_jiffies(P9412_MOVE_MS)) &&
	    p9412_vout_below(vout_mv, set_mv, P9412_COLLAPSED_VOUT)) {
		p9412_input_lost(chip);
		p9412_restart_ramp(chip);
		return;
	}

	if (chip->icl_ua <= P9412_SAFE_UA ||
	    !p9412_vout_below(vout_mv, set_mv, P9412_LOW_VOUT))
		return;

	dev_dbg(chip->dev, "Only %u of %u mV at %d uA\n", vout_mv, set_mv, chip->icl_ua);
	chip->pad.ceiling_ua = p9412_trip_current(chip->icl_ua);
}

/*
 * Look at the pad once. Returns the current that the charger may draw, 0 without
 * a pad or after a fault, or an error if the chip does not answer.
 */
static int p9412_check(struct p9412 *chip, u16 events)
{
	unsigned int mode, neg_power = 0;
	u16 status, vout, vout_set, temp;
	bool too_hot;
	int max_ua, ret;

	ret = p9412_identify(chip);
	if (ret)
		return ret;

	ret = p9412_read16(chip, P9412_REG_STATUS, &status);
	if (ret)
		return ret;
	if (!(status & P9412_INT_VRECT))
		return 0;

	ret = p9412_read16(chip, P9412_REG_DIE_TEMP, &temp);
	if (ret)
		return ret;
	ret = p9412_read16(chip, P9412_REG_VOUT, &vout);
	if (ret)
		return ret;

	events |= status;
	too_hot = (s16)temp >= P9412_MAX_DIE_TEMP || (events & P9412_INT_OVER_TEMP);
	if ((too_hot || vout > P9412_MAX_VOUT_MV || (events & P9412_INT_OVER_CURRENT)) &&
	    !p9412_has_power(chip))
		return -ENXIO;

	/* The voltage first, as this ends faster */
	if (vout > P9412_MAX_VOUT_MV) {
		p9412_fault(chip, P9412_END_OVER_VOLTAGE, "output voltage, mV", vout);
		return 0;
	}
	if (too_hot) {
		p9412_fault(chip, P9412_END_OVER_TEMP, "too hot, C", (s16)temp);
		return 0;
	}
	/* Not known to be reliable on this chip */
	if (status & P9412_INT_OVER_VOLTAGE)
		dev_warn_once(chip->dev, "Over-voltage reported at %u mV\n", vout);

	if (events & P9412_INT_OVER_CURRENT) {
		ret = p9412_over_current(chip);
		if (ret || chip->paused)
			return ret;
	}

	ret = p9412_setup(chip);
	if (ret || chip->paused)
		return ret;
	chip->seen_at = ktime_get_boottime_seconds();

	/* EPP is negotiated some time after the start as BPP */
	ret = regmap_read(chip->regmap, P9412_REG_MODE, &mode);
	if (ret)
		return ret;
	ret = p9412_read16(chip, P9412_REG_VOUT_SET, &vout_set);
	if (ret)
		return ret;
	if (mode == P9412_MODE_EPP) {
		ret = regmap_read(chip->regmap, P9412_REG_NEG_POWER, &neg_power);
		if (ret)
			return ret;
		p9412_set_min_on_time(chip);
	}

	max_ua = p9412_max_current(mode, neg_power, max(vout, vout_set * 10),
				   p9412_set_fod(chip, mode == P9412_MODE_EPP &&
						 vout_set * 10 > P9412_EPP_FOD_MV));

	max_ua = p9412_warm_current(chip->icl_ua, max_ua, (s16)temp);

	p9412_check_vout(chip, vout, vout_set * 10);

	return p9412_pad_current(chip->icl_ua, max_ua, vout, vout_set * 10,
				 chip->seen_at >= chip->settled_at);
}

/* Also runs for every interrupt, so all times are measured, not counted */
static void p9412_update(struct p9412 *chip, u16 events)
{
	unsigned long now;
	int max_ua, ua;

	max_ua = p9412_check(chip, events);
	if (chip->dead || chip->paused)
		return;

	now = jiffies;
	if (max_ua < 0) {
		/*
		 * There is no interrupt when the pad is gone, only no answer any
		 * more. One failed transfer can also have another reason.
		 */
		if (!chip->missing) {
			chip->missing = true;
			chip->missing_since = now;
		}
		if (time_before(now, chip->missing_since +
				     msecs_to_jiffies(P9412_MISSING_MS))) {
			p9412_queue(chip, msecs_to_jiffies(P9412_MISSING_MS));
			return;
		}
		max_ua = 0;
	}
	chip->missing = false;

	if (!max_ua) {
		/* The next pad comes with an interrupt, and may be the same one */
		p9412_transfer_ended(chip);
		p9412_set_current(chip, 0);
		p9412_restart_ramp(chip);
		chip->trips = 0;
		return;
	}

	/* The pad was of no use before the pause, but now it is, so start anew */
	if (chip->pad.start_fails >= P9412_MAX_FAILS && chip->icl_ua == P9412_START_UA &&
	    time_after_eq(now, chip->stepped + msecs_to_jiffies(P9412_GOOD_MS)))
		chip->pad = (struct p9412_pad){};

	if (chip->pad.ceiling_ua)
		max_ua = min(max_ua, chip->pad.ceiling_ua);

	if (!chip->icl_ua || max_ua < chip->icl_ua ||
	    time_after_eq(now, chip->next_step)) {
		ua = p9412_ramp_current(chip->icl_ua, max_ua);
		if (ua > chip->icl_ua)
			chip->stepped = now;
		p9412_set_current(chip, ua);
		chip->next_step = now + msecs_to_jiffies(ua > P9412_SAFE_UA ?
							 P9412_POLL_MS : P9412_STEP_MS);
	}

	p9412_queue(chip, max_ua > chip->icl_ua ? chip->next_step - now :
						  msecs_to_jiffies(P9412_POLL_MS));
}

static void p9412_work(struct work_struct *work)
{
	struct p9412 *chip = container_of(to_delayed_work(work), struct p9412, work);

	guard(mutex)(&chip->lock);

	if (chip->dead)
		return;

	p9412_handle_restart(chip);

	if (READ_ONCE(chip->blocked)) {
		p9412_set_current(chip, 0);
		p9412_set_power(chip, false);
		return;
	}

	if (chip->paused) {
		if (time_before(jiffies, chip->resume_at)) {
			p9412_queue(chip, chip->resume_at - jiffies);
			return;
		}
		chip->paused = false;
	}

	if (!chip->powered) {
		p9412_set_power(chip, true);
		/* Also if the chip was off so briefly that it kept its settings */
		p9412_restart_ramp(chip);
		/* After a pause nobody knows if the device was away */
		chip->seen_at = ktime_get_boottime_seconds();
		p9412_queue(chip, msecs_to_jiffies(P9412_POWER_ON_MS));
		return;
	}

	p9412_update(chip, 0);
}

static irqreturn_t p9412_irq(int irq, void *data)
{
	struct p9412 *chip = data;
	unsigned int pause_ms = 0;
	u16 events = 0;
	int ret;

	scoped_guard(mutex, &chip->lock) {
		if (chip->dead)
			break;

		ret = p9412_identify(chip);
		if (!ret)
			ret = p9412_read16(chip, P9412_REG_INT, &events);
		if (!ret && events)
			ret = p9412_clear_interrupts(chip, events);

		if (!ret && events) {
			chip->irq_errors = 0;
		} else {
			chip->irq_errors = min(chip->irq_errors + 1, 7);
			pause_ms = min(10 << chip->irq_errors, P9412_IRQ_MAX_PAUSE_MS);
		}

		/* What was read counts, also if it could not be cleared */
		if (chip->powered && !chip->paused && !READ_ONCE(chip->blocked)) {
			p9412_handle_restart(chip);
			p9412_update(chip, events);
		}
	}

	/*
	 * The line is still low if nobody could clear the interrupt. It is
	 * masked until this returns, so do not come back at once.
	 */
	if (pause_ms)
		msleep(pause_ms);

	return IRQ_HANDLED;
}

static const enum power_supply_property p9412_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_TEMP,
};

static int p9412_get_property(struct power_supply *psy,
			      enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct p9412 *chip = power_supply_get_drvdata(psy);
	/* Before the current, which the work lowers before it clears this */
	bool restart = smp_load_acquire(&chip->restart);
	int icl_ua = READ_ONCE(chip->icl_ua);
	unsigned int reg;
	u16 raw;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!icl_ua;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = restart ? min(icl_ua, P9412_START_UA) : icl_ua;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		reg = P9412_REG_VOUT;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		reg = P9412_REG_IOUT;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		reg = P9412_REG_DIE_TEMP;
		break;
	default:
		return -EINVAL;
	}

	/* No answer is not an error, the pad can go away at any time */
	if (!icl_ua || p9412_read16(chip, reg, &raw))
		return -ENODATA;

	val->intval = psp == POWER_SUPPLY_PROP_TEMP ? (s16)raw * 10 : raw * 1000;
	return 0;
}

/* For the charger, which can hold locks that must not wait for the chip */
static int p9412_set_property(struct power_supply *psy,
			      enum power_supply_property psp,
			      const union power_supply_propval *val)
{
	struct p9412 *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		if (READ_ONCE(chip->blocked) == !val->intval)
			return 0;
		WRITE_ONCE(chip->blocked, !val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* Less means the first step, from there it goes up as with a new pad */
		if (val->intval < P9412_START_UA)
			return -EINVAL;
		if (READ_ONCE(chip->icl_ua) <= val->intval)
			return 0;
		WRITE_ONCE(chip->restart, true);
		break;
	default:
		return -EINVAL;
	}

	mod_delayed_work(system_freezable_wq, &chip->work, 0);
	return 0;
}

static const struct power_supply_desc p9412_desc = {
	.name = "p9412",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = p9412_props,
	.num_properties = ARRAY_SIZE(p9412_props),
	.get_property = p9412_get_property,
	.set_property = p9412_set_property,
	.no_thermal = true,	/* there is no temperature without a pad */
};

static const struct regmap_config p9412_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = P9412_REG_MAX,
};

/* Before the power supply is gone, which can start the work */
static void p9412_shutdown(void *data)
{
	struct p9412 *chip = data;

	disable_delayed_work_sync(&chip->work);
	WRITE_ONCE(chip->icl_ua, 0);
	p9412_set_power(chip, false);
}

static int p9412_read_fod(struct p9412 *chip, const char *name, u8 *fod, bool *has_fod)
{
	int ret;

	if (!device_property_present(chip->dev, name))
		return 0;

	ret = device_property_read_u8_array(chip->dev, name, fod, P9412_FOD_LEN);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to read %s\n", name);

	*has_fod = true;
	return 0;
}

static int p9412_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct gpio_desc *dc_switch;
	struct p9412 *chip;
	int ret;

	chip = devm_kzalloc_obj(dev, *chip);
	if (!chip)
		return -ENOMEM;

	i2c_set_clientdata(client, chip);
	chip->dev = dev;
	chip->irq = client->irq;
	/* The charger may come later than the receiver */
	chip->will_restart = true;
	INIT_DELAYED_WORK(&chip->work, p9412_work);

	if (!chip->irq)
		return dev_err_probe(dev, -EINVAL, "Missing interrupt\n");

	ret = devm_mutex_init(dev, &chip->lock);
	if (ret)
		return ret;

	chip->regmap = devm_regmap_init_i2c(client, &p9412_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "Failed to initialize regmap\n");

	ret = p9412_read_fod(chip, "idt,fod-bpp", chip->fod_bpp, &chip->has_fod_bpp);
	if (ret)
		return ret;

	ret = p9412_read_fod(chip, "idt,fod-epp", chip->fod_epp, &chip->has_fod_epp);
	if (ret)
		return ret;

	device_property_read_u8(dev, "idt,q-factor", &chip->q_factor);

	/*
	 * Connects the receiver to the battery side for the high power modes.
	 * Here that would feed the receiver from the battery, so keep it open.
	 */
	dc_switch = devm_gpiod_get_optional(dev, "dc-switch", GPIOD_OUT_LOW);
	if (IS_ERR(dc_switch))
		return dev_err_probe(dev, PTR_ERR(dc_switch),
				     "Failed to get the direct charge switch\n");

	/* The work turns it on */
	chip->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(chip->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->enable_gpio),
				     "Failed to get the enable GPIO\n");

	psy_cfg.drv_data = chip;
	psy_cfg.fwnode = dev_fwnode(dev);

	/* The charger can start the work at once, and that needs the supply */
	scoped_guard(mutex, &chip->lock)
		chip->psy = devm_power_supply_register(dev, &p9412_desc, &psy_cfg);
	if (IS_ERR(chip->psy))
		return dev_err_probe(dev, PTR_ERR(chip->psy),
				     "Failed to register the power supply\n");

	ret = devm_add_action_or_reset(dev, p9412_shutdown, chip);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, chip->irq, NULL, p9412_irq,
					IRQF_ONESHOT, dev_name(dev), chip);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request the interrupt\n");

	/* Not an error without an answer: there may be no pad */
	mod_delayed_work(system_freezable_wq, &chip->work, 0);

	return 0;
}

/* The charger starts again after a sleep on a pad */
static int p9412_prepare(struct device *dev)
{
	struct p9412 *chip = dev_get_drvdata(dev);

	guard(mutex)(&chip->lock);
	chip->will_restart = chip->icl_ua > P9412_START_UA;
	return 0;
}

static const struct dev_pm_ops p9412_pm_ops = {
	.prepare = pm_sleep_ptr(p9412_prepare),
};

static const struct of_device_id p9412_of_match[] = {
	{ .compatible = "idt,p9412" },
	{ }
};
MODULE_DEVICE_TABLE(of, p9412_of_match);

static const struct i2c_device_id p9412_id[] = {
	{ .name = "p9412" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, p9412_id);

static struct i2c_driver p9412_driver = {
	.driver = {
		.name = "p9412",
		.of_match_table = p9412_of_match,
		.pm = pm_sleep_ptr(&p9412_pm_ops),
	},
	.probe = p9412_probe,
	.id_table = p9412_id,
};
module_i2c_driver(p9412_driver);

#if IS_ENABLED(CONFIG_CHARGER_P9412_KUNIT_TEST)
#include "p9412_charger_test.c"
#endif

MODULE_DESCRIPTION("Renesas P9412 wireless power receiver driver");
MODULE_LICENSE("GPL");
