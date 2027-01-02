// SPDX-License-Identifier: GPL-2.0-only
/*
 * max77759_charger.c - Battery charger driver for MAX77759 charger device.
 *
 * Copyright 2025 Google LLC.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/linear_range.h>
#include <linux/mfd/max77759.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/string_choices.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* Default values for Fast Charge Current & Float Voltage */
#define CHG_CC_DEFAULT_UA			2266770
#define CHG_FV_DEFAULT_MV			4300

/* Outside of the alert range of the battery, and while nobody checks it */
#define CHG_CC_SLOW_UA				1066710
#define CHG_FV_WARM_MV				4200
#define TEMP_WORK_MS				10000
#define TEMP_HYST_DC				20	/* 2 degrees Celsius */

/* So many degrees inside the operating range a sleep has to start to charge */
#define SLEEP_COLD				10
#define SLEEP_WARM				13

/* On a pad during a sleep, when nobody checks the receiver either */
#define WCIN_SLEEP_UA				250000

/* For the thermal framework. In the last state the battery is not charged at all */
#define COOLING_MAX_STATE			10

#define MAX_TIMER_RESTARTS			3

#define MAX_NUM_RETRIES				3
#define PSY_WORK_RETRY_DELAY_MS			10

#define FOREACH_IRQ(S)			\
	S(AICL),			\
	S(CHGIN),			\
	S(CHG),				\
	S(INLIM),			\
	S(BAT_OILO),			\
	S(CHG_STA_CC),			\
	S(CHG_STA_CV),			\
	S(CHG_STA_TO),			\
	S(CHG_STA_DONE)

#define GENERATE_ENUM(e)		e
#define GENERATE_STRING(s)		#s

enum {
	FOREACH_IRQ(GENERATE_ENUM)
};

static const char *const chgr_irqs_str[] = {
	FOREACH_IRQ(GENERATE_STRING)
};

#define NUM_IRQS			ARRAY_SIZE(chgr_irqs_str)

/* Fast charge current limits (in uA) */
static const struct linear_range chgcc_limit_ranges[] = {
	LINEAR_RANGE(133330, 0x0, 0x2, 0),
	LINEAR_RANGE(200000, 0x3, 0x3C, 66670),
};

/* Charge Termination Voltage Limits (in mV) */
static const struct linear_range chg_cv_prm_ranges[] = {
	LINEAR_RANGE(3800, 0x38, 0x39, 100),
	LINEAR_RANGE(4000, 0x0, 0x32, 10),
};

/* USB input current limits (in uA) */
static const struct linear_range chgin_ilim_ranges[] = {
	LINEAR_RANGE(100000, 0x3, 0x7F, 25000),
};

/* Wireless input current limits (in uA) */
static const struct linear_range wcin_ilim_range =
	LINEAR_RANGE(125000, 0x3, 0x3F, 31250);

struct max77759_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct regulator_dev *chgin_otg_rdev;
	struct fwnode_handle *receiver; /* on the wireless input, or NULL */
	struct delayed_work wlc_work;
	struct notifier_block nb;
	struct power_supply *tcpm_psy;
	struct delayed_work psy_work;
	struct mutex retry_lock; /* Protects tcpm_psy and psy_work_retry_cnt */
	u32 psy_work_retry_cnt;
	int irqs[NUM_IRQS];
	struct mutex lock; /* protects the state below */
	enum max77759_chgr_mode mode;
	struct delayed_work temp_work;
	struct mutex temp_lock; /* protects the limits and what follows */
	u32 cc_ua;
	u32 limit_ua; /* from userspace, can only lower cc_ua */
	int input_ua; /* what USB-C or the receiver allows, 0 without them */
	int input_limit_ua; /* from userspace, can only lower input_ua */
	u32 cooling_state; /* lowers cc_ua, and the last one also input_ua */
	u32 fv_mv;
	bool online;
	bool usb_online; /* the wireless input has to wait */
	bool otg; /* the same for the supply of a USB device */
	bool wireless; /* the wireless input is selected, not USB */
	bool wcin_valid; /* it had power when wlc_work ran last */
	bool wcin_slept; /* it was lowered for a system sleep */
	bool temp_stop;
	bool temp_slow; /* outside of the alert range */
	bool temp_missing;
	bool needs_temp; /* the battery has temperature limits */
	bool asleep; /* nobody checks the temperature */
	bool changed_asleep; /* to be told after the sleep */
	u32 timer_restarts; /* with this cable or pad */
};

static inline int unlock_prot_regs(struct max77759_charger *chg, bool unlock)
{
	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_06,
				  MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT, unlock
				  ? MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT : 0);
}

static int charger_input_valid(struct max77759_charger *chg)
{
	u32 val, input;
	int ret;

	input = READ_ONCE(chg->wireless) ? MAX77759_CHGR_REG_CHG_INT_WCIN :
					   MAX77759_CHGR_REG_CHG_INT_CHGIN;
	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_INT_OK, &val);
	if (ret)
		return ret;

	return (val & MAX77759_CHGR_REG_CHG_INT_CHG) && (val & input);
}

static int get_online(struct max77759_charger *chg)
{
	u32 val, input;
	int ret;

	input = READ_ONCE(chg->wireless) ? MAX77759_CHGR_REG_CHG_DETAILS_02_WCIN_STS :
					   MAX77759_CHGR_REG_CHG_DETAILS_02_CHGIN_STS;

	ret = charger_input_valid(chg);
	if (ret <= 0)
		return ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_02, &val);
	if (ret)
		return ret;

	guard(mutex)(&chg->lock);

	return (val & input) &&
		(chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
		 chg->mode == MAX77759_CHGR_MODE_BUCK_ON);
}

static int get_status(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_STATUS_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_DONE:
		return POWER_SUPPLY_STATUS_FULL;
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_OFF:
		/* the system runs from the input, only the battery does not */
		return READ_ONCE(chg->mode) == MAX77759_CHGR_MODE_BUCK_ON ?
			POWER_SUPPLY_STATUS_NOT_CHARGING :
			POWER_SUPPLY_STATUS_DISCHARGING;
	default:
		break;
	}

	return POWER_SUPPLY_STATUS_UNKNOWN;
}

static int get_charge_type(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
		return POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
		return POWER_SUPPLY_CHARGE_TYPE_FAST;
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_CHARGE_TYPE_STANDARD;
	case MAX77759_CHGR_CHG_DTLS_DONE:
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
	case MAX77759_CHGR_CHG_DTLS_OFF:
		return POWER_SUPPLY_CHARGE_TYPE_NONE;
	default:
		break;
	}

	return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
}

static int get_chg_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, &val);
	if (ret)
		return ret;

	/* Both inputs use the same values */
	val = READ_ONCE(chg->wireless) ?
	      FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_WCIN_DTLS, val) :
	      FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_CHGIN_DTLS, val);

	switch (val) {
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE:
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_MARGINAL_VOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID:
		return POWER_SUPPLY_HEALTH_GOOD;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_batt_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_BAT_DTLS, val)) {
	case MAX77759_CHGR_BAT_DTLS_NO_BATT_CHG_SUSP:
		return POWER_SUPPLY_HEALTH_NO_BATTERY;
	case MAX77759_CHGR_BAT_DTLS_DEAD_BATTERY:
		return POWER_SUPPLY_HEALTH_DEAD;
	case MAX77759_CHGR_BAT_DTLS_BAT_CHG_TIMER_FAULT:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OKAY:
	case MAX77759_CHGR_BAT_DTLS_BAT_ONLY_MODE:
		return POWER_SUPPLY_HEALTH_GOOD;
	case MAX77759_CHGR_BAT_DTLS_BAT_UNDERVOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERCURRENT:
		return POWER_SUPPLY_HEALTH_OVERCURRENT;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_health(struct max77759_charger *chg)
{
	int ret;

	ret = get_online(chg);
	if (ret < 0)
		return ret;

	if (ret) {
		ret = get_chg_health(chg);
		if (ret < 0 || ret != POWER_SUPPLY_HEALTH_GOOD)
			return ret;
	}

	return get_batt_health(chg);
}

static int get_fast_charge_current(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
	ret = linear_range_get_value_array(chgcc_limit_ranges,
					   ARRAY_SIZE(chgcc_limit_ranges),
					   regval, &val);
	return ret ? ret : val;
}

/* Never more than asked for: takes the next lower step of the chip */
static int set_fast_charge_current_limit(struct max77759_charger *chg,
					 u32 cc_max_ua)
{
	bool found;
	u32 regval;
	int ret;

	ret = linear_range_get_selector_low_array(chgcc_limit_ranges,
						  ARRAY_SIZE(chgcc_limit_ranges),
						  cc_max_ua, &regval, &found);
	if (ret)
		return ret;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02,
				  MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
}

static int get_float_voltage(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM, regval);
	ret = linear_range_get_value_array(chg_cv_prm_ranges,
					   ARRAY_SIZE(chg_cv_prm_ranges),
					   regval, &val);

	return ret ? ret : val;
}

/* Also the next lower step. found is false between two ranges, which is fine. */
static int float_voltage_selector(u32 fv_mv, u32 *sel)
{
	bool found;

	return linear_range_get_selector_low_array(chg_cv_prm_ranges,
						   ARRAY_SIZE(chg_cv_prm_ranges),
						   fv_mv, sel, &found);
}

static int set_float_voltage_limit(struct max77759_charger *chg, u32 fv_mv)
{
	u32 regval;
	int ret;

	ret = float_voltage_selector(fv_mv, &regval);
	if (ret)
		return ret;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04,
				  MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM,
				  regval);
}

static int get_wcin_current_limit(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_10, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_10_WCIN_ILIM, regval);
	regval = umax(regval, wcin_ilim_range.min_sel);

	ret = linear_range_get_value(&wcin_ilim_range, regval, &val);

	return ret ? ret : val;
}

static int set_wcin_current_limit(struct max77759_charger *chg, int ilim_ua)
{
	u32 regval;

	if (ilim_ua < 0)
		return -EINVAL;

	linear_range_get_selector_within(&wcin_ilim_range, ilim_ua, &regval);

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_10,
				  MAX77759_CHGR_REG_CHG_CNFG_10_WCIN_ILIM,
				  FIELD_PREP(MAX77759_CHGR_REG_CHG_CNFG_10_WCIN_ILIM,
					     regval));
}

static int get_input_current_limit(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	if (READ_ONCE(chg->wireless))
		return get_wcin_current_limit(chg);

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM, regval);
	regval = umax(regval, chgin_ilim_ranges[0].min_sel);

	ret = linear_range_get_value_array(chgin_ilim_ranges,
					   ARRAY_SIZE(chgin_ilim_ranges),
					   regval, &val);

	return ret ? ret : val;
}

static int set_input_current_limit(struct max77759_charger *chg, int ilim_ua)
{
	u32 regval;

	if (chg->wireless)
		return set_wcin_current_limit(chg, ilim_ua);

	if (ilim_ua < 0)
		return -EINVAL;

	linear_range_get_selector_within(chgin_ilim_ranges, ilim_ua, &regval);

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09,
				  MAX77759_CHGR_REG_CHG_CNFG_09_NO_AUTOIBUS |
				  MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM,
				  MAX77759_CHGR_REG_CHG_CNFG_09_NO_AUTOIBUS |
				  FIELD_PREP(MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM,
					     regval));
}

static const enum power_supply_property max77759_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,
};

static int max77759_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *pval)
{
	struct max77759_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = get_online(chg);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = charger_input_valid(chg);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = get_status(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = get_charge_type(chg);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = get_health(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = get_fast_charge_current(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = get_float_voltage(chg);
		if (ret > 0)
			ret *= 1000;	/* mV to uV */
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = get_input_current_limit(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX:
		ret = READ_ONCE(chg->cc_ua);
		if (!ret)	/* not known before the end of the setup */
			ret = -ENODATA;
		else if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT)
			ret = min(chg->cc_ua, READ_ONCE(chg->limit_ua));
		break;
	default:
		ret = -EINVAL;
	}

	pval->intval = ret;
	return ret < 0 ? ret : 0;
}

/* What is left of the charge current or of the power in a cooling state */
static u32 cooled(u32 max, u32 state)
{
	return mult_frac(max, COOLING_MAX_STATE - state, COOLING_MAX_STATE);
}

/* In the last state only the lowest step is left, and the battery gives the rest */
static int lowest_input_limit(struct max77759_charger *chg, int input_ua)
{
	if (READ_ONCE(chg->cooling_state) == COOLING_MAX_STATE)
		return 0;

	return min(input_ua, chg->input_limit_ua);
}

/* A negative one keeps what was there before */
static int update_input_limit(struct max77759_charger *chg, int input_ua, int limit_ua)
{
	guard(mutex)(&chg->temp_lock);

	if (input_ua >= 0)
		chg->input_ua = input_ua;
	if (limit_ua >= 0)
		chg->input_limit_ua = limit_ua;
	if (!chg->input_ua)
		return 0;

	return set_input_current_limit(chg, lowest_input_limit(chg, chg->input_ua));
}

/*
 * Both can only lower the current. Below the first step the battery is not
 * charged, while the input keeps its lowest step, 100 mA for USB and 125 mA for
 * the wireless one.
 */
static int max77759_charger_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct max77759_charger *chg = power_supply_get_drvdata(psy);

	if (pval->intval < 0)
		return -EINVAL;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		WRITE_ONCE(chg->limit_ua, pval->intval);
		/* Without an input it counts from the next one on */
		if (READ_ONCE(chg->online))
			mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return update_input_limit(chg, -1, pval->intval);
	default:
		return -EINVAL;
	}
}

static int max77759_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT ||
	       psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

static const struct power_supply_desc max77759_charger_desc = {
	.name = "max77759-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = max77759_charger_props,
	.num_properties = ARRAY_SIZE(max77759_charger_props),
	.get_property = max77759_charger_get_property,
	.set_property = max77759_charger_set_property,
	.property_is_writeable = max77759_charger_property_is_writeable,
};

static int charger_set_mode(struct max77759_charger *chg,
			    enum max77759_chgr_mode mode)
{
	int ret;

	guard(mutex)(&chg->lock);

	if (chg->mode == mode)
		return 0;

	if (chg->mode != MAX77759_CHGR_MODE_OFF &&
	    mode != MAX77759_CHGR_MODE_OFF &&
	    (chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON ||
	     mode == MAX77759_CHGR_MODE_OTG_BOOST_ON)) {
		dev_err(chg->dev, "Invalid mode transition from %d to %d\n",
			chg->mode, mode);
		return -EINVAL;
	}

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00,
				 MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode);
	if (ret)
		return ret;

	chg->mode = mode;
	return 0;
}

/* Both inputs are only touched with the charger off, one of them is selected */
static int select_input(struct max77759_charger *chg, bool wireless)
{
	int ret, err;

	ret = unlock_prot_regs(chg, true);
	if (ret)
		return ret;

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_12,
				 MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL |
				 MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL,
				 wireless ? MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL :
					    MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
	err = unlock_prot_regs(chg, false);

	return ret ? ret : err;
}

/*
 * USB always wins, and a USB device cannot be supplied next to the wireless
 * input. Below the lowest limit of the input the pad would be overloaded.
 */
static bool use_wireless(bool usb_online, bool otg, int receiver_ua, u32 wcin_dtls)
{
	return !usb_online && !otg && receiver_ua >= (int)wcin_ilim_range.min &&
	       wcin_dtls != MAX77759_CHGR_CHGIN_DTLS_VBUS_OVERVOLTAGE;
}

struct receiver_search {
	const struct fwnode_handle *fwnode;
	struct power_supply *psy;
};

static int find_receiver(struct power_supply *psy, void *data)
{
	struct receiver_search *search = data;

	if (psy->dev.fwnode != search->fwnode)
		return 0;

	get_device(&psy->dev);
	search->psy = psy;
	return 1;
}

/*
 * Turn the wireless receiver on or off, and return the current that it allows,
 * 0 without a pad. Its driver may not be there yet or not any more, so look for
 * it every time.
 *
 * With restart, write CURRENT_MAX. For a receiver that means: start again from the
 * lowest step, and raise it from there as with a new pad. It is not a limit that
 * stays.
 */
static int update_receiver(struct max77759_charger *chg, bool on, bool restart)
{
	struct receiver_search search = { .fwnode = chg->receiver };
	struct device *psy_dev __free(put_device) = NULL;
	union power_supply_propval val = { .intval = on };

	if (!chg->receiver)
		return 0;

	power_supply_for_each_psy(&search, find_receiver);
	if (!search.psy)
		return 0;
	psy_dev = &search.psy->dev;

	/* Not every receiver has a switch, and its input is off in any case */
	power_supply_set_property(search.psy, POWER_SUPPLY_PROP_ONLINE, &val);

	if (!on ||
	    power_supply_get_property(search.psy, POWER_SUPPLY_PROP_ONLINE, &val) ||
	    !val.intval ||
	    power_supply_get_property(search.psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val))
		return 0;

	if (restart && val.intval > (int)wcin_ilim_range.min) {
		val.intval = wcin_ilim_range.min;
		/* If it cannot do that, it will not report a new value later */
		if (power_supply_set_property(search.psy, POWER_SUPPLY_PROP_CURRENT_MAX,
					      &val) &&
		    power_supply_get_property(search.psy, POWER_SUPPLY_PROP_CURRENT_MAX,
					      &val))
			return 0;
	}

	return val.intval;
}

/*
 * The caller holds temp_lock. After an error the input is still marked as
 * selected, but not as online if the charger is off, so that it stays off.
 */
static int stop_wireless(struct max77759_charger *chg)
{
	int ret;

	if (!chg->wireless)
		return 0;

	ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (ret)
		return ret;

	chg->online = false;
	chg->input_ua = 0;
	chg->timer_restarts = 0;

	ret = select_input(chg, false);
	if (ret)
		return ret;

	WRITE_ONCE(chg->wireless, false);
	return 0;
}

/* The caller holds temp_lock */
static int start_wireless(struct max77759_charger *chg, int input_ua)
{
	int ret;

	ret = set_wcin_current_limit(chg, lowest_input_limit(chg, input_ua));
	if (ret)
		return ret;

	if (chg->online) {
		chg->input_ua = input_ua;
		return 0;
	}

	ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (ret)
		return ret;

	/* First, so that stop_wireless() also cleans up after an error */
	WRITE_ONCE(chg->wireless, true);
	ret = select_input(chg, true);
	if (ret)
		return ret;

	/* This also turns the charger on, if the battery allows it */
	chg->input_ua = input_ua;
	chg->online = true;
	mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);
	return 0;
}

/*
 * The device was lifted if the input had power and has none now. The receiver
 * notices that later, and the next pad must not get the full load at once. Right
 * after the start it is normal, as the output of the receiver may not be on yet.
 */
static bool wcin_lost(bool was_valid, u32 wcin_dtls)
{
	return was_valid && wcin_dtls == MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE;
}

static void wlc_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, wlc_work.work);
	bool restart, usable = false;
	int receiver_ua, ret;
	u32 val;

	guard(mutex)(&chg->temp_lock);

	restart = !chg->online || chg->wcin_slept;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, &val);
	if (!ret) {
		val = FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_WCIN_DTLS, val);
		restart |= wcin_lost(chg->wcin_valid, val);
		chg->wcin_valid = val == MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID;
	}

	receiver_ua = update_receiver(chg, !chg->usb_online && !chg->otg, restart);
	if (!ret)
		usable = use_wireless(chg->usb_online, chg->otg, receiver_ua, val);

	if (usable) {
		ret = start_wireless(chg, receiver_ua);
		if (!ret)
			chg->wcin_slept = false;
	} else {
		ret = stop_wireless(chg) ?: ret;
	}

	if (ret) {
		dev_err_ratelimited(chg->dev,
				    "Failed to update the wireless input: %d\n", ret);
		stop_wireless(chg);
		/* The receiver only reports changes, and a failed stop has to be repeated */
		queue_delayed_work(system_freezable_wq, &chg->wlc_work,
				   msecs_to_jiffies(TEMP_WORK_MS));
	}
}

/* Never during a system sleep, when nobody watches the receiver */
static void queue_wlc_work(struct max77759_charger *chg)
{
	if (chg->receiver)
		mod_delayed_work(system_freezable_wq, &chg->wlc_work, 0);
}

/*
 * The receiver is switched off by its own work, so wait until its output is gone,
 * but not longer than a USB device may have to wait for its supply (tVBUSON is
 * 275 ms). After that only the input switch keeps the two apart.
 */
static void wait_for_wcin_off(struct max77759_charger *chg)
{
	u32 val;

	if (regmap_read_poll_timeout(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, val,
				     FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_WCIN_DTLS,
					       val) ==
				     MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE,
				     5000, 200000))
		dev_dbg(chg->dev, "The wireless receiver is still on\n");
}

static int enable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	if (!chg->receiver)
		return charger_set_mode(chg, MAX77759_CHGR_MODE_OTG_BOOST_ON);

	guard(mutex)(&chg->temp_lock);

	chg->otg = true;
	update_receiver(chg, false, false);
	ret = stop_wireless(chg);
	if (!ret) {
		wait_for_wcin_off(chg);
		ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OTG_BOOST_ON);
	}
	if (ret) {
		chg->otg = false;
		queue_wlc_work(chg);
	}

	return ret;
}

static int disable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	if (!chg->receiver)
		return charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);

	guard(mutex)(&chg->temp_lock);

	ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (!ret) {
		chg->otg = false;
		queue_wlc_work(chg);
	}

	return ret;
}

static int chgin_otg_status(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);

	return chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON;
}

static const struct regulator_ops chgin_otg_reg_ops = {
	.enable = enable_chgin_otg,
	.disable = disable_chgin_otg,
	.is_enabled = chgin_otg_status,
};

static const struct regulator_desc chgin_otg_reg_desc = {
	.name = "chgin-otg",
	.of_match = of_match_ptr("chgin-otg-regulator"),
	.owner = THIS_MODULE,
	.ops = &chgin_otg_reg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static irqreturn_t irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	/*
	 * The lower limits for the sleep change the state of the charger too.
	 * Telling that now would end the sleep before it starts.
	 */
	guard(mutex)(&chg->temp_lock);
	if (chg->asleep)
		chg->changed_asleep = true;
	else
		power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t bat_oilo_irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	dev_warn_ratelimited(chg->dev,
			     "Battery over-current threshold crossed\n");

	return irq_handler(irq, data);
}

static irqreturn_t wcin_irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	queue_wlc_work(chg);

	return irq_handler(irq, data);
}

/* Without it the charger only hears from the receiver, so that is no error */
static void init_wcin_irq(struct max77759_charger *chg)
{
	int irq, ret;

	irq = platform_get_irq_byname(to_platform_device(chg->dev), "WCIN");
	ret = irq < 0 ? irq :
	      devm_request_threaded_irq(chg->dev, irq, NULL, wcin_irq_handler, 0,
					"max77759-charger:WCIN", chg);
	if (ret)
		dev_warn(chg->dev, "No interrupt of the wireless input: %d\n", ret);
}

static int max77759_init_irqhandler(struct max77759_charger *chg)
{
	struct device *dev = chg->dev;
	irq_handler_t thread_fn;
	char *name;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(chgr_irqs_str); i++) {
		ret = platform_get_irq_byname(to_platform_device(dev),
					      chgr_irqs_str[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "Failed to get irq resource for %s\n",
					     chgr_irqs_str[i]);

		chg->irqs[i] = ret;
		name = devm_kasprintf(dev, GFP_KERNEL, "%s:%s", dev_name(dev),
				      chgr_irqs_str[i]);
		if (!name)
			return dev_err_probe(dev, -ENOMEM,
					     "Failed to allocate space for irqname: %s\n",
					     chgr_irqs_str[i]);

		if (i == BAT_OILO)
			thread_fn = bat_oilo_irq_handler;
		else
			thread_fn = irq_handler;

		ret = devm_request_threaded_irq(dev, chg->irqs[i], NULL,
						thread_fn, 0, name, chg);
		if (ret)
			return ret;
	}

	return 0;
}

/* From the battery node if it is there, but not more than the chip can do */
static u32 battery_limit(int limit, const struct linear_range *ranges, int num,
			 u32 default_limit)
{
	return limit > 0 ? umin(limit, linear_range_get_max_value(&ranges[num - 1])) :
			   default_limit;
}

static int max77759_charger_init(struct max77759_charger *chg)
{
	struct power_supply_battery_info *info;
	u32 regval, fast_chg_curr, fv;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &regval);
	if (ret)
		return ret;

	chg->mode = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, regval);
	ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (ret)
		return ret;

	if (power_supply_get_battery_info(chg->psy, &info)) {
		fv = CHG_FV_DEFAULT_MV;
		fast_chg_curr = CHG_CC_DEFAULT_UA;
	} else {
		fv = battery_limit(info->constant_charge_voltage_max_uv / 1000,
				   chg_cv_prm_ranges, ARRAY_SIZE(chg_cv_prm_ranges),
				   CHG_FV_DEFAULT_MV);
		fast_chg_curr = battery_limit(info->constant_charge_current_max_ua,
					      chgcc_limit_ranges,
					      ARRAY_SIZE(chgcc_limit_ranges),
					      CHG_CC_DEFAULT_UA);
	}

	WRITE_ONCE(chg->cc_ua, fast_chg_curr);
	chg->fv_mv = fv;

	/* A battery that takes less than the first step is not charged later on */
	ret = set_fast_charge_current_limit(chg, umax(fast_chg_curr,
						      chgcc_limit_ranges[0].min));
	if (ret)
		return ret;

	ret = set_float_voltage_limit(chg, fv);
	if (ret)
		return ret;

	ret = unlock_prot_regs(chg, true);
	if (ret)
		return ret;

	/* USB, also after a system that used the wireless charging input */
	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_12,
				 MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL |
				 MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL,
				 MAX77759_CHGR_REG_CHG_CNFG_12_CHGINSEL);
	if (ret)
		goto relock;

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_18,
				 MAX77759_CHGR_REG_CHG_CNFG_18_WDTEN, 0);
	if (ret)
		goto relock;

	return unlock_prot_regs(chg, false);

relock:
	(void)unlock_prot_regs(chg, false);
	return ret;
}

/* A battery with temperature limits that is supplied by this charger */
static bool is_our_battery(struct power_supply *psy)
{
	int i;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY || !psy->battery_info ||
	    psy->battery_info->temp_max == INT_MAX)
		return false;

	for (i = 0; i < psy->num_supplies; i++)
		if (!strcmp(psy->supplied_from[i], max77759_charger_desc.name))
			return true;

	return false;
}

static int find_battery(struct power_supply *psy, void *data)
{
	struct power_supply **battery = data;

	if (!is_our_battery(psy))
		return 0;

	get_device(&psy->dev);
	*battery = psy;
	return 1;
}

/* The same from the device tree, for the time before the fuel gauge is there */
static bool battery_has_temp_limits(struct max77759_charger *chg)
{
	struct device_node *gauge, *supply;
	int i;

	for_each_node_with_property(gauge, "monitored-battery") {
		if (!of_device_is_available(gauge))
			continue;

		struct device_node *battery __free(device_node) =
			of_parse_phandle(gauge, "monitored-battery", 0);

		if (!of_property_present(battery, "operating-range-celsius"))
			continue;

		for (i = 0; (supply = of_parse_phandle(gauge, "power-supplies", i)); i++) {
			of_node_put(supply);
			if (supply == dev_of_node(chg->dev)) {
				of_node_put(gauge);
				return true;
			}
		}
	}

	return false;
}

/*
 * The chip stops for good when its safety timer runs out, which a slow charge
 * can reach with a battery that is fine. Only a change of the mode ends that.
 */
static bool timer_needs_restart(struct max77759_charger *chg)
{
	u32 val;

	if (!chg->needs_temp || chg->asleep || chg->timer_restarts >= MAX_TIMER_RESTARTS ||
	    regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val) ||
	    FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val) !=
	    MAX77759_CHGR_CHG_DTLS_TIMER_FAULT)
		return false;

	chg->timer_restarts++;
	dev_warn(chg->dev, "The safety timer ran out, restart %u of %u\n",
		 chg->timer_restarts, MAX_TIMER_RESTARTS);

	return true;
}

/*
 * The limits are in degrees Celsius, but temp is in tenths. Once outside, it has
 * to come back a bit further. 64 bits, as a limit that is not set is INT_MIN or
 * INT_MAX.
 */
static bool temp_outside(int temp, int min, int max, bool was_outside)
{
	int hyst = was_outside ? TEMP_HYST_DC : 0;

	return temp < min * 10LL + hyst || temp >= max * 10LL - hyst;
}

/*
 * The charger does not know the temperature of the battery, but its fuel gauge
 * does. Charge slower outside of the alert range, to a lower voltage if it is
 * warm, and not at all outside of the operating range or if the temperature is
 * not known. The system runs from the input all the time, so it also starts
 * with an empty battery. A battery without temperature limits is always
 * charged at the full rate.
 */
static int update_temp_limits(struct max77759_charger *chg)
{
	const struct power_supply_battery_info *info;
	struct power_supply *battery = NULL;
	union power_supply_propval temp;
	int cold, warm, ret = -ENODEV;
	u32 cc_ua, fv_mv, cooling;
	bool stop;

	guard(mutex)(&chg->temp_lock);

	cooling = READ_ONCE(chg->cooling_state);
	cc_ua = min(cooled(chg->cc_ua, cooling), READ_ONCE(chg->limit_ua));
	fv_mv = chg->fv_mv;

	power_supply_for_each_psy(&battery, find_battery);
	if (battery) {
		WRITE_ONCE(chg->needs_temp, true);
		info = battery->battery_info;
		ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_TEMP,
						&temp);
		if (!ret) {
			cold = chg->asleep ? SLEEP_COLD : 0;
			warm = chg->asleep ? SLEEP_WARM : 0;
			chg->temp_stop = temp_outside(temp.intval, info->temp_min + cold,
						      info->temp_max - warm, chg->temp_stop);
			chg->temp_slow = temp_outside(temp.intval, info->temp_alert_min,
						      info->temp_alert_max, chg->temp_slow);
			if (chg->temp_slow) {
				cc_ua = min(cc_ua, CHG_CC_SLOW_UA);
				if (temp.intval >= info->temp_alert_max * 10LL - TEMP_HYST_DC)
					fv_mv = min(fv_mv, CHG_FV_WARM_MV);
			}
		}
		put_device(&battery->dev);
	}

	if (chg->needs_temp) {
		if (chg->temp_missing != !!ret) {
			WRITE_ONCE(chg->temp_missing, !!ret);
			if (ret)
				dev_warn(chg->dev,
					 "Not charging without the battery temperature: %d\n",
					 ret);
			else
				dev_info(chg->dev, "Got the battery temperature\n");
		}
		/* The battery can get warm or cold until somebody looks again */
		if (chg->asleep) {
			cc_ua = min(cc_ua, CHG_CC_SLOW_UA);
			fv_mv = min(fv_mv, CHG_FV_WARM_MV);
		}
	}
	/* The thermal framework does not look during a sleep, so do not go on if it is hot */
	stop = cc_ua < chgcc_limit_ranges[0].min || (chg->asleep && cooling) ||
	       (chg->needs_temp && (chg->temp_missing || chg->temp_stop));

	/* First, so that an error below cannot keep it charging */
	if (stop && chg->online) {
		ret = charger_set_mode(chg, MAX77759_CHGR_MODE_BUCK_ON);
		if (ret)
			return ret;
	}

	ret = set_fast_charge_current_limit(chg, max(cc_ua, chgcc_limit_ranges[0].min));
	if (ret)
		return ret;

	ret = set_float_voltage_limit(chg, fv_mv);
	if (ret || stop || !chg->online)
		return ret;

	/* Off until the next round */
	if (timer_needs_restart(chg))
		return charger_set_mode(chg, MAX77759_CHGR_MODE_BUCK_ON);

	return charger_set_mode(chg, MAX77759_CHGR_MODE_CHG_BUCK_ON);
}

static int stop_wireless_for_usb(struct max77759_charger *chg)
{
	guard(mutex)(&chg->temp_lock);
	chg->usb_online = true;
	update_receiver(chg, false, false);
	return stop_wireless(chg);
}

static void set_usb_online(struct max77759_charger *chg)
{
	guard(mutex)(&chg->temp_lock);
	chg->online = true;
}

/* USB is off or in trouble, which does not matter while it is not the input */
static void set_usb_offline(struct max77759_charger *chg)
{
	guard(mutex)(&chg->temp_lock);
	if (chg->wireless)
		return;

	chg->online = false;
	chg->input_ua = 0;
	chg->timer_restarts = 0;
	charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
}

/* Now the wireless input can be used */
static void release_usb(struct max77759_charger *chg)
{
	scoped_guard(mutex, &chg->temp_lock)
		chg->usb_online = false;
	queue_wlc_work(chg);
}

static void temp_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, temp_work.work);
	int ret;

	ret = update_temp_limits(chg) ?: update_input_limit(chg, -1, -1);
	if (ret)
		dev_err_ratelimited(chg->dev,
				    "Failed to set the charge limits: %d\n", ret);

	if (READ_ONCE(chg->online) && (ret || READ_ONCE(chg->needs_temp)))
		schedule_delayed_work(&chg->temp_work,
				      msecs_to_jiffies(TEMP_WORK_MS));
}

/* What the battery takes at most, in mW */
static u32 cooling_max_power(struct max77759_charger *chg)
{
	return chg->cc_ua / 1000 * chg->fv_mv / 1000;
}

/* The first state that does not take more than this */
static u32 cooling_power_to_state(u32 max_power, u32 power)
{
	if (power >= max_power)
		return 0;

	return DIV_ROUND_UP((max_power - power) * COOLING_MAX_STATE, max_power);
}

static int cooling_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = COOLING_MAX_STATE;
	return 0;
}

static int cooling_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct max77759_charger *chg = cdev->devdata;

	*state = READ_ONCE(chg->cooling_state);
	return 0;
}

static int cooling_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct max77759_charger *chg = cdev->devdata;

	if (state > COOLING_MAX_STATE)
		return -EINVAL;
	if (state == READ_ONCE(chg->cooling_state))
		return 0;

	WRITE_ONCE(chg->cooling_state, state);
	/* Without an input it counts from the next one on */
	if (READ_ONCE(chg->online))
		mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);

	return 0;
}

/*
 * Always what it could take. For a request of nothing, like in the last state or
 * without a cable, the power allocator would allow everything again at once.
 */
static int cooling_get_requested_power(struct thermal_cooling_device *cdev, u32 *power)
{
	*power = cooling_max_power(cdev->devdata);
	return 0;
}

static int cooling_state2power(struct thermal_cooling_device *cdev, unsigned long state,
			       u32 *power)
{
	if (state > COOLING_MAX_STATE)
		return -EINVAL;

	*power = cooled(cooling_max_power(cdev->devdata), state);
	return 0;
}

static int cooling_power2state(struct thermal_cooling_device *cdev, u32 power,
			       unsigned long *state)
{
	*state = cooling_power_to_state(cooling_max_power(cdev->devdata), power);
	return 0;
}

static const struct thermal_cooling_device_ops cooling_ops = {
	.get_max_state = cooling_get_max_state,
	.get_cur_state = cooling_get_cur_state,
	.set_cur_state = cooling_set_cur_state,
	.get_requested_power = cooling_get_requested_power,
	.state2power = cooling_state2power,
	.power2state = cooling_power2state,
};

/* Only for boards with a thermal zone that is cooled by less charging */
static int init_cooling(struct max77759_charger *chg)
{
	struct thermal_cooling_device *cdev;

	if (!IS_ENABLED(CONFIG_THERMAL_OF) ||
	    !device_property_present(chg->dev, "#cooling-cells"))
		return 0;

	cdev = devm_thermal_of_cooling_device_register(chg->dev, 0, "max77759-charger",
						       chg, &cooling_ops);
	return PTR_ERR_OR_ZERO(cdev);
}

static void psy_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, psy_work.work);
	struct device *psy_dev __free(put_device) = NULL;
	union power_supply_propval current_limit, online;
	struct power_supply *psy;
	int ret;

	scoped_guard(mutex, &chg->retry_lock) {
		psy = chg->tcpm_psy;
		psy_dev = get_device(&psy->dev);
	}

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_MAX,
					&current_limit);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get CURRENT_MAX psy property, ret=%d\n",
			ret);
		goto err;
	}

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &online);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get ONLINE psy property, ret=%d\n",
			ret);
		goto err;
	}

	if (online.intval && current_limit.intval) {
		ret = stop_wireless_for_usb(chg);
		if (!ret)
			ret = current_limit.intval < 0 ? -EINVAL :
			      update_input_limit(chg, current_limit.intval, -1);
		if (ret) {
			dev_err(chg->dev,
				"Unable to set current limit, ret=%d\n", ret);
			goto err;
		}

		/* This also turns the charger on, if the battery allows it */
		set_usb_online(chg);
		mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);
	} else {
		set_usb_offline(chg);
		release_usb(chg);
	}

	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt)
			dev_dbg(chg->dev,
				"chg psy_work succeeded after %u tries\n",
				chg->psy_work_retry_cnt);
		chg->psy_work_retry_cnt = 0;
	}

	return;

err:
	set_usb_offline(chg);
	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt >= MAX_NUM_RETRIES) {
			/* The supply is gone for good with -ENODEV */
			if (chg->needs_temp && ret != -ENODEV) {
				schedule_delayed_work(&chg->psy_work,
						      msecs_to_jiffies(TEMP_WORK_MS));
				return;
			}
			dev_err(chg->dev, "chg psy work failed, giving up\n");
			release_usb(chg);
			return;
		}

		++chg->psy_work_retry_cnt;
		dev_dbg(chg->dev, "Retrying %u/%u chg psy_work\n",
			chg->psy_work_retry_cnt, MAX_NUM_RETRIES);
		schedule_delayed_work(&chg->psy_work,
				      msecs_to_jiffies(PSY_WORK_RETRY_DELAY_MS));
	}
}

/* The USB-C driver can go away before the work ran, so hold on to its supply */
static void use_tcpm_psy(struct max77759_charger *chg, struct power_supply *psy)
{
	guard(mutex)(&chg->retry_lock);

	if (chg->tcpm_psy != psy) {
		if (chg->tcpm_psy)
			put_device(&chg->tcpm_psy->dev);
		get_device(&psy->dev);
		chg->tcpm_psy = psy;
	}
	chg->psy_work_retry_cnt = 0;
}

static void put_tcpm_psy(void *data)
{
	struct max77759_charger *chg = data;

	if (chg->tcpm_psy)
		put_device(&chg->tcpm_psy->dev);
}

static bool is_tcpm_psy(struct power_supply *psy)
{
	static const char *psy_name = "tcpm-source";

	return strnstr(psy->desc->name, psy_name, strlen(psy_name));
}

/* For a cable that was in before this driver, there may be no event any more */
static int find_tcpm_psy(struct power_supply *psy, void *data)
{
	struct max77759_charger *chg = data;

	if (!is_tcpm_psy(psy))
		return 0;

	use_tcpm_psy(chg, psy);
	schedule_delayed_work(&chg->psy_work, 0);
	return 1;
}

static int psy_changed(struct notifier_block *nb, unsigned long evt, void *data)
{
	struct max77759_charger *chg = container_of(nb, struct max77759_charger,
						    nb);
	struct power_supply *psy = data;

	if (evt != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_OK;

	/* The fuel gauge may show up when the charger is on already */
	if (READ_ONCE(chg->online) && is_our_battery(psy)) {
		/* Do not wait for the next round if it is needed to charge */
		if (READ_ONCE(chg->temp_missing))
			mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);
		else
			schedule_delayed_work(&chg->temp_work, 0);
	}

	if (chg->receiver && psy->dev.fwnode == chg->receiver)
		queue_wlc_work(chg);

	if (!is_tcpm_psy(psy))
		return NOTIFY_OK;

	use_tcpm_psy(chg, psy);
	/* It may wait for the next slow try */
	mod_delayed_work(system_percpu_wq, &chg->psy_work, 0);

	return NOTIFY_OK;
}

/* Nobody checks the temperature without this driver */
static void stop_unattended(void *data)
{
	struct max77759_charger *chg = data;

	/* Nor what the wireless receiver allows */
	scoped_guard(mutex, &chg->temp_lock) {
		if (stop_wireless(chg))
			dev_err(chg->dev, "Failed to stop wireless charging\n");
	}

	if (chg->needs_temp && READ_ONCE(chg->mode) == MAX77759_CHGR_MODE_CHG_BUCK_ON &&
	    charger_set_mode(chg, MAX77759_CHGR_MODE_BUCK_ON))
		dev_err(chg->dev, "Failed to stop charging\n");
}

static void put_receiver(void *receiver)
{
	fwnode_handle_put(receiver);
}

/* The wireless input is only used on boards that name what is connected to it */
static int get_receiver(struct max77759_charger *chg)
{
	struct fwnode_handle *receiver;

	receiver = fwnode_find_reference(dev_fwnode(chg->dev),
					 "maxim,wireless-receiver", 0);
	if (IS_ERR(receiver))
		return 0;

	if (!fwnode_device_is_available(receiver)) {
		fwnode_handle_put(receiver);
		return 0;
	}

	chg->receiver = receiver;
	return devm_add_action_or_reset(chg->dev, put_receiver, receiver);
}

static void max_tcpci_unregister_psy_notifier(void *nb)
{
	power_supply_unreg_notifier(nb);
}

static int max77759_charger_probe(struct platform_device *pdev)
{
	struct regulator_config chgin_otg_reg_cfg = {};
	struct power_supply_config psy_cfg = {};
	struct device *dev = &pdev->dev;
	struct max77759_charger *chg;
	int ret;

	device_set_of_node_from_dev(dev, dev->parent);
	chg = devm_kzalloc_obj(dev, *chg);
	if (!chg)
		return -ENOMEM;

	platform_set_drvdata(pdev, chg);
	chg->dev = dev;
	chg->regmap = dev_get_regmap(dev->parent, "charger");
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "Missing regmap\n");

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize lock\n");

	ret = devm_mutex_init(dev, &chg->retry_lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize retry_lock\n");

	ret = devm_mutex_init(dev, &chg->temp_lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize temp_lock\n");

	ret = get_receiver(chg);
	if (ret)
		return ret;

	/* Runs after the works are canceled */
	ret = devm_add_action_or_reset(dev, stop_unattended, chg);
	if (ret)
		return ret;

	/* Before the power supply, which can start it until it is gone */
	ret = devm_delayed_work_autocancel(dev, &chg->temp_work, temp_work_item);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize temp work\n");

	ret = devm_delayed_work_autocancel(dev, &chg->wlc_work, wlc_work_item);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize wireless work\n");

	chg->needs_temp = battery_has_temp_limits(chg);
	chg->limit_ua = INT_MAX;
	chg->input_limit_ua = INT_MAX;

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = chg;
	chg->psy = devm_power_supply_register(dev, &max77759_charger_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "Failed to register psy\n");

	ret = max77759_charger_init(chg);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize max77759 charger\n");

	chgin_otg_reg_cfg.dev = dev;
	chgin_otg_reg_cfg.driver_data = chg;
	chgin_otg_reg_cfg.of_node = dev_of_node(dev);
	chg->chgin_otg_rdev = devm_regulator_register(dev, &chgin_otg_reg_desc,
						      &chgin_otg_reg_cfg);
	if (IS_ERR(chg->chgin_otg_rdev))
		return dev_err_probe(dev, PTR_ERR(chg->chgin_otg_rdev),
				     "Failed to register chgin otg regulator\n");

	/* Runs after the work is canceled */
	ret = devm_add_action_or_reset(dev, put_tcpm_psy, chg);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &chg->psy_work, psy_work_item);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize psy work\n");

	chg->nb.notifier_call = psy_changed;
	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Unable to register psy notifier\n");

	ret = devm_add_action_or_reset(dev, max_tcpci_unregister_psy_notifier,
				       &chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to add devm action to unregister psy notifier\n");

	if (chg->needs_temp || chg->receiver)
		power_supply_for_each_psy(chg, find_tcpm_psy);

	ret = max77759_init_irqhandler(chg);
	if (ret)
		return ret;

	ret = init_cooling(chg);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register the cooling device\n");

	if (chg->receiver) {
		init_wcin_irq(chg);
		/* The receiver may be there already */
		queue_wlc_work(chg);
	}

	return 0;
}

static void set_asleep(struct max77759_charger *chg, bool asleep)
{
	guard(mutex)(&chg->temp_lock);
	chg->asleep = asleep;
	if (!asleep && chg->changed_asleep) {
		chg->changed_asleep = false;
		power_supply_changed(chg->psy);
	}
}

/* wlc_work goes back to what the receiver allows, step by step */
static int lower_wcin_for_sleep(struct max77759_charger *chg)
{
	guard(mutex)(&chg->temp_lock);

	if (!chg->wireless)
		return 0;

	chg->wcin_slept = true;
	chg->input_ua = min(chg->input_ua, WCIN_SLEEP_UA);
	return set_wcin_current_limit(chg, lowest_input_limit(chg, chg->input_ua));
}

/*
 * Nothing checks the temperature during a system sleep, so charge slowly, to a
 * lower voltage, and only if the battery is neither cold nor warm at the start.
 * This also holds for a cable that is plugged in on the way. A pad gives less
 * than that slow charge can take, so lower its input as well: nobody checks the
 * temperature and the output voltage of the receiver either.
 */
static int max77759_charger_suspend(struct device *dev)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);
	int ret;

	set_asleep(chg, true);
	cancel_delayed_work_sync(&chg->temp_work);

	ret = update_temp_limits(chg) ?: update_input_limit(chg, -1, -1) ?:
	      lower_wcin_for_sleep(chg);
	/* This stops the suspend and resume is not called, so keep checking */
	if (ret) {
		set_asleep(chg, false);
		schedule_delayed_work(&chg->temp_work,
				      msecs_to_jiffies(TEMP_WORK_MS));
		queue_wlc_work(chg);
	}

	return ret;
}

static int max77759_charger_resume(struct device *dev)
{
	struct max77759_charger *chg = dev_get_drvdata(dev);

	set_asleep(chg, false);
	mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);
	queue_wlc_work(chg);
	return 0;
}

/* The bootloader may only know USB, so do not leave the other input selected */
static void max77759_charger_shutdown(struct platform_device *pdev)
{
	struct max77759_charger *chg = platform_get_drvdata(pdev);

	if (!chg->receiver)
		return;

	disable_delayed_work_sync(&chg->wlc_work);

	guard(mutex)(&chg->temp_lock);
	if (stop_wireless(chg))
		dev_err(chg->dev, "Failed to stop wireless charging\n");
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77759_charger_pm_ops,
				max77759_charger_suspend,
				max77759_charger_resume);

static const struct platform_device_id max77759_charger_id[] = {
	{ .name = "max77759-charger" },
	{ }
};
MODULE_DEVICE_TABLE(platform, max77759_charger_id);

static struct platform_driver max77759_charger_driver = {
	.driver = {
		.name = "max77759-charger",
		.pm = pm_sleep_ptr(&max77759_charger_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = max77759_charger_probe,
	.shutdown = max77759_charger_shutdown,
	.id_table = max77759_charger_id,
};
module_platform_driver(max77759_charger_driver);

#if IS_ENABLED(CONFIG_CHARGER_MAX77759_KUNIT_TEST)
#include "max77759_charger_test.c"
#endif

MODULE_AUTHOR("Amit Sunil Dhamne <amitsd@google.com>");
MODULE_DESCRIPTION("Maxim MAX77759 charger driver");
MODULE_LICENSE("GPL");
