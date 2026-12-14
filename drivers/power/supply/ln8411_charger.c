// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lion Semiconductor LN8411 switched-capacitor direct charger
 *
 * The LN8411 divides its input by two or by four straight into the battery,
 * so a USB PD source in PPS mode has to supply that multiple of the battery
 * voltage, and the charge current is set by stepping the source.  A session
 * runs like this:
 *
 *  - the TCPM source supply is switched to PPS; 4:1 is used when the source
 *    reaches 21 V, 2:1 when it reaches 11 V;
 *  - the main charger is put in bypass (POWER_SUPPLY_CHARGE_TYPE_BYPASS).  It
 *    keeps the charge policy: its CONSTANT_CHARGE_CURRENT_MAX and
 *    CONSTANT_CHARGE_VOLTAGE_MAX are the session's targets;
 *  - the source is ramped from ratio x VBAT + 500 mV until the input current
 *    reaches its target (adjust), held there by stepping the source current
 *    and voltage (constant current), then stepped down to hold the battery at
 *    its float voltage while the current tapers (constant voltage);
 *  - below the top-off current, outside the battery voltage window, or when
 *    the policy asks for too little current to be worth it, the battery is
 *    handed back to the main charger.
 *
 * The algorithm and its constants follow the vendor (Google) driver, which
 * follows the Lion integration guide; so do the register settings.  The
 * vendor's start/stop window lives in its charging policy manager and is
 * carried here.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#define LN8411_DEVICE_ID		0x00
#define LN8411_VBAT_OVP			0x01
#define  LN8411_VBAT_OVP_DIS		BIT(5)
#define  LN8411_VBAT_OVP_CFG		GENMASK(4, 0)
#define LN8411_VUSB_OVP			0x03
#define LN8411_VWPC_OVP			0x04
#define LN8411_IBUS_OCP			0x05
#define LN8411_IBUS_UCP			0x06
#define LN8411_PMID2OUT_OVP		0x07
#define LN8411_CTRL1			0x0a
#define  LN8411_CP_EN			BIT(7)
#define  LN8411_QB_EN			BIT(6)
#define  LN8411_WPCGATE_EN		BIT(4)
#define  LN8411_OVPGATE_EN		BIT(3)
#define LN8411_CTRL2			0x0b
#define LN8411_CTRL4			0x0d
#define  LN8411_TSBAT_EN_PIN		BIT(3)
#define  LN8411_MODE			GENMASK(2, 0)
#define  LN8411_MODE_FWD4TO1		0
#define  LN8411_MODE_FWD2TO1		1
#define LN8411_INT_STAT			0x0f
#define  LN8411_VUSB_INSERT_STAT	BIT(0)
#define LN8411_ADC_CTRL			0x14
#define  LN8411_ADC_EN			BIT(7)
#define  LN8411_ADC_DONE_MASK		BIT(3)
#define LN8411_ADC_FN_DISABLE1		0x15
#define  LN8411_VUSB_ADC_DIS		BIT(6)
#define  LN8411_VWPC_ADC_DIS		BIT(5)
#define  LN8411_IBAT_ADC_DIS		BIT(2)
#define  LN8411_TSBAT_ADC_DIS		BIT(1)
#define LN8411_IBUS_ADC1		0x16
#define LN8411_COMP_FLAG0		0x2a
#define LN8411_COMP_FLAG1		0x2c
#define  LN8411_ADC_DONE_FLAG		BIT(2)
#define LN8411_ADC_CTRL2		0x2d
#define LN8411_INT_MASK_2		0x32
#define  LN8411_PAUSE_INT_UPDATE	BIT(7)
#define  LN8411_CLEAR_INT		BIT(6)
#define LN8411_LION_CTRL		0x40
#define  LN8411_KEY_LOCK		0x00
#define  LN8411_KEY_EN_RESET		0xc6
#define  LN8411_KEY_EN_SW_OVERRIDE	0xaa
#define LN8411_TEST_MODE_CTRL		0x56
#define  LN8411_SOFT_RESET_REQ		BIT(0)
#define LN8411_CFG_10			0x5a
#define LN8411_BC_STS_C			0x62
#define  LN8411_CHIP_REV		GENMASK(7, 4)
#define LN8411_ALARM_CTRL		0x74
#define LN8411_ADC_CFG_2		0x76
#define  LN8411_CLEAR_LATCHED_STS	BIT(7)
#define  LN8411_PAUSE_ADC_UPDATES	BIT(5)
#define LN8411_SC_DITHER_CTRL		0x78
#define LN8411_OVPGATE_CTRL_0		0x89
#define  LN8411_OVPFETDR_V_CFG		BIT(6)
#define LN8411_SYS_STS			0x98
#define  LN8411_PMID_SWITCH_OK_STS	BIT(7)
#define  LN8411_INFET_OK_STS		BIT(6)
#define  LN8411_SWITCHING41_ACTIVE_STS	BIT(5)
#define  LN8411_SWITCHING21_ACTIVE_STS	BIT(3)
#define  LN8411_STANDBY_STS		BIT(1)
#define LN8411_SAFETY_STS		0x99
#define  LN8411_REV_IBUS_LATCHED	BIT(0)
#define LN8411_MAX_REG			0x9c

/* ADC channels, in register order from IBUS_ADC1 */
enum ln8411_adc {
	LN8411_ADC_IBUS,
	LN8411_ADC_VBUS,
	LN8411_ADC_VUSB,
	LN8411_ADC_VWPC,
	LN8411_ADC_VOUT,
	LN8411_ADC_VBAT,
	LN8411_ADC_IBAT,
	LN8411_ADC_TSBAT,
	LN8411_ADC_TDIE,
};

static const int ln8411_adc_lsb[] = {
	[LN8411_ADC_IBUS] = 1563,	/* uA */
	[LN8411_ADC_VBUS] = 6250,	/* uV */
	[LN8411_ADC_VOUT] = 1250,	/* uV */
	[LN8411_ADC_VBAT] = 1250,	/* uV */
	[LN8411_ADC_TDIE] = 5,		/* deci-degrees C */
};

/* Protection the vendor programs at reset */
#define LN8411_VBAT_OVP_UV		4525000
#define LN8411_VBAT_OVP_BASE_UV		4450000
#define LN8411_VBAT_OVP_STEP_UV		25000
#define LN8411_IBUS_UCP_INIT		0x10
#define LN8411_PMID2OUT_OVP_B0		0x05	/* 16% */

/* PPS */
#define PPS_VOL_STEP_UV			20000
#define PPS_CUR_STEP_UA			50000
#define PPS_CUR_MIN_UA			1000000
#define PPS_SETTLE_MS			300
#define PPS_REQ_ATTEMPTS		3
/* Renew a contract nothing changed in well before tPPSRequest runs out */
#define PPS_KEEPALIVE_MS		5000

/* The vendor's direct-charging constants */
#define DC_TA_VOL_PRE_OFFSET_UV		500000	/* above ratio x VBAT */
#define DC_TA_CUR_MAX_OFFSET_UA		200000	/* source limit above target */
#define DC_TA_VOL_STEP_ADJ_CC_UV	40000	/* per 2:1, doubled at 4:1 */
#define DC_TA_VOL_STEP_PRE_CV_UV	20000	/* per 2:1, doubled at 4:1 */
#define DC_TA_VOL_STEP_CV_UV		40000
#define DC_TA_IIN_OFFSET_UA		100000
#define DC_IIN_ADC_OFFSET_UA		20000
#define DC_IIN_CC_COMP_OFFSET_UA	25000
#define DC_IIN_MAX_OFFSET_UA		25000
#define DC_IIN_LOOP_STEP_UA		100000
#define DC_FV_CHANGE_UV			25000
#define DC_EOC_FV_MARGIN_UV		25000
#define DC_TA_MAX_VOL_4TO1_UV		21000000
#define DC_TA_MAX_VOL_2TO1_UV		11000000
#define DC_UCP_RETRIES			10
#define DC_UCP_DEBOUNCE			3
#define DC_START_ATTEMPTS		3
#define DC_TDIE_MAX_DECIC		1000

/* The vendor's window for komodo: start, stop, and the least worth having */
#define DC_VBATT_MIN_UV			3500000
#define DC_VBATT_HIGH_UV		4325000
#define DC_VBATT_MAX_UV			4470000
#define DC_CC_MIN_UA			1000000

#define DC_ADJUST_CC_MS			250
#define DC_CCMODE_MS			5000
#define DC_CVMODE_MS			2000
#define DC_UCP_RETRY_MS			300
#define DC_IDLE_POLL_MS			30000
#define DC_RETRY_MS			60000
#define DC_VBAT_SETTLE_MS		500
#define DC_PRESET_WAIT_MS		1000
#define DC_ENABLE_WAIT_MS		250

/* How long the external input FET may take, and the headroom it must give */
#define LN8411_GATE_WAIT_MS		1500
#define LN8411_VBUS_MARGIN_UV		100000

enum ln8411_state {
	LN8411_IDLE,		/* not charging; starts when the window allows */
	LN8411_ADJUST_CC,	/* ramping the source up to the input target */
	LN8411_CC,		/* holding the input current */
	LN8411_START_CV,	/* backing off onto the float voltage */
	LN8411_CV,		/* holding the float voltage, current tapering */
	LN8411_ERROR,		/* gave up on this source until it detaches */
};

enum ln8411_loop {
	LN8411_LOOP_INACTIVE,
	LN8411_LOOP_IIN,	/* input current at its limit */
	LN8411_LOOP_VFLT,	/* battery at its float voltage */
};

enum ln8411_inc {
	LN8411_INC_NONE,
	LN8411_INC_TA_VOL,
	LN8411_INC_TA_CUR,
};

struct ln8411 {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *tcpm_psy;
	struct power_supply *chg_psy;
	struct power_supply *fg_psy;
	struct notifier_block nb;
	struct delayed_work work;
	struct mutex lock; /* serialises the session state below */

	bool si_fet_ovp_drive;
	u32 iin_cfg_max_ua;
	u32 itopoff_ua;
	u32 vbatt_high_uv;

	/* Battery current allowed per cooling state, state 0 first */
	u32 *cool_levels;
	unsigned int n_cool_levels;
	unsigned long cool_thermal;	/* set by the thermal framework */
	unsigned long cool_user;	/* set through charge_control_limit */

	enum ln8411_state state;
	unsigned int ratio;		/* 2 or 4 during a session */
	unsigned int attempts;
	unsigned long retry_at;		/* jiffies: no new start before this */

	/* Session */
	int ta_uv, ta_ua, ta_max_uv, ta_max_ua;
	int ta_req_uv, ta_req_ua;	/* last values the source accepted */
	unsigned long pps_req_at;
	int cc_ua, fv_uv;		/* targets in force */
	int iin_cc_ua;			/* input current target */
	int iin_prev_ua;
	enum ln8411_inc prev_inc;
	unsigned int ucp_retries, ucp_debounce;

	/* Last readings, for the supply's properties */
	int ibus_ua, vbat_uv;
};

static const struct regmap_config ln8411_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = LN8411_MAX_REG,
};

static int ln8411_key(struct ln8411 *ln, unsigned int key)
{
	return regmap_write(ln->regmap, LN8411_LION_CTRL, key);
}

static int ln8411_read_adc(struct ln8411 *ln, enum ln8411_adc chan, int *val)
{
	unsigned int reg = LN8411_IBUS_ADC1 + 2 * chan;
	u8 raw[2];
	int ret, ret2;

	ret = ln8411_key(ln, LN8411_KEY_EN_SW_OVERRIDE);
	if (ret)
		return ret;

	/* Freeze the result registers so MSB and LSB belong together */
	ret = regmap_set_bits(ln->regmap, LN8411_ADC_CFG_2,
			      LN8411_PAUSE_ADC_UPDATES);
	if (!ret)
		ret = regmap_bulk_read(ln->regmap, reg, raw, sizeof(raw));
	ret2 = regmap_clear_bits(ln->regmap, LN8411_ADC_CFG_2,
				 LN8411_PAUSE_ADC_UPDATES);
	ln8411_key(ln, LN8411_KEY_LOCK);
	if (ret || ret2)
		return ret ?: ret2;

	*val = ((raw[0] << 8) | raw[1]) * ln8411_adc_lsb[chan];
	return 0;
}

static int ln8411_sys_sts(struct ln8411 *ln, unsigned int *val)
{
	int i, ret = 0;

	/* SYS_STS reads 0 for a moment while the state machine moves */
	for (i = 0; i < 10; i++) {
		ret = regmap_read(ln->regmap, LN8411_SYS_STS, val);
		if (!ret && *val)
			return 0;
		usleep_range(5000, 6000);
	}

	return ret ?: -EIO;
}

static int ln8411_clear_latches(struct ln8411 *ln)
{
	int ret;

	ret = ln8411_key(ln, LN8411_KEY_EN_SW_OVERRIDE);
	if (!ret)
		ret = regmap_set_bits(ln->regmap, LN8411_ADC_CFG_2,
				      LN8411_CLEAR_LATCHED_STS);
	ln8411_key(ln, LN8411_KEY_LOCK);
	if (ret)
		return ret;

	ret = regmap_set_bits(ln->regmap, LN8411_INT_MASK_2,
			      LN8411_PAUSE_INT_UPDATE | LN8411_CLEAR_INT);
	usleep_range(5000, 6000);
	if (!ret)
		ret = regmap_clear_bits(ln->regmap, LN8411_INT_MASK_2,
					LN8411_PAUSE_INT_UPDATE | LN8411_CLEAR_INT);
	return ret;
}

/*
 * Integration guide section 4: bring the part up idle, with its ADC on.  Also
 * the way out of a session, which leaves nothing latched behind.
 *
 * CTRL4.TSBAT_EN_PIN, which the vendor sets, stays clear: it makes switching
 * wait on the TSBAT pin, and nothing drives that pin on the caimito boards --
 * with it set the converter takes CP_EN and stays in standby, without a single
 * fault flag.
 */
static int ln8411_hw_init(struct ln8411 *ln)
{
	struct regmap *map = ln->regmap;
	int ret;

	ret = ln8411_key(ln, LN8411_KEY_EN_RESET);
	if (!ret)
		ret = regmap_set_bits(map, LN8411_TEST_MODE_CTRL,
				      LN8411_SOFT_RESET_REQ);
	if (ret)
		return ret;
	msleep(50);

	/* Both input gates off until a session picks its input */
	ret = regmap_clear_bits(map, LN8411_CTRL1,
				LN8411_OVPGATE_EN | LN8411_WPCGATE_EN);
	if (ret)
		return ret;

	/* 685 kHz, spread spectrum */
	ret = regmap_update_bits(map, LN8411_CTRL2, 0xfe, 0x9a);
	if (ret)
		return ret;

	ret = ln8411_key(ln, LN8411_KEY_EN_SW_OVERRIDE);
	if (!ret)
		ret = regmap_write(map, LN8411_SC_DITHER_CTRL, 0x7f);
	if (!ret)
		ret = regmap_set_bits(map, LN8411_ADC_CFG_2,
				      LN8411_CLEAR_LATCHED_STS);
	if (!ret)
		ret = regmap_clear_bits(map, LN8411_ALARM_CTRL, 0x1c);
	/* The USB input is isolated by a 10 V-drive silicon FET on some boards */
	if (!ret && ln->si_fet_ovp_drive)
		ret = regmap_set_bits(map, LN8411_OVPGATE_CTRL_0,
				      LN8411_OVPFETDR_V_CFG);
	ln8411_key(ln, LN8411_KEY_LOCK);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, LN8411_VBAT_OVP,
				 LN8411_VBAT_OVP_DIS | LN8411_VBAT_OVP_CFG,
				 (LN8411_VBAT_OVP_UV - LN8411_VBAT_OVP_BASE_UV) /
				 LN8411_VBAT_OVP_STEP_UV);
	if (!ret)
		ret = regmap_write(map, LN8411_IBUS_UCP, LN8411_IBUS_UCP_INIT);
	if (!ret)
		ret = regmap_update_bits(map, LN8411_PMID2OUT_OVP, 0x9f,
					 LN8411_PMID2OUT_OVP_B0);
	if (!ret)
		ret = regmap_set_bits(map, LN8411_INT_MASK_2,
				      LN8411_PAUSE_INT_UPDATE | LN8411_CLEAR_INT);
	usleep_range(5000, 6000);
	if (!ret)
		ret = regmap_clear_bits(map, LN8411_INT_MASK_2,
					LN8411_CLEAR_INT | LN8411_PAUSE_INT_UPDATE);
	if (ret)
		return ret;

	/* ADC on, without the channels nothing here reads */
	ret = regmap_write(map, LN8411_ADC_FN_DISABLE1,
			   LN8411_VUSB_ADC_DIS | LN8411_VWPC_ADC_DIS |
			   LN8411_IBAT_ADC_DIS | LN8411_TSBAT_ADC_DIS);
	if (!ret)
		ret = regmap_set_bits(map, LN8411_ADC_CTRL2, 0xc0);
	if (!ret)
		ret = regmap_update_bits(map, LN8411_ADC_CTRL, 0xc9,
					 LN8411_ADC_EN | LN8411_ADC_DONE_MASK);
	if (ret)
		return ret;

	/* ADC_DONE is masked: give the first conversion time, as the vendor does */
	msleep(350);

	return 0;
}

/* Protection per conversion ratio, the vendor's B0 tables */
static int ln8411_set_prot(struct ln8411 *ln)
{
	const bool four = ln->ratio == 4;
	struct regmap *map = ln->regmap;
	int ret;

	ret = ln8411_key(ln, LN8411_KEY_EN_SW_OVERRIDE);
	if (!ret)
		ret = regmap_update_bits(map, LN8411_IBUS_UCP, 0x03,
					 four ? 0x00 : 0x03);
	if (!ret)	/* 22 V : 12 V */
		ret = regmap_update_bits(map, LN8411_VUSB_OVP, 0xcf,
					 four ? 0xab : 0xa1);
	if (!ret)
		ret = regmap_update_bits(map, LN8411_VWPC_OVP, 0xcf,
					 four ? 0x8b : 0x81);
	if (!ret)
		ret = regmap_update_bits(map, LN8411_CFG_10, 0x01,
					 four ? 0x01 : 0x00);
	if (!ret)
		ret = regmap_write(map, LN8411_IBUS_OCP, four ? 0x0e : 0x04);
	ln8411_key(ln, LN8411_KEY_LOCK);

	return ret;
}

static unsigned int ln8411_active_sts(struct ln8411 *ln)
{
	return LN8411_PMID_SWITCH_OK_STS | LN8411_INFET_OK_STS |
	       (ln->ratio == 4 ? LN8411_SWITCHING41_ACTIVE_STS :
				 LN8411_SWITCHING21_ACTIVE_STS);
}

static void ln8411_cp_off(struct ln8411 *ln)
{
	/* Integration guide 5.4 */
	regmap_clear_bits(ln->regmap, LN8411_CTRL1, LN8411_CP_EN);
	msleep(60);
	regmap_clear_bits(ln->regmap, LN8411_CTRL1,
			  LN8411_QB_EN | LN8411_OVPGATE_EN | LN8411_WPCGATE_EN);
}

static int ln8411_cp_enable(struct ln8411 *ln)
{
	int ret;

	ret = regmap_set_bits(ln->regmap, LN8411_CTRL1, LN8411_QB_EN);
	if (ret)
		return ret;
	msleep(30);
	return regmap_set_bits(ln->regmap, LN8411_CTRL1, LN8411_CP_EN);
}

/*
 * Whether the converter is switching.  A part that dropped to standby on
 * reverse current (an under-current trip at light load) can be restarted, a
 * limited number of times; anything else ends the session.
 */
static int ln8411_check_active(struct ln8411 *ln)
{
	unsigned int sts, safety;
	int ret;

	ret = ln8411_sys_sts(ln, &sts);
	if (ret)
		return ret;

	if (sts == ln8411_active_sts(ln)) {
		/* A few healthy checks earn the retries back */
		if (ln->ucp_debounce && ln->ucp_retries != DC_UCP_RETRIES) {
			ln->ucp_debounce--;
		} else if (!ln->ucp_debounce) {
			ln->ucp_retries = DC_UCP_RETRIES;
			ln->ucp_debounce = DC_UCP_DEBOUNCE;
		}
		return 0;
	}

	if ((sts & LN8411_STANDBY_STS) &&
	    !regmap_read(ln->regmap, LN8411_SAFETY_STS, &safety) &&
	    (safety & LN8411_REV_IBUS_LATCHED))
		return -EAGAIN;

	dev_info(ln->dev, "not switching (SYS_STS %#x)\n", sts);
	return -EIO;
}

/* 2:1 or 4:1 from the USB input; integration guide 5.2 and 5.3 */
static int ln8411_cp_on(struct ln8411 *ln)
{
	unsigned int val;
	int i, ret;

	ret = regmap_update_bits(ln->regmap, LN8411_CTRL4,
				 LN8411_MODE | LN8411_TSBAT_EN_PIN,
				 ln->ratio == 4 ? LN8411_MODE_FWD4TO1 :
						  LN8411_MODE_FWD2TO1);
	if (!ret)
		ret = ln8411_set_prot(ln);
	if (!ret)
		ret = regmap_write(ln->regmap, LN8411_CTRL1, LN8411_OVPGATE_EN);
	if (ret)
		return ret;

	/*
	 * The USB input goes through an external FET whose gate takes a few
	 * hundred milliseconds to come up; until then VBUS is only VOUT leaking
	 * back through the converter, and a converter enabled on that drops to
	 * standby and stays there.  Wait for the source to actually be there.
	 */
	for (i = 0; i < LN8411_GATE_WAIT_MS / 20; i++) {
		int vbus, vout;

		msleep(20);
		if (ln8411_read_adc(ln, LN8411_ADC_VBUS, &vbus) ||
		    ln8411_read_adc(ln, LN8411_ADC_VOUT, &vout))
			continue;
		if (vbus > ln->ratio * vout + LN8411_VBUS_MARGIN_UV)
			break;
	}
	if (i == LN8411_GATE_WAIT_MS / 20) {
		dev_warn(ln->dev, "input gate did not come up\n");
		return -ETIMEDOUT;
	}

	ret = regmap_read(ln->regmap, LN8411_INT_STAT, &val);
	if (ret)
		return ret;
	if (!(val & LN8411_VUSB_INSERT_STAT))
		return -ENODEV;

	ret = ln8411_sys_sts(ln, &val);
	if (ret)
		return ret;
	if (!(val & LN8411_STANDBY_STS)) {
		dev_warn(ln->dev, "not in standby (SYS_STS %#x)\n", val);
		return -EBUSY;
	}

	/*
	 * With no input, PMID sits far below the output, so the PMID2OUT
	 * under-voltage comparator has been latched since the last session.
	 */
	ret = ln8411_clear_latches(ln);
	if (!ret)
		ret = ln8411_cp_enable(ln);
	if (ret)
		return ret;

	for (i = 0; i < 4; i++) {
		msleep(DC_ENABLE_WAIT_MS);
		ret = ln8411_check_active(ln);
		if (!ret)
			return 0;
		if (ret == -EAGAIN && ln->ucp_retries) {
			ln->ucp_retries--;
			ln8411_cp_off(ln);
			regmap_write(ln->regmap, LN8411_CTRL1, LN8411_OVPGATE_EN);
			ln8411_cp_enable(ln);
		}
	}

	return ret;
}

static int psy_get(struct power_supply *psy, enum power_supply_property psp,
		   int *val)
{
	union power_supply_propval pval;
	int ret;

	ret = power_supply_get_property(psy, psp, &pval);
	if (!ret)
		*val = pval.intval;
	return ret;
}

static int psy_set(struct power_supply *psy, enum power_supply_property psp,
		   int val)
{
	union power_supply_propval pval = { .intval = val };

	return power_supply_set_property(psy, psp, &pval);
}

/*
 * One PPS request.  Sources reject (-EOPNOTSUPP) or ask to wait (-EAGAIN) on a
 * request that follows the previous contract too closely, so leave each one
 * time to settle and retry those two answers.
 */
static int ln8411_pps_set(struct ln8411 *ln, enum power_supply_property psp,
			  int val)
{
	int i, ret = 0;

	for (i = 0; i < PPS_REQ_ATTEMPTS; i++) {
		ret = psy_set(ln->tcpm_psy, psp, val);
		msleep(PPS_SETTLE_MS);
		if (ret != -EOPNOTSUPP && ret != -EAGAIN)
			break;
	}

	return ret;
}

/*
 * Ask the source for ->ta_uv and ->ta_ua, rounded to its steps, current first
 * as the vendor does.  Only what changed is requested, unless the contract
 * needs renewing.
 */
static int ln8411_pps_apply(struct ln8411 *ln)
{
	bool renew = time_after(jiffies, ln->pps_req_at +
				msecs_to_jiffies(PPS_KEEPALIVE_MS));
	int ret;

	ln->ta_uv = clamp(rounddown(ln->ta_uv, PPS_VOL_STEP_UV), 0,
			  ln->ta_max_uv);
	ln->ta_ua = clamp(rounddown(ln->ta_ua, PPS_CUR_STEP_UA),
			  PPS_CUR_MIN_UA, ln->ta_max_ua);

	if (ln->ta_ua != ln->ta_req_ua) {
		ret = ln8411_pps_set(ln, POWER_SUPPLY_PROP_CURRENT_NOW,
				     ln->ta_ua);
		if (ret) {
			dev_warn(ln->dev, "PPS current %d uA refused: %d\n",
				 ln->ta_ua, ret);
			return ret;
		}
		ln->ta_req_ua = ln->ta_ua;
		ln->pps_req_at = jiffies;
		renew = false;
	}

	if (ln->ta_uv != ln->ta_req_uv || renew) {
		ret = ln8411_pps_set(ln, POWER_SUPPLY_PROP_VOLTAGE_NOW,
				     ln->ta_uv);
		if (ret) {
			dev_warn(ln->dev, "PPS voltage %d uV refused: %d\n",
				 ln->ta_uv, ret);
			return ret;
		}
		ln->ta_req_uv = ln->ta_uv;
		ln->pps_req_at = jiffies;
	}

	return 0;
}

/* The battery current the cooling state allows, or -1 for no limit */
static int ln8411_cool_limit(struct ln8411 *ln)
{
	unsigned long state = max(ln->cool_thermal, ln->cool_user);

	if (!ln->n_cool_levels || !state)
		return -1;
	return ln->cool_levels[min_t(unsigned long, state,
				     ln->n_cool_levels - 1)];
}

/* The policy's targets: battery current (cooling applied) and float voltage */
static int ln8411_get_targets(struct ln8411 *ln, int *cc_ua, int *fv_uv)
{
	int ret, limit;

	ret = psy_get(ln->chg_psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
		      cc_ua);
	if (!ret)
		ret = psy_get(ln->chg_psy,
			      POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
			      fv_uv);
	if (ret)
		return ret;

	limit = ln8411_cool_limit(ln);
	if (limit >= 0)
		*cc_ua = min(*cc_ua, limit);
	return 0;
}

/* Input current for a battery current: cc / ratio, within the part's limit */
static int ln8411_iin_for(struct ln8411 *ln, int cc_ua)
{
	int iin = min_t(int, ln->iin_cfg_max_ua,
			DC_IIN_MAX_OFFSET_UA + cc_ua / ln->ratio);

	return min(iin, ln->ta_max_ua);
}

/* The software input-current threshold: the vendor's IIN_CFG register value */
static int ln8411_iin_reg(struct ln8411 *ln)
{
	return ((ln->iin_cc_ua + PPS_CUR_STEP_UA) / DC_IIN_LOOP_STEP_UA + 1) *
	       DC_IIN_LOOP_STEP_UA;
}

/* Which limit the session is running into, as the vendor decides it */
static enum ln8411_loop ln8411_loop(struct ln8411 *ln, int vbatt_uv)
{
	if (ln->ibus_ua >= ln8411_iin_reg(ln))
		return LN8411_LOOP_IIN;
	if (vbatt_uv >= ln->fv_uv)
		return LN8411_LOOP_VFLT;
	return LN8411_LOOP_INACTIVE;
}

static void ln8411_set_state(struct ln8411 *ln, enum ln8411_state state)
{
	static const char * const names[] = {
		[LN8411_IDLE] = "idle",
		[LN8411_ADJUST_CC] = "adjusting",
		[LN8411_CC] = "constant current",
		[LN8411_START_CV] = "entering constant voltage",
		[LN8411_CV] = "constant voltage",
		[LN8411_ERROR] = "error",
	};

	if (ln->state == state)
		return;

	dev_dbg(ln->dev, "%s -> %s\n", names[ln->state], names[state]);
	if (state == LN8411_CV)
		dev_info(ln->dev, "constant voltage at %d mV, input %d mA\n",
			 ln->vbat_uv / 1000, ln->ibus_ua / 1000);
	ln->state = state;
	power_supply_changed(ln->psy);
}

static bool ln8411_charging(struct ln8411 *ln)
{
	return ln->state != LN8411_IDLE && ln->state != LN8411_ERROR;
}

/* Integration guide 5.4, then back to a fixed PDO and the main charger */
static void ln8411_stop(struct ln8411 *ln, enum ln8411_state next,
			const char *why)
{
	bool was_charging = ln8411_charging(ln);

	ln8411_cp_off(ln);
	if (ln8411_hw_init(ln))
		dev_warn(ln->dev, "re-initialising after the session failed\n");

	if (ln->tcpm_psy)
		psy_set(ln->tcpm_psy, POWER_SUPPLY_PROP_ONLINE, 1);
	if (ln->chg_psy)
		psy_set(ln->chg_psy, POWER_SUPPLY_PROP_CHARGE_TYPE,
			POWER_SUPPLY_CHARGE_TYPE_FAST);

	if (was_charging) {
		dev_info(ln->dev, "direct charging stopped: %s\n", why);
		pm_relax(ln->dev);
	}

	ln->ta_req_uv = 0;
	ln->ta_req_ua = 0;
	ln->ibus_ua = 0;
	ln8411_set_state(ln, next);
}

static int ln8411_start(struct ln8411 *ln, int cc_ua, int fv_uv)
{
	int vbat_uv, ret;

	/*
	 * PPS first: the buck copes with any PPS voltage, and a source without
	 * it should not cost the main charger a trip through bypass.
	 */
	ret = psy_set(ln->tcpm_psy, POWER_SUPPLY_PROP_ONLINE, 2);
	if (ret) {
		dev_dbg(ln->dev, "source offers no PPS: %d\n", ret);
		return ret == -EOPNOTSUPP ? -ENXIO : ret;
	}
	msleep(PPS_SETTLE_MS);

	ret = psy_get(ln->tcpm_psy, POWER_SUPPLY_PROP_VOLTAGE_MAX,
		      &ln->ta_max_uv);
	if (!ret)
		ret = psy_get(ln->tcpm_psy, POWER_SUPPLY_PROP_CURRENT_MAX,
			      &ln->ta_max_ua);
	if (ret)
		return ret;

	/* The vendor prefers 4:1 whenever the source reaches 21 V */
	if (ln->ta_max_uv >= DC_TA_MAX_VOL_4TO1_UV) {
		ln->ratio = 4;
	} else if (ln->ta_max_uv >= DC_TA_MAX_VOL_2TO1_UV) {
		ln->ratio = 2;
	} else {
		dev_info(ln->dev, "PPS tops out at %d mV\n",
			 ln->ta_max_uv / 1000);
		return -ENXIO;
	}

	ret = psy_set(ln->chg_psy, POWER_SUPPLY_PROP_CHARGE_TYPE,
		      POWER_SUPPLY_CHARGE_TYPE_BYPASS);
	if (ret) {
		dev_info(ln->dev, "main charger will not bypass: %d\n", ret);
		return ret;
	}

	/*
	 * The battery voltage that counts is the one with the buck out of the
	 * way: read while it was still charging, it sits a couple of hundred
	 * millivolts high, and a converter started on a source that far above
	 * the ratio finds its input out of range and stays in standby.
	 */
	msleep(DC_VBAT_SETTLE_MS);
	ret = ln8411_read_adc(ln, LN8411_ADC_VBAT, &vbat_uv);
	if (ret)
		return ret;
	if (vbat_uv > fv_uv)
		return -ERANGE;

	ln->cc_ua = cc_ua;
	ln->fv_uv = fv_uv;
	ln->iin_cc_ua = ln8411_iin_for(ln, cc_ua);
	ln->ta_uv = ln->ratio * vbat_uv + DC_TA_VOL_PRE_OFFSET_UV;
	ln->ta_ua = rounddown(ln->iin_cc_ua, PPS_CUR_STEP_UA) +
		    DC_TA_CUR_MAX_OFFSET_UA;
	ln->iin_prev_ua = 0;
	ln->prev_inc = LN8411_INC_NONE;
	ln->ucp_retries = DC_UCP_RETRIES;
	ln->ucp_debounce = DC_UCP_DEBOUNCE;
	ln->pps_req_at = jiffies;

	ret = ln8411_pps_apply(ln);
	if (ret)
		return ret;
	msleep(DC_PRESET_WAIT_MS);

	ret = ln8411_cp_on(ln);
	if (ret)
		return ret;

	pm_stay_awake(ln->dev);
	ln8411_set_state(ln, LN8411_ADJUST_CC);
	dev_info(ln->dev,
		 "direct charging %u:1: PPS %d mV %d mA (max %d mV %d mA), input %d mA, float %d mV\n",
		 ln->ratio, ln->ta_uv / 1000, ln->ta_ua / 1000,
		 ln->ta_max_uv / 1000, ln->ta_max_ua / 1000,
		 ln->iin_cc_ua / 1000, fv_uv / 1000);

	return 0;
}

static void ln8411_find_supplies(struct ln8411 *ln)
{
	struct fwnode_handle *fwnode = dev_fwnode(ln->dev);

	if (!ln->tcpm_psy)
		ln->tcpm_psy = power_supply_get_by_reference(fwnode,
							     "power-supplies");
	if (!ln->chg_psy)
		ln->chg_psy = power_supply_get_by_reference(fwnode,
							    "lionsemi,main-charger");
	if (!ln->fg_psy)
		ln->fg_psy = power_supply_get_by_reference(fwnode,
							   "lionsemi,fuel-gauge");
	if (IS_ERR(ln->tcpm_psy))
		ln->tcpm_psy = NULL;
	if (IS_ERR(ln->chg_psy))
		ln->chg_psy = NULL;
	if (IS_ERR(ln->fg_psy))
		ln->fg_psy = NULL;
}

/* Is a session worth starting?  Returns the next poll, 0 to wait for events */
static unsigned long ln8411_idle(struct ln8411 *ln)
{
	int online, ctype, cc_ua, fv_uv, vbatt_uv, vbat_uv, ret;
	const char *why;

	ln8411_find_supplies(ln);
	if (!ln->tcpm_psy || !ln->chg_psy || !ln->fg_psy) {
		why = "supplies not there yet";
		goto wait;
	}

	if (psy_get(ln->tcpm_psy, POWER_SUPPLY_PROP_ONLINE, &online) || !online) {
		ln->attempts = 0;
		ln->retry_at = jiffies;
		return 0;	/* nothing to do until something attaches */
	}
	if (time_before(jiffies, ln->retry_at))
		return jiffies_to_msecs(ln->retry_at - jiffies) + 1;

	if (psy_get(ln->chg_psy, POWER_SUPPLY_PROP_CHARGE_TYPE, &ctype) ||
	    ctype == POWER_SUPPLY_CHARGE_TYPE_NONE) {
		why = "main charger not charging";
		goto wait;
	}
	if (ln8411_get_targets(ln, &cc_ua, &fv_uv) || cc_ua <= DC_CC_MIN_UA) {
		why = "charge current too low";
		goto wait;
	}

	/* The vendor's window, on the gauge's view of the battery */
	if (psy_get(ln->fg_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbatt_uv) ||
	    vbatt_uv < DC_VBATT_MIN_UV ||
	    vbatt_uv > (int)READ_ONCE(ln->vbatt_high_uv)) {
		why = "battery outside the window";
		goto wait;
	}
	if (ln8411_read_adc(ln, LN8411_ADC_VBAT, &vbat_uv) || vbat_uv < 3000000) {
		why = "battery voltage unreadable or too low";
		goto wait;
	}

	ret = ln8411_start(ln, cc_ua, fv_uv);
	if (!ret) {
		ln->attempts = 0;
		return DC_ADJUST_CC_MS;
	}

	ln8411_stop(ln, LN8411_IDLE, "start failed");
	ln->retry_at = jiffies + msecs_to_jiffies(DC_RETRY_MS);
	if (ret == -ENXIO || ++ln->attempts >= DC_START_ATTEMPTS) {
		dev_info(ln->dev, "not direct charging from this source (%d)\n",
			 ret);
		ln8411_set_state(ln, LN8411_ERROR);
	} else {
		dev_info(ln->dev, "start failed (%d), retrying\n", ret);
	}
	return DC_RETRY_MS;

wait:
	dev_dbg(ln->dev, "not starting: %s\n", why);
	return DC_IDLE_POLL_MS;
}

/* Step the source voltage by @step, the vendor's way of meaning "more" */
static void ln8411_ta_vol_step(struct ln8411 *ln, int step)
{
	ln->ta_uv = min(ln->ta_uv + step, ln->ta_max_uv);
	ln->prev_inc = LN8411_INC_TA_VOL;
}

static bool ln8411_can_inc_ta_cur(struct ln8411 *ln)
{
	return ln->ta_ua + PPS_CUR_STEP_UA <
	       min(ln->ta_max_ua, ln->iin_cc_ua + DC_TA_CUR_MAX_OFFSET_UA);
}

static void ln8411_ta_cur_step(struct ln8411 *ln)
{
	ln->ta_ua = min(ln->ta_ua + PPS_CUR_STEP_UA, ln->ta_max_ua);
	ln->prev_inc = LN8411_INC_TA_CUR;
}

/* Back off from the input-current limit: current first, then voltage */
static void ln8411_ta_back_off(struct ln8411 *ln)
{
	if (ln->ta_ua > PPS_CUR_MIN_UA)
		ln->ta_ua -= PPS_CUR_STEP_UA;
	else
		ln->ta_uv -= PPS_VOL_STEP_UV;
}

/* Ramp up to the input target; returns whether the request changed */
static bool ln8411_adjust_cc(struct ln8411 *ln, enum ln8411_loop loop)
{
	const int step = DC_TA_VOL_STEP_ADJ_CC_UV * ln->ratio / 2;
	int iin = ln->ibus_ua;
	bool changed = true;

	switch (loop) {
	case LN8411_LOOP_IIN:
		ln8411_ta_back_off(ln);
		ln->prev_inc = LN8411_INC_NONE;
		ln8411_set_state(ln, LN8411_CC);
		return true;
	case LN8411_LOOP_VFLT:
		ln->prev_inc = LN8411_INC_NONE;
		ln8411_set_state(ln, LN8411_START_CV);
		return false;
	default:
		break;
	}

	if (iin > ln->iin_cc_ua - DC_IIN_ADC_OFFSET_UA ||
	    ln->ta_uv >= ln->ta_max_uv) {
		ln->prev_inc = LN8411_INC_NONE;
		ln8411_set_state(ln, LN8411_CC);
		changed = false;
	} else if (iin < ln->iin_cc_ua - DC_TA_IIN_OFFSET_UA ||
		   iin > ln->iin_prev_ua + DC_IIN_ADC_OFFSET_UA ||
		   ln->prev_inc == LN8411_INC_TA_CUR) {
		ln8411_ta_vol_step(ln, step);
	} else if (!ln8411_can_inc_ta_cur(ln)) {
		ln->prev_inc = LN8411_INC_NONE;
		ln8411_set_state(ln, LN8411_CC);
		changed = false;
	} else {
		ln8411_ta_cur_step(ln);
	}

	ln->iin_prev_ua = iin;
	return changed;
}

/* Hold the input current in its window, source current first */
static bool ln8411_ta_current_comp(struct ln8411 *ln)
{
	const int hi = ln->iin_cc_ua + DC_IIN_CC_COMP_OFFSET_UA;
	const int lo = ln->iin_cc_ua - DC_IIN_CC_COMP_OFFSET_UA;
	int iin = ln->ibus_ua;
	bool changed = true;

	if (iin > hi) {
		if (ln->ta_ua > ln->iin_cc_ua)
			ln->ta_ua -= PPS_CUR_STEP_UA;
		else if (iin < ln->iin_prev_ua - DC_IIN_ADC_OFFSET_UA)
			ln->ta_uv -= PPS_VOL_STEP_UV;	/* source in CV */
		else
			ln->ta_ua -= PPS_CUR_STEP_UA;	/* source limiting */
	} else if (iin < lo) {
		bool at_max = ln->ta_uv >= ln->ta_max_uv;

		if (iin > ln->iin_prev_ua + DC_IIN_ADC_OFFSET_UA ||
		    ln->prev_inc != LN8411_INC_TA_VOL) {
			if (!at_max)
				ln8411_ta_vol_step(ln, PPS_VOL_STEP_UV);
			else if (ln8411_can_inc_ta_cur(ln))
				ln8411_ta_cur_step(ln);
			else
				changed = false;
		} else {
			if (ln8411_can_inc_ta_cur(ln))
				ln8411_ta_cur_step(ln);
			else if (!at_max)
				ln8411_ta_vol_step(ln, PPS_VOL_STEP_UV);
			else
				changed = false;
		}
	} else {
		ln->prev_inc = LN8411_INC_NONE;
		changed = false;
	}

	ln->iin_prev_ua = iin;
	return changed;
}

/* With the source at its 1 A floor, the voltage sets the current */
static bool ln8411_ta_voltage_comp(struct ln8411 *ln)
{
	int iin = ln->ibus_ua;

	if (iin > ln->iin_cc_ua + DC_IIN_CC_COMP_OFFSET_UA) {
		ln->ta_uv -= PPS_VOL_STEP_UV;
		return true;
	}
	if (iin < ln->iin_cc_ua - DC_IIN_CC_COMP_OFFSET_UA &&
	    ln->ta_uv < ln->ta_max_uv) {
		ln->ta_uv += PPS_VOL_STEP_UV;
		return true;
	}
	return false;
}

/*
 * Follow the policy: a new battery current moves the input target and the
 * source current with it; a new float voltage in constant voltage re-ramps
 * from the battery voltage, as the vendor does on a tier change.
 */
static bool ln8411_apply_targets(struct ln8411 *ln, int cc_ua, int fv_uv)
{
	bool changed = false;
	int iin;

	if (fv_uv != ln->fv_uv) {
		if ((ln->state == LN8411_CV || ln->state == LN8411_START_CV) &&
		    abs(fv_uv - ln->fv_uv) > DC_FV_CHANGE_UV &&
		    !ln8411_read_adc(ln, LN8411_ADC_VBAT, &ln->vbat_uv)) {
			ln->ta_uv = ln->ratio * ln->vbat_uv +
				    DC_TA_VOL_PRE_OFFSET_UV;
			ln->prev_inc = LN8411_INC_NONE;
			ln->iin_prev_ua = 0;
			ln8411_set_state(ln, LN8411_ADJUST_CC);
			changed = true;
		}
		ln->fv_uv = fv_uv;
	}

	iin = ln8411_iin_for(ln, cc_ua);
	ln->cc_ua = cc_ua;
	if (iin != ln->iin_cc_ua) {
		ln->iin_cc_ua = iin;
		/* Still ramping, the source keeps its headroom above target */
		ln->ta_ua = rounddown(iin, PPS_CUR_STEP_UA);
		if (ln->state == LN8411_ADJUST_CC)
			ln->ta_ua += DC_TA_CUR_MAX_OFFSET_UA;
		ln->ta_ua = max(ln->ta_ua, PPS_CUR_MIN_UA);
		changed = true;
	}

	return changed;
}

/* One step of a running session.  Returns the next poll. */
static unsigned long ln8411_step(struct ln8411 *ln)
{
	int online, ctype, cc_ua, fv_uv, vbatt_uv, tdie, ret;
	enum ln8411_loop loop;
	bool changed = false;

	if (psy_get(ln->tcpm_psy, POWER_SUPPLY_PROP_ONLINE, &online) ||
	    online != 2) {
		ln8411_stop(ln, LN8411_IDLE, "source detached or left PPS");
		return 0;
	}
	if (psy_get(ln->chg_psy, POWER_SUPPLY_PROP_CHARGE_TYPE, &ctype) ||
	    ctype != POWER_SUPPLY_CHARGE_TYPE_BYPASS) {
		ln8411_stop(ln, LN8411_IDLE, "main charger took the battery back");
		return DC_IDLE_POLL_MS;
	}

	ret = ln8411_check_active(ln);
	if (ret == -EAGAIN && ln->ucp_retries) {
		/* Light load tripped under-current: restart the converter */
		ln->ucp_retries--;
		ln->ucp_debounce = DC_UCP_DEBOUNCE;
		ln8411_cp_off(ln);
		regmap_write(ln->regmap, LN8411_CTRL1, LN8411_OVPGATE_EN);
		ln8411_cp_enable(ln);
		return DC_UCP_RETRY_MS;
	}
	if (ret) {
		ln8411_stop(ln, ret == -EAGAIN ? LN8411_ERROR : LN8411_IDLE,
			    "charge pump stopped switching");
		ln->retry_at = jiffies + msecs_to_jiffies(DC_RETRY_MS);
		return DC_RETRY_MS;
	}

	if (ln8411_read_adc(ln, LN8411_ADC_IBUS, &ln->ibus_ua) ||
	    ln8411_read_adc(ln, LN8411_ADC_VBAT, &ln->vbat_uv) ||
	    ln8411_read_adc(ln, LN8411_ADC_TDIE, &tdie) ||
	    psy_get(ln->fg_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbatt_uv) ||
	    ln8411_get_targets(ln, &cc_ua, &fv_uv)) {
		ln8411_stop(ln, LN8411_IDLE, "cannot read the charge state");
		ln->retry_at = jiffies + msecs_to_jiffies(DC_RETRY_MS);
		return DC_RETRY_MS;
	}
	if (tdie > DC_TDIE_MAX_DECIC) {
		ln8411_stop(ln, LN8411_IDLE, "die too hot");
		ln->retry_at = jiffies + msecs_to_jiffies(DC_RETRY_MS);
		return DC_RETRY_MS;
	}
	if (vbatt_uv > DC_VBATT_MAX_UV) {
		ln8411_stop(ln, LN8411_IDLE, "battery above the window");
		return DC_IDLE_POLL_MS;
	}
	if (cc_ua <= DC_CC_MIN_UA) {
		ln8411_stop(ln, LN8411_IDLE, "charge current too low to bother");
		return DC_IDLE_POLL_MS;
	}

	changed = ln8411_apply_targets(ln, cc_ua, fv_uv);
	loop = ln8411_loop(ln, vbatt_uv);

	switch (ln->state) {
	case LN8411_ADJUST_CC:
		changed |= ln8411_adjust_cc(ln, loop);
		break;
	case LN8411_CC:
		if (loop == LN8411_LOOP_VFLT) {
			ln8411_set_state(ln, LN8411_START_CV);
		} else if (loop == LN8411_LOOP_IIN) {
			ln8411_ta_back_off(ln);
			changed = true;
		} else if (ln->ta_ua <= PPS_CUR_MIN_UA) {
			ln->ta_ua = PPS_CUR_MIN_UA;
			changed |= ln8411_ta_voltage_comp(ln);
		} else {
			changed |= ln8411_ta_current_comp(ln);
		}
		break;
	case LN8411_START_CV:
		if (loop == LN8411_LOOP_IIN) {
			ln8411_ta_back_off(ln);
			changed = true;
		} else if (loop == LN8411_LOOP_VFLT) {
			ln->ta_uv -= DC_TA_VOL_STEP_PRE_CV_UV * ln->ratio / 2;
			changed = true;
		} else {
			ln8411_set_state(ln, LN8411_CV);
		}
		break;
	case LN8411_CV:
		/* Tapered off: the main charger finishes the job */
		if (loop == LN8411_LOOP_INACTIVE &&
		    ln->ibus_ua < (int)ln->itopoff_ua &&
		    vbatt_uv >= ln->fv_uv - DC_EOC_FV_MARGIN_UV) {
			ln8411_stop(ln, LN8411_IDLE, "tapered to top-off");
			return DC_IDLE_POLL_MS;
		}
		if (loop == LN8411_LOOP_IIN) {
			ln8411_ta_back_off(ln);
			changed = true;
		} else if (loop == LN8411_LOOP_VFLT) {
			ln->ta_uv -= DC_TA_VOL_STEP_CV_UV;
			changed = true;
		}
		break;
	default:
		break;
	}

	dev_dbg(ln->dev,
		"st %d loop %d ibus %d/%d mA vbat %d/%d mV fv %d mV: PPS %d mV %d mA\n",
		ln->state, loop, ln->ibus_ua / 1000, ln->iin_cc_ua / 1000,
		ln->vbat_uv / 1000, vbatt_uv / 1000, ln->fv_uv / 1000,
		ln->ta_uv / 1000, ln->ta_ua / 1000);

	if (ln8411_pps_apply(ln)) {
		ln8411_stop(ln, LN8411_IDLE, "PPS request failed");
		ln->retry_at = jiffies + msecs_to_jiffies(DC_RETRY_MS);
		return DC_RETRY_MS;
	}

	switch (ln->state) {
	case LN8411_ADJUST_CC:
		return DC_ADJUST_CC_MS;
	case LN8411_CC:
		return changed ? DC_ADJUST_CC_MS : DC_CCMODE_MS;
	case LN8411_START_CV:
		return changed ? DC_CVMODE_MS : DC_ADJUST_CC_MS;
	default:
		return DC_CVMODE_MS;
	}
}

static void ln8411_work(struct work_struct *work)
{
	struct ln8411 *ln = container_of(work, struct ln8411, work.work);
	unsigned long delay = 0;
	int online;

	guard(mutex)(&ln->lock);

	switch (ln->state) {
	case LN8411_IDLE:
		delay = ln8411_idle(ln);
		break;
	case LN8411_ERROR:
		/* Wait for a detach before trying this source again */
		if (ln->tcpm_psy &&
		    !psy_get(ln->tcpm_psy, POWER_SUPPLY_PROP_ONLINE, &online) &&
		    !online) {
			ln->attempts = 0;
			ln->retry_at = jiffies;
			ln8411_set_state(ln, LN8411_IDLE);
		}
		break;
	default:
		delay = ln8411_step(ln);
		break;
	}

	if (delay)
		queue_delayed_work(system_dfl_wq, &ln->work,
				   msecs_to_jiffies(delay));
}

static int ln8411_psy_changed(struct notifier_block *nb, unsigned long evt,
			      void *data)
{
	struct ln8411 *ln = container_of(nb, struct ln8411, nb);
	struct power_supply *psy = data;

	/*
	 * Attach and detach.  A running session polls the source itself, and
	 * every PPS step it makes lands here too, so leave its cadence alone;
	 * give an attach time to finish negotiating.
	 */
	if (evt != PSY_EVENT_PROP_CHANGED || psy != READ_ONCE(ln->tcpm_psy) ||
	    ln8411_charging(ln))
		return NOTIFY_OK;

	mod_delayed_work(system_dfl_wq, &ln->work, msecs_to_jiffies(2000));
	return NOTIFY_OK;
}

static int ln8411_tz_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct ln8411 *ln = thermal_zone_device_priv(tz);
	int ret;

	ret = ln8411_read_adc(ln, LN8411_ADC_TDIE, temp);
	if (!ret)
		*temp *= 100;	/* deci- to milli-degrees */
	return ret;
}

static const struct thermal_zone_device_ops ln8411_tz_ops = {
	.get_temp = ln8411_tz_get_temp,
};

static int ln8411_cdev_get_max_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct ln8411 *ln = cdev->devdata;

	*state = ln->n_cool_levels - 1;
	return 0;
}

static int ln8411_cdev_get_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct ln8411 *ln = cdev->devdata;

	*state = READ_ONCE(ln->cool_thermal);
	return 0;
}

static int ln8411_cdev_set_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long state)
{
	struct ln8411 *ln = cdev->devdata;

	if (state >= ln->n_cool_levels)
		return -EINVAL;

	/* The session's next step picks the new limit up */
	WRITE_ONCE(ln->cool_thermal, state);
	return 0;
}

static const struct thermal_cooling_device_ops ln8411_cdev_ops = {
	.get_max_state = ln8411_cdev_get_max_state,
	.get_cur_state = ln8411_cdev_get_cur_state,
	.set_cur_state = ln8411_cdev_set_cur_state,
};

static const enum power_supply_property ln8411_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,
};

static int ln8411_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct ln8411 *ln = power_supply_get_drvdata(psy);
	bool charging;
	int ret = 0;

	guard(mutex)(&ln->lock);
	charging = ln8411_charging(ln);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = charging;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = charging ? POWER_SUPPLY_STATUS_CHARGING :
					 POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		if (!charging)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
		else if (ln->state == LN8411_CV || ln->state == LN8411_START_CV)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		else
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = ln8411_read_adc(ln, LN8411_ADC_VBUS, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = ln8411_read_adc(ln, LN8411_ADC_IBUS, &val->intval);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = charging ? ln->iin_cc_ua : 0;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = ln8411_read_adc(ln, LN8411_ADC_TDIE, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		val->intval = ln->cool_user;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX:
		val->intval = ln->n_cool_levels ? ln->n_cool_levels - 1 : 0;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

/*
 * charge_control_limit: a cooling level for userspace thermal policy, which is
 * where the vendor keeps it.  online: 1 asks for an attempt now, even on a
 * source given up on; 0 ends a session and holds off until the next attach.
 */
static int ln8411_set_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       const union power_supply_propval *val)
{
	struct ln8411 *ln = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		if (val->intval < 0 || val->intval >= ln->n_cool_levels)
			return -EINVAL;
		WRITE_ONCE(ln->cool_user, val->intval);
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		break;
	default:
		return -EINVAL;
	}

	scoped_guard(mutex, &ln->lock) {
		if (!val->intval) {
			if (ln8411_charging(ln))
				ln8411_stop(ln, LN8411_ERROR, "stopped by request");
			else
				ln8411_set_state(ln, LN8411_ERROR);
			return 0;
		}
		if (ln8411_charging(ln))
			return 0;
		ln->attempts = 0;
		ln->retry_at = jiffies;
		ln8411_set_state(ln, LN8411_IDLE);
	}
	mod_delayed_work(system_dfl_wq, &ln->work, 0);

	return 0;
}

static int ln8411_property_is_writeable(struct power_supply *psy,
					enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_ONLINE ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT;
}

static const struct power_supply_desc ln8411_psy_desc = {
	.name = "ln8411",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = ln8411_props,
	.num_properties = ARRAY_SIZE(ln8411_props),
	.get_property = ln8411_get_property,
	.set_property = ln8411_set_property,
	.property_is_writeable = ln8411_property_is_writeable,
};

static void ln8411_teardown(void *data)
{
	struct ln8411 *ln = data;

	power_supply_unreg_notifier(&ln->nb);
	cancel_delayed_work_sync(&ln->work);
	scoped_guard(mutex, &ln->lock)
		ln8411_stop(ln, LN8411_ERROR, "driver removed");
	if (ln->tcpm_psy)
		power_supply_put(ln->tcpm_psy);
	if (ln->chg_psy)
		power_supply_put(ln->chg_psy);
	if (ln->fg_psy)
		power_supply_put(ln->fg_psy);
}

static int ln8411_parse_cooling(struct ln8411 *ln)
{
	struct device *dev = ln->dev;
	struct thermal_cooling_device *cdev;
	int n;

	n = device_property_count_u32(dev, "lionsemi,cooling-levels-microamp");
	if (n <= 0)
		return 0;
	if (n < 2)
		return dev_err_probe(dev, -EINVAL, "need two cooling levels\n");

	ln->cool_levels = devm_kcalloc(dev, n, sizeof(*ln->cool_levels),
				       GFP_KERNEL);
	if (!ln->cool_levels)
		return -ENOMEM;
	device_property_read_u32_array(dev, "lionsemi,cooling-levels-microamp",
				       ln->cool_levels, n);
	ln->n_cool_levels = n;

	cdev = devm_thermal_of_cooling_device_register(dev, 0,
						       "ln8411", ln,
						       &ln8411_cdev_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "cannot register the cooling device\n");
	return 0;
}

static int ln8411_debugfs_vbatt_get(void *data, u64 *val)
{
	struct ln8411 *ln = data;

	*val = READ_ONCE(ln->vbatt_high_uv);
	return 0;
}

static int ln8411_debugfs_vbatt_set(void *data, u64 val)
{
	struct ln8411 *ln = data;

	if (val < DC_VBATT_MIN_UV || val > DC_VBATT_MAX_UV)
		return -EINVAL;
	WRITE_ONCE(ln->vbatt_high_uv, val);
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(ln8411_vbatt_high_fops, ln8411_debugfs_vbatt_get,
			 ln8411_debugfs_vbatt_set, "%llu\n");

static void ln8411_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

static int ln8411_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = { };
	struct thermal_zone_device *tz;
	struct ln8411 *ln;
	struct dentry *dir;
	unsigned int id, sts;
	int ret;

	ln = devm_kzalloc(dev, sizeof(*ln), GFP_KERNEL);
	if (!ln)
		return -ENOMEM;
	ln->dev = dev;
	ln->vbatt_high_uv = DC_VBATT_HIGH_UV;

	ln->regmap = devm_regmap_init_i2c(client, &ln8411_regmap_config);
	if (IS_ERR(ln->regmap))
		return PTR_ERR(ln->regmap);

	ret = regmap_read(ln->regmap, LN8411_DEVICE_ID, &id);
	if (!ret)
		ret = regmap_read(ln->regmap, LN8411_BC_STS_C, &sts);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the device ID\n");
	/* Revision 1 (A1) needs workarounds this driver does not carry */
	if (FIELD_GET(LN8411_CHIP_REV, sts) < 2)
		return dev_err_probe(dev, -ENODEV,
				     "unsupported revision %lu\n",
				     FIELD_GET(LN8411_CHIP_REV, sts));

	ln->si_fet_ovp_drive = device_property_read_bool(dev,
					"lionsemi,si-fet-ovp-drive");
	ln->iin_cfg_max_ua = 3000000;
	device_property_read_u32(dev, "input-current-limit-microamp",
				 &ln->iin_cfg_max_ua);
	ln->itopoff_ua = 500000;
	device_property_read_u32(dev, "lionsemi,input-topoff-microamp",
				 &ln->itopoff_ua);

	ret = devm_mutex_init(dev, &ln->lock);
	if (ret)
		return ret;

	ret = ln8411_hw_init(ln);
	if (ret)
		return dev_err_probe(dev, ret, "hardware init failed\n");

	/* A session holds the system awake, as the vendor's does */
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = ln;
	ln->psy = devm_power_supply_register(dev, &ln8411_psy_desc, &psy_cfg);
	if (IS_ERR(ln->psy))
		return dev_err_probe(dev, PTR_ERR(ln->psy),
				     "cannot register the power supply\n");

	ret = ln8411_parse_cooling(ln);
	if (ret)
		return ret;

	/* The die sensor; the vendor exports it as usbc-therm-adc */
	tz = devm_thermal_of_zone_register(dev, 0, ln, &ln8411_tz_ops);
	if (IS_ERR(tz) && PTR_ERR(tz) != -ENODEV)
		return dev_err_probe(dev, PTR_ERR(tz),
				     "cannot register the die sensor\n");

	dir = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file_unsafe("vbatt_high_uv", 0644, dir, ln,
				   &ln8411_vbatt_high_fops);
	ret = devm_add_action_or_reset(dev, ln8411_debugfs_remove, dir);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&ln->work, ln8411_work);
	i2c_set_clientdata(client, ln);
	ln->nb.notifier_call = ln8411_psy_changed;
	ret = power_supply_reg_notifier(&ln->nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, ln8411_teardown, ln);
	if (ret)
		return ret;

	dev_info(dev, "LN8411 id %#x rev %lu\n", id,
		 FIELD_GET(LN8411_CHIP_REV, sts));
	queue_delayed_work(system_dfl_wq, &ln->work, msecs_to_jiffies(5000));

	return 0;
}

static int ln8411_suspend(struct device *dev)
{
	struct ln8411 *ln = dev_get_drvdata(dev);

	/* Only reached between sessions: a session keeps the system awake */
	cancel_delayed_work_sync(&ln->work);
	return 0;
}

static int ln8411_resume(struct device *dev)
{
	struct ln8411 *ln = dev_get_drvdata(dev);

	queue_delayed_work(system_dfl_wq, &ln->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ln8411_pm_ops, ln8411_suspend, ln8411_resume);

static const struct of_device_id ln8411_of_match[] = {
	{ .compatible = "lionsemi,ln8411" },
	{ }
};
MODULE_DEVICE_TABLE(of, ln8411_of_match);

static const struct i2c_device_id ln8411_i2c_ids[] = {
	{ "ln8411" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ln8411_i2c_ids);

static struct i2c_driver ln8411_driver = {
	.driver = {
		.name = "ln8411",
		.of_match_table = ln8411_of_match,
		.pm = pm_sleep_ptr(&ln8411_pm_ops),
	},
	.probe = ln8411_probe,
	.id_table = ln8411_i2c_ids,
};
module_i2c_driver(ln8411_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Lion Semiconductor LN8411 direct charger driver");
MODULE_LICENSE("GPL");
