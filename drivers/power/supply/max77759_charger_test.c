// SPDX-License-Identifier: GPL-2.0-only
/* KUnit tests of the inputs and the limits, included by max77759_charger.c */

#include <kunit/test.h>

#define TEST_VALID	MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID

static void max77759_test_use_wireless(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, use_wireless(false, false, 700000, TEST_VALID));
	KUNIT_EXPECT_TRUE(test, use_wireless(false, false, 125000, TEST_VALID));
	/* The output of the receiver can come up later */
	KUNIT_EXPECT_TRUE(test, use_wireless(false, false, 700000,
					     MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE));

	/* No pad, or one that offers next to nothing */
	KUNIT_EXPECT_FALSE(test, use_wireless(false, false, 0, TEST_VALID));
	KUNIT_EXPECT_FALSE(test, use_wireless(false, false, 124999, TEST_VALID));
	KUNIT_EXPECT_FALSE(test, use_wireless(false, false, -ENODEV, TEST_VALID));

	KUNIT_EXPECT_FALSE(test, use_wireless(false, false, 700000,
					      MAX77759_CHGR_CHGIN_DTLS_VBUS_OVERVOLTAGE));
}

static void max77759_test_wcin_lost(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, wcin_lost(true, MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE));
	/* Not on yet after the start, or still there */
	KUNIT_EXPECT_FALSE(test, wcin_lost(false, MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE));
	KUNIT_EXPECT_FALSE(test, wcin_lost(true, TEST_VALID));
}

static void max77759_test_usb_wins(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, use_wireless(true, false, 700000, TEST_VALID));
	KUNIT_EXPECT_FALSE(test, use_wireless(false, true, 700000, TEST_VALID));
	KUNIT_EXPECT_FALSE(test, use_wireless(true, true, 700000, TEST_VALID));
}

static void max77759_test_wcin_limit(struct kunit *test)
{
	static const struct {
		unsigned int ua, sel;
	} tests[] = {
		{ 0, 0x3 },
		{ 125000, 0x3 },
		{ 156249, 0x3 },
		{ 156250, 0x4 },
		{ 500000, 0xf },	/* the default of the chip */
		{ 700000, 0x15 },	/* 687.5 mA, never more than asked for */
		{ 3000000, 0x3f },
	};
	unsigned int sel;
	int i;

	for (i = 0; i < ARRAY_SIZE(tests); i++) {
		linear_range_get_selector_within(&wcin_ilim_range, tests[i].ua, &sel);
		KUNIT_EXPECT_EQ(test, sel, tests[i].sel);
	}
}

static void max77759_test_battery_limits(struct kunit *test)
{
	const struct linear_range *cc = chgcc_limit_ranges, *cv = chg_cv_prm_ranges;
	int n = ARRAY_SIZE(chgcc_limit_ranges), m = ARRAY_SIZE(chg_cv_prm_ranges);

	KUNIT_EXPECT_EQ(test, battery_limit(1000000, cc, n, CHG_CC_DEFAULT_UA), 1000000);
	KUNIT_EXPECT_EQ(test, battery_limit(4200, cv, m, CHG_FV_DEFAULT_MV), 4200);

	/* The battery node does not have it */
	KUNIT_EXPECT_EQ(test, battery_limit(-EINVAL, cc, n, CHG_CC_DEFAULT_UA),
			CHG_CC_DEFAULT_UA);
	KUNIT_EXPECT_EQ(test, battery_limit(-EINVAL / 1000, cv, m, CHG_FV_DEFAULT_MV),
			CHG_FV_DEFAULT_MV);

	/* More than the chip can do */
	KUNIT_EXPECT_EQ(test, battery_limit(5382000, cc, n, CHG_CC_DEFAULT_UA), 4000190);
	KUNIT_EXPECT_EQ(test, battery_limit(4550, cv, m, CHG_FV_DEFAULT_MV), 4500);
}

static void max77759_test_float_voltage(struct kunit *test)
{
	static const struct {
		u32 mv, sel;
	} tests[] = {
		{ 3800, 0x38 },
		{ 3899, 0x38 },
		{ 3950, 0x39 },		/* 3.9 V, as there is no step up to 4.0 V */
		{ 4000, 0x0 },
		{ 4205, 0x14 },		/* 4.20 V, never more than the battery takes */
		{ 4300, 0x1e },
		{ 4500, 0x32 },
	};
	u32 sel;
	int i;

	for (i = 0; i < ARRAY_SIZE(tests); i++) {
		KUNIT_ASSERT_EQ(test, float_voltage_selector(tests[i].mv, &sel), 0);
		KUNIT_EXPECT_EQ(test, sel, tests[i].sel);
	}

	/* Such a battery cannot be charged safely */
	KUNIT_EXPECT_EQ(test, float_voltage_selector(3799, &sel), -EINVAL);
}

static void max77759_test_temp_outside(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, temp_outside(200, 20, 46, false));
	KUNIT_EXPECT_FALSE(test, temp_outside(459, 20, 46, false));
	KUNIT_EXPECT_TRUE(test, temp_outside(199, 20, 46, false));
	KUNIT_EXPECT_TRUE(test, temp_outside(460, 20, 46, false));

	/* Not back right after the limit */
	KUNIT_EXPECT_TRUE(test, temp_outside(219, 20, 46, true));
	KUNIT_EXPECT_FALSE(test, temp_outside(220, 20, 46, true));
	KUNIT_EXPECT_TRUE(test, temp_outside(440, 20, 46, true));
	KUNIT_EXPECT_FALSE(test, temp_outside(439, 20, 46, true));

	/* Below zero, and without limits */
	KUNIT_EXPECT_TRUE(test, temp_outside(-101, -10, 46, false));
	KUNIT_EXPECT_FALSE(test, temp_outside(-100, -10, 46, false));
	KUNIT_EXPECT_FALSE(test, temp_outside(-400, INT_MIN, INT_MAX, true));
	KUNIT_EXPECT_FALSE(test, temp_outside(900, INT_MIN, INT_MAX, true));
}

static void max77759_test_cooling(struct kunit *test)
{
	u32 state, power;

	KUNIT_EXPECT_EQ(test, cooled(2266770, 0), 2266770);
	KUNIT_EXPECT_EQ(test, cooled(2266770, 5), 1133385);
	KUNIT_EXPECT_EQ(test, cooled(2266770, COOLING_MAX_STATE), 0);

	KUNIT_EXPECT_EQ(test, cooling_power_to_state(9743, 20000), 0);
	KUNIT_EXPECT_EQ(test, cooling_power_to_state(9743, 9743), 0);
	KUNIT_EXPECT_EQ(test, cooling_power_to_state(9743, 9742), 1);
	KUNIT_EXPECT_EQ(test, cooling_power_to_state(9743, 0), COOLING_MAX_STATE);

	/* Never more than was granted, and no state lower than needed */
	for (power = 0; power <= 9743; power += 7) {
		state = cooling_power_to_state(9743, power);
		KUNIT_EXPECT_LE(test, cooled(9743, state), power);
		if (state)
			KUNIT_EXPECT_GE(test, cooled(9743, state - 1), power);
	}

	/* The battery node has no current */
	KUNIT_EXPECT_EQ(test, cooling_power_to_state(0, 0), 0);
}

static void max77759_test_cooled_input(struct kunit *test)
{
	struct max77759_charger *chg = kunit_kzalloc(test, sizeof(*chg), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, chg);
	chg->input_limit_ua = 1500000;

	chg->cooling_state = COOLING_MAX_STATE - 1;
	KUNIT_EXPECT_EQ(test, lowest_input_limit(chg, 3000000), 1500000);
	KUNIT_EXPECT_EQ(test, lowest_input_limit(chg, 500000), 500000);

	chg->cooling_state = COOLING_MAX_STATE;
	KUNIT_EXPECT_EQ(test, lowest_input_limit(chg, 3000000), 0);
}

static struct kunit_case max77759_charger_test_cases[] = {
	KUNIT_CASE(max77759_test_use_wireless),
	KUNIT_CASE(max77759_test_wcin_lost),
	KUNIT_CASE(max77759_test_usb_wins),
	KUNIT_CASE(max77759_test_wcin_limit),
	KUNIT_CASE(max77759_test_battery_limits),
	KUNIT_CASE(max77759_test_float_voltage),
	KUNIT_CASE(max77759_test_temp_outside),
	KUNIT_CASE(max77759_test_cooling),
	KUNIT_CASE(max77759_test_cooled_input),
	{ }
};

static struct kunit_suite max77759_charger_test_suite = {
	.name = "max77759_charger",
	.test_cases = max77759_charger_test_cases,
};

kunit_test_suite(max77759_charger_test_suite);
