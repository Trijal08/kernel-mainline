// SPDX-License-Identifier: GPL-2.0-only
/* KUnit tests of the limits, included by max77759_charger.c */

#include <kunit/test.h>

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

static struct kunit_case max77759_charger_test_cases[] = {
	KUNIT_CASE(max77759_test_battery_limits),
	KUNIT_CASE(max77759_test_float_voltage),
	KUNIT_CASE(max77759_test_temp_outside),
	{ }
};

static struct kunit_suite max77759_charger_test_suite = {
	.name = "max77759_charger",
	.test_cases = max77759_charger_test_cases,
};

kunit_test_suite(max77759_charger_test_suite);
