// SPDX-License-Identifier: GPL-2.0-only
/* KUnit tests of the current limits, included by p9412_charger.c */

#include <kunit/test.h>

static void p9412_test_bpp(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_BPP, 0, 5000, true), 700000);
	/* A device that is not in the middle of the pad */
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_BPP, 0, 4650, true), 700000);
	/* The negotiated power has no meaning here */
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_BPP, 2, 5000, true), 700000);
}

static void p9412_test_epp(struct kunit *test)
{
	/* 15 W, 12 W, 10 W and less than that were negotiated, or it is not known */
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 30, 10000, true), 1000000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 24, 10000, true), 1000000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 20, 10000, true), 900000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 19, 10000, true), 500000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 10, 10000, true), 450000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 5, 10000, true), 225000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 0, 10000, true), 500000);
	/* The higher limits are only for the higher voltages */
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 30, 5000, true), 700000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 30, 8999, true), 555000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 30, 9000, true), 1000000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 30, 12000, true), 833000);
}

static void p9412_test_careful(struct kunit *test)
{
	/* No values to find metal with, or a mode that is not supported */
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_BPP, 0, 5000, false), 500000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 10, 10000, false), 450000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_EPP, 24, 10000, false), 500000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(3, 0, 5000, true), 500000);
	KUNIT_EXPECT_EQ(test, p9412_max_current(3, 30, 10000, true), 500000);
	/* The output is off or just coming up */
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_BPP, 0, 0, true), P9412_START_UA);
	KUNIT_EXPECT_EQ(test, p9412_max_current(P9412_MODE_BPP, 0, 1, true), 700000);
}

static void p9412_test_ramp(struct kunit *test)
{
	int ua = 0, steps = 0;

	KUNIT_EXPECT_EQ(test, p9412_ramp_current(0, 700000), P9412_START_UA);
	KUNIT_EXPECT_EQ(test, p9412_ramp_current(0, 100000), 100000);
	KUNIT_EXPECT_EQ(test, p9412_ramp_current(700000, 450000), 450000);

	while (ua < 700000 && steps++ < 10)
		ua = p9412_ramp_current(ua, 700000);
	KUNIT_EXPECT_EQ(test, ua, 700000);
	KUNIT_EXPECT_EQ(test, steps, 7);
}

static void p9412_test_warm(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, p9412_warm_current(925000, 1000000, 59), 1000000);
	KUNIT_EXPECT_EQ(test, p9412_warm_current(925000, 1000000, 60), 925000);
	KUNIT_EXPECT_EQ(test, p9412_warm_current(925000, 1000000, 64), 925000);
	KUNIT_EXPECT_EQ(test, p9412_warm_current(925000, 1000000, 65), 825000);
	KUNIT_EXPECT_EQ(test, p9412_warm_current(525000, 1000000, 79), 500000);
	/* It can still start, and the pad may allow less */
	KUNIT_EXPECT_EQ(test, p9412_warm_current(0, 1000000, 70), 500000);
	KUNIT_EXPECT_EQ(test, p9412_warm_current(425000, 450000, 70), 450000);
}

static void p9412_test_over_current(struct kunit *test)
{
	int ceiling = 700000, ua, steps, trips;

	KUNIT_EXPECT_EQ(test, p9412_trip_current(525000), 425000);
	KUNIT_EXPECT_EQ(test, p9412_trip_current(225000), P9412_START_UA);
	KUNIT_EXPECT_EQ(test, p9412_trip_current(P9412_START_UA), P9412_START_UA);
	KUNIT_EXPECT_EQ(test, p9412_trip_current(0), P9412_START_UA);

	/* A pad that cannot give 500 mA is found out with the first try */
	for (trips = 0; trips < P9412_MAX_TRIPS; trips++) {
		for (ua = 0, steps = 0; ua < min(ceiling, 500000) && steps < 10; steps++)
			ua = p9412_ramp_current(ua, ceiling);
		if (ua < 500000)
			break;
		ceiling = p9412_trip_current(ua);
	}
	KUNIT_EXPECT_EQ(test, trips, 1);
	KUNIT_EXPECT_EQ(test, ua, 425000);
}

static void p9412_test_pad_current(struct kunit *test)
{
	/* The charger itself stops at 4.5 V, so this is never low with BPP */
	KUNIT_EXPECT_FALSE(test, p9412_vout_below(4500, 5000, P9412_LOW_VOUT));
	/* The output is off, or still on the way from BPP to EPP */
	KUNIT_EXPECT_TRUE(test, p9412_vout_below(0, 5000, P9412_RAMP_VOUT));
	KUNIT_EXPECT_TRUE(test, p9412_vout_below(4978, 10000, P9412_RAMP_VOUT));

	KUNIT_EXPECT_EQ(test, p9412_pad_current(325000, 1000000, 8500, 10000, true), 1000000);
	KUNIT_EXPECT_EQ(test, p9412_pad_current(325000, 1000000, 8500, 10000, false), 500000);
	KUNIT_EXPECT_EQ(test, p9412_pad_current(325000, 1000000, 8499, 10000, true), 325000);
	KUNIT_EXPECT_EQ(test, p9412_pad_current(325000, 225000, 8499, 10000, true), 225000);
	KUNIT_EXPECT_EQ(test, p9412_pad_current(0, 1000000, 0, 10000, false), P9412_START_UA);
	/* More than the safe current needs a better output */
	KUNIT_EXPECT_EQ(test, p9412_pad_current(500000, 1000000, 9000, 10000, true), 1000000);
	KUNIT_EXPECT_EQ(test, p9412_pad_current(500000, 1000000, 8999, 10000, true), 500000);
}

static void p9412_test_too_much(struct kunit *test)
{
	/* The output fell, maybe because the device was still being moved */
	KUNIT_EXPECT_FALSE(test, p9412_too_much(500000, 1999, false));
	KUNIT_EXPECT_TRUE(test, p9412_too_much(500000, 2000, false));
	KUNIT_EXPECT_TRUE(test, p9412_too_much(600000, 0, false));
	/* The transfer ended, which is also what a lifted device looks like */
	KUNIT_EXPECT_FALSE(test, p9412_too_much(500000, 5000, true));
	KUNIT_EXPECT_TRUE(test, p9412_too_much(600000, 9999, true));
	KUNIT_EXPECT_FALSE(test, p9412_too_much(600000, 10000, true));
}

static void p9412_test_pad_failed(struct kunit *test)
{
	struct p9412_pad pad = {};
	int i;

	/* One step less if it was too much */
	KUNIT_EXPECT_TRUE(test, p9412_pad_failed(&pad, 1000000, true));
	KUNIT_EXPECT_EQ(test, pad.ceiling_ua, 900000);

	/* Else only the last one of a row, also if the current was on its way up */
	for (i = 1; i < P9412_MAX_FAILS; i++) {
		KUNIT_EXPECT_TRUE(test, p9412_pad_failed(&pad, 900000, false));
		KUNIT_EXPECT_EQ(test, pad.ceiling_ua, 900000);
	}
	KUNIT_EXPECT_TRUE(test, p9412_pad_failed(&pad, 225000, false));
	KUNIT_EXPECT_EQ(test, pad.ceiling_ua, 400000);
	KUNIT_EXPECT_EQ(test, pad.fails, 0);

	/* There is nothing below the first step, so wait after some tries in a row */
	for (i = 1; i < P9412_MAX_FAILS; i++)
		KUNIT_EXPECT_TRUE(test, p9412_pad_failed(&pad, P9412_START_UA, false));
	KUNIT_EXPECT_TRUE(test, p9412_pad_failed(&pad, 225000, false));
	for (i = 1; i < P9412_MAX_FAILS; i++)
		KUNIT_EXPECT_TRUE(test, p9412_pad_failed(&pad, P9412_START_UA, false));
	KUNIT_EXPECT_FALSE(test, p9412_pad_failed(&pad, P9412_START_UA, false));
	KUNIT_EXPECT_EQ(test, pad.ceiling_ua, 400000);
}

static void p9412_test_pad_ended(struct kunit *test)
{
	struct p9412_pad pad = { .ceiling_ua = 700000 };
	int i;

	/* Lifted again and again, but the pad was good for a long time before */
	for (i = 0; i < 10 * P9412_MAX_FAILS; i++) {
		KUNIT_EXPECT_TRUE(test, p9412_pad_ended(&pad, 700000, P9412_GOOD_MS));
		KUNIT_EXPECT_TRUE(test, p9412_pad_ended(&pad, P9412_START_UA, P9412_GOOD_MS));
	}
	KUNIT_EXPECT_EQ(test, pad.ceiling_ua, 700000);

	/* That also ends a row of failures */
	for (i = 1; i < P9412_MAX_FAILS; i++) {
		p9412_pad_ended(&pad, 700000, P9412_GOOD_MS - 1);
		p9412_pad_ended(&pad, P9412_START_UA, P9412_GOOD_MS - 1);
	}
	KUNIT_EXPECT_EQ(test, pad.fails, P9412_MAX_FAILS - 1);
	KUNIT_EXPECT_TRUE(test, p9412_pad_ended(&pad, 700000, P9412_GOOD_MS));
	KUNIT_EXPECT_EQ(test, pad.fails, 0);
	KUNIT_EXPECT_EQ(test, pad.start_fails, 0);
	KUNIT_EXPECT_EQ(test, pad.ceiling_ua, 700000);
}

/* The output at 500 mA and each step above it, measured on one pad with 10 V */
static void p9412_test_measured(struct kunit *test)
{
	static const unsigned int good_mv[] = { 9197, 9151, 9038, 8854, 8618, 8346 };
	int ua = P9412_SAFE_UA, ceiling = 1000000;
	unsigned int i, mv;

	for (i = 0; i < 20; i++) {
		mv = good_mv[(ua - P9412_SAFE_UA) / P9412_STEP_UA];
		if (ua > P9412_SAFE_UA && p9412_vout_below(mv, 10000, P9412_LOW_VOUT))
			ceiling = p9412_trip_current(ua);
		ua = p9412_ramp_current(ua, p9412_pad_current(ua, ceiling, mv, 10000, true));
	}
	KUNIT_EXPECT_EQ(test, ua, 700000);

	/* What 1000 mA made of it after a second */
	KUNIT_EXPECT_TRUE(test, p9412_vout_below(6675, 10000, P9412_COLLAPSED_VOUT));
	KUNIT_EXPECT_FALSE(test, p9412_vout_below(8346, 10000, P9412_COLLAPSED_VOUT));

	/*
	 * Another placement gave 9977 mV with 500 mA, until the output fell to 4721 mV
	 * after 7 s. It came back with 125 mA.
	 */
	KUNIT_EXPECT_FALSE(test, p9412_vout_below(9977, 10000, P9412_LOW_VOUT));
	KUNIT_EXPECT_TRUE(test, p9412_vout_below(4721, 10000, P9412_RAMP_VOUT));
	KUNIT_EXPECT_FALSE(test, p9412_vout_below(9623, 10000, P9412_RAMP_VOUT));
	KUNIT_EXPECT_TRUE(test, p9412_too_much(500000, 7000, false));
}

/* A pad, and what happens to the device on it */
struct p9412_test_pad {
	int early_ua;		/* the most in the first seconds */
	int early_s;
	int most_ua;		/* and after that */
	int slow_ms;		/* how long it gives too much before it fails */
	bool ends;		/* it ends the transfer, or else the output falls */
	int lifts;		/* so often the device is lifted */
	int lift_ms;		/* after so long on the pad */
};

/* One hour with the steps of the driver. Returns how often the pad failed. */
static int p9412_test_hour(const struct p9412_test_pad *pad, int *last_ua, int *pauses)
{
	int now_ms, start_ms = 0, over_ms = 0, stepped_ms = 0, step_ms = 0;
	int lifts = pad->lifts, ua = 0, fails = 0, held_ms, max_ua, next_ua;
	struct p9412_pad known = {};
	bool failed, lifted, go_on;

	*pauses = 0;
	for (now_ms = 0; now_ms < 3600 * 1000; now_ms += P9412_STEP_MS) {
		if (now_ms < start_ms)
			continue;

		max_ua = now_ms - start_ms < pad->early_s * 1000 ? pad->early_ua : pad->most_ua;
		over_ms = ua > max_ua ? over_ms + P9412_STEP_MS : 0;
		failed = over_ms > pad->slow_ms;
		lifted = lifts && now_ms - start_ms >= pad->lift_ms;

		if (failed || lifted) {
			fails += failed;
			lifts -= lifted;
			over_ms = 0;
			start_ms = now_ms;
			held_ms = now_ms - stepped_ms;
			if (lifted || pad->ends)
				go_on = p9412_pad_ended(&known, ua, held_ms);
			else
				go_on = p9412_pad_failed(&known, ua,
							 p9412_too_much(ua, held_ms, false));
			if (!go_on) {
				(*pauses)++;
				start_ms += P9412_FAULT_MS;
			}
			ua = 0;
			step_ms = 0;
			continue;
		}

		if (now_ms < step_ms)
			continue;

		max_ua = p9412_pad_current(ua, known.ceiling_ua ?: 1000000, 10000, 10000,
					   now_ms - start_ms >= P9412_SETTLE_S * 1000);
		next_ua = p9412_ramp_current(ua, max_ua);
		if (next_ua > ua)
			stepped_ms = now_ms;
		ua = next_ua;
		step_ms = now_ms + (ua > P9412_SAFE_UA ? P9412_POLL_MS : P9412_STEP_MS);
	}

	*last_ua = ua;
	return fails;
}

static void p9412_test_follow_pad(struct kunit *test)
{
	static const struct {
		struct p9412_test_pad pad;
		int fails;
		int last_ua;
	} cases[] = {
		/* As measured: 1000 mA only after 20 s */
		{ { 700000, 20, 1000000, 0, false }, 0, 1000000 },
		{ { 700000, 20, 1000000, 0, true }, 0, 1000000 },
		/* One that can never give that much */
		{ { 750000, 0, 750000, 0, false }, 1, 700000 },
		{ { 750000, 0, 750000, 0, true }, 1, 700000 },
		/* Not even the safe current, or only for some time */
		{ { 450000, 0, 450000, 0, false }, 4, 400000 },
		{ { 450000, 0, 450000, 0, true }, 4, 400000 },
		{ { 450000, 0, 450000, 7000, false }, 1, 400000 },
		{ { 450000, 0, 450000, 7000, true }, 4, 400000 },
		{ { 200000, 0, 200000, 0, true }, 12, 200000 },
		/* Lifted again and again, later and at once */
		{ { 1000000, 0, 1000000, 0, true, 3, 60000 }, 0, 1000000 },
		{ { 1000000, 0, 1000000, 0, true, 3, 6000 }, 0, 1000000 },
		{ { 1000000, 0, 1000000, 0, true, 1, 3000 }, 0, 1000000 },
		{ { 1000000, 0, 1000000, 0, true, 2, 1500 }, 0, 1000000 },
		{ { 1000000, 0, 1000000, 0, true, 3, 1000 }, 0, 1000000 },
		/* More often than P9412_MAX_FAILS, but it was good in between */
		{ { 1000000, 0, 1000000, 0, true, 10, 300000 }, 0, 1000000 },
		{ { 130000, 0, 130000, 0, true, 10, 300000 }, 16, P9412_START_UA },
	};
	int i, last_ua, pauses;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		KUNIT_EXPECT_EQ(test, p9412_test_hour(&cases[i].pad, &last_ua, &pauses),
				cases[i].fails);
		KUNIT_EXPECT_EQ(test, last_ua, cases[i].last_ua);
		KUNIT_EXPECT_EQ(test, pauses, 0);
	}
}

/* A pad that cannot do anything gets some tries, and then one each minute */
static void p9412_test_useless_pad(struct kunit *test)
{
	/* At once, and only after some seconds */
	static const struct p9412_test_pad pads[] = {
		{ 100000, 0, 100000, 0, true },
		{ 100000, 0, 100000, 3000, true },
	};
	int i, fails, last_ua, pauses;

	for (i = 0; i < ARRAY_SIZE(pads); i++) {
		fails = p9412_test_hour(&pads[i], &last_ua, &pauses);
		KUNIT_EXPECT_GE(test, pauses, 50);
		KUNIT_EXPECT_LE(test, pauses, 60);
		KUNIT_EXPECT_LE(test, fails, pauses + 5 * P9412_MAX_FAILS);
	}
}

static struct kunit_case p9412_test_cases[] = {
	KUNIT_CASE(p9412_test_bpp),
	KUNIT_CASE(p9412_test_epp),
	KUNIT_CASE(p9412_test_careful),
	KUNIT_CASE(p9412_test_ramp),
	KUNIT_CASE(p9412_test_warm),
	KUNIT_CASE(p9412_test_over_current),
	KUNIT_CASE(p9412_test_pad_current),
	KUNIT_CASE(p9412_test_too_much),
	KUNIT_CASE(p9412_test_pad_failed),
	KUNIT_CASE(p9412_test_pad_ended),
	KUNIT_CASE(p9412_test_measured),
	KUNIT_CASE(p9412_test_follow_pad),
	KUNIT_CASE(p9412_test_useless_pad),
	{ }
};

static struct kunit_suite p9412_test_suite = {
	.name = "p9412_charger",
	.test_cases = p9412_test_cases,
};

kunit_test_suite(p9412_test_suite);
