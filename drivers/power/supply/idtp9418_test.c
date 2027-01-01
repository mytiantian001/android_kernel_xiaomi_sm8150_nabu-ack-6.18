// SPDX-License-Identifier: GPL-2.0
#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/module.h>

#include "idtp9418.h"

static struct idtp9418_charge idtp9418_test_tx(void)
{
	struct idtp9418_charge c = { .limit = LIMIT_SOC, .control_soc = 0xff };

	idtp9418_end_session(&c);
	idtp9418_begin_attempt(&c, 123);
	c.tx = IDTP9418_TX_ON;
	c.configured = true;
	c.got_addr = true;
	return c;
}

static void idtp9418_test_session(struct kunit *test)
{
	struct idtp9418_charge c = idtp9418_test_tx();

	idtp9418_sample_soc(&c, 43, true);
	KUNIT_EXPECT_FALSE(test, idtp9418_begin_attempt(&c, 234));
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 43);

	/* Timeout while a sample is in flight, then retry the same dock. */
	idtp9418_tx_off(&c);
	idtp9418_sample_soc(&c, 85, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	KUNIT_ASSERT_TRUE(test, idtp9418_begin_attempt(&c, 345));
	KUNIT_EXPECT_EQ(test, c.session, 123ULL);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);

	idtp9418_end_session(&c);
	KUNIT_EXPECT_EQ(test, c.session, 0ULL);
	KUNIT_ASSERT_TRUE(test, idtp9418_begin_attempt(&c, 456));
	KUNIT_EXPECT_EQ(test, c.session, 456ULL);
	c.tx = IDTP9418_TX_ON;
	idtp9418_sample_soc(&c, 44, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	c.configured = true;
	idtp9418_sample_soc(&c, 44, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	c.got_addr = true;
	KUNIT_EXPECT_FALSE(test, idtp9418_pen_charging(&c));
	idtp9418_sample_soc(&c, 0, true);
	KUNIT_EXPECT_TRUE(test, idtp9418_pen_charging(&c));
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 0);

	idtp9418_forget_receiver(&c);
	idtp9418_sample_soc(&c, 85, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
}

static void idtp9418_test_invalid_soc(struct kunit *test)
{
	struct idtp9418_charge c = idtp9418_test_tx();

	idtp9418_sample_soc(&c, -EIO, true);
	KUNIT_EXPECT_EQ(test, c.tx, IDTP9418_TX_OFF);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);

	c = idtp9418_test_tx();
	idtp9418_sample_soc(&c, 43, true);
	idtp9418_sample_soc(&c, -EIO, true);
	KUNIT_EXPECT_EQ(test, c.tx, IDTP9418_TX_ON);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	idtp9418_sample_soc(&c, 44, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 44);
	idtp9418_sample_soc(&c, 101, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	idtp9418_sample_soc(&c, 0xff, true);
	KUNIT_EXPECT_EQ(test, c.tx, IDTP9418_TX_OFF);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
}

static void idtp9418_test_limit(struct kunit *test)
{
	struct idtp9418_charge c = idtp9418_test_tx();

	idtp9418_sample_soc(&c, 84, true);
	KUNIT_EXPECT_TRUE(test, idtp9418_pen_charging(&c));
	idtp9418_sample_soc(&c, 85, true);
	KUNIT_EXPECT_FALSE(test, idtp9418_pen_charging(&c));
	KUNIT_EXPECT_FALSE(test, idtp9418_begin_attempt(&c, 234));
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 85);
	idtp9418_end_session(&c);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);

	c = idtp9418_test_tx();
	idtp9418_sample_soc(&c, 88, true);
	KUNIT_EXPECT_EQ(test, c.soc, 88);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 85);

	c = idtp9418_test_tx();
	c.limit = 70;
	idtp9418_sample_soc(&c, 88, true);
	KUNIT_EXPECT_EQ(test, c.tx, IDTP9418_TX_OFF);
	c.limit = LIMIT_SOC;
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);

	c = idtp9418_test_tx();
	c.limit = 90;
	idtp9418_sample_soc(&c, 85, true);
	KUNIT_EXPECT_EQ(test, c.tx, IDTP9418_TX_ON);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	idtp9418_sample_soc(&c, 90, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 85);
}

static void idtp9418_test_unsettled(struct kunit *test)
{
	struct idtp9418_charge c = idtp9418_test_tx();

	/* The control fallback across a failed first read is never a report. */
	idtp9418_sample_soc(&c, 40, true);
	idtp9418_end_session(&c);
	KUNIT_ASSERT_TRUE(test, idtp9418_begin_attempt(&c, 999));
	c.tx = IDTP9418_TX_ON;
	c.configured = true;
	c.got_addr = true;
	idtp9418_sample_soc(&c, -EIO, true);
	KUNIT_EXPECT_EQ(test, c.tx, IDTP9418_TX_ON);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	idtp9418_sample_soc(&c, 41, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 41);

	/* Unresolved receiver IRQ: suppress UI, never defer the cutoff. */
	idtp9418_sample_soc(&c, 84, false);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	idtp9418_sample_soc(&c, 85, false);
	KUNIT_EXPECT_EQ(test, c.tx, IDTP9418_TX_OFF);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);

	c = idtp9418_test_tx();
	idtp9418_sample_soc(&c, 85, true);
	idtp9418_forget_receiver(&c);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	KUNIT_EXPECT_FALSE(test, idtp9418_begin_attempt(&c, 999));
}

static void idtp9418_test_control_matrix(struct kunit *test)
{
	int limit, raw;

	for (limit = 0; limit <= 95; limit++) {
		for (raw = 0; raw <= 100; raw++) {
			struct idtp9418_charge c = idtp9418_test_tx();
			int report = -1;

			c.limit = limit;
			idtp9418_sample_soc(&c, raw, true);
			KUNIT_ASSERT_EQ(test, c.tx == IDTP9418_TX_ON, raw < limit);
			KUNIT_ASSERT_EQ(test, idtp9418_charging(&c), raw < limit);
			if (raw < limit && raw < LIMIT_SOC)
				report = raw;
			if (raw >= limit && limit >= LIMIT_SOC)
				report = LIMIT_SOC;
			KUNIT_ASSERT_EQ(test, idtp9418_pen_percent(&c), report);
		}
	}
}

static void idtp9418_test_deadlines(struct kunit *test)
{
	struct idtp9418_charge c = { .limit = LIMIT_SOC };
	ktime_t now = ms_to_ktime(5000);
	ktime_t first, end;

	KUNIT_ASSERT_TRUE(test, idtp9418_begin_attempt(&c, now));
	first = ktime_add_ms(now, IDTP9418_SUPERVISION_MS);
	end = ktime_add_ms(now, IDTP9418_MAX_DOCK_MS);
	KUNIT_EXPECT_EQ(test, idtp9418_deadline(&c), first);
	c.tx = IDTP9418_TX_ON;
	c.handshake = ktime_add_ms(now, REVERSE_DPING_CHECK_DELAY_MS);
	idtp9418_handshake(&c, INT_GET_CFG, now);
	KUNIT_EXPECT_EQ(test, idtp9418_deadline(&c), ktime_add_ms(now, 1000));
	idtp9418_handshake(&c, INT_START_DPING, ktime_add_ms(now, 500));
	KUNIT_EXPECT_EQ(test, idtp9418_deadline(&c), ktime_add_ms(now, 1500));
	KUNIT_EXPECT_FALSE(test, c.configured);

	/* Missing address or a stream of restarts must not defeat supervision. */
	idtp9418_handshake(&c, INT_GET_CFG, ktime_add_ms(now, 600));
	KUNIT_EXPECT_EQ(test, idtp9418_deadline(&c), first);
	KUNIT_EXPECT_FALSE(test, idtp9418_can_resume(&c, now));
	idtp9418_handshake(&c, INT_START_DPING, ktime_sub_ms(first, 1));
	KUNIT_EXPECT_EQ(test, idtp9418_deadline(&c), first);

	/* The original dock budget survives suspend and subsequent attempts. */
	idtp9418_tx_off(&c);
	KUNIT_ASSERT_TRUE(test, idtp9418_begin_attempt(&c, ktime_sub_ms(end, 100)));
	KUNIT_EXPECT_EQ(test, idtp9418_deadline(&c), end);
	idtp9418_tx_off(&c);
	KUNIT_EXPECT_FALSE(test, idtp9418_begin_attempt(&c, end));
	idtp9418_end_session(&c);
	KUNIT_EXPECT_TRUE(test, idtp9418_begin_attempt(&c, end));
}

static void idtp9418_test_suspend(struct kunit *test)
{
	struct idtp9418_charge c = idtp9418_test_tx();
	ktime_t now = ms_to_ktime(2000);

	KUNIT_EXPECT_FALSE(test, idtp9418_can_resume(&c, now));
	idtp9418_sample_soc(&c, 84, true);
	KUNIT_EXPECT_TRUE(test, idtp9418_can_resume(&c, now));
	KUNIT_EXPECT_FALSE(test, idtp9418_can_resume(&c, c.supervision));
	idtp9418_tx_off(&c);
	KUNIT_EXPECT_FALSE(test, idtp9418_tx_active(&c));
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	KUNIT_ASSERT_TRUE(test, idtp9418_begin_attempt(&c, now));
	KUNIT_EXPECT_EQ(test, c.session, 123ULL);
	KUNIT_EXPECT_FALSE(test, idtp9418_can_resume(&c, now));
	c.tx = IDTP9418_TX_ON;
	idtp9418_handshake(&c, INT_START_DPING | INT_GET_CFG | INT_GET_BLE_ADDR, now);
	KUNIT_EXPECT_FALSE(test, idtp9418_pen_charging(&c));
	idtp9418_sample_soc(&c, 84, true);
	KUNIT_EXPECT_TRUE(test, idtp9418_pen_charging(&c));
	idtp9418_handshake(&c, INT_INIT_TX, now);
	KUNIT_EXPECT_FALSE(test, idtp9418_can_resume(&c, now));
	KUNIT_EXPECT_FALSE(test, idtp9418_pen_charging(&c));
	idtp9418_handshake(&c, INT_GET_BLE_ADDR | INT_GET_CFG, now);
	KUNIT_EXPECT_EQ(test, c.handshake, ktime_add_ms(now, REVERSE_DPING_CHECK_DELAY_MS));
	idtp9418_sample_soc(&c, 40, true);
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), -1);
	idtp9418_handshake(&c, INT_START_DPING | INT_GET_CFG | INT_GET_BLE_ADDR, now);
	idtp9418_sample_soc(&c, -EIO, true);
	KUNIT_EXPECT_FALSE(test, idtp9418_can_resume(&c, now));
	idtp9418_sample_soc(&c, 85, true);
	KUNIT_EXPECT_FALSE(test, idtp9418_can_resume(&c, now));
	KUNIT_EXPECT_FALSE(test, idtp9418_tx_active(&c));
	KUNIT_EXPECT_EQ(test, idtp9418_pen_percent(&c), 85);
}

static struct kunit_case idtp9418_cases[] = {
	KUNIT_CASE(idtp9418_test_session),
	KUNIT_CASE(idtp9418_test_invalid_soc),
	KUNIT_CASE(idtp9418_test_limit),
	KUNIT_CASE(idtp9418_test_unsettled),
	KUNIT_CASE(idtp9418_test_control_matrix),
	KUNIT_CASE(idtp9418_test_deadlines),
	KUNIT_CASE(idtp9418_test_suspend),
	{}
};

static struct kunit_suite idtp9418_suite = {
	.name = "idtp9418-pen",
	.test_cases = idtp9418_cases,
};
kunit_test_suite(idtp9418_suite);

MODULE_DESCRIPTION("IDTP9418 pen reporting tests");
MODULE_LICENSE("GPL");
