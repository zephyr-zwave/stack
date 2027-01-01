/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Door sensor: a Reporting Sleeping End Node (5046 clause 8.4.7) with Wake Up (clause
 *	  3.2.50) and Notification (clause 2.2.76).
 */

#include "harness.h"

/** The Security Class of the sensor. */
#define AUTH     ZWAVE_SEC_S2_AUTH
/** Longer than a node stays awake after communicating. */
#define ASLEEP   K_MSEC(2500)
/** Wake Up destination and interval of the tests: every minute, to the controller. */
#define SET_60_S 0x84, 0x04, 0x00, 0x00, 60, CTL

static const struct zwave_app_info info = {
	.generic = 0x07,
	.specific = 0x01,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_SLEEPING_REPORTING,
	.hw_version = 1,
};

static const struct zwave_app_cb cb;

/** Whether the radio of the node is off. */
static bool asleep(void)
{
	return zwave_app_nwk()->mac.asleep;
}

/** Start the node as if S2 bootstrapping had granted S2 Authenticated, asleep. */
static void grant(void)
{
	int err;
	struct zwave_s2_stored *s = zwave_s2_stored();

	s->granted = BIT(AUTH - 1);
	memcpy(s->keys[AUTH - 1], net_key, S2_KEY_LEN);
	err = s2_network_key_expand(net_key, &cs.keys[AUTH]);
	TEST_ASSERT(err == 0, "s2_network_key_expand failed (err %d)", err);
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
}

/** Wake the node by hand, and take its Wake Up Notification. */
static void press(void)
{
	ctl.log_len = 0;
	zwave_app_wake_up();
	k_sleep(K_SECONDS(1));
	k_sleep(SETTLE);
	CS_EXPECT(AUTH, 0x84, 0x07);
}

/** Expect a report of the door, and confirm it for the node not to repeat it. */
static void expect_door(uint8_t event)
{
	const uint8_t report[] = {0x71, 0x05, 0x00, 0x00, 0x00, 0xFF, 0x06, event, 0x00};
	const uint8_t session = cs_supervised(AUTH, report, sizeof(report));

	CS_SEND(AUTH, 0x6C, 0x02, session, 0xFF, 0x00);
}

/**
 * Grant, and set the controller as Lifeline and Wake Up destination, all while the node is awake
 * after its start.
 */
static void set_up(void)
{
	grant();
	CS_SEND(AUTH, 0x85, 0x01, 0x01, CTL);
	CS_SEND(AUTH, SET_60_S);
	k_sleep(ASLEEP);
	TEST_ASSERT(asleep(), "awake without a Wake Up period");
	ctl.log_len = 0;
}

static void before(void)
{
	memset(&cs, 0, sizeof(cs));
	harness_start(&info, &cb);
}

/** 5046 8.4.7.1: not listening, and no FL node. */
static void test_nif(void)
{
	TEST_START("nif");
	before();

	const struct logged *l;

	CTL_SEND(0x01, 0x02);
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	TEST_ASSERT(l != NULL, "no Node Information Frame");
	TEST_ASSERT((l->data[2] & 0x80) == 0, "listening: %02x", l->data[2]);
	TEST_ASSERT((l->data[3] & 0x60) == 0, "frequently listening: %02x", l->data[3]);
	TEST_ASSERT(l->data[5] == 0x07, "l->data[5] is %lld, not 0x07", (long long)(l->data[5]));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("nif");
}

/** 5046 3.2.48: it sleeps, and only after a Wake Up Notification it listens for a while. */
static void test_wake_up_period(void)
{
	TEST_START("wake_up_period");
	before();

	const uint8_t get[] = {0x01, 0x00};
	const struct zwave_mac_tx tx = {
		.dst = DUT,
		.seq = 1,
		.ack_req = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = get,
		.payload_len = sizeof(get),
	};

	set_up();
	TEST_ASSERT(zwave_mac_send(&ctl.mac, &tx) == -ETIMEDOUT, "heard while asleep");

	press();
	/* Each command starts the 10 s anew (5046 8.2.8.2). */
	k_sleep(K_SECONDS(9));
	CS_SEND(AUTH, 0x84, 0x05);
	CS_EXPECT(AUTH, 0x84, 0x06, 0x00, 0x00, 60, CTL);
	k_sleep(K_SECONDS(9));
	TEST_ASSERT(!asleep(), "asleep within 10 s of a command");
	k_sleep(K_SECONDS(2));
	TEST_ASSERT(asleep(), "awake 10 s after the last command");

	/* No More Information ends it at once. */
	press();
	CS_SEND(AUTH, 0x84, 0x08);
	TEST_ASSERT(asleep(), "awake after No More Information");

	/* So do a NOP, a Request Node Information and what the sensor sends. */
	press();
	/* No interval: the periodic wake-up would get in the way. */
	CS_SEND(AUTH, 0x84, 0x04, 0x00, 0x00, 0x00, CTL);
	k_sleep(K_SECONDS(9));
	CTL_SEND(0x00);
	k_sleep(K_SECONDS(9));
	TEST_ASSERT(!asleep(), "asleep within 10 s of a NOP");
	CTL_SEND(0x01, 0x02);
	k_sleep(K_SECONDS(9));
	TEST_ASSERT(!asleep(), "asleep within 10 s of a Request Node Information");
	/* Nothing S2 is read after this: the report and its repeats are left unread. */
	zwave_app_battery_update(50);
	k_sleep(K_SECONDS(9));
	TEST_ASSERT(!asleep(), "asleep within 10 s of a report");
	k_sleep(K_SECONDS(30));
	TEST_ASSERT(asleep(), "awake long after the last frame");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("wake_up_period");
}

/** 5046 3.2.49: the interval wakes it, and is one of those it supports. */
static void test_interval(void)
{
	TEST_START("interval");
	before();

	set_up();
	k_sleep(K_SECONDS(60));
	CS_EXPECT(AUTH, 0x84, 0x07);

	CS_SEND(AUTH, 0x84, 0x09);
	CS_EXPECT(AUTH, 0x84, 0x0A, 0x00, 0x00, 60, 0x01, 0x51, 0x80, 0x00, 0x0E, 0x10, 0x00, 0x00,
		  60, 0x00);
	/* Rounded down to a step, brought into the range; 0 turns the timer off. */
	CS_SEND(AUTH, 0x84, 0x04, 0x00, 0x00, 150, CTL);
	CS_SEND(AUTH, 0x84, 0x05);
	CS_EXPECT(AUTH, 0x84, 0x06, 0x00, 0x00, 120, CTL);
	CS_SEND(AUTH, 0x84, 0x04, 0x00, 0x00, 10, CTL);
	CS_SEND(AUTH, 0x84, 0x05);
	CS_EXPECT(AUTH, 0x84, 0x06, 0x00, 0x00, 60, CTL);
	CS_SEND(AUTH, 0x84, 0x04, 0xFF, 0xFF, 0xFF, CTL);
	CS_SEND(AUTH, 0x84, 0x05);
	CS_EXPECT(AUTH, 0x84, 0x06, 0x01, 0x51, 0x80, CTL);
	CS_SEND(AUTH, 0x84, 0x04, 0x00, 0x00, 0x00, CTL);
	CS_SEND(AUTH, 0x84, 0x08);
	ctl.log_len = 0;
	/* Longer than the shortest interval, which 0 must not be taken for. */
	k_sleep(K_SECONDS(70));
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2) == NULL, "woke without a timer");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("interval");
}

/** The interval and destination survive a restart. */
static void test_stored(void)
{
	int err;
	TEST_START("stored");
	before();

	set_up();
	/* The key, which a bootstrapping would have stored. */
	zwave_store_s2();

	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_app_init(radio_b, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_app_init failed (err %d)", err);
	err = settings_load();
	TEST_ASSERT(err == 0, "settings_load failed (err %d)", err);
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
	ctl.log_len = 0;
	k_sleep(K_SECONDS(61));
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F}, 1) != NULL, "no Wake Up after a restart");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("stored");
}

/** 5046 2.2.76: the door's events, sent while asleep, and what the node supports. */
static void test_notification(void)
{
	TEST_START("notification");
	before();

	uint8_t session;

	set_up();

	zwave_app_door_update(true);
	k_sleep(SETTLE);
	expect_door(0x16);
	k_sleep(K_SECONDS(5));
	ctl.log_len = 0;
	zwave_app_door_update(false);
	k_sleep(SETTLE);
	expect_door(0x17);

	/* A Wake Up Notification waits until the door report is confirmed. */
	k_sleep(K_SECONDS(5));
	ctl.log_len = 0;
	zwave_app_door_update(true);
	zwave_app_wake_up();
	k_sleep(SETTLE);
	(void)CS_EXPECT_SUPERVISED(AUTH, 0x71, 0x05, 0x00, 0x00, 0x00, 0xFF, 0x06, 0x16, 0x00);
	ctl.log_len = 0;
	k_msleep(1300);
	/* The repetition, not the notification. */
	session = CS_EXPECT_SUPERVISED(AUTH, 0x71, 0x05, 0x00, 0x00, 0x00, 0xFF, 0x06, 0x16, 0x00);
	ctl.log_len = 0;
	CS_SEND(AUTH, 0x6C, 0x02, session, 0xFF, 0x00);
	k_msleep(500);
	CS_EXPECT(AUTH, 0x84, 0x07);
	ctl.log_len = 0;
	zwave_app_door_update(false);
	k_sleep(SETTLE);
	expect_door(0x17);

	k_sleep(K_SECONDS(5));
	press();
	CS_SEND(AUTH, 0x71, 0x07);
	CS_EXPECT(AUTH, 0x71, 0x08, 0x01, 0x40);
	CS_SEND(AUTH, 0x71, 0x01, 0x06);
	CS_EXPECT(AUTH, 0x71, 0x02, 0x06, 0x03, 0x00, 0x00, 0xC0);
	CS_SEND(AUTH, 0x71, 0x01, 0x07);
	CS_EXPECT(AUTH, 0x71, 0x02, 0x07, 0x00);
	CS_SEND(AUTH, 0x71, 0x04, 0x00, 0x06, 0x00);
	CS_EXPECT(AUTH, 0x71, 0x05, 0x00, 0x00, 0x00, 0xFF, 0x06, 0x17, 0x00);
	CS_SEND(AUTH, 0x71, 0x04, 0x00, 0x06, 0x02);
	CS_EXPECT(AUTH, 0x71, 0x05, 0x00, 0x00, 0x00, 0xFF, 0x06, 0xFE, 0x00);

	/* Turned off, nothing is sent unasked. */
	CS_SEND(AUTH, 0x71, 0x06, 0x06, 0x00);
	CS_SEND(AUTH, 0x71, 0x04, 0x00, 0xFF, 0x00);
	CS_EXPECT(AUTH, 0x71, 0x05, 0x00, 0x00, 0x00, 0x00, 0x06, 0x17, 0x00);
	ctl.log_len = 0;
	zwave_app_door_update(true);
	k_sleep(SETTLE);
	TEST_ASSERT(ctl.log_len == 0, "reported though turned off");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("notification");
}

/** Out of a network it sleeps, also between SmartStart requests. */
static void test_smart_start_sleeps(void)
{
	int err;
	TEST_START("smart_start_sleeps");
	before();

	err = zwave_app_start(0, 0);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
	k_sleep(ASLEEP);
	TEST_ASSERT(asleep(), "awake in no network");

	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	/* A Prime, and 4 s later an Inclusion Request, each with time to answer. */
	k_sleep(K_SECONDS(8));
	k_sleep(ASLEEP);
	TEST_ASSERT(asleep(), "awake between SmartStart requests");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("smart_start_sleeps");
}

static const struct bst_test_instance sensor_tests[] = {
	{.test_id = "nif", .test_main_f = test_nif},
	{.test_id = "wake_up_period", .test_main_f = test_wake_up_period},
	{.test_id = "interval", .test_main_f = test_interval},
	{.test_id = "stored", .test_main_f = test_stored},
	{.test_id = "notification", .test_main_f = test_notification},
	{.test_id = "smart_start_sleeps", .test_main_f = test_smart_start_sleeps},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_sensor_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, sensor_tests);
}
