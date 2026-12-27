/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Application layer tests after 5046: the command classes of a Z-Wave Plus v2 Binary
 *	  Switch.
 */

#include <string.h>
#include <bootutil/image.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>
#include "zwave_test.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/zwave/app.h>

#include "harness.h"
#include "zwave_radio_remote.h"

/** Generic Device Class: Binary Switch (5046 clause 7.3.5.9.1). */
#define GENERIC_SWITCH 0x10
/** HomeID hash of @ref HOME_ID: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (G.9959 8.1.3.10). */
#define HOME_ID_HASH   0x2F
/** Long continuous beam, in ms (G.9959 8.1.3.12). */
#define BEAM_LONG_MS   1100
/** How long an FL node stays awake after communicating, with slack, in ms (5046 8.4.8). */
#define FL_AWAKE_MS    2200
/** How long a node that supports S2 only waits for KEX Get: TB1 (5046 clause 4.2.6.6.4). */
#define S2_TB1         K_SECONDS(30)

static const struct zwave_app_info info = {
	.generic = GENERIC_SWITCH,
	.specific = 0x00,
	.role_type = ZWAVE_PLUS_ROLE_END_NODE_ALWAYS_ON,
	.installer_icon = 0x0701,
	.user_icon = 0x0700,
	.manufacturer_id = 0x1234,
	.product_type_id = 0x0001,
	.product_id = 0x0002,
	.firmware_id = 0x5678,
	.fw_version = 1,
	.fw_sub_version = 2,
	.hw_version = 3,
};

/** Switch state set by the stack, or -1. */
static int switch_cb_state;
/** Times the Identify indicator was turned on. */
static int identify_ons;
/** Whether it is on. */
static bool identify_on;
/** Uptime at which it was turned on last, and how long it was on last, in ms. */
static int64_t identify_since, identify_ms;

static void on_switch(bool on)
{
	switch_cb_state = on;
}

static void on_identify(bool on)
{
	identify_ons += on;
	if (on) {
		identify_since = k_uptime_get();
	} else if (identify_on) {
		identify_ms = k_uptime_get() - identify_since;
	}
	identify_on = on;
}

static const struct zwave_app_cb cb = {.switch_set = on_switch, .identify = on_identify};

static void before(void)
{
	harness_start(&info, &cb);
	switch_cb_state = -1;
	identify_ons = 0;
}

/** The NIF lists Z-Wave Plus Info first, Basic not (5046 clauses 3.2.53.1.1, 2.2.14.1.1). */
static void test_nif(void)
{
	TEST_START("nif");
	before();

	static const uint8_t must[] = {0x55, 0x9F, 0x6C, 0x85, 0x8E, 0x59, 0x72,
				       0x73, 0x86, 0x87, 0x25, 0x5A, 0x7A, 0x80};
	const struct logged *l;

	CTL_SEND(0x01, 0x02); /* Request Node Information Frame */
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->data[5] == GENERIC_SWITCH, "l->data[5] is %lld, not GENERIC_SWITCH",
		    (long long)(l->data[5]));
	TEST_ASSERT(l->data[6] == 0x00, "l->data[6] is %lld, not 0x00", (long long)(l->data[6]));
	TEST_ASSERT(l->data[7] == 0x5E, "Z-Wave Plus Info not first");
	/* The order legacy controllers need (5046 Table 2.4). */
	TEST_ASSERT(l->data[8] == 0x25, "Binary Switch not second");
	TEST_ASSERT(l->data[9] == 0x85, "Association not third");
	TEST_ASSERT(memchr(&l->data[7], 0x20, l->len - 7) == NULL, "Basic advertised");
	for (size_t i = 0; i < sizeof(must); i++) {
		TEST_ASSERT(memchr(&l->data[7], must[i], l->len - 7) != NULL, "%02x missing",
			    must[i]);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("nif");
}

static void test_zwave_plus_info(void)
{
	TEST_START("zwave_plus_info");
	before();

	CTL_SEND(0x5E, 0x01);
	EXPECT(&ctl, 0x5E, 0x02, 0x02, 0x05, 0x00, 0x07, 0x01, 0x07, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("zwave_plus_info");
}

static void test_version(void)
{
	TEST_START("version");
	before();

	CTL_SEND(0x86, 0x11);
	EXPECT(&ctl, 0x86, 0x12, 0x06, 0x00, 0x01, 1, 2, 3, 0);
	CTL_SEND(0x86, 0x13, 0x20);
	EXPECT(&ctl, 0x86, 0x14, 0x20, 2);
	CTL_SEND(0x86, 0x13, 0x86);
	EXPECT(&ctl, 0x86, 0x14, 0x86, 3);
	CTL_SEND(0x86, 0x13, 0x8E);
	EXPECT(&ctl, 0x86, 0x14, 0x8E, 3);
	CTL_SEND(0x86, 0x13, 0x55);
	EXPECT(&ctl, 0x86, 0x14, 0x55, 2);
	CTL_SEND(0x86, 0x13, 0x9F);
	EXPECT(&ctl, 0x86, 0x14, 0x9F, 2);
	CTL_SEND(0x86, 0x13, 0x7A);
	EXPECT(&ctl, 0x86, 0x14, 0x7A, 8);
	CTL_SEND(0x86, 0x13, 0x80);
	EXPECT(&ctl, 0x86, 0x14, 0x80, 3);
	CTL_SEND(0x86, 0x13, 0x31); /* not supported */
	EXPECT(&ctl, 0x86, 0x14, 0x31, 0);
	CTL_SEND(0x86, 0x15);
	EXPECT(&ctl, 0x86, 0x16, 0x03);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("version");
}

static void test_manufacturer_specific(void)
{
	TEST_START("manufacturer_specific");
	before();

	const struct logged *l;

	CTL_SEND(0x72, 0x04);
	EXPECT(&ctl, 0x72, 0x05, 0x12, 0x34, 0x00, 0x01, 0x00, 0x02);
	CTL_SEND(0x72, 0x06, 0x00);
	l = find(&ctl, (const uint8_t[]){0x72, 0x07, 0x01}, 3);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->data[3] >> 5 == 1, "not binary");
	TEST_ASSERT((l->data[3] & 0x1F) > 0, "(l->data[3] & 0x1F) is not above 0");
	TEST_ASSERT(l->len == 4 + (l->data[3] & 0x1F),
		    "l->len is %lld, not 4 + (l->data[3] & 0x1F)", (long long)(l->len));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("manufacturer_specific");
}

static void test_binary_switch_and_basic(void)
{
	TEST_START("binary_switch_and_basic");
	before();

	CTL_SEND(0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	CTL_SEND(0x25, 0x02);
	EXPECT(&ctl, 0x25, 0x03, 0xFF, 0xFF, 0x00);
	CTL_SEND(0x20, 0x01, 0x00); /* Basic Set maps to Binary Switch Set */
	TEST_ASSERT(switch_cb_state == 0, "switch_cb_state is %lld, not 0",
		    (long long)(switch_cb_state));
	CTL_SEND(0x20, 0x02);
	EXPECT(&ctl, 0x20, 0x03, 0x00, 0x00, 0x00);
	CTL_SEND(0x25, 0x01, 0x32, 0x05); /* 1..99 is on; the Duration is accepted */
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	switch_cb_state = -1;
	CTL_SEND(0x25, 0x01, 0x80); /* reserved: ignored */
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	TEST_ASSERT(zwave_app_switch_get(), "zwave_app_switch_get() is false");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("binary_switch_and_basic");
}

/** Lifeline reports after 5046 clause 7.2.6.3.2. */
static void test_lifeline_reports(void)
{
	TEST_START("lifeline_reports");
	before();

	CTL_SEND(0x85, 0x01, 0x01, CTL); /* Association Set: Lifeline to the controller */
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL);

	/* The sole Lifeline destination sent the Set: no report. */
	CTL_SEND(0x25, 0x01, 0xFF);
	EXPECT_NONE(&ctl, 0x25, 0x03);

	/* Another node sent it: the Lifeline gets a report. */
	ctl.log_len = 0;
	send_from(&other, DUT, (const uint8_t[]){0x25, 0x01, 0x00}, 3);
	EXPECT(&ctl, 0x25, 0x03, 0x00, 0x00, 0x00);

	/* Broadcast: no report. */
	ctl.log_len = 0;
	send_from(&other, ZWAVE_NODE_ID_BROADCAST, (const uint8_t[]){0x25, 0x01, 0xFF}, 3);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	EXPECT_NONE(&ctl, 0x25, 0x03);

	/* A Supervision multicast: reported once its singlecast follow-up came, and only once. */
	ctl.log_len = 0;
	send_from(&other, ZWAVE_NODE_ID_BROADCAST,
		  (const uint8_t[]){0x6C, 0x01, 0x05, 0x03, 0x25, 0x01, 0x00}, 7);
	TEST_ASSERT(switch_cb_state == 0, "switch_cb_state is %lld, not 0",
		    (long long)(switch_cb_state));
	EXPECT_NONE(&ctl, 0x25, 0x03);
	send_from(&other, DUT, (const uint8_t[]){0x6C, 0x01, 0x05, 0x03, 0x25, 0x01, 0x00}, 7);
	EXPECT(&other, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	EXPECT(&ctl, 0x25, 0x03, 0x00, 0x00, 0x00);
	ctl.log_len = 0;
	send_from(&other, DUT, (const uint8_t[]){0x6C, 0x01, 0x05, 0x03, 0x25, 0x01, 0x00}, 7);
	EXPECT_NONE(&ctl, 0x25, 0x03);

	/* Not when the sole Lifeline destination sent it. */
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST,
		  (const uint8_t[]){0x6C, 0x01, 0x06, 0x03, 0x25, 0x01, 0xFF}, 7);
	CTL_SEND(0x6C, 0x01, 0x06, 0x03, 0x25, 0x01, 0xFF);
	EXPECT(&ctl, 0x6C, 0x02, 0x06, 0xFF, 0x00);
	EXPECT_NONE(&ctl, 0x25, 0x03);

	/* A local change is always reported. */
	ctl.log_len = 0;
	zwave_app_switch_update(false);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x25, 0x03, 0x00, 0x00, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("lifeline_reports");
}

/** Battery after 5046 clauses 3.2.12 and 3.2.13. */
static void test_battery(void)
{
	TEST_START("battery");
	before();

	zwave_app_battery_update(42);
	CTL_SEND(0x80, 0x02);
	EXPECT(&ctl, 0x80, 0x03, 42, 0x00, 0x00);
	CTL_SEND(0x80, 0x04);
	EXPECT(&ctl, 0x80, 0x05, 0xFF, 0x00);
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, (const uint8_t[]){0x80, 0x02}, 2);
	EXPECT_NONE(&ctl, 0x80, 0x03);

	/* Low before there is a Lifeline: the warning waits for one. */
	zwave_app_battery_update(CONFIG_ZWAVE_APP_BATTERY_LOW);
	k_sleep(SETTLE);
	CTL_SEND(0x85, 0x01, 0x01, CTL);
	EXPECT_NONE(&ctl, 0x80, 0x03);
	zwave_app_battery_update(CONFIG_ZWAVE_APP_BATTERY_LOW);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x80, 0x03, 0xFF, 0x01, 0x00);

	/* The warning comes once, also if the reading moves a little; then levels again. */
	ctl.log_len = 0;
	zwave_app_battery_update(CONFIG_ZWAVE_APP_BATTERY_LOW + 1);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x80, 0x03, CONFIG_ZWAVE_APP_BATTERY_LOW + 1, 0x00, 0x00);
	zwave_app_battery_update(CONFIG_ZWAVE_APP_BATTERY_LOW - 1);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x80, 0x03, CONFIG_ZWAVE_APP_BATTERY_LOW - 1, 0x01, 0x00);
	EXPECT_NONE(&ctl, 0x80, 0x03, 0xFF);
	CTL_SEND(0x80, 0x02);
	EXPECT(&ctl, 0x80, 0x03, CONFIG_ZWAVE_APP_BATTERY_LOW - 1, 0x01, 0x00);

	/* A new battery runs low again. */
	zwave_app_battery_update(100);
	k_sleep(SETTLE);
	ctl.log_len = 0;
	zwave_app_battery_update(0);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x80, 0x03, 0xFF, 0x01, 0x00);
	zwave_app_battery_update(100);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("battery");
}

/** 5046 clause 8.4.8: a Listening Sleeping End Node sleeps, wakes by a beam and answers. */
static void test_listening_sleeping(void)
{
	int err;
	TEST_START("listening_sleeping");
	before();

	const uint8_t set[] = {0x25, 0x01, 0xFF};
	const struct zwave_mac_tx tx = {
		.dst = DUT,
		.seq = 1,
		.ack_req = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = set,
		.payload_len = sizeof(set),
	};
	struct zwave_app_info fl = info;

	fl.role_type = ZWAVE_PLUS_ROLE_END_NODE_LISTENING_SLEEPING;
	fl.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_app_init(radio_b, &fl, &cb);
	TEST_ASSERT(err == 0, "zwave_app_init failed (err %d)", err);
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(zwave_mac_send(&ctl.mac, &tx) != 0, "awake");

	err = zwave_radio_tx_beam(
		radio_c, 0,
		&(struct zwave_radio_beam){.node_id = DUT, .home_id_hash = HOME_ID_HASH},
		BEAM_LONG_MS);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
	err = zwave_mac_send(&ctl.mac, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	CTL_SEND(0x5E, 0x01);
	EXPECT(&ctl, 0x5E, 0x02, 0x02, 0x07, 0x00, 0x07, 0x01, 0x07, 0x00);
	CTL_SEND(0x01, 0x02);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x01, 0x01, 0x1B, 0xDC}, 4) != NULL, "not FL");

	/* A local change wakes it. */
	CTL_SEND(0x85, 0x01, 0x01, CTL);
	k_msleep(FL_AWAKE_MS);
	ctl.log_len = 0;
	zwave_app_switch_update(false);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x25, 0x03, 0x00, 0x00, 0x00);
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("listening_sleeping");
}

static void test_multi_channel_association(void)
{
	TEST_START("multi_channel_association");
	before();

	/* NodeID destination 1, End Point destination 3.1. */
	CTL_SEND(0x8E, 0x01, 0x01, CTL, 0x00, OTHER, 0x01);
	CTL_SEND(0x8E, 0x02, 0x01);
	EXPECT(&ctl, 0x8E, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL, 0x00, OTHER,
	       0x01);
	/* Association Get shows only the NodeID destinations. */
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL);
	CTL_SEND(0x8E, 0x05);
	EXPECT(&ctl, 0x8E, 0x06, 0x01);

	/* The End Point destination gets Multi Channel encapsulated reports. */
	other.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	EXPECT(&other, 0x60, 0x0D, 0x00, 0x01, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* Association Remove leaves End Point destinations alone. */
	CTL_SEND(0x85, 0x04, 0x01);
	CTL_SEND(0x8E, 0x02, 0x01);
	EXPECT(&ctl, 0x8E, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, 0x00, OTHER, 0x01);
	CTL_SEND(0x8E, 0x04, 0x01, 0x00, OTHER, 0x01);
	CTL_SEND(0x8E, 0x02, 0x01);
	EXPECT(&ctl, 0x8E, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00);

	/* Remove with no Grouping Identifier clears every group. */
	CTL_SEND(0x8E, 0x01, 0x01, CTL, OTHER);
	CTL_SEND(0x8E, 0x04);
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("multi_channel_association");
}

/** SUCCESS only if every destination was added (5046 clause 4.2.8.5.1). */
static void test_association_set_status(void)
{
	TEST_START("association_set_status");
	before();

	/* Supervision Get of an Association Set for the Lifeline, one destination too many. */
	uint8_t set[7 + CONFIG_ZWAVE_APP_LIFELINE_NODES + 1] = {0x6C, 0x01, 0x01, sizeof(set) - 4,
								0x85, 0x01, 0x01};

	/* Not a NodeID; the valid one is added. */
	CTL_SEND(0x6C, 0x01, 0x10, 0x05, 0x85, 0x01, 0x01, ZWAVE_NODE_ID_MAX + 1, CTL);
	EXPECT(&ctl, 0x6C, 0x02, 0x10, 0x02, 0x00);
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL);

	for (size_t i = 7; i < sizeof(set); i++) {
		set[i] = CTL + i - 7;
	}
	send_from(&ctl, DUT, set, sizeof(set));
	EXPECT(&ctl, 0x6C, 0x02, 0x01, 0x02, 0x00);
	/* Full, but this one is there already. */
	CTL_SEND(0x6C, 0x01, 0x11, 0x04, 0x85, 0x01, 0x01, CTL);
	EXPECT(&ctl, 0x6C, 0x02, 0x11, 0xFF, 0x00);
	CTL_SEND(0x6C, 0x01, 0x12, 0x06, 0x8E, 0x01, 0x01, 0x00, CTL, 0x00);
	EXPECT(&ctl, 0x6C, 0x02, 0x12, 0x02, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("association_set_status");
}

static void test_association_group_info(void)
{
	TEST_START("association_group_info");
	before();

	const struct logged *l;

	CTL_SEND(0x59, 0x01, 0x01);
	EXPECT(&ctl, 0x59, 0x02, 0x01, 8, 'L', 'i', 'f', 'e', 'l', 'i', 'n', 'e');
	CTL_SEND(0x59, 0x03, 0x40, 0x00); /* List Mode */
	EXPECT(&ctl, 0x59, 0x04, 0x81, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00);
	CTL_SEND(0x59, 0x03, 0x00, 0x07); /* unsupported group: group 1 */
	EXPECT(&ctl, 0x59, 0x04, 0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00);
	CTL_SEND(0x59, 0x05, 0x00, 0x01);
	l = find(&ctl, (const uint8_t[]){0x59, 0x06, 0x01, 8}, 4);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->len == 12, "l->len is %lld, not 12", (long long)(l->len));
	/*
	 * Binary Switch Report, Device Reset Locally Notification, Indicator Report and Battery
	 * Report (5032).
	 */
	for (int i = 4; i < 12; i += 2) {
		uint16_t c = l->data[i] << 8 | l->data[i + 1];

		TEST_ASSERT(c == 0x2503 || c == 0x5A01 || c == 0x8703 || c == 0x8003, "%04x", c);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("association_group_info");
}

static void test_supervision(void)
{
	TEST_START("supervision");
	before();

	CTL_SEND(0x6C, 0x01, 0x05, 0x03, 0x25, 0x01, 0xFF);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* Same Session ID again: ignored. */
	switch_cb_state = -1;
	CTL_SEND(0x6C, 0x01, 0x05, 0x03, 0x25, 0x01, 0x00);
	EXPECT_NONE(&ctl, 0x6C, 0x02);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));

	/* Unsupported command. */
	CTL_SEND(0x6C, 0x01, 0x06, 0x02, 0x31, 0x01);
	EXPECT(&ctl, 0x6C, 0x02, 0x06, 0x00, 0x00);
	/* Rejected value. */
	CTL_SEND(0x6C, 0x01, 0x07, 0x03, 0x25, 0x01, 0x80);
	EXPECT(&ctl, 0x6C, 0x02, 0x07, 0x02, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("supervision");
}

/** An encapsulation that may not be inside Supervision is refused (5046 clause 4.1.3.5). */
static void test_supervision_nested(void)
{
	TEST_START("supervision_nested");
	before();

	CTL_SEND(0x6C, 0x01, 0x05, 0x07, 0x6C, 0x01, 0x06, 0x03, 0x25, 0x01, 0xFF);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0x00, 0x00);
	EXPECT_NONE(&ctl, 0x6C, 0x02, 0x06);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("supervision_nested");
}

/** What is not applied is not confirmed with SUCCESS (5046 clauses 3.2.26.3 and 4.2.8.5.1). */
static void test_indicator_status(void)
{
	TEST_START("indicator_status");
	before();

	/* An unsupported indicator besides Identify: only Identify is set. */
	CTL_SEND(0x6C, 0x01, 0x01, 0x0D, 0x87, 0x01, 0x00, 0x03, 0x30, 0x02, 0xFF, 0x50, 0x03, 0x0A,
		 0x50, 0x04, 0x09);
	EXPECT(&ctl, 0x6C, 0x02, 0x01, 0x02, 0x00);
	TEST_ASSERT(identify_on, "identify_on is false");
	/* Nothing that is supported. */
	CTL_SEND(0x6C, 0x01, 0x02, 0x07, 0x87, 0x01, 0x00, 0x01, 0x30, 0x02, 0xFF);
	EXPECT(&ctl, 0x6C, 0x02, 0x02, 0x02, 0x00);
	CTL_SEND(0x87, 0x01, 0x00);
	TEST_ASSERT(!identify_on, "identify_on is true");
	/* Reserved Indicator 0 value. */
	CTL_SEND(0x6C, 0x01, 0x03, 0x03, 0x87, 0x01, 0x80);
	EXPECT(&ctl, 0x6C, 0x02, 0x03, 0x02, 0x00);
	TEST_ASSERT(!identify_on, "identify_on is true");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("indicator_status");
}

/** The Lifeline hears that Identify ended by itself (5046 clause 7.2.6.3.2). */
static void test_indicator_end(void)
{
	TEST_START("indicator_end");
	before();

	CTL_SEND(0x85, 0x01, 0x01, CTL);
	/* One period of 0.1 s: on for half of it. */
	CTL_SEND(0x87, 0x01, 0x00, 0x02, 0x50, 0x03, 0x01, 0x50, 0x04, 0x01);
	k_sleep(SETTLE);
	TEST_ASSERT(IN_RANGE(identify_ms, 50 - 5, 50 + 5), "on for %lld ms", identify_ms);
	EXPECT(&ctl, 0x87, 0x03, 0x00, 0x03, 0x50, 0x03, 0x00, 0x50, 0x04, 0x00, 0x50, 0x05, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("indicator_end");
}

/** A factory reset turns the indicator off. */
static void test_indicator_reset(void)
{
	int err;
	TEST_START("indicator_reset");
	before();

	CTL_SEND(0x87, 0x01, 0xFF);
	TEST_ASSERT(identify_on, "identify_on is false");
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	TEST_ASSERT(!identify_on, "identify_on is true");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("indicator_reset");
}

static void test_indicator_identify(void)
{
	TEST_START("indicator_identify");
	before();

	CTL_SEND(0x87, 0x04, 0x00);
	EXPECT(&ctl, 0x87, 0x05, 0x50, 0x00, 0x01, 0x38);
	CTL_SEND(0x87, 0x04, 0x30); /* unsupported */
	EXPECT(&ctl, 0x87, 0x05, 0x00, 0x00, 0x00);

	/* Three 0.2 s On/Off periods. */
	CTL_SEND(0x87, 0x01, 0x00, 0x03, 0x50, 0x03, 0x02, 0x50, 0x04, 0x03, 0x50, 0x05, 0x00);
	CTL_SEND(0x87, 0x02, 0x50);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x87, 0x03}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x87, 0x03}, 2) is NULL");
	k_sleep(K_MSEC(800));
	TEST_ASSERT(identify_ons == 3, "identify_ons is %lld, not 3", (long long)(identify_ons));
	CTL_SEND(0x87, 0x02, 0x50);
	EXPECT(&ctl, 0x87, 0x03, 0x00, 0x03, 0x50, 0x03, 0x00, 0x50, 0x04, 0x00, 0x50, 0x05, 0x00);
	CTL_SEND(0x87, 0x02, 0x30);
	EXPECT(&ctl, 0x87, 0x03, 0x00, 0x01, 0x30, 0x00, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("indicator_identify");
}

static void test_powerlevel(void)
{
	TEST_START("powerlevel");
	before();

	int nops = 0;

	CTL_SEND(0x73, 0x01, 0x05, 0x02); /* -5 dB for 2 s */
	CTL_SEND(0x73, 0x02);
	EXPECT(&ctl, 0x73, 0x03, 0x05, 0x02);
	k_sleep(K_MSEC(2000));
	CTL_SEND(0x73, 0x02);
	EXPECT(&ctl, 0x73, 0x03, 0x00, 0x00);

	/* Three test frames to the controller, then the result unasked. */
	CTL_SEND(0x73, 0x04, CTL, 0x09, 0x00, 0x03);
	k_sleep(SETTLE);
	for (size_t i = 0; i < ctl.log_len; i++) {
		nops += ctl.log[i].len == 1 && ctl.log[i].data[0] == 0x00;
	}
	TEST_ASSERT(nops == 3, "nops is %lld, not 3", (long long)(nops));
	EXPECT(&ctl, 0x73, 0x06, CTL, 0x01, 0x00, 0x03);
	CTL_SEND(0x73, 0x05);
	EXPECT(&ctl, 0x73, 0x06, CTL, 0x01, 0x00, 0x03);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("powerlevel");
}

/** Commands sent to the node while it tests the power level. */
#define TEST_GETS 10

/** A long power level test keeps nothing else waiting, here or on air, and a reset ends it. */
static void test_powerlevel_long(void)
{
	int err;
	TEST_START("powerlevel_long");
	before();

	int64_t start;

	CTL_SEND(0x85, 0x01, 0x01, CTL);
	/* No such NodeID. */
	CTL_SEND(0x6C, 0x01, 0x01, 0x06, 0x73, 0x04, ZWAVE_NODE_ID_MAX + 1, 0x00, 0x00, 0x01);
	EXPECT(&ctl, 0x6C, 0x02, 0x01, 0x02, 0x00);

	CTL_SEND(0x73, 0x04, OTHER, 0x00, 0x03, 0xE8);
	ctl.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x25, 0x03, 0xFF, 0xFF, 0x00);
	/* Others reach it all the time. */
	for (int i = 0; i < TEST_GETS; i++) {
		CTL_SEND(0x73, 0x05);
		TEST_ASSERT(find(&ctl, (const uint8_t[]){0x73, 0x06, OTHER, 0x02}, 4) != NULL,
			    "find(&ctl, (const uint8_t[]){0x73, 0x06, OTHER, 0x02}, 4) is NULL");
	}

	start = k_uptime_get();
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	TEST_ASSERT(k_uptime_get() - start < MSEC_PER_SEC, "reset took %lld ms",
		    k_uptime_get() - start);
	other.log_len = 0;
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x5A, 0x01);
	TEST_ASSERT(other.log_len == 0, "still testing");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("powerlevel_long");
}

static void test_device_reset_locally(void)
{
	int err;
	TEST_START("device_reset_locally");
	before();

	CTL_SEND(0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x5A, 0x01);
	err = zwave_nwk_node_id(zwave_app_nwk());
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("device_reset_locally");
}

/** Transport Service FCS initial value (G.9959 Table 10-1). */
#define TS_FCS_INIT 0x1D0F
/** Segment payload the tests send. */
#define TS_SEG      39
/** Time for a segment to arrive and be answered. */
#define TS_SETTLE   K_MSEC(50)
/** A little longer than aSarTransferTimeoutR2. */
#define TS_RX_WAIT  K_MSEC(900)
/** A little longer than aSarSegmentCompleteTimeoutR2. */
#define TS_TX_WAIT  K_MSEC(1100)

/** Within the transmission of the first of three segments. */
#define TS_TIE       K_MSEC(5)
/** How often a tie is tried. */
#define TS_TIE_TRIES 4
/** After this the node has given up a datagram, and an Explore Frame with it. */
#define TS_GIVE_UP   K_SECONDS(6)

/** A 100-byte datagram, 3 segments: Supervision Get (Session 5) of Basic Set 0xFF, padded. */
static uint8_t datagram[100];

static void datagram_init(void)
{
	static const uint8_t head[] = {0x6C, 0x01, 0x05, 0x03, 0x20, 0x01, 0xFF};

	for (size_t i = 0; i < sizeof(datagram); i++) {
		datagram[i] = i;
	}
	memcpy(datagram, head, sizeof(head));
}

/** Send the segment of @ref datagram at @p off from a scripted node, without clearing its log; with
 * @p ext, a header extension and the reserved bits set.
 */
static int try_segment_to(struct peer *p, uint8_t dst, uint8_t sid, uint16_t off, bool bad_fcs,
			  bool ext)
{
	static const uint8_t extension[] = {0x02, 0xAA, 0xBB};
	uint8_t f[TS_SEG + 7 + sizeof(extension)];
	uint8_t plen = MIN(TS_SEG, sizeof(datagram) - off);
	uint8_t n = 0;

	f[n++] = 0x55;
	f[n++] = off == 0 ? 0xC0 : 0xE0;
	f[n++] = sizeof(datagram);
	f[n++] = (sid << 4) | (ext ? 0x08 : 0) | (ext && off == 0 ? 0x07 : 0);
	if (off != 0) {
		f[n++] = off;
	}
	if (ext) {
		memcpy(&f[n], extension, sizeof(extension));
		n += sizeof(extension);
	}
	memcpy(&f[n], &datagram[off], plen);
	n += plen;
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, n) ^ (bad_fcs ? 1 : 0), &f[n]);
	n += 2;

	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = (p->seq++ % 0xF) + 1,
		.ack_req = dst != ZWAVE_NODE_ID_BROADCAST,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = f,
		.payload_len = n,
	};

	int ret = zwave_mac_send(&p->mac, &tx);

	k_sleep(TS_SETTLE);

	return ret;
}

/** The same, which must arrive. */
static void send_segment_to(struct peer *p, uint8_t dst, uint8_t sid, uint16_t off, bool bad_fcs,
			    bool ext)
{
	TEST_ASSERT(try_segment_to(p, dst, sid, off, bad_fcs, ext) == 0,
		    "try_segment_to(p, dst, sid, off, bad_fcs, ext) is not 0");
}

/** The same to the node under test, without extension. */
static void send_segment_from(struct peer *p, uint8_t sid, uint16_t off, bool bad_fcs)
{
	send_segment_to(p, DUT, sid, off, bad_fcs, false);
}

/** The same from the controller. */
static void send_segment(uint8_t sid, uint16_t off, bool bad_fcs)
{
	send_segment_from(&ctl, sid, off, bad_fcs);
}

/** Frames from the node under test that start with these bytes. */
static int count(const struct peer *p, const uint8_t *data, uint8_t len)
{
	int n = 0;

	for (size_t i = 0; i < p->log_len; i++) {
		n += p->log[i].src == DUT && p->log[i].len >= len &&
		     memcmp(p->log[i].data, data, len) == 0;
	}

	return n;
}

/** The FCS test vector of G.9959 Figure 10-4. */
static void test_transport_service_fcs(void)
{
	TEST_START("transport_service_fcs");
	before();

	static const uint8_t frame[] = {0xC2, 0xA2, 0x15, 0x0D, 0x03, 0x03, 0x02, 0x0B, 0x01};

	TEST_ASSERT(crc16_itu_t(TS_FCS_INIT, frame, sizeof(frame)) == 0x2C66,
		    "crc16_itu_t(TS_FCS_INIT, frame, sizeof(frame)) is not 0x2C66");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_fcs");
}

/** All segments arrive (5046 clause 4.2.11.2.1); a repeat of the last is completed again. */
static void test_transport_service_receive(void)
{
	TEST_START("transport_service_receive");
	before();

	datagram_init();
	ctl.log_len = 0;
	send_segment(3, 0, false);
	send_segment(3, 39, false);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55}, 1) == 0, "answered early");
	send_segment(3, 78, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x30);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* Segment Complete lost (5046 clause 4.2.11.2.5): no second delivery. */
	ctl.log_len = 0;
	send_segment(3, 78, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x30);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x6C, 0x02}, 2) == 0,
		    "count(&ctl, (const uint8_t[]){0x6C, 0x02}, 2) is not 0");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_receive");
}

/** Header extensions and reserved bits are ignored (G.9959 clauses 10.1.3.1.3 and 10.1.3.1.4). */
static void test_transport_service_extension(void)
{
	TEST_START("transport_service_extension");
	before();

	datagram_init();
	ctl.log_len = 0;
	for (uint16_t off = 0; off < sizeof(datagram); off += TS_SEG) {
		send_segment_to(&ctl, DUT, 9, off, false, true);
	}
	EXPECT(&ctl, 0x55, 0xE8, 0x90);
	EXPECT(&ctl, 0x6C, 0x02, 0x05, 0xFF, 0x00);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_extension");
}

/** A broadcast datagram is taken, but never answered, also if a segment is missing (G.9959
 * clauses 10.1.3.3 to 10.1.3.6.2).
 */
static void test_transport_service_broadcast(void)
{
	TEST_START("transport_service_broadcast");
	before();

	datagram_init();
	ctl.log_len = 0;
	for (uint16_t off = 0; off < sizeof(datagram); off += TS_SEG) {
		send_segment_to(&ctl, ZWAVE_NODE_ID_BROADCAST, 10, off, false, false);
	}
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55}, 1) == 0,
		    "count(&ctl, (const uint8_t[]){0x55}, 1) is not 0");

	send_segment_to(&ctl, ZWAVE_NODE_ID_BROADCAST, 11, 0, false, false);
	send_segment_to(&ctl, ZWAVE_NODE_ID_BROADCAST, 11, 2 * TS_SEG, false, false);
	k_sleep(TS_RX_WAIT);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55}, 1) == 0,
		    "count(&ctl, (const uint8_t[]){0x55}, 1) is not 0");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_broadcast");
}

/** A lost or corrupted middle segment is requested (5046 clause 4.2.11.2.3). */
static void test_transport_service_lost_segment(void)
{
	TEST_START("transport_service_lost_segment");
	before();

	datagram_init();
	ctl.log_len = 0;
	send_segment(4, 0, false);
	send_segment(4, 39, true);
	send_segment(4, 78, false);
	EXPECT(&ctl, 0x55, 0xC8, 0x40, 39);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	ctl.log_len = 0;
	send_segment(4, 39, false);
	EXPECT(&ctl, 0x55, 0xE8, 0x40);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_lost_segment");
}

/** Without the First Segment there is no session: Segment Wait (5046 clause 4.2.11.2.2). */
static void test_transport_service_lost_first(void)
{
	TEST_START("transport_service_lost_first");
	before();

	datagram_init();
	ctl.log_len = 0;
	send_segment(5, 0, true);
	send_segment(5, 39, false);
	EXPECT(&ctl, 0x55, 0xF0, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_lost_first");
}

/** A lost last segment is requested after the timeout, then the datagram is dropped (5046
 * clause 4.2.11.2.4).
 */
static void test_transport_service_lost_last(void)
{
	TEST_START("transport_service_lost_last");
	before();

	datagram_init();
	ctl.log_len = 0;
	send_segment(6, 0, false);
	send_segment(6, 39, false);
	k_sleep(TS_RX_WAIT);
	EXPECT(&ctl, 0x55, 0xC8, 0x60, 78);
	k_sleep(TS_RX_WAIT);
	ctl.log_len = 0;
	send_segment(6, 78, false);
	EXPECT(&ctl, 0x55, 0xF0, 0x00);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_lost_last");
}

/** A segment from another node during a transfer gets Segment Wait with the pending count. */
static void test_transport_service_busy(void)
{
	TEST_START("transport_service_busy");
	before();

	static const uint8_t first[] = {0x55, 0xC0, 0x40, 0x10, 0xAA};
	uint8_t f[sizeof(first) + 2];

	datagram_init();
	ctl.log_len = 0;
	send_segment(7, 0, false);
	memcpy(f, first, sizeof(first));
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, sizeof(first)), &f[sizeof(first)]);
	send_from(&other, DUT, f, sizeof(f));
	EXPECT(&other, 0x55, 0xF0, 0x02);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_busy");
}

/** Collect the segments the node sent to the controller and check them against @p data. */
static void check_sent(const uint8_t *data, uint8_t len, uint8_t *sid)
{
	uint8_t got[sizeof(datagram)] = {0};
	int segments = 0;

	for (size_t i = 0; i < ctl.log_len; i++) {
		const struct logged *l = &ctl.log[i];
		bool first = l->data[1] == 0xC0;
		uint8_t hdr = first ? 4 : 5;
		uint16_t off = first ? 0 : l->data[4];

		if (l->src != DUT || l->data[0] != 0x55 || (l->data[1] & 0xD8) != 0xC0) {
			continue;
		}
		TEST_ASSERT(sys_get_be16(&l->data[l->len - 2]) ==
				    crc16_itu_t(TS_FCS_INIT, l->data, l->len - 2),
			    "bad FCS");
		TEST_ASSERT(l->data[2] == len, "l->data[2] is %lld, not len",
			    (long long)(l->data[2]));
		TEST_ASSERT(l->len - hdr - 2 <= TS_SEG, "l->len - hdr - 2 is %lld, above TS_SEG",
			    (long long)(l->len - hdr - 2));
		memcpy(&got[off], &l->data[hdr], l->len - hdr - 2);
		*sid = l->data[3] >> 4;
		segments++;
	}
	TEST_ASSERT(segments == 3, "segments is %lld, not 3", (long long)(segments));
	TEST_ASSERT(memcmp(got, data, len) == 0, "got differs from data");
}

/** A long command is segmented; requests are answered and the last segment is sent again
 * once without Segment Complete (5046 clauses 4.2.11.2.3 to 4.2.11.2.5).
 */
static void test_transport_service_send(void)
{
	int err;
	TEST_START("transport_service_send");
	before();

	uint8_t sid = 0;

	datagram_init();
	ctl.log_len = 0;
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	k_sleep(SETTLE);
	check_sent(datagram, sizeof(datagram), &sid);
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == -EBUSY, "zwave_cc_send returned %d, not -EBUSY", err);

	CTL_SEND(0x55, 0xC8, sid << 4, 39);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55, 0xE0, sizeof(datagram), sid << 4, 39}, 5) ==
			    1,
		    "count(...) is not 1");
	CTL_SEND(0x55, 0xE8, sid << 4);
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	k_sleep(SETTLE);
	check_sent(datagram, sizeof(datagram), &sid);

	ctl.log_len = 0;
	k_sleep(TS_TX_WAIT);
	TEST_ASSERT(count(&ctl, (const uint8_t[]){0x55, 0xE0, sizeof(datagram), sid << 4, 78}, 5) ==
			    1,
		    "count(...) is not 1");
	k_sleep(TS_TX_WAIT);
	TEST_ASSERT(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, 10) == 0,
		    "short ones unsegmented");
	TEST_ASSERT(zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram)) == 0,
		    "did not give up after one retry");
	k_sleep(SETTLE);
	CTL_SEND(0x55, 0xE8, (sid + 1) << 4);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_send");
}

/** Segments of @ref datagram that a scripted node got. */
static size_t segments_got(struct peer *p)
{
	uint32_t got = 0;

	for (size_t i = 0; i < p->log_len; i++) {
		const uint8_t *d = p->log[i].data;

		if (p->log[i].len > 4 && d[0] == 0x55 && d[2] == sizeof(datagram)) {
			if (d[1] == 0xC0) {
				got |= BIT(0);
			} else if (d[1] == 0xE0) {
				got |= BIT(d[4] / TS_SEG);
			}
		}
	}

	return POPCOUNT(got);
}

/** Two nodes send to each other: the lower NodeID gives way, and sends its datagram after the
 * other (G.9959 clause 10.1.3.6.4).
 */
static void test_transport_service_tie(void)
{
	int err;
	TEST_START("transport_service_tie");
	before();

	struct peer *const peers[] = {&other, &ctl};
	static const uint8_t nodes[] = {OTHER, CTL};

	datagram_init();
	ARRAY_FOR_EACH(peers, i) {
		struct peer *p = peers[i];
		bool yields = nodes[i] > DUT;
		const struct logged *first;
		bool tied = false;
		size_t before = 0;

		/*
		 * Both send at once. A frame that collides each time spoils the round: the
		 * node then sends an Explore Frame, which a scripted node does not answer.
		 */
		for (int tries = 0; tries < TS_TIE_TRIES && !tied; tries++) {
			int ret;

			if (tries != 0) {
				k_sleep(TS_GIVE_UP);
			}
			p->log_len = 0;
			err = zwave_cc_send(nodes[i], ZWAVE_SEC_NONE, datagram, sizeof(datagram));
			TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
			k_sleep(TS_TIE);
			ret = try_segment_to(p, DUT, 8, 0, false, false);
			before = segments_got(p);
			ret |= try_segment_to(p, DUT, 8, TS_SEG, false, false);
			ret |= try_segment_to(p, DUT, 8, 2 * TS_SEG, false, false);
			tied = ret == 0 && before != 0 && (yields || segments_got(p) == 3);
		}
		TEST_ASSERT(tied, "no tie with %u", nodes[i]);
		EXPECT(p, 0x55, 0xE8, 0x80);
		TEST_ASSERT(segments_got(p) == (yields ? before : 3), "to %u", nodes[i]);
		if (yields) {
			TEST_ASSERT(before < 3, "nothing left to abort");
			p->log_len = 0;
			k_sleep(TS_RX_WAIT);
			TEST_ASSERT(segments_got(p) == 3, "datagram lost");
		}
		first = find(p, (const uint8_t[]){0x55, 0xC0}, 2);
		TEST_ASSERT(first != NULL, "first is NULL");
		send_from(p, DUT, (const uint8_t[]){0x55, 0xE8, first->data[3]}, 3);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_tie");
}

/** Pauses between segments (G.9959 clause 10.1.2.2). Segment Wait: a pause of 100 ms for each
 * pending segment, then the datagram from its first segment (clause 10.1.3.5.3).
 */
static void test_transport_service_wait(void)
{
	int err;
	TEST_START("transport_service_wait");
	before();

	const struct logged *first;

	datagram_init();
	ctl.log_len = 0;
	err = zwave_cc_send(CTL, ZWAVE_SEC_NONE, datagram, sizeof(datagram));
	TEST_ASSERT(err == 0, "zwave_cc_send failed (err %d)", err);
	/* Three segments take some 60 ms, and the two pauses 35 ms each. */
	k_sleep(K_MSEC(90));
	TEST_ASSERT(segments_got(&ctl) == 2, "no pause between segments");
	k_sleep(SETTLE);
	TEST_ASSERT(segments_got(&ctl) == 3, "segments_got(&ctl) is not 3");
	CTL_SEND(0x55, 0xF0, 0x04);
	k_sleep(K_MSEC(150));
	TEST_ASSERT(segments_got(&ctl) == 0, "no pause");
	k_sleep(K_MSEC(300));
	TEST_ASSERT(segments_got(&ctl) == 3, "segments_got(&ctl) is not 3");
	first = find(&ctl, (const uint8_t[]){0x55, 0xC0}, 2);
	TEST_ASSERT(first != NULL, "first is NULL");
	CTL_SEND(0x55, 0xE8, first->data[3]);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("transport_service_wait");
}

/** What the node under test has in flash. */
struct stored {
	/** HomeID, then NodeID. */
	uint8_t id[6];
	/** Bytes of Lifeline destinations. */
	size_t lifeline_len;
};

static int read_stored(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		       void *param)
{
	struct stored *s = param;

	if (settings_name_steq(key, "id", NULL) && len == sizeof(s->id)) {
		TEST_ASSERT(read_cb(cb_arg, s->id, len) == len,
			    "read_cb(cb_arg, s->id, len) is not len");
	} else if (settings_name_steq(key, "lifeline", NULL)) {
		s->lifeline_len = len;
	}

	return 0;
}

/** Read what the node under test has in flash. */
static struct stored flash_contents(void)
{
	int err;
	struct stored s = {0};

	err = settings_load_subtree_direct("zwave", read_stored, &s);
	TEST_ASSERT(err == 0, "settings_load_subtree_direct failed (err %d)", err);

	return s;
}

/** Reboot the node under test: initialize it again and resume from storage. */
static void reboot(void)
{
	int err;
	zwave_radio_stop(radio_b);
	k_sleep(SETTLE);
	err = zwave_app_init(radio_b, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_app_init failed (err %d)", err);
	err = settings_load();
	TEST_ASSERT(err == 0, "settings_load failed (err %d)", err);
	err = zwave_app_resume();
	TEST_ASSERT(err == 0, "zwave_app_resume failed (err %d)", err);
}

/** HomeID, NodeID, return routes and Lifeline survive a reboot; a reset forgets them. */
static void test_storage(void)
{
	int err;
	TEST_START("storage");
	before();

	const struct zwave_nwk_route *r;
	struct stored s;

	CTL_SEND(0x85, 0x01, 0x01, CTL);
	/* Assign Return Route to the controller through the other node (5006 4.3.2.12.3). */
	CTL_SEND(0x01, 0x0C, CTL, 0x01, OTHER, 0, 0, 0, 0x10);
	s = flash_contents();
	TEST_ASSERT(sys_get_le32(s.id) == HOME_ID, "sys_get_le32(s.id) is not HOME_ID");
	TEST_ASSERT(s.id[4] == DUT, "s.id[4] is %lld, not DUT", (long long)(s.id[4]));
	TEST_ASSERT(s.lifeline_len == 3, "one destination");

	reboot();
	TEST_ASSERT(zwave_nwk_home_id(zwave_app_nwk()) == HOME_ID,
		    "zwave_nwk_home_id(zwave_app_nwk()) is not HOME_ID");
	TEST_ASSERT(zwave_nwk_node_id(zwave_app_nwk()) == DUT,
		    "zwave_nwk_node_id(zwave_app_nwk()) is not DUT");
	r = zwave_nwk_return_route(zwave_app_nwk(), CTL, 0);
	TEST_ASSERT(r != NULL, "r is NULL");
	TEST_ASSERT(r->hops == 1, "r->hops is %lld, not 1", (long long)(r->hops));
	TEST_ASSERT(r->repeaters[0] == OTHER, "r->repeaters[0] is %lld, not OTHER",
		    (long long)(r->repeaters[0]));
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00, CTL);

	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	s = flash_contents();
	TEST_ASSERT(s.id[4] == 0, "s.id[4] is %lld, not 0", (long long)(s.id[4]));
	TEST_ASSERT(s.lifeline_len == 0, "s.lifeline_len is %lld, not 0",
		    (long long)(s.lifeline_len));
	reboot();
	err = zwave_nwk_node_id(zwave_app_nwk());
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);
	TEST_ASSERT(zwave_nwk_return_route(zwave_app_nwk(), CTL, 0) == NULL,
		    "zwave_nwk_return_route(zwave_app_nwk(), CTL, 0) is not NULL");
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
	CTL_SEND(0x85, 0x02, 0x01);
	EXPECT(&ctl, 0x85, 0x03, 0x01, CONFIG_ZWAVE_APP_LIFELINE_NODES, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("storage");
}

/** Bootstrap the node with S2 Unauthenticated. */
static void s2_bootstrap(void)
{
	s2_bootstrap_keys(0x01);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_UNAUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_UNAUTH");
}

/** S2 bootstrapping, then commands only at the granted class (5046 clauses 4.2.6.6.4,
 * 4.2.6.1.3 and 4.2.6.8).
 */
static void test_s2_bootstrap(void)
{
	int err;
	TEST_START("s2_bootstrap");
	before();

	const struct logged *l;

	s2_bootstrap();

	/* The NIF keeps only the always non-secure command classes. */
	CTL_SEND(0x01, 0x02);
	l = find(&ctl, (const uint8_t[]){0x01, 0x01}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(memchr(&l->data[7], 0x9F, l->len - 7) != NULL,
		    "memchr(&l->data[7], 0x9F, l->len - 7) is NULL");
	TEST_ASSERT(memchr(&l->data[7], 0x25, l->len - 7) == NULL,
		    "Binary Switch still non-secure");

	/* Non-secure Binary Switch Set is ignored, the secure one works and is answered. */
	CTL_SEND(0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x02);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* Commands Supported Report lists the secure command classes only. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0D);
	{
		uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];
		size_t n = cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt);

		TEST_ASSERT(n > 2, "n is %lld, not above 2", (long long)(n));
		TEST_ASSERT(pt[1] == 0x0E, "pt[1] is %lld, not 0x0E", (long long)(pt[1]));
		TEST_ASSERT(memchr(&pt[2], 0x25, n - 2) != NULL,
			    "memchr(&pt[2], 0x25, n - 2) is NULL");
		TEST_ASSERT(memchr(&pt[2], 0x9F, n - 2) == NULL,
			    "memchr(&pt[2], 0x9F, n - 2) is not NULL");
		TEST_ASSERT(memchr(&pt[2], 0x55, n - 2) == NULL,
			    "memchr(&pt[2], 0x55, n - 2) is not NULL");
	}

	/* A frame that does not authenticate gets a Nonce Report with SOS. */
	cs.span_sec = ZWAVE_SEC_S2_UNAUTH;
	memset(&cs.span, 0, sizeof(cs.span));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) is NULL");
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* The keys survive a reboot; a reset forgets them. */
	reboot();
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_UNAUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_UNAUTH");
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_bootstrap");
}

/** Reset from another thread, as this one answers the node. */
static void reset_work_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	(void)zwave_app_reset_locally();
}

/** A repeated frame is dropped, readable or not: no second nonce (5046 clause 4.2.6.5). */
static void test_s2_duplicate(void)
{
	TEST_START("s2_duplicate");
	before();

	uint8_t bad[ZWAVE_RADIO_MAX_FRAME_SIZE];

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	switch_cb_state = -1;
	ctl.log_len = 0;
	send_from(&ctl, DUT, cs.last, cs.last_len);
	EXPECT_NONE(&ctl, 0x9F, 0x02);
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	/* The SPAN is still in step. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	TEST_ASSERT(switch_cb_state == 0, "switch_cb_state is %lld, not 0",
		    (long long)(switch_cb_state));

	/* A new one that cannot be read gets one nonce. */
	memcpy(bad, cs.last, cs.last_len);
	bad[2] = ++cs.seq;
	ctl.log_len = 0;
	send_from(&ctl, DUT, bad, cs.last_len);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL, "no Nonce Report");
	ctl.log_len = 0;
	send_from(&ctl, DUT, bad, cs.last_len);
	EXPECT_NONE(&ctl, 0x9F, 0x02);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_duplicate");
}

/** The reset notification asks for a nonce first: the controller may have restarted. */
static void test_s2_reset_locally(void)
{
	int err;
	TEST_START("s2_reset_locally");
	before();

	static K_WORK_DEFINE(reset_work, reset_work_fn);

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	k_work_submit(&reset_work);
	k_sleep(SETTLE);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2) != NULL, "no Nonce Get");
	cs_nonce_report();
	k_sleep(SETTLE);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x5A, 0x01);
	err = zwave_nwk_node_id(zwave_app_nwk());
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_reset_locally");
}

/** Time between two repetitions of a supervised report, or more. */
#define REPEATED K_MSEC(1100)

/** With S2, a Lifeline report is repeated until a Supervision Report confirms it. */
static void test_s2_lifeline_supervised(void)
{
	TEST_START("s2_lifeline_supervised");
	before();

	uint8_t sid, next;

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	sid = CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	/* Not confirmed by another session, nor non-securely. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, (sid - 1) & 0x3F, 0xFF, 0x00);
	CTL_SEND(0x6C, 0x02, sid, 0xFF, 0x00);
	k_sleep(REPEATED);
	next = CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);
	TEST_ASSERT(next == ((sid + 1) & 0x3F), "a repetition is a new session");

	/* Confirmed: not sent again. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, next, 0xFF, 0x00);
	k_sleep(K_SECONDS(10));
	EXPECT_NONE(&ctl, 0x9F);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_lifeline_supervised");
}

/** A controller that restarted has no SPAN: the repetition reaches it. */
static void test_s2_lifeline_controller_restart(void)
{
	TEST_START("s2_lifeline_controller_restart");
	before();

	uint8_t sid;

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2) is NULL");
	cs_nonce_report();
	k_sleep(REPEATED);
	sid = CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, sid, 0xFF, 0x00);
	k_sleep(K_SECONDS(10));
	EXPECT_NONE(&ctl, 0x9F);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_lifeline_controller_restart");
}

/** A newer report replaces the unconfirmed one, which is given up after three repetitions. */
static void test_s2_lifeline_unconfirmed(void)
{
	TEST_START("s2_lifeline_unconfirmed");
	before();

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x85, 0x01, 0x01, CTL);
	ctl.log_len = 0;
	zwave_app_switch_update(true);
	k_sleep(SETTLE);
	(void)CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0xFF, 0xFF, 0x00);

	ctl.log_len = 0;
	zwave_app_switch_update(false);
	k_sleep(SETTLE);
	for (int i = 0; i < 4; i++) {
		(void)CS_EXPECT_SUPERVISED(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x03, 0x00, 0x00, 0x00);
		TEST_ASSERT(ctl.log_len == 1, "ctl.log_len is %lld, not 1",
			    (long long)(ctl.log_len));
		ctl.log_len = 0;
		k_sleep(K_MSEC(1000 << i));
	}
	k_sleep(K_SECONDS(20));
	TEST_ASSERT(ctl.log_len == 0, "not given up");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_lifeline_unconfirmed");
}

/** Bad KEX Sets are refused; an authenticated grant obfuscates the DSK (5046 4.2.6.6.5). */
static void test_s2_kex_checks(void)
{
	TEST_START("s2_kex_checks");
	before();

	const struct logged *l;

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x04); /* S2 Access Control: not requested */
	EXPECT(&ctl, 0x9F, 0x07, 0x01);

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x03, 0x01, 0x01); /* two schemes */
	EXPECT(&ctl, 0x9F, 0x07, 0x02);

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x02); /* S2 Authenticated */
	l = find(&ctl, (const uint8_t[]){0x9F, 0x08, 0x00}, 3);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->data[3] == 0, "l->data[3] is %lld, not 0", (long long)(l->data[3]));
	TEST_ASSERT(l->data[4] == 0, "l->data[4] is %lld, not 0", (long long)(l->data[4]));
	CTL_SEND(0x9F, 0x07, 0x06); /* KEX Fail: cancel */
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	/* Outside bootstrapping KEX commands get no answer. */
	CTL_SEND(0x9F, 0x04);
	EXPECT_NONE(&ctl, 0x9F, 0x05);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_checks");
}

/** Two keys: the command classes answer at the highest only (5046 4.2.6.1.3, 4.2.6.8.1). */
static void test_s2_two_keys(void)
{
	TEST_START("s2_two_keys");
	before();

	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	s2_bootstrap_keys(0x03);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_AUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_AUTH");

	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x9F, 0x0D); /* Commands Supported Get */
	TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_AUTH, pt) > 2,
		    "cs_decrypt(ZWAVE_SEC_S2_AUTH, pt) is not above 2");
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* At the lower class: an empty list, no Binary Switch, but Z-Wave Plus Info. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0D);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x0E);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x5E, 0x01);
	TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) > 2,
		    "cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) is not above 2");
	TEST_ASSERT(pt[1] == 0x02, "pt[1] is %lld, not 0x02", (long long)(pt[1]));
	/* Nor NLS. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x01, 0x03, 0x9F, 0x13, 0x01);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x01, 0x00, 0x00);
	CS_SEND(ZWAVE_SEC_S2_AUTH, 0x9F, 0x11);
	CS_EXPECT(ZWAVE_SEC_S2_AUTH, 0x9F, 0x12, 0x01);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_two_keys");
}

/** No key granted: the node ends the bootstrapping and works non-securely (step 19). */
static void test_s2_no_keys(void)
{
	TEST_START("s2_no_keys");
	before();

	s2_bootstrap_keys(0x00);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");
	CTL_SEND(0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_no_keys");
}

/** The echo flag in the first KEX Set ends the bootstrapping (5046 clause 4.2.6.7.3). */
static void test_s2_kex_set_echo(void)
{
	TEST_START("s2_kex_set_echo");
	before();

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x01, 0x02, 0x01, 0x01);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	EXPECT_NONE(&ctl, 0x9F, 0x08);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_set_echo");
}

/** Reserved bits of the granted keys are ignored, and echoed (5046 Table 4.19). */
static void test_s2_kex_set_reserved(void)
{
	TEST_START("s2_kex_set_reserved");
	before();

	s2_temp_channel(0x09);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_set_reserved");
}

/** The interrupt points B1, B3 and B4 (5046 Table 4.15), and a key not verified. */
static void test_s2_interrupts(void)
{
	TEST_START("s2_interrupts");
	before();

	uint8_t report[3 + S2_KEY_LEN] = {0x9F, 0x0A, 0x02};

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x02, 0x02, 0x01, 0x01); /* CSA, not requested */
	EXPECT(&ctl, 0x9F, 0x07, 0x01);

	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x01); /* fewer keys */
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x07, 0x07);

	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, 0x01);
	cs_send(ZWAVE_SEC_TEMP, report, sizeof(report)); /* another key */
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x07, 0x0A);

	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, 0x01);
	s2_send_key(ZWAVE_SEC_S2_UNAUTH);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x00);
	EXPECT_NONE(&ctl, 0x9F, 0x03);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_interrupts");
}

/* The time-outs of the joining node, with their tolerance (5046 Table 4.16). */

/** TB2, for KEX Set: 230 to 250 s. */
static void test_s2_timers_kex_set(void)
{
	TEST_START("s2_timers_kex_set");
	before();

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	k_sleep(K_SECONDS(229));
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x08}, 2) != NULL, "too short");
	CTL_SEND(0x9F, 0x07, 0x06);

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	k_sleep(K_SECONDS(250));
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	EXPECT_NONE(&ctl, 0x9F);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_timers_kex_set");
}

/** KEX Set (Echo): every 10 s for 240 s (5046 clause 4.2.6.6.4 step 16). */
static void test_s2_timers_echo(void)
{
	TEST_START("s2_timers_echo");
	before();

	s2_temp_channel(0x01);
	for (int i = 1; i < 24; i++) {
		ctl.log_len = 0;
		k_sleep(K_SECONDS(10));
		CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x06, 0x01, 0x02, 0x01, 0x01);
	}
	ctl.log_len = 0;
	k_sleep(K_SECONDS(20));
	EXPECT_NONE(&ctl, 0x9F);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	EXPECT_NONE(&ctl, 0x9F, 0x03);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_timers_echo");
}

/** TB1, for KEX Get: 25 to 35 s. TB3 to TB5: 8 to 12 s. */
static void test_s2_timers_short(void)
{
	TEST_START("s2_timers_short");
	before();

	uint8_t pub_b[S2_X25519_LEN];

	zwave_s2_included();
	k_sleep(K_MSEC(24500));
	CTL_SEND(0x9F, 0x04);
	EXPECT(&ctl, 0x9F, 0x05, 0x04, 0x02, 0x01, 0x03);
	CTL_SEND(0x9F, 0x07, 0x06);
	zwave_s2_included();
	k_sleep(K_SECONDS(35));
	CTL_SEND(0x9F, 0x04);
	EXPECT_NONE(&ctl, 0x9F);

	/* TB3, for the public key. */
	s2_grant(0x01, pub_b);
	k_sleep(K_MSEC(7500));
	s2_public_key(pub_b);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x01}, 2) != NULL, "TB3 too short");
	CTL_SEND(0x9F, 0x07, 0x06);
	s2_grant(0x01, pub_b);
	k_sleep(K_SECONDS(12));
	s2_public_key(pub_b);
	EXPECT_NONE(&ctl, 0x9F);

	/* TB4, for the key. */
	s2_temp_channel(0x01);
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x05, 0x05, 0x02, 0x01, 0x03);
	CS_EXPECT(ZWAVE_SEC_TEMP, 0x9F, 0x09, 0x01);
	k_sleep(K_MSEC(7500));
	s2_send_key(ZWAVE_SEC_S2_UNAUTH);
	/* TB5, for Transfer End. */
	k_sleep(K_SECONDS(12));
	CS_SEND(ZWAVE_SEC_TEMP, 0x9F, 0x0C, 0x02);
	EXPECT_NONE(&ctl, 0x9F, 0x03);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_timers_short");
}

/** The controller's inner MPAN state of its S2 Multicast group. */
static uint8_t mpan_state[S2_KEY_LEN];

/** Increment a 16-byte big-endian integer. */
static void mpan_next(uint8_t state[S2_KEY_LEN])
{
	for (int i = S2_KEY_LEN - 1; i >= 0 && ++state[i] == 0; i--) {
	}
}

/** Send an S2 Multicast frame from the controller to broadcast (5046 clause 4.2.6.5.3). */
static void cs_multicast(uint8_t group, const uint8_t *cmd, uint8_t len)
{
	int err;
	uint8_t f[ZWAVE_RADIO_MAX_FRAME_SIZE] = {0x9F, 0x03, ++cs.seq, 0x01, 3, 0x43, group};
	uint8_t aad[64], nonce[S2_KEY_LEN];
	const uint8_t n = 7;

	memcpy(&f[n], cmd, len);
	err = s2_aes(cs.keys[ZWAVE_SEC_S2_UNAUTH].mpan, mpan_state, nonce);
	TEST_ASSERT(err == 0, "s2_aes failed (err %d)", err);
	mpan_next(mpan_state);
	err = s2_ccm_encrypt(cs.keys[ZWAVE_SEC_S2_UNAUTH].ccm, nonce, aad,
			     cs_aad(aad, CTL, group, f, n + len + S2_TAG_LEN, n), &f[n], len);
	TEST_ASSERT(err == 0, "s2_ccm_encrypt failed (err %d)", err);
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, f, n + len + S2_TAG_LEN);
}

/** S2 Multicast: MPAN delivery, multicast frames, follow-ups and MOS (5046 4.2.6.5.3). */
static void test_s2_multicast(void)
{
	TEST_START("s2_multicast");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};
	static const uint8_t off[] = {0x25, 0x01, 0x00};
	const uint8_t mgrp[] = {3, 0x43, 7};
	uint8_t mpan_ext[19] = {19, 0x42, 7};

	s2_bootstrap();

	/* A group the node does not know: ignored. */
	cs_multicast(7, on, sizeof(on));
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));

	/* The MPAN comes in a singlecast frame; then multicast works. */
	for (size_t i = 0; i < S2_KEY_LEN; i++) {
		mpan_state[i] = 0xA0 + i;
	}
	memcpy(&mpan_ext[3], mpan_state, S2_KEY_LEN);
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, NULL, 0, mpan_ext, sizeof(mpan_ext), NULL, 0);
	cs_multicast(7, on, sizeof(on));
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* A singlecast follow-up advances the MPAN by one (5046 Table 4.10). */
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, mgrp, sizeof(mgrp), NULL, 0, on, sizeof(on));
	EXPECT_NONE(&ctl, 0x9F, 0x02);
	mpan_next(mpan_state);
	cs_multicast(7, off, sizeof(off));
	TEST_ASSERT(switch_cb_state == 0, "switch_cb_state is %lld, not 0",
		    (long long)(switch_cb_state));

	/* A lost multicast frame is skipped by trying ahead. */
	mpan_next(mpan_state);
	cs_multicast(7, on, sizeof(on));
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));

	/* A follow-up for an unknown group gets one Nonce Report with MOS and no REI. */
	{
		const uint8_t other_grp[] = {3, 0x43, 9};

		const struct logged *l;

		cs_send_ext(ZWAVE_SEC_S2_UNAUTH, other_grp, sizeof(other_grp), NULL, 0, off,
			    sizeof(off));
		l = find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2);
		TEST_ASSERT(l != NULL, "no Nonce Report");
		TEST_ASSERT(l->len == 4, "REI sent");
		TEST_ASSERT(l->data[3] == 0x02, "not MOS only");
		cs_send_ext(ZWAVE_SEC_S2_UNAUTH, other_grp, sizeof(other_grp), NULL, 0, off,
			    sizeof(off));
		EXPECT_NONE(&ctl, 0x9F, 0x02);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast");
}

/** Give the node the MPAN of @p group. */
static void cs_mpan(uint8_t group)
{
	uint8_t ext[19] = {19, 0x42, group};

	memset(mpan_state, group, sizeof(mpan_state));
	memcpy(&ext[3], mpan_state, S2_KEY_LEN);
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, NULL, 0, ext, sizeof(ext), NULL, 0);
}

/** Five groups at a time, whatever other groups are heard (5046 clause 4.2.6.5.3). */
static void test_s2_multicast_groups(void)
{
	TEST_START("s2_multicast_groups");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};

	s2_bootstrap();
	for (uint8_t group = 1; group <= 5; group++) {
		cs_mpan(group);
	}
	for (uint8_t group = 11; group <= 15; group++) {
		cs_multicast(group, on, sizeof(on));
	}
	TEST_ASSERT(switch_cb_state == -1, "switch_cb_state is %lld, not -1",
		    (long long)(switch_cb_state));
	for (uint8_t group = 1; group <= 5; group++) {
		switch_cb_state = -1;
		zwave_app_switch_update(false);
		memset(mpan_state, group, sizeof(mpan_state));
		cs_multicast(group, on, sizeof(on));
		TEST_ASSERT(switch_cb_state == 1, "group %u lost", group);
	}

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast_groups");
}

/** A group reported MOS and given no MPAN is forgotten: it can be joined again (4.2.6.5.6). */
static void test_s2_multicast_forget(void)
{
	TEST_START("s2_multicast_forget");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};
	const uint8_t grp[] = {3, 0x43, 9};

	s2_bootstrap();
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, grp, sizeof(grp), NULL, 0, on, sizeof(on));
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL, "no Nonce Report");
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x25, 0x01, 0x00);
	EXPECT_NONE(&ctl, 0x9F, 0x02);
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, grp, sizeof(grp), NULL, 0, on, sizeof(on));
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x02}, 2) != NULL, "group not forgotten");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast_forget");
}

/** Supervised follow-up for an unknown group: the Supervision Report carries MOS. */
static void test_s2_multicast_supervised_mos(void)
{
	TEST_START("s2_multicast_supervised_mos");
	before();

	const uint8_t grp[] = {3, 0x43, 11};
	static const uint8_t sup[] = {0x6C, 0x01, 0x03, 0x03, 0x25, 0x01, 0xFF};
	const struct logged *l;
	uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

	s2_bootstrap();
	cs_send_ext(ZWAVE_SEC_S2_UNAUTH, grp, sizeof(grp), NULL, 0, sup, sizeof(sup));
	l = find(&ctl, (const uint8_t[]){0x9F, 0x03}, 2);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT((l->data[3] & 0x01) == 0x01, "no extension");
	TEST_ASSERT(l->data[4] == 2, "not a MOS Extension");
	TEST_ASSERT((l->data[5] & 0x3F) == 0x04, "not a MOS Extension");
	TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) == 5,
		    "cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) is not 5");
	TEST_ASSERT(pt[0] == 0x6C, "pt[0] is %lld, not 0x6C", (long long)(pt[0]));
	TEST_ASSERT(pt[3] == 0xFF, "pt[3] is %lld, not 0xFF", (long long)(pt[3]));
	EXPECT_NONE(&ctl, 0x9F, 0x02);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_multicast_supervised_mos");
}

/** NWI or Auth HomeID from DSK bytes (5006 Figures 4.11 and 4.12). */
static uint32_t ss_home_id(const uint8_t *p)
{
	return (sys_get_be32(p) | 0xC0000000U) & ~1U;
}

/** Find a SmartStart command in an Inclusion Request Explore Frame the controller heard. */
static const struct logged *find_explore(uint8_t cmd)
{
	for (size_t i = 0; i < ctl.log_len; i++) {
		const struct logged *l = &ctl.log[i];

		/* Explore header: Version 1, Inclusion Request; HomeID 0; then the DLPDU. */
		if (l->src == 0 && l->len > 14 && l->data[0] == 0x21 && l->data[12] == 0x01 &&
		    l->data[13] == cmd) {
			/* TTL 4 and no repeater yet: the controller ignores other counts. */
			TEST_ASSERT(l->data[3] == 0x40, "TTL or Repeater Count");
			return l;
		}
	}

	return NULL;
}

/** Leave the network, then enter SmartStart; returns the Auth HomeID. */
static uint32_t smart_start_begin(void)
{
	int err;
	uint8_t dsk[ZWAVE_DSK_LEN];
	const struct logged *l;

	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	err = zwave_app_dsk(dsk);
	TEST_ASSERT(err == 0, "zwave_app_dsk failed (err %d)", err);
	zwave_mac_set_promiscuous(&ctl.mac, true);
	ctl.log_len = 0;
	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	/* The requests of Long Range come first. */
	k_sleep(K_SECONDS(2));
	k_sleep(SETTLE);
	l = find_explore(0x27);
	TEST_ASSERT(l != NULL, "no SmartStart Prime");
	TEST_ASSERT(l->data[17] == GENERIC_SWITCH, "not the NIF fields");
	k_sleep(K_SECONDS(4));
	TEST_ASSERT(find_explore(0x28) != NULL, "no SmartStart Inclusion Request");
	zwave_mac_set_promiscuous(&ctl.mac, false);

	return ss_home_id(&dsk[12]);
}

/** Assign IDs on @p home_id, that of the joining node. */
static void assign_ids(uint32_t home_id)
{
	int err;
	uint8_t assign[] = {0x01, 0x03, DUT, 0, 0, 0, 0};
	const struct zwave_mac_tx tx = {
		.dst = 0,
		.seq = 1,
		.home_id = home_id,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = assign,
		.payload_len = sizeof(assign),
	};

	sys_put_be32(HOME_ID, &assign[3]);
	err = zwave_mac_send(&ctl.mac, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(zwave_app_nwk()) == DUT,
		    "zwave_nwk_node_id(zwave_app_nwk()) is not DUT");
}

/** Assign IDs on the Auth HomeID, then the neighbour discovery that ends inclusion. */
static void smart_start_include(uint32_t auth)
{
	assign_ids(auth);
	CTL_SEND(0x01, 0x05); /* Get Nodes In Range */
	EXPECT(&ctl, 0x01, 0x06, 29, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
	       0, 0, 0, 0, 0, 0, 0, 0, 0x00);
}

/** SmartStart inclusion with S2 bootstrapping (5006 clause 4.5.4.3.5). */
static void test_smart_start(void)
{
	int err;
	TEST_START("smart_start");
	before();

	smart_start_include(smart_start_begin());
	s2_bootstrap();
	TEST_ASSERT(zwave_nwk_node_id(zwave_app_nwk()) == DUT,
		    "zwave_nwk_node_id(zwave_app_nwk()) is not DUT");
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_S2_UNAUTH,
		    "zwave_s2_highest() is not ZWAVE_SEC_S2_UNAUTH");

	/* In a network, SmartStart sends one Included Node Information instead. */
	zwave_mac_set_promiscuous(&ctl.mac, true);
	ctl.log_len = 0;
	err = zwave_app_smart_start();
	TEST_ASSERT(err == 0, "zwave_app_smart_start failed (err %d)", err);
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl.mac, false);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x21}, 1) != NULL, "no Explore Frame");
	TEST_ASSERT(find_explore(0x27) == NULL, "Prime while included");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("smart_start");
}

/** A failed S2 bootstrapping after SmartStart: leave and return to SmartStart (4.5.4.3.6). */
static void test_smart_start_failed(void)
{
	TEST_START("smart_start_failed");
	before();

	smart_start_include(smart_start_begin());
	CTL_SEND(0x9F, 0x04);
	zwave_mac_set_promiscuous(&ctl.mac, true);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x04); /* not requested: KEX Fail */
	k_sleep(K_SECONDS(2));
	zwave_mac_set_promiscuous(&ctl.mac, false);
	TEST_ASSERT(zwave_nwk_node_id(zwave_app_nwk()) == 0, "still included");
	TEST_ASSERT(find_explore(0x27) != NULL, "not back in SmartStart");
	zwave_nwk_smart_start_stop(zwave_app_nwk());

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("smart_start_failed");
}

/** A SmartStart inclusion that stops after Assign IDs: leave and return to it (4.5.4.3.6). */
static void test_smart_start_interrupted(void)
{
	TEST_START("smart_start_interrupted");
	before();

	assign_ids(smart_start_begin());
	zwave_mac_set_promiscuous(&ctl.mac, true);
	ctl.log_len = 0;
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS));
	k_sleep(S2_TB1);
	k_sleep(K_SECONDS(2));
	k_sleep(SETTLE);
	zwave_mac_set_promiscuous(&ctl.mac, false);
	TEST_ASSERT(zwave_nwk_node_id(zwave_app_nwk()) == 0, "still included");
	TEST_ASSERT(find_explore(0x27) != NULL, "not back in SmartStart");
	zwave_nwk_smart_start_stop(zwave_app_nwk());

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("smart_start_interrupted");
}

/** A classic one that stops there: in the network after a reboot too, and S2 may start. */
static void test_inclusion_interrupted(void)
{
	int err;
	TEST_START("inclusion_interrupted");
	before();

	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	err = zwave_app_learn_mode(true);
	TEST_ASSERT(err == 0, "zwave_app_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	assign_ids(zwave_nwk_home_id(zwave_app_nwk()));
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS));
	CTL_SEND(0x9F, 0x04);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x9F, 0x05}, 2) != NULL, "S2 not started");
	reboot();
	TEST_ASSERT(zwave_nwk_node_id(zwave_app_nwk()) == DUT, "network forgotten");
	TEST_ASSERT(zwave_nwk_home_id(zwave_app_nwk()) == HOME_ID,
		    "zwave_nwk_home_id(zwave_app_nwk()) is not HOME_ID");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("inclusion_interrupted");
}

/** A bootstrapping command at the wrong Security Class gets KEX Fail AUTH (5046 4.2.6.6.5). */
static void test_s2_kex_wrong_class(void)
{
	TEST_START("s2_kex_wrong_class");
	before();

	zwave_s2_included();
	CTL_SEND(0x9F, 0x04);
	CTL_SEND(0x9F, 0x06, 0x00, 0x02, 0x01, 0x01);
	/* Network Key Report sent non-securely instead of with the temporary key. */
	CTL_SEND(0x9F, 0x0A, 0x01, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16);
	EXPECT(&ctl, 0x9F, 0x07, 0x07);
	TEST_ASSERT(zwave_s2_highest() == ZWAVE_SEC_NONE,
		    "zwave_s2_highest() is not ZWAVE_SEC_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_kex_wrong_class");
}

/** Network Layer Security: state, then network commands only S2 encrypted (5046 4.2.7). */
static void test_s2_nls(void)
{
	TEST_START("s2_nls");
	before();

	const struct zwave_nwk_route *r;

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11); /* NLS State Get */
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x01);

	/* Before NLS, an Assign Return Route works non-securely. */
	CTL_SEND(0x01, 0x0C, CTL, 0x01, OTHER, 0, 0, 0, 0x10);
	TEST_ASSERT(zwave_nwk_return_route(zwave_app_nwk(), CTL, 0) != NULL,
		    "zwave_nwk_return_route(zwave_app_nwk(), CTL, 0) is NULL");

	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x13, 0x01); /* NLS State Set: enable */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x03);

	/* Now non-securely it is ignored, S2 encrypted it works. */
	CTL_SEND(0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0, 0x10);
	TEST_ASSERT(zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) == NULL,
		    "zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) is not NULL");
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0, 0x10);
	r = zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0);
	TEST_ASSERT(r != NULL, "r is NULL");
	TEST_ASSERT(r->repeaters[0] == CTL, "r->repeaters[0] is %lld, not CTL",
		    (long long)(r->repeaters[0]));

	/* Answers to encrypted network commands are encrypted. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x01, 0x05); /* Get Nodes In Range */
	{
		uint8_t pt[ZWAVE_RADIO_MAX_FRAME_SIZE];

		TEST_ASSERT(cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) == 3 + 29 + 1,
			    "cs_decrypt(ZWAVE_SEC_S2_UNAUTH, pt) is not 3 + 29 + 1");
		TEST_ASSERT(pt[0] == 0x01, "pt[0] is %lld, not 0x01", (long long)(pt[0]));
		TEST_ASSERT(pt[1] == 0x06, "pt[1] is %lld, not 0x06", (long long)(pt[1]));
	}
	CTL_SEND(0x01, 0x05);
	EXPECT_NONE(&ctl, 0x01, 0x06);

	/* Node Information stays non-secure. */
	CTL_SEND(0x01, 0x02);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x01, 0x01}, 2) != NULL,
		    "find(&ctl, (const uint8_t[]){0x01, 0x01}, 2) is NULL");

	/* NLS stays enabled across a reboot and cannot be disabled. */
	reboot();
	CTL_SEND(0x01, 0x05);
	EXPECT_NONE(&ctl, 0x01, 0x06);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_nls");
}

/** NLS State Set in a Supervision Get: its status (5046 clause 4.2.7.11). */
static void test_s2_nls_supervised(void)
{
	TEST_START("s2_nls_supervised");
	before();

	s2_bootstrap();
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x01, 0x03, 0x9F, 0x13, 0x01);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x01, 0xFF, 0x00);
	/* Reserved: refused, and NLS stays on. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x02, 0x03, 0x9F, 0x13, 0x00);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x02, 0x02, 0x00);
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x11);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x9F, 0x12, 0x03);

	/* A covered network command, supervised: Assign Return Route. */
	CS_SEND(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x01, 0x03, 0x09, 0x01, 0x0C, OTHER, 0x01, CTL, 0, 0, 0,
		0x10);
	CS_EXPECT(ZWAVE_SEC_S2_UNAUTH, 0x6C, 0x02, 0x03, 0xFF, 0x00);
	TEST_ASSERT(zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) != NULL,
		    "zwave_nwk_return_route(zwave_app_nwk(), OTHER, 0) is NULL");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("s2_nls_supervised");
}

/** Firmware Update Meta Data. */
#define FW_CC        0x7A
/** Data bytes per Update Report in the tests: a report fits one frame. */
#define FW_FRAGMENT  40
/** Bytes of firmware in the test image. */
#define FW_BODY      130
/** The repeat interval of Update Get, and a bit. */
#define FW_RETRY     K_MSEC(10100)
/** The time after which a transfer is given up, and a retry interval. */
#define FW_GIVE_UP   K_SECONDS(131)
/** The time to the reboot, and a bit. */
#define FW_REBOOT    K_MSEC(1200)
/** WaitTime of a successful Status Report. */
#define FW_WAIT      CONFIG_ZWAVE_APP_FIRMWARE_UPDATE_WAIT_TIME
/** The upload slot. */
#define FW_SLOT      PARTITION_ID(slot1_partition)
/** The running slot. */
#define FW_RUN_SLOT  PARTITION_ID(slot0_partition)
/** MCUboot writes its magic at the end of a slot. */
#define FW_MAGIC_LEN 16

/** An MCUboot image: header, firmware, protected TLVs, and the start of the others. */
static struct fw_image {
	struct image_header hdr;
	uint8_t body[FW_BODY];
	struct image_tlv_info prot;
	/** One the node has to skip. */
	struct image_tlv other;
	uint8_t other_data[3];
	struct image_tlv id;
	uint8_t id_data[ZWAVE_FW_TLV_LEN];
	struct image_tlv_info tlvs;
} __packed fw_img;

/** Reports that carry @ref fw_img. */
#define FW_REPORTS DIV_ROUND_UP(sizeof(fw_img), FW_FRAGMENT)

/** Reboots the node under test asked for. */
static int reboots;
static K_THREAD_STACK_DEFINE(workq_stack, 4096);

/** Instead of rebooting, end the work queue's thread. */
FUNC_NORETURN void __wrap_sys_reboot(int type)
{
	ARG_UNUSED(type);

	reboots++;
	k_thread_abort(k_current_get());
	CODE_UNREACHABLE;
}

/** Wait for the reboot, and start the work queue again. */
static void expect_reboot(void)
{
	reboots = 0;
	k_sleep(FW_REBOOT);
	TEST_ASSERT(reboots == 1, "no reboot");
	memset(&zwave_app_workq, 0, sizeof(zwave_app_workq));
	k_work_queue_start(&zwave_app_workq, workq_stack, K_THREAD_STACK_SIZEOF(workq_stack),
			   CONFIG_ZWAVE_APP_THREAD_PRIORITY, NULL);
}

/** Make a good image, and nothing in the upload slot. */
static void fw_img_init(void)
{
	const struct flash_area *fa;

	memset(&fw_img, 0, sizeof(fw_img));
	fw_img.hdr.ih_magic = IMAGE_MAGIC;
	fw_img.hdr.ih_hdr_size = sizeof(fw_img.hdr);
	fw_img.hdr.ih_img_size = FW_BODY;
	fw_img.hdr.ih_protect_tlv_size =
		offsetof(struct fw_image, tlvs) - offsetof(struct fw_image, prot);
	for (size_t i = 0; i < FW_BODY; i++) {
		fw_img.body[i] = i * 7;
	}
	fw_img.prot.it_magic = IMAGE_TLV_PROT_INFO_MAGIC;
	fw_img.prot.it_tlv_tot = fw_img.hdr.ih_protect_tlv_size;
	fw_img.other.it_type = IMAGE_TLV_SEC_CNT;
	fw_img.other.it_len = sizeof(fw_img.other_data);
	fw_img.id.it_type = ZWAVE_FW_TLV_ID;
	fw_img.id.it_len = sizeof(fw_img.id_data);
	sys_put_be16(info.manufacturer_id, &fw_img.id_data[0]);
	sys_put_be16(info.firmware_id, &fw_img.id_data[2]);
	fw_img.tlvs.it_magic = IMAGE_TLV_INFO_MAGIC;

	TEST_ASSERT(flash_area_open(FW_SLOT, &fa) == 0, "flash_area_open(FW_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_erase(fa, 0, fa->fa_size) == 0,
		    "flash_area_erase(fa, 0, fa->fa_size) is not 0");
	flash_area_close(fa);
}

/** Request Get of version @p len for @ref fw_img; expect this status. */
static void fw_request(uint8_t len, bool delayed, uint8_t status)
{
	uint16_t crc = crc16_itu_t(TS_FCS_INIT, (const uint8_t *)&fw_img, sizeof(fw_img));
	const uint8_t cmd[] = {FW_CC,      0x03, 0x12, 0x34,        0x56,    0x78, crc >> 8,
			       crc & 0xFF, 0,    0,    FW_FRAGMENT, delayed, 3};

	send_from(&ctl, DUT, cmd, len);
	EXPECT(&ctl, FW_CC, 0x04, status, 0x00);
}

/** Send report @p n of @ref fw_img, its checksum changed by @p crc_error. */
static void fw_report(uint16_t n, uint16_t crc_error)
{
	uint8_t f[4 + FW_FRAGMENT + 2] = {FW_CC, 0x06};
	size_t off = (n - 1) * FW_FRAGMENT;
	uint8_t len = MIN(FW_FRAGMENT, sizeof(fw_img) - off);
	bool last = off + len == sizeof(fw_img);

	sys_put_be16(n | (last ? BIT(15) : 0), &f[2]);
	memcpy(&f[4], (const uint8_t *)&fw_img + off, len);
	sys_put_be16(crc16_itu_t(TS_FCS_INIT, f, 4 + len) ^ crc_error, &f[4 + len]);
	send_from(&ctl, DUT, f, 4 + len + 2);
}

/** Answer every Update Get; expect this status at the end. */
static void fw_transfer(uint8_t status)
{
	uint8_t wait = status == 0xFF ? FW_WAIT : 0;

	for (uint16_t n = 1; n <= FW_REPORTS; n++) {
		EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, n);
		fw_report(n, 0);
	}
	EXPECT(&ctl, FW_CC, 0x07, status, 0x00, wait);
}

/** The upload slot holds @ref fw_img. */
static void fw_check_stored(void)
{
	static uint8_t buf[sizeof(fw_img)];
	const struct flash_area *fa;

	TEST_ASSERT(flash_area_open(FW_SLOT, &fa) == 0, "flash_area_open(FW_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_read(fa, boot_get_image_start_offset(FW_SLOT), buf, sizeof(buf)) ==
			    0,
		    "flash_area_read(...) is not 0");
	TEST_ASSERT(memcmp(buf, &fw_img, sizeof(buf)) == 0, "buf differs from &fw_img");
	flash_area_close(fa);
}

/** Meta data (5046 clause 3.2.22), and nothing by broadcast. */
static void test_fw_meta_data(void)
{
	TEST_START("fw_meta_data");
	before();

	static const uint8_t get[] = {FW_CC, 0x01};

	CTL_SEND(FW_CC, 0x01);
	EXPECT(&ctl, FW_CC, 0x02, 0x12, 0x34, 0x56, 0x78, 0, 0, 0xFF, 0, 0, 81, 3, 0x03);
	send_from(&ctl, ZWAVE_NODE_ID_BROADCAST, get, sizeof(get));
	EXPECT_NONE(&ctl, FW_CC);
	CTL_SEND(FW_CC, 0x0A, 0x12, 0x34, 0x56, 0x78, 0, 0, FW_FRAGMENT, 3);
	EXPECT(&ctl, FW_CC, 0x0B, 0x03, 0x00, 0x00);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_meta_data");
}

/** A good image is stored and boots next; a corrupted and a lost report are requested again. */
static void test_fw_update(void)
{
	TEST_START("fw_update");
	before();

	fw_img_init();
	fw_request(13, false, 0xFF);
	EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, 0x01);
	fw_report(1, 1);
	EXPECT_NONE(&ctl, FW_CC);
	fw_report(2, 0);
	EXPECT_NONE(&ctl, FW_CC);
	ctl.log_len = 0;
	k_sleep(FW_RETRY);
	fw_transfer(0xFF);
	fw_check_stored();
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_TEST,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_TEST");
	expect_reboot();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_update");
}

/** Version 1 controllers send neither target nor fragment size, and know two error codes. */
static void test_fw_update_v1(void)
{
	TEST_START("fw_update_v1");
	before();

	fw_img_init();
	fw_img.hdr.ih_magic = 0;
	fw_request(8, false, 0xFF);
	fw_transfer(0x01);
	fw_img_init();
	fw_request(8, false, 0xFF);
	fw_transfer(0xFF);
	expect_reboot();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_update_v1");
}

/** Activation Set for @ref fw_img, its checksum changed by @p crc_error; expect @p status. */
static void fw_activate(uint16_t crc_error, uint8_t status)
{
	uint16_t crc = crc16_itu_t(TS_FCS_INIT, (const uint8_t *)&fw_img, sizeof(fw_img));

	crc ^= crc_error;
	CTL_SEND(FW_CC, 0x08, 0x12, 0x34, 0x56, 0x78, crc >> 8, crc & 0xFF, 0, 3);
	EXPECT(&ctl, FW_CC, 0x09, 0x12, 0x34, 0x56, 0x78, crc >> 8, crc & 0xFF, 0, status, 3);
}

/** Delayed activation: only the right Activation Set boots the image. */
static void test_fw_activation(void)
{
	TEST_START("fw_activation");
	before();

	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");

	fw_activate(1, 0x00);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");
	fw_activate(0, 0xFF);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_TEST,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_TEST");
	expect_reboot();

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_activation");
}

/** Reboot, back in the network: the tests start it without storing that. */
static void fw_reboot(void)
{
	int err;
	reboot();
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
}

/** An image waits for its activation over a reboot, but only while it may be activated. */
static void test_fw_activation_after_reboot(void)
{
	int err;
	TEST_START("fw_activation_after_reboot");
	before();

	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	fw_reboot();
	fw_activate(1, 0x00);
	fw_activate(0, 0xFF);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_TEST,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_TEST");
	expect_reboot();
	/* Activated once, it is not offered again. */
	fw_reboot();
	fw_activate(0, 0x00);

	/* A new transfer overwrites it. */
	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	fw_request(13, true, 0xFF);
	fw_reboot();
	fw_activate(0, 0x00);

	/* Leaving the network forgets it. */
	fw_img_init();
	fw_request(13, true, 0xFF);
	fw_transfer(0xFD);
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	fw_reboot();
	fw_activate(0, 0x00);
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_activation_after_reboot");
}

/** Requests the node must reject. */
static void test_fw_request_rejected(void)
{
	TEST_START("fw_request_rejected");
	before();

	static const uint8_t busy[] = {FW_CC, 0x03, 0x12, 0x34,        0x56, 0x78, 0,
				       0,     0,    0,    FW_FRAGMENT, 0,    3};
	static const uint8_t erased[FW_MAGIC_LEN] = {[0 ... FW_MAGIC_LEN - 1] = 0xFF};
	uint8_t magic[FW_MAGIC_LEN];
	const struct flash_area *fa;

	fw_img_init();
	CTL_SEND(FW_CC, 0x03, 0x12, 0x35, 0x56, 0x78, 0, 0, 0, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x00, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x79, 0, 0, 0, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x00, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 1, 0, FW_FRAGMENT, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x03, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0, 82, 0, 3);
	EXPECT(&ctl, FW_CC, 0x04, 0x02, 0x00);
	CTL_SEND(FW_CC, 0x03, 0x12, 0x34, 0x56, 0x78, 0, 0, 0, 0, FW_FRAGMENT, 0, 4);
	EXPECT(&ctl, FW_CC, 0x04, 0x04, 0x00);
	EXPECT_NONE(&ctl, FW_CC, 0x05);

	/* Another node may not disturb a transfer. */
	fw_request(13, false, 0xFF);
	send_from(&other, DUT, busy, sizeof(busy));
	EXPECT(&other, FW_CC, 0x04, 0x05, 0x00);
	fw_transfer(0xFF);
	expect_reboot();

	/* While the running image is unconfirmed, the upload slot holds the one to revert to. */
	TEST_ASSERT(flash_area_open(FW_SLOT, &fa) == 0, "flash_area_open(FW_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_read(fa, fa->fa_size - FW_MAGIC_LEN, magic, FW_MAGIC_LEN) == 0,
		    "flash_area_read(...) is not 0");
	TEST_ASSERT(memcmp(magic, erased, FW_MAGIC_LEN) != 0, "magic differs from erased");
	flash_area_close(fa);
	TEST_ASSERT(flash_area_open(FW_RUN_SLOT, &fa) == 0,
		    "flash_area_open(FW_RUN_SLOT, &fa) is not 0");
	TEST_ASSERT(flash_area_write(fa, fa->fa_size - FW_MAGIC_LEN, magic, FW_MAGIC_LEN) == 0,
		    "flash_area_write(...) is not 0");
	fw_request(13, false, 0x03);
	TEST_ASSERT(boot_write_img_confirmed() == 0, "boot_write_img_confirmed() is not 0");
	fw_request(13, false, 0xFF);
	TEST_ASSERT(flash_area_erase(fa, 0, fa->fa_size) == 0,
		    "flash_area_erase(fa, 0, fa->fa_size) is not 0");
	flash_area_close(fa);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_request_rejected");
}

/** Images the node must not boot. */
static void test_fw_bad_image(void)
{
	TEST_START("fw_bad_image");
	before();

	/* The controller aborts by corrupting the last report's data. */
	fw_img_init();
	fw_request(13, false, 0xFF);
	fw_img.tlvs.it_magic = 0;
	fw_transfer(0x00);

	fw_img_init();
	fw_img.hdr.ih_magic = 0;
	fw_request(13, false, 0xFF);
	fw_transfer(0x06);

	fw_img_init();
	fw_img.hdr.ih_img_size = UINT32_MAX;
	fw_request(13, false, 0xFF);
	fw_transfer(0x05);

	fw_img_init();
	fw_img.other.it_len = UINT16_MAX;
	fw_request(13, false, 0xFF);
	fw_transfer(0x05);

	fw_img_init();
	fw_img.id_data[1] ^= 1;
	fw_request(13, false, 0xFF);
	fw_transfer(0x02);

	fw_img_init();
	fw_img.id_data[3] ^= 1;
	fw_request(13, false, 0xFF);
	fw_transfer(0x03);

	reboots = 0;
	k_sleep(FW_REBOOT);
	TEST_ASSERT(reboots == 0, "reboots is %lld, not 0", (long long)(reboots));
	TEST_ASSERT(mcuboot_swap_type() == BOOT_SWAP_TYPE_NONE,
		    "mcuboot_swap_type() is not BOOT_SWAP_TYPE_NONE");

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_bad_image");
}

/** A transfer that stops is given up, and leaving the network ends one. */
static void test_fw_timeout(void)
{
	int err;
	TEST_START("fw_timeout");
	before();

	fw_img_init();
	fw_request(13, false, 0xFF);
	fw_report(1, 0);
	EXPECT(&ctl, FW_CC, 0x05, 0x01, 0x00, 0x02);
	ctl.log_len = 0;
	k_sleep(FW_GIVE_UP);
	EXPECT(&ctl, FW_CC, 0x07, 0x01, 0x00, 0x00);

	fw_request(13, false, 0xFF);
	err = zwave_app_reset_locally();
	TEST_ASSERT(err == 0, "zwave_app_reset_locally failed (err %d)", err);
	ctl.log_len = 0;
	k_sleep(FW_RETRY);
	EXPECT_NONE(&ctl, FW_CC);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("fw_timeout");
}

static const struct bst_test_instance app_tests[] = {
	{.test_id = "nif", .test_main_f = test_nif},
	{.test_id = "zwave_plus_info", .test_main_f = test_zwave_plus_info},
	{.test_id = "version", .test_main_f = test_version},
	{.test_id = "manufacturer_specific", .test_main_f = test_manufacturer_specific},
	{.test_id = "binary_switch_and_basic", .test_main_f = test_binary_switch_and_basic},
	{.test_id = "lifeline_reports", .test_main_f = test_lifeline_reports},
	{.test_id = "battery", .test_main_f = test_battery},
	{.test_id = "listening_sleeping", .test_main_f = test_listening_sleeping},
	{.test_id = "multi_channel_association", .test_main_f = test_multi_channel_association},
	{.test_id = "association_set_status", .test_main_f = test_association_set_status},
	{.test_id = "association_group_info", .test_main_f = test_association_group_info},
	{.test_id = "supervision", .test_main_f = test_supervision},
	{.test_id = "supervision_nested", .test_main_f = test_supervision_nested},
	{.test_id = "indicator_status", .test_main_f = test_indicator_status},
	{.test_id = "indicator_end", .test_main_f = test_indicator_end},
	{.test_id = "indicator_reset", .test_main_f = test_indicator_reset},
	{.test_id = "indicator_identify", .test_main_f = test_indicator_identify},
	{.test_id = "powerlevel", .test_main_f = test_powerlevel},
	{.test_id = "powerlevel_long", .test_main_f = test_powerlevel_long},
	{.test_id = "device_reset_locally", .test_main_f = test_device_reset_locally},
	{.test_id = "transport_service_fcs", .test_main_f = test_transport_service_fcs},
	{.test_id = "transport_service_receive", .test_main_f = test_transport_service_receive},
	{.test_id = "transport_service_extension", .test_main_f = test_transport_service_extension},
	{.test_id = "transport_service_broadcast", .test_main_f = test_transport_service_broadcast},
	{.test_id = "transport_service_lost_segment",
	 .test_main_f = test_transport_service_lost_segment},
	{.test_id = "transport_service_lost_first",
	 .test_main_f = test_transport_service_lost_first},
	{.test_id = "transport_service_lost_last", .test_main_f = test_transport_service_lost_last},
	{.test_id = "transport_service_busy", .test_main_f = test_transport_service_busy},
	{.test_id = "transport_service_send", .test_main_f = test_transport_service_send},
	{.test_id = "transport_service_tie", .test_main_f = test_transport_service_tie},
	{.test_id = "transport_service_wait", .test_main_f = test_transport_service_wait},
	{.test_id = "storage", .test_main_f = test_storage},
	{.test_id = "s2_bootstrap", .test_main_f = test_s2_bootstrap},
	{.test_id = "s2_duplicate", .test_main_f = test_s2_duplicate},
	{.test_id = "s2_reset_locally", .test_main_f = test_s2_reset_locally},
	{.test_id = "s2_lifeline_supervised", .test_main_f = test_s2_lifeline_supervised},
	{.test_id = "s2_lifeline_controller_restart",
	 .test_main_f = test_s2_lifeline_controller_restart},
	{.test_id = "s2_lifeline_unconfirmed", .test_main_f = test_s2_lifeline_unconfirmed},
	{.test_id = "s2_kex_checks", .test_main_f = test_s2_kex_checks},
	{.test_id = "s2_two_keys", .test_main_f = test_s2_two_keys},
	{.test_id = "s2_no_keys", .test_main_f = test_s2_no_keys},
	{.test_id = "s2_kex_set_echo", .test_main_f = test_s2_kex_set_echo},
	{.test_id = "s2_kex_set_reserved", .test_main_f = test_s2_kex_set_reserved},
	{.test_id = "s2_interrupts", .test_main_f = test_s2_interrupts},
	{.test_id = "s2_timers_kex_set", .test_main_f = test_s2_timers_kex_set},
	{.test_id = "s2_timers_echo", .test_main_f = test_s2_timers_echo},
	{.test_id = "s2_timers_short", .test_main_f = test_s2_timers_short},
	{.test_id = "s2_multicast", .test_main_f = test_s2_multicast},
	{.test_id = "s2_multicast_groups", .test_main_f = test_s2_multicast_groups},
	{.test_id = "s2_multicast_forget", .test_main_f = test_s2_multicast_forget},
	{.test_id = "s2_multicast_supervised_mos", .test_main_f = test_s2_multicast_supervised_mos},
	{.test_id = "smart_start", .test_main_f = test_smart_start},
	{.test_id = "smart_start_failed", .test_main_f = test_smart_start_failed},
	{.test_id = "smart_start_interrupted", .test_main_f = test_smart_start_interrupted},
	{.test_id = "inclusion_interrupted", .test_main_f = test_inclusion_interrupted},
	{.test_id = "s2_kex_wrong_class", .test_main_f = test_s2_kex_wrong_class},
	{.test_id = "s2_nls", .test_main_f = test_s2_nls},
	{.test_id = "s2_nls_supervised", .test_main_f = test_s2_nls_supervised},
	{.test_id = "fw_meta_data", .test_main_f = test_fw_meta_data},
	{.test_id = "fw_update", .test_main_f = test_fw_update},
	{.test_id = "fw_update_v1", .test_main_f = test_fw_update_v1},
	{.test_id = "fw_activation", .test_main_f = test_fw_activation},
	{.test_id = "fw_activation_after_reboot", .test_main_f = test_fw_activation_after_reboot},
	{.test_id = "fw_request_rejected", .test_main_f = test_fw_request_rejected},
	{.test_id = "fw_bad_image", .test_main_f = test_fw_bad_image},
	{.test_id = "fw_timeout", .test_main_f = test_fw_timeout},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_app_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, app_tests);
}
