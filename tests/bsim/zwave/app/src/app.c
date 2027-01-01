/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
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

#include "app_common.h"

/** HomeID hash of @ref HOME_ID: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (G.9959 8.1.3.10). */
#define HOME_ID_HASH 0x2F

/** Long continuous beam, in ms (G.9959 8.1.3.12). */
#define BEAM_LONG_MS 1100

/** How long an FL node stays awake after communicating, with slack, in ms (5046 8.4.8). */
#define FL_AWAKE_MS 2200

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

/**
 * The siren sample: a Binary Switch and Listening Sleeping End Node on a battery. A beam wakes it,
 * it takes commands and reports its state and battery, and it sleeps again.
 */
static void test_siren(void)
{
	int err;
	TEST_START("siren");
	before();

	struct zwave_app_info fl = info;

	fl.role_type = ZWAVE_PLUS_ROLE_END_NODE_LISTENING_SLEEPING;
	fl.fl_interval_ms = ZWAVE_MAC_FL_1000MS;
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_app_init(radio_b, &fl, &cb);
	TEST_ASSERT(err == 0, "zwave_app_init failed (err %d)", err);
	err = zwave_app_start(HOME_ID, DUT);
	TEST_ASSERT(err == 0, "zwave_app_start failed (err %d)", err);
	k_msleep(FL_AWAKE_MS + 100);
	TEST_ASSERT(zwave_app_nwk()->mac.asleep, "awake");

	err = zwave_radio_tx_beam(
		radio_c, 0,
		&(struct zwave_radio_beam){.node_id = DUT, .home_id_hash = HOME_ID_HASH},
		BEAM_LONG_MS);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
	CTL_SEND(0x85, 0x01, 0x01, CTL);
	CTL_SEND(0x25, 0x01, 0xFF);
	TEST_ASSERT(switch_cb_state == 1, "switch_cb_state is %lld, not 1",
		    (long long)(switch_cb_state));
	zwave_app_battery_update(42);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x80, 0x03, 42, 0x00, 0x00);
	CTL_SEND(0x80, 0x02);
	EXPECT(&ctl, 0x80, 0x03, 42, 0x00, 0x00);
	CTL_SEND(0x01, 0x02);
	TEST_ASSERT(find(&ctl, (const uint8_t[]){0x01, 0x01, 0x1B, 0xDC}, 4) != NULL, "not FL");
	k_msleep(FL_AWAKE_MS + 100);
	TEST_ASSERT(zwave_app_nwk()->mac.asleep, "awake after communicating");

	/* Switched by hand while asleep: it wakes to report. */
	ctl.log_len = 0;
	zwave_app_switch_update(false);
	k_sleep(SETTLE);
	EXPECT(&ctl, 0x25, 0x03, 0x00, 0x00, 0x00);
	zwave_app_battery_update(100);
	err = zwave_mac_stop(&zwave_app_nwk()->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);

	harness_stop();
	ZWAVE_TEST_PASS_AND_EXIT("siren");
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

static const struct bst_test_instance app_tests[] = {
	{.test_id = "nif", .test_main_f = test_nif},
	{.test_id = "zwave_plus_info", .test_main_f = test_zwave_plus_info},
	{.test_id = "siren", .test_main_f = test_siren},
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
	BSTEST_END_MARKER,
};

struct bst_test_list *test_app_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, app_tests);
}
