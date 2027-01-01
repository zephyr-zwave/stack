/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of inclusion and of what a node keeps.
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

/** How long a node that supports S2 only waits for KEX Get: TB1 (5046 clause 4.2.6.6.4). */
#define S2_TB1 K_SECONDS(30)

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
		/* Only Included Node Information, 0x26, is from a node that has a NodeID. */
		if (l->src == (cmd == 0x26 ? DUT : 0) && l->len > 14 && l->data[0] == 0x21 &&
		    l->data[12] == 0x01 && l->data[13] == cmd) {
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
	TEST_ASSERT(find_explore(0x26) != NULL, "no Included Node Information");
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

static const struct bst_test_instance app_inclusion_tests[] = {
	{.test_id = "storage", .test_main_f = test_storage},
	{.test_id = "smart_start", .test_main_f = test_smart_start},
	{.test_id = "smart_start_failed", .test_main_f = test_smart_start_failed},
	{.test_id = "smart_start_interrupted", .test_main_f = test_smart_start_interrupted},
	{.test_id = "inclusion_interrupted", .test_main_f = test_inclusion_interrupted},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_app_inclusion_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, app_inclusion_tests);
}
