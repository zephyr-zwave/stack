/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of adding and removing nodes.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include "zwave_test.h"
#include <zephyr/zwave/nwk.h>
#include "nwk_internal.h"
#include "zwave_radio_remote.h"

#include "nwk_common.h"

/** HomeID of another network. */
#define FOREIGN_HOME_ID 0xC0FFEE02

/** Transfer Presentation Option: NWI and exclude. */
#define TP_EXCLUDE 0x03

/** What learn mode gives direct range before it asks network wide. */
#define LEARN_CLASSIC K_MSEC(2000)

/** 5006 4.5.4.1 with 4.5.9 neighbour discovery: classic inclusion of an end node. */
static void test_classic_inclusion(void)
{
	TEST_START("classic_inclusion");
	before();

	include_b();

	after();
	ZWAVE_TEST_PASS_AND_EXIT("classic_inclusion");
}

/** 5006 4.3.2.2: a Request Node Information Frame gets the NIF, acknowledged this time. */
static void test_request_nif(void)
{
	TEST_START("request_nif");
	before();

	const uint8_t req[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_REQUEST_NODE_INFO};
	const struct logged *l;

	TEST_ASSERT(ctl_send(NODE_C, req, sizeof(req), true) == 0,
		    "ctl_send(NODE_C, req, sizeof(req), true) is not 0");
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	TEST_ASSERT(l != NULL, "l is NULL");
	TEST_ASSERT(l->f.src == NODE_C, "l->f.src is %lld, not NODE_C", (long long)(l->f.src));
	TEST_ASSERT(l->f.ack_req, "l->f.ack_req is false");
	TEST_ASSERT(l->f.payload_len == 2 + 5 + sizeof(ccs),
		    "l->f.payload_len is %lld, not 2 + 5 + sizeof(ccs)",
		    (long long)(l->f.payload_len));
	TEST_ASSERT(l->f.payload[5] == GENERIC_SWITCH,
		    "l->f.payload[5] is %lld, not GENERIC_SWITCH", (long long)(l->f.payload[5]));
	TEST_ASSERT(memcmp(&l->f.payload[7], ccs, sizeof(ccs)) == 0,
		    "&l->f.payload[7] differs from ccs");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("request_nif");
}

/** 5006 4.5.5.1: classic exclusion leaves NodeID 0 and a random HomeID. */
static void test_classic_exclusion(void)
{
	int err;
	TEST_START("classic_exclusion");
	before();

	const uint8_t tp_in[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_INCLUDE};
	const uint8_t tp_out[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_EXCLUDE};
	const uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 0, 0, 0, 0, 0};

	err = zwave_nwk_learn_mode(&nwk_c, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	ctl_log_len = 0;
	/* An included node in learn mode answers only an exclusion intent. */
	TEST_ASSERT(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_in, sizeof(tp_in), false) == 0,
		    "ctl_send(...) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_INFO) == 0, "answered an inclusion intent");
	TEST_ASSERT(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_out, sizeof(tp_out), false) == 0,
		    "ctl_send(...) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_INFO) == 1, "ctl_count(ZWAVE_CMD_NODE_INFO) is not 1");

	TEST_ASSERT(ctl_send(NODE_C, assign, sizeof(assign), true) == 0,
		    "ctl_send(NODE_C, assign, sizeof(assign), true) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(last_event_c == ZWAVE_NWK_EVT_EXCLUDED,
		    "last_event_c is %lld, not ZWAVE_NWK_EVT_EXCLUDED", (long long)(last_event_c));
	err = zwave_nwk_node_id(&nwk_c);
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);
	TEST_ASSERT(zwave_nwk_home_id(&nwk_c) >= 0xC0000000,
		    "zwave_nwk_home_id(&nwk_c) is below 0xC0000000");
	err = zwave_nwk_send(&nwk_c, CTL, ccs, sizeof(ccs));
	TEST_ASSERT(err == -ENOTCONN, "zwave_nwk_send returned %d, not -ENOTCONN", err);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("classic_exclusion");
}

/** 5006 Figure 4.30: the controller of another network excludes C, but cannot take it over. */
static void test_foreign_exclusion(void)
{
	int err;
	TEST_START("foreign_exclusion");
	before();

	uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x02};
	const struct zwave_mac_tx tx = {
		.dst = NODE_C,
		.seq = 1,
		.ack_req = true,
		.ack_home_id = HOME_ID,
		.channel = ctl_channel,
		.rate = ctl_rate,
		.payload = assign,
		.payload_len = sizeof(assign),
	};

	err = zwave_mac_set_address(&ctl, FOREIGN_HOME_ID, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(zwave_mac_send(&ctl, &tx) == -ETIMEDOUT, "acknowledged out of learn mode");

	err = zwave_nwk_learn_mode(&nwk_c, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	(void)zwave_mac_send(&ctl, &tx);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_c) == NODE_C, "taken over");
	TEST_ASSERT(zwave_nwk_home_id(&nwk_c) == HOME_ID,
		    "zwave_nwk_home_id(&nwk_c) is not HOME_ID");

	memset(&assign[ASSIGN_ID_NODE], 0, sizeof(assign) - ASSIGN_ID_NODE);
	err = zwave_mac_send(&ctl, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(last_event_c == ZWAVE_NWK_EVT_EXCLUDED,
		    "last_event_c is %lld, not ZWAVE_NWK_EVT_EXCLUDED", (long long)(last_event_c));
	err = zwave_nwk_node_id(&nwk_c);
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("foreign_exclusion");
}

/** 5006 4.3.2.3.3: Assign IDs outside learn mode, or multicast, is ignored. */
static void test_assign_id_ignored(void)
{
	TEST_START("assign_id_ignored");
	before();

	const uint8_t assign[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 7, 0x12, 0x34, 0x56, 0x78};

	TEST_ASSERT(ctl_send(NODE_C, assign, sizeof(assign), true) == 0,
		    "ctl_send(NODE_C, assign, sizeof(assign), true) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_c) == NODE_C, "zwave_nwk_node_id(&nwk_c) is not NODE_C");
	TEST_ASSERT(zwave_nwk_home_id(&nwk_c) == HOME_ID,
		    "zwave_nwk_home_id(&nwk_c) is not HOME_ID");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("assign_id_ignored");
}

/** 5012 3.20: a HomeID of 0 or a NodeID of 0 alone excludes too; a HomeID given is taken. */
static void test_half_exclusion(void)
{
	int err;
	TEST_START("half_exclusion");
	before();

	const uint8_t no_node[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, 0, 0xC0, 0xFF, 0xEE, 0x02};
	const uint8_t no_home[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0, 0, 0, 0};

	err = zwave_nwk_learn_mode(&nwk_c, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_send(NODE_C, no_node, sizeof(no_node), true) == 0,
		    "ctl_send(NODE_C, no_node, sizeof(no_node), true) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(last_event_c == ZWAVE_NWK_EVT_EXCLUDED,
		    "last_event_c is %lld, not ZWAVE_NWK_EVT_EXCLUDED", (long long)(last_event_c));
	err = zwave_nwk_node_id(&nwk_c);
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);
	TEST_ASSERT(zwave_nwk_home_id(&nwk_c) == FOREIGN_HOME_ID,
		    "zwave_nwk_home_id(&nwk_c) is not FOREIGN_HOME_ID");

	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	err = zwave_mac_set_address(&ctl, zwave_nwk_home_id(&nwk_b), CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(ctl_send(0, no_home, sizeof(no_home), true) == 0,
		    "ctl_send(0, no_home, sizeof(no_home), true) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_EXCLUDED,
		    "last_event_b is %lld, not ZWAVE_NWK_EVT_EXCLUDED", (long long)(last_event_b));
	err = zwave_nwk_node_id(&nwk_b);
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);
	TEST_ASSERT(zwave_nwk_home_id(&nwk_b) != 0,
		    "zwave_nwk_home_id(&nwk_b) is but must differ from 0");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("half_exclusion");
}

/** 5012 3.25: Transfer Presentation is not answered once Assign IDs was taken. */
static void test_presentation_included(void)
{
	int err;
	TEST_START("presentation_included");
	before();

	const uint8_t assign[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x01};
	const uint8_t tp_out[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_EXCLUDE};

	/* No Transfer Presentation before it, as in a network wide inclusion. */
	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	err = zwave_mac_set_address(&ctl, zwave_nwk_home_id(&nwk_b), CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(ctl_send(0, assign, sizeof(assign), true) == 0,
		    "ctl_send(0, assign, sizeof(assign), true) is not 0");
	err = zwave_mac_set_address(&ctl, HOME_ID, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_b) == NODE_B, "zwave_nwk_node_id(&nwk_b) is not NODE_B");
	ctl_log_len = 0;
	TEST_ASSERT(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp_out, sizeof(tp_out), false) == 0,
		    "ctl_send(...) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_INFO) == 0, "answered in the middle of an inclusion");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("presentation_included");
}

/**
 * 5012 3.55: in learn mode, a multicast Assign IDs and one with a NodeID above 232 are ignored.
 */
static void test_assign_id_invalid(void)
{
	int err;
	TEST_START("assign_id_invalid");
	before();

	uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x01};
	uint32_t random_home;

	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	random_home = zwave_nwk_home_id(&nwk_b);
	err = zwave_mac_set_address(&ctl, random_home, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);

	/* A multicast has no NodeID 0 in its mask: to all of them, then. */
	TEST_ASSERT(ctl_send(ZWAVE_NODE_ID_BROADCAST, assign, sizeof(assign), false) == 0,
		    "not sent");
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_b) == 0, "a broadcast Assign IDs was taken");
	assign[DL_PARAM] = ZWAVE_NODE_ID_MAX + 1;
	TEST_ASSERT(ctl_send(0, assign, sizeof(assign), true) == 0, "not acknowledged");
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_b) == 0, "NodeID 233 was taken");

	/* It was in learn mode all along. */
	assign[DL_PARAM] = NODE_B;
	TEST_ASSERT(ctl_send(0, assign, sizeof(assign), true) == 0, "not acknowledged");
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_b) == NODE_B, "not taken");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("assign_id_invalid");
}

/**
 * 5012 3.56, 3.57, 3.60, 3.61, 3.64: an end node ignores a multicast Find or Get Nodes in Range
 * and Request NIF, and the commands that are for controllers.
 */
static void test_group_ignored(void)
{
	int err;
	TEST_START("group_ignored");
	before();

	static const uint8_t find[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_FIND_NODES_IN_RANGE, 0x81, 0x01, 0x00, 0x02};
	static const uint8_t get[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_GET_NODES_IN_RANGE, 0x00};
	static const uint8_t request[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_REQUEST_NODE_INFO};
	/* Transfer Node Information and Range Information, and New Range Registered. */
	static const uint8_t node_info[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_NODE_INFO, 1, 5, 0xD3, 0x1C, 0, 0x10, 0x01};
	static const uint8_t range[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_RANGE_INFO, 2, 5, 1, 0x01};
	static const uint8_t registered[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NEW_RANGE_REGISTERED, 5,
					     1, 0x01};
	static const struct {
		const uint8_t *data;
		uint8_t len;
	} group[] =
		{
			{find, sizeof(find)},
			{get, sizeof(get)},
			{request, sizeof(request)},
			{registered, sizeof(registered)},
		},
	  controllers[] = {
		  {node_info, sizeof(node_info)},
		  {range, sizeof(range)},
		  {registered, sizeof(registered)},
	  };
	const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_C - 1)};

	ctl_log_len = 0;
	for (size_t i = 0; i < ARRAY_SIZE(group); i++) {
		const struct zwave_mac_tx tx = {
			.seq = i + 1,
			.channel = EU_CH_R3,
			.rate = ZWAVE_RADIO_RATE_R3,
			.mcast_mask = mask,
			.payload = group[i].data,
			.payload_len = group[i].len,
		};

		err = zwave_mac_send(&ctl, &tx);
		TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
		k_sleep(SETTLE);
		TEST_ASSERT(ctl_send(ZWAVE_NODE_ID_BROADCAST, group[i].data, group[i].len, false) ==
				    0,
			    "case %zu", i);
		k_sleep(SETTLE);
	}
	for (size_t i = 0; i < ARRAY_SIZE(controllers); i++) {
		TEST_ASSERT(ctl_send(NODE_C, controllers[i].data, controllers[i].len, true) == 0,
			    "case %zu", i);
		k_sleep(SETTLE);
	}
	TEST_ASSERT(ctl_log_len == 0, "%zu frames from the node", ctl_log_len);

	/* It hears, and answers what is for it alone. */
	TEST_ASSERT(ctl_send(NODE_C, get, sizeof(get), true) == 0, "not acknowledged");
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_RANGE_INFO) == 1, "no Range Info");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("group_ignored");
}

/** 5012 3.56: a malformed Find Nodes in Range is ignored. */
static void test_find_nodes_invalid(void)
{
	TEST_START("find_nodes_invalid");
	before();

	/* What follows the command: Speed Present and Bitmask Length, bitmask, Wake Up, rate. */
	static const struct {
		uint8_t param[5];
		uint8_t len;
		bool valid;
	} cases[] = {
		{{0x81, 0x01, 0x00, 0x02}, 4, true},
		/* Neither Wake Up Time nor Data rate. */
		{{0x01, 0x01}, 2, true},
		/* Data rate reserved. */
		{{0x81, 0x01, 0x00, 0x04}, 4, false},
		/* A Data rate without Speed Present, as our controller sends it, counts too. */
		{{0x01, 0x01, 0x00, 0x02}, 4, true},
		{{0x01, 0x01, 0x00, 0x04}, 4, false},
		/* No bitmask, then an empty one. */
		{{0x80, 0x00, 0x02}, 3, false},
		{{0x81, 0x00, 0x00, 0x02}, 4, false},
		/* Bitmask Length too long, then too short. */
		{{0x82, 0x01, 0x00, 0x02}, 4, false},
		{{0x81, 0x01, 0x01, 0x00, 0x02}, 5, false},
	};
	uint8_t cmd[DL_PARAM + sizeof(cases[0].param)] = {ZWAVE_CC_PROTOCOL,
							  ZWAVE_CMD_FIND_NODES_IN_RANGE};

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		memcpy(&cmd[DL_PARAM], cases[i].param, cases[i].len);
		ctl_log_len = 0;
		TEST_ASSERT(ctl_send(NODE_C, cmd, DL_PARAM + cases[i].len, true) == 0, "case %zu",
			    i);
		k_sleep(SETTLE);
		TEST_ASSERT(ctl_count(ZWAVE_CMD_COMMAND_COMPLETE) == cases[i].valid, "case %zu", i);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("find_nodes_invalid");
}

/** Learn mode ends on its own after CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS. */
static void test_learn_timeout(void)
{
	int err;
	TEST_START("learn_timeout");
	before();

	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS + 200));
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_LEARN_TIMEOUT,
		    "last_event_b is %lld, not ZWAVE_NWK_EVT_LEARN_TIMEOUT",
		    (long long)(last_event_b));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("learn_timeout");
}

/** 5006 Table 4.73: learn mode lasts its whole time again when started again. */
static void test_learn_restart(void)
{
	int err;
	TEST_START("learn_restart");
	before();

	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000));
	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000));
	TEST_ASSERT(last_event_b == -1, "ended at the time of the first start");
	k_sleep(K_MSEC(1200));
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_LEARN_TIMEOUT,
		    "last_event_b is %lld, not ZWAVE_NWK_EVT_LEARN_TIMEOUT",
		    (long long)(last_event_b));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("learn_restart");
}

/** Learn mode on node B and Assign IDs, @p after_ms later, with nothing after it. */
static void assign_b(uint32_t after_ms)
{
	int err;
	const uint8_t assign[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0xC0, 0xFF, 0xEE, 0x01};

	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(K_MSEC(after_ms));
	err = zwave_mac_set_address(&ctl, zwave_nwk_home_id(&nwk_b), CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(ctl_send(0, assign, sizeof(assign), true) == 0,
		    "ctl_send(0, assign, sizeof(assign), true) is not 0");
	err = zwave_mac_set_address(&ctl, HOME_ID, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_b) == NODE_B, "zwave_nwk_node_id(&nwk_b) is not NODE_B");
	TEST_ASSERT(last_event_b == -1, "last_event_b is %lld, not -1", (long long)(last_event_b));
}

/** A node that took Assign IDs is in the network, even if the controller then goes silent. */
static void test_inclusion_interrupted(void)
{
	TEST_START("inclusion_interrupted");
	before();

	/* The controller gets the whole time for the rest of the inclusion. */
	assign_b(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000);
	k_sleep(K_MSEC(CONFIG_ZWAVE_NWK_LEARN_TIMEOUT_MS - 1000));
	TEST_ASSERT(last_event_b == -1, "event %d at the time of the first start", last_event_b);
	k_sleep(K_MSEC(1200));
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_INCLUDED, "event %d", last_event_b);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("inclusion_interrupted");
}

/** The same when learn mode is ended, or started again, in the middle of an inclusion. */
static void test_inclusion_learn_again(void)
{
	int err;
	TEST_START("inclusion_learn_again");
	before();

	assign_b(0);
	err = zwave_nwk_learn_mode(&nwk_b, false);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_INCLUDED, "ended: event %d", last_event_b);

	start_nodes(ZWAVE_RADIO_REGION_EU);
	assign_b(0);
	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_INCLUDED, "again: event %d", last_event_b);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("inclusion_learn_again");
}

/** Set NWI mode in the whole network (5006 clause 4.3.2.29). */
static void set_nwi(uint8_t seq, uint8_t mode, uint8_t minutes)
{
	const uint8_t cmd[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SET_NWI_MODE, mode, minutes};

	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq, &normal, cmd, sizeof(cmd));
	k_sleep(EXPLORE_SETTLE);
}

/** 5006 4.3.2.29: NWI mode ends on command, after its Timeout, or after 5 min. */
static void test_nwi_mode(void)
{
	TEST_START("nwi_mode");
	before();

	uint8_t body[ZWAVE_NWK_EHDR_HOME_LEN + 1] = {0};
	struct zwave_nwk_ehdr sent = normal, h;
	uint8_t seq = 1;

	sent.cmd = ZWAVE_NWK_EXPLORE_INCLUSION;
	zwave_mac_set_promiscuous(&ctl, true);
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) == NULL,
		    "NWI mode off");

	set_nwi(seq++, NWI_MODE_ON, 1);
	k_sleep(K_SECONDS(50));
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) != NULL,
		    "NWI mode ended early");
	k_sleep(K_SECONDS(12));
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) == NULL,
		    "NWI mode goes on");

	/* Timeout 0 is the default of 5 minutes: read it, as waiting takes long to simulate. */
	set_nwi(seq++, NWI_MODE_ON, 0);
	TEST_ASSERT(
		IN_RANGE(k_ticks_to_ms_near64(k_work_delayable_remaining_get(&nwk_c.nwi_timeout)),
			 5 * 60 * MSEC_PER_SEC - 4 * MSEC_PER_SEC,
			 5 * 60 * MSEC_PER_SEC + 4 * MSEC_PER_SEC),
		"k_ticks_to_ms_near64(...) is out of range");
	set_nwi(seq++, NWI_MODE_OFF, 0);
	ctl_log_len = 0;
	ctl_send_explore(ZWAVE_NODE_ID_BROADCAST, seq++, &sent, body, sizeof(body));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL) == NULL,
		    "not disabled");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("nwi_mode");
}

/**
 * 5006 4.5.4.2 and 4.5.5.3: node C, out of the controller's range, joins over node B and leaves
 * the same way.
 */
static void test_network_wide(void)
{
	int err;
	TEST_START("network_wide");
	before();

	const struct zwave_nwk_rhdr via_b = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	uint8_t assign[ASSIGN_ID_LEN] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_C};
	uint32_t random_home;
	const uint8_t *dl;
	const struct logged *l;
	struct zwave_nwk_rhdr ack;
	struct zwave_nwk_ehdr h;

	/* The other way round than elsewhere: only A and C can be parted. */
	err = zwave_mac_stop(&nwk_b.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_stop(&nwk_c.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_nwk_init(&nwk_b, radio_b, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_nwk_init failed (err %d)", err);
	err = zwave_nwk_start(&nwk_b, HOME_ID, NODE_B);
	TEST_ASSERT(err == 0, "zwave_nwk_start failed (err %d)", err);
	err = zwave_nwk_init(&nwk_c, radio_c, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_nwk_init failed (err %d)", err);
	err = zwave_nwk_start(&nwk_c, 0, 0);
	TEST_ASSERT(err == 0, "zwave_nwk_start failed (err %d)", err);
	random_home = zwave_nwk_home_id(&nwk_c);

	zwave_radio_remote_block(radio_a, radio_c, true);
	set_nwi(1, NWI_MODE_ON, 0);
	zwave_mac_set_promiscuous(&ctl, true);
	ctl_log_len = 0;
	err = zwave_nwk_learn_mode(&nwk_c, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(LEARN_CLASSIC);
	k_sleep(SETTLE);

	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_INCLUSION, &h, NULL);
	TEST_ASSERT(l != NULL, "no Inclusion Request over B");
	TEST_ASSERT(l->f.home_id == random_home, "l->f.home_id is %lld, not random_home",
		    (long long)(l->f.home_id));
	TEST_ASSERT(l->f.src == 0, "l->f.src is %lld, not 0", (long long)(l->f.src));
	TEST_ASSERT(l->f.dst == ZWAVE_NODE_ID_BROADCAST,
		    "l->f.dst is %lld, not ZWAVE_NODE_ID_BROADCAST", (long long)(l->f.dst));
	TEST_ASSERT(l->f.ack_req, "l->f.ack_req is false");
	TEST_ASSERT(h.repeaters == 1, "h.repeaters is %lld, not 1", (long long)(h.repeaters));
	TEST_ASSERT(h.repeater[0] == NODE_B, "h.repeater[0] is %lld, not NODE_B",
		    (long long)(h.repeater[0]));
	TEST_ASSERT(sys_get_be32(&l->f.payload[ZWAVE_NWK_EHDR_LEN]) == HOME_ID, "network not told");
	dl = &l->f.payload[ZWAVE_NWK_EHDR_LEN + ZWAVE_NWK_EHDR_HOME_LEN];
	TEST_ASSERT(dl[DL_CMD] == ZWAVE_CMD_NODE_INFO,
		    "dl[DL_CMD] is %lld, not ZWAVE_CMD_NODE_INFO", (long long)(dl[DL_CMD]));

	/* Assign IDs over B on the random HomeID, acknowledged on the new one. */
	ctl_log_len = 0;
	sys_put_be32(HOME_ID, &assign[ASSIGN_ID_HOME]);
	err = zwave_mac_set_address(&ctl, random_home, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	ctl_send_routed(ZWAVE_NODE_ID_UNINIT, &via_b, assign, sizeof(assign));
	err = zwave_mac_set_address(&ctl, HOME_ID, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_c) == NODE_C, "zwave_nwk_node_id(&nwk_c) is not NODE_C");
	TEST_ASSERT(zwave_nwk_home_id(&nwk_c) == HOME_ID,
		    "zwave_nwk_home_id(&nwk_c) is not HOME_ID");
	l = ctl_find_routed(ZWAVE_NODE_ID_UNINIT);
	TEST_ASSERT(l != NULL, "Assign IDs not acknowledged");
	TEST_ASSERT(l->f.home_id == HOME_ID, "l->f.home_id is %lld, not HOME_ID",
		    (long long)(l->f.home_id));
	TEST_ASSERT(l->f.dst == CTL, "l->f.dst is %lld, not CTL", (long long)(l->f.dst));
	TEST_ASSERT(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, false, &ack) > 0,
		    "zwave_nwk_rhdr_decode(...) is not above 0");
	TEST_ASSERT(ack.r_ack && ack.reply, "ack.r_ack && ack.reply is false");
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &via_b, nop, sizeof(nop));
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_find_routed(NODE_C) != NULL, "not reached as a member");

	/* Out again: an Exclude Request instead of the NIF, answered with Assign IDs of 0. */
	(void)zwave_nwk_learn_mode(&nwk_c, false);
	ctl_log_len = 0;
	last_event_c = -1;
	err = zwave_nwk_learn_mode(&nwk_c, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(LEARN_CLASSIC);
	k_sleep(SETTLE);
	l = ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL);
	TEST_ASSERT(l != NULL, "no Exclude Request over B");
	TEST_ASSERT(l->f.src == NODE_C, "l->f.src is %lld, not NODE_C", (long long)(l->f.src));
	TEST_ASSERT(l->f.dst == ZWAVE_NODE_ID_BROADCAST,
		    "l->f.dst is %lld, not ZWAVE_NODE_ID_BROADCAST", (long long)(l->f.dst));
	TEST_ASSERT(
		l->f.payload[ZWAVE_NWK_EHDR_LEN + DL_CMD] == ZWAVE_CMD_EXCLUDE_REQUEST,
		"l->f.payload[ZWAVE_NWK_EHDR_LEN + DL_CMD] is %lld, not ZWAVE_CMD_EXCLUDE_REQUEST",
		(long long)(l->f.payload[ZWAVE_NWK_EHDR_LEN + DL_CMD]));

	ctl_log_len = 0;
	memset(&assign[ASSIGN_ID_NODE], 0, sizeof(assign) - ASSIGN_ID_NODE);
	ctl_send_routed(NODE_C, &via_b, assign, sizeof(assign));
	k_sleep(SETTLE);
	TEST_ASSERT(last_event_c == ZWAVE_NWK_EVT_EXCLUDED,
		    "last_event_c is %lld, not ZWAVE_NWK_EVT_EXCLUDED", (long long)(last_event_c));
	err = zwave_nwk_node_id(&nwk_c);
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);
	l = ctl_find_routed(NODE_C);
	TEST_ASSERT(l != NULL, "exclusion not acknowledged");
	TEST_ASSERT(l->f.home_id == HOME_ID, "l->f.home_id is %lld, not HOME_ID",
		    (long long)(l->f.home_id));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("network_wide");
}

static const struct bst_test_instance nwk_inclusion_tests[] = {
	{.test_id = "classic_inclusion", .test_main_f = test_classic_inclusion},
	{.test_id = "request_nif", .test_main_f = test_request_nif},
	{.test_id = "classic_exclusion", .test_main_f = test_classic_exclusion},
	{.test_id = "foreign_exclusion", .test_main_f = test_foreign_exclusion},
	{.test_id = "assign_id_ignored", .test_main_f = test_assign_id_ignored},
	{.test_id = "half_exclusion", .test_main_f = test_half_exclusion},
	{.test_id = "presentation_included", .test_main_f = test_presentation_included},
	{.test_id = "find_nodes_invalid", .test_main_f = test_find_nodes_invalid},
	{.test_id = "assign_id_invalid", .test_main_f = test_assign_id_invalid},
	{.test_id = "group_ignored", .test_main_f = test_group_ignored},
	{.test_id = "learn_timeout", .test_main_f = test_learn_timeout},
	{.test_id = "learn_restart", .test_main_f = test_learn_restart},
	{.test_id = "inclusion_interrupted", .test_main_f = test_inclusion_interrupted},
	{.test_id = "inclusion_learn_again", .test_main_f = test_inclusion_learn_again},
	{.test_id = "nwi_mode", .test_main_f = test_nwi_mode},
	{.test_id = "network_wide", .test_main_f = test_network_wide},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_nwk_inclusion_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, nwk_inclusion_tests);
}
