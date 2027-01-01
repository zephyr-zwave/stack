/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Network layer tests after 5006 and the Network Layer Test Specification (5012).
 *
 * Radio A carries a controller scripted by the test, on a bare MAC with NodeID 1. Radios B and C
 * carry end nodes running the network layer. Links can be cut with zwave_radio_remote_block().
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include "zwave_test.h"
#include <zephyr/zwave/nwk.h>

#include "nwk_internal.h"
#include "zwave_radio_remote.h"

#include "nwk_common.h"

/** HomeID hash of @ref HOME_ID: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (G.9959 8.1.3.10). */
#define HOME_ID_HASH 0x2F

/** Long continuous beam, in ms (G.9959 8.1.3.12). */
#define BEAM_LONG_MS 1100

/** How long an FL node stays awake after communicating, with slack, in ms (5046 8.4.8). */
#define FL_AWAKE_MS 2200

/** How long 5011 3.11 keeps all channels busy, in ms. */
#define NOISE_MS 1000

/** An FL end node. */
static const struct zwave_nwk_node_info fl_info = {
	.generic = GENERIC_SWITCH,
	.specific = SPECIFIC_POWER,
	.cmd_classes = ccs,
	.cmd_classes_len = sizeof(ccs),
	.fl_interval_ms = ZWAVE_MAC_FL_1000MS,
};

/** Application frames go up, network frames do not; an end node sends application frames. */
static void test_application_frames(void)
{
	int err;
	TEST_START("application_frames");
	before();

	const uint8_t basic_set[] = {0x20, 0x01, 0xff};
	const uint8_t report[] = {0x20, 0x03, 0xff};

	TEST_ASSERT(ctl_send(NODE_C, basic_set, sizeof(basic_set), true) == 0,
		    "ctl_send(NODE_C, basic_set, sizeof(basic_set), true) is not 0");
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "app_c_count is %lld, not 1", (long long)(app_c_count));
	TEST_ASSERT(app_c.f.src == CTL, "app_c.f.src is %lld, not CTL", (long long)(app_c.f.src));
	TEST_ASSERT(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0,
		    "app_c.data differs from basic_set");

	err = zwave_nwk_send(&nwk_c, CTL, report, sizeof(report));
	TEST_ASSERT(err == 0, "zwave_nwk_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(ctl_log_len == 1, "ctl_log_len is %lld, not 1", (long long)(ctl_log_len));
	TEST_ASSERT(memcmp(ctl_log[0].data, report, sizeof(report)) == 0,
		    "ctl_log[0].data differs from report");
	err = zwave_nwk_send(&nwk_c, NODE_NONE, report, sizeof(report));
	TEST_ASSERT(err == -ETIMEDOUT, "zwave_nwk_send returned %d, not -ETIMEDOUT", err);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("application_frames");
}

/**
 * @brief Check the Incoming Routed RSSI extension of a Routed Acknowledgement that passed one
 *	  repeater (5012 clauses 3.7.4 and 3.8.4).
 *
 * @param h Its routing header.
 */
static void check_routed_rssi(const struct zwave_nwk_rhdr *h)
{
	static const uint8_t unavailable[] = {0x7F, 0x7F, 0x7F};

	TEST_ASSERT(h->ext_len == 1 + sizeof(unavailable),
		    "h->ext_len is %lld, not 1 + sizeof(unavailable)", (long long)(h->ext_len));
	TEST_ASSERT(h->ext_type == 1, "h->ext_type is %lld, not 1", (long long)(h->ext_type));
	TEST_ASSERT((int8_t)h->ext_body[0] < 0, "repeater measured %d dBm", (int8_t)h->ext_body[0]);
	TEST_ASSERT(memcmp(&h->ext_body[1], unavailable, sizeof(unavailable)) == 0,
		    "&h->ext_body[1] differs from unavailable");
}

/**
 * 5006 4.5.1.4 and Figure 4.13: node B repeats a routed frame from the controller to node C,
 * which returns a Routed Acknowledgement along the route.
 */
static void test_repeat(void)
{
	TEST_START("repeat");
	before();

	const struct zwave_nwk_rhdr h = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};
	struct zwave_nwk_rhdr ack;
	const struct logged *l = NULL;

	include_b();
	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);

	TEST_ASSERT(app_c_count == 1, "C did not get the routed frame");
	TEST_ASSERT(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0,
		    "app_c.data differs from basic_set");
	for (size_t i = 0; i < ctl_log_len; i++) {
		if (ctl_log[i].f.routed && ctl_log[i].f.src == NODE_C) {
			l = &ctl_log[i];
		}
	}
	TEST_ASSERT(l != NULL, "no Routed Acknowledgement back at the controller");
	TEST_ASSERT(l->f.dst == CTL, "l->f.dst is %lld, not CTL", (long long)(l->f.dst));
	TEST_ASSERT(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, false, &ack) > 0,
		    "zwave_nwk_rhdr_decode(...) is not above 0");
	TEST_ASSERT(ack.r_ack && ack.reply, "ack.r_ack && ack.reply is false");
	TEST_ASSERT(ack.hops == ZWAVE_NWK_HOPS_AT_SOURCE,
		    "ack.hops is %lld, not ZWAVE_NWK_HOPS_AT_SOURCE", (long long)(ack.hops));
	check_routed_rssi(&ack);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("repeat");
}

/** Channels the radio of node C finds busy once @ref free_timer expires, as a bit mask. */
static uint8_t still_busy;

/** The noise on one channel ends. */
static void free_fn(struct k_timer *timer)
{
	ARG_UNUSED(timer);

	zwave_radio_remote_set_busy(radio_c, still_busy);
}

/** Ends the noise on one channel. */
static K_TIMER_DEFINE(free_timer, free_fn, NULL);

/** 5011 3.11: with every channel busy, a broadcast goes out on the first to become free. */
static void test_ch3_cca(void)
{
	TEST_START("ch3_cca");
	before();

	const uint8_t all = BIT_MASK(ZWAVE_RADIO_MAX_CHANNELS);
	const uint8_t nop[] = {0x00, 0x00};

	after();
	start_nodes(ZWAVE_RADIO_REGION_JP);
	for (uint8_t ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS; ch++) {
		int64_t start = k_uptime_get();

		still_busy = all & ~BIT(ch);
		ctl_log_len = 0;
		zwave_radio_remote_set_busy(radio_c, all);
		k_timer_start(&free_timer, K_MSEC(NOISE_MS), K_NO_WAIT);
		TEST_ASSERT(zwave_nwk_send(&nwk_c, ZWAVE_NODE_ID_BROADCAST, nop, sizeof(nop)) == 0,
			    "channel %u", ch);
		TEST_ASSERT(k_uptime_get() - start >= NOISE_MS,
			    "k_uptime_get() - start is below NOISE_MS");
		k_sleep(SETTLE);
		TEST_ASSERT(ctl_log_len == 1, "ctl_log_len is %lld, not 1",
			    (long long)(ctl_log_len));
		TEST_ASSERT(ctl_log[0].f.channel == ch, "ctl_log[0].f.channel is %lld, not ch",
			    (long long)(ctl_log[0].f.channel));
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ch3_cca");
}

/** Channel configuration 3: classic inclusion, a routed frame and its acknowledgement. */
static void test_ch3(void)
{
	TEST_START("ch3");
	before();

	struct zwave_nwk_rhdr h = {.ch3 = true, .repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};
	struct zwave_nwk_rhdr reply;
	const struct logged *l;

	after();
	start_nodes(ZWAVE_RADIO_REGION_JP);
	ctl_channel = 0;
	ctl_rate = ZWAVE_RADIO_RATE_R3;
	include_b();

	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_log_len = 0;
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "C did not get the routed frame");
	TEST_ASSERT(memcmp(app_c.data, basic_set, sizeof(basic_set)) == 0,
		    "app_c.data differs from basic_set");
	l = ctl_find_routed(NODE_C);
	TEST_ASSERT(l != NULL, "no Routed Acknowledgement back at the controller");
	TEST_ASSERT(l->f.seq == 0, "l->f.seq is %lld, not 0", (long long)(l->f.seq));
	TEST_ASSERT(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, true, &reply) > 0,
		    "zwave_nwk_rhdr_decode(...) is not above 0");
	TEST_ASSERT(reply.r_ack && reply.reply, "reply.r_ack && reply.reply is false");
	check_routed_rssi(&reply);

	/* The repeater sends the whole beam to a node that does not answer it, then the frame. */
	h.dst_wake_up = ZWAVE_NWK_DST_WAKE_UP_FRAGMENTED;
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "no beam before the frame");
	k_msleep(ZWAVE_MAC_FRAGMENTED_BEAM_MS);
	TEST_ASSERT(app_c_count == 2, "app_c_count is %lld, not 2", (long long)(app_c_count));

	/* And a Routed Error if that one does not take it either. */
	ctl_log_len = 0;
	ctl_send_routed(NODE_NONE, &h, basic_set, sizeof(basic_set));
	k_msleep(ZWAVE_MAC_FRAGMENTED_BEAM_MS + MSEC_PER_SEC);
	l = ctl_find_routed(NODE_NONE);
	TEST_ASSERT(l != NULL, "no Routed Error");
	TEST_ASSERT(zwave_nwk_rhdr_decode(l->f.payload, l->f.payload_len, true, &reply) > 0,
		    "zwave_nwk_rhdr_decode(...) is not above 0");
	TEST_ASSERT(reply.r_err, "reply.r_err is false");
	TEST_ASSERT(reply.ext_len == 0, "reply.ext_len is %lld, not 0", (long long)(reply.ext_len));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ch3");
}

/** Send @p n NOPs from C and check that their sequence numbers go up, and from @p max to @p min. */
static void check_seq(int n, uint8_t min, uint8_t max)
{
	int err;
	int last = -1;

	for (int i = 0; i < n; i++) {
		uint8_t seq;

		ctl_log_len = 0;
		err = zwave_nwk_send_test(&nwk_c, CTL, 0, false);
		TEST_ASSERT(err == 0, "zwave_nwk_send_test failed (err %d)", err);
		TEST_ASSERT(ctl_log_len == 1, "ctl_log_len is %lld, not 1",
			    (long long)(ctl_log_len));
		seq = ctl_log[0].f.seq;
		TEST_ASSERT(last < 0 || seq == (last == max ? min : last + 1), "%u after %d", seq,
			    last);
		last = seq;
	}
}

/** G.9959 8.1.3.3.7: 1 to 15 in channel configurations 1 and 2; 8.1.3.5: 0 to 255 in 3. */
static void test_sequence_number(void)
{
	TEST_START("sequence_number");
	before();

	check_seq(17, 1, 0xF);

	after();
	start_nodes(ZWAVE_RADIO_REGION_JP);
	check_seq(257, 0, 0xFF);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("sequence_number");
}

/** 5011 3.8: a multicast reaches the application of the nodes in its mask, and no other. */
static void test_multicast(void)
{
	int err;
	TEST_START("multicast");
	before();

	static const uint8_t on[] = {0x25, 0x01, 0xFF};
	uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_C - 1)};
	struct zwave_mac_tx tx = {
		.seq = 1,
		.channel = EU_CH_R3,
		.rate = ZWAVE_RADIO_RATE_R3,
		.mcast_mask = mask,
		.payload = on,
		.payload_len = sizeof(on),
	};

	err = zwave_mac_send(&ctl, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "app_c_count is %lld, not 1", (long long)(app_c_count));
	TEST_ASSERT(memcmp(app_c.data, on, sizeof(on)) == 0, "app_c.data differs from on");

	mask[0] = BIT(NODE_B - 1);
	tx.seq++;
	err = zwave_mac_send(&ctl, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 1, "a multicast for others arrived");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("multicast");
}

/** With the channel of the last rate busy, C still reaches the controller, on the other one. */
static void test_busy_channel(void)
{
	int err;
	TEST_START("busy_channel");
	before();

	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	const struct zwave_mac_tx tx = {
		.dst = NODE_C,
		.seq = 1,
		.ack_req = true,
		.channel = EU_CH_R3,
		.rate = ZWAVE_RADIO_RATE_R3,
		.payload = nop,
		.payload_len = sizeof(nop),
	};
	const struct zwave_nwk_ehdr result = {
		.cmd = ZWAVE_NWK_EXPLORE_RESULT, .result = true, .ttl = ZWAVE_NWK_EXPLORE_TTL};
	uint8_t body[ZWAVE_NWK_RESULT_LEN] = {NODE_C, 0, 0x40};
	const struct logged *l = NULL;
	struct zwave_nwk_ehdr h;

	/* C hears the controller at R3, so answers at R3. */
	err = zwave_mac_send(&ctl, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
	zwave_radio_remote_set_busy(radio_c, BIT(EU_CH_R3));
	send_start();
	for (int i = 0; i < 40 && l == NULL; i++) {
		k_sleep(K_MSEC(50));
		l = ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &h, NULL);
	}
	TEST_ASSERT(l != NULL, "nothing sent on the free channel");
	TEST_ASSERT(memcmp(&l->f.payload[ZWAVE_NWK_EHDR_LEN], route_report, sizeof(route_report)) ==
			    0,
		    "&l->f.payload[ZWAVE_NWK_EHDR_LEN] differs from route_report");

	body[ZWAVE_NWK_RESULT_HANDLE] = l->f.seq;
	ctl_send_explore(NODE_C, 9, &result, body, sizeof(body));
	TEST_ASSERT(k_thread_join(&send_thread, K_SECONDS(4)) == 0,
		    "k_thread_join(&send_thread, K_SECONDS(4)) is not 0");
	TEST_ASSERT(send_result == 0, "send_result is %lld, not 0", (long long)(send_result));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("busy_channel");
}

/** Whether node B acknowledges a frame. */
static bool b_answers(void)
{
	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};

	return ctl_send(NODE_B, nop, sizeof(nop), true) == 0;
}

/**
 * 5006 3.3.5.2 and 5046 8.4.8: an FL node stays awake to be included and in learn mode,
 * otherwise sleeps until a beam, and does not repeat.
 */
static void test_fl_node(void)
{
	int err;
	TEST_START("fl_node");
	before();

	const struct zwave_nwk_rhdr h = {.repeaters = 1, .repeater = {NODE_B}};
	const uint8_t basic_set[] = {0x20, 0x01, 0x00};
	struct zwave_nwk_ehdr eh;

	err = zwave_mac_stop(&nwk_b.mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_nwk_init(&nwk_b, radio_b, &fl_info, &cb);
	TEST_ASSERT(err == 0, "zwave_nwk_init failed (err %d)", err);
	err = zwave_nwk_start(&nwk_b, 0, 0);
	TEST_ASSERT(err == 0, "zwave_nwk_start failed (err %d)", err);
	k_msleep(FL_AWAKE_MS);
	include_b();
	TEST_ASSERT(b_answers(), "b_answers() is false");

	/* Awake, it still does not repeat. */
	zwave_radio_remote_block(radio_a, radio_c, true);
	ctl_send_routed(NODE_C, &h, basic_set, sizeof(basic_set));
	k_sleep(SETTLE);
	TEST_ASSERT(app_c_count == 0, "an FL node repeated");
	ctl_send_explore(NODE_NONE, 1, &normal, basic_set, sizeof(basic_set));
	k_sleep(EXPLORE_SETTLE);
	TEST_ASSERT(ctl_find_explore(ZWAVE_NWK_EXPLORE_NORMAL, &eh, NULL) == NULL,
		    "an FL node repeated an Explore Frame");
	zwave_radio_remote_block(radio_a, radio_c, false);

	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(!b_answers(), "awake");
	err = zwave_radio_tx_beam(
		radio_c, 0,
		&(struct zwave_radio_beam){.node_id = NODE_B, .home_id_hash = HOME_ID_HASH},
		BEAM_LONG_MS);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
	TEST_ASSERT(b_answers(), "b_answers() is false");

	zwave_nwk_keep_awake(&nwk_b, true);
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(b_answers(), "asleep though kept awake");
	zwave_nwk_keep_awake(&nwk_b, false);
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(!b_answers(), "b_answers is true");

	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(b_answers(), "asleep in learn mode");
	err = zwave_nwk_learn_mode(&nwk_b, false);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("fl_node");
}

static const struct bst_test_instance nwk_tests[] = {
	{.test_id = "application_frames", .test_main_f = test_application_frames},
	{.test_id = "repeat", .test_main_f = test_repeat},
	{.test_id = "ch3_cca", .test_main_f = test_ch3_cca},
	{.test_id = "ch3", .test_main_f = test_ch3},
	{.test_id = "sequence_number", .test_main_f = test_sequence_number},
	{.test_id = "multicast", .test_main_f = test_multicast},
	{.test_id = "busy_channel", .test_main_f = test_busy_channel},
	{.test_id = "fl_node", .test_main_f = test_fl_node},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_nwk_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, nwk_tests);
}
