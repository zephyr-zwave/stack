/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of beams and sleeping nodes.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>
#include "zwave_radio_remote.h"

#include "mac_common.h"

/** HomeID hash of @ref HOME_ID: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (G.9959 8.1.3.10). */
#define HOME_ID_HASH 0x2F

/** Long continuous beam, in ms (G.9959 8.1.3.12). */
#define BEAM_LONG_MS 1100

/** Beaming information of a 1000 ms FL node (G.9959 Table 8-14a). */
#define BEAM_INFO_LONG 2

/** Beaming information of an FL node in channel configuration 3 (G.9959 Table 8-14b). */
#define BEAM_INFO_FRAGMENTED 4

/** Length of a beam fragment, in ms (G.9959 8.1.3.11)... */
#define FRAGMENT_MIN_MS 110

#define FRAGMENT_MAX_MS 115

/** ...and the time from the start of one to that of the next. */
#define PERIOD_MIN_MS 190

#define PERIOD_MAX_MS 200

/** How much shorter a fragment looks to beam checks: the first needs a whole beam frame. */
#define CHECK_MS 3

/** Fragments in a whole beam, of 3000 ms. */
#define FRAGMENTS 16

/** Fragments that reach a node that checks every 900 ms, wherever its checks fall: three checks. */
#define FRAGMENTS_ENOUGH 15

/** Longest time to wake an FL node with them, in ms: two of its checks and a period. */
#define FRAGMENTED_WAKE_MS 2000

/** How long an FL node stays awake after communicating, in ms (5046 8.4.8). */
#define FL_AWAKE_MS 2000

/** Make B an FL node with this Wake Up Interval and let it fall asleep. */
static void b_sleeps_for(uint16_t interval_ms)
{
	int err;
	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_fl(&mac_b, interval_ms);
	TEST_ASSERT(err == 0, "zwave_mac_set_fl failed (err %d)", err);
	err = zwave_mac_start(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	zwave_mac_allow_sleep(&mac_b, true);
	k_msleep(FL_AWAKE_MS + SLACK_MS);
}

/** The same with an interval of 1000 ms. */
static void b_sleeps(void)
{
	b_sleeps_for(ZWAVE_MAC_FL_1000MS);
}

/** Send a frame to B; whether B acknowledged it. */
static bool b_answers(void)
{
	return send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == 0;
}

/** Send a long beam from C, then a frame from A; whether B acknowledged it. */
static bool b_answers_beam(uint8_t node_id, uint8_t hash)
{
	int err;
	err = zwave_radio_tx_beam(
		radio_c, 0, &(struct zwave_radio_beam){.node_id = node_id, .home_id_hash = hash},
		BEAM_LONG_MS);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);

	return b_answers();
}

/** G.9959 8.1.3.10 and 8.1.3.12: an FL node sleeps, and a beam for it wakes it. */
static void test_fl_beam(void)
{
	TEST_START("fl_beam");
	before();

	b_sleeps();
	TEST_ASSERT(!b_answers(), "B is awake");
	TEST_ASSERT(!b_answers_beam(NODE_NONE, HOME_ID_HASH), "woken by another node's beam");
	TEST_ASSERT(!b_answers_beam(NODE_B, HOME_ID_HASH ^ 1), "woken by another domain's beam");

	c_log_len = 0;
	TEST_ASSERT(b_answers_beam(NODE_B, HOME_ID_HASH),
		    "b_answers_beam(NODE_B, HOME_ID_HASH) is false");
	TEST_ASSERT(c_log[1].f.beam_info == BEAM_INFO_LONG,
		    "c_log[1].f.beam_info is %lld, not BEAM_INFO_LONG",
		    (long long)(c_log[1].f.beam_info));

	/* The frame keeps it awake for 2 s more. */
	k_msleep(FL_AWAKE_MS - MSEC_PER_SEC / 2);
	TEST_ASSERT(b_answers(), "b_answers() is false");
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(!b_answers(), "B did not go back to sleep");

	TEST_ASSERT(b_answers_beam(ZWAVE_NODE_ID_BROADCAST, NO_HOME_ID_HASH),
		    "b_answers_beam(ZWAVE_NODE_ID_BROADCAST, NO_HOME_ID_HASH) is false");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("fl_beam");
}

/** 5046 8.4.8: a sleeping FL node wakes to send, stays awake for 2 s, then sleeps again. */
static void test_fl_send(void)
{
	int err;
	TEST_START("fl_send");
	before();

	const struct zwave_mac_tx tx = {
		.dst = NODE_A,
		.seq = SEQ,
		.ack_req = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};

	b_sleeps();
	err = zwave_mac_send(&mac_b, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_msleep(FL_AWAKE_MS - MSEC_PER_SEC / 2);
	TEST_ASSERT(b_answers(), "b_answers() is false");
	k_msleep(FL_AWAKE_MS);
	TEST_ASSERT(!b_answers(), "b_answers is true");

	zwave_mac_allow_sleep(&mac_b, false);
	k_msleep(FL_AWAKE_MS * 2);
	TEST_ASSERT(b_answers(), "asleep though not allowed");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("fl_send");
}

/** 5046 8.4.7: a sleeping node is deaf, also to beams, until it sends or is kept awake. */
static void test_sleeping(void)
{
	int err;
	TEST_START("sleeping");
	before();

	const struct zwave_mac_tx tx = {
		.dst = NODE_A,
		.seq = SEQ,
		.ack_req = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};

	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	zwave_mac_set_sleeping(&mac_b, true);
	err = zwave_mac_start(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	zwave_mac_allow_sleep(&mac_b, true);
	k_msleep(FL_AWAKE_MS + MSEC_PER_SEC / 2);
	TEST_ASSERT(!b_answers(), "B is awake");
	TEST_ASSERT(!b_answers_beam(NODE_B, HOME_ID_HASH), "a beam woke B");

	err = zwave_mac_send(&mac_b, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	TEST_ASSERT(b_answers(), "b_answers() is false");
	k_msleep(FL_AWAKE_MS + MSEC_PER_SEC / 2);
	TEST_ASSERT(!b_answers(), "B did not go back to sleep");

	/* Kept awake, it stays so whatever it hears; a send ends it no sooner. */
	zwave_mac_allow_sleep(&mac_b, false);
	zwave_mac_allow_sleep(&mac_b, true);
	zwave_mac_stay_awake(&mac_b, 3 * FL_AWAKE_MS);
	err = zwave_mac_send(&mac_b, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_msleep(2 * FL_AWAKE_MS);
	TEST_ASSERT(b_answers(), "slept though kept awake");
	zwave_mac_stay_awake(&mac_b, 0);
	k_msleep(MSEC_PER_SEC / 2);
	TEST_ASSERT(!b_answers(), "not asleep at once");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("sleeping");
}

/** ACKs of B that C heard. */
static size_t b_acks(void)
{
	size_t n = 0;

	for (size_t i = 0; i < c_log_len; i++) {
		n += c_log[i].f.src == NODE_B && c_log[i].f.header_type == ZWAVE_MAC_HDR_ACK;
	}

	return n;
}

/** Send @ref FRAGMENTS_ENOUGH beam fragments from C to sleeping node B; how many ACKs came. */
static size_t c_fragments(uint8_t node_id, uint8_t hash)
{
	int err;
	const struct zwave_radio_beam beam = {.node_id = node_id, .home_id_hash = hash};

	c_log_len = 0;
	for (uint8_t i = 0; i < FRAGMENTS_ENOUGH; i++) {
		const k_timepoint_t next = sys_timepoint_calc(K_MSEC(PERIOD_MIN_MS));

		err = zwave_radio_tx_beam(radio_c, i % ZWAVE_RADIO_MAX_CHANNELS, &beam,
					  FRAGMENT_MIN_MS);
		TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
		k_sleep(sys_timepoint_timeout(next));
	}

	return b_acks();
}

/** 5011 3.49 and 3.61: which fragmented beams an FL node takes, and which it acknowledges. */
static void test_fl_beam_ch3(void)
{
	TEST_START("fl_beam_ch3");
	before();

	static const uint8_t no_hash[] = {0x0A, 0x4A, 0x55};

	use_ch3(ZWAVE_RADIO_REGION_JP);
	b_sleeps();
	TEST_ASSERT(!b_answers(), "B is awake");
	TEST_ASSERT(c_fragments(NODE_NONE, HOME_ID_HASH) == 0,
		    "c_fragments(NODE_NONE, HOME_ID_HASH) is not 0");
	TEST_ASSERT(!b_answers(), "woken by another node's beam");
	TEST_ASSERT(c_fragments(NODE_B, HOME_ID_HASH ^ 1) == 0,
		    "c_fragments(NODE_B, HOME_ID_HASH ^ 1) is not 0");
	TEST_ASSERT(!b_answers(), "woken by another domain's beam");

	TEST_ASSERT(c_fragments(NODE_B, HOME_ID_HASH) == 1,
		    "c_fragments(NODE_B, HOME_ID_HASH) is not 1");
	TEST_ASSERT(c_log[0].f.beam_info == BEAM_INFO_FRAGMENTED,
		    "c_log[0].f.beam_info is %lld, not BEAM_INFO_FRAGMENTED",
		    (long long)(c_log[0].f.beam_info));
	TEST_ASSERT(b_answers(), "b_answers() is false");

	ARRAY_FOR_EACH(no_hash, i) {
		k_msleep(FL_AWAKE_MS + SLACK_MS);
		TEST_ASSERT(!b_answers(), "B did not go back to sleep");
		TEST_ASSERT(c_fragments(NODE_B, no_hash[i]) == 1,
			    "c_fragments(NODE_B, no_hash[i]) is not 1");
		TEST_ASSERT(b_answers(), "b_answers() is false");
	}

	k_msleep(FL_AWAKE_MS + SLACK_MS);
	TEST_ASSERT(c_fragments(ZWAVE_NODE_ID_BROADCAST, HOME_ID_HASH) == 0,
		    "c_fragments(ZWAVE_NODE_ID_BROADCAST, HOME_ID_HASH) is not 0");
	TEST_ASSERT(b_answers(), "b_answers() is false");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("fl_beam_ch3");
}

/** 5011 3.50: the node's ACK ends a fragmented beam, and the frame follows. */
static void test_beam_ch3(void)
{
	TEST_START("beam_ch3");
	before();

	static const uint16_t intervals[] = {ZWAVE_MAC_FL_250MS, ZWAVE_MAC_FL_1000MS};

	use_ch3(ZWAVE_RADIO_REGION_KR);
	ARRAY_FOR_EACH(intervals, i) {
		int64_t start;

		b_sleeps_for(intervals[i]);
		c_log_len = 0;
		start = k_uptime_get();
		TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B,
							 .ack_req = true,
							 .wake_up_ms = intervals[i]}) == 0,
			    "send_a(...) is not 0");
		TEST_ASSERT(k_uptime_get() - start < FRAGMENTED_WAKE_MS, "took %lld ms",
			    k_uptime_get() - start);
		TEST_ASSERT(c_log_len == 3, "ACK, data and ACK, got %zu frames", c_log_len);
		TEST_ASSERT(c_log[0].f.src == NODE_B, "c_log[0].f.src is %lld, not NODE_B",
			    (long long)(c_log[0].f.src));
		TEST_ASSERT(c_log[0].f.header_type == ZWAVE_MAC_HDR_ACK,
			    "c_log[0].f.header_type is %lld, not ZWAVE_MAC_HDR_ACK",
			    (long long)(c_log[0].f.header_type));
		TEST_ASSERT(c_log[1].f.src == NODE_A, "c_log[1].f.src is %lld, not NODE_A",
			    (long long)(c_log[1].f.src));
		TEST_ASSERT(c_log[2].f.src == NODE_B, "c_log[2].f.src is %lld, not NODE_B",
			    (long long)(c_log[2].f.src));
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("beam_ch3");
}

/** Channels @ref beam_none_fn finds free, as a bit mask. */
static uint8_t free_channels;

/** Its result. */
static int beam_none_ret;

/** Send from A to a sleeping node that is not there. */
static void beam_none_fn(struct k_work *work)
{
	const struct zwave_mac_tx tx = {
		.dst = NODE_NONE,
		.seq = SEQ,
		.wake_up_ms = ZWAVE_MAC_FL_1000MS,
		.rate = ZWAVE_RADIO_RATE_R3,
	};

	ARG_UNUSED(work);

	zwave_radio_remote_set_busy(radio_a, ~free_channels);
	beam_none_ret = zwave_mac_send(&mac_a, &tx);
	zwave_radio_remote_set_busy(radio_a, 0);
}

/** Runs @ref beam_none_fn. */
static K_WORK_DEFINE(beam_none_work, beam_none_fn);

/** 5011 3.50: length, spacing and channels of the fragments of a beam nobody answers. */
static void test_beam_ch3_timing(void)
{
	int err;
	TEST_START("beam_ch3_timing");
	before();

	static const uint8_t frees[] = {BIT_MASK(ZWAVE_RADIO_MAX_CHANNELS), BIT(0), BIT(2)};
	struct zwave_radio_beam beam;
	struct k_work_sync sync;

	use_ch3(ZWAVE_RADIO_REGION_JP);
	err = zwave_radio_stop(radio_c);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	/* On all channels, then on one: a beam that did not change channels would be whole. */
	ARRAY_FOR_EACH_PTR(frees, free) {
		int64_t first = 0;
		int64_t last = 0;
		int64_t on_air = 0;
		bool on = false;
		uint8_t n = 0;

		free_channels = *free;
		k_work_submit(&beam_none_work);
		do {
			bool heard = zwave_radio_receive_beam(radio_c, NODE_NONE, &beam) == 0;
			int64_t now = k_uptime_get();

			if (heard && !on) {
				TEST_ASSERT(beam.home_id_hash == HOME_ID_HASH,
					    "beam.home_id_hash is %lld, not HOME_ID_HASH",
					    (long long)(beam.home_id_hash));
				first = n++ == 0 ? now : first;
				last = now;
			} else if (!heard && on) {
				on_air += now - last;
			}
			on = heard;
		} while (k_work_busy_get(&beam_none_work) != 0);
		k_work_cancel_sync(&beam_none_work, &sync);

		TEST_PRINT("free %x: %u fragments, %lld ms on air, %lld ms apart", *free, n,
			   on_air / n, (last - first) / (n - 1));
		TEST_ASSERT(IN_RANGE(on_air / n, FRAGMENT_MIN_MS - CHECK_MS, FRAGMENT_MAX_MS),
			    "on_air / n is out of range");
		if (*free == BIT_MASK(ZWAVE_RADIO_MAX_CHANNELS)) {
			TEST_ASSERT(n == FRAGMENTS, "n is %lld, not FRAGMENTS", (long long)(n));
			TEST_ASSERT(
				IN_RANGE((last - first) / (n - 1), PERIOD_MIN_MS, PERIOD_MAX_MS),
				"(last - first) / (n - 1) is out of range");
			/* Only the frame, sent at the first channel. */
			TEST_ASSERT(beam_none_ret == 0, "beam_none_ret is %lld, not 0",
				    (long long)(beam_none_ret));
		} else {
			TEST_ASSERT(IN_RANGE(n, FRAGMENTS / ZWAVE_RADIO_MAX_CHANNELS,
					     FRAGMENTS / ZWAVE_RADIO_MAX_CHANNELS + 1),
				    "n is out of range");
		}
	}

	free_channels = 0;
	k_work_submit(&beam_none_work);
	k_work_flush(&beam_none_work, &sync);
	TEST_ASSERT(beam_none_ret == -EBUSY, "beam_none_ret is %lld, not -EBUSY",
		    (long long)(beam_none_ret));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("beam_ch3_timing");
}

/** 5011 3.51: a continuous beam lasts 300 to 1160 ms, and the frame follows it. */
static void test_tc5011_3_51(void)
{
	int64_t start;

	TEST_START("tc5011_3_51");
	before();

	start = k_uptime_get();
	(void)send_a((struct zwave_mac_tx){.dst = NODE_NONE, .wake_up_ms = ZWAVE_MAC_FL_1000MS});
	TEST_ASSERT(c_log_len > 0, "no frame after the beam");
	start = c_log[c_log_len - 1].time_ms - start;
	TEST_ASSERT(start >= 300 && start <= 1160 + FRAME_MS + SLACK_MS, "beam of %lld ms", start);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_51");
}

/** 5011 3.62: a beam with one of the reserved HomeID hashes wakes the node too. */
static void test_tc5011_3_62(void)
{
	static const uint8_t no_hash[] = {0x0A, 0x4A, 0x55};

	TEST_START("tc5011_3_62");
	before();

	b_sleeps();
	ARRAY_FOR_EACH(no_hash, i) {
		TEST_ASSERT(b_answers_beam(NODE_B, no_hash[i]), "not woken by hash 0x%02x",
			    no_hash[i]);
		k_msleep(FL_AWAKE_MS + SLACK_MS);
	}
	TEST_ASSERT(!b_answers_beam(NODE_B, HOME_ID_HASH ^ 1), "woken by another domain's beam");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("tc5011_3_62");
}

static const struct bst_test_instance mac_beam_tests[] = {
	{.test_id = "tc5011_3_51", .test_main_f = test_tc5011_3_51},
	{.test_id = "tc5011_3_62", .test_main_f = test_tc5011_3_62},
	{.test_id = "fl_beam", .test_main_f = test_fl_beam},
	{.test_id = "fl_send", .test_main_f = test_fl_send},
	{.test_id = "sleeping", .test_main_f = test_sleeping},
	{.test_id = "fl_beam_ch3", .test_main_f = test_fl_beam_ch3},
	{.test_id = "beam_ch3", .test_main_f = test_beam_ch3},
	{.test_id = "beam_ch3_timing", .test_main_f = test_beam_ch3_timing},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_mac_beam_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, mac_beam_tests);
}
