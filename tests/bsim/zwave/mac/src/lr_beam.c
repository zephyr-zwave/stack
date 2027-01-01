/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of Long Range beams.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>
#include "zwave_radio_remote.h"

#include "lr_common.h"

/** HomeID hash of it: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (5009 6.3.6.4). */
#define HOME_ID_HASH 0x2F

/** Length of a beam fragment, in ms (5009 6.3.7), and time from one to the next. */
#define FRAGMENT_MIN_MS 110

#define FRAGMENT_MAX_MS 115

#define PERIOD_MIN_MS 190

#define PERIOD_MAX_MS 200

/** How much shorter a fragment looks to beam checks: the first needs a whole beam frame. */
#define CHECK_MS 3

/** Fragments in a whole beam, of 3000 ms. */
#define FRAGMENTS 16

/** How long an FL node stays awake after communicating, in ms. */
#define FL_AWAKE_MS 2000

/** Put B to sleep as an FL node. */
static void b_sleeps(void)
{
	int err;
	err = zwave_mac_stop(&lr_mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_fl(&lr_mac_b, ZWAVE_MAC_FL_1000MS);
	TEST_ASSERT(err == 0, "zwave_mac_set_fl failed (err %d)", err);
	err = zwave_mac_start(&lr_mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	zwave_mac_allow_sleep(&lr_mac_b, true);
	k_msleep(FL_AWAKE_MS + SLACK_MS);
	lr_c_log_len = 0;
}

/** Send a whole fragmented beam from C to sleeping node B; how many frames came. */
static size_t c_fragments(uint16_t node_id, uint8_t hash)
{
	int err;
	const struct zwave_radio_beam beam = {.node_id = node_id, .home_id_hash = hash};

	lr_c_log_len = 0;
	for (uint8_t i = 0; i < FRAGMENTS - 1; i++) {
		const k_timepoint_t next = sys_timepoint_calc(K_MSEC(PERIOD_MIN_MS));

		err = zwave_radio_tx_beam(radio_c, i % CHANNELS, &beam, FRAGMENT_MIN_MS);
		TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
		k_sleep(sys_timepoint_timeout(next));
	}

	return lr_c_log_len;
}

/** 5007 3.34: the beams an FL node takes and acknowledges. */
static void test_lr_fl_beam(void)
{
	TEST_START("lr_fl_beam");
	lr_before();

	b_sleeps();
	TEST_ASSERT(lr_send_a(NODE_B) == -ETIMEDOUT, "B is awake");
	TEST_ASSERT(c_fragments(NODE_NONE, HOME_ID_HASH) == 0,
		    "c_fragments(NODE_NONE, HOME_ID_HASH) is not 0");
	TEST_ASSERT(c_fragments(NODE_B, HOME_ID_HASH ^ 1) == 0,
		    "c_fragments(NODE_B, HOME_ID_HASH ^ 1) is not 0");
	/* That of a classic beam without a hash is like any other here. */
	TEST_ASSERT(c_fragments(NODE_B, 0x55) == 0, "c_fragments(NODE_B, 0x55) is not 0");
	TEST_ASSERT(c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) == 0,
		    "c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) is not 0");
	TEST_ASSERT(lr_send_a(NODE_B) == -ETIMEDOUT, "B woke up");

	zwave_mac_set_lr_fl_broadcast(&lr_mac_b, true);
	TEST_ASSERT(c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) == 1,
		    "c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) is not 1");
	TEST_ASSERT(lr_send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");
	b_sleeps();
	TEST_ASSERT(c_fragments(NODE_B, HOME_ID_HASH) == 1,
		    "c_fragments(NODE_B, HOME_ID_HASH) is not 1");
	TEST_ASSERT(lr_c_log[0].f.header_type == ZWAVE_MAC_HDR_ACK,
		    "c_log[0].f.header_type is %lld, not ZWAVE_MAC_HDR_ACK",
		    (long long)(lr_c_log[0].f.header_type));
	TEST_ASSERT(lr_c_log[0].f.src == NODE_B, "c_log[0].f.src is %lld, not NODE_B",
		    (long long)(lr_c_log[0].f.src));
	TEST_ASSERT(lr_c_log[0].f.dst == ZWAVE_NODE_ID_CONTROLLER,
		    "c_log[0].f.dst is %lld, not ZWAVE_NODE_ID_CONTROLLER",
		    (long long)(lr_c_log[0].f.dst));
	TEST_ASSERT(lr_c_log[0].f.acked_rssi_dbm == ZWAVE_MAC_DBM_UNKNOWN,
		    "c_log[0].f.acked_rssi_dbm is %lld, not ZWAVE_MAC_DBM_UNKNOWN",
		    (long long)(lr_c_log[0].f.acked_rssi_dbm));
	TEST_ASSERT(lr_send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_fl_beam");
}

/** 5007 3.27: the ACK of B ends the beam of a controller on either channel; the frame follows. */
static void test_lr_beam(void)
{
	TEST_START("lr_beam");
	lr_before();

	static const enum zwave_radio_region regions[] = {ZWAVE_RADIO_REGION_US_LR_A,
							  ZWAVE_RADIO_REGION_US_LR_B};

	ARRAY_FOR_EACH(regions, i) {
		int64_t start;

		use_regions(regions[i], ZWAVE_RADIO_REGION_US_LR);
		b_sleeps();
		start = k_uptime_get();
		TEST_ASSERT(send(&lr_mac_a,
				 (struct zwave_mac_tx){.dst = NODE_B,
						       .ack_req = true,
						       .wake_up_ms = ZWAVE_MAC_FL_1000MS}) == 0,
			    "send(...) is not 0");
		TEST_ASSERT(k_uptime_get() - start < FL_AWAKE_MS, "%lld ms",
			    k_uptime_get() - start);
		TEST_ASSERT(lr_c_log_len == 3, "ACK, data and ACK, got %zu frames", lr_c_log_len);
		TEST_ASSERT(lr_c_log[0].f.src == NODE_B, "c_log[0].f.src is %lld, not NODE_B",
			    (long long)(lr_c_log[0].f.src));
		TEST_ASSERT(lr_c_log[0].f.header_type == ZWAVE_MAC_HDR_ACK,
			    "c_log[0].f.header_type is %lld, not ZWAVE_MAC_HDR_ACK",
			    (long long)(lr_c_log[0].f.header_type));
		TEST_ASSERT(lr_c_log[1].f.src == ZWAVE_NODE_ID_CONTROLLER,
			    "c_log[1].f.src is %lld, not ZWAVE_NODE_ID_CONTROLLER",
			    (long long)(lr_c_log[1].f.src));
		TEST_ASSERT(lr_c_log[1].f.channel == i, "c_log[1].f.channel is %lld, not i",
			    (long long)(lr_c_log[1].f.channel));
		TEST_ASSERT(lr_c_log[2].f.src == NODE_B, "c_log[2].f.src is %lld, not NODE_B",
			    (long long)(lr_c_log[2].f.src));
	}

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_beam");
}

/** Send from A to a sleeping node that is not there. */
static void beam_none_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	(void)send(&lr_mac_a,
		   (struct zwave_mac_tx){.dst = NODE_NONE, .wake_up_ms = ZWAVE_MAC_FL_1000MS});
}

/** Runs @ref beam_none_fn. */
static K_WORK_DEFINE(beam_none_work, beam_none_fn);

/** 5007 3.26 and 3.27: contents, length, spacing and channels of an unanswered beam. */
static void test_lr_beam_timing(void)
{
	int err;
	TEST_START("lr_beam_timing");
	lr_before();

	struct zwave_radio_beam beam;
	struct k_work_sync sync;
	int64_t first = 0;
	int64_t last = 0;
	int64_t on_air = 0;
	bool on = false;
	uint8_t n = 0;

	err = zwave_radio_stop(radio_c);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	k_work_submit(&beam_none_work);
	do {
		bool heard = zwave_radio_receive_beam(radio_c, NODE_NONE, &beam) == 0;
		int64_t now = k_uptime_get();

		if (heard && !on) {
			TEST_ASSERT(beam.home_id_hash == HOME_ID_HASH,
				    "beam.home_id_hash is %lld, not HOME_ID_HASH",
				    (long long)(beam.home_id_hash));
			/* 0 dBm is between the codes 1 and 2 (5009 Table 6.31). */
			TEST_ASSERT(beam.tx_power == 1, "beam.tx_power is %lld, not 1",
				    (long long)(beam.tx_power));
			TEST_ASSERT(beam.channel == n % CHANNELS,
				    "beam.channel is %lld, not n %% CHANNELS",
				    (long long)(beam.channel));
			first = n++ == 0 ? now : first;
			last = now;
		} else if (!heard && on) {
			on_air += now - last;
		}
		on = heard;
	} while (k_work_busy_get(&beam_none_work) != 0);
	k_work_cancel_sync(&beam_none_work, &sync);

	TEST_PRINT("%u fragments, %lld ms on air, %lld ms apart", n, on_air / n,
		   (last - first) / (n - 1));
	TEST_ASSERT(n == FRAGMENTS, "n is %lld, not FRAGMENTS", (long long)(n));
	TEST_ASSERT(IN_RANGE(on_air / n, FRAGMENT_MIN_MS - CHECK_MS, FRAGMENT_MAX_MS),
		    "on_air / n is out of range");
	TEST_ASSERT(IN_RANGE((last - first) / (n - 1), PERIOD_MIN_MS, PERIOD_MAX_MS),
		    "(last - first) / (n - 1) is out of range");

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_beam_timing");
}

/** A beam whose one channel has used its time goes whole on the other one. */
static void test_lr_beam_one_channel(void)
{
	int err;
	TEST_START("lr_beam_one_channel");
	lr_before();

	const struct zwave_radio_beam used = {.node_id = NODE_NONE};
	struct zwave_radio_beam beam;
	struct k_work_sync sync;
	bool on = false;
	uint8_t n = 0;

	/* Use up 864 MHz, channel 0 of the plan with both. */
	use_regions(ZWAVE_RADIO_REGION_EU_LR_B, ZWAVE_RADIO_REGION_EU_LR);
	err = zwave_mac_stop(&lr_mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_radio_set_region(radio_a, ZWAVE_RADIO_REGION_EU_LR);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(radio_a, lr_c_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	while (zwave_radio_tx_beam(radio_a, 0, &used, FRAGMENT_MIN_MS) == 0) {
	}
	err = zwave_radio_stop(radio_a);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	use_regions(ZWAVE_RADIO_REGION_EU_LR_B, ZWAVE_RADIO_REGION_EU_LR);

	err = zwave_radio_stop(radio_c);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	k_work_submit(&beam_none_work);
	do {
		bool heard = zwave_radio_receive_beam(radio_c, NODE_NONE, &beam) == 0;

		if (heard && !on) {
			TEST_ASSERT(beam.channel == 1, "beam.channel is %lld, not 1",
				    (long long)(beam.channel));
			n++;
		}
		on = heard;
	} while (k_work_busy_get(&beam_none_work) != 0);
	k_work_cancel_sync(&beam_none_work, &sync);

	TEST_ASSERT(n == FRAGMENTS, "%u fragments", n);

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_beam_one_channel");
}

static const struct bst_test_instance lr_beam_tests[] = {
	{.test_id = "lr_fl_beam", .test_main_f = test_lr_fl_beam},
	{.test_id = "lr_beam", .test_main_f = test_lr_beam},
	{.test_id = "lr_beam_timing", .test_main_f = test_lr_beam_timing},
	{.test_id = "lr_beam_one_channel", .test_main_f = test_lr_beam_one_channel},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_lr_beam_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, lr_beam_tests);
}
