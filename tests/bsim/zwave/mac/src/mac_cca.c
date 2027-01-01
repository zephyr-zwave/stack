/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of clear channel assessment.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>
#include "zwave_radio_remote.h"

#include "mac_common.h"

/** EU channel F1, the R3 channel (5005 Table 3.1). */
#define EU_CH_R3 0

/** macCCARetryDuration, in ms (G.9959 Table 8-19). */
#define CCA_RETRY_DURATION_MS 1100

/** How long 5011 3.10 keeps the channel busy, in ms. */
#define NOISE_MS 1000

/** Noise that outlasts macCCARetryDuration and the last backoff, in ms. */
#define NOISE_LONG_MS 1500

/** Time for the noise to be on the air before A sends, in ms. */
#define NOISE_LEAD_MS 20

/** Power of C, in dBm, that A hears below the -80 dBm CCA threshold: the path loses 50 dB. */
#define NOISE_WEAK_DBM (-40)

/** Length of the noise @ref noise_fn makes, in ms. */
static uint32_t noise_ms;

/** When the noise ended. */
static int64_t noise_end;

/** Keep the R1/R2 channel busy from C, with a beam no node listens to. */
static void noise_fn(struct k_work *work)
{
	int err;
	ARG_UNUSED(work);

	err = zwave_radio_tx_beam(
		radio_c, 0,
		&(struct zwave_radio_beam){.node_id = NODE_NONE, .home_id_hash = NO_HOME_ID_HASH},
		noise_ms);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
	noise_end = k_uptime_get();
}

/** Noise from C while A sends. */
static K_WORK_DEFINE(noise_work, noise_fn);

/**
 * @brief Send from A while C keeps the R1/R2 channel busy, and wait for the noise to end.
 *
 * @param duration_ms Length of the noise.
 * @param tx The request.
 * @param end Set to when the send returned.
 * @return The result of @ref zwave_mac_send.
 */
static int send_a_in_noise(uint32_t duration_ms, const struct zwave_mac_tx *tx, int64_t *end)
{
	struct k_work_sync sync;
	int ret;

	noise_ms = duration_ms;
	k_work_submit(&noise_work);
	k_msleep(NOISE_LEAD_MS);
	ret = zwave_mac_send(&mac_a, tx);
	*end = k_uptime_get();
	k_work_flush(&noise_work, &sync);
	k_sleep(SETTLE);

	return ret;
}

/** 5011 3.10: a frame waits for the channel, and goes out once it is free. */
static void test_cca_busy(void)
{
	TEST_START("cca_busy");
	before();

	const struct zwave_mac_tx tx = {
		.dst = ZWAVE_NODE_ID_BROADCAST,
		.seq = SEQ,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};
	int64_t end;

	TEST_ASSERT(send_a_in_noise(NOISE_MS, &tx, &end) == 0,
		    "send_a_in_noise(NOISE_MS, &tx, &end) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(end >= noise_end, "sent %lld ms before the end", noise_end - end);
	TEST_ASSERT(end <= noise_end + MAX_RETRANSMIT_DELAY_MS + FRAME_MS + SLACK_MS,
		    "sent %lld ms after the end", end - noise_end);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("cca_busy");
}

/** G.9959 8.1.5.1.1: NO_CCA once the channel was busy for macCCARetryDuration. */
static void test_cca_no_cca(void)
{
	TEST_START("cca_no_cca");
	before();

	struct zwave_mac_tx tx = {
		.dst = NODE_B,
		.ack_req = true,
		.seq = SEQ,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};

	/* Then the same for the beam before a frame. */
	for (int i = 0; i < 2; i++) {
		int64_t start = k_uptime_get() + NOISE_LEAD_MS;
		int64_t end;

		TEST_ASSERT(send_a_in_noise(NOISE_LONG_MS, &tx, &end) == -EBUSY,
			    "send_a_in_noise(NOISE_LONG_MS, &tx, &end) is not -EBUSY");
		TEST_ASSERT(end - start >= CCA_RETRY_DURATION_MS, "%lld ms", end - start);
		TEST_ASSERT(end - start <=
				    CCA_RETRY_DURATION_MS + MAX_RETRANSMIT_DELAY_MS + SLACK_MS,
			    "%lld ms", end - start);
		TEST_ASSERT(b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(b_rx_len));
		tx.wake_up_ms = ZWAVE_MAC_FL_1000MS;
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("cca_no_cca");
}

/** G.9959 7.1.2.5.4: a signal below the CCA threshold does not hold a frame back. */
static void test_cca_threshold(void)
{
	int err;
	TEST_START("cca_threshold");
	before();

	const struct zwave_mac_tx tx = {
		.dst = ZWAVE_NODE_ID_BROADCAST,
		.seq = SEQ,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};
	int64_t end;
	int ret;

	err = zwave_radio_set_tx_power(radio_c, NOISE_WEAK_DBM);
	TEST_ASSERT(err == 0, "zwave_radio_set_tx_power failed (err %d)", err);
	ret = send_a_in_noise(NOISE_MS, &tx, &end);
	err = zwave_radio_set_tx_power(radio_c, 0);
	TEST_ASSERT(err == 0, "zwave_radio_set_tx_power failed (err %d)", err);
	TEST_ASSERT(ret == 0, "ret is %lld, not 0", (long long)(ret));
	TEST_ASSERT(end < noise_end - NOISE_MS / 2, "waited for a weak signal");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("cca_threshold");
}

/** 5011 3.10: noise on one channel does not hold back a frame on the other. */
static void test_cca_other_channel(void)
{
	TEST_START("cca_other_channel");
	before();

	const struct zwave_mac_tx tx = {
		.dst = ZWAVE_NODE_ID_BROADCAST,
		.seq = SEQ,
		.channel = EU_CH_R3,
		.rate = ZWAVE_RADIO_RATE_R3,
	};
	int64_t end;

	TEST_ASSERT(send_a_in_noise(NOISE_MS, &tx, &end) == 0,
		    "send_a_in_noise(NOISE_MS, &tx, &end) is not 0");
	TEST_ASSERT(end < noise_end - NOISE_MS / 2, "waited for the other channel");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("cca_other_channel");
}

static const struct bst_test_instance mac_cca_tests[] = {
	{.test_id = "cca_busy", .test_main_f = test_cca_busy},
	{.test_id = "cca_no_cca", .test_main_f = test_cca_no_cca},
	{.test_id = "cca_threshold", .test_main_f = test_cca_threshold},
	{.test_id = "cca_other_channel", .test_main_f = test_cca_other_channel},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_mac_cca_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, mac_cca_tests);
}
