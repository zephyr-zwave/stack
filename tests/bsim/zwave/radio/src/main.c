/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the Z-Wave radio API between a simulated EFR32 radio, A, and another one, B.
 */

#include <string.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include "zwave_bridge.h"
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>

/** The transmitter. */
static const struct device *const a = DEVICE_DT_GET(DT_NODELABEL(radio_a));

/** The receiver. */
static const struct device *const b = DEVICE_DT_GET(DT_NODELABEL(radio_b));

/** EU channel F1, the R3 channel (5005 Table 3.1). */
#define EU_CH_R3 0

/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2 1

/** How long a frame may take to arrive. */
#define RX_WAIT K_MSEC(100)

/** Shortest frame: a radio reads the length of a frame from its 8th byte. */
#define MIN_PSDU 8

/** Longest PSDU without FCS at R3. */
#define MAX_PSDU_R3 (ZWAVE_RADIO_MAX_FRAME_SIZE_R3 - ZWAVE_RADIO_FCS_SIZE_R3)

/** Longest PSDU without FCS at R1 and R2. */
#define MAX_PSDU_R1_R2 (ZWAVE_RADIO_MAX_FRAME_SIZE_R1_R2 - ZWAVE_RADIO_FCS_SIZE_R1_R2)

/** Longest PSDU without FCS in Long Range. */
#define MAX_PSDU_LR1 (ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 - ZWAVE_RADIO_FCS_SIZE_R3)

/** Channel of Long Range in the plans that have two classic ones too. */
#define LR_CH 2

/** A NodeID of Long Range. */
#define LR_NODE 0x123

/** aPhyTurnaroundTimeRXTX, in µs (G.9959 Table 7-27). */
#define TURNAROUND_US 1000

/** Resolution of the time measured, in µs. */
#define TURNAROUND_SLACK_US 50

/** Longest time between A's transmissions besides the rules', in ms: air time and the bridge. */
#define TX_MS 6

/** A transmission of nearly the 200 ms that JP allows at once, in ms. */
#define LONG_TX_MS 190

/** Longest time on the air on a channel in an hour, in ms: JP allows 360 s, and 720 s in all. */
#define AIRTIME_MS (240 * MSEC_PER_SEC)

/** How long A waits in the test of that, in ms. */
#define AIRTIME_WAIT_MS (20 * MSEC_PER_SEC)

/** The longest frame with its CCA, in ms. */
#define LONG_FRAME_MS 16

/** Given each time a frame arrives at any radio. */
static K_SEM_DEFINE(rx_sem, 0, 1);

/** The last frame received. */
static struct {
	/** Radio that received it. */
	const struct device *dev;
	/** Its PSDU. */
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	/** Its length. */
	uint8_t len;
	/** Its channel. */
	uint8_t channel;
	/** Its data rate. */
	enum zwave_radio_rate rate;
	/** Its signal strength. */
	int8_t rssi_dbm;
} last;

/** Record a received frame and wake the test. */
static void rx_cb(const struct device *dev, const struct zwave_radio_rx_frame *frame,
		  void *user_data)
{
	ARG_UNUSED(user_data);

	last.dev = dev;
	memcpy(last.psdu, frame->psdu, frame->len);
	last.len = frame->len;
	last.channel = frame->channel;
	last.rate = frame->rate;
	last.rssi_dbm = frame->rssi_dbm;
	k_sem_give(&rx_sem);
}

/** Both radios stopped, on the EU plan, nothing pending. */
static void before(void)
{
	int err;
	zwave_radio_stop(a);
	zwave_radio_stop(b);
	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_set_region(b, ZWAVE_RADIO_REGION_EU);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	k_sem_reset(&rx_sem);
	memset(&last, 0, sizeof(last));
}

/** A frame from A reaches B unchanged, with its channel and rate, and not A itself. */
static void test_tx_rx(void)
{
	int err;
	TEST_START("tx_rx");
	before();

	static const uint8_t psdu[] = {0xc0, 0xff, 0xee, 0x01, 0x41, 0x01, 0x0d, 0x02};

	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_start(b, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);

	err = k_sem_take(&rx_sem, RX_WAIT);
	TEST_ASSERT(err == 0, "k_sem_take failed (err %d)", err);
	TEST_ASSERT(last.dev == b, "last.dev is not b");
	TEST_ASSERT(last.len == sizeof(psdu), "last.len is %lld, not sizeof(psdu)",
		    (long long)(last.len));
	TEST_ASSERT(memcmp(last.psdu, psdu, sizeof(psdu)) == 0, "last.psdu differs from psdu");
	TEST_ASSERT(last.channel == EU_CH_R1_R2, "last.channel is %lld, not EU_CH_R1_R2",
		    (long long)(last.channel));
	TEST_ASSERT(last.rate == ZWAVE_RADIO_RATE_R2, "last.rate is %lld, not ZWAVE_RADIO_RATE_R2",
		    (long long)(last.rate));
	TEST_ASSERT(k_sem_take(&rx_sem, RX_WAIT) == -EAGAIN, "A heard its own frame");

	ZWAVE_TEST_PASS_AND_EXIT("tx_rx");
}

/** The plan decides which channel and rate pairs are valid, and Table 7-27 the length. */
static void test_tx_checks(void)
{
	int err;
	TEST_START("tx_checks");
	before();

	static uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];

	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R1, psdu, 1, 0);
	TEST_ASSERT(err == -EINVAL, "zwave_radio_tx returned %d, not -EINVAL", err);
	err = zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R3, psdu, 1, 0);
	TEST_ASSERT(err == -EINVAL, "zwave_radio_tx returned %d, not -EINVAL", err);
	TEST_ASSERT(zwave_radio_tx(a, ZWAVE_RADIO_MAX_CHANNELS - 1, ZWAVE_RADIO_RATE_R3, psdu, 1,
				   0) == -EINVAL,
		    "EU has no F3");
	err = zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, 0, 0);
	TEST_ASSERT(err == -EINVAL, "zwave_radio_tx returned %d, not -EINVAL", err);
	err = zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, MAX_PSDU_R3, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	err = zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, MAX_PSDU_R3 + 1, 0);
	TEST_ASSERT(err == -EINVAL, "zwave_radio_tx returned %d, not -EINVAL", err);
	err = zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R1, psdu, MAX_PSDU_R1_R2, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	err = zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R1, psdu, MAX_PSDU_R1_R2 + 1, 0);
	TEST_ASSERT(err == -EINVAL, "zwave_radio_tx returned %d, not -EINVAL", err);

	ZWAVE_TEST_PASS_AND_EXIT("tx_checks");
}

/** A stopped radio neither sends nor receives, and keeps its plan while started. */
static void test_stopped(void)
{
	int err;
	TEST_START("stopped");
	before();

	static const uint8_t psdu[MIN_PSDU] = {0x01};

	err = zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == -ENETDOWN, "zwave_radio_tx returned %d, not -ENETDOWN", err);

	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == -EALREADY, "zwave_radio_start returned %d, not -EALREADY", err);
	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(err == -EBUSY, "zwave_radio_set_region returned %d, not -EBUSY", err);
	err = zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	TEST_ASSERT(k_sem_take(&rx_sem, RX_WAIT) == -EAGAIN, "stopped B received");

	ZWAVE_TEST_PASS_AND_EXIT("stopped");
}

/** Radios on different plans do not hear each other. */
static void test_other_region(void)
{
	int err;
	TEST_START("other_region");
	before();

	static const uint8_t psdu[MIN_PSDU] = {0x01};

	err = zwave_radio_set_region(b, ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_start(b, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	TEST_ASSERT(k_sem_take(&rx_sem, RX_WAIT) == -EAGAIN, "US radio heard EU");

	ZWAVE_TEST_PASS_AND_EXIT("other_region");
}

/** How long A took to answer, from the end of the frame to that of the answer, in µs. */
static uint32_t answer_us;

/** Answer a frame at once, as the MAC does with an ACK. */
static void answer_cb(const struct device *dev, const struct zwave_radio_rx_frame *frame,
		      void *user_data)
{
	int err;
	const int64_t start = k_uptime_ticks();

	ARG_UNUSED(user_data);

	err = zwave_radio_tx(dev, frame->channel, frame->rate, frame->psdu, frame->len, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	answer_us = k_ticks_to_us_near32(k_uptime_ticks() - start);
	k_sem_give(&rx_sem);
}

/** An answer starts aPhyTurnaroundTimeRXTX after the frame, not earlier (G.9959 7.1.2.5.9). */
static void test_turnaround(void)
{
	int err;
	TEST_START("turnaround");
	before();

	static const struct {
		enum zwave_radio_region region;
		uint8_t channel;
		enum zwave_radio_rate rate;
		/** Preamble (G.9959 Table 7-10), start of frame, PSDU and FCS, in bytes. */
		uint32_t bytes;
		uint32_t bit_rate;
	} cases[] = {
		{ZWAVE_RADIO_REGION_EU, EU_CH_R3, ZWAVE_RADIO_RATE_R3,
		 40 + 1 + MIN_PSDU + ZWAVE_RADIO_FCS_SIZE_R3, KHZ(100)},
		{ZWAVE_RADIO_REGION_EU, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2,
		 10 + 1 + MIN_PSDU + ZWAVE_RADIO_FCS_SIZE_R1_R2, KHZ(40)},
		{ZWAVE_RADIO_REGION_EU, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R1,
		 10 + 1 + MIN_PSDU + ZWAVE_RADIO_FCS_SIZE_R1_R2, 9600},
		{ZWAVE_RADIO_REGION_US_LR, 0, ZWAVE_RADIO_RATE_LR1,
		 40 + 1 + MIN_PSDU + ZWAVE_RADIO_FCS_SIZE_R3, KHZ(100)},
	};
	static const uint8_t psdu[MIN_PSDU] = {0x01};

	ARRAY_FOR_EACH_PTR(cases, c) {
		uint32_t air_us = c->bytes * BITS_PER_BYTE * USEC_PER_SEC / c->bit_rate;

		err = zwave_radio_set_region(a, c->region);
		TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
		err = zwave_radio_set_region(b, c->region);
		TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
		err = zwave_radio_start(a, answer_cb, NULL);
		TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
		err = zwave_radio_start(b, NULL, NULL);
		TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
		err = zwave_radio_tx(b, c->channel, c->rate, psdu, sizeof(psdu), 0);
		TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
		err = k_sem_take(&rx_sem, RX_WAIT);
		TEST_ASSERT(err == 0, "k_sem_take failed (err %d)", err);
		TEST_PRINT("R%d: %u us after the frame", c->rate + 1, answer_us - air_us);
		TEST_ASSERT(IN_RANGE(answer_us, air_us + TURNAROUND_US - TURNAROUND_SLACK_US,
				     air_us + TURNAROUND_US + TURNAROUND_SLACK_US),
			    "answer_us is out of range");
		err = zwave_radio_stop(a);
		TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
		err = zwave_radio_stop(b);
		TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	}

	ZWAVE_TEST_PASS_AND_EXIT("turnaround");
}

/** Every channel of every plan carries each of its data rates. */
static void test_all_regions(void)
{
	int err;
	TEST_START("all_regions");
	before();

	static const uint8_t psdu[MIN_PSDU] = {0x01};
	const struct zwave_radio_channel *plan;

	for (int region = 0; region < ZWAVE_RADIO_REGION_COUNT; region++) {
		err = zwave_radio_set_region(a, region);
		TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
		err = zwave_radio_set_region(b, region);
		TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
		err = zwave_radio_start(a, rx_cb, NULL);
		TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
		err = zwave_radio_start(b, rx_cb, NULL);
		TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
		TEST_ASSERT(zwave_radio_region_channel(region, 0) != NULL,
			    "zwave_radio_region_channel(region, 0) is NULL");
		for (uint8_t ch = 0; (plan = zwave_radio_region_channel(region, ch)) != NULL;
		     ch++) {
			for (int rate = 0; rate < ZWAVE_RADIO_RATE_COUNT; rate++) {
				if ((plan->rates & BIT(rate)) == 0) {
					continue;
				}
				/* With a CCA, to wait for the pauses of JP and KR. */
				err = zwave_radio_tx(a, ch, rate, psdu, sizeof(psdu),
						     ZWAVE_RADIO_TX_CCA);
				TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
				TEST_ASSERT(k_sem_take(&rx_sem, RX_WAIT) == 0,
					    "region %d channel %u rate %d", region, ch, rate);
				TEST_ASSERT(last.dev == b, "last.dev is not b");
				TEST_ASSERT(last.channel == ch, "last.channel is %lld, not ch",
					    (long long)(last.channel));
				TEST_ASSERT(last.rate == rate, "last.rate is %lld, not rate",
					    (long long)(last.rate));
			}
		}
		err = zwave_radio_stop(a);
		TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
		err = zwave_radio_stop(b);
		TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	}

	ZWAVE_TEST_PASS_AND_EXIT("all_regions");
}

/** The EU plan of 5005 Table 3.1. */
static void test_eu_plan(void)
{
	TEST_START("eu_plan");
	before();

	const struct zwave_radio_channel *f1 =
		zwave_radio_region_channel(ZWAVE_RADIO_REGION_EU, EU_CH_R3);
	const struct zwave_radio_channel *f2 =
		zwave_radio_region_channel(ZWAVE_RADIO_REGION_EU, EU_CH_R1_R2);

	TEST_ASSERT(f1->freq_hz == MHZ(869) + KHZ(850),
		    "f1->freq_hz is %lld, not MHZ(869) + KHZ(850)", (long long)(f1->freq_hz));
	TEST_ASSERT(f1->rates == BIT(ZWAVE_RADIO_RATE_R3),
		    "f1->rates is %lld, not BIT(ZWAVE_RADIO_RATE_R3)", (long long)(f1->rates));
	TEST_ASSERT(f2->freq_hz == MHZ(868) + KHZ(400),
		    "f2->freq_hz is %lld, not MHZ(868) + KHZ(400)", (long long)(f2->freq_hz));
	TEST_ASSERT(f2->rates == (BIT(ZWAVE_RADIO_RATE_R1) | BIT(ZWAVE_RADIO_RATE_R2)),
		    "f2->rates is %lld, not (BIT(ZWAVE_RADIO_RATE_R1) | BIT(ZWAVE_RADIO_RATE_R2))",
		    (long long)(f2->rates));
	TEST_ASSERT(zwave_radio_region_channel(ZWAVE_RADIO_REGION_COUNT, 0) == NULL,
		    "zwave_radio_region_channel(ZWAVE_RADIO_REGION_COUNT, 0) is not NULL");

	ZWAVE_TEST_PASS_AND_EXIT("eu_plan");
}

/** JP and KR: a pause after each transmission, and a CCA before it, asked for or not. */
static void test_access(void)
{
	int err;
	TEST_START("access");
	before();

	static const struct {
		enum zwave_radio_region region;
		/** Pause and shortest CCA, in ms. */
		uint8_t min_ms;
	} cases[] = {
		{ZWAVE_RADIO_REGION_EU, 0},
		{ZWAVE_RADIO_REGION_JP, 2},
		{ZWAVE_RADIO_REGION_KR, 50 + 5},
	};
	static const uint8_t psdu[MIN_PSDU] = {0x01};
	const struct zwave_radio_beam beam = {.node_id = 1};

	ARRAY_FOR_EACH_PTR(cases, c) {
		int64_t start;
		int64_t ms;

		err = zwave_radio_set_region(a, c->region);
		TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
		err = zwave_radio_start(a, rx_cb, NULL);
		TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
		err = zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu),
				     ZWAVE_RADIO_TX_CCA);
		TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
		start = k_uptime_get();
		err = zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu),
				     ZWAVE_RADIO_TX_CCA);
		TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
		ms = k_uptime_delta(&start);
		TEST_ASSERT(IN_RANGE(ms, c->min_ms, c->min_ms + TX_MS), "region %d: %lld ms",
			    c->region, ms);
		err = zwave_radio_tx_beam(a, 0, &beam, LONG_TX_MS);
		TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
		ms = k_uptime_delta(&start);
		TEST_ASSERT(ms >= c->min_ms + LONG_TX_MS - TX_MS, "region %d: beam %lld ms",
			    c->region, ms);

		/*
		 * Too late to be an answer: refused in the pause, and later done after a CCA. The
		 * pause of JP is over before the bridge gets here.
		 */
		if (c->region != ZWAVE_RADIO_REGION_JP) {
			TEST_ASSERT(zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu),
						   0) == (c->min_ms != 0 ? -EBUSY : 0),
				    "zwave_radio_tx(...) is not (c->min_ms != 0 ? -EBUSY : 0)");
		}
		k_msleep(c->min_ms);
		start = k_uptime_get();
		err = zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
		TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
		TEST_PRINT("region %d: %lld ms without asking for a CCA", c->region,
			   k_uptime_delta(&start));
		err = zwave_radio_stop(a);
		TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	}

	ZWAVE_TEST_PASS_AND_EXIT("access");
}

/** A continuous beam from B, on channel 0. */
static void noise_fn(struct k_work *work)
{
	int err;
	const struct zwave_radio_beam beam = {.node_id = 1};

	ARG_UNUSED(work);

	err = zwave_radio_tx_beam(b, 0, &beam, LONG_TX_MS);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
}

/** Runs @ref noise_fn. */
static K_WORK_DEFINE(noise_work, noise_fn);

/** JP and KR: what is not an answer is not sent into a busy channel, whatever the caller asks. */
static void test_access_busy(void)
{
	int err;
	TEST_START("access_busy");
	before();

	static const enum zwave_radio_region regions[] = {ZWAVE_RADIO_REGION_JP,
							  ZWAVE_RADIO_REGION_KR};
	static const uint8_t psdu[MIN_PSDU] = {0x01};

	ARRAY_FOR_EACH(regions, i) {
		struct k_work_sync sync;

		err = zwave_radio_set_region(a, regions[i]);
		TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
		err = zwave_radio_set_region(b, regions[i]);
		TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
		err = zwave_radio_start(a, rx_cb, NULL);
		TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
		err = zwave_radio_start(b, rx_cb, NULL);
		TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
		k_work_submit(&noise_work);
		k_msleep(LONG_TX_MS / 2);
		err = zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
		TEST_ASSERT(err == -EBUSY, "zwave_radio_tx returned %d, not -EBUSY", err);
		err = zwave_radio_tx(a, 1, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0);
		TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
		k_work_flush(&noise_work, &sync);
		err = zwave_radio_stop(a);
		TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
		err = zwave_radio_stop(b);
		TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	}

	ZWAVE_TEST_PASS_AND_EXIT("access_busy");
}

/** Send on channel 0 until refused; returns the time on the air, in ms. */
static int64_t use_airtime(void)
{
	static const uint8_t psdu[MAX_PSDU_R3];
	int64_t ms = 0;
	int ret;

	while ((ret = zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu),
				     ZWAVE_RADIO_TX_CCA)) == 0) {
		ms += LONG_FRAME_MS;
		TEST_ASSERT(ms < AIRTIME_MS, "no limit");
	}
	TEST_ASSERT(ret == -EBUSY, "ret is %lld, not -EBUSY", (long long)(ret));

	return ms;
}

/** JP: the time on the air in an hour is limited, on each channel. */
static void test_airtime(void)
{
	int err;
	TEST_START("airtime");
	before();

	const struct zwave_radio_beam beam = {.node_id = 1};
	int64_t ms;

	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_JP);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	/* Half of it at once, and the little that comes back meanwhile... */
	ms = use_airtime();
	TEST_PRINT("%lld ms at once", ms);
	TEST_ASSERT(IN_RANGE(ms, AIRTIME_MS * 9 / 20, AIRTIME_MS * 11 / 20), "%lld ms", ms);
	TEST_ASSERT(zwave_radio_tx_beam(a, 1, &beam, LONG_TX_MS) == 0,
		    "the other channels are free");
	/* ...then as much as comes back: the other half in an hour. */
	k_msleep(AIRTIME_WAIT_MS);
	ms = use_airtime();
	TEST_PRINT("%lld ms after a while", ms);
	TEST_ASSERT(IN_RANGE(ms, LONG_FRAME_MS,
			     AIRTIME_MS / 2 / SEC_PER_HOUR * AIRTIME_WAIT_MS / MSEC_PER_SEC +
				     2 * LONG_FRAME_MS),
		    "%lld ms", ms);

	ZWAVE_TEST_PASS_AND_EXIT("airtime");
}

/** The signal strength B measures of a frame A sends at 20 dBm on a plan. */
static int8_t rssi_on(enum zwave_radio_region region)
{
	int err;
	static const uint8_t psdu[8];

	err = zwave_radio_set_region(a, region);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_set_region(b, region);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_start(b, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx(a, 1, ZWAVE_RADIO_RATE_R2, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	err = k_sem_take(&rx_sem, RX_WAIT);
	TEST_ASSERT(err == 0, "k_sem_take failed (err %d)", err);
	err = zwave_radio_stop(a);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	err = zwave_radio_stop(b);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);

	return last.rssi_dbm;
}

/** Europe: at most 14 dBm, whatever is asked for (EN 300 220-2 Table 4). */
static void test_eu_power(void)
{
	int err;
	TEST_START("eu_power");
	before();

	int8_t us;

	err = zwave_radio_set_tx_power(a, 20);
	TEST_ASSERT(err == 0, "zwave_radio_set_tx_power failed (err %d)", err);
	us = rssi_on(ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(IN_RANGE(us - rssi_on(ZWAVE_RADIO_REGION_EU), 20 - 14 - 1, 20 - 14 + 1),
		    "us - rssi_on(ZWAVE_RADIO_REGION_EU) is out of range");
	/* What was asked for comes back with the plan. */
	TEST_ASSERT(IN_RANGE(rssi_on(ZWAVE_RADIO_REGION_US), us - 1, us + 1),
		    "rssi_on(ZWAVE_RADIO_REGION_US) is out of range");
	err = zwave_radio_set_tx_power(a, CONFIG_ZWAVE_RADIO_SILABS_EFR32_TX_POWER_DBM);
	TEST_ASSERT(err == 0, "zwave_radio_set_tx_power failed (err %d)", err);

	ZWAVE_TEST_PASS_AND_EXIT("eu_power");
}

/**
 * Europe: the duty cycle of each band, 0.1 % on 864 MHz and 1 % on the other channels, with the
 * ACKs, which go without a CCA.
 */
static void test_eu_duty_cycle(void)
{
	int err;
	TEST_START("eu_duty_cycle");
	before();

	static const uint8_t psdu[MAX_PSDU_LR1];
	/* Half of 3.6 s can be used at once. */
	const int64_t at_once_ms = 1800;
	const struct zwave_radio_beam beam = {.node_id = LR_NODE};
	int64_t start, ms = 0;
	int ret;

	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU_LR_A);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx_beam(a, LR_CH, &beam, ZWAVE_MAC_FL_1000MS + 100);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
	TEST_ASSERT(zwave_radio_tx_beam(a, LR_CH, &beam, ZWAVE_MAC_FL_1000MS + 100) == -EBUSY,
		    "a second beam");
	/* What the first one left goes on frames. */
	start = k_uptime_get();
	while ((ret = zwave_radio_tx(a, LR_CH, ZWAVE_RADIO_RATE_LR1, psdu, sizeof(psdu), 0)) == 0) {
		TEST_ASSERT(k_uptime_get() - start < at_once_ms, "no limit");
	}
	TEST_ASSERT(ret == -EBUSY, "ret is %lld, not -EBUSY", (long long)(ret));
	ms = k_uptime_get() - start;
	TEST_ASSERT(IN_RANGE(ms, 100, at_once_ms - ZWAVE_MAC_FL_1000MS), "%lld ms", ms);
	TEST_ASSERT(zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2, psdu, 8, 0) == 0,
		    "another band is free");

	ZWAVE_TEST_PASS_AND_EXIT("eu_duty_cycle");
}

/** Europe: the time used on a frequency counts on it in every plan that has it. */
static void test_eu_duty_cycle_plans(void)
{
	int err;
	TEST_START("eu_duty_cycle_plans");
	before();

	const struct zwave_radio_beam beam = {.node_id = LR_NODE};

	/* 864 MHz is LR_CH of the controller's plan and channel 0 of that of both channels. */
	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU_LR_A);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx_beam(a, LR_CH, &beam, ZWAVE_MAC_FL_1000MS + 100);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
	err = zwave_radio_stop(a);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU_LR);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx_beam(a, 0, &beam, ZWAVE_MAC_FL_1000MS + 100);
	TEST_ASSERT(err == -EBUSY, "zwave_radio_tx_beam returned %d, not -EBUSY", err);
	TEST_ASSERT(zwave_radio_tx_beam(a, 1, &beam, ZWAVE_MAC_FL_1000MS + 100) == 0, "866 MHz");

	ZWAVE_TEST_PASS_AND_EXIT("eu_duty_cycle_plans");
}

/** Long Range: the channels of 5009 Table 5.1 and 5005 clause 4, and the length of a frame. */
static void test_lr_plan(void)
{
	int err;
	TEST_START("lr_plan");
	before();

	static const struct {
		enum zwave_radio_region region;
		uint8_t channel;
		uint32_t freq_hz;
	} cases[] = {
		{ZWAVE_RADIO_REGION_US_LR_A, LR_CH, MHZ(912)},
		{ZWAVE_RADIO_REGION_US_LR_B, LR_CH, MHZ(920)},
		{ZWAVE_RADIO_REGION_US_LR, 0, MHZ(912)},
		{ZWAVE_RADIO_REGION_US_LR, 1, MHZ(920)},
		{ZWAVE_RADIO_REGION_EU_LR_A, LR_CH, MHZ(864)},
		{ZWAVE_RADIO_REGION_EU_LR_B, LR_CH, MHZ(866)},
		{ZWAVE_RADIO_REGION_EU_LR, 0, MHZ(864)},
		{ZWAVE_RADIO_REGION_EU_LR, 1, MHZ(866)},
	};
	static uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE_LR1];

	ARRAY_FOR_EACH_PTR(cases, c) {
		const struct zwave_radio_channel *plan =
			zwave_radio_region_channel(c->region, c->channel);

		TEST_ASSERT(plan->freq_hz == c->freq_hz, "plan->freq_hz is %lld, not c->freq_hz",
			    (long long)(plan->freq_hz));
		TEST_ASSERT(plan->rates == BIT(ZWAVE_RADIO_RATE_LR1),
			    "plan->rates is %lld, not BIT(ZWAVE_RADIO_RATE_LR1)",
			    (long long)(plan->rates));
	}
	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_US_LR_A);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_set_region(b, ZWAVE_RADIO_REGION_US_LR);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_start(b, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_LR1, psdu, sizeof(psdu), 0);
	TEST_ASSERT(err == -EINVAL, "zwave_radio_tx returned %d, not -EINVAL", err);
	err = zwave_radio_tx(a, LR_CH, ZWAVE_RADIO_RATE_LR1, psdu, MAX_PSDU_LR1 + 1, 0);
	TEST_ASSERT(err == -EINVAL, "zwave_radio_tx returned %d, not -EINVAL", err);
	err = zwave_radio_tx(a, LR_CH, ZWAVE_RADIO_RATE_LR1, psdu, MAX_PSDU_LR1, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	err = k_sem_take(&rx_sem, RX_WAIT);
	TEST_ASSERT(err == 0, "k_sem_take failed (err %d)", err);
	TEST_ASSERT(last.len == MAX_PSDU_LR1, "last.len is %lld, not MAX_PSDU_LR1",
		    (long long)(last.len));
	TEST_ASSERT(last.channel == 0, "last.channel is %lld, not 0", (long long)(last.channel));

	ZWAVE_TEST_PASS_AND_EXIT("lr_plan");
}

/** The beam @ref lr_beam_fn sends. */
static const struct zwave_radio_beam lr_beam = {
	.node_id = LR_NODE, .home_id_hash = 0x55, .tx_power = 9};
/** Its channel. */
static uint8_t lr_beam_channel;

/** A beam of Long Range from B. */
static void lr_beam_fn(struct k_work *work)
{
	int err;
	ARG_UNUSED(work);

	err = zwave_radio_tx_beam(b, lr_beam_channel, &lr_beam, LONG_TX_MS);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
}

/** Runs @ref lr_beam_fn. */
static K_WORK_DEFINE(lr_beam_work, lr_beam_fn);

/** Long Range: a beam is found on either channel, with all its fields (5009 clause 6.3.6). */
static void test_lr_beam(void)
{
	int err;
	TEST_START("lr_beam");
	before();

	err = zwave_radio_set_region(a, ZWAVE_RADIO_REGION_US_LR);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_set_region(b, ZWAVE_RADIO_REGION_US_LR);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(b, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	/* A radio checks for beams once it was on, as that of a node was. */
	err = zwave_radio_start(a, rx_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	err = zwave_radio_stop(a);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	for (lr_beam_channel = 0; lr_beam_channel < 2; lr_beam_channel++) {
		struct zwave_radio_beam beam;
		struct k_work_sync sync;

		err = zwave_radio_receive_beam(a, LR_NODE, &beam);
		TEST_ASSERT(err == -ENOMSG, "zwave_radio_receive_beam returned %d, not -ENOMSG",
			    err);
		k_work_submit(&lr_beam_work);
		k_msleep(LONG_TX_MS / 4);
		err = zwave_radio_receive_beam(a, LR_NODE + 1, &beam);
		TEST_ASSERT(err == -ENOMSG, "zwave_radio_receive_beam returned %d, not -ENOMSG",
			    err);
		err = zwave_radio_receive_beam(a, LR_NODE, &beam);
		TEST_ASSERT(err == 0, "zwave_radio_receive_beam failed (err %d)", err);
		TEST_ASSERT(beam.node_id == lr_beam.node_id,
			    "beam.node_id is %lld, not lr_beam.node_id", (long long)(beam.node_id));
		TEST_ASSERT(beam.home_id_hash == lr_beam.home_id_hash,
			    "beam.home_id_hash is %lld, not lr_beam.home_id_hash",
			    (long long)(beam.home_id_hash));
		TEST_ASSERT(beam.tx_power == lr_beam.tx_power,
			    "beam.tx_power is %lld, not lr_beam.tx_power",
			    (long long)(beam.tx_power));
		TEST_ASSERT(beam.channel == lr_beam_channel,
			    "beam.channel is %lld, not lr_beam_channel", (long long)(beam.channel));
		k_work_flush(&lr_beam_work, &sync);
	}

	ZWAVE_TEST_PASS_AND_EXIT("lr_beam");
}

static const struct bst_test_instance main_tests[] = {
	{.test_id = "tx_rx", .test_main_f = test_tx_rx},
	{.test_id = "tx_checks", .test_main_f = test_tx_checks},
	{.test_id = "stopped", .test_main_f = test_stopped},
	{.test_id = "other_region", .test_main_f = test_other_region},
	{.test_id = "turnaround", .test_main_f = test_turnaround},
	{.test_id = "all_regions", .test_main_f = test_all_regions},
	{.test_id = "eu_plan", .test_main_f = test_eu_plan},
	{.test_id = "access", .test_main_f = test_access},
	{.test_id = "access_busy", .test_main_f = test_access_busy},
	{.test_id = "airtime", .test_main_f = test_airtime},
	{.test_id = "eu_power", .test_main_f = test_eu_power},
	{.test_id = "eu_duty_cycle", .test_main_f = test_eu_duty_cycle},
	{.test_id = "eu_duty_cycle_plans", .test_main_f = test_eu_duty_cycle_plans},
	{.test_id = "lr_plan", .test_main_f = test_lr_plan},
	{.test_id = "lr_beam", .test_main_f = test_lr_beam},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_main_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, main_tests);
}

struct bst_test_list *test_shell_install(struct bst_test_list *tests);

bst_test_install_t test_installers[] = {
	zwave_bridge_install,
	test_shell_install,
	test_main_install,
	NULL,
};

int main(void)
{
	bst_main();

	return 0;
}
