/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of the Z-Wave radio API between a simulated EFR32 radio, A, and another one, B.
 */

#include <string.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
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
static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	zwave_radio_stop(a);
	zwave_radio_stop(b);
	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU));
	zassert_ok(zwave_radio_set_region(b, ZWAVE_RADIO_REGION_EU));
	k_sem_reset(&rx_sem);
	memset(&last, 0, sizeof(last));
}

/** A frame from A reaches B unchanged, with its channel and rate, and not A itself. */
ZTEST(zwave_radio, test_tx_rx)
{
	static const uint8_t psdu[] = {0xc0, 0xff, 0xee, 0x01, 0x41, 0x01, 0x0d, 0x02};

	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_ok(zwave_radio_start(b, rx_cb, NULL));
	zassert_ok(zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2, psdu, sizeof(psdu), 0));

	zassert_ok(k_sem_take(&rx_sem, RX_WAIT));
	zassert_equal_ptr(last.dev, b);
	zassert_equal(last.len, sizeof(psdu));
	zassert_mem_equal(last.psdu, psdu, sizeof(psdu));
	zassert_equal(last.channel, EU_CH_R1_R2);
	zassert_equal(last.rate, ZWAVE_RADIO_RATE_R2);
	zassert_equal(k_sem_take(&rx_sem, RX_WAIT), -EAGAIN, "A heard its own frame");
}

/** The plan decides which channel and rate pairs are valid, and Table 7-27 the length. */
ZTEST(zwave_radio, test_tx_checks)
{
	static uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];

	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_equal(zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R1, psdu, 1, 0), -EINVAL);
	zassert_equal(zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R3, psdu, 1, 0), -EINVAL);
	zassert_equal(
		zwave_radio_tx(a, ZWAVE_RADIO_MAX_CHANNELS - 1, ZWAVE_RADIO_RATE_R3, psdu, 1, 0),
		-EINVAL, "EU has no F3");
	zassert_equal(zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, 0, 0), -EINVAL);
	zassert_ok(zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, MAX_PSDU_R3, 0));
	zassert_equal(zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, MAX_PSDU_R3 + 1, 0),
		      -EINVAL);
	zassert_ok(zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R1, psdu, MAX_PSDU_R1_R2, 0));
	zassert_equal(
		zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R1, psdu, MAX_PSDU_R1_R2 + 1, 0),
		-EINVAL);
}

/** A stopped radio neither sends nor receives, and keeps its plan while started. */
ZTEST(zwave_radio, test_stopped)
{
	static const uint8_t psdu[MIN_PSDU] = {0x01};

	zassert_equal(zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0),
		      -ENETDOWN);

	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_equal(zwave_radio_start(a, rx_cb, NULL), -EALREADY);
	zassert_equal(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_US), -EBUSY);
	zassert_ok(zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0));
	zassert_equal(k_sem_take(&rx_sem, RX_WAIT), -EAGAIN, "stopped B received");
}

/** Radios on different plans do not hear each other. */
ZTEST(zwave_radio, test_other_region)
{
	static const uint8_t psdu[MIN_PSDU] = {0x01};

	zassert_ok(zwave_radio_set_region(b, ZWAVE_RADIO_REGION_US));
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_ok(zwave_radio_start(b, rx_cb, NULL));
	zassert_ok(zwave_radio_tx(a, EU_CH_R3, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0));
	zassert_equal(k_sem_take(&rx_sem, RX_WAIT), -EAGAIN, "US radio heard EU");
}

/** How long A took to answer, from the end of the frame to that of the answer, in µs. */
static uint32_t answer_us;

/** Answer a frame at once, as the MAC does with an ACK. */
static void answer_cb(const struct device *dev, const struct zwave_radio_rx_frame *frame,
		      void *user_data)
{
	const int64_t start = k_uptime_ticks();

	ARG_UNUSED(user_data);

	zassert_ok(zwave_radio_tx(dev, frame->channel, frame->rate, frame->psdu, frame->len, 0));
	answer_us = k_ticks_to_us_near32(k_uptime_ticks() - start);
	k_sem_give(&rx_sem);
}

/** An answer starts aPhyTurnaroundTimeRXTX after the frame, not earlier (G.9959 7.1.2.5.9). */
ZTEST(zwave_radio, test_turnaround)
{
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

		zassert_ok(zwave_radio_set_region(a, c->region));
		zassert_ok(zwave_radio_set_region(b, c->region));
		zassert_ok(zwave_radio_start(a, answer_cb, NULL));
		zassert_ok(zwave_radio_start(b, NULL, NULL));
		zassert_ok(zwave_radio_tx(b, c->channel, c->rate, psdu, sizeof(psdu), 0));
		zassert_ok(k_sem_take(&rx_sem, RX_WAIT));
		TC_PRINT("R%d: %u us after the frame\n", c->rate + 1, answer_us - air_us);
		zassert_within(answer_us, air_us + TURNAROUND_US, TURNAROUND_SLACK_US);
		zassert_ok(zwave_radio_stop(a));
		zassert_ok(zwave_radio_stop(b));
	}
}

/** Every channel of every plan carries each of its data rates. */
ZTEST(zwave_radio, test_all_regions)
{
	static const uint8_t psdu[MIN_PSDU] = {0x01};
	const struct zwave_radio_channel *plan;

	for (int region = 0; region < ZWAVE_RADIO_REGION_COUNT; region++) {
		zassert_ok(zwave_radio_set_region(a, region));
		zassert_ok(zwave_radio_set_region(b, region));
		zassert_ok(zwave_radio_start(a, rx_cb, NULL));
		zassert_ok(zwave_radio_start(b, rx_cb, NULL));
		zassert_not_null(zwave_radio_region_channel(region, 0));
		for (uint8_t ch = 0; (plan = zwave_radio_region_channel(region, ch)) != NULL;
		     ch++) {
			for (int rate = 0; rate < ZWAVE_RADIO_RATE_COUNT; rate++) {
				if ((plan->rates & BIT(rate)) == 0) {
					continue;
				}
				/* With a CCA, to wait for the pauses of JP and KR. */
				zassert_ok(zwave_radio_tx(a, ch, rate, psdu, sizeof(psdu),
							  ZWAVE_RADIO_TX_CCA));
				zassert_ok(k_sem_take(&rx_sem, RX_WAIT),
					   "region %d channel %u rate %d", region, ch, rate);
				zassert_equal_ptr(last.dev, b);
				zassert_equal(last.channel, ch);
				zassert_equal(last.rate, rate);
			}
		}
		zassert_ok(zwave_radio_stop(a));
		zassert_ok(zwave_radio_stop(b));
	}
}

/** The EU plan of 5005 Table 3.1. */
ZTEST(zwave_radio, test_eu_plan)
{
	const struct zwave_radio_channel *f1 =
		zwave_radio_region_channel(ZWAVE_RADIO_REGION_EU, EU_CH_R3);
	const struct zwave_radio_channel *f2 =
		zwave_radio_region_channel(ZWAVE_RADIO_REGION_EU, EU_CH_R1_R2);

	zassert_equal(f1->freq_hz, MHZ(869) + KHZ(850));
	zassert_equal(f1->rates, BIT(ZWAVE_RADIO_RATE_R3));
	zassert_equal(f2->freq_hz, MHZ(868) + KHZ(400));
	zassert_equal(f2->rates, BIT(ZWAVE_RADIO_RATE_R1) | BIT(ZWAVE_RADIO_RATE_R2));
	zassert_is_null(zwave_radio_region_channel(ZWAVE_RADIO_REGION_COUNT, 0));
}

/** JP and KR: a pause after each transmission, and a CCA before it, asked for or not. */
ZTEST(zwave_radio, test_access)
{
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

		zassert_ok(zwave_radio_set_region(a, c->region));
		zassert_ok(zwave_radio_start(a, rx_cb, NULL));
		zassert_ok(zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu),
					  ZWAVE_RADIO_TX_CCA));
		start = k_uptime_get();
		zassert_ok(zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu),
					  ZWAVE_RADIO_TX_CCA));
		ms = k_uptime_delta(&start);
		zassert_true(IN_RANGE(ms, c->min_ms, c->min_ms + TX_MS), "region %d: %lld ms",
			     c->region, ms);
		zassert_ok(zwave_radio_tx_beam(a, 0, &beam, LONG_TX_MS));
		ms = k_uptime_delta(&start);
		zassert_true(ms >= c->min_ms + LONG_TX_MS - TX_MS, "region %d: beam %lld ms",
			     c->region, ms);

		/*
		 * Too late to be an answer: refused in the pause, and later done after a CCA. The
		 * pause of JP is over before the bridge gets here.
		 */
		if (c->region != ZWAVE_RADIO_REGION_JP) {
			zassert_equal(
				zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0),
				c->min_ms != 0 ? -EBUSY : 0);
		}
		k_msleep(c->min_ms);
		start = k_uptime_get();
		zassert_ok(zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0));
		TC_PRINT("region %d: %lld ms without asking for a CCA\n", c->region,
			 k_uptime_delta(&start));
		zassert_ok(zwave_radio_stop(a));
	}
}

/** A continuous beam from B, on channel 0. */
static void noise_fn(struct k_work *work)
{
	const struct zwave_radio_beam beam = {.node_id = 1};

	ARG_UNUSED(work);

	zassert_ok(zwave_radio_tx_beam(b, 0, &beam, LONG_TX_MS));
}

/** Runs @ref noise_fn. */
static K_WORK_DEFINE(noise_work, noise_fn);

/** JP and KR: what is not an answer is not sent into a busy channel, whatever the caller asks. */
ZTEST(zwave_radio, test_access_busy)
{
	static const enum zwave_radio_region regions[] = {ZWAVE_RADIO_REGION_JP,
							  ZWAVE_RADIO_REGION_KR};
	static const uint8_t psdu[MIN_PSDU] = {0x01};

	ARRAY_FOR_EACH(regions, i) {
		struct k_work_sync sync;

		zassert_ok(zwave_radio_set_region(a, regions[i]));
		zassert_ok(zwave_radio_set_region(b, regions[i]));
		zassert_ok(zwave_radio_start(a, rx_cb, NULL));
		zassert_ok(zwave_radio_start(b, rx_cb, NULL));
		k_work_submit(&noise_work);
		k_msleep(LONG_TX_MS / 2);
		zassert_equal(zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0),
			      -EBUSY);
		zassert_ok(zwave_radio_tx(a, 1, ZWAVE_RADIO_RATE_R3, psdu, sizeof(psdu), 0));
		k_work_flush(&noise_work, &sync);
		zassert_ok(zwave_radio_stop(a));
		zassert_ok(zwave_radio_stop(b));
	}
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
		zassert_true(ms < AIRTIME_MS, "no limit");
	}
	zassert_equal(ret, -EBUSY);

	return ms;
}

/** JP: the time on the air in an hour is limited, on each channel. */
ZTEST(zwave_radio, test_airtime)
{
	const struct zwave_radio_beam beam = {.node_id = 1};
	int64_t ms;

	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_JP));
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	/* Half of it at once, and the little that comes back meanwhile... */
	ms = use_airtime();
	TC_PRINT("%lld ms at once\n", ms);
	zassert_true(IN_RANGE(ms, AIRTIME_MS * 9 / 20, AIRTIME_MS * 11 / 20), "%lld ms", ms);
	zassert_ok(zwave_radio_tx_beam(a, 1, &beam, LONG_TX_MS), "the other channels are free");
	/* ...then as much as comes back: the other half in an hour. */
	k_msleep(AIRTIME_WAIT_MS);
	ms = use_airtime();
	TC_PRINT("%lld ms after a while\n", ms);
	zassert_true(IN_RANGE(ms, LONG_FRAME_MS,
			      AIRTIME_MS / 2 / SEC_PER_HOUR * AIRTIME_WAIT_MS / MSEC_PER_SEC +
				      2 * LONG_FRAME_MS),
		     "%lld ms", ms);
}

/** The signal strength B measures of a frame A sends at 20 dBm on a plan. */
static int8_t rssi_on(enum zwave_radio_region region)
{
	static const uint8_t psdu[8];

	zassert_ok(zwave_radio_set_region(a, region));
	zassert_ok(zwave_radio_set_region(b, region));
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_ok(zwave_radio_start(b, rx_cb, NULL));
	zassert_ok(zwave_radio_tx(a, 1, ZWAVE_RADIO_RATE_R2, psdu, sizeof(psdu), 0));
	zassert_ok(k_sem_take(&rx_sem, RX_WAIT));
	zassert_ok(zwave_radio_stop(a));
	zassert_ok(zwave_radio_stop(b));

	return last.rssi_dbm;
}

/** Europe: at most 14 dBm, whatever is asked for (EN 300 220-2 Table 4). */
ZTEST(zwave_radio, test_eu_power)
{
	int8_t us;

	zassert_ok(zwave_radio_set_tx_power(a, 20));
	us = rssi_on(ZWAVE_RADIO_REGION_US);
	zassert_within(us - rssi_on(ZWAVE_RADIO_REGION_EU), 20 - 14, 1);
	/* What was asked for comes back with the plan. */
	zassert_within(rssi_on(ZWAVE_RADIO_REGION_US), us, 1);
	zassert_ok(zwave_radio_set_tx_power(a, CONFIG_ZWAVE_RADIO_SILABS_EFR32_TX_POWER_DBM));
}

/**
 * Europe: the duty cycle of each band, 0.1 % on 864 MHz and 1 % on the other channels, with the
 * ACKs, which go without a CCA.
 */
ZTEST(zwave_radio, test_eu_duty_cycle)
{
	static const uint8_t psdu[MAX_PSDU_LR1];
	/* Half of 3.6 s can be used at once. */
	const int64_t at_once_ms = 1800;
	const struct zwave_radio_beam beam = {.node_id = LR_NODE};
	int64_t start, ms = 0;
	int ret;

	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU_LR_A));
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_ok(zwave_radio_tx_beam(a, LR_CH, &beam, ZWAVE_MAC_FL_1000MS + 100));
	zassert_equal(zwave_radio_tx_beam(a, LR_CH, &beam, ZWAVE_MAC_FL_1000MS + 100), -EBUSY,
		      "a second beam");
	/* What the first one left goes on frames. */
	start = k_uptime_get();
	while ((ret = zwave_radio_tx(a, LR_CH, ZWAVE_RADIO_RATE_LR1, psdu, sizeof(psdu), 0)) == 0) {
		zassert_true(k_uptime_get() - start < at_once_ms, "no limit");
	}
	zassert_equal(ret, -EBUSY);
	ms = k_uptime_get() - start;
	zassert_true(IN_RANGE(ms, 100, at_once_ms - ZWAVE_MAC_FL_1000MS), "%lld ms", ms);
	zassert_ok(zwave_radio_tx(a, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2, psdu, 8, 0),
		   "another band is free");
}

/** Europe: the time used on a frequency counts on it in every plan that has it. */
ZTEST(zwave_radio, test_eu_duty_cycle_plans)
{
	const struct zwave_radio_beam beam = {.node_id = LR_NODE};

	/* 864 MHz is LR_CH of the controller's plan and channel 0 of that of both channels. */
	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU_LR_A));
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_ok(zwave_radio_tx_beam(a, LR_CH, &beam, ZWAVE_MAC_FL_1000MS + 100));
	zassert_ok(zwave_radio_stop(a));
	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_EU_LR));
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_equal(zwave_radio_tx_beam(a, 0, &beam, ZWAVE_MAC_FL_1000MS + 100), -EBUSY);
	zassert_ok(zwave_radio_tx_beam(a, 1, &beam, ZWAVE_MAC_FL_1000MS + 100), "866 MHz");
}

/** Long Range: the channels of 5009 Table 5.1 and 5005 clause 4, and the length of a frame. */
ZTEST(zwave_radio, test_lr_plan)
{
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

		zassert_equal(plan->freq_hz, c->freq_hz);
		zassert_equal(plan->rates, BIT(ZWAVE_RADIO_RATE_LR1));
	}
	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_US_LR_A));
	zassert_ok(zwave_radio_set_region(b, ZWAVE_RADIO_REGION_US_LR));
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_ok(zwave_radio_start(b, rx_cb, NULL));
	zassert_equal(zwave_radio_tx(a, 0, ZWAVE_RADIO_RATE_LR1, psdu, sizeof(psdu), 0), -EINVAL);
	zassert_equal(zwave_radio_tx(a, LR_CH, ZWAVE_RADIO_RATE_LR1, psdu, MAX_PSDU_LR1 + 1, 0),
		      -EINVAL);
	zassert_ok(zwave_radio_tx(a, LR_CH, ZWAVE_RADIO_RATE_LR1, psdu, MAX_PSDU_LR1, 0));
	zassert_ok(k_sem_take(&rx_sem, RX_WAIT));
	zassert_equal(last.len, MAX_PSDU_LR1);
	zassert_equal(last.channel, 0);
}

/** The beam @ref lr_beam_fn sends. */
static const struct zwave_radio_beam lr_beam = {
	.node_id = LR_NODE, .home_id_hash = 0x55, .tx_power = 9};
/** Its channel. */
static uint8_t lr_beam_channel;

/** A beam of Long Range from B. */
static void lr_beam_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	zassert_ok(zwave_radio_tx_beam(b, lr_beam_channel, &lr_beam, LONG_TX_MS));
}

/** Runs @ref lr_beam_fn. */
static K_WORK_DEFINE(lr_beam_work, lr_beam_fn);

/** Long Range: a beam is found on either channel, with all its fields (5009 clause 6.3.6). */
ZTEST(zwave_radio, test_lr_beam)
{
	zassert_ok(zwave_radio_set_region(a, ZWAVE_RADIO_REGION_US_LR));
	zassert_ok(zwave_radio_set_region(b, ZWAVE_RADIO_REGION_US_LR));
	zassert_ok(zwave_radio_start(b, rx_cb, NULL));
	/* A radio checks for beams once it was on, as that of a node was. */
	zassert_ok(zwave_radio_start(a, rx_cb, NULL));
	zassert_ok(zwave_radio_stop(a));
	for (lr_beam_channel = 0; lr_beam_channel < 2; lr_beam_channel++) {
		struct zwave_radio_beam beam;
		struct k_work_sync sync;

		zassert_equal(zwave_radio_receive_beam(a, LR_NODE, &beam), -ENOMSG);
		k_work_submit(&lr_beam_work);
		k_msleep(LONG_TX_MS / 4);
		zassert_equal(zwave_radio_receive_beam(a, LR_NODE + 1, &beam), -ENOMSG);
		zassert_ok(zwave_radio_receive_beam(a, LR_NODE, &beam));
		zassert_equal(beam.node_id, lr_beam.node_id);
		zassert_equal(beam.home_id_hash, lr_beam.home_id_hash);
		zassert_equal(beam.tx_power, lr_beam.tx_power);
		zassert_equal(beam.channel, lr_beam_channel);
		k_work_flush(&lr_beam_work, &sync);
	}
}

ZTEST_SUITE(zwave_radio, NULL, NULL, before, NULL, NULL);
