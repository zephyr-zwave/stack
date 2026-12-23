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
#define MAX_PSDU_R3 (ZWAVE_RADIO_MAX_FRAME_SIZE - ZWAVE_RADIO_FCS_SIZE_R3)

/** Longest PSDU without FCS at R1 and R2. */
#define MAX_PSDU_R1_R2 (ZWAVE_RADIO_MAX_FRAME_SIZE_R1_R2 - ZWAVE_RADIO_FCS_SIZE_R1_R2)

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
				zassert_ok(zwave_radio_tx(a, ch, rate, psdu, sizeof(psdu), 0));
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

ZTEST_SUITE(zwave_radio, NULL, NULL, before, NULL, NULL);
