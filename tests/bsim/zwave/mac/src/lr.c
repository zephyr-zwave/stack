/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Tests of Long Range after the MAC Layer Test Specification (5007), on simulated radios.
 *
 * A is a controller, on a plan with classic channels and one of Long Range. B is an end node, on
 * the plan with both channels of Long Range. C, there too, has no MAC: it records every frame and
 * sends crafted ones, as the frame generator of 5007.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>
#include <zephyr/zwave/mac.h>

#include "zwave_radio_remote.h"

/** HomeID of A and B. */
#define HOME_ID          0xC0FFEE01
/** HomeID hash of it: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (5009 6.3.6.4). */
#define HOME_ID_HASH     0x2F
/** NodeID of B. */
#define NODE_B           0x123
/** NodeID no node has. */
#define NODE_NONE        0x124
/** Channel of Long Range in A's plan. */
#define A_CHANNEL        2
/** Channels in B's and C's plan. */
#define CHANNELS         2
/** Sequence number of the test frames: more than classic frames can have. */
#define SEQ              0xA5
/** aMacLRMaxFrameRetries (5009 Table 6.32). */
#define RETRIES          2
/** aMacLRMaxFrameRetriesSecondary. */
#define RETRIES_OTHER    1
/** aMacLRMinCCARetryDuration, in ms. */
#define CCA_RETRY_MS     110
/** aMacLRMinRetransmitDelay and aMacLRMaxRetransmitDelay, in ms (5009 Table 6.33). */
#define BACKOFF_MIN_MS   10
#define BACKOFF_MAX_MS   40
/** Air time of the frame that is sent again and the wait for its ACK, in ms. */
#define FRAME_MS         5
#define ACK_WAIT_MS      (6 + CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US / USEC_PER_MSEC)
/** Scheduling slack allowed, in ms. */
#define SLACK_MS         5
/** How long the medium may take to settle after a send. */
#define SETTLE           K_MSEC(50)
/** Power without anything known of the other node, in dBm. */
#define FULL_DBM         CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM
/** The lowest power, in dBm. */
#define MIN_DBM          (-10)
/** Loss of the simulated paths, in dB. */
#define LOSS_DB          50
/** Noise that takes a power between those two, and that power. */
#define NOISE_MID_DBM    (-75)
#define MID_DBM          (-5)
/** Time until a node tells the noise its radio measures, and until its average follows. */
#define NOISE_FIRST_MS   2500
#define NOISE_AVERAGE_MS 25000
/** Length of a beam fragment, in ms (5009 6.3.7), and time from one to the next. */
#define FRAGMENT_MIN_MS  110
#define FRAGMENT_MAX_MS  115
#define PERIOD_MIN_MS    190
#define PERIOD_MAX_MS    200
/** How much shorter a fragment looks to beam checks: the first needs a whole beam frame. */
#define CHECK_MS         3
/** Fragments in a whole beam, of 3000 ms. */
#define FRAGMENTS        16
/** How long an FL node stays awake after communicating, in ms. */
#define FL_AWAKE_MS      2000
/** Most frames recorded per test. */
#define MAX_LOG          16
/** First byte of the payload in an MPDU. */
#define OFF_PAYLOAD      12
/** Byte of the MPDU with the frame control field. */
#define OFF_FC           8
/** Byte of the MPDU with the length. */
#define OFF_LEN          7

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));
static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));
static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** No Operation, the payload of most tests of 5007. */
static const uint8_t nop[] = {0x00};

/** MAC of the controller. */
static struct zwave_mac mac_a;
/** MAC of the end node. */
static struct zwave_mac mac_b;

/** Frames seen by radio C, in order; payload pointers are not kept. */
static struct {
	/** When it arrived, in ms. */
	int64_t time_ms;
	/** The frame. */
	struct zwave_mac_frame f;
	/** Its signal strength. */
	int8_t rssi_dbm;
} c_log[MAX_LOG];
/** Entries in @ref c_log. */
static size_t c_log_len;
/** Frames delivered to B, and the last one. */
static size_t b_rx_len;
static struct zwave_mac_frame b_rx;
/** Frames delivered to A. */
static size_t a_rx_len;

/** Radio C: record the frame. */
static void c_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx, void *user)
{
	struct zwave_mac_frame f;

	ARG_UNUSED(dev);
	ARG_UNUSED(user);

	zassert_ok(zwave_mac_decode(rx->psdu, rx->len, rx->rate, false, &f));
	f.channel = rx->channel;
	if (c_log_len < MAX_LOG) {
		c_log[c_log_len].time_ms = k_uptime_get();
		c_log[c_log_len].rssi_dbm = rx->rssi_dbm;
		c_log[c_log_len++].f = f;
	}
}

/** MAC callback of B: record the frame. */
static void b_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(mac);
	ARG_UNUSED(user_data);

	b_rx = *f;
	b_rx_len++;
}

/** MAC callback of A: count the frame. */
static void a_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(mac);
	ARG_UNUSED(f);
	ARG_UNUSED(user_data);

	a_rx_len++;
}

/** Put A on its plan and B and C on theirs, all started; logs empty. */
static void use_regions(enum zwave_radio_region controller, enum zwave_radio_region node)
{
	(void)zwave_mac_stop(&mac_a);
	(void)zwave_mac_stop(&mac_b);
	(void)zwave_radio_stop(radio_c);
	zassert_ok(zwave_mac_init(&mac_a, radio_a, a_cb, NULL));
	zassert_ok(zwave_mac_init(&mac_b, radio_b, b_cb, NULL));
	zassert_ok(zwave_mac_set_address(&mac_a, HOME_ID, ZWAVE_NODE_ID_CONTROLLER));
	zassert_ok(zwave_mac_set_address(&mac_b, HOME_ID, NODE_B));
	zassert_ok(zwave_mac_set_region(&mac_a, controller));
	zassert_ok(zwave_mac_set_region(&mac_b, node));
	zassert_ok(zwave_radio_set_region(radio_c, node));
	zassert_ok(zwave_mac_start(&mac_a));
	zassert_ok(zwave_mac_start(&mac_b));
	zassert_ok(zwave_radio_start(radio_c, c_rx, NULL));
	c_log_len = 0;
	a_rx_len = 0;
	b_rx_len = 0;
}

/** Before each test: the US plans, A on channel A. */
static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)zwave_mac_init(&mac_a, radio_a, NULL, NULL);
	(void)zwave_mac_init(&mac_b, radio_b, NULL, NULL);
	use_regions(ZWAVE_RADIO_REGION_US_LR_A, ZWAVE_RADIO_REGION_US_LR);
}

/** Stop the MACs, whose work must not outlive a test. */
static void after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)zwave_mac_stop(&mac_a);
	(void)zwave_mac_stop(&mac_b);
}

/** Send a No Operation Command in Long Range and let the medium settle. */
static int send(struct zwave_mac *mac, struct zwave_mac_tx tx)
{
	int ret;

	tx.rate = ZWAVE_RADIO_RATE_LR1;
	tx.seq = tx.seq == 0 ? SEQ : tx.seq;
	tx.payload = nop;
	tx.payload_len = sizeof(nop);
	ret = zwave_mac_send(mac, &tx);
	k_sleep(SETTLE);

	return ret;
}

/** Send one from A to a node, with an ACK asked for. */
static int send_a(uint16_t dst)
{
	return send(&mac_a, (struct zwave_mac_tx){.dst = dst, .ack_req = true});
}

/** Send a crafted MPDU from C on its channel 0; how many frames it brought about. */
static size_t c_sends(const uint8_t *psdu, size_t len)
{
	b_rx_len = 0;
	c_log_len = 0;
	zassert_ok(zwave_radio_tx(radio_c, 0, ZWAVE_RADIO_RATE_LR1, psdu, len, 0));
	k_sleep(SETTLE);

	return c_log_len;
}

/** The same for a frame to be encoded. */
static size_t c_sends_frame(struct zwave_mac_frame f)
{
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len;

	f.home_id = f.home_id == 0 ? HOME_ID : f.home_id;
	f.header_type = ZWAVE_MAC_HDR_SINGLECAST;
	f.seq = SEQ;
	f.payload = nop;
	f.payload_len = sizeof(nop);
	len = zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, psdu, sizeof(psdu));
	zassert_true(len > 0);

	return c_sends(psdu, len);
}

/** 5007 3.12, 3.16 to 3.23: singlecasts and ACKs on both channels of both regions. */
ZTEST(zwave_lr, test_ack)
{
	static const struct {
		enum zwave_radio_region controller;
		enum zwave_radio_region node;
		uint8_t channel;
	} cases[] = {
		{ZWAVE_RADIO_REGION_US_LR_A, ZWAVE_RADIO_REGION_US_LR, 0},
		{ZWAVE_RADIO_REGION_US_LR_B, ZWAVE_RADIO_REGION_US_LR, 1},
		{ZWAVE_RADIO_REGION_EU_LR_A, ZWAVE_RADIO_REGION_EU_LR, 0},
		{ZWAVE_RADIO_REGION_EU_LR_B, ZWAVE_RADIO_REGION_EU_LR, 1},
	};

	ARRAY_FOR_EACH_PTR(cases, c) {
		const struct zwave_mac_frame *f = &c_log[0].f;

		use_regions(c->controller, c->node);
		zassert_ok(send_a(NODE_B), "case %d", (int)(c - cases));
		zassert_equal(b_rx_len, 1);
		zassert_equal(c_log_len, 2, "data and ACK, got %zu frames", c_log_len);
		zassert_equal(f->src, ZWAVE_NODE_ID_CONTROLLER);
		zassert_equal(f->dst, NODE_B);
		zassert_equal(f->channel, c->channel);
		zassert_equal(f->tx_power_dbm, FULL_DBM);
		zassert_equal(f->noise_dbm, ZWAVE_MAC_DBM_UNKNOWN);
		f = &c_log[1].f;
		zassert_equal(f->header_type, ZWAVE_MAC_HDR_ACK);
		zassert_equal(f->home_id, HOME_ID);
		zassert_equal(f->src, NODE_B);
		zassert_equal(f->dst, ZWAVE_NODE_ID_CONTROLLER);
		zassert_equal(f->seq, SEQ);
		zassert_equal(f->channel, c->channel);
		zassert_false(f->ack_req);
		zassert_equal(f->acked_rssi_dbm, FULL_DBM - LOSS_DB);

		/* B answers where it heard A (5009 clause 6.5.1.4). */
		zassert_ok(send(&mac_b, (struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_CONTROLLER,
							      .ack_req = true}));
		zassert_equal(a_rx_len, 1);
		zassert_equal(c_log_len, 4);
		zassert_equal(c_log[2].f.channel, c->channel);
	}
}

/** The controller's plan has classic nodes and those of Long Range at once. */
ZTEST(zwave_lr, test_classic_too)
{
	struct zwave_mac_tx tx = {
		.dst = 2,
		.seq = 1,
		.ack_req = true,
		.channel = 1,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = nop,
		.payload_len = sizeof(nop),
	};

	zassert_ok(zwave_mac_stop(&mac_b));
	zassert_ok(zwave_mac_set_region(&mac_b, ZWAVE_RADIO_REGION_US));
	zassert_ok(zwave_mac_set_address(&mac_b, HOME_ID, tx.dst));
	zassert_ok(zwave_mac_start(&mac_b));
	zassert_ok(zwave_mac_send(&mac_a, &tx));
	tx.channel = 0;
	tx.rate = ZWAVE_RADIO_RATE_R3;
	zassert_ok(zwave_mac_send(&mac_a, &tx));
	zassert_equal(b_rx_len, 2);
	zassert_equal(c_log_len, 0, "C heard classic frames");
	zassert_equal(send_a(NODE_B), -ETIMEDOUT);
	zassert_equal(c_log_len, 1 + RETRIES);
}

/** 5007 3.24: a broadcast reaches B and is not acknowledged. */
ZTEST(zwave_lr, test_broadcast)
{
	zassert_ok(send(&mac_a, (struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_LR_BROADCAST}));
	zassert_equal(b_rx_len, 1);
	zassert_equal(b_rx.dst, ZWAVE_NODE_ID_LR_BROADCAST);
	zassert_equal(c_log_len, 1);
	/* Also if someone asks for an ACK. */
	zassert_equal(c_sends_frame((struct zwave_mac_frame){.src = ZWAVE_NODE_ID_CONTROLLER,
							     .dst = ZWAVE_NODE_ID_LR_BROADCAST,
							     .ack_req = true}),
		      0);
}

/** 5007 3.13: any source gets its ACK, NodeID 0 too, but not a reserved one. */
ZTEST(zwave_lr, test_source)
{
	static const struct {
		uint16_t src;
		bool ok;
	} cases[] = {{0x000, true},  {0x100, true},  {0xFA0, true}, {0xFA5, true},
		     {0xFA6, false}, {0xFFE, false}, {0xFFF, false}};

	ARRAY_FOR_EACH_PTR(cases, c) {
		zassert_equal(c_sends_frame((struct zwave_mac_frame){
				      .src = c->src, .dst = NODE_B, .ack_req = true}),
			      c->ok, "source %x", c->src);
		zassert_equal(b_rx_len, c->ok, "source %x", c->src);
		if (c->ok) {
			zassert_equal(c_log[0].f.dst, c->src);
		}
	}
}

/** 5007 3.28: frames for other nodes, reserved NodeIDs and other domains are left alone. */
ZTEST(zwave_lr, test_destination)
{
	/* The first has the low 8 bits of B's, the second those of the broadcast NodeID. */
	static const uint16_t others[] = {NODE_B & UINT8_MAX, 0x1FF, NODE_NONE, 0xFA6, 0xFFE};

	ARRAY_FOR_EACH(others, i) {
		zassert_equal(c_sends_frame((struct zwave_mac_frame){
				      .src = 0x100, .dst = others[i], .ack_req = true}),
			      0, "destination %x", others[i]);
		zassert_equal(b_rx_len, 0);
	}
	zassert_equal(c_sends_frame((struct zwave_mac_frame){
			      .home_id = HOME_ID ^ 1, .src = 1, .dst = NODE_B, .ack_req = true}),
		      0);
	zassert_equal(b_rx_len, 0);
}

/** 5007 3.29: a frame whose Length field is not its length is ignored. */
ZTEST(zwave_lr, test_length)
{
	const struct zwave_mac_frame f = {
		.home_id = HOME_ID,
		.src = ZWAVE_NODE_ID_CONTROLLER,
		.dst = NODE_B,
		.header_type = ZWAVE_MAC_HDR_SINGLECAST,
		.ack_req = true,
		.payload = nop,
		.payload_len = sizeof(nop),
	};
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const int len = zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, psdu, sizeof(psdu));

	zassert_equal(c_sends(psdu, len), 1);
	/* The radio takes as many bytes as the field says: then the FCS does not match. */
	psdu[OFF_LEN]++;
	zassert_equal(c_sends(psdu, len), 0);
	zassert_equal(b_rx_len, 0);
	psdu[OFF_LEN] = UINT8_MAX;
	zassert_equal(c_sends(psdu, len), 0);
	zassert_equal(b_rx_len, 0);
}

/** 5007 3.11: a controller tries three times, with the same number and random delays. */
ZTEST(zwave_lr, test_retransmission)
{
	zassert_equal(send_a(NODE_NONE), -ETIMEDOUT);
	zassert_equal(c_log_len, 1 + RETRIES);
	for (size_t i = 0; i < c_log_len; i++) {
		zassert_equal(c_log[i].f.seq, SEQ);
		zassert_equal(c_log[i].f.channel, 0);
		if (i > 0) {
			const int64_t gap = c_log[i].time_ms - c_log[i - 1].time_ms;

			zassert_true(IN_RANGE(gap, BACKOFF_MIN_MS + FRAME_MS,
					      BACKOFF_MAX_MS + ACK_WAIT_MS + FRAME_MS + SLACK_MS),
				     "%lld ms", gap);
		}
	}
}

/** 5009 6.5.1.5.4: an end node tries once more on the other channel, which then is its own. */
ZTEST(zwave_lr, test_secondary_channel)
{
	const struct zwave_mac_tx tx = {.dst = ZWAVE_NODE_ID_CONTROLLER, .ack_req = true};

	use_regions(ZWAVE_RADIO_REGION_US_LR_B, ZWAVE_RADIO_REGION_US_LR);
	zassert_ok(send(&mac_b, tx));
	zassert_equal(c_log_len, 1 + RETRIES + RETRIES_OTHER + 1);
	for (size_t i = 0; i <= RETRIES; i++) {
		zassert_equal(c_log[i].f.channel, 0);
	}
	zassert_equal(c_log[1 + RETRIES].f.channel, 1);

	c_log_len = 0;
	zassert_ok(send(&mac_b, tx));
	zassert_equal(c_log_len, 2);
	zassert_equal(c_log[0].f.channel, 1);

	zassert_ok(zwave_mac_stop(&mac_a));
	c_log_len = 0;
	zassert_equal(send(&mac_b, tx), -ETIMEDOUT);
	zassert_equal(c_log_len, 1 + RETRIES + RETRIES_OTHER);
	zassert_equal(c_log[c_log_len - 1].f.channel, 0);
}

/** 5009 6.5.1.2.1: the power falls to what the path takes, and rises when an ACK is missing. */
ZTEST(zwave_lr, test_tx_power)
{
	zassert_ok(send_a(NODE_B));
	zassert_equal(c_log[0].f.tx_power_dbm, FULL_DBM);
	zassert_equal(c_log[1].f.tx_power_dbm, MIN_DBM);
	c_log_len = 0;
	zassert_ok(send_a(NODE_B));
	zassert_equal(c_log[0].f.tx_power_dbm, MIN_DBM);
	zassert_equal(c_log[0].rssi_dbm, MIN_DBM - LOSS_DB, "the field says it, the radio not");
	/* B took that for the same frame again, its ACK lost. */
	zassert_equal(c_log[1].f.tx_power_dbm, FULL_DBM);

	c_log_len = 0;
	zassert_ok(zwave_mac_stop(&mac_b));
	zassert_equal(send_a(NODE_B), -ETIMEDOUT);
	zassert_equal(c_log[0].f.tx_power_dbm, MIN_DBM);
	zassert_equal(c_log[1].f.tx_power_dbm, FULL_DBM);
	zassert_equal(c_log[2].f.tx_power_dbm, FULL_DBM);

	/* Nothing is known of another node, nor of them all. */
	c_log_len = 0;
	zassert_equal(send_a(NODE_NONE), -ETIMEDOUT);
	zassert_equal(c_log[0].f.tx_power_dbm, FULL_DBM);
}

/** 5007 3.19 and 3.20: frames tell the average noise, and the other node's power follows it. */
ZTEST(zwave_lr, test_noise_floor)
{
	struct zwave_mac_tx tx = {.dst = NODE_B, .ack_req = true, .seq = 1};

	zwave_radio_remote_set_noise(radio_a, NOISE_MID_DBM - 10);
	k_msleep(NOISE_FIRST_MS);
	zassert_ok(send(&mac_a, tx));
	zassert_equal(c_log[0].f.noise_dbm, NOISE_MID_DBM - 10);
	zassert_equal(c_log[1].f.tx_power_dbm, MIN_DBM);
	/* An average does not jump... */
	zwave_radio_remote_set_noise(radio_a, NOISE_MID_DBM);
	k_msleep(NOISE_FIRST_MS);
	c_log_len = 0;
	tx.seq++;
	zassert_ok(send(&mac_a, tx));
	zassert_true(IN_RANGE(c_log[0].f.noise_dbm, NOISE_MID_DBM - 9, NOISE_MID_DBM - 4), "%d",
		     c_log[0].f.noise_dbm);
	/* ...but gets there. */
	k_msleep(NOISE_AVERAGE_MS);
	c_log_len = 0;
	tx.seq++;
	zassert_ok(send(&mac_a, tx));
	zassert_within(c_log[0].f.noise_dbm, NOISE_MID_DBM, 1);
	zassert_within(c_log[1].f.tx_power_dbm, MID_DBM, 1);
	zwave_radio_remote_set_noise(radio_a, 0);
}

/** Channel @ref noise_fn keeps busy. */
static uint8_t noise_channel;

/** A beam of C to a node that is not there, long enough for NO_CCA. */
static void noise_fn(struct k_work *work)
{
	const struct zwave_radio_beam beam = {.node_id = NODE_NONE};

	ARG_UNUSED(work);

	zassert_ok(zwave_radio_tx_beam(radio_c, noise_channel, &beam, 3 * CCA_RETRY_MS));
}

/** Runs @ref noise_fn. */
static K_WORK_DEFINE(noise_work, noise_fn);

/** 5009 6.5.1.1: NO_CCA after macLRCCARetryDuration, but only on the channel in use. */
ZTEST(zwave_lr, test_cca)
{
	struct k_work_sync sync;

	for (noise_channel = 0; noise_channel < CHANNELS; noise_channel++) {
		int64_t start;
		int ret;

		k_work_submit(&noise_work);
		k_sleep(SETTLE);
		start = k_uptime_get();
		ret = zwave_mac_send(&mac_a, &(struct zwave_mac_tx){.dst = NODE_B,
								    .ack_req = true,
								    .seq = SEQ,
								    .rate = ZWAVE_RADIO_RATE_LR1,
								    .payload = nop,
								    .payload_len = sizeof(nop)});
		if (noise_channel == 0) {
			zassert_equal(ret, -EBUSY);
			zassert_true(IN_RANGE(k_uptime_get() - start, CCA_RETRY_MS,
					      CCA_RETRY_MS + BACKOFF_MAX_MS + SLACK_MS),
				     "%lld ms", k_uptime_get() - start);
		} else {
			zassert_ok(ret);
		}
		k_work_flush(&noise_work, &sync);
	}
}

/** What the MAC refuses: 5009 has neither multicast, routing nor other NodeIDs. */
ZTEST(zwave_lr, test_bad_requests)
{
	static const uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE];
	const struct zwave_mac_tx bad[] = {
		{.dst = 2},
		{.dst = 0xFF},
		{.dst = ZWAVE_NODE_ID_LR_VIRTUAL_MAX + 1},
		{.dst = ZWAVE_NODE_ID_LR_BROADCAST, .ack_req = true},
		{.dst = NODE_B, .mcast_mask = mask},
		{.dst = NODE_B, .routed = true},
		{.dst = NODE_B, .explore = true},
	};

	ARRAY_FOR_EACH(bad, i) {
		zassert_equal(send(&mac_a, bad[i]), -EINVAL, "request %zu", i);
	}
	zassert_equal(zwave_mac_send(&mac_a, &(struct zwave_mac_tx){.dst = NODE_B,
								    .rate = ZWAVE_RADIO_RATE_LR1}),
		      -EINVAL, "no payload");
	zassert_equal(zwave_mac_set_address(&mac_b, HOME_ID, 0xFF), -EINVAL);
	zassert_equal(zwave_mac_set_address(&mac_b, HOME_ID, ZWAVE_NODE_ID_LR_MAX + 1), -EINVAL);
	zassert_equal(c_log_len, 0);
}

/** Put B to sleep as an FL node. */
static void b_sleeps(void)
{
	zassert_ok(zwave_mac_stop(&mac_b));
	zassert_ok(zwave_mac_set_fl(&mac_b, ZWAVE_MAC_FL_1000MS));
	zassert_ok(zwave_mac_start(&mac_b));
	zwave_mac_allow_sleep(&mac_b, true);
	k_msleep(FL_AWAKE_MS + SLACK_MS);
	c_log_len = 0;
}

/** Send a whole fragmented beam from C to sleeping node B; how many frames came. */
static size_t c_fragments(uint16_t node_id, uint8_t hash)
{
	const struct zwave_radio_beam beam = {.node_id = node_id, .home_id_hash = hash};

	c_log_len = 0;
	for (uint8_t i = 0; i < FRAGMENTS - 1; i++) {
		const k_timepoint_t next = sys_timepoint_calc(K_MSEC(PERIOD_MIN_MS));

		zassert_ok(zwave_radio_tx_beam(radio_c, i % CHANNELS, &beam, FRAGMENT_MIN_MS));
		k_sleep(sys_timepoint_timeout(next));
	}

	return c_log_len;
}

/** 5007 3.34: the beams an FL node takes and acknowledges. */
ZTEST(zwave_lr, test_fl_beam)
{
	b_sleeps();
	zassert_equal(send_a(NODE_B), -ETIMEDOUT, "B is awake");
	zassert_equal(c_fragments(NODE_NONE, HOME_ID_HASH), 0);
	zassert_equal(c_fragments(NODE_B, HOME_ID_HASH ^ 1), 0);
	/* That of a classic beam without a hash is like any other here. */
	zassert_equal(c_fragments(NODE_B, 0x55), 0);
	zassert_equal(c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH), 0);
	zassert_equal(send_a(NODE_B), -ETIMEDOUT, "B woke up");

	zwave_mac_set_lr_fl_broadcast(&mac_b, true);
	zassert_equal(c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH), 1);
	zassert_ok(send_a(NODE_B));
	b_sleeps();
	zassert_equal(c_fragments(NODE_B, HOME_ID_HASH), 1);
	zassert_equal(c_log[0].f.header_type, ZWAVE_MAC_HDR_ACK);
	zassert_equal(c_log[0].f.src, NODE_B);
	zassert_equal(c_log[0].f.dst, ZWAVE_NODE_ID_CONTROLLER);
	zassert_equal(c_log[0].f.acked_rssi_dbm, ZWAVE_MAC_DBM_UNKNOWN);
	zassert_ok(send_a(NODE_B));
}

/** 5007 3.27: the ACK of B ends the beam of a controller on either channel; the frame follows. */
ZTEST(zwave_lr, test_beam)
{
	static const enum zwave_radio_region regions[] = {ZWAVE_RADIO_REGION_US_LR_A,
							  ZWAVE_RADIO_REGION_US_LR_B};

	ARRAY_FOR_EACH(regions, i) {
		int64_t start;

		use_regions(regions[i], ZWAVE_RADIO_REGION_US_LR);
		b_sleeps();
		start = k_uptime_get();
		zassert_ok(send(&mac_a, (struct zwave_mac_tx){.dst = NODE_B,
							      .ack_req = true,
							      .wake_up_ms = ZWAVE_MAC_FL_1000MS}));
		zassert_true(k_uptime_get() - start < FL_AWAKE_MS, "%lld ms",
			     k_uptime_get() - start);
		zassert_equal(c_log_len, 3, "ACK, data and ACK, got %zu frames", c_log_len);
		zassert_equal(c_log[0].f.src, NODE_B);
		zassert_equal(c_log[0].f.header_type, ZWAVE_MAC_HDR_ACK);
		zassert_equal(c_log[1].f.src, ZWAVE_NODE_ID_CONTROLLER);
		zassert_equal(c_log[1].f.channel, i);
		zassert_equal(c_log[2].f.src, NODE_B);
	}
}

/** Send from A to a sleeping node that is not there. */
static void beam_none_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	(void)send(&mac_a,
		   (struct zwave_mac_tx){.dst = NODE_NONE, .wake_up_ms = ZWAVE_MAC_FL_1000MS});
}

/** Runs @ref beam_none_fn. */
static K_WORK_DEFINE(beam_none_work, beam_none_fn);

/** 5007 3.26 and 3.27: contents, length, spacing and channels of an unanswered beam. */
ZTEST(zwave_lr, test_beam_timing)
{
	struct zwave_radio_beam beam;
	struct k_work_sync sync;
	int64_t first = 0;
	int64_t last = 0;
	int64_t on_air = 0;
	bool on = false;
	uint8_t n = 0;

	zassert_ok(zwave_radio_stop(radio_c));
	k_work_submit(&beam_none_work);
	do {
		bool heard = zwave_radio_receive_beam(radio_c, NODE_NONE, &beam) == 0;
		int64_t now = k_uptime_get();

		if (heard && !on) {
			zassert_equal(beam.home_id_hash, HOME_ID_HASH);
			/* 0 dBm is between the codes 1 and 2 (5009 Table 6.31). */
			zassert_equal(beam.tx_power, 1);
			zassert_equal(beam.channel, n % CHANNELS);
			first = n++ == 0 ? now : first;
			last = now;
		} else if (!heard && on) {
			on_air += now - last;
		}
		on = heard;
	} while (k_work_busy_get(&beam_none_work) != 0);
	k_work_cancel_sync(&beam_none_work, &sync);

	TC_PRINT("%u fragments, %lld ms on air, %lld ms apart\n", n, on_air / n,
		 (last - first) / (n - 1));
	zassert_equal(n, FRAGMENTS);
	zassert_true(IN_RANGE(on_air / n, FRAGMENT_MIN_MS - CHECK_MS, FRAGMENT_MAX_MS));
	zassert_true(IN_RANGE((last - first) / (n - 1), PERIOD_MIN_MS, PERIOD_MAX_MS));
}

/** A beam whose one channel has used its time goes whole on the other one. */
ZTEST(zwave_lr, test_beam_one_channel)
{
	const struct zwave_radio_beam used = {.node_id = NODE_NONE};
	struct zwave_radio_beam beam;
	struct k_work_sync sync;
	bool on = false;
	uint8_t n = 0;

	/* Use up 864 MHz, channel 0 of the plan with both. */
	use_regions(ZWAVE_RADIO_REGION_EU_LR_B, ZWAVE_RADIO_REGION_EU_LR);
	zassert_ok(zwave_mac_stop(&mac_a));
	zassert_ok(zwave_radio_set_region(radio_a, ZWAVE_RADIO_REGION_EU_LR));
	zassert_ok(zwave_radio_start(radio_a, c_rx, NULL));
	while (zwave_radio_tx_beam(radio_a, 0, &used, FRAGMENT_MIN_MS) == 0) {
	}
	zassert_ok(zwave_radio_stop(radio_a));
	use_regions(ZWAVE_RADIO_REGION_EU_LR_B, ZWAVE_RADIO_REGION_EU_LR);

	zassert_ok(zwave_radio_stop(radio_c));
	k_work_submit(&beam_none_work);
	do {
		bool heard = zwave_radio_receive_beam(radio_c, NODE_NONE, &beam) == 0;

		if (heard && !on) {
			zassert_equal(beam.channel, 1);
			n++;
		}
		on = heard;
	} while (k_work_busy_get(&beam_none_work) != 0);
	k_work_cancel_sync(&beam_none_work, &sync);

	zassert_equal(n, FRAGMENTS, "%u fragments", n);
}

ZTEST_SUITE(zwave_lr, NULL, NULL, before, after, NULL);

/** The frame of the codec tests. */
static const struct zwave_mac_frame codec_frame = {
	.home_id = HOME_ID,
	.src = NODE_B,
	.dst = 0xFA5,
	.header_type = ZWAVE_MAC_HDR_SINGLECAST,
	.ack_req = true,
	.seq = SEQ,
	.noise_dbm = -95,
	.tx_power_dbm = 14,
	.payload = nop,
	.payload_len = sizeof(nop),
};

/** 5007 3.12: where each field of a singlecast is (5009 clause 6.3.1), and back. */
ZTEST(zwave_lr_mpdu, test_singlecast)
{
	static const uint8_t expected[] = {0xC0, 0xFF, 0xEE, 0x01, 0x12, 0x3F, 0xA5,
					   15,   0x81, SEQ,  0xA1, 14,   0x00};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame f;

	zassert_equal(zwave_mac_encode(&codec_frame, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)),
		      sizeof(expected));
	zassert_mem_equal(buf, expected, sizeof(expected));
	zassert_ok(zwave_mac_decode(buf, sizeof(expected), ZWAVE_RADIO_RATE_LR1, false, &f));
	zassert_equal(f.home_id, HOME_ID);
	zassert_equal(f.src, NODE_B);
	zassert_equal(f.dst, 0xFA5);
	zassert_equal(f.header_type, ZWAVE_MAC_HDR_SINGLECAST);
	zassert_true(f.ack_req);
	zassert_equal(f.seq, SEQ);
	zassert_equal(f.noise_dbm, -95);
	zassert_equal(f.tx_power_dbm, 14);
	zassert_equal(f.payload_len, sizeof(nop));
}

/** 5007 3.22 and 3.23: the ACK has the signal strength after the common fields. */
ZTEST(zwave_lr_mpdu, test_ack)
{
	struct zwave_mac_frame f = codec_frame;
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];

	f.header_type = ZWAVE_MAC_HDR_ACK;
	f.ack_req = false;
	f.acked_rssi_dbm = -70;
	f.payload_len = 0;
	zassert_equal(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)),
		      OFF_PAYLOAD + 1);
	zassert_equal(buf[OFF_FC], ZWAVE_MAC_HDR_ACK);
	zassert_equal((int8_t)buf[OFF_PAYLOAD], -70);
	zassert_ok(zwave_mac_decode(buf, OFF_PAYLOAD + 1, ZWAVE_RADIO_RATE_LR1, false, &f));
	zassert_equal(f.acked_rssi_dbm, -70);
	zassert_equal(f.payload_len, 0);
	/* Without it. */
	buf[OFF_LEN]--;
	zassert_equal(zwave_mac_decode(buf, OFF_PAYLOAD, ZWAVE_RADIO_RATE_LR1, false, &f),
		      -EBADMSG);
}

/** 5007 3.25: an unknown header extension is skipped, or its frame discarded if it says so. */
ZTEST(zwave_lr_mpdu, test_extension)
{
	uint8_t buf[] = {0xC0, 0xFF, 0xEE, 0x01, 0x12, 0x3F, 0xA5, 18,
			 0xC1, SEQ,  0xA1, 14,   0x52, 0xAA, 0xBB, 0x20};
	struct zwave_mac_frame f;

	zassert_ok(zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f));
	zassert_equal(f.payload_len, 1);
	zassert_equal(f.payload[0], 0x20);
	buf[OFF_PAYLOAD] |= BIT(3);
	zassert_equal(zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f),
		      -EBADMSG);
	/* Longer than the frame. */
	buf[OFF_PAYLOAD] = 0x57;
	zassert_equal(zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f),
		      -EBADMSG);
}

/** 5007 3.30: reserved header types are discarded, and reserved bits ignored. */
ZTEST(zwave_lr_mpdu, test_header_type)
{
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const int len = zwave_mac_encode(&codec_frame, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf));
	struct zwave_mac_frame f;

	for (uint8_t type = 0; type < BIT(3); type++) {
		const bool ok = type == ZWAVE_MAC_HDR_SINGLECAST || type == ZWAVE_MAC_HDR_ACK;

		buf[OFF_FC] = BIT(7) | GENMASK(5, 3) | type;
		zassert_equal(zwave_mac_decode(buf, len, ZWAVE_RADIO_RATE_LR1, false, &f),
			      ok ? 0 : -EBADMSG, "type %u", type);
	}
}

/** The longest frame is of 190 bytes, FCS included (5009 Tables 5.27 and 6.32). */
ZTEST(zwave_lr_mpdu, test_max_length)
{
	static const uint8_t payload[ZWAVE_RADIO_MAX_FRAME_SIZE];
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame f = codec_frame;
	const int max = ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 - ZWAVE_RADIO_FCS_SIZE_R3;

	f.payload = payload;
	f.payload_len = max - OFF_PAYLOAD;
	zassert_equal(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)), max);
	zassert_equal(buf[OFF_LEN], ZWAVE_RADIO_MAX_FRAME_SIZE_LR1);
	zassert_ok(zwave_mac_decode(buf, max, ZWAVE_RADIO_RATE_LR1, false, &f));
	zassert_equal(zwave_mac_decode(buf, max - 1, ZWAVE_RADIO_RATE_LR1, false, &f), -EBADMSG);
	f.payload_len++;
	zassert_equal(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)), -EMSGSIZE);
}

ZTEST_SUITE(zwave_lr_mpdu, NULL, NULL, NULL, NULL, NULL);
