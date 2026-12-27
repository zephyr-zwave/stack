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
#include "zwave_test.h"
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
	int err;
	struct zwave_mac_frame f;

	ARG_UNUSED(dev);
	ARG_UNUSED(user);

	err = zwave_mac_decode(rx->psdu, rx->len, rx->rate, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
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
	int err;
	(void)zwave_mac_stop(&mac_a);
	(void)zwave_mac_stop(&mac_b);
	(void)zwave_radio_stop(radio_c);
	err = zwave_mac_init(&mac_a, radio_a, a_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_init(&mac_b, radio_b, b_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_set_address(&mac_a, HOME_ID, ZWAVE_NODE_ID_CONTROLLER);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_set_address(&mac_b, HOME_ID, NODE_B);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_set_region(&mac_a, controller);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_set_region(&mac_b, node);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_radio_set_region(radio_c, node);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_mac_start(&mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_start(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_radio_start(radio_c, c_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	c_log_len = 0;
	a_rx_len = 0;
	b_rx_len = 0;
}

/** Before each test: the US plans, A on channel A. */
static void before(void)
{
	(void)zwave_mac_init(&mac_a, radio_a, NULL, NULL);
	(void)zwave_mac_init(&mac_b, radio_b, NULL, NULL);
	use_regions(ZWAVE_RADIO_REGION_US_LR_A, ZWAVE_RADIO_REGION_US_LR);
}

/** Stop the MACs, whose work must not outlive a test. */
static void after(void)
{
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
	int err;
	b_rx_len = 0;
	c_log_len = 0;
	err = zwave_radio_tx(radio_c, 0, ZWAVE_RADIO_RATE_LR1, psdu, len, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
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
	TEST_ASSERT(len > 0, "len is %lld, not above 0", (long long)(len));

	return c_sends(psdu, len);
}

/** 5007 3.12, 3.16 to 3.23: singlecasts and ACKs on both channels of both regions. */
static void test_lr_ack(void)
{
	TEST_START("lr_ack");
	before();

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
		TEST_ASSERT(send_a(NODE_B) == 0, "case %d", (int)(c - cases));
		TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
		TEST_ASSERT(c_log_len == 2, "data and ACK, got %zu frames", c_log_len);
		TEST_ASSERT(f->src == ZWAVE_NODE_ID_CONTROLLER,
			    "f->src is %lld, not ZWAVE_NODE_ID_CONTROLLER", (long long)(f->src));
		TEST_ASSERT(f->dst == NODE_B, "f->dst is %lld, not NODE_B", (long long)(f->dst));
		TEST_ASSERT(f->channel == c->channel, "f->channel is %lld, not c->channel",
			    (long long)(f->channel));
		TEST_ASSERT(f->tx_power_dbm == FULL_DBM, "f->tx_power_dbm is %lld, not FULL_DBM",
			    (long long)(f->tx_power_dbm));
		TEST_ASSERT(f->noise_dbm == ZWAVE_MAC_DBM_UNKNOWN,
			    "f->noise_dbm is %lld, not ZWAVE_MAC_DBM_UNKNOWN",
			    (long long)(f->noise_dbm));
		f = &c_log[1].f;
		TEST_ASSERT(f->header_type == ZWAVE_MAC_HDR_ACK,
			    "f->header_type is %lld, not ZWAVE_MAC_HDR_ACK",
			    (long long)(f->header_type));
		TEST_ASSERT(f->home_id == HOME_ID, "f->home_id is %lld, not HOME_ID",
			    (long long)(f->home_id));
		TEST_ASSERT(f->src == NODE_B, "f->src is %lld, not NODE_B", (long long)(f->src));
		TEST_ASSERT(f->dst == ZWAVE_NODE_ID_CONTROLLER,
			    "f->dst is %lld, not ZWAVE_NODE_ID_CONTROLLER", (long long)(f->dst));
		TEST_ASSERT(f->seq == SEQ, "f->seq is %lld, not SEQ", (long long)(f->seq));
		TEST_ASSERT(f->channel == c->channel, "f->channel is %lld, not c->channel",
			    (long long)(f->channel));
		TEST_ASSERT(!f->ack_req, "f->ack_req is true");
		TEST_ASSERT(f->acked_rssi_dbm == FULL_DBM - LOSS_DB,
			    "f->acked_rssi_dbm is %lld, not FULL_DBM - LOSS_DB",
			    (long long)(f->acked_rssi_dbm));

		/* B answers where it heard A (5009 clause 6.5.1.4). */
		TEST_ASSERT(send(&mac_b, (struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_CONTROLLER,
							       .ack_req = true}) == 0,
			    "send(...) is not 0");
		TEST_ASSERT(a_rx_len == 1, "a_rx_len is %lld, not 1", (long long)(a_rx_len));
		TEST_ASSERT(c_log_len == 4, "c_log_len is %lld, not 4", (long long)(c_log_len));
		TEST_ASSERT(c_log[2].f.channel == c->channel,
			    "c_log[2].f.channel is %lld, not c->channel",
			    (long long)(c_log[2].f.channel));
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_ack");
}

/** The controller's plan has classic nodes and those of Long Range at once. */
static void test_lr_classic_too(void)
{
	int err;
	TEST_START("lr_classic_too");
	before();

	struct zwave_mac_tx tx = {
		.dst = 2,
		.seq = 1,
		.ack_req = true,
		.channel = 1,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = nop,
		.payload_len = sizeof(nop),
	};

	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_region(&mac_b, ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_set_address(&mac_b, HOME_ID, tx.dst);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_start(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_send(&mac_a, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	tx.channel = 0;
	tx.rate = ZWAVE_RADIO_RATE_R3;
	err = zwave_mac_send(&mac_a, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	TEST_ASSERT(b_rx_len == 2, "b_rx_len is %lld, not 2", (long long)(b_rx_len));
	TEST_ASSERT(c_log_len == 0, "C heard classic frames");
	TEST_ASSERT(send_a(NODE_B) == -ETIMEDOUT, "send_a(NODE_B) is not -ETIMEDOUT");
	TEST_ASSERT(c_log_len == 1 + RETRIES, "c_log_len is %lld, not 1 + RETRIES",
		    (long long)(c_log_len));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_classic_too");
}

/** 5007 3.24: a broadcast reaches B and is not acknowledged. */
static void test_lr_broadcast(void)
{
	TEST_START("lr_broadcast");
	before();

	TEST_ASSERT(send(&mac_a, (struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_LR_BROADCAST}) == 0,
		    "send(...) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(b_rx.dst == ZWAVE_NODE_ID_LR_BROADCAST,
		    "b_rx.dst is %lld, not ZWAVE_NODE_ID_LR_BROADCAST", (long long)(b_rx.dst));
	TEST_ASSERT(c_log_len == 1, "c_log_len is %lld, not 1", (long long)(c_log_len));
	/* Also if someone asks for an ACK. */
	TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){.src = ZWAVE_NODE_ID_CONTROLLER,
							   .dst = ZWAVE_NODE_ID_LR_BROADCAST,
							   .ack_req = true}) == 0,
		    "c_sends_frame(...) is not 0");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_broadcast");
}

/** 5007 3.13: any source gets its ACK, NodeID 0 too, but not a reserved one. */
static void test_lr_source(void)
{
	TEST_START("lr_source");
	before();

	static const struct {
		uint16_t src;
		bool ok;
	} cases[] = {{0x000, true},  {0x100, true},  {0xFA0, true}, {0xFA5, true},
		     {0xFA6, false}, {0xFFE, false}, {0xFFF, false}};

	ARRAY_FOR_EACH_PTR(cases, c) {
		TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){
				    .src = c->src, .dst = NODE_B, .ack_req = true}) == c->ok,
			    "source %x", c->src);
		TEST_ASSERT(b_rx_len == c->ok, "source %x", c->src);
		if (c->ok) {
			TEST_ASSERT(c_log[0].f.dst == c->src, "c_log[0].f.dst is %lld, not c->src",
				    (long long)(c_log[0].f.dst));
		}
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_source");
}

/** 5007 3.28: frames for other nodes, reserved NodeIDs and other domains are left alone. */
static void test_lr_destination(void)
{
	TEST_START("lr_destination");
	before();

	/* The first has the low 8 bits of B's, the second those of the broadcast NodeID. */
	static const uint16_t others[] = {NODE_B & UINT8_MAX, 0x1FF, NODE_NONE, 0xFA6, 0xFFE};

	ARRAY_FOR_EACH(others, i) {
		TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){
				    .src = 0x100, .dst = others[i], .ack_req = true}) == 0,
			    "destination %x", others[i]);
		TEST_ASSERT(b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(b_rx_len));
	}
	TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){
			    .home_id = HOME_ID ^ 1, .src = 1, .dst = NODE_B, .ack_req = true}) == 0,
		    "c_sends_frame(...) is not 0");
	TEST_ASSERT(b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(b_rx_len));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_destination");
}

/** 5007 3.29: a frame whose Length field is not its length is ignored. */
static void test_lr_length(void)
{
	TEST_START("lr_length");
	before();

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

	TEST_ASSERT(c_sends(psdu, len) == 1, "c_sends(psdu, len) is not 1");
	/* The radio takes as many bytes as the field says: then the FCS does not match. */
	psdu[OFF_LEN]++;
	TEST_ASSERT(c_sends(psdu, len) == 0, "c_sends(psdu, len) is not 0");
	TEST_ASSERT(b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(b_rx_len));
	psdu[OFF_LEN] = UINT8_MAX;
	TEST_ASSERT(c_sends(psdu, len) == 0, "c_sends(psdu, len) is not 0");
	TEST_ASSERT(b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(b_rx_len));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_length");
}

/** 5007 3.11: a controller tries three times, with the same number and random delays. */
static void test_lr_retransmission(void)
{
	TEST_START("lr_retransmission");
	before();

	TEST_ASSERT(send_a(NODE_NONE) == -ETIMEDOUT, "send_a(NODE_NONE) is not -ETIMEDOUT");
	TEST_ASSERT(c_log_len == 1 + RETRIES, "c_log_len is %lld, not 1 + RETRIES",
		    (long long)(c_log_len));
	for (size_t i = 0; i < c_log_len; i++) {
		TEST_ASSERT(c_log[i].f.seq == SEQ, "c_log[i].f.seq is %lld, not SEQ",
			    (long long)(c_log[i].f.seq));
		TEST_ASSERT(c_log[i].f.channel == 0, "c_log[i].f.channel is %lld, not 0",
			    (long long)(c_log[i].f.channel));
		if (i > 0) {
			const int64_t gap = c_log[i].time_ms - c_log[i - 1].time_ms;

			TEST_ASSERT(IN_RANGE(gap, BACKOFF_MIN_MS + FRAME_MS,
					     BACKOFF_MAX_MS + ACK_WAIT_MS + FRAME_MS + SLACK_MS),
				    "%lld ms", gap);
		}
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_retransmission");
}

/** 5009 6.5.1.5.4: an end node tries once more on the other channel, which then is its own. */
static void test_lr_secondary_channel(void)
{
	int err;
	TEST_START("lr_secondary_channel");
	before();

	const struct zwave_mac_tx tx = {.dst = ZWAVE_NODE_ID_CONTROLLER, .ack_req = true};

	use_regions(ZWAVE_RADIO_REGION_US_LR_B, ZWAVE_RADIO_REGION_US_LR);
	TEST_ASSERT(send(&mac_b, tx) == 0, "send(&mac_b, tx) is not 0");
	TEST_ASSERT(c_log_len == 1 + RETRIES + RETRIES_OTHER + 1,
		    "c_log_len is %lld, not 1 + RETRIES + RETRIES_OTHER + 1",
		    (long long)(c_log_len));
	for (size_t i = 0; i <= RETRIES; i++) {
		TEST_ASSERT(c_log[i].f.channel == 0, "c_log[i].f.channel is %lld, not 0",
			    (long long)(c_log[i].f.channel));
	}
	TEST_ASSERT(c_log[1 + RETRIES].f.channel == 1,
		    "c_log[1 + RETRIES].f.channel is %lld, not 1",
		    (long long)(c_log[1 + RETRIES].f.channel));

	c_log_len = 0;
	TEST_ASSERT(send(&mac_b, tx) == 0, "send(&mac_b, tx) is not 0");
	TEST_ASSERT(c_log_len == 2, "c_log_len is %lld, not 2", (long long)(c_log_len));
	TEST_ASSERT(c_log[0].f.channel == 1, "c_log[0].f.channel is %lld, not 1",
		    (long long)(c_log[0].f.channel));

	err = zwave_mac_stop(&mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	c_log_len = 0;
	TEST_ASSERT(send(&mac_b, tx) == -ETIMEDOUT, "send(&mac_b, tx) is not -ETIMEDOUT");
	TEST_ASSERT(c_log_len == 1 + RETRIES + RETRIES_OTHER,
		    "c_log_len is %lld, not 1 + RETRIES + RETRIES_OTHER", (long long)(c_log_len));
	TEST_ASSERT(c_log[c_log_len - 1].f.channel == 0,
		    "c_log[c_log_len - 1].f.channel is %lld, not 0",
		    (long long)(c_log[c_log_len - 1].f.channel));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_secondary_channel");
}

/** 5009 6.5.1.2.1: the power falls to what the path takes, and rises when an ACK is missing. */
static void test_lr_tx_power(void)
{
	int err;
	TEST_START("lr_tx_power");
	before();

	TEST_ASSERT(send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");
	TEST_ASSERT(c_log[0].f.tx_power_dbm == FULL_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(c_log[0].f.tx_power_dbm));
	TEST_ASSERT(c_log[1].f.tx_power_dbm == MIN_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(c_log[1].f.tx_power_dbm));
	c_log_len = 0;
	TEST_ASSERT(send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");
	TEST_ASSERT(c_log[0].f.tx_power_dbm == MIN_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(c_log[0].f.tx_power_dbm));
	TEST_ASSERT(c_log[0].rssi_dbm == MIN_DBM - LOSS_DB, "the field says it, the radio not");
	/* B took that for the same frame again, its ACK lost. */
	TEST_ASSERT(c_log[1].f.tx_power_dbm == FULL_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(c_log[1].f.tx_power_dbm));

	c_log_len = 0;
	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	TEST_ASSERT(send_a(NODE_B) == -ETIMEDOUT, "send_a(NODE_B) is not -ETIMEDOUT");
	TEST_ASSERT(c_log[0].f.tx_power_dbm == MIN_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(c_log[0].f.tx_power_dbm));
	TEST_ASSERT(c_log[1].f.tx_power_dbm == FULL_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(c_log[1].f.tx_power_dbm));
	TEST_ASSERT(c_log[2].f.tx_power_dbm == FULL_DBM,
		    "c_log[2].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(c_log[2].f.tx_power_dbm));

	/* Nothing is known of another node, nor of them all. */
	c_log_len = 0;
	TEST_ASSERT(send_a(NODE_NONE) == -ETIMEDOUT, "send_a(NODE_NONE) is not -ETIMEDOUT");
	TEST_ASSERT(c_log[0].f.tx_power_dbm == FULL_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(c_log[0].f.tx_power_dbm));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_tx_power");
}

/** 5007 3.19 and 3.20: frames tell the average noise, and the other node's power follows it. */
static void test_lr_noise_floor(void)
{
	TEST_START("lr_noise_floor");
	before();

	struct zwave_mac_tx tx = {.dst = NODE_B, .ack_req = true, .seq = 1};

	zwave_radio_remote_set_noise(radio_a, NOISE_MID_DBM - 10);
	k_msleep(NOISE_FIRST_MS);
	TEST_ASSERT(send(&mac_a, tx) == 0, "send(&mac_a, tx) is not 0");
	TEST_ASSERT(c_log[0].f.noise_dbm == NOISE_MID_DBM - 10,
		    "c_log[0].f.noise_dbm is %lld, not NOISE_MID_DBM - 10",
		    (long long)(c_log[0].f.noise_dbm));
	TEST_ASSERT(c_log[1].f.tx_power_dbm == MIN_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(c_log[1].f.tx_power_dbm));
	/* An average does not jump... */
	zwave_radio_remote_set_noise(radio_a, NOISE_MID_DBM);
	k_msleep(NOISE_FIRST_MS);
	c_log_len = 0;
	tx.seq++;
	TEST_ASSERT(send(&mac_a, tx) == 0, "send(&mac_a, tx) is not 0");
	TEST_ASSERT(IN_RANGE(c_log[0].f.noise_dbm, NOISE_MID_DBM - 9, NOISE_MID_DBM - 4), "%d",
		    c_log[0].f.noise_dbm);
	/* ...but gets there. */
	k_msleep(NOISE_AVERAGE_MS);
	c_log_len = 0;
	tx.seq++;
	TEST_ASSERT(send(&mac_a, tx) == 0, "send(&mac_a, tx) is not 0");
	TEST_ASSERT(IN_RANGE(c_log[0].f.noise_dbm, NOISE_MID_DBM - 1, NOISE_MID_DBM + 1),
		    "c_log[0].f.noise_dbm is out of range");
	TEST_ASSERT(IN_RANGE(c_log[1].f.tx_power_dbm, MID_DBM - 1, MID_DBM + 1),
		    "c_log[1].f.tx_power_dbm is out of range");
	zwave_radio_remote_set_noise(radio_a, 0);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_noise_floor");
}

/** Channel @ref noise_fn keeps busy. */
static uint8_t noise_channel;

/** A beam of C to a node that is not there, long enough for NO_CCA. */
static void noise_fn(struct k_work *work)
{
	int err;
	const struct zwave_radio_beam beam = {.node_id = NODE_NONE};

	ARG_UNUSED(work);

	err = zwave_radio_tx_beam(radio_c, noise_channel, &beam, 3 * CCA_RETRY_MS);
	TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
}

/** Runs @ref noise_fn. */
static K_WORK_DEFINE(noise_work, noise_fn);

/** 5009 6.5.1.1: NO_CCA after macLRCCARetryDuration, but only on the channel in use. */
static void test_lr_cca(void)
{
	TEST_START("lr_cca");
	before();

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
			TEST_ASSERT(ret == -EBUSY, "ret is %lld, not -EBUSY", (long long)(ret));
			TEST_ASSERT(IN_RANGE(k_uptime_get() - start, CCA_RETRY_MS,
					     CCA_RETRY_MS + BACKOFF_MAX_MS + SLACK_MS),
				    "%lld ms", k_uptime_get() - start);
		} else {
			TEST_ASSERT(ret == 0, "ret is %lld, not 0", (long long)(ret));
		}
		k_work_flush(&noise_work, &sync);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_cca");
}

/** What the MAC refuses: 5009 has neither multicast, routing nor other NodeIDs. */
static void test_lr_bad_requests(void)
{
	int err;
	TEST_START("lr_bad_requests");
	before();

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
		TEST_ASSERT(send(&mac_a, bad[i]) == -EINVAL, "request %zu", i);
	}
	TEST_ASSERT(zwave_mac_send(&mac_a, &(struct zwave_mac_tx){.dst = NODE_B,
								  .rate = ZWAVE_RADIO_RATE_LR1}) ==
			    -EINVAL,
		    "no payload");
	err = zwave_mac_set_address(&mac_b, HOME_ID, 0xFF);
	TEST_ASSERT(err == -EINVAL, "zwave_mac_set_address returned %d, not -EINVAL", err);
	err = zwave_mac_set_address(&mac_b, HOME_ID, ZWAVE_NODE_ID_LR_MAX + 1);
	TEST_ASSERT(err == -EINVAL, "zwave_mac_set_address returned %d, not -EINVAL", err);
	TEST_ASSERT(c_log_len == 0, "c_log_len is %lld, not 0", (long long)(c_log_len));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_bad_requests");
}

/** Put B to sleep as an FL node. */
static void b_sleeps(void)
{
	int err;
	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_fl(&mac_b, ZWAVE_MAC_FL_1000MS);
	TEST_ASSERT(err == 0, "zwave_mac_set_fl failed (err %d)", err);
	err = zwave_mac_start(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	zwave_mac_allow_sleep(&mac_b, true);
	k_msleep(FL_AWAKE_MS + SLACK_MS);
	c_log_len = 0;
}

/** Send a whole fragmented beam from C to sleeping node B; how many frames came. */
static size_t c_fragments(uint16_t node_id, uint8_t hash)
{
	int err;
	const struct zwave_radio_beam beam = {.node_id = node_id, .home_id_hash = hash};

	c_log_len = 0;
	for (uint8_t i = 0; i < FRAGMENTS - 1; i++) {
		const k_timepoint_t next = sys_timepoint_calc(K_MSEC(PERIOD_MIN_MS));

		err = zwave_radio_tx_beam(radio_c, i % CHANNELS, &beam, FRAGMENT_MIN_MS);
		TEST_ASSERT(err == 0, "zwave_radio_tx_beam failed (err %d)", err);
		k_sleep(sys_timepoint_timeout(next));
	}

	return c_log_len;
}

/** 5007 3.34: the beams an FL node takes and acknowledges. */
static void test_lr_fl_beam(void)
{
	TEST_START("lr_fl_beam");
	before();

	b_sleeps();
	TEST_ASSERT(send_a(NODE_B) == -ETIMEDOUT, "B is awake");
	TEST_ASSERT(c_fragments(NODE_NONE, HOME_ID_HASH) == 0,
		    "c_fragments(NODE_NONE, HOME_ID_HASH) is not 0");
	TEST_ASSERT(c_fragments(NODE_B, HOME_ID_HASH ^ 1) == 0,
		    "c_fragments(NODE_B, HOME_ID_HASH ^ 1) is not 0");
	/* That of a classic beam without a hash is like any other here. */
	TEST_ASSERT(c_fragments(NODE_B, 0x55) == 0, "c_fragments(NODE_B, 0x55) is not 0");
	TEST_ASSERT(c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) == 0,
		    "c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) is not 0");
	TEST_ASSERT(send_a(NODE_B) == -ETIMEDOUT, "B woke up");

	zwave_mac_set_lr_fl_broadcast(&mac_b, true);
	TEST_ASSERT(c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) == 1,
		    "c_fragments(ZWAVE_NODE_ID_LR_BROADCAST, HOME_ID_HASH) is not 1");
	TEST_ASSERT(send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");
	b_sleeps();
	TEST_ASSERT(c_fragments(NODE_B, HOME_ID_HASH) == 1,
		    "c_fragments(NODE_B, HOME_ID_HASH) is not 1");
	TEST_ASSERT(c_log[0].f.header_type == ZWAVE_MAC_HDR_ACK,
		    "c_log[0].f.header_type is %lld, not ZWAVE_MAC_HDR_ACK",
		    (long long)(c_log[0].f.header_type));
	TEST_ASSERT(c_log[0].f.src == NODE_B, "c_log[0].f.src is %lld, not NODE_B",
		    (long long)(c_log[0].f.src));
	TEST_ASSERT(c_log[0].f.dst == ZWAVE_NODE_ID_CONTROLLER,
		    "c_log[0].f.dst is %lld, not ZWAVE_NODE_ID_CONTROLLER",
		    (long long)(c_log[0].f.dst));
	TEST_ASSERT(c_log[0].f.acked_rssi_dbm == ZWAVE_MAC_DBM_UNKNOWN,
		    "c_log[0].f.acked_rssi_dbm is %lld, not ZWAVE_MAC_DBM_UNKNOWN",
		    (long long)(c_log[0].f.acked_rssi_dbm));
	TEST_ASSERT(send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_fl_beam");
}

/** 5007 3.27: the ACK of B ends the beam of a controller on either channel; the frame follows. */
static void test_lr_beam(void)
{
	TEST_START("lr_beam");
	before();

	static const enum zwave_radio_region regions[] = {ZWAVE_RADIO_REGION_US_LR_A,
							  ZWAVE_RADIO_REGION_US_LR_B};

	ARRAY_FOR_EACH(regions, i) {
		int64_t start;

		use_regions(regions[i], ZWAVE_RADIO_REGION_US_LR);
		b_sleeps();
		start = k_uptime_get();
		TEST_ASSERT(
			send(&mac_a, (struct zwave_mac_tx){.dst = NODE_B,
							   .ack_req = true,
							   .wake_up_ms = ZWAVE_MAC_FL_1000MS}) == 0,
			"send(...) is not 0");
		TEST_ASSERT(k_uptime_get() - start < FL_AWAKE_MS, "%lld ms",
			    k_uptime_get() - start);
		TEST_ASSERT(c_log_len == 3, "ACK, data and ACK, got %zu frames", c_log_len);
		TEST_ASSERT(c_log[0].f.src == NODE_B, "c_log[0].f.src is %lld, not NODE_B",
			    (long long)(c_log[0].f.src));
		TEST_ASSERT(c_log[0].f.header_type == ZWAVE_MAC_HDR_ACK,
			    "c_log[0].f.header_type is %lld, not ZWAVE_MAC_HDR_ACK",
			    (long long)(c_log[0].f.header_type));
		TEST_ASSERT(c_log[1].f.src == ZWAVE_NODE_ID_CONTROLLER,
			    "c_log[1].f.src is %lld, not ZWAVE_NODE_ID_CONTROLLER",
			    (long long)(c_log[1].f.src));
		TEST_ASSERT(c_log[1].f.channel == i, "c_log[1].f.channel is %lld, not i",
			    (long long)(c_log[1].f.channel));
		TEST_ASSERT(c_log[2].f.src == NODE_B, "c_log[2].f.src is %lld, not NODE_B",
			    (long long)(c_log[2].f.src));
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_beam");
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
static void test_lr_beam_timing(void)
{
	int err;
	TEST_START("lr_beam_timing");
	before();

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

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_beam_timing");
}

/** A beam whose one channel has used its time goes whole on the other one. */
static void test_lr_beam_one_channel(void)
{
	int err;
	TEST_START("lr_beam_one_channel");
	before();

	const struct zwave_radio_beam used = {.node_id = NODE_NONE};
	struct zwave_radio_beam beam;
	struct k_work_sync sync;
	bool on = false;
	uint8_t n = 0;

	/* Use up 864 MHz, channel 0 of the plan with both. */
	use_regions(ZWAVE_RADIO_REGION_EU_LR_B, ZWAVE_RADIO_REGION_EU_LR);
	err = zwave_mac_stop(&mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_radio_set_region(radio_a, ZWAVE_RADIO_REGION_EU_LR);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(radio_a, c_rx, NULL);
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

	after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_beam_one_channel");
}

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
static void test_lr_mpdu_singlecast(void)
{
	int err;
	TEST_START("lr_mpdu_singlecast");

	static const uint8_t expected[] = {0xC0, 0xFF, 0xEE, 0x01, 0x12, 0x3F, 0xA5,
					   15,   0x81, SEQ,  0xA1, 14,   0x00};
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame f;

	TEST_ASSERT(zwave_mac_encode(&codec_frame, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) ==
			    sizeof(expected),
		    "zwave_mac_encode(...) is not sizeof(expected)");
	TEST_ASSERT(memcmp(buf, expected, sizeof(expected)) == 0, "buf differs from expected");
	err = zwave_mac_decode(buf, sizeof(expected), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.home_id == HOME_ID, "f.home_id is %lld, not HOME_ID", (long long)(f.home_id));
	TEST_ASSERT(f.src == NODE_B, "f.src is %lld, not NODE_B", (long long)(f.src));
	TEST_ASSERT(f.dst == 0xFA5, "f.dst is %lld, not 0xFA5", (long long)(f.dst));
	TEST_ASSERT(f.header_type == ZWAVE_MAC_HDR_SINGLECAST,
		    "f.header_type is %lld, not ZWAVE_MAC_HDR_SINGLECAST",
		    (long long)(f.header_type));
	TEST_ASSERT(f.ack_req, "f.ack_req is false");
	TEST_ASSERT(f.seq == SEQ, "f.seq is %lld, not SEQ", (long long)(f.seq));
	TEST_ASSERT(f.noise_dbm == -95, "f.noise_dbm is %lld, not -95", (long long)(f.noise_dbm));
	TEST_ASSERT(f.tx_power_dbm == 14, "f.tx_power_dbm is %lld, not 14",
		    (long long)(f.tx_power_dbm));
	TEST_ASSERT(f.payload_len == sizeof(nop), "f.payload_len is %lld, not sizeof(nop)",
		    (long long)(f.payload_len));

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_singlecast");
}

/** 5007 3.22 and 3.23: the ACK has the signal strength after the common fields. */
static void test_lr_mpdu_ack(void)
{
	int err;
	TEST_START("lr_mpdu_ack");

	struct zwave_mac_frame f = codec_frame;
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];

	f.header_type = ZWAVE_MAC_HDR_ACK;
	f.ack_req = false;
	f.acked_rssi_dbm = -70;
	f.payload_len = 0;
	TEST_ASSERT(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) == OFF_PAYLOAD + 1,
		    "zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) is not "
		    "OFF_PAYLOAD + 1");
	TEST_ASSERT(buf[OFF_FC] == ZWAVE_MAC_HDR_ACK, "buf[OFF_FC] is %lld, not ZWAVE_MAC_HDR_ACK",
		    (long long)(buf[OFF_FC]));
	TEST_ASSERT((int8_t)buf[OFF_PAYLOAD] == -70, "(int8_t)buf[OFF_PAYLOAD] is not -70");
	err = zwave_mac_decode(buf, OFF_PAYLOAD + 1, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.acked_rssi_dbm == -70, "f.acked_rssi_dbm is %lld, not -70",
		    (long long)(f.acked_rssi_dbm));
	TEST_ASSERT(f.payload_len == 0, "f.payload_len is %lld, not 0", (long long)(f.payload_len));
	/* Without it. */
	buf[OFF_LEN]--;
	err = zwave_mac_decode(buf, OFF_PAYLOAD, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_ack");
}

/** 5007 3.25: an unknown header extension is skipped, or its frame discarded if it says so. */
static void test_lr_mpdu_extension(void)
{
	int err;
	TEST_START("lr_mpdu_extension");

	uint8_t buf[] = {0xC0, 0xFF, 0xEE, 0x01, 0x12, 0x3F, 0xA5, 18,
			 0xC1, SEQ,  0xA1, 14,   0x52, 0xAA, 0xBB, 0x20};
	struct zwave_mac_frame f;

	err = zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	TEST_ASSERT(f.payload_len == 1, "f.payload_len is %lld, not 1", (long long)(f.payload_len));
	TEST_ASSERT(f.payload[0] == 0x20, "f.payload[0] is %lld, not 0x20",
		    (long long)(f.payload[0]));
	buf[OFF_PAYLOAD] |= BIT(3);
	err = zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);
	/* Longer than the frame. */
	buf[OFF_PAYLOAD] = 0x57;
	err = zwave_mac_decode(buf, sizeof(buf), ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_extension");
}

/** 5007 3.30: reserved header types are discarded, and reserved bits ignored. */
static void test_lr_mpdu_header_type(void)
{
	TEST_START("lr_mpdu_header_type");

	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const int len = zwave_mac_encode(&codec_frame, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf));
	struct zwave_mac_frame f;

	for (uint8_t type = 0; type < BIT(3); type++) {
		const bool ok = type == ZWAVE_MAC_HDR_SINGLECAST || type == ZWAVE_MAC_HDR_ACK;

		buf[OFF_FC] = BIT(7) | GENMASK(5, 3) | type;
		TEST_ASSERT(zwave_mac_decode(buf, len, ZWAVE_RADIO_RATE_LR1, false, &f) ==
				    (ok ? 0 : -EBADMSG),
			    "type %u", type);
	}

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_header_type");
}

/** The longest frame is of 190 bytes, FCS included (5009 Tables 5.27 and 6.32). */
static void test_lr_mpdu_max_length(void)
{
	int err;
	TEST_START("lr_mpdu_max_length");

	static const uint8_t payload[ZWAVE_RADIO_MAX_FRAME_SIZE];
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	struct zwave_mac_frame f = codec_frame;
	const int max = ZWAVE_RADIO_MAX_FRAME_SIZE_LR1 - ZWAVE_RADIO_FCS_SIZE_R3;

	f.payload = payload;
	f.payload_len = max - OFF_PAYLOAD;
	TEST_ASSERT(zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) == max,
		    "zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf)) is not max");
	TEST_ASSERT(buf[OFF_LEN] == ZWAVE_RADIO_MAX_FRAME_SIZE_LR1,
		    "buf[OFF_LEN] is %lld, not ZWAVE_RADIO_MAX_FRAME_SIZE_LR1",
		    (long long)(buf[OFF_LEN]));
	err = zwave_mac_decode(buf, max, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	err = zwave_mac_decode(buf, max - 1, ZWAVE_RADIO_RATE_LR1, false, &f);
	TEST_ASSERT(err == -EBADMSG, "zwave_mac_decode returned %d, not -EBADMSG", err);
	f.payload_len++;
	err = zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, buf, sizeof(buf));
	TEST_ASSERT(err == -EMSGSIZE, "zwave_mac_encode returned %d, not -EMSGSIZE", err);

	ZWAVE_TEST_PASS_AND_EXIT("lr_mpdu_max_length");
}

static const struct bst_test_instance lr_tests[] = {
	{.test_id = "lr_ack", .test_main_f = test_lr_ack},
	{.test_id = "lr_classic_too", .test_main_f = test_lr_classic_too},
	{.test_id = "lr_broadcast", .test_main_f = test_lr_broadcast},
	{.test_id = "lr_source", .test_main_f = test_lr_source},
	{.test_id = "lr_destination", .test_main_f = test_lr_destination},
	{.test_id = "lr_length", .test_main_f = test_lr_length},
	{.test_id = "lr_retransmission", .test_main_f = test_lr_retransmission},
	{.test_id = "lr_secondary_channel", .test_main_f = test_lr_secondary_channel},
	{.test_id = "lr_tx_power", .test_main_f = test_lr_tx_power},
	{.test_id = "lr_noise_floor", .test_main_f = test_lr_noise_floor},
	{.test_id = "lr_cca", .test_main_f = test_lr_cca},
	{.test_id = "lr_bad_requests", .test_main_f = test_lr_bad_requests},
	{.test_id = "lr_fl_beam", .test_main_f = test_lr_fl_beam},
	{.test_id = "lr_beam", .test_main_f = test_lr_beam},
	{.test_id = "lr_beam_timing", .test_main_f = test_lr_beam_timing},
	{.test_id = "lr_beam_one_channel", .test_main_f = test_lr_beam_one_channel},
	{.test_id = "lr_mpdu_singlecast", .test_main_f = test_lr_mpdu_singlecast},
	{.test_id = "lr_mpdu_ack", .test_main_f = test_lr_mpdu_ack},
	{.test_id = "lr_mpdu_extension", .test_main_f = test_lr_mpdu_extension},
	{.test_id = "lr_mpdu_header_type", .test_main_f = test_lr_mpdu_header_type},
	{.test_id = "lr_mpdu_max_length", .test_main_f = test_lr_mpdu_max_length},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_lr_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, lr_tests);
}
