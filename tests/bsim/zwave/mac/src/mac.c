/*
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief MAC tests after the Z-Wave MAC Layer Test Specification (5011), on simulated radios.
 *
 * Nodes A (NodeID 1) and B (NodeID 2) run the MAC on radios A and B. Radio C has no MAC: it
 * records every frame on the medium with its time, and can answer A with crafted ACKs.
 */

#include <string.h>
#include <zephyr/kernel.h>
#include "zwave_test.h"
#include <zephyr/zwave/mac.h>

#include "zwave_radio_remote.h"

/** HomeID of A and B. */
#define HOME_ID                 0xC0FFEE01
/** A HomeID of another domain. */
#define OTHER_HOME_ID           0xDEADBEEF
/** NodeID of A. */
#define NODE_A                  1
/** NodeID of B. */
#define NODE_B                  2
/** NodeID no node has. */
#define NODE_NONE               3
/** EU channel F2, the R1/R2 channel (5005 Table 3.1). */
#define EU_CH_R1_R2             1
/** Sequence number of the test frames. */
#define SEQ                     5
/** Sequence number that is not @ref SEQ. */
#define OTHER_SEQ               6
/** aMacMaxFrameRetries (G.9959 Table 8-18). */
#define MAX_FRAME_RETRIES       2
/** aMacMinRetransmitDelay, in ms (G.9959 Table 8-19). */
#define MIN_RETRANSMIT_DELAY_MS 10
/** aMacMaxRetransmitDelay, in ms. */
#define MAX_RETRANSMIT_DELAY_MS 40
/** Silence after a transmission in KR, in ms. */
#define PAUSE_KR_MS             50
/** aMacMinAckWaitDuration at R2, rounded up, in ms: 1 ms + 248 bits at 40 kbit/s. */
#define ACK_WAIT_R2_MS          8
/** Air time of the retransmitted frame, rounded up, in ms: 31 bytes at 40 kbit/s. */
#define FRAME_MS                7
/** Scheduling slack allowed on measured gaps, in ms. */
#define SLACK_MS                5
/** How long the medium may take to settle after a send. */
#define SETTLE                  K_MSEC(50)
/** Most frames recorded per test. */
#define MAX_LOG                 16
/** HomeID hash of @ref HOME_ID: 0xFF ^ 0xC0 ^ 0xFF ^ 0xEE ^ 0x01 (G.9959 8.1.3.10). */
#define HOME_ID_HASH            0x2F
/** A beam without a HomeID hash. */
#define NO_HOME_ID_HASH         0x55
/** Long continuous beam, in ms (G.9959 8.1.3.12). */
#define BEAM_LONG_MS            1100
/** Beaming information of a 1000 ms FL node (G.9959 Table 8-14a). */
#define BEAM_INFO_LONG          2
/** Beaming information of an FL node in channel configuration 3 (G.9959 Table 8-14b). */
#define BEAM_INFO_FRAGMENTED    4
/** Length of a beam fragment, in ms (G.9959 8.1.3.11)... */
#define FRAGMENT_MIN_MS         110
#define FRAGMENT_MAX_MS         115
/** ...and the time from the start of one to that of the next. */
#define PERIOD_MIN_MS           190
#define PERIOD_MAX_MS           200
/** How much shorter a fragment looks to beam checks: the first needs a whole beam frame. */
#define CHECK_MS                3
/** Fragments in a whole beam, of 3000 ms. */
#define FRAGMENTS               16
/** Fragments that reach a node that checks every 900 ms, wherever its checks fall: three checks. */
#define FRAGMENTS_ENOUGH        15
/** Longest time to wake an FL node with them, in ms: two of its checks and a period. */
#define FRAGMENTED_WAKE_MS      2000
/** How long an FL node stays awake after communicating, in ms (5046 8.4.8). */
#define FL_AWAKE_MS             2000
/** EU channel F1, the R3 channel (5005 Table 3.1). */
#define EU_CH_R3                0
/** macCCARetryDuration, in ms (G.9959 Table 8-19). */
#define CCA_RETRY_DURATION_MS   1100
/** How long 5011 3.10 keeps the channel busy, in ms. */
#define NOISE_MS                1000
/** Noise that outlasts macCCARetryDuration and the last backoff, in ms. */
#define NOISE_LONG_MS           1500
/** Time for the noise to be on the air before A sends, in ms. */
#define NOISE_LEAD_MS           20
/** Power of C, in dBm, that A hears below the -80 dBm CCA threshold: the path loses 50 dB. */
#define NOISE_WEAK_DBM          (-40)
/** aMacMaxMSDUSizeR1/R2 (G.9959 Table 8-18). */
#define MAX_MSDU_R2             54

static const struct device *const radio_a = DEVICE_DT_GET(DT_NODELABEL(radio_a));
static const struct device *const radio_b = DEVICE_DT_GET(DT_NODELABEL(radio_b));
static const struct device *const radio_c = DEVICE_DT_GET(DT_NODELABEL(radio_c));

/** MAC of node A. */
static struct zwave_mac mac_a;
/** MAC of node B. */
static struct zwave_mac mac_b;

/** How radio C answers A's frames that ask for an ACK. */
enum c_mode {
	/** Stay silent. */
	C_SILENT,
	/** ACK with sequence number 0, as legacy nodes may (G.9959 clause 8.1.3.3.7). */
	C_ACK_SEQ0,
	/** ACK with the wrong sequence number. */
	C_ACK_WRONG_SEQ,
	/** ACK from another domain. */
	C_ACK_WRONG_HOME,
	/** ACK late: after the ACK wait, during A's backoff (errata 5004 clause 3.3). */
	C_ACK_LATE,
};

/** Current behaviour of radio C. */
static enum c_mode c_mode;

/** A frame seen by radio C. */
struct logged {
	/** When it arrived, in ms. */
	int64_t time_ms;
	/** Its decoded MHR; payload pointers are not kept. */
	struct zwave_mac_frame f;
	/** Received signal strength. */
	int8_t rssi_dbm;
};

/** Whether radio C is on a plan with channel configuration 3. */
static bool c_ch3;

/** Frames seen by radio C, in order. */
static struct logged c_log[MAX_LOG];
/** Entries in @ref c_log. */
static size_t c_log_len;

/** Frames delivered to B's MAC callback; payloads are in @ref b_payload. */
static struct zwave_mac_frame b_rx[MAX_LOG];
/** Copies of the payloads in @ref b_rx. */
static uint8_t b_payload[MAX_LOG][ZWAVE_RADIO_MAX_FRAME_SIZE];
/** Entries in @ref b_rx. */
static size_t b_rx_len;

/** Delayed ACK of @ref C_ACK_LATE. */
static struct k_work_delayable late_ack;
/** The ACK @ref late_ack sends. */
static uint8_t late_ack_psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
/** Length of @ref late_ack_psdu. */
static int late_ack_len;

/** Send the late ACK. */
static void late_ack_fn(struct k_work *work)
{
	int err;
	ARG_UNUSED(work);

	err = zwave_radio_tx(radio_c, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2, late_ack_psdu, late_ack_len,
			     0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
}

/** Radio C: record the frame and answer A according to @ref c_mode. */
static void c_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx, void *user)
{
	int err;
	struct zwave_mac_frame f;
	struct zwave_mac_frame ack = {
		.home_id = HOME_ID,
		.src = NODE_NONE,
		.dst = NODE_A,
		.header_type = ZWAVE_MAC_HDR_ACK,
		.ch3 = c_ch3,
	};
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len;

	ARG_UNUSED(dev);
	ARG_UNUSED(user);

	err = zwave_mac_decode(rx->psdu, rx->len, rx->rate, c_ch3, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	if (c_log_len < MAX_LOG) {
		c_log[c_log_len++] = (struct logged){
			.time_ms = k_uptime_get(), .f = f, .rssi_dbm = rx->rssi_dbm};
	}
	if (f.src != NODE_A || !f.ack_req || f.dst != NODE_NONE || c_mode == C_SILENT) {
		return;
	}

	ack.seq = c_mode == C_ACK_SEQ0 ? 0 : c_mode == C_ACK_WRONG_SEQ ? OTHER_SEQ : f.seq;
	ack.home_id = c_mode == C_ACK_WRONG_HOME ? OTHER_HOME_ID : HOME_ID;
	len = zwave_mac_encode(&ack, rx->rate, psdu, sizeof(psdu));
	if (c_mode == C_ACK_LATE) {
		memcpy(late_ack_psdu, psdu, len);
		late_ack_len = len;
		k_work_schedule(&late_ack,
				K_MSEC(ACK_WAIT_R2_MS +
				       CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US / USEC_PER_MSEC + 2));
		return;
	}
	err = zwave_radio_tx(radio_c, rx->channel, rx->rate, psdu, len, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
}

/** B's MAC callback: record the frame. */
static void b_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(mac);
	ARG_UNUSED(user_data);

	if (b_rx_len < MAX_LOG) {
		memcpy(b_payload[b_rx_len], f->payload, f->payload_len);
		b_rx[b_rx_len] = *f;
		b_rx[b_rx_len].payload = b_payload[b_rx_len];
		b_rx_len++;
	}
}

/**
 * @brief Send from A and let the medium settle.
 *
 * @param tx The request; @c channel, @c rate and @c seq are filled in when zero.
 * @return The result of @ref zwave_mac_send.
 */
static int send_a(struct zwave_mac_tx tx)
{
	int ret;

	if (tx.channel == 0 && tx.rate == 0) {
		tx.channel = c_ch3 ? 0 : EU_CH_R1_R2;
		tx.rate = c_ch3 ? ZWAVE_RADIO_RATE_R3 : ZWAVE_RADIO_RATE_R2;
	}
	if (tx.seq == 0) {
		tx.seq = SEQ;
	}
	ret = zwave_mac_send(&mac_a, &tx);
	k_sleep(SETTLE);

	return ret;
}

/** Both MACs started on the EU plan in one domain; C listening and silent; logs empty. */
static void before(void)
{
	int err;
	zwave_radio_stop(radio_a);
	zwave_radio_stop(radio_b);
	zwave_radio_stop(radio_c);
	err = zwave_mac_init(&mac_a, radio_a, NULL, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_init(&mac_b, radio_b, b_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_set_address(&mac_a, HOME_ID, NODE_A);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_set_address(&mac_b, HOME_ID, NODE_B);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_start(&mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_start(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_radio_set_region(radio_c, ZWAVE_RADIO_REGION_EU);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_radio_start(radio_c, c_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	c_ch3 = false;
	k_work_init_delayable(&late_ack, late_ack_fn);
	c_mode = C_SILENT;
	c_log_len = 0;
	b_rx_len = 0;
}

/** Move all three to a plan with channel configuration 3. */
static void use_ch3(enum zwave_radio_region region)
{
	int err;
	c_ch3 = true;
	err = zwave_mac_stop(&mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_radio_stop(radio_c);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	err = zwave_mac_set_region(&mac_a, region);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_set_region(&mac_b, region);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_radio_set_region(radio_c, region);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_mac_start(&mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_start(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_radio_start(radio_c, c_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
}

/** 5011 3.12: a singlecast with ACK Req is acknowledged with its sequence number. */
static void after(void);

static void test_ack(void)
{
	TEST_START("ack");
	before();

	static const uint8_t nop[] = {0x00};

	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B,
						 .ack_req = true,
						 .payload = nop,
						 .payload_len = sizeof(nop)}) == 0,
		    "send_a(...) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(memcmp(b_rx[0].payload, nop, sizeof(nop)) == 0,
		    "b_rx[0].payload differs from nop");
	TEST_ASSERT(c_log_len == 2, "data and ACK, got %zu frames", c_log_len);
	TEST_ASSERT(c_log[1].f.header_type == ZWAVE_MAC_HDR_ACK,
		    "c_log[1].f.header_type is %lld, not ZWAVE_MAC_HDR_ACK",
		    (long long)(c_log[1].f.header_type));
	TEST_ASSERT(c_log[1].f.home_id == HOME_ID, "c_log[1].f.home_id is %lld, not HOME_ID",
		    (long long)(c_log[1].f.home_id));
	TEST_ASSERT(c_log[1].f.src == NODE_B, "c_log[1].f.src is %lld, not NODE_B",
		    (long long)(c_log[1].f.src));
	TEST_ASSERT(c_log[1].f.dst == NODE_A, "c_log[1].f.dst is %lld, not NODE_A",
		    (long long)(c_log[1].f.dst));
	TEST_ASSERT(c_log[1].f.seq == SEQ, "c_log[1].f.seq is %lld, not SEQ",
		    (long long)(c_log[1].f.seq));
	TEST_ASSERT(!c_log[1].f.ack_req, "c_log[1].f.ack_req is true");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ack");
}

/** G.9959 Table 7-3: ACKs on the three channels of configuration 3, whatever the number. */
static void test_ack_ch3(void)
{
	TEST_START("ack_ch3");
	before();

	static const enum zwave_radio_region regions[] = {ZWAVE_RADIO_REGION_JP,
							  ZWAVE_RADIO_REGION_KR};
	static const uint8_t seqs[] = {0x00, 0x10, 0xFF};
	static const uint8_t nop[] = {0x00};

	ARRAY_FOR_EACH(regions, r) {
		use_ch3(regions[r]);
		for (uint8_t ch = 0; ch < ZWAVE_RADIO_MAX_CHANNELS; ch++) {
			const struct zwave_mac_tx tx = {
				.dst = NODE_B,
				.seq = seqs[ch],
				.ack_req = true,
				.channel = ch,
				.rate = ZWAVE_RADIO_RATE_R3,
				.payload = nop,
				.payload_len = sizeof(nop),
			};

			b_rx_len = 0;
			c_log_len = 0;
			TEST_ASSERT(zwave_mac_send(&mac_a, &tx) == 0, "region %zu channel %u", r,
				    ch);
			k_sleep(SETTLE);
			TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1",
				    (long long)(b_rx_len));
			TEST_ASSERT(b_rx[0].ch3, "b_rx[0].ch3 is false");
			TEST_ASSERT(b_rx[0].seq == seqs[ch], "b_rx[0].seq is %lld, not seqs[ch]",
				    (long long)(b_rx[0].seq));
			TEST_ASSERT(c_log_len == 2, "data and ACK, got %zu frames", c_log_len);
			TEST_ASSERT(c_log[1].f.header_type == ZWAVE_MAC_HDR_ACK,
				    "c_log[1].f.header_type is %lld, not ZWAVE_MAC_HDR_ACK",
				    (long long)(c_log[1].f.header_type));
			TEST_ASSERT(c_log[1].f.seq == seqs[ch],
				    "c_log[1].f.seq is %lld, not seqs[ch]",
				    (long long)(c_log[1].f.seq));
		}
	}

	/* 0 is a number like any other here, not the one of a legacy node. */
	b_rx_len = 0;
	c_log_len = 0;
	c_mode = C_ACK_SEQ0;
	TEST_ASSERT(zwave_mac_send(&mac_a, &(struct zwave_mac_tx){.dst = NODE_NONE,
								  .seq = SEQ,
								  .ack_req = true,
								  .rate = ZWAVE_RADIO_RATE_R3}) ==
			    -ETIMEDOUT,
		    "sequence number 0 taken for %u", SEQ);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ack_ch3");
}

/** Result of @ref send_work_fn. */
static int send_work_ret;

/** Send from B, the radio of this device. */
static void send_work_fn(struct k_work *work)
{
	const struct zwave_mac_tx tx = {
		.dst = NODE_A,
		.ack_req = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
		.seq = SEQ,
	};

	ARG_UNUSED(work);

	send_work_ret = zwave_mac_send(&mac_b, &tx);
}

/** An application may send from the system work queue: the ACK does not need it. */
static void test_ack_in_work(void)
{
	TEST_START("ack_in_work");
	before();

	static K_WORK_DEFINE(send_work, send_work_fn);
	struct k_work_sync sync;

	k_work_submit(&send_work);
	k_work_flush(&send_work, &sync);
	k_sleep(SETTLE);
	TEST_ASSERT(send_work_ret == 0, "send_work_ret is %lld, not 0", (long long)(send_work_ret));
	TEST_ASSERT(c_log_len == 2, "data and ACK, got %zu frames", c_log_len);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ack_in_work");
}

/** 5011 3.14: without ACK Req no ACK follows, and the send succeeds at once. */
static void test_ack_off(void)
{
	TEST_START("ack_off");
	before();

	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B}) == 0,
		    "send_a((struct zwave_mac_tx){.dst = NODE_B}) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(c_log_len == 1, "c_log_len is %lld, not 1", (long long)(c_log_len));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ack_off");
}

/** 5011 3.18: with no ACK, aMacMaxFrameRetries retransmissions with one sequence number. */
static void test_retransmission(void)
{
	int err;
	TEST_START("retransmission");
	before();

	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == -ETIMEDOUT,
		    "send_a(...) is not -ETIMEDOUT");
	TEST_ASSERT(c_log_len == 1 + MAX_FRAME_RETRIES,
		    "c_log_len is %lld, not 1 + MAX_FRAME_RETRIES", (long long)(c_log_len));
	for (size_t i = 0; i < c_log_len; i++) {
		TEST_ASSERT(c_log[i].f.seq == SEQ, "attempt %zu", i);
	}
	for (size_t i = 1; i < c_log_len; i++) {
		int64_t gap = c_log[i].time_ms - c_log[i - 1].time_ms;
		int64_t wait = ACK_WAIT_R2_MS + CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US / USEC_PER_MSEC;

		TEST_ASSERT(gap >= wait + MIN_RETRANSMIT_DELAY_MS - 1, "gap %lld ms", gap);
		TEST_ASSERT(gap <= wait + MAX_RETRANSMIT_DELAY_MS + FRAME_MS + SLACK_MS,
			    "gap %lld ms", gap);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("retransmission");
}

/** KR: the random delay comes after the pause, for two nodes not to collide again and again. */
static void test_retransmission_kr(void)
{
	int err;
	TEST_START("retransmission_kr");
	before();

	use_ch3(ZWAVE_RADIO_REGION_KR);
	err = zwave_mac_stop(&mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == -ETIMEDOUT,
		    "send_a(...) is not -ETIMEDOUT");
	TEST_ASSERT(c_log_len == 1 + MAX_FRAME_RETRIES,
		    "c_log_len is %lld, not 1 + MAX_FRAME_RETRIES", (long long)(c_log_len));
	for (size_t i = 1; i < c_log_len; i++) {
		int64_t gap = c_log[i].time_ms - c_log[i - 1].time_ms;

		TEST_ASSERT(gap > PAUSE_KR_MS + MIN_RETRANSMIT_DELAY_MS, "gap %lld ms", gap);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("retransmission_kr");
}

/** G.9959 8.1.3.3.7: a sender accepts sequence number 0 in an ACK, for legacy nodes. */
static void test_ack_seq0(void)
{
	TEST_START("ack_seq0");
	before();

	c_mode = C_ACK_SEQ0;
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}) == 0,
		    "send_a(...) is not 0");
	/* C does not hear its own ACK: one frame means no retransmission. */
	TEST_ASSERT(c_log_len == 1, "retransmitted after an ACK with sequence 0");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ack_seq0");
}

/** G.9959 8.1.3.3.7 and 8.1.5.1.4.3: an ACK with another sequence number or HomeID fails. */
static void test_ack_mismatch(void)
{
	TEST_START("ack_mismatch");
	before();

	c_mode = C_ACK_WRONG_SEQ;
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}) == -ETIMEDOUT,
		    "send_a(...) is not -ETIMEDOUT");
	c_mode = C_ACK_WRONG_HOME;
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}) == -ETIMEDOUT,
		    "send_a(...) is not -ETIMEDOUT");
	/* ...unless the sender expects the ACK there (5006 Figure 4.30). */
	TEST_ASSERT(send_a((struct zwave_mac_tx){
			    .dst = NODE_NONE, .ack_req = true, .ack_home_id = OTHER_HOME_ID}) == 0,
		    "send_a(...) is not 0");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ack_mismatch");
}

/** Errata 5004 3.3: an ACK during the backoff ends the transmission without a retry. */
static void test_ack_during_backoff(void)
{
	TEST_START("ack_during_backoff");
	before();

	c_mode = C_ACK_LATE;
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}) == 0,
		    "send_a(...) is not 0");
	TEST_ASSERT(c_log_len == 1, "retransmitted, %zu frames", c_log_len);

	after();
	ZWAVE_TEST_PASS_AND_EXIT("ack_during_backoff");
}

/** G.9959 8.1.3.6: a broadcast reaches B, is not acknowledged and may not ask for an ACK. */
static void test_broadcast(void)
{
	TEST_START("broadcast");
	before();

	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_BROADCAST}) == 0,
		    "send_a(...) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(b_rx[0].dst == ZWAVE_NODE_ID_BROADCAST,
		    "b_rx[0].dst is %lld, not ZWAVE_NODE_ID_BROADCAST", (long long)(b_rx[0].dst));
	TEST_ASSERT(c_log_len == 1, "c_log_len is %lld, not 1", (long long)(c_log_len));
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_BROADCAST,
						 .ack_req = true}) == -EINVAL,
		    "send_a(...) is not -EINVAL");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("broadcast");
}

/** 5011 3.8 and 3.16: a multicast reaches the nodes in its mask and is not acknowledged. */
static void test_multicast(void)
{
	TEST_START("multicast");
	before();

	uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};

	TEST_ASSERT(send_a((struct zwave_mac_tx){.mcast_mask = mask}) == 0,
		    "send_a((struct zwave_mac_tx){.mcast_mask = mask}) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(b_rx[0].header_type == ZWAVE_MAC_HDR_MULTICAST,
		    "b_rx[0].header_type is %lld, not ZWAVE_MAC_HDR_MULTICAST",
		    (long long)(b_rx[0].header_type));
	TEST_ASSERT(c_log_len == 1, "multicast acknowledged");

	mask[0] = BIT(NODE_NONE - 1);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.mcast_mask = mask}) == 0,
		    "send_a((struct zwave_mac_tx){.mcast_mask = mask}) is not 0");
	TEST_ASSERT(b_rx_len == 1, "B took a multicast without its bit");
	TEST_ASSERT(send_a((struct zwave_mac_tx){.mcast_mask = mask, .ack_req = true}) == -EINVAL,
		    "send_a(...) is not -EINVAL");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("multicast");
}

/** G.9959 8.1.5.1.3: B drops other domains and other nodes, unless promiscuous. */
static void test_filtering(void)
{
	int err;
	TEST_START("filtering");
	before();

	err = zwave_mac_set_address(&mac_a, OTHER_HOME_ID, NODE_A);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == -ETIMEDOUT,
		    "B acknowledged another domain");
	TEST_ASSERT(b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(b_rx_len));

	err = zwave_mac_set_address(&mac_a, HOME_ID, NODE_A);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE}) == 0,
		    "send_a((struct zwave_mac_tx){.dst = NODE_NONE}) is not 0");
	TEST_ASSERT(b_rx_len == 0, "B took a frame for another node");

	/* Promiscuous: everything goes up; only frames for B on B's HomeID are acknowledged. */
	zwave_mac_set_promiscuous(&mac_b, true);
	c_log_len = 0;
	err = zwave_mac_set_address(&mac_a, OTHER_HOME_ID, NODE_A);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == -ETIMEDOUT,
		    "send_a(...) is not -ETIMEDOUT");
	TEST_ASSERT(b_rx_len == 1 + MAX_FRAME_RETRIES,
		    "b_rx_len is %lld, not 1 + MAX_FRAME_RETRIES", (long long)(b_rx_len));
	TEST_ASSERT(c_log_len == 1 + MAX_FRAME_RETRIES, "promiscuous B acknowledged");

	/* In learn mode B acknowledges another domain too, on its own HomeID. */
	zwave_mac_set_ack_any_home(&mac_b, true);
	TEST_ASSERT(send_a((struct zwave_mac_tx){
			    .dst = NODE_B, .ack_req = true, .ack_home_id = HOME_ID}) == 0,
		    "send_a(...) is not 0");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("filtering");
}

/** 5011 3.28: the ACK to a low-power frame has its Low power bit set. */
static void test_low_power(void)
{
	TEST_START("low_power");
	before();

	TEST_ASSERT(send_a((struct zwave_mac_tx){
			    .dst = NODE_B, .ack_req = true, .low_power = true}) == 0,
		    "send_a(...) is not 0");
	TEST_ASSERT(c_log_len == 2, "c_log_len is %lld, not 2", (long long)(c_log_len));
	TEST_ASSERT(c_log[0].f.low_power, "c_log[0].f.low_power is false");
	TEST_ASSERT(c_log[1].f.low_power, "c_log[1].f.low_power is false");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("low_power");
}

/** 5012 3.38: NOP Power sets how far the power of its ACK is reduced. */
static void test_nop_power(void)
{
	TEST_START("nop_power");
	before();

	static const struct {
		uint8_t payload[4];
		uint8_t len;
		uint8_t damping_db;
	} cases[] = {
		{{0x01, 0x18, 0x00, 0x00}, 4, 0},  {{0x01, 0x18, 0x00, 0x06}, 4, 6},
		{{0x01, 0x18, 0x00, 0x0E}, 4, 14}, {{0x01, 0x18, 0x00, 0x0F}, 4, 0},
		{{0x01, 0x18, 0x60}, 3, 6},        {{0x01, 0x18, 0x20}, 3, 14},
		{{0x01, 0x18, 0x55}, 3, 0},        {{0x01, 0x02, 0x00, 0x06}, 4, 0},
	};

	ARRAY_FOR_EACH(cases, i) {
		c_log_len = 0;
		TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B,
							 .ack_req = true,
							 .payload = cases[i].payload,
							 .payload_len = cases[i].len}) == 0,
			    "send_a(...) is not 0");
		TEST_ASSERT(c_log_len == 2, "c_log_len is %lld, not 2", (long long)(c_log_len));
		/* C hears both nodes over the same attenuation. */
		TEST_ASSERT(c_log[0].rssi_dbm - c_log[1].rssi_dbm == cases[i].damping_db,
			    "case %zu: data %d dBm, ACK %d dBm", i, c_log[0].rssi_dbm,
			    c_log[1].rssi_dbm);
	}

	after();
	ZWAVE_TEST_PASS_AND_EXIT("nop_power");
}

/** The sender's own reduction applies to that frame only. */
static void test_damping(void)
{
	TEST_START("damping");
	before();

	TEST_ASSERT(
		send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true, .damping_db = 9}) == 0,
		"send_a(...) is not 0");
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == 0,
		    "send_a(...) is not 0");
	TEST_ASSERT(c_log_len == 4, "c_log_len is %lld, not 4", (long long)(c_log_len));
	TEST_ASSERT(c_log[1].rssi_dbm - c_log[0].rssi_dbm == 9,
		    "c_log[1].rssi_dbm - c_log[0].rssi_dbm is %lld, not 9",
		    (long long)(c_log[1].rssi_dbm - c_log[0].rssi_dbm));
	TEST_ASSERT(c_log[1].rssi_dbm == c_log[2].rssi_dbm,
		    "c_log[1].rssi_dbm is %lld, not c_log[2].rssi_dbm",
		    (long long)(c_log[1].rssi_dbm));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("damping");
}

/** MD-DATA.confirm statuses of G.9959 8.1.2.1.1 for bad requests. */
static void test_bad_requests(void)
{
	int err;
	TEST_START("bad_requests");
	before();

	static const uint8_t big[MAX_MSDU_R2 + 1];

	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B,
						 .payload = big,
						 .payload_len = sizeof(big)}) == -EMSGSIZE,
		    "send_a(...) is not -EMSGSIZE");
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B, .seq = 0x10}) == -EINVAL,
		    "send_a((struct zwave_mac_tx){.dst = NODE_B, .seq = 0x10}) is not -EINVAL");
	TEST_ASSERT(zwave_mac_send(&mac_a, &(struct zwave_mac_tx){.dst = NODE_B,
								  .seq = SEQ,
								  .channel = 0,
								  .rate = ZWAVE_RADIO_RATE_R1}) ==
			    -EINVAL,
		    "R1 on the EU R3 channel");
	TEST_ASSERT(c_log_len == 0, "c_log_len is %lld, not 0", (long long)(c_log_len));

	err = zwave_mac_stop(&mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_B}) == -ENETDOWN,
		    "send_a((struct zwave_mac_tx){.dst = NODE_B}) is not -ENETDOWN");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("bad_requests");
}

/** 5006 Figure 4.21: a node with NodeID 0 acknowledges a frame to NodeID 0, also promiscuous. */
static void test_node_id_0(void)
{
	int err;
	TEST_START("node_id_0");
	before();

	err = zwave_mac_set_address(&mac_b, HOME_ID, ZWAVE_NODE_ID_UNINIT);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	zwave_mac_set_promiscuous(&mac_b, true);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_UNINIT, .ack_req = true}) ==
			    0,
		    "send_a(...) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(c_log_len == 2, "data and ACK, got %zu frames", c_log_len);
	TEST_ASSERT(c_log[1].f.src == ZWAVE_NODE_ID_UNINIT,
		    "c_log[1].f.src is %lld, not ZWAVE_NODE_ID_UNINIT",
		    (long long)(c_log[1].f.src));

	after();
	ZWAVE_TEST_PASS_AND_EXIT("node_id_0");
}

/** G.9959 8.1.3.3.5: routed MPDUs on B's HomeID reach B's network layer whatever their Dst. */
static void test_routed_up(void)
{
	int err;
	TEST_START("routed_up");
	before();

	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .routed = true}) == 0,
		    "send_a(...) is not 0");
	TEST_ASSERT(b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(b_rx_len));
	TEST_ASSERT(b_rx[0].routed, "b_rx[0].routed is false");
	TEST_ASSERT(c_log_len == 1, "B acknowledged a routed frame for another node");

	err = zwave_mac_set_address(&mac_a, OTHER_HOME_ID, NODE_A);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .routed = true}) == 0,
		    "send_a(...) is not 0");
	TEST_ASSERT(b_rx_len == 1, "B took a routed frame of another domain");

	after();
	ZWAVE_TEST_PASS_AND_EXIT("routed_up");
}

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

/** Stop the MACs, whose work must not outlive a test. */
static void after(void)
{
	(void)zwave_mac_stop(&mac_a);
	(void)zwave_mac_stop(&mac_b);
}

static const struct bst_test_instance mac_tests[] = {
	{.test_id = "ack", .test_main_f = test_ack},
	{.test_id = "ack_ch3", .test_main_f = test_ack_ch3},
	{.test_id = "ack_in_work", .test_main_f = test_ack_in_work},
	{.test_id = "ack_off", .test_main_f = test_ack_off},
	{.test_id = "retransmission", .test_main_f = test_retransmission},
	{.test_id = "retransmission_kr", .test_main_f = test_retransmission_kr},
	{.test_id = "ack_seq0", .test_main_f = test_ack_seq0},
	{.test_id = "ack_mismatch", .test_main_f = test_ack_mismatch},
	{.test_id = "ack_during_backoff", .test_main_f = test_ack_during_backoff},
	{.test_id = "broadcast", .test_main_f = test_broadcast},
	{.test_id = "multicast", .test_main_f = test_multicast},
	{.test_id = "filtering", .test_main_f = test_filtering},
	{.test_id = "low_power", .test_main_f = test_low_power},
	{.test_id = "nop_power", .test_main_f = test_nop_power},
	{.test_id = "damping", .test_main_f = test_damping},
	{.test_id = "bad_requests", .test_main_f = test_bad_requests},
	{.test_id = "node_id_0", .test_main_f = test_node_id_0},
	{.test_id = "routed_up", .test_main_f = test_routed_up},
	{.test_id = "fl_beam", .test_main_f = test_fl_beam},
	{.test_id = "fl_send", .test_main_f = test_fl_send},
	{.test_id = "sleeping", .test_main_f = test_sleeping},
	{.test_id = "fl_beam_ch3", .test_main_f = test_fl_beam_ch3},
	{.test_id = "beam_ch3", .test_main_f = test_beam_ch3},
	{.test_id = "beam_ch3_timing", .test_main_f = test_beam_ch3_timing},
	{.test_id = "cca_busy", .test_main_f = test_cca_busy},
	{.test_id = "cca_no_cca", .test_main_f = test_cca_no_cca},
	{.test_id = "cca_threshold", .test_main_f = test_cca_threshold},
	{.test_id = "cca_other_channel", .test_main_f = test_cca_other_channel},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_mac_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, mac_tests);
}
