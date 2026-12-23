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
#include <zephyr/ztest.h>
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
	ARG_UNUSED(work);

	zassert_ok(zwave_radio_tx(radio_c, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2, late_ack_psdu,
				  late_ack_len, 0));
}

/** Radio C: record the frame and answer A according to @ref c_mode. */
static void c_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx, void *user)
{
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

	zassert_ok(zwave_mac_decode(rx->psdu, rx->len, rx->rate, c_ch3, &f));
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
	zassert_ok(zwave_radio_tx(radio_c, rx->channel, rx->rate, psdu, len, 0));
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
		tx.channel = EU_CH_R1_R2;
		tx.rate = ZWAVE_RADIO_RATE_R2;
	}
	if (tx.seq == 0) {
		tx.seq = SEQ;
	}
	ret = zwave_mac_send(&mac_a, &tx);
	k_sleep(SETTLE);

	return ret;
}

/** Both MACs started on the EU plan in one domain; C listening and silent; logs empty. */
static void before(void *fixture)
{
	ARG_UNUSED(fixture);

	zwave_radio_stop(radio_a);
	zwave_radio_stop(radio_b);
	zwave_radio_stop(radio_c);
	zassert_ok(zwave_mac_init(&mac_a, radio_a, NULL, NULL));
	zassert_ok(zwave_mac_init(&mac_b, radio_b, b_cb, NULL));
	zassert_ok(zwave_mac_set_address(&mac_a, HOME_ID, NODE_A));
	zassert_ok(zwave_mac_set_address(&mac_b, HOME_ID, NODE_B));
	zassert_ok(zwave_mac_start(&mac_a));
	zassert_ok(zwave_mac_start(&mac_b));
	zassert_ok(zwave_radio_set_region(radio_c, ZWAVE_RADIO_REGION_EU));
	zassert_ok(zwave_radio_start(radio_c, c_rx, NULL));
	c_ch3 = false;
	k_work_init_delayable(&late_ack, late_ack_fn);
	c_mode = C_SILENT;
	c_log_len = 0;
	b_rx_len = 0;
}

/** 5011 3.12: a singlecast with ACK Req is acknowledged with its sequence number. */
ZTEST(zwave_mac, test_ack)
{
	static const uint8_t nop[] = {0x00};

	zassert_ok(send_a((struct zwave_mac_tx){
		.dst = NODE_B, .ack_req = true, .payload = nop, .payload_len = sizeof(nop)}));
	zassert_equal(b_rx_len, 1);
	zassert_mem_equal(b_rx[0].payload, nop, sizeof(nop));
	zassert_equal(c_log_len, 2, "data and ACK, got %zu frames", c_log_len);
	zassert_equal(c_log[1].f.header_type, ZWAVE_MAC_HDR_ACK);
	zassert_equal(c_log[1].f.home_id, HOME_ID);
	zassert_equal(c_log[1].f.src, NODE_B);
	zassert_equal(c_log[1].f.dst, NODE_A);
	zassert_equal(c_log[1].f.seq, SEQ);
	zassert_false(c_log[1].f.ack_req);
}

/** G.9959 Table 7-3: ACKs on the three channels of configuration 3, whatever the number. */
ZTEST(zwave_mac, test_ack_ch3)
{
	static const enum zwave_radio_region regions[] = {ZWAVE_RADIO_REGION_JP,
							  ZWAVE_RADIO_REGION_KR};
	static const uint8_t seqs[] = {0x00, 0x10, 0xFF};
	static const uint8_t nop[] = {0x00};

	c_ch3 = true;
	ARRAY_FOR_EACH(regions, r) {
		zassert_ok(zwave_mac_stop(&mac_a));
		zassert_ok(zwave_mac_stop(&mac_b));
		zassert_ok(zwave_radio_stop(radio_c));
		zassert_ok(zwave_mac_set_region(&mac_a, regions[r]));
		zassert_ok(zwave_mac_set_region(&mac_b, regions[r]));
		zassert_ok(zwave_radio_set_region(radio_c, regions[r]));
		zassert_ok(zwave_mac_start(&mac_a));
		zassert_ok(zwave_mac_start(&mac_b));
		zassert_ok(zwave_radio_start(radio_c, c_rx, NULL));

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
			zassert_ok(zwave_mac_send(&mac_a, &tx), "region %zu channel %u", r, ch);
			k_sleep(SETTLE);
			zassert_equal(b_rx_len, 1);
			zassert_true(b_rx[0].ch3);
			zassert_equal(b_rx[0].seq, seqs[ch]);
			zassert_equal(c_log_len, 2, "data and ACK, got %zu frames", c_log_len);
			zassert_equal(c_log[1].f.header_type, ZWAVE_MAC_HDR_ACK);
			zassert_equal(c_log[1].f.seq, seqs[ch]);
		}
	}

	/* 0 is a number like any other here, not the one of a legacy node. */
	b_rx_len = 0;
	c_log_len = 0;
	c_mode = C_ACK_SEQ0;
	zassert_equal(zwave_mac_send(&mac_a, &(struct zwave_mac_tx){.dst = NODE_NONE,
								    .seq = SEQ,
								    .ack_req = true,
								    .rate = ZWAVE_RADIO_RATE_R3}),
		      -ETIMEDOUT, "sequence number 0 taken for %u", SEQ);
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
ZTEST(zwave_mac, test_ack_in_work)
{
	static K_WORK_DEFINE(send_work, send_work_fn);
	struct k_work_sync sync;

	k_work_submit(&send_work);
	k_work_flush(&send_work, &sync);
	k_sleep(SETTLE);
	zassert_ok(send_work_ret);
	zassert_equal(c_log_len, 2, "data and ACK, got %zu frames", c_log_len);
}

/** 5011 3.14: without ACK Req no ACK follows, and the send succeeds at once. */
ZTEST(zwave_mac, test_ack_off)
{
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_B}));
	zassert_equal(b_rx_len, 1);
	zassert_equal(c_log_len, 1);
}

/** 5011 3.18: with no ACK, aMacMaxFrameRetries retransmissions with one sequence number. */
ZTEST(zwave_mac, test_retransmission)
{
	zassert_ok(zwave_mac_stop(&mac_b));
	zassert_equal(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}), -ETIMEDOUT);
	zassert_equal(c_log_len, 1 + MAX_FRAME_RETRIES);
	for (size_t i = 0; i < c_log_len; i++) {
		zassert_equal(c_log[i].f.seq, SEQ, "attempt %zu", i);
	}
	for (size_t i = 1; i < c_log_len; i++) {
		int64_t gap = c_log[i].time_ms - c_log[i - 1].time_ms;
		int64_t wait = ACK_WAIT_R2_MS + CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US / USEC_PER_MSEC;

		zassert_true(gap >= wait + MIN_RETRANSMIT_DELAY_MS - 1, "gap %lld ms", gap);
		zassert_true(gap <= wait + MAX_RETRANSMIT_DELAY_MS + FRAME_MS + SLACK_MS,
			     "gap %lld ms", gap);
	}
}

/** G.9959 8.1.3.3.7: a sender accepts sequence number 0 in an ACK, for legacy nodes. */
ZTEST(zwave_mac, test_ack_seq0)
{
	c_mode = C_ACK_SEQ0;
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}));
	/* C does not hear its own ACK: one frame means no retransmission. */
	zassert_equal(c_log_len, 1, "retransmitted after an ACK with sequence 0");
}

/** G.9959 8.1.3.3.7 and 8.1.5.1.4.3: an ACK with another sequence number or HomeID fails. */
ZTEST(zwave_mac, test_ack_mismatch)
{
	c_mode = C_ACK_WRONG_SEQ;
	zassert_equal(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}), -ETIMEDOUT);
	c_mode = C_ACK_WRONG_HOME;
	zassert_equal(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}), -ETIMEDOUT);
	/* ...unless the sender expects the ACK there (5006 Figure 4.30). */
	zassert_ok(send_a((struct zwave_mac_tx){
		.dst = NODE_NONE, .ack_req = true, .ack_home_id = OTHER_HOME_ID}));
}

/** Errata 5004 3.3: an ACK during the backoff ends the transmission without a retry. */
ZTEST(zwave_mac, test_ack_during_backoff)
{
	c_mode = C_ACK_LATE;
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .ack_req = true}));
	zassert_equal(c_log_len, 1, "retransmitted, %zu frames", c_log_len);
}

/** G.9959 8.1.3.6: a broadcast reaches B, is not acknowledged and may not ask for an ACK. */
ZTEST(zwave_mac, test_broadcast)
{
	zassert_ok(send_a((struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_BROADCAST}));
	zassert_equal(b_rx_len, 1);
	zassert_equal(b_rx[0].dst, ZWAVE_NODE_ID_BROADCAST);
	zassert_equal(c_log_len, 1);
	zassert_equal(
		send_a((struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_BROADCAST, .ack_req = true}),
		-EINVAL);
}

/** 5011 3.8 and 3.16: a multicast reaches the nodes in its mask and is not acknowledged. */
ZTEST(zwave_mac, test_multicast)
{
	uint8_t mask[ZWAVE_MAC_MCAST_MASK_SIZE] = {BIT(NODE_B - 1)};

	zassert_ok(send_a((struct zwave_mac_tx){.mcast_mask = mask}));
	zassert_equal(b_rx_len, 1);
	zassert_equal(b_rx[0].header_type, ZWAVE_MAC_HDR_MULTICAST);
	zassert_equal(c_log_len, 1, "multicast acknowledged");

	mask[0] = BIT(NODE_NONE - 1);
	zassert_ok(send_a((struct zwave_mac_tx){.mcast_mask = mask}));
	zassert_equal(b_rx_len, 1, "B took a multicast without its bit");
	zassert_equal(send_a((struct zwave_mac_tx){.mcast_mask = mask, .ack_req = true}), -EINVAL);
}

/** G.9959 8.1.5.1.3: B drops other domains and other nodes, unless promiscuous. */
ZTEST(zwave_mac, test_filtering)
{
	zassert_ok(zwave_mac_set_address(&mac_a, OTHER_HOME_ID, NODE_A));
	zassert_equal(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}), -ETIMEDOUT,
		      "B acknowledged another domain");
	zassert_equal(b_rx_len, 0);

	zassert_ok(zwave_mac_set_address(&mac_a, HOME_ID, NODE_A));
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_NONE}));
	zassert_equal(b_rx_len, 0, "B took a frame for another node");

	/* Promiscuous: everything goes up; only frames for B on B's HomeID are acknowledged. */
	zwave_mac_set_promiscuous(&mac_b, true);
	c_log_len = 0;
	zassert_ok(zwave_mac_set_address(&mac_a, OTHER_HOME_ID, NODE_A));
	zassert_equal(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}), -ETIMEDOUT);
	zassert_equal(b_rx_len, 1 + MAX_FRAME_RETRIES);
	zassert_equal(c_log_len, 1 + MAX_FRAME_RETRIES, "promiscuous B acknowledged");

	/* In learn mode B acknowledges another domain too, on its own HomeID. */
	zwave_mac_set_ack_any_home(&mac_b, true);
	zassert_ok(send_a(
		(struct zwave_mac_tx){.dst = NODE_B, .ack_req = true, .ack_home_id = HOME_ID}));
}

/** 5011 3.28: the ACK to a low-power frame has its Low power bit set. */
ZTEST(zwave_mac, test_low_power)
{
	zassert_ok(
		send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true, .low_power = true}));
	zassert_equal(c_log_len, 2);
	zassert_true(c_log[0].f.low_power);
	zassert_true(c_log[1].f.low_power);
}

/** 5012 3.38: NOP Power sets how far the power of its ACK is reduced. */
ZTEST(zwave_mac, test_nop_power)
{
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
		zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_B,
							.ack_req = true,
							.payload = cases[i].payload,
							.payload_len = cases[i].len}));
		zassert_equal(c_log_len, 2);
		/* C hears both nodes over the same attenuation. */
		zassert_equal(c_log[0].rssi_dbm - c_log[1].rssi_dbm, cases[i].damping_db,
			      "case %zu: data %d dBm, ACK %d dBm", i, c_log[0].rssi_dbm,
			      c_log[1].rssi_dbm);
	}
}

/** The sender's own reduction applies to that frame only. */
ZTEST(zwave_mac, test_damping)
{
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true, .damping_db = 9}));
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}));
	zassert_equal(c_log_len, 4);
	zassert_equal(c_log[1].rssi_dbm - c_log[0].rssi_dbm, 9);
	zassert_equal(c_log[1].rssi_dbm, c_log[2].rssi_dbm);
}

/** MD-DATA.confirm statuses of G.9959 8.1.2.1.1 for bad requests. */
ZTEST(zwave_mac, test_bad_requests)
{
	static const uint8_t big[MAX_MSDU_R2 + 1];

	zassert_equal(send_a((struct zwave_mac_tx){
			      .dst = NODE_B, .payload = big, .payload_len = sizeof(big)}),
		      -EMSGSIZE);
	zassert_equal(send_a((struct zwave_mac_tx){.dst = NODE_B, .seq = 0x10}), -EINVAL);
	zassert_equal(zwave_mac_send(&mac_a, &(struct zwave_mac_tx){.dst = NODE_B,
								    .seq = SEQ,
								    .channel = 0,
								    .rate = ZWAVE_RADIO_RATE_R1}),
		      -EINVAL, "R1 on the EU R3 channel");
	zassert_equal(c_log_len, 0);

	zassert_ok(zwave_mac_stop(&mac_a));
	zassert_equal(send_a((struct zwave_mac_tx){.dst = NODE_B}), -ENETDOWN);

	/* No fragmented beams, so no FL node on a plan with channel configuration 3. */
	zassert_ok(zwave_mac_set_fl(&mac_a, ZWAVE_MAC_FL_1000MS));
	zassert_equal(zwave_mac_set_region(&mac_a, ZWAVE_RADIO_REGION_JP), -ENOTSUP);
	zassert_ok(zwave_mac_set_fl(&mac_a, 0));
	zassert_ok(zwave_mac_set_region(&mac_a, ZWAVE_RADIO_REGION_JP));
	zassert_equal(zwave_mac_set_fl(&mac_a, ZWAVE_MAC_FL_1000MS), -ENOTSUP);
}

/** 5006 Figure 4.21: a node with NodeID 0 acknowledges a frame to NodeID 0, also promiscuous. */
ZTEST(zwave_mac, test_node_id_0)
{
	zassert_ok(zwave_mac_set_address(&mac_b, HOME_ID, ZWAVE_NODE_ID_UNINIT));
	zwave_mac_set_promiscuous(&mac_b, true);
	zassert_ok(send_a((struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_UNINIT, .ack_req = true}));
	zassert_equal(b_rx_len, 1);
	zassert_equal(c_log_len, 2, "data and ACK, got %zu frames", c_log_len);
	zassert_equal(c_log[1].f.src, ZWAVE_NODE_ID_UNINIT);
}

/** G.9959 8.1.3.3.5: routed MPDUs on B's HomeID reach B's network layer whatever their Dst. */
ZTEST(zwave_mac, test_routed_up)
{
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .routed = true}));
	zassert_equal(b_rx_len, 1);
	zassert_true(b_rx[0].routed);
	zassert_equal(c_log_len, 1, "B acknowledged a routed frame for another node");

	zassert_ok(zwave_mac_set_address(&mac_a, OTHER_HOME_ID, NODE_A));
	zassert_ok(send_a((struct zwave_mac_tx){.dst = NODE_NONE, .routed = true}));
	zassert_equal(b_rx_len, 1, "B took a routed frame of another domain");
}

/** Make B an FL node and let it fall asleep. */
static void b_sleeps(void)
{
	zassert_ok(zwave_mac_stop(&mac_b));
	zassert_ok(zwave_mac_set_fl(&mac_b, ZWAVE_MAC_FL_1000MS));
	zassert_ok(zwave_mac_start(&mac_b));
	zwave_mac_allow_sleep(&mac_b, true);
	k_msleep(FL_AWAKE_MS + SLACK_MS);
}

/** Send a frame to B; whether B acknowledged it. */
static bool b_answers(void)
{
	return send_a((struct zwave_mac_tx){.dst = NODE_B, .ack_req = true}) == 0;
}

/** Send a long beam from C, then a frame from A; whether B acknowledged it. */
static bool b_answers_beam(uint8_t node_id, uint8_t hash)
{
	zassert_ok(zwave_radio_tx_beam(
		radio_c, &(struct zwave_radio_beam){.node_id = node_id, .home_id_hash = hash},
		BEAM_LONG_MS));

	return b_answers();
}

/** G.9959 8.1.3.10 and 8.1.3.12: an FL node sleeps, and a beam for it wakes it. */
ZTEST(zwave_mac, test_fl_beam)
{
	b_sleeps();
	zassert_false(b_answers(), "B is awake");
	zassert_false(b_answers_beam(NODE_NONE, HOME_ID_HASH), "woken by another node's beam");
	zassert_false(b_answers_beam(NODE_B, HOME_ID_HASH ^ 1), "woken by another domain's beam");

	c_log_len = 0;
	zassert_true(b_answers_beam(NODE_B, HOME_ID_HASH));
	zassert_equal(c_log[1].f.beam_info, BEAM_INFO_LONG);

	/* The frame keeps it awake for 2 s more. */
	k_msleep(FL_AWAKE_MS - MSEC_PER_SEC / 2);
	zassert_true(b_answers());
	k_msleep(FL_AWAKE_MS);
	zassert_false(b_answers(), "B did not go back to sleep");

	zassert_true(b_answers_beam(ZWAVE_NODE_ID_BROADCAST, NO_HOME_ID_HASH));
}

/** 5046 8.4.8: a sleeping FL node wakes to send, stays awake for 2 s, then sleeps again. */
ZTEST(zwave_mac, test_fl_send)
{
	const struct zwave_mac_tx tx = {
		.dst = NODE_A,
		.seq = SEQ,
		.ack_req = true,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};

	b_sleeps();
	zassert_ok(zwave_mac_send(&mac_b, &tx));
	k_msleep(FL_AWAKE_MS - MSEC_PER_SEC / 2);
	zassert_true(b_answers());
	k_msleep(FL_AWAKE_MS);
	zassert_false(b_answers());

	zwave_mac_allow_sleep(&mac_b, false);
	k_msleep(FL_AWAKE_MS * 2);
	zassert_true(b_answers(), "asleep though not allowed");
}

/** Length of the noise @ref noise_fn makes, in ms. */
static uint32_t noise_ms;
/** When the noise ended. */
static int64_t noise_end;

/** Keep the R1/R2 channel busy from C, with a beam no node listens to. */
static void noise_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	zassert_ok(zwave_radio_tx_beam(
		radio_c,
		&(struct zwave_radio_beam){.node_id = NODE_NONE, .home_id_hash = NO_HOME_ID_HASH},
		noise_ms));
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
ZTEST(zwave_mac, test_cca_busy)
{
	const struct zwave_mac_tx tx = {
		.dst = ZWAVE_NODE_ID_BROADCAST,
		.seq = SEQ,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};
	int64_t end;

	zassert_ok(send_a_in_noise(NOISE_MS, &tx, &end));
	zassert_equal(b_rx_len, 1);
	zassert_true(end >= noise_end, "sent %lld ms before the end", noise_end - end);
	zassert_true(end <= noise_end + MAX_RETRANSMIT_DELAY_MS + FRAME_MS + SLACK_MS,
		     "sent %lld ms after the end", end - noise_end);
}

/** G.9959 8.1.5.1.1: NO_CCA once the channel was busy for macCCARetryDuration. */
ZTEST(zwave_mac, test_cca_no_cca)
{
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

		zassert_equal(send_a_in_noise(NOISE_LONG_MS, &tx, &end), -EBUSY);
		zassert_true(end - start >= CCA_RETRY_DURATION_MS, "%lld ms", end - start);
		zassert_true(end - start <=
				     CCA_RETRY_DURATION_MS + MAX_RETRANSMIT_DELAY_MS + SLACK_MS,
			     "%lld ms", end - start);
		zassert_equal(b_rx_len, 0);
		tx.wake_up_ms = ZWAVE_MAC_FL_1000MS;
	}
}

/** G.9959 7.1.2.5.4: a signal below the CCA threshold does not hold a frame back. */
ZTEST(zwave_mac, test_cca_threshold)
{
	const struct zwave_mac_tx tx = {
		.dst = ZWAVE_NODE_ID_BROADCAST,
		.seq = SEQ,
		.channel = EU_CH_R1_R2,
		.rate = ZWAVE_RADIO_RATE_R2,
	};
	int64_t end;
	int ret;

	zassert_ok(zwave_radio_set_tx_power(radio_c, NOISE_WEAK_DBM));
	ret = send_a_in_noise(NOISE_MS, &tx, &end);
	zassert_ok(zwave_radio_set_tx_power(radio_c, 0));
	zassert_ok(ret);
	zassert_true(end < noise_end - NOISE_MS / 2, "waited for a weak signal");
}

/** 5011 3.10: noise on one channel does not hold back a frame on the other. */
ZTEST(zwave_mac, test_cca_other_channel)
{
	const struct zwave_mac_tx tx = {
		.dst = ZWAVE_NODE_ID_BROADCAST,
		.seq = SEQ,
		.channel = EU_CH_R3,
		.rate = ZWAVE_RADIO_RATE_R3,
	};
	int64_t end;

	zassert_ok(send_a_in_noise(NOISE_MS, &tx, &end));
	zassert_true(end < noise_end - NOISE_MS / 2, "waited for the other channel");
}

/** Stop the MACs, whose work must not outlive a test. */
static void after(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)zwave_mac_stop(&mac_a);
	(void)zwave_mac_stop(&mac_b);
}

ZTEST_SUITE(zwave_mac, NULL, NULL, before, after, NULL);
