/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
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

#include "mac_common.h"

/** aMacMaxFrameRetries (G.9959 Table 8-18). */
#define MAX_FRAME_RETRIES 2

/** aMacMinRetransmitDelay, in ms (G.9959 Table 8-19). */
#define MIN_RETRANSMIT_DELAY_MS 10

/** Silence after a transmission in KR, in ms. */
#define PAUSE_KR_MS 50

/** aMacMaxMSDUSizeR1/R2 (G.9959 Table 8-18). */
#define MAX_MSDU_R2 54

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
	BSTEST_END_MARKER,
};

struct bst_test_list *test_mac_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, mac_tests);
}
