/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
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

#include "lr_common.h"

/** Channel of Long Range in A's plan. */
#define A_CHANNEL 2

/** aMacLRMaxFrameRetries (5009 Table 6.32). */
#define RETRIES 2

/** aMacLRMaxFrameRetriesSecondary. */
#define RETRIES_OTHER 1

/** aMacLRMinCCARetryDuration, in ms. */
#define CCA_RETRY_MS 110

/** aMacLRMinRetransmitDelay and aMacLRMaxRetransmitDelay, in ms (5009 Table 6.33). */
#define BACKOFF_MIN_MS 10

#define BACKOFF_MAX_MS 40

/** Air time of the frame that is sent again and the wait for its ACK, in ms. */
#define FRAME_MS 5

#define ACK_WAIT_MS (6 + CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US / USEC_PER_MSEC)

/** Power without anything known of the other node, in dBm. */
#define FULL_DBM CONFIG_ZWAVE_MAC_TX_POWER_NORMAL_DBM

/** The lowest power, in dBm. */
#define MIN_DBM (-10)

/** Loss of the simulated paths, in dB. */
#define LOSS_DB 50

/** Noise that takes a power between those two, and that power. */
#define NOISE_MID_DBM (-75)

#define MID_DBM (-5)

/** Time until a node tells the noise its radio measures, and until its average follows. */
#define NOISE_FIRST_MS 2500

#define NOISE_AVERAGE_MS 25000

/** Byte of the MPDU with the Frame Control, and its Header Type bits (5009 Table 6.19). */
#define OFF_FC        8
#define HDR_TYPE_MASK 0x07

/** Send a crafted MPDU from C on its channel 0; how many frames it brought about. */
static size_t c_sends(const uint8_t *psdu, size_t len)
{
	int err;
	lr_b_rx_len = 0;
	lr_c_log_len = 0;
	err = zwave_radio_tx(radio_c, 0, ZWAVE_RADIO_RATE_LR1, psdu, len, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
	k_sleep(SETTLE);

	return lr_c_log_len;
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
	lr_before();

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
		const struct zwave_mac_frame *f = &lr_c_log[0].f;

		use_regions(c->controller, c->node);
		TEST_ASSERT(lr_send_a(NODE_B) == 0, "case %d", (int)(c - cases));
		TEST_ASSERT(lr_b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(lr_b_rx_len));
		TEST_ASSERT(lr_c_log_len == 2, "data and ACK, got %zu frames", lr_c_log_len);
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
		f = &lr_c_log[1].f;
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
		TEST_ASSERT(send(&lr_mac_b, (struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_CONTROLLER,
								  .ack_req = true}) == 0,
			    "send(...) is not 0");
		TEST_ASSERT(a_rx_len == 1, "a_rx_len is %lld, not 1", (long long)(a_rx_len));
		TEST_ASSERT(lr_c_log_len == 4, "lr_c_log_len is %lld, not 4",
			    (long long)(lr_c_log_len));
		TEST_ASSERT(lr_c_log[2].f.channel == c->channel,
			    "c_log[2].f.channel is %lld, not c->channel",
			    (long long)(lr_c_log[2].f.channel));
	}

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_ack");
}

/** The controller's plan has classic nodes and those of Long Range at once. */
static void test_lr_classic_too(void)
{
	int err;
	TEST_START("lr_classic_too");
	lr_before();

	struct zwave_mac_tx tx = {
		.dst = 2,
		.seq = 1,
		.ack_req = true,
		.channel = 1,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = nop,
		.payload_len = sizeof(nop),
	};

	err = zwave_mac_stop(&lr_mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_region(&lr_mac_b, ZWAVE_RADIO_REGION_US);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_set_address(&lr_mac_b, HOME_ID, tx.dst);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_start(&lr_mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_send(&lr_mac_a, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	/* A frame of its own, not the first one sent again. */
	tx.seq++;
	tx.channel = 0;
	tx.rate = ZWAVE_RADIO_RATE_R3;
	err = zwave_mac_send(&lr_mac_a, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	TEST_ASSERT(lr_b_rx_len == 2, "b_rx_len is %lld, not 2", (long long)(lr_b_rx_len));
	TEST_ASSERT(lr_c_log_len == 0, "C heard classic frames");
	TEST_ASSERT(lr_send_a(NODE_B) == -ETIMEDOUT, "send_a(NODE_B) is not -ETIMEDOUT");
	TEST_ASSERT(lr_c_log_len == 1 + RETRIES, "lr_c_log_len is %lld, not 1 + RETRIES",
		    (long long)(lr_c_log_len));

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_classic_too");
}

/** 5007 3.24: a broadcast reaches B and is not acknowledged. */
static void test_lr_broadcast(void)
{
	TEST_START("lr_broadcast");
	lr_before();

	TEST_ASSERT(send(&lr_mac_a, (struct zwave_mac_tx){.dst = ZWAVE_NODE_ID_LR_BROADCAST}) == 0,
		    "send(...) is not 0");
	TEST_ASSERT(lr_b_rx_len == 1, "b_rx_len is %lld, not 1", (long long)(lr_b_rx_len));
	TEST_ASSERT(lr_b_rx.dst == ZWAVE_NODE_ID_LR_BROADCAST,
		    "b_rx.dst is %lld, not ZWAVE_NODE_ID_LR_BROADCAST", (long long)(lr_b_rx.dst));
	TEST_ASSERT(lr_c_log_len == 1, "lr_c_log_len is %lld, not 1", (long long)(lr_c_log_len));
	/* Also if someone asks for an ACK. */
	TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){.src = ZWAVE_NODE_ID_CONTROLLER,
							   .dst = ZWAVE_NODE_ID_LR_BROADCAST,
							   .ack_req = true}) == 0,
		    "c_sends_frame(...) is not 0");

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_broadcast");
}

/** 5007 3.13: any source gets its ACK, NodeID 0 too, but not a reserved one. */
static void test_lr_source(void)
{
	TEST_START("lr_source");
	lr_before();

	static const struct {
		uint16_t src;
		bool ok;
	} cases[] = {{0x000, true},  {0x100, true},  {0xFA0, true}, {0xFA5, true},
		     {0xFA6, false}, {0xFFE, false}, {0xFFF, false}};

	ARRAY_FOR_EACH_PTR(cases, c) {
		TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){
				    .src = c->src, .dst = NODE_B, .ack_req = true}) == c->ok,
			    "source %x", c->src);
		TEST_ASSERT(lr_b_rx_len == c->ok, "source %x", c->src);
		if (c->ok) {
			TEST_ASSERT(lr_c_log[0].f.dst == c->src,
				    "c_log[0].f.dst is %lld, not c->src",
				    (long long)(lr_c_log[0].f.dst));
		}
	}

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_source");
}

/** 5007 3.28: frames for other nodes, reserved NodeIDs and other domains are left alone. */
static void test_lr_destination(void)
{
	TEST_START("lr_destination");
	lr_before();

	/* The first has the low 8 bits of B's, the second those of the broadcast NodeID. */
	static const uint16_t others[] = {NODE_B & UINT8_MAX, 0x1FF, NODE_NONE, 0xFA6, 0xFFE};

	ARRAY_FOR_EACH(others, i) {
		TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){
				    .src = 0x100, .dst = others[i], .ack_req = true}) == 0,
			    "destination %x", others[i]);
		TEST_ASSERT(lr_b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(lr_b_rx_len));
	}
	TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){
			    .home_id = HOME_ID ^ 1, .src = 1, .dst = NODE_B, .ack_req = true}) == 0,
		    "c_sends_frame(...) is not 0");
	TEST_ASSERT(lr_b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(lr_b_rx_len));

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_destination");
}

/** 5007 3.29: a frame whose Length field is not its length is ignored. */
static void test_lr_length(void)
{
	TEST_START("lr_length");
	lr_before();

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
	TEST_ASSERT(lr_b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(lr_b_rx_len));
	psdu[OFF_LEN] = UINT8_MAX;
	TEST_ASSERT(c_sends(psdu, len) == 0, "c_sends(psdu, len) is not 0");
	TEST_ASSERT(lr_b_rx_len == 0, "b_rx_len is %lld, not 0", (long long)(lr_b_rx_len));

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_length");
}

/** 5007 3.11: a controller tries three times, with the same number and random delays. */
static void test_lr_retransmission(void)
{
	TEST_START("lr_retransmission");
	lr_before();

	TEST_ASSERT(lr_send_a(NODE_NONE) == -ETIMEDOUT, "send_a(NODE_NONE) is not -ETIMEDOUT");
	TEST_ASSERT(lr_c_log_len == 1 + RETRIES, "lr_c_log_len is %lld, not 1 + RETRIES",
		    (long long)(lr_c_log_len));
	for (size_t i = 0; i < lr_c_log_len; i++) {
		TEST_ASSERT(lr_c_log[i].f.seq == SEQ, "c_log[i].f.seq is %lld, not SEQ",
			    (long long)(lr_c_log[i].f.seq));
		TEST_ASSERT(lr_c_log[i].f.channel == 0, "c_log[i].f.channel is %lld, not 0",
			    (long long)(lr_c_log[i].f.channel));
		if (i > 0) {
			const int64_t gap = lr_c_log[i].time_ms - lr_c_log[i - 1].time_ms;

			TEST_ASSERT(IN_RANGE(gap, BACKOFF_MIN_MS + FRAME_MS,
					     BACKOFF_MAX_MS + ACK_WAIT_MS + FRAME_MS + SLACK_MS),
				    "%lld ms", gap);
		}
	}

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_retransmission");
}

/** 5009 6.5.1.5.4: an end node tries once more on the other channel, which then is its own. */
static void test_lr_secondary_channel(void)
{
	int err;
	TEST_START("lr_secondary_channel");
	lr_before();

	const struct zwave_mac_tx tx = {.dst = ZWAVE_NODE_ID_CONTROLLER, .ack_req = true};

	use_regions(ZWAVE_RADIO_REGION_US_LR_B, ZWAVE_RADIO_REGION_US_LR);
	TEST_ASSERT(send(&lr_mac_b, tx) == 0, "send(&lr_mac_b, tx) is not 0");
	TEST_ASSERT(lr_c_log_len == 1 + RETRIES + RETRIES_OTHER + 1,
		    "lr_c_log_len is %lld, not 1 + RETRIES + RETRIES_OTHER + 1",
		    (long long)(lr_c_log_len));
	for (size_t i = 0; i <= RETRIES; i++) {
		TEST_ASSERT(lr_c_log[i].f.channel == 0, "c_log[i].f.channel is %lld, not 0",
			    (long long)(lr_c_log[i].f.channel));
	}
	TEST_ASSERT(lr_c_log[1 + RETRIES].f.channel == 1,
		    "c_log[1 + RETRIES].f.channel is %lld, not 1",
		    (long long)(lr_c_log[1 + RETRIES].f.channel));

	lr_c_log_len = 0;
	TEST_ASSERT(send(&lr_mac_b, tx) == 0, "send(&lr_mac_b, tx) is not 0");
	TEST_ASSERT(lr_c_log_len == 2, "lr_c_log_len is %lld, not 2", (long long)(lr_c_log_len));
	TEST_ASSERT(lr_c_log[0].f.channel == 1, "c_log[0].f.channel is %lld, not 1",
		    (long long)(lr_c_log[0].f.channel));

	err = zwave_mac_stop(&lr_mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	lr_c_log_len = 0;
	TEST_ASSERT(send(&lr_mac_b, tx) == -ETIMEDOUT, "send(&lr_mac_b, tx) is not -ETIMEDOUT");
	TEST_ASSERT(lr_c_log_len == 1 + RETRIES + RETRIES_OTHER,
		    "lr_c_log_len is %lld, not 1 + RETRIES + RETRIES_OTHER",
		    (long long)(lr_c_log_len));
	TEST_ASSERT(lr_c_log[lr_c_log_len - 1].f.channel == 0,
		    "c_log[lr_c_log_len - 1].f.channel is %lld, not 0",
		    (long long)(lr_c_log[lr_c_log_len - 1].f.channel));

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_secondary_channel");
}

/** 5009 6.5.1.2.1: the power falls to what the path takes, and rises when an ACK is missing. */
static void test_lr_tx_power(void)
{
	int err;
	TEST_START("lr_tx_power");
	lr_before();

	TEST_ASSERT(lr_send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");
	TEST_ASSERT(lr_c_log[0].f.tx_power_dbm == FULL_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(lr_c_log[0].f.tx_power_dbm));
	TEST_ASSERT(lr_c_log[1].f.tx_power_dbm == MIN_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(lr_c_log[1].f.tx_power_dbm));
	lr_c_log_len = 0;
	TEST_ASSERT(lr_send_a(NODE_B) == 0, "send_a(NODE_B) is not 0");
	TEST_ASSERT(lr_c_log[0].f.tx_power_dbm == MIN_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(lr_c_log[0].f.tx_power_dbm));
	TEST_ASSERT(lr_c_log[0].rssi_dbm == MIN_DBM - LOSS_DB, "the field says it, the radio not");
	/* B took that for the same frame again, its ACK lost. */
	TEST_ASSERT(lr_c_log[1].f.tx_power_dbm == FULL_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(lr_c_log[1].f.tx_power_dbm));

	lr_c_log_len = 0;
	err = zwave_mac_stop(&lr_mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	TEST_ASSERT(lr_send_a(NODE_B) == -ETIMEDOUT, "send_a(NODE_B) is not -ETIMEDOUT");
	TEST_ASSERT(lr_c_log[0].f.tx_power_dbm == MIN_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(lr_c_log[0].f.tx_power_dbm));
	TEST_ASSERT(lr_c_log[1].f.tx_power_dbm == FULL_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(lr_c_log[1].f.tx_power_dbm));
	TEST_ASSERT(lr_c_log[2].f.tx_power_dbm == FULL_DBM,
		    "c_log[2].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(lr_c_log[2].f.tx_power_dbm));

	/* Nothing is known of another node, nor of them all. */
	lr_c_log_len = 0;
	TEST_ASSERT(lr_send_a(NODE_NONE) == -ETIMEDOUT, "send_a(NODE_NONE) is not -ETIMEDOUT");
	TEST_ASSERT(lr_c_log[0].f.tx_power_dbm == FULL_DBM,
		    "c_log[0].f.tx_power_dbm is %lld, not FULL_DBM",
		    (long long)(lr_c_log[0].f.tx_power_dbm));

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_tx_power");
}

/** 5007 3.19 and 3.20: frames tell the average noise, and the other node's power follows it. */
static void test_lr_noise_floor(void)
{
	TEST_START("lr_noise_floor");
	lr_before();

	struct zwave_mac_tx tx = {.dst = NODE_B, .ack_req = true, .seq = 1};

	zwave_radio_remote_set_noise(radio_a, NOISE_MID_DBM - 10);
	k_msleep(NOISE_FIRST_MS);
	TEST_ASSERT(send(&lr_mac_a, tx) == 0, "send(&lr_mac_a, tx) is not 0");
	TEST_ASSERT(lr_c_log[0].f.noise_dbm == NOISE_MID_DBM - 10,
		    "c_log[0].f.noise_dbm is %lld, not NOISE_MID_DBM - 10",
		    (long long)(lr_c_log[0].f.noise_dbm));
	TEST_ASSERT(lr_c_log[1].f.tx_power_dbm == MIN_DBM,
		    "c_log[1].f.tx_power_dbm is %lld, not MIN_DBM",
		    (long long)(lr_c_log[1].f.tx_power_dbm));
	/* An average does not jump... */
	zwave_radio_remote_set_noise(radio_a, NOISE_MID_DBM);
	k_msleep(NOISE_FIRST_MS);
	lr_c_log_len = 0;
	tx.seq++;
	TEST_ASSERT(send(&lr_mac_a, tx) == 0, "send(&lr_mac_a, tx) is not 0");
	TEST_ASSERT(IN_RANGE(lr_c_log[0].f.noise_dbm, NOISE_MID_DBM - 9, NOISE_MID_DBM - 4), "%d",
		    lr_c_log[0].f.noise_dbm);
	/* ...but gets there. */
	k_msleep(NOISE_AVERAGE_MS);
	lr_c_log_len = 0;
	tx.seq++;
	TEST_ASSERT(send(&lr_mac_a, tx) == 0, "send(&lr_mac_a, tx) is not 0");
	TEST_ASSERT(IN_RANGE(lr_c_log[0].f.noise_dbm, NOISE_MID_DBM - 1, NOISE_MID_DBM + 1),
		    "c_log[0].f.noise_dbm is out of range");
	TEST_ASSERT(IN_RANGE(lr_c_log[1].f.tx_power_dbm, MID_DBM - 1, MID_DBM + 1),
		    "c_log[1].f.tx_power_dbm is out of range");
	zwave_radio_remote_set_noise(radio_a, 0);

	lr_after();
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
	lr_before();

	struct k_work_sync sync;

	for (noise_channel = 0; noise_channel < CHANNELS; noise_channel++) {
		int64_t start;
		int ret;

		k_work_submit(&noise_work);
		k_sleep(SETTLE);
		start = k_uptime_get();
		ret = zwave_mac_send(&lr_mac_a, &(struct zwave_mac_tx){.dst = NODE_B,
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

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_cca");
}

/** What the MAC refuses: 5009 has neither multicast, routing nor other NodeIDs. */
static void test_lr_bad_requests(void)
{
	int err;
	TEST_START("lr_bad_requests");
	lr_before();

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
		TEST_ASSERT(send(&lr_mac_a, bad[i]) == -EINVAL, "request %zu", i);
	}
	TEST_ASSERT(zwave_mac_send(&lr_mac_a,
				   &(struct zwave_mac_tx){.dst = NODE_B,
							  .rate = ZWAVE_RADIO_RATE_LR1}) == -EINVAL,
		    "no payload");
	err = zwave_mac_set_address(&lr_mac_b, HOME_ID, 0xFF);
	TEST_ASSERT(err == -EINVAL, "zwave_mac_set_address returned %d, not -EINVAL", err);
	err = zwave_mac_set_address(&lr_mac_b, HOME_ID, ZWAVE_NODE_ID_LR_MAX + 1);
	TEST_ASSERT(err == -EINVAL, "zwave_mac_set_address returned %d, not -EINVAL", err);
	TEST_ASSERT(lr_c_log_len == 0, "lr_c_log_len is %lld, not 0", (long long)(lr_c_log_len));

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_bad_requests");
}

/** 5007 3.8, 3.10 and 3.21: no ACK unless asked for, and nothing of a frame with a bad checksum. */
static void test_lr_not_acked(void)
{
	TEST_START("lr_not_acked");
	lr_before();

	const struct zwave_mac_frame f = {.src = ZWAVE_NODE_ID_CONTROLLER, .dst = NODE_B};
	static const uint16_t dsts[] = {NODE_B, ZWAVE_NODE_ID_LR_BROADCAST};

	TEST_ASSERT(c_sends_frame(f) == 0, "acknowledged unasked");
	TEST_ASSERT(lr_b_rx_len == 1, "b_rx_len is %zu, not 1", lr_b_rx_len);

	ARRAY_FOR_EACH(dsts, i) {
		zwave_radio_remote_corrupt_fcs(radio_c);
		TEST_ASSERT(c_sends_frame((struct zwave_mac_frame){.src = ZWAVE_NODE_ID_CONTROLLER,
								   .dst = dsts[i],
								   .ack_req = dsts[i] == NODE_B}) ==
				    0,
			    "destination %x: acknowledged", dsts[i]);
		TEST_ASSERT(lr_b_rx_len == 0, "destination %x: delivered", dsts[i]);
	}

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_not_acked");
}

/** 5007 3.16: singlecast and ACK are the header types that do anything, on the air too. */
static void test_lr_header_types(void)
{
	TEST_START("lr_header_types");
	lr_before();

	static const uint16_t dsts[] = {NODE_B, ZWAVE_NODE_ID_LR_BROADCAST};
	struct zwave_mac_frame f = {
		.home_id = HOME_ID,
		.src = ZWAVE_NODE_ID_CONTROLLER,
		.header_type = ZWAVE_MAC_HDR_SINGLECAST,
		.ack_req = true,
		.seq = SEQ,
		.payload = nop,
		.payload_len = sizeof(nop),
	};
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];

	ARRAY_FOR_EACH(dsts, i) {
		int len;

		f.dst = dsts[i];
		len = zwave_mac_encode(&f, ZWAVE_RADIO_RATE_LR1, psdu, sizeof(psdu));
		for (uint8_t type = 0; type <= HDR_TYPE_MASK; type++) {
			if (type == ZWAVE_MAC_HDR_SINGLECAST) {
				continue;
			}
			psdu[OFF_FC] = (psdu[OFF_FC] & ~HDR_TYPE_MASK) | type;
			TEST_ASSERT(c_sends(psdu, len) == 0, "type %u to %x: acknowledged", type,
				    dsts[i]);
			TEST_ASSERT(lr_b_rx_len == 0, "type %u to %x: delivered", type, dsts[i]);
		}
	}

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_header_types");
}

/** How @ref wrong_ack_rx answers: the header type, and what it adds to the sequence number. */
static uint8_t ack_type;
static uint8_t ack_seq_off;

/** Frames of A that @ref wrong_ack_rx answered. */
static size_t answered;

/** Radio C: answer a frame of A in the name of the node it is for. */
static void wrong_ack_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx,
			 void *user)
{
	struct zwave_mac_frame f;
	uint8_t psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int len;
	int err;

	ARG_UNUSED(dev);
	ARG_UNUSED(user);

	if (zwave_mac_decode(rx->psdu, rx->len, rx->rate, false, &f) != 0 ||
	    f.src != ZWAVE_NODE_ID_CONTROLLER) {
		return;
	}
	answered++;
	len = zwave_mac_encode(&(struct zwave_mac_frame){.home_id = HOME_ID,
							 .src = f.dst,
							 .dst = f.src,
							 .header_type = ZWAVE_MAC_HDR_ACK,
							 .seq = f.seq + ack_seq_off,
							 .acked_rssi_dbm = rx->rssi_dbm},
			       rx->rate, psdu, sizeof(psdu));
	TEST_ASSERT(len > 0, "len is %d", len);
	psdu[OFF_FC] = (psdu[OFF_FC] & ~HDR_TYPE_MASK) | ack_type;
	err = zwave_radio_tx(radio_c, rx->channel, rx->rate, psdu, len, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
}

/** 5007 3.30 and 3.31: an ACK of another header type or sequence number is none. */
static void test_lr_wrong_ack(void)
{
	static const struct {
		uint8_t type;
		uint8_t seq_off;
		int ret;
		size_t tries;
	} cases[] = {
		{ZWAVE_MAC_HDR_ACK, 0, 0, 1},
		{ZWAVE_MAC_HDR_ACK, 1, -ETIMEDOUT, 1 + RETRIES},
		{ZWAVE_MAC_HDR_SINGLECAST, 0, -ETIMEDOUT, 1 + RETRIES},
		{ZWAVE_MAC_HDR_MULTICAST, 0, -ETIMEDOUT, 1 + RETRIES},
	};
	int err;

	TEST_START("lr_wrong_ack");
	lr_before();

	err = zwave_radio_stop(radio_c);
	TEST_ASSERT(err == 0, "zwave_radio_stop failed (err %d)", err);
	err = zwave_radio_start(radio_c, wrong_ack_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	ARRAY_FOR_EACH_PTR(cases, c) {
		ack_type = c->type;
		ack_seq_off = c->seq_off;
		answered = 0;
		err = lr_send_a(NODE_NONE);
		TEST_ASSERT(err == c->ret, "type %u, %u off: %d", c->type, c->seq_off, err);
		TEST_ASSERT(answered == c->tries, "type %u, %u off: %zu tries", c->type, c->seq_off,
			    answered);
	}

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_wrong_ack");
}

/** 5007 3.31: a frame sent again is acknowledged again, but passed up once. */
static void test_lr_duplicate(void)
{
	const struct zwave_mac_frame f = {
		.src = ZWAVE_NODE_ID_CONTROLLER, .dst = NODE_B, .ack_req = true};
	struct zwave_mac_frame other = f;

	TEST_START("lr_duplicate");
	lr_before();
	other.src = NODE_NONE;

	TEST_ASSERT(c_sends_frame(f) == 1 && lr_b_rx_len == 1, "not taken");
	TEST_ASSERT(c_sends_frame(f) == 1, "not acknowledged again");
	TEST_ASSERT(lr_b_rx_len == 0, "passed up twice");
	TEST_ASSERT(c_sends_frame(other) == 1 && lr_b_rx_len == 1, "not taken from another");
	/* Long after any retransmission, the number is that of a new frame. */
	k_sleep(K_SECONDS(3));
	TEST_ASSERT(c_sends_frame(other) == 1 && lr_b_rx_len == 1, "not taken later");

	lr_after();
	ZWAVE_TEST_PASS_AND_EXIT("lr_duplicate");
}

static const struct bst_test_instance lr_tests[] = {
	{.test_id = "lr_duplicate", .test_main_f = test_lr_duplicate},
	{.test_id = "lr_not_acked", .test_main_f = test_lr_not_acked},
	{.test_id = "lr_header_types", .test_main_f = test_lr_header_types},
	{.test_id = "lr_wrong_ack", .test_main_f = test_lr_wrong_ack},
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
	BSTEST_END_MARKER,
};

struct bst_test_list *test_lr_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, lr_tests);
}
