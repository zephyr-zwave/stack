/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of mac*.c share.
 */

#include "mac_common.h"

struct zwave_mac mac_a;

struct zwave_mac mac_b;

enum c_mode c_mode;

bool c_ch3;

uint8_t c_ack_type;

struct logged c_log[MAX_LOG];

size_t c_log_len;

struct zwave_mac_frame b_rx[MAX_LOG];

uint8_t b_payload[MAX_LOG][ZWAVE_RADIO_MAX_FRAME_SIZE];

size_t b_rx_len;

struct k_work_delayable late_ack;

uint8_t late_ack_psdu[ZWAVE_RADIO_MAX_FRAME_SIZE];

int late_ack_len;

void late_ack_fn(struct k_work *work)
{
	int err;
	ARG_UNUSED(work);

	err = zwave_radio_tx(radio_c, EU_CH_R1_R2, ZWAVE_RADIO_RATE_R2, late_ack_psdu, late_ack_len,
			     0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
}

void c_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx, void *user)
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
	if (c_mode == C_ACK_TYPE) {
		ack.header_type = c_ack_type;
	}
	len = zwave_mac_encode(&ack, rx->rate, psdu, sizeof(psdu));
	if (c_mode == C_ACK_LATE) {
		memcpy(late_ack_psdu, psdu, len);
		late_ack_len = len;
		k_work_schedule(&late_ack,
				K_MSEC(ACK_WAIT_R2_MS +
				       CONFIG_ZWAVE_MAC_ACK_WAIT_MARGIN_US / USEC_PER_MSEC + 2));
		return;
	}
	if (c_mode == C_ACK_BAD_FCS) {
		zwave_radio_remote_corrupt_fcs(radio_c);
	}
	err = zwave_radio_tx(radio_c, rx->channel, rx->rate, psdu, len, 0);
	TEST_ASSERT(err == 0, "zwave_radio_tx failed (err %d)", err);
}

void b_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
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

int send_a(struct zwave_mac_tx tx)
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

void before(void)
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

void use_ch3(enum zwave_radio_region region)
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

void after(void)
{
	(void)zwave_mac_stop(&mac_a);
	(void)zwave_mac_stop(&mac_b);
}
