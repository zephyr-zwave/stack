/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of lr*.c share.
 */

#include "lr_common.h"

struct zwave_mac lr_mac_a;

struct zwave_mac lr_mac_b;

struct lr_c_log_state lr_c_log[MAX_LOG];

size_t lr_c_log_len;

size_t lr_b_rx_len;

struct zwave_mac_frame lr_b_rx;

size_t a_rx_len;

void lr_c_rx(const struct device *dev, const struct zwave_radio_rx_frame *rx, void *user)
{
	int err;
	struct zwave_mac_frame f;

	ARG_UNUSED(dev);
	ARG_UNUSED(user);

	err = zwave_mac_decode(rx->psdu, rx->len, rx->rate, false, &f);
	TEST_ASSERT(err == 0, "zwave_mac_decode failed (err %d)", err);
	f.channel = rx->channel;
	if (lr_c_log_len < MAX_LOG) {
		lr_c_log[lr_c_log_len].time_ms = k_uptime_get();
		lr_c_log[lr_c_log_len].rssi_dbm = rx->rssi_dbm;
		lr_c_log[lr_c_log_len++].f = f;
	}
}

void lr_b_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(mac);
	ARG_UNUSED(user_data);

	lr_b_rx = *f;
	lr_b_rx_len++;
}

void a_cb(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(mac);
	ARG_UNUSED(f);
	ARG_UNUSED(user_data);

	a_rx_len++;
}

void use_regions(enum zwave_radio_region controller, enum zwave_radio_region node)
{
	int err;
	(void)zwave_mac_stop(&lr_mac_a);
	(void)zwave_mac_stop(&lr_mac_b);
	(void)zwave_radio_stop(radio_c);
	err = zwave_mac_init(&lr_mac_a, radio_a, a_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_init(&lr_mac_b, radio_b, lr_b_cb, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_set_address(&lr_mac_a, HOME_ID, ZWAVE_NODE_ID_CONTROLLER);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_set_address(&lr_mac_b, HOME_ID, NODE_B);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_set_region(&lr_mac_a, controller);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_set_region(&lr_mac_b, node);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_radio_set_region(radio_c, node);
	TEST_ASSERT(err == 0, "zwave_radio_set_region failed (err %d)", err);
	err = zwave_mac_start(&lr_mac_a);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_mac_start(&lr_mac_b);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_radio_start(radio_c, lr_c_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_radio_start failed (err %d)", err);
	lr_c_log_len = 0;
	a_rx_len = 0;
	lr_b_rx_len = 0;
}

void lr_before(void)
{
	(void)zwave_mac_init(&lr_mac_a, radio_a, NULL, NULL);
	(void)zwave_mac_init(&lr_mac_b, radio_b, NULL, NULL);
	use_regions(ZWAVE_RADIO_REGION_US_LR_A, ZWAVE_RADIO_REGION_US_LR);
}

void lr_after(void)
{
	(void)zwave_mac_stop(&lr_mac_a);
	(void)zwave_mac_stop(&lr_mac_b);
}

int send(struct zwave_mac *mac, struct zwave_mac_tx tx)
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

int lr_send_a(uint16_t dst)
{
	return send(&lr_mac_a, (struct zwave_mac_tx){.dst = dst, .ack_req = true});
}
