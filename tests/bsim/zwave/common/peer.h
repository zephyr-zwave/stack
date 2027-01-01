/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief A node scripted by a test on a bare MAC, which records what it receives.
 */

#ifndef ZWAVE_TESTS_PEER_H_
#define ZWAVE_TESTS_PEER_H_

#include <string.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/zwave/mac.h>
#include "zwave_test.h"

/** Most frames a scripted node records. */
#ifndef MAX_LOG
#define MAX_LOG 32
#endif

/** A frame a scripted node received, with a copy of its payload. */
struct logged {
	/** Source NodeID. */
	uint16_t src;
	/** Destination NodeID. */
	uint16_t dst;
	/** HomeID. */
	uint32_t home_id;
	/** Uptime at which it came, in ms. */
	int64_t time;
	/** Channel. */
	uint8_t channel;
	/** Data rate, an @ref zwave_radio_rate. */
	uint8_t rate;
	/** Sequence number. */
	uint8_t seq;
	/** Whether it asks for an ACK. */
	bool ack_req;
	/** Payload length. */
	uint8_t len;
	/** Copy of the payload. */
	uint8_t data[ZWAVE_RADIO_MAX_FRAME_SIZE];
};

/** A scripted node on a bare MAC. */
struct peer {
	struct zwave_mac mac;
	struct logged log[MAX_LOG];
	size_t log_len;
	uint8_t seq;
	/** Called for every frame, after its ACK was sent; optional. */
	void (*hook)(struct peer *p, const struct zwave_mac_frame *f);
};

/** Scripted node MAC callback: record everything. */
static inline void peer_rx(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	struct peer *p = user_data;

	ARG_UNUSED(mac);

	if (p->log_len < MAX_LOG) {
		struct logged *l = &p->log[p->log_len++];

		l->src = f->src;
		l->dst = f->dst;
		l->home_id = f->home_id;
		l->time = k_uptime_get();
		l->channel = f->channel;
		l->rate = f->rate;
		l->seq = f->seq;
		l->ack_req = f->ack_req;
		l->len = f->payload_len;
		memcpy(l->data, f->payload, f->payload_len);
	}
	if (p->hook != NULL) {
		p->hook(p, f);
	}
}

/** Start a scripted node. */
static inline void peer_start(struct peer *p, const struct device *radio, uint32_t home_id,
			      uint16_t node_id)
{
	int err;
	p->log_len = 0;
	p->hook = NULL;
	err = zwave_mac_init(&p->mac, radio, peer_rx, p);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_set_address(&p->mac, home_id, node_id);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_start(&p->mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
}

/** Put a scripted node on a frequency plan. */
static inline void peer_region(struct peer *p, enum zwave_radio_region region)
{
	int err;
	err = zwave_mac_stop(&p->mac);
	TEST_ASSERT(err == 0, "zwave_mac_stop failed (err %d)", err);
	err = zwave_mac_set_region(&p->mac, region);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_start(&p->mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
}

#endif /* ZWAVE_TESTS_PEER_H_ */
