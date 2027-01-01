/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the tests of nwk*.c share.
 */

#include "nwk_common.h"

struct zwave_mac ctl;

struct zwave_nwk nwk_b;

struct zwave_nwk nwk_c;

uint8_t ctl_channel;

enum zwave_radio_rate ctl_rate;

struct logged ctl_log[MAX_LOG];

size_t ctl_log_len;

int last_event_b, last_event_c;

struct logged app_b, app_c;

int app_b_count, app_c_count;

void ctl_rx(struct zwave_mac *mac, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(mac);
	ARG_UNUSED(user_data);

	if (ctl_log_len < MAX_LOG) {
		struct logged *l = &ctl_log[ctl_log_len++];

		l->f = *f;
		memcpy(l->data, f->payload, f->payload_len);
		l->f.payload = l->data;
	}
}

void app_rx(struct zwave_nwk *nwk, const struct zwave_nwk_rx *rx)
{
	struct logged *l = nwk == &nwk_b ? &app_b : &app_c;

	l->f.src = rx->src;
	l->f.payload_len = rx->len;
	memcpy(l->data, rx->data, rx->len);
	(*(nwk == &nwk_b ? &app_b_count : &app_c_count))++;
}

void event(struct zwave_nwk *nwk, enum zwave_nwk_event evt)
{
	*(nwk == &nwk_b ? &last_event_b : &last_event_c) = evt;
}

int ctl_send(uint8_t dst, const uint8_t *data, uint8_t len, bool ack)
{
	static uint8_t seq;
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = (seq++ % 0xF) + 1,
		.ack_req = ack,
		.channel = ctl_channel,
		.rate = ctl_rate,
		.payload = data,
		.payload_len = len,
	};

	return zwave_mac_send(&ctl, &tx);
}

void ctl_send_routed(uint8_t dst, const struct zwave_nwk_rhdr *h, const uint8_t *data, uint8_t len)
{
	int err;
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	int hlen = zwave_nwk_rhdr_encode(h, buf, sizeof(buf));
	const struct zwave_mac_tx tx = {
		.dst = dst,
		/* A number that only channel configuration 3 allows, there. */
		.seq = h->ch3 ? 0 : 1,
		.routed = true,
		.channel = ctl_channel,
		.rate = ctl_rate,
		.payload = buf,
		.payload_len = hlen + len,
	};

	memcpy(&buf[hlen], data, len);
	err = zwave_mac_send(&ctl, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
}

const struct logged *ctl_find(uint8_t cmd)
{
	for (size_t i = 0; i < ctl_log_len; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;

		if (!f->routed && f->payload_len >= 2 && f->payload[0] == ZWAVE_CC_PROTOCOL &&
		    f->payload[1] == cmd) {
			return &ctl_log[i];
		}
	}

	return NULL;
}

int ctl_count(uint8_t cmd)
{
	int n = 0;

	for (size_t i = 0; i < ctl_log_len; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;

		n += !f->routed && f->payload_len >= 2 && f->payload[0] == ZWAVE_CC_PROTOCOL &&
		     f->payload[1] == cmd;
	}

	return n;
}

void ctl_send_explore(uint8_t dst, uint8_t seq, const struct zwave_nwk_ehdr *h, const uint8_t *body,
		      uint8_t len)
{
	int err;
	uint8_t buf[ZWAVE_RADIO_MAX_FRAME_SIZE];
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = seq,
		.explore = true,
		.channel = ctl_channel,
		.rate = ctl_rate,
		.payload = buf,
		.payload_len = ZWAVE_NWK_EHDR_LEN + len,
	};

	zwave_nwk_ehdr_encode(h, buf);
	memcpy(&buf[ZWAVE_NWK_EHDR_LEN], body, len);
	err = zwave_mac_send(&ctl, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
}

const struct logged *ctl_find_explore(enum zwave_nwk_explore_cmd cmd, struct zwave_nwk_ehdr *h,
				      int *count)
{
	int err;
	const struct logged *l = NULL;
	struct zwave_nwk_ehdr e;
	int n = 0;

	for (size_t i = 0; i < ctl_log_len; i++) {
		const struct zwave_mac_frame *f = &ctl_log[i].f;

		if (f->header_type != ZWAVE_MAC_HDR_EXPLORE) {
			continue;
		}
		err = zwave_nwk_ehdr_decode(f->payload, f->payload_len, &e);
		TEST_ASSERT(err == 0, "zwave_nwk_ehdr_decode failed (err %d)", err);
		if (e.cmd == cmd && n++ == 0) {
			l = &ctl_log[i];
			*h = e;
		}
	}
	if (count != NULL) {
		*count = n;
	}

	return l;
}

const struct logged *ctl_find_routed(uint8_t src)
{
	const struct logged *l = NULL;

	for (size_t i = 0; i < ctl_log_len; i++) {
		if (ctl_log[i].f.routed && ctl_log[i].f.src == src) {
			l = &ctl_log[i];
		}
	}

	return l;
}

void start_nodes(enum zwave_radio_region region)
{
	int err;
	zwave_radio_stop(radio_a);
	zwave_radio_stop(radio_b);
	zwave_radio_stop(radio_c);
	k_sleep(SETTLE);
	zwave_radio_remote_block(radio_a, radio_c, false);
	zwave_radio_remote_set_busy(radio_c, 0);
	zwave_radio_remote_set_deaf(radio_a, 0);

	err = zwave_mac_init(&ctl, radio_a, ctl_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_set_region(&ctl, region);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_mac_set_address(&ctl, HOME_ID, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_start(&ctl);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	err = zwave_nwk_init(&nwk_b, radio_b, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_nwk_init failed (err %d)", err);
	err = zwave_mac_set_region(&nwk_b.mac, region);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_nwk_start(&nwk_b, 0, 0);
	TEST_ASSERT(err == 0, "zwave_nwk_start failed (err %d)", err);
	err = zwave_nwk_init(&nwk_c, radio_c, &info, &cb);
	TEST_ASSERT(err == 0, "zwave_nwk_init failed (err %d)", err);
	err = zwave_mac_set_region(&nwk_c.mac, region);
	TEST_ASSERT(err == 0, "zwave_mac_set_region failed (err %d)", err);
	err = zwave_nwk_start(&nwk_c, HOME_ID, NODE_C);
	TEST_ASSERT(err == 0, "zwave_nwk_start failed (err %d)", err);

	ctl_log_len = 0;
	last_event_b = -1;
	last_event_c = -1;
	app_b_count = 0;
	app_c_count = 0;
	ctl_channel = EU_CH_R1_R2;
	ctl_rate = ZWAVE_RADIO_RATE_R2;
}

void before(void)
{
	start_nodes(ZWAVE_RADIO_REGION_EU);
}

void after(void)
{
	/* before() clears the nodes, which must not be in the kernel's timeout list then. */
	(void)zwave_nwk_learn_mode(&nwk_b, false);
	(void)zwave_nwk_learn_mode(&nwk_c, false);
	k_work_cancel_delayable(&nwk_b.nwi_timeout);
	k_work_cancel_delayable(&nwk_c.nwi_timeout);

	(void)zwave_mac_stop(&nwk_b.mac);
	(void)zwave_mac_stop(&nwk_c.mac);
}

void include_b(void)
{
	int err;
	const uint8_t tp[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_PRESENTATION, TP_INCLUDE};
	uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, NODE_B, 0, 0, 0, 0};
	const uint8_t nop[] = {ZWAVE_CC_NO_OPERATION};
	/* Find Nodes in Range: Speed Present, 2 mask bytes for NodeIDs 1 and 9, AL, the rate. */
	const uint8_t find[] = {
		ZWAVE_CC_PROTOCOL, ZWAVE_CMD_FIND_NODES_IN_RANGE, 0x82, 0x01, 0x01, 0x00,
		ctl_rate + 1};
	const uint8_t get[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_GET_NODES_IN_RANGE, 0x00};
	uint32_t random_home = zwave_nwk_home_id(&nwk_b);
	const struct logged *l;

	TEST_ASSERT(random_home >= 0xC0000000, "random HomeID %08x", random_home);
	err = zwave_nwk_node_id(&nwk_b);
	TEST_ASSERT(err == 0, "zwave_nwk_node_id failed (err %d)", err);

	/* Learn mode: a broadcast NIF from NodeID 0 on the random HomeID. */
	zwave_mac_set_promiscuous(&ctl, true);
	err = zwave_nwk_learn_mode(&nwk_b, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	TEST_ASSERT(l != NULL, "no NIF");
	TEST_ASSERT(l->f.dst == ZWAVE_NODE_ID_BROADCAST,
		    "l->f.dst is %lld, not ZWAVE_NODE_ID_BROADCAST", (long long)(l->f.dst));
	TEST_ASSERT(l->f.src == 0, "l->f.src is %lld, not 0", (long long)(l->f.src));
	TEST_ASSERT(l->f.home_id == random_home, "l->f.home_id is %lld, not random_home",
		    (long long)(l->f.home_id));
	TEST_ASSERT(!l->f.ack_req, "l->f.ack_req is true");

	/* The answer to each Transfer Presentation: a NIF to the controller, no ACK asked. */
	ctl_log_len = 0;
	for (int i = 0; i < 2; i++) {
		TEST_ASSERT(ctl_send(ZWAVE_NODE_ID_BROADCAST, tp, sizeof(tp), false) == 0,
			    "ctl_send(ZWAVE_NODE_ID_BROADCAST, tp, sizeof(tp), false) is not 0");
		k_sleep(SETTLE);
	}
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NODE_INFO) == 2, "not every one answered");
	l = ctl_find(ZWAVE_CMD_NODE_INFO);
	TEST_ASSERT(l->f.dst == CTL, "l->f.dst is %lld, not CTL", (long long)(l->f.dst));
	TEST_ASSERT(!l->f.ack_req, "l->f.ack_req is true");
	zwave_mac_set_promiscuous(&ctl, false);

	/* Assign IDs to NodeID 0 on the joining node's HomeID, acknowledged. */
	sys_put_be32(HOME_ID, &assign[3]);
	err = zwave_mac_set_address(&ctl, random_home, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	TEST_ASSERT(ctl_send(0, assign, sizeof(assign), true) == 0, "Assign IDs not acknowledged");
	err = zwave_mac_set_address(&ctl, HOME_ID, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	k_sleep(SETTLE);
	TEST_ASSERT(zwave_nwk_node_id(&nwk_b) == NODE_B, "zwave_nwk_node_id(&nwk_b) is not NODE_B");
	TEST_ASSERT(zwave_nwk_home_id(&nwk_b) == HOME_ID,
		    "zwave_nwk_home_id(&nwk_b) is not HOME_ID");
	TEST_ASSERT(ctl_send(NODE_B, nop, sizeof(nop), true) == 0, "NOP not acknowledged");

	/* Neighbour discovery: NodeID 1 answers the NOP Power, NodeID 9 does not exist. */
	ctl_log_len = 0;
	TEST_ASSERT(ctl_send(NODE_B, find, sizeof(find), true) == 0,
		    "ctl_send(NODE_B, find, sizeof(find), true) is not 0");
	k_sleep(K_MSEC(600));
	TEST_ASSERT(ctl_count(ZWAVE_CMD_NOP_POWER) == 1, "ctl_count(ZWAVE_CMD_NOP_POWER) is not 1");
	l = ctl_find(ZWAVE_CMD_COMMAND_COMPLETE);
	TEST_ASSERT(l != NULL, "no Command Complete");
	TEST_ASSERT(l->f.ack_req, "l->f.ack_req is false");
	TEST_ASSERT(l->f.payload[2] == 1, "Command Complete sequence number");
	TEST_ASSERT(last_event_b == -1, "included before Range Info");

	TEST_ASSERT(ctl_send(NODE_B, get, sizeof(get), true) == 0,
		    "ctl_send(NODE_B, get, sizeof(get), true) is not 0");
	k_sleep(SETTLE);
	l = ctl_find(ZWAVE_CMD_NODE_RANGE_INFO);
	TEST_ASSERT(l != NULL, "no Range Info");
	TEST_ASSERT(l->f.payload[2] == ZWAVE_NWK_NODE_MASK_SIZE,
		    "l->f.payload[2] is %lld, not ZWAVE_NWK_NODE_MASK_SIZE",
		    (long long)(l->f.payload[2]));
	TEST_ASSERT(l->f.payload[3] == 0x01, "range mask %02x", l->f.payload[3]);
	TEST_ASSERT(l->f.payload[4] == 0x00, "NodeID 9 found");
	TEST_ASSERT(last_event_b == ZWAVE_NWK_EVT_INCLUDED,
		    "last_event_b is %lld, not ZWAVE_NWK_EVT_INCLUDED", (long long)(last_event_b));
}

int send_result;

void send_thread_fn(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	send_result = zwave_nwk_send(&nwk_c, CTL, route_report, sizeof(route_report));
}

K_THREAD_STACK_DEFINE(send_stack, 2048);

struct k_thread send_thread;

void send_start(void)
{
	ctl_log_len = 0;
	send_result = 1;
	k_thread_create(&send_thread, send_stack, K_THREAD_STACK_SIZEOF(send_stack), send_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(1), 0, K_NO_WAIT);
}
