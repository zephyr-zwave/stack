/*
 * Copyright (c) 2026-2027 Yago Fontoura do Rosario <yago.rosario@hotmail.com.br>
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief What the controller must ignore or take no for an answer from (5012 3.55 to 3.66).
 *
 * Device 0 is the controller and the test. Device 1 is another controller, played by the test: the
 * network layer of an end node with the Node Information Frame of a controller is added, then a
 * bare MAC in its place sends what a real one would not.
 */

#include <string.h>
#include <bsim_args_runner.h>
#include <zephyr/drivers/zwave_radio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/zwave/controller.h>
#include <zephyr/zwave/nwk.h>
#include "nwk_internal.h"
#include "zwave_test.h"

/** NodeID of the controller, and of the other one. */
#define CTL            1
#define PEER           2
/** NodeIDs it registers: with a broadcast, then to the controller alone. */
#define BY_BROADCAST   5
#define BY_SINGLECAST  6
/** When the other controller joins, and when it sends, in s. */
#define JOIN_S         2
#define REGISTER_S     30
#define RESERVE_S      34
#define UPDATE_S       38
/* Once the node list that is not taken to its end has timed out. */
#define SET_SUC_S      54
/** When the Range Registered Commands to ignore are sent, and the one to take. */
#define BAD_RANGE_S    31
#define GOOD_RANGE_S   RESERVE_S
#define RESERVE_LATE_S (GOOD_RANGE_S + 2)
/** When the node list is asked for, how long each answer takes, and when all are in. */
#define ASK_S          10
#define ANSWER         K_SECONDS(2)
#define ASKED_S        220
/** nwkMinNetworkOperationBackOffTime (5006 Table 4.73). */
#define BACKOFF        K_MINUTES(1)
/** The Transfer End statuses that answer an update the application asks for. */
static const uint8_t statuses[] = {0, 1, 2, 6, 3, 4};
/** Time for a command and what it brings about. */
#define SETTLE              K_MSEC(500)
/** Offset of a command's first parameter. */
#define PARAM               2
/** The HomeID of the network the test takes the controller into. */
#define HOME_TAKEN_IN       0xC0FFEE01
#define BYTES_HOME_TAKEN_IN 0xC0, 0xFF, 0xEE, 0x01
/** Generic Device Classes. */
#define GENERIC_CONTROLLER  0x02
#define GENERIC_SWITCH      0x10

static const struct device *const radio = DEVICE_DT_GET(DT_CHOSEN(zephyr_zwave_radio));

/** What both controllers advertise. */
static const struct zwave_nwk_node_info ctl_info = {
	.basic = ZWAVE_NWK_BASIC_STATIC_CONTROLLER,
	.generic = GENERIC_CONTROLLER,
};

static struct zwave_nwk nwk;
static struct zwave_ctl ctl;

/** Controller events, and the NodeIDs it was told of. */
static int added, refused, registered_count;
static int learned, updated, update_failed, node_failed;
static uint16_t registered_id;

static void ctl_event(struct zwave_ctl *c, enum zwave_ctl_event event, uint16_t node_id)
{
	ARG_UNUSED(c);

	added += event == ZWAVE_CTL_EVT_NODE_ADDED && node_id == PEER;
	refused += event == ZWAVE_CTL_EVT_SUC_REFUSED && node_id == PEER;
	learned += event == ZWAVE_CTL_EVT_LEARN_DONE;
	updated += event == ZWAVE_CTL_EVT_UPDATED;
	update_failed += event == ZWAVE_CTL_EVT_UPDATE_FAILED;
	node_failed += event == ZWAVE_CTL_EVT_NODE_FAILED;
}

static void ctl_registered(struct zwave_ctl *c, uint16_t node_id, const struct zwave_ctl_nif *nif)
{
	ARG_UNUSED(c);
	ARG_UNUSED(nif);

	registered_count++;
	registered_id = node_id;
}

static void nwk_rx(struct zwave_nwk *n, const struct zwave_nwk_rx *rx)
{
	ARG_UNUSED(n);
	ARG_UNUSED(rx);
}

static void nwk_event(struct zwave_nwk *n, enum zwave_nwk_event event)
{
	ARG_UNUSED(n);
	ARG_UNUSED(event);
}

static const struct zwave_nwk_cb nwk_cb = {.rx = nwk_rx, .event = nwk_event};
static const struct zwave_ctl_cb ctl_cb = {.event = ctl_event, .registered = ctl_registered};

static void sleep_until(uint32_t s)
{
	k_sleep(K_TIMEOUT_ABS_MS(s * MSEC_PER_SEC));
}

static void test_negative(void)
{
	struct zwave_ctl_role role;
	int err;

	TEST_START("negative");
	err = zwave_ctl_init(&ctl, &nwk, radio, &ctl_info, &nwk_cb, &ctl_cb);
	TEST_ASSERT(err == 0, "zwave_ctl_init failed (err %d)", err);
	err = zwave_ctl_start(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_start failed (err %d)", err);
	sleep_until(JOIN_S);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "zwave_ctl_add_node failed (err %d)", err);

	/* 3.63: New Node Registered counts to the controller alone. */
	sleep_until(RESERVE_S - 1);
	TEST_ASSERT(added == 1, "the other controller was not added");
	TEST_ASSERT(registered_count == 1, "%d registered", registered_count);
	TEST_ASSERT(registered_id == BY_SINGLECAST, "NodeID %u", registered_id);
	TEST_ASSERT(zwave_ctl_node(&ctl, BY_BROADCAST, NULL) == -ENOENT, "a broadcast was taken");

	/* 3.64: nor a range by broadcast, of unknown nodes, or with a wrong length. */
	TEST_ASSERT(ctl.nodes[BY_SINGLECAST - 1].neighbours[0] == 0, "neighbours %02x",
		    ctl.nodes[BY_SINGLECAST - 1].neighbours[0]);
	sleep_until(RESERVE_LATE_S - 1);
	TEST_ASSERT(ctl.nodes[BY_SINGLECAST - 1].neighbours[0] == (BIT(CTL - 1) | BIT(PEER - 1)),
		    "range not taken");

	/* 3.65: the other controller says no to the SUC role. */
	sleep_until(SET_SUC_S - 1);
	err = zwave_ctl_set_suc(&ctl, CTL, false);
	TEST_ASSERT(err == 0, "zwave_ctl_set_suc failed (err %d)", err);
	err = zwave_ctl_set_suc(&ctl, PEER, true);
	TEST_ASSERT(err == 0, "zwave_ctl_set_suc failed (err %d)", err);
	sleep_until(SET_SUC_S + 2);
	TEST_ASSERT(refused == 1, "no refusal told");
	zwave_ctl_get_role(&ctl, &role);
	TEST_ASSERT(role.suc_id == 0, "SUC %u", role.suc_id);
	ZWAVE_TEST_PASS_AND_EXIT("negative");
}

/** The other controller's MAC, once it is in the network. */
static struct zwave_mac mac;

/** How often each of these commands came in, and any from the controller. */
static atomic_t reserved_ids, set_suc, completes, commands, updates;
/** The SUC the last SUC Node ID named. */
static atomic_t suc_told;
/** The last NodeID and HomeID a Node Information Frame came from. */
static uint32_t nif_home;

static void peer_rx(struct zwave_mac *m, const struct zwave_mac_frame *f, void *user_data)
{
	ARG_UNUSED(m);
	ARG_UNUSED(user_data);

	if (f->payload_len >= PARAM && f->payload[0] == ZWAVE_CC_PROTOCOL) {
		atomic_inc(&commands);
		if (f->payload[1] == ZWAVE_CMD_NODE_INFO) {
			nif_home = f->home_id;
		} else if (f->payload[1] == ZWAVE_CMD_COMMAND_COMPLETE) {
			atomic_inc(&completes);
		} else if (f->payload[1] == ZWAVE_CMD_UPDATE_START) {
			atomic_inc(&updates);
		}
		if (f->payload[1] == ZWAVE_CMD_RESERVED_IDS) {
			atomic_inc(&reserved_ids);
		} else if (f->payload[1] == ZWAVE_CMD_SET_SUC) {
			atomic_inc(&set_suc);
		} else if (f->payload[1] == ZWAVE_CMD_SUC_NODE_ID) {
			atomic_set(&suc_told, f->payload[PARAM]);
		}
	}
}

/** Send to the controller, or to all. */
static void peer_send(uint8_t dst, const uint8_t *data, uint8_t len)
{
	static uint8_t sent;
	/* Sequence numbers are 1 to 15 on two channels. */
	const uint8_t seq = sent++ % 15 + 1;
	const struct zwave_mac_tx tx = {
		.dst = dst,
		.seq = seq,
		.ack_req = dst != ZWAVE_NODE_ID_BROADCAST,
		.channel = 1,
		.rate = ZWAVE_RADIO_RATE_R2,
		.payload = data,
		.payload_len = len,
	};
	int err;

	err = zwave_mac_send(&mac, &tx);
	TEST_ASSERT(err == 0, "zwave_mac_send failed (err %d)", err);
	k_sleep(SETTLE);
}

/** Register a switch, with New Node Registered. */
static void peer_register(uint8_t dst, uint8_t id)
{
	static const struct zwave_nwk_node_info info = {.generic = GENERIC_SWITCH};
	uint8_t nif[ZWAVE_RADIO_MAX_FRAME_SIZE];
	uint8_t cmd[ZWAVE_RADIO_MAX_FRAME_SIZE] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NEW_NODE_REGISTERED,
						   id};
	int len = zwave_nwk_nif_encode(&info, false, nif, sizeof(nif));

	TEST_ASSERT(len > PARAM, "zwave_nwk_nif_encode failed (%d)", len);
	/* The NodeID, then what follows the command in a Node Information Frame. */
	memcpy(&cmd[PARAM + 1], &nif[PARAM], len - PARAM);
	peer_send(dst, cmd, len + 1);
}

static void test_peer(void)
{
	static const uint8_t reserve[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_RESERVE_NODE_IDS, 1};
	static const uint8_t refuse[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SET_SUC_ACK, 0, 0};
	static const uint8_t update[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_UPDATE_START};
	uint8_t complete[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_COMMAND_COMPLETE, 7};
	/* New Range Registered for a node: its neighbours' mask length and mask. */
	static const uint8_t range[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NEW_RANGE_REGISTERED,
					BY_SINGLECAST, 1, BIT(CTL - 1) | BIT(PEER - 1)};
	static const uint8_t unknown[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NEW_RANGE_REGISTERED,
					  BY_SINGLECAST, 1, BIT(BY_BROADCAST - 1)};
	static const uint8_t longer[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NEW_RANGE_REGISTERED,
					 BY_SINGLECAST,     1,
					 BIT(CTL - 1),      0};
	static const uint8_t shorter[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_NEW_RANGE_REGISTERED,
					  BY_SINGLECAST, 2, BIT(CTL - 1)};
	uint32_t home;
	int err;

	err = zwave_nwk_init(&nwk, radio, &ctl_info, &nwk_cb);
	TEST_ASSERT(err == 0, "zwave_nwk_init failed (err %d)", err);
	err = zwave_nwk_start(&nwk, 0, 0);
	TEST_ASSERT(err == 0, "zwave_nwk_start failed (err %d)", err);
	sleep_until(JOIN_S + 1);
	err = zwave_nwk_learn_mode(&nwk, true);
	TEST_ASSERT(err == 0, "zwave_nwk_learn_mode failed (err %d)", err);

	/* The node list it does not take has timed out by now. */
	sleep_until(REGISTER_S - 1);
	TEST_ASSERT(zwave_nwk_node_id(&nwk) == PEER, "not added");
	home = zwave_nwk_home_id(&nwk);
	(void)zwave_radio_stop(radio);
	err = zwave_mac_init(&mac, radio, peer_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	err = zwave_mac_set_address(&mac, home, PEER);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	err = zwave_mac_start(&mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);

	sleep_until(REGISTER_S);
	peer_register(ZWAVE_NODE_ID_BROADCAST, BY_BROADCAST);
	peer_register(CTL, BY_SINGLECAST);

	sleep_until(BAD_RANGE_S);
	peer_send(ZWAVE_NODE_ID_BROADCAST, range, sizeof(range));
	peer_send(CTL, unknown, sizeof(unknown));
	peer_send(CTL, longer, sizeof(longer));
	peer_send(CTL, shorter, sizeof(shorter));
	sleep_until(GOOD_RANGE_S);
	peer_send(CTL, range, sizeof(range));

	/* 3.59: and so do the other commands between controllers. */
	sleep_until(RESERVE_LATE_S);
	peer_send(ZWAVE_NODE_ID_BROADCAST, reserve, sizeof(reserve));
	TEST_ASSERT(atomic_get(&reserved_ids) == 0, "a broadcast was answered");
	peer_send(CTL, reserve, sizeof(reserve));
	TEST_ASSERT(atomic_get(&reserved_ids) == 1, "no Reserved IDs");

	/* 3.59: a Command Complete sent twice moves the node list on once. */
	sleep_until(UPDATE_S);
	atomic_set(&commands, 0);
	peer_send(CTL, update, sizeof(update));
	TEST_ASSERT(atomic_get(&commands) == 1, "no node list");
	peer_send(CTL, complete, sizeof(complete));
	TEST_ASSERT(atomic_get(&commands) == 2, "not moved on");
	peer_send(CTL, complete, sizeof(complete));
	TEST_ASSERT(atomic_get(&commands) == 2, "moved on twice");
	complete[PARAM]++;
	peer_send(CTL, complete, sizeof(complete));
	TEST_ASSERT(atomic_get(&commands) == 3, "not moved on");

	while (atomic_get(&set_suc) == 0) {
		k_sleep(SETTLE);
	}
	peer_send(CTL, refuse, sizeof(refuse));
	TEST_PASS("peer");
}

/** Set the controller to join the network of the other one. */
static void join(void)
{
	int err;

	err = zwave_ctl_init(&ctl, &nwk, radio, &ctl_info, &nwk_cb, &ctl_cb);
	TEST_ASSERT(err == 0, "zwave_ctl_init failed (err %d)", err);
	err = zwave_ctl_start(&ctl);
	TEST_ASSERT(err == 0, "zwave_ctl_start failed (err %d)", err);
	sleep_until(JOIN_S);
	err = zwave_ctl_learn_mode(&ctl, ZWAVE_CTL_LEARN_JOIN);
	TEST_ASSERT(err == 0, "zwave_ctl_learn_mode failed (err %d)", err);
}

/** The controller and the test: it joins, and is sent nodes. */
static void test_learner(void)
{
	TEST_START("learner");
	join();
	TEST_PASS("learner");
}

/** Send a switch with Transfer Node Information. */
static void peer_transfer(uint8_t seq, uint8_t id)
{
	static const struct zwave_nwk_node_info info = {.generic = GENERIC_SWITCH};
	uint8_t nif[ZWAVE_RADIO_MAX_FRAME_SIZE];
	uint8_t cmd[ZWAVE_RADIO_MAX_FRAME_SIZE] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_NODE_INFO,
						   seq, id};
	int len = zwave_nwk_nif_encode(&info, false, nif, sizeof(nif));

	TEST_ASSERT(len > PARAM, "zwave_nwk_nif_encode failed (%d)", len);
	memcpy(&cmd[PARAM + 2], &nif[PARAM], len - PARAM);
	peer_send(PEER, cmd, len + 2);
}

/** Take the controller into a network, as far as sending it nodes. */
static void take_in(void)
{
	/* Assign IDs: NodeID 2 in the HomeID that follows. */
	static const uint8_t assign[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_ASSIGN_ID, PEER,
					 BYTES_HOME_TAKEN_IN};
	static const uint8_t get[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_GET_NODES_IN_RANGE, 0x00};
	int err;

	err = zwave_mac_init(&mac, radio, peer_rx, NULL);
	TEST_ASSERT(err == 0, "zwave_mac_init failed (err %d)", err);
	zwave_mac_set_promiscuous(&mac, true);
	err = zwave_mac_start(&mac);
	TEST_ASSERT(err == 0, "zwave_mac_start failed (err %d)", err);
	sleep_until(JOIN_S + 1);
	TEST_ASSERT(nif_home != 0, "no Node Information Frame");
	err = zwave_mac_set_address(&mac, nif_home, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	peer_send(0, assign, sizeof(assign));
	err = zwave_mac_set_address(&mac, HOME_TAKEN_IN, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	/* With this, it is included. */
	peer_send(PEER, get, sizeof(get));
}

/** 3.60, 3.61: a transfer sent twice is taken, and answered, once. */
static void test_giver(void)
{
	take_in();

	peer_transfer(7, BY_BROADCAST);
	TEST_ASSERT(atomic_get(&completes) == 1, "no Command Complete");
	peer_transfer(7, BY_BROADCAST);
	TEST_ASSERT(atomic_get(&completes) == 1, "a duplicate was answered");
	peer_transfer(8, BY_SINGLECAST);
	TEST_ASSERT(atomic_get(&completes) == 2, "no Command Complete");
	TEST_PASS("giver");
}

/** 3.62: the controller asks its SUC for the node list, and gets each Transfer End status. */
static void test_asker(void)
{
	struct zwave_ctl_role role;
	int ok = 0;
	int err;

	TEST_START("asker");
	join();
	sleep_until(ASK_S);
	zwave_ctl_get_role(&ctl, &role);
	TEST_ASSERT(learned == 1, "not joined");
	TEST_ASSERT(role.suc_id == CTL, "SUC %u", role.suc_id);
	/* Table 4.43 of 5006 but disabled, 5, which comes last. Only 1 and 2 are success. */
	for (int i = 0; i < ARRAY_SIZE(statuses); i++) {
		const int status = statuses[i];

		err = zwave_ctl_request_update(&ctl);
		TEST_ASSERT(err == 0, "status %d: busy (err %d)", status, err);
		k_sleep(ANSWER);
		ok += status == 1 || status == 2;
		TEST_ASSERT(updated == ok, "status %d: %d updated", status, updated);
		TEST_ASSERT(update_failed == i + 1 - ok, "status %d: %d failed", status,
			    update_failed);
		TEST_ASSERT(zwave_ctl_node(&ctl, BY_SINGLECAST, NULL) == 0, "node list lost");
		/* Aborted, 3, and busy, 4, ask for the back-off time. */
		if (status == 3 || status == 4) {
			err = zwave_ctl_request_update(&ctl);
			TEST_ASSERT(err == -EAGAIN, "status %d: no back-off (err %d)", status, err);
		}
		if (status == 3) {
			k_sleep(BACKOFF);
		}
	}
	/* As inclusion controller it asks for the update itself, once the SUC may be asked. */
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "add (err %d)", err);
	k_sleep(BACKOFF);
	k_sleep(ANSWER);
	TEST_ASSERT(node_failed == 1, "disabled: %d failures", node_failed);
	err = zwave_ctl_request_update(&ctl);
	TEST_ASSERT(err == -EPERM, "disabled, but asked (err %d)", err);
	err = zwave_ctl_add_node(&ctl, ZWAVE_CTL_DIRECT);
	TEST_ASSERT(err == 0, "add again (err %d)", err);
	k_sleep(ANSWER);
	TEST_ASSERT(node_failed == 2, "disabled: %d failures", node_failed);
	TEST_PASS("asker");
}

/**
 * 3.33, 3.39: not the SUC, the controller names the SUC when asked for an update, ignores a
 * broadcast that asks, and gives out no NodeIDs.
 */
static void not_suc(void)
{
	static const uint8_t update[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_UPDATE_START};
	static const uint8_t reserve[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_RESERVE_NODE_IDS, 1};
	atomic_val_t before;
	int err;

	/* From a node that is not the SUC: it is not told its own NodeID. */
	err = zwave_mac_set_address(&mac, HOME_TAKEN_IN, BY_SINGLECAST);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
	before = atomic_get(&commands);
	peer_send(ZWAVE_NODE_ID_BROADCAST, update, sizeof(update));
	peer_send(PEER, reserve, sizeof(reserve));
	TEST_ASSERT(atomic_get(&commands) == before, "answered");
	peer_send(PEER, update, sizeof(update));
	TEST_ASSERT(atomic_get(&suc_told) == CTL, "told of SUC %ld", atomic_get(&suc_told));
	err = zwave_mac_set_address(&mac, HOME_TAKEN_IN, CTL);
	TEST_ASSERT(err == 0, "zwave_mac_set_address failed (err %d)", err);
}

/** The SUC of that network. */
static void test_suc(void)
{
	int64_t at = 0;
	static const uint8_t suc_id[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_SUC_NODE_ID, CTL, 0x01};
	uint8_t end[] = {ZWAVE_CC_PROTOCOL, ZWAVE_CMD_TRANSFER_END, 0x01};

	take_in();
	peer_transfer(7, BY_SINGLECAST);
	/* And itself: the controller heeds nodes of its list alone. */
	peer_transfer(8, CTL);
	peer_send(PEER, suc_id, sizeof(suc_id));
	peer_send(PEER, end, sizeof(end));
	/* A promiscuous MAC acknowledges nothing, and the controller's question wants that. */
	zwave_mac_set_promiscuous(&mac, false);
	not_suc();
	for (int i = 0; i <= ARRAY_SIZE(statuses); i++) {
		while (atomic_get(&updates) <= i) {
			k_sleep(K_MSEC(100));
		}
		/* The next one comes after the back-off time. */
		if (i > 0 && (statuses[i - 1] == 3 || statuses[i - 1] == 4)) {
			TEST_ASSERT(k_uptime_get() - at >= k_ticks_to_ms_floor64(BACKOFF.ticks),
				    "asked %lld ms after status %d", k_uptime_get() - at,
				    statuses[i - 1]);
		}
		at = k_uptime_get();
		end[PARAM] = i < ARRAY_SIZE(statuses) ? statuses[i] : 5;
		peer_send(PEER, end, sizeof(end));
	}
	sleep_until(ASKED_S);
	TEST_ASSERT(atomic_get(&updates) == ARRAY_SIZE(statuses) + 1, "asked again by itself");
	TEST_PASS("suc");
}

static const struct bst_test_instance negative_tests[] = {
	{.test_id = "asker", .test_main_f = test_asker},
	{.test_id = "suc", .test_main_f = test_suc},
	{.test_id = "learner", .test_main_f = test_learner},
	{.test_id = "giver", .test_main_f = test_giver},
	{.test_id = "negative", .test_main_f = test_negative},
	{.test_id = "peer", .test_main_f = test_peer},
	BSTEST_END_MARKER,
};

struct bst_test_list *test_negative_install(struct bst_test_list *tests)
{
	return bst_add_tests(tests, negative_tests);
}
